#[path = "../mit_support/mod.rs"]
mod mit_support;

use std::fmt::Write;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use armd::driver::{ArmDriver, DamiaoArmDriver};
use armd::rt_core::broker::{Authority, ClientId, Outcome, Reply, Submit, TransitionOp};
use armd::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks, RtExecutorHandle};
use armd::supervisor::ArmSupervisor;
use armd::transport::MockClock;
use armd::ArmConfig;
use mit_support::FakeBus;

pub(super) const PERIOD: Duration = Duration::from_millis(20);

struct WriterClock {
    time: MockClock,
    allowed_until: Mutex<Duration>,
    ready: Condvar,
}

impl WriterClock {
    fn new(time: MockClock) -> Self {
        let current = time.elapsed();
        Self {
            time,
            allowed_until: Mutex::new(current),
            ready: Condvar::new(),
        }
    }

    fn allow_one_release(&self) {
        *self.allowed_until.lock().unwrap() += PERIOD;
        self.ready.notify_all();
    }
}

impl ExecutorClock for WriterClock {
    fn now(&self) -> Instant {
        self.time.now()
    }

    fn now_ns(&self) -> u64 {
        self.time.elapsed().as_nanos() as u64
    }

    fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
        let target = Duration::from_nanos(target_ns);
        if self.time.elapsed() >= target {
            return false;
        }
        let mut allowed = self.allowed_until.lock().unwrap();
        // A regular release waits for the test. Its in-release wake has a target
        // strictly before the next grid point and can run in the same script step.
        while target >= *allowed + PERIOD && !stop.load(Ordering::Acquire) {
            allowed = self.ready.wait(allowed).unwrap();
        }
        if stop.load(Ordering::Acquire) {
            return false;
        }
        self.time
            .advance(target.saturating_sub(self.time.elapsed()));
        true
    }

    fn sleep(&self, duration: Duration, stop: &AtomicBool) {
        if !stop.load(Ordering::Acquire) {
            self.time.advance(duration);
        }
    }

    fn wake(&self) {
        let _allowed = self.allowed_until.lock().unwrap();
        self.ready.notify_all();
    }
}

pub(super) struct WriterRig {
    pub(super) handle: RtExecutorHandle,
    pub(super) bus: FakeBus,
    clock: Arc<WriterClock>,
    release_delay: Arc<Mutex<Option<Duration>>>,
    completed: u64,
    // The supervisor owns the executor attachment for the length of the script.
    supervisor: ArmSupervisor,
}

impl WriterRig {
    pub(super) async fn start(armed: bool) -> Self {
        let time = MockClock::new();
        let cfg = ArmConfig::rebot_dm();
        let limits: Vec<_> = cfg
            .damiao_ranges
            .as_ref()
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let bus = FakeBus::with_clock(&limits, time.clone());
        let mut driver =
            DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=cfg.dof as u16).collect())
                .with_joint_limits(limits)
                .unwrap();
        bus.with(|s| {
            for (motor, q) in s.motors.iter_mut().zip(cfg.resting_positions()) {
                motor.q = *q;
            }
            s.push_all_feedback();
        });
        driver.read_joint_states().unwrap();
        driver.check_mapping_ranges();

        let supervisor = ArmSupervisor::new(cfg).with_driver(Box::new(driver));
        supervisor.set_lease_enabled(false).await;
        supervisor.register_ws_connection(1).await.unwrap();
        let clock = Arc::new(WriterClock::new(time));
        let release_delay = Arc::new(Mutex::new(None));
        let handle = supervisor
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(PERIOD),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    release_delay_once: Some(release_delay.clone()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        bus.clear_log();
        let mut rig = Self {
            handle,
            bus,
            clock,
            release_delay,
            completed: 0,
            supervisor,
        };
        if armed {
            // The expiry script checks an absolute offset from the writer's
            // first release, whose grid starts after commissioning.
            *rig.clock.allowed_until.lock().unwrap() = rig.clock.time.elapsed();
            rig.arm().await;
        }
        rig
    }

    async fn arm(&mut self) {
        let mut setup_trace = String::new();
        self.release("idle", &mut setup_trace).await;
        let authority = self.authority().await;
        let request = self
            .handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                1,
                authority,
                Instant::now() + Duration::from_secs(3),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        for _ in 0..8 {
            self.release("enable", &mut setup_trace).await;
            let mut terminal = None;
            self.handle.broker().lock().unwrap().poll(|_, reply| {
                if let Reply::Terminal { request: id, outcome, .. } = reply {
                    if id == request {
                        terminal = Some(outcome);
                    }
                }
                true
            });
            if let Some(outcome) = terminal {
                assert_eq!(outcome, Outcome::Completed);
                assert!(self.supervisor.get_observation().await.is_torqued);
                return;
            }
        }
        panic!("scripted executor did not finish enabling torque: {setup_trace}");
    }

    pub(super) async fn authority(&self) -> Authority {
        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                if let Some(snapshot) = self.supervisor.hub().latest() {
                    if snapshot.rt.owner.control_release_seq > 0 {
                        return snapshot.rt.owner.authority;
                    }
                }
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await
        .expect("executor did not publish its authority")
    }

    pub(super) async fn release(&mut self, phase: &str, trace: &mut String) {
        let scheduled = self.clock.time.base() + *self.clock.allowed_until.lock().unwrap() + PERIOD;
        self.clock.allow_one_release();
        self.completed += 1;
        tokio::time::timeout(Duration::from_secs(3), async {
            while self
                .handle
                .stats()
                .completed_releases
                .load(Ordering::Acquire)
                < self.completed
            {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await
        .expect("scripted release did not finish");

        writeln!(trace, "{phase}").unwrap();
        self.bus.with(|s| {
            for (frame, at) in s.tx_log.iter().zip(&s.tx_times) {
                let elapsed = at.unwrap().duration_since(scheduled).as_micros();
                write!(
                    trace,
                    "{elapsed:05} {:08x} {} {} {:02x} ",
                    frame.id,
                    u8::from(frame.is_extended),
                    u8::from(frame.is_rtr),
                    frame.dlc,
                )
                .unwrap();
                for byte in frame.data {
                    write!(trace, "{byte:02x}").unwrap();
                }
                trace.push('\n');
            }
        });
        self.bus.clear_log();
    }
}

impl Drop for WriterRig {
    fn drop(&mut self) {
        self.handle
            .emergency_disable_and_join_until(Instant::now() + Duration::from_secs(1));
    }
}

#[tokio::test]
async fn expired_step2_cutoff_preserves_damiao_recovery_frames() {
    let mut rig = WriterRig::start(true).await;
    let mut setup_trace = String::new();
    rig.release("fresh hold", &mut setup_trace).await;
    rig.bus.with(|s| {
        for motor in &mut s.motors {
            motor.mute_feedback = true;
        }
    });
    // Let the last feedback age past 45 ms before the measured release while
    // keeping cached positions within Damiao's freshness window.
    *rig.release_delay.lock().unwrap() = Some(PERIOD - Duration::from_millis(1));
    rig.release("aging feedback", &mut setup_trace).await;
    // The 2 ms publish margin has started, but 1 ms of the real release remains for RX.
    *rig.release_delay.lock().unwrap() = Some(PERIOD - Duration::from_millis(1));
    let mut trace = String::new();
    rig.release("expired Step 2", &mut trace).await;
    // Captured at d4a76c11 through the same start_executor_with_hooks entry point.
    assert_eq!(
        trace,
        include_str!("damiao_writer_expired.d4a76c11.txt"),
        "setup releases:\n{setup_trace}"
    );
}
