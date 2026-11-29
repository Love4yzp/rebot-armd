#![cfg(feature = "testing")]

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, HoldPassReport, JointTarget,
};
use armd::model::{ArmConfig, JointState};
use armd::rt_core::executor::{ExecutorConfig, PanicPolicy, PersistTestHooks, StartupRaceHooks};
use armd::supervisor::{OWNER_FAILED, OWNER_TRANSFERRING};
use armd::transport::MockClock;
use armd::ArmSupervisor;

#[derive(Default)]
struct Barrier {
    entered: AtomicBool,
    open: Mutex<bool>,
    ready: Condvar,
}

impl Barrier {
    fn park(&self) {
        assert_eq!(std::thread::current().name(), Some("armd-control"));
        self.entered.store(true, Ordering::Release);
        let guard = self.open.lock().unwrap();
        drop(self.ready.wait_while(guard, |open| !*open).unwrap());
    }

    fn release(&self) {
        *self.open.lock().unwrap() = true;
        self.ready.notify_all();
    }
}

#[derive(Default)]
struct Counts {
    opens: AtomicUsize,
    closes: AtomicUsize,
    motion: AtomicUsize,
    enable: AtomicUsize,
    disable: AtomicUsize,
}

struct Driver {
    counts: Arc<Counts>,
    barrier: Option<Arc<Barrier>>,
    refuse_preflight: bool,
    energized: bool,
}

impl Drop for Driver {
    fn drop(&mut self) {
        self.counts.closes.fetch_add(1, Ordering::Relaxed);
    }
}

impl ArmDriver for Driver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            ..Default::default()
        }
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        if self.refuse_preflight {
            self.barrier.as_ref().unwrap().park();
            return Err("injected preflight refusal");
        }
        Ok(())
    }

    fn set_rt_mode(&mut self, rt: bool) {
        if rt && !self.refuse_preflight {
            if let Some(barrier) = &self.barrier {
                barrier.park();
            }
        }
    }

    fn enable_state(&self) -> EnableState {
        if self.energized {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![JointState::default(); 6])
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        self.counts.motion.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    fn write_measured_hold_masked(
        &mut self,
        _: u64,
        targets: &[JointTarget],
    ) -> Result<HoldPassReport, ArmDriverError> {
        Ok(HoldPassReport::empty(targets.len()))
    }

    fn set_torque(&mut self, on: bool) -> Result<(), ArmDriverError> {
        let count = if on {
            &self.counts.enable
        } else {
            &self.counts.disable
        };
        count.fetch_add(1, Ordering::Relaxed);
        self.energized = on;
        Ok(())
    }
}

fn fixture(
    barrier: Option<Arc<Barrier>>,
    refuse_preflight: bool,
    energized: bool,
) -> (Arc<ArmSupervisor>, Arc<Counts>, MockClock) {
    let counts = Arc::new(Counts::default());
    counts.opens.fetch_add(1, Ordering::Relaxed);
    let supervisor = Arc::new(
        ArmSupervisor::new(ArmConfig::default()).with_driver(Box::new(Driver {
            counts: counts.clone(),
            barrier,
            refuse_preflight,
            energized,
        })),
    );
    (supervisor, counts, MockClock::new())
}

fn hooks(
    supervisor: &ArmSupervisor,
    clock: MockClock,
    check: impl Fn(bool) + Send + Sync + 'static,
) {
    assert!(supervisor
        .legacy_safe_hold_control()
        .startup_race_hooks
        .set(StartupRaceHooks {
            clock,
            on_commit_check: Arc::new(check),
        })
        .is_ok());
}

async fn until(check: impl Fn() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(2);
    while !check() {
        assert!(
            Instant::now() < deadline,
            "fixture did not reach expected state"
        );
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
}

async fn rejected(supervisor: Arc<ArmSupervisor>, panic: bool) {
    let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg.panic_policy = PanicPolicy::StopExecutor;
    assert!(supervisor
        .start_executor_with_hooks(
            cfg,
            PersistTestHooks {
                panic_in_startup_setup: panic,
                ..Default::default()
            }
        )
        .await
        .is_err());
    assert_eq!(supervisor.owner_mode(), OWNER_FAILED);
    assert!(supervisor.executor_handle().is_none());
}

fn assert_no_commands(counts: &Counts) {
    assert_eq!(counts.opens.load(Ordering::Relaxed), 1);
    assert_eq!(counts.motion.load(Ordering::Relaxed), 0);
    assert_eq!(counts.enable.load(Ordering::Relaxed), 0);
    assert_eq!(counts.disable.load(Ordering::Relaxed), 0);
}

async fn time_out_driver(refuse_preflight: bool, inspect_hung: bool) {
    let barrier = Arc::new(Barrier::default());
    let (supervisor, counts, clock) = fixture(Some(barrier.clone()), refuse_preflight, false);
    hooks(&supervisor, clock.clone(), |_| {
        panic!("late worker settled readiness")
    });
    let caller = tokio::spawn(rejected(supervisor.clone(), false));
    until(|| barrier.entered.load(Ordering::Acquire)).await;
    clock.advance(Duration::from_secs(1));
    caller.await.unwrap();
    assert!(supervisor.has_detached_safe_hold());
    if inspect_hung {
        let hold = supervisor.active_safe_hold_control();
        assert!(hold.startup_worker_hung());
        assert!(hold.holding_unconfirmed());
        assert_eq!(hold.hold_tx_count(), 0);
        assert_eq!(counts.closes.load(Ordering::Relaxed), 0);
        assert_no_commands(&counts);
    }
    barrier.release();
    tokio::time::timeout(
        Duration::from_secs(2),
        supervisor.wait_for_late_startup_close(),
    )
    .await
    .expect("late close releases the daemon's exit gate");
    assert!(!supervisor.has_detached_safe_hold());
    assert_eq!(counts.closes.load(Ordering::Relaxed), 1);
    assert_no_commands(&counts);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn late_ready_cannot_activate_after_caller_timeout() {
    time_out_driver(false, false).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn late_recoverable_closes_disarmed_transport_and_clears_detached_status() {
    time_out_driver(true, false).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn hung_writer_retains_transport_and_reports_unconfirmed_hold() {
    time_out_driver(true, true).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn settled_ready_expires_before_activation() {
    let (supervisor, counts, clock) = fixture(None, false, false);
    let advancing = clock.clone();
    hooks(&supervisor, clock, move |final_check| {
        assert!(!final_check);
        advancing.advance(Duration::from_secs(1));
    });
    rejected(supervisor.clone(), false).await;
    until(|| !supervisor.has_detached_safe_hold()).await;
    assert_eq!(counts.closes.load(Ordering::Relaxed), 1);
    assert_no_commands(&counts);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn activation_refusal_after_staging_never_publishes_admission_endpoint() {
    let (supervisor, counts, clock) = fixture(None, false, false);
    let advancing = clock.clone();
    let weak = Arc::downgrade(&supervisor);
    hooks(&supervisor, clock, move |final_check| {
        if final_check {
            let supervisor = weak.upgrade().unwrap();
            assert_eq!(supervisor.owner_mode(), OWNER_TRANSFERRING);
            assert!(supervisor.executor_handle().is_none());
            advancing.advance(Duration::from_secs(1));
        }
    });
    rejected(supervisor.clone(), false).await;
    until(|| !supervisor.has_detached_safe_hold()).await;
    assert_no_commands(&counts);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn startup_panic_drops_disarmed_driver_and_retains_energized_driver() {
    for energized in [false, true] {
        let (supervisor, counts, _) = fixture(None, false, energized);
        rejected(supervisor.clone(), true).await;
        if energized {
            until(|| supervisor.is_detached_safe_hold_active()).await;
            assert_eq!(counts.closes.load(Ordering::Relaxed), 0);
        } else {
            until(|| counts.closes.load(Ordering::Relaxed) == 1).await;
            assert!(!supervisor.has_detached_safe_hold());
        }
        assert_no_commands(&counts);
        if energized {
            let outcome = supervisor
                .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(1))
                .await;
            assert_eq!(outcome, armd::supervisor::PanicDisableOutcome::Confirmed);
            assert_eq!(counts.disable.load(Ordering::Relaxed), 1);
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safety_fence_during_transfer_prevents_activation_without_disable() {
    let barrier = Arc::new(Barrier::default());
    let (supervisor, counts, _) = fixture(Some(barrier.clone()), false, false);
    let caller = tokio::spawn(rejected(supervisor.clone(), false));
    until(|| barrier.entered.load(Ordering::Acquire)).await;
    assert!(supervisor.request_shutdown().await.is_err());
    assert_no_commands(&counts);
    // Startup observes the same fence set by the shutdown coordinator; the existing
    // ordinary shutdown entry returns unavailable while the writer is transferring.
    supervisor
        .internal_fault_lane()
        .latch_control_safe_hold_fence();
    barrier.release();
    caller.await.unwrap();
    until(|| !supervisor.has_detached_safe_hold()).await;
    assert_no_commands(&counts);
}
