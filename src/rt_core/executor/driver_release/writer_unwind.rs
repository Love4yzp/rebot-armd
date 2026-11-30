use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use super::Probe;
use crate::driver::rt_contract::{
    ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds, StopOutput, TorqueEvidence,
};
use crate::driver::{ArmDriver, ArmDriverError, BoundedTxExt, EnableState, JointTarget};
use crate::model::JointState;
use crate::rt_core::executor::{in_rt_release, ExecutorClock, ExecutorConfig, PersistTestHooks};
use crate::rt_core::urgent::StopRequests;
use crate::{ArmConfig, ArmSupervisor};

#[derive(Default)]
struct Calls {
    fired: AtomicBool,
    meter_armed: AtomicBool,
    meter_panicked: AtomicBool,
    begin: AtomicUsize,
    end: AtomicUsize,
    post_output: AtomicUsize,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum UnwindAt {
    BeforeBegin,
    Begin,
    WakeAdmission,
    PostOutput,
    ReturnedError,
    BeforeTailMeter,
    AfterTailMeter,
    None,
}

struct WakeClock {
    origin: Instant,
    elapsed_ns: AtomicU64,
    armed: AtomicBool,
    calls: Arc<Calls>,
}

impl ExecutorClock for WakeClock {
    fn now(&self) -> Instant {
        if !in_rt_release() && self.armed.swap(false, Relaxed) {
            self.calls.fired.store(true, Relaxed);
            panic!("injected clock unwind during Window 2 admission");
        }
        self.origin + Duration::from_nanos(self.now_ns())
    }

    fn now_ns(&self) -> u64 {
        self.elapsed_ns.load(Relaxed)
    }

    fn sleep_until_ns(&self, target_ns: u64, _: &AtomicBool) -> bool {
        self.elapsed_ns.fetch_max(target_ns, Relaxed) < target_ns
    }

    fn sleep(&self, duration: Duration, _: &AtomicBool) {
        self.elapsed_ns
            .fetch_add(duration.as_nanos() as u64, Relaxed);
    }
}

struct UnwindDriver {
    calls: Arc<Calls>,
    unwind_at: UnwindAt,
    active: Option<bool>,
    attempts: u16,
    cutoff: Option<Instant>,
    tail_tx_remaining: u16,
    tail_rx_remaining: u16,
    clock: Option<Arc<WakeClock>>,
    tail_probe: Option<Arc<TailProbe>>,
}

impl ArmDriver for UnwindDriver {
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![JointState::default(); 7])
    }

    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _: Instant,
        _: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        if self.active == Some(true) {
            self.attempts += 1; // Feedback used a bypass TX excluded from the adapter total.
        }
        out.resize(7, JointState::default());
        Ok((0, false))
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn set_tx_release_deadline(&mut self, cutoff: Option<Instant>) {
        self.cutoff = cutoff;
    }

    fn enable_state(&self) -> EnableState {
        EnableState::Disabled
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn clock_now(&self) -> Instant {
        if self.unwind_at == UnwindAt::BeforeBegin
            && in_rt_release()
            && !self.calls.fired.swap(true, Relaxed)
        {
            panic!("injected clock unwind before adapter begin");
        }
        self.clock.as_ref().map_or_else(Instant::now, |clock| clock.now())
    }

    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        Some(self)
    }

    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        Some(self)
    }

    fn tx_ext(&self) -> Option<&dyn BoundedTxExt> {
        Some(self)
    }
}

impl BoundedTxExt for UnwindDriver {
    fn release_budget_consumed(&self) -> (u16, u16) {
        if self.calls.meter_armed.swap(false, Relaxed) {
            self.calls.meter_panicked.store(true, Relaxed);
            self.calls.fired.store(true, Relaxed);
            panic!("injected tail meter unwind");
        }
        (0, self.attempts)
    }
}

impl RtDriverExt for UnwindDriver {
    fn startup_probe(
        &mut self,
        _: Instant,
        out: &mut [crate::driver::rt_contract::AxisProbe],
    ) -> crate::driver::rt_contract::ProbeReport {
        crate::driver::rt_contract::testing::disarmed_probe(out)
    }

    fn rt_io_bounds(&self) -> RtIoBounds {
        let mut bounds = Probe::ready().rt_io_bounds();
        if self.tail_probe.is_some() {
            bounds.max_rx_per_release = 3;
        }
        bounds
    }

    fn begin_release(&mut self, io: ReleaseIo) {
        // Panic teardown can subsequently run a detached SAFE-HOLD tick.
        let executor_release = io.release_seq >> 63 == 0;
        assert!(self.active.replace(executor_release).is_none());
        self.attempts = 0;
        if executor_release {
            self.calls.begin.fetch_add(1, Relaxed);
            if self.unwind_at == UnwindAt::Begin && !self.calls.fired.swap(true, Relaxed) {
                panic!("injected unwind after adapter entered");
            }
        }
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        let active = self.active.take();
        if active != Some(false) {
            self.calls.end.fetch_add(1, Relaxed);
        }
        assert!(active.is_some());
        let tail_tx = u16::from(active == Some(true));
        self.attempts += tail_tx;
        if active == Some(true) && self.unwind_at == UnwindAt::AfterTailMeter {
            self.calls.meter_armed.store(true, Relaxed);
        }
        let reported_tx = if matches!(
            self.unwind_at,
            UnwindAt::BeforeTailMeter | UnwindAt::AfterTailMeter
        ) {
            self.attempts
        } else {
            tail_tx
        };
        ReleaseIoUsed {
            rx: 0,
            tx: reported_tx,
            rx_drained: true,
        }
    }

    fn service_post_output(&mut self) -> Result<(), ArmDriverError> {
        if self.active == Some(true) {
            let previous = self.calls.post_output.fetch_add(1, Relaxed);
            assert_eq!(self.calls.begin.load(Relaxed), previous + 1);
            assert_eq!(self.calls.end.load(Relaxed), previous);
            if matches!(self.unwind_at, UnwindAt::WakeAdmission | UnwindAt::BeforeTailMeter) {
                assert_eq!((self.tail_rx_remaining, self.tail_tx_remaining), (0, 0));
                assert!(self.cutoff.is_some_and(|cutoff| cutoff <= self.clock_now()));
            }
            if self.unwind_at == UnwindAt::PostOutput {
                assert!(self.tail_tx_remaining > 0);
                assert!(self.cutoff.is_some_and(|cutoff| self.clock_now() < cutoff));
                self.attempts += 1;
                self.calls.fired.store(true, Relaxed);
                panic!("injected unwind after post-output TX");
            }
            if self.unwind_at == UnwindAt::ReturnedError {
                assert!(self.tail_tx_remaining > 0);
                self.attempts += 1;
                self.calls.fired.store(true, Relaxed);
                return Err(ArmDriverError::ProtocolStatic("fixture hook error"));
            }
            if let Some(probe) = &self.tail_probe {
                if probe.started.load(Relaxed) && !self.calls.fired.load(Relaxed) {
                    if !probe.expired {
                        let stops = probe.stops.get().unwrap();
                        assert_eq!((stops.current(), stops.applied()), (1, 1));
                    }
                    assert_eq!((self.tail_rx_remaining, self.tail_tx_remaining), (0, 0));
                    assert!(self.cutoff.is_some_and(|cutoff| cutoff <= self.clock_now()));
                    self.calls.fired.store(true, Relaxed);
                }
                return Ok(());
            }
            if self.unwind_at != UnwindAt::AfterTailMeter {
                self.calls.fired.store(true, Relaxed);
            }
        }
        Ok(())
    }

    fn tighten_release_allowance(&mut self, rx_remaining: u16, tx_remaining: u16) -> bool {
        self.tail_rx_remaining = rx_remaining;
        self.tail_tx_remaining = tx_remaining;
        true
    }

    fn torque_evidence_into(&self, _: &mut [TorqueEvidence]) -> usize {
        0
    }

    fn write_stop_hold(&mut self, _: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        unreachable!("disarmed writer does not hold")
    }
}

async fn unwind_writer(
    unwind_at: UnwindAt,
    expected_pairs: usize,
    expected_tx: usize,
) -> Arc<Calls> {
    let calls = Arc::new(Calls::default());
    let final_tx = Arc::new(AtomicUsize::new(usize::MAX));
    let observed_tx = final_tx.clone();
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(UnwindDriver {
        calls: calls.clone(),
        unwind_at,
        active: None,
        attempts: 0,
        cutoff: None,
        tail_tx_remaining: 0,
        tail_rx_remaining: 0,
        clock: None,
        tail_probe: None,
    }));
    let mut hooks = PersistTestHooks {
        after_release_ledger: Some(Arc::new(move |_, ledger| {
            observed_tx.store(usize::from(ledger.tx_used()), Relaxed);
        })),
        ..PersistTestHooks::default()
    };
    if unwind_at == UnwindAt::WakeAdmission {
        let clock = Arc::new(WakeClock {
            origin: Instant::now(),
            elapsed_ns: AtomicU64::new(0),
            armed: AtomicBool::new(false),
            calls: calls.clone(),
        });
        hooks.clock = Some(clock.clone());
        hooks.before_publish = Some(Arc::new(move || clock.armed.store(true, Relaxed)));
    }
    if unwind_at == UnwindAt::BeforeTailMeter {
        let calls = calls.clone();
        hooks.before_publish = Some(Arc::new(move || calls.meter_armed.store(true, Relaxed)));
    }
    let writer = sup
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(20)), hooks)
        .await
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    while !calls.fired.load(Relaxed) && Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    if unwind_at == UnwindAt::ReturnedError {
        while !writer.is_in_safe_hold() && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        assert!(writer.is_in_safe_hold(), "unconfirmed disarm retains the owner");
    }
    tokio::task::spawn_blocking(move || writer.stop_and_join())
        .await
        .unwrap();
    assert!(calls.fired.load(Relaxed));
    assert_eq!(calls.begin.load(Relaxed), expected_pairs);
    assert_eq!(calls.end.load(Relaxed), expected_pairs);
    assert_eq!(final_tx.load(Relaxed), expected_tx);
    calls
}

#[tokio::test]
async fn writer_does_not_end_adapter_when_clock_panics_before_begin() {
    unwind_writer(UnwindAt::BeforeBegin, 0, 0).await;
}

#[tokio::test]
async fn writer_ends_adapter_once_when_begin_callback_unwinds() {
    let calls = unwind_writer(UnwindAt::Begin, 1, 1).await;
    assert_eq!(calls.post_output.load(Relaxed), 0);
}

#[tokio::test]
async fn writer_ends_adapter_and_meters_tail_when_wake_admission_unwinds() {
    let calls = unwind_writer(UnwindAt::WakeAdmission, 1, 2).await;
    assert_eq!(calls.post_output.load(Relaxed), 1);
}

#[tokio::test]
async fn writer_skips_post_output_when_clock_panics_before_begin() {
    let calls = unwind_writer(UnwindAt::BeforeBegin, 0, 0).await;
    assert_eq!(calls.post_output.load(Relaxed), 0);
}

#[tokio::test]
async fn writer_ends_adapter_and_meters_hook_tx_when_hook_unwinds() {
    let calls = unwind_writer(UnwindAt::PostOutput, 1, 3).await;
    assert_eq!(calls.post_output.load(Relaxed), 1);
}

#[tokio::test]
async fn writer_services_post_output_once_per_idle_release() {
    let calls = Arc::new(Calls::default());
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(UnwindDriver {
        calls: calls.clone(),
        unwind_at: UnwindAt::None,
        active: None,
        attempts: 0,
        cutoff: None,
        tail_tx_remaining: 0,
        tail_rx_remaining: 0,
        clock: None,
        tail_probe: None,
    }));
    let writer = sup
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(20)),
            PersistTestHooks::default(),
        )
        .await
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    while calls.post_output.load(Relaxed) < 2 && Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    tokio::task::spawn_blocking(move || writer.stop_and_join())
        .await
        .unwrap();
    let hooks = calls.post_output.load(Relaxed);
    assert!(hooks >= 2);
    assert_eq!(calls.begin.load(Relaxed), hooks);
    assert_eq!(calls.end.load(Relaxed), hooks);
}

#[tokio::test]
async fn writer_accounts_for_end_release_when_a_tail_usage_sample_panics() {
    for phase in [UnwindAt::BeforeTailMeter, UnwindAt::AfterTailMeter] {
        let calls = unwind_writer(phase, 1, 2).await;
        assert!(calls.meter_panicked.load(Relaxed));
        assert_eq!(calls.post_output.load(Relaxed), 1);
    }
}

#[tokio::test]
async fn writer_finalizes_and_accounts_for_a_returned_hook_error() {
    let calls = unwind_writer(UnwindAt::ReturnedError, 1, 3).await;
    assert_eq!(calls.post_output.load(Relaxed), 1);
}

struct TailProbe {
    expired: bool,
    started: AtomicBool,
    stops: OnceLock<StopRequests>,
}

#[tokio::test]
async fn writer_hook_has_no_io_after_window_two_stop_or_expired_tail() {
    let period = Duration::from_millis(20);
    for expired in [false, true] {
        let calls = Arc::new(Calls::default());
        let clock = Arc::new(WakeClock {
            origin: Instant::now(),
            elapsed_ns: AtomicU64::new(0),
            armed: AtomicBool::new(false),
            calls: calls.clone(),
        });
        let probe = Arc::new(TailProbe {
            expired,
            started: AtomicBool::new(false),
            stops: OnceLock::new(),
        });
        let sup = ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(UnwindDriver {
            calls: calls.clone(),
            unwind_at: UnwindAt::None,
            active: None,
            attempts: 0,
            cutoff: None,
            tail_tx_remaining: 0,
            tail_rx_remaining: 0,
            clock: Some(clock.clone()),
            tail_probe: Some(probe.clone()),
        }));
        let hook_probe = probe.clone();
        let hook_clock = clock.clone();
        let hooks = PersistTestHooks {
            clock: Some(clock),
            before_publish: Some(Arc::new(move || {
                if let Some(stops) = hook_probe.stops.get() {
                    if !hook_probe.started.swap(true, Relaxed) {
                        if expired {
                            hook_clock.elapsed_ns.fetch_add(period.as_nanos() as u64, Relaxed);
                        } else {
                            stops.request();
                        }
                    }
                }
            })),
            ..Default::default()
        };
        let writer = sup.start_executor_with_hooks(ExecutorConfig::for_tests(period), hooks)
            .await.unwrap();
        assert!(probe.stops.set(writer.stop_requests().clone()).is_ok());
        let deadline = Instant::now() + Duration::from_secs(2);
        while !calls.fired.load(Relaxed) && !writer.is_exited() && Instant::now() < deadline {
            tokio::task::yield_now().await;
        }
        let wakes = writer.stats().wakes.load(Relaxed);
        tokio::task::spawn_blocking(move || writer.stop_and_join()).await.unwrap();
        assert!(calls.fired.load(Relaxed), "expired tail: {expired}");
        assert_eq!(calls.end.load(Relaxed), calls.begin.load(Relaxed));
        if !expired {
            assert!(wakes >= 1);
        }
    }
}
