#![cfg(feature = "testing")]

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, HoldPassReport, JointTarget,
};
use armd::model::{ArmConfig, JointState};
use armd::rt_core::executor::{ExecutorConfig, PanicPolicy, PersistTestHooks, StartupRaceHooks};
use armd::supervisor::{OWNER_FAILED, OWNER_LEGACY, OWNER_TRANSFERRING};
use armd::transport::MockClock;
use armd::ArmSupervisor;

#[cfg(target_os = "linux")]
#[path = "../src/mock_startup_driver.rs"]
mod mock_startup_driver;

#[derive(Default)]
struct Barrier {
    entered: AtomicBool,
    open: Mutex<bool>,
    ready: Condvar,
}

impl Barrier {
    fn park(&self) {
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
    process_exit: AtomicUsize,
    exchanges: AtomicUsize,
    rt_preflights: AtomicUsize,
}

struct Driver {
    counts: Arc<Counts>,
    barrier: Option<Arc<Barrier>>,
    refuse_preflight: bool,
    energized: bool,
    restore: Option<Restore>,
    _custody: Option<std::fs::File>,
}

enum Restore {
    Match,
    Panic,
    Block(Arc<Barrier>),
    BlockEnergized(Arc<Barrier>),
}

impl armd::driver::CommissioningExt for Driver {}

impl Drop for Driver {
    fn drop(&mut self) {
        self.counts.closes.fetch_add(1, Ordering::Relaxed);
    }
}

armd::memory_rt_ext!(Driver);

impl ArmDriver for Driver {
    armd::memory_rt_ext!(accessors);

    fn commissioning_ext(&self) -> Option<&dyn armd::driver::CommissioningExt> {
        self.restore
            .as_ref()
            .map(|_| self as &dyn armd::driver::CommissioningExt)
    }

    fn reconcile_startup_timeout(
        &mut self,
        joint: usize,
        _: u32,
        check: &mut dyn FnMut() -> Result<(), ArmDriverError>,
    ) -> Result<armd::driver::StartupTimeoutOutcome, ArmDriverError> {
        use armd::driver::StartupTimeoutOutcome;
        assert_eq!(std::thread::current().name(), Some("armd-control"));
        self.counts.exchanges.fetch_add(1, Ordering::Relaxed);
        check()?;
        match self.restore.as_ref().unwrap() {
            Restore::Match => Ok(StartupTimeoutOutcome::AlreadyMatches),
            Restore::Panic => {
                // An external controller energizes the fixture after the survey.
                self.energized = true;
                panic!("injected panic inside restore exchange");
            }
            Restore::Block(barrier) | Restore::BlockEnergized(barrier) if joint == 0 => {
                self.energized = matches!(self.restore, Some(Restore::BlockEnergized(_)));
                barrier.park();
                // Model an exchange that completed despite expiring while blocked.
                Ok(StartupTimeoutOutcome::AlreadyMatches)
            }
            Restore::Block(_) | Restore::BlockEnergized(_) => panic!("another exchange started after the deadline"),
        }
    }

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            ..Default::default()
        }
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        if std::thread::current().name() == Some("armd-control") {
            self.counts.rt_preflights.fetch_add(1, Ordering::Relaxed);
        }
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

    fn begin_disable_torque_budgeted(
        &mut self,
        kind: armd::driver::DisableKind,
        _: u16,
    ) -> Result<armd::driver::TorqueProgress, ArmDriverError> {
        if kind
            == (armd::driver::DisableKind::DisableProtective {
                reason: armd::driver::DisableProtectiveReason::ProcessExit,
            })
        {
            self.counts.process_exit.fetch_add(1, Ordering::Relaxed);
        }
        self.begin_torque(false)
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
            restore: None,
            _custody: None,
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

async fn route(
    supervisor: &Arc<ArmSupervisor>,
    method: &str,
    uri: &str,
) -> axum::response::Response {
    use tower::ServiceExt;
    armd::create_router(supervisor.clone(), armd::OperatorAuth::disabled())
        .oneshot(
            axum::http::Request::builder()
                .method(method)
                .uri(uri)
                .header("content-type", "application/json")
                .body(axum::body::Body::from("{}"))
                .unwrap(),
        )
        .await
        .unwrap()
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
    assert_eq!(counts.process_exit.load(Ordering::Relaxed), 0);
}

async fn time_out_driver(refuse_preflight: bool, inspect_hung: bool) {
    let barrier = Arc::new(Barrier::default());
    #[cfg(target_os = "linux")]
    let lock_dir = tempfile::tempdir().unwrap();
    let (supervisor, counts, clock) = if inspect_hung {
        let counts = Arc::new(Counts::default());
        #[cfg(target_os = "linux")]
        let custody = Some(
            armd::rt_core::executor::StartupDeviceLock::serial_at_for_test(
                lock_dir.path(),
                "/dev/null",
            )
            .unwrap()
            .into_file(),
        );
        #[cfg(not(target_os = "linux"))]
        let custody = None;
        counts.opens.fetch_add(1, Ordering::Relaxed);
        let driver = Driver {
            counts: counts.clone(),
            barrier: Some(barrier.clone()),
            refuse_preflight,
            energized: false,
            restore: None,
            _custody: custody,
        };
        let supervisor =
            Arc::new(ArmSupervisor::new(ArmConfig::default()).with_driver(Box::new(driver)));
        (supervisor, counts, MockClock::new())
    } else {
        fixture(Some(barrier.clone()), refuse_preflight, false)
    };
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
        #[cfg(target_os = "linux")]
        assert_eq!(
            contender_open(lock_dir.path()).unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock
        );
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
    #[cfg(target_os = "linux")]
    if inspect_hung {
        contender_open(lock_dir.path()).expect("contender opens after writer closes");
    }
}

#[cfg(target_os = "linux")]
fn contender_open(directory: &std::path::Path) -> std::io::Result<()> {
    armd::rt_core::executor::StartupDeviceLock::serial_at_for_test(directory, "/dev/null")?
        .open(|| std::fs::File::open("/dev/null"))?;
    Ok(())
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
    let staged = Arc::new(Barrier::default());
    let hook_staged = staged.clone();
    hooks(&supervisor, clock, move |final_check| {
        if final_check {
            hook_staged.park();
            advancing.advance(Duration::from_secs(1));
        }
    });
    let caller = tokio::spawn(rejected(supervisor.clone(), false));
    until(|| staged.entered.load(Ordering::Acquire)).await;
    assert_eq!(supervisor.owner_mode(), OWNER_TRANSFERRING);
    assert!(supervisor.executor_handle().is_none());
    let response = route(&supervisor, "POST", "/api/v1/torque").await;
    assert_eq!(
        response.status(),
        axum::http::StatusCode::SERVICE_UNAVAILABLE
    );
    let body = axum::body::to_bytes(response.into_body(), 4096)
        .await
        .unwrap();
    assert!(String::from_utf8_lossy(&body).contains("EXECUTOR_UNAVAILABLE"));
    staged.release();
    caller.await.unwrap();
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

#[tokio::test]
async fn monitor_spawn_failure_refuses_transfer_before_writer_preflight() {
    for energized in [false, true] {
        let (supervisor, counts, _) = fixture(None, false, energized);
        let Err(error) = supervisor
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(20)),
                PersistTestHooks {
                    fail_monitor_spawn: true,
                    ..Default::default()
                },
            )
            .await
        else {
            panic!("a control writer started without a monitor");
        };
        let message = error.to_string();
        assert!(message.contains("failed to spawn armd-rt-monitor"));
        assert!(message.contains("check OS thread limits and retry"));
        assert_eq!(supervisor.owner_mode(), OWNER_LEGACY);
        assert!(supervisor.executor_handle().is_none());
        assert!(!supervisor.internal_fault_fenced());
        assert!(!supervisor.test_estop_latched());
        assert_eq!(counts.rt_preflights.load(Ordering::Relaxed), 0);
        assert_eq!(counts.closes.load(Ordering::Relaxed), 0);
        assert_no_commands(&counts);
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
    supervisor.revoke_startup_activation();
    barrier.release();
    caller.await.unwrap();
    until(|| !supervisor.has_detached_safe_hold()).await;
    assert_no_commands(&counts);
}

fn restore_fixture(restore: Restore) -> (Arc<ArmSupervisor>, Arc<Counts>) {
    let counts = Arc::new(Counts::default());
    counts.opens.store(1, Ordering::Relaxed);
    let mut config = ArmConfig::default();
    config.expected_timeout_counts = Some(vec![Some(150); config.dof]);
    let supervisor = Arc::new(ArmSupervisor::new(config).with_driver(Box::new(Driver {
        counts: counts.clone(),
        barrier: None,
        refuse_preflight: false,
        energized: false,
        restore: Some(restore),
        _custody: None,
    })));
    supervisor
        .legacy_safe_hold_control()
        .request_startup_timeout_restore();
    (supervisor, counts)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn writer_watchdog_allows_activation_wait_inside_timeout_restore_deadline() {
    let (supervisor, counts) = restore_fixture(Restore::Match);
    let barrier = Arc::new(Barrier::default());
    let activation = barrier.clone();
    hooks(&supervisor, MockClock::new(), move |final_check| {
        if !final_check {
            activation.park();
        }
    });
    let caller = {
        let supervisor = supervisor.clone();
        tokio::spawn(async move {
            supervisor
                .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
                .await
        })
    };
    until(|| barrier.entered.load(Ordering::Acquire)).await;
    // The old staging phase timed out at 590 ms. This activation wait fits
    // within the startup deadline extended by pending TIMEOUT restoration.
    tokio::time::sleep(Duration::from_secs(1)).await;
    let mode_while_waiting = supervisor.owner_mode();
    let fenced_while_waiting = supervisor.internal_fault_fenced();
    let estop_while_waiting = supervisor.test_estop_latched();
    barrier.release();
    let handle = caller.await.unwrap().expect("activate within startup deadline");
    handle.stop_and_join();
    assert_eq!(mode_while_waiting, OWNER_TRANSFERRING);
    assert!(!fenced_while_waiting);
    assert!(!estop_while_waiting);
    assert!(counts.exchanges.load(Ordering::Relaxed) > 0);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn restore_panic_keeps_custody_and_second_shutdown_signal_permits_process_exit() {
    let (supervisor, counts) = restore_fixture(Restore::Panic);
    rejected(supervisor.clone(), false).await;
    until(|| supervisor.is_detached_safe_hold_active()).await;
    assert_eq!(counts.exchanges.load(Ordering::Relaxed), 1);
    assert_eq!(counts.closes.load(Ordering::Relaxed), 0);
    assert!(supervisor
        .legacy_safe_hold_control()
        .startup_timeout_restore
        .get()
        .is_none());

    let mut signal_seen = false;
    let deadline = || Instant::now() + Duration::from_secs(1);
    assert!(!supervisor
        .request_daemon_shutdown_until(deadline(), &mut signal_seen)
        .await
        .unwrap());
    assert!(supervisor.has_detached_safe_hold());
    assert_no_commands(&counts);
    assert!(supervisor
        .request_daemon_shutdown_until(deadline(), &mut signal_seen)
        .await
        .unwrap());
    assert_eq!(
        supervisor
            .emergency_process_exit_disable_until(deadline())
            .await,
        armd::supervisor::PanicDisableOutcome::Confirmed,
    );
    assert_eq!(counts.disable.load(Ordering::Relaxed), 1);
    assert_eq!(counts.process_exit.load(Ordering::Relaxed), 1);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn blocked_restore_returning_after_deadline_does_not_start_another_exchange() {
    let barrier = Arc::new(Barrier::default());
    let (supervisor, counts) = restore_fixture(Restore::Block(barrier.clone()));
    let clock = MockClock::new();
    hooks(&supervisor, clock.clone(), |_| {
        panic!("expired restore activated")
    });
    let caller = tokio::spawn(rejected(supervisor.clone(), false));
    until(|| barrier.entered.load(Ordering::Acquire)).await;
    clock.advance(Duration::from_secs(5));
    barrier.release();
    caller.await.unwrap();
    until(|| counts.closes.load(Ordering::Relaxed) == 1).await;
    assert_eq!(counts.exchanges.load(Ordering::Relaxed), 1);
    assert_no_commands(&counts);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn writer_watchdog_fences_blocked_commissioning_and_keeps_driver_custody() {
    use armd::rt_core::executor::STARTUP_RESTORE_BUDGET;

    let barrier = Arc::new(Barrier::default());
    let (supervisor, counts) = restore_fixture(Restore::BlockEnergized(barrier.clone()));
    let caller = {
        let supervisor = supervisor.clone();
        tokio::spawn(async move {
            supervisor
                .start_executor_with_hooks(
                    ExecutorConfig::for_tests(Duration::from_millis(20)),
                    PersistTestHooks {
                        // Give the real watchdog time to diagnose the blocked
                        // restore before the caller's startup deadline fires.
                        panic_disable_timeout: Some(Duration::from_secs(3)),
                        ..Default::default()
                    },
                )
                .await
        })
    };
    until(|| barrier.entered.load(Ordering::Acquire)).await;
    let observation = tokio::time::timeout(STARTUP_RESTORE_BUDGET + Duration::from_secs(2), async {
        loop {
            let axum::Json(status) =
                armd::api::rest::get_owner_status(axum::extract::State(supervisor.clone())).await;
            if status.writer_hung {
                return status;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await;
    let fenced_while_blocked = supervisor.internal_fault_fenced();
    let estop_while_blocked = supervisor.test_estop_latched();
    let caller_waiting = !caller.is_finished();
    barrier.release();
    let status = observation.expect("watchdog reports the blocked commissioning exchange");
    assert_eq!(status.effective_owner, "transferring");
    assert!(status.hold_unconfirmed);
    assert!(fenced_while_blocked);
    assert!(estop_while_blocked);
    assert!(caller_waiting);

    assert!(caller.await.unwrap().is_err());
    until(|| supervisor.is_detached_safe_hold_active()).await;
    assert_eq!(counts.exchanges.load(Ordering::Relaxed), 1);
    assert_eq!(counts.closes.load(Ordering::Relaxed), 0);
    assert_no_commands(&counts);
    assert_eq!(
        supervisor
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(1))
            .await,
        armd::supervisor::PanicDisableOutcome::Confirmed,
    );
    assert_eq!(counts.disable.load(Ordering::Relaxed), 1);
    assert_eq!(counts.process_exit.load(Ordering::Relaxed), 1);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn owner_failed_allows_the_urgent_handshake_and_latch_but_fences_torque() {
    use axum::http::StatusCode;
    let (supervisor, counts, _) = fixture(None, false, true);
    rejected(supervisor.clone(), true).await;
    until(|| supervisor.is_detached_safe_hold_active()).await;
    // An incomplete handshake reaches Axum's extractor and fails there.
    assert_eq!(
        route(&supervisor, "GET", "/api/v1/ws").await.status(),
        StatusCode::BAD_REQUEST
    );
    assert_eq!(
        route(&supervisor, "POST", "/api/v1/torque").await.status(),
        StatusCode::SERVICE_UNAVAILABLE
    );
    let before = supervisor.estop_state.snapshot().0;
    let _ = route(&supervisor, "POST", "/api/v1/safety/e_stop").await;
    assert_eq!(supervisor.estop_state.snapshot(), (before + 1, true));
    assert_no_commands(&counts);
    let outcome = supervisor
        .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(1))
        .await;
    assert_eq!(outcome, armd::supervisor::PanicDisableOutcome::Confirmed);
}

#[test]
fn damiao_identity_exchange_returning_late_cannot_start_the_next_register_read() {
    use armd::protocol::damiao;
    use armd::transport::{CanFrame, CanTransport, TransportError};

    #[derive(Default)]
    struct Wire {
        cutoff: Option<Instant>,
        frames: Vec<CanFrame>,
    }

    struct Bus(Arc<Mutex<Wire>>);

    impl CanTransport for Bus {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let mut wire = self.0.lock().unwrap();
            if let Some(cutoff) = wire.cutoff {
                let first_register = damiao::build_read_register_frame(1, damiao::RID_ESC_ID);
                if frame.id == first_register.id && frame.data[2] == first_register.data[2] {
                    wire.frames.push(*frame);
                    if wire.frames.len() == 1 {
                        std::thread::sleep(
                            cutoff.saturating_duration_since(Instant::now())
                                + Duration::from_millis(5),
                        );
                    }
                }
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            Err(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
    }

    let config = ArmConfig::rebot_dm();
    let wire = Arc::new(Mutex::new(Wire::default()));
    let driver = armd::driver::DamiaoArmDriver::new(
        Bus(wire.clone()),
        (1..=config.dof as u16).collect(),
        config.expected_timeout_counts.clone().unwrap(),
    )
    .unwrap()
    .with_tx_budget(armd::driver::TxBudget {
        max_frames: 32,
        max_duration: Duration::from_secs(2),
        ..Default::default()
    });
    let supervisor = ArmSupervisor::new(config).with_driver(Box::new(driver));
    let status = supervisor.legacy_safe_hold_control();
    status.request_startup_timeout_restore();
    let cutoff = Instant::now() + Duration::from_millis(100);
    wire.lock().unwrap().cutoff = Some(cutoff);
    supervisor.run_legacy_startup_restore(cutoff);
    let mut wire = wire.lock().unwrap();
    wire.cutoff = None;
    assert_eq!(
        wire.frames.as_slice(),
        &[armd::protocol::damiao::build_read_register_frame(
            1,
            armd::protocol::damiao::RID_ESC_ID,
        )]
    );
    let report = status.startup_timeout_restore.get().unwrap();
    assert_eq!(report.failed.len(), 1, "{report:?}");
    assert!(!report.disarmed_confirmed);
}

const K92: &str =
    include_str!("../kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop");

fn k92_launcher() -> &'static str {
    let start = K92.find("launch_armd() {").unwrap();
    let end = K92.find("\nstart() {").unwrap();
    &K92[start..end]
}

#[test]
fn k92_replaces_inherited_config_off_in_the_armd_process() {
    let dir = tempfile::tempdir().unwrap();
    let config = dir.path().join("saved.json");
    let log = dir.path().join("armd.log");
    std::fs::write(&config, r#"{"arm":{"armd_owner":"legacy"}}"#).unwrap();
    let script = format!(
        r#"
start-stop-daemon() {{
    while [ "$1" != -a ]; do shift; done
    shift
    launcher=$1
    shift 2
    "$launcher" "$@"
}}
{}
launch_armd --follower rebot-dm --port 0 --log-dir off --blackbox-dir off --episodes-dir off
"#,
        k92_launcher()
    );
    let status = std::process::Command::new("bash")
        .args(["-c", &script])
        .env("DAEMON", env!("CARGO_BIN_EXE_armd"))
        .env("LOGFILE", &log)
        .env("CONFIG_JSON", &config)
        .env("ARMD_APP_CONFIG", "off")
        .env_remove("ARMD_RT_OWNER")
        .env("ARMD_BIND_HOST", "invalid-before-bind")
        .env("RUST_LOG", "info")
        .status()
        .unwrap();
    assert!(!status.success());
    let log = std::fs::read_to_string(log).unwrap();
    assert!(
        log.contains("effective=executor reason=explicit_config"),
        "{log}"
    );
    assert!(log.contains("Invalid ARMD_BIND_HOST"), "{log}");
}

#[cfg(target_os = "linux")]
mod daemon_socket_tests {
    use super::*;
    use armd::model::RestingPosePolicy;
    use std::fs::{self, File};
    use std::path::Path;
    use std::process::{Child, Command, ExitStatus};

    struct Daemon(Child);

    impl Drop for Daemon {
        fn drop(&mut self) {
            if self.0.try_wait().ok().flatten().is_none() {
                let _ = self.0.kill();
                let _ = self.0.wait();
            }
        }
    }

    fn spawn_held_daemon(dir: &Path, refuse: bool, profile: Option<&Path>) -> Daemon {
        let log = File::create(dir.join("armd.log")).unwrap();
        if refuse {
            fs::write(dir.join("refuse"), "").unwrap();
        }
        let mut command = Command::new(env!("CARGO_BIN_EXE_armd"));
        if let Some(profile) = profile {
            command.arg("--config").arg(profile);
        }
        let child = command
            .args([
                "--follower",
                "mock",
                "--port",
                "0",
                "--log-dir",
                "off",
                "--blackbox-dir",
                "off",
                "--episodes-dir",
                "off",
                "--owner",
                "executor",
            ])
            .env("ARMD_MOCK_TEST_STARTUP_DIR", dir)
            .env_remove("ARMD_MOCK_TEST_OWNER_MODE")
            .env("ARMD_APP_CONFIG", "off")
            .env("ARMD_BIND_HOST", "127.0.0.1")
            .env("RUST_LOG", "info")
            .stdout(log.try_clone().unwrap())
            .stderr(log)
            .spawn()
            .unwrap();
        Daemon(child)
    }

    fn wait_for(dir: &Path, check: impl Fn() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(8);
        while !check() {
            assert!(Instant::now() < deadline, "daemon log: {}", log(dir));
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    fn log(dir: &Path) -> String {
        fs::read_to_string(dir.join("armd.log")).unwrap_or_default()
    }

    fn wait_exit(dir: &Path, daemon: &mut Daemon) -> ExitStatus {
        let deadline = Instant::now() + Duration::from_secs(8);
        loop {
            if let Some(status) = daemon.0.try_wait().unwrap() {
                return status;
            }
            assert!(
                Instant::now() < deadline,
                "daemon stayed alive: {}",
                log(dir)
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn real_sigterm_during_startup_revokes_activation() {
        let dir = tempfile::tempdir().unwrap();
        let mut daemon = spawn_held_daemon(dir.path(), false, None);
        wait_for(dir.path(), || dir.path().join("entered").exists());
        // SAFETY: the unreaped child owns this PID.
        assert_eq!(
            unsafe { libc::kill(daemon.0.id() as i32, libc::SIGTERM) },
            0
        );
        wait_for(dir.path(), || {
            log(dir.path()).contains("activation revoked")
        });
        fs::write(dir.path().join("release"), "").unwrap();
        let status = wait_exit(dir.path(), &mut daemon);
        use std::os::unix::process::ExitStatusExt;
        assert_eq!(status.signal(), None, "{}", log(dir.path()));
        assert!(
            !log(dir.path()).contains("RT executor owns ArmCore"),
            "{}",
            log(dir.path())
        );
    }

    #[tokio::test]
    async fn second_sigterm_disables_detached_safe_hold_once_with_process_exit() {
        let dir = tempfile::tempdir().unwrap();
        let disables = dir.path().join("disables");
        File::create(&disables).unwrap();
        let mut config = ArmConfig::default();
        config.resting_pose = Some(RestingPosePolicy {
            positions: Some(vec![0.0; config.dof]),
            position_tolerances: vec![0.1; config.dof],
            max_total_deviation: 0.6,
            max_velocity: 0.5,
            joint_max_velocities: vec![],
            support_torque_limits: vec![],
            support_load_limits: vec![],
            feedback_max_age_ms: 100,
        });
        config.validate().unwrap();
        let profile = dir.path().join("profile.json");
        fs::write(&profile, serde_json::to_vec(&config).unwrap()).unwrap();
        let mut daemon = spawn_held_daemon(dir.path(), true, Some(&profile));
        let listening = "armd API server listening on ";
        wait_for(dir.path(), || log(dir.path()).contains(listening));
        assert!(dir.path().join("entered").exists());
        fs::write(dir.path().join("release"), "").unwrap();

        let daemon_log = log(dir.path());
        let (_, base_url) = daemon_log.split_once(listening).unwrap();
        let base_url = base_url.lines().next().unwrap().trim();
        let url = format!("{base_url}/api/v1/owner/status");
        let client = reqwest::Client::builder()
            .no_proxy()
            .timeout(Duration::from_secs(1))
            .build()
            .unwrap();
        let owner_status = || async {
            client
                .get(&url)
                .send()
                .await
                .unwrap()
                .error_for_status()
                .unwrap()
                .json::<serde_json::Value>()
                .await
                .unwrap()
        };
        let deadline = Instant::now() + Duration::from_secs(8);
        loop {
            let status = owner_status().await;
            if status["safe_hold_state"] == "active" {
                assert_eq!(status["owner_state"], "failed");
                assert_eq!(status["detached_safe_hold"], true);
                break;
            }
            assert!(Instant::now() < deadline, "{status}: {}", log(dir.path()));
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(fs::read_to_string(&disables).unwrap(), "");

        let pid = daemon.0.id() as i32;
        let term = || {
            // SAFETY: this unreaped child owns the PID.
            assert_eq!(unsafe { libc::kill(pid, libc::SIGTERM) }, 0);
        };
        term();
        wait_for(dir.path(), || log(dir.path()).contains("arm stays held"));
        let status = owner_status().await;
        assert_eq!(status["owner_state"], "failed");
        assert_eq!(status["detached_safe_hold"], true);
        assert_eq!(status["safe_hold_state"], "active");
        assert!(daemon.0.try_wait().unwrap().is_none());
        assert_eq!(fs::read_to_string(&disables).unwrap(), "");

        let fixture_pose = mock_startup_driver::MockStartupDriver::open(&disables, config.dof)
            .unwrap()
            .with_energized_start()
            .read_joint_states()
            .unwrap();
        let rest = config.resting_positions()[0];
        let tolerance = config.resting_pose.as_ref().unwrap().position_tolerances[0];
        let position = fixture_pose[0].position;
        assert!(
            (position - rest).abs() > tolerance,
            "fixture joint 1 at {position} rad must be outside {rest} ± {tolerance} rad"
        );

        term();
        let status = wait_exit(dir.path(), &mut daemon);
        assert_eq!(status.code(), Some(1), "{}", log(dir.path()));
        assert_eq!(
            fs::read_to_string(&disables).unwrap(),
            "DisableProtective { reason: ProcessExit }\n",
            "{}",
            log(dir.path()),
        );
    }

    #[test]
    fn late_disarmed_daemon_exits_and_k92_restart_starts_a_new_owner() {
        let dir = tempfile::tempdir().unwrap();
        let mut daemon = spawn_held_daemon(dir.path(), true, None);
        let pidfile = dir.path().join("armd.pid");
        fs::write(&pidfile, daemon.0.id().to_string()).unwrap();
        wait_for(dir.path(), || {
            log(dir.path()).contains("armd API server listening")
        });
        assert!(dir.path().join("entered").exists());
        assert!(daemon.0.try_wait().unwrap().is_none());
        fs::write(dir.path().join("release"), "").unwrap();
        assert!(
            wait_exit(dir.path(), &mut daemon).success(),
            "{}",
            log(dir.path())
        );
        assert!(log(dir.path()).contains("Startup writer closed the confirmed-disarmed transport"));

        let start =
            &K92[K92.find("\nstart() {").unwrap()..K92.find("\n# Stop only the video").unwrap()];
        let stop = &K92[K92.find("\nstop() {").unwrap()..K92.find("\nstatus() {").unwrap()];
        let restart = K92
            .lines()
            .find(|line| line.trim_start().starts_with("restart) lock"))
            .unwrap();
        let script = format!(
            r#"
start-stop-daemon() {{
    while [ "$1" != -a ]; do shift; done
    shift
    launcher=$1
    shift 2
    "$launcher" "$@" &
    echo "$!" > "$PIDFILE"
}}
lock() {{ :; }}
pidof() {{ return 1; }}
start_wifi() {{ :; }}
stop_companions() {{ :; }}
stop_video() {{ :; }}
start_vision() {{ :; }}
apply_rt_priorities() {{ :; }}
register_active_app() {{ :; }}
cleanup() {{
    if [ -r "$PIDFILE" ]; then
        child=$(cat "$PIDFILE")
        kill -TERM "$child" 2>/dev/null || true
    fi
}}
trap cleanup EXIT
{launcher}
{start}
{stop}
case restart in
{restart}
esac
"#,
            launcher = k92_launcher()
        );
        let restart_log = dir.path().join("restart.log");
        let status = Command::new("bash")
            .args(["-c", &script])
            .env("NAME", "test-armd")
            .env("DAEMON", env!("CARGO_BIN_EXE_armd"))
            .env("PIDFILE", pidfile)
            .env("LOGFILE", &restart_log)
            .env("CONFIG_JSON", dir.path().join("config.json"))
            .env("PROFILE", dir.path().join("no-profile"))
            .env("FOLLOWER_MODEL", "mock")
            .env("FOLLOWER_PORT", "/dev/null")
            .env("PORT", "0")
            .env("PERSIST_LOG_DIR", dir.path().join("logs"))
            .env("BLACKBOX_DIR", dir.path().join("blackbox"))
            .env("EPISODES_DIR", dir.path().join("episodes"))
            .env("ARMD_RT_OWNER", "executor")
            .env("ARMD_BIND_HOST", "127.0.0.1")
            .env("RUST_LOG", "info")
            .env_remove("ARMD_MOCK_TEST_STARTUP_DIR")
            .env_remove("ARMD_MOCK_TEST_OWNER_MODE")
            .status()
            .unwrap();
        let restarted = fs::read_to_string(restart_log).unwrap_or_default();
        assert!(status.success(), "{status}: {restarted}");
        assert!(
            restarted.contains("RT executor owns ArmCore"),
            "{restarted}"
        );
        assert!(
            restarted.contains("armd API server listening"),
            "{restarted}"
        );
    }
}
