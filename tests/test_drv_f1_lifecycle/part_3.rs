
/// Blocker 3B regression (outer-unwind fault injection):
/// Panics in BOTH executor startup setup (before `init_res`) AND release-tail work (after
/// `diag_tx.push` and tail allocation accounting) must be caught by the outer unwind boundary
/// while retaining sole driver ownership in SAFE-HOLD (never dropping an energized driver).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn drv_f1_blocker3_executor_outer_unwind_startup_setup_and_release_tail_retains_driver() {
    // Part A: Panic in executor startup setup (outside `init_res`).
    {
        let (sup, bus, dropped) =
            make_watched_energized_sup([0.30, -0.20, 0.40, 0.10, -0.10, 0.05, 0.0]);
        sup.set_lease_enabled(false).await;
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        bus.with(|s| s.tx_log.clear());

        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
        cfg.panic_policy = PanicPolicy::StopExecutor;
        let res = sup
            .start_executor_with_hooks(
                cfg,
                PersistTestHooks {
                    panic_in_startup_setup: true,
                    ..Default::default()
                },
            )
            .await;
        assert!(res.is_err(), "startup setup panic must fail start_executor");
        assert!(
            sup.has_detached_safe_hold(),
            "startup setup panic with energized driver must publish DetachedSafeHold"
        );
        wait_until_async(
            Duration::from_secs(2),
            "startup setup outer unwind entered SAFE-HOLD",
            || {
                sup.is_detached_safe_hold_active()
                    && sup.active_safe_hold_control().hold_tx_count() >= 1
            },
        )
        .await;
        assert!(
            !dropped.load(Ordering::Acquire),
            "startup setup outer unwind MUST NOT drop an energized driver"
        );
        let disables = bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count()
        });
        assert_eq!(disables, 0);

        let outcome = sup
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
            .await;
        assert_eq!(outcome, PanicDisableOutcome::Confirmed);
        wait_until_async(Duration::from_secs(2), "driver dropped after ProcessExit", || {
            dropped.load(Ordering::Acquire)
        })
        .await;
    }

    // Part B: Panic in executor release-tail work (after `diag_tx.push` and tail alloc accounting).
    {
        let (sup, bus, dropped) =
            make_watched_energized_sup([0.25, -0.35, 0.30, 0.15, -0.05, 0.20, 0.0]);
        sup.set_lease_enabled(false).await;
        let tail_panic = Arc::new(AtomicBool::new(false));

        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
        cfg.panic_policy = PanicPolicy::StopExecutor;
        let handle = sup
            .start_executor_with_hooks(
                cfg,
                PersistTestHooks {
                    panic_in_release_tail_once: Some(Arc::clone(&tail_panic)),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        arm_executor(&handle).await;
        wait_until_async(Duration::from_secs(2), "executor running before tail panic", || {
            handle.stats().steps.load(Ordering::Relaxed) >= 3
        })
        .await;

        bus.with(|s| s.tx_log.clear());
        tail_panic.store(true, Ordering::Release);

        wait_until_async(
            Duration::from_secs(2),
            "release-tail outer unwind entered SAFE-HOLD",
            || {
                handle.is_in_safe_hold()
                    && handle.safe_hold_control().ticks() >= 2
                    && handle.safe_hold_control().hold_tx_count() >= 1
            },
        )
        .await;
        assert_eq!(
            handle.safe_hold_control().reason(),
            SafeHoldReason::ControlPanic
        );
        assert!(
            !dropped.load(Ordering::Acquire),
            "release-tail outer unwind MUST NOT drop an energized driver"
        );
        let disables = bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count()
        });
        assert_eq!(disables, 0);

        let outcome = sup
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
            .await;
        assert_eq!(outcome, PanicDisableOutcome::Confirmed);
        wait_until_async(Duration::from_secs(2), "driver dropped after ProcessExit", || {
            dropped.load(Ordering::Acquire)
        })
        .await;
    }

    // Part C: Panicking `ExecutorClock::now` and `ExecutorClock::sleep` during energized SAFE-HOLD
    // must NOT unwind out of SAFE-HOLD or drop the energized driver.
    {
        struct PanickingSafeHoldClock {
            origin: Instant,
            panic_now: Arc<AtomicBool>,
            panic_sleep: Arc<AtomicBool>,
            now_panics: Arc<AtomicUsize>,
            sleep_panics: Arc<AtomicUsize>,
        }
        impl armd::rt_core::executor::ExecutorClock for PanickingSafeHoldClock {
            fn now(&self) -> Instant {
                if self.panic_now.load(Ordering::Acquire)
                    && self.now_panics.fetch_add(1, Ordering::AcqRel) < 4
                {
                    panic!("injected ExecutorClock::now panic inside SAFE-HOLD");
                }
                Instant::now()
            }
            fn now_ns(&self) -> u64 {
                self.origin.elapsed().as_nanos().min(u128::from(u64::MAX)) as u64
            }
            fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
                let cur = self.now_ns();
                if cur >= target_ns || stop.load(Ordering::Acquire) {
                    return false;
                }
                thread::park_timeout(Duration::from_nanos(target_ns - cur));
                true
            }
            fn sleep(&self, dur: Duration, stop: &AtomicBool) {
                if self.panic_sleep.load(Ordering::Acquire)
                    && self.sleep_panics.fetch_add(1, Ordering::AcqRel) < 4
                {
                    panic!("injected ExecutorClock::sleep panic inside SAFE-HOLD");
                }
                if !stop.load(Ordering::Acquire) {
                    thread::park_timeout(dur);
                }
            }
        }

        let (sup, bus, dropped) =
            make_watched_energized_sup([0.15, -0.20, 0.35, 0.10, -0.10, 0.05, 0.0]);
        sup.set_lease_enabled(false).await;
        let panic_now = Arc::new(AtomicBool::new(false));
        let panic_sleep = Arc::new(AtomicBool::new(false));
        let now_panics = Arc::new(AtomicUsize::new(0));
        let sleep_panics = Arc::new(AtomicUsize::new(0));
        let clock = Arc::new(PanickingSafeHoldClock {
            origin: Instant::now(),
            panic_now: Arc::clone(&panic_now),
            panic_sleep: Arc::clone(&panic_sleep),
            now_panics: Arc::clone(&now_panics),
            sleep_panics: Arc::clone(&sleep_panics),
        });
        let tail_panic = Arc::new(AtomicBool::new(false));

        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
        cfg.panic_policy = PanicPolicy::StopExecutor;
        let handle = sup
            .start_executor_with_hooks(
                cfg,
                PersistTestHooks {
                    clock: Some(clock),
                    panic_in_release_tail_once: Some(Arc::clone(&tail_panic)),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        arm_executor(&handle).await;
        wait_until_async(Duration::from_secs(2), "executor running before SAFE-HOLD clock panic", || {
            handle.stats().steps.load(Ordering::Relaxed) >= 3
        })
        .await;

        bus.with(|s| s.tx_log.clear());
        panic_now.store(true, Ordering::Release);
        panic_sleep.store(true, Ordering::Release);
        tail_panic.store(true, Ordering::Release);

        wait_until_async(
            Duration::from_secs(2),
            "SAFE-HOLD survived injected clock/sleep panics and kept holding",
            || {
                handle.is_in_safe_hold()
                    && now_panics.load(Ordering::Acquire) >= 2
                    && sleep_panics.load(Ordering::Acquire) >= 2
                    && handle.safe_hold_control().ticks() >= 3
                    && handle.safe_hold_control().hold_tx_count() >= 1
            },
        )
        .await;
        assert!(
            !dropped.load(Ordering::Acquire),
            "clock/sleep panic inside SAFE-HOLD MUST NOT drop an energized driver"
        );
        let disables = bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count()
        });
        assert_eq!(disables, 0);

        let outcome = sup
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
            .await;
        assert_eq!(outcome, PanicDisableOutcome::Confirmed);
        wait_until_async(Duration::from_secs(2), "driver dropped after ProcessExit", || {
            dropped.load(Ordering::Acquire)
        })
        .await;
    }
}

/// Blocker 3C regression (writer-transition fault injection):
/// During `start_executor` ownership transfer/extraction:
/// 1. `active_writer_endpoint()` is `WriterEndpoint::Transferring` (never `Legacy`).
/// 2. Direct `attempt_legacy_panic_disable()` against the detached shell NEVER returns `NoDriver`.
/// 3. Concurrent `emergency_process_exit_disable_until()` waits across `Transferring` and routes
///    to the authoritative writer to confirm physical disable across all 7 motors.
/// The physical arm is already energized at startup, so the final writer is SAFE-HOLD.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn drv_f1_blocker3_process_exit_writer_transition_never_selects_legacy_or_returns_no_driver() {
    let (sup, bus, _dropped) =
        make_watched_energized_sup([0.40, -0.20, 0.30, 0.10, -0.10, 0.15, 0.0]);
    sup.set_lease_enabled(false).await;
    bus.with(|state| {
        for motor in &mut state.motors {
            motor.enabled = true;
        }
    });

    let pause_gate = Arc::new((AtomicBool::new(false), Mutex::new(false), Condvar::new()));
    let sup_start = Arc::clone(&sup);
    let gate_start = Arc::clone(&pause_gate);
    let start_task = tokio::spawn(async move {
        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
        cfg.panic_policy = PanicPolicy::StopExecutor;
        sup_start
            .start_executor_with_hooks(
                cfg,
                PersistTestHooks {
                    pause_in_startup_init: Some(gate_start),
                    ..Default::default()
                },
            )
            .await
    });

    // Wait until `core` has been extracted into `armd-control` (detached shell in `sup.inner`).
    wait_until_async(Duration::from_secs(2), "paused inside startup init", || {
        pause_gate.0.load(Ordering::Acquire)
    })
    .await;

    assert!(
        matches!(
            sup.active_writer_endpoint(),
            armd::supervisor::WriterEndpoint::Transferring
        ),
        "active_writer_endpoint must be Transferring during extraction, not Legacy"
    );

    // Launch ProcessExit concurrently while transfer is in progress.
    let sup_pe = Arc::clone(&sup);
    let pe_task = tokio::spawn(async move {
        sup_pe
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(3))
            .await
    });
    tokio::time::sleep(Duration::from_millis(25)).await;
    assert!(
        !pe_task.is_finished(),
        "ProcessExit must wait across Transferring rather than returning NoDriver from the detached shell"
    );

    // The startup survey retains the energized writer in SAFE-HOLD; ProcessExit routes there.
    {
        let mut open = pause_gate.1.lock().unwrap();
        *open = true;
        pause_gate.2.notify_all();
    }
    let start_res = start_task.await.unwrap();
    assert!(start_res.is_err(), "an energized startup transfer must refuse readiness");
    assert_eq!(
        sup.active_safe_hold_control().reason(),
        SafeHoldReason::StartupEnergized
    );

    let outcome = pe_task.await.unwrap();
    assert_eq!(
        outcome,
        PanicDisableOutcome::Confirmed,
        "ProcessExit across writer transition must confirm physical disarm"
    );
    assert!(
        bus.with(|s| s.motors.iter().all(|m| !m.enabled)),
        "all 7 motors must be physically disabled"
    );

    // Direct legacy panic-disable against the now-detached shell must NEVER return NoDriver.
    sup.authorize_process_exit_for_test();
    let direct_detached = sup.attempt_legacy_panic_disable(Duration::from_millis(80));
    assert!(
        !matches!(direct_detached, PanicDisableOutcome::NoDriver),
        "attempt_legacy_panic_disable must NEVER return NoDriver from a detached shell; got {direct_detached:?}"
    );
}
