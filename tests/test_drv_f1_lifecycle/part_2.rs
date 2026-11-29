
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn review_blockers_b3_b7_b8_b10_enforced() {
    let raised = [0.40, -0.30, 0.50, 0.20, -0.20, 0.10, -1.20];

    // B3: Replacing an energized Legacy driver must fail BEFORE any incoming-driver I/O.
    // B7: Unauthorized `attempt_legacy_panic_disable` must be rejected with zero CMD_DISABLE frames.
    {
        let (sup, bus) = make_energized_dm_supervisor(raised, None, false);
        sup.set_lease_enabled(false).await;
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        bus.with(|s| s.tx_log.clear());

        let incoming_bus = FakeBus::new(&dm_limits(), raised, None);
        let incoming_drv = DamiaoArmDriver::new_without_timeout_check(incoming_bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        let err = sup
            .try_set_driver(Box::new(incoming_drv))
            .await
            .expect_err("energized predecessor must reject try_set_driver");
        assert!(
            format!("{err:?}").contains("DRIVER_ENERGIZED"),
            "expected DRIVER_ENERGIZED, got {err:?}"
        );
        assert!(
            incoming_bus.with(|s| s.tx_log.is_empty()),
            "rejected try_set_driver must perform zero incoming-driver I/O"
        );

        let sup_unauth = sup.clone();
        let unauth = tokio::task::spawn_blocking(move || {
            sup_unauth.attempt_legacy_panic_disable(Duration::from_millis(100))
        })
        .await
        .unwrap();
        assert!(
            matches!(unauth, PanicDisableOutcome::Failed(_)),
            "unauthorized attempt_legacy_panic_disable must fail closed, got {unauth:?}"
        );
        assert!(
            !bus.with(|s| s.tx_log.iter().any(|f| f.data == damiao::CMD_DISABLE)),
            "unauthorized attempt_legacy_panic_disable must emit zero CMD_DISABLE frames"
        );
        assert!(bus.with(|s| s.motors.iter().all(|m| m.enabled)));
        let outcome = sup
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
            .await;
        assert_eq!(outcome, PanicDisableOutcome::Confirmed);
    }

    // B8: SAFE-HOLD thermal disable must NOT mark confirmed on Unconfirmed/Err and must retry.
    {
        use armd::driver::{DisableKind, TorqueOutcome, TorqueProgress};
        use armd::rt_core::safe_hold::{SafeHoldBuffers, SafeHoldControl};
        use std::sync::atomic::AtomicUsize;

        struct UnconfirmedThermalDriver {
            begin_calls: Arc<AtomicUsize>,
            confirm_on_call: usize,
        }
        impl ArmDriver for UnconfirmedThermalDriver {
            fn capabilities(&self) -> DriverCapabilities {
                DriverCapabilities {
                    velocity_feedback: true,
                    torque_feedback: true,
                    temperature_feedback: true,
                    torque_feedforward: false,
                    enable_feedback: true,
                    load_feedback: false,
                }
            }
            fn enable_state(&self) -> EnableState {
                if self.begin_calls.load(Ordering::Acquire) >= self.confirm_on_call {
                    EnableState::Disabled
                } else {
                    EnableState::Enabled
                }
            }
            fn is_feedback_valid(&self) -> bool { true }
            fn feedback_all_within(&self, _dof: usize, _max_age: Duration) -> bool { true }
            fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
                out.clear();
                out.resize(7, Some(Duration::from_millis(5)));
            }
            fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> {
                Ok(vec![
                    armd::model::JointState { position: 0.2, temperature: 95.0, ..Default::default() };
                    7
                ])
            }
            fn read_joint_states_safe_hold(
                &mut self,
                out: &mut Vec<armd::model::JointState>,
                _deadline: Instant,
                _max_rx_frames: u16,
            ) -> Result<(u16, bool), ArmDriverError> {
                out.clear();
                out.resize(
                    7,
                    armd::model::JointState { position: 0.2, temperature: 95.0, ..Default::default() },
                );
                Ok((7, false))
            }
            fn write_joint_targets(&mut self, _targets: &[armd::driver::JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
            fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> { Ok(()) }
            fn begin_disable_torque_budgeted(
                &mut self,
                _kind: DisableKind,
                _max_rx_frames: u16,
            ) -> Result<TorqueProgress, ArmDriverError> {
                let n = self.begin_calls.fetch_add(1, Ordering::AcqRel) + 1;
                if n == 1 {
                    Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
                } else {
                    Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
                }
            }
        }

        let calls = Arc::new(AtomicUsize::new(0));
        let mut drv = UnconfirmedThermalDriver {
            begin_calls: Arc::clone(&calls),
            confirm_on_call: 2,
        };
        let mut bufs = SafeHoldBuffers::from_config(&ArmConfig::rebot_dm(), Duration::from_millis(20));
        let ctrl = SafeHoldControl::new();
        let mut now = Instant::now;
        bufs.step_driver(&mut drv, &ctrl, Instant::now() + Duration::from_millis(20), &mut now);
        assert!(ctrl.thermal_tripped());
        assert!(
            !ctrl.thermal_disable_confirmed(),
            "Unconfirmed thermal disable must NOT mark thermal_disable_confirmed"
        );
        bufs.step_driver(&mut drv, &ctrl, Instant::now() + Duration::from_millis(20), &mut now);
        assert_eq!(calls.load(Ordering::Acquire), 2, "SAFE-HOLD must retry unconfirmed thermal disable");
        assert!(ctrl.thermal_disable_confirmed());
    }
}

/// Blocker 1 regression:
/// 1. Ordinary `is_hardware_disarmed_confirmed()` on Damiao must NOT accept cached pre-enable
///    `motor_status == 0`; it requires causal per-axis disabled feedback after the last `CMD_ENABLE`.
/// 2. `ProcessExit` on Damiao must require causal post-disable `state == 0` feedback per axis;
///    when `FakeBus` accepts `CMD_DISABLE` TX but withholds disabled feedback, `ProcessExit`
///    returns `Unconfirmed` and retains the energized driver in SAFE-HOLD (NEVER drops it).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn drv_f1_blocker1_process_exit_requires_causal_disarm_proof_and_retains_driver() {
    // Part A: Ordinary disarm predicate rejects cached pre-enable status == 0 after CMD_ENABLE TX.
    {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::new(&limits, [0.0; 7], Some(clock.clone()));
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap();
        bus.with(|s| s.push_all_feedback());
        let _ = drv.read_joint_states().unwrap();
        assert!(
            drv.is_hardware_disarmed_confirmed(),
            "fresh cold-boot state==0 on all axes should confirm disarmed"
        );

        // Stop immediate replies, dispatch CMD_ENABLE on the wire, then abort enable so
        // `is_enabled == false`, `torque_transition_pending() == false`, and cached
        // `motor_status` is STILL `[0; 7]` and fresh (< 500 ms).
        bus.with(|s| s.immediate_replies = false);
        let _ = drv.begin_torque_budgeted(true, 64).unwrap();
        for _ in 0..8 {
            clock.advance(Duration::from_millis(2));
            let _ = drv.poll_torque_budgeted(clock.now() + Duration::from_millis(5), 64);
        }
        let enable_tx = bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_ENABLE)
                .count()
        });
        assert!(enable_tx > 0, "expected at least one CMD_ENABLE frame on the wire");
        drv.abort_enable();
        assert_eq!(drv.enable_state(), EnableState::Disabled);
        assert!(drv.is_feedback_valid());
        assert!(!drv.torque_transition_pending());
        assert!(
            !drv.is_hardware_disarmed_confirmed(),
            "cached pre-enable state==0 must NOT confirm disarmed after CMD_ENABLE TX"
        );

        // Fresh post-enable state==0 feedback on all 7 axes restores causal disarm proof.
        clock.advance(Duration::from_millis(5));
        bus.with(|s| {
            for m in &mut s.motors {
                m.enabled = false;
            }
            s.push_all_feedback();
        });
        let _ = drv.read_joint_states().unwrap();
        assert!(
            drv.is_hardware_disarmed_confirmed(),
            "fresh post-enable state==0 on all axes should confirm disarmed"
        );

        // Pre-TX disabled frame arriving during pre-TX checks (stamped BEFORE `can.transmit`
        // actually runs) must NOT falsely satisfy causal post-enable disarm proof.
        let bus_pre = FakeBus::new(&dm_limits(), [0.0; 7], Some(clock.clone()));
        let clk_hook = clock.clone();
        let bus_hook = bus_pre.clone();
        let injected_pre_tx = Arc::new(AtomicBool::new(false));
        let injected_c = Arc::clone(&injected_pre_tx);
        let mut drv_pre = DamiaoArmDriver::new_without_timeout_check(bus_pre.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap()
            .with_before_final_tx_gate_hook(Arc::new(move |frame: &CanFrame| {
                if frame.data == damiao::CMD_ENABLE && !injected_c.swap(true, Ordering::AcqRel) {
                    // Simulate pre-TX state==0 feedback arriving on the bus BEFORE `can.transmit`,
                    // then clock advancing 2 ms before `can.transmit` actually fires.
                    bus_hook.with(|s| s.push_all_feedback());
                    clk_hook.advance(Duration::from_millis(2));
                }
            }));
        bus_pre.with(|s| s.push_all_feedback());
        let _ = drv_pre.read_joint_states().unwrap();
        bus_pre.with(|s| s.immediate_replies = false);
        let _ = drv_pre.begin_torque_budgeted(true, 64).unwrap();
        for _ in 0..8 {
            clock.advance(Duration::from_millis(2));
            let _ = drv_pre.poll_torque_budgeted(clock.now() + Duration::from_millis(5), 64);
        }
        assert!(injected_pre_tx.load(Ordering::Acquire));
        drv_pre.abort_enable();
        let _ = drv_pre.read_joint_states().unwrap();
        assert!(
            !drv_pre.is_hardware_disarmed_confirmed(),
            "disabled feedback stamped BEFORE actual CMD_ENABLE transmit must NOT establish disarm proof"
        );
    }

    // Helper wrapper tracking physical driver Drop while forwarding the full ArmDriver surface.
    struct DropWatchDamiao {
        inner: DamiaoArmDriver<FakeBus>,
        dropped: Arc<AtomicBool>,
    }
    impl Drop for DropWatchDamiao {
        fn drop(&mut self) {
            self.dropped.store(true, Ordering::Release);
        }
    }
    impl ArmDriver for DropWatchDamiao {
        fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> {
            self.inner.rt_ext()
        }

        fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> {
            self.inner.rt_ext_mut()
        }

        fn capabilities(&self) -> DriverCapabilities { self.inner.capabilities() }
        fn enable_state(&self) -> EnableState { self.inner.enable_state() }
        fn is_hardware_disarmed_confirmed(&self) -> bool { self.inner.is_hardware_disarmed_confirmed() }
        fn probe_hardware_disarmed_until(&mut self, deadline: Instant) -> bool {
            self.inner.probe_hardware_disarmed_until(deadline)
        }
        fn has_driver_fresh_position_api(&self) -> bool { self.inner.has_driver_fresh_position_api() }
        fn fresh_measured_position_for(&self, joint: usize, max_age: Duration) -> Option<f32> {
            self.inner.fresh_measured_position_for(joint, max_age)
        }
        fn fresh_measured_sample_for(&self, joint: usize, max_age: Duration) -> Option<(f32, u64)> {
            self.inner.fresh_measured_sample_for(joint, max_age)
        }
        fn is_feedback_valid(&self) -> bool { self.inner.is_feedback_valid() }
        fn is_enabled(&self) -> bool { self.inner.is_enabled() }
        fn has_any_joint_enabled(&self) -> bool { self.inner.has_any_joint_enabled() }
        fn has_known_partial_enable(&self) -> bool { self.inner.has_known_partial_enable() }
        fn torque_transition_pending(&self) -> bool { self.inner.torque_transition_pending() }
        fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { self.inner.feedback_ages_into(out) }
        fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
            self.inner.feedback_all_within(dof, max_age)
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            self.inner.read_joint_states()
        }
        fn read_joint_states_budgeted(
            &mut self,
            out: &mut Vec<JointState>,
            deadline: Instant,
            max_rx_frames: u16,
        ) -> Result<(u16, bool), ArmDriverError> {
            self.inner.read_joint_states_budgeted(out, deadline, max_rx_frames)
        }
        fn read_joint_states_safe_hold(
            &mut self,
            out: &mut Vec<JointState>,
            deadline: Instant,
            max_rx_frames: u16,
        ) -> Result<(u16, bool), ArmDriverError> {
            self.inner.read_joint_states_safe_hold(out, deadline, max_rx_frames)
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            self.inner.read_cached_joint_states_into(out)
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.inner.write_joint_targets(targets)
        }
        fn write_joint_targets_bounded(
            &mut self,
            targets: &[JointTarget],
        ) -> Result<armd::driver::TxBatchOutcome, ArmDriverError> {
            self.inner.write_joint_targets_bounded(targets)
        }
        fn write_measured_hold_masked(
            &mut self,
            hold_mask: u64,
            targets: &[JointTarget],
        ) -> Result<HoldPassReport, ArmDriverError> {
            self.inner.write_measured_hold_masked(hold_mask, targets)
        }
        fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
            self.inner.set_torque(enabled)
        }
        fn begin_torque(&mut self, enabled: bool) -> Result<TorqueProgress, ArmDriverError> {
            self.inner.begin_torque(enabled)
        }
        fn poll_torque(&mut self, deadline: Instant) -> Result<TorqueProgress, ArmDriverError> {
            self.inner.poll_torque(deadline)
        }
        fn begin_torque_budgeted(
            &mut self,
            enabled: bool,
            max_rx_frames: u16,
        ) -> Result<TorqueProgress, ArmDriverError> {
            self.inner.begin_torque_budgeted(enabled, max_rx_frames)
        }
        fn poll_torque_budgeted(
            &mut self,
            deadline: Instant,
            max_rx_frames: u16,
        ) -> Result<TorqueProgress, ArmDriverError> {
            self.inner.poll_torque_budgeted(deadline, max_rx_frames)
        }
        fn unconfirmed_disable_joints(&self) -> Vec<usize> {
            self.inner.unconfirmed_disable_joints()
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            self.inner.supports_rt_executor()
        }
        fn set_rt_mode(&mut self, rt: bool) { self.inner.set_rt_mode(rt) }
        fn set_tx_release_deadline(&mut self, deadline: Option<Instant>) {
            self.inner.set_tx_release_deadline(deadline)
        }
        fn set_estop_state(&mut self, state: Arc<armd::rt_core::urgent::EstopState>) {
            self.inner.set_estop_state(state)
        }
        fn set_estop_gate(&mut self, gate: armd::rt_core::urgent::EstopGate) {
            self.inner.set_estop_gate(gate)
        }
        fn prepare_safe_hold(&mut self) { self.inner.prepare_safe_hold() }
        fn clock_now(&self) -> Instant { self.inner.clock_now() }
        fn clock_pause(&self, d: Duration) { self.inner.clock_pause(d) }
        fn position_limits(&self, joint: usize) -> Option<(f32, f32)> {
            self.inner.position_limits(joint)
        }
        armd::ext_accessors!(joint_mode, bus_recovery);
    }
    impl armd::driver::JointModeExt for DropWatchDamiao {
        fn joint_hold_mode_verified(&self, joint: usize) -> bool { self.inner.joint_hold_mode_verified(joint) }
    }
    impl armd::driver::BusRecoveryExt for DropWatchDamiao {
        fn panic_disable_step(
            &mut self,
            first: bool,
            deadline: Instant,
        ) -> Option<Result<Vec<usize>, ArmDriverError>> {
            self.inner.panic_disable_step(first, deadline)
        }
    }

    let make_watched_sup = || {
        let limits = dm_limits();
        let bus = FakeBus::new(&limits, [0.4, -0.3, 0.2, 0.1, -0.2, 0.3, 0.0], None);
        let dropped = Arc::new(AtomicBool::new(false));
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap();
        bus.with(|s| s.push_all_feedback());
        let _ = drv.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        let _ = drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(
            DropWatchDamiao {
                inner: drv,
                dropped: Arc::clone(&dropped),
            },
        )));
        (sup, bus, dropped)
    };

    // Part B: FakeBus accepts CMD_DISABLE TX but withholds disabled feedback -> ProcessExit
    // returns Unconfirmed and retains the energized driver in post-exit SAFE-HOLD (never dropped).
    {
        let (sup, bus, dropped) = make_watched_sup();
        sup.set_lease_enabled(false).await;
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        assert!(bus.with(|s| s.motors.iter().all(|m| m.enabled)));

        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(10));
        cfg.panic_policy = PanicPolicy::StopExecutor;
        let _handle = sup.start_executor(cfg).await.expect("start_executor");

        // Accept CMD_DISABLE on the wire, but withhold disabled feedback replies.
        bus.with(|s| {
            s.tx_log.clear();
            s.withhold_disable_feedback = true;
        });

        let outcome = sup
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_millis(250))
            .await;
        assert_eq!(
            outcome,
            PanicDisableOutcome::Unconfirmed,
            "ProcessExit must NOT return Confirmed when disabled feedback is withheld"
        );
        let disable_tx = bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count()
        });
        assert!(disable_tx >= 7, "expected CMD_DISABLE frames on bus, got {disable_tx}");

        tokio::time::sleep(Duration::from_millis(80)).await;
        assert!(
            !dropped.load(Ordering::Acquire),
            "energized driver with unconfirmed ProcessExit disable MUST stay retained in SAFE-HOLD and NEVER drop"
        );
    }

    // Part B2: Damiao protective budgeted disable (`Thermal`) with withheld feedback must return
    // `Unconfirmed` (never `Confirmed` from TX repeat count), `commit_shutdown()` must reject
    // unconfirmed hardware even after ordinary disable software-state updates, and Legacy
    // `ProcessExit` returning `Unconfirmed` must STILL retain the driver across
    // `ArmSupervisor::drop` (never dropping an energized driver).
    {
        let clock_th = MockClock::new();
        let bus_th = FakeBus::new(&dm_limits(), [0.0; 7], Some(clock_th.clone()));
        bus_th.with(|s| s.push_all_feedback());
        let mut drv_th = DamiaoArmDriver::new_without_timeout_check(bus_th.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        let _ = drv_th.read_joint_states().unwrap();
        drv_th.set_torque(true).unwrap();
        bus_th.with(|s| s.withhold_disable_feedback = true);
        let mut prog = drv_th
            .begin_disable_torque_budgeted(
                armd::driver::DisableKind::DisableProtective {
                    reason: armd::driver::DisableProtectiveReason::Thermal,
                },
                0,
            )
            .unwrap();
        let mut steps = 0;
        while let TorqueProgress::Pending { wake } = prog {
            let now = clock_th.now();
            clock_th.advance(wake.saturating_duration_since(now) + Duration::from_millis(1));
            prog = drv_th
                .poll_torque_budgeted(clock_th.now() + Duration::from_millis(5), 64)
                .unwrap();
            steps += 1;
            assert!(steps <= 16);
        }
        assert_eq!(
            prog,
            TorqueProgress::Done(armd::driver::TorqueOutcome::Unconfirmed),
            "Damiao thermal protective disable must return Unconfirmed when disabled feedback is withheld"
        );

        let (sup, bus, dropped) = make_watched_sup();
        sup.set_lease_enabled(false).await;
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        assert!(bus.with(|s| s.motors.iter().all(|m| m.enabled)));

        // Withhold disabled feedback and run Legacy ProcessExit -> Unconfirmed.
        bus.with(|s| s.withhold_disable_feedback = true);
        let outcome = sup
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_millis(200))
            .await;
        assert_eq!(
            outcome,
            PanicDisableOutcome::Unconfirmed,
            "Legacy ProcessExit must return Unconfirmed when disabled feedback is withheld"
        );
        {
            let mut inner = sup.inner().write().await;
            assert!(
                !inner.commit_shutdown(),
                "commit_shutdown() MUST reject when hardware disarm is unconfirmed"
            );
        }
        // Drop the last ArmSupervisor reference: even though `process_exit_requested == true`,
        // unconfirmed Legacy hardware MUST be retained in SAFE-HOLD and NEVER dropped.
        drop(sup);
        tokio::time::sleep(Duration::from_millis(60)).await;
        assert!(
            !dropped.load(Ordering::Acquire),
            "Legacy ArmSupervisor::drop after Unconfirmed ProcessExit MUST NOT drop energized driver"
        );
    }

    // Part C: Positive control — when FakeBus replies with fresh post-disable state==0 on all
    // 7 axes, ProcessExit returns Confirmed and drops the disarmed core cleanly.
    {
        let (sup, bus, dropped) = make_watched_sup();
        sup.set_lease_enabled(false).await;
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        assert!(bus.with(|s| s.motors.iter().all(|m| m.enabled)));

        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(10));
        cfg.panic_policy = PanicPolicy::StopExecutor;
        let _handle = sup.start_executor(cfg).await.expect("start_executor");

        let outcome = sup
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_millis(500))
            .await;
        assert_eq!(
            outcome,
            PanicDisableOutcome::Confirmed,
            "fresh causal post-disable state==0 feedback on all axes should confirm ProcessExit"
        );
        wait_until_async(Duration::from_secs(2), "confirmed-disarmed core dropped", || {
            dropped.load(Ordering::Acquire)
        })
        .await;
    }
}

/// Blocker 2 regression:
/// Energized handback MUST require fresh (`<= 100 ms`), mode-verified J1–J6 hold coverage right
/// at the handback commit boundary. Stale feedback OR unverified hold mode after a previously
/// valid capture must abort handback and retain sole driver ownership in SAFE-HOLD (NEVER
/// publish `OWNER_LEGACY` or emit `CMD_DISABLE`).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn drv_f1_blocker2_energized_handback_rejects_stale_or_unverified_hold_coverage() {
    // Part A: Stale feedback on J3 after a previously valid J1–J6 capture.
    {
        let raised = [0.35, -0.25, 0.45, 0.15, -0.15, 0.05, -0.90];
        let (sup, bus) = make_energized_dm_supervisor(raised, None, false);
        sup.set_lease_enabled(false).await;
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();

        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        wait_until_async(Duration::from_secs(2), "executor running ticks", || {
            handle.stats().steps.load(Ordering::Relaxed) >= 4
        })
        .await;

        // Latch E-stop while fresh so `measured_hold.captured_positions[0..6]` is populated
        // with a previously valid capture.
        sup.trigger_e_stop().await;
        wait_until_async(Duration::from_secs(2), "executor holding captured pose", || {
            handle.stats().steps.load(Ordering::Relaxed) >= 8
        })
        .await;

        // Silence J3 and let its feedback age past `STOPPED_DISABLE_FEEDBACK_MAX_AGE` (100 ms)
        // while keeping `measured_hold.captured_positions[2]` retained from the earlier capture.
        bus.with(|s| {
            s.tx_log.clear();
            s.motors[2].silent = true;
        });
        tokio::time::sleep(Duration::from_millis(140)).await;

        let res = sup
            .handback_to_legacy_with_live_loop(Duration::from_millis(300), Duration::from_millis(5))
            .await;
        assert!(
            res.is_err(),
            "energized handback must reject stale J3 feedback even after a previously valid capture"
        );
        assert_eq!(
            sup.owner_mode(),
            OWNER_FAILED,
            "rejected stale handback must NEVER publish OWNER_LEGACY"
        );
        wait_until_async(Duration::from_secs(2), "rejected handback entered SAFE-HOLD", || {
            sup.is_detached_safe_hold_active()
        })
        .await;
        assert_eq!(
            sup.active_safe_hold_control().reason(),
            SafeHoldReason::HandbackStalled
        );
        let disables = bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count()
        });
        assert_eq!(disables, 0, "rejected handback must retain SAFE-HOLD with 0 CMD_DISABLE");

        // Unsilence J3 and cleanly finish via deliberate ProcessExit.
        bus.with(|s| s.motors[2].silent = false);
        let outcome = sup
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
            .await;
        assert_eq!(outcome, PanicDisableOutcome::Confirmed);
    }

    // Part B: Unverified hold mode on J4 after a previously valid capture.
    {
        struct ModeToggleDriver {
            inner: DamiaoArmDriver<FakeBus>,
            j4_mode_verified: Arc<AtomicBool>,
        }
        impl ArmDriver for ModeToggleDriver {
            fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> {
                self.inner.rt_ext()
            }

            fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> {
                self.inner.rt_ext_mut()
            }

            fn capabilities(&self) -> DriverCapabilities { self.inner.capabilities() }
            fn enable_state(&self) -> EnableState { self.inner.enable_state() }
            fn is_hardware_disarmed_confirmed(&self) -> bool { self.inner.is_hardware_disarmed_confirmed() }
        fn probe_hardware_disarmed_until(&mut self, deadline: Instant) -> bool {
            self.inner.probe_hardware_disarmed_until(deadline)
        }
            fn has_driver_fresh_position_api(&self) -> bool { self.inner.has_driver_fresh_position_api() }
            fn fresh_measured_position_for(&self, joint: usize, max_age: Duration) -> Option<f32> {
                self.inner.fresh_measured_position_for(joint, max_age)
            }
            fn fresh_measured_sample_for(&self, joint: usize, max_age: Duration) -> Option<(f32, u64)> {
                self.inner.fresh_measured_sample_for(joint, max_age)
            }
            fn is_feedback_valid(&self) -> bool { self.inner.is_feedback_valid() }
            fn is_enabled(&self) -> bool { self.inner.is_enabled() }
            fn has_any_joint_enabled(&self) -> bool { self.inner.has_any_joint_enabled() }
            fn has_known_partial_enable(&self) -> bool { self.inner.has_known_partial_enable() }
            fn torque_transition_pending(&self) -> bool { self.inner.torque_transition_pending() }
            fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { self.inner.feedback_ages_into(out) }
            fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
                self.inner.feedback_all_within(dof, max_age)
            }
            fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
                self.inner.read_joint_states()
            }
            fn read_joint_states_budgeted(
                &mut self,
                out: &mut Vec<JointState>,
                deadline: Instant,
                max_rx_frames: u16,
            ) -> Result<(u16, bool), ArmDriverError> {
                self.inner.read_joint_states_budgeted(out, deadline, max_rx_frames)
            }
            fn read_joint_states_safe_hold(
                &mut self,
                out: &mut Vec<JointState>,
                deadline: Instant,
                max_rx_frames: u16,
            ) -> Result<(u16, bool), ArmDriverError> {
                self.inner.read_joint_states_safe_hold(out, deadline, max_rx_frames)
            }
            fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
                self.inner.read_cached_joint_states_into(out)
            }
            fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
                self.inner.write_joint_targets(targets)
            }
            fn write_joint_targets_bounded(
                &mut self,
                targets: &[JointTarget],
            ) -> Result<armd::driver::TxBatchOutcome, ArmDriverError> {
                self.inner.write_joint_targets_bounded(targets)
            }
            fn write_measured_hold_masked(
                &mut self,
                hold_mask: u64,
                targets: &[JointTarget],
            ) -> Result<HoldPassReport, ArmDriverError> {
                self.inner.write_measured_hold_masked(hold_mask, targets)
            }
            fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
                self.inner.set_torque(enabled)
            }
            fn begin_torque(&mut self, enabled: bool) -> Result<TorqueProgress, ArmDriverError> {
                self.inner.begin_torque(enabled)
            }
            fn poll_torque(&mut self, deadline: Instant) -> Result<TorqueProgress, ArmDriverError> {
                self.inner.poll_torque(deadline)
            }
            fn begin_torque_budgeted(
                &mut self,
                enabled: bool,
                max_rx_frames: u16,
            ) -> Result<TorqueProgress, ArmDriverError> {
                self.inner.begin_torque_budgeted(enabled, max_rx_frames)
            }
            fn poll_torque_budgeted(
                &mut self,
                deadline: Instant,
                max_rx_frames: u16,
            ) -> Result<TorqueProgress, ArmDriverError> {
                self.inner.poll_torque_budgeted(deadline, max_rx_frames)
            }
            fn unconfirmed_disable_joints(&self) -> Vec<usize> {
                self.inner.unconfirmed_disable_joints()
            }
            fn supports_rt_executor(&self) -> Result<(), &'static str> {
                self.inner.supports_rt_executor()
            }
            fn set_rt_mode(&mut self, rt: bool) { self.inner.set_rt_mode(rt) }
            fn set_tx_release_deadline(&mut self, deadline: Option<Instant>) {
                self.inner.set_tx_release_deadline(deadline)
            }
            fn set_estop_state(&mut self, state: Arc<armd::rt_core::urgent::EstopState>) {
                self.inner.set_estop_state(state)
            }
            fn set_estop_gate(&mut self, gate: armd::rt_core::urgent::EstopGate) {
                self.inner.set_estop_gate(gate)
            }
            fn prepare_safe_hold(&mut self) { self.inner.prepare_safe_hold() }
            fn clock_now(&self) -> Instant { self.inner.clock_now() }
            fn clock_pause(&self, d: Duration) { self.inner.clock_pause(d) }
            fn position_limits(&self, joint: usize) -> Option<(f32, f32)> {
                self.inner.position_limits(joint)
            }
            armd::ext_accessors!(joint_mode, bus_recovery);
        }
        impl armd::driver::JointModeExt for ModeToggleDriver {
            fn joint_hold_mode_verified(&self, joint: usize) -> bool {
                if joint == 3 && !self.j4_mode_verified.load(Ordering::Acquire) {
                    return false;
                }
                self.inner.joint_hold_mode_verified(joint)
            }
        }
        impl armd::driver::BusRecoveryExt for ModeToggleDriver {
            fn panic_disable_step(
                &mut self,
                first: bool,
                deadline: Instant,
            ) -> Option<Result<Vec<usize>, ArmDriverError>> {
                self.inner.panic_disable_step(first, deadline)
            }
        }

        let raised = [0.35, -0.25, 0.45, 0.15, -0.15, 0.05, -0.90];
        let bus = FakeBus::new(&dm_limits(), raised, None);
        bus.with(|s| s.push_all_feedback());
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        let j4_mode_verified = Arc::new(AtomicBool::new(true));
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(
            ModeToggleDriver {
                inner: dm,
                j4_mode_verified: Arc::clone(&j4_mode_verified),
            },
        )));
        sup.set_lease_enabled(false).await;
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();

        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        sup.trigger_e_stop().await;
        wait_until_async(Duration::from_secs(2), "executor captured valid hold", || {
            handle.stats().steps.load(Ordering::Relaxed) >= 6
        })
        .await;

        // Drop mode verification on J4 while feedback remains fresh and previously captured.
        bus.with(|s| s.tx_log.clear());
        j4_mode_verified.store(false, Ordering::Release);

        let res = sup
            .handback_to_legacy_with_live_loop(Duration::from_millis(300), Duration::from_millis(5))
            .await;
        assert!(
            res.is_err(),
            "energized handback must reject unverified J4 hold mode even with fresh feedback"
        );
        assert_eq!(sup.owner_mode(), OWNER_FAILED);
        wait_until_async(Duration::from_secs(2), "unverified-mode handback entered SAFE-HOLD", || {
            sup.is_detached_safe_hold_active()
        })
        .await;
        assert_eq!(
            sup.active_safe_hold_control().reason(),
            SafeHoldReason::HandbackStalled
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
    }

    // Part C: Feedback going stale DURING `set_rt_mode(false)` (after the initial handback check
    // passed, before `try_commit_handback`) must still abort handback and retain SAFE-HOLD.
    {
        struct SlowRtModeExitDriver {
            inner: DamiaoArmDriver<FakeBus>,
            delay_on_exit: Arc<AtomicBool>,
        }
        impl ArmDriver for SlowRtModeExitDriver {
            fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> {
                self.inner.rt_ext()
            }

            fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> {
                self.inner.rt_ext_mut()
            }

            fn capabilities(&self) -> DriverCapabilities { self.inner.capabilities() }
            fn enable_state(&self) -> EnableState { self.inner.enable_state() }
            fn is_hardware_disarmed_confirmed(&self) -> bool { self.inner.is_hardware_disarmed_confirmed() }
        fn probe_hardware_disarmed_until(&mut self, deadline: Instant) -> bool {
            self.inner.probe_hardware_disarmed_until(deadline)
        }
            fn has_driver_fresh_position_api(&self) -> bool { self.inner.has_driver_fresh_position_api() }
            fn fresh_measured_position_for(&self, joint: usize, max_age: Duration) -> Option<f32> {
                self.inner.fresh_measured_position_for(joint, max_age)
            }
            fn fresh_measured_sample_for(&self, joint: usize, max_age: Duration) -> Option<(f32, u64)> {
                self.inner.fresh_measured_sample_for(joint, max_age)
            }
            fn is_feedback_valid(&self) -> bool { self.inner.is_feedback_valid() }
            fn is_enabled(&self) -> bool { self.inner.is_enabled() }
            fn has_any_joint_enabled(&self) -> bool { self.inner.has_any_joint_enabled() }
            fn has_known_partial_enable(&self) -> bool { self.inner.has_known_partial_enable() }
            fn torque_transition_pending(&self) -> bool { self.inner.torque_transition_pending() }
            fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { self.inner.feedback_ages_into(out) }
            fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
                self.inner.feedback_all_within(dof, max_age)
            }
            fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
                self.inner.read_joint_states()
            }
            fn read_joint_states_budgeted(
                &mut self,
                out: &mut Vec<JointState>,
                deadline: Instant,
                max_rx_frames: u16,
            ) -> Result<(u16, bool), ArmDriverError> {
                self.inner.read_joint_states_budgeted(out, deadline, max_rx_frames)
            }
            fn read_joint_states_safe_hold(
                &mut self,
                out: &mut Vec<JointState>,
                deadline: Instant,
                max_rx_frames: u16,
            ) -> Result<(u16, bool), ArmDriverError> {
                self.inner.read_joint_states_safe_hold(out, deadline, max_rx_frames)
            }
            fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
                self.inner.read_cached_joint_states_into(out)
            }
            fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
                self.inner.write_joint_targets(targets)
            }
            fn write_joint_targets_bounded(
                &mut self,
                targets: &[JointTarget],
            ) -> Result<armd::driver::TxBatchOutcome, ArmDriverError> {
                self.inner.write_joint_targets_bounded(targets)
            }
            fn write_measured_hold_masked(
                &mut self,
                hold_mask: u64,
                targets: &[JointTarget],
            ) -> Result<HoldPassReport, ArmDriverError> {
                self.inner.write_measured_hold_masked(hold_mask, targets)
            }
            fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
                self.inner.set_torque(enabled)
            }
            fn begin_torque(&mut self, enabled: bool) -> Result<TorqueProgress, ArmDriverError> {
                self.inner.begin_torque(enabled)
            }
            fn poll_torque(&mut self, deadline: Instant) -> Result<TorqueProgress, ArmDriverError> {
                self.inner.poll_torque(deadline)
            }
            fn begin_torque_budgeted(
                &mut self,
                enabled: bool,
                max_rx_frames: u16,
            ) -> Result<TorqueProgress, ArmDriverError> {
                self.inner.begin_torque_budgeted(enabled, max_rx_frames)
            }
            fn poll_torque_budgeted(
                &mut self,
                deadline: Instant,
                max_rx_frames: u16,
            ) -> Result<TorqueProgress, ArmDriverError> {
                self.inner.poll_torque_budgeted(deadline, max_rx_frames)
            }
            fn unconfirmed_disable_joints(&self) -> Vec<usize> {
                self.inner.unconfirmed_disable_joints()
            }
            fn supports_rt_executor(&self) -> Result<(), &'static str> {
                self.inner.supports_rt_executor()
            }
            fn set_rt_mode(&mut self, rt: bool) {
                if !rt && self.delay_on_exit.swap(false, Ordering::AcqRel) {
                    // Stall past STOPPED_DISABLE_FEEDBACK_MAX_AGE (100 ms) while still inside
                    // the 600 ms handback timeout window.
                    thread::sleep(Duration::from_millis(130));
                }
                self.inner.set_rt_mode(rt);
            }
            fn set_tx_release_deadline(&mut self, deadline: Option<Instant>) {
                self.inner.set_tx_release_deadline(deadline)
            }
            fn set_estop_state(&mut self, state: Arc<armd::rt_core::urgent::EstopState>) {
                self.inner.set_estop_state(state)
            }
            fn set_estop_gate(&mut self, gate: armd::rt_core::urgent::EstopGate) {
                self.inner.set_estop_gate(gate)
            }
            fn prepare_safe_hold(&mut self) { self.inner.prepare_safe_hold() }
            fn clock_now(&self) -> Instant { self.inner.clock_now() }
            fn clock_pause(&self, d: Duration) { self.inner.clock_pause(d) }
            fn position_limits(&self, joint: usize) -> Option<(f32, f32)> {
                self.inner.position_limits(joint)
            }
            armd::ext_accessors!(joint_mode, bus_recovery);
        }
        impl armd::driver::JointModeExt for SlowRtModeExitDriver {
            fn joint_hold_mode_verified(&self, joint: usize) -> bool { self.inner.joint_hold_mode_verified(joint) }
        }
        impl armd::driver::BusRecoveryExt for SlowRtModeExitDriver {
            fn panic_disable_step(
                &mut self,
                first: bool,
                deadline: Instant,
            ) -> Option<Result<Vec<usize>, ArmDriverError>> {
                self.inner.panic_disable_step(first, deadline)
            }
        }

        let raised = [0.35, -0.25, 0.45, 0.15, -0.15, 0.05, -0.90];
        let bus = FakeBus::new(&dm_limits(), raised, None);
        bus.with(|s| s.push_all_feedback());
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        let delay_on_exit = Arc::new(AtomicBool::new(true));
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(
            SlowRtModeExitDriver {
                inner: dm,
                delay_on_exit: Arc::clone(&delay_on_exit),
            },
        )));
        sup.set_lease_enabled(false).await;
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();

        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        wait_until_async(Duration::from_secs(2), "executor running before slow mode-exit handback", || {
            handle.stats().steps.load(Ordering::Relaxed) >= 4
        })
        .await;
        bus.with(|s| s.tx_log.clear());

        let res = sup
            .handback_to_legacy_with_live_loop(Duration::from_millis(600), Duration::from_millis(5))
            .await;
        assert!(
            res.is_err(),
            "energized handback must reject when set_rt_mode(false) stalls past freshness window"
        );
        assert_eq!(sup.owner_mode(), OWNER_FAILED);
        wait_until_async(Duration::from_secs(2), "post-mode-exit stale handback entered SAFE-HOLD", || {
            sup.is_detached_safe_hold_active()
        })
        .await;
        assert_eq!(
            sup.active_safe_hold_control().reason(),
            SafeHoldReason::HandbackStalled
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
    }
}

/// Shared drop-tracking wrapper around `DamiaoArmDriver<FakeBus>` for Blocker 3 ownership tests.
struct DropWatchDamiaoDriver {
    inner: DamiaoArmDriver<FakeBus>,
    dropped: Arc<AtomicBool>,
}

impl Drop for DropWatchDamiaoDriver {
    fn drop(&mut self) {
        self.dropped.store(true, Ordering::Release);
    }
}

impl ArmDriver for DropWatchDamiaoDriver {
    fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> {
        self.inner.rt_ext()
    }

    fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> {
        self.inner.rt_ext_mut()
    }

    fn capabilities(&self) -> DriverCapabilities { self.inner.capabilities() }
    fn enable_state(&self) -> EnableState { self.inner.enable_state() }
    fn is_hardware_disarmed_confirmed(&self) -> bool { self.inner.is_hardware_disarmed_confirmed() }
    fn has_driver_fresh_position_api(&self) -> bool { self.inner.has_driver_fresh_position_api() }
    fn fresh_measured_position_for(&self, joint: usize, max_age: Duration) -> Option<f32> {
        self.inner.fresh_measured_position_for(joint, max_age)
    }
    fn fresh_measured_sample_for(&self, joint: usize, max_age: Duration) -> Option<(f32, u64)> {
        self.inner.fresh_measured_sample_for(joint, max_age)
    }
    fn is_feedback_valid(&self) -> bool { self.inner.is_feedback_valid() }
    fn is_enabled(&self) -> bool { self.inner.is_enabled() }
    fn has_any_joint_enabled(&self) -> bool { self.inner.has_any_joint_enabled() }
    fn has_known_partial_enable(&self) -> bool { self.inner.has_known_partial_enable() }
    fn torque_transition_pending(&self) -> bool { self.inner.torque_transition_pending() }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { self.inner.feedback_ages_into(out) }
    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        self.inner.feedback_all_within(dof, max_age)
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        self.inner.read_joint_states()
    }
    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.inner.read_joint_states_budgeted(out, deadline, max_rx_frames)
    }
    fn read_joint_states_safe_hold(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.inner.read_joint_states_safe_hold(out, deadline, max_rx_frames)
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        self.inner.read_cached_joint_states_into(out)
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        self.inner.write_joint_targets(targets)
    }
    fn write_joint_targets_bounded(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<armd::driver::TxBatchOutcome, ArmDriverError> {
        self.inner.write_joint_targets_bounded(targets)
    }
    fn write_measured_hold_masked(
        &mut self,
        hold_mask: u64,
        targets: &[JointTarget],
    ) -> Result<HoldPassReport, ArmDriverError> {
        self.inner.write_measured_hold_masked(hold_mask, targets)
    }
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.inner.set_torque(enabled)
    }
    fn begin_torque(&mut self, enabled: bool) -> Result<TorqueProgress, ArmDriverError> {
        self.inner.begin_torque(enabled)
    }
    fn poll_torque(&mut self, deadline: Instant) -> Result<TorqueProgress, ArmDriverError> {
        self.inner.poll_torque(deadline)
    }
    fn begin_torque_budgeted(
        &mut self,
        enabled: bool,
        max_rx_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.inner.begin_torque_budgeted(enabled, max_rx_frames)
    }
    fn poll_torque_budgeted(
        &mut self,
        deadline: Instant,
        max_rx_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.inner.poll_torque_budgeted(deadline, max_rx_frames)
    }
    fn unconfirmed_disable_joints(&self) -> Vec<usize> {
        self.inner.unconfirmed_disable_joints()
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        self.inner.supports_rt_executor()
    }
    fn set_rt_mode(&mut self, rt: bool) { self.inner.set_rt_mode(rt) }
    fn set_tx_release_deadline(&mut self, deadline: Option<Instant>) {
        self.inner.set_tx_release_deadline(deadline)
    }
    fn set_estop_state(&mut self, state: Arc<armd::rt_core::urgent::EstopState>) {
        self.inner.set_estop_state(state)
    }
    fn set_estop_gate(&mut self, gate: armd::rt_core::urgent::EstopGate) {
        self.inner.set_estop_gate(gate)
    }
    fn prepare_safe_hold(&mut self) { self.inner.prepare_safe_hold() }
    fn clock_now(&self) -> Instant { self.inner.clock_now() }
    fn clock_pause(&self, d: Duration) { self.inner.clock_pause(d) }
    fn position_limits(&self, joint: usize) -> Option<(f32, f32)> {
        self.inner.position_limits(joint)
    }
    armd::ext_accessors!(joint_mode, bus_recovery);
}
impl armd::driver::JointModeExt for DropWatchDamiaoDriver {
    fn joint_hold_mode_verified(&self, joint: usize) -> bool { self.inner.joint_hold_mode_verified(joint) }
}
impl armd::driver::BusRecoveryExt for DropWatchDamiaoDriver {
    fn panic_disable_step(
        &mut self,
        first: bool,
        deadline: Instant,
    ) -> Option<Result<Vec<usize>, ArmDriverError>> {
        self.inner.panic_disable_step(first, deadline)
    }
}

fn make_watched_energized_sup(q_init: [f32; 7]) -> (Arc<ArmSupervisor>, FakeBus, Arc<AtomicBool>) {
    let limits = dm_limits();
    let bus = FakeBus::new(&limits, q_init, None);
    let dropped = Arc::new(AtomicBool::new(false));
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    bus.with(|s| s.push_all_feedback());
    let _ = drv.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    let _ = drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(
        DropWatchDamiaoDriver {
            inner: drv,
            dropped: Arc::clone(&dropped),
        },
    )));
    (sup, bus, dropped)
}

/// Blocker 3A regression (spawn-failure fault injection):
/// When `ArmSupervisor::drop` fails to spawn the SAFE-HOLD retention thread while holding an
/// energized Legacy driver, the driver MUST NOT be dropped; ownership is retained in inline
/// SAFE-HOLD until deliberate `ProcessExit` confirms physical disarm.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn drv_f1_blocker3_legacy_drop_spawn_failure_retains_driver_in_safe_hold() {
    let (sup, bus, dropped) = make_watched_energized_sup([0.35, -0.25, 0.45, 0.15, -0.15, 0.05, 0.0]);
    sup.set_lease_enabled(false).await;
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.set_fail_drop_safe_hold_spawn_for_test(true);
    let sh = sup.legacy_safe_hold_control();
    bus.with(|s| s.tx_log.clear());

    let drop_jh = thread::spawn(move || {
        drop(sup);
    });

    wait_until_async(
        Duration::from_secs(2),
        "inline SAFE-HOLD active after drop spawn failure",
        || sh.is_active() && sh.ticks() >= 2 && sh.hold_tx_count() >= 1,
    )
    .await;
    assert!(
        !dropped.load(Ordering::Acquire),
        "spawn failure on ArmSupervisor::drop MUST NOT drop an energized driver"
    );
    let disables = bus.with(|s| {
        s.tx_log
            .iter()
            .filter(|f| f.data == damiao::CMD_DISABLE)
            .count()
    });
    assert_eq!(disables, 0, "inline SAFE-HOLD must emit 0 CMD_DISABLE before ProcessExit");

    // Deliberate ProcessExit confirms physical disarm and releases the driver cleanly.
    let dl = Instant::now() + Duration::from_secs(2);
    sh.request_process_exit_disable(dl);
    let outcome = tokio::task::spawn_blocking(move || sh.wait_process_exit_until(dl))
        .await
        .unwrap();
    assert_eq!(outcome, PanicDisableOutcome::Confirmed);
    drop_jh.join().unwrap();
    assert!(dropped.load(Ordering::Acquire));
}
