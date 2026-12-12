
// ============================================================================
// 8. Emergency teardown disable reaches driver while persistence stalls in dir_sync
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn emergency_disable_reaches_driver_while_persistence_stalled_in_dir_sync() {
    let dir = tempfile::tempdir().unwrap();
    let calib_path = dir.path().join("gripper_calib_stalled.json");

    let bus = FakeBus::new(&dm_limits());
    bus.with(|s| {
        s.immediate_replies = true;
        // Simulate jaw stop torque on the gripper (motor 7) so `start_gripper_zero_check`
        // detects stall and queues a real persistence job onto `armd-persist`.
        s.motors[6].q = 0.05;
        s.motors[6].tau = 2.0;
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();

    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        inner.gripper_calib_path = Some(calib_path);
    }
    sup.register_ws_connection(1).await.unwrap();

    let (in_sync_tx, in_sync_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (release_sync_tx, release_sync_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let in_sync_tx = Arc::new(std::sync::Mutex::new(Some(in_sync_tx)));
    let release_sync_rx = Arc::new(std::sync::Mutex::new(Some(release_sync_rx)));

    let hooks = PersistTestHooks {
        dir_sync_override: Some(Arc::new(move |_| {
            if let Some(tx) = in_sync_tx.lock().unwrap().take() {
                let _ = tx.send(());
            }
            if let Some(rx) = release_sync_rx.lock().unwrap().take() {
                let _ = rx.recv_timeout(Duration::from_secs(5));
            }
            Ok(())
        })),
        ..Default::default()
    };

    let handle = sup
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(10)), hooks)
        .await
        .unwrap();

    arm_executor(&handle).await;
    assert!(bus.with(|s| s.motors.iter().all(|m| m.enabled)));
    bus.with(|s| {
        s.follow_commands = false;
        s.push_all_feedback();
    });
    bus.clear_log();

    use armd::rt_core::publish::ReadRequirements;
    use armd::rt_core::requests::actions::{
        ActionSubmit, PreparedActionKind, prepare_gripper_zero_check,
    };
    let service = sup.read_services(ReadRequirements {
        require_within_valid_until: false,
        require_prep_env: true,
        ..ReadRequirements::identity()
    }).await.unwrap();
    let config = sup.published_config().await.unwrap();
    let mut admission = sup.capture_admission_stamp();
    admission.connection_id = 1;
    let deadline = Instant::now() + Duration::from_secs(3);
    let (prepared, context) = prepare_gripper_zero_check(
        &service,
        &config,
        admission,
        deadline,
        &serde_json::json!({"threshold_rad": 0.10, "store_offset": true}),
        armd::auth::OperatorGrant::unenforced(),
        None,
    ).unwrap();
    let context_id = handle.stage_zero_check_context(context.unwrap()).unwrap();
    let slot = prepared.to_plan_slot(context_id).unwrap();
    let authority = service.snapshot.rt.owner.authority;
    handle.broker().lock().unwrap().submit(
        ClientId(1),
        1,
        authority,
        deadline,
        Submit::Action(ActionSubmit::InstallPrepared {
            write: &|dst| *dst = slot.clone(),
            kind: PreparedActionKind::GripperZeroCheck,
            prepared_boot: prepared.stamp.boot,
            admission_request_id: admission.request_id,
            check_workspace_revision: true,
            poses_revision: None,
            calibration_revision: prepared.stamp.calibration_revision,
            gripper_calib_revision: prepared.stamp.gripper_calib_revision,
            power_budget_revision: None,
            camera_epoch: None,
        }),
    ).unwrap();

    // Wait until `armd-persist` is actively blocked inside directory `sync_all()`.
    tokio::task::spawn_blocking(move || {
        in_sync_rx
            .recv_timeout(Duration::from_secs(3))
            .expect("armd-persist must enter dir_sync_override");
    })
    .await
    .unwrap();
    assert!(!handle.persist_worker_exited(), "persistence worker must still be held in dir_sync");

    // Trigger emergency teardown WHILE the dir-sync barrier is STILL HELD.
    // Disable MUST reach all 7 motors and return Confirmed WITHOUT waiting on dir_sync!
    let h_em = handle.clone();
    let outcome = tokio::task::spawn_blocking(move || h_em.emergency_disable_and_join())
        .await
        .unwrap();
    assert_eq!(
        outcome,
        PanicDisableOutcome::Confirmed,
        "emergency disable must confirm through RT owner while persistence is stalled in dir_sync"
    );
    assert!(handle.is_exited(), "RT owner must exit after bounded disable even while dir_sync is held");
    assert!(
        !handle.persist_worker_exited(),
        "test must still be holding persistence in dir_sync when disable is verified"
    );
    let (all_disabled, disable_ids) = bus.with(|s| {
        let ids: Vec<u32> = s
            .tx_log
            .iter()
            .filter(|f| f.data == armd::protocol::damiao::CMD_DISABLE)
            .map(|f| f.id)
            .collect();
        (s.motors.iter().all(|m| !m.enabled), ids)
    });
    assert!(all_disabled, "all 7 virtual motors must be physically disabled while dir_sync is held");
    for id in 1u32..=7 {
        assert!(
            disable_ids.contains(&id),
            "missing CMD_DISABLE frame for motor {id} while dir_sync is held: {disable_ids:?}"
        );
    }

    // Release the dir-sync barrier so `armd-persist` finishes cleanly before `handle` drops.
    let _ = release_sync_tx.send(());
    wait_until_async(Duration::from_secs(2), || handle.persist_worker_exited()).await;
    handle.stop_and_join();
}

// ============================================================================
// 9. Panic deadline observer bounds blocking driver calls & preserves single bus writer
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn panic_disable_deadline_observer_fires_on_blocking_driver_and_preserves_single_writer() {
    struct BlockingDisableDriver {
        enabled: bool,
        driver_tids: Arc<std::sync::Mutex<Vec<std::thread::ThreadId>>>,
        entered_disable: Arc<std::sync::Mutex<Option<std::sync::mpsc::SyncSender<()>>>>,
        release_disable: Arc<std::sync::Mutex<Option<std::sync::mpsc::Receiver<()>>>>,
    }

    armd::memory_rt_ext!(BlockingDisableDriver);

    impl ArmDriver for BlockingDisableDriver {
        armd::memory_rt_ext!(accessors);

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
            if self.enabled {
                EnableState::Enabled
            } else {
                EnableState::Disabled
            }
        }
        fn is_enabled(&self) -> bool {
            self.enabled
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            vec![Some(Duration::ZERO); 7]
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            self.driver_tids.lock().unwrap().push(thread::current().id());
            Ok(vec![JointState::default(); 7])
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            self.driver_tids.lock().unwrap().push(thread::current().id());
            out.clear();
            out.resize(7, JointState::default());
            Some(())
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.driver_tids.lock().unwrap().push(thread::current().id());
            Ok(())
        }
        fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
            self.driver_tids.lock().unwrap().push(thread::current().id());
            if enable {
                self.enabled = true;
                return Ok(());
            }
            if let Some(tx) = self.entered_disable.lock().unwrap().take() {
                let _ = tx.send(());
            }
            if let Some(rx) = self.release_disable.lock().unwrap().take() {
                let _ = rx.recv_timeout(Duration::from_secs(5));
            }
            self.enabled = false;
            Ok(())
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            Ok(())
        }
    }

    // (a) RT executor panic path with a blocking `set_torque(false)` (used via default `begin_torque`):
    // independent deadline observer must fire at ~60 ms while the owner is still blocked inside
    // `set_torque(false)`, without ever touching the driver (single-bus-writer preserved).
    let driver_tids = Arc::new(std::sync::Mutex::new(Vec::new()));
    let (entered_tx, entered_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (release_tx, release_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let drv = BlockingDisableDriver {
        enabled: false,
        driver_tids: driver_tids.clone(),
        entered_disable: Arc::new(std::sync::Mutex::new(Some(entered_tx))),
        release_disable: Arc::new(std::sync::Mutex::new(Some(release_rx))),
    };
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    driver_tids.lock().unwrap().clear();
    let (obs_tx, obs_rx) = std::sync::mpsc::sync_channel::<std::thread::ThreadId>(1);
    let obs_tx = Arc::new(std::sync::Mutex::new(Some(obs_tx)));
    let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg.panic_policy = PanicPolicy::StopExecutor;
    let (panic_trigger, before_publish) = inject_panic_after_enable();
    let hooks = PersistTestHooks {
        before_publish: Some(before_publish),
        panic_disable_timeout: Some(Duration::from_millis(60)),
        on_panic_disable_timeout: Some(Arc::new(move || {
            if let Some(tx) = obs_tx.lock().unwrap().take() {
                let _ = tx.send(thread::current().id());
            }
        })),
        ..Default::default()
    };
    let handle = sup.start_executor_with_hooks(cfg, hooks).await.unwrap();
    arm_executor(&handle).await;
    let exec_tid = handle.executor_thread_id();
    panic_trigger.store(true, Ordering::Release);
    wait_until_async(Duration::from_secs(2), || handle.is_in_safe_hold()).await;
    assert!(
        entered_rx.try_recv().is_err(),
        "DRV-F1: panic must enter SAFE-HOLD without calling set_torque(false)"
    );
    let t_start = Instant::now();
    let h_em = handle.clone();
    let em_task = tokio::task::spawn_blocking(move || h_em.emergency_disable_and_join());

    tokio::task::spawn_blocking(move || {
        entered_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("owner must enter blocking set_torque(false) on ProcessExit");
    })
    .await
    .unwrap();

    // While `release_tx` is STILL NOT SENT (driver call is still blocked!), the independent
    // deadline observer must fire within bounded time and mark the executor exited.
    let observer_tid = tokio::task::spawn_blocking(move || {
        obs_rx
            .recv_timeout(Duration::from_millis(600))
            .expect("independent deadline observer must fire while blocking driver stalls")
    })
    .await
    .unwrap();
    assert!(
        t_start.elapsed() < Duration::from_millis(800),
        "panic deadline observer took {:?}",
        t_start.elapsed()
    );
    assert_ne!(observer_tid, exec_tid, "deadline observer must be an independent thread");
    assert!(handle.is_exited(), "deadline observer must mark executor exited on timeout");
    let outcome = em_task.await.unwrap();
    assert_eq!(outcome, PanicDisableOutcome::TimedOut);
    {
        let tids = driver_tids.lock().unwrap();
        assert!(!tids.is_empty());
        assert!(
            tids.iter().all(|&tid| tid == exec_tid),
            "only the RT owner thread may touch the driver (single-bus-writer): {tids:?} vs {exec_tid:?}"
        );
    }

    // Release the blocked driver call so the thread finishes cleanly before Drop joins it.
    let _ = release_tx.send(());
    handle.stop_and_join();

    // (b) `emergency_disable_and_join()` against a blocking driver also returns `TimedOut`
    // in bounded time while the driver call is still blocked.
    let driver_tids2 = Arc::new(std::sync::Mutex::new(Vec::new()));
    let (entered_tx2, entered_rx2) = std::sync::mpsc::sync_channel::<()>(1);
    let (release_tx2, release_rx2) = std::sync::mpsc::sync_channel::<()>(1);
    let drv2 = BlockingDisableDriver {
        enabled: false,
        driver_tids: driver_tids2.clone(),
        entered_disable: Arc::new(std::sync::Mutex::new(Some(entered_tx2))),
        release_disable: Arc::new(std::sync::Mutex::new(Some(release_rx2))),
    };
    let sup2 = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv2)));
    sup2.set_lease_enabled(false).await;
    driver_tids2.lock().unwrap().clear();
    let hooks2 = PersistTestHooks {
        panic_disable_timeout: Some(Duration::from_millis(60)),
        ..Default::default()
    };
    let handle2 = sup2
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks2)
        .await
        .unwrap();
    arm_executor(&handle2).await;
    let exec_tid2 = handle2.executor_thread_id();
    let h2 = handle2.clone();
    let t_em = Instant::now();
    let outcome2 = tokio::task::spawn_blocking(move || h2.emergency_disable_and_join())
        .await
        .unwrap();
    let _ = entered_rx2.recv_timeout(Duration::from_millis(200));
    assert_eq!(
        outcome2,
        PanicDisableOutcome::TimedOut,
        "emergency_disable_and_join must return TimedOut when driver blocks past bound"
    );
    assert!(t_em.elapsed() < Duration::from_millis(600), "emergency disable took {:?}", t_em.elapsed());
    assert!(
        driver_tids2.lock().unwrap().iter().all(|&tid| tid == exec_tid2),
        "single-bus-writer must hold during emergency teardown"
    );
    let _ = release_tx2.send(());
    handle2.stop_and_join();

    // (c) Legacy `attempt_legacy_panic_disable` against a blocking driver also bounds to TimedOut.
    let (entered_tx3, entered_rx3) = std::sync::mpsc::sync_channel::<()>(1);
    let (release_tx3, release_rx3) = std::sync::mpsc::sync_channel::<()>(1);
    let drv3 = BlockingDisableDriver {
        enabled: false,
        driver_tids: Arc::new(std::sync::Mutex::new(Vec::new())),
        entered_disable: Arc::new(std::sync::Mutex::new(Some(entered_tx3))),
        release_disable: Arc::new(std::sync::Mutex::new(Some(release_rx3))),
    };
    let sup3 = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv3)));
    sup3.set_lease_enabled(false).await;
    sup3.enable_torque(sup3.capture_admission_stamp()).await.unwrap();
    let sup3_c = sup3.clone();
    sup3_c.authorize_process_exit_for_test();
    let t_leg = Instant::now();
    let outcome3 = tokio::task::spawn_blocking(move || {
        sup3_c.attempt_legacy_panic_disable(Duration::from_millis(60))
    })
    .await
    .unwrap();
    let _ = entered_rx3.recv_timeout(Duration::from_millis(200));
    assert_eq!(outcome3, PanicDisableOutcome::TimedOut);
    assert!(t_leg.elapsed() < Duration::from_millis(500), "legacy panic disable took {:?}", t_leg.elapsed());
    let _ = release_tx3.send(());
}

// ============================================================================
// 10. Unified Damiao fresh feedback boundary (virtual clock) & Step 2 thermal protection
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn damiao_unified_fresh_boundary_and_stale_shutdown_gate_virtual_clock() {
    // (a) Frozen virtual clock + MIT fence: state-0 feedback is telemetry only and never
    // short-circuits bounded disable repeats or releases the MIT fence early; the fence
    // releases only once all `DAMIAO_DISABLE_REPEATS` spaced repeats finish.
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&dm_limits(), clock.clone());
    bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    drv.read_joint_states().unwrap();
    drv.set_torque(true).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Enabled);
    drv.set_mit_deadline_fence(Some(Duration::from_millis(500)), Duration::from_millis(200));

    // Inject state-0 feedback before disable: telemetry updates to Disabled, but the MIT fence
    // stays armed and bounded disable repeats must still execute.
    bus.with(|s| {
        s.immediate_replies = false;
        for m in &mut s.motors {
            m.enabled = false;
        }
        s.push_all_feedback();
    });
    drv.read_joint_states().unwrap();
    for _ in 0..2 {
        clock.advance(Duration::from_millis(10));
        bus.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
    }
    assert_eq!(drv.enable_state(), EnableState::Disabled);

    let p0 = drv.begin_torque(false).unwrap();
    assert!(matches!(p0, TorqueProgress::Pending { .. }));

    // Polling at the SAME frozen timestamp (before the 20 ms repeat interval) MUST stay Pending
    // and MUST keep the MIT fence armed!
    let p1 = drv.poll_torque(clock.now() + Duration::from_millis(50)).unwrap();
    assert!(
        matches!(p1, TorqueProgress::Pending { .. }),
        "disable repeats must stay Pending until spaced repeats finish: {p1:?}"
    );
    assert!(drv.mit_fence_trip().is_none(), "fence must stay armed, not tripped yet");
    let hold = vec![JointTarget::position(0.0); 7];
    let mode_err = drv
        .set_joint_modes(&[JointMode::Position; 7], &hold)
        .unwrap_err();
    assert!(
        mode_err.to_string().contains("MIT tracking holds the deadline fence"),
        "MIT fence must stay armed while disable repeats are pending: {mode_err}"
    );

    // Repeat #2 at +20 ms: still Pending and MIT fence still armed.
    clock.advance(Duration::from_millis(20));
    let p2 = drv.poll_torque(clock.now() + Duration::from_millis(50)).unwrap();
    assert!(matches!(p2, TorqueProgress::Pending { .. }));
    assert!(drv.set_joint_modes(&[JointMode::Position; 7], &hold).is_err());

    // Repeat #3 at +20 ms: completes bounded repeats and releases the MIT fence!
    clock.advance(Duration::from_millis(20));
    let p_ok = drv.poll_torque(clock.now() + Duration::from_millis(50)).unwrap();
    assert_eq!(p_ok, TorqueProgress::Done(TorqueOutcome::Confirmed));
    drv.set_joint_modes(&[JointMode::Position; 7], &hold)
        .expect("completed bounded disable repeats must release MIT fence");

    // (b) Startup unsolicited 0x0 feedback is telemetry only: owner `torque_intent` defaults to
    // `On`, so `shutdown_ready()` refuses until an explicit disable is accepted by the owner.
    let clock2 = MockClock::new();
    let bus2 = FakeBus::with_clock(&dm_limits(), clock2.clone());
    bus2.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv2 = DamiaoArmDriver::new_without_timeout_check(bus2.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv2.read_joint_states().unwrap();
    assert_eq!(
        drv2.enable_state(),
        EnableState::Disabled,
        "telemetry reports motor state 0 as Disabled"
    );
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv2)));
    sup.set_lease_enabled(false).await;
    assert!(
        !sup.shutdown_ready().await,
        "unsolicited startup 0x0 without accepted disable must refuse shutdown_ready"
    );
    // Explicit accepted disable via the supervisor goes through the K=3 rest-pose gate (R12 B5)
    // and records `torque_intent = Off` -> `shutdown_ready`.
    for _ in 0..3 {
        clock2.advance(Duration::from_millis(15));
        bus2.with(|s| s.push_all_feedback());
        sup.tick(0.02).await;
    }
    sup.disable_torque().await.unwrap();
    assert!(sup.shutdown_ready().await);
    assert!(sup.request_shutdown().await.unwrap());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn step2_simultaneous_disable_confirm_and_overtemp_latches_thermal_trip() {
    // Driver that reports disabled (`EnableState::Disabled`) AND over-temperature on the very
    // same Step 2 poll while `disable_pending == true` (simulating a hot motor whose disable
    // confirmation arrives together with the over-temperature feedback sample).
    struct HotDisableConfirmDriver {
        temp_c: Arc<std::sync::Mutex<f32>>,
        state: Arc<std::sync::Mutex<EnableState>>,
        disables_sent: Arc<AtomicUsize>,
    }

    armd::memory_rt_ext!(HotDisableConfirmDriver);

    impl ArmDriver for HotDisableConfirmDriver {
        armd::memory_rt_ext!(accessors);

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
            *self.state.lock().unwrap()
        }
        fn is_enabled(&self) -> bool {
            *self.state.lock().unwrap() == EnableState::Enabled
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            vec![Some(Duration::ZERO); 7]
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            let t = *self.temp_c.lock().unwrap();
            Ok((0..7)
                .map(|i| JointState {
                    position: 0.0,
                    velocity: 0.0,
                    torque: 0.0,
                    temperature: if i == 2 { t } else { 30.0 },
                })
                .collect())
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
            if !enable {
                self.disables_sent.fetch_add(1, Ordering::SeqCst);
                *self.state.lock().unwrap() = EnableState::Disabled;
            } else {
                *self.state.lock().unwrap() = EnableState::Enabled;
            }
            Ok(())
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            Ok(())
        }
    }

    let temp_c = Arc::new(std::sync::Mutex::new(35.0f32));
    let state = Arc::new(std::sync::Mutex::new(EnableState::Unknown));
    let disables_sent = Arc::new(AtomicUsize::new(0));
    let drv = HotDisableConfirmDriver {
        temp_c: temp_c.clone(),
        state: state.clone(),
        disables_sent: disables_sent.clone(),
    };
    let mut cfg = ArmConfig::rebot_dm();
    cfg.max_temperature = 70.0;
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        // Background disable in flight (`disable_pending == true`, `is_torqued == false`),
        // not yet faulted with ThermalTrip.
        inner.is_torqued = false;
        inner.disable_pending = true;
    }

    // Before Step 2 polls: deliver BOTH confirmed disable (`Disabled`) AND over-temperature (92°C)
    // in the exact same feedback poll.
    *state.lock().unwrap() = EnableState::Disabled;
    *temp_c.lock().unwrap() = 92.0;

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    wait_until_async(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;

    let obs = sup.observation().await.unwrap();
    assert!(
        matches!(obs.safety_state, SafetyState::Fault(FaultReason::ThermalTrip { joint_idx: 2, .. })),
        "simultaneous disable confirmation and over-temp in Step 2 must latch ThermalTrip, got {:?}",
        obs.safety_state
    );
    assert!(disables_sent.load(Ordering::SeqCst) >= 1);
    // And Step 2b `clear_fault()` must refuse while temperature stays above reset threshold.
    assert!(sup.clear_fault().await.is_err());

    handle.stop_and_join();
}

// ============================================================================
// 11. E-stop acknowledgement waits for Step 6 StateHub publication barrier
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn estop_ack_waits_for_step6_publication_barrier() {
    let bus = FakeBus::new(&dm_limits());
    bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();

    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;

    // Arm the publication barrier once `trigger_e_stop_checked()` has bumped `requested_estop_count`
    // and Step 1 has applied E-stop: pause right BEFORE Step 6 `core.publish(...)`!
    let armed = Arc::new(AtomicBool::new(false));
    let (at_pub_tx, at_pub_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (release_pub_tx, release_pub_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let armed_h = armed.clone();
    let estop_latched_ref = sup.e_stop_latched.clone();
    let at_pub_tx = Arc::new(std::sync::Mutex::new(Some(at_pub_tx)));
    let release_pub_rx = Arc::new(std::sync::Mutex::new(Some(release_pub_rx)));

    let hooks = PersistTestHooks {
        before_publish: Some(Arc::new(move || {
            if armed_h.load(Ordering::Acquire) && estop_latched_ref.load(Ordering::Acquire) {
                if let Some(tx) = at_pub_tx.lock().unwrap().take() {
                    let _ = tx.send(());
                    if let Some(rx) = release_pub_rx.lock().unwrap().take() {
                        let _ = rx.recv_timeout(Duration::from_secs(5));
                    }
                }
            }
        })),
        ..Default::default()
    };

    let handle = sup
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
        .await
        .unwrap();
    wait_until_async(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 3).await;

    arm_executor(&handle).await;

    let snap_before = sup.hub().latest().expect("operational snapshot before E-stop");
    assert_eq!(snap_before.obs.safety_state, SafetyState::Armed);
    let epoch_before = snap_before.obs.epoch_id;

    // Arm barrier right before triggering E-stop.
    armed.store(true, Ordering::Release);
    let sup_es = sup.clone();
    let estop_task = tokio::spawn(async move { sup_es.trigger_e_stop_checked().await });

    // Wait until `armd-control` has applied E-stop in Step 1 and is now paused strictly BEFORE Step 6 publish!
    tokio::task::spawn_blocking(move || {
        at_pub_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("armd-control must pause at Step 6 before_publish barrier");
    })
    .await
    .unwrap();

    // While paused BEFORE Step 6 publication:
    // 1. StateHub MUST still expose the previous operational Armed snapshot.
    // 2. `trigger_e_stop_checked()` MUST NOT have received its acknowledgement yet!
    let snap_paused = sup.hub().latest().expect("snapshot while paused before publish");
    assert_eq!(snap_paused.obs.safety_state, SafetyState::Armed);
    assert_eq!(snap_paused.obs.epoch_id, epoch_before);
    tokio::time::sleep(Duration::from_millis(35)).await;
    assert!(
        !estop_task.is_finished(),
        "E-stop acknowledgement must NOT be delivered before Step 6 StateHub publication"
    );

    // Release Step 6 publication -> E-stop ack now resolves, and `StateHub` MUST ALREADY expose
    // the stopped snapshot and new epoch at the exact moment the ack returns!
    let _ = release_pub_tx.send(());
    let (ack_state, ack_epoch) = estop_task.await.unwrap().expect("E-stop ack");
    assert_eq!(ack_state, SafetyState::EStop);
    assert!(ack_epoch > epoch_before);

    let snap_after = sup.hub().latest().expect("snapshot immediately after E-stop ack");
    assert_eq!(
        snap_after.obs.safety_state,
        SafetyState::EStop,
        "StateHub must already expose SafetyState::EStop when E-stop ack resolves"
    );
    assert_eq!(
        snap_after.obs.epoch_id,
        ack_epoch,
        "StateHub epoch must already match acknowledged E-stop epoch"
    );

    handle.stop_and_join();
}

// ============================================================================
// 12. Panic disable retries transient per-motor CAN TX failure within budget
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn panic_disable_retries_transient_j3_send_failure_and_disables_all_motors() {
    /// Virtual CAN bus wrapper that fails the first `fail_j3_remaining` disable transmits to J3
    /// (CAN ID 3) while forwarding every other motor normally.
    #[derive(Clone)]
    struct FailJ3DisableBus {
        inner: FakeBus,
        fail_j3_remaining: Arc<AtomicUsize>,
        j3_failures: Arc<AtomicUsize>,
        j3_successes: Arc<AtomicUsize>,
    }

    impl CanTransport for FailJ3DisableBus {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            if frame.id == 3 && frame.data == armd::protocol::damiao::CMD_DISABLE {
                let prev = self.fail_j3_remaining.fetch_update(Ordering::SeqCst, Ordering::SeqCst, |v| {
                    v.checked_sub(1)
                });
                if prev.is_ok() {
                    self.j3_failures.fetch_add(1, Ordering::SeqCst);
                    return Err(TransportError::Io(std::io::Error::new(
                        std::io::ErrorKind::WouldBlock,
                        "transient CAN TX failure on J3",
                    )));
                }
                self.j3_successes.fetch_add(1, Ordering::SeqCst);
            }
            self.inner.transmit(frame)
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            self.inner.receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.inner.flush()
        }
        fn supports_nonblocking_rt(&self) -> bool {
            self.inner.supports_nonblocking_rt()
        }
        fn supports_bounded_flush(&self) -> bool {
            self.inner.supports_bounded_flush()
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            self.inner.clock()
        }
    }

    // (a) Executor panic path: first disable TX to J3 fails transiently; all other motors receive
    // theirs on the first attempt and J3 is retried and disabled before the deadline.
    let inner_bus = FakeBus::new(&dm_limits());
    inner_bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let bus = FailJ3DisableBus {
        inner: inner_bus.clone(),
        fail_j3_remaining: Arc::new(AtomicUsize::new(1)),
        j3_failures: Arc::new(AtomicUsize::new(0)),
        j3_successes: Arc::new(AtomicUsize::new(0)),
    };
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg.panic_policy = PanicPolicy::StopExecutor;
    let (panic_trigger, before_publish) = inject_panic_after_enable();
    let handle = sup
        .start_executor_with_hooks(cfg, PersistTestHooks { before_publish: Some(before_publish), ..Default::default() })
        .await
        .unwrap();
    arm_executor(&handle).await;
    assert!(inner_bus.with(|s| s.motors.iter().all(|m| m.enabled)));
    inner_bus.clear_log();
    panic_trigger.store(true, Ordering::Release);
    wait_until_async(Duration::from_secs(2), || handle.is_in_safe_hold()).await;
    assert_eq!(bus.j3_failures.load(Ordering::SeqCst), 0, "panic alone must hold without disabling");
    let h_em = handle.clone();
    let outcome = tokio::task::spawn_blocking(move || h_em.emergency_disable_and_join())
        .await
        .unwrap();
    assert_eq!(outcome, PanicDisableOutcome::Confirmed);

    assert_eq!(bus.j3_failures.load(Ordering::SeqCst), 1, "first J3 disable send must have failed");
    assert!(bus.j3_successes.load(Ordering::SeqCst) >= 1, "J3 disable must be retried and succeed");
    let (all_disabled, disable_ids) = inner_bus.with(|s| {
        let ids: Vec<u32> = s
            .tx_log
            .iter()
            .filter(|f| f.data == armd::protocol::damiao::CMD_DISABLE)
            .map(|f| f.id)
            .collect();
        (s.motors.iter().all(|m| !m.enabled), ids)
    });
    assert!(all_disabled, "all 7 motors including J3 must be physically disabled after panic retry");
    for id in 1u32..=7 {
        assert!(
            disable_ids.contains(&id),
            "missing CMD_DISABLE frame for motor J{id}: {disable_ids:?}"
        );
    }
    handle.stop_and_join();

    // (b) Legacy panic disable path: first disable TX to J3 fails transiently; still retries J3
    // and disables every motor with `PanicDisableOutcome::Confirmed`.
    let inner_leg = FakeBus::new(&dm_limits());
    inner_leg.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let bus_leg = FailJ3DisableBus {
        inner: inner_leg.clone(),
        fail_j3_remaining: Arc::new(AtomicUsize::new(1)),
        j3_failures: Arc::new(AtomicUsize::new(0)),
        j3_successes: Arc::new(AtomicUsize::new(0)),
    };
    let mut drv_leg = DamiaoArmDriver::new_without_timeout_check(bus_leg.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_leg.read_joint_states().unwrap();
    drv_leg.check_mapping_ranges();
    let sup_leg = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_leg)));
    sup_leg.set_lease_enabled(false).await;
    sup_leg.enable_torque(sup_leg.capture_admission_stamp()).await.unwrap();
    inner_leg.with(|s| s.tx_log.clear());

    let sup_leg_c = sup_leg.clone();
    sup_leg_c.authorize_process_exit_for_test();
    let outcome = tokio::task::spawn_blocking(move || {
        sup_leg_c.attempt_legacy_panic_disable(Duration::from_millis(300))
    })
    .await
    .unwrap();
    assert_eq!(outcome, PanicDisableOutcome::Confirmed);
    assert_eq!(bus_leg.j3_failures.load(Ordering::SeqCst), 1);
    assert!(bus_leg.j3_successes.load(Ordering::SeqCst) >= 1);
    assert!(inner_leg.with(|s| s.motors.iter().all(|m| !m.enabled)));

    // (c) Persistent J3 TX failure: all other motors (J1,J2,J4..J7) still receive disable and
    // disable cleanly, J3 is retried across the budget until the deadline is spent, and the
    // outcome is `Unconfirmed` (never exiting early on the first error).
    let inner_perm = FakeBus::new(&dm_limits());
    inner_perm.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let bus_perm = FailJ3DisableBus {
        inner: inner_perm.clone(),
        fail_j3_remaining: Arc::new(AtomicUsize::new(usize::MAX)),
        j3_failures: Arc::new(AtomicUsize::new(0)),
        j3_successes: Arc::new(AtomicUsize::new(0)),
    };
    let mut drv_perm = DamiaoArmDriver::new_without_timeout_check(bus_perm.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_perm.read_joint_states().unwrap();
    drv_perm.check_mapping_ranges();
    let sup_perm = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_perm)));
    sup_perm.set_lease_enabled(false).await;
    sup_perm.enable_torque(sup_perm.capture_admission_stamp()).await.unwrap();
    inner_perm.with(|s| s.tx_log.clear());

    let sup_perm_c = sup_perm.clone();
    sup_perm_c.authorize_process_exit_for_test();
    let t_perm = Instant::now();
    let out_perm = tokio::task::spawn_blocking(move || {
        sup_perm_c.attempt_legacy_panic_disable(Duration::from_millis(80))
    })
    .await
    .unwrap();
    assert_eq!(out_perm, PanicDisableOutcome::Unconfirmed);
    assert!(
        t_perm.elapsed() >= Duration::from_millis(70),
        "panic disable must keep retrying unconfirmed J3 until budget is spent (only took {:?})",
        t_perm.elapsed()
    );
    assert!(
        bus_perm.j3_failures.load(Ordering::SeqCst) >= 2,
        "J3 must be retried multiple times within budget"
    );
    inner_perm.with(|s| {
        for (i, m) in s.motors.iter().enumerate() {
            if i != 2 {
                assert!(!m.enabled, "motor J{} must still be disabled despite J3 TX failures", i + 1);
            }
        }
    });
}

// ============================================================================
// 13. Sticky confirmed disable after MIT fence trip & repeated Unknown shutdown disable
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_fence_trip_confirmed_disable_stays_shutdown_ready_and_repeated_unknown_shutdown_disables() {
    // (a) MIT fence trip (unacknowledged -> `poll_tx_allowed() == false`) -> disable confirmed ->
    // 1 s with ZERO polls -> `enable_state()` stays sticky `Disabled` and `shutdown_ready()` is true!
    // Output MIT trip/ack logic remains intact (targets still refused until explicit recovery).
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&dm_limits(), clock.clone());
    bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();
    drv.set_torque(true).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Enabled);

    // Arm MIT fence, advance past the 45 ms deadline, and trigger a fence trip (unacknowledged!).
    drv.set_mit_deadline_fence(Some(Duration::from_millis(45)), Duration::from_millis(200));
    clock.advance(Duration::from_millis(50));
    let _ = drv.read_joint_states();
    assert!(drv.mit_fence_trip().is_some(), "MIT deadline fence must be tripped");

    // Disable torque via supervisor while leaving the MIT fence trip UNACKNOWLEDGED
    // (`poll_tx_allowed()` stays false): satisfy K=3 rest-pose gate (R12 B5) with arriving
    // feedback across 3 releases, then disable records `torque_intent = Off`.
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    for _ in 0..3 {
        clock.advance(Duration::from_millis(15));
        bus.with(|s| s.push_all_feedback());
        sup.tick(0.02).await;
    }
    sup.disable_torque().await.unwrap();
    assert!(sup.shutdown_ready().await);

    // Advance virtual clock by 1 full second with ZERO polls (and verify `read_joint_states()`
    // transmits 0 refresh polls because the MIT fence trip is still unacknowledged!).
    bus.with(|s| {
        s.immediate_replies = false;
        s.tx_log.clear();
    });
    clock.advance(Duration::from_secs(1));
    {
        let mut inner = sup.inner().write().await;
        let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
        drv.read_joint_states().unwrap();
        assert!(!drv.is_feedback_valid(), "1 s without polls must make feedback ages stale (>250 ms)");
        assert!(drv.mit().mit_fence_trip_bounded().is_some(), "MIT fence trip for output must stay active");
        assert!(
            drv.write_joint_targets(&vec![JointTarget::position(0.0); 7]).is_err(),
            "output must still be refused while MIT fence trip is active"
        );
        assert_eq!(
            drv.enable_state(),
            EnableState::Unknown,
            "telemetry enable_state must report Unknown after 1 s without polls"
        );
        drop(drv);
        assert_eq!(
            inner.torque_intent(),
            armd::TorqueIntent::Off,
            "accepted disable decision torque_intent must remain Off after 1 s without polls"
        );
    }
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "unacknowledged MIT fence trip must not transmit refresh polls"
    );
    assert!(
        sup.shutdown_ready().await,
        "shutdown_ready must remain true 1 s after accepted disable following an MIT fence trip"
    );
    assert!(
        sup.request_shutdown().await.unwrap(),
        "request_shutdown must succeed by decision (torque_intent == Off)"
    );

    // Verify a later enable request sets `torque_intent = On` and revokes shutdown readiness.
    {
        let inner = sup.inner().write().await;
        inner.e_stop_latched.store(false, Ordering::SeqCst);
    }
    let _ = sup.enable_torque(sup.capture_admission_stamp()).await;
    assert_eq!(
        sup.inner().read().await.torque_intent(),
        armd::TorqueIntent::On,
        "starting a later enable must set torque_intent = On"
    );
    assert!(!sup.shutdown_ready().await);

    // (b) Repeated shutdown signal when state is Unknown issues a new bounded disable request
    // (Legacy path): fresh Damiao driver starts with silent motors (`Unknown` even after active
    // read-only `0xCC` shutdown probing), then motors respond on the repeated shutdown signal.
    let bus_rep = FakeBus::new(&dm_limits());
    bus_rep.with(|s| {
        s.immediate_replies = true;
        for m in &mut s.motors {
            m.silent = true;
        }
        s.tx_log.clear();
    });
    let drv_rep = DamiaoArmDriver::new_without_timeout_check(bus_rep.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let sup_rep = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_rep)));
    sup_rep.set_lease_enabled(false).await;
    assert!(!sup_rep.shutdown_ready().await);

    // 1st shutdown signal: refused because motors are silent (state remains Unknown); latches EStop.
    assert!(!sup_rep.request_shutdown().await.unwrap());
    assert!(
        !bus_rep.with(|s| s.tx_log.iter().any(|f| f.data == armd::protocol::damiao::CMD_DISABLE)),
        "first refused shutdown signal only latches EStop"
    );
    bus_rep.with(|s| {
        s.tx_log.clear();
        for m in &mut s.motors {
            m.silent = false;
        }
    });
    // Repeated shutdown signal while still Unknown: MUST issue a bounded disable request!
    assert!(
        sup_rep.request_shutdown().await.unwrap(),
        "repeated shutdown signal while Unknown must send bounded disable and confirm"
    );
    for id in 1u32..=7 {
        assert!(
            bus_rep.with(|s| s.tx_log.iter().any(|f| f.id == id && f.data == armd::protocol::damiao::CMD_DISABLE)),
            "repeated Unknown shutdown must transmit CMD_DISABLE to motor J{id}"
        );
    }
    assert!(sup_rep.shutdown_ready().await);

    // (c) Repeated shutdown signal while Unknown on the RT executor path also issues a bounded
    // non-blocking disable request rather than only re-checking.
    let bus_exec = FakeBus::new(&dm_limits());
    bus_exec.with(|s| s.immediate_replies = true);
    let drv_exec = DamiaoArmDriver::new_without_timeout_check(bus_exec.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let sup_exec = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_exec)));
    sup_exec.set_lease_enabled(false).await;
    let h_exec = sup_exec
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    wait_until_async(Duration::from_secs(1), || h_exec.stats().steps.load(Ordering::Relaxed) >= 2).await;
    bus_exec.with(|s| s.motors.iter_mut().for_each(|motor| motor.silent = true));
    assert!(!sup_exec.request_shutdown().await.unwrap());
    bus_exec.with(|s| {
        s.tx_log.clear();
        for m in &mut s.motors {
            m.silent = false;
        }
    });
    // Repeated shutdown signal while Unknown: issues bounded disable frames (`CMD_DISABLE`).
    let _ = sup_exec.request_shutdown().await.unwrap();
    for id in 1u32..=7 {
        assert!(
            bus_exec.with(|s| s.tx_log.iter().any(|f| f.id == id && f.data == armd::protocol::damiao::CMD_DISABLE)),
            "executor repeated Unknown shutdown must transmit CMD_DISABLE to motor J{id}"
        );
    }
    wait_until_async(Duration::from_secs(1), || h_exec.shutdown_ready().unwrap_or(false)).await;
    assert!(sup_exec.request_shutdown().await.unwrap());
    h_exec.shutdown_and_join().unwrap();
}

// ============================================================================
// 14. Emergency / panic timeout detaches stalled thread so final Drop is bounded
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn emergency_timeout_detaches_stalled_control_thread_so_drop_is_bounded() {
    struct StalledDisableDriver {
        enabled: bool,
        entered: Arc<std::sync::Mutex<Option<std::sync::mpsc::SyncSender<()>>>>,
        release: Arc<std::sync::Mutex<Option<std::sync::mpsc::Receiver<()>>>>,
    }

    armd::memory_rt_ext!(StalledDisableDriver);

    impl ArmDriver for StalledDisableDriver {
        armd::memory_rt_ext!(accessors);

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
            if self.enabled {
                EnableState::Enabled
            } else {
                EnableState::Disabled
            }
        }
        fn is_enabled(&self) -> bool {
            self.enabled
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            vec![Some(Duration::ZERO); 7]
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState::default(); 7])
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            out.clear();
            out.resize(7, JointState::default());
            Some(())
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
            if enable {
                self.enabled = true;
                return Ok(());
            }
            if let Some(tx) = self.entered.lock().unwrap().take() {
                let _ = tx.send(());
            }
            if let Some(rx) = self.release.lock().unwrap().take() {
                let _ = rx.recv_timeout(Duration::from_secs(10));
            }
            self.enabled = false;
            Ok(())
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            Ok(())
        }
    }

    // (a) Emergency teardown timeout: driver blocks past the 60 ms deadline -> emergency teardown
    // returns `TimedOut` within its bound -> dropping the LAST handle (and supervisor) while the
    // driver call is STILL BLOCKED returns within a bound (detached, never an unbounded join!).
    let (entered_tx, entered_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (release_tx, release_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let drv = StalledDisableDriver {
        enabled: false,
        entered: Arc::new(std::sync::Mutex::new(Some(entered_tx))),
        release: Arc::new(std::sync::Mutex::new(Some(release_rx))),
    };
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    let hooks = PersistTestHooks {
        panic_disable_timeout: Some(Duration::from_millis(60)),
        ..Default::default()
    };
    let handle = sup
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
        .await
        .unwrap();

    arm_executor(&handle).await;
    let h_em = handle.clone();
    let t_em = Instant::now();
    let outcome = tokio::task::spawn_blocking(move || h_em.emergency_disable_and_join())
        .await
        .unwrap();
    entered_rx
        .recv_timeout(Duration::from_millis(200))
        .expect("control thread must have entered blocked set_torque(false)");
    assert_eq!(outcome, PanicDisableOutcome::TimedOut);
    assert!(
        t_em.elapsed() < Duration::from_millis(600),
        "emergency teardown overran bound: {:?}",
        t_em.elapsed()
    );

    // Drop the LAST handle and supervisor while `release_tx` is STILL HELD (driver STILL blocked!):
    // `Drop` MUST return immediately rather than turning into an unbounded join!
    let t_drop = Instant::now();
    tokio::task::spawn_blocking(move || {
        drop(handle);
        drop(sup);
    })
    .await
    .unwrap();
    assert!(
        t_drop.elapsed() < Duration::from_millis(300),
        "dropping last handle after emergency timeout blocked for {:?} (unbounded join!)",
        t_drop.elapsed()
    );
    // Unblock the detached thread cleanly now that Drop boundedness has been proved.
    let _ = release_tx.send(());

    // (b) Panic deadline timeout: same guarantee when dropping the last handle while the
    // panicked owner thread is STILL blocked inside `set_torque(false)`.
    let (entered_tx2, entered_rx2) = std::sync::mpsc::sync_channel::<()>(1);
    let (release_tx2, release_rx2) = std::sync::mpsc::sync_channel::<()>(1);
    let (obs_tx2, obs_rx2) = std::sync::mpsc::sync_channel::<()>(1);
    let obs_tx2 = Arc::new(std::sync::Mutex::new(Some(obs_tx2)));
    let drv2 = StalledDisableDriver {
        enabled: false,
        entered: Arc::new(std::sync::Mutex::new(Some(entered_tx2))),
        release: Arc::new(std::sync::Mutex::new(Some(release_rx2))),
    };
    let sup2 = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv2)));
    sup2.set_lease_enabled(false).await;
    let mut cfg2 = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg2.panic_policy = PanicPolicy::StopExecutor;
    let (panic_trigger, before_publish) = inject_panic_after_enable();
    let hooks2 = PersistTestHooks {
        before_publish: Some(before_publish),
        panic_disable_timeout: Some(Duration::from_millis(60)),
        on_panic_disable_timeout: Some(Arc::new(move || {
            if let Some(tx) = obs_tx2.lock().unwrap().take() {
                let _ = tx.send(());
            }
        })),
        ..Default::default()
    };
    let handle2 = sup2.start_executor_with_hooks(cfg2, hooks2).await.unwrap();
    arm_executor(&handle2).await;
    panic_trigger.store(true, Ordering::Release);
    wait_until_async(Duration::from_secs(2), || handle2.is_in_safe_hold()).await;
    let h2_em = handle2.clone();
    let em2_task = tokio::task::spawn_blocking(move || h2_em.emergency_disable_and_join());
    tokio::task::spawn_blocking(move || {
        entered_rx2.recv_timeout(Duration::from_secs(2)).expect("entered blocked disable");
        obs_rx2.recv_timeout(Duration::from_millis(600)).expect("observer fired TimedOut");
    })
    .await
    .unwrap();
    assert_eq!(em2_task.await.unwrap(), PanicDisableOutcome::TimedOut);

    // Drop the LAST handle and supervisor while `release_tx2` is STILL HELD!
    let t_drop2 = Instant::now();
    tokio::task::spawn_blocking(move || {
        drop(handle2);
        drop(sup2);
    })
    .await
    .unwrap();
    assert!(
        t_drop2.elapsed() < Duration::from_millis(300),
        "dropping last handle after panic timeout blocked for {:?} (unbounded join!)",
        t_drop2.elapsed()
    );
    let _ = release_tx2.send(());
}
