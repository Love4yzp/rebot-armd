
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_capability_gates_legacy_slcan_preservation_zero_offset_no_sleep_and_sessions() {
    let clock = MockClock::new();

    // (a) Blocking CAN transport (`supports_rt = false`, `supports_flush = false`, like SlcanTransport):
    //   - Legacy `set_torque(true)` and `set_torque(false)` STILL SUCCEED!
    //   - Budgeted RT entry points fail closed with UNSUPPORTED!
    //   - `start_executor` rejects the unsupported driver and the writer keeps custody
    //     until it closes after confirmed disarm or enters SAFE-HOLD.
    let raw_blk = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_blk.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut bus_blk = CountingBus::new(raw_blk.clone(), Some(clock.clone()));
    bus_blk.supports_rt = false;
    bus_blk.supports_flush = false;
    let mut drv_blk = DamiaoArmDriver::new_without_timeout_check(bus_blk.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    drv_blk.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    drv_blk.read_joint_states().unwrap();
    drv_blk.check_mapping_ranges();
    // Legacy blocking set_torque(true/false) works cleanly!
    drv_blk.set_torque(true).expect("legacy blocking-transport set_torque(true) must succeed");
    for step in 0..3 {
        if step > 0 {
            clock.advance(Duration::from_millis(10));
        }
        raw_blk.with(|s| s.push_all_feedback());
        drv_blk.read_joint_states().unwrap();
    }
    drv_blk.set_torque(false).expect("legacy blocking-transport set_torque(false) must succeed");
    // Explicitly budgeted RT methods fail closed with UNSUPPORTED!
    let mut states_buf = Vec::new();
    let dl = clock.now() + Duration::from_millis(20);
    assert!(drv_blk.read_joint_states_budgeted(&mut states_buf, dl, 64).unwrap_err().to_string().contains("UNSUPPORTED"));
    assert!(drv_blk.begin_torque_budgeted(true, 0).unwrap_err().to_string().contains("UNSUPPORTED"));
    assert!(drv_blk.poll_torque_budgeted(dl, 64).unwrap_err().to_string().contains("UNSUPPORTED"));
    assert!(drv_blk.clear_fault_budgeted(dl).unwrap_err().to_string().contains("UNSUPPORTED"));

    let sup_blk = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_blk)));
    let err_blk = sup_blk
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await;
    assert!(
        matches!(err_blk, Err(ArmError::Rejected { status: 503, ref code, .. }) if code == "UNSUPPORTED_RT_DRIVER"),
        "expected 503 UNSUPPORTED_RT_DRIVER, got {:?}",
        err_blk.as_ref().err()
    );
    assert_eq!(sup_blk.owner_mode(), OWNER_FAILED);
    assert!(sup_blk.inner().read().await.driver.is_none());

    // (b1) MIT-configured profile hands over cleanly to OWNER_EXECUTOR (Adapter 4) and stops cleanly.
    let mut mit_cfg = ArmConfig::rebot_dm();
    let mut jt = armd::tracking::JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    jt.joints[0].strategy = armd::tracking::TrackingStrategy::Mit;
    jt.joints[0].kp = 10.0;
    jt.joints[0].kd = 0.5;
    jt.joints[0].effort_limit_nm = 5.0;
    jt.joints[0].hold_kp = Some(10.0);
    jt.joints[0].hold_kd = Some(0.5);
    mit_cfg.joint_tracking = Some(jt);
    let sup_mit = Arc::new(ArmSupervisor::new(mit_cfg));
    let exec_mit = sup_mit
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .expect("MIT-configured profile must hand over to executor (Adapter 4)");
    assert_eq!(sup_mit.owner_mode(), OWNER_EXECUTOR);
    tokio::task::spawn_blocking(move || exec_mit.stop_and_join())
        .await
        .expect("clean stop after MIT handoff");

    // (b2) Active gravity_comp session rejected at handoff with `409 TRANSFER_BLOCKED`, keeping OWNER_LEGACY
    // and leaving `gravity_comp` session state intact.
    let sup_gc = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    {
        let mut inner = sup_gc.inner().write().await;
        inner.gravity_comp = Some(armd::gravity_comp::GravityCompRun {
            phase: armd::gravity_comp::GravityCompPhase::Active,
            policy: armd::model::GravityCompPolicy::rebot_dm(),
            elapsed_s: 1.0,
            scale: 1.0,
            damping_kd: [0.2; 6],
            entry_pose: [0.0; 6],
            entry_torque: [0.0; 6],
            tau_ff: [0.0; 6],
            kp: [0.0; 6],
            kd: [0.2; 6],
            position: [0.0; 6],
            overspeed_count: 0,
            prev_measured: None,
            lease_generation: None,
            workspace_status: armd::gravity_comp::GravityCompWorkspaceStatus::Inside,
            workspace_cache_key: None,
        });
    }
    let err_gc = sup_gc
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await;
    assert!(
        matches!(err_gc, Err(ArmError::Rejected { status: 409, ref code, .. }) if code == "TRANSFER_BLOCKED"),
        "expected 409 TRANSFER_BLOCKED for active gravity_comp, got {:?}",
        err_gc.as_ref().err()
    );
    assert_eq!(sup_gc.owner_mode(), OWNER_LEGACY);
    assert!(sup_gc.inner().read().await.gravity_comp.is_some(), "rejected handoff must preserve gravity_comp");

    // (c) Normal `ArmSupervisor::with_driver(...)` (wrapped in `ZeroOffsetDriver`) -> `start_executor(...)`
    // propagates `set_rt_mode(true)` through `ZeroOffsetDriver`: injected `WouldBlock` on target TX
    // performs 1 attempt per frame and ZERO `clock_pause` sleeps!
    let raw_wb = FakeBus::new(&dm_limits());
    raw_wb.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let bus_wb = CountingBus::new(raw_wb.clone(), None);
    let pauses_wb = bus_wb.clock_pauses.clone();
    let mut drv_wb = DamiaoArmDriver::new_without_timeout_check(bus_wb.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_wb.read_joint_states().unwrap();
    drv_wb.check_mapping_ranges();
    let sup_wb = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_wb)));
    sup_wb.set_lease_enabled(false).await;
    sup_wb.register_ws_connection(1).await.unwrap();
    let h_wb = sup_wb
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(8)))
        .await
        .unwrap();
    let r_on = submit_broker_transition(&h_wb, 1, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&h_wb, r_on, Duration::from_secs(2)), Outcome::Completed);

    // Inject WouldBlock on TX; observe next release attempts TX ONCE with ZERO clock pauses!
    pauses_wb.store(0, Ordering::SeqCst);
    bus_wb.tx_seen.store(0, Ordering::SeqCst);
    raw_wb.with(|s| s.tx_stall = true);
    let step0 = h_wb.stats().steps.load(Ordering::Relaxed);
    wait_until_async(Duration::from_secs(1), || h_wb.stats().steps.load(Ordering::Relaxed) >= step0 + 2).await;
    assert_eq!(pauses_wb.load(Ordering::SeqCst), 0, "ZeroOffsetDriver->DamiaoArmDriver in RT mode must perform 0 clock_pause sleeps on WouldBlock");
    assert!(bus_wb.tx_seen.load(Ordering::SeqCst) >= 1, "expected at least one TX attempt under WouldBlock");
    raw_wb.with(|s| s.tx_stall = false);
    h_wb.stop_and_join();
}

#[test]
fn superseded_install_delivers_terminal_and_ack_strictly_after_publish() {
    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    inner.tick(0.02);

    let (mut engine, mut broker, _tw, _stop) =
        ReleaseEngine::new(BootId(42), Capacities { commands: 4, plans: 4, replies: 16 });
    inner.set_boot_id(BootId(42));
    let now = Instant::now();
    let deadline = now + Duration::from_secs(5);
    let auth = inner.authority(&engine.ctx(now));
    let start = inner.commanded_positions.clone();
    let mut q1 = start.clone();
    q1[0] += 0.15;
    let mut s1 = armd::rt_core::requests::motion::MotionPlanSnapshot::from_supervisor(&inner);
    s1.authority.deadline = deadline;
    let p1 = armd::rt_core::requests::motion::prepare_motion(
        &s1,
        &armd::rt_core::requests::motion::MotionRequest::jog(q1, Some(1.0), None),
    ).unwrap();
    let req1 = broker
        .submit(ClientId(1), 1, auth, deadline, Submit::Install(&move |slot: &mut PlanSlot| armd::rt_core::requests::motion::stage_jog(slot, &p1.slot)))
        .unwrap();
    let r1 = engine.step(&mut inner, || now, 0.02, now + Duration::from_millis(20), 1);
    assert!(r1.command.unwrap().1.is_ok());
    broker.poll(|_, _| true);

    // Release 2: submit req2 superseding active req1. Wrap `CoreOps` to assert the reply ring is
    // COMPLETELY EMPTY during `publish()`, proving NEITHER `Terminal(req1, Superseded)` NOR
    // `Ack(req2)` is delivered prior to Step 6 publication!
    let broker_shared = Arc::new(Mutex::new(broker));
    struct PublishCheckCore {
        inner: SupervisorInner,
        broker: Arc<Mutex<armd::rt_core::broker::Broker<PlanSlot>>>,
        replies_seen_at_publish: usize,
    }
    impl CoreOps for PublishCheckCore {
        fn authority(&self, ctx: &armd::rt_core::ops::CommitCtx) -> Authority { self.inner.authority(ctx) }
        fn planning_snapshot(&self, ctx: &armd::rt_core::ops::CommitCtx) -> PlanningSnapshot {
            self.inner.planning_snapshot(ctx)
        }
        fn apply_estop(&mut self) -> bool { self.inner.apply_estop() }
        fn apply_stop(&mut self) { self.inner.apply_stop(); }
        fn poll_hardware(&mut self, b: &ServiceBudget) -> HardwarePoll { self.inner.poll_hardware(b) }
        fn commit_primitive(
            &mut self,
            d: &armd::rt_core::broker::Descriptor,
            p: &Primitive,
            ctx: &armd::rt_core::ops::CommitCtx,
        ) -> Result<Committed, &'static str> {
            self.inner.commit_primitive(d, p, ctx)
        }
        fn commit_install_slot(
            &mut self,
            d: &armd::rt_core::broker::Descriptor,
            slot: &armd::rt_core::requests::motion::PreparedMotionSlot,
            ctx: &armd::rt_core::ops::CommitCtx,
        ) -> Result<Committed, armd::rt_core::ops::CommitRefusal> {
            self.inner.commit_install_slot(d, slot, ctx)
        }
        fn set_boot_id(&mut self, boot: BootId) { self.inner.set_boot_id(boot); }
        fn commit_immediate(
            &mut self,
            d: &armd::rt_core::broker::Descriptor,
            op: ImmediateOp,
            ctx: &armd::rt_core::ops::CommitCtx,
        ) -> Result<Committed, &'static str> {
            self.inner.commit_immediate(d, op, ctx)
        }
        fn commit_transition(
            &mut self,
            d: &armd::rt_core::broker::Descriptor,
            op: TransitionOp,
            ctx: &armd::rt_core::ops::CommitCtx,
        ) -> Result<Committed, &'static str> {
            self.inner.commit_transition(d, op, ctx)
        }
        fn consume_target(&mut self, f: &TargetFrame, ctx: &armd::rt_core::ops::CommitCtx) -> Result<(), Refusal> {
            self.inner.consume_target(f, ctx)
        }
        fn advance(&mut self, dt: f64, gen: u64) { self.inner.advance(dt, gen); }
        fn advance_output(&mut self, dt: f64, gen: u64) -> f64 { self.inner.advance_output(dt, gen) }
        fn publish(&mut self, ts: f64, gen: u64) {
            self.broker.lock().unwrap().poll(|_, _| {
                self.replies_seen_at_publish += 1;
                true
            });
            self.inner.publish(ts, gen);
        }
        fn now_timestamp(&self) -> f64 { self.inner.now_timestamp() }
        fn action_outcome(&self, action: armd::rt_core::broker::ActionId) -> Option<Outcome> {
            self.inner.action_outcome(action)
        }
    }

    let cur_start = inner.commanded_positions.clone();
    let mut q2 = cur_start.clone();
    q2[0] -= 0.05;
    let mut s2 = armd::rt_core::requests::motion::MotionPlanSnapshot::from_supervisor(&inner);
    s2.authority.deadline = deadline;
    let p2 = armd::rt_core::requests::motion::prepare_motion(
        &s2,
        &armd::rt_core::requests::motion::MotionRequest::jog(q2, Some(1.0), None),
    ).unwrap();
    let auth2 = inner.authority(&engine.ctx(now));
    let req2 = broker_shared
        .lock()
        .unwrap()
        .submit(ClientId(1), 2, auth2, deadline, Submit::Install(&move |slot: &mut PlanSlot| armd::rt_core::requests::motion::stage_jog(slot, &p2.slot)))
        .unwrap();
    let mut check_core = PublishCheckCore {
        inner,
        broker: broker_shared.clone(),
        replies_seen_at_publish: 0,
    };
    let r2 = engine.step(&mut check_core, || now, 0.02, now + Duration::from_millis(20), 2);
    assert!(r2.command.unwrap().1.is_ok());
    assert_eq!(
        check_core.replies_seen_at_publish, 0,
        "neither superseded Terminal nor deferred Ack may be emitted before Step 6 publish"
    );

    let mut replies = Vec::new();
    broker_shared.lock().unwrap().poll(|_, r| {
        replies.push(r);
        true
    });
    assert_eq!(replies.len(), 2, "{replies:?}");
    assert!(
        matches!(replies[0], Reply::Terminal { request, outcome: Outcome::Superseded, .. } if request == req1),
        "Terminal(old, Superseded) must strictly precede Ack(new): {replies:?}"
    );
    assert!(
        matches!(replies[1], Reply::Ack { request, .. } if request == req2),
        "Ack(new) must immediately follow Terminal(old, Superseded): {replies:?}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zero_alloc_steady_state_wakes_positive_control_commit_shutdown_and_stop_aware_persist() {
    // (a1) Mock steady-state enabled releases: 0 allocator calls (`lock_alloc_calls == 0`).
    let sup_mock = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    sup_mock.set_lease_enabled(false).await;
    sup_mock.enable_torque(sup_mock.capture_admission_stamp()).await.unwrap();
    let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg.alloc_timing = true;
    let h_mock = sup_mock.start_executor(cfg.clone()).await.unwrap();
    wait_until_async(Duration::from_secs(1), || h_mock.stats().steps.load(Ordering::Relaxed) >= 12).await;
    let mock_steady: Vec<u32> = sup_mock
        .tick_samples()
        .into_iter()
        .rev()
        .take(5)
        .map(|s| s.usage.lock_alloc_calls)
        .collect();
    assert_eq!(mock_steady.len(), 5);
    assert!(mock_steady.iter().all(|&c| c == 0), "mock steady-state allocated: {mock_steady:?}");
    // Driverless mock arm with torque on still confirms shutdown and commits `shutdown_and_join()`,
    // while `clear_fault()` invalidates any stale confirmation.
    assert!(sup_mock.request_shutdown().await.unwrap());
    assert_eq!(sup_mock.clear_fault().await.unwrap(), SafetyState::Idle);
    assert_eq!(h_mock.shutdown_and_join(), Err(OwnerError::ShutdownNotConfirmed));
    assert!(!h_mock.is_exited());
    assert!(sup_mock.request_shutdown().await.unwrap());
    h_mock.shutdown_and_join().unwrap();
    assert!(h_mock.is_exited());

    // (a2) SimArmDriver (both normal AND load_only_feedback): 0 allocator calls in enabled steady-state!
    for load_only in [false, true] {
        let init_q = vec![0.05, -0.02, 0.02, -0.02, 0.02, -0.02, 0.0];
        let sim = LoopbackSim::start(7, init_q);
        let drv = SimArmDriver::connect(&sim.addr, 7).unwrap().with_load_only_feedback(load_only);
        let sup_sim = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
        sup_sim.set_lease_enabled(false).await;
        sup_sim.register_ws_connection(1).await.unwrap();
        let h_sim = sup_sim.start_executor(cfg.clone()).await.unwrap();
        wait_until_async(Duration::from_secs(2), || {
            h_sim.observation().is_ok_and(|o| (o.positions[0] - 0.05).abs() < 1e-3)
        })
        .await;
        let req_on = submit_broker_transition(&h_sim, 1, TransitionOp::TorqueOn);
        assert_eq!(wait_broker_terminal(&h_sim, req_on, Duration::from_secs(2)), Outcome::Completed);
        let s0 = h_sim.stats().steps.load(Ordering::Relaxed);
        wait_until_async(Duration::from_secs(2), || h_sim.stats().steps.load(Ordering::Relaxed) >= s0 + 12).await;
        let sim_steady: Vec<u32> = sup_sim
            .tick_samples()
            .into_iter()
            .rev()
            .take(5)
            .map(|s| s.usage.lock_alloc_calls)
            .collect();
        assert_eq!(sim_steady.len(), 5);
        assert!(
            sim_steady.iter().all(|&c| c == 0),
            "SimArmDriver (load_only={load_only}) steady-state allocated: {sim_steady:?}"
        );
        h_sim.stop_and_join();
    }

    // (a3) DamiaoArmDriver<FakeBus> enabled steady-state (allocation-neutral FakeBus): 0 allocator calls!
    let bus_dm = FakeBus::new(&dm_limits());
    bus_dm.with(|s| {
        s.immediate_replies = true;
        s.record_tx_log = false;
        s.push_all_feedback();
    });
    let mut drv_dm = DamiaoArmDriver::new_without_timeout_check(bus_dm.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_dm.read_joint_states().unwrap();
    drv_dm.check_mapping_ranges();
    let sup_dm = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_dm)));
    sup_dm.set_lease_enabled(false).await;
    sup_dm.register_ws_connection(1).await.unwrap();
    let h_dm = sup_dm.start_executor(cfg.clone()).await.unwrap();
    let req_dm_on = submit_broker_transition(&h_dm, 1, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&h_dm, req_dm_on, Duration::from_secs(2)), Outcome::Completed);
    let dm_s0 = h_dm.stats().steps.load(Ordering::Relaxed);
    wait_until_async(Duration::from_secs(2), || h_dm.stats().steps.load(Ordering::Relaxed) >= dm_s0 + 12).await;
    let dm_steady: Vec<u32> = sup_dm
        .tick_samples()
        .into_iter()
        .rev()
        .take(5)
        .map(|s| s.usage.lock_alloc_calls)
        .collect();
    assert_eq!(dm_steady.len(), 5);
    assert!(dm_steady.iter().all(|&c| c == 0), "DamiaoArmDriver<FakeBus> steady-state allocated: {dm_steady:?}");
    h_dm.stop_and_join();

    // (b) Sub-release torque confirmation wake: 0 allocator calls across full wake body + positive control!
    let (drv_w, ..) = ThreadAuditDriver::new(7);
    let sup_w = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_w)));
    sup_w.set_lease_enabled(false).await;
    sup_w.register_ws_connection(1).await.unwrap();
    let inject_flag = Arc::new(AtomicBool::new(false));
    let hooks_w = PersistTestHooks {
        inject_wake_alloc_once: Some(inject_flag.clone()),
        ..Default::default()
    };
    let mut cfg_w = ExecutorConfig::for_tests(Duration::from_millis(10));
    cfg_w.alloc_timing = true;
    let h_w = sup_w.start_executor_with_hooks(cfg_w, hooks_w).await.unwrap();
    wait_until_async(Duration::from_secs(1), || h_w.stats().steps.load(Ordering::Relaxed) >= 4).await;
    let r_w1 = submit_broker_transition(&h_w, 1, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&h_w, r_w1, Duration::from_secs(2)), Outcome::Completed);
    assert!(h_w.stats().wakes.load(Ordering::Relaxed) >= 1, "expected >= 1 real sub-release wake");
    assert_eq!(
        h_w.stats().wake_alloc_calls.load(Ordering::Relaxed),
        0,
        "normal sub-release torque confirmation wake must do 0 alloc/free"
    );
    // Positive control: arm deliberate allocation inside the next wake -> MUST report wake_alloc_calls > 0!
    inject_flag.store(true, Ordering::Release);
    let r_w2 = submit_broker_transition(&h_w, 2, TransitionOp::TorqueOff);
    assert_eq!(wait_broker_terminal(&h_w, r_w2, Duration::from_secs(2)), Outcome::Completed);
    assert!(
        h_w.stats().wake_alloc_calls.load(Ordering::Relaxed) > 0,
        "positive control failed: deliberate wake allocation/free was not observed by wake_alloc_calls"
    );

    // (c) Atomic CommitShutdown: confirming shutdown while disabled, then clearing fault + rearming
    // MUST make `shutdown_and_join()` fail with `ShutdownNotConfirmed` WITHOUT stopping the executor!
    assert!(sup_w.request_shutdown().await.unwrap(), "shutdown confirms while torque is off");
    assert_eq!(sup_w.clear_fault().await.unwrap(), SafetyState::Idle);
    let r_rearm = submit_broker_transition(&h_w, 3, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&h_w, r_rearm, Duration::from_secs(2)), Outcome::Completed);
    assert_eq!(
        h_w.shutdown_and_join(),
        Err(OwnerError::ShutdownNotConfirmed),
        "stale shutdown confirmation must NOT stop executor after rearming"
    );
    assert!(!h_w.is_exited(), "executor must remain live when CommitShutdown rejects rearmed state");
    // Disabling + confirming shutdown again now commits and joins cleanly!
    let r_dis = submit_broker_transition(&h_w, 4, TransitionOp::TorqueOff);
    assert_eq!(wait_broker_terminal(&h_w, r_dis, Duration::from_secs(2)), Outcome::Completed);
    assert!(sup_w.request_shutdown().await.unwrap());
    h_w.shutdown_and_join().unwrap();
    assert!(h_w.is_exited());

    // (d) Stop-aware persistence lock: hold `config_write_lock()`, let persistence job reach lock
    // acquisition, call `stop_and_join()` WHILE STILL HOLDING `config_write_lock()` -> zero deadlock!
    let dir_dl = tempfile::tempdir().unwrap();
    let path_dl = dir_dl.path().join("gripper_calib_nolock_deadlock.json");
    let (sup_dl, _id_dl) = prepare_zero_check_supervisor(path_dl.clone()).await;
    let cw_lock = sup_dl.config_write_lock();
    let _cw_guard = cw_lock.lock().await;
    let h_dl = sup_dl
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    wait_until_async(Duration::from_secs(3), || {
        h_dl.observation().is_ok_and(|o| o.gripper_zero.as_ref().is_some_and(|g| g.state == "checked"))
    })
    .await;
    // Give `armd-persist` a moment to enter its stop-aware `config_write_mutex` wait loop, then tear down
    // on a blocking task WHILE `_cw_guard` is STILL HELD!
    tokio::time::sleep(Duration::from_millis(20)).await;
    let h_dl_stop = h_dl.clone();
    tokio::time::timeout(
        Duration::from_secs(2),
        tokio::task::spawn_blocking(move || h_dl_stop.stop_and_join()),
    )
    .await
    .expect("stop_and_join deadlocked while config_write_mutex was held!")
    .unwrap();
    assert!(!path_dl.exists());
}
