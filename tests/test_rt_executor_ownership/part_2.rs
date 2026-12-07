
impl ExecutorClock for ScriptedExecutorClock {
    fn now(&self) -> Instant {
        let ns = self.state.lock().unwrap().now_ns;
        self.base + Duration::from_nanos(ns)
    }

    fn now_ns(&self) -> u64 {
        self.state.lock().unwrap().now_ns
    }

    fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
        let mut s = self.state.lock().unwrap();
        if s.now_ns >= target_ns {
            self.cv.notify_all();
            return false;
        }
        while !stop.load(Ordering::Acquire) && s.now_ns < target_ns && s.limit_ns < target_ns {
            s.waiting_for_ns = Some(target_ns);
            self.cv.notify_all();
            s = self.cv.wait(s).unwrap();
        }
        s.waiting_for_ns = None;
        if !stop.load(Ordering::Acquire) && s.now_ns < target_ns {
            s.now_ns = target_ns;
        }
        self.cv.notify_all();
        true
    }

    fn sleep(&self, dur: Duration, stop: &AtomicBool) {
        if stop.load(Ordering::Acquire) {
            return;
        }
        let mut s = self.state.lock().unwrap();
        let add_ns = dur.as_nanos().min(u128::from(u64::MAX)) as u64;
        s.now_ns = s.now_ns.saturating_add(add_ns);
        self.cv.notify_all();
    }

    fn wake(&self) {
        let _guard = self.state.lock().unwrap();
        self.cv.notify_all();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn release_clock_tracks_skipped_releases_and_preserves_real_dt_across_wakes() {
    let clock = ScriptedExecutorClock::new();
    let (drv, ..) = ThreadAuditDriver::new(7);
    let drv = drv.with_clock(clock.clone());
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.register_ws_connection(1).await.unwrap();
    let delay = Arc::new(Mutex::new(None));
    let hooks = PersistTestHooks {
        release_delay_once: Some(delay.clone()),
        clock: Some(clock.clone()),
        ..Default::default()
    };
    let handle = sup
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(10)), hooks)
        .await
        .unwrap();

    // Let 2 clean releases run (10ms, 20ms), then inject a 45ms overrun (> 4 periods) on release 3.
    clock.advance_limit_to(20_000_000);
    clock.wait_until_parked_at(30_000_000, Duration::from_secs(2));
    assert_eq!(handle.stats().steps.load(Ordering::Relaxed), 2);

    *delay.lock().unwrap() = Some(Duration::from_millis(45));
    let steps_before = handle.stats().steps.load(Ordering::Relaxed);
    // Release 3 starts at 30ms and overruns by 45ms -> ends at 75ms; release 4 runs immediately at
    // 75ms (skipping 40/50/60/70 -> skipped = 3, dt = 45ms), then 80ms, 90ms, 100ms realign on grid.
    clock.advance_limit_to(100_000_000);
    clock.wait_until_parked_at(110_000_000, Duration::from_secs(2));
    assert!(handle.stats().steps.load(Ordering::Relaxed) >= steps_before + 3);

    let skipped = handle.stats().skipped_releases.load(Ordering::Relaxed);
    assert!(skipped >= 2, "expected skipped_releases >= 2 after 45ms overrun on 10ms period, got {skipped}");
    let samples = sup.tick_samples();
    assert!(
        samples.iter().any(|s| s.period_us >= 40_000),
        "expected real elapsed dt >= 40ms after overrun; samples={:?}",
        samples.iter().map(|s| s.period_us).collect::<Vec<_>>()
    );

    // Obtain current broker authority without racing the parked executor thread, then park
    // cleanly at the next release boundary before submitting `TorqueOn`.
    let snap_task = tokio::task::spawn_blocking({
        let h = handle.clone();
        move || h.planning_snapshot().unwrap()
    });
    let mut limit_ns = 110_000_000u64;
    let snap = loop {
        clock.advance_limit_to(limit_ns);
        clock.wait_until_parked_at(limit_ns + 10_000_000, Duration::from_secs(2));
        if snap_task.is_finished() {
            break snap_task.await.unwrap();
        }
        limit_ns += 10_000_000;
    };

    // Sub-release torque confirmation wake (confirm_delay = 14ms on a 10ms period -> committed at
    // Release N with wake at N + 14ms -> fires 4ms into Release N+1 as a genuine sub-release wake!)
    // must execute at least 1 measured wake and NOT collapse the release `dt` spanning that wake!
    let wakes_before = handle.stats().wakes.load(Ordering::Relaxed);
    let steps_before_wake = handle.stats().steps.load(Ordering::Relaxed);
    let samples_before_wake = sup.tick_samples().len();
    let req = {
        let deadline = clock.now() + Duration::from_secs(5);
        let mut b = handle.broker().lock().unwrap();
        b.submit(ClientId(1), 1, snap.authority, deadline, Submit::Transition(TransitionOp::TorqueOn))
            .unwrap()
    };
    // Advance 5 releases (+50ms): commit, poll + sub-release wake (+14ms), and 3 post-wake releases.
    clock.advance_limit_to(limit_ns + 50_000_000);
    assert_eq!(wait_broker_terminal(&handle, req, Duration::from_secs(2)), Outcome::Completed);
    clock.wait_until_parked_at(limit_ns + 60_000_000, Duration::from_secs(2));
    let wakes_after = handle.stats().wakes.load(Ordering::Relaxed);
    assert!(
        wakes_after > wakes_before,
        "expected a genuine sub-release wake (wakes {wakes_before} -> {wakes_after})"
    );
    let steps_after_wake = handle.stats().steps.load(Ordering::Relaxed);
    let min_wake_samples = (steps_after_wake.saturating_sub(steps_before_wake) as usize).max(2);
    // Slice the exact non-empty diagnostic window produced strictly across the injected wake.
    let all_samples = sup.tick_samples();
    let recent: Vec<u32> = all_samples[samples_before_wake..]
        .iter()
        .map(|s| s.period_us)
        .collect();
    assert!(
        recent.len() >= min_wake_samples,
        "wake diagnostic window must be non-empty and cover the injected wake (got {} < {}): {recent:?}",
        recent.len(),
        min_wake_samples
    );
    assert!(
        recent.iter().all(|&p| p >= 7_000),
        "sub-release wake reset release dt below ~10ms period: {recent:?}"
    );
    handle.stop_and_join();
}

// ============================================================================
// 7. Lock-serialized per-waiter E-stop (> 64 epochs, handoff race, saturated maint)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn estop_registry_pins_over_64_distinct_epochs_and_survives_handoff() {
    // (a) Concurrent Legacy -> Executor handoff with TWO E-stop callers waiting on `inner.write()`.
    let sup_handoff = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let hold = sup_handoff.inner().write().await;
    let s1 = sup_handoff.clone();
    let e1 = tokio::spawn(async move { s1.trigger_e_stop_checked().await });
    let s2 = sup_handoff.clone();
    let e2 = tokio::spawn(async move { s2.trigger_e_stop_checked().await });
    tokio::time::sleep(Duration::from_millis(15)).await;
    let s3 = sup_handoff.clone();
    let xfer = tokio::spawn(async move {
        s3.start_executor(ExecutorConfig::for_tests(Duration::from_millis(4))).await
    });
    tokio::time::sleep(Duration::from_millis(15)).await;
    drop(hold);

    let (r1, r2, h_res) = tokio::time::timeout(Duration::from_secs(3), async {
        tokio::join!(e1, e2, xfer)
    })
    .await
    .expect("handoff + concurrent E-stop callers must never hang");
    let (st1, ep1) = r1.unwrap().expect("first E-stop resolved cleanly");
    let (st2, ep2) = r2.unwrap().expect("second E-stop resolved cleanly");
    assert_eq!(st1, SafetyState::EStop);
    assert_eq!(st2, SafetyState::EStop);
    assert!(ep1 > 0 && ep2 >= ep1);
    let handle = h_res.unwrap().expect("executor transfer succeeded");

    // (b) 66 distinct applied E-stops (> ESTOP_ACK_CAPACITY = 64), each pinned to its exact epoch!
    let mut prev_epoch = ep2;
    for _ in 0..66 {
        assert_eq!(sup_handoff.clear_fault().await.unwrap(), SafetyState::Idle);
        let (st, ep) = sup_handoff.trigger_e_stop_checked().await.expect("E-stop pinned");
        assert_eq!(st, SafetyState::EStop);
        assert!(ep > prev_epoch, "epoch must strictly advance across distinct E-stops ({ep} <= {prev_epoch})");
        prev_epoch = ep;
    }

    // (c) E-stop succeeds promptly even while maintenance queue is actively busy.
    assert_eq!(sup_handoff.clear_fault().await.unwrap(), SafetyState::Idle);
    let mut maint_futs = Vec::new();
    for _ in 0..16 {
        let h = handle.clone();
        maint_futs.push(tokio::spawn(async move { h.call_maintenance_async(MaintenanceOp::Observation).await }));
    }
    let (st, ep) = tokio::time::timeout(Duration::from_secs(2), sup_handoff.trigger_e_stop_checked())
        .await
        .expect("E-stop must not stall behind maintenance traffic")
        .unwrap();
    assert_eq!(st, SafetyState::EStop);
    assert!(ep > prev_epoch);
    for f in maint_futs {
        let _ = f.await;
    }
    handle.stop_and_join();
}

// ============================================================================
// 8. Bounded `clear_fault_budgeted` semantics
// ============================================================================

#[test]
fn bounded_clear_fault_budgeted_deadlines_flush_estop_and_latch_preservation() {
    let clock = MockClock::new();
    let raw_bus = FakeBus::with_clock(&dm_limits(), clock.clone());

    // (a) Transport without bounded flush fails closed with UNSUPPORTED.
    let mut no_flush_bus = CountingBus::new(raw_bus.clone(), Some(clock.clone()));
    no_flush_bus.supports_flush = false;
    let mut drv_nf = DamiaoArmDriver::new_without_timeout_check(no_flush_bus, vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    assert!(
        drv_nf
            .clear_fault_budgeted(clock.now() + Duration::from_millis(50))
            .unwrap_err()
            .to_string()
            .contains("UNSUPPORTED")
    );

    // (b) Already-expired deadline returns Timeout immediately.
    let bus = CountingBus::new(raw_bus.clone(), Some(clock.clone()));
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    clock.advance(Duration::from_millis(10));
    let past = clock.now() - Duration::from_millis(1);
    assert!(matches!(drv.clear_fault_budgeted(past), Err(ArmDriverError::Transport(TransportError::Timeout))));

    // (c) Stalled final flush advancing MockClock past deadline returns Timeout.
    bus.stall_flush.store(true, Ordering::Release);
    let err_stall = drv.clear_fault_budgeted(clock.now() + Duration::from_millis(5));
    assert!(matches!(err_stall, Err(ArmDriverError::Transport(TransportError::Timeout))), "{err_stall:?}");
    bus.stall_flush.store(false, Ordering::Release);

    // (d) Mid-reset E-stop aborts remaining transmits with ESTOP_INHIBITED.
    let estop_req = Arc::new(std::sync::atomic::AtomicU64::new(0));
    let estop_applied = Arc::new(std::sync::atomic::AtomicU64::new(0));
    let mut bus_es = CountingBus::new(raw_bus.clone(), Some(clock.clone()));
    bus_es.estop_on_tx = Some((estop_req.clone(), 2));
    let tx_seen_es = bus_es.tx_seen.clone();
    let mut drv_es = DamiaoArmDriver::new_without_timeout_check(bus_es, vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_es.set_estop_gate(armd::rt_core::urgent::EstopGate::new(estop_req, estop_applied));
    let err_es = drv_es.clear_fault_budgeted(clock.now() + Duration::from_millis(50)).unwrap_err();
    assert!(err_es.to_string().contains(armd::driver::ESTOP_INHIBITED), "{err_es:?}");
    assert_eq!(tx_seen_es.load(Ordering::Relaxed), 2, "must abort remaining transmits after E-stop on frame 2");

    // (e) Preserve fault latch after reset write until next fresh fault-free feedback poll!
    let raw_bus2 = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_bus2.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv2 = DamiaoArmDriver::new_without_timeout_check(raw_bus2.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv2.read_joint_states().unwrap();
    drv2.check_mapping_ranges();

    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv2));
    inner.lease_enabled = false;
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    // Inject motor 0 over-temperature error and poll -> latches hardware fault.
    raw_bus2.with(|s| {
        s.motors[0].state_override = Some(0x0A);
        s.push_all_feedback();
    });
    inner.tick(0.02);
    assert!(matches!(inner.safety.state(), SafetyState::Fault(_)), "{:?}", inner.safety.state());

    // Clear motor error on fake motor, then call `clear_fault_executor` BEFORE fresh feedback arrives:
    // the reset frame goes out, but cached status is still 0x0A -> MUST refuse clear until fresh poll!
    raw_bus2.with(|s| s.motors[0].state_override = None);
    let still_faulted = inner.clear_fault_executor(clock.now() + Duration::from_millis(50));
    assert!(
        still_faulted.is_err(),
        "clear_fault_executor must preserve fault latch until fresh fault-free feedback arrives: {still_faulted:?}"
    );
    assert!(matches!(inner.safety.state(), SafetyState::Fault(_)));

    // Push K=3 fresh fault-free feedback ticks spanning >= 20 ms -> now `clear_fault_executor` clears cleanly to Idle!
    for step in 0..3 {
        if step > 0 {
            clock.advance(Duration::from_millis(10));
        }
        raw_bus2.with(|s| s.push_all_feedback());
        let poll = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
        assert!(poll.feedback_valid);
    }
    let cleared = inner.clear_fault_executor(clock.now() + Duration::from_millis(50));
    assert_eq!(cleared.unwrap(), SafetyState::Idle);
}

// ============================================================================
// 9. Parity across mock, SimArmDriver UDP loopback, and DamiaoArmDriver<FakeBus>
//    + router middleware allowlist
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn parity_sim_udp_loopback_and_damiao_and_router_allowlist() {
    // (a) SimArmDriver UDP loopback (`127.0.0.1:0`): Legacy vs Executor parity for publication,
    // torque confirmation, refused shutdown while torqued, recovery, and confirmed shutdown.
    let init_q = vec![0.05, -0.02, 0.02, -0.02, 0.02, -0.02, 0.0];
    let sim_leg = LoopbackSim::start(7, init_q.clone());
    let drv_leg = SimArmDriver::connect(&sim_leg.addr, 7).unwrap();
    let sup_leg = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_leg)));
    sup_leg.set_lease_enabled(false).await;
    for _ in 0..10 {
        sup_leg.control_tick(0.02).await;
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    sup_leg.enable_torque(sup_leg.capture_admission_stamp()).await.expect("legacy sim enable");
    let obs_leg = sup_leg.observation().await.unwrap();
    assert!((obs_leg.positions[0] - 0.05).abs() < 1e-3);
    assert!(obs_leg.is_torqued);
    assert!(!sup_leg.request_shutdown().await.unwrap());
    assert_eq!(sup_leg.clear_fault().await.unwrap(), SafetyState::Idle);
    sup_leg.disable_torque().await.expect("legacy sim disable");
    assert!(sup_leg.request_shutdown().await.unwrap());

    // Same trace under Executor with SimArmDriver over UDP loopback (`127.0.0.1:0`).
    let sim_exec = LoopbackSim::start(7, init_q.clone());
    let drv_exec = SimArmDriver::connect(&sim_exec.addr, 7).unwrap();
    let sup_exec = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_exec)));
    sup_exec.set_lease_enabled(false).await;
    sup_exec.register_ws_connection(1).await.unwrap();
    let h_sim = sup_exec
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    // Wait until UDP state feedback arrives and publishes.
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        if let Ok(obs) = sup_exec.observation().await {
            if (obs.positions[0] - 0.05).abs() < 1e-3 {
                break;
            }
        }
        assert!(Instant::now() < deadline, "sim UDP feedback did not publish under executor");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let req_on = submit_broker_transition(&h_sim, 1, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&h_sim, req_on, Duration::from_secs(2)), Outcome::Completed);
    // Publication runs strictly BEFORE terminal delivery (both in Step 6->7 and sub-release wakes),
    // so the very first observation read after `Outcome::Completed` MUST already report `is_torqued == true`.
    assert!(sim_exec.enabled.load(Ordering::Acquire));
    let obs_exec = sup_exec.observation().await.expect("observation available immediately on terminal");
    assert!(obs_exec.is_torqued, "transition terminal was delivered before publishing is_torqued=true");
    assert_eq!(obs_exec.is_torqued, obs_leg.is_torqued);
    assert!((obs_exec.positions[0] - obs_leg.positions[0]).abs() < 1e-3);
    assert!(!sup_exec.request_shutdown().await.unwrap());
    assert!(!h_sim.is_exited());
    assert_eq!(sup_exec.clear_fault().await.unwrap(), SafetyState::Idle);
    let req_off = submit_broker_transition(&h_sim, 2, TransitionOp::TorqueOff);
    assert_eq!(wait_broker_terminal(&h_sim, req_off, Duration::from_secs(2)), Outcome::Completed);
    assert!(sup_exec.request_shutdown().await.unwrap());
    h_sim.shutdown_and_join().unwrap();
    assert!(h_sim.is_exited());

    // (b) DamiaoArmDriver<FakeBus> under Executor: enable failure, clear, confirmed enable,
    // refused shutdown -> recover -> disable -> confirmed shutdown on the SAME handle, plus
    // watchdog park on expired lease!
    let bus = FakeBus::new(&dm_limits());
    bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    dm.read_joint_states().unwrap();
    dm.check_mapping_ranges();
    let cfg = ArmConfig { lease_timeout_ms: 80, ..ArmConfig::rebot_dm() };
    let sup_dm = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(dm)));
    sup_dm.set_lease_enabled(false).await;
    sup_dm.register_ws_connection(1).await.unwrap();
    let h_dm = sup_dm
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    wait_until_async(Duration::from_secs(1), || h_dm.stats().steps.load(Ordering::Relaxed) >= 2).await;

    // Enable failure when motor 4 is silent.
    bus.with(|s| s.motors[3].silent = true);
    let r_fail = submit_broker_transition(&h_dm, 1, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&h_dm, r_fail, Duration::from_secs(2)), Outcome::Failed("ENABLE_FAILED"));
    bus.with(|s| {
        s.motors[3].silent = false;
        s.push_all_feedback();
    });
    wait_until_async(Duration::from_secs(1), || h_dm.stats().steps.load(Ordering::Relaxed) >= 6).await;
    assert_eq!(sup_dm.clear_fault().await.unwrap(), SafetyState::Idle);

    // Enable succeeds once motor 4 responds.
    let r_ok = submit_broker_transition(&h_dm, 2, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&h_dm, r_ok, Duration::from_secs(2)), Outcome::Completed);

    // Refused shutdown while torqued keeps executor live; recover + disable + retry confirms!
    assert!(!sup_dm.request_shutdown().await.unwrap());
    assert_eq!(h_dm.shutdown_and_join(), Err(OwnerError::ShutdownNotConfirmed));
    assert_eq!(sup_dm.clear_fault().await.unwrap(), SafetyState::Idle);
    let r_off = submit_broker_transition(&h_dm, 3, TransitionOp::TorqueOff);
    assert_eq!(wait_broker_terminal(&h_dm, r_off, Duration::from_secs(2)), Outcome::Completed);
    assert!(sup_dm.request_shutdown().await.unwrap());
    h_dm.shutdown_and_join().unwrap();

    // (c) Mock watchdog park parity: start BOTH Legacy and Executor from a genuinely moved pose
    // away from resting, verify both actively move along the park trajectory while torqued (never
    // immediately disabling at the start pose), and compare their final resting pose & state!
    let wd_cfg = ArmConfig { lease_timeout_ms: 40, ..ArmConfig::rebot_dm() };
    let resting = wd_cfg.resting_positions().to_vec();
    let max_dist = |a: &[f32], b: &[f32]| -> f32 {
        a.iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0.0f32, f32::max)
    };
    assert!(
        max_dist(&INSPECT, &resting) > 0.5,
        "watchdog park test must start from a moved pose far from resting: start={INSPECT:?}, resting={resting:?}"
    );

    // Reference Legacy watchdog park trace from the moved pose.
    let sup_wd_leg = Arc::new(ArmSupervisor::new(wd_cfg.clone()));
    {
        let mut inner = sup_wd_leg.inner().write().await;
        inner.lease_enabled = true;
        inner.acquire_lease("wd-client").unwrap();
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    }
    tokio::time::sleep(Duration::from_millis(60)).await;
    let mut saw_motion_leg = false;
    let mut final_leg = None;
    for _ in 0..400 {
        let obs = sup_wd_leg.tick(0.02).await;
        if obs.is_torqued && max_dist(&obs.positions, &INSPECT) > 0.1 {
            saw_motion_leg = true;
        }
        if !obs.is_torqued && obs.safety_state == SafetyState::Idle {
            final_leg = Some(obs);
            break;
        }
    }
    let final_leg = final_leg.expect("legacy watchdog park did not complete");
    assert!(saw_motion_leg, "legacy watchdog park must move away from start pose while torqued");
    assert!(
        max_dist(&final_leg.positions, &resting) < 0.02,
        "legacy watchdog park did not reach resting pose: got={:?}, resting={resting:?}",
        final_leg.positions
    );

    // Executor watchdog park trace from the exact same moved pose.
    let sup_wd = Arc::new(ArmSupervisor::new(wd_cfg));
    {
        let mut inner = sup_wd.inner().write().await;
        inner.lease_enabled = true;
        inner.acquire_lease("wd-client").unwrap();
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    }
    let h_wd = sup_wd
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    let wd_deadline = Instant::now() + Duration::from_secs(8);
    let mut saw_motion_exec = false;
    let mut last_obs = None;
    let final_exec = loop {
        if let Ok(obs) = sup_wd.observation().await {
            if obs.is_torqued && max_dist(&obs.positions, &INSPECT) > 0.1 {
                saw_motion_exec = true;
            }
            if !obs.is_torqued && obs.safety_state == SafetyState::Idle {
                break obs;
            }
            last_obs = Some((obs.is_torqued, obs.safety_state, obs.positions));
        }
        assert!(Instant::now() < wd_deadline, "watchdog park did not complete under executor; last_obs={last_obs:?}");
        tokio::time::sleep(Duration::from_millis(5)).await;
    };
    assert!(
        saw_motion_exec,
        "executor watchdog park disabled without moving along park trajectory from start pose"
    );
    assert!(
        max_dist(&final_exec.positions, &resting) < 0.02,
        "executor watchdog park did not reach resting pose: got={:?}, resting={resting:?}",
        final_exec.positions
    );
    assert!(
        max_dist(&final_exec.positions, &final_leg.positions) < 0.02,
        "executor watchdog park diverged from legacy trace: exec={:?}, legacy={:?}",
        final_exec.positions,
        final_leg.positions
    );

    // (d) Router middleware allowlist check in `OWNER_EXECUTOR`.
    let app = create_router_with_auth(sup_wd.clone(), OperatorAuth::disabled());
    let obs_resp = app
        .clone()
        .oneshot(Request::builder().uri("/api/v1/observation").body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(obs_resp.status(), StatusCode::OK);

    let diag_resp = app
        .clone()
        .oneshot(Request::builder().uri("/api/v1/diagnostics/tick").body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(diag_resp.status(), StatusCode::OK);

    let estop_resp = app
        .clone()
        .oneshot(Request::builder().method("POST").uri("/api/v1/safety/e_stop").body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(estop_resp.status(), StatusCode::OK);

    // PR L2 enables REST `/api/v1/torque` through the executor gate (serving the connection-lease
    // conflict from `StateHub`), while unmigrated motion routes still return 503 EXECUTOR_ROUTING_PENDING.
    let torque_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/torque")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"enable":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(torque_resp.status(), StatusCode::CONFLICT);
    let torque_body = axum::body::to_bytes(torque_resp.into_body(), 4096).await.unwrap();
    assert!(String::from_utf8_lossy(&torque_body).contains("LEASE_REQUIRED"), "{torque_body:?}");

    let jog_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/api/v1/motion/jog")
                .header("content-type", "application/json")
                .body(Body::from(r#"{"target_positions":[0,0,0,0,0,0,0]}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(jog_resp.status(), StatusCode::CONFLICT);
    let jog_body = axum::body::to_bytes(jog_resp.into_body(), 4096).await.unwrap();
    assert!(String::from_utf8_lossy(&jog_body).contains("LEASE_REQUIRED"), "{jog_body:?}");

    let unregistered_resp = app
        .clone()
        .oneshot(
            Request::builder()
                .method("POST")
                .uri(armd::gripper_calib::CALIBRATE_PATH)
                .header("content-type", "application/json")
                .body(Body::from("{}"))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(unregistered_resp.status(), StatusCode::NOT_FOUND);

    // Stage 3 §2 A1: `/api/v1/ws` is allowed through the executor gate (for WS E-stop and
    // urgent Stop); a plain HTTP GET without WS upgrade headers fails WebSocket extraction
    // rather than `503 EXECUTOR_ROUTING_PENDING`.
    let ws_resp = app
        .oneshot(Request::builder().uri("/api/v1/ws").body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_ne!(ws_resp.status(), StatusCode::SERVICE_UNAVAILABLE);

    h_wd.stop_and_join();
}

// ============================================================================
// 10. Two-phase off-thread persistence (all outcomes + B1 + Persistence #5)
// ============================================================================

async fn prepare_zero_check_supervisor(path: std::path::PathBuf) -> (Arc<ArmSupervisor>, u64) {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let action_id = {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.measured_positions[6] = -0.05;
        inner.commanded_positions[6] = -0.05;
        inner.target_positions[6] = -0.05;
        inner.gripper_calib_path = Some(path);
        inner.set_mock_gripper_stall_offset(Some(0.05));
        let epoch = inner.safety.epoch_id();
        let (id, _) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper_zero_check(__a, &json!({"threshold_rad": 0.10, "store_offset": true}), epoch)) } }
            .unwrap();
        id
    };
    (sup, action_id)
}

async fn wait_action_terminal(handle: &RtExecutorHandle, action_id: u64) -> armd::motion::ActionStatus {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Ok(obs) = handle.observation_async().await {
            if let Some(a) = obs.action {
                if a.id == action_id && !a.is_running() {
                    return a;
                }
            }
        }
        assert!(Instant::now() < deadline, "action {action_id} did not terminate in time");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn two_phase_persistence_success_and_dir_sync_unconfirmed() {
    // (a) Durable success.
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("gripper_calib.json");
    let (sup, id) = prepare_zero_check_supervisor(path.clone()).await;
    let h = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    let a = wait_action_terminal(&h, id).await;
    assert_eq!(a.state, "done", "{a:?}");
    assert_eq!(a.durability_confirmed, Some(true), "{a:?}");
    assert!(path.exists());
    let file_json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    assert!((file_json["offset_rad"].as_f64().unwrap() - 0.05).abs() < 1e-3);
    assert!(!h.planning_snapshot().unwrap().config_inhibited);
    h.stop_and_join();

    // (b) Staging dir-sync EIO -> MUST NOT activate: keeps OLD policy active, releases hold
    //     (Cleared, never Reconciling because official file is untouched), unlinks `.pending`,
    //     and fails action with PERSIST_FAILED + durability_warning.
    let dir2 = tempfile::tempdir().unwrap();
    let path2 = dir2.path().join("gripper_calib.json");
    let (sup2, id2) = prepare_zero_check_supervisor(path2.clone()).await;
    let hooks = PersistTestHooks {
        dir_sync_override: Some(Arc::new(|_| Err(std::io::Error::other("simulated EIO")))),
        ..Default::default()
    };
    let h2 = sup2
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
        .await
        .unwrap();
    let a2 = wait_action_terminal(&h2, id2).await;
    assert_eq!(a2.state, "failed", "{a2:?}");
    assert_eq!(a2.code.as_deref(), Some("PERSIST_FAILED"), "{a2:?}");
    assert_eq!(a2.durability_confirmed, Some(false), "{a2:?}");
    assert!(a2.durability_warning.as_deref().unwrap_or("").contains("simulated EIO"), "{a2:?}");
    // The candidate is staged at `.pending`; it never reaches the official path unactivated.
    assert!(!path2.exists(), "dir-sync failure must not publish the official file");
    assert!(
        !h2.planning_snapshot().unwrap().config_inhibited,
        "staging dir-sync failure with untouched official file must clear hold, never leave Reconciling"
    );
    wait_until_async(Duration::from_secs(2), || {
        !armd::gripper_calib::pending_path_for(&path2).exists()
    })
    .await;
    assert!(
        !armd::gripper_calib::pending_path_for(&path2).exists(),
        "staging dir-sync failure must unlink .pending"
    );
    let pub2 = sup2.published_config().await.unwrap();
    assert_eq!(pub2.gripper_calib_offset, None, "old policy must remain active after dir-sync failure");
    h2.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn two_phase_persistence_revocation_before_and_after_rename_and_disconnects() {
    // (c) Revocation BEFORE grant: hold `config_write_lock` so worker waits before staging/reserving,
    // trigger E-stop, release lock -> disk file untouched and hold Cleared (not Reconciling).
    let dir_c = tempfile::tempdir().unwrap();
    let path_c = dir_c.path().join("gripper_calib.json");
    let (sup_c, _id_c) = prepare_zero_check_supervisor(path_c.clone()).await;
    let cw_lock = sup_c.config_write_lock();
    let cw_guard = cw_lock.lock().await;
    let h_c = sup_c
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    // Wait until zero_check reaches stall (checked) and pushes its persist job.
    let dl = Instant::now() + Duration::from_secs(3);
    loop {
        let obs = h_c.observation_async().await.unwrap();
        if obs.gripper_zero.as_ref().is_some_and(|g| g.state == "checked") {
            break;
        }
        assert!(Instant::now() < dl, "zero_check did not reach stall");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    sup_c.trigger_e_stop_checked().await.unwrap();
    drop(cw_guard);
    tokio::time::sleep(Duration::from_millis(60)).await;
    assert!(!path_c.exists(), "revocation before grant must not rename file onto disk");
    assert!(!h_c.planning_snapshot().unwrap().config_inhibited, "hold must be Cleared, not Reconciling");
    h_c.stop_and_join();

    // (d1) Pre-rename revocation (fresh owner VerifyAuthority before rename): barrier after grant
    // before rename -> trigger E-stop -> allow VerifyAuthority -> file NOT renamed, hold Cleared!
    let dir_d = tempfile::tempdir().unwrap();
    let path_d = dir_d.path().join("gripper_calib.json");
    let (sup_d, id_d) = prepare_zero_check_supervisor(path_d.clone()).await;
    let (at_barrier_tx, at_barrier_rx) = mpsc::sync_channel::<()>(1);
    let (go_tx, go_rx) = mpsc::sync_channel::<()>(1);
    let go_rx = Arc::new(Mutex::new(go_rx));
    let hooks_d = PersistTestHooks {
        after_grant_before_rename: Some(Arc::new(move || {
            let _ = at_barrier_tx.send(());
            let _ = go_rx.lock().unwrap().recv();
            false
        })),
        ..Default::default()
    };
    let h_d = sup_d
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_d)
        .await
        .unwrap();
    at_barrier_rx.recv_timeout(Duration::from_secs(3)).unwrap();
    sup_d.trigger_e_stop_checked().await.unwrap();
    go_tx.send(()).unwrap();
    let a_d = wait_action_terminal(&h_d, id_d).await;
    assert!(matches!(a_d.state.as_str(), "failed" | "cancelled"), "{a_d:?}");
    wait_until_async(Duration::from_secs(2), || {
        h_d.planning_snapshot().is_ok_and(|s| !s.config_inhibited)
    })
    .await;
    assert!(!path_d.exists(), "pre-rename VerifyAuthority must abort before rename");
    h_d.stop_and_join();

    // (d2) Post-staging revocation: barrier after `.pending` rename + dir-sync before activate ->
    // trigger E-stop -> allow activate -> official file untouched, `.pending` unlinked, live policy
    // unchanged, action fails with ESTOP_ACTIVE, E-stop stays latched, and hold is Cleared.
    let dir_d2 = tempfile::tempdir().unwrap();
    let path_d2 = dir_d2.path().join("gripper_calib.json");
    let (sup_d2, id_d2) = prepare_zero_check_supervisor(path_d2.clone()).await;
    let (at_b2_tx, at_b2_rx) = mpsc::sync_channel::<()>(1);
    let (go2_tx, go2_rx) = mpsc::sync_channel::<()>(1);
    let go2_rx = Arc::new(Mutex::new(go2_rx));
    let hooks_d2 = PersistTestHooks {
        after_rename_before_activate: Some(Arc::new(move || {
            let _ = at_b2_tx.send(());
            let _ = go2_rx.lock().unwrap().recv();
            false
        })),
        ..Default::default()
    };
    let h_d2 = sup_d2
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_d2)
        .await
        .unwrap();
    at_b2_rx.recv_timeout(Duration::from_secs(3)).unwrap();
    sup_d2.trigger_e_stop_checked().await.unwrap();
    go2_tx.send(()).unwrap();
    let a_d2 = wait_action_terminal(&h_d2, id_d2).await;
    assert_eq!(a_d2.state, "failed", "{a_d2:?}");
    assert_eq!(a_d2.code.as_deref(), Some("ESTOP_ACTIVE"), "{a_d2:?}");
    wait_until_async(Duration::from_secs(2), || {
        h_d2.planning_snapshot().is_ok_and(|s| !s.config_inhibited)
    })
    .await;
    assert_eq!(
        sup_d2.observation().await.unwrap().safety_state,
        SafetyState::EStop,
        "E-stop latch must remain untouched after activation refusal"
    );
    assert!(!path_d2.exists(), "refused candidate must not reach the official path");
    wait_until_async(Duration::from_secs(2), || !armd::gripper_calib::pending_path_for(&path_d2).exists()).await;
    assert!(!armd::gripper_calib::pending_path_for(&path_d2).exists(), "refused candidate must be unlinked");
    h_d2.stop_and_join();

    // (e) Worker disconnect BEFORE staging rename (official file untouched) -> hold Cleared,
    // action fails PERSIST_FAILED.
    let dir_e = tempfile::tempdir().unwrap();
    let path_e = dir_e.path().join("gripper_calib.json");
    let (sup_e, id_e) = prepare_zero_check_supervisor(path_e.clone()).await;
    let hooks_e = PersistTestHooks {
        after_grant_before_rename: Some(Arc::new(|| true)),
        ..Default::default()
    };
    let h_e = sup_e
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_e)
        .await
        .unwrap();
    let a_e = wait_action_terminal(&h_e, id_e).await;
    assert_eq!(a_e.state, "failed", "{a_e:?}");
    assert_eq!(a_e.code.as_deref(), Some("PERSIST_FAILED"));
    assert!(
        !h_e.planning_snapshot().unwrap().config_inhibited,
        "pre-activation worker disconnect must release GripperCalibration hold"
    );
    assert!(!path_e.exists());
    assert!(!armd::gripper_calib::pending_path_for(&path_e).exists());
    h_e.stop_and_join();

    // (f) Worker disconnect AFTER `.pending` staging before `Activate` (official file untouched)
    // -> hold Cleared, `.pending` unlinked, action fails with PERSIST_FAILED.
    let dir_f = tempfile::tempdir().unwrap();
    let path_f = dir_f.path().join("gripper_calib.json");
    let (sup_f, id_f) = prepare_zero_check_supervisor(path_f.clone()).await;
    let hooks_f = PersistTestHooks {
        after_rename_before_activate: Some(Arc::new(|| true)),
        ..Default::default()
    };
    let h_f = sup_f
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_f)
        .await
        .unwrap();
    let a_f = wait_action_terminal(&h_f, id_f).await;
    assert_eq!(a_f.state, "failed", "{a_f:?}");
    assert_eq!(a_f.code.as_deref(), Some("PERSIST_FAILED"));
    assert!(
        !h_f.planning_snapshot().unwrap().config_inhibited,
        "pre-activation worker disconnect after .pending staging must clear GripperCalibration hold"
    );
    assert!(!path_f.exists(), "unactivated candidate must not reach the official path");
    wait_until_async(Duration::from_secs(2), || {
        !armd::gripper_calib::pending_path_for(&path_f).exists()
    })
    .await;
    assert!(
        !armd::gripper_calib::pending_path_for(&path_f).exists(),
        "pre-activation worker disconnect must unlink .pending"
    );
    h_f.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn two_phase_persistence_b1_race_persistence5_and_saturation() {
    // (g1) B1 barrier after `is_abandoned()` and before `pop()` with queued `Published` + worker exit:
    // MUST pop and complete cleanly (single terminal `done`, `durability_confirmed == true`,
    // `config_inhibited == false`).
    let dir_g1 = tempfile::tempdir().unwrap();
    let path_g1 = dir_g1.path().join("gripper_calib.json");
    let (sup_g1, id_g1) = prepare_zero_check_supervisor(path_g1.clone()).await;
    let activated_ready = Arc::new(AtomicBool::new(false));
    let released_worker = Arc::new(AtomicBool::new(false));
    let (go_push_tx, go_push_rx) = mpsc::sync_channel::<()>(1);
    let go_push_rx = Arc::new(Mutex::new(go_push_rx));
    let ready_w = activated_ready.clone();
    let ready_c = activated_ready.clone();
    let released_c = released_worker.clone();
    let hooks_g1 = PersistTestHooks {
        after_activate_before_publish: Some(Arc::new(move || {
            ready_w.store(true, Ordering::Release);
            let _ = go_push_rx.lock().unwrap().recv();
            false
        })),
        after_abandoned_check_before_pop: Some(Arc::new(move || {
            if ready_c.load(Ordering::Acquire) && !released_c.swap(true, Ordering::AcqRel) {
                let _ = go_push_tx.send(());
                // Give worker a moment to rename, dir-sync, push `Published`, and exit (`cmd_tx` dropped).
                thread::sleep(Duration::from_millis(25));
            }
        })),
        exit_after_first_job: true,
        leave_final_reply_queued: true,
        ..Default::default()
    };
    let h_g1 = sup_g1
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_g1)
        .await
        .unwrap();
    let a_g1 = wait_action_terminal(&h_g1, id_g1).await;
    assert_eq!(a_g1.state, "done", "B1 Published must not double-fail or reconcile: {a_g1:?}");
    assert_eq!(a_g1.durability_confirmed, Some(true), "{a_g1:?}");
    wait_until_async(Duration::from_secs(1), || h_g1.persist_worker_exited()).await;
    // Even after worker exits and subsequent releases see `is_abandoned() == true`, hold stays clean!
    tokio::time::sleep(Duration::from_millis(25)).await;
    assert!(!h_g1.planning_snapshot().unwrap().config_inhibited);
    h_g1.stop_and_join();

    // (g2) B1 with queued `Abort` + worker exit (target path is an existing directory so rename fails):
    // single terminal `PERSIST_FAILED`, hold released (`config_inhibited == false`, NOT Reconciling!).
    let dir_g2 = tempfile::tempdir().unwrap();
    let target_is_dir = dir_g2.path().join("existing_dir");
    std::fs::create_dir(&target_is_dir).unwrap();
    // The candidate is staged at `<target>.pending`: make that a directory too so staging fails.
    std::fs::create_dir(armd::gripper_calib::pending_path_for(&target_is_dir)).unwrap();
    let (sup_g2, id_g2) = prepare_zero_check_supervisor(target_is_dir).await;
    let hooks_g2 = PersistTestHooks {
        exit_after_first_job: true,
        leave_final_reply_queued: true,
        ..Default::default()
    };
    let h_g2 = sup_g2
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_g2)
        .await
        .unwrap();
    let a_g2 = wait_action_terminal(&h_g2, id_g2).await;
    assert_eq!(a_g2.state, "failed", "{a_g2:?}");
    assert_eq!(a_g2.code.as_deref(), Some("PERSIST_FAILED"));
    wait_until_async(Duration::from_secs(1), || h_g2.persist_worker_exited()).await;
    tokio::time::sleep(Duration::from_millis(25)).await;
    assert!(!h_g2.planning_snapshot().unwrap().config_inhibited, "Abort before rename must release hold cleanly");
    h_g2.stop_and_join();

    // (h) `fail_persisted_once` on untouched `.pending` staging -> hold Cleared, `.pending`
    //     unlinked, + off-thread drop of unused reply payload!
    let dir_h = tempfile::tempdir().unwrap();
    let path_h = dir_h.path().join("gripper_calib.json");
    let (sup_h, id_h) = prepare_zero_check_supervisor(path_h.clone()).await;
    let dropped_on = Arc::new(Mutex::new(Vec::new()));
    let probe: Box<dyn std::any::Any + Send> = Box::new(DropProbe { dropped_on: dropped_on.clone() });
    let hooks_h = PersistTestHooks {
        fail_persisted_once: Some(Arc::new(AtomicBool::new(true))),
        exit_after_first_job: true,
        leave_final_reply_queued: true,
        reply_drop_probe: Some(Arc::new(Mutex::new(Some(probe)))),
        ..Default::default()
    };
    let h_h = sup_h
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_h)
        .await
        .unwrap();
    let exec_tid = h_h.executor_thread_id();
    let a_h = wait_action_terminal(&h_h, id_h).await;
    assert_eq!(a_h.state, "failed", "{a_h:?}");
    assert_eq!(a_h.code.as_deref(), Some("PERSIST_FAILED"));
    assert!(
        !h_h.planning_snapshot().unwrap().config_inhibited,
        "pre-activation Persisted failure with untouched official file must clear hold"
    );
    wait_until_async(Duration::from_secs(2), || {
        !armd::gripper_calib::pending_path_for(&path_h).exists()
    })
    .await;
    assert!(!path_h.exists());
    assert!(!armd::gripper_calib::pending_path_for(&path_h).exists());
    // Orphaned reply (left queued when worker exited) is drained & dropped off-thread by dispatcher/teardown!
    wait_until_async(Duration::from_secs(2), || !dropped_on.lock().unwrap().is_empty()).await;
    let tids = dropped_on.lock().unwrap().clone();
    assert_eq!(tids.len(), 1);
    assert_ne!(tids[0], exec_tid, "PersistReply probe was dropped on armd-control!");
    h_h.stop_and_join();

    // (i) Persistence saturation / unavailable fails immediately with PERSIST_FAILED and no stranding.
    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
    inner.lease_enabled = false;
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    inner.measured_positions = INSPECT.to_vec();
    inner.commanded_positions = INSPECT.to_vec();
    inner.target_positions = INSPECT.to_vec();
    inner.measured_positions[6] = -0.05;
    inner.commanded_positions[6] = -0.05;
    inner.target_positions[6] = -0.05;
    inner.set_mock_gripper_stall_offset(Some(0.05));
    inner.defer_zero_check_persist = true;
    inner.persist_capacity_available = false;
    let rev_before = armd::supervisor::SupervisorInner::revision(&inner, ConfigDomain::GripperCalibration);
    let ep = inner.safety.epoch_id();
    let (sat_id, _) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper_zero_check(__a, &json!({"threshold_rad": 0.10, "store_offset": true}), ep)) } }
        .unwrap();
    for _ in 0..200 {
        inner.tick(0.02);
        if inner.last_action.as_ref().is_some_and(|a| a.id == sat_id && !a.is_running()) {
            break;
        }
    }
    let sat_a = inner.last_action.as_ref().unwrap();
    assert_eq!(sat_a.state, "failed", "{sat_a:?}");
    assert_eq!(sat_a.code.as_deref(), Some("PERSIST_FAILED"));
    assert!(inner.zero_check_persisting.is_none());
    assert!(inner.pending_zero_check_persist.is_none());
    assert_eq!(armd::supervisor::SupervisorInner::revision(&inner, ConfigDomain::GripperCalibration), rev_before);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn handback_while_awaiting_publish_clears_zero_check_persisting_and_fails_action_closed() {
    // (a) Handback after live activation, while awaiting `PersistCmd::Published`:
    //     clears `zero_check_persisting`, fails the action closed, clears the session, and the
    //     stopped worker must NOT rename `.pending` over the official file.
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("gripper_calib.json");
    let (sup, action_id) = prepare_zero_check_supervisor(path.clone()).await;
    let (at_pause_tx, at_pause_rx) = mpsc::sync_channel::<()>(1);
    let (resume_tx, resume_rx) = mpsc::sync_channel::<()>(1);
    let resume_rx = Arc::new(Mutex::new(resume_rx));
    let hooks = PersistTestHooks {
        after_activate_before_publish: Some(Arc::new(move || {
            let _ = at_pause_tx.send(());
            let _ = resume_rx.lock().unwrap().recv();
            false
        })),
        ..Default::default()
    };
    let h = sup
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
        .await
        .unwrap();

    // Wait until live activation completed and worker paused before `publish_pending`.
    tokio::task::spawn_blocking(move || at_pause_rx.recv_timeout(Duration::from_secs(5)).unwrap())
        .await
        .unwrap();

    // Release the worker shortly after handback begins so `armd-persist` exits cleanly during join.
    let resume_handle = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(40)).await;
        let _ = resume_tx.send(());
    });
    let (legacy_stop, legacy_join) = sup
        .handback_to_legacy_with_live_loop(Duration::from_secs(3), Duration::from_millis(5))
        .await
        .expect("handback to legacy must succeed while awaiting publish");
    resume_handle.await.unwrap();
    h.stop_and_join();

    {
        let inner = sup.inner().read().await;
        assert!(
            inner.zero_check_persisting.is_none(),
            "handback must clear zero_check_persisting so Legacy is not stranded in MOTION_BUSY"
        );
        assert!(
            !inner.core.motion_inhibited_by_config(),
            "handback must not leave a config hold inhibiting motion on Legacy"
        );
        let a = inner.last_action.as_ref().expect("last_action present");
        assert_eq!(a.id, action_id);
        assert_eq!(a.state, "failed", "{a:?}");
        assert_eq!(a.code.as_deref(), Some("PERSIST_FAILED"), "{a:?}");
        assert_eq!(a.durability_confirmed, Some(false), "{a:?}");
        assert!(
            inner
                .sessions()
                .slot(armd::rt_core::session::SessionSlot::ExclusiveOutput)
                .is_none(),
            "ExclusiveOutput session must be cleared on handback"
        );
    }
    assert!(
        !path.exists(),
        "stopped worker must not rename .pending over the official file after handback"
    );

    legacy_stop.store(true, Ordering::Release);
    let _ = legacy_join.join();

    // (b) Handback before activation (after `.pending` staged, while `PersistedAwaitingActivation`
    //     hold is active): clears the orphaned pre-activation hold on Legacy as well.
    let dir_b = tempfile::tempdir().unwrap();
    let path_b = dir_b.path().join("gripper_calib_pre_act.json");
    let (sup_b, action_id_b) = prepare_zero_check_supervisor(path_b.clone()).await;
    let (at_b_tx, at_b_rx) = mpsc::sync_channel::<()>(1);
    let (resume_b_tx, resume_b_rx) = mpsc::sync_channel::<()>(1);
    let resume_b_rx = Arc::new(Mutex::new(resume_b_rx));
    let hooks_b = PersistTestHooks {
        after_rename_before_activate: Some(Arc::new(move || {
            let _ = at_b_tx.send(());
            let _ = resume_b_rx.lock().unwrap().recv();
            false
        })),
        ..Default::default()
    };
    let h_b = sup_b
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_b)
        .await
        .unwrap();

    tokio::task::spawn_blocking(move || at_b_rx.recv_timeout(Duration::from_secs(5)).unwrap())
        .await
        .unwrap();
    let resume_b_handle = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(40)).await;
        let _ = resume_b_tx.send(());
    });
    let (legacy_stop_b, legacy_join_b) = sup_b
        .handback_to_legacy_with_live_loop(Duration::from_secs(3), Duration::from_millis(5))
        .await
        .expect("handback to legacy must succeed before activation");
    resume_b_handle.await.unwrap();
    h_b.stop_and_join();

    {
        let inner = sup_b.inner().read().await;
        assert!(inner.zero_check_persisting.is_none());
        assert!(
            !inner.core.motion_inhibited_by_config(),
            "handback before activation must clear orphaned staged GripperCalibration hold"
        );
        let a = inner.last_action.as_ref().expect("last_action present");
        assert_eq!(a.id, action_id_b);
        assert_eq!(a.state, "failed", "{a:?}");
        assert_eq!(a.code.as_deref(), Some("PERSIST_FAILED"), "{a:?}");
    }
    assert!(!path_b.exists(), "unactivated candidate must never reach the official path");
    assert!(
        !armd::gripper_calib::pending_path_for(&path_b).exists(),
        "pre-activation handback must unlink .pending"
    );

    legacy_stop_b.store(true, Ordering::Release);
    let _ = legacy_join_b.join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pre_activation_failures_and_handback_never_strand_reconciling_hold_for_untouched_file() {
    const OLD_CALIB: &str = "{\"offset_rad\":0.02}";

    // (a) Staging dir-fsync failure followed by handback to Legacy: hold is Cleared (never
    //     Reconciling), `.pending` is unlinked, official file is untouched, and Legacy inherits
    //     no motion-inhibiting hold.
    {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gripper_calib_dirsync_hb.json");
        std::fs::write(&path, OLD_CALIB).unwrap();
        let (sup, action_id) = prepare_zero_check_supervisor(path.clone()).await;
        let hooks = PersistTestHooks {
            dir_sync_override: Some(Arc::new(|_| Err(std::io::Error::other("simulated staging EIO")))),
            ..Default::default()
        };
        let h = sup
            .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
            .await
            .unwrap();
        let a = wait_action_terminal(&h, action_id).await;
        assert_eq!(a.state, "failed", "{a:?}");
        assert_eq!(a.code.as_deref(), Some("PERSIST_FAILED"), "{a:?}");
        assert_eq!(a.durability_confirmed, Some(false), "{a:?}");
        assert!(
            !h.planning_snapshot().unwrap().config_inhibited,
            "staging dir-fsync failure must clear GripperCalibration hold"
        );

        let (legacy_stop, legacy_join) = sup
            .handback_to_legacy_with_live_loop(Duration::from_secs(3), Duration::from_millis(5))
            .await
            .expect("handback after staging dir-fsync failure must succeed");
        h.stop_and_join();

        {
            let inner = sup.inner().read().await;
            assert!(inner.zero_check_persisting.is_none());
            assert!(
                !inner.core.motion_inhibited_by_config(),
                "Legacy must not inherit a motion-inhibiting hold after staging dir-fsync failure"
            );
            assert!(inner.core.config_held(ConfigDomain::GripperCalibration).is_none());
        }
        assert_eq!(std::fs::read_to_string(&path).unwrap(), OLD_CALIB);
        assert!(
            !armd::gripper_calib::pending_path_for(&path).exists(),
            "staging dir-fsync failure must unlink .pending"
        );
        legacy_stop.store(true, Ordering::Release);
        let _ = legacy_join.join();
    }

    // (b) Pre-activation worker abandonment after `.pending` is staged followed by handback to
    //     Legacy: hold is Cleared, `.pending` is unlinked, official file is untouched, and Legacy
    //     inherits no motion-inhibiting hold.
    {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gripper_calib_abandon_hb.json");
        std::fs::write(&path, OLD_CALIB).unwrap();
        let (sup, action_id) = prepare_zero_check_supervisor(path.clone()).await;
        let hooks = PersistTestHooks {
            after_rename_before_activate: Some(Arc::new(|| true)),
            ..Default::default()
        };
        let h = sup
            .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
            .await
            .unwrap();
        let a = wait_action_terminal(&h, action_id).await;
        assert_eq!(a.state, "failed", "{a:?}");
        assert_eq!(a.code.as_deref(), Some("PERSIST_FAILED"), "{a:?}");
        assert!(
            !h.planning_snapshot().unwrap().config_inhibited,
            "pre-activation worker abandonment must clear GripperCalibration hold"
        );

        let (legacy_stop, legacy_join) = sup
            .handback_to_legacy_with_live_loop(Duration::from_secs(3), Duration::from_millis(5))
            .await
            .expect("handback after pre-activation worker abandonment must succeed");
        h.stop_and_join();

        {
            let inner = sup.inner().read().await;
            assert!(inner.zero_check_persisting.is_none());
            assert!(
                !inner.core.motion_inhibited_by_config(),
                "Legacy must not inherit a motion-inhibiting hold after pre-activation abandonment"
            );
            assert!(inner.core.config_held(ConfigDomain::GripperCalibration).is_none());
        }
        assert_eq!(std::fs::read_to_string(&path).unwrap(), OLD_CALIB);
        assert!(
            !armd::gripper_calib::pending_path_for(&path).exists(),
            "pre-activation worker abandonment must unlink .pending"
        );
        legacy_stop.store(true, Ordering::Release);
        let _ = legacy_join.join();
    }

    // (c) Handback interrupting an in-flight staging dir-fsync (barrier inside `dir_sync_override`
    //     that returns EIO once released): Legacy inherits no hold, `.pending` is unlinked, and
    //     the official file is untouched.
    {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gripper_calib_hb_during_dirsync.json");
        std::fs::write(&path, OLD_CALIB).unwrap();
        let (sup, action_id) = prepare_zero_check_supervisor(path.clone()).await;
        let (entered_tx, entered_rx) = mpsc::sync_channel::<()>(1);
        let (release_tx, release_rx) = mpsc::sync_channel::<()>(1);
        let entered_tx = Arc::new(Mutex::new(Some(entered_tx)));
        let release_rx = Arc::new(Mutex::new(release_rx));
        let hooks = PersistTestHooks {
            dir_sync_override: Some(Arc::new(move |_| {
                if let Some(tx) = entered_tx.lock().unwrap().take() {
                    let _ = tx.send(());
                }
                let _ = release_rx.lock().unwrap().recv_timeout(Duration::from_secs(5));
                Err(std::io::Error::other("simulated staging EIO during handback"))
            })),
            ..Default::default()
        };
        let h = sup
            .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
            .await
            .unwrap();
        tokio::task::spawn_blocking(move || entered_rx.recv_timeout(Duration::from_secs(5)).unwrap())
            .await
            .unwrap();
        let rel_task = tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(40)).await;
            let _ = release_tx.send(());
        });
        let (legacy_stop, legacy_join) = sup
            .handback_to_legacy_with_live_loop(Duration::from_secs(3), Duration::from_millis(5))
            .await
            .expect("handback during staging dir-fsync must succeed");
        rel_task.await.unwrap();
        h.stop_and_join();

        {
            let inner = sup.inner().read().await;
            assert!(inner.zero_check_persisting.is_none());
            assert!(
                !inner.core.motion_inhibited_by_config(),
                "Legacy must not inherit a motion-inhibiting hold when handback interrupts staging dir-fsync"
            );
            assert!(inner.core.config_held(ConfigDomain::GripperCalibration).is_none());
            let a = inner.last_action.as_ref().expect("last_action present");
            assert_eq!(a.id, action_id);
            assert_eq!(a.state, "failed", "{a:?}");
            assert_eq!(a.code.as_deref(), Some("PERSIST_FAILED"), "{a:?}");
        }
        assert_eq!(std::fs::read_to_string(&path).unwrap(), OLD_CALIB);
        assert!(
            !armd::gripper_calib::pending_path_for(&path).exists(),
            "handback during staging dir-fsync must unlink .pending"
        );
        legacy_stop.store(true, Ordering::Release);
        let _ = legacy_join.join();
    }
}
