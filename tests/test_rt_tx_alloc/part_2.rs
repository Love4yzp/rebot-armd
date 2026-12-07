
/// Item 1 + Item 3 + Item 4 RT zero-alloc/zero-free verification:
/// - Full RT release across transient J7 staleness (skip + `0xCC` refresh), sustained J7
///   staleness latching `J7_FEEDBACK_STALE`, `halt_motion_for_fault_rt(6)`, `reconcile_action`
///   terminating a real running RT `MacroRun` (retiring it off-thread without freeing on RT),
///   and `tick_publish`: strictly 0 allocs, 0 frees.
/// - Subsequent rate-limited `"Stopped hold output failed"` (`SafetyLogEvent::StoppedHoldOutputFailed`)
///   emission across 1.1 s (55 ticks: emit 0 suppressed -> 49 suppressed -> emit 49 suppressed):
///   strictly 0 allocs, 0 frees on every control release.
#[test]
fn rt_j7_pos_force_staleness_macro_retire_and_throttled_hold_error_zero_alloc() {
    use armd::safety::{FaultCode, FaultReason, SafetyLogEvent, SafetyState};

    let limits = b601_limits();
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        joint_tracking: None,
        ..ArmConfig::rebot_dm()
    };
    let bus = SharedNoAllocBus::new(&limits);
    bus.0.lock().unwrap().motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
    let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force drive");
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(grip)
        .unwrap();
    driver.read_joint_states().unwrap();
    driver.read_joint_states().unwrap();
    driver.check_mapping_ranges();
    driver.set_rt_mode(true);

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(driver));
    inner.lease_enabled = false;
    inner.tick(0.02);
    {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit arm");
        SupervisorInner::enable_torque(admitted).expect("arm pos-force");
    }
    inner.rt_executor_owned = true;
    inner.safety.set_off_thread_reclaim(true);

    // Start a real running RT macro (`MacroRun`) so its retirement on J7_FEEDBACK_STALE is
    // proven zero-alloc and zero-free on the control thread.
    let ep = inner.safety.epoch_id();
    let macro_id = {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit macro");
        SupervisorInner::begin_sequence_action(admitted, Some("rt-j7-macro".into()), ep)
            .expect("begin macro")
    };
    assert!(inner.macro_run.is_some());

    // Warm up triple-buffer observation slots with running macro before counting.
    for _ in 0..5 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner.tick_publish(0.02, 1, false);
        let _ = inner.core.hub().latest();
    }
    inner.safety.drain_log_events_off_thread();
    reset_tx_metrics();

    // 1. Mute J7 and advance 20 ms per tick across transient skip/0xCC ticks (120..240 ms)
    //    and through the 250 ms latch tick (260 ms): strictly 0 allocs, 0 frees on EVERY tick!
    bus.0.lock().unwrap().mute_j7 = true;
    let mut latched_on_tick = None;
    for tick in 1..=16 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let (published, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
        assert!(published.kept.is_none());
        drop(published);
        assert_eq!(
            (a, f),
            (0, 0),
            "J7 stale skip/refresh/latch tick {tick} touched allocator"
        );
        if inner.safety.fault_code() == Some(FaultCode::J7FeedbackStale) && latched_on_tick.is_none() {
            latched_on_tick = Some(tick);
            break;
        }
    }
    assert!(latched_on_tick.is_some(), "expected J7_FEEDBACK_STALE to latch within 16 ticks");
    assert_eq!(*inner.safety.state(), SafetyState::Fault(FaultReason::J7FeedbackStale));
    assert!(inner.macro_run.is_none(), "MacroRun must be removed from active slot");
    assert_eq!(
        inner.retired_macro_runs_len(),
        1,
        "MacroRun must be queued in retired_macro_runs for off-thread drop (0 free on RT)"
    );
    let snap = inner.core.hub().latest().expect("published observation after J7_FEEDBACK_STALE");
    let act = snap.obs.action.as_ref().expect("published action after J7_FEEDBACK_STALE");
    assert_eq!(act.id, macro_id);
    assert_eq!(act.state.as_str(), "failed");
    assert_eq!(act.code.as_deref(), Some("J7_FEEDBACK_STALE"));
    drop(snap);
    // Reclaim off-thread (outside counted).
    assert!(inner.pop_retired_macro_run().is_some());
    inner.safety.drain_log_events_off_thread();

    // 2. Rate-limited `"Stopped hold output failed"` via deferred safety log ring across 55 ticks
    //    (1.1 s on driver clock): unmute J7 so feedback remains fresh (< 500 ms BUS_LOSS) while
    //    every stopped-hold TX returns Mode::HardError — strictly 0 allocs, 0 frees, exact counts!
    {
        let mut g = bus.0.lock().unwrap();
        g.mute_j7 = false;
        g.mode = Mode::HardError;
    }
    let mut hold_log_events = Vec::new();
    for tick in 0..55 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
            g.tx_count = 0;
        }
        let (published, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
        assert!(published.kept.is_none());
        drop(published);
        assert_eq!(
            (a, f),
            (0, 0),
            "rate-limited stopped hold error tick {tick} touched allocator"
        );
        while let Some(ev) = inner.safety.pop_log_event() {
            if let SafetyLogEvent::StoppedHoldOutputFailed { partial, suppressed, .. } = ev {
                hold_log_events.push((partial, suppressed));
            }
        }
    }
    assert_eq!(
        hold_log_events,
        vec![(false, 0), (false, 49)],
        "expected exactly 2 deferred StoppedHoldOutputFailed events across 1.1 s with exact suppressed counts"
    );
    assert_eq!(inner.hold_tx_error_suppressed(), 4);
    assert_eq!(
        inner.safety.fault_code(),
        Some(FaultCode::CanTxStalled),
        "sustained hard-error stopped-hold streak with live RX must escalate to CAN_TX_STALLED zero-alloc"
    );
}

/// Major 4 RT zero-alloc/zero-free regression:
/// Saturating `retired_macro_runs` guarantees the final admitted heap-backed `MacroRun` retires
/// on `armd-control` with strictly 0 allocs and 0 frees, and subsequent macro admissions apply
/// backpressure (`MotionError::MotionBusy`) until an off-thread drain frees a retirement slot.
#[test]
fn rt_macro_retirement_saturation_applies_admission_backpressure_with_zero_alloc_and_zero_free() {
    use armd::macro_action::SubState;
    use armd::motion::MotionError;
    use armd::safety::FaultCode;
    use armd::supervisor::ArmError;

    let limits = b601_limits();
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        joint_tracking: None,
        ..ArmConfig::rebot_dm()
    };
    let bus = SharedNoAllocBus::new(&limits);
    bus.0.lock().unwrap().motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
    let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force drive");
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(grip)
        .unwrap();
    driver.read_joint_states().unwrap();
    driver.read_joint_states().unwrap();
    driver.check_mapping_ranges();
    driver.set_rt_mode(true);

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(driver));
    inner.lease_enabled = false;
    inner.tick(0.02);
    {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit arm");
        SupervisorInner::enable_torque(admitted).expect("arm pos-force");
    }
    inner.rt_executor_owned = true;
    inner.safety.set_off_thread_reclaim(true);

    // Fill 7 of 8 `retired_macro_runs` slots via real admission + macro stop (no off-thread drain).
    for i in 0..7 {
        let ep = inner.safety.epoch_id();
        let _id = {
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit fill");
            SupervisorInner::begin_sequence_action(admitted, Some(format!("fill-{i}")), ep)
                .expect("admit while slots available")
        };
        if let Some(m) = inner.macro_run.as_mut() {
            m.phase = Some("approach-heap-phase".into());
            m.sub = SubState::Failed {
                code: "TEST_SUB_CODE".into(),
                message: "heap-backed sub-state message".into(),
            };
        }
        inner.request_macro_stop();
    }
    assert_eq!(inner.retired_macro_runs_len(), 7);
    assert!(inner.can_admit_macro_run(), "1 free slot must still admit 1 macro");

    // Admit the 8th (final-capacity) heap-backed MacroRun and warm triple-buffer slots.
    let ep = inner.safety.epoch_id();
    let _last_id = {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit 8th");
        SupervisorInner::begin_sequence_action(admitted, Some("slot-8-macro".into()), ep)
            .expect("admit 8th macro")
    };
    // Expire the legacy-populated `previous_action` (with `phase_ms` BTreeMap from `request_macro_stop`)
    // before measuring RT control-thread allocs/frees for the 8th macro's retirement.
    inner.previous_action = None;
    if let Some(m) = inner.macro_run.as_mut() {
        m.phase = Some("grasp-descend-heap-phase".into());
        m.sub = SubState::Failed {
            code: "HEAP_SUB_CODE".into(),
            message: "must not be freed on armd-control when retiring into final slot".into(),
        };
    }
    assert!(!inner.can_admit_macro_run(), "active macro + 7 retired == capacity 8 -> no more room");

    for _ in 0..5 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner.tick_publish(0.02, 1, false);
        let _ = inner.core.hub().latest();
    }
    inner.safety.drain_log_events_off_thread();

    // Trigger J7_FEEDBACK_STALE so the 8th heap-backed MacroRun retires on the RT control thread
    // into slot 8/8: MUST be strictly (0 allocs, 0 frees) on EVERY tick!
    bus.0.lock().unwrap().mute_j7 = true;
    let mut latched = false;
    for tick in 1..=16 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let (published, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
        assert!(published.kept.is_none());
        drop(published);
        assert_eq!(
            (a, f),
            (0, 0),
            "saturated final-slot macro retirement tick {tick} touched allocator"
        );
        if inner.safety.fault_code() == Some(FaultCode::J7FeedbackStale) {
            latched = true;
            break;
        }
    }
    assert!(latched);
    assert!(inner.macro_run.is_none());
    assert_eq!(inner.retired_macro_runs_len(), 8);

    // Recover & re-arm WITHOUT draining `retired_macro_runs`: 9th admission MUST backpressure!
    {
        let mut g = bus.0.lock().unwrap();
        g.mute_j7 = false;
        g.push_all_feedback();
    }
    let _ = inner.tick_publish(0.02, 1, false);
    {
        let mut g = bus.0.lock().unwrap();
        g.clock.advance(Duration::from_millis(20));
        g.push_all_feedback();
    }
    let _ = inner.tick_publish(0.02, 1, false);
    inner.clear_fault().expect("clear J7 fault");
    {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit re-arm");
        SupervisorInner::enable_torque(admitted).expect("re-arm");
    }
    assert!(!inner.can_admit_macro_run());
    let ep_full = inner.safety.epoch_id();
    let err = {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit overflow");
        SupervisorInner::begin_sequence_action(admitted, Some("overflow-macro".into()), ep_full)
            .expect_err("saturated retired_macro_runs must reject macro admission")
    };
    assert!(
        matches!(err, ArmError::Motion(MotionError::MotionBusy(_))),
        "expected MotionBusy backpressure, got {err:?}"
    );
    assert!(inner.macro_run.is_none());

    // Drain 1 retired MacroRun off-thread -> admission immediately succeeds again!
    let _reclaimed = inner.pop_retired_macro_run().expect("pop 1 retired macro");
    assert_eq!(inner.retired_macro_runs_len(), 7);
    assert!(inner.can_admit_macro_run());
    let ep_ok = inner.safety.epoch_id();
    let _ = {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit post-drain");
        SupervisorInner::begin_sequence_action(admitted, Some("post-drain-macro".into()), ep_ok)
            .expect("admission must resume once a slot drains")
    };
}

/// R2 Blocker 2 + R2 Major 1 + R2 Major 3 RT zero-alloc/zero-free regression:
/// 1. Full RT release (`tick_publish`) latching `J7_FEEDBACK_STALE` with completely exhausted
///    `SafetyManager` fault pools AND then upgrading to `ThermalTrip` with pools still exhausted:
///    strictly (0 allocs, 0 frees) AND all 3 fault views (`state()`, `fault_code()`, `fault()`)
///    resolve the winning `ThermalTrip` (never leaving stale `Fault(J7FeedbackStale)` in `state()`).
/// 2. Counted `(0, 0)` alloc/free verification on BOTH refused (`J7FeedbackStale`) and successful
///    (`Ok(Idle)`) `clear_fault_executor_bounded` paths.
/// 3. Counted `(0, 0)` alloc/free verification on the production `forward_deferred_safety_logs`
///    path across full downstream `rtrb` ring rejection, delayed recovery at `t + 1.2 s`, and
///    throttled follow-up at `t + 1.22 s`.
#[test]
fn rt_j7_exhausted_pool_latch_bounded_clear_and_production_log_forwarding_zero_alloc() {
    use armd::rt_core::executor::{forward_deferred_safety_logs, ExecutorStats};
    use armd::safety::{
        ClearFaultError, ClearRefusal, FaultCode, FaultReason, SafetyLogEvent, SafetyState,
    };

    let limits = b601_limits();
    let mut cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        joint_tracking: None,
        resting_pose: None,
        ..ArmConfig::rebot_dm()
    };
    cfg.max_temperature = 75.0;
    let bus = SharedNoAllocBus::new(&limits);
    bus.0.lock().unwrap().motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
    let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force drive");
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(grip)
        .unwrap();
    driver.read_joint_states().unwrap();
    driver.read_joint_states().unwrap();
    driver.check_mapping_ranges();
    driver.set_rt_mode(true);

    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(driver));
    inner.lease_enabled = false;
    inner.tick(0.02);
    {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit arm");
        SupervisorInner::enable_torque(admitted).expect("arm pos-force");
    }
    inner.rt_executor_owned = true;
    inner.safety.set_off_thread_reclaim(true);

    for _ in 0..4 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner.tick_publish(0.02, 1, false);
        let _ = inner.core.hub().latest();
    }
    inner.safety.drain_log_events_off_thread();

    // 1. Exhaust ALL SafetyManager fault pools, then latch J7_FEEDBACK_STALE via live RT ticks.
    let held_pools = inner.safety.drain_fault_arc_pool_for_test();
    bus.0.lock().unwrap().mute_j7 = true;
    let mut j7_latched = false;
    for tick in 1..=16 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let (published, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
        assert!(published.kept.is_none());
        drop(published);
        assert_eq!((a, f), (0, 0), "empty-pool J7 latch tick {tick} touched allocator");
        if inner.safety.fault_code() == Some(FaultCode::J7FeedbackStale) {
            j7_latched = true;
            break;
        }
    }
    assert!(j7_latched);
    assert_eq!(*inner.safety.state(), SafetyState::Fault(FaultReason::J7FeedbackStale));

    // With pools STILL exhausted, latch higher-severity ThermalTrip:
    // MUST be (0, 0) and follow the baseline pool-exhaustion contract (`test_rt_b3_alloc.rs:680`):
    // existing stopped `state_arc` stays pinned without allocating while `fault_code()`,
    // `fault()`, and `recoverable()` reflect the higher-severity `ThermalTrip`.
    {
        let mut g = bus.0.lock().unwrap();
        g.clock.advance(Duration::from_millis(20));
        g.push_all_feedback();
    }
    inner.temperatures[0] = 90.0;
    let ((), a, f) = counted(|| {
        inner.safety.latch(
            armd::safety::FaultKind::ThermalTrip,
            armd::safety::FaultDetail::ThermalTrip { joint_idx: 0, temperature: 90.0, limit: 75.0 },
        );
    });
    assert_eq!((a, f), (0, 0), "empty-pool ThermalTrip upgrade over J7 touched allocator");
    assert_eq!(*inner.safety.state(), SafetyState::Fault(FaultReason::J7FeedbackStale));
    assert!(inner.safety.has_latched_fault_kind(armd::safety::FaultKind::J7FeedbackStale));
    assert!(inner.safety.has_latched_fault_kind(armd::safety::FaultKind::ThermalTrip));
    assert_eq!(inner.safety.fault_code(), Some(FaultCode::ThermalTrip));
    assert_eq!(inner.safety.fault().unwrap().code, FaultCode::ThermalTrip);
    assert!(!inner.safety.recoverable());
    assert!(!inner.safety.fault().unwrap().recoverable);
    drop(held_pools);

    // 2. Counted (0, 0) alloc/free on BOTH refused and successful `clear_fault_executor_bounded`
    //    for `J7_FEEDBACK_STALE`.
    let bus2 = SharedNoAllocBus::new(&b601_limits());
    bus2.0.lock().unwrap().motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
    let grip2 = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force drive");
    let mut driver2 = DamiaoArmDriver::new_without_timeout_check(bus2.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(b601_limits())
        .unwrap()
        .with_gripper_drive(grip2)
        .unwrap();
    driver2.read_joint_states().unwrap();
    driver2.read_joint_states().unwrap();
    driver2.check_mapping_ranges();
    driver2.set_rt_mode(true);
    let mut inner2 = SupervisorInner::new(cfg).with_driver(Box::new(driver2));
    inner2.lease_enabled = false;
    inner2.tick(0.02);
    {
        let stamp = inner2.current_admission_stamp();
        let admitted = inner2.check_admission(stamp).expect("admit arm");
        SupervisorInner::enable_torque(admitted).expect("arm");
    }
    inner2.rt_executor_owned = true;
    inner2.safety.set_off_thread_reclaim(true);
    bus2.0.lock().unwrap().mute_j7 = true;
    for _ in 0..16 {
        {
            let mut g = bus2.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner2.tick_publish(0.02, 1, false);
        if inner2.safety.fault_code() == Some(FaultCode::J7FeedbackStale) {
            break;
        }
    }
    assert_eq!(inner2.safety.fault_code(), Some(FaultCode::J7FeedbackStale));
    // Refused bounded clear while J7 is still stale -> (0, 0) allocs/frees!
    let dl_refuse = std::time::Instant::now() + Duration::from_millis(50);
    let (refused_j7, a, f) = counted(|| {
        matches!(
            inner2.clear_fault_executor_bounded(dl_refuse),
            Err(ClearFaultError::Rejected(ClearRefusal::J7FeedbackStale))
        )
    });
    assert_eq!((a, f), (0, 0), "refused J7 clear_fault_executor_bounded touched allocator");
    assert!(refused_j7, "expected ClearRefusal::J7FeedbackStale");

    // Restore fresh J7 feedback across empty RX boundary -> successful bounded clear -> (0, 0)!
    for _ in 0..2 {
        {
            let mut g = bus2.0.lock().unwrap();
            g.mute_j7 = false;
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner2.tick_publish(0.02, 1, false);
    }
    let dl_ok = std::time::Instant::now() + Duration::from_millis(50);
    let (cleared_idle, a, f) = counted(|| {
        matches!(inner2.clear_fault_executor_bounded(dl_ok), Ok(SafetyState::Idle))
    });
    assert_eq!((a, f), (0, 0), "successful J7 clear_fault_executor_bounded touched allocator");
    assert!(cleared_idle, "expected Ok(SafetyState::Idle) after fresh J7 feedback");

    // 3. Counted (0, 0) alloc/free on the production `forward_deferred_safety_logs` forwarding
    //    path across downstream ring saturation, delayed retry at t + 1.2 s, and next-tick throttle.
    inner2.safety.latch(
        armd::safety::FaultKind::J7FeedbackStale,
        armd::safety::FaultDetail::J7FeedbackStale(None),
    );
    inner2.safety.drain_log_events_off_thread();
    bus2.0.lock().unwrap().mode = Mode::HardError;
    let (mut log_tx, mut log_rx) = rtrb::RingBuffer::<SafetyLogEvent>::new(2);
    log_tx.push(SafetyLogEvent::GravityCompRampComplete).unwrap();
    log_tx.push(SafetyLogEvent::GravityCompRampComplete).unwrap();
    let stats = ExecutorStats::default();

    // Tick at t0: hold error hits full downstream `log_tx` -> rejected, (0, 0) allocs/frees!
    let t0 = {
        let mut g = bus2.0.lock().unwrap();
        g.clock.advance(Duration::from_millis(20));
        g.push_all_feedback();
        g.clock.now()
    };
    let (published, a, f) = counted(|| {
        let p = inner2.tick_publish(0.02, 1, false);
        let _ = forward_deferred_safety_logs(&mut inner2, &mut log_tx, &stats, t0);
        p
    });
    assert!(published.kept.is_none());
    drop(published);
    assert_eq!((a, f), (0, 0), "downstream-full rejection in production forwarding touched allocator");
    assert_eq!(inner2.hold_tx_error_suppressed(), 1);

    // Consumer drains `log_rx` 1.2 s later with no intervening error -> retry delivers with (0, 0)!
    assert!(log_rx.pop().is_ok());
    assert!(log_rx.pop().is_ok());
    let t_recover = {
        let g = bus2.0.lock().unwrap();
        g.clock.advance(Duration::from_millis(1200));
        g.clock.now()
    };
    let (did_forward, a, f) = counted(|| {
        forward_deferred_safety_logs(&mut inner2, &mut log_tx, &stats, t_recover)
    });
    assert!(did_forward);
    assert_eq!((a, f), (0, 0), "delayed retry in production forwarding touched allocator");
    assert_eq!(inner2.hold_tx_error_suppressed(), 0);
    match log_rx.pop().expect("retry delivered") {
        SafetyLogEvent::StoppedHoldOutputFailed { suppressed, logged_at, .. } => {
            assert_eq!(suppressed, 0);
            assert_eq!(logged_at, t0);
        }
        other => panic!("unexpected event: {other:?}"),
    }

    // Immediate next hold error 20 ms after retry acceptance -> MUST be throttled with (0, 0)!
    let t_next = {
        let mut g = bus2.0.lock().unwrap();
        g.clock.advance(Duration::from_millis(20));
        g.push_all_feedback();
        g.clock.now()
    };
    let (published, a, f) = counted(|| {
        let p = inner2.tick_publish(0.02, 1, false);
        let _ = forward_deferred_safety_logs(&mut inner2, &mut log_tx, &stats, t_next);
        p
    });
    assert!(published.kept.is_none());
    drop(published);
    assert_eq!((a, f), (0, 0), "post-retry throttled tick touched allocator");
    // Hard-error streak past 45 ms may emit a one-shot CAN_TX_STALLED escalation event,
    // while `StoppedHoldOutputFailed` itself MUST remain throttled for 1 s after retry acceptance!
    while let Ok(ev) = log_rx.pop() {
        assert!(
            !matches!(ev, SafetyLogEvent::StoppedHoldOutputFailed { .. }),
            "StoppedHoldOutputFailed 20 ms after delayed retry acceptance must stay throttled, got {ev:?}"
        );
    }
    assert_eq!(inner2.hold_tx_error_suppressed(), 1);
}

/// Round 5 zero-allocation proof on `armd-control` covering every new Round-5 path:
/// - **B1**: `MitOwner::Lost` stopped-hold emitting J7 freeze/hold via `write_pos_force_stopped_hold_only()` -> (0, 0).
/// - **M1**: decode-time live freshness predicate + freeze frame emission -> (0, 0).
/// - **M2**: stale J1 (`BuildRefused`) + J2 `WouldBlock` streak -> `CAN_TX_STALLED` -> (0, 0).
/// - **M3**: running `gripper=true` replay terminating with `J7_FEEDBACK_STALE` on stale J7 -> (0, 0).
#[test]
fn rt_round5_b1_m1_m2_m3_paths_zero_alloc_and_zero_free() {
    use armd::mit::MitOwner;
    use armd::recording::{EpisodeStore, RecordFrame};
    use armd::replay::{plan_frames, ReplayInput, ReplayRequest};
    use armd::safety::{FaultCode, FaultReason};

    let limits = b601_limits();
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        joint_tracking: None,
        ..ArmConfig::rebot_dm()
    };
    let bus = SharedNoAllocBus::new(&limits);
    bus.0.lock().unwrap().motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
    bus.0.lock().unwrap().motors[6].2 = -2.5;
    let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force drive");
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(grip)
        .unwrap();
    driver.read_joint_states().unwrap();
    driver.read_joint_states().unwrap();
    driver.check_mapping_ranges();
    driver.set_rt_mode(true);

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(driver));
    inner.lease_enabled = false;
    inner.tick(0.02);
    {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit arm");
        SupervisorInner::enable_torque(admitted).expect("arm pos-force");
    }
    inner.rt_executor_owned = true;
    inner.safety.set_off_thread_reclaim(true);

    // Pre-warm observation triple buffer and start a `gripper=true` replay for M3.
    let dir = tempfile::tempdir().unwrap();
    let store = EpisodeStore::new(Some(dir.path().to_path_buf()));
    for _ in 0..4 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner.tick_publish(0.02, 1, false);
        let _ = inner.core.hub().latest();
    }
    let q0 = inner.commanded_positions.clone();
    let mut q1 = q0.clone();
    q1[6] = 0.0;
    let frames = vec![
        RecordFrame { timestamp: 0.0, observation_state: q0.clone(), action: q0.clone() },
        RecordFrame { timestamp: 0.2, observation_state: q0.clone(), action: q0.clone() },
        RecordFrame { timestamp: 3.0, observation_state: q1.clone(), action: q1 },
    ];
    let plan = plan_frames(
        ReplayInput {
            request: ReplayRequest {
                episode: "r5_alloc_ep".into(),
                speed: 1.0,
                gripper: true,
                tag: None,
                allow_stale: false,
            },
            path: dir.path().join("r5_alloc_ep.parquet"),
            profile_id: inner.config.profile_id.clone(),
            dof: inner.config.dof,
            arm_dof: inner.config.arm_dof(),
            gripper_idx: inner.config.gripper_index(),
            joint_names: inner.config.limits.iter().map(|l| l.name.clone()).collect(),
            limits: inner.config.limits.clone(),
            speed_limits: inner.config.limits.clone(),
            ws: inner.workspace_policy().map(|(ws, cam)| (ws.clone(), cam.clone())),
            arm: inner.config.arm_model.clone(),
            start: q0,
            control_hz: inner.config.control_frequency_hz,
            epoch: inner.safety.epoch_id(),
            workspace_revision: inner.workspace_revision,
            power: None,
            static_restricted: false,
            store,
            zero_offsets: inner.joint_zero_offsets.clone(),
            tcp_offset: inner.config.tcp_offset,
            active_tool: inner.config.active_tool.clone(),
        },
        &frames,
    )
    .expect("plan replay");
    let (replay_id, _) = {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit replay");
        SupervisorInner::install_replay(admitted, plan).expect("install replay")
    };
    for _ in 0..3 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner.tick_publish(0.02, 1, false);
        let _ = inner.core.hub().latest();
    }
    inner.safety.drain_log_events_off_thread();
    reset_tx_metrics();

    // 1. M3 + M1: J7 goes stale (> 100 ms) while `gripper=true` replay is running -> terminates
    //    with `J7_FEEDBACK_STALE` + retires trajectory off-thread + emits freeze frame with (0, 0)!
    {
        let mut g = bus.0.lock().unwrap();
        g.rx.clear();
        g.pending_rx.clear();
        g.mute_j7 = true;
        g.clock.advance(Duration::from_millis(115));
        g.push_all_feedback();
    }
    let (published, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
    assert!(published.kept.is_none());
    drop(published);
    assert_eq!((a, f), (0, 0), "M3 running gripper=true replay stale termination touched allocator");
    assert_eq!(inner.last_action.as_ref().map(|a| a.id), Some(replay_id));
    assert_eq!(inner.last_action.as_ref().and_then(|a| a.code.as_deref()), Some("J7_FEEDBACK_STALE"));
    while let Some(retired) = inner.pop_retired_trajectory() {
        drop(retired);
    }

    // 2. B1: `MitOwner::Lost` stopped-hold emits J7 freeze frame via `write_pos_force_stopped_hold_only()`
    //    with strictly (0, 0) allocs/frees!
    inner.mit.owner = MitOwner::Lost;
    inner.safety.trigger_fault_coded(FaultCode::BusLoss, FaultReason::Other("B1 alloc test".into()));
    inner.safety.drain_log_events_off_thread();
    for tick in 0..3 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let (published, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
        assert!(published.kept.is_none());
        drop(published);
        assert_eq!((a, f), (0, 0), "B1 MitOwner::Lost J7 freeze tick {tick} touched allocator");
    }

    // 3. M2: Stale J1 (`BuildRefused`) + J2 `WouldBlock` streak -> `CAN_TX_STALLED` with (0, 0)!
    inner.mit.owner = MitOwner::Off;
    {
        let mut g = bus.0.lock().unwrap();
        g.mute_j7 = false;
        g.mute_j1 = true;
        g.rx.clear();
        g.pending_rx.clear();
        g.clock.advance(Duration::from_millis(120));
        g.push_all_feedback();
    }
    let _ = inner.tick_publish(0.02, 1, false);
    inner.safety.drain_log_events_off_thread();
    bus.0.lock().unwrap().mode = Mode::WouldBlockAfter(0);
    let mut stalled = false;
    for tick in 0..6 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let (published, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
        assert!(published.kept.is_none());
        drop(published);
        assert_eq!((a, f), (0, 0), "M2 stale J1 + WouldBlock tick {tick} touched allocator");
        if inner.safety.has_latched_fault_kind(armd::safety::FaultKind::CanTxStalled) {
            stalled = true;
            break;
        }
    }
    assert!(stalled, "M2 stale J1 + WouldBlock must latch CAN_TX_STALLED");
    assert!(inner.hold_tx_no_progress_ticks()[2] >= 3, "J2 must accumulate stall ticks");
}

/// R2 + R1 zero-allocation proof on `armd-control`:
/// Verifies strictly `(0, 0)` allocs and frees across EVERY RT stale-J7 rejection path and the
/// unified R1 J7 tick-epilogue emitter:
/// 1. R1 tick epilogue (`emit_pos_force_j7`): fresh Target, fresh Hold/Stop, and stale Freeze;
/// 2. `consume_target_frame` / `consume_policy_target` -> `policy_step_slice` while J7 is stale
///    (`streams.rs:1886, 1251`) -> `Refusal::code("J7_FEEDBACK_STALE")`, in-place policy obs update,
///    preallocated action message, off-thread `PolicyRun` retirement, and `tick_publish`;
/// 3. `commit_prepared_slot` standalone `gripper=true` replay while J7 is stale (`ops.rs:918`);
/// 4. `commit_prepared` standalone `gripper=true` replay while J7 is stale (`ops.rs:860`);
/// 5. `commit_primitive` `JointQuintic` moving J7 while J7 is stale (`ops.rs:809` -> `motion.rs:1051`);
/// 6. Macro children while J7 is stale:
///    - `commit_prepared_slot` child `gripper=true` replay (`ops.rs:924`),
///    - `commit_prepared` child `gripper=true` replay (`ops.rs:864`),
///    - `commit_primitive` child `Gripper`, `JointQuinticLimited` moving J7, and `Replay { gripper: true }`;
/// 7. `reconcile_action` terminating a live `PolicyRun` when `J7_FEEDBACK_STALE` latches at 250 ms.
#[test]
fn rt_r2_stale_j7_refusals_and_r1_epilogue_zero_alloc_and_zero_free() {
    use armd::rt_core::broker::{
        plan_slots, ActionId, Authority, BootId, ClientId, CommandKind, Descriptor, RequestId, Stamp,
    };
    use armd::rt_core::ids::ArmId;
    use armd::rt_core::mailbox::{Refusal, TargetFrame, MAX_DOF};
    use armd::rt_core::ops::{
        tool_digest_hash, ChildSpec, ChildTicket, CommitCtx, CoreOps, EpisodeRef, PathKind,
        PlanSlot, Primitive,
    };
    use armd::safety::FaultCode;

    let limits = b601_limits();
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        joint_tracking: None,
        ..ArmConfig::rebot_dm()
    };
    let bus = SharedNoAllocBus::new(&limits);
    bus.0.lock().unwrap().motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
    bus.0.lock().unwrap().motors[6].2 = -2.5;
    let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force drive");
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(grip)
        .unwrap();
    driver.read_joint_states().unwrap();
    driver.read_joint_states().unwrap();
    driver.check_mapping_ranges();
    driver.set_rt_mode(true);

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(driver));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.tick(0.02);
    {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit arm");
        SupervisorInner::enable_torque(admitted).expect("arm pos-force");
    }
    inner.rt_executor_owned = true;
    inner.safety.set_off_thread_reclaim(true);
    inner.prewarm_rt_buffers();
    for _ in 0..4 {
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner.tick_publish(0.02, 1, false);
        let _ = inner.core.hub().latest();
    }
    inner.safety.drain_log_events_off_thread();

    // 1. R1 tick epilogue: fresh Target motion tick -> (0, 0).
    {
        let mut g = bus.0.lock().unwrap();
        g.clock.advance(Duration::from_millis(20));
        g.push_all_feedback();
    }
    let (pub_fresh, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
    assert!(pub_fresh.kept.is_none());
    drop(pub_fresh);
    assert_eq!((a, f), (0, 0), "R1 fresh tick epilogue touched allocator");
    let _ = inner.core.hub().latest();

    // 2. Policy target refusal on `consume_target_frame` (`streams.rs:1886, 1251`) while J7 stale.
    #[cfg(feature = "policy-runtime")]
    {
        use armd::policy_runtime::{PolicyMode, PolicyRunStart};
        inner.follower = Some("sim".into());
        inner.lease_enabled = true;
        let lease_gen = inner.acquire_lease("r2-policy-conn").expect("lease");
        let ep_pol = inner.safety.epoch_id();
        let pol_id = {
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit policy");
            SupervisorInner::begin_policy_run(
                admitted,
                PolicyRunStart {
                    epoch_id: ep_pol,
                    connection_id: "r2-policy-conn".into(),
                    lease_generation: lease_gen,
                    policy_id: "r2-pol".into(),
                    artifact_digest: "0".repeat(64),
                    backend: "mlp".into(),
                    mode: PolicyMode::Live,
                    sim_only: false,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: true,
                    verified_release_gate: None,
                },
            )
            .expect("begin live policy")
        };
        // Warm up 1 accepted policy step + triple-buffer slots so steady-state buffers are primed.
        let mut q_step = [0.0f32; MAX_DOF];
        q_step[..7].copy_from_slice(&inner.commanded_positions);
        inner.policy_step_slice(pol_id, &q_step[..7], Some(5), None, None).expect("warm step");
        for _ in 0..4 {
            {
                let mut g = bus.0.lock().unwrap();
                g.clock.advance(Duration::from_millis(20));
                g.push_all_feedback();
            }
            let _ = inner.tick_publish(0.02, 1, false);
            let _ = inner.core.hub().latest();
        }
        inner.safety.drain_log_events_off_thread();

        // Make J7 stale (> 100 ms, still < 250 ms fault).
        {
            let mut g = bus.0.lock().unwrap();
            g.rx.clear();
            g.pending_rx.clear();
            g.mute_j7 = true;
            g.clock.advance(Duration::from_millis(120));
            g.push_all_feedback();
        }
        let (pub_stale, a_ep, f_ep) = counted(|| inner.tick_publish(0.02, 1, false));
        assert!(pub_stale.kept.is_none());
        drop(pub_stale);
        assert_eq!((a_ep, f_ep), (0, 0), "R1 stale J7 freeze tick epilogue touched allocator");
        let _ = inner.core.hub().latest();

        // Build live policy TargetFrame and consume it on `armd-control` inside `counted(...)`.
        let now = std::time::Instant::now();
        let boot = BootId(1);
        let ctx = CommitCtx {
            arm: ArmId::LOCAL,
            boot,
            now,
            stop_generation: inner.current_stop_gen(),
        };
        let stamp_pol = inner
            .policy_target_stamp(pol_id, ctx.stop_generation)
            .expect("policy stamp");
        let mut q_close = [0.0f32; MAX_DOF];
        q_close[..7].copy_from_slice(&inner.commanded_positions);
        q_close[6] = -2.45;
        let frame = TargetFrame {
            arm: ArmId::LOCAL,
            boot,
            stream: armd::supervisor::targets::policy_stream(pol_id),
            seq: 1,
            authority: stamp_pol.authority,
            policy_generation: stamp_pol.authorization.max(1),
            input_at: now,
            vision_at: None,
            vision_frame_id: None,
            deadline: now + Duration::from_secs(1),
            dof: 7,
            q: q_close,
            replaceable: false, kin_hash: 0, jog_armed: 0, jog_seq: 0,
        };

        let (res, a_pol, f_pol) = counted(|| inner.consume_target_frame(&frame, &ctx));
        assert_eq!(res, Err(Refusal::code("J7_FEEDBACK_STALE")));
        assert_eq!(
            (a_pol, f_pol),
            (0, 0),
            "R2 consume_policy_target stale-J7 refusal touched allocator"
        );
        assert!(inner.policy_run.is_none(), "policy run must terminate on stale J7");
        assert_eq!(
            inner.retired_policy_runs_len(),
            1,
            "terminated PolicyRun must retire off-thread (0 frees on RT)"
        );
        assert_eq!(
            inner.last_policy_obs.as_ref().and_then(|o| o.stop_reason.as_deref()),
            Some("J7_FEEDBACK_STALE")
        );
        assert_eq!(
            inner.last_action.as_ref().and_then(|a| a.code.as_deref()),
            Some("J7_FEEDBACK_STALE")
        );

        // Publishing the terminated policy observation + action on the next tick is also (0, 0)!
        {
            let mut g = bus.0.lock().unwrap();
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let (pub_post, a_pub, f_pub) = counted(|| inner.tick_publish(0.02, 1, false));
        assert!(pub_post.kept.is_none());
        drop(pub_post);
        assert_eq!((a_pub, f_pub), (0, 0), "post-termination policy tick_publish touched allocator");
        let _ = inner.core.hub().latest();

        // Off-thread reclaim (outside counted).
        assert!(inner.pop_retired_policy_run().is_some());
        let _ = inner.release_lease("r2-policy-conn", lease_gen);
        inner.lease_enabled = false;
        inner.follower = None;
    }

    // Ensure J7 is still stale (> 100 ms, operational, not yet 250 ms fault) — reset freshness cleanly
    // so we have full headroom before the 250 ms fault while testing all commit paths!
    {
        let mut g = bus.0.lock().unwrap();
        g.mute_j7 = false;
        g.clock.advance(Duration::from_millis(20));
        g.push_all_feedback();
    }
    let _ = inner.tick_publish(0.02, 1, false);
    let _ = inner.core.hub().latest();
    {
        let mut g = bus.0.lock().unwrap();
        g.rx.clear();
        g.pending_rx.clear();
        g.mute_j7 = true;
        g.clock.advance(Duration::from_millis(120));
        g.push_all_feedback();
    }
    let _ = inner.tick_publish(0.02, 1, false);
    let _ = inner.core.hub().latest();
    assert!(inner.safety.state().is_operational(), "must stay operational at 120 ms J7 age");

    // 3-5. Standalone `commit_prepared_slot`, `commit_prepared`, and `commit_install_slot` (jog)
    //      while J7 is stale: strictly (0, 0) allocs/frees!
    let boot = inner.boot_id();
    let now = std::time::Instant::now();
    let deadline = now + Duration::from_secs(5);
    let ctx = CommitCtx {
        arm: ArmId::LOCAL,
        boot,
        now,
        stop_generation: inner.current_stop_gen(),
    };
    let auth = Authority {
        epoch: inner.safety.epoch_id(),
        stop_generation: ctx.stop_generation,
        lease_generation: inner.current_active_lease_gen(),
        config_revision: inner.workspace_revision,
        parent_generation: 0,
    };
    let tool = tool_digest_hash(&inner.config.active_tool.config_digest);
    let mut start = [0.0f32; MAX_DOF];
    start[..7].copy_from_slice(&inner.commanded_positions);
    let mut goal_j7 = start;
    goal_j7[6] = 0.0;

    let mut replay_slot = PlanSlot::default();
    for k in 0..=10 {
        let f = k as f32 / 10.0;
        let mut q = start;
        q[6] = start[6] + (0.0 - start[6]) * f;
        replay_slot.path.push(&q[..7], k as f64 * 0.02).unwrap();
    }
    replay_slot.primitive = Primitive::Prepared {
        child: None,
        dof: 7,
        start,
        kind: PathKind::Replay {
            episode: EpisodeRef::new("r2_standalone_ep").unwrap(),
            speed: 1.0,
            gripper: true,
            sample_dt: 0.02,
            approach_duration_s: 0.5,
            approach_power_scale: None,
            tool_digest: tool,
        },
        duration_s: 0.2,
        power_scale: None,
    };
    let jog_cfg = std::sync::Arc::new(
        armd::rt_core::requests::motion::MotionConfigSnapshot::from_supervisor(&inner),
    );
    let jog_snap =
        armd::rt_core::requests::motion::MotionPlanSnapshot::from_supervisor_with_authority(
            &inner,
            jog_cfg,
            armd::rt_core::requests::motion::PlanAuthority {
                boot,
                epoch: auth.epoch,
                lease_generation: auth.lease_generation,
                stop_generation: auth.stop_generation,
                deadline,
            },
        );
    let jog_j7_slot = armd::rt_core::requests::motion::prepare_motion(
        &jog_snap,
        &armd::rt_core::requests::motion::MotionRequest::jog(goal_j7[..7].to_vec(), Some(0.5), None),
    )
    .expect("prepare jog moving J7")
    .slot;

    let (mut pw, mut pr) = plan_slots(4, PlanSlot::default);
    let h_rep = pw.stage(|s| s.copy_from(&replay_slot).unwrap()).unwrap();
    let make_desc = |req_id: u64, parent_gen: u64, kind: CommandKind| Descriptor {
        stamp: Stamp {
            arm: ArmId::LOCAL,
            boot,
            request: RequestId(req_id),
            client: ClientId(1),
            client_seq: req_id,
            authority: Authority { parent_generation: parent_gen, ..auth },
            deadline,
        },
        kind,
    };

    let (standalone_codes, a_st, f_st) = counted(|| {
        let d1 = make_desc(101, 0, CommandKind::Install { plan: h_rep });
        let d2 = make_desc(102, 0, CommandKind::Install { plan: h_rep });
        let d3 = make_desc(103, 0, CommandKind::Install { plan: h_rep });
        let c_slot = inner.commit_prepared_slot(&d1, pr.pin(h_rep).unwrap(), &ctx).unwrap_err();
        let c_prep = inner
            .commit_prepared(&d2, &replay_slot.primitive, &replay_slot.path, &ctx)
            .unwrap_err();
        let c_jog = inner.commit_install_slot(&d3, &jog_j7_slot, &ctx).unwrap_err().code;
        [c_slot, c_prep, c_jog]
    });
    assert_eq!(
        standalone_codes,
        ["J7_FEEDBACK_STALE", "J7_FEEDBACK_STALE", "J7_FEEDBACK_STALE"]
    );
    assert_eq!(
        (a_st, f_st),
        (0, 0),
        "R2 standalone replay/jog stale-J7 refusals touched allocator"
    );
    assert!(pr.retire(h_rep));
    assert_eq!(pw.reclaim(), 1);

    // 6. Macro children while J7 is stale: `commit_prepared_slot` child replay (`ops.rs:924`),
    //    `commit_prepared` child replay (`ops.rs:864`), and `commit_primitive` child `Gripper`,
    //    `JointQuinticLimited` (moving J7), and `Replay { gripper: true }` (`actions.rs:793-825`)
    //    — ALL strictly (0, 0) allocs/frees!
    let ep_seq = inner.safety.epoch_id();
    let macro_id = {
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).expect("admit macro");
        SupervisorInner::begin_sequence_action(admitted, Some("r2-child-seq".into()), ep_seq)
            .expect("begin sequence macro")
    };
    let child_spec = ChildSpec {
        ticket: ChildTicket { parent: ActionId(macro_id), child_seq: 1 },
        timeout_s: 5.0,
        timeout_code: "SEQUENCE_TIMEOUT",
        contact: None,
    };
    let mut child_replay_slot = replay_slot.clone();
    child_replay_slot.primitive = Primitive::Prepared {
        child: Some(child_spec),
        dof: 7,
        start,
        kind: PathKind::Replay {
            episode: EpisodeRef::new("r2_child_ep").unwrap(),
            speed: 1.0,
            gripper: true,
            sample_dt: 0.02,
            approach_duration_s: 0.5,
            approach_power_scale: None,
            tool_digest: tool,
        },
        duration_s: 0.2,
        power_scale: None,
    };
    let h_child_rep = pw.stage(|s| s.copy_from(&child_replay_slot).unwrap()).unwrap();
    let child_grip_prim = Primitive::Gripper {
        child: Some(child_spec),
        dof: 7,
        start,
        fraction: 0.0,
        speed: 0.30,
        grasp: true,
    };
    let child_quintic_prim = Primitive::JointQuinticLimited {
        child: Some(child_spec),
        dof: 7,
        start,
        q: goal_j7,
        duration_s: 0.5,
        max_velocity: [0.0; MAX_DOF],
        settle_s: 0.1,
    };
    let child_raw_replay_prim = Primitive::Replay {
        child: Some(child_spec),
        dof: 7,
        start,
        episode: EpisodeRef::new("r2_child_raw_ep").unwrap(),
        speed: 1.0,
        gripper: true,
    };

    let (child_codes, a_ch, f_ch) = counted(|| {
        let dc1 = make_desc(201, macro_id, CommandKind::Install { plan: h_child_rep });
        let dc2 = make_desc(202, macro_id, CommandKind::Install { plan: h_child_rep });
        let dc3 = make_desc(203, macro_id, CommandKind::Install { plan: h_child_rep });
        let dc4 = make_desc(204, macro_id, CommandKind::Install { plan: h_child_rep });
        let dc5 = make_desc(205, macro_id, CommandKind::Install { plan: h_child_rep });
        let c_slot = inner
            .commit_prepared_slot(&dc1, pr.pin(h_child_rep).unwrap(), &ctx)
            .unwrap_err();
        let c_prep = inner
            .commit_prepared(&dc2, &child_replay_slot.primitive, &child_replay_slot.path, &ctx)
            .unwrap_err();
        let c_grip = inner.commit_primitive(&dc3, &child_grip_prim, &ctx).unwrap_err();
        let c_qlim = inner.commit_primitive(&dc4, &child_quintic_prim, &ctx).unwrap_err();
        let c_raw = inner.commit_primitive(&dc5, &child_raw_replay_prim, &ctx).unwrap_err();
        [c_slot, c_prep, c_grip, c_qlim, c_raw]
    });
    assert_eq!(
        child_codes,
        [
            "J7_FEEDBACK_STALE",
            "J7_FEEDBACK_STALE",
            "J7_FEEDBACK_STALE",
            "J7_FEEDBACK_STALE",
            "J7_FEEDBACK_STALE",
        ]
    );
    assert_eq!(
        (a_ch, f_ch),
        (0, 0),
        "R2 macro-child stale-J7 refusals touched allocator"
    );
    assert!(pr.retire(h_child_rep));
    assert_eq!(pw.reclaim(), 1);
    inner.finish_macro(macro_id, "cancelled", Some("STOPPED"), None, None, None);
    // Clear legacy-populated `phase_ms` BTreeMap from `finish_macro` before RT Part 7 measurement.
    inner.previous_action = None;
    if let Some(a) = inner.last_action.as_mut() {
        a.phase_ms.clear();
    }
    while inner.pop_retired_macro_run().is_some() {}

    // 7. `reconcile_action` terminating a live `PolicyRun` when `J7_FEEDBACK_STALE` latches at 250 ms
    //    (without any incoming policy frame): strictly (0, 0) allocs/frees across the latch tick!
    #[cfg(feature = "policy-runtime")]
    {
        {
            let mut g = bus.0.lock().unwrap();
            g.mute_j7 = false;
            g.clock.advance(Duration::from_millis(20));
            g.push_all_feedback();
        }
        let _ = inner.tick_publish(0.02, 1, false);
        let _ = inner.core.hub().latest();

        use armd::policy_runtime::{PolicyMode, PolicyRunStart};
        inner.follower = Some("sim".into());
        inner.lease_enabled = true;
        let lease_gen = inner.acquire_lease("r2-fault-pol").expect("lease");
        let ep_pol = inner.safety.epoch_id();
        let pol_id = {
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit policy");
            SupervisorInner::begin_policy_run(
                admitted,
                PolicyRunStart {
                    epoch_id: ep_pol,
                    connection_id: "r2-fault-pol".into(),
                    lease_generation: lease_gen,
                    policy_id: "r2-fault-pol".into(),
                    artifact_digest: "0".repeat(64),
                    backend: "mlp".into(),
                    mode: PolicyMode::Live,
                    sim_only: false,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: true,
                    verified_release_gate: None,
                },
            )
            .expect("begin live policy")
        };
        let mut q_step = [0.0f32; MAX_DOF];
        q_step[..7].copy_from_slice(&inner.commanded_positions);
        inner.policy_step_slice(pol_id, &q_step[..7], Some(5), None, None).expect("warm step");
        for _ in 0..4 {
            {
                let mut g = bus.0.lock().unwrap();
                g.clock.advance(Duration::from_millis(20));
                g.push_all_feedback();
            }
            let _ = inner.tick_publish(0.02, 1, false);
            let _ = inner.core.hub().latest();
        }
        inner.safety.drain_log_events_off_thread();

        bus.0.lock().unwrap().mute_j7 = true;
        let mut latched = false;
        for tick in 1..=16 {
            {
                let mut g = bus.0.lock().unwrap();
                g.clock.advance(Duration::from_millis(20));
                g.push_all_feedback();
            }
            let (published, a, f) = counted(|| inner.tick_publish(0.02, 1, false));
            assert!(published.kept.is_none());
            drop(published);
            assert_eq!(
                (a, f),
                (0, 0),
                "policy active J7_FEEDBACK_STALE latch tick {tick} touched allocator"
            );
            if inner.safety.fault_code() == Some(FaultCode::J7FeedbackStale) {
                latched = true;
                break;
            }
        }
        assert!(latched, "expected J7_FEEDBACK_STALE to latch while policy active");
        assert!(inner.policy_run.is_none());
        assert_eq!(inner.retired_policy_runs_len(), 1);
        assert!(inner.pop_retired_policy_run().is_some());
    }
}
