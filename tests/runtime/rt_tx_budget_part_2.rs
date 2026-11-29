
#[test]
fn same_tick_budget_persists_across_multiple_calls_and_enobufs_retry() {
    // Part A: within a single receive tick, write_joint_targets_bounded + drain_pending_tx +
    // another write share the exact same max_frames and backpressure closure.
    let (mut d, bus, _) = enabled_driver();
    d.set_tx_budget(TxBudget { max_frames: 4, max_duration: ms(5), frame_max_age: ms(45) });
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    bus.clear();
    reset_tx_metrics();

    assert_eq!(
        d.write_joint_targets_bounded(&targets_const(0.2)).unwrap(),
        TxBatchOutcome::Deferred { pending: 3 }
    );
    assert_eq!(bus.with(|s| s.tx_log.len()), 4);

    // Same tick (no read_joint_states / begin_tx_tick): drain_pending_tx and a second write must
    // make ZERO additional transmit attempts because max_frames (4) is already exhausted.
    assert_eq!(d.drain_pending_tx().unwrap(), TxBatchOutcome::Deferred { pending: 3 });
    assert_eq!(
        d.write_joint_targets_bounded(&targets_const(-0.2)).unwrap(),
        TxBatchOutcome::Deferred { pending: 7 }
    );
    assert_eq!(bus.with(|s| s.tx_log.len()), 4, "no extra attempts in the same tick");

    // Part B: immediate retry after ENOBUFS in the same tick stays closed (0 extra attempts),
    // even when max_frames and max_duration still have spare headroom.
    let (mut d, bus, _) = enabled_driver();
    d.set_tx_budget(TxBudget { max_frames: 16, max_duration: ms(5), frame_max_age: ms(45) });
    bus.with(|s| {
        s.push_all_feedback();
        s.tx_script.push_back((TxRule::Ok, us(10)));
        s.tx_script.push_back((TxRule::Enobufs, us(10)));
    });
    d.read_joint_states().unwrap();
    bus.clear();
    reset_tx_metrics();

    assert_eq!(
        d.write_joint_targets_bounded(&targets_const(0.3)).unwrap(),
        TxBatchOutcome::Deferred { pending: 6 }
    );
    assert_eq!(bus.with(|s| s.tx_log.len()), 2);

    // Immediate drain in the same tick must NOT probe the bus again.
    assert_eq!(d.drain_pending_tx().unwrap(), TxBatchOutcome::Deferred { pending: 6 });
    assert_eq!(bus.with(|s| s.tx_log.len()), 2, "ENOBUFS closure must persist within the tick");

    // Next receive tick opens a fresh pass and delivers the remaining 6 frames.
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    assert_eq!(d.drain_pending_tx().unwrap(), TxBatchOutcome::Complete);
    assert_eq!(bus.with(|s| s.tx_accepted.len()), 7);
}

#[test]
fn stop_during_final_send_or_flush_fails_closed_for_unfenced_and_fenced_mit() {
    // Part A: unfenced batch fully transmitted, stop raised during flush() -> Err(EstopInhibited), never Complete.
    let (mut d, bus, _) = enabled_driver();
    let stops = StopRequests::new();
    d.set_estop_gate(
        EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)))
            .with_stops(stops.clone()),
    );
    let stops_hook = stops.clone();
    bus.with(|s| {
        s.on_flush = Some(Arc::new(move || {
            let _ = stops_hook.request();
        }));
    });
    let err = d.write_joint_targets_bounded(&targets_const(0.25)).unwrap_err();
    assert!(is_estop_inhibited(&err), "stop during final flush must not return Complete: {err:?}");
    assert_eq!(bus.with(|s| s.tx_accepted.len()), 7);
    assert_eq!(d.pending_tx_len(), 0);

    // Part B: fenced MIT batch fully transmitted, stop raised during final transmit -> trips fence,
    // invalidates cached frames, and returns Err(EstopInhibited), never Complete.
    let (mut d, bus, clock) = enabled_driver();
    let hold = targets_const(0.0);
    let modes = [
        JointMode::Position,
        JointMode::Position,
        JointMode::Position,
        JointMode::Mit,
        JointMode::Position,
        JointMode::Position,
        JointMode::Position,
    ];
    d.set_joint_modes(&modes, &hold).unwrap();
    d.set_mit_deadline_fence(Some(ms(45)), ms(300));
    let stops = StopRequests::new();
    d.set_estop_gate(
        EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)))
            .with_stops(stops.clone()),
    );
    bus.clear();
    let stops_hook = stops.clone();
    bus.with(|s| {
        s.on_tx = Some(Arc::new(move |idx, _| {
            if idx == 6 {
                let _ = stops_hook.request();
            }
        }));
    });
    let err = d.write_joint_targets_bounded(&targets_const(0.1)).unwrap_err();
    assert!(is_estop_inhibited(&err), "fenced stop during final frame must fail closed: {err:?}");
    assert!(
        d.mit_fence_trip().is_some_and(|r| r.contains("E-stop")),
        "fenced MIT stop during final frame must trip fence: {:?}",
        d.mit_fence_trip()
    );
    // Cached output invalidated: later ticks send nothing even after stop applied.
    stops.mark_applied(stops.current());
    bus.with(|s| s.on_tx = None);
    bus.clear();
    clock.advance(ms(50));
    let _ = d.read_joint_states();
    assert!(d.write_joint_targets_bounded(&targets_const(0.1)).is_err());
    assert!(bus.with(|s| s.tx_log.is_empty()));
}

#[test]
fn receive_recovery_obeys_stop_gate_and_refresh_flush_failure_propagates() {
    // Part A: receive-side recovery with cached MIT output obeys stop raised during first recovery send.
    let (mut d, bus, clock) = enabled_driver();
    let hold = targets_const(0.0);
    let modes = [
        JointMode::Mit,
        JointMode::Mit,
        JointMode::Position,
        JointMode::Position,
        JointMode::Position,
        JointMode::Position,
        JointMode::Position,
    ];
    d.set_joint_modes(&modes, &hold).unwrap();
    // Stage a pending frame on a partial write so we can also confirm recovery stop drops pending motion.
    d.set_tx_budget(TxBudget { max_frames: 4, max_duration: ms(5), frame_max_age: ms(45) });
    assert_eq!(
        d.write_joint_targets_bounded(&targets_const(0.15)).unwrap(),
        TxBatchOutcome::Deferred { pending: 3 }
    );
    let stops = StopRequests::new();
    d.set_estop_gate(
        EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)))
            .with_stops(stops.clone()),
    );
    // Advance 50 ms (>= 45 ms recovery threshold, < 100 ms refresh threshold) with all feedback stale.
    clock.advance(ms(50));
    bus.clear();
    let stops_hook = stops.clone();
    bus.with(|s| {
        s.on_tx = Some(Arc::new(move |idx, _| {
            if idx == 0 {
                let _ = stops_hook.request();
            }
        }));
    });
    d.read_joint_states().unwrap();
    assert_eq!(
        bus.with(|s| s.tx_log.len()),
        1,
        "stop raised during first MIT recovery send must inhibit remaining recovery frames"
    );
    assert_eq!(d.pending_tx_len(), 0, "stop during recovery must clear pending motion queue");

    // Already-pending stop inhibits ALL recovery frames (0 sent).
    bus.with(|s| s.on_tx = None);
    bus.clear();
    clock.advance(ms(50));
    d.read_joint_states().unwrap();
    assert!(
        bus.with(|s| s.tx_log.iter().all(|f| f.id == 0x7FF)),
        "already-pending stop must inhibit every recovery command: {:?}",
        bus.with(|s| s.tx_log.clone())
    );

    // Part B: 0xCC refresh flush failure propagates Err, closes the shared pass, and drops pending motion.
    for flush_rule in [TxRule::WouldBlock, TxRule::Enobufs, TxRule::HardError] {
        let (mut d, bus, clock) = enabled_driver();
        d.set_tx_budget(TxBudget { max_frames: 4, max_duration: ms(5), frame_max_age: ms(45) });
        assert_eq!(
            d.write_joint_targets_bounded(&targets_const(0.02)).unwrap(),
            TxBatchOutcome::Deferred { pending: 3 }
        );
        for step in 0..3 {
            if step > 0 {
                clock.advance(ms(10));
            }
            bus.with(|s| s.push_all_feedback());
            d.read_joint_states().unwrap();
        }
        d.set_torque(false).unwrap(); // disabled -> stale >= 100 ms sends 0xCC refreshes only
        // Re-queue pending motion frames isn't needed while disabled, verify pass closure + Err propagation.
        clock.advance(ms(120));
        bus.clear();
        bus.with(|s| s.flush_error = Some(flush_rule));
        let err = d.read_joint_states().unwrap_err();
        match flush_rule {
            TxRule::WouldBlock => assert!(matches!(err, ArmDriverError::Transport(TransportError::WouldBlock)), "{err:?}"),
            TxRule::Enobufs => assert!(matches!(err, ArmDriverError::Transport(TransportError::NoBufferSpace)), "{err:?}"),
            TxRule::HardError => assert!(matches!(err, ArmDriverError::Transport(TransportError::Can(_))), "{err:?}"),
            TxRule::Ok => unreachable!(),
        }
        // Pass must be closed in the same tick: a subsequent target write makes 0 new TX attempts.
        let attempts_after_rx = bus.with(|s| s.tx_log.len());
        let out = d.write_joint_targets_bounded(&targets_const(0.2)).unwrap();
        assert_eq!(out, TxBatchOutcome::Deferred { pending: 7 });
        assert_eq!(
            bus.with(|s| s.tx_log.len()),
            attempts_after_rx,
            "refresh flush failure must close the tick pass against subsequent target writes"
        );
    }
}

#[test]
fn preflight_rejection_trips_mit_fence_and_clears_pending_queue() {
    // Part A: with MIT fence armed, wrong joint count trips fence & clears cached output while
    // preserving JointCountMismatch.
    let (mut d, bus, _) = enabled_driver();
    let hold = targets_const(0.0);
    let modes = [
        JointMode::Position,
        JointMode::Position,
        JointMode::Position,
        JointMode::Mit,
        JointMode::Position,
        JointMode::Position,
        JointMode::Position,
    ];
    d.set_joint_modes(&modes, &hold).unwrap();
    d.set_mit_deadline_fence(Some(ms(45)), ms(300));
    bus.clear();
    let err = d.write_joint_targets_bounded(&targets_const(0.1)[..3]).unwrap_err();
    assert!(matches!(err, ArmDriverError::JointCountMismatch { expected: 7, actual: 3 }), "{err:?}");
    assert!(d.mit_fence_trip().is_some(), "preflight rejection under MIT fence must trip the group");
    assert!(bus.with(|s| s.tx_log.is_empty()));

    // Part B: deferred bounded batch followed by legacy write_joint_targets with wrong count
    // discards the previously queued pending frames while returning JointCountMismatch.
    let (mut d, bus, _) = enabled_driver();
    d.set_tx_budget(TxBudget { max_frames: 4, max_duration: ms(5), frame_max_age: ms(45) });
    assert_eq!(
        d.write_joint_targets_bounded(&targets_const(0.2)).unwrap(),
        TxBatchOutcome::Deferred { pending: 3 }
    );
    assert_eq!(d.pending_tx_len(), 3);
    d.begin_tx_tick();
    reset_tx_metrics();
    let err = d.write_joint_targets(&targets_const(0.2)[..2]).unwrap_err();
    assert!(matches!(err, ArmDriverError::JointCountMismatch { expected: 7, actual: 2 }), "{err:?}");
    assert_eq!(d.pending_tx_len(), 0, "preflight rejection must invalidate carried pending frames");
    let m = take_tx_metrics();
    assert_eq!((m.dropped_stopped, m.pending), (3, 0));
    bus.clear();
    d.begin_tx_tick();
    assert_eq!(d.drain_pending_tx().unwrap(), TxBatchOutcome::Complete);
    assert!(bus.with(|s| s.tx_log.is_empty()));
}

#[test]
fn frames_expiring_during_flush_drop_stale_and_return_timeout() {
    // Frame 0 succeeds, frame 1 hits WouldBlock, then successful flush() advances clock to 45 ms:
    // remaining 6 current-batch frames expire during flush -> dropped as stale, queue empty,
    // and write_joint_targets_bounded reports Expired { dropped: 6, pending: 0 } uniformly
    // (never Deferred), while legacy write_joint_targets maps Expired to Timeout.
    let (mut d, bus, clock) = enabled_driver();
    d.set_tx_budget(TxBudget { max_frames: 16, max_duration: ms(5), frame_max_age: ms(45) });
    let clock_hook = clock.clone();
    bus.with(|s| {
        s.tx_script.push_back((TxRule::Ok, Duration::ZERO));
        s.tx_script.push_back((TxRule::WouldBlock, Duration::ZERO));
        s.on_flush = Some(Arc::new(move || {
            clock_hook.advance(ms(45));
        }));
    });
    reset_tx_metrics();
    assert_eq!(
        d.write_joint_targets_bounded(&targets_const(0.3)).unwrap(),
        TxBatchOutcome::Expired { dropped: 6, pending: 0 }
    );
    assert_eq!(d.pending_tx_len(), 0, "expired frames must not remain queued after flush");
    let m = take_tx_metrics();
    assert_eq!((m.frames, m.would_block, m.dropped_stale, m.pending), (1, 1, 6, 0));

    let (mut d, bus, clock) = enabled_driver();
    d.set_tx_budget(TxBudget { max_frames: 16, max_duration: ms(5), frame_max_age: ms(45) });
    let clock_hook = clock.clone();
    bus.with(|s| {
        s.tx_script.push_back((TxRule::Ok, Duration::ZERO));
        s.tx_script.push_back((TxRule::WouldBlock, Duration::ZERO));
        s.on_flush = Some(Arc::new(move || {
            clock_hook.advance(ms(45));
        }));
    });
    let err = d.write_joint_targets(&targets_const(0.3)).unwrap_err();
    assert!(matches!(err, ArmDriverError::Transport(TransportError::Timeout)), "{err:?}");
}

#[test]
fn refresh_round_robin_covers_all_stale_motors_without_starving_j7() {
    // All 7 motors stay silent (stale >= 100 ms) while TX budget allows only 1 refresh per pass.
    // Within 7 consecutive passes every motor 1..=7 (including J7) must receive a 0xCC refresh.
    let (mut d, bus, clock) = enabled_driver();
    d.set_torque(false).unwrap();
    d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });

    // Suppress automatic 0xCC replies by making transmit drop them? VirtualBus pushes feedback
    // inside handle_frame on 0xCC; clear rx before each pass so all 7 motors stay stale!
    clock.advance(ms(120));
    bus.clear();
    let mut refreshed_ids = Vec::new();
    for pass in 0..7 {
        bus.with(|s| {
            s.rx.clear();
            s.tx_log.clear();
            s.tx_accepted.clear();
        });
        d.read_joint_states().unwrap();
        let pass_ids: Vec<u16> = bus.with(|s| {
            s.tx_accepted
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                .map(|f| u16::from_le_bytes([f.data[0], f.data[1]]))
                .collect()
        });
        assert_eq!(pass_ids.len(), 1, "pass {pass} must send exactly 1 refresh under max_frames=1: {pass_ids:?}");
        refreshed_ids.extend(pass_ids);
        clock.advance(ms(20));
    }
    assert_eq!(
        refreshed_ids,
        vec![1, 2, 3, 4, 5, 6, 7],
        "7 constrained passes must refresh every stale motor J1..J7 without starving J7"
    );

    // Immediately after the full 7-motor sweep finishes (20 ms < 100 ms cooldown), no extra 0xCC spam.
    bus.with(|s| {
        s.rx.clear();
        s.tx_log.clear();
        s.tx_accepted.clear();
    });
    d.read_joint_states().unwrap();
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "100 ms cooldown must apply once a full refresh sweep completes"
    );

    // After 100 ms cooldown, the next sweep starts again at J1 and again covers J1..J7 in 7 passes
    // even when passes are spaced 120 ms apart.
    clock.advance(ms(100));
    let mut second_round = Vec::new();
    for _ in 0..7 {
        bus.with(|s| {
            s.rx.clear();
            s.tx_log.clear();
            s.tx_accepted.clear();
        });
        d.read_joint_states().unwrap();
        let pass_ids: Vec<u16> = bus.with(|s| {
            s.tx_accepted
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                .map(|f| u16::from_le_bytes([f.data[0], f.data[1]]))
                .collect()
        });
        assert_eq!(pass_ids.len(), 1);
        second_round.extend(pass_ids);
        clock.advance(ms(120));
    }
    assert_eq!(second_round, vec![1, 2, 3, 4, 5, 6, 7]);
}

#[test]
fn merge_check_production_supervisor_estop_gate_with_stops_via_zero_offset_driver() {
    // Merge-check test: wire the real DamiaoArmDriver through the production
    // `SupervisorInner::with_driver` (which wraps in `ZeroOffsetDriver`) and
    // `SupervisorInner::attach_stop_requests` so `SupervisorInner::estop_gate()` carries
    // `with_stops` without any manual `.with_stops(...)` in the test.
    struct SharedDamiao(Arc<Mutex<DamiaoArmDriver<VirtualBus>>>);
    impl ArmDriver for SharedDamiao {
        fn capabilities(&self) -> armd::driver::DriverCapabilities { self.0.lock().unwrap().capabilities() }
        fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> {
            self.0.lock().unwrap().read_joint_states()
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.0.lock().unwrap().write_joint_targets(targets)
        }
        fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
            self.0.lock().unwrap().set_torque(enabled)
        }
        fn set_estop_gate(&mut self, gate: EstopGate) {
            self.0.lock().unwrap().set_estop_gate(gate);
        }
    }

    // Path A: production `SupervisorInner::with_driver` (wraps in `ZeroOffsetDriver`) +
    // `SupervisorInner::attach_stop_requests` -> forwards `inner.estop_gate()` through `ZeroOffsetDriver`.
    let (mut d, bus, clock) = enabled_driver();
    d.set_tx_budget(TxBudget { max_frames: 4, max_duration: ms(5), frame_max_age: ms(45) });
    let shared = Arc::new(Mutex::new(d));
    let stops = StopRequests::new();
    let cfg = ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() };
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(SharedDamiao(shared.clone())));
    inner.attach_stop_requests(stops.clone());

    assert_eq!(
        shared.lock().unwrap().write_joint_targets_bounded(&targets_const(0.35)).unwrap(),
        TxBatchOutcome::Deferred { pending: 3 }
    );
    // Request and apply an ORDINARY authorized stop using SupervisorInner::authorized_stop()
    // before advancing the applied generation (matching src/supervisor.rs:3576-3577; E-stop
    // stays at generation 0 and unlatched).
    let g = stops.request();
    assert!(inner.estop_gate().pending(), "ordinary stop must be pending before applied");
    let _ = inner.authorized_stop();
    stops.mark_applied(g);
    assert!(!inner.estop_gate().pending(), "ordinary stop is applied (requested == applied)");
    assert_eq!(inner.estop_gate().generations(), (0, 1));
    assert_eq!(inner.requested_estop_count.load(Ordering::SeqCst), 0);

    bus.clear();
    reset_tx_metrics();
    clock.advance(ms(10));
    shared.lock().unwrap().begin_tx_tick();
    let err = shared.lock().unwrap().drain_pending_tx().unwrap_err();
    assert!(is_estop_inhibited(&err), "applied ordinary stop via production SupervisorInner::estop_gate must invalidate deferred frames: {err:?}");
    assert!(bus.with(|s| s.tx_log.is_empty()), "no target frame may reach the bus after applied ordinary stop");
    assert_eq!(shared.lock().unwrap().pending_tx_len(), 0);
    let m = take_tx_metrics();
    assert_eq!((m.frames, m.dropped_stopped, m.pending), (0, 3, 0));

    // Path B: direct `ZeroOffsetDriver::set_estop_gate(inner.estop_gate())` using the gate
    // returned by `SupervisorInner::estop_gate()` (carrying `with_stops` from §1).
    let (mut d2, bus2, clock2) = enabled_driver();
    d2.set_tx_budget(TxBudget { max_frames: 4, max_duration: ms(5), frame_max_age: ms(45) });
    let shared2 = Arc::new(Mutex::new(d2));
    let mut wrapped = armd::joint_zero::ZeroOffsetDriver::new(Box::new(SharedDamiao(shared2.clone())), &[0.0; 7]);
    wrapped.set_estop_gate(inner.estop_gate());

    assert_eq!(
        shared2.lock().unwrap().write_joint_targets_bounded(&targets_const(-0.35)).unwrap(),
        TxBatchOutcome::Deferred { pending: 3 }
    );
    let g2 = stops.request();
    assert!(inner.estop_gate().pending());
    stops.mark_applied(g2);
    assert!(!inner.estop_gate().pending());
    assert_eq!(inner.estop_gate().generations(), (0, 2));

    bus2.clear();
    reset_tx_metrics();
    clock2.advance(ms(10));
    shared2.lock().unwrap().begin_tx_tick();
    let err2 = shared2.lock().unwrap().drain_pending_tx().unwrap_err();
    assert!(is_estop_inhibited(&err2), "ZeroOffsetDriver forwarded SupervisorInner::estop_gate must invalidate deferred frames: {err2:?}");
    assert!(bus2.with(|s| s.tx_log.is_empty()), "no target frame may reach the bus on drain");
    assert_eq!(shared2.lock().unwrap().pending_tx_len(), 0);
    let m2 = take_tx_metrics();
    assert_eq!(m2.frames, 0);
    assert_eq!((m2.frames, m2.dropped_stopped, m2.pending), (0, 3, 0));
}

#[test]
fn j7_pos_force_autonomous_recovery_obeys_estop_and_handshake_obeys_tx_budget() {
    fn pf_cfg() -> GripperPosForce {
        GripperPosForce {
            joint: 6,
            current_raw: 460,
            close_speed_rad_s: 0.30,
            closed_rad: 0.0,
            open_rad: -5.7,
            calibrated: false,
            ceiling_torque_nm: None,
            torque_reference: None,
        }
    }

    fn enabled_pos_force_driver() -> (DamiaoArmDriver<VirtualBus>, VirtualBus, MockClock) {
        let limits = b601_limits();
        let (bus, clock) = VirtualBus::new(&limits);
        bus.with(|s| {
            s.motors[6].2 = -1.0;
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap()
            .with_gripper_pos_force(pf_cfg())
            .unwrap();
        // Establish empty-queue boundary, then fresh J7 feedback so feedback_queue_bound[6] is fresh.
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.set_torque(true).expect("enable pos-force driver");
        // Establish fresh post-enable feedback within the 100 ms pos-force bound.
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        bus.clear();
        reset_tx_metrics();
        (d, bus, clock)
    }

    // Part A1 (positive control): at 55 ms (>= 45 ms recovery, <= 100 ms pos-force freshness),
    // autonomous recovery emits a capped 0x307 J7 recovery hold.
    let (mut d, bus, clock) = enabled_pos_force_driver();
    clock.advance(ms(55));
    d.read_joint_states().unwrap();
    let j7_holds: Vec<_> = bus.with(|s| s.tx_accepted.iter().filter(|f| f.id == 0x307).copied().collect());
    assert_eq!(j7_holds.len(), 1, "positive control must emit capped J7 0x307 recovery hold: {j7_holds:?}");

    // Part A2 (pending E-stop and pending ordinary stop via SupervisorInner::estop_gate()):
    // autonomous recovery MUST emit zero 0x307 (and zero 0x101..0x106) recovery frames.
    for trigger_estop in [true, false] {
        let (mut d, bus, clock) = enabled_pos_force_driver();
        let stops = StopRequests::new();
        let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() });
        inner.attach_stop_requests(stops.clone());
        d.set_estop_gate(inner.estop_gate());
        if trigger_estop {
            inner.requested_estop_count.fetch_add(1, Ordering::SeqCst);
        } else {
            let _ = stops.request();
        }
        assert!(inner.estop_gate().pending());
        clock.advance(ms(55));
        bus.clear();
        d.read_joint_states().unwrap();
        let sent = bus.with(|s| s.tx_log.clone());
        assert!(
            sent.is_empty(),
            "trigger_estop={trigger_estop}: pending stop must inhibit ALL recovery frames including J7 0x307: {sent:?}"
        );
    }

    // Part A3 (mid-recovery stop raised AND applied on J1 recovery TX before reaching J7):
    // stop-stamp change breaks the recovery loop before J7 so zero 0x307 reaches the bus.
    let (mut d, bus, clock) = enabled_pos_force_driver();
    let stops = StopRequests::new();
    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() });
    inner.attach_stop_requests(stops.clone());
    d.set_estop_gate(inner.estop_gate());
    let stops_hook = stops.clone();
    bus.with(|s| {
        s.on_tx = Some(Arc::new(move |idx, _| {
            if idx == 0 {
                let g = stops_hook.request();
                stops_hook.mark_applied(g);
            }
        }));
    });
    clock.advance(ms(55));
    d.read_joint_states().unwrap();
    let sent = bus.with(|s| s.tx_log.clone());
    assert_eq!(sent.len(), 1, "applied stop during J1 recovery must stop J2..J7 immediately: {sent:?}");
    assert_eq!(sent[0].id, 0x101);
    assert!(!sent.iter().any(|f| f.id == 0x307), "J7 0x307 recovery hold must not be sent after mid-recovery stop");

    // Part B: TX budget bounds J7 handshake frames (`0xCC` refresh, `CTRL_MODE=4` restore, readback,
    // and pre-enable `0x307` hold). Under `max_frames = 0`, zero J7 handshake frames are sent; once
    // budget is restored, `set_torque(true)` completes cleanly.
    let limits = b601_limits();
    let (bus, clock) = VirtualBus::new(&limits);
    bus.with(|s| {
        s.motors[6].2 = -1.0;
    });
    let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_pos_force(pf_cfg())
        .unwrap();
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    // Age J7 past 100 ms so enable requires a J7 0xCC refresh handshake before CTRL_MODE=4 write.
    clock.advance(ms(120));
    d.set_tx_budget(TxBudget { max_frames: 0, max_duration: ms(5), frame_max_age: ms(45) });
    bus.clear();
    assert!(
        matches!(
            d.begin_torque(true),
            Err(armd::driver::ArmDriverError::WatchdogBudgetInsufficient {
                max_frames: 0,
                required: 8
            })
        ),
        "enable admission must reject max_frames = 0 for 7 motors"
    );
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "rejected enable admission must send 0 frames"
    );
    // Start with valid max_frames = 8 (RefreshBeforeRestore sends 0xCC and returns Pending),
    // then tighten to max_frames = 0 during poll_torque to verify polls stay bounded at 0 frames.
    d.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
    let p = d.begin_torque(true).expect("begin_torque enters RefreshBeforeRestore pending");
    assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
    d.set_tx_budget(TxBudget { max_frames: 0, max_duration: ms(5), frame_max_age: ms(45) });
    bus.with(|s| s.tx_log.clear());
    // Poll once still under max_frames = 0: still 0 frames sent.
    clock.advance(ms(10));
    let p2 = d.poll_torque(clock.now() + ms(5)).expect("still pending within 50 ms refresh deadline");
    assert!(matches!(p2, armd::driver::TorqueProgress::Pending { .. }));
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "max_frames = 0 must keep J7 handshake frames bounded across polls"
    );
    // Restore budget within the refresh deadline -> handshake sends 0xCC, restores CTRL_MODE=4,
    // reads back, sends 0x307 pre-enable hold, and confirms enable.
    d.set_tx_budget(TxBudget::default());
    let mut confirmed = false;
    for _ in 0..50 {
        clock.advance(ms(2));
        match d.poll_torque(clock.now() + ms(5)).expect("poll_torque with restored budget") {
            armd::driver::TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed) => {
                confirmed = true;
                break;
            }
            armd::driver::TorqueProgress::Pending { .. } => {}
            other => panic!("unexpected torque outcome: {other:?}"),
        }
    }
    assert!(confirmed, "J7 handshake should complete once TX budget is restored");
    assert!(bus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC)));
    assert!(bus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)));
}

#[test]
fn deferred_j7_opening_command_rebuilds_with_close_speed_cap_when_feedback_passes_target() {
    // Blocker regression: defer an opening J7 command (allowed higher speed = 2.0 rad/s, raw 200),
    // then deliver fresh feedback placing J7 past the target so the command is now CLOSING.
    // Draining MUST rebuild the J7 frame from live feedback and cap wire speed at close_speed_rad_s
    // (0.30 rad/s -> raw 30), never replaying the cached opening-speed bytes.
    let limits = b601_limits();
    let (bus, clock) = VirtualBus::new(&limits);
    bus.with(|s| {
        s.motors[6].2 = -1.0;
    });
    let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_pos_force(GripperPosForce {
            joint: 6,
            current_raw: 460,
            close_speed_rad_s: 0.30,
            closed_rad: 0.0,
            open_rad: -5.7,
            calibrated: false,
            ceiling_torque_nm: None,
            torque_reference: None,
        })
        .unwrap();
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.set_torque(true).expect("enable");
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();

    // Admission at q = -1.0 toward target = -2.0 (opening toward open_rad = -5.7 at 2.0 rad/s).
    d.set_tx_budget(TxBudget { max_frames: 4, max_duration: ms(5), frame_max_age: ms(45) });
    bus.clear();
    let mut t = targets_const(0.0);
    t[6] = JointTarget { position: -2.0, velocity: Some(2.0), ..JointTarget::position(-2.0) };
    assert_eq!(
        d.write_joint_targets_bounded(&t).unwrap(),
        TxBatchOutcome::Deferred { pending: 3 }
    );
    assert!(!bus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)), "J7 must be deferred");

    // Before draining, fresh feedback arrives showing J7 moved to -2.5 (past target -2.0 -> now CLOSING).
    clock.advance(ms(10));
    bus.with(|s| {
        s.motors[6].2 = -2.5;
        s.push_all_feedback();
    });
    d.read_joint_states().unwrap();
    bus.clear();

    assert_eq!(d.drain_pending_tx().unwrap(), TxBatchOutcome::Complete);
    let j7_frames: Vec<_> = bus.with(|s| s.tx_accepted.iter().filter(|f| f.id == 0x307).copied().collect());
    assert_eq!(j7_frames.len(), 1, "expected 1 J7 0x307 frame on drain: {j7_frames:?}");
    let wire_vel_raw = u16::from_le_bytes([j7_frames[0].data[4], j7_frames[0].data[5]]);
    assert_eq!(
        wire_vel_raw, 30,
        "deferred J7 frame must rebuild from latest feedback with close_speed_rad_s cap (raw 30, not opening 200)"
    );
}

#[test]
fn enable_and_retry_frames_obey_tx_budget_across_polls() {
    // Major 1 regression: with max_frames = 1 throughout the entire PosForce enable handshake
    // (CTRL_MODE=4 restore, readback, 0x307 pre-enable hold, 7 initial enable frames, and retries),
    // NO single poll may transmit more than 1 frame, and enable still completes across polls.
    let limits = b601_limits();
    let (bus, clock) = VirtualBus::new(&limits);
    bus.with(|s| {
        s.motors[6].2 = -1.0;
    });
    let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_pos_force(GripperPosForce {
            joint: 6,
            current_raw: 460,
            close_speed_rad_s: 0.30,
            closed_rad: 0.0,
            open_rad: -5.7,
            calibrated: false,
            ceiling_torque_nm: None,
            torque_reference: None,
        })
        .unwrap();
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();

    d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
    bus.clear();
    assert!(
        matches!(
            d.begin_torque(true),
            Err(armd::driver::ArmDriverError::WatchdogBudgetInsufficient {
                max_frames: 1,
                required: 8
            })
        ),
        "enable admission must reject max_frames=1 for 7 motors"
    );
    // Admit under valid max_frames=8 (7-motor restore+enable still pauses across polls), then
    // tighten to max_frames=1 across polls to verify per-poll TX bounding.
    d.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
    let p = d.begin_torque(true).expect("begin_torque under valid max_frames=8");
    assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
    assert!(
        bus.with(|s| s.tx_log.len()) <= 8,
        "begin_torque exceeded max_frames=8: {:?}",
        bus.with(|s| s.tx_log.clone())
    );
    let mut total_enables = bus.with(|s| {
        s.tx_log
            .iter()
            .filter(|f| f.data == damiao::CMD_ENABLE)
            .count()
    });
    d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });

    let mut confirmed = false;
    for step in 0..120 {
        bus.clear();
        clock.advance(ms(1));
        match d.poll_torque(clock.now() + ms(5)).expect("poll_torque under max_frames=1") {
            armd::driver::TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed) => {
                let sent = bus.with(|s| s.tx_log.clone());
                assert!(
                    sent.len() <= 1,
                    "step {step} exceeded max_frames=1"
                );
                total_enables += sent.iter().filter(|f| f.data == damiao::CMD_ENABLE).count();
                confirmed = true;
                break;
            }
            armd::driver::TorqueProgress::Pending { .. } => {
                let sent = bus.with(|s| s.tx_log.clone());
                assert!(
                    sent.len() <= 1,
                    "step {step} exceeded max_frames=1 (sent {} frames): {sent:?}",
                    sent.len()
                );
                total_enables += sent.iter().filter(|f| f.data == damiao::CMD_ENABLE).count();
            }
            other => panic!("unexpected torque outcome: {other:?}"),
        }
    }
    assert!(confirmed, "enable handshake must carry remaining enable frames across max_frames=1 polls and confirm");
    assert_eq!(total_enables, 7, "all 7 motors enabled 1 frame per poll");
}

#[test]
fn mode_handover_preflights_ctrl_mode_plus_hold_atomically_against_tx_budget() {
    // Major 2 regression: when only 1 TX slot remains (enough for CTRL_MODE=4 but NOT its
    // required 0x307 hold), BOTH set_joint_modes and set_joint_modes_confirmed MUST refuse
    // BEFORE transmitting CTRL_MODE=4 (0 frames on the bus).
    let limits = b601_limits();
    let (bus, _clock) = VirtualBus::new(&limits);
    bus.with(|s| {
        s.motors[6].2 = -1.0;
    });
    let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_pos_force(GripperPosForce {
            joint: 6,
            current_raw: 460,
            close_speed_rad_s: 0.30,
            closed_rad: 0.0,
            open_rad: -5.7,
            calibrated: false,
            ceiling_torque_nm: None,
            torque_reference: None,
        })
        .unwrap();
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.set_torque(true).expect("enable");
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();

    let mut mit_modes = [JointMode::Position; 7];
    mit_modes[6] = JointMode::Mit;
    let hold = targets_const(-1.0);
    d.set_joint_modes(&mit_modes, &hold).expect("switch J7 to MIT");

    let pos_modes = [JointMode::Position; 7];
    d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });

    bus.clear();
    assert!(d.set_joint_modes(&pos_modes, &hold).is_err());
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "set_joint_modes must not send CTRL_MODE=4 without TX budget room for 0x307 hold: {:?}",
        bus.with(|s| s.tx_log.clone())
    );

    // Restore J7 mode tracking back to Mit and verify set_joint_modes_confirmed too.
    d.set_tx_budget(TxBudget::default());
    d.set_joint_modes(&mit_modes, &hold).expect("re-enter MIT");
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
    bus.clear();
    assert!(d.set_joint_modes_confirmed(&pos_modes, &hold).is_err());
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "set_joint_modes_confirmed must not send CTRL_MODE=4 without TX budget room for 0x307 hold: {:?}",
        bus.with(|s| s.tx_log.clone())
    );
}

#[test]
fn pending_stop_inhibits_round_robin_refresh_and_confirmed_mode_handover() {
    // Major 3 regression:
    // Part A: round-robin 0xCC refresh does not transmit while a stop is pending, and resumes
    // once the stop is applied.
    let (mut d, bus, clock) = enabled_driver();
    d.set_torque(false).unwrap();
    let stops = StopRequests::new();
    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() });
    inner.attach_stop_requests(stops.clone());
    d.set_estop_gate(inner.estop_gate());

    let g = stops.request();
    assert!(inner.estop_gate().pending());
    clock.advance(ms(120));
    bus.clear();
    d.read_joint_states().unwrap();
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "pending stop must inhibit 0xCC refresh sweep: {:?}",
        bus.with(|s| s.tx_log.clone())
    );

    // Once applied (requested == applied), read-only 0xCC telemetry refresh resumes.
    let _ = inner.authorized_stop();
    stops.mark_applied(g);
    assert!(!inner.estop_gate().pending());
    bus.clear();
    d.read_joint_states().unwrap();
    assert!(
        bus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC)),
        "0xCC refresh should resume once stop is applied"
    );

    // Part B: set_joint_modes_confirmed under pending stop fails closed with EstopInhibited and 0 frames.
    let (mut d, bus, _) = enabled_driver();
    let stops = StopRequests::new();
    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() });
    inner.attach_stop_requests(stops.clone());
    d.set_estop_gate(inner.estop_gate());
    let _ = stops.request();
    let mut mit_modes = [JointMode::Position; 7];
    mit_modes[3] = JointMode::Mit;
    bus.clear();
    let err = d.set_joint_modes_confirmed(&mit_modes, &targets_const(0.0)).unwrap_err();
    assert!(is_estop_inhibited(&err), "confirmed mode handover must obey pending stop: {err:?}");
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "no frames may be sent during confirmed mode handover under pending stop: {:?}",
        bus.with(|s| s.tx_log.clone())
    );
}

#[test]
fn plain_mode_switch_refuses_pending_or_latched_stop_and_rollback_requires_fresh_measured_hold() {
    // Part A: Pending stop + plain set_joint_modes forward switch -> Err(EstopInhibited) and 0 frames.
    let (mut d, bus, _) = enabled_driver();
    let stops = StopRequests::new();
    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() });
    inner.attach_stop_requests(stops.clone());
    d.set_estop_gate(inner.estop_gate());
    let _ = stops.request();
    let mut mit_modes = [JointMode::Position; 7];
    mit_modes[3] = JointMode::Mit;
    bus.clear();
    let err = d.set_joint_modes(&mit_modes, &targets_const(0.0)).unwrap_err();
    assert!(is_estop_inhibited(&err), "pending stop must refuse plain set_joint_modes: {err:?}");
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "pending stop + set_joint_modes must send 0 frames: {:?}",
        bus.with(|s| s.tx_log.clone())
    );

    // Part B: Latched E-stop (abort_flag = true, estop_gate NOT pending) + forward switch ->
    // BOTH plain set_joint_modes and set_joint_modes_confirmed refuse with 0 frames.
    let (mut d, bus, _) = enabled_driver();
    d.set_abort_flag(Arc::new(AtomicBool::new(true)));
    bus.clear();
    let err_plain = d.set_joint_modes(&mit_modes, &targets_const(0.0)).unwrap_err();
    assert!(is_estop_inhibited(&err_plain), "latched E-stop must refuse plain forward switch: {err_plain:?}");
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "latched E-stop + plain forward switch must send 0 frames: {:?}",
        bus.with(|s| s.tx_log.clone())
    );
    let err_conf = d.set_joint_modes_confirmed(&mit_modes, &targets_const(0.0)).unwrap_err();
    assert!(is_estop_inhibited(&err_conf), "latched E-stop must refuse confirmed forward switch: {err_conf:?}");
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "latched E-stop + confirmed forward switch must send 0 frames: {:?}",
        bus.with(|s| s.tx_log.clone())
    );

    // Part C: Latched E-stop + rollback:
    // - CTRL_MODE writes (both `set_joint_modes` and `set_joint_modes_confirmed` rollbacks) are
    //   `ModeWrite`: refused while pending OR latched with ZERO CTRL_MODE frames sent.
    // - Only a stationary hold frame (`write_estop_hold` -> `RollbackHold`) built from fresh
    //   (<= 100 ms) measured feedback may transmit while latched (stale feedback -> 0 frames).
    let (mut d, bus, clock) = enabled_driver();
    // Establish empty-queue boundary + fresh feedback, then switch J4 into MIT.
    d.read_joint_states().unwrap();
    bus.with(|s| {
        s.motors[3].2 = 0.42;
        s.push_all_feedback();
    });
    d.read_joint_states().unwrap();
    d.set_joint_modes(&mit_modes, &targets_const(0.42)).expect("enter MIT on J4");

    let stops = StopRequests::new();
    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() });
    inner.attach_stop_requests(stops.clone());
    d.set_estop_gate(inner.estop_gate());
    d.set_abort_flag(Arc::new(AtomicBool::new(true)));
    let pending_gen = stops.request();

    // C0: While a stop is PENDING (not yet applied), both mode rollback and estop hold are refused (0 frames).
    bus.clear();
    let pos_modes = [JointMode::Position; 7];
    let err_pending = d.set_joint_modes(&pos_modes, &targets_const(1.75)).unwrap_err();
    assert!(
        is_estop_inhibited(&err_pending),
        "pending stop must refuse base-mode rollback: {err_pending:?}"
    );
    let err_hold_pending = d.write_estop_hold(&targets_const(1.75)).unwrap_err();
    assert!(
        is_estop_inhibited(&err_hold_pending),
        "pending stop must refuse estop hold: {err_hold_pending:?}"
    );
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "pending stop must send 0 frames: {:?}",
        bus.with(|s| s.tx_log.clone())
    );

    // Apply the stop so the gate is no longer pending while E-stop remains LATCHED.
    stops.mark_applied(pending_gen);

    // C1: Even with fresh feedback while LATCHED, rollback CTRL_MODE writes (`set_joint_modes` and
    // `set_joint_modes_confirmed`) are refused and transmit ZERO CTRL_MODE frames!
    d.read_joint_states().unwrap();
    bus.with(|s| {
        s.motors[3].2 = 0.42;
        s.push_all_feedback();
    });
    d.read_joint_states().unwrap();
    bus.clear();
    let err_rb_plain = d.set_joint_modes(&pos_modes, &targets_const(0.42)).unwrap_err();
    assert!(
        is_estop_inhibited(&err_rb_plain),
        "latched E-stop must refuse rollback set_joint_modes: {err_rb_plain:?}"
    );
    let err_rb_conf = d.set_joint_modes_confirmed(&pos_modes, &targets_const(0.42)).unwrap_err();
    assert!(
        is_estop_inhibited(&err_rb_conf),
        "latched E-stop must refuse rollback set_joint_modes_confirmed: {err_rb_conf:?}"
    );
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "latched E-stop + rollback must send 0 CTRL_MODE frames: {:?}",
        bus.with(|s| s.tx_log.clone())
    );

    // C2: Stale feedback (> 100 ms) while latched -> `write_estop_hold` sends 0 frames and fails closed.
    clock.advance(ms(120));
    bus.clear();
    assert!(
        d.write_estop_hold(&targets_const(1.75)).is_err(),
        "stale feedback must refuse write_estop_hold while latched"
    );
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "stale write_estop_hold must send 0 frames: {:?}",
        bus.with(|s| s.tx_log.clone())
    );

    // C3: Fresh feedback at measured q = 0.42 while latched -> `write_estop_hold` succeeds,
    // emits 0 CTRL_MODE frames, and holds J4 at fresh measured ~0.42 (not caller's bogus 1.75).
    d.read_joint_states().unwrap(); // refresh empty-queue boundary (read-only 0xCC allowed while latched)
    bus.with(|s| {
        s.motors[3].2 = 0.42;
        s.push_all_feedback();
    });
    d.read_joint_states().unwrap();
    bus.clear();
    d.write_estop_hold(&targets_const(1.75))
        .expect("write_estop_hold with fresh feedback while latched must succeed");
    let tx = bus.with(|s| s.tx_accepted.clone());
    assert!(
        !tx.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE),
        "latched hold must emit 0 CTRL_MODE register writes: {tx:?}"
    );
    let j4_mit: Vec<_> = tx.iter().filter(|f| f.id == 4).copied().collect();
    assert_eq!(j4_mit.len(), 1, "expected 1 MIT hold frame for J4: {tx:?}");
    let p_u = ((j4_mit[0].data[0] as u16) << 8) | (j4_mit[0].data[1] as u16);
    let lim = b601_limits()[3];
    let wire_pos = damiao::uint_to_float(p_u, lim.p_min, lim.p_max, 16);
    assert!(
        (wire_pos - 0.42).abs() < 1e-2,
        "latched hold must use fresh measured position ~0.42, not caller 1.75 (got {wire_pos})"
    );
}

#[test]
fn gravity_comp_recovery_rebuilds_mit_frame_fresh_and_refuses_stale() {
    let (mut d, bus, clock) = enabled_driver();
    let mut modes = [JointMode::Position; 7];
    modes[3] = JointMode::Mit; // J4 in gravity-comp MIT mode
    d.set_joint_modes(&modes, &targets_const(0.0)).unwrap();

    // Command J4 to target pos=1.25 with explicit MIT gains/torque (kp=12, kd=0.8, tau=1.5),
    // while the motor's actual measured feedback is at pos=0.30.
    let mut cmd = targets_const(0.0);
    cmd[3] = JointTarget {
        position: 1.25,
        velocity: Some(0.5),
        kp: Some(12.0),
        kd: Some(0.8),
        torque: Some(1.5),
    };
    d.write_joint_targets(&cmd).unwrap();
    // Establish an observed-empty receive boundary and fresh feedback at measured pos=0.30.
    d.read_joint_states().unwrap();
    bus.with(|s| {
        s.motors[3].2 = 0.30;
        s.push_all_feedback();
    });
    d.read_joint_states().unwrap();

    // Advance 50 ms (>= 45 ms recovery threshold, <= 100 ms freshness limit) with silent motors.
    clock.advance(ms(50));
    bus.clear();
    d.read_joint_states().unwrap();
    let j4_rec: Vec<_> = bus.with(|s| {
        s.tx_accepted.iter().filter(|f| f.id == 4).copied().collect()
    });
    assert_eq!(
        j4_rec.len(),
        1,
        "fresh gravity-comp recovery must send 1 rebuilt MIT hold frame for J4: {j4_rec:?}"
    );
    let data = j4_rec[0].data;
    let lim = b601_limits()[3];
    let p_u = ((data[0] as u16) << 8) | (data[1] as u16);
    let v_u = ((data[2] as u16) << 4) | ((data[3] as u16) >> 4);
    let kp_u = (((data[3] & 0x0f) as u16) << 8) | (data[4] as u16);
    let kd_u = ((data[5] as u16) << 4) | ((data[6] as u16) >> 4);
    let t_u = (((data[6] & 0x0f) as u16) << 8) | (data[7] as u16);
    let wire_p = damiao::uint_to_float(p_u, lim.p_min, lim.p_max, 16);
    let wire_v = damiao::uint_to_float(v_u, lim.v_min, lim.v_max, 12);
    let wire_kp = damiao::uint_to_float(kp_u, 0.0, 500.0, 12);
    let wire_kd = damiao::uint_to_float(kd_u, 0.0, 5.0, 12);
    let wire_t = damiao::uint_to_float(t_u, lim.t_min, lim.t_max, 12);
    assert!(
        (wire_p - 0.30).abs() < 1e-2,
        "recovery MIT frame must rebuild at fresh measured pos ~0.30, NOT cached target 1.25 (got {wire_p})"
    );
    assert!(
        wire_v.abs() < 2e-2,
        "recovery MIT hold must zero velocity, NOT replay cached 0.5 (got {wire_v})"
    );
    assert!((wire_kp - 12.0).abs() < 0.3, "expected preserved kp ~12.0, got {wire_kp}");
    assert!((wire_kd - 0.8).abs() < 0.05, "expected preserved kd ~0.8, got {wire_kd}");
    assert!((wire_t - 1.5).abs() < 0.05, "expected preserved torque ~1.5, got {wire_t}");

    // Advance another 60 ms (feedback age = 110 ms > 100 ms freshness limit) with silent motors
    // (drop the synchronous mock reply to the t = 50 ms recovery frame so the motor truly stayed silent):
    // recovery MUST fail closed and send ZERO MIT frames for J4.
    bus.with(|s| s.rx.clear());
    clock.advance(ms(60));
    bus.clear();
    d.read_joint_states().unwrap();
    let j4_stale_mit: Vec<_> = bus.with(|s| {
        s.tx_log.iter().filter(|f| f.id == 4).copied().collect()
    });
    assert!(
        j4_stale_mit.is_empty(),
        "stale (> 100 ms) gravity-comp recovery must send 0 MIT frames for J4: {j4_stale_mit:?}"
    );
}

#[test]
fn motor_fault_plus_latched_estop_clears_via_operator_clear_fault_and_refuses_pending_stop() {
    // Helper to build a SupervisorInner + DamiaoArmDriver in SafetyState::EStop (latched, !pending)
    // with a live hardware motor fault (0x0A overcurrent) on J3.
    let make_faulted_estop_supervisor = || {
        let limits = b601_limits();
        let (bus, clock) = VirtualBus::new(&limits);
        bus.with(|s| s.push_all_feedback());
        let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap();
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
            *slot = i;
        }
        driver.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(false)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 6,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });
        driver.read_joint_states().unwrap();
        for _ in 0..2 {
            clock.advance(ms(10));
            bus.with(|s| s.push_all_feedback());
            driver.read_joint_states().unwrap();
        }
        driver.set_torque(false).unwrap();
        let cfg = ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() };
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(driver));
        inner.lease_enabled = false;
        // Initial healthy idle tick, then inject J3 fault 0x0A + latch an E-stop and apply it.
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
        bus.with(|s| {
            s.motor_faults[2] = 0x0A; // J3 overcurrent fault
            s.push_all_feedback();
        });
        inner.e_stop_latched.store(true, Ordering::SeqCst);
        inner.requested_estop_count.fetch_add(1, Ordering::SeqCst);
        inner.tick(0.02);
        assert_eq!(*inner.safety.state(), SafetyState::EStop);
        assert!(inner.e_stop_latched.load(Ordering::SeqCst));
        assert!(!inner.estop_gate().pending(), "E-stop must be applied (latched, not pending)");
        // Ensure J3 fault feedback is freshly ingested in the driver.
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
        (inner, bus, clock)
    };

    // Case A: Legacy `SupervisorInner::clear_fault()` resets motor fault while latched, then clears latch.
    let (mut inner, bus, clock) = make_faulted_estop_supervisor();
    // Negative check: while a NEW stop is PENDING (requested > applied), clear_fault MUST refuse
    // and emit 0 CMD_CLEAR_FAULTS frames.
    bus.clear();
    inner.requested_estop_count.fetch_add(1, Ordering::SeqCst);
    assert!(inner.estop_gate().pending());
    let pending_err = inner.clear_fault().unwrap_err();
    assert!(
        bus.with(|s| !s.tx_log.iter().any(|f| f.data == damiao::CMD_CLEAR_FAULTS)),
        "pending stop must refuse CMD_CLEAR_FAULTS: err={pending_err:?}, tx={:?}",
        bus.with(|s| s.tx_log.clone())
    );
    // Apply the pending E-stop so gate is latched & !pending again.
    bus.with(|s| s.push_all_feedback());
    inner.tick(0.02);
    assert!(!inner.estop_gate().pending());
    assert!(inner.e_stop_latched.load(Ordering::SeqCst));

    // Step 1: operator clear_fault while latched sends CMD_CLEAR_FAULTS to motors (including J3)
    // and keeps the fault/E-stop latched until fresh fault-free feedback is observed.
    bus.clear();
    let step1_err = inner.clear_fault().unwrap_err();
    assert!(
        step1_err.to_string().contains("Hardware reset sent"),
        "expected first clear_fault to send hardware reset and require fresh feedback, got {step1_err:?}"
    );
    let clear_frames: Vec<_> = bus.with(|s| {
        s.tx_accepted
            .iter()
            .filter(|f| f.data == damiao::CMD_CLEAR_FAULTS)
            .copied()
            .collect()
    });
    assert_eq!(
        clear_frames.len(),
        7,
        "operator clear_fault while latched must transmit CMD_CLEAR_FAULTS to all 7 motors: {clear_frames:?}"
    );
    assert!(
        bus.with(|s| s.motor_faults[2] == 0),
        "motor J3 fault must be cleared by CMD_CLEAR_FAULTS"
    );
    assert!(
        inner.e_stop_latched.load(Ordering::SeqCst),
        "latch must remain set until fresh fault-free feedback is verified on retry"
    );

    // Next supervisor ticks ingest K=3 fault-free feedback replies across >= 20 ms while E-stop remains latched.
    for step in 0..3 {
        if step > 0 {
            clock.advance(ms(10));
            bus.with(|s| s.push_all_feedback());
        }
        inner.tick(0.02);
    }
    assert_eq!(*inner.safety.state(), SafetyState::EStop);
    assert!(inner.e_stop_latched.load(Ordering::SeqCst));

    // Step 2: retry operator clear_fault now that fresh fault-free feedback arrived -> Idle & unlatched!
    let final_state = inner.clear_fault().expect("second clear_fault after reset must clear E-stop latch");
    assert_eq!(final_state, SafetyState::Idle);
    assert_eq!(*inner.safety.state(), SafetyState::Idle);
    assert!(
        !inner.e_stop_latched.load(Ordering::SeqCst),
        "E-stop latch must be cleared after operator clear_fault succeeds"
    );

    // Case B: RT Executor `SupervisorInner::clear_fault_executor(deadline)` resets motor fault while
    // latched via `clear_fault_budgeted`, then clears the latch on the next call after Step 2 feedback.
    let (mut inner_rt, bus_rt, clock_rt) = make_faulted_estop_supervisor();
    bus_rt.clear();
    let step1_rt = inner_rt
        .clear_fault_executor(std::time::Instant::now() + ms(50))
        .unwrap_err();
    assert!(
        step1_rt.to_string().contains("Hardware reset sent"),
        "expected clear_fault_executor to send budgeted hardware reset while latched, got {step1_rt:?}"
    );
    let clear_frames_rt: Vec<_> = bus_rt.with(|s| {
        s.tx_accepted
            .iter()
            .filter(|f| f.data == damiao::CMD_CLEAR_FAULTS)
            .copied()
            .collect()
    });
    assert_eq!(
        clear_frames_rt.len(),
        7,
        "clear_fault_executor while latched must transmit CMD_CLEAR_FAULTS to all 7 motors: {clear_frames_rt:?}"
    );
    assert!(inner_rt.e_stop_latched.load(Ordering::SeqCst));
    // Step 2 ticks ingest K=3 fresh fault-free feedback from all 7 motors across >= 20 ms.
    for step in 0..3 {
        if step > 0 {
            clock_rt.advance(ms(10));
            bus_rt.with(|s| s.push_all_feedback());
        }
        inner_rt.tick(0.02);
    }
    let final_rt = inner_rt
        .clear_fault_executor(std::time::Instant::now() + ms(50))
        .expect("second clear_fault_executor after fresh feedback must clear E-stop latch");
    assert_eq!(final_rt, SafetyState::Idle);
    assert_eq!(*inner_rt.safety.state(), SafetyState::Idle);
    assert!(!inner_rt.e_stop_latched.load(Ordering::SeqCst));

    // Direct driver negative check: `clear_fault_budgeted` refuses while a stop is PENDING (0 TX).
    let (mut drv, bus_d, clock_d) = enabled_driver();
    let req = Arc::new(AtomicU64::new(1));
    let app = Arc::new(AtomicU64::new(0));
    drv.set_estop_gate(EstopGate::new(req, app));
    drv.set_abort_flag(Arc::new(AtomicBool::new(true)));
    bus_d.clear();
    let err = drv.clear_fault_budgeted(clock_d.now() + ms(10)).unwrap_err();
    assert!(is_estop_inhibited(&err), "pending stop must refuse clear_fault_budgeted: {err:?}");
    assert!(bus_d.with(|s| s.tx_log.is_empty()), "pending stop must emit 0 clear-fault frames");
}
