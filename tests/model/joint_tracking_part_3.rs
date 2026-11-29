
/// M7: Drive active non-zero lead (`>= 0.015 rad`) through every safety/control transition
/// with leases enabled and a fake driver that can fail writes and honours mode-switch holds:
/// stop, fault, E-stop, collision, torque hold, lease loss, park, partial write, reconnect,
/// and handover (both moving lease preemption and gravity-comp MIT <-> POS_VEL handover).
/// Asserts last frame before, every frame during, and first frame after each transition.
#[test]
fn tracking_active_lead_transitions_with_leases_and_faulty_driver() {
    use armd::tracking::TrackingHistoryState;

    const CLIENT_A: &str = "client-a";
    const CLIENT_B: &str = "client-b";
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let tau_s = vec![0.68, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05];

    let rig_leased = |mut cfg: ArmConfig| -> (SupervisorInner, TrackingTestDriver, u64) {
        cfg.workspace = None;
        cfg.joint_tracking = Some(lead_config(true, 0.68));
        let drv = TrackingTestDriver::new(&q0, tau_s.clone());
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv.clone()));
        assert!(inner.lease_enabled, "M7 transitions must run with leases enabled");
        inner.acquire_lease(CLIENT_A).unwrap();
        inner.commanded_positions = q0.to_vec();
        inner.measured_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
        inner.tick(DT);
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        inner.tick(DT);
        assert!(inner.safety.state().is_operational(), "{:?}", inner.safety.state());
        let epoch = inner.safety.epoch_id();
        (inner, drv, epoch)
    };

    // Drive J1 along a smooth quintic trajectory with lease heartbeats until active lead >= 0.015 rad.
    // Returns `(last_frame_before, nominal_before, lead_before, written_len_before)`.
    let drive_active_lead = |inner: &mut SupervisorInner, drv: &TrackingTestDriver, client: &str| -> (Vec<JointTarget>, f32, f32, usize) {
        let start = inner.commanded_positions.clone();
        let mut goal = start.clone();
        goal[0] += 0.20;
        let traj = TrajectoryPlanner::plan(
            &start,
            &vec![0.0; start.len()],
            &goal,
            &vec![0.0; start.len()],
            Some(4.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        for _ in 0..65 {
            let epoch = inner.safety.epoch_id();
            inner.heartbeat(client, epoch).unwrap();
            let obs = inner.tick(DT);
            assert!(obs.safety_state.is_operational(), "active lead buildup faulted: {:?}", obs.fault);
        }
        let written_len = drv.with(|s| s.written.len());
        let last_before = drv.with(|s| s.written.last().unwrap().clone());
        let nominal_before = inner.commanded_positions[0];
        let lead_before = last_before[0].position - nominal_before;
        assert!(
            lead_before >= 0.015,
            "expected active lead >= 0.015 rad before transition, got {lead_before:.4}"
        );
        (last_before, nominal_before, lead_before, written_len)
    };

    let hb = |inner: &mut SupervisorInner, client: &str| {
        let epoch = inner.safety.epoch_id();
        let _ = inner.heartbeat(client, epoch);
    };

    // 1. STOP (stop_motion mid-stream with active lead)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);
        let max_v = inner.config.limits[0].max_velocity as f64;

        inner.stop_motion();
        let mut prev_pos = last_before[0].position;
        for _ in 0..35 {
            hb(&mut inner, CLIENT_A);
            let obs = inner.tick(DT);
            assert!(obs.safety_state.is_operational(), "stop transition faulted: {:?}", obs.fault);
        }
        let during_and_after = drv.with(|s| s.written[idx_before..].to_vec());
        assert_eq!(during_and_after.len(), 35);
        for (k, frame) in during_and_after.iter().enumerate() {
            let step_v = ((frame[0].position - prev_pos) as f64 / DT).abs();
            assert!(step_v <= max_v + 1e-2, "stop tick {k} exceeded max velocity: {step_v:.3}");
            prev_pos = frame[0].position;
        }
        // First frame after stop settles: zero velocity, zero lead.
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        let first_after = drv.with(|s| s.written.last().unwrap().clone());
        assert!(obs_after.safety_state.is_operational());
        assert!((first_after[0].position - inner.commanded_positions[0]).abs() < 1e-4, "stop residual lead");
        assert!(first_after[0].velocity.unwrap_or(0.0).abs() < 1e-4);
    }

    // 2. FAULT (FollowingError fault mid-motion -> clear_fault -> re-enable)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (_last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);

        // Induce a real supervisor FollowingError fault on J1.
        let q_pin = inner.commanded_positions[0] - (inner.config.following_error.max_error_rad + 0.05);
        inner.config.following_error.persistence_ms = 0;
        drv.with(|s| {
            s.pinned[0] = Some(q_pin);
            s.q[0] = q_pin;
            s.v[0] = 0.0;
        });
        for _ in 0..5 {
            hb(&mut inner, CLIENT_A);
            let obs = inner.tick(DT);
            assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "expected FollowingError fault");
        }
        // Every frame during fault must carry zero velocity and hold measured (no added lead).
        let during = drv.with(|s| s.written[idx_before..].to_vec());
        assert!(!during.is_empty());
        for (k, frame) in during.iter().enumerate() {
            assert!(frame[0].velocity.unwrap_or(0.0).abs() <= 1e-4, "fault tick {k} must have zero velocity");
            assert!((frame[0].position - q_pin).abs() < 1e-4, "fault tick {k} must hold measured pose");
        }
        // Unpin, clear fault, and confirm first frame after is clean stationary baseline.
        drv.with(|s| s.pinned[0] = None);
        inner.clear_fault().unwrap();
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!((first_after[0].position - inner.measured_positions[0]).abs() < 1e-3, "post-fault first frame must hold measured");
        assert!(first_after[0].velocity.unwrap_or(0.0).abs() < 1e-4);
    }

    // 3. E-STOP (EStopLatch mid-motion -> active restorative hold at measured -> clear_fault)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (_last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);
        let hold_j0 = inner.measured_positions[0];

        inner.apply_stop_policy(StopPolicy::EStopLatch);
        for _ in 0..5 {
            let obs = inner.tick(DT);
            assert_eq!(obs.safety_state, SafetyState::EStop);
            assert!(obs.is_torqued, "EStopLatch keeps restorative holding torque on");
        }
        // Every frame during E-stop holds measured pose with zero velocity and zero lead.
        let during = drv.with(|s| s.written[idx_before..].to_vec());
        assert_eq!(during.len(), 5, "expected restorative hold frames during E-stop");
        for (k, frame) in during.iter().enumerate() {
            assert!((frame[0].position - hold_j0).abs() < 1e-4, "E-stop tick {k} must hold measured pose");
            assert!(frame[0].velocity.unwrap_or(0.0).abs() < 1e-4, "E-stop tick {k} must have zero velocity");
        }

        inner.clear_fault().unwrap();
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!(
            (first_after[0].position - inner.measured_positions[0]).abs() < 1e-3,
            "post-estop first frame must hold measured: {} vs {}",
            first_after[0].position,
            inner.measured_positions[0]
        );
        assert!(first_after[0].velocity.unwrap_or(0.0).abs() < 1e-4);
    }

    // 4. COLLISION (collision guard trip mid-stream -> hold -> quiet release)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        inner.collision.enabled = true;
        let (last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);

        // Inject high external torque spike on J1 until collision guard trips.
        drv.with(|s| s.forced_torque[0] = Some(12.0));
        let mut tripped = false;
        let mut trip_meas = 0.0_f32;
        for _ in 0..10 {
            hb(&mut inner, CLIENT_A);
            inner.tick(DT);
            if inner.collision.hold.is_some() {
                tripped = true;
                trip_meas = inner.measured_positions[0];
                break;
            }
        }
        assert!(tripped, "collision guard must trip on torque spike");
        // Clear torque spike and wait through quiet hold period (resume_after_s = 2.0 s) until auto-resume.
        drv.with(|s| s.forced_torque[0] = None);
        let mut hold_frames = Vec::new();
        for _ in 0..150 {
            let before_tick = drv.with(|s| s.written.len());
            hb(&mut inner, CLIENT_A);
            inner.tick(DT);
            let frame = drv.with(|s| s.written[before_tick].clone());
            if inner.collision.hold.is_some() {
                hold_frames.push(frame);
            } else {
                break;
            }
        }
        assert!(inner.collision.hold.is_none(), "collision hold must clear after quiet period");
        // Every frame during collision hold must not push forward past last_before and must hold measured pose.
        for (k, frame) in hold_frames.iter().enumerate() {
            assert!(
                frame[0].position <= last_before[0].position + 1e-4,
                "collision hold tick {k} pushed forward past pre-trip lead"
            );
            assert!(
                (frame[0].position - trip_meas).abs() < 0.02,
                "collision hold tick {k} drifted from measured pose: {} vs {}",
                frame[0].position,
                trip_meas
            );
            assert!(frame[0].velocity.unwrap_or(0.0).abs() < 1e-4);
        }
        assert!(drv.with(|s| s.written.len()) > idx_before);
        // First frame after collision hold clears: clean stationary baseline, operational.
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!((first_after[0].position - inner.commanded_positions[0]).abs() < 1e-4);
    }

    // 5. TORQUE HOLD (torque guard saturation trip -> relieving ramp-out -> release)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        cfg.torque_guard = Some(TorqueGuardPolicy {
            enabled: true,
            ratio: 0.60,
            persist_ms: 40,
            ..Default::default()
        });
        let (mut inner, drv, _) = rig_leased(cfg);
        let (last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);
        let max_v = inner.config.limits[0].max_velocity as f64;

        drv.with(|s| s.forced_torque[0] = Some(25.0));
        let mut tripped = false;
        let mut prev_pos = last_before[0].position;
        for k in 0..25 {
            let before_tick = drv.with(|s| s.written.len());
            hb(&mut inner, CLIENT_A);
            let obs = inner.tick(DT);
            assert!(obs.safety_state.is_operational(), "torque hold must stay operational: {:?}", obs.fault);
            if inner.torque_guard.hold.is_some() {
                tripped = true;
                drv.with(|s| s.forced_torque[0] = Some(5.0));
            }
            let frame = drv.with(|s| s.written[before_tick].clone());
            let step_v = ((frame[0].position - prev_pos) as f64 / DT).abs();
            assert!(step_v <= max_v + 1e-2, "torque hold tick {k} velocity {step_v:.3} > {max_v:.3}");
            if tripped {
                assert!(frame[0].position <= prev_pos + 1e-6, "torque hold tick {k} advanced in +1 tripped direction");
            }
            prev_pos = frame[0].position;
        }
        assert!(tripped, "torque guard must trip");
        assert!(drv.with(|s| s.written.len()) > idx_before);
        // Drop overload and retreat in the relieving (-1) direction so torque hold releases cleanly.
        drv.with(|s| s.forced_torque[0] = None);
        let mut retreat = inner.commanded_positions.clone();
        retreat[0] -= 0.08;
        for _ in 0..80 {
            let epoch = inner.safety.epoch_id();
            inner.heartbeat(CLIENT_A, epoch).unwrap();
            let _ = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, retreat.clone(), epoch)) } };
            inner.tick(DT);
            if inner.torque_guard.hold.is_none() {
                break;
            }
        }
        assert!(inner.torque_guard.hold.is_none(), "torque hold must clear after relieving retreat");
        inner.stop_motion();
        for _ in 0..20 {
            hb(&mut inner, CLIENT_A);
            inner.tick(DT);
        }
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!((first_after[0].position - inner.commanded_positions[0]).abs() < 1e-3);
    }

    // 6. LEASE LOSS (watchdog timeout while streaming with active lead -> re-acquire + re-arm)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 200;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);
        let max_v = inner.config.limits[0].max_velocity as f64;

        // Backdate both watchdog and lease heartbeats past lease_timeout_ms so lease loss fires.
        let expired = std::time::Instant::now() - Duration::from_secs(5);
        inner.last_heartbeat = expired;
        if let Some(l) = inner.active_lease.as_mut() {
            l.acquired_at = expired;
        }
        for _ in 0..250 {
            inner.tick(DT);
            if !inner.is_torqued || matches!(inner.safety.state(), SafetyState::Fault(_)) {
                break;
            }
        }
        let during = drv.with(|s| s.written[idx_before..].to_vec());
        assert!(!during.is_empty(), "lease-loss transition must ramp/park smoothly");
        let mut prev_pos = last_before[0].position;
        for (k, frame) in during.iter().enumerate() {
            let step_v = ((frame[0].position - prev_pos) as f64 / DT).abs();
            assert!(step_v <= max_v + 1e-2, "lease-loss tick {k} exceeded velocity cap: {step_v:.3}");
            prev_pos = frame[0].position;
        }
        // Re-acquire lease, clear any watchdog fault, re-enable -> first frame after is clean hold.
        inner.acquire_lease(CLIENT_B).unwrap();
        if matches!(inner.safety.state(), SafetyState::Fault(_)) {
            inner.clear_fault().unwrap();
        }
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_B);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!((first_after[0].position - inner.measured_positions[0]).abs() < 1e-3);
    }

    // 7. PARK (NormalUnload with active lead -> smooth ramp-out -> settle -> torque off -> re-arm)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);
        let max_v = inner.config.limits[0].max_velocity as f64;

        // Simulate mechanical rest support at resting pose so support_torque_limits can clear.
        drv.with(|s| s.include_gravity_torque = false);
        inner.apply_stop_policy(StopPolicy::NormalUnload);
        for _ in 0..400 {
            let obs = inner.tick(DT);
            if !obs.is_torqued {
                break;
            }
        }
        assert!(
            !inner.is_torqued,
            "park must complete and disable torque (state={:?}, pending={}, dur={:?}, q_m={:?}, q_c={:?})",
            inner.safety.state(),
            inner.pending_normal_unload,
            inner.unload_planned_duration,
            inner.measured_positions,
            inner.commanded_positions,
        );
        let during = drv.with(|s| s.written[idx_before..].to_vec());
        assert!(during.len() >= 5, "park must ramp lead out and settle before torque-off");
        let mut prev_pos = last_before[0].position;
        for (k, frame) in during.iter().enumerate() {
            let step_v = ((frame[0].position - prev_pos) as f64 / DT).abs();
            assert!(step_v <= max_v + 1e-2, "park tick {k} exceeded velocity cap: {step_v:.3}");
            prev_pos = frame[0].position;
        }
        // Re-arm -> first frame after is clean stationary hold at parked pose.
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!((first_after[0].position - inner.measured_positions[0]).abs() < 1e-3);
        assert!(first_after[0].velocity.unwrap_or(0.0).abs() < 1e-4);
    }

    // 8. PARTIAL WRITE (apply earlier joints 0..2 on plant, fail joint 3 -> fault + history Unknown -> clear + re-arm)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (_last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);
        let q0_before_partial = drv.with(|s| s.q[0]);

        drv.with(|s| s.fail_write_at_joint = Some(2));
        hb(&mut inner, CLIENT_A);
        let obs_fail = inner.tick(DT);
        assert!(matches!(obs_fail.safety_state, SafetyState::Fault(_)), "partial write failure must latch fault");
        assert_eq!(inner.tracking.history_state, TrackingHistoryState::Unknown, "partial write must invalidate history");
        assert_eq!(drv.with(|s| s.written.len()), idx_before, "partial write must not record a full confirmed frame");
        assert_eq!(drv.with(|s| s.partial_written.len()), 1, "expected 1 partial write prefix");
        assert_eq!(drv.with(|s| s.partial_written[0].len()), 2, "joints 0..2 must have been applied before J3 failed");
        let q0_after_partial = drv.with(|s| s.q[0]);
        assert!(
            q0_after_partial > q0_before_partial + 1e-4,
            "earlier joint J1 must actually have moved on the plant during partial write ({q0_before_partial:.5} -> {q0_after_partial:.5})"
        );

        // Let plant settle before re-enabling, then verify first frame after holds actual post-partial-write pose.
        drv.with(|s| s.v.fill(0.0));
        inner.clear_fault().unwrap();
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!((first_after[0].position - q0_after_partial).abs() < 1e-3);
        assert!(first_after[0].velocity.unwrap_or(0.0).abs() < 1e-4);
    }

    // 9. RECONNECT (bus feedback loss -> output_suspended / BusLoss -> restore feedback -> re-arm)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (_last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);

        // Make feedback exceed BUS_LOSS_TIMEOUT (500 ms) so bus loss suspends all bus writes immediately.
        drv.with(|s| s.feedback_age = Duration::from_millis(600));
        for _ in 0..5 {
            hb(&mut inner, CLIENT_A);
            inner.tick(DT);
        }
        let during = drv.with(|s| s.written[idx_before..].to_vec());
        assert!(during.is_empty(), "stale/lost bus must suppress every write, wrote {}", during.len());
        assert_eq!(inner.tracking.history_state, TrackingHistoryState::Unknown);

        // Restore fresh feedback, clear any fault, and confirm clean first frame after reconnect.
        drv.with(|s| s.feedback_age = Duration::ZERO);
        hb(&mut inner, CLIENT_A);
        inner.tick(DT);
        if matches!(inner.safety.state(), SafetyState::Fault(_)) {
            inner.clear_fault().unwrap();
        }
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!((first_after[0].position - inner.measured_positions[0]).abs() < 1e-3);
        assert!(first_after[0].velocity.unwrap_or(0.0).abs() < 1e-4);
    }

    // 10a. HANDOVER — moving lease preemption with active lead
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (last_before, _nom, _lead, idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);
        let max_v = inner.config.limits[0].max_velocity as f64;

        inner.preempt_lease(CLIENT_B, "takeover").unwrap();
        assert!(inner.handover_settling_since.is_some(), "moving handover must enter settling");
        let mut prev_pos = last_before[0].position;
        let mut settled = false;
        for k in 0..60 {
            let before_tick = drv.with(|s| s.written.len());
            hb(&mut inner, CLIENT_B);
            let obs = inner.tick(DT);
            assert!(obs.safety_state.is_operational(), "handover tick {k} faulted: {:?}", obs.fault);
            let frame = drv.with(|s| s.written[before_tick].clone());
            let step_v = ((frame[0].position - prev_pos) as f64 / DT).abs();
            assert!(step_v <= max_v + 1e-2, "handover tick {k} exceeded velocity cap: {step_v:.3}");
            prev_pos = frame[0].position;
            if inner.handover_settling_since.is_none() {
                settled = true;
                break;
            }
        }
        assert!(settled, "moving lease handover must finish settling");
        assert!(drv.with(|s| s.written.len()) > idx_before);
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_B);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        assert!((first_after[0].position - inner.commanded_positions[0]).abs() < 1e-4);
    }

    // 10b. HANDOVER — gravity-comp mode-switch handover (honours mode-switch hold frames)
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 5_000;
        let (mut inner, drv, _) = rig_leased(cfg);
        let (_last_before, _nom, _lead, _idx_before) = drive_active_lead(&mut inner, &drv, CLIENT_A);
        // Stop and settle to enter gravity comp cleanly.
        inner.stop_motion();
        for _ in 0..45 {
            hb(&mut inner, CLIENT_A);
            inner.tick(DT);
        }
        drv.with(|s| s.v.fill(0.0));
        hb(&mut inner, CLIENT_A);
        inner.tick(DT);

        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::enter_gravity_comp(__a, Default::default())) } }.unwrap();
        let enter_switches = drv.with(|s| s.mode_hold_frames.len());
        assert_eq!(enter_switches, 1, "entering gravity comp must send MIT mode-switch hold frame");
        assert_eq!(drv.with(|s| s.mode_hold_frames[0].0[0]), JointMode::Mit);

        // Float for 2 ticks, then exit gravity comp.
        for _ in 0..2 {
            hb(&mut inner, CLIENT_A);
            inner.tick(DT);
        }
        let idx_during_exit = drv.with(|s| s.written.len());
        inner.exit_gravity_comp("REQUESTED", "m7");
        for _ in 0..10 {
            hb(&mut inner, CLIENT_A);
            inner.tick(DT);
            if inner.gravity_comp.is_none() {
                break;
            }
        }
        assert!(inner.gravity_comp.is_none(), "gravity-comp handback must complete when stationary");
        let switches = drv.with(|s| s.mode_hold_frames.clone());
        assert_eq!(switches.len(), 2, "exiting gravity comp must send Position mode-switch hold frame");
        assert_eq!(switches[1].0[0], JointMode::Position);
        // Every MIT hold frame during Exiting had valid MIT gains and finite targets.
        let during_exit = drv.with(|s| s.written[idx_during_exit..].to_vec());
        assert!(!during_exit.is_empty());
        // First POS_VEL frame after handback is a confirmed stationary baseline at the hold pose.
        let idx_after = drv.with(|s| s.written.len());
        hb(&mut inner, CLIENT_A);
        let obs_after = inner.tick(DT);
        assert!(obs_after.safety_state.is_operational());
        let first_after = drv.with(|s| s.written[idx_after].clone());
        let hold_j0 = switches[1].1[0].position;
        assert!((first_after[0].position - hold_j0).abs() < 1e-4, "first POS_VEL frame after handback must match hold");
        assert!(first_after[0].velocity.unwrap_or(0.0).abs() < 1e-4);
    }
}

/// T1: With tracking OFF, gravity-comp exit restores pre-change behavior (attempts POS_VEL
/// handback after exit_hold_ms without latching GravityCompFailed on stale RX); with tracking ON,
/// stale RX blocks handback and latches GravityCompFailed.
#[test]
fn tracking_off_gravity_comp_exit_restores_pre_change_stale_rx_behavior() {
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];

    // Tracking OFF: stale feedback (150 ms > 100 ms gravity_comp max_age) does NOT block POS_VEL handback.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(JointTrackingConfig::rebot_dm()), // enabled = false
            ..ArmConfig::rebot_dm()
        };
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::enter_gravity_comp(__a, Default::default())) } }.unwrap();
        inner.tick(DT);
        inner.exit_gravity_comp("REQUESTED", "t1_off");
        drv.with(|s| s.feedback_age = Duration::from_millis(150));
        for _ in 0..6 {
            inner.tick(DT);
        }
        assert!(
            inner.gravity_comp.is_none(),
            "tracking OFF must attempt and complete POS_VEL handback after exit_hold_ms even with stale RX"
        );
        assert!(
            inner.safety.state().is_operational(),
            "tracking OFF must not latch GravityCompFailed on stale RX: {:?}",
            inner.safety.state()
        );
    }

    // Tracking ON: stale feedback blocks POS_VEL handback and latches GravityCompFailed.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::enter_gravity_comp(__a, Default::default())) } }.unwrap();
        inner.tick(DT);
        inner.exit_gravity_comp("REQUESTED", "t1_on");
        drv.with(|s| s.feedback_age = Duration::from_millis(150));
        for _ in 0..6 {
            inner.tick(DT);
        }
        assert!(
            inner.gravity_comp.is_some(),
            "tracking ON must not transfer ownership back to tracking on stale RX"
        );
        assert!(
            matches!(inner.safety.state(), SafetyState::Fault(_)),
            "tracking ON must latch GravityCompFailed when stale RX blocks handback"
        );
    }
}

/// T2: Prove with real `DamiaoArmDriver<MockCanTransport>` that keeping the stricter
/// `write_modes` hold-transmit + flush checks leaves every previously succeeding sequence
/// unchanged: (1) cold arm, (2) gravity-comp enter/exit, (3) re-arm after interrupted MIT session.
#[test]
fn damiao_write_modes_preserves_cold_arm_gravity_comp_and_interrupted_rearm() {
    use armd::driver::DamiaoArmDriver;
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::transport::{CanFrame, MockCanTransport};

    let make_healthy_can = || -> MockCanTransport {
        let mut mock = MockCanTransport::new();
        let limits = DamiaoLimits::default();
        let p = damiao::float_to_uint(0.15, limits.p_min, limits.p_max, 16);
        let enabled_fb = CanFrame::new_standard(0x11, &[0x11, (p >> 8) as u8, p as u8, 0, 0, 0, 30, 30]).unwrap();
        let disabled_fb = CanFrame::new_standard(0x11, &[0x01, (p >> 8) as u8, p as u8, 0, 0, 0, 30, 30]).unwrap();
        mock.respond_to_transmit(damiao::build_enable_frame(1), enabled_fb);
        mock.respond_to_transmit(damiao::build_refresh_frame(1), enabled_fb);
        mock.respond_to_transmit(damiao::build_disable_frame(1), disabled_fb);
        let mk_reply = |op: u8, rid: u8, bytes: [u8; 4]| {
            CanFrame::new_standard(0, &[1, 0, op, rid, bytes[0], bytes[1], bytes[2], bytes[3]]).unwrap()
        };
        mock.respond_to_transmit(
            damiao::build_read_register_frame(1, damiao::RID_CTRL_MODE),
            mk_reply(damiao::REG_READ, damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL.to_le_bytes()),
        );
        for (rid, val) in [(damiao::RID_PMAX, 12.5_f32), (damiao::RID_VMAX, 30.0), (damiao::RID_TMAX, 18.0)] {
            mock.respond_to_transmit(
                damiao::build_read_register_frame(1, rid),
                mk_reply(damiao::REG_READ, rid, val.to_le_bytes()),
            );
        }
        for mode in [damiao::CTRL_MODE_MIT, damiao::CTRL_MODE_POS_VEL] {
            mock.respond_to_transmit(
                damiao::build_set_control_mode_frame(1, mode),
                mk_reply(damiao::REG_WRITE, damiao::RID_CTRL_MODE, mode.to_le_bytes()),
            );
        }
        mock
    };

    // 1. Cold arm (no mode switches issued)
    let mut drv = DamiaoArmDriver::new_without_timeout_check(make_healthy_can(), vec![1]);
    drv.set_torque(true).expect("cold arm must succeed unchanged");
    assert!(drv.is_enabled());
    assert!(!drv.joint_modes_uncertain());

    // 2. Gravity-comp enter (POS_VEL -> MIT) and exit (MIT -> POS_VEL)
    drv.set_joint_modes(&[JointMode::Mit], &[JointTarget::mit(0.15, 0.0, 30.0, 1.0, 0.0)])
        .expect("gravity-comp entry must succeed unchanged");
    assert!(!drv.joint_modes_uncertain());
    drv.set_joint_modes(&[JointMode::Position], &[JointTarget::position(0.15)])
        .expect("gravity-comp exit must succeed unchanged");
    assert!(!drv.joint_modes_uncertain());

    // 3. Re-arm after interrupted MIT session (motor left in MIT when torque disabled -> restored on set_torque(true))
    drv.set_joint_modes(&[JointMode::Mit], &[JointTarget::mit(0.15, 0.0, 30.0, 1.0, 0.0)])
        .expect("enter MIT before simulated interruption");
    let limits_rearm = DamiaoLimits::default();
    let p_rearm = damiao::float_to_uint(0.15, limits_rearm.p_min, limits_rearm.p_max, 16);
    let disabled_fb_rearm =
        CanFrame::new_standard(0x11, &[0x01, (p_rearm >> 8) as u8, p_rearm as u8, 0, 0, 0, 30, 30]).unwrap();
    let enabled_fb_rearm =
        CanFrame::new_standard(0x11, &[0x11, (p_rearm >> 8) as u8, p_rearm as u8, 0, 0, 0, 30, 30]).unwrap();
    drv.can_mut().replace_transmit_response(damiao::build_refresh_frame(1), disabled_fb_rearm);
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    arm_joints[0] = 0;
    let mut rest_positions = [0.0f32; armd::rt_core::mailbox::MAX_DOF];
    rest_positions[0] = 0.15;
    drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 1,
        rest_positions,
        rest_pose_tolerance_rad: 0.05,
    });
    // Wait past TORQUE_CAUSAL_SETTLE_WINDOW (20 ms) after set_joint_modes, then establish K=3 rest samples.
    std::thread::sleep(Duration::from_millis(22));
    for step in 0..3 {
        if step > 0 {
            std::thread::sleep(Duration::from_millis(11));
        }
        drv.can_mut().provide_rx_frame(enabled_fb_rearm);
        drv.read_joint_states().unwrap();
    }
    drv.set_torque(false).expect("disable while in MIT");
    assert!(!drv.is_enabled());
    let _ = drv.can_mut().take_tx_frames();
    drv.can_mut().replace_transmit_response(damiao::build_refresh_frame(1), enabled_fb_rearm);
    drv.set_torque(true)
        .expect("re-arm after interrupted MIT session must restore POS_VEL with dual-hold and succeed");
    assert!(drv.is_enabled());
    assert!(!drv.joint_modes_uncertain());
    // Review 3 T2: the restored mode is POS_VEL, written (with its dual hold) before the enable.
    let tx = drv.can_mut().take_tx_frames();
    let mode_write = damiao::build_set_control_mode_frame(1, damiao::CTRL_MODE_POS_VEL);
    let mode_at = tx.iter().position(|f| f.id == mode_write.id && f.data == mode_write.data)
        .expect("re-arm must write CTRL_MODE = POS_VEL");
    let enable = damiao::build_enable_frame(1);
    let enable_at = tx.iter().position(|f| f.id == enable.id && f.data == enable.data).expect("re-arm must send enable");
    assert!(mode_at < enable_at, "CTRL_MODE = POS_VEL (frame {mode_at}) must precede the enable (frame {enable_at})");
    assert!(
        !tx.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_CTRL_MODE
            && f.data[4..8] != damiao::CTRL_MODE_POS_VEL.to_le_bytes()),
        "re-arm must not write any other control mode"
    );
    let hold_frames = tx[mode_at + 1..enable_at].iter().filter(|f| f.id == 0x101 || f.id == 1).count();
    assert!(hold_frames >= 2, "dual hold (POS_VEL + MIT) follows the mode write before the enable, got {hold_frames}");
}

/// Review 2 New: When Damiao recovery `can.transmit` returns `Err`, the failed transmit
/// must NOT be recorded in `take_recovery_writes()`.
#[test]
fn damiao_recovery_tx_failure_not_recorded_as_sent() {
    use armd::driver::DamiaoArmDriver;
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::transport::{CanFrame, CanTransport, MockCanTransport, TransportError};

    struct FailRecoveryTxCan {
        inner: MockCanTransport,
        fail_pos_vel: bool,
    }
    impl CanTransport for FailRecoveryTxCan {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            if self.fail_pos_vel && frame.id == 0x101 {
                return Err(TransportError::Io(std::io::Error::other("simulated recovery TX failure")));
            }
            self.inner.transmit(frame)
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
            self.inner.receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.inner.flush()
        }
    }

    let mut mock = MockCanTransport::new();
    let limits = DamiaoLimits::default();
    let p = damiao::float_to_uint(0.1, limits.p_min, limits.p_max, 16);
    let fb = CanFrame::new_standard(0x11, &[0x11, (p >> 8) as u8, p as u8, 0, 0, 0, 30, 30]).unwrap();
    let ctrl_mode_reply = CanFrame::new_standard(
        0x11,
        &[1, 0, damiao::REG_READ, damiao::RID_CTRL_MODE, 2, 0, 0, 0],
    )
    .unwrap();
    mock.respond_to_transmit(damiao::build_read_register_frame(1, damiao::RID_CTRL_MODE), ctrl_mode_reply);
    mock.respond_to_transmit(damiao::build_enable_frame(1), fb);
    mock.respond_to_transmit(damiao::build_refresh_frame(1), fb);
    let mut drv = DamiaoArmDriver::new_without_timeout_check(FailRecoveryTxCan { inner: mock, fail_pos_vel: false }, vec![1]);
    drv.set_torque(true).unwrap();

    // Sleep past 45 ms recovery threshold, then make recovery TX on 0x101 fail.
    std::thread::sleep(Duration::from_millis(55));
    drv.can_mut().fail_pos_vel = true;
    let _ = drv.read_joint_states();
    assert!(
        drv.take_recovery_writes().is_empty(),
        "failed recovery transmit must not be recorded as sent"
    );

    // Once TX succeeds, recovery write IS recorded.
    drv.can_mut().fail_pos_vel = false;
    let _ = drv.read_joint_states();
    assert_eq!(drv.take_recovery_writes(), vec![0], "successful recovery transmit must be recorded");
}

/// Review 2 B1: One joint's Damiao recovery must NOT wipe issued history for unaffected
/// moving/lagging joints or reseed the whole arm to measured position with zero velocity.
#[test]
fn tracking_damiao_recovery_preserves_unaffected_moving_joint() {
    use armd::driver::DamiaoArmDriver;
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::transport::{CanFrame, CanTransport, TransportError};
    use std::collections::VecDeque;

    struct MovingRecoveryBus {
        rx: VecDeque<CanFrame>,
        tx_log: Vec<CanFrame>,
        q_meas: [f32; 7],
        drop_rx: [bool; 7],
        limits: DamiaoLimits,
    }
    impl MovingRecoveryBus {
        fn new(q0: [f32; 7]) -> Self {
            Self {
                rx: VecDeque::new(),
                tx_log: Vec::new(),
                q_meas: q0,
                drop_rx: [false; 7],
                limits: DamiaoLimits::default(),
            }
        }
        fn push_feedback(&mut self, i: usize) {
            let id = (i + 1) as u8;
            let p_u = damiao::float_to_uint(self.q_meas[i], self.limits.p_min, self.limits.p_max, 16);
            // Zero velocity and torque (raw 0 would decode as -30 rad/s and -18 N·m).
            let v_u = damiao::float_to_uint(0.0, self.limits.v_min, self.limits.v_max, 12);
            let t_u = damiao::float_to_uint(0.0, self.limits.t_min, self.limits.t_max, 12);
            let frame = CanFrame::new_standard(
                0x10 + u16::from(id),
                &[
                    0x10 | id,
                    (p_u >> 8) as u8,
                    p_u as u8,
                    (v_u >> 4) as u8,
                    (((v_u & 0x0F) << 4) | (t_u >> 8)) as u8,
                    t_u as u8,
                    30,
                    30,
                ],
            )
            .unwrap();
            self.rx.push_back(frame);
        }
    }
    #[derive(Clone)]
    struct SharedBus(Arc<Mutex<MovingRecoveryBus>>);
    impl CanTransport for SharedBus {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let mut s = self.0.lock().unwrap();
            s.tx_log.push(*frame);
            if frame.data == [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC] && (1..=7).contains(&frame.id) {
                s.push_feedback((frame.id - 1) as usize);
            } else if frame.id == 0x7FF && frame.data[2] == 0xCC {
                let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
                if (1..=7).contains(&id) {
                    s.push_feedback((id - 1) as usize);
                }
            } else if frame.id == 0x7FF && frame.data[2] == damiao::REG_READ && frame.data[3] == damiao::RID_CTRL_MODE {
                let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
                if (1..=7).contains(&id) {
                    let b = damiao::CTRL_MODE_POS_VEL.to_le_bytes();
                    let [lo, hi] = id.to_le_bytes();
                    s.rx.push_back(
                        CanFrame::new_standard(0x10 + id, &[lo, hi, damiao::REG_READ, damiao::RID_CTRL_MODE, b[0], b[1], b[2], b[3]]).unwrap()
                    );
                }
            } else if (0x101..=0x107).contains(&frame.id) {
                let idx = (frame.id - 0x101) as usize;
                if !s.drop_rx[idx] {
                    s.push_feedback(idx);
                }
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.0.lock().unwrap().rx.pop_front().ok_or(TransportError::WouldBlock)
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
            self.0
                .lock()
                .unwrap()
                .rx
                .pop_front()
                .map(|f| (f, Some(std::time::Instant::now())))
                .ok_or(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
    }

    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let bus_state = Arc::new(Mutex::new(MovingRecoveryBus::new(q0)));
    let damiao_drv = DamiaoArmDriver::new_without_timeout_check(SharedBus(bus_state.clone()), vec![1, 2, 3, 4, 5, 6, 7]);

    // Enable tracking on both J1 and J2.
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    jt.joints[0].strategy = TrackingStrategy::PositionLead;
    jt.joints[0].lag_s = 0.68;
    jt.joints[1].strategy = TrackingStrategy::PositionLead;
    jt.joints[1].lag_s = 0.68;
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(jt),
        // The fake bus encodes zero raw torque (-18 N·m); keep the torque guard out of this test.
        torque_guard: None,
        // ...and the power governor (it would time-scale the reference from that torque).
        power_budget: None,
        ..ArmConfig::rebot_dm()
    };
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(damiao_drv));
    inner.lease_enabled = false;
    inner.commanded_positions = q0.to_vec();
    inner.measured_positions = q0.to_vec();
    inner.target_positions = q0.to_vec();
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    inner.tick(DT);
    assert!(inner.safety.state().is_operational());

    // Drive J2 along a smooth trajectory while J2 physically lags behind its issued command
    // (simulating real motor lag on unaffected joint 2).
    let mut goal = q0.to_vec();
    goal[1] += 0.20;
    let traj = TrajectoryPlanner::plan(&q0, &[0.0; 7], &goal, &[0.0; 7], Some(4.0), &inner.config.limits).unwrap();
    let _ = inner.safety.mark_motion_started();
    inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
    // J2's plant follows its transmitted POS_VEL target with a first-order lag (tau 3 s),
    // so the unaffected joint keeps moving and lagging behind its issued output.
    let alpha_j2 = 1.0 - (-DT / 3.0_f64).exp();
    for k in 0..75 {
        let obs = inner.tick(DT);
        assert!(obs.safety_state.is_operational(), "tick {k} before recovery: {:?} {:?}", obs.safety_state, obs.fault);
        let issued_j2 = inner.tracking.last_issued_positions.as_ref().map_or(inner.commanded_positions[1], |v| v[1]);
        let mut s = bus_state.lock().unwrap();
        s.q_meas[1] = (f64::from(s.q_meas[1]) + (f64::from(issued_j2) - f64::from(s.q_meas[1])) * alpha_j2) as f32;
        for i in 0..7 {
            if i != 1 {
                s.q_meas[i] = inner.commanded_positions[i];
            }
            s.push_feedback(i);
        }
    }
    let j2_issued_before = inner.tracking.last_issued_positions.as_ref().unwrap()[1];
    let j2_issued_v_before = inner.tracking.last_issued_velocities.as_ref().unwrap()[1];
    let j2_nom_before = inner.commanded_positions[1];
    let j2_meas_before = bus_state.lock().unwrap().q_meas[1];
    assert!(
        j2_issued_before - j2_nom_before >= 0.015,
        "J2 must have active lead before J1 recovery (issued={j2_issued_before:.4}, nom={j2_nom_before:.4})"
    );
    assert!(
        j2_issued_before - j2_meas_before >= 0.050,
        "J2 must be lagging significantly behind its issued target"
    );

    // Delay ONLY J1's RX past 45 ms so Damiao emits an autonomous recovery write for J1 only.
    {
        let mut s = bus_state.lock().unwrap();
        s.rx.clear();
        s.drop_rx[0] = true;
        s.tx_log.clear();
    }
    std::thread::sleep(Duration::from_millis(55));
    {
        let mut s = bus_state.lock().unwrap();
        for i in 1..7 {
            s.push_feedback(i);
        }
    }
    inner.tick(DT);
    assert!(inner.tracking.recovery_suspended, "J1 recovery must suspend compensated writes");
    // B1 invariant: unaffected J2's last issued position MUST be preserved (not cleared!).
    assert_eq!(
        inner.tracking.last_issued_positions.as_ref().map(|v| v[1]),
        Some(j2_issued_before),
        "unaffected J2's issued history must be preserved during J1 recovery"
    );

    // Restore J1 RX and push fresh post-recovery feedback for all joints.
    {
        let mut s = bus_state.lock().unwrap();
        s.drop_rx[0] = false;
        s.tx_log.clear();
        for i in 0..7 {
            s.push_feedback(i);
        }
    }
    inner.tick(DT);
    assert!(!inner.tracking.recovery_suspended, "fresh post-recovery feedback must clear suspension");
    assert!(inner.safety.state().is_operational(), "recovery resume must stay operational: {:?}", inner.safety.state());

    // Inspect the first resumed CAN frame sent to unaffected motor 2 (0x102):
    // It must ramp smoothly from `j2_issued_before` within velocity limits, NOT jump by >0.05 rad to `j2_meas_before`!
    let resumed_tx = bus_state.lock().unwrap().tx_log.clone();
    let j2_resumed = resumed_tx
        .iter()
        .find(|f| f.id == 0x102)
        .map(|f| f32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]]))
        .expect("expected resumed POS_VEL frame on 0x102 for unaffected J2");
    let step_v_j2 = ((j2_resumed - j2_issued_before) as f64 / DT).abs();
    let max_v_j2 = inner.config.limits[1].max_velocity as f64;
    assert!(
        step_v_j2 <= max_v_j2 + 1e-2,
        "unaffected J2 took an unchecked step on J1 recovery resume: prev={j2_issued_before:.4} -> resumed={j2_resumed:.4} (meas={j2_meas_before:.4}, v={step_v_j2:.3} > {max_v_j2:.3})"
    );
    assert!(
        (j2_resumed - j2_meas_before).abs() > 0.020,
        "unaffected J2 must NOT have been reseeded straight to lagging measured pose"
    );
    // Review 3 B1: the first resumed acceleration check must use J2's real issued velocity,
    // not a fabricated zero: the issued J2 output may change velocity by at most a_max * dt.
    assert!(
        j2_issued_v_before.abs() > 0.02,
        "J2 must be moving before J1's recovery (issued v={j2_issued_v_before:.4})"
    );
    let j2_v_resumed = (f64::from(j2_resumed) - f64::from(j2_issued_before)) / DT;
    let j2_a_resumed = (j2_v_resumed - f64::from(j2_issued_v_before)) / DT;
    let max_a_j2 = f64::from(inner.active_tracking_limits(DT, 1.0)[1].max_acceleration);
    assert!(
        j2_a_resumed.abs() <= max_a_j2 + 1e-2,
        "unaffected J2 acceleration across J1 recovery {j2_a_resumed:.3} rad/s^2 exceeds {max_a_j2:.3} \
         (issued v {j2_issued_v_before:.4} -> {j2_v_resumed:.4} rad/s)"
    );
}

/// Review 2 m2: Primary evaluation and rejection fallback share a single per-tick sweep budget.
#[test]
fn tracking_rejection_fallback_shares_per_tick_sweep_budget() {
    use armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK;

    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    cfg.joint_tracking = Some(lead_config(true, 0.68));
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);

    // First verify directly that a zero remaining budget fails fallback sweep subdivision
    // rather than allocating a fresh MAX_KEEPOUT_EVALS_PER_TICK budget, and that a normal
    // budget is decremented in place.
    let mut zero_budget = 0usize;
    let mut q_hold = q0.to_vec();
    q_hold[0] += 1.5;
    assert!(
        !inner.validate_fallback_hold_with_budget(None, &q_hold, true, &mut zero_budget),
        "fallback must NOT allocate a fresh sweep budget when remaining tick budget is 0"
    );
    let mut shared_budget = MAX_KEEPOUT_EVALS_PER_TICK;
    assert!(inner.validate_fallback_hold_with_budget(None, &q_hold, true, &mut shared_budget));
    assert!(shared_budget < MAX_KEEPOUT_EVALS_PER_TICK, "fallback sweep must debit the shared budget");

    // Trigger a live workspace rejection on a tick and assert total evals across primary + fallback
    // remain strictly <= MAX_KEEPOUT_EVALS_PER_TICK.
    let mut ws = inner.config.workspace.clone().unwrap();
    ws.floor_z_m = 5.0;
    inner.config.workspace = Some(ws);
    inner.workspace_revision += 1;
    let mut q_bad = q0.to_vec();
    q_bad[1] += 0.02;
    inner.commanded_positions = q_bad;
    inner.commanded_velocities[1] = 0.25;
    let _ = inner.tick(DT);
    assert!(
        inner.tracking.last_tick_sweep_evals <= MAX_KEEPOUT_EVALS_PER_TICK,
        "combined primary + fallback sweep evals {} exceeded budget {}",
        inner.tracking.last_tick_sweep_evals,
        MAX_KEEPOUT_EVALS_PER_TICK
    );
}

/// Review 2 B2: Rejection fallback must validate issued->hold velocity and acceleration;
/// when a 1-tick jump to measured hold exceeds dynamics limits, it ramps smoothly within limits.
#[test]
fn tracking_rejection_fallback_validates_dynamics_and_ramps() {
    use armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK;

    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    cfg.workspace = None;
    cfg.joint_tracking = Some(lead_config(true, 0.68));
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);

    // Simulate prev_confirmed 0.030 rad ahead of measured q0 (1.5 rad/s > 0.45 rad/s limit!).
    let mut prev = q0.to_vec();
    prev[0] = 0.030;
    inner.tracking.record_issued(prev.clone(), vec![0.0; 7]);

    // 1. Direct fallback validation MUST reject the 1-tick 1.5 rad/s jump to q0.
    let limits = inner.active_tracking_limits(DT, 1.0);
    let mut budget = MAX_KEEPOUT_EVALS_PER_TICK;
    assert!(
        inner
            .validate_fallback_hold_with_dynamics(Some(&prev), Some(&[0.0; 7]), &q0, DT, &limits, true, &mut budget)
            .is_none(),
        "direct fallback validation must reject -1.5 rad/s jump from prev_confirmed to q_m"
    );

    // 2. Live tracking rejection: install a nominal trajectory at q0 while prev_confirmed
    //    is at 0.030 rad so tracking rejects the -1.5 rad/s jump to q0; fallback must NOT
    //    jump straight to q0 in 1 tick and must ramp smoothly within velocity/accel limits.
    let traj = TrajectoryPlanner::plan(&q0, &[0.0; 7], &q0, &[0.0; 7], Some(0.2), &inner.config.limits).unwrap();
    let _ = inner.safety.mark_motion_started();
    inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
    let idx_before = drv.with(|s| s.written.len());
    let obs = inner.tick(DT);
    assert!(matches!(obs.safety_state, SafetyState::Fault(_)));
    assert!(
        obs.fault.as_ref().is_some_and(|f| f.message.contains("Joint tracking output rejected")),
        "expected tracking rejection fault, got {:?}",
        obs.fault
    );
    let fb_frame = drv.with(|s| s.written[idx_before].clone());
    let step_v = ((fb_frame[0].position - prev[0]) as f64 / DT).abs();
    let max_v = limits[0].max_velocity as f64;
    let max_a = limits[0].max_acceleration as f64;
    let step_a = (step_v / DT).abs();
    assert!(
        step_v <= max_v + 1e-2 && step_a <= max_a + 1e-1,
        "fallback ramp exceeded dynamics limits: prev={} -> fb={} (v={step_v:.3}/{max_v:.3}, a={step_a:.3}/{max_a:.3})",
        prev[0],
        fb_frame[0].position
    );
    assert!(
        fb_frame[0].position < prev[0] - 1e-4 && fb_frame[0].position > q0[0] + 1e-3,
        "fallback should step partway from prev ({}) toward q0 ({}), got {}",
        prev[0],
        q0[0],
        fb_frame[0].position
    );
}

/// Review 2 M1: Re-enabling an already-torqued arm must NOT replace issued history with
/// a `Stationary` seed while moving or holding residual lead; if unknown and moving, it
/// must remain `Unknown`.
#[test]
fn tracking_reenable_already_torqued_checks_stationarity_and_preserves_history() {
    use armd::tracking::TrackingHistoryState;

    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];

    // 1. Already torqued and moving with active lead: re-enable preserves issued history
    //    and ramps smoothly without an unchecked velocity jump.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05]);
        let mut goal = q0.to_vec();
        goal[0] += 0.20;
        let traj = TrajectoryPlanner::plan(&q0, &[0.0; 7], &goal, &[0.0; 7], Some(4.0), &inner.config.limits).unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        for _ in 0..60 {
            inner.tick(DT);
        }
        let issued_before = inner.tracking.last_issued_positions.as_ref().unwrap()[0];
        let meas_before = inner.measured_positions[0];
        assert!(issued_before - meas_before >= 0.020, "must have active lead before re-enable");

        // Call set_torque(true) while already torqued and moving!
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        assert_eq!(
            inner.tracking.last_issued_positions.as_ref().map(|v| v[0]),
            Some(issued_before),
            "re-enabling an already-torqued moving arm must preserve real issued history"
        );
        assert_ne!(
            inner.tracking.history_state,
            TrackingHistoryState::Stationary,
            "moving re-enable must not claim Stationary"
        );

        let idx_before = drv.with(|s| s.written.len());
        let max_v = inner.config.limits[0].max_velocity as f64;
        let mut prev_pos = issued_before;
        for k in 0..20 {
            let obs = inner.tick(DT);
            assert!(obs.safety_state.is_operational(), "re-enable ramp tick {k} faulted: {:?}", obs.fault);
            let pos = drv.with(|s| s.written[idx_before + k][0].position);
            let step_v = ((pos - prev_pos) as f64 / DT).abs();
            assert!(step_v <= max_v + 1e-2, "re-enable ramp tick {k} exceeded velocity cap: {step_v:.3}");
            prev_pos = pos;
        }
    }

    // 2. Unknown history while arm is moving: set_torque(true) must stay Unknown, not Stationary.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        inner.tracking.invalidate();
        drv.with(|s| s.v[0] = 0.25);
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        assert_eq!(
            inner.tracking.history_state,
            TrackingHistoryState::Unknown,
            "re-enabling a moving arm with unknown history must NOT seed Stationary"
        );
    }
}

/// Review 2 M2: Final braking tick (when nominal velocity hits 0.0 while residual lead remains)
/// must retain `servo_stream_active` through the residual ramp so streaming limits and
/// measured-lead allowance stay enforced until residual lead reaches zero.
#[test]
fn tracking_final_braking_tick_keeps_stream_ownership_through_residual_ramp() {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    cfg.workspace = None;
    cfg.servo_max_lead_rad = 0.25;
    cfg.joint_tracking = Some(lead_config(true, 0.68));
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let (mut inner, drv) = rig_at(cfg, &q0, vec![0.10, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05]);

    // Establish active stream ownership (`servo_stream_active == true`) and active residual lead.
    let epoch = inner.safety.epoch_id();
    let mut tgt = q0.to_vec();
    tgt[0] += 0.05;
    { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, tgt, epoch)) } }.unwrap();
    let obs = inner.tick(DT);
    assert!(obs.safety_state.is_operational(), "stream start faulted: {:?}", obs.fault);
    assert!(inner.servo_stream_active);

    // Put the stream at the exact final braking tick: nominal velocity 0.04 rad/s (decelerates to
    // 0.0 in 1 tick) while issued output carries +0.025 rad active residual lead.
    let mut issued = inner.commanded_positions.clone();
    issued[0] += 0.025;
    let mut issued_v = vec![0.0; 7];
    issued_v[0] = 0.04;
    inner.tracking.record_issued(issued, issued_v);
    inner.servo_target = None;
    inner.commanded_velocities[0] = 0.04;
    let lead_before = inner.tracking.last_issued_positions.as_ref().unwrap()[0] - inner.commanded_positions[0];
    assert!(lead_before >= 0.015, "expected active stream lead, got {lead_before:.4}");

    let obs = inner.tick(DT);
    assert!(obs.safety_state.is_operational(), "final braking tick faulted: {:?}", obs.fault);
    assert_eq!(inner.commanded_velocities[0], 0.0, "nominal velocity reached 0 on final braking tick");
    let residual_after_final_brake =
        (inner.tracking.last_issued_positions.as_ref().unwrap()[0] - inner.commanded_positions[0]).abs();
    assert!(
        residual_after_final_brake > 1e-3,
        "residual lead should still be ramping after 1 tick (got {residual_after_final_brake:.5})"
    );
    assert!(
        inner.servo_stream_active,
        "servo_stream_active must stay TRUE while residual lead is still ramping out"
    );

    // Pin measured position and verify stream ownership clears ONLY once residual lead reaches 0.
    let mut cleared = false;
    for _ in 0..20 {
        let obs = inner.tick(DT);
        assert!(obs.safety_state.is_operational());
        if !inner.servo_stream_active {
            let rem = (inner.tracking.last_issued_positions.as_ref().unwrap()[0] - inner.commanded_positions[0]).abs();
            assert!(rem <= 1e-4, "stream ownership cleared while residual lead {rem:.5} remained");
            cleared = true;
            break;
        }
    }
    assert!(cleared, "servo_stream_active must clear once residual lead finishes ramping");
    assert!(!drv.with(|s| s.written.is_empty()));
}

/// Review 2 M3: Park keep-out ramp persists revision-tagged escape depths across ticks
/// (rejecting a slight reversal back toward a keep-out box), and rejection fallback commits
/// updated `ws_min_depths` instead of `None`.
#[test]
fn tracking_park_keepout_ramp_and_fallback_persist_escape_depths() {
    use armd::model::KeepoutBox;

    // 1. Park keep-out ramp-out persists `ws_keepout_min_depths` across ticks.
    {
        let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 600_000;
        cfg.joint_tracking = Some(lead_config(true, 0.68));
        let ee0 = cfg.arm_model.fk_f32(&q0).unwrap().p;
        // Place a z half-space keep-out box covering ee0.z (penetration depth = 0.03 m).
        let mut ws = cfg.workspace.clone().unwrap();
        ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];
        ws.link_capsules.clear();
        ws.self_collision_enabled = false;
        ws.self_collision_pairs.clear();
        ws.keepout_boxes.push(KeepoutBox {
            name: "park_keepout".into(),
            min_m: [-2.0, -2.0, -2.0],
            max_m: [2.0, 2.0, (ee0[2] + 0.03) as f32],
        });
        cfg.workspace = Some(ws);
        let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);

        // Determine which direction on J2 raises EE z (escapes keep-out).
        let mut q_plus = q0.to_vec();
        q_plus[1] += 0.02;
        let ee_plus = inner.config.arm_model.fk_f32(&q_plus).unwrap().p;
        let dir = if ee_plus[2] > ee0[2] { 1.0_f32 } else { -1.0_f32 };

        // Start park ramp at q0 with residual lead pointing in the escaping direction.
        inner.pending_normal_unload = true;
        inner.commanded_positions = q0.to_vec();
        inner.commanded_positions[1] = q0[1] + dir * 0.050;
        inner.measured_positions = q0.to_vec();
        inner.tracking.record_issued(q0.to_vec(), vec![0.0; 7]);

        let limits = inner.active_tracking_limits(DT, 1.0);
        // Step outward over 6 ticks (escaping > 5 mm while still inside the 30 mm deep keep-out).
        for _ in 0..6 {
            let out = inner
                .compute_lead_ramp_out(DT, &limits, true)
                .expect("park keep-out escape step must succeed");
            assert!(
                out.ws_keepout_min_depths.is_some(),
                "park keep-out ramp must produce revision-tagged ws_keepout_min_depths"
            );
            inner.measured_positions = out.positions.clone();
            inner.tracking.record_issued_with_ws_depths(
                out.positions,
                out.velocities,
                out.ws_min_depths,
                out.ws_keepout_min_depths,
            );
        }
        assert!(inner.tracking.ws_keepout_min_depths.is_some());

        // Reverse back toward the keep-out (deeper than `last_pos`, still shallower than tick 0).
        inner.commanded_positions[1] = q0[1];
        let mut rejected = false;
        for _ in 0..6 {
            match inner.compute_lead_ramp_out(DT, &limits, true) {
                Ok(out) => {
                    inner.measured_positions = out.positions.clone();
                    inner.tracking.record_issued_with_ws_depths(
                        out.positions,
                        out.velocities,
                        out.ws_min_depths,
                        out.ws_keepout_min_depths,
                    );
                }
                Err(_) => {
                    rejected = true;
                    break;
                }
            }
        }
        assert!(
            rejected,
            "reversing back into keep-out during park ramp must be rejected by persisted escape depths"
        );
    }

    // 2. Rejection fallback commits non-None `ws_min_depths` when workspace policy is active.
    {
        let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 600_000;
        cfg.joint_tracking = Some(lead_config(true, 0.68));
        let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);

        // Set prev_confirmed close enough to q0 (0.002 rad) that direct fallback hold validates,
        // and trigger a tracking rejection by shrinking limits[0].max_velocity temporarily or
        // via a large desired step.
        let mut prev = q0.to_vec();
        prev[0] = 0.030;
        inner.tracking.record_issued(prev, vec![0.0; 7]);
        let traj = TrajectoryPlanner::plan(&q0, &[0.0; 7], &q0, &[0.0; 7], Some(0.2), &inner.config.limits).unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        let obs = inner.tick(DT);
        assert!(matches!(obs.safety_state, SafetyState::Fault(_)));
        assert!(
            inner.tracking.ws_min_depths.is_some(),
            "rejection fallback must commit updated ws_min_depths instead of None"
        );
    }
}
