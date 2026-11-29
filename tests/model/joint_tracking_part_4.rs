
/// Review 2 M4: `active_tracking_limits` honors `speed_scale` on planned trajectories,
/// and `compute_lead_ramp_out` rechecks acceleration after torque-hold clamping.
#[test]
fn tracking_speed_scale_limits_and_torque_hold_ramp_accel_recheck() {
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];

    // 1. `install_joint_goal` with `speed_scale = 0.25` tightens `active_tracking_limits`.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 600_000;
        cfg.workspace = None;
        cfg.joint_tracking = Some(lead_config(true, 0.68));
        let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let base_v = inner.planning_limits()[0].max_velocity;
        let inp = inner.plan_input().unwrap();
        let mut goal = [0.0_f64; 6];
        for i in 0..6 {
            goal[i] = f64::from(q0[i]);
        }
        goal[0] += 0.20;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_joint_goal(__a, &inp, &goal, 0.25, "joint_move", None, None)) } }.unwrap();
        let active = inner.active_tracking_limits(DT, 1.0);
        assert!(
            (active[0].max_velocity - base_v * 0.25).abs() < 1e-4,
            "active_tracking_limits must apply speed_scale 0.25 ({} vs expected {})",
            active[0].max_velocity,
            base_v * 0.25
        );
    }

    // 2. Torque-hold ramp-out rechecks acceleration after clamping `q_final = pq`.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 600_000;
        cfg.workspace = None;
        cfg.joint_tracking = Some(lead_config(true, 0.68));
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let mut prev_q = q0.to_vec();
        prev_q[0] = 0.020;
        let mut prev_v = vec![0.0; 7];
        prev_v[0] = 0.40; // Clamping q_final = pq yields a = -20 rad/s^2 > max_acceleration!
        inner.tracking.record_issued(prev_q, prev_v);
        inner.commanded_positions[0] = 0.0;
        inner.torque_guard.hold = Some(armd::torque_guard::TorqueHold {
            joint: 0,
            sign: 1.0,
            hold_q: 0.020,
            torque_nm: 15.0,
            threshold_nm: 10.0,
            since_s: 0.0,
            anchor_q: 0.020,
            push_in: false,
            retreat: armd::torque_guard::Retreat::default(),
        });
        let limits = inner.active_tracking_limits(DT, 1.0);
        let res = inner.compute_lead_ramp_out(DT, &limits, false);
        assert!(
            res.is_err(),
            "torque-hold clamp violating max_acceleration must be rejected, got {res:?}"
        );

        // Review 3 B3: through the supervisor, the rejection fallback must enforce the
        // torque-hold direction like the primary ramp: J1 never advances past the last issued
        // output or the hold position in the push direction. Here no step satisfies both
        // the hold and a_max, so no frame is sent and the fault hold repeats 0.020.
        inner.config.torque_guard = None; // keep the hand-set hold in force across ticks
        let idx0 = drv.with(|s| s.written.len());
        let obs = inner.tick(DT);
        assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "rejected torque-hold ramp must fault: {:?}", obs.safety_state);
        for _ in 0..5 {
            inner.tick(DT);
        }
        let frames = drv.with(|s| s.written[idx0..].to_vec());
        assert!(!frames.is_empty(), "fault hold keeps writing frames");
        for (k, f) in frames.iter().enumerate() {
            assert!(
                f[0].position <= 0.020 + 1e-6,
                "fallback frame {k} advances J1 into the torque hold: {} > 0.020",
                f[0].position
            );
        }
    }
}

/// Review 2 M5: Failed gravity-comp entry (even with a clean rollback where modes are
/// not uncertain) must invalidate any stale pre-entry issued baseline.
#[test]
fn tracking_failed_gravity_comp_entry_rollback_invalidates_old_baseline() {
    use armd::tracking::TrackingHistoryState;

    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(lead_config(true, 0.68)),
        ..ArmConfig::rebot_dm()
    };
    let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
    let mut old_issued = q0.to_vec();
    old_issued[0] += 0.020;
    inner.tracking.record_issued(old_issued, vec![0.0; 7]);

    drv.with(|s| s.fail_mode_switch = true);
    let err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::enter_gravity_comp(__a, Default::default())) } };
    assert!(err.is_err(), "simulated mode-switch failure must reject entry");
    assert!(inner.gravity_comp.is_none());
    assert!(inner.safety.state().is_operational(), "clean rollback leaves arm operational");
    assert_eq!(
        inner.tracking.history_state,
        TrackingHistoryState::Unknown,
        "failed entry rollback must invalidate stale pre-entry baseline"
    );
    assert!(
        inner.tracking.last_issued_positions.is_none(),
        "stale pre-entry issued target must not remain after rollback"
    );
}

/// Review 2 M6: Output acceptance defaults to `false`; skipping output due to `disable_pending`
/// or `!is_torqued` must NEVER publish `"done"` for an action finishing on that tick.
#[test]
fn tracking_action_done_not_published_when_output_skipped_by_disable_or_torque_off() {
    let cur_gripper_frac = |inner: &SupervisorInner, q_grip: f32| -> f64 {
        let policy = inner.config.gripper_policy.as_ref().unwrap();
        f64::from(((q_grip - policy.closed_rad) / (policy.open_rad - policy.closed_rad)).clamp(0.0, 1.0))
    };
    let make_rig = || {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let epoch = inner.safety.epoch_id();
        let cur_frac = cur_gripper_frac(&inner, q0[6]);
        let (id, _) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
                GripperRequest {
                    command: GripperCommand::Move,
                    fraction: Some(cur_frac),
                    grasp: false,
                    speed: 1.0,
                    timeout_s: Some(5.0),
                    tag: None,
                },
                epoch,
            )) } }
            .unwrap();
        (inner, drv, id)
    };

    // Determine exact `done_tick` from control run.
    let done_tick = {
        let (mut inner, _drv, _id) = make_rig();
        let mut n = 0usize;
        for k in 1..=30 {
            let obs = inner.tick(DT);
            if obs.action.as_ref().is_some_and(|a| a.state == "done") {
                n = k;
                break;
            }
        }
        assert!(n >= 1);
        n
    };

    // 1. `disable_pending == true` on `done_tick`: output skipped -> action must NOT report "done".
    {
        let (mut inner, drv, id) = make_rig();
        for _ in 1..done_tick {
            let obs = inner.tick(DT);
            assert_eq!(obs.action.as_ref().unwrap().state, "running");
        }
        let idx_before = drv.with(|s| s.written.len());
        inner.disable_pending = true;
        let obs = inner.tick(DT);
        assert_eq!(drv.with(|s| s.written.len()), idx_before, "disable_pending must skip output write");
        let act = obs.action.expect("action status present");
        assert_eq!(act.id, id);
        assert_ne!(act.state, "done", "skipped output on disable_pending must NOT publish done");
    }

    // 2. `!is_torqued` on `done_tick`: output skipped -> action must NOT report "done".
    {
        let (mut inner, drv, id) = make_rig();
        for _ in 1..done_tick {
            let obs = inner.tick(DT);
            assert_eq!(obs.action.as_ref().unwrap().state, "running");
        }
        let idx_before = drv.with(|s| s.written.len());
        inner.is_torqued = false;
        let obs = inner.tick(DT);
        assert_eq!(drv.with(|s| s.written.len()), idx_before, "untorqued arm must skip output write");
        let act = obs.action.expect("action status present");
        assert_eq!(act.id, id);
        assert_ne!(act.state, "done", "skipped output while untorqued must NOT publish done");
    }
}

/// Issued arm velocities of consecutive frames, starting from `(p0, v0)` on `joint`.
fn issued_velocity_steps(frames: &[Vec<JointTarget>], joint: usize, p0: f32, v0: f32) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let (mut p_prev, mut v_prev) = (f64::from(p0), f64::from(v0));
    for f in frames {
        let p = f64::from(f[joint].position);
        let v = (p - p_prev) / DT;
        out.push((v, (v - v_prev) / DT));
        p_prev = p;
        v_prev = v;
    }
    out
}

/// Review 3 B2: when the rejection fallback cannot reach the hold in one tick, it brakes
/// over several ticks within a_max (also while the tracking fault is latched) and never
/// drops the issued velocity to zero in one tick. When no braking step is feasible it
/// latches the fault without sending a frame.
#[test]
fn tracking_rejection_fallback_brakes_over_ticks_within_acceleration() {
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];

    // 1. Feasible: multi-tick braking ramp, every issued frame within a_max.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 600_000;
        cfg.workspace = None;
        cfg.joint_tracking = Some(lead_config(true, 0.68));
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let limits = inner.active_tracking_limits(DT, 1.0);
        let (max_v, max_a) = (f64::from(limits[0].max_velocity), f64::from(limits[0].max_acceleration));
        // Issued J1 output 0.030 rad ahead of the nominal hold and still moving away at 0.40 rad/s.
        let mut prev = q0.to_vec();
        prev[0] = 0.030;
        let mut prev_v = vec![0.0; 7];
        prev_v[0] = 0.40;
        assert!(f64::from(prev_v[0]) <= max_v && f64::from(prev_v[0]) > 2.0 * max_a * DT, "test needs a multi-tick brake");
        inner.tracking.record_issued(prev.clone(), prev_v.clone());
        let traj = TrajectoryPlanner::plan(&q0, &[0.0; 7], &q0, &[0.0; 7], Some(0.2), &inner.config.limits).unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        let idx0 = drv.with(|s| s.written.len());
        let obs = inner.tick(DT);
        assert!(
            obs.fault.as_ref().is_some_and(|f| f.message.contains("Joint tracking output rejected")),
            "expected tracking rejection fault, got {:?}",
            obs.fault
        );
        for _ in 0..80 {
            inner.tick(DT);
        }
        let frames = drv.with(|s| s.written[idx0..].to_vec());
        assert!(frames.len() >= 60, "fault hold must keep writing frames ({})", frames.len());
        let steps = issued_velocity_steps(&frames, 0, prev[0], prev_v[0]);
        for (k, (v, a)) in steps.iter().enumerate() {
            assert!(
                v.abs() <= max_v + 1e-2 && a.abs() <= max_a + 1e-2,
                "fallback frame {k}: J1 v={v:.4} rad/s a={a:.3} rad/s^2 exceeds ({max_v:.3}, {max_a:.3}); positions {:?}",
                frames.iter().take(k + 2).map(|f| f[0].position).collect::<Vec<_>>()
            );
        }
        let (v_end, _) = steps.last().copied().unwrap();
        assert!(v_end.abs() < 1e-6, "braking ramp must end at rest, last v={v_end}");
        let p_end = frames.last().unwrap()[0].position;
        assert!((p_end - q0[0]).abs() < 1e-4, "braking ramp must end at the measured hold, got {p_end}");
        assert!(matches!(inner.safety.state(), SafetyState::Fault(_)), "tracking rejection stays latched");
    }

    // 2. Infeasible: the workspace refuses every braking step -> latch a fault, send no frame
    //    on the rejection tick, then keep holding exactly the last issued output.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 600_000;
        cfg.joint_tracking = Some(lead_config(true, 0.68));
        let p0 = cfg.arm_model.fk_f32(&q0).unwrap().p;
        let mut q_probe = q0;
        q_probe[1] += 0.02;
        let down_sign = if cfg.arm_model.fk_f32(&q_probe).unwrap().p[2] < p0[2] { 1.0_f32 } else { -1.0_f32 };
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let mut prev = q0.to_vec();
        prev[0] = 0.010;
        prev[1] += down_sign * 0.010;
        let mut prev_v = vec![0.0; 7];
        prev_v[1] = down_sign * 0.40;
        inner.tracking.record_issued(prev.clone(), prev_v);
        let mut ws = inner.config.workspace.clone().unwrap();
        ws.floor_z_m = 5.0;
        inner.config.workspace = Some(ws);
        inner.workspace_revision += 1;
        let idx0 = drv.with(|s| s.written.len());
        let obs = inner.tick(DT);
        assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "infeasible fallback must latch a fault");
        assert_eq!(obs.workspace_violation.as_ref().and_then(|d| d.constraint_id.as_deref()), Some("floor_z"), "J6: floor witness must be the rejection cause: {:?}", obs.workspace_violation);
        assert!(obs.fault.as_ref().is_some_and(|f| f.message.contains("floor")), "J6: fault must identify floor: {:?}", obs.fault);
        assert_eq!(drv.with(|s| s.written.len()), idx0, "no frame may be sent when no braking step satisfies the limits");
        for _ in 0..5 { inner.tick(DT); }
        let frames = drv.with(|s| s.written[idx0..].to_vec());
        assert!(!frames.is_empty(), "the fault hold keeps writing frames");
        for (k, f) in frames.iter().enumerate() {
            assert_eq!(f[0].position.to_bits(), prev[0].to_bits(), "fault hold frame {k} must repeat last issued J1");
            assert_eq!(f[1].position.to_bits(), prev[1].to_bits(), "fault hold frame {k} must repeat last issued J2");
        }
    }
}

/// Review 3 M3: during park (`NormalUnload`) the rejection fallback is validated against
/// the park keep-out-only workspace with the park escape depths (evaluated before
/// `hold_measured_pose` clears the park state) and commits into the park depths without
/// overwriting the full-workspace depths.
#[test]
fn tracking_park_rejection_fallback_keeps_park_workspace_and_depths() {
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    jt.joints[0].lag_s = 0.68;
    let mut cfg = ArmConfig { lease_timeout_ms: 600_000, joint_tracking: Some(jt), ..ArmConfig::rebot_dm() };
    cfg.torque_guard = None;
    let q0 = INSPECT;
    let mut q_box = q0;
    q_box[0] += 0.004;
    let p_box = cfg.arm_model.fk_f32(&q_box).unwrap().p;
    let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);

    // Issued J1 0.008 rad ahead of measured q0, nominal park reference 0.012 ahead; a small
    // keep-out box sits between measured and issued, so the ramp-out's measured segment fails.
    let mut pq = q0.to_vec();
    pq[0] += 0.008;
    inner.tracking.record_issued(pq.clone(), vec![0.0; 7]);
    let half = 0.0008_f32;
    let ws = inner.config.workspace.as_mut().unwrap();
    ws.keepout_boxes.push(KeepoutBox {
        name: "between".into(),
        min_m: [p_box[0] as f32 - half, p_box[1] as f32 - half, p_box[2] as f32 - half],
        max_m: [p_box[0] as f32 + half, p_box[1] as f32 + half, p_box[2] as f32 + half],
    });
    inner.workspace_revision += 1;
    inner.pending_normal_unload = true;
    inner.commanded_positions[0] = q0[0] + 0.012;
    inner.target_positions = inner.commanded_positions.clone();
    let full_depths_before = inner.tracking.ws_min_depths.clone().map(|(rev, d)| (rev, d.as_slice().to_vec()));

    let idx0 = drv.with(|s| s.written.len());
    inner.tick(DT);
    let frames = drv.with(|s| s.written[idx0..].to_vec());
    assert_eq!(frames.len(), 1, "the park fallback step must be sent");
    assert_eq!(frames[0][0].position.to_bits(), pq[0].to_bits(), "fallback brakes at the last issued J1 output");
    assert!(
        inner.tracking.ws_keepout_min_depths.is_some(),
        "the park fallback must commit the park keep-out escape depths"
    );
    assert_eq!(
        inner.tracking.ws_min_depths.clone().map(|(rev, d)| (rev, d.as_slice().to_vec())),
        full_depths_before,
        "the park fallback must not overwrite the full-workspace escape depths"
    );
}

/// Review 4 #1: a moving braking step (nonzero prior velocity) is also swept from the fresh
/// measurement: with the arm lagging behind a keep-out box that lies only on the
/// measured -> new-target segment, the fallback sends no frame instead of the braking step.
#[test]
fn tracking_braking_fallback_sweeps_measured_segment_when_moving() {
    // Review 5 #1: also a braking step of a single f32 ULP (far below any tolerance) must be
    // swept from the measurement; only a bitwise-unchanged target is exempt.
    for one_ulp in [false, true] {
        braking_fallback_lagged_arm_case(one_ulp);
    }
}

fn braking_fallback_lagged_arm_case(one_ulp: bool) {
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    jt.joints[0].lag_s = 0.68;
    let mut cfg = ArmConfig { lease_timeout_ms: 600_000, joint_tracking: Some(jt), ..ArmConfig::rebot_dm() };
    cfg.torque_guard = None;
    let q0 = INSPECT;
    let mut q_box = q0;
    q_box[0] += 0.004;
    let p_box = cfg.arm_model.fk_f32(&q_box).unwrap().p;
    let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
    drv.with(|s| s.pinned[0] = Some(q0[0])); // the arm lags at q0

    // Issued J1 0.008 rad ahead of measured, still moving toward the park reference; the
    // box sits between measured (q0) and issued, not between issued and the braking step.
    let mut pq = q0.to_vec();
    pq[0] += 0.008;
    let mut pv = vec![0.0; 7];
    pv[0] = if one_ulp {
        // Smallest prior velocity whose braking step (same f32 arithmetic as the fallback)
        // moves J1 by exactly one ULP.
        let lim = inner.active_tracking_limits(DT, 1.0)[0].clone();
        let dv = lim.max_acceleration * DT as f32;
        let mut v = dv;
        loop {
            let q = pq[0] + (v - dv).max(0.0) * DT as f32;
            if q.to_bits() == pq[0].to_bits() + 1 { break v; }
            assert!(q.to_bits() <= pq[0].to_bits(), "overshot one ULP");
            v = f32::from_bits(v.to_bits() + 1);
        }
    } else { 0.2 };
    inner.tracking.record_issued(pq.clone(), pv);
    let half = 0.0008_f32;
    let ws = inner.config.workspace.as_mut().unwrap();
    ws.keepout_boxes.push(KeepoutBox {
        name: "lagging".into(),
        min_m: [p_box[0] as f32 - half, p_box[1] as f32 - half, p_box[2] as f32 - half],
        max_m: [p_box[0] as f32 + half, p_box[1] as f32 + half, p_box[2] as f32 + half],
    });
    inner.workspace_revision += 1;
    inner.pending_normal_unload = true;
    inner.commanded_positions[0] = q0[0] + 0.012;
    inner.target_positions = inner.commanded_positions.clone();

    let idx0 = drv.with(|s| s.written.len());
    let obs = inner.tick(DT);
    assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "one_ulp={one_ulp}: rejection must fault: {:?}", obs.safety_state);
    assert_eq!(drv.with(|s| s.written.len()), idx0, "one_ulp={one_ulp}: no braking frame may cross keep-out from measured");
    for _ in 0..3 { inner.tick(DT); }
    for (k, f) in drv.with(|s| s.written[idx0..].to_vec()).iter().enumerate() {
        assert_eq!(f[0].position.to_bits(), pq[0].to_bits(), "one_ulp={one_ulp}: fault hold frame {k} must repeat last issued J1");
    }
}

/// Review 3 M1: tracking seeds a stationary baseline only on positive evidence that the
/// arm is at rest: velocity feedback within 0.05 rad/s, or (without velocity feedback) two
/// fresh position samples at least one tick apart within 1 mrad. Until then the output is
/// the plain nominal position and the history stays `Unknown`.
#[test]
fn tracking_seeds_only_on_positive_stationarity_evidence() {
    use armd::tracking::TrackingHistoryState;
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let cfg = || ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(lead_config(true, 0.68)),
        ..ArmConfig::rebot_dm()
    };

    // 1. No velocity feedback: one sample at enable is no evidence.
    {
        let drv = TrackingTestDriver::new(&q0, vec![0.0; 7]);
        drv.with(|s| s.velocity_feedback = false);
        let mut inner = SupervisorInner::new(cfg()).with_driver(Box::new(drv.clone()));
        inner.lease_enabled = false;
        inner.commanded_positions = q0.to_vec();
        inner.measured_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
        inner.tick(DT);
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        assert_eq!(
            inner.tracking.history_state,
            TrackingHistoryState::Unknown,
            "enable without velocity feedback must not claim a stationary baseline"
        );

        // The arm drifts 5 mrad per tick: never stationary -> plain nominal output, Unknown.
        for k in 0..5 {
            drv.with(|s| s.pinned[0] = Some(q0[0] + 0.005 * (k + 1) as f32));
            drv.with(|s| s.q[0] = s.pinned[0].unwrap());
            let idx = drv.with(|s| s.written.len());
            let obs = inner.tick(DT);
            assert!(obs.safety_state.is_operational(), "tick {k}: {:?}", obs.fault);
            assert_eq!(inner.tracking.history_state, TrackingHistoryState::Unknown, "moving tick {k} must stay Unknown");
            let f = drv.with(|s| s.written[idx].clone());
            for (j, t) in f.iter().enumerate() {
                assert_eq!(t.position.to_bits(), inner.commanded_positions[j].to_bits(), "tick {k} joint {j}: plain output");
            }
        }
        // Back at the nominal pose and at rest for two fresh samples -> evidence -> tracking
        // takes over the output.
        drv.with(|s| {
            s.pinned[0] = Some(q0[0]);
            s.q[0] = q0[0];
        });
        // Review 4 #3: the two samples must lie >= one control period apart by their feedback
        // timestamps (the test ticks run back to back): the first rest sample is 30 ms old.
        drv.with(|s| s.feedback_age = Duration::from_millis(30));
        inner.tick(DT);
        assert_eq!(inner.tracking.history_state, TrackingHistoryState::Unknown, "one sample at rest is not evidence");
        drv.with(|s| s.feedback_age = Duration::ZERO);
        let obs = inner.tick(DT);
        assert!(obs.safety_state.is_operational(), "{:?}", obs.fault);
        assert_ne!(
            inner.tracking.history_state,
            TrackingHistoryState::Unknown,
            "two fresh position samples at rest are evidence of stationarity"
        );
    }

    // 2. Velocity feedback reporting motion: Unknown history stays Unknown with plain output.
    {
        let (mut inner, drv) = rig_at(cfg(), &q0, vec![0.0; 7]);
        inner.tracking.invalidate();
        drv.with(|s| {
            s.pinned[0] = Some(q0[0]);
            s.v[0] = 0.25;
        });
        for k in 0..3 {
            drv.with(|s| s.v[0] = 0.25);
            let idx = drv.with(|s| s.written.len());
            inner.tick(DT);
            assert_eq!(inner.tracking.history_state, TrackingHistoryState::Unknown, "tick {k}: moving arm must stay Unknown");
            let f = drv.with(|s| s.written[idx].clone());
            assert_eq!(f[0].position.to_bits(), inner.commanded_positions[0].to_bits(), "tick {k}: plain output");
        }
        drv.with(|s| s.v[0] = 0.0);
        inner.tick(DT);
        assert_ne!(inner.tracking.history_state, TrackingHistoryState::Unknown, "velocity feedback at rest is evidence");
    }
}

/// Review 3 M4: the speed_scale caps of a planned motion stay in force on the tick its
/// reference finishes and until it has settled (no residual lead), so the final lead
/// withdrawal is checked against the scaled limits, not the generic planning limits.
#[test]
fn tracking_keeps_motion_caps_through_final_tick_and_settling() {
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    cfg.workspace = None;
    cfg.joint_tracking = Some(lead_config(true, 0.68));
    let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05]);
    let scaled_v = inner.planning_limits()[0].max_velocity * 0.25;
    let inp = inner.plan_input().unwrap();
    let mut goal = [0.0_f64; 6];
    for i in 0..6 {
        goal[i] = f64::from(q0[i]);
    }
    goal[0] += 0.20;
    { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_joint_goal(__a, &inp, &goal, 0.25, "joint_move", None, None)) } }.unwrap();

    let mut finished_at = None;
    for k in 0..800 {
        let obs = inner.tick(DT);
        assert!(obs.safety_state.is_operational(), "tick {k}: {:?}", obs.fault);
        if inner.active_trajectory.is_none() {
            let settling = inner.quintic_settle.is_some()
                || inner.tracking.has_residual_lead(&inner.commanded_positions, &inner.config.arm_joint_indices());
            if finished_at.is_none() {
                finished_at = Some(k);
            }
            let active = inner.active_tracking_limits(DT, 1.0);
            if settling || finished_at == Some(k) {
                assert!(
                    (active[0].max_velocity - scaled_v).abs() < 1e-5,
                    "tick {k} (finished at {finished_at:?}): active cap {} instead of the speed_scale cap {scaled_v}",
                    active[0].max_velocity
                );
            } else {
                break;
            }
        }
    }
    assert!(finished_at.is_some(), "the motion must finish");
    let frames = drv.with(|s| s.written.clone());
    for (k, w) in frames.windows(2).enumerate() {
        let v = (f64::from(w[1][0].position) - f64::from(w[0][0].position)) / DT;
        assert!(v.abs() <= f64::from(scaled_v) + 1e-3, "frame {k}: J1 issued {v:.4} rad/s above the scaled cap {scaled_v}");
    }
}

/// Review 4 #2: a rejection in the middle of a speed_scale-capped motion brakes with that
/// motion's scaled caps on every fallback tick, also after the hold has cleared the
/// trajectory (never with the higher generic planning caps).
#[test]
fn tracking_braking_fallback_keeps_rejected_motion_caps() {
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    cfg.workspace = None;
    cfg.joint_tracking = Some(lead_config(true, 0.68));
    let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05]);
    let scaled_v = f64::from(inner.planning_limits()[0].max_velocity * 0.25);
    let inp = inner.plan_input().unwrap();
    let mut goal = [0.0_f64; 6];
    for i in 0..6 {
        goal[i] = f64::from(q0[i]);
    }
    goal[0] += 0.20;
    { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_joint_goal(__a, &inp, &goal, 0.25, "joint_move", None, None)) } }.unwrap();
    for _ in 0..60 {
        let obs = inner.tick(DT);
        assert!(obs.safety_state.is_operational());
    }
    // Force a rejection: the last issued J1 output is 30 mrad ahead of where it was.
    let mut prev = inner.tracking.last_issued_positions.clone().unwrap();
    let prev_v = inner.tracking.last_issued_velocities.clone().unwrap();
    prev[0] += 0.030;
    inner.tracking.record_issued(prev.clone(), prev_v.clone());
    let idx0 = drv.with(|s| s.written.len());
    let obs = inner.tick(DT);
    assert!(
        obs.fault.as_ref().is_some_and(|f| f.message.contains("Joint tracking output rejected")),
        "expected a tracking rejection, got {:?}",
        obs.fault
    );
    for _ in 0..60 {
        inner.tick(DT);
    }
    let frames = drv.with(|s| s.written[idx0..].to_vec());
    let steps = issued_velocity_steps(&frames, 0, prev[0], prev_v[0]);
    let peak = steps.iter().map(|(v, _)| v.abs()).fold(0.0, f64::max);
    assert!(peak > 0.0, "the fallback must move J1 toward the hold");
    for (k, (v, _)) in steps.iter().enumerate() {
        assert!(v.abs() <= scaled_v + 1e-3, "fallback frame {k}: J1 {v:.4} rad/s above the motion's scaled cap {scaled_v:.4}");
    }
}

/// Review 4 #3: without velocity feedback, two rest samples less than one control period
/// apart (by their feedback timestamps) are no evidence of rest. Review 5 #4 / 6 B: spacing is
/// set only through injected feedback receive instants (no wall-clock dependence).
#[test]
fn tracking_rest_samples_must_be_one_control_period_apart() {
    use armd::tracking::TrackingHistoryState;
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(lead_config(true, 0.68)),
        ..ArmConfig::rebot_dm()
    };
    let period = Duration::from_secs_f64(1.0 / f64::from(cfg.control_frequency_hz));
    assert_eq!(period, Duration::from_millis(20), "the B601-DM profile runs at 50 Hz");
    // Injected feedback receive instants (ages stay 0, fresh).
    let base = std::time::Instant::now();
    let drv = TrackingTestDriver::new(&q0, vec![0.0; 7]);
    drv.with(|s| {
        s.velocity_feedback = false;
        s.feedback_instants = Some(vec![base; 7]);
    });
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv.clone()));
    inner.lease_enabled = false;
    inner.commanded_positions = q0.to_vec();
    inner.measured_positions = q0.to_vec();
    inner.target_positions = q0.to_vec();
    inner.tick(DT);
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    // Receive instants 5 ms apart per tick: every pair of samples so far lies less than one
    // control period (20 ms) apart.
    for k in 0..4u32 {
        drv.with(|s| s.feedback_instants = Some(vec![base + Duration::from_millis(5) * k; 7]));
        inner.tick(DT);
        assert_eq!(
            inner.tracking.history_state,
            TrackingHistoryState::Unknown,
            "tick {k}: rest samples < one control period apart must not seed"
        );
    }
    // The next sample is newer than every earlier one by more than a period: evidence.
    drv.with(|s| s.feedback_instants = Some(vec![base + Duration::from_millis(15) + period + Duration::from_millis(5); 7]));
    inner.tick(DT);
    assert_ne!(inner.tracking.history_state, TrackingHistoryState::Unknown, "samples one period apart are evidence");
}

/// With bounded TX deferral active on both tracking-on and tracking-off paths, a
/// Path/Gripper/Replay action's `done` is gated on that tick's driver write completing:
/// a write failure on the final tick fails the action and latches DriverWriteFailed
/// instead of falsely reporting `done`. Earlier ticks report `running`.
#[test]
fn tracking_off_action_done_waits_for_final_tick_write_acceptance() {
    for jt in [None, Some(JointTrackingConfig::rebot_dm())] {
        let label = if jt.is_some() { "tracking disabled" } else { "tracking none" };
        let make_rig = || {
            let cfg = ArmConfig { lease_timeout_ms: 600_000, workspace: None, joint_tracking: jt.clone(), ..ArmConfig::rebot_dm() };
            let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
            let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
            let epoch = inner.safety.epoch_id();
            let policy = inner.config.gripper_policy.clone().unwrap();
            let frac = f64::from(((q0[6] - policy.closed_rad) / (policy.open_rad - policy.closed_rad)).clamp(0.0, 1.0));
            let (id, _) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
                    GripperRequest {
                        command: GripperCommand::Move,
                        fraction: Some(frac),
                        grasp: false,
                        speed: 1.0,
                        timeout_s: Some(5.0),
                        tag: None,
                    },
                    epoch,
                )) } }
                .unwrap();
            (inner, drv, id)
        };
        let done_tick = {
            let (mut inner, _drv, _id) = make_rig();
            (1..=30)
                .find(|_| inner.tick(DT).action.is_some_and(|a| a.state == "done"))
                .expect("control action reaches done")
        };
        let (mut inner, drv, id) = make_rig();
        for k in 1..done_tick {
            assert_eq!(inner.tick(DT).action.unwrap().state, "running", "{label}: tick {k}");
        }
        drv.with(|s| s.fail_next_write = true);
        let obs = inner.tick(DT);
        let act = obs.action.expect("action status");
        assert_eq!(act.id, id);
        assert_eq!(act.state, "failed", "{label}: failed final-tick write must not report done");
        assert_eq!(obs.fault.as_ref().map(|f| f.code), Some(FaultCode::DriverWriteFailed), "{label}: {:?}", obs.fault);
    }
}

/// Review 5 #2: a stationary arm without velocity feedback whose joints reply with a steady
/// 2 ms spread (ticks 20 ms apart, so consecutive samples overlap to 18 ms) reaches rest
/// evidence: the reference sample is kept across short intervals instead of being replaced
/// every tick. Feedback receive instants are injected (no wall-clock dependence).
#[test]
fn tracking_rest_reference_survives_staggered_joint_replies() {
    use armd::tracking::TrackingHistoryState;
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(lead_config(true, 0.68)),
        ..ArmConfig::rebot_dm()
    };
    let ms = Duration::from_millis;
    // Injected receive instants (fresh ages 0): tick k replies at base + 20k ms, every odd
    // joint 2 ms earlier.
    let base = std::time::Instant::now();
    let at = |k: u64| -> Vec<std::time::Instant> { (0..7u64).map(|j| base + ms(20 * k + 2) - ms(2 * (j % 2))).collect() };
    let drv = TrackingTestDriver::new(&q0, vec![0.0; 7]);
    drv.with(|s| {
        s.velocity_feedback = false;
        s.feedback_instants = Some(at(0));
    });
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv.clone()));
    inner.lease_enabled = false;
    inner.commanded_positions = q0.to_vec();
    inner.measured_positions = q0.to_vec();
    inner.target_positions = q0.to_vec();
    inner.tick(DT);
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    assert_eq!(inner.tracking.history_state, TrackingHistoryState::Unknown);
    let mut seeded_at = None;
    for k in 0..4u64 {
        drv.with(|s| s.feedback_instants = Some(at(k)));
        let obs = inner.tick(DT);
        assert!(obs.safety_state.is_operational(), "tick {k}: {:?}", obs.fault);
        if inner.tracking.history_state != TrackingHistoryState::Unknown {
            seeded_at = Some(k);
            break;
        }
    }
    assert!(
        seeded_at.is_some_and(|k| k >= 2),
        "a stationary arm with 2 ms reply spread must reach rest evidence once a period has passed (seeded at {seeded_at:?})"
    );
}

/// Review 5 #3: the braking fallback keeps the rejected motion's caps AND follows the power
/// governor: when the governor scale drops mid-fallback, the next braking ticks respect the
/// lowered velocity limit (never below what the joint can brake to within a_max).
#[test]
fn tracking_braking_fallback_follows_governor_scale_drop() {
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    cfg.workspace = None;
    cfg.power_budget = None; // the test sets the governor scale by hand
    cfg.joint_tracking = Some(lead_config(true, 0.68));
    let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05]);
    let base_v = f64::from(inner.planning_limits()[0].max_velocity);
    let max_a = f64::from(inner.planning_limits()[0].max_acceleration);
    let inp = inner.plan_input().unwrap();
    let mut goal = [0.0_f64; 6];
    for i in 0..6 {
        goal[i] = f64::from(q0[i]);
    }
    goal[0] += 0.20;
    { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_joint_goal(__a, &inp, &goal, 0.25, "joint_move", None, None)) } }.unwrap();
    for _ in 0..60 {
        assert!(inner.tick(DT).safety_state.is_operational());
    }
    let mut prev = inner.tracking.last_issued_positions.clone().unwrap();
    let prev_v = inner.tracking.last_issued_velocities.clone().unwrap();
    prev[0] += 0.030;
    inner.tracking.record_issued(prev.clone(), prev_v.clone());
    let idx0 = drv.with(|s| s.written.len());
    let obs = inner.tick(DT);
    assert!(obs.fault.as_ref().is_some_and(|f| f.message.contains("Joint tracking output rejected")), "{:?}", obs.fault);
    for _ in 0..5 {
        inner.tick(DT);
    }
    let idx_drop = drv.with(|s| s.written.len());
    let scale = 0.2_f64;
    inner.power.gov.scale = scale as f32;
    for _ in 0..40 {
        inner.tick(DT);
    }
    let frames = drv.with(|s| s.written[idx0..].to_vec());
    let steps = issued_velocity_steps(&frames, 0, prev[0], prev_v[0]);
    let drop_k = idx_drop - idx0;
    assert!(steps[drop_k - 1].0.abs() > base_v * scale + 1e-3, "fallback must be faster than the new governor cap before the drop");
    for k in drop_k..steps.len() {
        let allowed = (base_v * scale).max(steps[k - 1].0.abs() - 0.9 * max_a * DT);
        assert!(
            steps[k].0.abs() <= allowed + 1e-3,
            "fallback frame {k} after the governor drop: J1 {:.4} rad/s above {allowed:.4}",
            steps[k].0
        );
    }
}

/// Review 5 #5: an explicitly disabled tracking block never rejects a profile for a
/// tracking-only validation error (e4f72b6 had no such block; armd logs a warning instead);
/// an enabled block stays strictly validated.
#[test]
fn tracking_disabled_block_does_not_reject_profile() {
    let invalid_blocks: Vec<(&str, Box<dyn Fn(&mut JointTrackingConfig)>)> = vec![
        ("wrong length", Box::new(|jt: &mut JointTrackingConfig| jt.joints.truncate(5))),
        ("lag out of range", Box::new(|jt: &mut JointTrackingConfig| jt.joints[0].lag_s = 9.0)),
        ("mit in phase 1", Box::new(|jt: &mut JointTrackingConfig| jt.joints[1].strategy = TrackingStrategy::Mit)),
        ("non-finite", Box::new(|jt: &mut JointTrackingConfig| jt.joints[2].kp = f32::NAN)),
    ];
    for (label, mutate) in &invalid_blocks {
        let mut jt = JointTrackingConfig::rebot_dm();
        mutate(&mut jt);
        let mut cfg = ArmConfig::rebot_dm();
        cfg.joint_tracking = Some(jt.clone());
        assert!(cfg.validate().is_ok(), "{label}: a disabled tracking block must not reject the profile: {:?}", cfg.validate());
        jt.enabled = true;
        cfg.joint_tracking = Some(jt);
        assert!(cfg.validate().is_err(), "{label}: an enabled tracking block stays strictly validated");
    }
}

/// Review 6 B: the 100 ms reference-age limit applies where the evidence is used: after a
/// control-loop pause the next sample (300 ms after the reference) is no evidence of rest,
/// although it is more than one period newer; it becomes the new reference, and the next
/// sample one period later is evidence. Receive instants are injected.
#[test]
fn tracking_rest_reference_expires_across_control_loop_pause() {
    use armd::tracking::TrackingHistoryState;
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(lead_config(true, 0.68)),
        ..ArmConfig::rebot_dm()
    };
    let ms = Duration::from_millis;
    let base = std::time::Instant::now();
    let drv = TrackingTestDriver::new(&q0, vec![0.0; 7]);
    drv.with(|s| {
        s.velocity_feedback = false;
        s.feedback_instants = Some(vec![base; 7]);
    });
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv.clone()));
    inner.lease_enabled = false;
    inner.commanded_positions = q0.to_vec();
    inner.measured_positions = q0.to_vec();
    inner.target_positions = q0.to_vec();
    inner.tick(DT);
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    inner.tick(DT);
    assert_eq!(inner.tracking.history_state, TrackingHistoryState::Unknown);
    // The control loop pauses; the next sample arrives 300 ms after the reference.
    drv.with(|s| s.feedback_instants = Some(vec![base + ms(300); 7]));
    inner.tick(DT);
    assert_eq!(
        inner.tracking.history_state,
        TrackingHistoryState::Unknown,
        "a reference older than 100 ms at the point of use is no evidence"
    );
    drv.with(|s| s.feedback_instants = Some(vec![base + ms(320); 7]));
    inner.tick(DT);
    assert_ne!(inner.tracking.history_state, TrackingHistoryState::Unknown, "fresh reference one period older is evidence");
}

/// Review 7: the profile loader ignores (warns about) any `joint_tracking` value that is not
/// a JSON object whose "enabled" is the literal `true`, including numbers serde_json cannot
/// represent and positional arrays (e4f72b6 ignored the field); only `{"enabled": true, ..}`
/// is parsed, strictly.
#[test]
fn tracking_profile_loader_ignores_anything_but_enabled_true_object() {
    let mut base = ArmConfig::rebot_dm();
    base.joint_tracking = None;
    let body = serde_json::to_string(&base).unwrap();
    assert!(body.starts_with('{') && !body.contains("\"joint_tracking\""));
    let load = |raw: &str| -> Result<ArmConfig, String> {
        let text = format!("{{\"joint_tracking\":{raw},{}", &body[1..]);
        let path = std::env::temp_dir().join(format!(
            "armd-jt-profile-{}-{}.json",
            std::process::id(),
            std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos()
        ));
        std::fs::write(&path, text).unwrap();
        let res = ArmConfig::from_profile_file(&path);
        let _ = std::fs::remove_file(&path);
        res
    };
    for raw in [
        r#"{"enabled":false,"extra":1e400}"#,
        r#"[true, []]"#,
        r#"[true, [{"strategy":"position_lead","lag_s":0.68}]]"#,
        r#"{"enabled":1,"joints":[]}"#,
        r#"{"enabled":"true","joints":[]}"#,
        r#"{"joints":[],"extra":1}"#,
        r#"1e400"#,
        r#""on""#,
    ] {
        let mut cfg = load(raw).unwrap_or_else(|e| panic!("{raw}: must load as e4f72b6 did, got {e}"));
        assert!(
            !cfg.joint_tracking.as_ref().is_some_and(|jt| jt.enabled),
            "{raw}: tracking must not be enabled without a literal \"enabled\": true object"
        );
        cfg.validate().unwrap_or_else(|e| panic!("{raw}: validate: {e}"));
    }
    // A valid enabled object loads; an enabled object with an unknown field is rejected.
    let seeds = serde_json::to_string(&JointTrackingConfig { enabled: true, ..JointTrackingConfig::rebot_dm() }).unwrap();
    let cfg = load(&seeds).expect("valid enabled block loads");
    assert!(cfg.joint_tracking.as_ref().is_some_and(|jt| jt.enabled && jt.joints.len() == 6));
    assert!(load(r#"{"enabled":true,"joints":[],"extra":1}"#).is_err(), "enabled block stays strict");
    assert!(load(r#"{"enabled":true,"extra":1e400}"#).is_err(), "enabled block stays strict");
}

/// Review 7 (optional): the 100 ms reference bound spans every sample the decision uses:
/// from the oldest joint reply of the reference to the newest reply of the current sample.
/// A reference whose newest reply is 90 ms old but whose oldest is 110 ms old is no evidence.
#[test]
fn tracking_rest_reference_age_spans_oldest_reference_reply() {
    use armd::tracking::TrackingHistoryState;
    let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(lead_config(true, 0.68)),
        ..ArmConfig::rebot_dm()
    };
    let ms = Duration::from_millis;
    let base = std::time::Instant::now();
    // Reference sample: joint 0 replied at base, the others 20 ms later.
    let reference: Vec<std::time::Instant> = (0..7).map(|j| if j == 0 { base } else { base + ms(20) }).collect();
    let drv = TrackingTestDriver::new(&q0, vec![0.0; 7]);
    drv.with(|s| {
        s.velocity_feedback = false;
        s.feedback_instants = Some(reference.clone());
    });
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv.clone()));
    inner.lease_enabled = false;
    inner.commanded_positions = q0.to_vec();
    inner.measured_positions = q0.to_vec();
    inner.target_positions = q0.to_vec();
    inner.tick(DT);
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    inner.tick(DT);
    // Current sample: all joints at base + 110 ms (90 ms after the reference's newest reply).
    drv.with(|s| s.feedback_instants = Some(vec![base + ms(110); 7]));
    inner.tick(DT);
    assert_eq!(
        inner.tracking.history_state,
        TrackingHistoryState::Unknown,
        "the reference's oldest reply is 110 ms before the current sample: no evidence"
    );
}

// ---------------------------------------------------------------------------------------------
// Real-arm incident 2026-11-22 (rebot-teleop 1.5.0-rc2, B601-DM): J1-only position lead
// (lag 0.68 s, max 0.03 rad), joint-space move_to between (0.255, 0.08, 0.43) and
// (0.255, 0.12, 0.43), pitch 41°, yaw outward, speed_scale 0.3. The first A -> B move latched
// JOINT_LIMIT "joint 1 output velocity -0.715 rad/s exceeds limit 0.135".
//
// Reusable before a real-arm enable (docs/simulation.md, "Joint tracking A/B check"):
//   scripts/tracking_lead_sim.sh [profile.json] [plant taus]
// = REBOT_TRACKING_PROFILE=<profile.json> REBOT_TRACKING_PLANT_TAU=0.68,0.65,0.71,0.17,0,0,0 \
//   cargo test --locked --features testing --test model joint_tracking::tracking_lead_b601_joint_move_ab -- --nocapture
// ---------------------------------------------------------------------------------------------

const B601_PROFILE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/kits/recamera-b601dm/profile/rebot-b601dm.json");

/// The profile of the A/B run: `$REBOT_TRACKING_PROFILE` (its `joint_tracking` as written) or
/// the shipped B601-DM kit profile with J1 = position_lead (lag 0.68 s, 0.03 rad), J2..J6
/// position, as on the device for the incident. `enabled` overrides `joint_tracking.enabled`.
fn b601_ab_profile(enabled: bool) -> ArmConfig {
    let path = std::env::var("REBOT_TRACKING_PROFILE").ok().filter(|p| !p.is_empty());
    let custom = path.is_some();
    let path = path.unwrap_or_else(|| B601_PROFILE.to_string());
    let mut config: ArmConfig = serde_json::from_reader(std::fs::File::open(&path).unwrap()).unwrap();
    config.validate().unwrap();
    let jt = config.joint_tracking.get_or_insert_with(JointTrackingConfig::rebot_dm);
    if !custom {
        for (i, j) in jt.joints.iter_mut().enumerate() {
            j.strategy = if i == 0 { TrackingStrategy::PositionLead } else { TrackingStrategy::Position };
        }
        jt.joints[0].lag_s = 0.68;
        jt.joints[0].max_lead_rad = 0.03;
    }
    if let Ok(v) = std::env::var("REBOT_TRACKING_MAX_LEAD") {
        if !v.trim().is_empty() {
            let max_lead: f32 = v.trim().parse().expect("REBOT_TRACKING_MAX_LEAD (rad)");
            for j in jt.joints.iter_mut().filter(|j| j.strategy == TrackingStrategy::PositionLead) {
                j.max_lead_rad = max_lead;
            }
        }
    }
    jt.enabled = enabled;
    config.validate().unwrap();
    config.lease_timeout_ms = 600_000;
    config
}

/// First-order POS_VEL lag plant per joint: `$REBOT_TRACKING_PLANT_TAU` (comma separated, s)
/// or the B601-DM measured seeds (J1..J4 0.68, 0.65, 0.71, 0.17; J5, J6, gripper instant).
fn b601_lag_plant(dof: usize) -> Vec<f32> {
    let mut tau: Vec<f32> = match std::env::var("REBOT_TRACKING_PLANT_TAU") {
        Ok(v) if !v.trim().is_empty() => v.split(',').map(|x| x.trim().parse().expect("plant tau")).collect(),
        _ => vec![0.68, 0.65, 0.71, 0.17, 0.0, 0.0, 0.0],
    };
    tau.resize(dof, 0.0);
    tau
}

/// Per-tick sample of an A/B run.
#[derive(Debug, Clone)]
struct AbSample {
    dt: f64,
    phase: String,
    q_d: Vec<f32>,
    v_d: Vec<f32>,
    q_out: Vec<f32>,
    q_m: Vec<f32>,
    fault: Option<String>,
}

/// Start the joint-space `move_to` of the incident (yaw outward, pitch 41°, speed_scale 0.3).
fn b601_joint_move(inner: &mut SupervisorInner, xyz: [f64; 3]) -> u64 {
    let body = serde_json::json!({
        "position": xyz,
        "orientation": {"rpy": [0.0, 41.0_f64.to_radians(), 0.0]},
        "yaw": "outward",
        "path": "joint",
        "speed_scale": 0.3,
    });
    let (spec, _speed, tag) = armd::motion::parse_move_to(&body).unwrap();
    let input = inner.plan_input().unwrap();
    let (goal, opts) = armd::motion::resolve_goal_opts(&input, &spec);
    let seeds = armd::motion::goal_seeds(&input, &goal, &inner.goal_seed_poses());
    let q = armd::motion::solve_goal_joints(&input, &goal, opts, &seeds).unwrap();
    { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_joint_goal(__a, &input, &q, 0.3, "move_to", tag, None)) } }.unwrap().0
}

/// home -> A, then A -> B -> A three times with 3 s holds, on the lag plant, through
/// `SupervisorInner::tick` (the real output path). `dts` cycles the tick period (control-loop
/// jitter). Stops at the first fault.
fn b601_ab_run(enabled: bool, dts: &[f64]) -> (ArmConfig, Vec<AbSample>, u64) {
    const A: [f64; 3] = [0.255, 0.08, 0.43];
    const B: [f64; 3] = [0.255, 0.12, 0.43];
    let cfg = b601_ab_profile(enabled);
    let q0 = cfg.home_positions.clone();
    let (mut inner, drv) = rig_at(cfg.clone(), &q0, b601_lag_plant(q0.len()));
    let mut samples = Vec::new();
    let mut k = 0usize;
    let mut phase = |inner: &mut SupervisorInner, name: &str, target: [f64; 3]| -> bool {
        b601_joint_move(inner, target);
        let mut hold = 0usize;
        for _ in 0..4000 {
            let dt = dts[k % dts.len()];
            k += 1;
            let obs = inner.tick(dt);
            let q_out = drv.with(|s| s.written.last().map(|w| w.iter().map(|t| t.position).collect()).unwrap_or_default());
            let fault = inner.safety.state().is_stopped().then(|| format!("{:?} {:?}", inner.safety.state(), obs.fault));
            samples.push(AbSample {
                dt,
                phase: name.to_string(),
                q_d: obs.commanded_positions.clone(),
                v_d: inner.commanded_velocities.clone(),
                q_out,
                q_m: obs.positions.clone(),
                fault: fault.clone(),
            });
            if fault.is_some() {
                return false;
            }
            if inner.active_trajectory.is_none() {
                hold += 1;
                if hold >= 150 {
                    return true;
                }
            }
        }
        panic!("{name}: motion did not finish");
    };
    if phase(&mut inner, "home_a", A) {
        'outer: for rep in 0..3 {
            for (name, tgt) in [("AB", B), ("BA", A)] {
                if !phase(&mut inner, &format!("move{rep}{name}"), tgt) {
                    break 'outer;
                }
            }
        }
    }
    let withdrawals = inner.tracking.withdrawal_ticks;
    (cfg, samples, withdrawals)
}

/// Peaks of the issued output over a whole run for joint `j`: |v_out|, |a_out| (rad/s,
/// rad/s^2, from consecutive issued frames and the tick periods), |lead| = |q_out - q_d| and
/// |delta lead| per tick (mrad).
fn b601_issued_peaks(samples: &[AbSample], j: usize) -> (f64, f64, f64, f64) {
    let (mut v_pk, mut a_pk, mut l_pk, mut dl_pk) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    let (mut v_prev, mut l_prev) = (0.0_f64, 0.0_f64);
    for w in samples.windows(2) {
        let (p, c) = (&w[0], &w[1]);
        let v = f64::from(c.q_out[j] - p.q_out[j]) / c.dt;
        let lead = f64::from(c.q_out[j] - c.q_d[j]);
        v_pk = v_pk.max(v.abs());
        a_pk = a_pk.max(((v - v_prev) / c.dt).abs());
        l_pk = l_pk.max(lead.abs());
        dl_pk = dl_pk.max((lead - l_prev).abs());
        v_prev = v;
        l_prev = lead;
    }
    (v_pk, a_pk, l_pk * 1000.0, dl_pk * 1000.0)
}

/// Per-joint A/B statistics over the A <-> B moves (mrad): moving RMS and peak of q_m - q_d
/// while the reference moves, endpoint error 1 s after each reference stop, moves completed.
#[derive(Debug)]
struct AbStats {
    rms: f64,
    peak: f64,
    end_max: f64,
    ends: Vec<f64>,
    moves: usize,
    faults: Vec<String>,
}

fn b601_ab_stats(samples: &[AbSample], j: usize) -> AbStats {
    let is_move = |s: &&AbSample| s.phase.starts_with("move");
    let err: Vec<f64> = samples
        .iter()
        .filter(is_move)
        .filter(|s| s.v_d[j].abs() > 1e-6)
        .map(|s| f64::from(s.q_m[j] - s.q_d[j]) * 1000.0)
        .collect();
    let rms = (err.iter().map(|e| e * e).sum::<f64>() / err.len().max(1) as f64).sqrt();
    let peak = err.iter().fold(0.0_f64, |a, e| a.max(e.abs()));
    let mut names: Vec<&str> = samples.iter().filter(is_move).map(|s| s.phase.as_str()).collect();
    names.dedup();
    let mut ends = Vec::new();
    let mut moves = 0;
    for name in &names {
        let ph: Vec<&AbSample> = samples.iter().filter(|s| s.phase == *name).collect();
        if let Some(stop) = ph.iter().rposition(|s| s.v_d[j] != 0.0) {
            if let Some(s) = ph.get(stop + 51) {
                moves += 1;
                ends.push((f64::from(s.q_m[j] - s.q_d[j]) * 10_000.0).round() / 10.0);
            }
        }
    }
    let end_max = ends.iter().fold(0.0_f64, |a, e| a.max(e.abs()));
    let faults = samples.iter().filter_map(|s| s.fault.clone()).collect();
    AbStats { rms, peak, end_max, ends, moves, faults }
}

/// Motion caps of a joint-space move at `speed_scale` (`SupervisorInner::joint_goal_limits`).
fn b601_speed_scale_limits(inner: &SupervisorInner, speed_scale: f32) -> Vec<armd::model::JointLimit> {
    let g = inner.config.gripper_index();
    let mut l = inner.planning_limits();
    for (i, x) in l.iter_mut().enumerate() {
        if Some(i) != g {
            x.max_velocity *= speed_scale;
        }
    }
    l
}

/// Acceptance and reusable pre-enable check: the incident's joint-space A <-> B sequence on the
/// lag plant, tracking off vs on. On: no fault, all six moves, every lead joint's moving RMS
/// error at least 30% lower than off (`$REBOT_TRACKING_MIN_RMS_REDUCTION_PCT`), no higher peak
/// or endpoint error, peak |v_out| at most 1.5 x the peak with tracking off, peak |lead| within
/// max_lead (`$REBOT_TRACKING_MAX_LEAD` overrides it for every lead joint), and every issued frame
/// within the output contract (|v_out| <= min(v_phys, v_cap + lag a_cap), |a_out| <= a_phys,
/// |lead| <= max_lead, |delta lead| <= lag a_cap dt). Tick periods jitter 18..26 ms.
#[test]
fn tracking_lead_b601_joint_move_ab() {
    let dts = [0.020, 0.018, 0.022, 0.020, 0.026, 0.019];
    let (_, off, wd_off) = b601_ab_run(false, &dts);
    let (cfg, on, wd_on) = b601_ab_run(true, &dts);
    let min_red: f64 = std::env::var("REBOT_TRACKING_MIN_RMS_REDUCTION_PCT")
        .ok()
        .filter(|v| !v.trim().is_empty())
        .map_or(30.0, |v| v.trim().parse().expect("REBOT_TRACKING_MIN_RMS_REDUCTION_PCT"));
    let jt = cfg.joint_tracking.clone().unwrap();
    let arm = cfg.arm_joint_indices();
    let lead_joints: Vec<usize> = arm
        .iter()
        .enumerate()
        .filter(|(k, _)| jt.joints[*k].strategy == TrackingStrategy::PositionLead && jt.joints[*k].lag_s > 0.0)
        .map(|(_, &j)| j)
        .collect();
    assert!(!lead_joints.is_empty(), "profile has no position_lead joint with lag_s > 0");
    eprintln!("tracking A/B (mrad; moving RMS / peak of q_m - q_d, error 1 s after each stop):");
    let mut failures = Vec::new();
    for &j in &lead_joints {
        let (s_off, s_on) = (b601_ab_stats(&off, j), b601_ab_stats(&on, j));
        let red = (1.0 - s_on.rms / s_off.rms) * 100.0;
        eprintln!(
            "  J{} off: rms {:.1} peak {:.1} ends {:?} moves {} faults {}",
            j + 1, s_off.rms, s_off.peak, s_off.ends, s_off.moves, s_off.faults.len()
        );
        eprintln!(
            "  J{} on : rms {:.1} peak {:.1} ends {:?} moves {} faults {:?} | RMS -{red:.1}%",
            j + 1, s_on.rms, s_on.peak, s_on.ends, s_on.moves, s_on.faults.first()
        );
        if !s_off.faults.is_empty() { failures.push(format!("J{}: tracking off faulted: {:?}", j + 1, s_off.faults.first())); }
        if !s_on.faults.is_empty() { failures.push(format!("J{}: tracking on faulted: {:?}", j + 1, s_on.faults.first())); }
        if (s_off.moves, s_on.moves) != (6, 6) { failures.push(format!("J{}: moves off {} on {} (need 6)", j + 1, s_off.moves, s_on.moves)); }
        if red < min_red { failures.push(format!("J{}: moving RMS reduction {red:.1}% < {min_red}%", j + 1)); }
        if s_on.peak > s_off.peak + 1e-6 { failures.push(format!("J{}: peak error grew {:.1} -> {:.1}", j + 1, s_off.peak, s_on.peak)); }
        if s_on.end_max > s_off.end_max + 0.5 { failures.push(format!("J{}: endpoint error grew {:.1} -> {:.1}", j + 1, s_off.end_max, s_on.end_max)); }
    }
    eprintln!("issued output peaks (|v_out| rad/s, |a_out| rad/s^2, |lead| mrad, |delta lead| mrad/tick); withdrawal ticks off {wd_off} on {wd_on}:");
    for (k, &j) in arm.iter().enumerate() {
        let max_lead_mrad = f64::from(jt.joints[k].max_lead_rad) * 1000.0;
        let p_off = b601_issued_peaks(&off, j);
        let p_on = b601_issued_peaks(&on, j);
        for (tag, p) in [("off", p_off), ("on ", p_on)] {
            eprintln!(
                "  J{} {tag}: v_out {:.4}  a_out {:.3}  lead {:.2}  dlead {:.3}{}",
                j + 1, p.0, p.1, p.2, p.3,
                if lead_joints.contains(&j) && tag == "on " { format!("  (max_lead {max_lead_mrad:.1})") } else { String::new() }
            );
        }
        if p_on.0 > 1.5 * p_off.0 + 1e-6 {
            failures.push(format!("J{}: peak |v_out| on {:.4} > 1.5 x off {:.4}", j + 1, p_on.0, p_off.0));
        }
        if p_on.2 > max_lead_mrad + 1e-2 && lead_joints.contains(&j) {
            failures.push(format!("J{}: peak |lead| {:.3} mrad > max_lead {max_lead_mrad:.3}", j + 1, p_on.2));
        }
    }
    assert!(failures.is_empty(), "tracking A/B check failed:\n  {}", failures.join("\n  "));
    // Output contract on every issued frame (arm joints).
    let caps = {
        let probe = b601_ab_profile(true);
        b601_speed_scale_limits(&SupervisorInner::new(probe), 0.3)
    };
    for (k, &j) in arm.iter().enumerate() {
        let jc = &jt.joints[k];
        let lag = if jc.strategy == TrackingStrategy::PositionLead { f64::from(jc.lag_s) } else { 0.0 };
        let (v_cap, a_cap) = (f64::from(caps[j].max_velocity), f64::from(caps[j].max_acceleration));
        let (v_phys, a_phys) = (f64::from(cfg.limits[j].max_velocity), f64::from(cfg.limits[j].max_acceleration));
        let v_lim = if lag > 0.0 { v_phys.min(v_cap + lag * a_cap) } else { v_cap };
        let a_lim = if lag > 0.0 { a_phys } else { a_cap };
        let mut v_prev = 0.0_f64;
        let mut lead_prev = 0.0_f64;
        for w in on.windows(2) {
            let (p, c) = (&w[0], &w[1]);
            let v = f64::from(c.q_out[j] - p.q_out[j]) / c.dt;
            let lead = f64::from(c.q_out[j] - c.q_d[j]);
            assert!(v.abs() <= v_lim + 1e-3, "J{} issued v {v:.4} > {v_lim:.4} ({})", j + 1, c.phase);
            assert!(((v - v_prev) / c.dt).abs() <= a_lim + 0.05, "J{} issued a {:.3} > {a_lim} ({})", j + 1, (v - v_prev) / c.dt, c.phase);
            assert!(lead.abs() <= f64::from(jc.max_lead_rad) + 1e-5, "J{} lead {lead:.5} ({})", j + 1, c.phase);
            if lag > 0.0 {
                assert!((lead - lead_prev).abs() <= lag * a_cap * c.dt + 1e-5, "J{} lead step {:.5}", j + 1, lead - lead_prev);
            }
            v_prev = v;
            lead_prev = lead;
        }
    }
}

/// Regression of the incident's fault path, at the evaluator: tick 11 of the first A -> B move
/// (B601-DM kit profile, J1 lead 0.68 s / 0.03 rad, speed_scale 0.3 -> J1 cap 0.135 rad/s).
/// Phase 1 validated the issued output (nominal 0.0228 rad/s + lead growth 0.68 * a_d) against
/// the NOMINAL cap: full lead gave 0.1356 rad/s > 0.135, multipliers 1/2..0 dropped the 13.2 mrad
/// lead in one tick (down to -0.639 rad/s) and the JOINT_LIMIT fault latched. Now the full
/// lead passes (issued speed above the nominal cap, within min(v_phys, v_cap + lag a_cap)), and
/// when the lead candidate fails (here: a keep-out on its chord) the lead is withdrawn at the
/// shaped rate instead of in one tick; only a nominal violation is rejected.
#[test]
fn tracking_lead_incident_2026_11_22_regression() {
    let mut cfg = b601_ab_profile(true);
    let q0 = cfg.home_positions.clone();
    cfg.workspace = None;
    let (mut inner, _drv) = rig_at(cfg.clone(), &q0, vec![0.0; q0.len()]);
    let limits = b601_speed_scale_limits(&inner, 0.3);
    assert!((limits[0].max_velocity - 0.135).abs() < 1e-6, "J1 cap {}", limits[0].max_velocity);
    let jt = inner.config.joint_tracking.clone().unwrap();
    // State after tick 10 of the reproduction (measured from b601 run): nominal q_d, issued
    // q_d + 13.2 mrad, issued velocity 0.130 rad/s.
    let (qd_prev, vd_prev, issued_prev, v_issued) = (0.30516776_f32, 0.01941255_f32, 0.3183683_f32, 0.13038_f32);
    let (qd, vd) = (0.30558_f32, 0.02279_f32);
    let mut issued = q0.clone();
    issued[0] = issued_prev;
    let mut v_out = vec![0.0_f32; q0.len()];
    v_out[0] = v_issued;
    let mut nominal = q0.clone();
    nominal[0] = qd_prev;
    let mut v_nom = vec![0.0_f32; q0.len()];
    v_nom[0] = vd_prev + 0.0;
    inner.tracking.record_issued(issued.clone(), v_out.clone());
    inner.tracking.last_nominal = Some((nominal.clone(), {
        let mut v = v_nom.clone();
        v[0] = ((f64::from(qd_prev) - 0.30481303) / DT) as f32;
        v
    }));
    inner.commanded_positions[0] = qd;
    inner.commanded_velocities[0] = vd;
    inner.measured_positions[0] = 0.3053666;
    let out = inner.compute_position_lead_output_with_limits(DT, &jt, &limits).expect("incident tick must pass");
    let v = f64::from(out.positions[0] - issued_prev) / DT;
    let lead = out.positions[0] - qd;
    eprintln!("incident tick: m={} lead={lead:.5} v_out={v:.4} (nominal cap 0.135)", out.multiplier);
    // Phase 1 arithmetic of this tick: full lead lag * v_d gave 0.1356 rad/s > 0.135 (rejected),
    // the zero-lead candidate -0.639 rad/s (rejected) -> fault.
    let phase1_full = (f64::from(qd) + 0.68 * f64::from(vd) - f64::from(issued_prev)) / DT;
    let phase1_zero = f64::from(qd - issued_prev) / DT;
    assert!(phase1_full > 0.135 && phase1_zero < -0.6, "{phase1_full} {phase1_zero}");
    assert_eq!(out.multiplier, 1.0);
    assert!(v > 0.0 && v <= 2.0, "issued {v} within the physical bound");
    assert!((lead - 0.68 * vd).abs() < 2e-3, "lead {lead} must stay near lag * v_d = {}", 0.68 * vd);

    // The lead candidate's chord enters a keep-out box: withdrawal at the shaped rate, not
    // a one-tick drop (Phase 1: -0.639 rad/s, fault).
    let ws_cfg = b601_ab_profile(true);
    let mut q_lead = q0.clone();
    q_lead[0] = qd + lead;
    let p_lead = ws_cfg.arm_model.fk_f32(&q_lead).unwrap().p;
    let mut ws = ws_cfg.workspace.clone().expect("kit profile workspace").keepout_only();
    ws.keepout_boxes.push(KeepoutBox {
        name: "lead_tip".into(),
        min_m: [p_lead[0] as f32 - 0.0005, p_lead[1] as f32 - 0.0005, p_lead[2] as f32 - 0.0005],
        max_m: [p_lead[0] as f32 + 0.0005, p_lead[1] as f32 + 0.0005, p_lead[2] as f32 + 0.0005],
    });
    inner.config.workspace = Some(ws);
    inner.workspace_revision += 1;
    let out = inner.compute_position_lead_output_with_limits(DT, &jt, &limits).expect("withdrawal must pass");
    let v = f64::from(out.positions[0] - issued_prev) / DT;
    let a = (v - f64::from(v_issued)) / DT;
    eprintln!("withdrawal tick: m={} lead={:.5} v_out={v:.4} a_out={a:.3}", out.multiplier, out.positions[0] - qd);
    assert_eq!(out.multiplier, 0.0);
    assert!(a.abs() <= 5.0 + 1e-3 && v.abs() <= 2.0, "withdrawal v {v:.4} a {a:.3} must stay within the profile limits");
    assert!((out.positions[0] - qd) > 0.010, "lead must not drop in one tick");

    // A nominal violation is still rejected (motion caps bound the nominal reference).
    inner.config.workspace = None;
    inner.commanded_positions[0] = qd_prev + (0.14 * DT) as f32;
    let err = inner.compute_position_lead_output_with_limits(DT, &jt, &limits).expect_err("nominal 0.14 > 0.135");
    assert!(format!("{err:?}").contains("nominal velocity"), "{err:?}");
}
