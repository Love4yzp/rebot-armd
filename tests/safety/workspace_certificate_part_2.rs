
/// G1: Codex's cancelling-contribution execution-rounding construction (two joints with opposite
/// clearance contributions whose smooth derivative is tiny positive `< 2 * L_slot * sum(|e_j|)` so
/// different f32 rounding step orderings can momentarily deepen clearance). Both Case 2 (boundary
/// crossing) and Case 3a (tight tolerance margin) MUST be refused or subdivided rather than proved
/// in a single cell via an unpadded monotonicity shortcut.
#[test]
fn g1_cancelling_two_joint_execution_rounding_refused_or_subdivided() {
    use armd::chain::{
        ChainJointSpec, ChainSpec, EvalBufs, KinematicChain, ReturnWitnessKind, RtCertBudget,
        WorkspaceEvaluator, WorkspaceFailureKindRt,
    };
    use armd::model::{CameraMount, WorkspacePolicy};

    let urdf = r#"<robot name="g1_2dof">
        <link name="base_link"/>
        <link name="link_1"/>
        <link name="link_2"/>
        <joint name="j1" type="revolute">
            <parent link="base_link"/><child link="link_1"/>
            <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
            <limit lower="-3.14" upper="3.14" effort="10" velocity="3"/>
        </joint>
        <joint name="j2" type="revolute">
            <parent link="link_1"/><child link="link_2"/>
            <origin xyz="0.5 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
            <limit lower="-3.14" upper="3.14" effort="10" velocity="3"/>
        </joint>
    </robot>"#;
    let spec = ChainSpec {
        base_link: "base_link".into(),
        tip_link: "link_2".into(),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: vec![
            ChainJointSpec { urdf_joint: "j1".into(), sign: 1.0, offset_rad: 0.0 },
            ChainJointSpec { urdf_joint: "j2".into(), sign: 1.0, offset_rad: 0.0 },
        ],
    };
    let model = ArmModel::Chain(std::sync::Arc::new(
        KinematicChain::from_urdf_str(urdf, &spec).expect("valid 2-DOF URDF"),
    ));
    let tip_local = [0.5_f64, 0.0, 0.0];
    let q_a: [f32; 2] = [2.0, -2.0];
    // At q_a = [2.0, -2.0], tip y = 0.5*sin(q1) + 0.5*sin(q1+q2).
    // dy/dq1 = 0.5*cos(2.0) + 0.5*cos(0.0) ≈ +0.29192658, dy/dq2 = +0.5*cos(0.0) = +0.5.
    // Pick dq1 = +1e-5 rad (42 ULPs at 2.0) and opposite dq2 so smooth dy ≈ +8e-8 m > 0, which is
    // strictly positive yet smaller than `2 * exec_end_pad ≈ 3.6e-7 m`!
    let dq1 = 1.0e-5_f64;
    let dy_dq1 = 0.5 * (2.0_f64).cos() + 0.5;
    let dq2 = -(dy_dq1 * dq1 - 8.0e-8) / 0.5;
    let q_b: [f32; 2] = [(2.0_f64 + dq1) as f32, (-2.0_f64 + dq2) as f32];
    let y_a = model.fk_f32(&q_a).unwrap().transform_point(&tip_local)[1];
    let y_b = model.fk_f32(&q_b).unwrap().transform_point(&tip_local)[1];
    let dy = y_b - y_a;
    assert!(
        dy > 1.0e-8 && dy < 2.0e-7,
        "G1 setup requires tiny positive smooth dy in (1e-8, 2e-7), got dy={dy:e}"
    );
    let cam = CameraMount::default();

    // Case 2 (boundary crossing): d_a slightly > WORKSPACE_EPS, d_b slightly < WORKSPACE_EPS.
    {
        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, (y_a + WORKSPACE_EPS + 0.3 * dy) as f32, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: vec![[0.5, 0.0, 0.0]],
            keepout_boxes: Vec::new(),
            link_capsules: Vec::new(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
        let mut c0 = eval.alloc_buf();
        eval.eval_into(&q_a, &mut c0, "g1_case2").unwrap();
        let mut md = eval.init_min_depths(&c0);
        let mut bud = RtCertBudget::default_rt();
        let res = eval.certify_linear_step_rt(
            &q_a, &q_b, 0, c0.as_slice(), md.as_mut_slice(), &mut bud, "g1_case2", &mut bufs,
        );
        eval.recycle(&mut bufs);
        assert!(
            res.is_err(),
            "G1 Case 2: cancelling two-joint step with smooth gain {dy:e} < execution rounding pad MUST NOT be proved (cells_used={})",
            bud.cells_used
        );
        assert!(
            matches!(
                res.unwrap_err().kind,
                WorkspaceFailureKindRt::ReturnCertificate { witness, .. }
                    if witness.kind == ReturnWitnessKind::ReturnUnverified
            ),
            "G1 Case 2: expected ReturnUnverified after subdivision"
        );
    }

    // Case 3a (tight intruding margin): d_a within 2e-8 m of m_in + WORKSPACE_EPS so unpadded
    // monotonicity shortcut concludes in 1 cell even though execution rounding exceeds the margin!
    {
        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, (y_a + 0.005) as f32, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: vec![[0.5, 0.0, 0.0]],
            keepout_boxes: Vec::new(),
            link_capsules: Vec::new(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
        let mut c0 = eval.alloc_buf();
        eval.eval_into(&q_a, &mut c0, "g1_case3a").unwrap();
        let mut md = eval.init_min_depths(&c0);
        // Tighten the tip's box_min_y slot (geom 1, slot 2 = base 7 + 1 + 1 = 9) to `d_a - slot_tol + 2e-8`.
        let tip_y_slot = eval.slots_per_geom + 2;
        let d_a = (-c0.as_slice()[tip_y_slot]).max(0.0);
        assert!(d_a > 0.004, "tip must be intruding box_min_y: d_a={d_a}");
        md.as_mut_slice()[tip_y_slot] = d_a - eval.slot_escape_tol(tip_y_slot) + 2.0e-8;
        let mut bud = RtCertBudget::default_rt();
        let res = eval.certify_linear_step_rt(
            &q_a, &q_b, 0, c0.as_slice(), md.as_mut_slice(), &mut bud, "g1_case3a", &mut bufs,
        );
        eval.recycle(&mut bufs);
        assert!(
            res.is_err(),
            "G1 Case 3a: cancelling two-joint step within 2e-8 m of allow_in MUST NOT be proved via unpadded monotonicity shortcut (cells_used={})",
            bud.cells_used
        );
    }
}

/// G3: Single release-boundary `RtCertBudget` shared through admission/install + streams + output,
/// with a dedicated reserved fallback slice so lead candidates cannot starve braking fallback.
#[test]
fn g3_release_cert_budget_shared_with_install_and_reserved_fallback_slice() {
    let q0 = INSPECT;
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q0).unwrap().p;

    // Build a 256-slot workspace (`16 end points × (7 box/floor + 9 keepout)`).
    let make_256_cfg = |q_step_end: [f32; 7]| {
        let mut cfg = base_cfg();
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints {
            j.strategy = TrackingStrategy::Position;
        }
        jt.joints[0].strategy = TrackingStrategy::PositionLead;
        jt.joints[0].lag_s = 0.68;
        jt.joints[0].max_lead_rad = 0.03;
        jt.joints[1].strategy = TrackingStrategy::PositionLead;
        jt.joints[1].lag_s = 0.68;
        jt.joints[1].max_lead_rad = 0.03;
        cfg.joint_tracking = Some(jt);
        let ws = cfg.workspace.as_mut().unwrap();
        ws.max_reach_m = None;
        ws.link_capsules.clear();
        ws.self_collision_enabled = false;
        ws.self_collision_pairs.clear();
        ws.check_points_end_m = (1..=15).map(|i| [i as f32 * 0.001, 0.0, 0.0]).collect();
        let q_mid: [f32; 7] = std::array::from_fn(|i| 0.5 * (q0[i] + q_step_end[i]));
        let p_mid = ArmModel::REBOT_DEV_ARM.fk_f32(&q_mid).unwrap().p;
        let p_step = ArmModel::REBOT_DEV_ARM.fk_f32(&q_step_end).unwrap().p;
        let (dx, dy) = (p_step[0] - p0[0], p_step[1] - p0[1]);
        let x_lo = if dx > 0.0 { p0[0] - 0.15 } else { p_mid[0] };
        let x_hi = if dx > 0.0 { p_mid[0] } else { p0[0] + 0.15 };
        let y_lo = if dy > 0.0 { p0[1] - 0.15 } else { p_mid[1] };
        let y_hi = if dy > 0.0 { p_mid[1] } else { p0[1] + 0.15 };
        ws.floor_z_m = -2.0;
        ws.keepout_boxes.clear();
        ws.keepout_boxes.push(KeepoutBox {
            name: "g3_corner".into(),
            min_m: [x_lo as f32, y_lo as f32, (p0[2] - 0.20) as f32],
            max_m: [x_hi as f32, y_hi as f32, (p0[2] + 0.20) as f32],
        });
        for bi in 1..9 {
            let b = 2.0 + bi as f32 * 0.15;
            ws.keepout_boxes.push(KeepoutBox {
                name: format!("g3_far_{bi}"),
                min_m: [b, b, b],
                max_m: [b + 0.05, b + 0.05, b + 0.05],
            });
        }
        cfg
    };

    // (3a) Install bridge check (`install_jog_at` with distinct live measured bridge) draws from
    // the shared release budget (`last_tick_cert_cells == 1 <= bridge_cells(256)`).
    {
        let mut q_goal = q0;
        q_goal[0] += 0.04;
        let mut cfg = make_256_cfg(q_goal);
        // Move box 0 far away so off-thread prepare certifies cleanly and RT runs the 256-slot live bridge.
        cfg.workspace.as_mut().unwrap().keepout_boxes[0] = KeepoutBox {
            name: "g3_far_0".into(),
            min_m: [2.0, 2.0, 2.0],
            max_m: [2.05, 2.05, 2.05],
        };
        let mut inner = SupervisorInner::new(cfg.clone());
        inner.lease_enabled = false;
        inner.rt_executor_owned = true;
        let s0 = inner.current_admission_stamp();
        inner.check_admission(s0).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.commanded_positions = q0.to_vec();
        inner.measured_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
        inner.prewarm_rt_buffers();
        let _ = inner.tick(0.02);

        let msnap = MotionPlanSnapshot::from_supervisor(&inner);
        let plan = prepare_motion(&msnap, &MotionRequest::jog(q_goal.to_vec(), Some(0.4), None))
            .expect("off-thread prepare");
        // Small live measured offset triggers 1-cell live bridge verification on RT.
        inner.measured_positions[0] += 2e-4;
        let s1 = inner.current_admission_stamp();
        let boot = inner.boot_id();
        let _ = install_jog_at(&mut inner, s1, &plan.slot, plan.heap_traj, None, false, boot, Instant::now());
        assert!(
            inner.tracking.last_tick_cert_cells > 0 && inner.tracking.last_tick_cert_cells <= 1,
            "G3(a): 256-slot install bridge must charge shared release budget (<= 1 cell, got {})",
            inner.tracking.last_tick_cert_cells
        );
    }
}

/// G3(b): Lead candidates exhausting the primary release budget MUST NOT starve same-tick braking fallback.
#[test]
fn g3b_fallback_reserved_slice_not_starved_by_lead_candidates() {
    let q0 = INSPECT;
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q0).unwrap().p;
    let mut q_probe = q0;
    q_probe[1] += 0.02;
    let down_sign = if ArmModel::REBOT_DEV_ARM.fk_f32(&q_probe).unwrap().p[2] < p0[2] { 1.0f32 } else { -1.0f32 };
    let make_256_cfg = |q_step_end: [f32; 7]| {
        let mut cfg = base_cfg();
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints { j.strategy = TrackingStrategy::Position; }
        jt.joints[0].strategy = TrackingStrategy::PositionLead;
        jt.joints[0].lag_s = 0.68;
        jt.joints[0].max_lead_rad = 0.03;
        jt.joints[1].strategy = TrackingStrategy::PositionLead;
        jt.joints[1].lag_s = 0.68;
        jt.joints[1].max_lead_rad = 0.03;
        cfg.joint_tracking = Some(jt);
        let ws = cfg.workspace.as_mut().unwrap();
        ws.max_reach_m = None;
        ws.link_capsules.clear();
        ws.self_collision_enabled = false;
        ws.self_collision_pairs.clear();
        ws.check_points_end_m = (1..=15).map(|i| [i as f32 * 0.001, 0.0, 0.0]).collect();
        let q_mid: [f32; 7] = std::array::from_fn(|i| 0.5 * (q0[i] + q_step_end[i]));
        let p_mid = ArmModel::REBOT_DEV_ARM.fk_f32(&q_mid).unwrap().p;
        let p_step = ArmModel::REBOT_DEV_ARM.fk_f32(&q_step_end).unwrap().p;
        let (dx, dy) = (p_step[0] - p0[0], p_step[1] - p0[1]);
        let x_lo = if dx > 0.0 { p0[0] - 0.15 } else { p_mid[0] };
        let x_hi = if dx > 0.0 { p_mid[0] } else { p0[0] + 0.15 };
        let y_lo = if dy > 0.0 { p0[1] - 0.15 } else { p_mid[1] };
        let y_hi = if dy > 0.0 { p_mid[1] } else { p0[1] + 0.15 };
        ws.floor_z_m = -2.0;
        ws.keepout_boxes.clear();
        ws.keepout_boxes.push(KeepoutBox {
            name: "g3_corner".into(),
            min_m: [x_lo as f32, y_lo as f32, (p0[2] - 0.20) as f32],
            max_m: [x_hi as f32, y_hi as f32, (p0[2] + 0.20) as f32],
        });
        for bi in 1..9 {
            let b = 2.0 + bi as f32 * 0.15;
            ws.keepout_boxes.push(KeepoutBox {
                name: format!("g3_far_{bi}"),
                min_m: [b, b, b],
                max_m: [b + 0.05, b + 0.05, b + 0.05],
            });
        }
        cfg
    };

    // (3b) Braking fallback CANNOT be starved when lead candidates exhaust the primary release budget:
    // On one tick in a 256-slot workspace, lead candidate 0 hits the keepout corner (8 unresolved cells),
    // lead candidate 1 hits the same corner (exhausting remaining 2 cells -> primary remaining_work=0),
    // and same-tick braking fallback holds q0 (valid 1-cell proof in reserved fallback slice) -> MUST
    // emit a braking frame instead of starving into ServoNoBrake!
    {
        // Pick nominal velocity `v_nom` below `max_acceleration * dt` so:
        // - `q_cand0` (with tiny lag_s) and `q_cand1` (zero lead = q_nom_next) BOTH advance across
        //   `g3_corner` and exhaust the 10-cell primary budget (8 + 2 = 10 cells -> 0 remaining work),
        // - Same-tick braking fallback (`brake_only`) decelerates `v_nom -> 0` in 1 tick (`q_c == q0`,
        //   valid stationary 1-cell proof in the reserved fallback slice)!
        let mut v_nom = vec![0.0f32; 7];
        v_nom[0] = 0.40;
        v_nom[1] = -down_sign * 0.30;
        let mut q_nom_next = q0;
        q_nom_next[0] += v_nom[0] * 0.02;
        q_nom_next[1] += v_nom[1] * 0.02;
        let mut q_traj_end = q0;
        q_traj_end[0] += v_nom[0] * 0.2;
        q_traj_end[1] += v_nom[1] * 0.2;
        let mut cfg = make_256_cfg(q_nom_next);
        cfg.limits[0].max_acceleration = 25.0;
        cfg.limits[1].max_acceleration = 25.0;
        if let Some(jt) = cfg.joint_tracking.as_mut() {
            jt.joints[0].lag_s = 0.005;
            jt.joints[1].lag_s = 0.005;
        }
        let drv = MovingParkTestDriver::new(&q0, &[0.0; 7]);
        let written = drv.written.clone();
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        let s = inner.current_admission_stamp();
        inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.measured_positions = q0.to_vec();
        inner.commanded_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
        inner.commanded_velocities = v_nom.clone();
        let traj = armd::trajectory::TrajectoryPlanner::plan(
            &q0, &v_nom, &q_traj_end, &v_nom, Some(0.2), &cfg.limits,
        )
        .expect("constant-velocity trajectory");
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        inner.tracking.record_issued(q0.to_vec(), v_nom);

        let obs = inner.tick(0.02);
        assert!(
            matches!(obs.safety_state, SafetyState::Fault(_)),
            "G3(b): unverified lead step must reject and enter braking fallback: {:?}",
            obs.safety_state
        );
        assert_ne!(
            obs.fault.as_ref().map(|f| f.code),
            Some(FaultCode::ServoNoBrake),
            "G3(b): fallback MUST NOT be starved into ServoNoBrake when primary budget is exhausted by lead: {:?}",
            obs.fault
        );
        assert!(
            !written.lock().unwrap().is_empty(),
            "G3(b): reserved fallback slice MUST allow valid braking frame even after lead exhausts primary budget"
        );
    }
}

/// G4: Minors:
/// (a) FK after charge everywhere (`verify_live_bridge_for_certificate_rt` and `sweep_linear_step_rt`
///     with exhausted budget fail closed BEFORE evaluating FK).
#[test]
fn g4_fk_after_charge_and_ramp_out_not_faulted_by_legacy_sweep() {
    use armd::chain::{
        BridgeVerifyErr, CertCurveKind, EvalBufs, RtCertBudget, WorkspaceEvaluator,
        WorkspaceFailureKindRt,
    };
    use armd::trajectory::TrajectoryPlanner;

    let q0 = INSPECT;
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q0).unwrap().p;
    let mut q_probe = q0;
    q_probe[1] += 0.02;
    let down_sign = if ArmModel::REBOT_DEV_ARM.fk_f32(&q_probe).unwrap().p[2] < p0[2] { 1.0f32 } else { -1.0f32 };

    // (4a) FK after charge in `verify_live_bridge_for_certificate_rt` and `sweep_linear_step_rt` (V3).
    {
        let mut cfg = base_cfg();
        let ws = cfg.workspace.as_mut().unwrap();
        ws.floor_z_m = (p0[2] + 0.005) as f32;
        ws.keepout_boxes.clear();
        ws.link_capsules.clear();
        ws.self_collision_enabled = false;
        ws.self_collision_pairs.clear();
        let mut q_up = q0;
        q_up[1] -= down_sign * 0.03;
        let mut q_deeper = q0;
        q_deeper[1] += down_sign * 0.03;
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
        let eval = WorkspaceEvaluator::new_with_tcp_in(
            &cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset, &mut bufs,
        );
        let zeros = [0.0f32; 7];
        let traj_ok = TrajectoryPlanner::plan(&q0, &zeros, &q_up, &zeros, Some(0.4), &cfg.limits).unwrap();
        let cert = eval.certify_quintic_from_measured(Some(&q0), &traj_ok, 1, 1, "g4").unwrap();
        eval.recycle(&mut bufs);
        EvalBufs::reset_rt_eval_counts();

        let eval = WorkspaceEvaluator::new_with_tcp_in(
            &cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset, &mut bufs,
        );
        // With 0 remaining budget and a distinct live bridge (`q_drifted != q0`), even a violating
        // endpoint `q_deeper` must return PlanStale BEFORE FK!
        let mut q_drifted = q0;
        q_drifted[0] += 0.005;
        let mut b0 = RtCertBudget::new(0);
        let bridge_res = eval.verify_live_bridge_for_certificate_rt(
            &cert, CertCurveKind::Quintic, &q_drifted, &q0, &q_deeper, 1, 1, 7, &mut b0, "g4", &mut bufs,
        );
        assert_eq!(
            bridge_res,
            Err(BridgeVerifyErr::PlanStale),
            "G4: verify_live_bridge_for_certificate_rt with 0 budget and distinct bridge must fail closed PlanStale BEFORE endpoint FK, got {bridge_res:?}"
        );
        assert_eq!(b0.cells_used, 0);

        // V3: With 0 remaining sweep budget, `sweep_linear_step_bufs_rt` fails closed with
        // BudgetExceeded BEFORE evaluating a non-finite endpoint `q_nan` (0 FK calls!).
        let mut q_nan = q0;
        q_nan[0] = f32::NAN;
        let c0 = vec![0.1f64; eval.total_slots];
        let mut md = vec![0.0f64; eval.total_slots];
        let mut zero_sweep = 0usize;
        let sw_res = eval.sweep_linear_step_bufs_rt(&q0, &q_nan, &c0, &mut md, &mut zero_sweep, armd::chain::RtWorkspaceCaps::default().parity_sweep_fks, "g4", &mut bufs);
        assert!(
            matches!(sw_res, Err(ref f) if matches!(f.kind, WorkspaceFailureKindRt::BudgetExceeded { .. })),
            "V3/G4: sweep_linear_step_rt with 0 budget must fail closed BudgetExceeded BEFORE endpoint FK, got {sw_res:?}"
        );
        eval.recycle(&mut bufs);
        assert_eq!(EvalBufs::rt_fk_eval_count(), 0, "V3/G4: zero FK evaluations allowed when budgets are 0");
    }
}

/// G4(b): Ramp-out uses the shared RT sweep with the certificate shortcut disabled.
#[test]
fn g4b_ramp_out_uses_legacy_sweep_with_certificate_shortcut_disabled() {
    let q0 = INSPECT;
    // Pure J1 keeps height constant below the floor. The legacy bound exhausts its parity pool.
    {
        let mut cfg = base_cfg();
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        jt.joints[0].strategy = TrackingStrategy::PositionLead;
        jt.joints[0].lag_s = 0.68;
        jt.joints[0].max_lead_rad = 0.03;
        cfg.joint_tracking = Some(jt);
        let ws = cfg.workspace.as_mut().unwrap();
        ws.floor_z_m = 5.0; // every link is below floor_z; pure J1 keeps Z strictly constant!
        let drv = MovingParkTestDriver::new(&q0, &[0.0; 7]);
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        let s = inner.current_admission_stamp();
        inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.measured_positions = q0.to_vec();
        inner.commanded_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
        // Residual J1 lead (`0.05 rad`) with zero velocity and no active trajectory -> enters
        // `compute_lead_ramp_out_inline` (`ramp_out_handover == true`, `keepout_only == false`).
        let mut prev = q0.to_vec();
        prev[0] = q0[0] + 0.05;
        inner.tracking.record_issued(prev, vec![0.0; 7]);

        inner.begin_release_cert_budget();
        let obs = inner.tick(0.02);
        inner.end_release_cert_budget();
        assert!(matches!(obs.safety_state, SafetyState::Fault(_)));
        let fault = obs.fault.expect("legacy ramp-out rejection");
        assert_eq!(fault.code, FaultCode::Other);
        assert_eq!(fault.message, "Joint tracking output rejected: sweep_budget (tracking_ramp_out)");
        assert_eq!(inner.release_cert_cells_used(), 0);
        let caps = inner.rt_workspace_caps();
        assert_eq!(inner.tracking.last_tick_sweep_evals, caps.parity_sweep_fks + caps.fallback_sweep_fks);
    }
}

/// J3: Non-latching Park workspace hold is REMOVED — even when measured stationary and blocked by
/// workspace geometry during Park braking, armd takes the 1.6.1 ServoNoBrake fault path with 0
/// replacement frames written on the rejection tick, torque remaining ON, and unload cancelled.
#[test]
fn j3_park_brake_blocked_by_workspace_faults_161_even_when_stationary() {
    let q0 = INSPECT;
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q0).unwrap().p;
    let mut q_probe = q0;
    q_probe[1] += 0.02;
    let down_sign = if ArmModel::REBOT_DEV_ARM.fk_f32(&q_probe).unwrap().p[2] < p0[2] { 1.0f32 } else { -1.0f32 };
    let mut q_deeper = q0;
    q_deeper[1] += down_sign * 0.025;

    let mut cfg = base_cfg();
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    for j in &mut jt.joints { j.strategy = TrackingStrategy::Position; }
    jt.joints[1].strategy = TrackingStrategy::PositionLead;
    jt.joints[1].lag_s = 0.68;
    jt.joints[1].max_lead_rad = 0.03;
    cfg.joint_tracking = Some(jt);
    let ws = cfg.workspace.as_mut().unwrap();
    ws.keepout_boxes.clear();
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];
    ws.floor_z_m = (p0[2] + 0.005) as f32;

    let mut v_down = vec![0.0f32; 7];
    v_down[1] = down_sign * 0.15;
    // Measured arm is stationary (`v_meas = 0`), issued tracking velocity is moving downward.
    let drv = MovingParkTestDriver::new(&q0, &[0.0; 7]);
    let written = drv.written.clone();
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    let s = inner.current_admission_stamp();
    inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
    inner.measured_positions = q0.to_vec();
    let _park_id = inner.begin_action("park", None);
    inner.tracking.record_issued(q0.to_vec(), v_down);
    inner.commanded_positions = q_deeper.to_vec();
    inner.target_positions = q_deeper.to_vec();
    inner.pending_normal_unload = true;

    let idx0 = written.lock().unwrap().len();
    let obs = inner.tick(0.02);
    assert!(
        matches!(obs.safety_state, SafetyState::Fault(_)),
        "J3: Park workspace-blocked brake must take 1.6.1 fault path even when stationary, got {:?}",
        obs.safety_state
    );
    assert_eq!(
        obs.fault.as_ref().map(|f| f.code),
        Some(FaultCode::ServoNoBrake),
        "J3: expected ServoNoBrake fault: {:?}",
        obs.fault
    );
    assert_eq!(
        written.lock().unwrap().len(),
        idx0,
        "J3: 0 replacement frames may be sent on the rejection tick"
    );
    assert!(obs.is_torqued, "J3: torque must stay ON (torque-off-only-at-rest rule unchanged)");
    assert!(!inner.pending_normal_unload, "J3: unload must be cancelled");
}

/// J1: Linear hull `e_lin` counts both f32 roundings of `a + u*(b - a)` (subtraction `b - a` AND
/// multiplication `u * (b - a)`), AND exercises the ACCEPTED monotone shortcut branches (Case 2
/// boundary crossing, Case 3a withdrawal, Case 3b deepening within tol) near the `pad2` threshold.
#[test]
fn j1_linear_two_rounding_pad_and_accepted_monotone_shortcut_near_threshold() {
    use armd::chain::{
        ChainJointSpec, ChainSpec, EvalBufs, KinematicChain, ReturnWitnessKind, RtCertBudget,
        WorkspaceEvaluator, WorkspaceFailureKindRt,
    };
    use armd::model::{CameraMount, WorkspacePolicy};

    // 1-DOF Z-axis revolute arm with tip at [1.0, 0.0, 0.0] (`end_reach[0] == 1.0`).
    let urdf = r#"<robot name="j1_1dof">
        <link name="base_link"/>
        <link name="link_1"/>
        <joint name="j1" type="revolute">
            <parent link="base_link"/><child link="link_1"/>
            <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
            <limit lower="-3.14" upper="3.14" effort="10" velocity="3"/>
        </joint>
    </robot>"#;
    let spec = ChainSpec {
        base_link: "base_link".into(),
        tip_link: "link_1".into(),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: vec![ChainJointSpec { urdf_joint: "j1".into(), sign: 1.0, offset_rad: 0.0 }],
    };
    let model = ArmModel::Chain(Arc::new(
        KinematicChain::from_urdf_str(urdf, &spec).expect("valid 1-DOF URDF"),
    ));
    let tip_local = [1.0_f64, 0.0, 0.0];
    let cam = CameraMount::default();

    // (A) Regression for the missing second rounding of `b - a` in `e_lin`:
    // q_a = -1.5, q_b = -0.5 -> dq = 1.0, |q_a| = 1.5 >= 1.0 on every subcell touching u = 0.
    // half_ulp_f32(1.0) = half_ulp_f32(1.5) = 2^-24 ≈ 5.960464e-8.
    // Old 1-rounding e_lin = 3 * 2^-24 -> pad2_old ≈ 3.576e-7.
    // New 2-rounding e_lin = 4 * 2^-24 -> pad2_new ≈ 4.768e-7.
    // Margin `allow_in - d_a = 4.1e-7` lies strictly between `pad2_old` and `pad2_new`:
    // MUST be REFUSED after J1 (was falsely accepted in 1 cell on a26639e2)!
    {
        let q_a: [f32; 1] = [-1.5];
        let q_b: [f32; 1] = [-0.5];
        let y_a = model.fk_f32(&q_a).unwrap().transform_point(&tip_local)[1];
        let y_b = model.fk_f32(&q_b).unwrap().transform_point(&tip_local)[1];
        assert!(y_b > y_a + 0.4, "expected monotone +Y withdrawal: y_a={y_a} y_b={y_b}");
        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, (y_b + 0.05) as f32, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: vec![[1.0, 0.0, 0.0]],
            keepout_boxes: Vec::new(),
            link_capsules: Vec::new(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
        let mut c0 = eval.alloc_buf();
        eval.eval_into(&q_a, &mut c0, "j1_two_round").unwrap();
        let mut md = eval.init_min_depths(&c0);
        let tip_y_slot = eval.slots_per_geom + 2;
        let d_a = (-c0.as_slice()[tip_y_slot]).max(0.0);
        let tol = eval.slot_escape_tol(tip_y_slot);
        md.as_mut_slice()[tip_y_slot] = d_a - tol + 4.1e-7;
        let mut bud = RtCertBudget::default_rt();
        let res = eval.certify_linear_step_rt(
            &q_a, &q_b, 0, c0.as_slice(), md.as_mut_slice(), &mut bud, "j1_two_round", &mut bufs,
        );
        eval.recycle(&mut bufs);
        assert!(
            matches!(
                res,
                Err(ref f) if matches!(
                    f.kind,
                    WorkspaceFailureKindRt::ReturnCertificate { witness, .. }
                        if witness.kind == ReturnWitnessKind::ReturnUnverified
                )
            ),
            "J1: margin 4.1e-7 < 2-rounding pad2 (~4.77e-7) MUST NOT be accepted (cells_used={}): {res:?}",
            bud.cells_used
        );
    }

    // (B) Accepted monotone shortcut branches near the `pad2` threshold (single-cell proof):
    // 1) Case 2 (boundary crossing): `dv.lo * du` just above `pad2_new`, crossing `d_a > eps > d_b`.
    {
        let q_a: [f32; 1] = [-1.5];
        let q_b: [f32; 1] = [(-1.5_f64 + 3.0e-6) as f32];
        let y_a = model.fk_f32(&q_a).unwrap().transform_point(&tip_local)[1];
        let y_b = model.fk_f32(&q_b).unwrap().transform_point(&tip_local)[1];
        let dy = y_b - y_a;
        assert!(dy > 1.5e-7 && dy < 3.0e-7, "Case 2 near-threshold dy={dy:e}");
        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, (y_a + WORKSPACE_EPS + 0.5 * dy) as f32, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: vec![[1.0, 0.0, 0.0]],
            keepout_boxes: Vec::new(),
            link_capsules: Vec::new(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
        let mut c0 = eval.alloc_buf();
        eval.eval_into(&q_a, &mut c0, "j1_acc_case2").unwrap();
        let mut md = eval.init_min_depths(&c0);
        let mut bud = RtCertBudget::default_rt();
        let res = eval.certify_linear_step_rt(
            &q_a, &q_b, 0, c0.as_slice(), md.as_mut_slice(), &mut bud, "j1_acc_case2", &mut bufs,
        );
        eval.recycle(&mut bufs);
        assert!(res.is_ok(), "J1 Case 2 near-threshold monotone exit must accept: {res:?}");
        assert_eq!(bud.cells_used, 1, "J1 Case 2 monotone shortcut must prove in 1 cell");
    }

    // 2) Case 3a (strictly intruding monotone withdrawal): margin `6.0e-7` just above `pad2_new ≈ 4.77e-7`.
    {
        let q_a: [f32; 1] = [-1.5];
        let q_b: [f32; 1] = [-0.5];
        let y_b = model.fk_f32(&q_b).unwrap().transform_point(&tip_local)[1];
        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, (y_b + 0.05) as f32, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: vec![[1.0, 0.0, 0.0]],
            keepout_boxes: Vec::new(),
            link_capsules: Vec::new(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
        let mut c0 = eval.alloc_buf();
        eval.eval_into(&q_a, &mut c0, "j1_acc_case3a").unwrap();
        let mut md = eval.init_min_depths(&c0);
        let tip_y_slot = eval.slots_per_geom + 2;
        let d_a = (-c0.as_slice()[tip_y_slot]).max(0.0);
        let tol = eval.slot_escape_tol(tip_y_slot);
        md.as_mut_slice()[tip_y_slot] = d_a - tol + 6.0e-7;
        let mut bud = RtCertBudget::default_rt();
        let res = eval.certify_linear_step_rt(
            &q_a, &q_b, 0, c0.as_slice(), md.as_mut_slice(), &mut bud, "j1_acc_case3a", &mut bufs,
        );
        eval.recycle(&mut bufs);
        assert!(res.is_ok(), "J1 Case 3a just above 2-rounding pad2 must accept: {res:?}");
        assert_eq!(bud.cells_used, 1, "J1 Case 3a monotone shortcut must prove in 1 cell");
    }

    // 3) Case 3b (monotone deepening within tolerance): small deepening `(-dv.hi)*du > pad2_new`,
    //    `d_b + pad2_new <= m_mono + tol`, proved in 1 cell.
    {
        let q_a: [f32; 1] = [-1.5];
        let q_b: [f32; 1] = [(-1.5_f64 - 5.0e-6) as f32];
        let y_a = model.fk_f32(&q_a).unwrap().transform_point(&tip_local)[1];
        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, (y_a + 0.05) as f32, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: vec![[1.0, 0.0, 0.0]],
            keepout_boxes: Vec::new(),
            link_capsules: Vec::new(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
        let mut c0 = eval.alloc_buf();
        eval.eval_into(&q_a, &mut c0, "j1_acc_case3b").unwrap();
        let mut md = eval.init_min_depths(&c0);
        let mut bud = RtCertBudget::default_rt();
        let res = eval.certify_linear_step_rt(
            &q_a, &q_b, 0, c0.as_slice(), md.as_mut_slice(), &mut bud, "j1_acc_case3b", &mut bufs,
        );
        eval.recycle(&mut bufs);
        assert!(res.is_ok(), "J1 Case 3b monotone deepening within tol must accept: {res:?}");
        assert_eq!(bud.cells_used, 1, "J1 Case 3b monotone shortcut must prove in 1 cell");
    }
}

/// J4(a): Install certificate gets its own slice separate from the per-tick lead slice:
/// a 20-segment quintic install + the first lead step in ONE release at 110 slots × 7 joints
/// (`20 × 110 × 7 = 15,400` install work + `2 × 110 × 7 = 1,540` lead work = `16,940 > 16,384`)
/// MUST succeed with zero `ReturnUnverified` from budget sharing.
#[test]
fn j4_install_and_lead_separate_slices_110slots_7dof_same_release() {
    use armd::chain::{ChainJointSpec, ChainSpec, KinematicChain};
    use armd::tracking::JointTrackingJoint;

    // Build a 7-DOF URDF arm (`arm_dof == 7`, `dof == 7`, `gripper_joint = None`).
    let mut xml = String::from(r#"<robot name="j4_7dof"><link name="base_link"/>"#);
    let axes = ["0 0 1", "0 1 0", "0 1 0", "0 1 0", "1 0 0", "0 1 0", "0 0 1"];
    let xyzs = ["0 0 0.08", "0 0 0.06", "0.14 0 0.02", "0.12 0 0.01", "0.09 0 0", "0.07 0 0", "0.05 0 0"];
    let mut spec_joints = Vec::new();
    for j in 0..7 {
        let parent = if j == 0 { "base_link".to_string() } else { format!("link_{j}") };
        let child = format!("link_{}", j + 1);
        let jname = format!("j{}", j + 1);
        xml.push_str(&format!(
            r#"<link name="{child}"/><joint name="{jname}" type="revolute"><parent link="{parent}"/><child link="{child}"/><origin xyz="{}" rpy="0 0 0"/><axis xyz="{}"/><limit lower="-3.14" upper="3.14" effort="10" velocity="3"/></joint>"#,
            xyzs[j], axes[j]
        ));
        spec_joints.push(ChainJointSpec { urdf_joint: jname, sign: 1.0, offset_rad: 0.0 });
    }
    xml.push_str("</robot>");
    let spec = ChainSpec {
        base_link: "base_link".into(),
        tip_link: "link_7".into(),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: spec_joints,
    };
    let model = ArmModel::Chain(Arc::new(
        KinematicChain::from_urdf_str(&xml, &spec).expect("valid 7-DOF URDF"),
    ));
    assert_eq!(model.arm_dof(), 7);

    let q0: [f32; 7] = [0.0, 0.30, 0.25, 0.15, 0.0, 0.10, 0.0];
    let p0 = model.fk_f32(&q0).unwrap().p;
    let mut q_probe = q0;
    q_probe[1] += 0.02;
    let up_sign = if model.fk_f32(&q_probe).unwrap().p[2] > p0[2] { 1.0f32 } else { -1.0f32 };
    let mut q_goal = q0;
    q_goal[1] += up_sign * 0.08;
    assert!(model.fk_f32(&q_goal).unwrap().p[2] > p0[2] + 0.015, "goal must move upward");

    let mut cfg = base_cfg();
    cfg.kinematics = Some(armd::model::KinematicsModel::Urdf);
    cfg.gravity_model = None;
    cfg.gravity_comp = None;
    cfg.model_offsets_rad = None;
    cfg.gripper_policy = None;
    cfg.resting_pose = None;
    cfg.chain = Some(spec);
    cfg.arm_model = model;
    cfg.dof = 7;
    cfg.gripper_joint = None;
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    jt.joints.push(JointTrackingJoint::default()); // 7 arm joints
    for j in &mut jt.joints {
        j.strategy = TrackingStrategy::Position;
    }
    jt.joints[1].strategy = TrackingStrategy::PositionLead;
    jt.joints[1].lag_s = 0.68;
    jt.joints[1].max_lead_rad = 0.03;
    cfg.joint_tracking = Some(jt);

    // 10 end geometries (end_origin + 9 check points) × 11 slots/geom (7 box/floor + 4 keepouts) = 110 slots exact!
    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.floor_z_m = (p0[2] + 0.005) as f32; // start 5 mm below floor_z so both install and lead run certificate
    ws.box_min_m = [-2.0, -2.0, -2.0];
    ws.box_max_m = [2.0, 2.0, 2.0];
    ws.check_points_end_m = (1..=9).map(|i| [(i as f32) * 0.001, 0.0, 0.0]).collect();
    ws.keepout_boxes = (0..4)
        .map(|bi| {
            let b = 2.0 + (bi as f32) * 0.15;
            KeepoutBox { name: format!("j4_ko_{bi}"), min_m: [b, b, b], max_m: [b + 0.05, b + 0.05, b + 0.05] }
        })
        .collect();
    {
        let ev = armd::chain::WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
        assert_eq!(ev.total_slots, 110, "J4 test must have exact 110 slots");
    }

    let drv = MovingParkTestDriver::new(&q0, &[0.0; 7]);
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.rt_executor_owned = true;
    let s0 = inner.current_admission_stamp();
    inner.check_admission(s0).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
    inner.commanded_positions = q0.to_vec();
    inner.measured_positions = q0.to_vec();
    inner.target_positions = q0.to_vec();
    inner.prewarm_rt_buffers();
    inner.tracking.record_issued(q0.to_vec(), vec![0.0; 7]);

    // ONE single release: off-thread certified install (distinct live bridge uses one cell) +
    // first outside-start lead step at 110×7 -> MUST succeed without ReturnUnverified/fault!
    let msnap = MotionPlanSnapshot::from_supervisor(&inner);
    let plan = prepare_motion(&msnap, &MotionRequest::jog(q_goal.to_vec(), Some(0.4), None))
        .expect("J4: off-thread prepare at 110x7");
    inner.measured_positions[0] += 1e-4;
    inner.begin_release_cert_budget();
    let s1 = inner.current_admission_stamp();
    let boot = inner.boot_id();
    let inst = install_jog_at(&mut inner, s1, &plan.slot, plan.heap_traj, None, false, boot, Instant::now());
    assert!(inst.is_ok(), "J4: certified install at 110x7 must succeed: {inst:?}");
    inner.tick_control(0.02);
    inner.end_release_cert_budget();

    assert!(
        matches!(*inner.safety.state(), SafetyState::Armed | SafetyState::Moving),
        "J4: first lead step in same release after 110x7 install must NOT fault/ReturnUnverified: state={:?} fault={:?} ws={:?}",
        inner.safety.state(),
        inner.safety.fault(),
        inner.workspace_violation
    );
    assert!(inner.safety.fault().is_none(), "J4: no fault expected: {:?}", inner.safety.fault());
    assert!(
        inner.workspace_violation.is_none(),
        "J4: no workspace_violation expected: {:?}",
        inner.workspace_violation
    );
}

/// J4(b): `verify_live_bridge_for_certificate_rt` charges 0 cells when `live_measured == cmd_start`.
#[test]
fn j4_bridge_same_pose_zero_charge() {
    use armd::chain::{CertCurveKind, EvalBufs, RtCertBudget, WorkspaceEvaluator};
    use armd::trajectory::TrajectoryPlanner;

    let q0 = INSPECT;
    let mut q_goal = q0;
    q_goal[0] += 0.05;
    let cfg = base_cfg();
    let ws = cfg.workspace.as_ref().unwrap();
    let mut bufs = EvalBufs::default();
    bufs.prepare_for(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
    let eval = WorkspaceEvaluator::new_with_tcp_in(
        &cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset, &mut bufs,
    );
    let zeros = [0.0f32; 7];
    let traj = TrajectoryPlanner::plan(&q0, &zeros, &q_goal, &zeros, Some(0.5), &cfg.limits).unwrap();
    let cert = eval.certify_quintic_from_measured(Some(&q0), &traj, 1, 1, "j4_same").unwrap();

    let mut b = RtCertBudget::default_rt();
    let work_before = b.remaining_work;
    eval.verify_live_bridge_for_certificate_rt(
        &cert, CertCurveKind::Quintic, &q0, &q0, &q_goal, 1, 1, 7, &mut b, "j4_same", &mut bufs,
    )
    .expect("same-pose bridge must succeed");
    eval.recycle(&mut bufs);
    assert_eq!(b.cells_used, 0, "J4: same-pose bridge (measured == cmd_start) must charge 0 cells");
    assert_eq!(b.remaining_work, work_before, "J4: same-pose bridge must not deduct remaining_work");
}

/// J4(c): Outside a release at `sim_time_s == 0.0`, repeated RT installs do NOT reset the budget
/// keyed on `sim_time_s == 0.0` (reset uses the release budget API only).
#[test]
fn j4_no_sim_time_zero_reset_outside_release() {
    let q0 = INSPECT;
    let mut q_goal = q0;
    q_goal[0] += 0.05;
    let mut cfg = base_cfg();
    // A compact workspace still has only one live bridge cell per release.
    let ws = cfg.workspace.as_mut().unwrap();
    ws.keepout_boxes.clear();
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];
    let mut inner = SupervisorInner::new(cfg.clone());
    inner.lease_enabled = false;
    inner.rt_executor_owned = true;
    let s0 = inner.current_admission_stamp();
    inner.check_admission(s0).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
    inner.commanded_positions = q0.to_vec();
    inner.measured_positions = q0.to_vec();
    inner.target_positions = q0.to_vec();
    inner.prewarm_rt_buffers();
    // NOTE: Do NOT call `tick()` or `begin_release_cert_budget()`: `sim_time_s == 0.0`!
    let run_install = |inner: &mut SupervisorInner| {
        inner.measured_positions = q0.to_vec();
        let msnap = MotionPlanSnapshot::from_supervisor(inner);
        let plan = prepare_motion(&msnap, &MotionRequest::jog(q_goal.to_vec(), Some(0.4), None))
            .expect("off-thread prepare");
        inner.measured_positions[0] += 1e-4; // distinct bridge -> 1 cell charged per install
        let s = inner.current_admission_stamp();
        let boot = inner.boot_id();
        install_jog_at(inner, s, &plan.slot, plan.heap_traj, None, false, boot, Instant::now())
    };
    // At sim_time_s == 0.0 the first bridge exhausts the release's install budget.
    inner.begin_release_cert_budget();
    run_install(&mut inner).expect("first certified install must succeed");
    let cells_1 = inner.release_cert_cells_used();
    assert_eq!(cells_1, 1, "first distinct-bridge install must charge 1 cell");
    inner.stop_motion();
    assert!(matches!(run_install(&mut inner), Err(MotionInstallError::PlanStale)),
        "second distinct bridge must refuse in the same release");
    let cells_2 = inner.release_cert_cells_used();
    assert_eq!(cells_2, 1, "refused install must keep the exhausted budget");
    inner.end_release_cert_budget();

    // Outside a release at sim_time_s == 0.0, a standalone install uses default_install_rt()
    // without resetting or clobbering the closed release_cert_budget keyed on sim_time_s == 0.0.
    inner.stop_motion();
    run_install(&mut inner).expect("standalone certified install must succeed");
    assert_eq!(
        inner.release_cert_cells_used(),
        cells_2,
        "J4: outside a release at sim_time_s == 0.0, standalone call must NOT reset release_cert_budget"
    );
    assert_eq!(
        inner.tracking.last_tick_cert_cells, cells_1,
        "J4: standalone call outside a release keeps default slice accounting"
    );
    // Resetting ONLY via the release budget API restores a fresh slice.
    inner.stop_motion();
    inner.begin_release_cert_budget();
    assert_eq!(inner.release_cert_cells_used(), 0);
    run_install(&mut inner).expect("certified install in a new release must succeed");
    inner.end_release_cert_budget();
    assert_eq!(
        inner.release_cert_cells_used(), cells_1,
        "J4: begin_release_cert_budget() must reset the release budget cleanly"
    );
}
