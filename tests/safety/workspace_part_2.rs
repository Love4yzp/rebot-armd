
#[test]
fn self_collision_validation_positive_negative_sweep_and_servo() {
    // 1. Config validation (fail-closed)
    let mut bad_unknown = ArmConfig::rebot_dm();
    bad_unknown.workspace.as_mut().unwrap().self_collision_enabled = false; // even when disabled!
    bad_unknown.workspace.as_mut().unwrap().self_collision_pairs = vec![["base_link".into(), "nonexistent".into()]];
    assert!(bad_unknown.validate().unwrap_err().contains("nonexistent"));

    let mut bad_self_pair = ArmConfig::rebot_dm();
    bad_self_pair.workspace.as_mut().unwrap().self_collision_pairs = vec![["link4".into(), "link4".into()]];
    assert!(bad_self_pair.validate().is_err());

    let mut bad_dup_pair = ArmConfig::rebot_dm();
    bad_dup_pair.workspace.as_mut().unwrap().self_collision_pairs = vec![
        ["base_link".into(), "link4".into()],
        ["link4".into(), "base_link".into()],
    ];
    assert!(bad_dup_pair.validate().is_err());

    let mut bad_clr = ArmConfig::rebot_dm();
    bad_clr.workspace.as_mut().unwrap().self_collision_min_clearance_m = -0.001;
    assert!(bad_clr.validate().is_err());
    bad_clr.workspace.as_mut().unwrap().self_collision_min_clearance_m = f32::NAN;
    assert!(bad_clr.validate().is_err());

    // 2. Positive: B601-DM home, park, inspect, and grasp have >= 0 clearance on all self-collision slots
    let dm = ArmConfig::rebot_dm();
    let ws_dm = dm.workspace.as_ref().unwrap();
    assert!(ws_dm.self_collision_enabled && !ws_dm.self_collision_pairs.is_empty());
    let eval_dm = armd::chain::WorkspaceEvaluator::new(&ArmModel::REBOT_DEV_ARM, ws_dm, &dm.camera_mount);
    assert_eq!(
        eval_dm.total_slots,
        eval_dm.self_collision_slot_start + ws_dm.self_collision_pairs.len()
    );
    let check_sc_nonneg = |eval: &armd::chain::WorkspaceEvaluator, q: &[f32], label: &str| {
        let mut buf = eval.alloc_buf();
        eval.eval_into(q, &mut buf, "test").unwrap();
        for slot in eval.self_collision_slot_start..eval.total_slots {
            let clr = buf.as_slice()[slot];
            assert!(clr >= 0.0, "{label}: negative self-collision clearance {clr} at slot {slot}");
        }
    };
    check_sc_nonneg(&eval_dm, &HOME, "B601-DM HOME");
    check_sc_nonneg(&eval_dm, dm.resting_positions(), "B601-DM PARK");
    check_sc_nonneg(&eval_dm, &INSPECT, "B601-DM INSPECT");

    // 3. Negative (B601-DM): folded self-collision pose triggers WORKSPACE_VIOLATION with self_collision:*
    // (keep end-effector well above floor_z=0 so self_collision is the only violated constraint)
    let q_fold_dm: [f32; 7] = [0.0, -0.1, -0.1, 1.5, 1.5, 0.0, 0.0];
    let mut c_home = eval_dm.alloc_buf();
    let mut c_fold = eval_dm.alloc_buf();
    eval_dm.eval_into(&HOME, &mut c_home, "plan").unwrap();
    eval_dm.eval_into(&q_fold_dm, &mut c_fold, "plan").unwrap();
    let mut md = eval_dm.init_min_depths(&c_home);
    let fail = eval_dm.check_and_advance(&c_fold, &mut md, "plan").unwrap_err();
    let cid = fail.detail.constraint_id.as_deref().unwrap();
    assert!(cid.starts_with("self_collision:"), "expected self_collision:*, got {fail:?}");
    assert_eq!(fail.detail.geometry_id.as_deref(), Some("capsule:base_link"));

    let mut inner = armed(dm.clone(), &HOME);
    let err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, q_fold_dm.to_vec(), None, None)) } }.unwrap_err();
    let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = &err else {
        panic!("expected WorkspaceViolation on B601-DM self-fold, got {err:?}");
    };
    assert!(detail.constraint_id.as_deref().is_some_and(|s| s.starts_with("self_collision:")), "{detail:?}");

    // 4. Swept self-collision (violation_phase == "sweep"): both endpoints clear, midpoint collides
    // Keep J2=-0.3, J3=-0.2, J5=1.5, and sweep J4 from 0.0 to 3.14 (inside the 3.14159 soft limit) so midpoint J4=1.57 swings into base_link.
    let q_sw_a: [f32; 7] = [0.0, -0.3, -0.2, 0.0, 1.5, 0.0, 0.0];
    #[allow(clippy::approx_constant)] // 3.14: just inside the soft limit, not pi
    let q_sw_b: [f32; 7] = [0.0, -0.3, -0.2, 3.14, 1.5, 0.0, 0.0];
    assert_eval_clear(&ArmModel::REBOT_DEV_ARM, ws_dm, &dm.camera_mount, &q_sw_a, "DM sweep start");
    assert_eval_clear(&ArmModel::REBOT_DEV_ARM, ws_dm, &dm.camera_mount, &q_sw_b, "DM sweep end");
    let mut inner_sw = armed(dm.clone(), &q_sw_a);
    let err = { let s = inner_sw.current_admission_stamp(); { let __s = s; inner_sw.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, q_sw_b.to_vec(), None, None)) } }.unwrap_err();
    let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = &err else {
        panic!("expected WorkspaceViolation on swept self-collision, got {err:?}");
    };
    assert!(detail.constraint_id.as_deref().is_some_and(|s| s.starts_with("self_collision:")), "{detail:?}");
    assert_eq!(detail.violation_phase.as_deref(), Some("sweep"), "{detail:?}");

    // 5. Servo target rejection & monotonic escape from self-collision
    let q_edge_ok = lerp(&HOME, &q_fold_dm, 0.25);
    let mut prev_ok = q_edge_ok.clone();
    let mut first_bad = q_fold_dm.to_vec();
    for k in 1..=200 {
        let q = lerp(&HOME, &q_fold_dm, k as f32 / 200.0);
        let mut buf = eval_dm.alloc_buf();
        eval_dm.eval_into(&q, &mut buf, "test").unwrap();
        if buf.as_slice()[eval_dm.self_collision_slot_start..].iter().any(|&c| c < -kinematics::WORKSPACE_EPS) {
            first_bad = q;
            break;
        }
        prev_ok = q;
    }
    let mut inner_sv = armed(dm.clone(), &prev_ok);
    let epoch = inner_sv.safety.epoch_id();
    let err = { let s = inner_sv.current_admission_stamp(); { let __s = s; inner_sv.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, first_bad, epoch)) } }.unwrap_err();
    let SafetyError::WorkspaceViolation { detail, .. } = &err else { panic!("{err:?}") };
    assert!(detail.constraint_id.as_deref().is_some_and(|s| s.starts_with("self_collision:")), "{detail:?}");
    assert_eq!(detail.violation_phase.as_deref(), Some("servo_target"), "{detail:?}");
    // Monotonic escape: lifting J3 away from base_link strictly reduces all self-collision intrusions
    let mut q_retreat = q_fold_dm;
    q_retreat[2] -= 0.15;
    let mut inner_esc = armed(dm.clone(), &q_fold_dm);
    let epoch_esc = inner_esc.safety.epoch_id();
    { let s = inner_esc.current_admission_stamp(); { let __s = s; inner_esc.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, q_retreat.to_vec(), epoch_esc)) } }.expect("retreating out of self-collision must be allowed");

    // 6. self_collision_min_clearance_m margin shifts clearance and triggers when gap < min_clearance_m
    let mut dm_margin = dm;
    dm_margin.workspace.as_mut().unwrap().self_collision_min_clearance_m = 0.08;
    dm_margin.validate().unwrap();
    let mut inner_margin = armed(dm_margin, &INSPECT);
    let err = { let s = inner_margin.current_admission_stamp(); { let __s = s; inner_margin.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, HOME.to_vec(), None, None)) } }.unwrap_err();
    let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = &err else {
        panic!("expected WorkspaceViolation when min_clearance_m=0.08 > HOME clearance, got {err:?}");
    };
    assert!(detail.constraint_id.as_deref().is_some_and(|s| s.starts_with("self_collision:")), "{detail:?}");

    // 7. SO-ARM101 positive (home, park) and negative (self-fold)
    let mut so = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    so.validate().unwrap();
    let ws_so = so.workspace.as_ref().unwrap();
    assert!(ws_so.self_collision_enabled && !ws_so.self_collision_pairs.is_empty());
    let eval_so = armd::chain::WorkspaceEvaluator::new(&so.arm_model, ws_so, &so.camera_mount);
    check_sc_nonneg(&eval_so, &so.home_positions, "SO-101 HOME");
    check_sc_nonneg(&eval_so, so.resting_positions(), "SO-101 PARK");

    let q_fold_so = vec![0.0f32, -1.65, 1.55, 1.60, 0.0, 0.0];
    let mut inner_so = armed(so.clone(), so.resting_positions());
    let err = { let s = inner_so.current_admission_stamp(); { let __s = s; inner_so.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, q_fold_so, None, None)) } }.unwrap_err();
    let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = &err else {
        panic!("expected WorkspaceViolation on SO-101 self-fold, got {err:?}");
    };
    assert_eq!(detail.constraint_id.as_deref(), Some("self_collision:upper_arm_link:gripper_link"), "{detail:?}");
    assert_eq!(detail.geometry_id.as_deref(), Some("capsule:upper_arm_link"), "{detail:?}");
}

#[test]
fn link_frames_of_the_geometry_checks_follow_the_kinematic_correction() {
    // the link capsules and self-collision pairs are placed with `frames_f32` of the live model:
    // with a correction installed they move with it (same end pose as the corrected FK)
    let corr: kinematics::Correction = serde_json::from_value(serde_json::json!([
        {"offset_rad": 0.0, "scale": 0.0, "tilt_rad": [0.0, 0.0], "origin_m": [0.0, 0.0, 0.0]},
        {"offset_rad": 0.021, "scale": 0.012, "tilt_rad": [0.044, -0.014], "origin_m": [0.004, -0.006, 0.002]},
        {"offset_rad": -0.035, "scale": -0.02, "tilt_rad": [0.009, 0.019], "origin_m": [-0.012, 0.003, 0.008]},
        {"offset_rad": 0.054, "scale": 0.03, "tilt_rad": [-0.026, 0.012], "origin_m": [0.009, 0.011, -0.004]},
        {"offset_rad": -0.0698, "scale": -0.05, "tilt_rad": [0.05, -0.05], "origin_m": [-0.02, 0.015, 0.025]},
        {"offset_rad": 0.0, "scale": 0.0, "tilt_rad": [0.0, 0.0], "origin_m": [0.0, 0.0, 0.0]}])).unwrap();
    let nominal = ArmModel::REBOT_DEV_ARM;
    let corrected = nominal.with_correction(Some(&corr)).unwrap();
    let q = INSPECT;
    let (fn_, fc) = (nominal.frames_f32(&q).unwrap(), corrected.frames_f32(&q).unwrap());
    assert_eq!(fn_.end, nominal.fk_f32(&q).unwrap());
    assert_eq!(fc.end, corrected.fk_f32(&q).unwrap());
    let moved = kinematics::norm(&kinematics::sub(&fc.origins[4], &fn_.origins[4]));
    assert!(moved > 0.005, "J5 origin moved by {moved} m");
    // HOME (J6 = 0 in the current convention) is clear of the B601-DM self-collision pairs
    let dm = ArmConfig::rebot_dm();
    let ws = dm.workspace.as_ref().unwrap();
    assert!(ws.self_collision_covered());
    let eval = armd::chain::WorkspaceEvaluator::new(&dm.arm_model, ws, &dm.camera_mount);
    let mut buf = eval.alloc_buf();
    eval.eval_into(&HOME, &mut buf, "plan").unwrap();
    assert!(buf.as_slice().iter().all(|&c| c >= -kinematics::WORKSPACE_EPS), "HOME clearances {:?}", buf.as_slice());
}

/// Vertices of a link's cockpit mesh (kits/.../assets/meshes, the URDF visual meshes decimated to 0.5 mm).
fn b601dm_mesh_verts(link: &str) -> Vec<[f64; 3]> {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("kits/recamera-b601dm/packaging/rootfs/usr/share/rebot-teleop/assets/meshes");
    let manifest: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(dir.join("manifest.json")).unwrap()).unwrap();
    let bin = std::fs::read(dir.join("arm.bin")).unwrap();
    let mut out = Vec::new();
    for part in manifest["links"][link].as_array().unwrap() {
        let off = part["offset"].as_u64().unwrap() as usize;
        let bb: Vec<f64> = part["bbox"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        for i in 0..part["verts"].as_u64().unwrap() as usize {
            let q = |k: usize| f64::from(u16::from_le_bytes([bin[off + i * 6 + 2 * k], bin[off + i * 6 + 2 * k + 1]])) / 65535.0;
            out.push([0, 1, 2].map(|k| bb[k] + q(k) * (bb[k + 3] - bb[k])));
        }
    }
    out
}

/// The office B601-DM kinematic correction of 2026-11-20 (L2 fit): J2 offset/scale/tilt_x, J3-J5 offsets.
fn office_l2_correction() -> kinematics::Correction {
    let z = serde_json::json!({"offset_rad": 0.0, "scale": 0.0, "tilt_rad": [0.0, 0.0], "origin_m": [0.0, 0.0, 0.0]});
    let off = |o: f64| serde_json::json!({"offset_rad": o, "scale": 0.0, "tilt_rad": [0.0, 0.0], "origin_m": [0.0, 0.0, 0.0]});
    serde_json::from_value(serde_json::json!([
        z,
        {"offset_rad": 0.0226, "scale": 0.0189, "tilt_rad": [-0.01325, 0.0], "origin_m": [0.0, 0.0, 0.0]},
        off(0.010), off(0.0247), off(-0.0458), z,
    ]))
    .unwrap()
}

#[test]
fn rest_pose_neighbourhood_clears_self_collision_nominal_and_corrected() {
    // T21: with the live correction the folded rest pose (HOME = park = resting pose, every joint 0) sat
    // 1 mm inside the base_link-link5 bound, so every park and servo near rest was refused.
    let dm = ArmConfig::rebot_dm();
    assert_eq!(dm.home_positions, HOME.to_vec(), "home is the folded rest pose");
    let ws = dm.workspace.as_ref().unwrap();
    let corr = office_l2_correction();
    let corrected = ArmModel::REBOT_DEV_ARM.with_correction(Some(&corr)).unwrap();
    let step = 2.0f32.to_radians();
    for (label, model) in [("nominal", ArmModel::REBOT_DEV_ARM), ("office L2", corrected)] {
        let eval = armd::chain::WorkspaceEvaluator::new(&model, ws, &dm.camera_mount);
        let mut buf = eval.alloc_buf();
        let s = eval.self_collision_slot_start;
        eval.eval_into(&HOME, &mut buf, "plan").unwrap();
        let rest = buf.as_slice()[s..].iter().copied().fold(f64::INFINITY, f64::min);
        assert!(rest >= 0.015, "{label}: rest pose self-collision clearance {rest:.4} m");
        // every corner of the +-2 deg box around rest on J1..J6
        let mut worst = f64::INFINITY;
        for i in 0..3usize.pow(6) {
            let mut q = HOME;
            let mut k = i;
            for qj in q.iter_mut().take(6) {
                *qj = (k % 3) as f32 * step - step;
                k /= 3;
            }
            eval.eval_into(&q, &mut buf, "plan").unwrap();
            let all = buf.as_slice().iter().copied().fold(f64::INFINITY, f64::min);
            assert!(all >= -kinematics::WORKSPACE_EPS, "{label}: {q:?} violates the workspace ({all:.4} m)");
            worst = worst.min(buf.as_slice()[s..].iter().copied().fold(f64::INFINITY, f64::min));
        }
        assert!(worst >= 0.004, "{label}: +-2 deg self-collision clearance {worst:.4} m");
    }
    // the supervisor with the correction installed parks / jogs at rest
    let mut inner = armed(dm.clone(), &HOME);
    inner.set_kinematics_correction(Some(&corr)).unwrap();
    let near: Vec<f32> = HOME.iter().enumerate().map(|(j, _)| if j < 5 { step } else { 0.0 }).collect();
    { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, near, None, None)) } }.expect("jog within 2 deg of rest");
}

#[test]
fn base_link_link5_contact_is_still_refused() {
    // J4 = 1.6 rad from rest pitches the wrist down onto the pedestal: the meshes touch (vertex gap < 3 mm)
    let dm = ArmConfig::rebot_dm();
    let ws = dm.workspace.as_ref().unwrap();
    let q: [f32; 7] = [0.0, 0.0, 0.0, 1.6, 0.0, 0.0, 0.0];
    let base = b601dm_mesh_verts("base_link");
    let l5 = b601dm_mesh_verts("link5");
    let pair = ws.self_collision_pairs.iter().position(|[a, b]| a == "base_link" && b == "link5").unwrap();
    let corr = office_l2_correction();
    for (label, model) in [("nominal", ArmModel::REBOT_DEV_ARM), ("office L2", ArmModel::REBOT_DEV_ARM.with_correction(Some(&corr)).unwrap())] {
        let pose = model.resolve_frame("link5").unwrap().pose(&model.frames_f32(&q).unwrap());
        let gap = l5
            .iter()
            .map(|p| pose.transform_point(p))
            .flat_map(|w| base.iter().map(move |b| kinematics::norm(&kinematics::sub(&w, b))))
            .fold(f64::INFINITY, f64::min);
        assert!(gap < 0.003, "{label}: meshes {gap:.4} m apart");
        let eval = armd::chain::WorkspaceEvaluator::new(&model, ws, &dm.camera_mount);
        let mut buf = eval.alloc_buf();
        eval.eval_into(&q, &mut buf, "plan").unwrap();
        let clr = buf.as_slice()[eval.self_collision_slot_start + pair];
        assert!(clr < -0.05, "{label}: base_link-link5 clearance {clr:.4} m");
    }
    // 10 mm mesh gap (J4 = 1.0) is refused too: the capsules keep their margin
    let mut inner = armed(dm.clone(), &HOME);
    inner.set_kinematics_correction(Some(&corr)).unwrap();
    for j4 in [1.0f32, 1.6] {
        let err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, vec![0.0, 0.0, 0.0, j4, 0.0, 0.0, 0.0], None, None)) } }.unwrap_err();
        let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = &err else {
            panic!("J4 {j4}: expected WorkspaceViolation, got {err:?}");
        };
        assert!(detail.constraint_id.as_deref().is_some_and(|s| s.starts_with("self_collision:base_")), "J4 {j4}: {detail:?}");
    }
}

/// Stretched pose and workspace config where the furthest gripper corner is exactly 10 mm
/// beyond `box_max_x`, while floor, keep-outs, reach and self-collision remain strictly clear.
fn stretched_beyond_box_max_x_setup() -> (ArmConfig, [f32; 7], f64) {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.collision = None;
    cfg.power_budget = None;
    cfg.lease_timeout_ms = 5000;
    let q_start: [f32; 7] = [0.0, -0.90, -1.15, 0.85, 0.0, 0.0, 0.0];
    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    ws.keepout_boxes.clear();
    let max_x = |q: &[f32]| -> f64 {
        let p = ArmModel::REBOT_DEV_ARM.fk_f32(q).unwrap();
        ws.check_points_end_m
            .iter()
            .map(|c| p.transform_point(&c.map(f64::from))[0])
            .fold(p.p[0], f64::max)
    };
    let start_max_x = max_x(&q_start);
    let box_max_x = start_max_x - 0.010; // start 10 mm beyond box_max_x
    ws.box_max_m[0] = box_max_x as f32;
    let actual_depth = start_max_x - f64::from(ws.box_max_m[0]);
    assert!(
        (actual_depth - 0.010).abs() < 1e-4,
        "expected ~10 mm start depth beyond box_max_x, got {actual_depth:.6}"
    );
    // Ensure floor / other box walls / self-collision are clear at q_start
    let eval = armd::chain::WorkspaceEvaluator::new(&ArmModel::REBOT_DEV_ARM, cfg.workspace.as_ref().unwrap(), &cfg.camera_mount);
    let mut c0 = eval.alloc_buf();
    eval.eval_into(&q_start, &mut c0, "plan").unwrap();
    for (slot, &clr) in c0.as_slice().iter().enumerate() {
        if slot < eval.num_geoms * eval.slots_per_geom && slot % eval.slots_per_geom == 4 {
            continue; // box_max_x
        }
        assert!(clr >= -kinematics::WORKSPACE_EPS, "slot {slot} should be non-violating at q_start, got clr={clr:.5}");
    }
    (cfg, q_start, start_max_x)
}

#[test]
fn workspace_box_escape_tolerance_stretched_pose_all_paths() {
    use armd::motion::{plan_cartesian_opts, resolve_goal_opts, GoalSpec, PathOpts, RelFrame, Speed};

    assert!((kinematics::WORKSPACE_ESCAPE_TOL_M - 0.005).abs() < 1e-12);
    let (cfg, q_start, start_max_x) = stretched_beyond_box_max_x_setup();
    let check_pts = cfg.workspace.as_ref().unwrap().check_points_end_m.clone();
    let box_max_x = f64::from(cfg.workspace.as_ref().unwrap().box_max_m[0]);
    let max_x_at = |q: &[f32]| -> f64 {
        let p = ArmModel::REBOT_DEV_ARM.fk_f32(q).unwrap();
        check_pts
            .iter()
            .map(|c| p.transform_point(&c.map(f64::from))[0])
            .fold(p.p[0], f64::max)
    };

    // Find J2 direction that increases max_x (stretching further forward)
    let mut q_probe = q_start;
    q_probe[1] += 0.01;
    let fwd_sign = if max_x_at(&q_probe) > start_max_x { 1.0f32 } else { -1.0f32 };
    let dx_per_rad = (max_x_at(&{
        let mut q = q_start;
        q[1] += 0.01 * fwd_sign;
        q
    }) - start_max_x)
        / 0.01;
    assert!(dx_per_rad > 0.05, "expected J2 to shift max_x, dx_per_rad={dx_per_rad}");

    // 1) Pure lateral jog (J1 yaw): stretches a gripper corner forward by ~2-3 mm (< 5 mm, > WORKSPACE_EPS)
    let mut q_lat_ok = q_start;
    q_lat_ok[0] += 0.03;
    let lat_deepen = max_x_at(&q_lat_ok) - start_max_x;
    assert!(
        lat_deepen > 0.0005 && lat_deepen < 0.0045,
        "expected lateral jog deepening in (0.5mm, 4.5mm), got {:.4}m",
        lat_deepen
    );

    // 2) Move deepening box_max_x by ~8 mm (> 5 mm)
    let mut q_too_deep = q_start;
    q_too_deep[1] += (0.008 / dx_per_rad) as f32 * fwd_sign;
    let deep_delta = max_x_at(&q_too_deep) - start_max_x;
    assert!(deep_delta > 0.006, "expected deepening > 6mm, got {:.4}m", deep_delta);

    // 3) Retreat move reducing box_max_x intrusion (-x)
    let mut q_retreat = q_start;
    q_retreat[1] -= (0.015 / dx_per_rad) as f32 * fwd_sign;
    assert!(max_x_at(&q_retreat) < box_max_x, "retreat should exit box_max_x");

    // --- Joint jog (legacy SupervisorInner::jog) ---
    // Under 1.6.1 terminal return rule, a discrete jog ending deeper than start (even by < 5 mm)
    // is refused; 5 mm soft-slot allowance is temporary mid-path only (and for stream ticks).
    {
        let mut inner = armed(cfg.clone(), &q_start);
        let s = inner.current_admission_stamp();
        let err = inner
            .check_admission(s)
            .map_err(armd::ArmError::from)
            .and_then(|a| armd::SupervisorInner::jog(a, q_lat_ok.to_vec(), None, None))
            .unwrap_err();
        let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = err else {
            panic!("lateral jog ending deeper than start must fail terminal rule, got {err:?}");
        };
        assert_eq!(detail.constraint_id.as_deref(), Some("box_max_x"));
    }
    {
        let mut inner = armed(cfg.clone(), &q_start);
        let s = inner.current_admission_stamp();
        let err = inner
            .check_admission(s)
            .map_err(armd::ArmError::from)
            .and_then(|a| armd::SupervisorInner::jog(a, q_too_deep.to_vec(), None, None))
            .unwrap_err();
        let ArmError::Safety(ref se @ SafetyError::WorkspaceViolation { ref detail, .. }) = err else {
            panic!("expected WorkspaceViolation, got {err:?}");
        };
        assert_eq!(detail.constraint_id.as_deref(), Some("box_max_x"));
        assert!(detail.geometry_id.as_deref().is_some());
        let msg = se.to_string();
        assert!(
            msg.contains("beyond the workspace front edge (box_max_x ") && msg.ends_with("; move back or press Park"),
            "unexpected jog error message: {msg}"
        );
        assert_eq!(detail.reason.as_deref(), Some(msg.as_str()));
    }
    {
        let mut inner = armed(cfg.clone(), &q_start);
        let s = inner.current_admission_stamp();
        inner
            .check_admission(s)
            .map_err(armd::ArmError::from)
            .and_then(|a| armd::SupervisorInner::jog(a, q_retreat.to_vec(), None, None))
            .expect("retreat (-x) jog must be allowed");
    }

    // --- Servo target + step (legacy SupervisorInner::servo) ---
    {
        let mut inner = armed(cfg.clone(), &q_start);
        let ep = inner.safety.epoch_id();
        let s = inner.current_admission_stamp();
        inner
            .check_admission(s)
            .and_then(|a| armd::SupervisorInner::servo(a, q_lat_ok.to_vec(), ep))
            .expect("servo target deepening < 5mm must be allowed");
        inner.tick(0.02);
        assert!(!inner.servo_blocked_hold, "servo step deepening < 5mm must not hold");
    }
    {
        let mut inner = armed(cfg.clone(), &q_start);
        let ep = inner.safety.epoch_id();
        let s = inner.current_admission_stamp();
        let err = inner
            .check_admission(s)
            .and_then(|a| armd::SupervisorInner::servo(a, q_too_deep.to_vec(), ep))
            .unwrap_err();
        let SafetyError::WorkspaceViolation { detail, .. } = &err else {
            panic!("expected WorkspaceViolation on servo, got {err:?}");
        };
        assert_eq!(detail.constraint_id.as_deref(), Some("box_max_x"));
        assert!(
            err.to_string().contains("beyond the workspace front edge (box_max_x ")
                && err.to_string().ends_with("; move back or press Park"),
            "unexpected servo error: {err}"
        );
    }
    {
        let mut inner = armed(cfg.clone(), &q_start);
        let ep = inner.safety.epoch_id();
        let s = inner.current_admission_stamp();
        inner
            .check_admission(s)
            .and_then(|a| armd::SupervisorInner::servo(a, q_retreat.to_vec(), ep))
            .expect("servo retreat (-x) must be allowed");
    }

    // --- Cartesian move_relative / move_to (plan_cartesian_opts) ---
    {
        let inner = armed(cfg.clone(), &q_start);
        let input = inner.plan_input().unwrap();
        // Lateral +y ending +2mm deeper -> refused by 1.6.1 terminal return rule
        let (goal_end_deep, opts) = resolve_goal_opts(
            &input,
            &GoalSpec::Relative { frame: RelFrame::Base, d: [0.002, 0.02, 0.0], dyaw: 0.0, dpitch: 0.0, droll: 0.0, level: false, auto_yaw: None },
        );
        let err_end_deep = plan_cartesian_opts(&input, goal_end_deep, Speed::default(), opts).unwrap_err();
        let armd::motion::MotionError::WorkspaceViolation { detail, .. } = &err_end_deep else {
            panic!("Cartesian move ending +2mm deeper must fail terminal rule, got {err_end_deep:?}");
        };
        assert_eq!(detail.constraint_id.as_deref(), Some("box_max_x"));

        // Forward +8mm deepening (> 5mm) -> refused with actionable front edge message
        let (goal_bad, opts_bad) = resolve_goal_opts(
            &input,
            &GoalSpec::Relative { frame: RelFrame::Base, d: [0.008, 0.0, 0.0], dyaw: 0.0, dpitch: 0.0, droll: 0.0, level: false, auto_yaw: None },
        );
        let err = plan_cartesian_opts(&input, goal_bad, Speed::default(), opts_bad).unwrap_err();
        let armd::motion::MotionError::WorkspaceViolation { detail, .. } = &err else {
            panic!("expected MotionError::WorkspaceViolation, got {err:?}");
        };
        assert_eq!(detail.constraint_id.as_deref(), Some("box_max_x"));
        assert!(
            err.to_string().contains("beyond the workspace front edge (box_max_x ")
                && err.to_string().ends_with("; move back or press Park"),
            "unexpected servo error: {err}"
        );

        // Retreat -2cm (-x) -> allowed
        let (goal_back, _) = resolve_goal_opts(
            &input,
            &GoalSpec::Relative { frame: RelFrame::Base, d: [-0.02, 0.0, 0.0], dyaw: 0.0, dpitch: 0.0, droll: 0.0, level: false, auto_yaw: None },
        );
        plan_cartesian_opts(&input, goal_back, Speed::default(), PathOpts::default())
            .expect("Cartesian retreat (-x) must be allowed");
    }

    // --- New intrusion (starting inside box_max_x) keeps WORKSPACE_EPS (0.1 mm), NOT 5 mm ---
    {
        let mut cfg_inside = cfg.clone();
        cfg_inside.workspace.as_mut().unwrap().box_max_m[0] = (start_max_x + 0.0005) as f32; // start 0.5 mm inside
        let mut inner = armed(cfg_inside, &q_start);
        let s = inner.current_admission_stamp();
        let err = inner
            .check_admission(s)
            .map_err(armd::ArmError::from)
            .and_then(|a| armd::SupervisorInner::jog(a, q_lat_ok.to_vec(), None, None))
            .unwrap_err();
        let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = &err else {
            panic!("new intrusion into box_max_x by ~2mm must be refused, got {err:?}");
        };
        assert_eq!(detail.constraint_id.as_deref(), Some("box_max_x"));
    }
}

#[test]
fn workspace_escape_tolerance_does_not_loosen_floor_or_keepout() {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.collision = None;
    cfg.power_budget = None;
    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    let check_pts = ws.check_points_end_m.clone();
    let min_z_at = |q: &[f32]| -> f64 {
        let p = ArmModel::REBOT_DEV_ARM.fk_f32(q).unwrap();
        check_pts
            .iter()
            .map(|c| p.transform_point(&c.map(f64::from))[2])
            .fold(p.p[2], f64::min)
    };
    let start_z = min_z_at(&INSPECT);
    // Start 10 mm below floor_z
    cfg.workspace.as_mut().unwrap().floor_z_m = (start_z + 0.010) as f32;
    let mut q_probe = INSPECT;
    q_probe[1] += 0.01;
    let down_sign = if min_z_at(&q_probe) < start_z { 1.0f32 } else { -1.0f32 };
    let dz_per_rad = (start_z - min_z_at(&{
        let mut q = INSPECT;
        q[1] += 0.01 * down_sign;
        q
    })) / 0.01;
    // Deepen floor_z by ~2 mm (< 5 mm, > WORKSPACE_EPS): MUST still be refused!
    let mut q_floor_deeper = INSPECT;
    q_floor_deeper[1] += (0.002 / dz_per_rad) as f32 * down_sign;
    let floor_delta = start_z - min_z_at(&q_floor_deeper);
    assert!(floor_delta > 0.001 && floor_delta < 0.004, "floor_delta={floor_delta}");
    {
        let mut inner = armed(cfg.clone(), &INSPECT);
        let s = inner.current_admission_stamp();
        let err = inner
            .check_admission(s)
            .map_err(armd::ArmError::from)
            .and_then(|a| armd::SupervisorInner::jog(a, q_floor_deeper.to_vec(), None, None))
            .unwrap_err();
        let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = &err else {
            panic!("floor deepening by 2mm must be refused, got {err:?}");
        };
        assert_eq!(detail.constraint_id.as_deref(), Some("floor_z"));
    }

    // Keep-out box: start 10 mm inside keepout box on +X face, deepen by ~2 mm (< 5 mm, > WORKSPACE_EPS): MUST be refused!
    let mut cfg_ko = ArmConfig::rebot_dm();
    cfg_ko.collision = None;
    cfg_ko.power_budget = None;
    cfg_ko.workspace.as_mut().unwrap().check_points_end_m = vec![[0.0, 0.0, 0.0]];
    let p_in = ArmModel::REBOT_DEV_ARM.fk_f32(&INSPECT).unwrap().p;
    // Place keepout box so end_origin is 10 mm inside its -X face (min_x = p_in[0] - 0.010, max_x = p_in[0] + 0.090)
    cfg_ko.workspace.as_mut().unwrap().keepout_boxes.push(armd::model::KeepoutBox {
        name: "person_zone".into(),
        min_m: [p_in[0] as f32 - 0.010, p_in[1] as f32 - 0.05, p_in[2] as f32 - 0.05],
        max_m: [p_in[0] as f32 + 0.090, p_in[1] as f32 + 0.05, p_in[2] as f32 + 0.05],
    });
    let mut q_ko_probe = INSPECT;
    q_ko_probe[1] += 0.01;
    let x_sign = if ArmModel::REBOT_DEV_ARM.fk_f32(&q_ko_probe).unwrap().p[0] > p_in[0] { 1.0f32 } else { -1.0f32 };
    let dx_per_rad = (ArmModel::REBOT_DEV_ARM.fk_f32(&{
        let mut q = INSPECT;
        q[1] += 0.01 * x_sign;
        q
    }).unwrap().p[0] - p_in[0]) / 0.01;
    let mut q_ko_deeper = INSPECT;
    q_ko_deeper[1] += (0.002 / dx_per_rad) as f32 * x_sign;
    let ko_delta = ArmModel::REBOT_DEV_ARM.fk_f32(&q_ko_deeper).unwrap().p[0] - p_in[0];
    assert!(ko_delta > 0.001 && ko_delta < 0.004, "ko_delta={ko_delta}");
    {
        let mut inner = armed(cfg_ko, &INSPECT);
        let s = inner.current_admission_stamp();
        let err = inner
            .check_admission(s)
            .map_err(armd::ArmError::from)
            .and_then(|a| armd::SupervisorInner::jog(a, q_ko_deeper.to_vec(), None, None))
            .unwrap_err();
        let ArmError::Safety(SafetyError::WorkspaceViolation { detail, .. }) = &err else {
            panic!("keepout deepening by 2mm must be refused, got {err:?}");
        };
        assert_eq!(detail.constraint_id.as_deref(), Some("keepout:person_zone"));
    }
}

#[test]
fn workspace_box_edge_messages_all_six_faces_and_geometries() {
    use armd::chain::{WorkspaceFailure, WorkspaceWitness};
    let cases = [
        ("box_max_x", "box_x_max", "end_point:5", 0.610, 0.600, 0.0, 0.010, false,
            "gripper (end_point:5) is 1.0 cm beyond the workspace front edge (box_max_x 0.610 m, limit 0.600 m; previous depth 0.000 m, new depth 0.010 m); move back or press Home"),
        ("box_min_x", "box_x_min", "end_origin", -0.615, -0.600, 0.0, 0.015, false,
            "gripper (end_origin) is 1.5 cm beyond the workspace back edge (box_min_x -0.615 m, limit -0.600 m; previous depth 0.000 m, new depth 0.015 m); move forward or press Home"),
        ("box_max_y", "box_y_max", "end_point:2", 0.624, 0.600, 0.0, 0.024, false,
            "gripper (end_point:2) is 2.4 cm beyond the workspace left edge (box_max_y 0.624 m, limit 0.600 m; previous depth 0.000 m, new depth 0.024 m); move right or press Home"),
        ("box_min_y", "box_y_min", "camera_mount", -0.608, -0.600, 0.0, 0.008, false,
            "camera (camera_mount) is 0.8 cm beyond the workspace right edge (box_min_y -0.608 m, limit -0.600 m; previous depth 0.000 m, new depth 0.008 m); move left or press Home"),
        ("box_max_z", "box_z_max", "capsule:upper_arm", 0.812, 0.800, 0.0, 0.012, false,
            "arm (capsule:upper_arm) is 1.2 cm beyond the workspace top edge (box_max_z 0.812 m, limit 0.800 m; previous depth 0.000 m, new depth 0.012 m); move down or press Home"),
        ("box_min_z", "box_z_min", "end_point:1", -1.006, -1.000, 0.0, 0.006, false,
            "gripper (end_point:1) is 0.6 cm beyond the workspace bottom edge (box_min_z -1.006 m, limit -1.000 m; previous depth 0.000 m, new depth 0.006 m); move up or press Home"),
        ("box_max_x", "box_x_max", "end_point:5", 0.6002, 0.600, 0.0, 0.0002, false,
            "gripper (end_point:5) is 0.2 mm beyond the workspace front edge (box_max_x 0.6002 m, limit 0.6000 m; previous depth 0.000 m, new depth 0.2 mm); move back or press Home"),
        ("box_max_x", "box_x_max", "end_point:8", 0.645, 0.600, 0.040, 0.045, true,
            "gripper (end_point:8) is 4.5 cm beyond the workspace front edge (box_max_x 0.645 m, limit 0.600 m; previous depth 0.040 m, new depth 0.045 m; this move would go 5 mm deeper); move back or press Park"),
    ];
    for (cid, limit, gid, value, bound, prev_depth, depth, start_outside, expected) in cases {
        let mut buf = String::new();
        WorkspaceFailure::write_witness(
            &mut buf,
            WorkspaceWitness::Constraint { cid, gid, limit, value, bound, prev_depth, depth, start_outside, conservative_bound: false },
        );
        assert_eq!(buf, expected);
    }
    // Conservative sweep bound is explicitly labelled as unverified, never as a measured endpoint violation.
    let mut cb = String::new();
    WorkspaceFailure::write_witness(&mut cb, WorkspaceWitness::Constraint {
        cid: "box_max_x", gid: "end_point:5", limit: "box_x_max", value: 0.605, bound: 0.600, prev_depth: 0.0, depth: 0.005, start_outside: false, conservative_bound: true,
    });
    assert!(cb.contains("sweep could not verify workspace front edge") && cb.contains("conservative bound 0.605 m") && cb.contains("bound depth 0.005 m"), "{cb}");

    // RT mailbox preserves full 64-byte capsule IDs, non-box constraints (max_reach), and sub-mm precision.
    let long_id = "c".repeat(64);
    let mut names = [0u8; 82];
    names[..64].copy_from_slice(long_id.as_bytes());
    let r_box = armd::chain::WorkspaceRefusalRt {
        value_bits: 0.60096_f64.to_bits(), bound_bits: 0.600_f64.to_bits(), prev_depth_bits: 0.0_f64.to_bits(), depth_bits: 0.00096_f64.to_bits(),
        max_budget: 0, kind: 0, constraint_tag: 1, geom_kind: 255, start_outside: false, name1_len: 64, name2_len: 0, names,
    };
    let (cid, gid, reason) = armd::chain::decode_workspace_refusal(&r_box);
    assert_eq!((cid.as_str(), gid.as_str()), ("box_max_x", format!("capsule:{long_id}").as_str()));
    assert_eq!(reason, format!("arm (capsule:{long_id}) is 1.0 mm beyond the workspace front edge (box_max_x 0.6010 m, limit 0.6000 m; previous depth 0.000 m, new depth 1.0 mm); move back or press Home"));
    let r_reach = armd::chain::WorkspaceRefusalRt {
        value_bits: 0.685_f64.to_bits(), bound_bits: 0.520_f64.to_bits(), prev_depth_bits: 0.164_f64.to_bits(), depth_bits: 0.165_f64.to_bits(),
        max_budget: 0, kind: 0, constraint_tag: 7, geom_kind: 0, start_outside: true, name1_len: 0, name2_len: 0, names: [0u8; 82],
    };
    let (rcid, rgid, rrsn) = armd::chain::decode_workspace_refusal(&r_reach);
    assert_eq!((rcid.as_str(), rgid.as_str()), ("max_reach", "end_origin"));
    assert_eq!(rrsn, "end_origin reach 0.685 m (limit 0.520 m, new depth 0.165 m over, previous depth 0.164 m; this move would go 1 mm deeper)");
}

#[tokio::test]
async fn workspace_box_escape_parity_legacy_and_executor() {
    let (cfg, q_start, start_max_x) = stretched_beyond_box_max_x_setup();
    let check_pts = cfg.workspace.as_ref().unwrap().check_points_end_m.clone();
    let max_x_at = |q: &[f32]| -> f64 {
        let p = ArmModel::REBOT_DEV_ARM.fk_f32(q).unwrap();
        check_pts
            .iter()
            .map(|c| p.transform_point(&c.map(f64::from))[0])
            .fold(p.p[0], f64::max)
    };
    let mut q_probe = q_start;
    q_probe[1] += 0.01;
    let fwd_sign = if max_x_at(&q_probe) > start_max_x { 1.0f32 } else { -1.0f32 };
    let dx_per_rad = (max_x_at(&{
        let mut q = q_start;
        q[1] += 0.01 * fwd_sign;
        q
    }) - start_max_x)
        / 0.01;
    let mut q_lat_ok = q_start;
    q_lat_ok[0] += 0.03;
    let mut q_too_deep = q_start;
    q_too_deep[1] += (0.008 / dx_per_rad) as f32 * fwd_sign;
    let mut q_retreat = q_start;
    q_retreat[1] -= (0.015 / dx_per_rad) as f32 * fwd_sign;

    let mut servo_reject_fields: Vec<(String, String, String, String)> = Vec::new();
    for use_executor in [false, true] {
        let label = if use_executor { "executor" } else { "legacy" };
        let sup = std::sync::Arc::new(armd::ArmSupervisor::new(cfg.clone()));
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = q_start.to_vec();
            inner.measured_positions = q_start.to_vec();
            inner.target_positions = q_start.to_vec();
        }
        let exec_handle = if use_executor {
            Some(
                sup.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                    std::time::Duration::from_millis(20),
                ))
                .await
                .expect("start_executor"),
            )
        } else {
            None
        };
        let router = armd::create_router(sup.clone(), armd::OperatorAuth::disabled());
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server_task = tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });
        let ticker_task = if !use_executor {
            let t = sup.clone();
            Some(tokio::spawn(async move {
                let mut iv = tokio::time::interval(std::time::Duration::from_millis(20));
                loop { iv.tick().await; t.tick(0.02).await; }
            }))
        } else {
            None
        };

        let (mut ws, gen) = common::controller(addr).await;
        let ep = sup.get_observation().await.epoch_id;
        let ack = common::rpc(&mut ws, gen, ep, "/api/v1/torque", serde_json::json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "{label}: torque enable: {ack}");
        let ep = sup.get_observation().await.epoch_id;

        // 1. Deepening > 5 mm via jog -> refused with WORKSPACE_VIOLATION + actionable message
        let rej = common::rpc(&mut ws, gen, ep, "/api/v1/motion/jog", serde_json::json!({"target_positions": q_too_deep})).await;
        assert_eq!(rej["type"], "command_reject", "{label}: jog >5mm: {rej}");
        assert_eq!(rej["code"], "WORKSPACE_VIOLATION", "{label}: {rej}");
        assert_eq!(rej["constraint_id"], "box_max_x", "{label}: {rej}");
        assert!(rej["geometry_id"].as_str().is_some(), "{label}: {rej}");
        assert!(
            rej["message"].as_str().is_some_and(|m| m.contains("beyond the workspace front edge (box_max_x ") && m.ends_with("; move back or press Park")),
            "{label}: unexpected jog reject message: {rej}"
        );

        // 2. Deepening > 5 mm via move_relative -> refused with WORKSPACE_VIOLATION + actionable message
        let rej_cart = common::rpc(
            &mut ws,
            gen,
            ep,
            "/api/v1/action/move_relative",
            serde_json::json!({"frame": "base", "d": [0.008, 0.0, 0.0]}),
        ).await;
        assert_eq!(rej_cart["type"], "command_reject", "{label}: move_relative >5mm: {rej_cart}");
        assert_eq!(rej_cart["code"], "WORKSPACE_VIOLATION", "{label}: {rej_cart}");
        assert_eq!(rej_cart["constraint_id"], "box_max_x", "{label}: {rej_cart}");
        assert!(
            rej_cart["message"].as_str().is_some_and(|m| m.contains("beyond the workspace front edge (box_max_x ") && m.ends_with("; move back or press Park")),
            "{label}: unexpected move_relative reject message: {rej_cart}"
        );

        // 3. Servo target deepening > 5 mm -> servo_reject with WORKSPACE_VIOLATION + structured box-edge fields on BOTH owners
        common::servo(&mut ws, gen, ep, &q_too_deep).await;
        let srej = common::servo_reject_within(&mut ws, 1000).await.expect("servo_reject >5mm");
        assert_eq!(srej["code"], "WORKSPACE_VIOLATION", "{label}: {srej}");
        assert_eq!(srej["constraint_id"], "box_max_x", "{label}: {srej}");
        assert_eq!(srej["violation_phase"], "servo_target", "{label}: {srej}");
        assert!(srej["geometry_id"].as_str().is_some(), "{label}: {srej}");
        assert!(
            srej["reason"].as_str().is_some_and(|m| m.contains("beyond the workspace front edge (box_max_x ") && m.ends_with("; move back or press Park")),
            "{label}: unexpected servo_reject reason: {srej}"
        );
        servo_reject_fields.push((
            srej["constraint_id"].as_str().unwrap().to_string(),
            srej["geometry_id"].as_str().unwrap().to_string(),
            srej["violation_phase"].as_str().unwrap().to_string(),
            srej["reason"].as_str().unwrap().to_string(),
        ));

        // 4. Servo target deepening < 5 mm (lateral) -> accepted (no servo_reject)
        common::servo(&mut ws, gen, ep, &q_lat_ok).await;
        let no_rej = common::servo_reject_within(&mut ws, 150).await;
        assert!(no_rej.is_none(), "{label}: lateral servo <5mm must be accepted, got {no_rej:?}");

        // Stop servo before sending planned motions
        let stop_ack = common::rpc(&mut ws, gen, ep, "/api/v1/motion/stop", serde_json::json!({})).await;
        assert_eq!(stop_ack["type"], "command_ack", "{label}: stop: {stop_ack}");
        let ep = sup.get_observation().await.epoch_id;

        // 5. Retreat (-x) via jog -> accepted on both owners
        let ret_ack = common::rpc(&mut ws, gen, ep, "/api/v1/motion/jog", serde_json::json!({"target_positions": q_retreat})).await;
        assert_eq!(ret_ack["type"], "command_ack", "{label}: retreat jog: {ret_ack}");

        drop(ws);
        if let Some(t) = ticker_task { t.abort(); }
        server_task.abort();
        if let Some(h) = exec_handle { h.stop_and_join(); }
    }
    assert_eq!(
        servo_reject_fields[0], servo_reject_fields[1],
        "legacy and executor servo_reject fields must match identically"
    );
}

/// Pins the three 1.6.0 workspace refusal message cases from `[0,-2.046,-1.855,-0.297,-0.053,0.123,0]`
/// on B601-DM across both owners (legacy and RT executor) and RT bounded detail output.
#[tokio::test]
async fn workspace_refusal_messages_three_cases_both_owners_and_rt_bounded() {
    let mut cfg: ArmConfig = serde_json::from_reader(std::fs::File::open(concat!(
        env!("CARGO_MANIFEST_DIR"), "/kits/recamera-b601dm/profile/rebot-b601dm.json"
    )).unwrap()).unwrap();
    cfg.collision = None;
    let far_pose = [0.0f32, -2.046, -1.855, -0.297, -0.053, 0.123, 0.0];
    let mut j3_jog = far_pose;
    j3_jog[2] += 0.1;
    let exp1 = "return path could not be checked (needs more than 4000 FK evaluations); press Park or make a short jog inward toward the base (near max_reach on end_origin)";
    let exp2 = "gripper (end_point:8) is 4.5 cm beyond the workspace front edge (box_max_x 0.645 m, limit 0.600 m; previous depth 0.040 m, new depth 0.045 m; this move would go 5.1 mm deeper); move back or press Park";
    let exp3_rsn = "end_origin reach 0.690 m (limit 0.520 m, new depth 0.170 m over, previous depth 0.164 m; this move would go 6.3 mm deeper)";
    let exp3_msg = format!("Path leaves the safe workspace at s=0.800: {exp3_rsn}");
    let mut owner_outputs = Vec::new();
    for use_executor in [false, true] {
        let label = if use_executor { "executor" } else { "legacy" };
        let sup = std::sync::Arc::new(armd::ArmSupervisor::new(cfg.clone()));
        { let mut i = sup.inner().write().await; i.commanded_positions = far_pose.to_vec(); i.measured_positions = far_pose.to_vec(); i.target_positions = far_pose.to_vec(); }
        let exec = if use_executor { Some(sup.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(std::time::Duration::from_millis(20))).await.unwrap()) } else { None };
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let srv = tokio::spawn({ let s = sup.clone(); async move { axum::serve(listener, armd::create_router(s, armd::OperatorAuth::disabled())).await.unwrap(); } });
        let tick = (!use_executor).then(|| { let t = sup.clone(); tokio::spawn(async move { let mut iv = tokio::time::interval(std::time::Duration::from_millis(20)); loop { iv.tick().await; t.tick(0.02).await; } }) });
        let (mut ws, gen) = common::controller(addr).await;
        let ep = sup.get_observation().await.epoch_id;
        assert_eq!(common::rpc(&mut ws, gen, ep, "/api/v1/torque", serde_json::json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.get_observation().await.epoch_id;
        // With 1.6.1 5 mm temporary reach allowance, Home from far_pose is certified & admitted,
        // while J3 +0.1 (box_max_x deepening) and +20 mm Z (max_reach deepening) are refused with
        // identical structured witnesses across both owners.
        let cases = [
            ("/api/v1/motion/jog", serde_json::json!({"target_positions": j3_jog}), "box_max_x", (exp2, exp2)),
            ("/api/v1/action/move_relative", serde_json::json!({"frame": "base", "d": [0.0, 0.0, 0.02]}), "max_reach", (exp3_msg.as_str(), exp3_rsn)),
        ];
        let mut outs = Vec::new();
        for (path, body, cid, (exp_msg, exp_rsn)) in cases {
            let r = common::rpc(&mut ws, gen, ep, path, body).await;
            assert_eq!((r["type"].as_str(), r["code"].as_str(), r["constraint_id"].as_str()), (Some("command_reject"), Some("WORKSPACE_VIOLATION"), Some(cid)), "{label}: {r}");
            let msg = r["message"].as_str().unwrap().to_string();
            let rsn = r["reason"].as_str().unwrap().to_string();
            assert_eq!((msg.as_str(), rsn.as_str()), (exp_msg, exp_rsn), "{label}: {r}");
            outs.push((cid.to_string(), msg, rsn));
        }
        let home_ack = common::rpc(&mut ws, gen, ep, "/api/v1/motion/home", serde_json::json!({})).await;
        assert_eq!(home_ack["type"], "command_ack", "{label}: Home from far_pose must be admitted: {home_ack}");
        let _ = exp1;
        owner_outputs.push(outs);
        drop(ws);
        if let Some(t) = tick { t.abort(); }
        srv.abort();
        if let Some(h) = exec { h.stop_and_join(); }
    }
    assert_eq!(owner_outputs[0], owner_outputs[1], "legacy and executor messages must match");

    // RT zero-alloc `write_failure_detail_rt` matches allocating formatter on constraint and sweep_budget.
    let eval = armd::chain::WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, cfg.workspace.as_ref().unwrap(), &cfg.camera_mount, cfg.tcp_offset);
    let (mut c0, mut c_j3) = (eval.alloc_buf(), eval.alloc_buf());
    eval.eval_into(&far_pose, &mut c0, "plan").unwrap();
    eval.eval_into(&j3_jog, &mut c_j3, "plan").unwrap();
    let min_d = eval.init_min_depths(&c0);
    let alloc_j3 = eval.check_readonly(&c_j3, &min_d, "plan").unwrap_err();
    let rt_j3 = eval.check_readonly_slice_rt(c_j3.as_slice(), min_d.as_slice(), "plan").unwrap_err();
    let empty_rt = || armd::kinematics::WorkspaceViolationDetail { constraint_id: Some(String::with_capacity(160)), geometry_id: Some(String::with_capacity(128)), violation_phase: Some(String::with_capacity(64)), reason: Some(String::with_capacity(384)) };
    let mut rt_detail = empty_rt();
    eval.write_failure_detail_rt(&rt_j3, &mut rt_detail);
    assert_eq!((&rt_detail.constraint_id, &rt_detail.geometry_id, &rt_detail.reason), (&alloc_j3.detail.constraint_id, &alloc_j3.detail.geometry_id, &alloc_j3.detail.reason));
    let mut rt_stack = Box::new(armd::chain::RtSweepStack::default());
    let (mut md_leg, mut md_rt, mut b_leg, mut b_rt) = (eval.init_min_depths(&c0), eval.init_min_depths(&c0), 1usize, 1usize);
    let leg_b = eval.sweep_linear_step(&far_pose, &cfg.home_positions, &c0, &mut md_leg, &mut b_leg, 1, "end", "sweep").unwrap_err().1;
    let rt_b = eval.sweep_linear_step_slotbuf_rt(&far_pose, &cfg.home_positions, &c0, &mut md_rt, &mut b_rt, 1, "end", "sweep", &mut rt_stack).unwrap_err().1;
    let mut rt_b_detail = empty_rt();
    eval.write_failure_detail_rt(&rt_b, &mut rt_b_detail);
    assert_eq!((rt_b_detail.constraint_id.as_deref(), &rt_b_detail.geometry_id, &rt_b_detail.reason), (Some("sweep_budget"), &leg_b.detail.geometry_id, &leg_b.detail.reason));

    // Max-length 64+64 byte self-collision sweep_budget never truncates Park or jog direction in RT buffer.
    let mut sc_buf = armd::safety::BoundedText::<256>::empty();
    let long_a = "a".repeat(64);
    let long_b = "b".repeat(64);
    let long_cid = format!("self_collision:{long_a}:{long_b}");
    let long_gid = format!("capsule:{long_a}");
    armd::chain::WorkspaceFailure::write_witness(&mut sc_buf, armd::chain::WorkspaceWitness::SweepBudget {
        max_budget: 4000, blocking_cid: Some(&long_cid), blocking_gid: Some(&long_gid), keepout_name: None, start_outside: true,
    });
    assert!(sc_buf.as_str().contains("press Park or make a short jog away from self-collision"), "{}", sc_buf.as_str());

    // RT tracking fallback uses WorkspaceFailure's canonical formatter with evaluator metadata.
    let mut fb_buf = armd::safety::BoundedText::<384>::empty();
    armd::tracking::FallbackStepErr::WorkspaceStepViolation(rt_j3).write_with_evaluator(&mut fb_buf, Some(&eval));
    assert_eq!(fb_buf.as_str(), format!("fallback step violates the workspace: {}", alloc_j3.detail.reason.as_deref().unwrap()));
}
