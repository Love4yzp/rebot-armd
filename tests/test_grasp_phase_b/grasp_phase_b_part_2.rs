
// ============================================================================
// 2. Swept-Joint Pregrasp Fallback + J7 Lock on Both Owners
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_swept_joint_pregrasp_fallback_locks_j7_both_owners() {
    // First compute a deterministic scene where straight Cartesian `start -> pregrasp` hits a
    // keep-out box placed on the Cartesian chord midpoint while swept-joint arcs cleanly around it.
    let (base_cfg, setup) = fast_mounted_config();
    let cam = CamModel::assumed(&base_cfg.arm_model, &setup, &base_cfg.camera_mount);
    let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);

    // Solve camera-down above [0.30, 0.0, 0.30] on the wound-J6 branch (`q0[5] ≈ -5.93 rad`,
    // near the lower J6 limit `-6.2 rad`, identical camera pose & view): straight-line Cartesian
    // `q0 -> pregrasp` hits the J6 limit / branch flip, so `select_adaptive_route` MUST select
    // `PregraspMode::SweptJoint` (`plan_swept_joint_path` with `lock_j7_hold: true`).
    let fk_ins = base_cfg.arm_model.fk(&INSPECT);
    let lens = [0.30, 0.0, 0.30];
    let r0 = grasp::look_down(&fk_ins.r);
    let r = grasp::camera_down(&r0, &cam.rec);
    let off = kinematics::mat_vec(&r, &cam.offset);
    let goal = Pose::new(r, kinematics::sub(&lens, &off));
    let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
    let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
    let mut q0 = [0.0, -1.5, -1.5, 1.7, 1.5, -3.1];
    let mut solved = false;
    for _ in 0..300 {
        let sol = base_cfg.arm_model.solve_dls(&goal, &q0, &lo, &hi, kinematics::PAR.w);
        q0 = sol.q;
        if sol.ok {
            solved = true;
            break;
        }
    }
    assert!(solved, "wound-J6 camera-down start must solve cleanly");
    let start_end = base_cfg.arm_model.fk(&q0);
    let req = adaptive_request(&cam, &start_end, setup.table_z_m, &poly, 0.035);

    let gp = base_cfg.gripper_policy.clone().unwrap();
    let obj_j7 = gp.closed_rad + 0.35 * (gp.open_rad - gp.closed_rad);

    for owner in Owner::BOTH {
        let rig = Rig::start(owner, base_cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
        let mut dry_req = req.clone();
        dry_req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &dry_req).await.fields();
        assert_eq!(dry["reachable"], json!(true), "{owner:?}: {dry:?}");
        assert_eq!(dry["pregrasp_mode"], json!("swept_joint"), "{owner:?}: {dry:?}");

        let planned = rig.plan_adaptive(&req).await.expect("swept-joint adaptive plan");
        assert_eq!(planned.adaptive.as_ref().unwrap().route.pregrasp_mode, PregraspMode::SweptJoint);

        let tx_start = rig.sim.lock().unwrap().tx_log.len();
        let (id, _) = rig.start_adaptive(planned).await.expect("begin swept-joint");
        // Unwinding ~6 rad on J6 + pre_open + insert + close + lift takes ~22 s wall-clock on
        // real-time Executor, so allow a 45 s test wait budget.
        let (state, code, holding) = rig.wait_action_end(id, Duration::from_secs(45)).await;
        assert_eq!((state.as_str(), code.as_deref(), holding), ("done", None, Some(true)), "{owner:?}");

        // Verify J7 stayed identically locked during swept-joint pregrasp and all arm children.
        let log = rig.sim.lock().unwrap().tx_log[tx_start..].to_vec();
        for w in log.windows(2) {
            if !w[0].1 || !w[1].1 {
                continue;
            }
            let arm_d = (0..6).map(|i| (w[1].3[i] - w[0].3[i]).abs()).fold(0.0f32, f32::max);
            let j7_d = (w[1].3[6] - w[0].3[6]).abs();
            if arm_d > 5e-4 {
                assert!(j7_d < 1e-4, "{owner:?}: J7 drifted ({j7_d}) during swept-joint arm motion");
            }
        }
        rig.shutdown();
    }
}

// ============================================================================
// 3. Keep-Outs: Thin Box Piercing Carried-Object Face (All 8 Corners Outside)
//    During Separation & Lift + Mid-Transition Keep-Out + Checked-Only Hints
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_keepout_carried_object_sat_and_checked_only_hints() {
    let (base_cfg, setup) = fast_mounted_config();
    let cam = CamModel::assumed(&base_cfg.arm_model, &setup, &base_cfg.camera_mount);
    let q0_leg = solve_camera_down(&base_cfg, &setup, [0.30, 0.0, 0.26]);
    let poly_leg = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
    let req_leg = adaptive_request(&cam, &base_cfg.arm_model.fk(&q0_leg), setup.table_z_m, &poly_leg, 0.035);

    // At [0.30, 0.0], `thin_sep_rod` only pierces the carried object during separation while
    // legacy insertion clears it, so adaptive admits -top with advisory keep-out (GU-R3 Addendum 1).
    {
        let mut cfg = base_cfg.clone();
        cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
            name: "thin_sep_rod".into(),
            min_m: [0.297, -0.003, 0.050],
            max_m: [0.303, 0.003, 0.062],
        });
        let rig = Rig::start(Owner::Legacy, cfg, setup.clone(), q0_leg, poly_leg.clone(), 0.035, Some(-1.5), false).await;
        let mut dry_req = req_leg.clone();
        dry_req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &dry_req).await.fields();
        assert_eq!(dry["reachable"], json!(true), "thin_sep_rod at 0.30 m should select -top: {dry:?}");
        assert!(dry["selected_candidate"]["id"].as_str().unwrap().ends_with("-top"), "{dry:?}");
        assert_eq!(dry["pregrasp_mode"], json!("legacy"), "{dry:?}");
        assert_eq!(dry["top_advisory"]["code"], json!("WORKSPACE_VIOLATION"), "{dry:?}");
        assert_eq!(dry["top_advisory"]["phase"], json!("separation"), "{dry:?}");
        let planned = rig.plan_adaptive(&req_leg).await.expect("live plan also selects -top");
        assert!(planned.adaptive.is_none() && planned.jaw.is_some());
        rig.shutdown();
    }

    // Move 3a/3b chord keep-out refusal checks to [0.42, 0.0] where legacy is IK_UNREACHABLE while
    // oblique chords succeed without the thin keep-out rods.
    let q0 = solve_camera_down(&base_cfg, &setup, [0.42, 0.0, 0.26]);
    let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
    let start_end = base_cfg.arm_model.fk(&q0);
    let req = adaptive_request(&cam, &start_end, setup.table_z_m, &poly, 0.035);
    {
        let rig = Rig::start(Owner::Legacy, base_cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(-1.5), false).await;
        let mut dry_req = req.clone();
        dry_req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &dry_req).await.fields();
        assert_eq!(dry["legacy"]["reachable"], json!(false), "legacy must refuse at 0.42 m: {dry:?}");
        assert_eq!(dry["reachable"], json!(true), "baseline oblique chord must pass at 0.42 m without thin rods: {dry:?}");
        rig.shutdown();
    }

    // 3a) Thin keep-out piercing the carried object's middle during SEPARATION (+0.03 m above table)
    //     with all 8 object corners outside the thin rod!
    {
        let mut cfg = base_cfg.clone();
        cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
            name: "thin_sep_rod".into(),
            min_m: [0.417, -0.003, 0.050],
            max_m: [0.423, 0.003, 0.062],
        });
        let rig = Rig::start(Owner::Legacy, cfg, setup.clone(), q0, poly.clone(), 0.035, Some(-1.5), false).await;
        let mut dry_req = req.clone();
        dry_req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &dry_req).await.fields();
        assert_eq!(dry["legacy"]["reachable"], json!(false), "legacy refuses at 0.42 m: {dry:?}");
        assert_eq!(dry["reachable"], json!(false), "thin rod piercing carried object during separation must be rejected: {dry:?}");
        assert_eq!(dry["code"], json!("WORKSPACE_VIOLATION"), "3a must refuse WORKSPACE_VIOLATION: {dry:?}");
        assert_eq!(dry["failing_phase"], json!("separation"), "3a must fail in separation phase: {dry:?}");
        assert_eq!(dry["best_refusal"]["code"], json!("WORKSPACE_VIOLATION"), "{dry:?}");
        assert_eq!(dry["best_refusal"]["phase"], json!("separation"), "{dry:?}");
        // Live plan must refuse with exact parity (failing_phase + code) and no legacy-pass hint.
        let err = rig.plan_adaptive(&req).await.err().expect("live plan must also refuse");
        match err {
            ArmError::Detailed { code, details, .. } => {
                assert_eq!(code, "WORKSPACE_VIOLATION");
                assert_eq!(details["failing_phase"], json!("separation"));
                assert!(details.get("hint").is_none(), "no legacy-pass hint: {details:?}");
            }
            other => panic!("expected ArmError::Detailed, got {other:?}"),
        }
        rig.shutdown();
    }

    // 3b) Thin keep-out piercing carried object during LIFT (z = 0.11 m, above separation but below lift_height_m=0.12)
    {
        let mut cfg = base_cfg.clone();
        cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
            name: "thin_lift_rod".into(),
            min_m: [0.417, -0.003, 0.102],
            max_m: [0.423, 0.003, 0.114],
        });
        let rig = Rig::start(Owner::Legacy, cfg, setup.clone(), q0, poly.clone(), 0.035, Some(-1.5), false).await;
        let mut dry_req = req.clone();
        dry_req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &dry_req).await.fields();
        assert_eq!(dry["legacy"]["reachable"], json!(false), "legacy refuses at 0.42 m: {dry:?}");
        assert_eq!(dry["reachable"], json!(false), "thin rod piercing carried object during lift must be rejected: {dry:?}");
        assert_eq!(dry["code"], json!("WORKSPACE_VIOLATION"), "3b must refuse WORKSPACE_VIOLATION: {dry:?}");
        assert_eq!(dry["failing_phase"], json!("lift"), "3b must fail in lift phase: {dry:?}");
        assert_eq!(dry["best_refusal"]["code"], json!("WORKSPACE_VIOLATION"), "{dry:?}");
        assert_eq!(dry["best_refusal"]["phase"], json!("lift"), "{dry:?}");
        let err = rig.plan_adaptive(&req).await.err().expect("live plan must also refuse");
        match err {
            ArmError::Detailed { code, details, .. } => {
                assert_eq!(code, "WORKSPACE_VIOLATION");
                assert_eq!(details["failing_phase"], json!("lift"));
            }
            other => panic!("expected ArmError::Detailed, got {other:?}"),
        }
        rig.shutdown();
    }

    // 3c) No checked alternative -> `hint` MUST be omitted/null (never guess unchecked hints!)
    {
        let mut cfg = base_cfg.clone();
        // Huge keepout blocking EVERYTHING (both legacy and adaptive).
        cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
            name: "total_wall".into(),
            min_m: [0.20, -0.20, 0.01],
            max_m: [0.45, 0.20, 0.22],
        });
        let rig = Rig::start(Owner::Legacy, cfg, setup.clone(), q0_leg, poly_leg.clone(), 0.035, Some(-1.5), false).await;
        let mut dry_req = req_leg.clone();
        dry_req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &dry_req).await.fields();
        assert_eq!(dry["reachable"], json!(false));
        assert_eq!(dry["legacy"]["reachable"], json!(false));
        assert!(dry.get("hint").is_none() || dry["hint"].is_null(), "must NOT emit unchecked hint: {dry:?}");
        let err = rig.plan_adaptive(&req_leg).await.err().expect("must refuse");
        if let ArmError::Detailed { details, .. } = err {
            assert!(details.get("hint").is_none(), "live error must NOT emit unchecked hint: {details:?}");
        } else {
            panic!("expected Detailed error, got {err:?}");
        }
        rig.shutdown();
    }
}

// ============================================================================
// 4. Contact vs Empty (Closed-Jaw Withdrawal) vs Early Obstruction vs Drop
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_empty_early_contact_and_drop_no_retry_both_owners() {
    for owner in Owner::BOTH {
        let (cfg, mut setup) = fast_mounted_config();
        let gp = cfg.gripper_policy.clone().unwrap();
        let obj_j7 = gp.closed_rad + 0.35 * (gp.open_rad - gp.closed_rad);
        let q0 = solve_camera_down(&cfg, &setup, [0.30, 0.0, 0.26]);
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);

        // 4a) Empty grasp -> NOT_HOLDING + closed-jaw withdrawal (NEVER open jaws at contact!)
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, None, false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            let pre_p = planned.adaptive.as_ref().unwrap().route.plan.pregrasp.p;
            let tx_start = rig.sim.lock().unwrap().tx_log.len();
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, holding) = rig.wait_action_end(id, Duration::from_secs(20)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("NOT_HOLDING")), "{owner:?}");
            assert_ne!(holding, Some(true));
            assert_eq!(rig.held_label().await, None);
            // Assert arm withdrew back to pregrasp AND J7 stayed closed (NEVER opened after close)!
            let q_end = rig.measured_positions().await;
            let tcp_end = armd::motion::end_to_tcp(&cfg.arm_model.fk_f32(&q_end).unwrap(), &cfg.active_tool.tcp_offset_m);
            let d_pre = kinematics::norm(&kinematics::sub(&tcp_end.p, &pre_p));
            assert!(d_pre < 0.015, "{owner:?}: empty grasp must withdraw to pregrasp (dist={d_pre:.4})");
            assert!(
                (q_end[6] - gp.closed_rad).abs() < 0.20,
                "{owner:?}: jaws must remain CLOSED during empty withdrawal (got j7={}, closed={})",
                q_end[6],
                gp.closed_rad
            );
            // Check TX log after pre_open reached open_rad and then close reached closed_rad:
            // J7 NEVER moved back toward open_rad during withdrawal!
            let log = rig.sim.lock().unwrap().tx_log[tx_start..].to_vec();
            let first_open = log
                .iter()
                .position(|(_, en, _, q)| *en && (q[6] - gp.open_rad).abs() < 0.30)
                .expect("pre_open must open jaws");
            let first_closed_after_open = log[first_open..]
                .iter()
                .position(|(_, en, _, q)| *en && (q[6] - gp.closed_rad).abs() < 0.15)
                .map(|idx| first_open + idx)
                .expect("close must reach closed_rad after pre_open");
            for (_, en, _, q) in &log[first_closed_after_open..] {
                if *en {
                    assert!(
                        (q[6] - gp.closed_rad).abs() < 0.20,
                        "{owner:?}: jaws opened at contact during NOT_HOLDING recovery! j7={}",
                        q[6]
                    );
                }
            }
            assert_eq!(rig.sim.lock().unwrap().close_transitions, 1, "{owner:?}: NO automatic retry");
            rig.shutdown();
        }

        // 4b) Early unexpected contact outside contact_window_m -> COLLISION + open-jaw withdrawal
        {
            setup.descend_contact_stop_nm = Some(1.5);
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            let route = planned.adaptive.as_ref().unwrap().route.clone();
            rig.sim.lock().unwrap().contact = Some(ContactInject {
                pregrasp_tcp: route.plan.pregrasp.p,
                grasp_tcp: route.plan.grasp.p,
                trigger_from_pregrasp_m: 0.012,
                min_rem_to_grasp_m: route.contact_window_m + 0.010,
                residual_nm: 3.5,
                armed: false,
                fired: false,
            });
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(20)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("COLLISION")), "{owner:?}");
            assert_eq!(rig.held_label().await, None);
            // Jaws never closed, and arm withdrew open-jaw back to pregrasp.
            assert_eq!(rig.sim.lock().unwrap().close_transitions, 0, "{owner:?}: must not close after early collision");
            let q_end = rig.measured_positions().await;
            let tcp_end = armd::motion::end_to_tcp(&cfg.arm_model.fk_f32(&q_end).unwrap(), &cfg.active_tool.tcp_offset_m);
            let d_pre = kinematics::norm(&kinematics::sub(&tcp_end.p, &route.plan.pregrasp.p));
            assert!(d_pre < 0.020, "{owner:?}: early collision must withdraw back to pregrasp (dist={d_pre:.4})");
            rig.shutdown();
            setup.descend_contact_stop_nm = None;
        }

        // 4c) Post-lift drop -> DROPPED with ZERO automatic regrip retry!
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            let drop_z = planned.adaptive.as_ref().unwrap().route.plan.separation.p[2] + 0.01;
            rig.sim.lock().unwrap().drop_after_z = Some(drop_z);
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, holding) = rig.wait_action_end(id, Duration::from_secs(20)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("DROPPED")), "{owner:?}");
            assert_ne!(holding, Some(true));
            assert_eq!(rig.held_label().await, None);
            assert_eq!(
                rig.sim.lock().unwrap().close_transitions,
                1,
                "{owner:?}: adaptive DROPPED must NOT perform automatic regrip retry"
            );
            rig.shutdown();
        }
    }
}

// ============================================================================
// 5. Lease-Free Executor Dry-Run Parity + Budget / Payload Refusal Parity
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_dry_run_parity_and_lease_free_executor() {
    let (cfg, setup) = fast_mounted_config();
    let q0 = solve_camera_down(&cfg, &setup, [0.42, 0.0, 0.26]);
    let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);

    // Enable leases on OWNER_EXECUTOR and run dry_run_task WITHOUT holding a lease!
    let rig = Rig::start(Owner::Executor, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(-1.5), true).await;
    // Release lease so NO client holds the lease while dry_run_task executes.
    let mut dry_req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
    dry_req["dry_run"] = json!(true);

    // 5a) Lease-free Executor adaptive dry-run succeeds and matches live plan!
    let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &dry_req).await.fields();
    assert_eq!(dry["reachable"], json!(true), "{dry:?}");
    assert_eq!(dry["strategy"], json!("adaptive"));
    assert_eq!(dry["outcome"], json!("selected"));

    // 5b) Tight parent timeout_s (while every individual child fits within phase_timeout_s) ->
    //     GRASP_TIMEOUT in failing_phase "budget" (parity!)
    let nom_total = dry["expected_duration_s"].as_f64().unwrap();
    let tight_timeout = (nom_total * 0.75).max(5.0);
    let mut tight_budget = dry_req.clone();
    tight_budget["overrides"] = json!({
        "phase_timeout_s": tight_timeout,
        "timeout_s": tight_timeout
    });
    let dry_to = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &tight_budget).await.fields();
    assert_eq!(dry_to["reachable"], json!(false), "{dry_to:?}");
    assert_eq!(dry_to["code"], json!("GRASP_TIMEOUT"), "{dry_to:?}");
    assert_eq!(dry_to["failing_phase"], json!("budget"), "{dry_to:?}");

    let mut live_tight = tight_budget.clone();
    live_tight.as_object_mut().unwrap().remove("dry_run");
    let err = rig.plan_adaptive(&live_tight).await.err().expect("live must match dry-run budget refusal");
    match err {
        ArmError::Detailed { code, details, .. } => {
            assert_eq!(code, "GRASP_TIMEOUT");
            assert_eq!(details["failing_phase"], json!("budget"));
        }
        other => panic!("expected Detailed GRASP_TIMEOUT, got {other:?}"),
    }

    // 5c) Excess payload_kg (valid range [0, 5] kg, exceeds derated J2 holding torque at 0.42 m) -> LIFT_TORQUE parity
    let mut heavy = dry_req.clone();
    heavy["evidence"]["payload_kg"] = json!(4.5);
    let dry_heavy = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &heavy).await.fields();
    assert_eq!(dry_heavy["reachable"], json!(false), "{dry_heavy:?}");
    assert_eq!(dry_heavy["code"], json!("LIFT_TORQUE"), "{dry_heavy:?}");
    assert_eq!(dry_heavy["failing_phase"], json!("lift"), "{dry_heavy:?}");

    // 5d) Legacy dry-run reports its failing phase without adaptive selection fields.
    let mut legacy_dry = dry_req.clone();
    legacy_dry.as_object_mut().unwrap().remove("strategy");
    let leg = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &legacy_dry).await.fields();
    assert!(!leg.contains_key("strategy") && !leg.contains_key("selected_candidate"), "{leg:?}");
    assert_eq!(leg["failing_phase"], json!("transition"), "{leg:?}");

    rig.shutdown();
}

// ============================================================================
// 6. Stale Target / Generation Change / Displacement / Rotation / Duplicate /
//    Concurrent Revisions + FinishMacro Revision Race on Both Owners
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_revalidation_and_revision_fencing_both_owners() {
    for owner in Owner::BOTH {
        let (cfg, setup) = fast_mounted_config();
        let gp = cfg.gripper_policy.clone().unwrap();
        let obj_j7 = gp.closed_rad + 0.35 * (gp.open_rad - gp.closed_rad);
        let q0 = solve_camera_down(&cfg, &setup, [0.30, 0.0, 0.26]);
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);

        // 6a) Stale / cached frames -> TARGET_LOST before any arm motion
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            rig.vision.state.lock().unwrap().stale_frames = true;
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(10)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_LOST")), "{owner:?}: stale frame");
            rig.shutdown();
        }

        // 6b) Repeated request frame_id (frame_id <= 7) -> TARGET_LOST
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            rig.vision.state.lock().unwrap().repeat_frame_id = Some(7);
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(10)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_LOST")), "{owner:?}: duplicate frame_id");
            rig.shutdown();
        }

        // 6c) model_generation change between preflight and revalidation -> DETECTION_UNAVAILABLE
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            rig.vision.state.lock().unwrap().frame_generation = Some(2);
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(10)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("DETECTION_UNAVAILABLE")), "{owner:?}: model_gen swap");
            rig.shutdown();
        }

        // 6d) Shifted target -> TARGET_DISPLACED
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            rig.vision.state.lock().unwrap().shift_xy = [0.035, 0.0];
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(10)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_DISPLACED")), "{owner:?}: shifted");
            rig.shutdown();
        }

        // 6e) Rotated elongated target (45 deg) -> TARGET_DISPLACED
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            rig.vision.state.lock().unwrap().rotate_deg = 45.0;
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(10)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_DISPLACED")), "{owner:?}: rotated");
            rig.shutdown();
        }

        // 6f) Ambiguous duplicate same-label detection -> TARGET_DISPLACED
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            rig.vision.state.lock().unwrap().duplicate_near = true;
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(10)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("TARGET_DISPLACED")), "{owner:?}: duplicate");
            rig.shutdown();
        }

        // 6g) Concurrent grasp_setup_revision change BEFORE BeginMacro -> PLAN_STALE refusal!
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            rig.bump_grasp_setup_revision().await;
            let err = rig.start_adaptive(planned).await.expect_err("stale revision must refuse BeginMacro");
            let is_plan_stale = matches!(
                err.unwrapped(),
                ArmError::Motion(armd::motion::MotionError::PlanStale(_))
            ) || matches!(
                err.unwrapped(),
                ArmError::Rejected { ref code, .. } | ArmError::Detailed { ref code, .. }
                    if code == "PLAN_STALE"
            );
            assert!(is_plan_stale, "{owner:?}: expected PLAN_STALE, got {err:?}");
            let sel = armd::grasp::take_selection_summary_from_error(&err)
                .expect("PLAN_STALE refusal must preserve adaptive grasp_selection");
            assert_eq!(sel["outcome"], json!("selected"));
            assert!(matches!(sel["selected_route"].as_str(), Some("top_down" | "chord")));
            rig.shutdown();
        }

        // 6h) Concurrent grasp_setup_revision change MID-GRASP -> PLAN_STALE, held NOT set!
        {
            let mut slow_setup = setup.clone();
            slow_setup.post_lift_settle_ms = 250;
            let rig = Rig::start(owner, cfg.clone(), slow_setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, slow_setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            let (id, _) = rig.start_adaptive(planned).await.unwrap();
            tokio::time::sleep(Duration::from_millis(120)).await;
            rig.bump_grasp_setup_revision().await;
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(15)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("PLAN_STALE")), "{owner:?}: mid-grasp revision bump");
            assert_eq!(rig.held_label().await, None, "{owner:?}: held must NOT be committed on revision bump");
            if owner == Owner::Executor {
                assert_eq!(rig.executor_terminal_count(id), 1);
            }
            rig.shutdown();
        }

        // 6i) Direct FinishMacro(Done, HeldUpdate::Set) revision race on BOTH owners:
        //     mutating grasp_setup_revision right before `finish_fenced` MUST refuse Done without
        //     setting `held`, allowing fallback `finish(Failed)` to end the parent ONCE!
        {
            let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let planned = rig.plan_adaptive(&req).await.unwrap();
            let rev = planned.adaptive.as_ref().unwrap().revisions;
            let adm = rig.admission_stamp().await;
            let dl = Instant::now() + Duration::from_secs(30);
            let id = match owner {
                Owner::Legacy => {
                    let mut inner = rig.sup.inner().write().await;
                    let admitted = inner.check_admission(adm).unwrap();
                    SupervisorInner::begin_macro(admitted, "grasp", &planned.input, None).unwrap()
                }
                Owner::Executor => {
                    let h = rig.handle.as_ref().unwrap();
                    let snap = ActionSnapshot::capture(&rig.sup, adm, dl).await.unwrap();
                    let mut spec = grasp::begin_macro_spec(&planned, h.boot(), 7, Some(6), dl).unwrap();
                    spec.admission_request_id = adm.request_id;
                    let mut stamp = snap.stamp;
                    stamp.grasp_setup_revision = Some(rev.grasp_setup_revision);
                    stamp.gripper_calib_revision = Some(rev.gripper_calib_revision);
                    stamp.calibration_revision = Some(rev.calibration_revision);
                    stamp.power_budget_revision = Some(rev.power_budget_revision);
                    armd::macro_action::begin_macro_executor(&rig.sup, &stamp, spec, dl)
                        .await
                        .unwrap()
                        .0
                }
            };
            // Now bump grasp_setup_revision BEFORE calling finish_fenced(Done, HeldUpdate::Set)!
            rig.bump_grasp_setup_revision().await;
            let ctx = armd::macro_action::MacroCtx {
                sup: rig.sup.clone(),
                id,
                stamp: adm,
                deadline: dl,
                phase_timeout_s: 30.0,
                timeout_code: "GRASP_TIMEOUT",
                timeout_message: "timeout".into(),
            };
            let res = ctx
                .finish_fenced(
                    FinishState::Done,
                    None,
                    None,
                    Some(true),
                    Some(0.4),
                    HeldUpdate::Set {
                        label: armd::model::HolderLabel::new("banana"),
                        spill_safe: false,
                    },
                    Some(rev),
                )
                .await;
            assert_eq!(res, Err("PLAN_STALE"), "{owner:?}: fenced FinishMacro(Done) must refuse PLAN_STALE");
            assert_eq!(rig.held_label().await, None, "{owner:?}: refused FinishMacro(Done) must NOT commit held");
            if owner == Owner::Executor {
                assert_eq!(rig.executor_terminal_count(id), 0, "no terminal emitted on refused FinishMacro");
            }
            // Fallback failed finish terminates parent exactly once with HeldUpdate::Clear.
            ctx.finish(
                FinishState::Failed,
                Some("PLAN_STALE"),
                Some("revision raced".into()),
                Some(false),
                None,
                HeldUpdate::Clear,
            )
            .await;
            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(5)).await;
            assert_eq!((state.as_str(), code.as_deref()), ("failed", Some("PLAN_STALE")), "{owner:?}");
            assert_eq!(rig.held_label().await, None);
            if owner == Owner::Executor {
                assert_eq!(rig.executor_terminal_count(id), 1, "exactly one terminal after fallback finish");
            }
            let _ = FinishMacroSpec::done(ActionId(id), armd::rt_core::broker::BootId(0));
            rig.shutdown();
        }
    }
}

// ============================================================================
// 7. Boundary Stop / E-Stop / Fault / LeaseLoss / Timeout Matrix (Both Owners)
//    Single Terminal + Zero Motion TX After Effective Cutoff
// ============================================================================

#[derive(Debug, Clone, Copy)]
enum BoundaryEvent {
    Stop,
    EStop,
    Fault,
    BusLoss,
    LeaseLoss,
    Timeout,
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_boundary_stop_estop_fault_lease_timeout_matrix_both_owners() {
    let events = [
        BoundaryEvent::Stop,
        BoundaryEvent::EStop,
        BoundaryEvent::Fault,
        BoundaryEvent::BusLoss,
        BoundaryEvent::LeaseLoss,
        BoundaryEvent::Timeout,
    ];
    for owner in Owner::BOTH {
        for ev in events {
            let (cfg, mut setup) = fast_mounted_config();
            // Slow arm slightly so the active child is reliably in flight when we inject the event.
            setup.approach_speed_mps = 0.04;
            setup.descend_speed_mps = 0.04;
            setup.settle_delay_s = 0.01;
            let gp = cfg.gripper_policy.clone().unwrap();
            let obj_j7 = gp.closed_rad + 0.35 * (gp.open_rad - gp.closed_rad);
            let q0 = solve_camera_down(&cfg, &setup, [0.30, 0.0, 0.26]);
            let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
            let need_lease = matches!(ev, BoundaryEvent::LeaseLoss | BoundaryEvent::Stop);

            let rig = Rig::start_with_pos_force(
                owner,
                cfg.clone(),
                setup.clone(),
                q0,
                poly.clone(),
                0.035,
                Some(obj_j7),
                need_lease,
                true,
            )
            .await;
            let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
            let (planned, adm) = rig.plan_and_stamp_adaptive(&req).await.unwrap();

            // Subscribe to lossless Legacy action terminals BEFORE BeginMacro so we assert exact
            // terminal count == 1 on BOTH Legacy and Executor (not merely liveness).
            let legacy_terminals = Arc::new(Mutex::new(Vec::<u64>::new()));
            let _term_sub = if owner == Owner::Legacy {
                let log_t = Arc::clone(&legacy_terminals);
                Some(rig.sup.test_subscribe_action_terminals(move |obs| {
                    if let Some(a) = obs.action.as_ref() {
                        if a.state != "running" {
                            log_t.lock().unwrap().push(a.id);
                        }
                    }
                    true
                }))
            } else {
                None
            };

            let id = match ev {
                BoundaryEvent::Timeout => {
                    // Use production `BeginMacroSpec` + short deadline on BOTH Legacy and Executor
                    // (900 ms lets `pregrasp` begin moving well past 0.005 rad while firing
                    // `GRASP_TIMEOUT` mid-child on the 0.04 m/s transition).
                    let short_dl = Instant::now() + Duration::from_millis(900);
                    match owner {
                        Owner::Legacy => {
                            let mut inner = rig.sup.inner().write().await;
                            let ws_rev = planned.adaptive.as_ref().unwrap().revisions.workspace_revision;
                            let boot = OwnerCheckCtx::for_legacy(&inner).boot;
                            let mut spec =
                                grasp::begin_macro_spec(&planned, boot, 7, Some(6), short_dl)
                                    .unwrap();
                            spec.admission_request_id = adm.request_id;
                            let admitted = inner.check_admission(adm).unwrap();
                            let aid = install_begin_macro_admitted(
                                admitted,
                                &spec,
                                Some(ws_rev),
                                None,
                                None,
                            )
                            .unwrap();
                            drop(inner);
                            grasp::spawn_with_deadline(
                                rig.sup.clone(),
                                rig.vision.clone(),
                                aid,
                                planned,
                                adm,
                                short_dl,
                            );
                            aid
                        }
                        Owner::Executor => {
                            let h = rig.handle.as_ref().unwrap();
                            let snap = ActionSnapshot::capture(
                                &rig.sup,
                                adm,
                                Instant::now() + DEFAULT_ACTION_DEADLINE,
                            )
                            .await
                            .unwrap();
                            let mut spec =
                                grasp::begin_macro_spec(&planned, h.boot(), 7, Some(6), short_dl)
                                    .unwrap();
                            spec.admission_request_id = adm.request_id;
                            let rev = planned.adaptive.as_ref().unwrap().revisions;
                            let mut stamp = snap.stamp;
                            stamp.grasp_setup_revision = Some(rev.grasp_setup_revision);
                            stamp.gripper_calib_revision = Some(rev.gripper_calib_revision);
                            stamp.calibration_revision = Some(rev.calibration_revision);
                            stamp.power_budget_revision = Some(rev.power_budget_revision);
                            let (aid, _) = armd::macro_action::begin_macro_executor(
                                &rig.sup,
                                &stamp,
                                spec,
                                Instant::now() + DEFAULT_ACTION_DEADLINE,
                            )
                            .await
                            .unwrap();
                            grasp::spawn_with_deadline(
                                rig.sup.clone(),
                                rig.vision.clone(),
                                aid,
                                planned,
                                adm,
                                short_dl,
                            );
                            aid
                        }
                    }
                }
                _ => rig.start_adaptive_with_stamp(planned, adm).await.unwrap().0,
            };

            // Wait deterministically until the first arm child (`pregrasp`) has actually moved!
            let move_dl = Instant::now() + Duration::from_secs(2);
            let mut moved = 0.0f32;
            while Instant::now() < move_dl {
                let q = rig.measured_positions().await;
                moved = (0..6)
                    .map(|i| (q[i] - q0[i] as f32).abs())
                    .fold(0.0f32, f32::max);
                if moved > 0.005 {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(
                moved > 0.005,
                "{owner:?} / {ev:?}: arm child never began moving before boundary injection (moved={moved})"
            );

            // Inject boundary event.
            match ev {
                BoundaryEvent::Stop => {
                    match owner {
                        Owner::Legacy => {
                            let mut inner = rig.sup.inner().write().await;
                            inner.stop_motion();
                        }
                        Owner::Executor => {
                            let auth = rig.sup.hub().latest().unwrap().rt.owner.authority;
                            let out = rig
                                .sup
                                .urgent_stop(UrgentStop {
                                    connection: armd::model::HolderLabel::new("connection:41"),
                                    lease_generation: auth.lease_generation,
                                    epoch: Some(auth.epoch),
                                    request_id: 900,
                                    request_id_valid: true,
                                    body_error: None,
                                })
                                .await
                                .expect("executor urgent_stop");
                            assert!(
                                matches!(out, armd::rt_core::urgent::UrgentStopOutcome::Applied { .. }),
                                "executor urgent_stop must apply, got {out:?}"
                            );
                        }
                    }
                }
                BoundaryEvent::EStop => {
                    rig.sup.trigger_e_stop_checked().await.unwrap();
                }
                BoundaryEvent::Fault => {
                    rig.sim.lock().unwrap().fault_temperature = Some(cfg.max_temperature + 10.0);
                }
                BoundaryEvent::BusLoss => {
                    rig.sim.lock().unwrap().inject_fault = true;
                }
                BoundaryEvent::LeaseLoss => {
                    match owner {
                        Owner::Legacy => {
                            let mut inner = rig.sup.inner().write().await;
                            let _ = inner.release_lease_for_connection("connection:41");
                        }
                        Owner::Executor => {
                            let h = rig.handle.as_ref().unwrap();
                            let auth = rig.sup.hub().latest().unwrap().rt.owner.authority;
                            let ch = ConnectionHandle::from_ws_id(rig.conn_id).unwrap();
                            h.broker()
                                .lock()
                                .unwrap()
                                .submit(
                                    ClientId(rig.conn_id),
                                    901,
                                    auth,
                                    Instant::now() + Duration::from_secs(2),
                                    Submit::Lease(LeaseRequest::Release(LeaseRelease {
                                        connection: ch,
                                        generation: auth.lease_generation,
                                    })),
                                )
                                .unwrap();
                        }
                    }
                }
                BoundaryEvent::Timeout => {
                    // Let the short deadline expire naturally.
                }
            }

            let (state, code, _) = rig.wait_action_end(id, Duration::from_secs(10)).await;
            assert_ne!(state, "done", "{owner:?} / {ev:?}: must not complete normally");
            if matches!(ev, BoundaryEvent::Timeout) {
                assert_eq!(
                    code.as_deref(),
                    Some("GRASP_TIMEOUT"),
                    "{owner:?}: expected GRASP_TIMEOUT, got ({state}, {code:?})"
                );
            }
            assert_eq!(rig.held_label().await, None, "{owner:?} / {ev:?}: held must stay None");

            // For faults the first over-limit or failed owner read defines the cutoff.
            // It is recorded under the same mutex as TX. Other events use terminal
            // observation. Observe another 80 ms for output after each cutoff.
            let (cutoff_idx, pf_cutoff_idx) = {
                let s = rig.sim.lock().unwrap();
                if matches!(ev, BoundaryEvent::Fault | BoundaryEvent::BusLoss) {
                    s.fault_cutoff.expect("owner must observe the injected feedback fault")
                } else {
                    (s.tx_log.len(), s.pf_intent_log.len())
                }
            };
            tokio::time::sleep(Duration::from_millis(80)).await;
            let (post_tx, post_pf, fault_motion_attempts, held_pose, enabled) = {
                let s = rig.sim.lock().unwrap();
                (
                    s.tx_log[cutoff_idx..].to_vec(),
                    s.pf_intent_log[pf_cutoff_idx..].to_vec(),
                    s.fault_motion_attempts,
                    s.last_feedback_pose,
                    s.enabled,
                )
            };
            assert!(
                post_pf
                    .iter()
                    .all(|(_, k, stale, _)| !matches!(k, PosForceIntentKind::Target { .. }) || *stale),
                "{owner:?} / {ev:?}: active PosForce Target emitted after cutoff! {post_pf:?}"
            );
            match ev {
                BoundaryEvent::EStop => {
                    assert!(
                        post_tx.iter().all(|(_, en, is_hold, _)| !*en || *is_hold),
                        "{owner:?} / {ev:?}: non-hold motion TX continued after E-stop cutoff ({} entries)",
                        post_tx.len()
                    );
                    for w in post_tx.windows(2) {
                        let step = (0..7)
                            .map(|i| (w[1].3[i] - w[0].3[i]).abs())
                            .fold(0.0f32, f32::max);
                        assert!(step < 1e-4, "{owner:?} / EStop: position stepped ({step}) after cutoff");
                    }
                }
                BoundaryEvent::Fault => {
                    let obs = rig.sup.get_observation().await;
                    assert!(matches!(
                        obs.safety_state,
                        armd::safety::SafetyState::Fault(armd::safety::FaultReason::ThermalTrip { .. })
                    ), "{owner:?}: expected ThermalTrip");
                    assert!(!enabled, "{owner:?}: protective disable must reach the driver");
                    assert!(
                        post_tx.iter().all(|(_, en, _, _)| !*en),
                        "{owner:?} / {ev:?}: enabled TX continued after Fault cutoff ({} entries)",
                        post_tx.len()
                    );
                }
                BoundaryEvent::BusLoss => {
                    let obs = rig.sup.get_observation().await;
                    assert!(matches!(
                        obs.safety_state,
                        armd::safety::SafetyState::Fault(armd::safety::FaultReason::BusLoss)
                    ), "{owner:?}: expected BusLoss");
                    assert!(enabled, "{owner:?}: BusLoss must retain holding torque");
                    assert_eq!(obs.commanded_positions.len(), held_pose.len());
                    for (commanded, held) in obs.commanded_positions.iter().zip(held_pose) {
                        assert!((commanded - held).abs() < 1e-4, "{owner:?}: BusLoss changed the commanded hold pose");
                    }
                    assert_eq!(
                        fault_motion_attempts, 0,
                        "{owner:?}: enabled motion reached the transport after BusLoss cutoff"
                    );
                    for (_, en, is_hold, target) in &post_tx {
                        if *en {
                            assert!(*is_hold, "{owner:?}: only holds may follow BusLoss");
                            let step = target.iter().zip(held_pose).map(|(q, held)| (q - held).abs())
                                .fold(0.0f32, f32::max);
                            assert!(step < 1e-4, "{owner:?}: hold stepped ({step}) after BusLoss");
                        }
                    }
                }
                BoundaryEvent::Stop | BoundaryEvent::LeaseLoss | BoundaryEvent::Timeout => {
                    for w in post_tx.windows(2) {
                        if w[0].1 && w[1].1 {
                            let step = (0..7)
                                .map(|i| (w[1].3[i] - w[0].3[i]).abs())
                                .fold(0.0f32, f32::max);
                            assert!(
                                step < 1e-4,
                                "{owner:?} / {ev:?}: motion TX step {step} after effective cutoff!"
                            );
                        }
                    }
                }
            }

            if owner == Owner::Executor {
                assert_eq!(
                    rig.executor_terminal_count(id),
                    1,
                    "{owner:?} / {ev:?}: parent macro MUST end exactly once"
                );
            } else {
                let count = legacy_terminals
                    .lock()
                    .unwrap()
                    .iter()
                    .filter(|&&aid| aid == id)
                    .count();
                assert_eq!(
                    count, 1,
                    "Legacy / {ev:?}: parent macro MUST publish exactly one lossless terminal (got {count})"
                );
                assert!(
                    !rig.sup.inner().read().await.macro_alive(id),
                    "legacy macro must not stay alive after {ev:?}"
                );
            }
            let _ = AtomicUsize::new(0);
            rig.shutdown();
        }
    }
}

// ============================================================================
// 8. PosForce Active J7 Intent-Only Ownership + `lock_j7_hold` + Approach Refusal
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_pos_force_j7_intent_only_and_approach_lock_refusal_both_owners() {
    for owner in Owner::BOTH {
        let (cfg, setup) = fast_mounted_config();
        let gp = cfg.gripper_policy.clone().unwrap();
        let obj_j7 = gp.closed_rad + 0.35 * (gp.open_rad - gp.closed_rad);
        let q0 = solve_camera_down(&cfg, &setup, [0.42, 0.0, 0.26]);
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);

        let rig = Rig::start_with_pos_force(
            owner,
            cfg.clone(),
            setup.clone(),
            q0,
            poly.clone(),
            0.035,
            Some(obj_j7),
            false,
            true,
        )
        .await;
        let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
        let (planned, adm) = rig.plan_and_stamp_adaptive(&req).await.expect("adaptive plan");

        let (tx_start, pf_start) = {
            let s = rig.sim.lock().unwrap();
            (s.tx_log.len(), s.pf_intent_log.len())
        };
        let (id, _) = rig.start_adaptive_with_stamp(planned, adm).await.expect("begin adaptive");
        let (state, code, holding) = rig.wait_action_end(id, Duration::from_secs(20)).await;
        assert_eq!(
            (state.as_str(), code.as_deref(), holding),
            ("done", None, Some(true)),
            "{owner:?}: PosForce adaptive grasp must succeed with holding=true"
        );
        assert_eq!(rig.held_label().await.as_deref(), Some("banana"), "{owner:?}");

        let pf_log = rig.sim.lock().unwrap().pf_intent_log[pf_start..].to_vec();
        let tx_log = rig.sim.lock().unwrap().tx_log[tx_start..].to_vec();
        let target_count = pf_log
            .iter()
            .filter(|(_, k, stale, _)| !*stale && matches!(k, PosForceIntentKind::Target { .. }))
            .count();
        let hold_count = pf_log
            .iter()
            .filter(|(_, k, _, _)| matches!(k, PosForceIntentKind::Hold | PosForceIntentKind::Stop))
            .count();
        assert!(
            target_count >= 5 && hold_count >= 10,
            "{owner:?}: expected both Target ({target_count}) and Hold ({hold_count}) PosForce intents"
        );
        // On EVERY tick where the arm joints stepped (> 5e-4 rad), the PosForce J7 emitter MUST
        // have emitted Hold/Stop (NEVER an active Target!), proving J7 moves ONLY inside GripperMotion!
        for w in pf_log.windows(2) {
            let arm_d = (0..6)
                .map(|i| (w[1].3[i] - w[0].3[i]).abs())
                .fold(0.0f32, f32::max);
            if arm_d > 5e-4 {
                assert!(
                    !matches!(w[1].1, PosForceIntentKind::Target { .. }) || w[1].2,
                    "{owner:?}: PosForce emitted active Target while arm moved (arm_d={arm_d})!"
                );
            }
        }
        let _ = tx_log;

        // Also assert `lock_j7_hold: true` + `approach_leg` / `approach_then` is refused with
        // `INVALID_COMMAND` on BOTH owners!
        let q_cur = rig.measured_positions().await;
        let q_cur6 = [
            f64::from(q_cur[0]),
            f64::from(q_cur[1]),
            f64::from(q_cur[2]),
            f64::from(q_cur[3]),
            f64::from(q_cur[4]),
            f64::from(q_cur[5]),
        ];
        let mut q_goal6 = q_cur6;
        q_goal6[0] += 0.04;
        let mut q_goal7 = q_cur;
        q_goal7[0] = q_goal6[0] as f32;

        match owner {
            Owner::Legacy => {
                let inp = {
                    let inner = rig.sup.inner().read().await;
                    inner.plan_input_in(armd::motion::GoalFrame::Tcp).unwrap()
                };
                let swept = armd::grasp_select::feasibility::plan_swept_joint_path(
                    &inp,
                    q_goal6,
                    &[[0.0, 0.0, 0.0]],
                    -1.0,
                )
                .unwrap();
                let mut inner = rig.sup.inner().write().await;
                let stamp_l = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp_l).unwrap();
                let pid = SupervisorInner::begin_macro(admitted, "grasp", &inp, None).unwrap();
                let owner_ctx = OwnerCheckCtx::for_legacy(&inner);
                let req_stamp = ActionStamp {
                    arm: owner_ctx.arm,
                    boot: owner_ctx.boot,
                    admission: stamp_l.for_macro_child(),
                    config_revision: inner.workspace_revision,
                    calibration_revision: None,
                    poses_revision: None,
                    sequences_revision: None,
                    grasp_setup_revision: None,
                    gripper_calib_revision: None,
                    power_budget_revision: None,
                    parent_generation: pid,
                    deadline: Instant::now() + DEFAULT_ACTION_DEADLINE,
                };
                let dummy_seg = armd::trajectory::MultiJointQuinticTrajectory::new(
                    &q_cur,
                    &q_goal7,
                    &[0.0; 7],
                    &[0.0; 7],
                    0.5,
                )
                .unwrap();
                let mut target8 = [0.0f32; 8];
                target8[..7].copy_from_slice(&q_goal7);
                let payload = MacroChildPayload::LegacyCartesian {
                    spec: ChildSpec {
                        ticket: ChildTicket { parent: ActionId(pid), child_seq: 1 },
                        timeout_s: 10.0,
                        timeout_code: "GRASP_TIMEOUT",
                        contact: None,
                    },
                    start: q_cur.to_vec(),
                    input: inp,
                    resolved: ResolvedCartesianLegs {
                        path: swept,
                        approach_leg: Some(PreparedApproachLeg {
                            seg: dummy_seg,
                            target: q_goal7.to_vec(),
                            power_scale: None,
                            staged: StagedQuinticLeg {
                                target: target8,
                                duration_s: 0.5,
                                power_scale: None,
                            },
                        }),
                        outcome: None,
                        expected_duration_s: 1.0,
                    },
                    lock_j7_hold: true,
                };
                let res = install_macro_child(&mut inner, &req_stamp, &owner_ctx, false, payload);
                assert!(
                    matches!(res, Err(ArmError::Rejected { ref code, .. }) if code == "INVALID_COMMAND")
                        || matches!(res, Err(ArmError::Motion(armd::motion::MotionError::InvalidCommand(_)))),
                    "Legacy must refuse lock_j7_hold=true with approach_leg=Some: {res:?}"
                );
                inner.finish_macro(pid, "cancelled", None, None, None, None);
            }
            Owner::Executor => {
                let h = rig.handle.as_ref().unwrap();
                let boot = h.boot();
                let adm_e = rig.admission_stamp().await;
                let snap = ActionSnapshot::capture(
                    &rig.sup,
                    adm_e,
                    Instant::now() + DEFAULT_ACTION_DEADLINE,
                )
                .await
                .unwrap();
                let inp = snap.plan_input_in(armd::motion::GoalFrame::Tcp).unwrap();
                let swept = armd::grasp_select::feasibility::plan_swept_joint_path(
                    &inp,
                    q_goal6,
                    &[[0.0, 0.0, 0.0]],
                    -1.0,
                )
                .unwrap();
                let begin = armd::rt_core::requests::actions::BeginMacroSpec::new(
                    armd::rt_core::requests::actions::MacroKind::Grasp,
                    boot,
                );
                let (pid, _) = armd::macro_action::begin_macro_executor(
                    &rig.sup,
                    &snap.stamp,
                    begin,
                    Instant::now() + DEFAULT_ACTION_DEADLINE,
                )
                .await
                .unwrap();
                let snap2 = ActionSnapshot::capture(
                    &rig.sup,
                    adm_e,
                    Instant::now() + DEFAULT_ACTION_DEADLINE,
                )
                .await
                .unwrap();
                let mut slot = prepare_child_cartesian_slot_with_options(
                    &snap2.commanded_positions,
                    &swept,
                    None,
                    None,
                    true,
                    ChildSpec {
                        ticket: ChildTicket { parent: ActionId(pid), child_seq: 1 },
                        timeout_s: 10.0,
                        timeout_code: "GRASP_TIMEOUT",
                        contact: None,
                    },
                )
                .unwrap();
                // Inject a forbidden `approach_then` into the `lock_j7_hold: true` slot and submit!
                if let Primitive::Action(StagedAction::Cartesian {
                    ref mut approach_then, ..
                }) = slot.primitive
                {
                    let mut target = [0.0f32; 8];
                    target[..7].copy_from_slice(&q_goal7);
                    *approach_then = Some(StagedQuinticLeg {
                        target,
                        duration_s: 0.5,
                        power_scale: None,
                    });
                }
                let mut auth = snap2.owner.authority;
                auth.parent_generation = pid;
                let w = |dst: &mut PlanSlot| *dst = slot.clone();
                let req_id = h
                    .broker()
                    .lock()
                    .unwrap()
                    .submit(
                        ClientId(rig.conn_id),
                        777,
                        auth,
                        Instant::now() + DEFAULT_ACTION_DEADLINE,
                        Submit::Action(ActionSubmit::InstallChild {
                            write: &w,
                            prepared_boot: boot,
                            check_workspace_revision: false,
                            calibration_revision: None,
                            grasp_setup_revision: None,
                            gripper_calib_revision: None,
                            power_budget_revision: None,
                        }),
                    )
                    .unwrap();
                let dl = Instant::now() + Duration::from_secs(2);
                let mut refused_code: Option<&'static str> = None;
                while Instant::now() < dl {
                    h.pump_broker_replies();
                    if let Some(c) = rig.sink_replies.lock().unwrap().iter().find_map(|(_, r)| match r {
                        Reply::Refused { request, code, .. } if *request == req_id => Some(*code),
                        _ => None,
                    }) {
                        refused_code = Some(c);
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                assert_eq!(
                    refused_code,
                    Some("INVALID_COMMAND"),
                    "Executor must refuse lock_j7_hold=true with approach_then=Some"
                );
            }
        }
        rig.shutdown();
    }
}
