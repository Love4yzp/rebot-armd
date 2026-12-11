
#[tokio::test]
async fn m6_stream_contact_speed_invalidates_commissioning_and_m8_rejects_non_string_parquet_meta() {
    // M6: Changing base profile stream_contact_speed_rad_s invalidates prior commissioning.
    let comm_dir = tempfile::tempdir().unwrap();
    let comm_file = comm_dir.path().join("tool_commissioning.json");
    let pack: ToolPackConfig = serde_json::from_str(FINRAY_PACK_JSON).unwrap();
    let base1 = ArmConfig::rebot_dm();
    let mut base2 = base1.clone();
    base2.gripper_policy.as_mut().unwrap().stream_contact_speed_rad_s = Some(0.15);
    let cfg1 = tool::apply_tool_overlay(&base1, &pack).unwrap();
    let cfg2 = tool::apply_tool_overlay(&base2, &pack).unwrap();
    assert_ne!(cfg1.active_tool.config_digest, cfg2.active_tool.config_digest);
    let sup1 = Arc::new(ArmSupervisor::new(cfg1.clone()));
    {
        let mut inner = sup1.inner().write().await;
        inner.tool_commissioning_path = Some(comm_file.clone());
    }
    let prep = {
        let inner = sup1.inner().read().await;
        tool::prepare_commissioning_confirm(
            &inner,
            &json!({
                "confirm": true,
                "tool_id": cfg1.active_tool.id,
                "tool_config_digest": cfg1.active_tool.config_digest
            }),
            false,
        )
        .unwrap()
    };
    prep.write.unwrap().run().await.unwrap();
    let sup2 = Arc::new(ArmSupervisor::new(cfg2));
    tool::load_commissioning_into(&sup2, &comm_file).await;
    assert!(
        sup2.inner().read().await.config.active_tool.commissioning_required,
        "changing stream_contact_speed_rad_s must invalidate old commissioning"
    );

    // M8: Non-string tool_id / tool_config_digest in Parquet rebot.episode metadata must be rejected.
    let mut kv_bad_tid = std::collections::HashMap::new();
    kv_bad_tid.insert("rebot.episode".to_string(), r#"{"tool_id": 42}"#.to_string());
    assert!(armd::recording::import::extract_embedded_provenance(&kv_bad_tid)
        .unwrap_err()
        .contains("tool_id"));

    let mut kv_bad_dig = std::collections::HashMap::new();
    kv_bad_dig.insert("rebot.episode".to_string(), r#"{"tool_config_digest": []}"#.to_string());
    assert!(armd::recording::import::extract_embedded_provenance(&kv_bad_dig)
        .unwrap_err()
        .contains("tool_config_digest"));

    // R2 M4: Explicit JSON null for tool_id or tool_config_digest in rebot.episode must be rejected,
    // while genuine legacy rebot.episode omitting both keys still succeeds.
    for null_json in [
        r#"{"tool_id": null, "tool_config_digest": null}"#,
        r#"{"tool_id": null}"#,
        r#"{"tool_config_digest": null}"#,
    ] {
        let mut kv_null = std::collections::HashMap::new();
        kv_null.insert("rebot.episode".to_string(), null_json.to_string());
        assert!(
            armd::recording::import::extract_embedded_provenance(&kv_null).is_err(),
            "{null_json} must be rejected"
        );
    }
    let mut kv_legacy = std::collections::HashMap::new();
    kv_legacy.insert("rebot.episode".to_string(), r#"{"id":"legacy_ep","units":"rad"}"#.to_string());
    let legacy_emb = armd::recording::import::extract_embedded_provenance(&kv_legacy).unwrap();
    assert_eq!(legacy_emb.tool_id, None);
    assert_eq!(legacy_emb.tool_config_digest, None);
}

#[tokio::test]
async fn r3_m4_settle_ms_changes_digest_and_invalidates_commissioning() {
    let comm_dir = tempfile::tempdir().unwrap();
    let comm_file = comm_dir.path().join("tool_commissioning.json");
    let pack: ToolPackConfig = serde_json::from_str(FINRAY_PACK_JSON).unwrap();
    let base1 = ArmConfig::rebot_dm();
    let mut base2 = base1.clone();
    base2.gripper_policy.as_mut().unwrap().settle_ms = 650;
    let cfg1 = tool::apply_tool_overlay(&base1, &pack).unwrap();
    let cfg2 = tool::apply_tool_overlay(&base2, &pack).unwrap();
    assert_ne!(cfg1.active_tool.config_digest, cfg2.active_tool.config_digest);

    let sup1 = Arc::new(ArmSupervisor::new(cfg1.clone()));
    {
        let mut inner = sup1.inner().write().await;
        inner.tool_commissioning_path = Some(comm_file.clone());
    }
    let prep = {
        let inner = sup1.inner().read().await;
        tool::prepare_commissioning_confirm(
            &inner,
            &json!({
                "confirm": true,
                "tool_id": cfg1.active_tool.id,
                "tool_config_digest": cfg1.active_tool.config_digest
            }),
            false,
        )
        .unwrap()
    };
    prep.write.unwrap().run().await.unwrap();

    // Same settle_ms loads as commissioned; modified settle_ms invalidates commissioning.
    let sup_same = Arc::new(ArmSupervisor::new(cfg1));
    tool::load_commissioning_into(&sup_same, &comm_file).await;
    assert!(!sup_same.inner().read().await.config.active_tool.commissioning_required);

    let sup_changed = Arc::new(ArmSupervisor::new(cfg2));
    tool::load_commissioning_into(&sup_changed, &comm_file).await;
    assert!(
        sup_changed.inner().read().await.config.active_tool.commissioning_required,
        "changing settle_ms must invalidate old commissioning"
    );
}

#[test]
fn r3_minor1_place_table_violation_preserves_actual_point_value_and_bound() {
    let mut cfg = finray_cfg();
    cfg.active_tool.commissioning_required = false;
    let (lo, hi): ([f64; 6], [f64; 6]) = (
        std::array::from_fn(|i| cfg.limits[i].min_position as f64),
        std::array::from_fn(|i| cfg.limits[i].max_position as f64),
    );
    let r_rolled = kinematics::rpy_to_r(std::f64::consts::FRAC_PI_2, 0.0, 0.0);
    let end_goal = cfg.tcp_to_end(&Pose::new(r_rolled, [0.26, 0.0, 0.28]));
    let sol = cfg.arm_model.solve_dls(&end_goal, &[0.0, -1.167, -1.565, 1.435, 0.0, 0.0], &lo, &hi, kinematics::PAR.w);
    assert!(sol.ok);
    let q_start: [f32; 7] = std::array::from_fn(|i| if i < 6 { sol.q[i] as f32 } else { 0.0 });

    let mut inner = common::sim_at(cfg, &q_start);
    inner.set_grasp_setup(GraspSetup { table_z_m: 0.190, ..GraspSetup::default() });
    let snap = common::action_snapshot(&inner);
    let pending = armd::place::prepare_from_snapshot(
        &snap,
        &json!({
            "position": [0.26, 0.0, 0.25],
            "orientation": {"rpy": [0.0, 0.0, 0.0]},
            "approach_height_m": 0.04,
        }),
        snap.owner.authority.epoch,
    )
    .unwrap();
    let err = armd::place::plan(pending).unwrap_err();
    match err {
        ArmError::Motion(armd::motion::MotionError::WorkspaceViolation { s, point, value, bound, .. }) => {
            let expected_bound = 0.190 + armd::grasp::TABLE_CLEARANCE_M;
            assert!((bound - expected_bound).abs() < 1e-6, "expected effective table+clearance bound {expected_bound}, got {bound}");
            assert!(value < bound, "expected measured height {value} < bound {bound}");
            assert!(value != 0.0 && bound != 0.0, "must not emit placeholder zero metrics: value={value}, bound={bound}");
            assert!(point > 0, "rolled finray lateral point (not point 0) should trigger violation, got point={point}, s={s}");
        }
        other => panic!("expected WorkspaceViolation, got {other:?}"),
    }
}

#[test]
fn r4_m1_commissioning_caps_joint_path_same_side_final_approach_velocity() {
    let mut cfg = finray_cfg();
    assert!(cfg.active_tool.commissioning_required);
    // High backlash_approach speed_rad_s (0.5) must still be capped by speed_scale (0.2)
    // during commissioning on BOTH the main quintic leg and the final approach leg.
    cfg.backlash_approach = Some(armd::backlash::BacklashApproach {
        enabled: true,
        applies_to: vec!["move_to_precise".into()],
        delta_deg: 2.0,
        speed_rad_s: 0.5,
        joints: None,
    });
    let mut inner = common::sim_at(cfg.clone(), &INSPECT);
    let input = inner.plan_input_tcp().unwrap();
    let mut q_goal = [0.0f64; 6];
    for (j, slot) in q_goal.iter_mut().enumerate() {
        *slot = f64::from(INSPECT[j]);
    }
    q_goal[0] += 0.3;

    let max_arm_vel: Vec<f32> = inner
        .planning_limits()
        .iter()
        .take(6)
        .map(|l| l.max_velocity * 0.2)
        .collect();

    let (_id, _dur) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_joint_goal(__a,
            &input,
            &q_goal,
            0.2,
            "move_to",
            None,
            Some(backlash::Request::Profile),
        )) } }
        .unwrap();

    let active = inner.active_trajectory.as_ref().expect("active trajectory");
    let main_leg = match &active.reference {
        armd::motion::Reference::Quintic(q) => q,
        other => panic!("expected main Quintic leg, got {other:?}"),
    };
    let dt = 0.005;
    let n_main = ((main_leg.duration / dt).ceil() as usize).max(2);
    for k in 0..=n_main {
        let t = (k as f64 * dt).min(main_leg.duration);
        let pt = main_leg.sample(t);
        for j in 0..6 {
            assert!(
                pt.velocities[j].abs() <= max_arm_vel[j] + 1e-4,
                "main quintic leg joint {j} velocity {} exceeded 0.2 * planning limit {} at t={t:.3}",
                pt.velocities[j],
                max_arm_vel[j]
            );
        }
    }
    let final_leg = active.then.as_ref().expect("same-side final approach leg");
    let n = ((final_leg.duration / dt).ceil() as usize).max(2);
    for k in 0..=n {
        let t = (k as f64 * dt).min(final_leg.duration);
        let pt = final_leg.sample(t);
        for j in 0..6 {
            assert!(
                pt.velocities[j].abs() <= max_arm_vel[j] + 1e-4,
                "final approach leg joint {j} velocity {} exceeded 0.2 * planning limit {} at t={t:.3}",
                pt.velocities[j],
                max_arm_vel[j]
            );
        }
    }
}

#[tokio::test]
async fn r4_m7_m8_m9_calibration_backup_reset_and_fingerprint_provenance() {
    use axum::routing::get;
    use tokio::net::TcpListener;

    let vision_rev = Arc::new(Mutex::new(0u64));
    let vision_vals = Arc::new(Mutex::new(json!({
        "fx": 824.0, "fy": 824.0, "cx": 320.0, "cy": 180.0,
        "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
        "width": 640, "height": 360
    })));
    let vr_g = vision_rev.clone();
    let vv_g = vision_vals.clone();
    let vr_p = vision_rev.clone();
    let vv_p = vision_vals.clone();
    let mock_vision = axum::Router::new()
        .route(
            "/api/calibration/intrinsics",
            get(move || {
                let vr_g = vr_g.clone();
                let vv_g = vv_g.clone();
                async move {
                    let mut v = vv_g.lock().unwrap().clone();
                    v["revision"] = json!(*vr_g.lock().unwrap());
                    axum::Json(v)
                }
            })
            .put(move |axum::Json(body): axum::Json<Value>| {
                let vr_p = vr_p.clone();
                let vv_p = vv_p.clone();
                async move {
                    let mut r = vr_p.lock().unwrap();
                    *r += 1;
                    *vv_p.lock().unwrap() = body.clone();
                    let mut out = body;
                    out["revision"] = json!(*r);
                    axum::Json(out)
                }
            }),
        );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_vision).await.unwrap() });
    let up = armd::api::proxy::DetectorUpstream::parse(&format!("http://127.0.0.1:{port}")).unwrap();

    let dir = tempfile::tempdir().unwrap();
    let cal_path = dir.path().join("calibration.json");
    let gs_path = dir.path().join("grasp_setup.json");
    let deps = armd::calibration::CalibrationDeps::new(cal_path.clone(), Some(gs_path.clone()), up);
    let make_auth = |sup: &Arc<ArmSupervisor>, gen: u64| armd::calibration::ExecutorCalibAuth {
        admission: armd::rt_core::requests::config::capture_config_admission(sup, 0, gen, None),
        lease_holder: Some((armd::model::HolderLabel::new("test"), gen)),
        operator_grant: armd::auth::OperatorGrant::unenforced(),
        auth_check: Arc::new(|| Ok(())),
        txn_id: None,
    };

    // M7: Backup manifest under Tool A preserves tool_id & tool_config_digest.
    let mut tool_a = finray_cfg();
    tool_a.active_tool.commissioning_required = false;
    tool_a.lease_timeout_ms = 60_000;
    {
        let s = tool_a.grasp.as_mut().unwrap();
        s.max_grasp_width_m = 0.071;
    }
    let sup_a = Arc::new(ArmSupervisor::new(tool_a.clone()));
    let gen_a = sup_a.inner().write().await.acquire_lease("test").unwrap();
    let handle_a = tokio::spawn({
        let s = sup_a.clone();
        async move { s.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap() }
    }).await.unwrap();
    let apply_body = json!({
        "intrinsics": {"fx": 831.5, "fy": 829.0, "cx": 318.2, "cy": 183.4, "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0, "width": 640, "height": 360},
        "camera_mount": {"offset_m": [-0.0728, 0.0012, 0.0655], "q_end_cam": kinematics::r_to_quat(&armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -15.0))},
        "table_z_m": 0.012
    });
    let req_a1 = armd::calibration::parse_apply(&apply_body).unwrap();
    let res_a1 = armd::calibration::apply_executor(&sup_a, &deps, req_a1, make_auth(&sup_a, gen_a)).await.unwrap();
    // Apply a second time so the backup captures Tool A's calibrated state + grasp_setup (max_grasp_width_m=0.071).
    let res_a2 = armd::calibration::apply_executor(&sup_a, &deps, armd::calibration::parse_apply(&apply_body).unwrap(), make_auth(&sup_a, gen_a)).await.unwrap();
    tokio::task::spawn_blocking(move || handle_a.stop_and_join()).await.unwrap();
    let backup_dir = std::path::PathBuf::from(res_a2["backup"].as_str().unwrap());
    let manifest_val: Value = serde_json::from_str(&std::fs::read_to_string(backup_dir.join("manifest.json")).unwrap()).unwrap();
    assert_eq!(manifest_val["tool_id"], tool_a.active_tool.id);
    assert_eq!(manifest_val["tool_config_digest"], tool_a.active_tool.config_digest);
    let _ = res_a1;

    // Now switch to Tool B (`custom_tool_b`, max_grasp_width_m=0.041), persist Tool B's grasp_setup, and restore Tool A's backup!
    let mut tool_b = other_tool_cfg();
    tool_b.active_tool.commissioning_required = false;
    tool_b.lease_timeout_ms = 60_000;
    tool_b.grasp.as_mut().unwrap().max_grasp_width_m = 0.041;
    std::fs::write(&gs_path, armd::grasp::serialize_setup_for_tool(tool_b.grasp.as_ref().unwrap(), &tool_b.active_tool)).unwrap();
    let sup_b = Arc::new(ArmSupervisor::new(tool_b.clone()));
    let gen_b = sup_b.inner().write().await.acquire_lease("test").unwrap();
    let handle_b = tokio::spawn({
        let s = sup_b.clone();
        async move { s.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap() }
    }).await.unwrap();
    let backup_name = backup_dir.file_name().unwrap().to_string_lossy().into_owned();
    let _restored = armd::calibration::restore_executor(&sup_b, &deps, &json!({"backup": backup_name}), make_auth(&sup_b, gen_b)).await.unwrap();
    // R4 M7 + R5 M3: Tool B's grasp_setup.json and live max_grasp_width_m MUST keep Tool B's 0.041
    // AND refresh Tool B's camera-derived fields (fx/fy/cx/cy/table_z_m/camera_tilt_deg/grip_pixel_norm)
    // in the same restore transaction so backprojection never stays stuck on old intrinsics.
    let gs_after_restore: Value = serde_json::from_str(&std::fs::read_to_string(&gs_path).unwrap()).unwrap();
    assert_eq!(gs_after_restore["max_grasp_width_m"], json!(0.041));
    assert_eq!(gs_after_restore["tool_id"], tool_b.active_tool.id);
    assert_eq!(gs_after_restore["tool_config_digest"], tool_b.active_tool.config_digest);
    assert!((gs_after_restore["fx_px"].as_f64().unwrap() - 831.5).abs() < 1e-6, "{gs_after_restore}");
    assert!((gs_after_restore["fy_px"].as_f64().unwrap() - 829.0).abs() < 1e-6, "{gs_after_restore}");
    assert!((gs_after_restore["cx_px"].as_f64().unwrap() - 318.2).abs() < 1e-6, "{gs_after_restore}");
    assert!((gs_after_restore["cy_px"].as_f64().unwrap() - 183.4).abs() < 1e-6, "{gs_after_restore}");
    assert!((gs_after_restore["table_z_m"].as_f64().unwrap() - 0.012).abs() < 1e-6, "{gs_after_restore}");
    assert!((gs_after_restore["camera_tilt_deg"].as_f64().unwrap() - (-15.0)).abs() < 1e-4, "{gs_after_restore}");
    let live_b_gs = sup_b.published_config().await.unwrap().grasp_setup().unwrap();
    assert!((live_b_gs.max_grasp_width_m - 0.041).abs() < 1e-6);
    assert!((live_b_gs.fx_px - 831.5).abs() < 1e-6);
    assert!((live_b_gs.fy_px - 829.0).abs() < 1e-6);
    assert!((live_b_gs.table_z_m - 0.012).abs() < 1e-6);
    tokio::task::spawn_blocking(move || handle_b.stop_and_join()).await.unwrap();

    // M8 + R5 m3: Startup invalid calibration.json resets grasp_setup camera model back to profile defaults
    // while preserving active_tool provenance (never dropping tool_id/digest).
    std::fs::write(&cal_path, "{corrupt json").unwrap();
    let mut mod_setup = tool_b.grasp.clone().unwrap();
    mod_setup.fx_px = 831.5; // differs from profile_grasp so reset triggers
    mod_setup.fy_px = 829.0;
    std::fs::write(&gs_path, armd::grasp::serialize_setup_for_tool(&mod_setup, &tool_b.active_tool)).unwrap();
    let sup_boot = Arc::new(ArmSupervisor::new(tool_b.clone()));
    grasp::load_into(&sup_boot, &gs_path).await;
    calibration::load_into(&sup_boot, &cal_path, Some(&gs_path)).await.unwrap();
    let gs_after_reset: Value = serde_json::from_str(&std::fs::read_to_string(&gs_path).unwrap()).unwrap();
    let default_b_gs = tool_b.grasp.as_ref().unwrap();
    assert_eq!(gs_after_reset["tool_id"], tool_b.active_tool.id);
    assert_eq!(gs_after_reset["tool_config_digest"], tool_b.active_tool.config_digest);
    assert!((gs_after_reset["fx_px"].as_f64().unwrap() - default_b_gs.fx_px).abs() < 1e-6);
    assert!((gs_after_reset["fy_px"].as_f64().unwrap() - default_b_gs.fy_px).abs() < 1e-6);
    let live_after_reset = sup_boot.inner().read().await.grasp_setup().unwrap();
    assert!((live_after_reset.fx_px - default_b_gs.fx_px).abs() < 1e-6);
    assert!((live_after_reset.fy_px - default_b_gs.fy_px).abs() < 1e-6);

    // M9: Same tool_id (`same_id_tool`) with different tcp_offset produces a different candidate fingerprint
    // and rejects old hover acceptance.
    let make_same_id_cfg = |dx: f64| {
        let pack: ToolPackConfig = serde_json::from_value(json!({
            "id": "same_id_tool",
            "kind": "gripper",
            "robots": ["b601dm"],
            "tcp_offset": [dx, 0.0, 0.0]
        })).unwrap();
        let mut c = tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
        c.active_tool.commissioning_required = false;
        c
    };
    let cfg_dx1 = make_same_id_cfg(0.02);
    let cfg_dx2 = make_same_id_cfg(0.04);
    assert_ne!(cfg_dx1.active_tool.config_digest, cfg_dx2.active_tool.config_digest);

    let sup_dx1 = Arc::new(ArmSupervisor::new(cfg_dx1));
    let mut cfg_dx2 = cfg_dx2;
    cfg_dx2.lease_timeout_ms = 60_000;
    let sup_dx2 = Arc::new(ArmSupervisor::new(cfg_dx2));
    let gen_dx2 = sup_dx2.inner().write().await.acquire_lease("test").unwrap();
    let handle_dx2 = tokio::spawn({
        let s = sup_dx2.clone();
        async move { s.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap() }
    }).await.unwrap();
    let mut dry_body = apply_body.clone();
    dry_body["dry_run"] = json!(true);
    let dry1 = armd::calibration::apply_executor(&sup_dx1, &deps, armd::calibration::parse_apply(&dry_body).unwrap(), make_auth(&sup_dx1, 0)).await.unwrap();
    let dry2 = armd::calibration::apply_executor(&sup_dx2, &deps, armd::calibration::parse_apply(&dry_body).unwrap(), make_auth(&sup_dx2, gen_dx2)).await.unwrap();
    let fp1 = dry1["after"]["fingerprint"].as_str().unwrap();
    let fp2 = dry2["after"]["fingerprint"].as_str().unwrap();
    assert_ne!(fp1, fp2, "changing tcp_offset for same tool_id must change candidate_fingerprint");

    // Passing fp1's acceptance to cfg_dx2 apply must fail 409 ACCEPTANCE_STALE.
    let mut acc_body = apply_body;
    acc_body["acceptance"] = json!({
        "fingerprint": fp1,
        "gate_version": 1,
        "passed": true,
        "board": {},
        "points": [],
        "summary": {"table_z_m": 0.012}
    });
    let err = armd::calibration::apply_executor(&sup_dx2, &deps, armd::calibration::parse_apply(&acc_body).unwrap(), make_auth(&sup_dx2, gen_dx2)).await.unwrap_err();
    assert_eq!(err.code, "ACCEPTANCE_STALE");
    tokio::task::spawn_blocking(move || handle_dx2.stop_and_join()).await.unwrap();

    server.abort();
}

#[test]
fn r4_m10_effective_envelope_and_table_clearance_include_physical_contact_end_m() {
    // Non-stock tool declaring physical_contact_end_m=[0.045, 0, 0] with extra_check_points_end_m=[]
    // and smaller tcp_offset=[0.02, 0, 0] MUST include [0.045, 0, 0] in both effective_tool_envelope_points_end_m()
    // and workspace check_points_end_m + grasp/place table-clearance envelopes.
    let pack: ToolPackConfig = serde_json::from_value(json!({
        "id": "contact_only_tool",
        "kind": "gripper",
        "robots": ["b601dm"],
        "tcp_offset": [0.02, 0.0, 0.0],
        "armd": {
            "physical_contact_end_m": [0.045, 0.0, 0.0]
        }
    })).unwrap();
    let mut cfg = tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
    cfg.active_tool.commissioning_required = false;

    let has_pc = |pts: &[[f32; 3]]| pts.iter().any(|p| (p[0] - 0.045).abs() < 1e-6 && p[1].abs() < 1e-6 && p[2].abs() < 1e-6);
    assert!(has_pc(&cfg.effective_tool_envelope_points_end_m()));
    assert!(has_pc(&cfg.workspace.as_ref().unwrap().check_points_end_m));

    let env = grasp::envelope_with_contact(
        cfg.workspace.as_ref(),
        &cfg.camera_mount,
        &kinematics::IDENTITY,
        cfg.effective_physical_contact_end_m(),
    );
    assert!(
        env.iter().any(|p| (p[0] - 0.045).abs() < 1e-6 && p[1].abs() < 1e-6 && p[2].abs() < 1e-6),
        "grasp::envelope_with_contact must include physical_contact_end_m"
    );

    // Verify table-clearance check in place::plan catches a dip of physical_contact_end_m=[0.045, 0, 0]
    // below table_z_m + TABLE_CLEARANCE_M even when tcp_offset=[0.02, 0, 0] stays above it.
    let (lo, hi): ([f64; 6], [f64; 6]) = (
        std::array::from_fn(|i| cfg.limits[i].min_position as f64),
        std::array::from_fn(|i| cfg.limits[i].max_position as f64),
    );
    let r_down = kinematics::rpy_to_r(0.0, std::f64::consts::FRAC_PI_2, 0.0);
    // Pointing straight down (-Z): end_link +x points along -Z.
    // tcp at z=0.200 -> end_link origin at z=0.220 -> physical_contact_end_m at z = 0.220 - 0.045 = 0.175!
    // With table_z_m = 0.175 (bound = 0.180), tcp (0.200) clears while physical_contact_end_m (0.175) violates!
    let end_goal = cfg.tcp_to_end(&Pose::new(r_down, [0.26, 0.0, 0.22]));
    let sol = cfg.arm_model.solve_dls(&end_goal, &[0.0, -1.167, -1.565, 1.435, 0.0, 0.0], &lo, &hi, kinematics::PAR.w);
    assert!(sol.ok);
    let q_start: [f32; 7] = std::array::from_fn(|i| if i < 6 { sol.q[i] as f32 } else { 0.0 });
    let mut inner = common::sim_at(cfg, &q_start);
    inner.set_grasp_setup(GraspSetup { table_z_m: 0.175, ..GraspSetup::default() });
    let snap = common::action_snapshot(&inner);
    let pending = armd::place::prepare_from_snapshot(
        &snap,
        &json!({
            "position": [0.26, 0.0, 0.20],
            "orientation": {"rpy": [0.0, std::f64::consts::FRAC_PI_2, 0.0]},
            "approach_height_m": 0.02,
        }),
        snap.owner.authority.epoch,
    )
    .unwrap();
    let err = armd::place::plan(pending).unwrap_err();
    assert!(
        matches!(err, ArmError::Motion(armd::motion::MotionError::WorkspaceViolation { .. })),
        "physical_contact_end_m table dip must be caught, got {err:?}"
    );
}

#[test]
fn r5_m1_table_datum_without_workspace_checks_physical_contact_end_m() {
    // 1. Declaring physical_contact_end_m on a profile without workspace must fail overlay validation.
    let mut no_ws = ArmConfig::rebot_dm();
    no_ws.workspace = None;
    let pc_pack: ToolPackConfig = serde_json::from_value(json!({
        "id": "contact_no_ws",
        "kind": "gripper",
        "robots": ["b601dm"],
        "tcp_offset": [0.0, 0.0, 0.0],
        "armd": {
            "physical_contact_end_m": [0.045, 0.0, 0.0]
        }
    })).unwrap();
    assert!(tool::apply_tool_overlay(&no_ws, &pc_pack).is_err());

    // 2. When a config has table_z datum (grasp_setup) and workspace_policy is None, BOTH place::plan
    // and grasp::plan still enforce envelope_with_contact table-clearance checks (including physical_contact_end_m).
    let pack: ToolPackConfig = serde_json::from_value(json!({
        "id": "contact_only_tool",
        "kind": "gripper",
        "robots": ["b601dm"],
        "tcp_offset": [0.02, 0.0, 0.0],
        "armd": {
            "physical_contact_end_m": [0.060, 0.0, 0.0]
        }
    })).unwrap();
    let mut cfg = tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
    cfg.active_tool.commissioning_required = false;
    cfg.workspace = None; // simulate missing workspace_policy while table_z datum exists

    let (lo, hi): ([f64; 6], [f64; 6]) = (
        std::array::from_fn(|i| cfg.limits[i].min_position as f64),
        std::array::from_fn(|i| cfg.limits[i].max_position as f64),
    );
    let r_down = kinematics::rpy_to_r(0.0, std::f64::consts::FRAC_PI_2, 0.0);
    // For place::plan: start at tcp z=0.200 (end z=0.220, contact z=0.160 < 0.180).
    let end_goal = cfg.tcp_to_end(&Pose::new(r_down, [0.26, 0.0, 0.22]));
    let sol = cfg.arm_model.solve_dls(&end_goal, &[0.0, -1.167, -1.565, 1.435, 0.0, 0.0], &lo, &hi, kinematics::PAR.w);
    assert!(sol.ok);
    let q_start: [f32; 7] = std::array::from_fn(|i| if i < 6 { sol.q[i] as f32 } else { 0.0 });
    let mut inner = common::sim_at(cfg.clone(), &q_start);
    inner.set_grasp_setup(GraspSetup { table_z_m: 0.175, ..GraspSetup::default() });
    assert!(inner.workspace_policy().is_none());

    let snap_place = common::action_snapshot(&inner);
    let pending_place = armd::place::prepare_from_snapshot(
        &snap_place,
        &json!({
            "position": [0.26, 0.0, 0.20],
            "orientation": {"rpy": [0.0, std::f64::consts::FRAC_PI_2, 0.0]},
            "approach_height_m": 0.02,
        }),
        snap_place.owner.authority.epoch,
    )
    .unwrap();
    assert!(
        matches!(armd::place::plan(pending_place).unwrap_err(), ArmError::Motion(armd::motion::MotionError::WorkspaceViolation { .. })),
        "place::plan must enforce physical_contact_end_m table clearance even when workspace_policy is None"
    );

    // For grasp::plan: start higher (end z=0.280, contact z=0.220 > 0.180) looking down at table_z=0.175;
    // approach_height_m=0.025 puts approach TCP at z=0.200 (clear) while contact [0.06, 0, 0] dips to z=0.160 < 0.180.
    let mut cfg_grasp = cfg;
    cfg_grasp.camera_mount.tilt_deg = 0.0;
    cfg_grasp.camera_mount.q_end_cam = Some(kinematics::r_to_quat(&cfg_grasp.arm_model.cam_mount(false, 0.0, 0.0)));
    let sol_hi = cfg_grasp.arm_model.solve_dls(&Pose::new(r_down, [0.26, 0.0, 0.28]), &[0.0, -1.167, -1.565, 1.435, 0.0, 0.0], &lo, &hi, kinematics::PAR.w);
    assert!(sol_hi.ok);
    let q_hi: [f32; 7] = std::array::from_fn(|i| if i < 6 { sol_hi.q[i] as f32 } else { 0.0 });
    let mut inner_grasp = common::sim_at(cfg_grasp, &q_hi);
    inner_grasp.set_grasp_setup(GraspSetup {
        table_z_m: 0.175,
        grasp_height_m: 0.005,
        approach_height_m: 0.025,
        lift_height_m: 0.05,
        camera_tilt_deg: 0.0,
        ..GraspSetup::default()
    });
    let snap_grasp = common::action_snapshot(&inner_grasp);
    let pending_grasp = armd::grasp::prepare_from_snapshot(
        &snap_grasp,
        &json!({
            "box_norm": [0.45, 0.45, 0.55, 0.55],
            "label": "part",
            "frame_id": 1
        }),
        snap_grasp.owner.authority.epoch,
    )
    .unwrap();
    assert!(pending_grasp.physical_contact_end_m == Some([0.060, 0.0, 0.0]));
    let grasp_err = armd::grasp::plan(pending_grasp).err().expect("grasp::plan must reject physical_contact_end_m table dip");
    assert!(
        matches!(grasp_err, ArmError::Motion(armd::motion::MotionError::WorkspaceViolation { .. })),
        "grasp::plan must enforce physical_contact_end_m table clearance even when workspace_policy is None, got {grasp_err:?}"
    );
}

#[tokio::test]
async fn r5_m4_and_m5_fingertip_digest_binding_and_lateral_tcp_grip_pixel() {
    use axum::routing::get;
    use tokio::net::TcpListener;

    let vision_vals = Arc::new(Mutex::new(json!({
        "fx": 824.0, "fy": 824.0, "cx": 320.0, "cy": 180.0,
        "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
        "width": 640, "height": 360
    })));
    let vv_g = vision_vals.clone();
    let vv_p = vision_vals.clone();
    let mock_vision = axum::Router::new().route(
        "/api/calibration/intrinsics",
        get(move || {
            let vv_g = vv_g.clone();
            async move {
                let mut v = vv_g.lock().unwrap().clone();
                v["revision"] = json!(1);
                axum::Json(v)
            }
        })
        .put(move |axum::Json(body): axum::Json<Value>| {
            let vv_p = vv_p.clone();
            async move {
                *vv_p.lock().unwrap() = body.clone();
                let mut out = body;
                out["revision"] = json!(2);
                axum::Json(out)
            }
        }),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_vision).await.unwrap() });
    let up = armd::api::proxy::DetectorUpstream::parse(&format!("http://127.0.0.1:{port}")).unwrap();

    let dir = tempfile::tempdir().unwrap();
    let cal_path = dir.path().join("calibration.json");
    let gs_path = dir.path().join("grasp_setup.json");
    let deps = armd::calibration::CalibrationDeps::new(cal_path.clone(), Some(gs_path), up);
    let make_auth = |sup: &Arc<ArmSupervisor>, gen: u64| armd::calibration::ExecutorCalibAuth {
        admission: armd::rt_core::requests::config::capture_config_admission(sup, 0, gen, None),
        lease_holder: Some((armd::model::HolderLabel::new("test"), gen)),
        operator_grant: armd::auth::OperatorGrant::unenforced(),
        auth_check: Arc::new(|| Ok(())),
        txn_id: None,
    };

    let mut tool_a = finray_cfg();
    tool_a.active_tool.commissioning_required = false;
    let mut tool_b = other_tool_cfg();
    tool_b.active_tool.commissioning_required = false;
    tool_b.lease_timeout_ms = 60_000;

    let sup_b = Arc::new(ArmSupervisor::new(tool_b.clone()));
    let gen_b = sup_b.inner().write().await.acquire_lease("test").unwrap();
    let handle_b = tokio::spawn({
        let s = sup_b.clone();
        async move { s.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap() }
    }).await.unwrap();
    let base_apply = json!({
        "intrinsics": {"fx": 824.0, "fy": 824.0, "cx": 320.0, "cy": 180.0, "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0, "width": 640, "height": 360},
        "camera_mount": {"offset_m": [-0.0731, 0.0005, 0.066], "q_end_cam": kinematics::r_to_quat(&armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -15.0))},
        "table_z_m": 0.012
    });
    let mut dry_b = base_apply.clone();
    dry_b["dry_run"] = json!(true);
    let x_fp = armd::calibration::apply_executor(&sup_b, &deps, armd::calibration::parse_apply(&dry_b).unwrap(), make_auth(&sup_b, gen_b))
        .await
        .unwrap()["after"]["x_fingerprint"]
        .as_str()
        .unwrap()
        .to_string();

    // M4: Stale digest from Tool A OR omitted digest on non-stock Tool B must be rejected with TOOL_STALE.
    for stale_tool in [
        json!({"tool_id": tool_a.active_tool.id, "tool_config_digest": tool_a.active_tool.config_digest, "tip_cam_m": [0.0, 0.0, 0.1], "x_fingerprint": x_fp}),
        json!({"tool_id": tool_b.active_tool.id, "tip_cam_m": [0.0, 0.0, 0.1], "x_fingerprint": x_fp}),
    ] {
        let mut body = base_apply.clone();
        body["tool"] = stale_tool;
        let err = armd::calibration::apply_executor(&sup_b, &deps, armd::calibration::parse_apply(&body).unwrap(), make_auth(&sup_b, gen_b))
            .await
            .unwrap_err();
        assert_eq!(err.code, "TOOL_STALE", "stale/omitted tool digest must be rejected: {err:?}");
        assert!(!cal_path.exists(), "rejected fingertip apply must not persist calibration.json");
    }

    // Matching Tool B id + digest succeeds.
    let mut ok_body = base_apply.clone();
    ok_body["tool"] = json!({
        "tool_id": tool_b.active_tool.id,
        "tool_config_digest": tool_b.active_tool.config_digest,
        "tip_cam_m": [0.0, 0.0, 0.1],
        "x_fingerprint": x_fp
    });
    let ok_res = armd::calibration::apply_executor(&sup_b, &deps, armd::calibration::parse_apply(&ok_body).unwrap(), make_auth(&sup_b, gen_b))
        .await
        .unwrap();
    assert_eq!(ok_res["calibration"]["tool"]["tool_config_digest"], tool_b.active_tool.config_digest);
    // m1: GET /api/v1/calibration status includes active_tool with config_digest.
    let status_val = armd::calibration::status(&sup_b, &deps).await;
    assert_eq!(status_val["active_tool"]["id"], tool_b.active_tool.id);
    assert_eq!(status_val["active_tool"]["config_digest"], tool_b.active_tool.config_digest);
    tokio::task::spawn_blocking(move || handle_b.stop_and_join()).await.unwrap();

    // M5: Lateral tcp_offset (y != 0) shifts grip_pixel_norm horizontally relative to y = 0.
    let make_lat_cfg = |dy: f64| {
        let pack: ToolPackConfig = serde_json::from_value(json!({
            "id": "lat_tool",
            "kind": "gripper",
            "robots": ["b601dm"],
            "tcp_offset": [0.02, dy, 0.0]
        })).unwrap();
        let mut c = tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
        c.active_tool.commissioning_required = false;
        c
    };
    let sup_c0 = Arc::new(ArmSupervisor::new(make_lat_cfg(0.0)));
    let sup_cy = Arc::new(ArmSupervisor::new(make_lat_cfg(0.03)));
    let d0 = armd::calibration::apply_executor(&sup_c0, &deps, armd::calibration::parse_apply(&dry_b).unwrap(), make_auth(&sup_c0, 0)).await.unwrap();
    let dy = armd::calibration::apply_executor(&sup_cy, &deps, armd::calibration::parse_apply(&dry_b).unwrap(), make_auth(&sup_cy, 0)).await.unwrap();
    let gp0 = d0["after"]["grip_pixel_model"].as_array().unwrap();
    let gpy = dy["after"]["grip_pixel_model"].as_array().unwrap();
    assert!(
        (gpy[0].as_f64().unwrap() - gp0[0].as_f64().unwrap()).abs() > 0.02,
        "lateral tcp_offset must shift grip_pixel_model: gp0={gp0:?} gpy={gpy:?}"
    );
    let stored_y = dy["after"]["grasp"]["grip_pixel_norm"].as_array().unwrap();
    assert!((stored_y[0].as_f64().unwrap() - gpy[0].as_f64().unwrap()).abs() < 1e-6);

    server.abort();
}

#[tokio::test]
async fn r6_m4_startup_tool_swap_syncs_shared_camera_calibration_into_new_tool_grasp_setup() {
    let dir = tempfile::tempdir().unwrap();
    let cal_path = dir.path().join("calibration.json");
    let gs_path = dir.path().join("grasp_setup.json");

    let mut tool_a = finray_cfg();
    tool_a.active_tool.commissioning_required = false;
    let mut gs_a = tool_a.grasp.clone().unwrap();
    gs_a.fx_px = 700.0;
    gs_a.max_grasp_width_m = 0.071;
    std::fs::write(&gs_path, armd::grasp::serialize_setup_for_tool(&gs_a, &tool_a.active_tool)).unwrap();

    // Shared camera calibration (intrinsics + mount + camera table_z_m), plus Tool A's fingertip record.
    let q_tilt15 = kinematics::r_to_quat(&armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -15.0));
    let shared_cal: CalibrationFile = serde_json::from_value(json!({
        "camera_mount": {
            "offset_m": [-0.0725, 0.0010, 0.0650],
            "q_end_cam": q_tilt15
        },
        "intrinsics": {
            "fx": 835.0,
            "fy": 833.0,
            "cx": 319.0,
            "cy": 181.0,
            "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
            "width": 640, "height": 360
        },
        "table_z_m": 0.014,
        "table_z_source": "camera",
        "tool": {
            "tool_id": tool_a.active_tool.id,
            "tool_config_digest": tool_a.active_tool.config_digest,
            "tip_cam_m": [0.0, 0.0, 0.1],
            "x_fingerprint": "old_xf",
            "measured_at": "2026-11-22T00:00:00Z"
        }
    })).unwrap();
    std::fs::write(&cal_path, serde_json::to_string_pretty(&shared_cal).unwrap()).unwrap();

    // Boot under Tool B (with lateral tcp_offset so grip_pixel_norm_for_tcp differs from [0,0,0]).
    let lat_pack: ToolPackConfig = serde_json::from_value(json!({
        "id": "tool_b_lat",
        "kind": "gripper",
        "robots": ["b601dm"],
        "tcp_offset": [0.025, 0.030, 0.0],
        "armd": {
            "gripper_policy": {
                "jaw_opening_nominal": [[-5.7, 0.041], [0.0, 0.0]]
            },
            "grasp": {
                "max_grasp_width_m": 0.041
            }
        }
    })).unwrap();
    let tool_b = tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &lat_pack).unwrap();
    let sup_b = Arc::new(ArmSupervisor::new(tool_b.clone()));

    grasp::load_into(&sup_b, &gs_path).await;
    calibration::load_into(&sup_b, &cal_path, Some(&gs_path)).await.unwrap();

    let live_b = sup_b.inner().read().await.grasp_setup().unwrap();
    assert!((live_b.max_grasp_width_m - 0.041).abs() < 1e-6, "Tool B grasp width must stay 0.041");
    assert!((live_b.fx_px - 835.0).abs() < 1e-6, "fx_px must sync from shared calibration");
    assert!((live_b.fy_px - 833.0).abs() < 1e-6, "fy_px must sync from shared calibration");
    assert_eq!(live_b.cx_px, Some(319.0));
    assert_eq!(live_b.cy_px, Some(181.0));
    assert!((live_b.table_z_m - 0.014).abs() < 1e-6, "table_z_m must sync from shared camera calibration");
    assert!((live_b.camera_tilt_deg - (-15.0)).abs() < 1e-3);

    let mount_b = sup_b.inner().read().await.config.camera_mount.clone();
    let arm_b = sup_b.inner().read().await.config.arm_model.clone();
    let cam_b = grasp::CamModel::resolved(&arm_b, &live_b, &mount_b, &armd::camera_orientation::CamView::sensor());
    let expected_gp = calibration::grip_pixel_norm_for_tcp(&cam_b, &live_b, &tool_b.tcp_offset).unwrap();
    assert!(
        (live_b.grip_pixel_norm[0] - expected_gp[0]).abs() < 1e-6
            && (live_b.grip_pixel_norm[1] - expected_gp[1]).abs() < 1e-6,
        "grip_pixel_norm={:?} expected={expected_gp:?}",
        live_b.grip_pixel_norm
    );
    assert!(sup_b.inner().read().await.calibration.as_ref().unwrap().tool.is_none());
}

#[test]
fn r6_m5_calib_hover_enforces_commissioning_linear_and_angular_speed_caps() {
    let mut cfg = finray_cfg();
    assert!(cfg.active_tool.commissioning_required);
    let mut inner = common::sim_at(cfg.clone(), &INSPECT);

    let body = json!({
        "candidate_fingerprint": "fp-hover-comm",
        "rpy_rad": [0.0, std::f64::consts::FRAC_PI_2, 0.0],
        "approach_speed_mps": 0.05,
        "descent_speed_mps": 0.015,
        "points": [{
            "id": "p0",
            "approach_m": [0.28, 0.0, 0.14],
            "hover_m": [0.28, 0.0, 0.05]
        }]
    });
    let s0 = common::action_snapshot(&inner);
    let plan = armd::calib_hover::prepare_from_snapshot(&s0, &inner.hover_jobs, &body, s0.owner.authority.epoch).unwrap();
    assert!(
        plan.job.params.approach_speed_mps <= armd::calib_hover::COMMISSIONING_MAX_LINEAR_MPS + 1e-9,
        "uncommissioned approach_speed_mps={} exceeded 0.03",
        plan.job.params.approach_speed_mps
    );
    assert!(
        plan.job.params.descent_speed_mps <= armd::calib_hover::COMMISSIONING_MAX_LINEAR_MPS + 1e-9,
        "uncommissioned descent_speed_mps={} exceeded 0.03",
        plan.job.params.descent_speed_mps
    );
    assert!(
        plan.angular_speed_rps <= armd::calib_hover::COMMISSIONING_MAX_ANGULAR_RPS + 1e-9,
        "uncommissioned angular_speed_rps={} exceeded 0.2",
        plan.angular_speed_rps
    );

    // Resume of a previously saved fast job while still uncommissioned must also enforce the caps.
    let mut fast_job = plan.job.clone();
    fast_job.id = "hv-resume-comm".into();
    fast_job.params.approach_speed_mps = 0.05;
    fast_job.state = "failed".into();
    inner.hover_jobs.push(fast_job);
    let s1 = common::action_snapshot(&inner);
    let resumed = armd::calib_hover::prepare_from_snapshot(
        &s1,
        &inner.hover_jobs,
        &json!({"resume": "hv-resume-comm", "candidate_fingerprint": "fp-hover-comm"}),
        s1.owner.authority.epoch,
    )
    .unwrap();
    assert!(resumed.job.params.approach_speed_mps <= armd::calib_hover::COMMISSIONING_MAX_LINEAR_MPS + 1e-9);
    assert!(resumed.angular_speed_rps <= armd::calib_hover::COMMISSIONING_MAX_ANGULAR_RPS + 1e-9);

    // Once commissioned, full configured speeds are allowed.
    cfg.active_tool.commissioning_required = false;
    let inner_ok = common::sim_at(cfg, &INSPECT);
    let s2 = common::action_snapshot(&inner_ok);
    let plan_ok = armd::calib_hover::prepare_from_snapshot(&s2, &inner_ok.hover_jobs, &body, s2.owner.authority.epoch).unwrap();
    assert!((plan_ok.job.params.approach_speed_mps - 0.05).abs() < 1e-9);
    assert!((plan_ok.angular_speed_rps - armd::motion::DEFAULT_ANGULAR_RPS).abs() < 1e-9);
}

#[test]
fn r7_m5_calib_hover_backlash_quintic_segment_respects_commissioning_caps() {
    let mut cfg = finray_cfg();
    assert!(cfg.active_tool.commissioning_required);
    cfg.backlash_approach = Some(armd::backlash::BacklashApproach {
        enabled: true,
        applies_to: vec!["move_to_precise".into()],
        delta_deg: 2.5,
        speed_rad_s: 0.5,
        joints: None,
    });
    let (lo, hi): ([f64; 6], [f64; 6]) = (
        std::array::from_fn(|i| cfg.limits[i].min_position as f64),
        std::array::from_fn(|i| cfg.limits[i].max_position as f64),
    );
    let r_down = kinematics::rpy_to_r(0.0, std::f64::consts::FRAC_PI_2, 0.0);
    let p_approach = [0.28, 0.0, 0.14];
    let p_hover = [0.28, 0.0, 0.10];
    let q_seed: [f64; 6] = std::array::from_fn(|i| f64::from(INSPECT[i]));
    let sol = cfg.arm_model.solve_dls(&Pose::new(r_down, p_approach), &q_seed, &lo, &hi, kinematics::PAR.w);
    assert!(sol.ok);
    let q_start: [f32; 7] = std::array::from_fn(|i| if i < 6 { sol.q[i] as f32 } else { 0.0 });
    let mut inner = common::sim_at(cfg.clone(), &q_start);

    let input = inner.plan_input().unwrap();
    let speed = Speed { linear: 0.015, angular: 0.2 };
    let (goal, opts) = armd::motion::resolve_goal_opts(&input, &GoalSpec::Absolute { p: p_hover, r: Some(r_down) });
    let direct = armd::motion::plan_cartesian_opts(&input, goal, speed, opts).unwrap();
    let plan = inner.approach_plan("move_to_precise", backlash::Request::Profile).unwrap();
    let pre = backlash::plan_cartesian_pre(&input, &direct, &plan, Some(&DescentRules::tcp()), speed, opts);
    let id = { let ep = inner.safety.epoch_id(); let s = inner.current_admission_stamp(); inner.check_admission(s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_orchestrated_action(__a, "calib_hover", None, ep)) }.unwrap();
    let _dur = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_macro_path_same_side_with_rules(__a, id, &input, direct, pre, Some(&plan), Some(&DescentRules::tcp()))) } }.unwrap();

    let active = inner.active_trajectory.as_ref().expect("active trajectory");
    let seg = active.then.as_ref().expect("backlash quintic segment");
    let dt = 0.005;
    let n = ((seg.duration / dt).ceil() as usize).max(2);
    let mut prev_tcp = cfg.arm_model.fk_f32(&seg.sample(0.0).positions).map(|e| cfg.end_to_tcp(&e).p);
    for k in 1..=n {
        let t = (k as f64 * dt).min(seg.duration);
        let pt = seg.sample(t);
        for j in 0..6 {
            assert!(
                pt.velocities[j].abs() <= 0.2 + 1e-4,
                "R7 M5: backlash quintic joint {j} vel {} exceeded 0.2 rad/s at t={t:.3}",
                pt.velocities[j]
            );
        }
        let cur_tcp = cfg.arm_model.fk_f32(&pt.positions).map(|e| cfg.end_to_tcp(&e).p);
        if let (Some(p0), Some(p1)) = (prev_tcp, cur_tcp) {
            let tcp_mps = kinematics::norm(&kinematics::sub(&p1, &p0)) / dt;
            assert!(
                tcp_mps <= 0.03 + 1e-3,
                "R7 M5: backlash quintic TCP speed {tcp_mps:.4} m/s exceeded 0.03 m/s at t={t:.3}"
            );
        }
        prev_tcp = cur_tcp;
    }
}

#[tokio::test]
async fn r7_m6_and_m7_startup_sync_atomicity_and_stock_legacy_hover_fingerprint() {
    let dir = tempfile::tempdir().unwrap();
    let cal_path = dir.path().join("calibration.json");
    let gs_path = dir.path().join("grasp_setup.json");

    // M6: Invalid persisted intrinsics (fx=0) during the startup camera sync do not stop the
    // start: the setup is synced without them and stays valid.
    let q_tilt15 = kinematics::r_to_quat(&armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -15.0));
    let bad_cal: CalibrationFile = serde_json::from_value(json!({
        "camera_mount": {
            "offset_m": [-0.0725, 0.0010, 0.0650],
            "q_end_cam": q_tilt15
        },
        "intrinsics": {"fx": 0.0, "fy": 830.0, "cx": 320.0, "cy": 180.0},
        "table_z_m": 0.014,
        "joint_zero": {
            "joints": [
                {"offset_rad": 0.05}, {"offset_rad": 0.0}, {"offset_rad": 0.0},
                {"offset_rad": 0.0}, {"offset_rad": 0.0}, {"offset_rad": 0.0}, {"offset_rad": 0.0}
            ],
            "method": "software",
            "set_at": "2026-11-22T00:00:00Z"
        }
    })).unwrap();
    std::fs::write(&cal_path, serde_json::to_string_pretty(&bad_cal).unwrap()).unwrap();

    let tool_b = other_tool_cfg();
    let orig_mount = tool_b.camera_mount.clone();
    let orig_dof = tool_b.dof;
    let sup_bad = Arc::new(ArmSupervisor::new(tool_b));
    grasp::load_into(&sup_bad, &gs_path).await; // Missing -> sets grasp_setup_needs_camera_sync=true
    calibration::load_into(&sup_bad, &cal_path, Some(&gs_path)).await.expect("invalid intrinsics must not stop the start");
    {
        let inner = sup_bad.inner().read().await;
        assert_ne!(inner.config.camera_mount, orig_mount, "M6: the calibrated mount is installed");
        assert_eq!(inner.joint_zero_offsets.len(), orig_dof);
        assert!(!inner.grasp_setup_needs_camera_sync.wanted());
        assert!(inner.calibration.is_some());
        let g = inner.grasp_setup().unwrap();
        assert!(g.validate().is_ok() && g.fx_px > 10.0, "fx 0 is not synced: {}", g.fx_px);
        assert_eq!(g.table_z_m, 0.014, "the rest of the sync is applied");
    }

    // M7: Legacy unkeyed stock AcceptanceRecord (no tool_id/tool_config_digest, pre-tool-pack fingerprint)
    // stays valid on stock active tool (preserving calibrated floor_z_m), while non-stock rejects it.
    let mut stock_cfg = ArmConfig::rebot_dm();
    stock_cfg.camera_mount.q_end_cam = Some(q_tilt15);
    stock_cfg.validate().unwrap();
    let x_fp = calibration::x_fingerprint(Some(&json!({"fx": 824.0})), &stock_cfg.camera_mount);
    let legacy_fp = calibration::legacy_fingerprint(&x_fp, None, &vec![0.0; stock_cfg.dof], None, None);
    let legacy_cal: CalibrationFile = serde_json::from_value(json!({
        "camera_mount": {
            "offset_m": stock_cfg.camera_mount.offset_m,
            "q_end_cam": q_tilt15
        },
        "intrinsics": {"fx": 824.0},
        "table_z_m": 0.025,
        "table_z_source": "hover",
        "acceptance": {
            "fingerprint": legacy_fp,
            "gate_version": 1,
            "passed": true,
            "measured_at": "2026-11-22T00:00:00Z",
            "board": {},
            "points": [],
            "summary": {"table_z_m": 0.025}
        }
    })).unwrap();
    let mut sup_stock = common::sim_at(stock_cfg.clone(), &INSPECT);
    sup_stock.set_calibration(Some(legacy_cal.clone()));
    assert_eq!(sup_stock.floor_source, "calibration_hover", "stock device must keep legacy hover floor");
    let expected_stock_floor = (0.025 - 0.003) as f32;
    assert!(
        (sup_stock.config.workspace.as_ref().unwrap().floor_z_m - expected_stock_floor).abs() < 1e-6,
        "stock calibrated hover floor must be preserved"
    );

    // R8 m2: calibration::apply dry_run `before.floor` must also honor the legacy stock hover floor.
    {
        let vision_app = axum::Router::new().route(
            "/api/calibration/intrinsics",
            axum::routing::get(|| async {
                axum::Json(json!({
                    "fx": 824.0, "fy": 824.0, "cx": 320.0, "cy": 180.0,
                    "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
                    "width": 640, "height": 360, "marker_size": 0.05, "revision": 1
                }))
            }),
        );
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let url = format!("http://{}", listener.local_addr().unwrap());
        let srv = tokio::spawn(async move { axum::serve(listener, vision_app).await.unwrap() });
        let up = armd::api::proxy::DetectorUpstream::parse(&url).unwrap();
        let deps = calibration::CalibrationDeps::new(dir.path().join("dry_cal.json"), None, up);
        let sup_arc = Arc::new(ArmSupervisor::new(stock_cfg.clone()));
        sup_arc.inner().write().await.set_calibration(Some(legacy_cal.clone()));
        let mut intrinsics = serde_json::Map::new();
        intrinsics.insert("fx".into(), json!(824.0));
        intrinsics.insert("fy".into(), json!(824.0));
        intrinsics.insert("cx".into(), json!(320.0));
        intrinsics.insert("cy".into(), json!(180.0));
        let req = calibration::ApplyRequest {
            intrinsics,
            offset_m: stock_cfg.camera_mount.offset_m.unwrap_or([0.0; 3]),
            q_end_cam: q_tilt15,
            table_z_m: 0.025,
            rms: None,
            solved_at: None,
            dry_run: true,
            view: armd::camera_orientation::CamView::sensor(),
            kinematics: None,
            table_z_source: "camera".to_string(),
            tool: None,
            acceptance: None,
        };
        let auth = calibration::ExecutorCalibAuth {
            admission: armd::rt_core::requests::config::capture_config_admission(&sup_arc, 0, 0, None),
            lease_holder: None,
            operator_grant: armd::auth::OperatorGrant::unenforced(),
            auth_check: Arc::new(|| Ok(())),
            txn_id: None,
        };
        let dry = calibration::apply_executor(&sup_arc, &deps, req, auth).await.unwrap();
        srv.abort();
        assert_eq!(dry["before"]["floor"]["source"], "calibration_hover", "{dry}");
        assert!(
            (dry["before"]["floor"]["effective_floor_z_m"].as_f64().unwrap() - f64::from(expected_stock_floor)).abs() < 1e-6,
            "{dry}"
        );
    }

    // Non-stock tool must still reject legacy fingerprint even if acceptance record had no tool_id.
    let mut fin = finray_cfg();
    fin.camera_mount.q_end_cam = Some(q_tilt15);
    let (_, fin_fp) = calibration::file_fingerprints(
        Some(&legacy_cal),
        &fin.camera_mount,
        &vec![0.0; fin.dof],
        Some(&fin.active_tool.config_digest),
    );
    let (fin_floor, fin_src, _) = calibration::effective_floor_for_with_legacy(
        0.0,
        Some(&legacy_cal),
        &fin_fp,
        Some(&legacy_fp),
        &fin.active_tool,
    );
    assert_eq!((fin_floor, fin_src), (0.0, "profile"));
}
