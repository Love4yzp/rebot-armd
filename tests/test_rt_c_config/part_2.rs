
// ============================================================================
// 4. Post-rename activation failure -> Reconciling & motion inhibited (both owners)
// ============================================================================

async fn run_post_rename_reconcile_test(owner: RtOwner, variant: u8) {
    let rig = Rig::new(owner, |_| {}).await;
    let pub0 = rig.sup.published_config().await.unwrap();
    let (plan, pb, rb, eb) = keepout_plan(&rig, &pub0, vec![make_box("before_reconcile", 0.3)], 1, 10, rig.lease_gen, true);
    run_config_commit(
        &rig.sup,
        plan,
        || Ok(()),
        |cfg, act| {
            if let Some(ws) = cfg.config.workspace.as_mut() {
                ws.keepout_boxes = eb;
            }
            cfg.keepout.profile = Some(pb);
            cfg.keepout.runtime_boxes = rb;
            cfg.keepout.runtime = true;
            cfg.keepout.revision = act.revision;
        },
    )
    .await
    .unwrap();

    let _detached_guard = if owner == RtOwner::Executor {
        Some(rig.sup.inner().write().await)
    } else {
        None
    };

    let pub1 = rig.sup.published_config().await.unwrap();
    let auth_ok = Arc::new(AtomicBool::new(true));

    match variant {
        0 => {
            // Revoke operator auth AFTER rename and BEFORE ActivateConfig.
            let flip = Arc::clone(&auth_ok);
            rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
                after_rename_before_activate: Some(Arc::new(move || {
                    flip.store(false, Ordering::SeqCst);
                })),
                ..Default::default()
            });
        }
        1 => {
            // Trigger E-stop AFTER rename and BEFORE ActivateConfig.
            let sup_es = Arc::clone(&rig.sup);
            rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
                after_rename_before_activate: Some(Arc::new(move || {
                    tokio::task::block_in_place(|| {
                        let _ = tokio::runtime::Handle::current().block_on(sup_es.trigger_e_stop());
                    });
                })),
                ..Default::default()
            });
        }
        _ => {
            // Simulate PersistedConfig failure after rename -> forces Reconciling.
            rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
                fail_persisted_once: Some(Arc::new(AtomicBool::new(true))),
                ..Default::default()
            });
        }
    }

    let (plan_rec, ..) = keepout_plan(&rig, &pub1, vec![make_box("renamed_not_active", 0.3)], 2, 10, rig.lease_gen, true);
    let auth_chk = Arc::clone(&auth_ok);
    let err = run_config_commit(
        &rig.sup,
        plan_rec,
        move || {
            if auth_chk.load(Ordering::SeqCst) {
                Ok(())
            } else {
                Err((
                    "OPERATOR_REQUIRED",
                    ArmError::Rejected {
                        status: 403,
                        code: "OPERATOR_REQUIRED".into(),
                        message: "revoked post-rename".into(),
                    },
                ))
            }
        },
        |_, _| {},
    )
    .await
    .unwrap_err();
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());

    assert!(
        matches!(&err, ArmError::Rejected { status: 409, message, .. } if message.contains("reconciling")),
        "variant {variant}: expected Reconciling 409 error, got {err:?}"
    );
    // Disk has the renamed file, but live state & revision stay at 2 ("before_reconcile")!
    assert_eq!(disk_keepout_names(&rig.keepout_path), ["renamed_not_active"]);
    let pub_after = rig.sup.published_config().await.unwrap();
    assert_eq!(pub_after.keepout.revision, 2);
    assert_eq!(pub_after.keepout.runtime_boxes[0].name, "before_reconcile");
    // Motion stays inhibited (`Reconciling`).
    assert!(rig.is_config_inhibited().await, "variant {variant}: Reconciling must inhibit motion");
    if owner == RtOwner::Legacy {
        assert_eq!(rig.hold_state(ConfigDomain::Keepout).await, Some(HoldState::Reconciling));
    }

    // Subsequent write on Keepout is refused with CONFIG_BUSY (when not overridden by E-stop epoch).
    if variant != 1 {
        let (plan_busy, ..) = keepout_plan(&rig, &pub_after, vec![make_box("blocked", 0.3)], 2, 10, rig.lease_gen, true);
        let err_busy = run_config_commit(&rig.sup, plan_busy, || Ok(()), |_, _| {})
            .await
            .unwrap_err();
        assert!(
            matches!(&err_busy, ArmError::Rejected { status: 409, code, .. } if code == "CONFIG_BUSY"),
            "variant {variant}: subsequent write during Reconciling must return CONFIG_BUSY, got {err_busy:?}"
        );
    }

    rig.assert_executor_zero_alloc("post-rename activation failure -> Reconciling");
    drop(_detached_guard);
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn post_rename_activation_failures_enter_reconciling_legacy() {
    for v in 0..3 {
        run_post_rename_reconcile_test(RtOwner::Legacy, v).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn post_rename_activation_failures_enter_reconciling_executor() {
    for v in 0..3 {
        run_post_rename_reconcile_test(RtOwner::Executor, v).await;
    }
}

// ============================================================================
// 5. ReservationGuard drop before rename (Cleared) vs after rename (Reconciling)
// ============================================================================

async fn run_reservation_guard_drop_test(owner: RtOwner) {
    let rig = Rig::new(owner, |_| {}).await;
    let _detached_guard = if owner == RtOwner::Executor {
        Some(rig.sup.inner().write().await)
    } else {
        None
    };

    let pub0 = rig.sup.published_config().await.unwrap();

    // 5a. Drop ReservationGuard BEFORE mark_renamed -> hold releases (`Cleared`), motion uninhibited.
    {
        let (plan, ..) = keepout_plan(&rig, &pub0, vec![make_box("g1", 0.3)], 1, 10, rig.lease_gen, false);
        let r = match rig
            .sup
            .dispatch_config_request(ConfigRequest::Reserve(ReserveConfig {
                proposal: plan.proposal,
                auth: plan.auth,
                precheck: plan.precheck,
                expected_workspace_revision: None,
                expected_poses_revision: None,
            }))
            .await
            .unwrap()
        {
            ConfigReply::Reserved(Ok(r)) => r,
            _ => panic!("expected Reserved(Ok)"),
        };
        assert!(rig.is_config_inhibited().await, "motion must be inhibited while reserved");
        let guard = ReservationGuard::new(Arc::clone(&rig.sup), r);
        drop(guard);
    }
    let deadline = Instant::now() + Duration::from_secs(2);
    while rig.is_config_inhibited().await {
        assert!(Instant::now() < deadline, "pre-rename ReservationGuard drop did not release hold");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // 5b. Drop ReservationGuard AFTER mark_renamed -> owner moves hold to Reconciling (motion stays inhibited).
    {
        let (plan, ..) = keepout_plan(&rig, &pub0, vec![make_box("g2", 0.3)], 1, 10, rig.lease_gen, false);
        let r = match rig
            .sup
            .dispatch_config_request(ConfigRequest::Reserve(ReserveConfig {
                proposal: plan.proposal,
                auth: plan.auth,
                precheck: plan.precheck,
                expected_workspace_revision: None,
                expected_poses_revision: None,
            }))
            .await
            .unwrap()
        {
            ConfigReply::Reserved(Ok(r)) => r,
            _ => panic!("expected Reserved(Ok)"),
        };
        let mut guard = ReservationGuard::new(Arc::clone(&rig.sup), r);
        guard.mark_renamed();
        drop(guard);
    }
    // Wait until async drop task completes and verify subsequent reserve fails CONFIG_BUSY & motion inhibited.
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        if owner == RtOwner::Legacy {
            if rig.hold_state(ConfigDomain::Keepout).await == Some(HoldState::Reconciling) {
                break;
            }
        } else {
            let (probe, ..) = keepout_plan(&rig, &pub0, vec![make_box("g3", 0.3)], 1, 10, rig.lease_gen, false);
            let res = rig
                .sup
                .dispatch_config_request(ConfigRequest::Reserve(ReserveConfig {
                    proposal: probe.proposal,
                    auth: probe.auth,
                    precheck: probe.precheck,
                    expected_workspace_revision: None,
                    expected_poses_revision: None,
                }))
                .await
                .unwrap();
            if matches!(res, ConfigReply::Reserved(Err(armd::rt_core::requests::config::ConfigError::Busy(_)))) {
                break;
            }
        }
        assert!(Instant::now() < deadline, "post-rename ReservationGuard drop did not enter Reconciling");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(rig.is_config_inhibited().await, "post-rename ReservationGuard drop must keep motion inhibited");

    rig.assert_executor_zero_alloc("ReservationGuard drop before and after rename");
    drop(_detached_guard);
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn reservation_guard_drop_before_and_after_rename_legacy() {
    run_reservation_guard_drop_test(RtOwner::Legacy).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn reservation_guard_drop_before_and_after_rename_executor() {
    run_reservation_guard_drop_test(RtOwner::Executor).await;
}

// ============================================================================
// 6. Legacy calibration apply/restore + motor zero (pre-PR-C eb101bb parity)
//    and Executor fail-closed 409 EXECUTOR_UNSUPPORTED per-op refusal tests
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn calibration_apply_restore_and_motor_zero_legacy() {
    let (vision_addr, _vision_state, vision_jh) = spawn_mock_vision().await;
    let rig = Rig::new(RtOwner::Legacy, |_| {}).await;
    let (base, server_jh) = spawn_http_router(&rig, Some(vision_addr), OperatorAuth::disabled()).await;
    let client = reqwest::Client::new();

    let det_up = armd::api::proxy::DetectorUpstream::parse(&format!("http://{vision_addr}")).unwrap();
    let cal_deps = CalibrationDeps::new(
        rig.calib_path.clone(),
        Some(rig.setup_path.clone()),
        det_up,
    );

    let valid_q = armd::kinematics::r_to_quat(
        &armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -25.0),
    );
    let apply_body = json!({
        "dry_run": false,
        "camera_mount": {
            "offset_m": [0.01, -0.02, 0.05],
            "q_end_cam": valid_q
        },
        "intrinsics": {
            "fx": 831.5, "fy": 830.0, "cx": 321.0, "cy": 179.0,
            "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
            "width": 640, "height": 360
        },
        "table_z_m": 0.012
    });
    let req: ApplyRequest = armd::calibration::parse_apply(&apply_body).expect("parse apply");
    let check: armd::calibration::LeaseCheck = Box::new(|_| Ok(()));

    let applied = armd::calibration::apply(&rig.sup, &cal_deps, req, &check)
        .await
        .expect("legacy calibration apply");
    let backup_path = applied["backup"].as_str().unwrap().to_string();
    let backup_name = Path::new(&backup_path)
        .file_name()
        .unwrap()
        .to_string_lossy()
        .to_string();
    assert!(rig.calib_path.exists());

    let cal_v: Value = client
        .get(format!("{base}/api/v1/calibration"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(cal_v["calibrated"], true);
    let gs_v: Value = client
        .get(format!("{base}/api/v1/grasp/setup"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert!((gs_v["setup"]["table_z_m"].as_f64().unwrap() - 0.012).abs() < 1e-6);

    let restored = armd::calibration::restore(&rig.sup, &cal_deps, &json!({ "backup": backup_name }), &check)
        .await
        .expect("legacy calibration restore");
    assert!(restored["backup"].is_string());
    let cal_after: Value = client
        .get(format!("{base}/api/v1/calibration"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(cal_after["calibrated"], false);

    let mz_req = MotorZeroRequest {
        joints: vec![0],
        dry_run: false,
        force: false,
        method: Some("motor".into()),
    };
    let mz_res = motor_zero::run(&rig.sup, &cal_deps, mz_req, &check)
        .await
        .expect("legacy mock motor zero");
    assert_eq!(mz_res["zero_method"], "motor");
    assert_eq!(mz_res["joints"][0]["verified"], true);

    server_jh.abort();
    vision_jh.abort();
    rig.shutdown().await;
}

/// Shared harness for per-op Executor capability refusal tests: seeds on-disk calibration/grasp/
/// poses/gripper files, runs one excluded operation via WS and via direct Rust API, and proves
/// `409 EXECUTOR_UNSUPPORTED` with zero changes on disk, zero changes in live state, and zero RT allocs.
async fn assert_executor_refuses_op_cleanly(
    path: &str,
    ws_body: Value,
    direct_call: impl for<'a> FnOnce(
        &'a Arc<ArmSupervisor>,
        &'a CalibrationDeps,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<Result<Value, armd::calibration::CalibError>>> + Send + 'a>,
    >,
) {
    let rig = Rig::new(RtOwner::Executor, |_| {}).await;
    let calib_seed = "{\n  \"version\": 1,\n  \"sentinel\": \"untouched\"\n}\n";
    let setup_seed = "{\n  \"table_z_m\": 0.05\n}\n";
    let poses_seed = "{\n  \"joint_names\": [],\n  \"poses\": []\n}\n";
    let grip_seed = "{\n  \"offset_rad\": 0.01\n}\n";
    std::fs::write(&rig.calib_path, calib_seed).unwrap();
    std::fs::write(&rig.setup_path, setup_seed).unwrap();
    std::fs::write(&rig.poses_path, poses_seed).unwrap();
    std::fs::write(&rig.gripper_calib_path, grip_seed).unwrap();

    let (base, server_jh) = spawn_http_router(&rig, None, OperatorAuth::disabled()).await;
    let ws_url = format!("{}/api/v1/ws", base.replace("http://", "ws://"));
    let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let cal_deps = CalibrationDeps::new(rig.calib_path.clone(), Some(rig.setup_path.clone()), det_up);

    let _detached_guard = rig.sup.inner().write().await;
    let pub_before = rig.sup.published_config().await.unwrap();
    let obs_before = rig.sup.hub().latest().unwrap().obs.clone();

    let expected_msg =
        format!("{path} is unavailable on the RT executor in this armd version. Check the API documentation for supported operations.");

    // 1. WS call without a lease on this connection routes through the C-F1 part 2 executor
    //    lease gate (`409 LEASE_LOST`) with zero disk/state mutations and zero RT allocs.
    let (mut ws, _) = tokio_tungstenite::connect_async(&ws_url).await.unwrap();
    let rej = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 1,
            "generation": rig.lease_gen,
            "epoch_id": rig.epoch,
            "path": path,
            "body": ws_body,
        }),
    )
    .await;
    assert_eq!(rej["type"], "command_reject", "{path}: {rej}");
    assert_eq!(rej["status"], 409, "{path}: {rej}");
    assert_eq!(rej["code"], "LEASE_LOST", "{path}: {rej}");

    // 2. Direct legacy Rust entry point on Executor MUST still fail closed with 409 EXECUTOR_UNSUPPORTED.
    if let Some(res) = direct_call(&rig.sup, &cal_deps).await {
        let err = res.expect_err("direct op on executor must fail closed");
        assert_eq!(err.status, 409, "{path}: {err:?}");
        assert_eq!(err.code, "EXECUTOR_UNSUPPORTED", "{path}: {err:?}");
        assert_eq!(err.message, expected_msg, "{path}: {err:?}");
    }

    // 3. Disk untouched (exact bytes + no backups directory created).
    assert_eq!(std::fs::read_to_string(&rig.calib_path).unwrap(), calib_seed);
    assert_eq!(std::fs::read_to_string(&rig.setup_path).unwrap(), setup_seed);
    assert_eq!(std::fs::read_to_string(&rig.poses_path).unwrap(), poses_seed);
    assert_eq!(std::fs::read_to_string(&rig.gripper_calib_path).unwrap(), grip_seed);
    assert!(
        !cal_deps.backup_dir.exists(),
        "{path}: refused executor op must not create backup directory"
    );

    // 4. Live state untouched + no config hold/reconciliation + 0 RT allocations.
    let pub_after = rig.sup.published_config().await.unwrap();
    let obs_after = rig.sup.hub().latest().unwrap().obs.clone();
    assert_eq!(pub_after.joint_zero_offsets, pub_before.joint_zero_offsets);
    assert_eq!(pub_after.calibration_revision, pub_before.calibration_revision);
    assert_eq!(pub_after.workspace_revision, pub_before.workspace_revision);
    assert_eq!(pub_after.poses.revision, pub_before.poses.revision);
    assert_eq!(pub_after.gripper_calib_revision, pub_before.gripper_calib_revision);
    assert!(!pub_after.calibration_busy);
    assert!(!rig.is_config_inhibited().await);
    assert_eq!(obs_after.positions, obs_before.positions);
    assert_eq!(obs_after.epoch_id, obs_before.epoch_id);
    rig.assert_executor_zero_alloc(&format!("executor refusal of {path}"));

    drop(_detached_guard);
    server_jh.abort();
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_routes_in_scope_calibration_paths_through_lease_gate() {
    // In-scope C-F1 part 1 calibration paths are no longer refused with EXECUTOR_UNSUPPORTED
    // on mock Executor: without a lease on this WS connection they fail closed 409 LEASE_LOST,
    // while leaving disk, live state, and RT allocator strictly untouched.
    let rig = Rig::new(RtOwner::Executor, |_| {}).await;
    let (base, server_jh) = spawn_http_router(&rig, None, OperatorAuth::disabled()).await;
    let ws_url = format!("{}/api/v1/ws", base.replace("http://", "ws://"));
    let _detached_guard = rig.sup.inner().write().await;

    let (mut ws, _) = tokio_tungstenite::connect_async(&ws_url).await.unwrap();
    let cases = [
        ("/api/v1/calibration/apply", json!({ "dry_run": true })),
        ("/api/v1/calibration/restore", json!({ "backup": "2026-01-01T00-00-00Z" })),
        (
            motor_zero::PATH,
            json!({ "joints": [1, 2], "method": "software", "force": true, "dry_run": false }),
        ),
        (motor_zero::RESTORE_PATH, json!({ "backup": "2026-01-01T00-00-00Z" })),
    ];
    for (idx, (path, body)) in cases.iter().enumerate() {
        let rej = ws_send_recv(
            &mut ws,
            json!({
                "type": "command",
                "request_id": (idx as u64) + 1,
                "generation": rig.lease_gen,
                "epoch_id": rig.epoch,
                "path": path,
                "body": body,
            }),
        )
        .await;
        assert_eq!(rej["type"], "command_reject", "{path}: {rej}");
        assert_eq!(rej["status"], 409, "{path}: {rej}");
        assert_eq!(rej["code"], "LEASE_LOST", "{path}: {rej}");
    }

    rig.assert_executor_zero_alloc("in-scope calibration WS lease gate");
    drop(_detached_guard);
    server_jh.abort();
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_refuses_hardware_motor_zero_without_side_effects() {
    let body = json!({ "joints": [1], "method": "motor", "dry_run": false });
    let req = MotorZeroRequest {
        joints: vec![0],
        dry_run: false,
        force: false,
        method: Some("motor".into()),
    };
    assert_executor_refuses_op_cleanly(motor_zero::PATH, body, move |sup, deps| {
        Box::pin(async move {
            let check: armd::calibration::LeaseCheck = Box::new(|_| Ok(()));
            Some(motor_zero::run(sup, deps, req, &check).await)
        })
    })
    .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_refuses_driver_backed_software_zero_and_restore_without_side_effects() {
    let sup = Arc::new(
        ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(MinimalHwDriver::new(7))),
    );
    let dir = tempfile::tempdir().unwrap();
    let calib_path = dir.path().join("calibration.json");
    let setup_path = dir.path().join("grasp_setup.json");
    let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(2));
    ecfg.alloc_timing = true;
    let handle = sup.start_executor(ecfg).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let _detached = sup.inner().write().await;

    let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let grasp_deps = GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
    let calib_path_chk = calib_path.clone();
    let cal_deps = CalibrationDeps::new(calib_path, Some(setup_path), det_up.clone());
    let cal_deps_direct = cal_deps.clone();
    let router = armd::api::create_router_calibration(
        sup.clone(),
        det_up,
        grasp_deps,
        armd::diagnostics::DiagnosticsState::global(),
        cal_deps,
        OperatorAuth::disabled(),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server_jh = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });
    let ws_url = format!("ws://{addr}/api/v1/ws");
    let (mut ws, _) = tokio_tungstenite::connect_async(&ws_url).await.unwrap();

    for (idx, (path, body)) in [
        (motor_zero::PATH, json!({ "joints": [1], "method": "software", "dry_run": false })),
        (motor_zero::RESTORE_PATH, json!({ "backup": "2026-01-01T00-00-00Z" })),
    ]
    .into_iter()
    .enumerate()
    {
        let rej = ws_send_recv(
            &mut ws,
            json!({
                "type": "command",
                "request_id": (idx as u64) + 1,
                "generation": 1,
                "epoch_id": 1,
                "path": path,
                "body": body,
            }),
        )
        .await;
        assert_eq!(rej["type"], "command_reject", "{path}: {rej}");
        assert_eq!(rej["status"], 409, "{path}: {rej}");
        assert_eq!(rej["code"], "LEASE_LOST", "{path}: {rej}");
    }

    // Direct legacy Rust APIs still fail closed with 409 EXECUTOR_UNSUPPORTED on Executor.
    let check: armd::calibration::LeaseCheck = Box::new(|_| Ok(()));
    let direct_run_err = motor_zero::run(
        &sup,
        &cal_deps_direct,
        MotorZeroRequest {
            joints: vec![0],
            dry_run: false,
            force: false,
            method: Some("software".into()),
        },
        &check,
    )
    .await
    .expect_err("legacy motor_zero::run must fail closed on executor");
    assert_eq!(direct_run_err.status, 409);
    assert_eq!(direct_run_err.code, "EXECUTOR_UNSUPPORTED");
    let direct_restore_err = motor_zero::restore(
        &sup,
        &cal_deps_direct,
        "2026-01-01T00-00-00Z".into(),
        &check,
    )
    .await
    .expect_err("legacy motor_zero::restore must fail closed on executor");
    assert_eq!(direct_restore_err.status, 409);
    assert_eq!(direct_restore_err.code, "EXECUTOR_UNSUPPORTED");

    assert!(!calib_path_chk.exists(), "refused driver-backed zero must not touch disk");
    assert_eq!(
        sup.published_config().await.unwrap().joint_zero_offsets,
        vec![0.0; 7],
        "refused driver-backed zero must not mutate live joint_zero_offsets"
    );
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
    assert_eq!(sup.inner().control_thread_attempts(), 0);
    drop(_detached);
    server_jh.abort();
    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_refuses_mit_timeout_without_side_effects() {
    assert_executor_refuses_op_cleanly(armd::mit::TIMEOUT_PATH, json!({}), |_, _| {
        Box::pin(async { None })
    })
    .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_refuses_mit_qualification_without_side_effects() {
    assert_executor_refuses_op_cleanly(
        armd::mit::QUALIFICATION_PATH,
        json!({ "joints": [1] }),
        |sup, deps| {
            Box::pin(async move {
                let check: armd::calibration::LeaseCheck = Box::new(|_| Ok(()));
                Some(armd::mit::store_qualification(sup, deps, CalibrationFile::default(), &check).await)
            })
        },
    )
    .await;
}

// ============================================================================
// 7. Gravity-comp (mock zero-alloc vs hardware 503 refusal) + hw motor_zero refusal
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gravity_comp_mock_zero_alloc_and_hw_capability_refusals_executor() {
    // Part A: Mock (driverless) Executor -> gravity_comp enter/exit runs zero-alloc on armd-control.
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let lease_conn = "gc-conn";
    let (lease_gen, epoch) = {
        let mut inner = sup.inner().write().await;
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        let lgen = inner.acquire_lease(lease_conn).unwrap();
        let ep = inner.safety.epoch_id();
        let adm = sup.capture_admission_stamp();
        let admitted = inner.check_admission(adm).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        (lgen, ep)
    };
    let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(2));
    ecfg.alloc_timing = true;
    let handle = sup.start_executor(ecfg).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    let _detached_guard = sup.inner().write().await;

    let adm = capture_config_admission(&sup, 42, lease_gen, Some(epoch));
    let enter = gravity_comp_command(
        &sup,
        adm,
        Some((HolderLabel::new(lease_conn), lease_gen)),
        armd::auth::OperatorRequirement::Required(armd::auth::OperatorGrant::unenforced()),
        true,
        Some(0.8),
        Some(vec![0.2; 6]),
    )
    .await
    .expect("mock gravity_comp enter on executor");
    assert!(enter.active);
    assert!(enter.is_torqued);

    let adm_exit = capture_config_admission(&sup, 42, lease_gen, Some(epoch));
    let exit = gravity_comp_command(
        &sup,
        adm_exit,
        Some((HolderLabel::new(lease_conn), lease_gen)),
        armd::auth::OperatorRequirement::NotRequired,
        false,
        None,
        None,
    )
    .await
    .expect("mock gravity_comp exit on executor");
    assert!(exit.is_torqued);

    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
    assert_eq!(sup.inner().control_thread_attempts(), 0);
    drop(_detached_guard);
    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();

    // Part B: Hardware driver capability gates on Executor (PR0C non-blocking support vs 422 UNSUPPORTED).
    let sup_hw = Arc::new(
        ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(MinimalHwDriver::new(7))),
    );
    // Before executor transfer (Legacy), MinimalHwDriver supports gravity_comp.
    let leg_obs = sup_hw.observation().await.unwrap();
    let leg_schema = sup_hw.schema().await.unwrap();
    assert!(leg_obs.gravity_comp.supported, "legacy hardware should support gravity_comp");
    assert!(leg_schema.capabilities.gravity_comp, "legacy schema should advertise gravity_comp");

    let mut ecfg_hw = ExecutorConfig::for_tests(Duration::from_millis(2));
    ecfg_hw.alloc_timing = true;
    let handle_hw = sup_hw.start_executor(ecfg_hw).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while sup_hw.hub().latest().is_none() {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let _detached_hw = sup_hw.inner().write().await;

    // Adapter 4 lifts the executor-level hardware gate: `executor_hardware_gravity_comp_supported()`
    // is true and `executor_blocks_hardware_gravity_comp(true, true)` is false; instead, drivers
    // without non-blocking mode switching fail closed with `422 UNSUPPORTED` on Executor.
    assert!(
        armd::gravity_comp::executor_hardware_gravity_comp_supported(),
        "executor hardware gravity_comp capability gate must be lifted"
    );
    assert!(
        !armd::gravity_comp::executor_blocks_hardware_gravity_comp(true, true),
        "single predicate must allow hardware gravity_comp on executor"
    );
    assert!(
        !armd::gravity_comp::executor_blocks_hardware_gravity_comp(true, false),
        "single predicate must allow driverless mock gravity_comp on executor"
    );
    assert!(
        !armd::gravity_comp::executor_blocks_hardware_gravity_comp(false, true),
        "single predicate must allow hardware gravity_comp on legacy"
    );
    let exec_obs = sup_hw.observation().await.unwrap();
    let exec_schema = sup_hw.schema().await.unwrap();
    assert!(
        !exec_obs.gravity_comp.supported,
        "MinimalHwDriver without nonblocking_mode_switch must report gravity_comp.supported = false on executor"
    );
    assert_eq!(
        exec_obs.gravity_comp.blocker.as_ref().map(|b| b.code.as_str()),
        Some("UNSUPPORTED"),
        "MinimalHwDriver without nonblocking_mode_switch must report UNSUPPORTED blocker on executor"
    );
    assert!(
        !exec_schema.capabilities.gravity_comp,
        "MinimalHwDriver without nonblocking_mode_switch schema must report capabilities.gravity_comp = false"
    );
    assert!(
        !sup_hw.published_config().await.unwrap().gravity_comp_supported,
        "MinimalHwDriver without nonblocking_mode_switch published_config must report gravity_comp_supported = false"
    );

    let err_enter = gravity_comp_command(
        &sup_hw,
        capture_config_admission(&sup_hw, 1, 0, Some(1)),
        None,
        armd::auth::OperatorRequirement::Required(armd::auth::OperatorGrant::unenforced()),
        true,
        None,
        None,
    )
    .await
    .unwrap_err();
    assert!(
        matches!(&err_enter, ArmError::Rejected { status: 422, code, .. } if code == "UNSUPPORTED"),
        "expected 422 UNSUPPORTED, got {err_enter:?}"
    );

    assert_eq!(handle_hw.stats().total_allocs(), AllocCounts::ZERO);
    assert_eq!(sup_hw.inner().control_thread_attempts(), 0);
    drop(_detached_hw);
    tokio::task::spawn_blocking(move || handle_hw.stop_and_join())
        .await
        .unwrap();

    // Non-blocking-capable hardware driver on OWNER_EXECUTOR advertises gravity_comp support.
    let sup_nb_hw = Arc::new(
        ArmSupervisor::new(ArmConfig::rebot_dm())
            .with_driver(Box::new(MinimalHwDriver::with_nonblocking_mode_switch(7, true))),
    );
    let mut ecfg_nb = ExecutorConfig::for_tests(Duration::from_millis(2));
    ecfg_nb.alloc_timing = true;
    let handle_nb = sup_nb_hw.start_executor(ecfg_nb).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while sup_nb_hw.hub().latest().is_none() {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let _detached_nb = sup_nb_hw.inner().write().await;
    let nb_obs = sup_nb_hw.observation().await.unwrap();
    let nb_schema = sup_nb_hw.schema().await.unwrap();
    assert!(
        nb_obs.gravity_comp.supported,
        "non-blocking hardware driver on executor must report gravity_comp.supported = true"
    );
    assert_ne!(
        nb_obs.gravity_comp.blocker.as_ref().map(|b| b.code.as_str()),
        Some("EXECUTOR_CAPABILITY_UNSUPPORTED"),
        "non-blocking hardware driver on executor must not report EXECUTOR_CAPABILITY_UNSUPPORTED"
    );
    assert!(
        nb_schema.capabilities.gravity_comp,
        "non-blocking hardware driver on executor schema must advertise gravity_comp = true"
    );
    assert!(
        sup_nb_hw.published_config().await.unwrap().gravity_comp_supported,
        "non-blocking hardware driver on executor published_config must report gravity_comp_supported = true"
    );
    assert_eq!(handle_nb.stats().total_allocs(), AllocCounts::ZERO);
    assert_eq!(sup_nb_hw.inner().control_thread_attempts(), 0);
    drop(_detached_nb);
    tokio::task::spawn_blocking(move || handle_nb.stop_and_join())
        .await
        .unwrap();
}

// ============================================================================
// 8. WS Executor routing for PR C paths vs unmigrated paths (zero-alloc + lock-proof)
// ============================================================================

async fn ws_send_recv(
    ws: &mut tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    frame: Value,
) -> Value {
    let expected_req_id = frame.get("request_id").cloned();
    ws.send(Message::Text(frame.to_string().into())).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(15);
    loop {
        let rem = deadline.saturating_duration_since(Instant::now());
        assert!(!rem.is_zero(), "timed out waiting for WS reply");
        let msg = tokio::time::timeout(rem, ws.next())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Message::Text(t) = msg {
            let v: Value = serde_json::from_str(&t).unwrap();
            let ty = v.get("type").and_then(Value::as_str);
            if matches!(ty, Some("command_ack" | "command_reject"))
                && (expected_req_id.is_none() || v.get("request_id") == expected_req_id.as_ref())
            {
                return v;
            }
        }
    }
}

async fn ws_recv_type_within(
    ws: &mut tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    expected_type: &str,
    reject_types: &[&str],
    timeout: Duration,
) -> Value {
    let deadline = Instant::now() + timeout;
    loop {
        let rem = deadline.saturating_duration_since(Instant::now());
        assert!(!rem.is_zero(), "timed out waiting for WS frame type `{expected_type}`");
        let msg = tokio::time::timeout(rem, ws.next())
            .await
            .unwrap_or_else(|_| panic!("timed out waiting for WS frame type `{expected_type}`"))
            .unwrap_or_else(|| panic!("WS stream ended while waiting for `{expected_type}`"))
            .unwrap();
        let Message::Text(t) = msg else {
            continue;
        };
        let v: Value = serde_json::from_str(&t).unwrap();
        let ty = v.get("type").and_then(Value::as_str);
        if ty == Some(expected_type) {
            return v;
        }
        if let Some(got) = ty {
            assert!(
                !reject_types.contains(&got),
                "unexpected WS frame `{got}` while waiting for `{expected_type}`: {v}"
            );
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_executor_routes_pr_c_paths_and_leaves_unmigrated_paths_pending() {
    let rig = Rig::new(RtOwner::Executor, |_| {}).await;
    let auth = OperatorAuth::enforced("123456", 1800);
    let (base, server_jh) = spawn_http_router(&rig, None, auth).await;
    let ws_url = format!("{}/api/v1/ws", base.replace("http://", "ws://"));

    let _detached_guard = rig.sup.inner().write().await;

    let (mut ws, _) = tokio_tungstenite::connect_async(&ws_url).await.unwrap();

    // 1. Unmigrated path (`LEGACY_ONLY_WS_PROBE`) MUST still return 503 EXECUTOR_ROUTING_PENDING,
    // while migrated `/api/v1/torque` without lease returns 409 LEASE_LOST.
    let unmig_rej = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 1,
            "generation": 1,
            "epoch_id": 1,
            "path": armd::api::routes::LEGACY_ONLY_WS_PROBE,
            "body": {}
        }),
    )
    .await;
    assert_eq!(unmig_rej["type"], "command_reject");
    assert_eq!(unmig_rej["status"], 503);
    assert_eq!(unmig_rej["code"], "EXECUTOR_ROUTING_PENDING");

    let torque_rej = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 2,
            "generation": 1,
            "epoch_id": 1,
            "path": "/api/v1/torque",
            "body": { "enable": true }
        }),
    )
    .await;
    assert_eq!(torque_rej["type"], "command_reject");
    assert_eq!(torque_rej["status"], 409);
    assert_eq!(torque_rej["code"], "LEASE_LOST");

    // 2. PR C config path without lease on this WS connection MUST be routed by PR C (409 LEASE_LOST, NOT 503 EXECUTOR_ROUTING_PENDING).
    let cfg_rej = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 3,
            "generation": 1,
            "epoch_id": 1,
            "path": "/api/v1/workspace/keepout",
            "body": { "boxes": [], "expected_revision": 1 }
        }),
    )
    .await;
    assert_eq!(cfg_rej["type"], "command_reject");
    assert_eq!(cfg_rej["status"], 409);
    assert_eq!(cfg_rej["code"], "LEASE_LOST");

    // 3. PR C gravity_comp path without lease MUST also be routed by PR C (409 LEASE_LOST).
    let gc_rej = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 4,
            "generation": 1,
            "epoch_id": 1,
            "path": "/api/v1/mode/gravity_comp",
            "body": { "enable": true }
        }),
    )
    .await;
    assert_eq!(gc_rej["type"], "command_reject");
    assert_eq!(gc_rej["status"], 409);
    assert_eq!(gc_rej["code"], "LEASE_LOST");

    // 4. MIT TIMEOUT commissioning path on Executor routes through C-F1 part 2 live lease gate (409 LEASE_LOST).
    let cal_rej = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 5,
            "generation": 1,
            "epoch_id": 1,
            "path": armd::mit::TIMEOUT_PATH,
            "body": {}
        }),
    )
    .await;
    assert_eq!(cal_rej["type"], "command_reject");
    assert_eq!(cal_rej["status"], 409);
    assert_eq!(cal_rej["code"], "LEASE_LOST");

    rig.assert_executor_zero_alloc("WS executor PR C routing");
    drop(_detached_guard);
    server_jh.abort();
    rig.shutdown().await;
}

// ============================================================================
// 9. Codex review regression invariants (zero-alloc refusals, stale workspace,
//    pre-rename live authority verify, auto gravity-comp exit, exited executor 503)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn codex_review_regression_invariants_executor() {
    // 9a. Workspace-dependent keepout commit refused PLAN_STALE when expected_workspace_revision mismatches.
    let rig = Rig::new(RtOwner::Executor, |_| {}).await;
    let _detached = rig.sup.inner().write().await;
    let pub0 = rig.sup.published_config().await.unwrap();
    let (mut stale_plan, ..) = keepout_plan(&rig, &pub0, vec![make_box("stale_ws", 0.3)], 1, 10, rig.lease_gen, false);
    stale_plan.expected_workspace_revision = Some(pub0.workspace_revision + 99);
    let err = run_config_commit(&rig.sup, stale_plan, || Ok(()), |_, _| {})
        .await
        .unwrap_err();
    assert!(
        matches!(&err, ArmError::Motion(armd::motion::MotionError::PlanStale(_))),
        "expected PlanStale for stale workspace_revision, got {err:?}"
    );
    assert!(!rig.keepout_path.exists());
    assert!(!rig.is_config_inhibited().await);

    // 9b. Pre-rename live owner authority check (`VerifyAuthority`): bump stop_gen AFTER reserve
    // and BEFORE rename -> rename MUST NOT happen, hold releases `Cleared`.
    let sup_hook = Arc::clone(&rig.sup);
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        after_reserve_before_rename: Some(Arc::new(move || {
            let _ = sup_hook.executor_handle().unwrap().stop_requests().request();
        })),
        ..Default::default()
    });
    let (plan_stop, ..) = keepout_plan(&rig, &pub0, vec![make_box("stop_before_rename", 0.3)], 1, 10, rig.lease_gen, false);
    let err = run_config_commit(&rig.sup, plan_stop, || Ok(()), |_, _| {})
        .await
        .unwrap_err();
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());
    assert!(
        matches!(&err, ArmError::Rejected { status: 409, code, .. } if code == "STOPPED"),
        "expected 409 STOPPED from pre-rename VerifyAuthority, got {err:?}"
    );
    assert!(!rig.keepout_path.exists(), "destination file must not be renamed after pre-rename stop");
    assert!(!rig.is_config_inhibited().await, "hold must be Cleared after pre-rename stop");

    // 9c. Maintenance `set_joint_zero_offsets_async` refusal allocates 0 on armd-control.
    let _ = rig.sup.trigger_e_stop().await;
    let handle_ref = rig.sup.executor_handle().unwrap();
    let legacy_err = handle_ref
        .set_joint_zero_offsets_async(vec![0.0; 7])
        .await
        .unwrap()
        .expect_err("executor must refuse set_joint_zero_offsets_async");
    assert!(
        legacy_err.contains("EXECUTOR_UNSUPPORTED"),
        "expected EXECUTOR_UNSUPPORTED, got: {legacy_err}"
    );

    rig.assert_executor_zero_alloc("stale workspace + pre-rename VerifyAuthority + E-stop zero refusal");
    drop(_detached);

    // 9d. Stopped executor MUST fail closed 503 CONFIG_UNAVAILABLE on `published_config()`.
    let handle = rig.sup.executor_handle().unwrap();
    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
    let stopped_err = rig
        .sup
        .published_config()
        .await
        .err()
        .expect("stopped executor must fail closed");
    assert!(
        matches!(&stopped_err, ArmError::Rejected { status: 503, code, .. } if code == "CONFIG_UNAVAILABLE"),
        "stopped executor must reject published_config() with 503 CONFIG_UNAVAILABLE, got {stopped_err:?}"
    );

    // 9e. Automatic gravity-comp exit on lease timeout is split into two standalone tests below:
    //     - `automatic_gravity_comp_exit_default_resting_pose_zero_alloc_executor` (default
    //       `resting_pose` restored, marked #[ignore] while NormalUnload park allocates)
    //     - `automatic_gravity_comp_exit_without_park_zero_alloc_executor` (no park, asserts ZERO)

    // 9f. Hardware driver gripper calibration validates against cached_driver_pos_limits (0 mutex lock, 0 alloc).
    let sup_hw = Arc::new(
        ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(MinimalHwDriver::new(7))),
    );
    let lease_conn_hw = "hw-grip-conn";
    let (lgen_hw, ep_hw) = {
        let mut inner = sup_hw.inner().write().await;
        let l = inner.acquire_lease(lease_conn_hw).unwrap();
        (l, inner.safety.epoch_id())
    };
    let mut ecfg_hw = ExecutorConfig::for_tests(Duration::from_millis(2));
    ecfg_hw.alloc_timing = true;
    let handle_hw = sup_hw.start_executor(ecfg_hw).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while sup_hw.hub().latest().is_none() {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let _detached_hw = sup_hw.inner().write().await;
    let pub_hw = sup_hw.published_config().await.unwrap();
    let next_pol = pub_hw.config.gripper_policy.clone().unwrap();
    let adm_hw = capture_config_admission(&sup_hw, 88, lgen_hw, Some(ep_hw));
    let prop_hw = build_config_proposal(
        &sup_hw,
        ConfigDomain::GripperCalibration,
        pub_hw.gripper_calib_revision,
        adm_hw,
        lgen_hw,
        pub_hw.workspace_revision,
    );
    let out_hw = run_config_commit(
        &sup_hw,
        ConfigCommitPlan {
            proposal: prop_hw,
            auth: ConfigAuthContext {
                admission: adm_hw,
                lease_holder: Some((HolderLabel::new(lease_conn_hw), lgen_hw)),
            },
            precheck: ReservePrecheck::GripperCalibration {
                candidate_policy: Some(next_pol.clone()),
            },
            candidate: ConfigCandidate::GripperCalibration {
                offset_rad: Some(0.01),
                policy: next_pol,
                jaw_opening: None,
                clear_stale: true,
            },
            write: ConfigWriteOp::Volatile,
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        move |cfg, act| {
            cfg.gripper_calib_offset = Some(0.01);
            cfg.gripper_calib_invalid = false;
            cfg.gripper_calib_revision = act.revision;
        },
    )
    .await
    .expect("hw gripper calib commit via cached_driver_pos_limits");
    assert_eq!(out_hw.activated.revision, 2);
    assert_eq!(handle_hw.stats().total_allocs(), AllocCounts::ZERO);
    assert_eq!(sup_hw.inner().control_thread_attempts(), 0);
    drop(_detached_hw);
    tokio::task::spawn_blocking(move || handle_hw.stop_and_join())
        .await
        .unwrap();
}

async fn run_automatic_gravity_comp_exit_alloc_test(clear_resting_pose: bool) {
    let mut cfg_gc = ArmConfig::rebot_dm();
    if clear_resting_pose {
        cfg_gc.resting_pose = None;
    }
    let sup_gc = Arc::new(ArmSupervisor::new(cfg_gc));
    let lease_conn = "gc-auto-exit";
    let (lease_gen, epoch) = {
        let mut inner = sup_gc.inner().write().await;
        inner.lease_timeout = Duration::from_millis(60);
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        let lgen = inner.acquire_lease(lease_conn).unwrap();
        let ep = inner.safety.epoch_id();
        let adm = sup_gc.capture_admission_stamp();
        let admitted = inner.check_admission(adm).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        (lgen, ep)
    };
    let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(2));
    ecfg.alloc_timing = true;
    let handle_gc = sup_gc.start_executor(ecfg).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while sup_gc.hub().latest().is_none() {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let _detached_gc = sup_gc.inner().write().await;
    let adm = capture_config_admission(&sup_gc, 77, lease_gen, Some(epoch));
    let enter = gravity_comp_command(
        &sup_gc,
        adm,
        Some((HolderLabel::new(lease_conn), lease_gen)),
        armd::auth::OperatorRequirement::Required(armd::auth::OperatorGrant::unenforced()),
        true,
        Some(0.8),
        Some(vec![0.2; 6]),
    )
    .await
    .expect("enter gravity comp");
    assert!(enter.active);
    // Wait for lease watchdog (> 60 ms) to trigger automatic gravity-comp exit on armd-control.
    let wait_exit = Instant::now() + Duration::from_secs(2);
    loop {
        if let Some(s) = sup_gc.hub().latest() {
            if s.obs.control_mode != armd::model::ControlMode::GravityComp {
                break;
            }
        }
        assert!(Instant::now() < wait_exit, "timed out waiting for automatic gravity_comp exit");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(
        handle_gc.stats().total_allocs(),
        AllocCounts::ZERO,
        "automatic gravity-comp exit allocated on armd-control: {:?}",
        handle_gc.stats().total_allocs()
    );
    assert_eq!(sup_gc.inner().control_thread_attempts(), 0);
    drop(_detached_gc);
    tokio::task::spawn_blocking(move || handle_gc.stop_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "NormalUnload watchdog park allocates on armd-control; fixed by PR M (feat/rt-m-motion)"]
async fn automatic_gravity_comp_exit_default_resting_pose_zero_alloc_executor() {
    run_automatic_gravity_comp_exit_alloc_test(false).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn automatic_gravity_comp_exit_without_park_zero_alloc_executor() {
    run_automatic_gravity_comp_exit_alloc_test(true).await;
}

// ============================================================================
// 11. M3: gripper_zero_check(store_offset=true) routed through common commit path
//         on Legacy (pre-rename VerifyAuthority + dir-sync failure -> Reconciling)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zero_check_store_offset_legacy_pre_rename_verify_and_dir_sync_reconcile() {
    // 11a. Pre-rename revocation (E-stop during after_reserve_before_rename on Legacy tick_shared):
    //      fresh owner VerifyAuthority aborts BEFORE rename, file untouched, hold Cleared.
    let dir1 = tempfile::tempdir().unwrap();
    let path1 = dir1.path().join("gripper_calib.json");
    let sup1 = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let id1 = {
        let mut inner = sup1.inner().write().await;
        inner.lease_enabled = false;
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.measured_positions[6] = -0.05;
        inner.commanded_positions[6] = -0.05;
        inner.target_positions[6] = -0.05;
        inner.gripper_calib_path = Some(path1.clone());
        inner.set_mock_gripper_stall_offset(Some(0.05));
        let ep = inner.safety.epoch_id();
        let adm = sup1.capture_admission_stamp();
        let admitted = inner.check_admission(adm).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        let adm2 = sup1.capture_admission_stamp();
        let admitted2 = inner.check_admission(adm2).unwrap();
        armd::SupervisorInner::start_gripper_zero_check(
            admitted2,
            &json!({"threshold_rad": 0.10, "store_offset": true}),
            ep,
        )
        .unwrap()
        .0
    };
    let (at_hook_tx, at_hook_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (go_tx, go_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let go_rx = Arc::new(std::sync::Mutex::new(go_rx));
    sup1.set_config_commit_test_hooks(ConfigCommitTestHooks {
        after_reserve_before_rename: Some(Arc::new(move || {
            let _ = at_hook_tx.send(());
            let _ = go_rx.lock().unwrap().recv();
        })),
        ..Default::default()
    });
    // Drive legacy ticks until zero_check spawns the deferred commit task and enters the hook.
    let sup1_tick = Arc::clone(&sup1);
    let ticker = tokio::spawn(async move {
        for _ in 0..200 {
            sup1_tick.tick(0.02).await;
            if sup1_tick.inner().read().await.zero_check_persisting.is_some() {
                break;
            }
        }
    });
    tokio::task::spawn_blocking(move || at_hook_rx.recv_timeout(Duration::from_secs(3)).unwrap())
        .await
        .unwrap();
    let _ = ticker.await;
    // Trigger E-stop BEFORE pre-rename VerifyAuthority runs.
    sup1.trigger_e_stop_checked().await.unwrap();
    go_tx.send(()).unwrap();
    let dl = Instant::now() + Duration::from_secs(3);
    loop {
        let done = {
            let inner = sup1.inner().read().await;
            inner.last_action.as_ref().is_some_and(|a| a.id == id1 && !a.is_running())
        };
        if done {
            break;
        }
        assert!(Instant::now() < dl, "legacy zero_check did not terminate after pre-rename E-stop");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(!path1.exists(), "Legacy pre-rename VerifyAuthority must abort before rename");
    {
        let inner = sup1.inner().read().await;
        assert!(!inner.core.motion_inhibited_by_config(), "pre-rename abort must leave hold Cleared");
        assert_eq!(inner.gripper_calib_offset, None, "old policy must stay unchanged");
    }

    // 11b. Dir-sync failure on Legacy tick_shared: rename occurs, OLD policy stays active,
    //      hold enters Reconciling, motion stays inhibited!
    let dir2 = tempfile::tempdir().unwrap();
    let path2 = dir2.path().join("gripper_calib.json");
    let sup2 = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let id2 = {
        let mut inner = sup2.inner().write().await;
        inner.lease_enabled = false;
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.measured_positions[6] = -0.05;
        inner.commanded_positions[6] = -0.05;
        inner.target_positions[6] = -0.05;
        inner.gripper_calib_path = Some(path2.clone());
        inner.set_mock_gripper_stall_offset(Some(0.05));
        let ep = inner.safety.epoch_id();
        let adm = sup2.capture_admission_stamp();
        let admitted = inner.check_admission(adm).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        let adm2 = sup2.capture_admission_stamp();
        let admitted2 = inner.check_admission(adm2).unwrap();
        armd::SupervisorInner::start_gripper_zero_check(
            admitted2,
            &json!({"threshold_rad": 0.10, "store_offset": true}),
            ep,
        )
        .unwrap()
        .0
    };
    sup2.set_config_commit_test_hooks(ConfigCommitTestHooks {
        fail_dir_sync_once: Some(Arc::new(AtomicBool::new(true))),
        ..Default::default()
    });
    for _ in 0..200 {
        sup2.tick(0.02).await;
        if sup2.inner().read().await.zero_check_persisting.is_some() {
            break;
        }
    }
    let dl2 = Instant::now() + Duration::from_secs(3);
    loop {
        let done = {
            let inner = sup2.inner().read().await;
            inner.last_action.as_ref().is_some_and(|a| a.id == id2 && !a.is_running())
        };
        if done {
            break;
        }
        assert!(Instant::now() < dl2, "legacy zero_check did not terminate after dir-sync failure");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(path2.exists(), "rename happened before dir-sync failure");
    {
        let inner = sup2.inner().read().await;
        let a = inner.last_action.as_ref().unwrap();
        assert_eq!(a.state, "failed", "{a:?}");
        assert_eq!(a.code.as_deref(), Some("PERSIST_FAILED"), "{a:?}");
        assert_eq!(a.durability_confirmed, Some(false), "{a:?}");
        assert_eq!(inner.gripper_calib_offset, None, "old policy must stay active on dir-sync failure");
        assert!(inner.core.motion_inhibited_by_config(), "dir-sync failure must inhibit motion");
        assert_eq!(
            inner.core.config_held(ConfigDomain::GripperCalibration).map(|h| h.state),
            Some(HoldState::Reconciling)
        );
    }
}
