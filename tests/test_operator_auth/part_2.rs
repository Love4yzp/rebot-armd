
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn poses_grasp_setup_and_calibration_revision_and_atomic_persist() {
    let _serial = WRITE_DELAY_SERIAL.lock().await;
    let dir = tempfile::tempdir().unwrap();
    let keepout_path = dir.path().join("keepout.json");
    let collision_path = dir.path().join("collision.json");
    let calib_path = dir.path().join("gripper_calib.json");
    let poses_path = dir.path().join("poses.json");
    let setup_path = dir.path().join("grasp_setup.json");

    // 1. Calibration startup invalid-file reset uses StagedWrite and bumps grasp_setup_revision
    std::fs::write(&setup_path, r#"{"table_z_m": 0.05, "camera_tilt_deg": -20.0}"#).unwrap();
    let bad_cal = dir.path().join("bad_calibration.json");
    std::fs::write(&bad_cal, r#"{"camera_mount":{"q_end_cam":[9,0,0,0],"offset_m":[0,0,0]}}"#).unwrap();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(TestArm::new())));
    sup.tick(0.02).await;
    armd::grasp::load_into(&sup, &setup_path).await;
    armd::calibration::load_into(&sup, &bad_cal, Some(&setup_path)).await.unwrap();
    // Startup reset wrote profile defaults back to setup_path and incremented grasp_setup_revision (1 -> 2)
    assert_eq!(sup.inner().read().await.grasp_setup_revision, 2);
    assert!(setup_path.exists());

    armd::keepout::load_into(&sup, &keepout_path).await.unwrap();
    armd::collision::load_into(&sup, &collision_path).await;
    armd::gripper_calib::load_into(&sup, &calib_path).await;
    {
        let mut inner = sup.inner().write().await;
        inner.poses.path = Some(poses_path.clone());
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
    }

    let vision_state = Arc::new(std::sync::Mutex::new((
        1u64,
        json!({"fx": 824.0, "fy": 824.0, "cx": 320.0, "cy": 180.0, "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0, "width": 640, "height": 360, "marker_size": 0.05}),
    )));
    let v_get = vision_state.clone();
    let v_put = vision_state.clone();
    let vision_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let vision_addr = vision_listener.local_addr().unwrap();
    let vision_app = axum::Router::new().route(
        "/api/calibration/intrinsics",
        axum::routing::get(move || {
            let v_get = v_get.clone();
            async move {
                let st = v_get.lock().unwrap();
                let mut obj = st.1.as_object().unwrap().clone();
                obj.insert("revision".into(), json!(st.0));
                obj.insert("api_version".into(), json!(2));
                axum::Json(Value::Object(obj))
            }
        })
        .put(move |axum::Json(body): axum::Json<Value>| {
            let v_put = v_put.clone();
            async move {
                use axum::response::IntoResponse;
                let mut st = v_put.lock().unwrap();
                if body.get("expected_revision").and_then(Value::as_u64) != Some(st.0) {
                    return (
                        axum::http::StatusCode::CONFLICT,
                        axum::Json(json!({"error": "REVISION_MISMATCH", "revision": st.0})),
                    )
                        .into_response();
                }
                st.0 += 1;
                let obj = st.1.as_object_mut().unwrap();
                for k in ["fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3", "width", "height", "marker_size"] {
                    if let Some(v) = body.get(k) {
                        obj.insert(k.into(), v.clone());
                    }
                }
                let mut out = obj.clone();
                out.insert("revision".into(), json!(st.0));
                out.insert("api_version".into(), json!(2));
                axum::Json(Value::Object(out)).into_response()
            }
        }),
    );
    tokio::spawn(async move { axum::serve(vision_listener, vision_app).await.unwrap(); });

    let auth = OperatorAuth::enforced("123456", 1800);
    sup.set_operator_auth_enforced(true).await;
    let _main_exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    let det_up = armd::api::proxy::DetectorUpstream::parse(&format!("http://{vision_addr}")).unwrap();
    let grasp_deps = armd::grasp::GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
    let cal_deps = armd::calibration::CalibrationDeps::new(
        dir.path().join("calibration.json"),
        Some(setup_path.clone()),
        det_up.clone(),
    );
    let router = armd::api::create_router_calibration(
        sup.clone(),
        det_up,
        grasp_deps,
        armd::diagnostics::DiagnosticsState::global(),
        cal_deps,
        auth,
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });
    let client = reqwest::Client::new();
    let base = format!("http://{addr}");

    // GET endpoints return latest revision
    let g_poses: Value = client.get(format!("{base}/api/v1/poses")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_poses["revision"], 1);
    let g_grasp: Value = client.get(format!("{base}/api/v1/grasp/setup")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_grasp["revision"], 2);

    // Unlock and acquire lease
    let unlock: Value = client.post(format!("{base}/api/v1/auth/unlock")).json(&json!({"pin": "123456"})).send().await.unwrap().json().await.unwrap();
    let tok = unlock["token"].as_str().unwrap().to_string();
    let mut ws = connect_ws_with_header(addr, "Authorization", Some(&format!("Bearer {tok}"))).await;
    let g = acquire(&mut ws, "op", false).await["generation"].as_u64().unwrap();
    let epoch = sup.get_observation().await.epoch_id;

    // 2. When auth.is_enforced(), omitting expected_revision MUST fail with 400 INVALID_COMMAND on all 6 privileged writes
    for (path, body) in [
        ("/api/v1/workspace/keepout", json!({"boxes": []})),
        ("/api/v1/safety/collision", json!({"enabled": false})),
        ("/api/v1/gripper/calibration", json!({"offset_rad": 0.01})),
        ("/api/v1/poses/save", json!({"name": "scan"})),
        ("/api/v1/poses/delete", json!({"name": "scan"})),
        ("/api/v1/grasp/setup", json!({"table_z_m": 0.02})),
    ] {
        let rej = common::rpc(&mut ws, g, epoch, path, body).await;
        assert_eq!(rej["type"], "command_reject", "{path}: {rej}");
        assert_eq!(rej["status"], 400, "{path}: {rej}");
        assert_eq!(rej["code"], "INVALID_COMMAND", "{path}: {rej}");
    }

    // 3. Stale expected_revision -> 409 POLICY_REVISION_MISMATCH preserving current_revision
    let stale_p = common::rpc(&mut ws, g, epoch, "/api/v1/poses/save", json!({"name": "scan", "expected_revision": 99})).await;
    assert_eq!(stale_p["status"], 409);
    assert_eq!(stale_p["code"], "POLICY_REVISION_MISMATCH");
    assert_eq!(stale_p["current_revision"], 1);

    let stale_g = common::rpc(&mut ws, g, epoch, "/api/v1/grasp/setup", json!({"table_z_m": 0.02, "expected_revision": 99})).await;
    assert_eq!(stale_g["status"], 409);
    assert_eq!(stale_g["code"], "POLICY_REVISION_MISMATCH");
    assert_eq!(stale_g["current_revision"], 2);

    // 4. Valid poses/save, poses/delete, grasp/setup bump revisions and persist atomically
    let ack_ps = common::rpc(&mut ws, g, epoch, "/api/v1/poses/save", json!({"name": "scan", "expected_revision": 1})).await;
    assert_eq!(ack_ps["type"], "command_ack", "{ack_ps}");
    assert_eq!(ack_ps["revision"], 2);
    assert_eq!(ack_ps["persisted"], true);
    let g_poses2: Value = client.get(format!("{base}/api/v1/poses")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_poses2["revision"], 2);
    assert_eq!(g_poses2["poses"].as_array().unwrap().len(), 1);

    let ack_pd = common::rpc(&mut ws, g, epoch, "/api/v1/poses/delete", json!({"name": "scan", "expected_revision": 2})).await;
    assert_eq!(ack_pd["type"], "command_ack", "{ack_pd}");
    assert_eq!(ack_pd["revision"], 3);
    assert_eq!(ack_pd["persisted"], true);

    let ack_gs = common::rpc(&mut ws, g, epoch, "/api/v1/grasp/setup", json!({"table_z_m": 0.03, "expected_revision": 2})).await;
    assert_eq!(ack_gs["type"], "command_ack", "{ack_gs}");
    assert_eq!(ack_gs["revision"], 3);
    assert_eq!(ack_gs["persisted"], true);
    let g_grasp3: Value = client.get(format!("{base}/api/v1/grasp/setup")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_grasp3["revision"], 3);
    assert!((g_grasp3["setup"]["table_z_m"].as_f64().unwrap() - 0.03).abs() < 1e-6);

    // 5. PERSIST_FAILED before rename preserves disk, memory, and revision (blocker on poses_path + unreachable setup_path)
    let blocker = dir.path().join("blocker_file");
    std::fs::write(&blocker, b"x").unwrap();
    let sup_ps_fail = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(TestArm::new())));
    {
        let mut inner = sup_ps_fail.inner().write().await;
        inner.poses.path = Some(blocker.join("poses.json"));
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
    }
    let (addr_ps, _ps_exec_guard) = spawn_executor_auth_server(sup_ps_fail.clone(), OperatorAuth::enforced("123456", 1800)).await;
    let tok_ps = client.post(format!("http://{addr_ps}/api/v1/auth/unlock")).json(&json!({"pin": "123456"})).send().await.unwrap().json::<Value>().await.unwrap()["token"].as_str().unwrap().to_string();
    let mut ws_ps = connect_ws_with_header(addr_ps, "Authorization", Some(&format!("Bearer {tok_ps}"))).await;
    let g_ps = acquire(&mut ws_ps, "op_ps", false).await["generation"].as_u64().unwrap();
    let ep_ps = sup_ps_fail.get_observation().await.epoch_id;
    let fail_ps = common::rpc(&mut ws_ps, g_ps, ep_ps, "/api/v1/poses/save", json!({"name": "bad", "expected_revision": 1})).await;
    assert_eq!(fail_ps["code"], "PERSIST_FAILED", "{fail_ps}");
    let g_poses_after_fail: Value = client.get(format!("http://{addr_ps}/api/v1/poses")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_poses_after_fail["revision"], 1);
    assert_eq!(g_poses_after_fail["poses"].as_array().unwrap().len(), 0);

    // For grasp/setup PERSIST_FAILED: spawn an auth router whose GraspDeps.setup_path is under blocker
    let sup_gs_fail = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(TestArm::new())));
    sup_gs_fail.set_operator_auth_enforced(true).await;
    let gs_exec = sup_gs_fail
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    let auth_gs = OperatorAuth::enforced("123456", 1800);
    let det_gs = armd::api::proxy::DetectorUpstream::from_env();
    let router_gs = armd::api::create_router_with(
        sup_gs_fail.clone(),
        det_gs.clone(),
        armd::grasp::GraspDeps::http(det_gs, Some(blocker.join("grasp_setup.json"))),
        auth_gs,
    );
    let l_gs = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr_gs = l_gs.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(l_gs, router_gs).await.unwrap(); });
    let tok_gs = client.post(format!("http://{addr_gs}/api/v1/auth/unlock")).json(&json!({"pin": "123456"})).send().await.unwrap().json::<Value>().await.unwrap()["token"].as_str().unwrap().to_string();
    let mut ws_gs = connect_ws_with_header(addr_gs, "Authorization", Some(&format!("Bearer {tok_gs}"))).await;
    let g_gs = acquire(&mut ws_gs, "op_gs", false).await["generation"].as_u64().unwrap();
    let ep_gs = sup_gs_fail.get_observation().await.epoch_id;
    let fail_gs = common::rpc(&mut ws_gs, g_gs, ep_gs, "/api/v1/grasp/setup", json!({"table_z_m": 0.09, "expected_revision": 1})).await;
    assert_eq!(fail_gs["code"], "PERSIST_FAILED", "{fail_gs}");
    let g_grasp_after_fail: Value = client.get(format!("http://{addr_gs}/api/v1/grasp/setup")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_grasp_after_fail["revision"], 1);
    let _ = tokio::task::spawn_blocking(move || gs_exec.stop_and_join()).await;

    // 6. Post-stage re-check: auth/lock during poses/save staging -> OPERATOR_REQUIRED, zero mutation, zero temp files
    use futures_util::StreamExt;
    armd::persist::TEST_WRITE_DELAY_MS.store(250, std::sync::atomic::Ordering::Relaxed);
    common::send(&mut ws, json!({
        "type": "command", "request_id": 700_001, "generation": g, "epoch_id": epoch,
        "path": "/api/v1/poses/save", "body": {"name": "during_lock", "expected_revision": 3}
    })).await;
    tokio::time::sleep(Duration::from_millis(50)).await;
    let lock_res = client.post(format!("{base}/api/v1/auth/lock")).header(AUTHORIZATION.as_str(), format!("Bearer {tok}")).send().await.unwrap();
    assert_eq!(lock_res.status(), 200);
    let rej_lock = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let msg: Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg.get("request_id") == Some(&json!(700_001)) { break msg; }
        }
    }).await.unwrap();
    armd::persist::TEST_WRITE_DELAY_MS.store(0, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(rej_lock["code"], "OPERATOR_REQUIRED", "{rej_lock}");
    let g_poses_lock: Value = client.get(format!("{base}/api/v1/poses")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_poses_lock["revision"], 3);
    assert_eq!(g_poses_lock["poses"].as_array().unwrap().len(), 0);

    // Re-unlock & test post-stage lease release during grasp/setup staging -> LEASE_LOST
    let tok2 = client.post(format!("{base}/api/v1/auth/unlock")).json(&json!({"pin": "123456"})).send().await.unwrap().json::<Value>().await.unwrap()["token"].as_str().unwrap().to_string();
    let mut ws2 = connect_ws_with_header(addr, "Authorization", Some(&format!("Bearer {tok2}"))).await;
    let g2 = acquire(&mut ws2, "op2", true).await["generation"].as_u64().unwrap();
    armd::persist::TEST_WRITE_DELAY_MS.store(250, std::sync::atomic::Ordering::Relaxed);
    common::send(&mut ws2, json!({
        "type": "command", "request_id": 700_002, "generation": g2, "epoch_id": epoch,
        "path": "/api/v1/grasp/setup", "body": {"table_z_m": 0.07, "expected_revision": 3}
    })).await;
    tokio::time::sleep(Duration::from_millis(50)).await;
    let _ = common::ws_reply(&mut ws2, json!({"type": "release_lease", "generation": g2}), &["lease_released"]).await;
    let rej_lease = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let msg: Value = serde_json::from_str(&ws2.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg.get("request_id") == Some(&json!(700_002)) { break msg; }
        }
    }).await.unwrap();
    armd::persist::TEST_WRITE_DELAY_MS.store(0, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(rej_lease["code"], "LEASE_LOST", "{rej_lease}");
    let g_grasp_lease: Value = client.get(format!("{base}/api/v1/grasp/setup")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_grasp_lease["revision"], 3);
    assert!((g_grasp_lease["setup"]["table_z_m"].as_f64().unwrap() - 0.03).abs() < 1e-6);

    // 7. Calibration apply & restore via WS increment grasp_setup_revision and write atomically (executor-owned)
    let sup_cal = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(TestArm::new())));
    armd::grasp::load_into(&sup_cal, &setup_path).await;
    sup_cal.set_operator_auth_enforced(true).await;
    let cal_exec = sup_cal.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap();
    let cal_auth = OperatorAuth::enforced("123456", 1800);
    let det_cal = armd::api::proxy::DetectorUpstream::parse(&format!("http://{vision_addr}")).unwrap();
    let cal_router = armd::api::create_router_calibration(
        sup_cal.clone(),
        det_cal.clone(),
        armd::grasp::GraspDeps::http(det_cal.clone(), Some(setup_path.clone())),
        armd::diagnostics::DiagnosticsState::global(),
        armd::calibration::CalibrationDeps::new(
            dir.path().join("calibration.json"),
            Some(setup_path.clone()),
            det_cal,
        ),
        cal_auth,
    );
    let l_cal = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr_cal = l_cal.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(l_cal, cal_router).await.unwrap(); });
    let base_cal = format!("http://{addr_cal}");
    let tok_cal = client.post(format!("{base_cal}/api/v1/auth/unlock")).json(&json!({"pin": "123456"})).send().await.unwrap().json::<Value>().await.unwrap()["token"].as_str().unwrap().to_string();
    let mut g3_ws = connect_ws_with_header(addr_cal, "Authorization", Some(&format!("Bearer {tok_cal}"))).await;
    let granted3 = acquire(&mut g3_ws, "op3", true).await;
    assert_eq!(granted3["type"], "lease_granted", "{granted3}");
    let g3 = granted3["generation"].as_u64().unwrap();
    let cur_epoch = sup_cal.get_observation().await.epoch_id;
    let q_tilt = armd::kinematics::r_to_quat(&armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -15.0));
    let apply_body = json!({
        "intrinsics": {"fx": 831.5, "fy": 829.0, "cx": 318.2, "cy": 183.4, "k1": 0.05, "k2": -0.1, "p1": 0.0, "p2": 0.0, "k3": 0.0, "width": 640, "height": 360, "marker_size": 0.05},
        "camera_mount": {"offset_m": [-0.0728, 0.0012, 0.0655], "q_end_cam": q_tilt},
        "table_z_m": 0.015,
        "dry_run": false
    });
    let apply_out = common::rpc(&mut g3_ws, g3, cur_epoch, "/api/v1/calibration/apply", apply_body).await;
    assert_eq!(apply_out["type"], "command_ack", "{apply_out}");
    assert_eq!(apply_out["grasp_revision"], 2, "{apply_out}");
    let backup_name = std::path::Path::new(apply_out["backup"].as_str().unwrap())
        .file_name().unwrap().to_string_lossy().into_owned();
    let g_grasp4: Value = client.get(format!("{base_cal}/api/v1/grasp/setup")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_grasp4["revision"], 2);

    let restore_out = common::rpc(&mut g3_ws, g3, cur_epoch, "/api/v1/calibration/restore", json!({"backup": backup_name})).await;
    assert_eq!(restore_out["type"], "command_ack", "{restore_out}");
    assert_eq!(restore_out["grasp_revision"], 3, "{restore_out}");
    let g_grasp5: Value = client.get(format!("{base_cal}/api/v1/grasp/setup")).send().await.unwrap().json().await.unwrap();
    assert_eq!(g_grasp5["revision"], 3);
    assert!((g_grasp5["setup"]["table_z_m"].as_f64().unwrap() - 0.03).abs() < 1e-6);
    let _ = tokio::task::spawn_blocking(move || cal_exec.stop_and_join()).await;

    // Post-stage epoch re-check: trigger EStop during collision staging -> EPOCH_MISMATCH, zero mutation
    let mut g4_ws = connect_ws_with_header(addr, "Authorization", Some(&format!("Bearer {tok2}"))).await;
    let g4 = acquire(&mut g4_ws, "op4", true).await["generation"].as_u64().unwrap();
    let cur_epoch = sup.get_observation().await.epoch_id;
    armd::persist::TEST_WRITE_DELAY_MS.store(250, std::sync::atomic::Ordering::Relaxed);
    common::send(&mut g4_ws, json!({
        "type": "command", "request_id": 700_003, "generation": g4, "epoch_id": cur_epoch,
        "path": "/api/v1/safety/collision", "body": {"enabled": true, "expected_revision": 1}
    })).await;
    tokio::time::sleep(Duration::from_millis(50)).await;
    let es = client.post(format!("{base}/api/v1/safety/e_stop")).send().await.unwrap();
    assert_eq!(es.status(), 200);
    let rej_epoch = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let msg: Value = serde_json::from_str(&g4_ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg.get("request_id") == Some(&json!(700_003)) { break msg; }
        }
    }).await.unwrap();
    armd::persist::TEST_WRITE_DELAY_MS.store(0, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(rej_epoch["code"], "EPOCH_MISMATCH", "{rej_epoch}");
    let col_after: Value = client.get(format!("{base}/api/v1/safety/collision")).send().await.unwrap().json().await.unwrap();
    assert_eq!(col_after["enabled"], false);
    assert_eq!(col_after["revision"], 1);

    // 8. When !auth.is_enforced() (mock/sim), omitting expected_revision remains backward-compatible
    let sup_sim = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(TestArm::new())));
    {
        let mut inner = sup_sim.inner().write().await;
        inner.poses.path = Some(dir.path().join("sim_poses.json"));
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
    }
    let sim_exec = sup_sim
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    let det_sim = armd::api::proxy::DetectorUpstream::from_env();
    let router_sim = armd::api::create_router_with(
        sup_sim.clone(),
        det_sim.clone(),
        armd::grasp::GraspDeps::http(det_sim, Some(dir.path().join("sim_setup.json"))),
        OperatorAuth::disabled(),
    );
    let l_sim = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr_sim = l_sim.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(l_sim, router_sim).await.unwrap(); });
    let mut ws_sim = connect_ws_with_header(addr_sim, "User-Agent", Some("sim")).await;
    let g_sim = acquire(&mut ws_sim, "sim", false).await["generation"].as_u64().unwrap();
    let ep_sim = sup_sim.get_observation().await.epoch_id;
    let sim_ps = common::rpc(&mut ws_sim, g_sim, ep_sim, "/api/v1/poses/save", json!({"name": "p1"})).await;
    assert_eq!(sim_ps["type"], "command_ack", "{sim_ps}");
    assert_eq!(sim_ps["revision"], 2);
    let sim_gs = common::rpc(&mut ws_sim, g_sim, ep_sim, "/api/v1/grasp/setup", json!({"table_z_m": 0.04})).await;
    assert_eq!(sim_gs["type"], "command_ack", "{sim_gs}");
    assert_eq!(sim_gs["revision"], 2);
    let _ = tokio::task::spawn_blocking(move || sim_exec.stop_and_join()).await;
    let _ = tokio::task::spawn_blocking(move || _main_exec.stop_and_join()).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn delayed_zero_check_and_calibration_recheck_operator_session_and_lease_expiry() {
    let _serial = WRITE_DELAY_SERIAL.lock().await;
    let dir = tempfile::tempdir().unwrap();
    let calib_path = dir.path().join("gripper_calib.json");
    let setup_path = dir.path().join("grasp_setup.json");
    std::fs::write(&calib_path, serde_json::to_string_pretty(&json!({"offset_rad": 0.01})).unwrap()).unwrap();

    // A. Locking operator session while gripper_zero_check(store_offset=true) is staging -> OPERATOR_REQUIRED, zero mutation
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    armd::gripper_calib::load_into(&sup, &calib_path).await;
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.measured_positions[6] = -0.15;
        inner.commanded_positions[6] = -0.15;
        inner.target_positions[6] = -0.15;
        inner.set_mock_gripper_stall_offset(Some(0.05));
    }

    let vision_delay = Arc::new(std::sync::atomic::AtomicU64::new(0));
    let vd = vision_delay.clone();
    let vision_state = Arc::new(std::sync::Mutex::new((
        1u64,
        json!({"fx": 824.0, "fy": 824.0, "cx": 320.0, "cy": 180.0, "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0, "width": 640, "height": 360, "marker_size": 0.05}),
    )));
    let v_get = vision_state.clone();
    let v_put = vision_state.clone();
    let vision_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let vision_addr = vision_listener.local_addr().unwrap();
    let vision_app = axum::Router::new().route(
        "/api/calibration/intrinsics",
        axum::routing::get(move || {
            let v_get = v_get.clone();
            async move {
                let st = v_get.lock().unwrap();
                let mut obj = st.1.as_object().unwrap().clone();
                obj.insert("revision".into(), json!(st.0));
                obj.insert("api_version".into(), json!(2));
                axum::Json(Value::Object(obj))
            }
        })
        .put(move |axum::Json(body): axum::Json<Value>| {
            let v_put = v_put.clone();
            let vd = vd.clone();
            async move {
                use axum::response::IntoResponse;
                let ms = vd.load(std::sync::atomic::Ordering::Relaxed);
                if ms > 0 {
                    tokio::time::sleep(Duration::from_millis(ms)).await;
                }
                let mut st = v_put.lock().unwrap();
                if body.get("expected_revision").and_then(Value::as_u64) != Some(st.0) {
                    return (
                        axum::http::StatusCode::CONFLICT,
                        axum::Json(json!({"error": "REVISION_MISMATCH", "revision": st.0})),
                    )
                        .into_response();
                }
                st.0 += 1;
                let obj = st.1.as_object_mut().unwrap();
                for k in ["fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3", "width", "height", "marker_size"] {
                    if let Some(v) = body.get(k) {
                        obj.insert(k.into(), v.clone());
                    }
                }
                let mut out = obj.clone();
                out.insert("revision".into(), json!(st.0));
                out.insert("api_version".into(), json!(2));
                axum::Json(Value::Object(out)).into_response()
            }
        }),
    );
    tokio::spawn(async move { axum::serve(vision_listener, vision_app).await.unwrap(); });

    let auth = OperatorAuth::enforced("123456", 1800);
    sup.set_operator_auth_enforced(true).await;
    let det_up = armd::api::proxy::DetectorUpstream::parse(&format!("http://{vision_addr}")).unwrap();
    let grasp_deps = armd::grasp::GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
    let cal_deps = armd::calibration::CalibrationDeps::new(
        dir.path().join("calibration.json"),
        Some(setup_path.clone()),
        det_up.clone(),
    );
    let router = armd::api::create_router_calibration(
        sup.clone(),
        det_up,
        grasp_deps,
        armd::diagnostics::DiagnosticsState::global(),
        cal_deps,
        auth,
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let srv_a = tokio::spawn(async move { let _ = axum::serve(listener, router).await; });
    let exec_a = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start RT executor");

    let client = reqwest::Client::new();
    let base = format!("http://{addr}");
    let tok = client.post(format!("{base}/api/v1/auth/unlock")).json(&json!({"pin": "123456"})).send().await.unwrap().json::<Value>().await.unwrap()["token"].as_str().unwrap().to_string();
    let mut ws = connect_ws_with_header(addr, "Authorization", Some(&format!("Bearer {tok}"))).await;
    let g = acquire(&mut ws, "op_zc", false).await["generation"].as_u64().unwrap();
    let epoch = sup.get_observation().await.epoch_id;
    let ack = common::rpc(&mut ws, g, epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");

    armd::persist::TEST_WRITE_DELAY_MS.store(250, std::sync::atomic::Ordering::Relaxed);
    let z_ack = common::rpc(&mut ws, g, epoch, "/api/v1/action/gripper_zero_check", json!({"threshold_rad": 0.1, "store_offset": true})).await;
    assert_eq!(z_ack["type"], "command_ack", "{z_ack}");
    let aid = z_ack["action_id"].as_u64().unwrap();

    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    loop {
        common::send(&mut ws, json!({"type": "heartbeat", "generation": g, "epoch_id": epoch})).await;
        common::drain(&mut ws, 5).await;
        let snap = sup.fresh_snapshot(None).await.unwrap();
        if snap.rt.owner.zero_check_persisting
            && snap.obs.action.as_ref().is_some_and(|a| a.id == aid)
        {
            break;
        }
        assert!(std::time::Instant::now() < deadline, "zero_check did not enter persisting state");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    // Lock operator session during staging -> publish MUST be aborted with OPERATOR_REQUIRED
    let lock_res = client.post(format!("{base}/api/v1/auth/lock")).header(AUTHORIZATION.as_str(), format!("Bearer {tok}")).send().await.unwrap();
    assert_eq!(lock_res.status(), 200);
    // the staged write takes 250 ms; wait for the action to end instead of a fixed sleep (slow under load)
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    let act = loop {
        let act = sup.get_observation().await.action.unwrap();
        if act.state != "running" || std::time::Instant::now() >= deadline {
            break act;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    };
    armd::persist::TEST_WRITE_DELAY_MS.store(0, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(act.id, aid);
    assert_eq!(act.state, "failed", "{act:?}");
    assert_eq!(act.code.as_deref(), Some("OPERATOR_REQUIRED"), "{act:?}");
    let disk: Value = serde_json::from_str(&std::fs::read_to_string(&calib_path).unwrap()).unwrap();
    assert!((disk["offset_rad"].as_f64().unwrap() - 0.01).abs() < 1e-6);
    assert_eq!(sup.gripper_calibration_response().await.revision, 1);
    drop(ws);
    srv_a.abort();
    let _ = tokio::task::spawn_blocking(move || exec_a.stop_and_join()).await;

    // B. Locking operator session while calibration/apply is running -> OPERATOR_REQUIRED before local disk writes (executor-owned)
    let sup_cal = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    sup_cal.set_operator_auth_enforced(true).await;
    let cal_exec = sup_cal.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap();
    let cal_auth = OperatorAuth::enforced("123456", 1800);
    let det_cal = armd::api::proxy::DetectorUpstream::parse(&format!("http://{vision_addr}")).unwrap();
    let cal_router = armd::api::create_router_calibration(
        sup_cal.clone(),
        det_cal.clone(),
        armd::grasp::GraspDeps::http(det_cal.clone(), Some(setup_path.clone())),
        armd::diagnostics::DiagnosticsState::global(),
        armd::calibration::CalibrationDeps::new(
            dir.path().join("calibration.json"),
            Some(setup_path.clone()),
            det_cal,
        ),
        cal_auth,
    );
    let l_cal = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr_cal = l_cal.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(l_cal, cal_router).await.unwrap(); });
    let base_cal = format!("http://{addr_cal}");
    let tok2 = client.post(format!("{base_cal}/api/v1/auth/unlock")).json(&json!({"pin": "123456"})).send().await.unwrap().json::<Value>().await.unwrap()["token"].as_str().unwrap().to_string();
    let mut ws2 = connect_ws_with_header(addr_cal, "Authorization", Some(&format!("Bearer {tok2}"))).await;
    let g2 = acquire(&mut ws2, "op_cal", true).await["generation"].as_u64().unwrap();
    let ep2 = sup_cal.get_observation().await.epoch_id;
    vision_delay.store(250, std::sync::atomic::Ordering::Relaxed);
    let q_tilt = armd::kinematics::r_to_quat(&armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -15.0));
    common::send(&mut ws2, json!({
        "type": "command", "request_id": 800_001, "generation": g2, "epoch_id": ep2,
        "path": "/api/v1/calibration/apply",
        "body": {
            "intrinsics": {"fx": 831.5, "fy": 829.0, "cx": 318.2, "cy": 183.4, "k1": 0.05, "k2": -0.1, "p1": 0.0, "p2": 0.0, "k3": 0.0, "width": 640, "height": 360, "marker_size": 0.05},
            "camera_mount": {"offset_m": [-0.0728, 0.0012, 0.0655], "q_end_cam": q_tilt},
            "table_z_m": 0.015,
            "dry_run": false
        }
    })).await;
    tokio::time::sleep(Duration::from_millis(60)).await;
    let lock_res2 = client.post(format!("{base_cal}/api/v1/auth/lock")).header(AUTHORIZATION.as_str(), format!("Bearer {tok2}")).send().await.unwrap();
    assert_eq!(lock_res2.status(), 200);
    use futures_util::StreamExt;
    let cal_rej = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let msg: Value = serde_json::from_str(&ws2.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg.get("request_id") == Some(&json!(800_001)) { break msg; }
        }
    }).await.unwrap();
    vision_delay.store(0, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(cal_rej["type"], "command_reject", "{cal_rej}");
    assert_eq!(cal_rej["code"], "OPERATOR_REQUIRED", "{cal_rej}");
    assert!(!dir.path().join("calibration.json").exists());
    assert_eq!(sup_cal.published_config().await.unwrap().grasp_setup_revision, 1);
    let _ = tokio::task::spawn_blocking(move || cal_exec.stop_and_join()).await;

    // C. Lease expiration during zero_check staging (executor-owned) -> cancelled without commit
    //    (live executor watchdog trips WatchdogTimeout -> STOPPED if ticked before VerifyAuthority,
    //    or LEASE_LOST if VerifyAuthority runs before the tick sweep).
    let mut cfg_short = ArmConfig::rebot_dm();
    cfg_short.lease_timeout_ms = 200;
    let sup_exp = Arc::new(ArmSupervisor::new(cfg_short));
    armd::gripper_calib::load_into(&sup_exp, &calib_path).await;
    {
        let mut inner = sup_exp.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.measured_positions[6] = -0.02;
        inner.commanded_positions[6] = -0.02;
        inner.target_positions[6] = -0.02;
        inner.set_mock_gripper_stall_offset(Some(0.05));
    }
    let (addr_exp, exec_exp_guard) =
        spawn_executor_auth_server(sup_exp.clone(), OperatorAuth::disabled()).await;
    let mut ws_exp = connect_ws_with_header(addr_exp, "Authorization", None).await;
    let g_exp = acquire(&mut ws_exp, "conn_exp", false).await["generation"].as_u64().unwrap();
    let ep_exp = sup_exp.get_observation().await.epoch_id;
    let tq_ack = common::rpc(&mut ws_exp, g_exp, ep_exp, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(tq_ack["type"], "command_ack", "{tq_ack}");
    armd::persist::TEST_WRITE_DELAY_MS.store(350, std::sync::atomic::Ordering::Relaxed);
    let z_ack = common::rpc(
        &mut ws_exp,
        g_exp,
        ep_exp,
        "/api/v1/action/gripper_zero_check",
        json!({"threshold_rad": 0.1, "store_offset": true}),
    )
    .await;
    assert_eq!(z_ack["type"], "command_ack", "{z_ack}");
    let aid_exp = z_ack["action_id"].as_u64().unwrap();
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    loop {
        common::send(&mut ws_exp, json!({"type": "heartbeat", "generation": g_exp, "epoch_id": ep_exp})).await;
        common::drain(&mut ws_exp, 5).await;
        let snap = sup_exp.fresh_snapshot(None).await.unwrap();
        if snap.rt.owner.zero_check_persisting
            && snap.obs.action.as_ref().is_some_and(|a| a.id == aid_exp)
        {
            break;
        }
        assert!(std::time::Instant::now() < deadline, "zero_check did not enter persisting state");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    // Stop heartbeating while staged write is delayed 350 ms; lease expires at 200 ms.
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    let act_exp = loop {
        let act = sup_exp.get_observation().await.action.unwrap();
        if act.state != "running" || std::time::Instant::now() >= deadline {
            break act;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    };
    armd::persist::TEST_WRITE_DELAY_MS.store(0, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(act_exp.id, aid_exp);
    assert_eq!(act_exp.state, "cancelled", "{act_exp:?}");
    assert!(
        matches!(act_exp.code.as_deref(), Some("LEASE_LOST" | "STOPPED")),
        "expected LEASE_LOST or STOPPED on lease expiry during staging, got {act_exp:?}"
    );
    let disk_exp: Value = serde_json::from_str(&std::fs::read_to_string(&calib_path).unwrap()).unwrap();
    assert!((disk_exp["offset_rad"].as_f64().unwrap() - 0.01).abs() < 1e-6);
    assert_eq!(sup_exp.gripper_calibration_response().await.revision, 1);
    drop(ws_exp);
    drop(exec_exp_guard);

    // D. Lease release during zero_check staging (no watchdog stop) -> LEASE_LOST
    let sup_rel = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    armd::gripper_calib::load_into(&sup_rel, &calib_path).await;
    {
        let mut inner = sup_rel.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.measured_positions[6] = -0.02;
        inner.commanded_positions[6] = -0.02;
        inner.target_positions[6] = -0.02;
        inner.set_mock_gripper_stall_offset(Some(0.05));
    }
    let (addr_rel, exec_rel_guard) =
        spawn_executor_auth_server(sup_rel.clone(), OperatorAuth::disabled()).await;
    let mut ws_rel = connect_ws_with_header(addr_rel, "Authorization", None).await;
    let g_rel = acquire(&mut ws_rel, "conn_rel", false).await["generation"].as_u64().unwrap();
    let ep_rel = sup_rel.get_observation().await.epoch_id;
    let tq_rel = common::rpc(&mut ws_rel, g_rel, ep_rel, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(tq_rel["type"], "command_ack", "{tq_rel}");
    armd::persist::TEST_WRITE_DELAY_MS.store(300, std::sync::atomic::Ordering::Relaxed);
    let z_rel = common::rpc(
        &mut ws_rel,
        g_rel,
        ep_rel,
        "/api/v1/action/gripper_zero_check",
        json!({"threshold_rad": 0.1, "store_offset": true}),
    )
    .await;
    assert_eq!(z_rel["type"], "command_ack", "{z_rel}");
    let aid_rel = z_rel["action_id"].as_u64().unwrap();
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    loop {
        common::send(&mut ws_rel, json!({"type": "heartbeat", "generation": g_rel, "epoch_id": ep_rel})).await;
        common::drain(&mut ws_rel, 5).await;
        let snap = sup_rel.fresh_snapshot(None).await.unwrap();
        if snap.rt.owner.zero_check_persisting
            && snap.obs.action.as_ref().is_some_and(|a| a.id == aid_rel)
        {
            break;
        }
        assert!(std::time::Instant::now() < deadline, "zero_check did not enter persisting state");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let rel = common::ws_reply(&mut ws_rel, json!({"type": "release_lease", "generation": g_rel}), &["lease_released"]).await;
    assert_eq!(rel["success"], json!(true), "{rel}");
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    let act_rel = loop {
        let act = sup_rel.get_observation().await.action.unwrap();
        if act.state != "running" || std::time::Instant::now() >= deadline {
            break act;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    };
    armd::persist::TEST_WRITE_DELAY_MS.store(0, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(act_rel.id, aid_rel);
    assert_eq!(act_rel.state, "cancelled", "{act_rel:?}");
    assert_eq!(act_rel.code.as_deref(), Some("LEASE_LOST"), "{act_rel:?}");
    let disk_rel: Value = serde_json::from_str(&std::fs::read_to_string(&calib_path).unwrap()).unwrap();
    assert!((disk_rel["offset_rad"].as_f64().unwrap() - 0.01).abs() < 1e-6);
    assert_eq!(sup_rel.gripper_calibration_response().await.revision, 1);
    drop(ws_rel);
    drop(exec_rel_guard);
}


/// `{"type":"auth"}` hands an unlock token to an open socket: the lease stays, operator commands
/// pass; `token: null` drops back to program; an unknown token gives role program.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_auth_message_switches_the_operator_session_without_reconnecting() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let auth = OperatorAuth::enforced("123456", 1800);
    let (addr, _exec_guard) = spawn_executor_auth_server(sup.clone(), auth).await;
    let mut ws = connect_ws_with_header(addr, "Authorization", None).await;
    let granted = acquire(&mut ws, "cockpit", false).await;
    let gen = granted["generation"].as_u64().unwrap();
    let epoch = sup.get_observation().await.epoch_id;
    let rej = common::rpc(&mut ws, gen, epoch, "/api/v1/workspace/keepout", json!({"boxes": []})).await;
    assert_eq!(rej["code"], "OPERATOR_REQUIRED", "{rej}");

    let unlock: Value = reqwest::Client::new().post(format!("http://{addr}/api/v1/auth/unlock"))
        .json(&json!({"pin": "123456"})).send().await.unwrap().json().await.unwrap();
    let tok = unlock["token"].as_str().unwrap();
    let ack = common::ws_reply(&mut ws, json!({"type": "auth", "seq": 7, "token": tok}), &["auth_ack"]).await;
    assert_eq!(ack["role"], "operator", "{ack}");
    assert_eq!(ack["seq"], 7);
    assert_eq!(ack["auth_enforced"], true);
    // past the operator check (the write itself then wants expected_revision, nothing is stored)
    let ok = common::rpc(&mut ws, gen, epoch, "/api/v1/workspace/keepout", json!({"boxes": []})).await;
    assert_eq!(ok["code"], "INVALID_COMMAND", "same socket, same lease: {ok}");
    assert!(ok["message"].as_str().unwrap().contains("expected_revision"), "{ok}");
    assert_eq!(sup.get_observation().await.lease_holder.as_deref(), Some("cockpit"));

    let ack = common::ws_reply(&mut ws, json!({"type": "auth", "token": null}), &["auth_ack"]).await;
    assert_eq!(ack["role"], "program", "{ack}");
    let rej = common::rpc(&mut ws, gen, epoch, "/api/v1/workspace/keepout", json!({"boxes": []})).await;
    assert_eq!(rej["code"], "OPERATOR_REQUIRED", "{rej}");
    let ack = common::ws_reply(&mut ws, json!({"type": "auth", "token": "00".repeat(32)}), &["auth_ack"]).await;
    assert_eq!(ack["role"], "program", "{ack}");
}
