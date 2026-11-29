
#[tokio::test]
async fn sandbox_m1_m2_unknown_504_and_committing_and_unknown_to_degraded_split_recovery() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let sim_state_mode = Arc::new(Mutex::new("COMMITTING"));
    let sim_state_c = sim_state_mode.clone();
    let seen_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let seen_tx_p = seen_tx.clone();
    let seen_tx_s = seen_tx.clone();
    let commit_calls: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
    let commit_calls_c = commit_calls.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(b): axum::Json<Value>| {
                let seen_tx_p = seen_tx_p.clone();
                async move {
                    *seen_tx_p.lock().unwrap() = b["tx_id"].as_str().map(str::to_string);
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let commit_calls_c = commit_calls_c.clone();
                async move {
                    let phase = b["phase"].as_str().unwrap_or("").to_string();
                    commit_calls_c.lock().unwrap().push(phase.clone());
                    if phase == "all" {
                        (StatusCode::GATEWAY_TIMEOUT, axum::Json(json!({"error": "commit gateway timeout"})))
                    } else {
                        (
                            StatusCode::OK,
                            axum::Json(json!({
                                "ok": true,
                                "state": "COMMITTED",
                                "tx_id": b["tx_id"],
                                "robot": "b601dm"
                            })),
                        )
                    }
                }
            }),
        )
        .route(
            "/sim/state",
            get(move || {
                let sim_state_c = sim_state_c.clone();
                let seen_tx_s = seen_tx_s.clone();
                async move {
                    let mode = *sim_state_c.lock().unwrap();
                    let cur_tx = seen_tx_s.lock().unwrap().clone().unwrap_or_default();
                    match mode {
                        "COMMITTING" => axum::Json(json!({
                            "tx_id": "older-tx-000",
                            "activation_state": "COMMITTING",
                            "robot": "b601dm"
                        })),
                        "DEGRADED_SPLIT" => axum::Json(json!({
                            "tx_id": cur_tx,
                            "activation_state": "DEGRADED_SPLIT",
                            "robot": "b601dm",
                            "scene": "pcb_suction",
                            "tool": "suction"
                        })),
                        _ => axum::Json(json!({
                            "tx_id": cur_tx,
                            "activation_state": "COMMITTED",
                            "scene": "pcb_suction",
                            "tool": "suction"
                        })),
                    }
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    // 1. commit returns 504 -> reconcile sees COMMITTING -> stays Unknown (503 SIM_ACTIVATION_UNKNOWN)
    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{err}");
    assert_eq!(err["code"], "SIM_ACTIVATION_UNKNOWN", "{err}");
    assert!(matches!(*state.tx_state.read().await, ActivationTxState::Unknown { .. }));

    // 2. Remote finishes physics and lands in DEGRADED_SPLIT -> next activate reconciles Unknown -> DegradedSplit (503)
    *sim_state_mode.lock().unwrap() = "DEGRADED_SPLIT";
    let (st2, err2) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "default", "tool": "default"})),
    )
    .await;
    assert_eq!(st2, StatusCode::SERVICE_UNAVAILABLE, "{err2}");
    assert_eq!(err2["code"], "SIM_ACTIVATION_DEGRADED", "{err2}");
    assert!(
        matches!(*state.tx_state.read().await, ActivationTxState::DegradedSplit { .. }),
        "M1: must transition Unknown -> DegradedSplit so recover-split succeeds"
    );

    // 3. Now recover-split must succeed (not 409)!
    let (st3, rec) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/recover-split",
        Some(json!({"action": "replay_camera"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st3, StatusCode::OK, "{rec}");
    assert_eq!(rec["state"], "COMMITTED", "{rec}");
    assert_eq!(state.active.read().await.active_scene, "pcb_suction");
}

#[tokio::test]
async fn sandbox_m3_generic_503_not_degraded_and_prepare_split_records_remote_owner_tx() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let mode = Arc::new(Mutex::new("GENERIC_503"));
    let mode_c = mode.clone();
    let aborted = Arc::new(Mutex::new(false));
    let aborted_c = aborted.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move || {
                let mode_c = mode_c.clone();
                async move {
                    if *mode_c.lock().unwrap() == "GENERIC_503" {
                        (
                            StatusCode::SERVICE_UNAVAILABLE,
                            axum::Json(json!({"error": "upstream busy"})),
                        )
                    } else {
                        (
                            StatusCode::SERVICE_UNAVAILABLE,
                            axum::Json(json!({
                                "error": "existing split",
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "tx_id": "remote-split-owner-99"
                            })),
                        )
                    }
                }
            }),
        )
        .route(
            "/sim/scene/abort",
            post(move || {
                let aborted_c = aborted_c.clone();
                async move {
                    *aborted_c.lock().unwrap() = true;
                    axum::Json(json!({"ok": true, "state": "ABORTED"}))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    // 1. Generic 503 without SIM_ACTIVATION_DEGRADED/DEGRADED_SPLIT must NOT enter DegradedSplit
    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
    assert!(*aborted.lock().unwrap());
    assert!(matches!(*state.tx_state.read().await, ActivationTxState::Aborted { .. }));

    // 2. prepare returning SIM_ACTIVATION_DEGRADED records remote owner tx_id (NOT newly generated tx_id)
    *mode.lock().unwrap() = "REMOTE_SPLIT";
    let (st2, err2) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st2, StatusCode::SERVICE_UNAVAILABLE, "{err2}");
    assert_eq!(err2["tx_id"], "remote-split-owner-99", "{err2}");
    match state.tx_state.read().await.clone() {
        ActivationTxState::DegradedSplit { tx_id, target_matches_tx, .. } => {
            assert_eq!(tx_id.as_deref(), Some("remote-split-owner-99"));
            assert!(!target_matches_tx);
        }
        other => panic!("expected DegradedSplit, got {other:?}"),
    };
}

#[tokio::test]
async fn sandbox_m4_commit_ack_rejects_mismatched_tx_or_digest_or_state() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(|axum::Json(b): axum::Json<Value>| async move {
                axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
            }),
        )
        .route(
            "/sim/scene/commit",
            post(|| async move {
                axum::Json(json!({
                    "ok": true,
                    "state": "COMMITTED",
                    "tx_id": "wrong-tx-id",
                    "robot": "b601dm"
                }))
            }),
        )
        .route("/sim/scene/abort", post(|| async { axum::Json(json!({"ok": true})) }));

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::BAD_GATEWAY, "{err}");
    assert_eq!(err["code"], "SIM_INVALID_COMMIT_ACK", "{err}");
    assert_eq!(state.active.read().await.mode, "none");
}

#[tokio::test]
async fn sandbox_m5_restart_recovery_adopts_remote_degraded_split_from_idle() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let commit_txs: Arc<Mutex<Vec<(String, String)>>> = Arc::new(Mutex::new(Vec::new()));
    let commit_txs_c = commit_txs.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/state",
            get(|| async {
                axum::Json(json!({
                    "tx_id": "pre-restart-split-tx",
                    "activation_state": "DEGRADED_SPLIT",
                    "robot": "b601dm",
                    "scene": "pcb_suction",
                    "tool": "suction"
                }))
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let commit_txs_c = commit_txs_c.clone();
                async move {
                    let tx = b["tx_id"].as_str().unwrap_or("").to_string();
                    let phase = b["phase"].as_str().unwrap_or("").to_string();
                    commit_txs_c.lock().unwrap().push((tx.clone(), phase));
                    axum::Json(json!({
                        "ok": true,
                        "state": "ABORTED",
                        "tx_id": tx,
                        "restored_tx_id": "pre-split-healthy-tx"
                    }))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    // Fresh SandboxState starts in ActivationTxState::Idle (simulating armd restart)
    let state = Arc::new(SandboxState::new(tmp.path().to_path_buf()));
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, res) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/recover-split",
        Some(json!({"action": "rollback_physics"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::OK, "{res}");
    assert_eq!(res["state"], "ROLLED_BACK", "{res}");
    assert_eq!(res["tx_id"], "pre-restart-split-tx", "{res}");
    assert_eq!(res["restored_tx_id"], "pre-split-healthy-tx", "{res}");
    assert_eq!(
        commit_txs.lock().unwrap().as_slice(),
        &[("pre-restart-split-tx".to_string(), "rollback_physics".to_string())]
    );
    match state.tx_state.read().await.clone() {
        ActivationTxState::Committed { tx_id, .. } => assert_eq!(tx_id, "pre-split-healthy-tx"),
        other => panic!("expected Committed(pre-split-healthy-tx), got {other:?}"),
    };
}

#[tokio::test]
async fn sandbox_m12_m13_m14_m15_m16_m19_m20_pack_validation_parity_and_budgets() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    // 1. M13: payload.id override rewrites manifest["id"] on disk and matches pack_digest
    let (st, up) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "override_id",
            "scene_json": {"id": "original_id", "name": "Override", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": "<mujoco><worldbody/></mujoco>"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{up}");
    let disk_json: Value =
        serde_json::from_slice(&std::fs::read(tmp.path().join("scenes/override_id/scene.json")).unwrap()).unwrap();
    assert_eq!(disk_json["id"], "override_id");

    // 2. M15 & M16: Subdirectory XML + two-pass <compiler> after <asset> + XML-relative resolution
    let stl = valid_asymmetric_stl();
    let (st, sub_up) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "subdir_xml_scene",
            "files": {
                "scene.json": serde_json::to_string(&json!({
                    "id": "subdir_xml_scene",
                    "name": "Subdir XML",
                    "world_xml": "sub/world.xml",
                    "robots": ["b601dm"]
                })).unwrap(),
                "sub/world.xml": r#"<mujoco><asset><mesh name="p" file="part.stl"/></asset><compiler meshdir="meshes"/><worldbody/></mujoco>"#,
                "sub/meshes/part.stl": { "encoding": "base64", "data": b64_encode(&stl) }
            }
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{sub_up}");
    let (st, act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "subdir_xml_scene", "tool": "default"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{act}");

    // Secondary XML inside pack with forbidden <plugin> must be rejected (M15)
    let (st, bad_sec) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "bad_secondary_xml",
            "files": {
                "scene.json": serde_json::to_string(&json!({
                    "id": "bad_secondary_xml",
                    "name": "Bad Sec",
                    "world_xml": "world.xml"
                })).unwrap(),
                "world.xml": "<mujoco><worldbody/></mujoco>",
                "sub/extra.xml": r#"<mujoco><plugin plugin="evil"/><worldbody/></mujoco>"#
            }
        })),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{bad_sec}");
    assert_eq!(bad_sec["code"], "INVALID_PACK", "{bad_sec}");

    // 3. M19: Inline <mesh vertex="..."> exceeding 150,000 vertices is rejected
    let huge_verts = "0 0 0 ".repeat(150_001);
    let huge_inline_xml = format!(
        "<mujoco><asset><mesh name=\"big\" vertex=\"{huge_verts}\"/></asset><worldbody/></mujoco>"
    );
    if huge_inline_xml.len() <= MAX_XML_BYTES {
        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/scenes",
            Some(json!({
                "id": "inline_over_verts",
                "scene_json": {"id": "inline_over_verts", "name": "Inline", "world_xml": "world.xml"},
                "world_xml": huge_inline_xml
            })),
        )
        .await;
        assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
    }
    // Also test 17 inline <mesh vertex="..."> elements > MAX_MESH_FILES (16)
    let inline_17: String = (0..17)
        .map(|i| format!(r#"<mesh name="m{i}" vertex="0 0 0 1 0 0 0 1 0"/>"#))
        .collect();
    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "inline_17_meshes",
            "scene_json": {"id": "inline_17_meshes", "name": "17 Inline", "world_xml": "world.xml"},
            "world_xml": format!("<mujoco><asset>{inline_17}</asset><worldbody/></mujoco>")
        })),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
    assert_eq!(err["code"], "INVALID_PACK", "{err}");

    // 4. M20: Malformed ASCII STL (stray vertex outside facet, and 2-vertex facet)
    for (name, bad_stl) in [
        ("stray_vertex", "solid a\nvertex 0 0 0\nendsolid a\n"),
        (
            "two_vertex_facet",
            "solid a\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nendloop\nendfacet\nendsolid a\n",
        ),
    ] {
        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/scenes",
            Some(json!({
                "id": format!("bad_ascii_{name}"),
                "scene_json": {"id": format!("bad_ascii_{name}"), "name": name, "world_xml": "world.xml"},
                "world_xml": r#"<mujoco><asset><mesh name="m" file="m.stl"/></asset><worldbody/></mujoco>"#,
                "assets": {"m.stl": bad_stl}
            })),
        )
        .await;
        assert_eq!(st, StatusCode::BAD_REQUEST, "{name}: {err}");
        assert_eq!(err["code"], "INVALID_PACK", "{name}: {err}");
    }

    // 5. M20: OBJ out-of-bounds face index (positive > len, and negative < -len)
    for (name, bad_obj) in [
        ("pos_oob", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n"),
        ("neg_oob", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf -1 -2 -4\n"),
        ("vt_oob", "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nf 1/1 2/1 3/2\n"),
    ] {
        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/scenes",
            Some(json!({
                "id": format!("bad_obj_{name}"),
                "scene_json": {"id": format!("bad_obj_{name}"), "name": name, "world_xml": "world.xml"},
                "world_xml": r#"<mujoco><asset><mesh name="m" file="m.obj"/></asset><worldbody/></mujoco>"#,
                "assets": {"m.obj": bad_obj}
            })),
        )
        .await;
        assert_eq!(st, StatusCode::BAD_REQUEST, "{name}: {err}");
        assert_eq!(err["code"], "INVALID_PACK", "{name}: {err}");
    }

    // 6. m1: Non-ASCII robot ID rejected
    assert!(normalize_robot_id("b601dm\u{00e9}").is_none());
    assert!(normalize_robot_id("   ").is_none());
    assert_eq!(normalize_robot_id("B601_DM").as_deref(), Some("b601dm"));
}

#[tokio::test]
async fn sandbox_b01_foreign_split_owner_never_adopts_local_target_config() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let replay_txs: Arc<Mutex<Vec<(String, String)>>> = Arc::new(Mutex::new(Vec::new()));
    let replay_c = replay_txs.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(|axum::Json(b): axum::Json<Value>| async move {
                axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let replay_c = replay_c.clone();
                async move {
                    let phase = b["phase"].as_str().unwrap_or("").to_string();
                    let tx = b["tx_id"].as_str().unwrap_or("").to_string();
                    replay_c.lock().unwrap().push((tx.clone(), phase.clone()));
                    if phase == "all" {
                        (
                            StatusCode::GATEWAY_TIMEOUT,
                            axum::Json(json!({"error": "commit timed out"})),
                        )
                    } else {
                        (
                            StatusCode::OK,
                            axum::Json(json!({
                                "ok": true,
                                "state": "COMMITTED",
                                "tx_id": tx,
                                "robot": "b601dm",
                                "scene_digest": Value::Null,
                                "tool_digest": Value::Null
                            })),
                        )
                    }
                }
            }),
        )
        .route(
            "/sim/state",
            get(|| async {
                axum::Json(json!({
                    "tx_id": "foreign-owner-tx-B",
                    "activation_state": "DEGRADED_SPLIT",
                    "robot": "b601dm",
                    "scene": "pcb_suction",
                    "tool": "suction"
                }))
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{err}");
    assert_eq!(err["code"], "SIM_ACTIVATION_DEGRADED", "{err}");
    assert_eq!(err["tx_id"], "foreign-owner-tx-B", "{err}");

    match state.tx_state.read().await.clone() {
        ActivationTxState::DegradedSplit { tx_id, target_matches_tx, target_composed_mjcf, .. } => {
            assert_eq!(tx_id.as_deref(), Some("foreign-owner-tx-B"));
            assert!(!target_matches_tx, "B01: foreign split owner must NOT mark A's target config as matching");
            assert!(target_composed_mjcf.is_empty());
        }
        other => panic!("expected foreign DegradedSplit, got {other:?}"),
    }

    let (st_rec, rec) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/recover-split",
        Some(json!({"action": "replay_camera"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st_rec, StatusCode::CONFLICT, "{rec}");
    assert_eq!(rec["code"], "SIM_SPLIT_RECOVERY_REJECTED", "{rec}");
    assert_eq!(rec["state"], "DEGRADED_SPLIT", "{rec}");
    assert_eq!(rec["tx_id"], "foreign-owner-tx-B", "{rec}");
    // R3 M1: replay_camera must NOT send /sim/scene/commit when target_matches_tx is false
    assert!(
        replay_txs.lock().unwrap().iter().all(|(_, phase)| phase != "camera_only"),
        "camera_only commit must NOT be sent on mismatched split target: {:?}",
        *replay_txs.lock().unwrap()
    );
    assert!(matches!(
        *state.tx_state.read().await,
        ActivationTxState::DegradedSplit { ref tx_id, target_matches_tx: false, .. } if tx_id.as_deref() == Some("foreign-owner-tx-B")
    ));
    // B01: ActiveState must NOT have been overwritten with A's scene/mode!
    assert_eq!(state.active.read().await.mode, "none");
    assert_eq!(state.active.read().await.active_scene, "default");
}

#[tokio::test]
async fn sandbox_m01_builtin_disk_tool_sends_both_tool_dir_and_tool_digest() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let seen_prepare: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
    let seen_p = seen_prepare.clone();
    let seen_c = seen_prepare.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(b): axum::Json<Value>| {
                let seen_p = seen_p.clone();
                async move {
                    *seen_p.lock().unwrap() = Some(b.clone());
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let seen_c = seen_c.clone();
                async move {
                    let prep = seen_c.lock().unwrap().clone().unwrap();
                    axum::Json(json!({
                        "ok": true,
                        "state": "COMMITTED",
                        "tx_id": b["tx_id"],
                        "robot": "b601dm",
                        "scene_digest": prep["scene_digest"],
                        "tool_digest": prep["tool_digest"]
                    }))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let builtin_root = tempfile::tempdir().unwrap();
    let suction_dir = builtin_root.path().join("tools/suction");
    std::fs::create_dir_all(&suction_dir).unwrap();
    std::fs::write(
        suction_dir.join("tool.json"),
        serde_json::to_vec(&json!({
            "id": "suction",
            "name": "Suction Cup",
            "kind": "suction",
            "robots": ["b601dm"],
            "tcp_offset": [0.0, 0.0, 0.0]
        }))
        .unwrap(),
    )
    .unwrap();
    std::fs::write(suction_dir.join("tool.xml"), "<mujoco><worldbody/></mujoco>").unwrap();

    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![builtin_root.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state);

    let (st, act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "default", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::OK, "{act}");
    let prep = seen_prepare.lock().unwrap().clone().unwrap();
    assert!(prep["tool_dir"].as_str().unwrap().contains("suction"), "M01: must send tool_dir when backed by disk dir: {prep}");
    assert_eq!(prep["tool_digest"].as_str().unwrap().len(), 64, "M01: must send SHA-256 tool_digest alongside tool_dir: {prep}");
    assert!(prep["scene_digest"].is_null());
}

#[tokio::test]
async fn sandbox_m02_m01_legacy_202_or_invalid_sim_state_aborts_cleanly() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    for (label, status, body, exp_status) in [
        ("accepted_202", StatusCode::ACCEPTED, r#"{"robot":"b601dm"}"#, StatusCode::BAD_GATEWAY),
        ("invalid_json", StatusCode::OK, "{not-json", StatusCode::BAD_GATEWAY),
        ("missing_robot", StatusCode::OK, r#"{"ok":true}"#, StatusCode::BAD_REQUEST),
    ] {
        let scene_called = Arc::new(Mutex::new(false));
        let sc = scene_called.clone();
        let mock_sim = axum::Router::new()
            .route("/sim/state", get(move || async move { (status, body) }))
            .route(
                "/sim/scene",
                post(move || {
                    let sc = sc.clone();
                    async move {
                        *sc.lock().unwrap() = true;
                        axum::Json(json!({"ok": true}))
                    }
                }),
            );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let tmp = tempfile::tempdir().unwrap();
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());

        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, exp_status, "{label}: {err}");
        assert!(!*scene_called.lock().unwrap(), "{label}: /sim/scene must not be called");
        assert!(
            matches!(*state.tx_state.read().await, ActivationTxState::Aborted { .. }),
            "{label}: m01 must transition tx_state to Aborted"
        );
    }
}

#[tokio::test]
async fn sandbox_m05_commit_ack_requires_robot_and_expected_digests() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let _up_guard = UPLOAD_LOCK.lock().await;

    for (case, omit_robot, omit_digest) in [
        ("missing_robot", true, false),
        ("missing_scene_digest", false, true),
    ] {
        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(|axum::Json(b): axum::Json<Value>| async move {
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move |axum::Json(b): axum::Json<Value>| async move {
                    let mut resp = json!({
                        "ok": true,
                        "state": "COMMITTED",
                        "tx_id": b["tx_id"],
                    });
                    if !omit_robot {
                        resp["robot"] = json!("b601dm");
                    }
                    if !omit_digest {
                        resp["scene_digest"] = json!("0".repeat(64));
                    }
                    axum::Json(resp)
                }),
            )
            .route("/sim/scene/abort", post(|| async { axum::Json(json!({"ok": true})) }));

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let tmp = tempfile::tempdir().unwrap();
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());

        let (st_up, _) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/scenes",
            Some(json!({
                "id": "m05_custom",
                "scene_json": {"id": "m05_custom", "name": "M05", "world_xml": "world.xml", "robots": ["b601dm"]},
                "world_xml": "<mujoco><worldbody/></mujoco>"
            })),
        )
        .await;
        assert_eq!(st_up, StatusCode::OK);

        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "m05_custom", "tool": "default"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::BAD_GATEWAY, "{case}: {err}");
        assert_eq!(err["code"], "SIM_INVALID_COMMIT_ACK", "{case}: {err}");
        assert_eq!(state.active.read().await.active_scene, "default");
    }
}

#[tokio::test]
async fn sandbox_m06_commit_502_and_damaged_2xx_reconcile_via_sim_state() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    for mode in ["502", "damaged_2xx"] {
        let last_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let tx_p = last_tx.clone();
        let tx_s = last_tx.clone();
        let aborted = Arc::new(Mutex::new(false));
        let aborted_c = aborted.clone();

        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let tx_p = tx_p.clone();
                    async move {
                        *tx_p.lock().unwrap() = b["tx_id"].as_str().map(str::to_string);
                        axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || async move {
                    if mode == "502" {
                        (StatusCode::BAD_GATEWAY, "{\"error\":\"bad gateway\"}".to_string())
                    } else {
                        (StatusCode::OK, "{\"state\":\"COMMITTED".to_string())
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let tx_s = tx_s.clone();
                    async move {
                        let tx = tx_s.lock().unwrap().clone().unwrap_or_default();
                        axum::Json(json!({
                            "tx_id": tx,
                            "activation_state": "COMMITTED",
                            "robot": "b601dm",
                            "scene": "pcb_suction",
                            "tool": "suction"
                        }))
                    }
                }),
            )
            .route(
                "/sim/scene/abort",
                post(move || {
                    let aborted_c = aborted_c.clone();
                    async move {
                        *aborted_c.lock().unwrap() = true;
                        axum::Json(json!({"ok": true}))
                    }
                }),
            );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let tmp = tempfile::tempdir().unwrap();
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());

        let (st, res) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::OK, "{mode}: {res}");
        assert_eq!(res["activation_state"], "COMMITTED");
        assert!(!*aborted.lock().unwrap(), "{mode}: must reconcile via /sim/state, NOT blindly abort");
        assert!(matches!(*state.tx_state.read().await, ActivationTxState::Committed { .. }));
    }
}

#[tokio::test]
async fn sandbox_m07_rollback_ack_rejects_missing_or_mismatched_restored_tx_id() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let first_tx = Arc::new(Mutex::new(String::new()));
    let first_c = first_tx.clone();
    let call_idx = Arc::new(Mutex::new(0usize));
    let idx_c = call_idx.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(|axum::Json(b): axum::Json<Value>| async move {
                axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let first_c = first_c.clone();
                let idx_c = idx_c.clone();
                async move {
                    let mut n = idx_c.lock().unwrap();
                    *n += 1;
                    let cur = *n;
                    let tx = b["tx_id"].as_str().unwrap_or("").to_string();
                    let phase = b["phase"].as_str().unwrap_or("");
                    if cur == 1 {
                        *first_c.lock().unwrap() = tx.clone();
                        (
                            StatusCode::OK,
                            axum::Json(json!({"ok": true, "state": "COMMITTED", "tx_id": tx, "robot": "b601dm"})),
                        )
                    } else if phase == "rollback_physics" {
                        (
                            StatusCode::OK,
                            axum::Json(json!({
                                "ok": true,
                                "state": "ABORTED",
                                "tx_id": tx,
                                "restored_tx_id": "wrong-previous-tx"
                            })),
                        )
                    } else {
                        (
                            StatusCode::SERVICE_UNAVAILABLE,
                            axum::Json(json!({"code": "SIM_ACTIVATION_DEGRADED", "state": "DEGRADED_SPLIT"})),
                        )
                    }
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st1, r1) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "default", "tool": "default"})),
    )
    .await;
    assert_eq!(st1, StatusCode::OK, "{r1}");

    let (st2, err2) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st2, StatusCode::SERVICE_UNAVAILABLE, "{err2}");
    assert_eq!(err2["code"], "SIM_ACTIVATION_DEGRADED", "{err2}");
    assert!(matches!(*state.tx_state.read().await, ActivationTxState::DegradedSplit { .. }));
}

#[tokio::test]
async fn sandbox_m08_restart_recovery_digest_mismatch_never_publishes_stale_mjcf() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let _up_guard = UPLOAD_LOCK.lock().await;

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state_setup = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app_setup = app_for(ArmConfig::rebot_dm(), state_setup);

    let (st, up) = send_json(
        &app_setup,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "m08_scene",
            "scene_json": {"id": "m08_scene", "name": "M08", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": "<mujoco><worldbody><body name=\"old_body\"/></worldbody></mujoco>"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{up}");
    let remote_digest = up["pack_digest"].as_str().unwrap().to_string();

    // Mutate scene on disk after the split happened so local digest differs from remote_digest!
    std::fs::write(
        tmp.path().join("scenes/m08_scene/world.xml"),
        "<mujoco><worldbody><body name=\"mutated_local_body\"/></worldbody></mujoco>",
    )
    .unwrap();

    let remote_d_clone = remote_digest.clone();
    let commit_called = Arc::new(Mutex::new(false));
    let commit_c = commit_called.clone();
    let mock_sim = axum::Router::new()
        .route(
            "/sim/state",
            get(move || {
                let rd = remote_d_clone.clone();
                async move {
                    axum::Json(json!({
                        "tx_id": "split-tx-m08",
                        "activation_state": "DEGRADED_SPLIT",
                        "robot": "b601dm",
                        "scene": "m08_scene",
                        "tool": "default",
                        "scene_digest": rd,
                        "tool_digest": Value::Null
                    }))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let rd = remote_digest.clone();
                let commit_c = commit_c.clone();
                async move {
                    *commit_c.lock().unwrap() = true;
                    axum::Json(json!({
                        "ok": true,
                        "state": "COMMITTED",
                        "tx_id": b["tx_id"],
                        "robot": "b601dm",
                        "scene_digest": rd,
                        "tool_digest": Value::Null
                    }))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    // Fresh SandboxState starts Idle (restarted armd)
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st_rec, rec) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/recover-split",
        Some(json!({"action": "replay_camera"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st_rec, StatusCode::CONFLICT, "{rec}");
    assert_eq!(rec["code"], "SIM_SPLIT_RECOVERY_REJECTED", "{rec}");
    assert_eq!(rec["state"], "DEGRADED_SPLIT", "{rec}");
    assert_eq!(rec["tx_id"], "split-tx-m08", "{rec}");
    assert!(!*commit_called.lock().unwrap(), "M08: /sim/scene/commit must NOT be called when digests mismatch");
    assert!(matches!(
        *state.tx_state.read().await,
        ActivationTxState::DegradedSplit { ref tx_id, target_matches_tx: false, .. } if tx_id.as_deref() == Some("split-tx-m08")
    ));
    let active = state.active.read().await;
    assert!(
        !active.cached_mjcf.contains("mutated_local_body"),
        "M08: replay_camera must NEVER publish mutated local MJCF when digests mismatch"
    );
    assert_eq!(active.active_scene, "default");
}

#[tokio::test]
async fn sandbox_m09_prepare_ack_rejects_202_missing_state_or_wrong_tx_id() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    for (case, status, missing_state, wrong_tx) in [
        ("status_202", StatusCode::ACCEPTED, false, false),
        ("missing_state", StatusCode::OK, true, false),
        ("wrong_tx_id", StatusCode::OK, false, true),
    ] {
        let commit_called = Arc::new(Mutex::new(false));
        let cc = commit_called.clone();
        let aborted = Arc::new(Mutex::new(false));
        let ab = aborted.clone();

        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| async move {
                    let mut body = json!({
                        "ok": true,
                        "robot": "b601dm",
                        "tx_id": if wrong_tx { json!("other-tx") } else { b["tx_id"].clone() }
                    });
                    if !missing_state {
                        body["state"] = json!("PREPARED");
                    }
                    (status, axum::Json(body))
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || {
                    let cc = cc.clone();
                    async move {
                        *cc.lock().unwrap() = true;
                        axum::Json(json!({"ok": true}))
                    }
                }),
            )
            .route(
                "/sim/scene/abort",
                post(move || {
                    let ab = ab.clone();
                    async move {
                        *ab.lock().unwrap() = true;
                        axum::Json(json!({"ok": true}))
                    }
                }),
            );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let tmp = tempfile::tempdir().unwrap();
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());

        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::BAD_GATEWAY, "{case}: {err}");
        assert_eq!(err["code"], "SIM_INVALID_PREPARE_ACK", "{case}: {err}");
        assert!(!*commit_called.lock().unwrap(), "{case}: commit must NOT be called");
        assert!(*aborted.lock().unwrap(), "{case}: abort must be called");
        assert!(matches!(*state.tx_state.read().await, ActivationTxState::Aborted { .. }));
    }
}

#[tokio::test]
async fn sandbox_bundle_cache_hits_after_activate_and_reflects_live_mutable_fields() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let stl_bytes = valid_asymmetric_stl();
    let world_xml = r#"<mujoco model="cached_world"><compiler meshdir="meshes"/><asset><mesh name="asym" file="asym.stl"/></asset><worldbody><body name="part" pos="0.25 0 0.02"><freejoint/><geom type="mesh" mesh="asym"/></body></worldbody></mujoco>"#;

    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "cached_scene",
            "scene_json": {"id": "cached_scene", "name": "Cached Scene", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": world_xml,
            "assets": {
                "meshes/asym.stl": { "encoding": "base64", "data": b64_encode(&stl_bytes) }
            }
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "cached_scene", "tool": "default", "seed": 100})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);
    let initial_rebuilds = state.bundle_rebuild_count();
    assert_eq!(initial_rebuilds, 0, "activate must populate bundle cache without extra rebuild");

    for _ in 0..5 {
        let (st, bundle) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
        assert_eq!(st, StatusCode::OK, "{bundle}");
        assert_eq!(bundle["seed"], 100);
        assert_eq!(bundle["reset_seq"], 0);
        assert!(bundle["composed_xml"].as_str().unwrap().contains("asym.stl"));
    }
    assert_eq!(
        state.bundle_rebuild_count(),
        initial_rebuilds,
        "repeated GET /bundle calls must hit cache with 0 rebuilds"
    );

    // Mutate live fields (seed/reset_seq via reset, desired_io via io)
    let (st, _) = send_json(&app, "POST", "/api/v1/sandbox/reset", Some(json!({"seed": 777}))).await;
    assert_eq!(st, StatusCode::OK);
    let (st, _) = send_json(&app, "POST", "/api/v1/sandbox/io", Some(json!({"vacuum": true}))).await;
    assert_eq!(st, StatusCode::OK);

    let (st, bundle2) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st, StatusCode::OK, "{bundle2}");
    assert_eq!(bundle2["seed"], 777);
    assert_eq!(bundle2["reset_seq"], 1);
    assert_eq!(bundle2["desired_io"]["vacuum"], true);
    assert_eq!(
        state.bundle_rebuild_count(),
        initial_rebuilds,
        "live field updates must not invalidate immutable bundle cache"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn sandbox_bundle_concurrent_cold_gets_coalesce_into_single_rebuild() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();

    let stl_bytes = valid_asymmetric_stl();
    let world_xml = r#"<mujoco model="cold_world"><compiler meshdir="meshes"/><asset><mesh name="asym" file="asym.stl"/></asset><worldbody><body name="part" pos="0.25 0 0.02"><freejoint/><geom type="mesh" mesh="asym"/></body></worldbody></mujoco>"#;
    write_disk_scene(
        &tmp.path().join("scenes/cold_scene"),
        "cold_scene",
        world_xml,
        &[("meshes/asym.stl", &stl_bytes)],
    );

    // Cold SandboxState with active_scene pointing to disk pack (no prior activate in memory)
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    state.active.write().await.active_scene = "cold_scene".to_string();
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let mut handles = Vec::new();
    for _ in 0..8 {
        let app_c = app.clone();
        handles.push(tokio::spawn(async move {
            send_json(&app_c, "GET", "/api/v1/sandbox/bundle", None).await
        }));
    }
    for h in handles {
        let (st, body) = h.await.unwrap();
        assert_eq!(st, StatusCode::OK, "{body}");
        assert!(body["composed_xml"].as_str().unwrap().contains("asym.stl"));
    }
    assert!(
        state.bundle_rebuild_count() <= 1,
        "concurrent cold GETs must coalesce into at most 1 rebuild, got {}",
        state.bundle_rebuild_count()
    );
}

#[tokio::test]
async fn sandbox_bundle_rejects_same_byte_size_valid_replacement_tampering_on_disk() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let stl_v1 = valid_asymmetric_stl();
    let stl_v2 = make_binary_stl(&[
        (
            [0.0, 0.0, 1.0],
            [[0.0, 0.0, 0.0], [0.09, 0.0, 0.0], [0.0, 0.07, 0.02]],
        ),
        (
            [0.0, -1.0, 0.0],
            [[0.0, 0.0, 0.0], [0.09, 0.0, 0.0], [0.03, 0.0, 0.06]],
        ),
    ]);
    assert_eq!(stl_v1.len(), stl_v2.len(), "test requires identical byte length");
    assert_ne!(stl_v1, stl_v2);

    let world_xml = r#"<mujoco model="tamper_world"><compiler meshdir="meshes"/><asset><mesh name="asym" file="asym.stl"/></asset><worldbody><body name="part" pos="0.25 0 0.02"><freejoint/><geom type="mesh" mesh="asym"/></body></worldbody></mujoco>"#;
    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "tamper_scene",
            "scene_json": {"id": "tamper_scene", "name": "Tamper Scene", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": world_xml,
            "assets": {
                "meshes/asym.stl": { "encoding": "base64", "data": b64_encode(&stl_v1) }
            }
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "tamper_scene", "tool": "default"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // Replace STL via temp file + rename (same byte length, valid STL, different content & inode)
    let target_stl = tmp.path().join("scenes/tamper_scene/meshes/asym.stl");
    let tmp_stl = tmp.path().join("scenes/tamper_scene/meshes/.asym.stl.tmp");
    std::fs::write(&tmp_stl, &stl_v2).unwrap();
    std::fs::rename(&tmp_stl, &target_stl).unwrap();

    let (st, err) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
    assert_eq!(err["code"], "INVALID_PACK", "{err}");
}
