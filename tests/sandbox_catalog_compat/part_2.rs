
#[tokio::test]
async fn sandbox_m10_m12_stale_policy_rejected_and_policy_null_clears() {
    let _upload_guard = TEST_UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let builtins = create_builtin_fixture_root();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    // Upload a policy for so-arm101 (incompatible with b601dm)
    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/policies",
        Some(json!({
            "id": "so_pol",
            "policy_json": {
                "id": "so_pol",
                "format": "rebot-onnx-policy/v1",
                "robot": "so-arm101",
                "action_dim": 6,
                "inputs": {},
                "outputs": {},
                "model_file": "model.onnx"
            },
            "model_onnx_base64": "AQID"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // M10: missing inherited active_policy -> activate (policy omitted) and bundle both reject!
    state.active.write().await.active_policy = Some("vanished_pol".to_string());
    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "default", "tool": "default"})),
    )
    .await;
    assert_eq!(st, StatusCode::CONFLICT, "{err}");
    assert_eq!(err["code"], "ACTIVE_POLICY_MISSING", "{err}");

    let (st, err) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st, StatusCode::CONFLICT, "{err}");
    assert_eq!(err["code"], "ACTIVE_POLICY_MISSING", "{err}");

    // M12: "policy": null explicitly clears active_policy even when old active_policy was incompatible or missing!
    state.active.write().await.active_policy = Some("so_pol".to_string());
    let (st, act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "default", "tool": "default", "policy": null})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{act}");
    assert!(act["active_policy"].is_null(), "{act}");

    let (st, bundle) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st, StatusCode::OK, "{bundle}");
    assert!(bundle["active_policy"].is_null());
    assert!(bundle["policy_manifest"].is_null());
    assert!(bundle["policy_model_url"].is_null());
}

#[tokio::test]
async fn sandbox_m08_m11_activate_and_delete_policy_are_serialized() {
    let _upload_guard = TEST_UPLOAD_LOCK.lock().await;
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let (entered_tx, entered_rx) = tokio::sync::oneshot::channel::<()>();
    let entered_tx = Arc::new(Mutex::new(Some(entered_tx)));
    let release = Arc::new(tokio::sync::Notify::new());
    let release_c = release.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/state",
            axum::routing::get(|| async { axum::Json(json!({"robot": "b601dm"})) }),
        )
        .route(
            "/sim/scene",
            post(move || {
                let entered_tx = entered_tx.clone();
                let release_c = release_c.clone();
                async move {
                    if let Some(tx) = entered_tx.lock().unwrap().take() {
                        let _ = tx.send(());
                    }
                    release_c.notified().await;
                    axum::Json(json!({"ok": true, "robot": "b601dm"}))
                }
            }),
        );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move {
        axum::serve(listener, mock_sim).await.unwrap();
    });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let state = Arc::new(SandboxState::new(tmp.path().to_path_buf()));
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/policies",
        Some(json!({
            "id": "race_pol",
            "policy_json": {
                "id": "race_pol",
                "format": "rebot-onnx-policy/v1",
                "robot": "b601dm",
                "action_dim": 7,
                "inputs": {},
                "outputs": {},
                "model_file": "model.onnx"
            },
            "model_onnx_base64": "AQID"
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let app_act = app.clone();
    let act_task = tokio::spawn(async move {
        send_json(
            &app_act,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "default", "tool": "default", "policy": "race_pol"})),
        )
        .await
    });

    entered_rx.await.unwrap();

    // Start delete_policy while activate is blocked in sim HTTP round-trip:
    // it must serialize behind activate_lock and then fail 409 POLICY_IN_USE.
    let app_del = app.clone();
    let del_task = tokio::spawn(async move {
        send_json(&app_del, "DELETE", "/api/v1/sandbox/policies/race_pol", None).await
    });

    tokio::task::yield_now().await;
    release.notify_one();

    let (act_st, act_body) = act_task.await.unwrap();
    let (del_st, del_body) = del_task.await.unwrap();
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(act_st, StatusCode::OK, "{act_body}");
    assert_eq!(del_st, StatusCode::CONFLICT, "{del_body}");
    assert_eq!(del_body["code"], "POLICY_IN_USE", "{del_body}");
    assert!(state.resolve_policy("race_pol").is_some());
}

#[tokio::test]
async fn sandbox_m01_minor_catalog_uses_canonical_dir_id() {
    let tmp = tempfile::tempdir().unwrap();
    write_scene_pack(
        &tmp.path().join("scenes/dir_scene_id"),
        "conflicting_manifest_id",
        &["b601dm"],
        "default",
        "",
    );
    write_tool_pack(
        &tmp.path().join("tools/dir_tool_id"),
        "conflicting_tool_manifest_id",
        "gripper",
        &["b601dm"],
        "",
    );

    let state = Arc::new(SandboxState::new(tmp.path().to_path_buf()));
    let app = app_for(ArmConfig::rebot_dm(), state);

    let (st, cat) = send_json(&app, "GET", "/api/v1/sandbox/catalog", None).await;
    assert_eq!(st, StatusCode::OK);
    assert!(cat["scenes"].as_array().unwrap().iter().any(|s| s["id"] == "dir_scene_id"));
    assert!(!cat["scenes"].as_array().unwrap().iter().any(|s| s["id"] == "conflicting_manifest_id"));
    assert!(cat["tools"].as_array().unwrap().iter().any(|t| t["id"] == "dir_tool_id"));
    assert!(!cat["tools"].as_array().unwrap().iter().any(|t| t["id"] == "conflicting_tool_manifest_id"));
}
