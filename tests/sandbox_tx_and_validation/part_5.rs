
#[tokio::test]
async fn sandbox_r9_m1_m2_m3_m1_split_owner_target_state_and_robot_null_guards() {
    let _env_guard = SIM_ENV_LOCK.lock().await;

    // 1. M1: known-owner recover_split querying /sim/state for missing robot must reject when
    // /sim/state returns COMMITTED (not DEGRADED_SPLIT) or omits tx_id.
    for (state_str, include_tx) in [("COMMITTED", true), ("DEGRADED_SPLIT", false)] {
        let commit_called = Arc::new(Mutex::new(false));
        let cc = commit_called.clone();
        let st_s = state_str.to_string();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/state",
                get(move || {
                    let st_s = st_s.clone();
                    async move {
                        let mut body = json!({
                            "activation_state": st_s,
                            "robot": "b601dm"
                        });
                        if include_tx {
                            body["tx_id"] = json!("known-plain-tx-r9");
                        }
                        axum::Json(body)
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || {
                    let cc = cc.clone();
                    async move {
                        *cc.lock().unwrap() = true;
                        axum::Json(json!({"ok": true, "state": "ABORTED", "tx_id": "known-plain-tx-r9"}))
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
        {
            let mut tx_w = state.tx_state.write().await;
            *tx_w = ActivationTxState::DegradedSplit {
                tx_id: Some("known-plain-tx-r9".into()),
                prev_tx_id: Some("prev-tx-1".into()),
                prev_scene: "default".into(),
                prev_tool: "default".into(),
                prev_policy: None,
                prev_mode: "wasm".into(),
                prev_seed: 42,
                prev_auto_start_policy: false,
                prev_cached_mjcf: String::new(),
                prev_scene_digest: None,
                prev_tool_digest: None,
                target_scene: "pcb_suction".into(),
                target_tool: "suction".into(),
                target_policy: None,
                target_seed: 42,
                target_auto_start_policy: false,
                target_composed_mjcf: String::new(),
                target_scene_digest: None,
                target_tool_digest: None,
                target_matches_tx: true,
                detail: "plain-text detail".into(),
            };
        }
        let app = app_for(ArmConfig::rebot_dm(), state);
        let (st, resp) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/recover-split",
            Some(json!({"action": "rollback_physics"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();
        assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{state_str}/{include_tx}: {resp}");
        assert!(!*commit_called.lock().unwrap(), "must NOT post rollback_physics without DEGRADED_SPLIT + matching tx_id");
    }

    // 2. M2 + M3 + m1:
    // - M2: camera_only 503 with (a) tx_id=null + degraded_tx_id="foreign-tx", or
    //       (b) tx_id=local + degraded_tx_id="foreign-tx" aborts WITHOUT rollback_physics.
    // - M3: camera_only 503 with mismatched scene/tool metadata aborts WITHOUT rollback_physics.
    // - m1: commit 503 with robot: null merges real robot from /sim/state and converges via camera_only!
    for case in [
        "cam503_null_tx_foreign_degraded_tx",
        "cam503_conflicting_tx_and_degraded_tx",
        "cam503_conflicting_target_tool",
        "commit503_robot_null_merges_from_sim_state",
    ] {
        let phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let phases_c = phases.clone();
        let last_prep: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
        let lp_p = last_prep.clone();
        let lp_c = last_prep.clone();
        let lp_s = last_prep.clone();
        let case_c = case.to_string();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let lp_p = lp_p.clone();
                    async move {
                        *lp_p.lock().unwrap() = Some(b.clone());
                        axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let phases_c = phases_c.clone();
                    let lp_c = lp_c.clone();
                    let case_c = case_c.clone();
                    async move {
                        let phase = b["phase"].as_str().unwrap_or("").to_string();
                        phases_c.lock().unwrap().push(phase.clone());
                        let prep = lp_c.lock().unwrap().clone().unwrap_or(Value::Null);
                        if phase == "all" {
                            let robot_val = if case_c == "commit503_robot_null_merges_from_sim_state" {
                                Value::Null
                            } else {
                                json!("b601dm")
                            };
                            (
                                StatusCode::SERVICE_UNAVAILABLE,
                                axum::Json(json!({
                                    "code": "SIM_ACTIVATION_DEGRADED",
                                    "state": "DEGRADED_SPLIT",
                                    "tx_id": b["tx_id"],
                                    "robot": robot_val,
                                    "scene": prep["scene"],
                                    "tool": prep["tool"],
                                    "scene_digest": prep["scene_digest"],
                                    "tool_digest": prep["tool_digest"]
                                })),
                            )
                        } else if phase == "camera_only" {
                            match case_c.as_str() {
                                "cam503_null_tx_foreign_degraded_tx" => (
                                    StatusCode::SERVICE_UNAVAILABLE,
                                    axum::Json(json!({
                                        "code": "SIM_ACTIVATION_DEGRADED",
                                        "state": "DEGRADED_SPLIT",
                                        "tx_id": Value::Null,
                                        "degraded_tx_id": "foreign-degraded-tx",
                                        "robot": "b601dm"
                                    })),
                                ),
                                "cam503_conflicting_tx_and_degraded_tx" => (
                                    StatusCode::SERVICE_UNAVAILABLE,
                                    axum::Json(json!({
                                        "code": "SIM_ACTIVATION_DEGRADED",
                                        "state": "DEGRADED_SPLIT",
                                        "tx_id": b["tx_id"],
                                        "degraded_tx_id": "foreign-degraded-tx",
                                        "robot": "b601dm"
                                    })),
                                ),
                                "cam503_conflicting_target_tool" => (
                                    StatusCode::SERVICE_UNAVAILABLE,
                                    axum::Json(json!({
                                        "code": "SIM_ACTIVATION_DEGRADED",
                                        "state": "DEGRADED_SPLIT",
                                        "tx_id": b["tx_id"],
                                        "robot": "b601dm",
                                        "scene": prep["scene"],
                                        "tool": "other_wrong_tool"
                                    })),
                                ),
                                _ => (
                                    StatusCode::OK,
                                    axum::Json(json!({
                                        "ok": true,
                                        "state": "COMMITTED",
                                        "tx_id": b["tx_id"],
                                        "robot": "b601dm",
                                        "scene_digest": prep["scene_digest"],
                                        "tool_digest": prep["tool_digest"]
                                    })),
                                ),
                            }
                        } else {
                            (
                                StatusCode::OK,
                                axum::Json(json!({"ok": true, "state": "ABORTED", "tx_id": b["tx_id"]})),
                            )
                        }
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let lp_s = lp_s.clone();
                    async move {
                        let prep = lp_s.lock().unwrap().clone().unwrap_or(Value::Null);
                        axum::Json(json!({
                            "activation_state": "DEGRADED_SPLIT",
                            "tx_id": prep["tx_id"],
                            "robot": "b601dm",
                            "scene": prep["scene"],
                            "tool": prep["tool"],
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
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());
        let (st, resp) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(
            phases.lock().unwrap().as_slice(),
            &["all".to_string(), "camera_only".to_string()],
            "{case}: {resp}"
        );
        if case == "commit503_robot_null_merges_from_sim_state" {
            assert_eq!(st, StatusCode::OK, "{resp}");
        } else {
            assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{case}: {resp}");
            assert!(matches!(
                *state.tx_state.read().await,
                ActivationTxState::DegradedSplit { target_matches_tx: false, .. }
            ));
        }
    }

    // 3. Restart / rediscovery in Idle state: /sim/state returning conflicting
    // `tx_id: "A"` and `degraded_tx_id: "B"` must reject rollback_physics with 0 commit POSTs.
    {
        let commit_calls = Arc::new(Mutex::new(0usize));
        let cc = commit_calls.clone();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/state",
                get(|| async {
                    axum::Json(json!({
                        "activation_state": "DEGRADED_SPLIT",
                        "tx_id": "A",
                        "degraded_tx_id": "B",
                        "robot": "b601dm",
                        "scene": "pcb_suction",
                        "tool": "suction"
                    }))
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || {
                    let cc = cc.clone();
                    async move {
                        *cc.lock().unwrap() += 1;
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
        let app = app_for(ArmConfig::rebot_dm(), state);
        let (st, resp) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/recover-split",
            Some(json!({"action": "rollback_physics"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::BAD_GATEWAY, "{resp}");
        assert_eq!(resp["code"], "SIM_STATE_INVALID", "{resp}");
        assert_eq!(*commit_calls.lock().unwrap(), 0, "conflicting tx_id/degraded_tx_id must send 0 commit POSTs");
    }
}
