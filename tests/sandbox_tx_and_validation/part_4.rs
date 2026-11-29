
#[tokio::test]
async fn sandbox_r5_m9_prepare_degraded_split_does_not_merge_mismatched_sim_state() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    for case in ["different_owner_in_sim_state", "committed_in_sim_state"] {
        let seen_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let seen_tx_p = seen_tx.clone();
        let seen_tx_s = seen_tx.clone();
        let case_p = case.to_string();
        let case_s = case.to_string();
        let prep_payload: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
        let pp_p = prep_payload.clone();
        let pp_s = prep_payload.clone();

        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let seen_tx_p = seen_tx_p.clone();
                    let case_p = case_p.clone();
                    let pp_p = pp_p.clone();
                    async move {
                        let tx = b["tx_id"].as_str().unwrap().to_string();
                        *seen_tx_p.lock().unwrap() = Some(tx.clone());
                        *pp_p.lock().unwrap() = Some(b);
                        let body = if case_p == "different_owner_in_sim_state" {
                            // Prepare reports tx as owner, omits scene/tool
                            json!({
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "tx_id": tx
                            })
                        } else {
                            // Prepare omits tx_id/scene/tool
                            json!({
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT"
                            })
                        };
                        (StatusCode::SERVICE_UNAVAILABLE, axum::Json(body))
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let case_s = case_s.clone();
                    let seen_tx_s = seen_tx_s.clone();
                    let pp_s = pp_s.clone();
                    async move {
                        let tx = seen_tx_s.lock().unwrap().clone().unwrap_or_default();
                        let prep = pp_s.lock().unwrap().clone().unwrap_or(Value::Null);
                        if case_s == "different_owner_in_sim_state" {
                            // Different owner_tx reports matching target fields — must NOT merge onto prepare's tx!
                            axum::Json(json!({
                                "activation_state": "DEGRADED_SPLIT",
                                "tx_id": "foreign-owner-B",
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            }))
                        } else {
                            // COMMITTED state — must NOT be merged onto prepare's DEGRADED_SPLIT!
                            axum::Json(json!({
                                "activation_state": "COMMITTED",
                                "tx_id": tx,
                                "robot": "b601dm",
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            }))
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

        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{case}: {err}");
        assert_eq!(err["code"], "SIM_ACTIVATION_DEGRADED", "{case}: {err}");
        match state.tx_state.read().await.clone() {
            ActivationTxState::DegradedSplit { tx_id, target_matches_tx, target_composed_mjcf, .. } => {
                assert!(!target_matches_tx, "{case}: mismatched /sim/state must NOT verify target_matches_tx");
                assert!(target_composed_mjcf.is_empty(), "{case}: MJCF must remain empty");
                if case == "committed_in_sim_state" {
                    assert_eq!(tx_id, None, "COMMITTED /sim/state must NOT supply owner tx_id");
                }
            }
            other => panic!("{case}: expected DegradedSplit, got {other:?}"),
        };
    }
}

#[tokio::test]
async fn sandbox_r5_m10_unknown_owner_degraded_split_stores_none_and_recover_split_discovers_owner() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let state_ready = Arc::new(Mutex::new(false));
    let sr_s = state_ready.clone();
    let prep_seen: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
    let ps_p = prep_seen.clone();
    let ps_s = prep_seen.clone();
    let ps_c = prep_seen.clone();
    let commit_reqs: Arc<Mutex<Vec<Value>>> = Arc::new(Mutex::new(Vec::new()));
    let cr_c = commit_reqs.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(b): axum::Json<Value>| {
                let ps_p = ps_p.clone();
                async move {
                    *ps_p.lock().unwrap() = Some(b);
                    (
                        StatusCode::SERVICE_UNAVAILABLE,
                        axum::Json(json!({"code": "SIM_ACTIVATION_DEGRADED", "state": "DEGRADED_SPLIT"})),
                    )
                }
            }),
        )
        .route(
            "/sim/state",
            get(move || {
                let sr_s = sr_s.clone();
                let ps_s = ps_s.clone();
                async move {
                    if !*sr_s.lock().unwrap() {
                        (StatusCode::SERVICE_UNAVAILABLE, axum::Json(json!({"error": "starting"})))
                    } else {
                        let prep = ps_s.lock().unwrap().clone().unwrap_or(Value::Null);
                        (
                            StatusCode::OK,
                            axum::Json(json!({
                                "activation_state": "DEGRADED_SPLIT",
                                "tx_id": "real-remote-owner-77",
                                "robot": "b601dm",
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            })),
                        )
                    }
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let cr_c = cr_c.clone();
                let ps_c = ps_c.clone();
                async move {
                    cr_c.lock().unwrap().push(b.clone());
                    let prep = ps_c.lock().unwrap().clone().unwrap_or(Value::Null);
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
    assert!(err["tx_id"].is_null(), "unknown split tx_id must serialize as null, got {}", err["tx_id"]);
    assert!(matches!(
        *state.tx_state.read().await,
        ActivationTxState::DegradedSplit { tx_id: None, target_matches_tx: false, .. }
    ));

    *state_ready.lock().unwrap() = true;
    let (st_rec, rec) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/recover-split",
        Some(json!({"action": "replay_camera"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st_rec, StatusCode::OK, "{rec}");
    assert_eq!(rec["state"], "COMMITTED", "{rec}");
    assert_eq!(rec["tx_id"], "real-remote-owner-77", "{rec}");
    let commits = commit_reqs.lock().unwrap();
    assert_eq!(commits.len(), 1);
    assert_eq!(commits[0]["tx_id"], "real-remote-owner-77");
    assert_eq!(commits[0]["phase"], "camera_only");
}

#[tokio::test]
async fn sandbox_r5_m11_lost_commit_ack_and_reconcile_unknown_require_matching_robot() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    for case in ["reconcile_lost_ack_wrong_robot", "reconcile_unknown_missing_robot"] {
        let seen_prep: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
        let sp_p = seen_prep.clone();
        let sp_s = seen_prep.clone();
        let sim_phase = Arc::new(Mutex::new("COMMITTING"));
        let sph_s = sim_phase.clone();
        let case_c = case.to_string();
        let case_s = case.to_string();

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move {
            loop {
                let Ok((mut sock, _)) = listener.accept().await else { break };
                let sp_p = sp_p.clone();
                let sp_s = sp_s.clone();
                let sph_s = sph_s.clone();
                let case_c = case_c.clone();
                let case_s = case_s.clone();
                tokio::spawn(async move {
                    let Some((first_line, parsed)) = read_http_request(&mut sock).await else { return };
                    if first_line.starts_with("POST /sim/scene/prepare ") {
                        *sp_p.lock().unwrap() = Some(parsed.clone());
                        let body = json!({
                            "ok": true, "state": "PREPARED", "tx_id": parsed["tx_id"], "robot": "b601dm"
                        }).to_string();
                        let resp = format!("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}", body.len(), body);
                        let _ = sock.write_all(resp.as_bytes()).await;
                    } else if first_line.starts_with("POST /sim/scene/commit ") {
                        if case_c == "reconcile_lost_ack_wrong_robot" {
                            drop(sock);
                        } else {
                            let body = json!({"error": "timeout"}).to_string();
                            let resp = format!("HTTP/1.1 504 Gateway Timeout\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}", body.len(), body);
                            let _ = sock.write_all(resp.as_bytes()).await;
                        }
                    } else if first_line.starts_with("GET /sim/state ") {
                        let prep = sp_s.lock().unwrap().clone().unwrap_or(Value::Null);
                        let body = if case_s == "reconcile_unknown_missing_robot" && *sph_s.lock().unwrap() == "COMMITTING" {
                            json!({"tx_id": prep["tx_id"], "activation_state": "COMMITTING", "robot": "b601dm"})
                        } else if case_s == "reconcile_unknown_missing_robot" {
                            json!({
                                "tx_id": prep["tx_id"],
                                "activation_state": "COMMITTED",
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            })
                        } else {
                            json!({
                                "tx_id": prep["tx_id"],
                                "activation_state": "COMMITTED",
                                "robot": "so-arm101",
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            })
                        }
                        .to_string();
                        let resp = format!("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}", body.len(), body);
                        let _ = sock.write_all(resp.as_bytes()).await;
                    }
                });
            }
        });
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

        if case == "reconcile_lost_ack_wrong_robot" {
            std::env::remove_var("ARMD_SIM_URL");
            server.abort();
            assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
            assert_eq!(err["code"], "ROBOT_INCOMPATIBLE", "{err}");
            assert_eq!(state.active.read().await.mode, "none");
        } else {
            assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{err}");
            assert_eq!(err["code"], "SIM_ACTIVATION_UNKNOWN", "{err}");
            *sim_phase.lock().unwrap() = "COMMITTED";
            let (st2, err2) = send_json(
                &app,
                "POST",
                "/api/v1/sandbox/activate",
                Some(json!({"mode": "wasm", "scene": "default", "tool": "default"})),
            )
            .await;
            std::env::remove_var("ARMD_SIM_URL");
            server.abort();
            assert_eq!(st2, StatusCode::BAD_GATEWAY, "{err2}");
            assert_eq!(err2["code"], "SIM_RECOVERY_INCOMPATIBLE", "{err2}");
            assert_eq!(state.active.read().await.mode, "none");
        }
    }
}

#[tokio::test]
async fn sandbox_r5_m1_non_string_digest_rejected_everywhere() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let commit_called = Arc::new(Mutex::new(false));
    let commit_c = commit_called.clone();
    let mock_sim = axum::Router::new()
        .route(
            "/sim/state",
            get(|| async {
                axum::Json(json!({
                    "tx_id": "split-bad-digest-type",
                    "activation_state": "DEGRADED_SPLIT",
                    "robot": "b601dm",
                    "scene": "default",
                    "tool": "default",
                    "scene_digest": serde_json::Value::Null,
                    "tool_digest": 12345
                }))
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move || {
                let commit_c = commit_c.clone();
                async move {
                    *commit_c.lock().unwrap() = true;
                    axum::Json(json!({"ok": true, "state": "COMMITTED"}))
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
    assert!(!*commit_called.lock().unwrap());
}

#[tokio::test]
async fn sandbox_r6_m1_conflicting_split_observations_never_adopt_mixed_owner_and_target() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    for case in ["converge_conflict", "prepare_conflict"] {
        let phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let phases_c = phases.clone();
        let seen_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let seen_tx_p = seen_tx.clone();
        let seen_tx_s = seen_tx.clone();
        let case_p = case.to_string();
        let case_c = case.to_string();

        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let seen_tx_p = seen_tx_p.clone();
                    let case_p = case_p.clone();
                    async move {
                        let tx = b["tx_id"].as_str().unwrap().to_string();
                        *seen_tx_p.lock().unwrap() = Some(tx.clone());
                        if case_p == "prepare_conflict" {
                            // Prepare omits tx_id/tool, claims scene=pcb_suction (local target), while /sim/state has conflicting scene!
                            (
                                StatusCode::SERVICE_UNAVAILABLE,
                                axum::Json(json!({
                                    "code": "SIM_ACTIVATION_DEGRADED",
                                    "state": "DEGRADED_SPLIT",
                                    "scene": "pcb_suction"
                                })),
                            )
                        } else {
                            (
                                StatusCode::OK,
                                axum::Json(json!({
                                    "ok": true,
                                    "state": "PREPARED",
                                    "tx_id": tx,
                                    "robot": "b601dm"
                                })),
                            )
                        }
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let phases_c = phases_c.clone();
                    let case_c = case_c.clone();
                    async move {
                        phases_c.lock().unwrap().push(b["phase"].as_str().unwrap_or("").to_string());
                        let _ = case_c;
                        // Commit omits tx_id/tool, claims scene=pcb_suction while /sim/state has conflicting scene!
                        (
                            StatusCode::SERVICE_UNAVAILABLE,
                            axum::Json(json!({
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "scene": "pcb_suction"
                            })),
                        )
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let seen_tx_s = seen_tx_s.clone();
                    async move {
                        let tx = seen_tx_s.lock().unwrap().clone().unwrap_or_default();
                        axum::Json(json!({
                            "activation_state": "DEGRADED_SPLIT",
                            "tx_id": tx,
                            "robot": "b601dm",
                            "scene": "other_conflicting_scene",
                            "tool": "suction"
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

        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{case}: {err}");
        assert_eq!(err["code"], "SIM_ACTIVATION_DEGRADED", "{case}: {err}");
        if case == "converge_conflict" {
            assert_eq!(
                phases.lock().unwrap().as_slice(),
                &["all".to_string()],
                "conflicting /sim/state must NOT converge via camera_only"
            );
        }
        match state.tx_state.read().await.clone() {
            ActivationTxState::DegradedSplit { tx_id, target_matches_tx, .. } => {
                assert!(!target_matches_tx, "{case}: conflicting observations must not set target_matches_tx=true");
                assert_eq!(tx_id, None, "{case}: conflicting /sim/state must not adopt mixed owner tx_id");
            }
            other => panic!("{case}: expected DegradedSplit, got {other:?}"),
        };
    }
}

#[tokio::test]
async fn sandbox_r6_m2_degraded_split_recovery_requires_matching_robot_before_commit_posts() {
    let _env_guard = SIM_ENV_LOCK.lock().await;

    // 1. Lost commit ACK -> /sim/state reports DEGRADED_SPLIT for same tx_id & target, but wrong robot ("so-arm101").
    // Must fail BEFORE sending camera_only or rollback_physics POSTs!
    let seen_prep: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
    let sp_p = seen_prep.clone();
    let sp_s = seen_prep.clone();
    let commit_phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
    let cp_c = commit_phases.clone();

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move {
        loop {
            let Ok((mut sock, _)) = listener.accept().await else { break };
            let sp_p = sp_p.clone();
            let sp_s = sp_s.clone();
            let cp_c = cp_c.clone();
            tokio::spawn(async move {
                let Some((first_line, parsed)) = read_http_request(&mut sock).await else { return };
                if first_line.starts_with("POST /sim/scene/prepare ") {
                    *sp_p.lock().unwrap() = Some(parsed.clone());
                    let body = json!({
                        "ok": true, "state": "PREPARED", "tx_id": parsed["tx_id"], "robot": "b601dm"
                    }).to_string();
                    let resp = format!("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}", body.len(), body);
                    let _ = sock.write_all(resp.as_bytes()).await;
                } else if first_line.starts_with("POST /sim/scene/commit ") {
                    cp_c.lock().unwrap().push(parsed["phase"].as_str().unwrap_or("").to_string());
                    if parsed["phase"] == "all" {
                        drop(sock);
                    } else {
                        let body = json!({"ok": true, "state": "COMMITTED"}).to_string();
                        let resp = format!("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}", body.len(), body);
                        let _ = sock.write_all(resp.as_bytes()).await;
                    }
                } else if first_line.starts_with("GET /sim/state ") {
                    let prep = sp_s.lock().unwrap().clone().unwrap_or(Value::Null);
                    let body = json!({
                        "activation_state": "DEGRADED_SPLIT",
                        "tx_id": prep["tx_id"],
                        "robot": "so-arm101",
                        "scene": prep["scene"],
                        "tool": prep["tool"],
                        "scene_digest": prep["scene_digest"],
                        "tool_digest": prep["tool_digest"]
                    }).to_string();
                    let resp = format!("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}", body.len(), body);
                    let _ = sock.write_all(resp.as_bytes()).await;
                }
            });
        }
    });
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

    assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
    assert_eq!(err["code"], "ROBOT_INCOMPATIBLE", "{err}");
    assert_eq!(
        commit_phases.lock().unwrap().as_slice(),
        &["all".to_string()],
        "lost-ACK DEGRADED_SPLIT with wrong robot must NOT send camera_only or rollback_physics"
    );

    // 2. Manual recover_split rediscovery when /sim/state reports DEGRADED_SPLIT with wrong or missing robot
    // must reject BOTH replay_camera and rollback_physics BEFORE sending any /sim/scene/commit POST.
    for robot_val in [json!("so-arm101"), Value::Null] {
        let rec_commits = Arc::new(Mutex::new(0usize));
        let rc_c = rec_commits.clone();
        let rv = robot_val.clone();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/state",
                get(move || {
                    let rv = rv.clone();
                    async move {
                        let mut body = json!({
                            "activation_state": "DEGRADED_SPLIT",
                            "tx_id": "split-wrong-robot-1",
                            "scene": "default",
                            "tool": "default",
                            "scene_digest": Value::Null,
                            "tool_digest": Value::Null
                        });
                        if !rv.is_null() {
                            body["robot"] = rv;
                        }
                        axum::Json(body)
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || {
                    let rc_c = rc_c.clone();
                    async move {
                        *rc_c.lock().unwrap() += 1;
                        axum::Json(json!({"ok": true, "state": "COMMITTED"}))
                    }
                }),
            );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let rec_tmp = tempfile::tempdir().unwrap();
        let rec_empty = tempfile::tempdir().unwrap();
        let rec_state = Arc::new(
            SandboxState::new(rec_tmp.path().to_path_buf())
                .with_builtin_roots(vec![rec_empty.path().to_path_buf()]),
        );
        let rec_app = app_for(ArmConfig::rebot_dm(), rec_state);

        for action in ["replay_camera", "rollback_physics"] {
            let (st_rec, rec) = send_json(
                &rec_app,
                "POST",
                "/api/v1/sandbox/recover-split",
                Some(json!({"action": action})),
            )
            .await;
            if robot_val.is_null() {
                assert_eq!(st_rec, StatusCode::BAD_GATEWAY, "{action}: {rec}");
                assert_eq!(rec["code"], "SIM_RECOVERY_INCOMPATIBLE", "{action}: {rec}");
            } else {
                assert_eq!(st_rec, StatusCode::BAD_REQUEST, "{action}: {rec}");
                assert_eq!(rec["code"], "ROBOT_INCOMPATIBLE", "{action}: {rec}");
            }
        }
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();
        assert_eq!(*rec_commits.lock().unwrap(), 0, "no commit POST allowed on robot mismatch");
    }
}

#[tokio::test]
async fn sandbox_r7_m1_m2_m3_m4_split_null_conflict_robot_normalization_and_state_transition() {
    let _env_guard = SIM_ENV_LOCK.lock().await;

    // 1. M1 + m2: explicit null scene_digest in 503 vs non-null in /sim/state rejects conflict;
    // robot alias "rebot-dm" vs "b601dm" is compatible and converges.
    for case in ["explicit_null_conflict", "robot_alias_match"] {
        let phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let phases_c = phases.clone();
        let last_prep: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
        let lp_p = last_prep.clone();
        let lp_c = last_prep.clone();
        let lp_s = last_prep.clone();
        let case_c = case.to_string();
        let case_s = case.to_string();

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
                            let body = if case_c == "explicit_null_conflict" {
                                // Missing `tool` triggers /sim/state merge, and explicit `scene_digest: null`
                                // must conflict with /sim/state's non-null digest!
                                json!({
                                    "code": "SIM_ACTIVATION_DEGRADED",
                                    "state": "DEGRADED_SPLIT",
                                    "tx_id": b["tx_id"],
                                    "robot": "b601dm",
                                    "scene": prep["scene"],
                                    "scene_digest": Value::Null,
                                    "tool_digest": prep["tool_digest"]
                                })
                            } else {
                                // Alias robot "rebot-dm" + missing tool -> merges /sim/state "b601dm" + tool!
                                json!({
                                    "code": "SIM_ACTIVATION_DEGRADED",
                                    "state": "DEGRADED_SPLIT",
                                    "tx_id": b["tx_id"],
                                    "robot": "rebot-dm",
                                    "scene": prep["scene"]
                                })
                            };
                            (StatusCode::SERVICE_UNAVAILABLE, axum::Json(body))
                        } else {
                            (
                                StatusCode::OK,
                                axum::Json(json!({
                                    "ok": true,
                                    "state": "COMMITTED",
                                    "tx_id": b["tx_id"],
                                    "robot": "b601dm",
                                    "scene_digest": prep["scene_digest"],
                                    "tool_digest": prep["tool_digest"]
                                })),
                            )
                        }
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let lp_s = lp_s.clone();
                    let case_s = case_s.clone();
                    async move {
                        let prep = lp_s.lock().unwrap().clone().unwrap_or(Value::Null);
                        let scene_digest = if case_s == "explicit_null_conflict" {
                            json!("sha256:conflicting_digest")
                        } else {
                            prep["scene_digest"].clone()
                        };
                        axum::Json(json!({
                            "activation_state": "DEGRADED_SPLIT",
                            "tx_id": prep["tx_id"],
                            "robot": "b601dm",
                            "scene": prep["scene"],
                            "tool": prep["tool"],
                            "scene_digest": scene_digest,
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

        if case == "explicit_null_conflict" {
            assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{resp}");
            assert_eq!(phases.lock().unwrap().as_slice(), &["all".to_string()]);
            assert!(matches!(
                *state.tx_state.read().await,
                ActivationTxState::DegradedSplit { target_matches_tx: false, .. }
            ));
        } else {
            assert_eq!(st, StatusCode::OK, "{resp}");
            assert_eq!(phases.lock().unwrap().as_slice(), &["all".to_string(), "camera_only".to_string()]);
        }
    }

    // 2. M2 + M4:
    // (a) Direct commit 503 omitting `robot` queries /sim/state and rejects mismatched robot BEFORE camera_only,
    //     transitioning local state out of Committing -> DegradedSplit { target_matches_tx: false }.
    // (b) When camera_only ACK returns 200 OK with wrong robot, rejects directly WITHOUT falling back to rollback_physics.
    for case in ["missing_robot_in_503_then_wrong_in_state", "camera_only_ack_wrong_robot"] {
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
                            let mut body = json!({
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "tx_id": b["tx_id"],
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            });
                            if case_c == "camera_only_ack_wrong_robot" {
                                body["robot"] = json!("b601dm");
                            }
                            (StatusCode::SERVICE_UNAVAILABLE, axum::Json(body))
                        } else {
                            (
                                StatusCode::OK,
                                axum::Json(json!({
                                    "ok": true,
                                    "state": "COMMITTED",
                                    "tx_id": b["tx_id"],
                                    "robot": "so-arm101",
                                    "scene_digest": prep["scene_digest"],
                                    "tool_digest": prep["tool_digest"]
                                })),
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
                            "robot": "so-arm101",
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
        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::BAD_REQUEST, "{case}: {err}");
        assert_eq!(err["code"], "ROBOT_INCOMPATIBLE", "{case}: {err}");
        if case == "missing_robot_in_503_then_wrong_in_state" {
            assert_eq!(phases.lock().unwrap().as_slice(), &["all".to_string()]);
        } else {
            assert_eq!(
                phases.lock().unwrap().as_slice(),
                &["all".to_string(), "camera_only".to_string()],
                "wrong robot on camera_only ACK must NOT fall back to rollback_physics"
            );
        }
        assert!(
            matches!(
                *state.tx_state.read().await,
                ActivationTxState::DegradedSplit { target_matches_tx: false, .. }
            ),
            "{case}: local tx_state must transition out of Committing into DegradedSplit"
        );
    }

    // 3. M3: prepare-503 with mismatched robot must NOT cache target_matches_tx=true, and manual recover_split
    //    must block rollback_physics too before posting /sim/scene/commit.
    {
        let commit_called = Arc::new(Mutex::new(false));
        let cc = commit_called.clone();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(|axum::Json(b): axum::Json<Value>| async move {
                    (
                        StatusCode::SERVICE_UNAVAILABLE,
                        axum::Json(json!({
                            "code": "SIM_ACTIVATION_DEGRADED",
                            "state": "DEGRADED_SPLIT",
                            "tx_id": b["tx_id"],
                            "robot": "so-arm101",
                            "scene": b["scene"],
                            "tool": b["tool"],
                            "scene_digest": b["scene_digest"],
                            "tool_digest": b["tool_digest"]
                        })),
                    )
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || {
                    let cc = cc.clone();
                    async move {
                        *cc.lock().unwrap() = true;
                        axum::Json(json!({"ok": true, "state": "COMMITTED"}))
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
        let (st, _) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
        assert!(matches!(
            *state.tx_state.read().await,
            ActivationTxState::DegradedSplit { target_matches_tx: false, .. }
        ));
        let (st_rec, rec_err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/recover-split",
            Some(json!({"action": "rollback_physics"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();
        assert_eq!(st_rec, StatusCode::BAD_REQUEST, "{rec_err}");
        assert_eq!(rec_err["code"], "ROBOT_INCOMPATIBLE", "{rec_err}");
        assert!(!*commit_called.lock().unwrap());
    }
}

#[tokio::test]
async fn sandbox_r8_m1_m2_prepare_omitted_robot_plain_detail_and_camera_only_503_guards() {
    let _env_guard = SIM_ENV_LOCK.lock().await;

    // 1. M1(a): prepare 503 omitting `robot` (and /sim/state also omitting `robot`) must NOT set
    // target_matches_tx=true; subsequent recover_split (replay_camera & rollback_physics) must fail
    // BEFORE sending any /sim/scene/commit POST.
    {
        let commit_called = Arc::new(Mutex::new(false));
        let cc = commit_called.clone();
        let last_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let lt_p = last_tx.clone();
        let lt_s = last_tx.clone();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let lt_p = lt_p.clone();
                    async move {
                        *lt_p.lock().unwrap() = b["tx_id"].as_str().map(str::to_string);
                        (
                            StatusCode::SERVICE_UNAVAILABLE,
                            axum::Json(json!({
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "tx_id": b["tx_id"],
                                "scene": b["scene"],
                                "tool": b["tool"],
                                "scene_digest": b["scene_digest"],
                                "tool_digest": b["tool_digest"]
                            })),
                        )
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let lt_s = lt_s.clone();
                    async move {
                        let tx = lt_s.lock().unwrap().clone();
                        axum::Json(json!({
                            "activation_state": "DEGRADED_SPLIT",
                            "tx_id": tx,
                            "scene": "pcb_suction",
                            "tool": "suction"
                        }))
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || {
                    let cc = cc.clone();
                    async move {
                        *cc.lock().unwrap() = true;
                        axum::Json(json!({"ok": true, "state": "COMMITTED"}))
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
        let (st, _) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE);
        assert!(matches!(
            *state.tx_state.read().await,
            ActivationTxState::DegradedSplit { target_matches_tx: false, .. }
        ));
        for action in ["replay_camera", "rollback_physics"] {
            let (st_rec, rec) = send_json(
                &app,
                "POST",
                "/api/v1/sandbox/recover-split",
                Some(json!({"action": action})),
            )
            .await;
            assert!(st_rec == StatusCode::CONFLICT || st_rec == StatusCode::BAD_GATEWAY, "{action}: {rec}");
        }
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();
        assert!(!*commit_called.lock().unwrap(), "M1: prepare 503 missing robot must block commit POST");
    }

    // 2. M1(b): known-owner DegradedSplit with plain non-JSON `detail` must positively verify `robot`
    // via /sim/state before rollback_physics (and fail closed if /sim/state lacks/mismatches robot).
    for sim_robot in [None, Some("b601dm")] {
        let commit_called = Arc::new(Mutex::new(false));
        let cc = commit_called.clone();
        let sr = sim_robot.map(str::to_string);
        let mock_sim = axum::Router::new()
            .route(
                "/sim/state",
                get(move || {
                    let sr = sr.clone();
                    async move {
                        let mut body = json!({
                            "activation_state": "DEGRADED_SPLIT",
                            "tx_id": "known-plain-tx"
                        });
                        if let Some(r) = sr {
                            body["robot"] = json!(r);
                        }
                        axum::Json(body)
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let cc = cc.clone();
                    async move {
                        *cc.lock().unwrap() = true;
                        axum::Json(json!({
                            "ok": true,
                            "state": "ABORTED",
                            "tx_id": b["tx_id"],
                            "restored_tx_id": "prev-tx-1"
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
        {
            let mut tx_w = state.tx_state.write().await;
            *tx_w = ActivationTxState::DegradedSplit {
                tx_id: Some("known-plain-tx".into()),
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
                detail: "plain-text degraded split detail without json".into(),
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
        if sim_robot.is_none() {
            assert_eq!(st, StatusCode::BAD_GATEWAY, "{resp}");
            assert_eq!(resp["code"], "SIM_RECOVERY_INCOMPATIBLE", "{resp}");
            assert!(!*commit_called.lock().unwrap(), "plain-text detail without robot must NOT rollback");
        } else {
            assert_eq!(st, StatusCode::OK, "{resp}");
            assert!(*commit_called.lock().unwrap());
        }
    }

    // 3. M2: camera_only returning 503 DEGRADED_SPLIT with wrong robot or foreign tx_id must fail
    // immediately WITHOUT falling back to rollback_physics.
    for case in ["camera_only_503_wrong_robot", "camera_only_503_foreign_owner"] {
        let phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let phases_c = phases.clone();
        let last_prep: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
        let lp_p = last_prep.clone();
        let lp_c = last_prep.clone();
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
                            (
                                StatusCode::SERVICE_UNAVAILABLE,
                                axum::Json(json!({
                                    "code": "SIM_ACTIVATION_DEGRADED",
                                    "state": "DEGRADED_SPLIT",
                                    "tx_id": b["tx_id"],
                                    "robot": "b601dm",
                                    "scene": prep["scene"],
                                    "tool": prep["tool"],
                                    "scene_digest": prep["scene_digest"],
                                    "tool_digest": prep["tool_digest"]
                                })),
                            )
                        } else if phase == "camera_only" {
                            let (robot, owner_tx) = if case_c == "camera_only_503_wrong_robot" {
                                ("so-arm101", b["tx_id"].clone())
                            } else {
                                ("b601dm", json!("foreign-owner-tx"))
                            };
                            (
                                StatusCode::SERVICE_UNAVAILABLE,
                                axum::Json(json!({
                                    "code": "SIM_ACTIVATION_DEGRADED",
                                    "state": "DEGRADED_SPLIT",
                                    "tx_id": owner_tx,
                                    "robot": robot,
                                    "scene": prep["scene"],
                                    "tool": prep["tool"]
                                })),
                            )
                        } else {
                            (
                                StatusCode::OK,
                                axum::Json(json!({
                                    "ok": true,
                                    "state": "ROLLED_BACK",
                                    "tx_id": b["tx_id"]
                                })),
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
        let (st, err) = send_json(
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
            "{case}: must NOT fall back to rollback_physics ({err})"
        );
        if case == "camera_only_503_wrong_robot" {
            assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
            assert_eq!(err["code"], "ROBOT_INCOMPATIBLE", "{err}");
        } else {
            assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{err}");
            assert_eq!(err["code"], "SIM_ACTIVATION_DEGRADED", "{err}");
            assert_eq!(err["tx_id"], "foreign-owner-tx", "{err}");
        }
        assert!(matches!(
            *state.tx_state.read().await,
            ActivationTxState::DegradedSplit { target_matches_tx: false, .. }
        ));
    }
}
