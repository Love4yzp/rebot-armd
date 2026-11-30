
// ============================================================================
// 5. REST off-lock with detached writer held, VideoEmbedding HTTP + ticket check,
//    completion-time operator lock, and supervised qualification ledger append
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn y5_rest_off_lock_embedding_ticket_operator_lock_and_qualification_ledger() {
    ensure_tracing_subscriber();
    let dir = tempdir().unwrap();
    let ledger_path = dir.path().join("qual_ledger.jsonl");
    let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
    let cfg = ArmConfig {
        lease_timeout_ms: 10_000,
        ..ArmConfig::rebot_dm()
    };
    let (sup, _bus) = make_fakebus_supervisor(cfg, false);
    {
        let mut inner = sup.inner().write().await;
        inner.policy_ledger_path = Some(ledger_path.clone());
    }
    let auth = OperatorAuth::enforced("1234", 600);
    sup.set_operator_auth_enforced(true).await;

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;
    let addr = serve(sup.clone(), sandbox.clone(), auth.clone()).await;

    // Hold detached legacy SupervisorLock write guard across REST & WS operations!
    let _detached_writer = sup.inner().write().await;

    // (a) REST POST /api/v1/action/policy/start without operator token -> 403 OPERATOR_REQUIRED
    //     WITHOUT touching SupervisorLock!
    let client = reqwest::Client::new();
    let r_unauth = client
        .post(format!("http://{addr}/api/v1/action/policy/start"))
        .json(&json!({"policy_id": "x", "mode": "live"}))
        .send()
        .await
        .unwrap();
    assert_eq!(r_unauth.status(), 403);
    let body_unauth: Value = r_unauth.json().await.unwrap();
    assert_eq!(body_unauth["code"], "OPERATOR_REQUIRED");

    // Unlock operator session
    let unlock: Value = client
        .post(format!("http://{addr}/api/v1/auth/unlock"))
        .json(&json!({"pin": "1234"}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let op_token = unlock["token"].as_str().expect("operator token").to_string();

    // REST POST /api/v1/action/policy/stop with operator token -> 409 NO_LEASE/LEASE_REQUIRED (0 lock!)
    let r_stop = client
        .post(format!("http://{addr}/api/v1/action/policy/stop"))
        .header("Authorization", format!("Bearer {op_token}"))
        .json(&json!({}))
        .send()
        .await
        .unwrap();
    assert_eq!(r_stop.status(), 409);

    // (b) VideoEmbedding HTTP routes on OWNER_EXECUTOR (/api/v1/vision/clock-handshake & /embedding)
    let enc_sha = "a".repeat(64);
    let pre_sha = "b".repeat(64);
    let _emb_dig = write_dm_embedding_rmlp_pack(
        dir.path(),
        "p_emb",
        dm_bias_from_home(0.02, 0.0),
        4,
        1,
        &enc_sha,
        &pre_sha,
    );
    let hs_gen = confirm_clock_handshake(&client, addr, &op_token, 1).await;
    let now_ms = armd::policy_runtime::vision::monotonic_now_ms() as i64;

    let ing = client
        .post(format!("http://{addr}/api/v1/vision/embedding"))
        .header("Authorization", format!("Bearer {op_token}"))
        .json(&json!({
            "handshake_generation": hs_gen,
            "producer_epoch": 1,
            "frame_id": 1,
            "captured_at_ms": now_ms,
            "oldest_captured_at_ms": now_ms,
            "embedding": [0.1, 0.2, 0.3, 0.4],
            "encoder_artifact_sha256": enc_sha,
            "preprocess_config_sha256": pre_sha
        }))
        .send()
        .await
        .unwrap();
    let ing_status = ing.status();
    let ing_body = ing.text().await.unwrap();
    assert_eq!(ing_status, 200, "embedding ingest failed: {ing_body}");

    // (c) WS with Bearer operator token: first run VideoEmbedding live policy (`p_emb`) to prove
    //     end-to-end embedding ingest + InferenceTicket::verify + submit_policy + epoch change stop,
    //     then SupervisedFirstRun live run appends qualification ledger OFF-THREAD!
    let (scene_id, tool_id) = sandbox.active_scene_and_tool().await;
    let mut gate_emb = make_release_gate_json(
        &_emb_dig,
        "supervised_first_run",
        20,
        0.25,
        &scene_id,
        &tool_id,
        EMPTY_CALIBRATION_DIGEST,
    );
    gate_emb["encoder_artifact_sha256"] = json!(enc_sha);
    gate_emb["preprocess_config_sha256"] = json!(pre_sha);
    let dig_qual = write_dm_rmlp_pack(
        dir.path(),
        "p_qual",
        dm_bias_from_home(0.03, 0.0),
        json!({}),
    );
    let gate_qual = make_release_gate_json(
        &dig_qual,
        "supervised_first_run",
        20,
        0.25,
        &scene_id,
        &tool_id,
        EMPTY_CALIBRATION_DIGEST,
    );
    let mut ws_req = tokio_tungstenite::tungstenite::client::IntoClientRequest::into_client_request(
        format!("ws://{addr}/api/v1/ws"),
    )
    .unwrap();
    ws_req.headers_mut().insert(
        "Authorization",
        format!("Bearer {op_token}").parse().unwrap(),
    );
    let (mut ws, _) = connect_async(ws_req).await.unwrap();
    let g = acquire(&mut ws, "y5-op", false, 1).await;
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    arm_via_ws(&mut ws, g, ep, 1).await;

    // Run `p_emb` with fresh embedding; verify live steps execute, then invalidate producer epoch
    // via a fresh clock handshake so `InferenceTicket` / stale guard stops the run cleanly.
    let now_ms2 = armd::policy_runtime::vision::monotonic_now_ms() as i64;
    let ing2 = client
        .post(format!("http://{addr}/api/v1/vision/embedding"))
        .header("Authorization", format!("Bearer {op_token}"))
        .json(&json!({
            "handshake_generation": hs_gen,
            "producer_epoch": 1,
            "frame_id": 2,
            "captured_at_ms": now_ms2,
            "oldest_captured_at_ms": now_ms2,
            "embedding": [0.1, 0.2, 0.3, 0.4],
            "encoder_artifact_sha256": enc_sha,
            "preprocess_config_sha256": pre_sha
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(ing2.status(), 200);
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_emb",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 1.5,
                "i_am_at_the_arm": true,
                "release_gate": gate_emb
            },
            "generation": g,
            "epoch_id": ep,
            "request_id": 20,
        }),
    )
    .await;
    let ack_emb = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack_emb["type"], "command_ack", "p_emb start rejected: {ack_emb}");
    let aid_emb = ack_emb["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs.policy.as_ref().is_some_and(|p| {
                p.action_id == aid_emb && p.active && p.steps >= 1 && p.vision_frame_id == Some(2)
            })
        })
    })
    .await;
    // Switch producer_epoch -> clears embedding buffer & invalidates InferenceTicket -> VISION_STALE stop.
    let _hs_gen2 = confirm_clock_handshake(&client, addr, &op_token, 2).await;
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid_emb && !p.active)
        })
    })
    .await;
    let emb_stop_reason = sup
        .hub()
        .latest()
        .unwrap()
        .obs
        .policy
        .as_ref()
        .and_then(|p| p.stop_reason);
    assert!(
        matches!(
            emb_stop_reason.as_deref(),
            Some("HANDSHAKE_EXPIRED") | Some("VISION_STALE") | Some("VISION_TICKET_INVALID")
        ),
        "expected HANDSHAKE_EXPIRED / VISION_STALE / VISION_TICKET_INVALID after producer_epoch switch, got {emb_stop_reason:?}"
    );
    // Let braking decelerate commanded velocities back to 0 before starting `p_qual`.
    tokio::time::sleep(Duration::from_millis(120)).await;

    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_qual",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 0.30,
                "i_am_at_the_arm": true,
                "release_gate": gate_qual
            },
            "generation": g,
            "epoch_id": ep,
            "request_id": 21,
        }),
    )
    .await;
    let ack_q = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack_q["type"], "command_ack", "p_qual start rejected: {ack_q}");
    let aid_q = ack_q["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(3), || {
        ledger_path.exists()
            && fs::read_to_string(&ledger_path)
                .map(|s| s.contains(&format!("\"action_id\":{aid_q}")))
                .unwrap_or(false)
    })
    .await;
    let recs = armd::policy_runtime::qualification::load_records(&ledger_path).unwrap();
    let rec_q = recs
        .iter()
        .find(|r| r.action_id == aid_q)
        .expect("p_qual qualification record");
    assert!(
        rec_q.passed,
        "supervised MAX_SECONDS run must record passed=true: {rec_q:?}"
    );

    // Let `p_qual` braking decelerate commanded velocities back to 0 before starting the delayed load.
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid_q && !p.active)
        })
    })
    .await;
    tokio::time::sleep(Duration::from_millis(120)).await;

    // (d) Completion-time operator lock during load delay -> BeginPolicy refused OPERATOR_REQUIRED!
    sandbox.set_policy_load_delay_ms(180);
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_qual",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 0.50,
                "i_am_at_the_arm": true,
                "release_gate": gate_qual
            },
            "generation": g,
            "epoch_id": ep,
            "request_id": 22,
        }),
    )
    .await;
    tokio::time::sleep(Duration::from_millis(40)).await;
    let lock_res = client
        .post(format!("http://{addr}/api/v1/auth/lock"))
        .header("Authorization", format!("Bearer {op_token}"))
        .send()
        .await
        .unwrap();
    assert_eq!(lock_res.status(), 200);
    let rej_lock = next_of(&mut ws, "command_reject").await;
    assert_eq!(
        rej_lock["code"], "OPERATOR_REQUIRED",
        "locking operator session during policy load must refuse completion: {rej_lock}"
    );

    assert_eq!(
        sup.inner().control_thread_attempts(),
        0,
        "armd-control must record 0 SupervisorLock attempts"
    );
    drop(_detached_writer);
    handle.stop_and_join();
}

// ============================================================================
// 6. Zero-alloc (TimedAlloc) & zero-SupervisorLock proof on armd-control across
//    full Shadow + Live + Revoke + Stop + Busy + E-stop + Disconnect lifecycle
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn y6_executor_policy_zero_alloc_and_zero_supervisor_lock_proof() {
    ensure_tracing_subscriber();
    let dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
    let cfg = ArmConfig {
        lease_timeout_ms: 10_000,
        ..ArmConfig::rebot_dm()
    };
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.set_operator_auth_enforced(false).await;

    let mut exec_cfg = ExecutorConfig::for_tests(Duration::from_millis(10));
    exec_cfg.alloc_timing = true;
    let delay_hook: Arc<Mutex<Option<Duration>>> = Arc::new(Mutex::new(None));
    let handle = sup
        .start_executor_with_hooks(
            exec_cfg,
            PersistTestHooks {
                release_delay_once: Some(delay_hook.clone()),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

    let addr = serve(sup.clone(), sandbox.clone(), OperatorAuth::disabled()).await;

    // Hold detached legacy SupervisorLock write guard across the ENTIRE policy lifecycle!
    let _detached_writer = sup.inner().write().await;

    write_dm_rmlp_pack(
        dir.path(),
        "p_zero",
        dm_bias_from_home(0.05, 0.0),
        json!({}),
    );

    let mut ws = connect_ws(addr).await;
    let gen = acquire(&mut ws, "y6-zero", false, 1).await;
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    arm_via_ws(&mut ws, gen, ep, 1).await;

    // Warm up 2 releases before recording baseline alloc counters (so startup prewarm is settled).
    let base_rel = handle.stats().completed_releases.load(std::sync::atomic::Ordering::Acquire) + 2;
    wait_until(Duration::from_secs(1), || {
        handle.stats().completed_releases.load(std::sync::atomic::Ordering::Acquire) >= base_rel
    })
    .await;
    let rel_allocs_before = handle.stats().release_allocs.snapshot();
    let wake_allocs_before = handle.stats().wake_allocs.snapshot();

    // 1. Shadow run -> MAX_SECONDS
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_zero", "mode": "shadow", "fps": 20.0, "max_seconds": 0.25},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 2,
        }),
    )
    .await;
    let ack_s = next_of(&mut ws, "command_ack").await;
    let aid_s = ack_s["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid_s && !p.active))
    })
    .await;

    // 2. Live run + steady steps + Submitted::Busy + revocation + WS policy/stop
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_zero", "mode": "live", "fps": 25.0, "max_seconds": 5.0},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 3,
        }),
    )
    .await;
    let ack_l = next_of(&mut ws, "command_ack").await;
    let aid_l = ack_l["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid_l && p.steps >= 3))
    })
    .await;
    // Pause a release briefly while runner submits -> provokes Submitted::Busy!
    *delay_hook.lock().unwrap() = Some(Duration::from_millis(85));
    tokio::time::sleep(Duration::from_millis(120)).await;
    // Revoke authorization mid-run, wait 2 releases, then explicit stop.
    sup.rt_policy_authorization().revoke();
    let seq_h = sup.hub().published_seq() + 3;
    wait_until(Duration::from_secs(2), || sup.hub().published_seq() >= seq_h).await;
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/stop",
            "body": {},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 4,
        }),
    )
    .await;
    let _ = next_of(&mut ws, "command_ack").await;
    wait_until(Duration::from_secs(1), || handle.is_policy_closed(aid_l)).await;
    // `closed` is set by the runner task while the stop's velocity ramp is still running
    // (one more tick); a live start is refused with MOTION_BUSY until the arm is at rest.
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| s.obs.velocities.iter().all(|v| v.abs() < 1e-3))
    })
    .await;

    // 3. Live run + E-stop + disconnect
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_zero", "mode": "live", "fps": 20.0, "max_seconds": 5.0},
            "generation": gen,
            "epoch_id": ep,
            "request_id": 5,
        }),
    )
    .await;
    let ack_e = next_of(&mut ws, "command_ack").await;
    let aid_e = ack_e["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid_e && p.steps >= 1))
    })
    .await;
    let _ = sup.trigger_e_stop_checked().await.unwrap();
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| s.obs.policy.as_ref().is_some_and(|p| p.action_id == aid_e && !p.active))
    })
    .await;
    drop(ws);
    let seq_end = sup.hub().published_seq() + 3;
    wait_until(Duration::from_secs(1), || sup.hub().published_seq() >= seq_end).await;

    let rel_allocs_after = handle.stats().release_allocs.snapshot();
    let wake_allocs_after = handle.stats().wake_allocs.snapshot();
    let rel_delta = armd::diagnostics::alloc::AllocCounts {
        alloc: rel_allocs_after.alloc.saturating_sub(rel_allocs_before.alloc),
        alloc_zeroed: rel_allocs_after
            .alloc_zeroed
            .saturating_sub(rel_allocs_before.alloc_zeroed),
        realloc: rel_allocs_after
            .realloc
            .saturating_sub(rel_allocs_before.realloc),
        dealloc: rel_allocs_after
            .dealloc
            .saturating_sub(rel_allocs_before.dealloc),
    };
    let wake_delta = armd::diagnostics::alloc::AllocCounts {
        alloc: wake_allocs_after.alloc.saturating_sub(wake_allocs_before.alloc),
        alloc_zeroed: wake_allocs_after
            .alloc_zeroed
            .saturating_sub(wake_allocs_before.alloc_zeroed),
        realloc: wake_allocs_after
            .realloc
            .saturating_sub(wake_allocs_before.realloc),
        dealloc: wake_allocs_after
            .dealloc
            .saturating_sub(wake_allocs_before.dealloc),
    };
    assert_eq!(
        rel_delta.total(),
        0,
        "armd-control whole releases must perform ZERO heap alloc/realloc/free across policy lifecycle: {rel_delta:?}"
    );
    assert_eq!(
        wake_delta.total(),
        0,
        "armd-control sub-release wakes must perform ZERO heap alloc/realloc/free: {wake_delta:?}"
    );
    assert_eq!(
        sup.inner().control_thread_attempts(),
        0,
        "armd-control must perform ZERO SupervisorLock attempts"
    );

    drop(_detached_writer);
    handle.stop_and_join();
}

// ============================================================================
// 7. Independent-review regression coverage (Blocker 1 + Major 4 end-to-end):
//    - Stopping a supervised live run records `passed=false / STOPPED` (never
//      synthesizes a false pass) and blocks `production_release` (`QUALIFICATION_REQUIRED`)
//    - Stopping during a delayed policy load cancels promptly and frees backend permits
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn y7_review_regressions_qualification_stop_and_load_cancel() {
    ensure_tracing_subscriber();
    let dir = tempdir().unwrap();
    let ledger_path = dir.path().join("qual_y7.jsonl");
    let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
    let cfg = ArmConfig {
        lease_timeout_ms: 10_000,
        ..ArmConfig::rebot_dm()
    };
    let (sup, _bus) = make_fakebus_supervisor(cfg, false);
    {
        let mut inner = sup.inner().write().await;
        inner.policy_ledger_path = Some(ledger_path.clone());
    }
    let auth = OperatorAuth::enforced("1234", 600);
    sup.set_operator_auth_enforced(true).await;

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;
    let addr = serve(sup.clone(), sandbox.clone(), auth).await;

    let client = reqwest::Client::new();
    let unlock: Value = client
        .post(format!("http://{addr}/api/v1/auth/unlock"))
        .json(&json!({"pin": "1234"}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let op_token = unlock["token"].as_str().expect("operator token").to_string();

    let mut ws_req = tokio_tungstenite::tungstenite::client::IntoClientRequest::into_client_request(
        format!("ws://{addr}/api/v1/ws"),
    )
    .unwrap();
    ws_req.headers_mut().insert(
        "Authorization",
        format!("Bearer {op_token}").parse().unwrap(),
    );
    let (mut ws, _) = connect_async(ws_req).await.unwrap();
    let g = acquire(&mut ws, "y7-client", false, 1).await;
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    arm_via_ws(&mut ws, g, ep, 1).await;

    let (scene_id, tool_id) = sandbox.active_scene_and_tool().await;
    let dig = write_dm_rmlp_pack(
        dir.path(),
        "p_y7",
        dm_bias_from_home(0.03, 0.0),
        json!({}),
    );
    let gate_sup = make_release_gate_json(
        &dig,
        "supervised_first_run",
        20,
        0.25,
        &scene_id,
        &tool_id,
        EMPTY_CALIBRATION_DIGEST,
    );
    let gate_prod = make_release_gate_json(
        &dig,
        "production_release",
        20,
        0.25,
        &scene_id,
        &tool_id,
        EMPTY_CALIBRATION_DIGEST,
    );

    // Part A (Blocker 1): Start a SupervisedFirstRun live policy, stop it mid-run, and verify:
    //  1. Ledger records `passed == false` with `stop_reason == "STOPPED"` (never optimistic pass).
    //  2. Subsequent `production_release` start is refused with `QUALIFICATION_REQUIRED`.
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_y7",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 5.0,
                "i_am_at_the_arm": true,
                "release_gate": gate_sup
            },
            "generation": g,
            "epoch_id": ep,
            "request_id": 10,
        }),
    )
    .await;
    let ack = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack["type"], "command_ack", "y7 supervised start failed: {ack}");
    let aid = ack["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.action_id == aid && p.active && p.steps >= 1)
        })
    })
    .await;

    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/stop",
            "body": {},
            "generation": g,
            "epoch_id": ep,
            "request_id": 11,
        }),
    )
    .await;
    let stop_ack = next_of(&mut ws, "command_ack").await;
    assert_eq!(stop_ack["stopped"], true, "{stop_ack}");

    wait_until(Duration::from_secs(3), || {
        ledger_path.exists()
            && fs::read_to_string(&ledger_path)
                .map(|s| s.contains(&format!("\"action_id\":{aid}")))
                .unwrap_or(false)
    })
    .await;
    let recs = armd::policy_runtime::qualification::load_records(&ledger_path).unwrap();
    let rec = recs
        .iter()
        .find(|r| r.action_id == aid)
        .expect("stopped supervised run ledger record");
    assert!(
        !rec.passed,
        "stopped supervised run must record passed=false: {rec:?}"
    );
    assert_eq!(
        rec.stop_reason, "STOPPED",
        "stopped supervised run must preserve immutable owner stop_reason: {rec:?}"
    );

    // ProductionRelease MUST be refused `QUALIFICATION_REQUIRED`!
    tokio::time::sleep(Duration::from_millis(120)).await;
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_y7",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 0.5,
                "i_am_at_the_arm": true,
                "release_gate": gate_prod
            },
            "generation": g,
            "epoch_id": ep,
            "request_id": 12,
        }),
    )
    .await;
    let prod_rej = next_of(&mut ws, "command_reject").await;
    assert_eq!(
        prod_rej["code"], "QUALIFICATION_REQUIRED",
        "production_release after stopped supervised run must fail closed: {prod_rej}"
    );

    // Part B (Major 4): Stop cancels an in-flight delayed blocking policy load promptly and
    // releases its backend permit so a subsequent start succeeds cleanly.
    sandbox.set_policy_load_delay_ms(600);
    let t0 = Instant::now();
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_y7",
                "mode": "shadow",
                "fps": 20.0,
                "max_seconds": 0.5
            },
            "generation": g,
            "epoch_id": ep,
            "request_id": 13,
        }),
    )
    .await;
    tokio::time::sleep(Duration::from_millis(30)).await;
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/stop",
            "body": {},
            "generation": g,
            "epoch_id": ep,
            "request_id": 14,
        }),
    )
    .await;
    let mut got_load_reject = false;
    let mut got_stop_ack = false;
    while !(got_load_reject && got_stop_ack) {
        let msg = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
        if msg["request_id"] == 13 {
            assert_eq!(msg["type"], "command_reject", "cancelled load must reject: {msg}");
            assert_eq!(msg["code"], "STOPPED", "cancelled load must return STOPPED: {msg}");
            got_load_reject = true;
        } else if msg["request_id"] == 14 {
            assert_eq!(msg["type"], "command_ack", "policy/stop must ack: {msg}");
            got_stop_ack = true;
        }
    }
    let elapsed = t0.elapsed();
    assert!(
        elapsed < Duration::from_millis(400),
        "stopping a 600ms delayed load must cancel promptly (took {elapsed:?})"
    );

    // Permit freed -> immediate subsequent Shadow start succeeds!
    sandbox.set_policy_load_delay_ms(0);
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_y7",
                "mode": "shadow",
                "fps": 20.0,
                "max_seconds": 0.25
            },
            "generation": g,
            "epoch_id": ep,
            "request_id": 15,
        }),
    )
    .await;
    let ack_after = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(
        ack_after["type"], "command_ack",
        "start after cancelled load must succeed once permit is released: {ack_after}"
    );
    let aid_after = ack_after["action_id"].as_u64().unwrap();
    wait_until(Duration::from_secs(2), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.action_id == aid_after && !p.active)
        })
    })
    .await;

    handle.stop_and_join();
}

// ============================================================================
// 8. Action chunking on OWNER_EXECUTOR:
//    - Open-loop horizon > 1000 ms refused at WS policy/start (`INVALID_POLICY`)
//    - Chunked RMLP (`chunk_size=4, replan_every=2, temporal_ensemble_k=0.5`) runs
//      Live on FakeBus with ZERO RT alloc/realloc/free, ZERO SupervisorLock attempts,
//      verified CAN TX motion, and J7 speed cap preserved
// ============================================================================

fn write_dm_chunked_rmlp_pack(
    sandbox_root: &Path,
    policy_id: &str,
    chunk_biases: &[[f32; 7]],
    extra_manifest: Value,
) -> String {
    let dir = sandbox_root.join("policies").join(policy_id);
    fs::create_dir_all(&dir).unwrap();
    let joint_names = [
        "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "gripper",
    ];
    let chunk_size = chunk_biases.len();
    let out_dim = chunk_size * 7;
    let mut flat_bias = Vec::with_capacity(out_dim);
    for step in chunk_biases {
        flat_bias.extend_from_slice(step);
    }
    let layers = vec![MlpLayerSpec::new(
        7,
        out_dim,
        Activation::None,
        vec![0.0; 7 * out_dim],
        flat_bias,
    )];
    let rmlp = encode_rmlp_bytes(&layers).unwrap();
    let mut manifest = json!({
        "format": "rebot-onnx-policy/v1",
        "name": policy_id,
        "unit_mode": "rad",
        "action_dim": 7,
        "action_space": "joint_positions",
        "joint_names": joint_names,
        "model_file": "model.rmlp",
        "outputs": {
            "action": {
                "name": "action",
                "shape": [1, out_dim]
            }
        }
    });
    if let (Some(m), Some(e)) = (manifest.as_object_mut(), extra_manifest.as_object()) {
        for (k, v) in e {
            m.insert(k.clone(), v.clone());
        }
    }
    let pj = serde_json::to_vec_pretty(&manifest).unwrap();
    fs::write(dir.join("policy.json"), &pj).unwrap();
    fs::write(dir.join("model.rmlp"), &rmlp).unwrap();
    compute_release_digest(&pj, &rmlp, "model.rmlp")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn y8_executor_action_chunking_horizon_live_tx_and_zero_alloc_proof() {
    ensure_tracing_subscriber();
    let dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
    let cfg = ArmConfig {
        lease_timeout_ms: 10_000,
        ..ArmConfig::rebot_dm()
    };
    let (sup, bus) = make_fakebus_supervisor(cfg, true);
    sup.set_operator_auth_enforced(false).await;

    let mut exec_cfg = ExecutorConfig::for_tests(Duration::from_millis(10));
    exec_cfg.alloc_timing = true;
    let handle = sup.start_executor(exec_cfg).await.unwrap();
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

    let addr = serve(sup.clone(), sandbox.clone(), OperatorAuth::disabled()).await;

    // Hold detached legacy SupervisorLock write guard across the entire chunked policy lifecycle!
    let _detached_writer = sup.inner().write().await;

    let mut ws = connect_ws(addr).await;
    let gen = acquire(&mut ws, "y8-chunk", false, 1).await;
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    arm_via_ws(&mut ws, gen, ep, 1).await;

    let settle_seq = sup.hub().published_seq() + 4;
    wait_until(Duration::from_secs(1), || sup.hub().published_seq() >= settle_seq).await;
    let cur = sup.hub().latest().unwrap().obs.commanded_positions.clone();

    // (a) Open-loop horizon > 1000 ms (replan_every=24 at 20 fps -> 1200 ms) MUST be refused
    //     at WS `/api/v1/action/policy/start` on OWNER_EXECUTOR with 422 `INVALID_POLICY`.
    let mut base_q = [0.0f32; 7];
    base_q.copy_from_slice(&cur);
    let over_horizon_biases = vec![base_q; 24];
    write_dm_chunked_rmlp_pack(
        dir.path(),
        "p_chunk_over_horizon",
        &over_horizon_biases,
        json!({
            "chunking": {
                "chunk_size": 24,
                "replan_every": 24
            }
        }),
    );
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_chunk_over_horizon",
                "mode": "shadow",
                "fps": 20.0,
                "max_seconds": 0.5
            },
            "generation": gen,
            "epoch_id": ep,
            "request_id": 2,
        }),
    )
    .await;
    let rej_h = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(rej_h["type"], "command_reject", "horizon > 1000 ms must be rejected: {rej_h}");
    assert_eq!(rej_h["status"], 422, "{rej_h}");
    assert_eq!(rej_h["code"], "INVALID_POLICY", "{rej_h}");

    // (b) Live chunked RMLP (`chunk_size=4, replan_every=2, temporal_ensemble_k=0.5`) with
    //     valid supervised release gate: proves CAN TX advances J1/J7 under zero-alloc RT.
    let mut step0 = base_q;
    let mut step1 = base_q;
    let mut step2 = base_q;
    let mut step3 = base_q;
    // Distinct per-slot targets: slot 0 only moves +0.01 rad so exceeding +0.04 rad on CAN TX
    // proves cached / ensembled later slots (not repeated slot 0) reached the motor bus.
    step0[0] += 0.01;
    step1[0] += 0.06;
    step2[0] += 0.10;
    step3[0] += 0.13;
    step0[6] = (base_q[6] + 0.06).min(0.0);
    step1[6] = (base_q[6] + 0.08).min(0.0);
    step2[6] = (base_q[6] + 0.10).min(0.0);
    step3[6] = (base_q[6] + 0.10).min(0.0);

    let dig = write_dm_chunked_rmlp_pack(
        dir.path(),
        "p_chunk_live",
        &[step0, step1, step2, step3],
        json!({
            "chunking": {
                "chunk_size": 4,
                "replan_every": 2,
                "temporal_ensemble_k": 0.5
            }
        }),
    );
    let (scene_id, tool_id) = sandbox.active_scene_and_tool().await;
    let gate = make_release_gate_json(
        &dig,
        "supervised_first_run",
        20,
        0.25,
        &scene_id,
        &tool_id,
        EMPTY_CALIBRATION_DIGEST,
    );

    // Baseline RT alloc counters after warmup releases.
    let base_rel = handle.stats().completed_releases.load(std::sync::atomic::Ordering::Acquire) + 2;
    wait_until(Duration::from_secs(1), || {
        handle.stats().completed_releases.load(std::sync::atomic::Ordering::Acquire) >= base_rel
    })
    .await;
    let rel_allocs_before = handle.stats().release_allocs.snapshot();
    let wake_allocs_before = handle.stats().wake_allocs.snapshot();

    bus.clear_log();
    send(
        &mut ws,
        json!({
            "type": "command",
            "path": "/api/v1/action/policy/start",
            "body": {
                "policy_id": "p_chunk_live",
                "mode": "live",
                "fps": 20.0,
                "max_seconds": 0.35,
                "i_am_at_the_arm": true,
                "release_gate": gate
            },
            "generation": gen,
            "epoch_id": ep,
            "request_id": 3,
        }),
    )
    .await;
    let ack = next_of_any(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(ack["type"], "command_ack", "live chunked policy start failed: {ack}");
    let aid = ack["action_id"].as_u64().expect("chunked action_id");
    wait_until(Duration::from_secs(3), || {
        sup.hub().latest().is_some_and(|s| {
            s.obs
                .policy
                .as_ref()
                .is_some_and(|p| p.action_id == aid && !p.active)
        })
    })
    .await;
    let snap_done = sup.hub().latest().unwrap();
    let pol_done = snap_done.obs.policy.as_ref().unwrap();
    assert_eq!(pol_done.stop_reason.as_deref(), Some("MAX_SECONDS"), "{pol_done:?}");
    assert!(pol_done.steps >= 3, "expected >= 3 live chunked steps, got {}", pol_done.steps);

    let final_target = pol_done
        .last_shadow_target
        .as_ref()
        .expect("live chunked run must record committed target");
    assert!(
        final_target[0] > base_q[0] + 0.05,
        "chunked live policy must emit later/ensembled slots past slot 0 (+0.01): final_target[0]={}, base={}",
        final_target[0],
        base_q[0]
    );

    let max_j1_cmd = bus
        .tx_log()
        .iter()
        .filter(|f| f.id == 0x101 && f.data.len() >= 4)
        .map(decode_pos_f32)
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        max_j1_cmd > base_q[0] + 0.025,
        "chunked live policy on executor must advance J1 CAN TX past slot 0 (+0.01) into later/ensembled chunk slots (max_j1_cmd={max_j1_cmd}, base={})",
        base_q[0]
    );

    let j7_vel_raws: Vec<u16> = bus
        .tx_log()
        .iter()
        .filter(|f| f.id == 0x307 && f.data.len() >= 6)
        .map(decode_j7_pf_vel_raw)
        .collect();
    assert!(!j7_vel_raws.is_empty(), "chunked live policy must emit J7 PosForce frames");
    let max_j7_vel_raw = *j7_vel_raws.iter().max().unwrap();
    assert!(
        max_j7_vel_raw <= 250,
        "J7 PosForce velocity raw must remain capped under release gate max_speed_scale=0.25 (got {max_j7_vel_raw})"
    );

    let rel_allocs_after = handle.stats().release_allocs.snapshot();
    let wake_allocs_after = handle.stats().wake_allocs.snapshot();
    let rel_delta = armd::diagnostics::alloc::AllocCounts {
        alloc: rel_allocs_after.alloc.saturating_sub(rel_allocs_before.alloc),
        alloc_zeroed: rel_allocs_after
            .alloc_zeroed
            .saturating_sub(rel_allocs_before.alloc_zeroed),
        realloc: rel_allocs_after
            .realloc
            .saturating_sub(rel_allocs_before.realloc),
        dealloc: rel_allocs_after
            .dealloc
            .saturating_sub(rel_allocs_before.dealloc),
    };
    let wake_delta = armd::diagnostics::alloc::AllocCounts {
        alloc: wake_allocs_after.alloc.saturating_sub(wake_allocs_before.alloc),
        alloc_zeroed: wake_allocs_after
            .alloc_zeroed
            .saturating_sub(wake_allocs_before.alloc_zeroed),
        realloc: wake_allocs_after
            .realloc
            .saturating_sub(wake_allocs_before.realloc),
        dealloc: wake_allocs_after
            .dealloc
            .saturating_sub(wake_allocs_before.dealloc),
    };
    assert_eq!(
        rel_delta.total(),
        0,
        "armd-control whole releases must perform ZERO heap alloc/realloc/free for chunked live policy: {rel_delta:?}"
    );
    assert_eq!(
        wake_delta.total(),
        0,
        "armd-control sub-release wakes must perform ZERO heap alloc/realloc/free for chunked live policy: {wake_delta:?}"
    );
    assert_eq!(
        sup.inner().control_thread_attempts(),
        0,
        "armd-control must perform ZERO SupervisorLock attempts during chunked live policy"
    );

    drop(_detached_writer);
    handle.stop_and_join();
}
