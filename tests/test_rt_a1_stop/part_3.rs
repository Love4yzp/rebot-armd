
// 18. Item 3 (Writer ordering):
//     (a) Heartbeat-triggered `lease_lost(G)` arriving on `ordinary_out_rx` before `lease_granted(G)`
//         goes through the same causal deferral so `lease_granted(G)` ALWAYS precedes `lease_lost(G)`.
//     (b) Action terminals go through the lossless ordinary control queue (never lost on broadcast lag),
//         and `RecvError::Lagged` resyncs telemetry from the supervisor hub.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn writer_ordering_heartbeat_loss_deferred_and_broadcast_lag_never_loses_terminals() {
    use futures_util::StreamExt;
    use tokio_tungstenite::tungstenite::Message;

    // (a) Heartbeat-triggered `lease_lost(G)` races ahead of `lease_granted(G)` into `ordinary_out_tx`:
    //     writer MUST defer `lease_lost(G)` until `lease_granted(G)` is written on the wire.
    {
        struct DelayReset;
        impl Drop for DelayReset {
            fn drop(&mut self) {
                armd::api::ws::TEST_LEASE_GRANTED_DELAY_MS.store(0, Ordering::Relaxed);
            }
        }
        let _reset = DelayReset;
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 5_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        let ep = sup.get_observation().await.epoch_id;

        // Delay enqueueing `lease_granted` AFTER `acquire_lease` releases the owner lock.
        armd::api::ws::TEST_LEASE_GRANTED_DELAY_MS.store(120, Ordering::Relaxed);
        send(&mut ws, json!({"type": "acquire_lease", "client_id": "hb_defer", "seq": 1})).await;
        // Wait until the owner lock recorded the lease (while `lease_granted` is still delayed).
        wait_until(Duration::from_secs(1), || {
            sup.inner().try_read().is_ok_and(|g| g.active_lease.as_ref().is_some_and(|l| l.label == "hb_defer"))
        }).await;
        let gen = {
            let mut inner = sup.inner().write().await;
            let lease = inner.active_lease.as_mut().unwrap();
            let g = lease.generation;
            // Expire the lease directly (no second connection / no revocation_rx!) so ONLY
            // `heartbeat_task` produces `lease_lost(g)` via `ordinary_out_tx`.
            lease.acquired_at = Instant::now() - Duration::from_secs(60);
            g
        };
        send(&mut ws, json!({"type": "heartbeat", "generation": gen, "epoch_id": ep})).await;

        let m1 = next_of(&mut ws, &["lease_granted", "lease_lost"]).await;
        let m2 = next_of(&mut ws, &["lease_granted", "lease_lost"]).await;
        assert_eq!(
            (m1["type"].as_str(), m1["generation"].as_u64()),
            (Some("lease_granted"), Some(gen)),
            "lease_granted MUST precede heartbeat lease_lost: m1={m1}, m2={m2}"
        );
        assert_eq!(
            (m2["type"].as_str(), m2["generation"].as_u64()),
            (Some("lease_lost"), Some(gen)),
            "deferred heartbeat lease_lost MUST follow lease_granted: m1={m1}, m2={m2}"
        );
    }

    // (b) Broadcast lag (>128 telemetry frames dropped while writer paused): ALL action terminals
    //     arrive intact via `ordinary_out_rx`, AND telemetry resyncs to latest hub state after lag.
    {
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
        let _guard = WriteHookGuard(conn.clone());
        let ep = sup.get_observation().await.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");

        // Independent broadcast probe subscribed before the flood so we prove broadcast truly lagged.
        let mut lag_probe = sup.subscribe_telemetry().unwrap();

        armd::api::ws::set_test_ws_write_paused(&conn, true);
        send(&mut ws, json!({"type": "auth", "seq": 42, "token": null})).await;
        wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn) >= 1).await;

        // Finish two distinct actions, then overwrite both slots with a running third action.
        let (id1, id2, id3) = {
            let mut inner = sup.inner().write().await;
            let id1 = inner.begin_action("lag_move_1", None);
            inner.finish_action(id1, "done", None, None, None, None, None);
            drop(inner);
            sup.tick(0.02).await;

            let mut inner = sup.inner().write().await;
            let id2 = inner.begin_action("lag_move_2", None);
            inner.finish_action(id2, "failed", Some("TEST_FAIL"), Some("boom".into()), None, None, None);
            drop(inner);
            sup.tick(0.02).await;

            let mut inner = sup.inner().write().await;
            let id3 = inner.begin_action("lag_move_3", None);
            drop(inner);
            sup.tick(0.02).await;
            (id1, id2, id3)
        };

        // Flood > 180 ticks so `telemetry_tx` (broadcast cap 128) overflows and drops earlier frames!
        let mut latest_ts = 0.0f64;
        for _ in 0..180 {
            let obs = sup.tick(0.02).await;
            latest_ts = obs.timestamp;
            // Yield periodically so the dispatcher forwards into the broadcast channel to overflow it.
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        // Confirm broadcast truly lagged for a receiver paused as long as `ws`.
        let mut saw_lag = false;
        while let Ok(res) = tokio::time::timeout(Duration::from_millis(50), lag_probe.recv()).await {
            if matches!(res, Err(tokio::sync::broadcast::error::RecvError::Lagged(_))) {
                saw_lag = true;
                break;
            }
        }
        assert!(saw_lag, "test setup must overflow broadcast channel to verify lag resilience");

        // Unpause writer: client MUST receive BOTH id1 (done) and id2 (failed) terminals via the
        // ordinary control queue AND a resynced latest telemetry observation (>= latest_ts).
        armd::api::ws::set_test_ws_write_paused(&conn, false);
        let mut saw_id1 = false;
        let mut saw_id2 = false;
        let mut saw_resynced = false;
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline && !(saw_id1 && saw_id2 && saw_resynced) {
            if let Ok(Some(Ok(Message::Text(txt)))) =
                tokio::time::timeout(Duration::from_millis(250), ws.next()).await
            {
                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&txt) {
                    for a in [v.get("action"), v.get("previous_action")].into_iter().flatten() {
                        if a["id"].as_u64() == Some(id1) && a["state"].as_str() == Some("done") {
                            saw_id1 = true;
                        }
                        if a["id"].as_u64() == Some(id2)
                            && a["state"].as_str() == Some("failed")
                            && a["code"].as_str() == Some("TEST_FAIL")
                        {
                            saw_id2 = true;
                        }
                    }
                    if v.get("type").is_none()
                        && v["timestamp"].as_f64().is_some_and(|ts| ts >= latest_ts - 1e-6)
                        && v["action"]["id"].as_u64() == Some(id3)
                    {
                        saw_resynced = true;
                    }
                }
            }
        }
        assert!(
            saw_id1 && saw_id2 && saw_resynced,
            "broadcast lag dropped terminal or missed resync: id1={saw_id1}, id2={saw_id2}, resync={saw_resynced} (latest_ts={latest_ts})"
        );
    }
}

// 19. Item 4 (Teardown): disconnecting during blocking `spawn_blocking` planning (Cartesian move_to,
//     replay, and policy load) cancels between steps and ignores any late result — nothing is
//     installed and no lease remains held.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn teardown_cancels_and_ignores_late_blocking_planners_with_no_install_or_lease() {
    struct BlockingPlanGuard(String);
    impl Drop for BlockingPlanGuard {
        fn drop(&mut self) {
            armd::api::ws::set_test_ws_blocking_plan_paused(&self.0, false);
        }
    }

    // (a) Disconnect mid-blocking Cartesian `move_to` planning (both linear and joint path modes),
    //     then release the blocking thread late after teardown: nothing installed, no lease held.
    for path_mode in ["linear", "joint"] {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }));
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
        }
        let addr = serve(sup.clone()).await;
        let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
        wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = armd::api::ws::test_ws_connection_id_for_supervisor(&sup).unwrap();
        let _guard = BlockingPlanGuard(conn.clone());
        let ep0 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

        armd::api::ws::set_test_ws_blocking_plan_paused(&conn, true);
        send(&mut ws, json!({
            "type": "command", "request_id": 9001, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/action/move_relative",
            "body": {"frame": "base", "d": [0.02, 0.0, 0.0], "path": path_mode}
        })).await;
        wait_until(Duration::from_secs(2), || {
            armd::api::ws::test_ws_blocking_plan_blocked_count(&conn) >= 1
        }).await;

        // Disconnect while the `spawn_blocking` planner is running.
        drop(ws);
        // Teardown must complete promptly without waiting on the blocked thread, and release the lease.
        wait_until(Duration::from_secs(2), || {
            !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn)
        }).await;
        wait_until(Duration::from_secs(2), || {
            sup.hub().latest().is_some_and(|s| s.owner.lease_generation == 0)
        }).await;
        let snap1 = sup.fresh_snapshot(None).await.unwrap();
        assert_eq!(snap1.owner.lease_generation, 0, "{path_mode}: lease must be released");
        assert!(snap1.obs.action.is_none(), "{path_mode}: action must not install");

        // Now let the late blocking thread wake and exit: STILL nothing installed, no lease held.
        armd::api::ws::set_test_ws_blocking_plan_paused(&conn, false);
        tokio::time::sleep(Duration::from_millis(80)).await;
        let snap2 = sup.fresh_snapshot(None).await.unwrap();
        assert_eq!(snap2.owner.lease_generation, 0, "{path_mode}: late planner must not hold lease");
        assert!(snap2.obs.action.is_none(), "{path_mode}: late planner must not install action");
        handle.stop_and_join();
    }

    // (b) Disconnect mid-blocking `replay` planning, then release late: nothing installed, no lease held.
    {
        use armd::recording::{EpisodeSidecar, RecordFrame};
        let dir = tempfile::tempdir().unwrap();
        let sup = Arc::new(ArmSupervisor::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }));
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            inner.episodes = armd::recording::EpisodeStore::new(Some(dir.path().to_path_buf()));
            let frames = vec![
                RecordFrame { timestamp: 0.0, observation_state: INSPECT.to_vec(), action: INSPECT.to_vec() },
                RecordFrame { timestamp: 0.1, observation_state: INSPECT.to_vec(), action: INSPECT.to_vec() },
            ];
            let sidecar = EpisodeSidecar {
                id: "td_ep".into(),
                dataset: "td".into(),
                task: "td".into(),
                source: "sdk".into(),
                sequence_id: None,
                repeat_index: None,
                outcome: "ok".into(),
                recorded_at: "2026-11-24T00:00:00Z".into(),
                duration_s: 0.1,
                frames: frames.len(),
                joint_names: inner.config.limits.iter().map(|l| l.name.clone()).collect(),
                units: "rad".into(),
                joint_zero: armd::recording::JointZeroStamp::of(&inner.joint_zero_offsets),
                profile_id: inner.config.profile_id.clone(),
                armd_version: "test".into(),
                fps_nominal: 10.0,
                truncated: false,
                stopped_by: None,
                arm_dof: Some(6),
                gripper_joint: Some(6),
                tool_id: Some(inner.config.active_tool.id.clone()),
                tool_config_digest: Some(inner.config.active_tool.config_digest.clone()),
                has_gripper_motion: Some(false),
                recovered: None,
                frames_dropped: None,
                first_state: Some(INSPECT.to_vec()),
                last_state: Some(INSPECT.to_vec()),
            };
            inner.episodes.write_episode(&sidecar, &frames, None).unwrap();
        }
        let addr = serve(sup.clone()).await;
        let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
        wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = armd::api::ws::test_ws_connection_id_for_supervisor(&sup).unwrap();
        let _guard = BlockingPlanGuard(conn.clone());
        let ep0 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

        armd::api::ws::set_test_ws_blocking_plan_paused(&conn, true);
        send(&mut ws, json!({
            "type": "command", "request_id": 9101, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/action/replay",
            "body": {"episode": "td_ep", "speed": 1.0, "gripper": false, "allow_stale": true}
        })).await;
        wait_until(Duration::from_secs(2), || {
            armd::api::ws::test_ws_blocking_plan_blocked_count(&conn) >= 1
        }).await;

        drop(ws);
        wait_until(Duration::from_secs(2), || {
            !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn)
        }).await;
        wait_until(Duration::from_secs(2), || {
            sup.hub().latest().is_some_and(|s| s.owner.lease_generation == 0)
        }).await;
        armd::api::ws::set_test_ws_blocking_plan_paused(&conn, false);
        tokio::time::sleep(Duration::from_millis(80)).await;
        let snap = sup.fresh_snapshot(None).await.unwrap();
        assert_eq!(snap.owner.lease_generation, 0, "replay teardown must release lease");
        assert!(snap.obs.action.is_none(), "late replay planner must not install action");
        handle.stop_and_join();
    }

    // (c) Disconnect mid-blocking `policy/start` load (slow delay): cancels early via cancel flag,
    //     clears `policy_loading`, installs no policy, and holds no lease.
    #[cfg(feature = "policy-runtime")]
    {
        use armd::api::create_router_with_sandbox;
        use armd::api::sandbox::SandboxState;
        use armd::policy_runtime::{encode_rmlp_bytes, Activation, MlpLayerSpec};

        let mut cfg = ArmConfig::default();
        cfg.lease_timeout_ms = 15_000;
        let jnames: Vec<&str> = cfg.limits.iter().map(|l| l.name.as_str()).collect();
        let dir = tempfile::tempdir().unwrap();
        let pack_dir = dir.path().join("policies").join("td_pol");
        std::fs::create_dir_all(&pack_dir).unwrap();
        let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
        std::fs::write(pack_dir.join("model.rmlp"), encode_rmlp_bytes(&layers).unwrap()).unwrap();
        std::fs::write(
            pack_dir.join("policy.json"),
            serde_json::to_vec(&json!({
                "format": "rebot-onnx-policy/v1",
                "id": "td_pol",
                "name": "td_pol",
                "unit_mode": "rad",
                "action_dim": 6,
                "action_space": "joint_positions",
                "joint_names": jnames,
                "inputs": {"state": {"shape": [1, 6], "joint_names": jnames}},
                "outputs": {"action": {"shape": [1, 6], "space": "joint_positions"}},
                "model_file": "model.rmlp"
            })).unwrap(),
        ).unwrap();

        let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
        sandbox.set_policy_load_delay_ms(800);
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let _exec = sup
            .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                Duration::from_millis(10),
            ))
            .await
            .unwrap();
        let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox);
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });

        let (mut ws, gen) = controller(addr).await;
        let ep = sup.get_observation().await.epoch_id;
        send(&mut ws, json!({
            "type": "command", "request_id": 9201, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "td_pol", "mode": "shadow"}
        })).await;
        tokio::time::sleep(Duration::from_millis(40)).await;

        let t_drop = Instant::now();
        drop(ws);
        wait_until(Duration::from_secs(2), || {
            sup.hub().latest().is_some_and(|s| s.owner.lease_generation == 0)
        }).await;
        assert!(t_drop.elapsed() < Duration::from_millis(600), "teardown must cancel policy load promptly");
        tokio::time::sleep(Duration::from_millis(120)).await;
        let obs = sup.get_observation().await;
        assert!(obs.policy.as_ref().is_none_or(|p| !p.active), "cancelled policy load must not install policy_run");
    }
}

// 20. Round-5 Item 3:
//     (a) Full Stop reply queue (>64 Stops with stalled writer) NEVER causes reader_task to exit:
//         reader keeps reading, coalesces Stops, latches an E-stop right behind them, and only
//         writer_task closes the connection after its bounded grace.
//     (b) Full auth reply queue (auth_task exits on auth_out_tx full) + another auth frame + E-stop:
//         reader STILL does not exit and latches the E-stop immediately.
//     (c) Lock-free reader E-stop registration: holding the ACK-drain `estop_reg` mutex does NOT
//         block the WS reader from latching `e_stop_latched` and incrementing `requested_estop_count`;
//         the executor applies E-stop while the mutex is still held, and releasing it delivers the
//         exact pinned `epoch_sync`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn full_stop_reply_queue_never_exits_reader_and_estop_registration_is_lock_free() {
    // (a) Flood >64 Stops while writer is stalled (filling the 64-slot stop_out_tx), then send E-stop.
    {
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
        let _guard = WriteHookGuard(conn.clone());
        let ep0 = sup.get_observation().await.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.get_observation().await.epoch_id;

        // Give writer a generous timeout so it stays stalled during the Stop flood, then closes cleanly.
        armd::api::ws::set_test_ws_write_timeout(&conn, Some(Duration::from_millis(600)));
        armd::api::ws::set_test_ws_write_paused(&conn, true);
        // Block writer on one ordinary frame.
        send(&mut ws, json!({"type": "command", "request_id": 1, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/home", "body": {}})).await;
        wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn) >= 1).await;

        // Send 75 Stops (exceeding URGENT_OUT_CAPACITY = 64; each distinct invalid epoch bypasses
        // coalescing so all 64 slots of stop_out_tx truly fill and the 65th+ hits Full).
        for k in 0..75u64 {
            send(&mut ws, json!({
                "type": "command", "request_id": 100 + k, "generation": gen, "epoch_id": ep + 1000 + k,
                "path": "/api/v1/motion/stop", "body": {}
            })).await;
        }
        // Also send 5 coalescing Stops behind the full queue, followed immediately by E-stop.
        for k in 0..5u64 {
            send(&mut ws, json!({
                "type": "command", "request_id": 200 + k, "generation": gen, "epoch_id": ep,
                "path": "/api/v1/motion/stop", "body": {}
            })).await;
        }
        send(&mut ws, json!({"type": "estop"})).await;

        // Reader MUST stay alive past the full Stop reply queue and latch the E-stop immediately!
        wait_until(Duration::from_millis(250), || sup.e_stop_latched.load(Ordering::SeqCst)).await;
        wait_until(Duration::from_millis(250), || {
            sup.inner().try_read().is_ok_and(|g| *g.safety.state() == SafetyState::EStop)
        }).await;
        // Connection must NOT have been closed prematurely by the reader while writer is within grace;
        // only writer_task closes after its bounded grace.
        assert!(
            armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn),
            "reader must not close connection on full Stop reply queue while writer is still within grace"
        );
        armd::api::ws::set_test_ws_write_paused(&conn, false);
        wait_until(Duration::from_secs(2), || {
            !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn)
        }).await;
    }

    // (b) Auth reply queue full (auth_task stops on auth_out_tx full) + extra auth + E-stop:
    //     reader does NOT exit and latches the E-stop immediately.
    {
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
        let _guard = WriteHookGuard(conn.clone());
        let ep = sup.get_observation().await.epoch_id;

        armd::api::ws::set_test_ws_write_timeout(&conn, Some(Duration::from_millis(600)));
        armd::api::ws::set_test_ws_write_paused(&conn, true);
        send(&mut ws, json!({"type": "command", "request_id": 1, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/home", "body": {}})).await;
        wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn) >= 1).await;

        for seq in 1..=40u64 {
            send(&mut ws, json!({"type": "auth", "seq": seq, "token": null})).await;
        }
        send(&mut ws, json!({"type": "estop"})).await;
        wait_until(Duration::from_millis(250), || sup.e_stop_latched.load(Ordering::SeqCst)).await;
        armd::api::ws::set_test_ws_write_paused(&conn, false);
        wait_until(Duration::from_secs(2), || {
            !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn)
        }).await;
    }

    // (c) Lock-free reader E-stop registration: holding `estop_reg` (the ACK-drain mutex) must NOT
    //     block the WS reader from latching `e_stop_latched` and incrementing `requested_estop_count`.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }));
        let addr = serve(sup.clone()).await;
        let (mut ws, gen) = controller(addr).await;
        let ep0 = sup.get_observation().await.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
        wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let ep_pre = sup.observation().await.unwrap().epoch_id;
        let req_before = sup.test_requested_estop_count();

        // Hold the ACK-drain mutex across WS E-stop intake AND executor application!
        let held = sup.test_lock_estop_registry();
        send(&mut ws, json!({"type": "estop"})).await;
        wait_until(Duration::from_millis(200), || {
            sup.e_stop_latched.load(Ordering::SeqCst)
                && sup.test_requested_estop_count() == req_before + 1
        }).await;
        // Executor applies E-stop on its next release even while `estop_reg` is still held!
        wait_until(Duration::from_millis(200), || {
            sup.hub().latest().is_some_and(|s| s.obs.safety_state == SafetyState::EStop && s.obs.epoch_id > ep_pre)
        }).await;
        let applied_epoch = sup.hub().latest().unwrap().obs.epoch_id;

        // Release `estop_reg`: off-reader `finish_e_stop_checked` drains the early ACK and replies
        // with the exact pinned epoch.
        drop(held);
        let reply = next_of(&mut ws, &["epoch_sync", "estop_reject"]).await;
        assert_eq!(
            (reply["type"].as_str(), reply["safety_state"].as_str(), reply["epoch_id"].as_u64()),
            (Some("epoch_sync"), Some("EStop"), Some(applied_epoch)),
            "early ACK after lock-free reader registration must resolve to exact pinned epoch: {reply}"
        );
        handle.stop_and_join();
    }
}

// 21. Round-5 Item 4:
//     On write timeout, the writer abandons the in-progress stalled write, then attempts queued
//     urgent E-stop replies and the fatal error frame (each with a short bounded budget) BEFORE
//     sending Close.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn write_timeout_abandons_stalled_write_and_attempts_queued_estop_replies_and_fatal_before_close() {
    use futures_util::StreamExt;
    use tokio_tungstenite::tungstenite::Message;

    // (a) Transient one-shot stall on an in-progress ordinary write + two queued E-stop replies:
    //     in-progress write times out and is abandoned -> queued E-stop replies arrive on the wire,
    //     followed by the fatal WRITE_TIMEOUT error frame, followed by Close.
    {
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
        let _guard = WriteHookGuard(conn.clone());
        let ep0 = sup.get_observation().await.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.get_observation().await.epoch_id;

        armd::api::ws::enable_test_ws_write_trace(&conn);
        armd::api::ws::set_test_ws_write_timeout(&conn, Some(Duration::from_millis(160)));
        armd::api::ws::set_test_ws_write_stall_once(&conn, true);

        // Trigger one ordinary frame so writer blocks inside `write_ws_frame`.
        send(&mut ws, json!({"type": "command", "request_id": 1, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/home", "body": {}})).await;
        wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn) >= 1).await;

        // While the in-progress ordinary write is stalled, queue two E-stops so their replies sit in `estop_out_rx`.
        send(&mut ws, json!({"type": "estop"})).await;
        send(&mut ws, json!({"type": "e_stop"})).await;
        wait_until(Duration::from_millis(100), || {
            sup.inner().try_read().is_ok_and(|g| *g.safety.state() == SafetyState::EStop)
        }).await;

        // Collect all wire frames until Close.
        let mut wire_events: Vec<String> = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            match tokio::time::timeout(Duration::from_millis(400), ws.next()).await {
                Ok(Some(Ok(Message::Text(txt)))) => {
                    if let Ok(v) = serde_json::from_str::<serde_json::Value>(&txt) {
                        if let Some(ty) = v.get("type").and_then(|t| t.as_str()) {
                            let tag = if ty == "error" {
                                format!("error:{}", v["code"].as_str().unwrap_or(""))
                            } else if ty == "epoch_sync" {
                                format!("epoch_sync:{}", v["safety_state"].as_str().unwrap_or(""))
                            } else {
                                ty.to_string()
                            };
                            wire_events.push(tag);
                        }
                    }
                }
                Ok(Some(Ok(Message::Close(cf)))) => {
                    wire_events.push(format!("close:{}", cf.map(|f| f.reason.to_string()).unwrap_or_default()));
                    break;
                }
                _ => break,
            }
        }
        let estop_count = wire_events.iter().filter(|e| *e == "epoch_sync:EStop").count();
        let last_estop = wire_events.iter().rposition(|e| e == "epoch_sync:EStop").expect("queued E-stop replies must arrive on wire");
        let fatal_idx = wire_events.iter().position(|e| e == "error:WRITE_TIMEOUT").expect("fatal WRITE_TIMEOUT frame must arrive on wire");
        let close_idx = wire_events.iter().position(|e| e.starts_with("close:")).expect("Close frame must arrive on wire");
        assert!(estop_count >= 2, "expected both queued E-stop replies on wire, got {wire_events:?}");
        assert!(last_estop < fatal_idx && fatal_idx < close_idx, "must deliver queued E-stop replies -> fatal error -> Close, got {wire_events:?}");

        let trace = armd::api::ws::take_test_ws_write_trace(&conn);
        let t_estop = trace.iter().rposition(|e| e == "text:epoch_sync").expect("epoch_sync traced");
        let t_err = trace.iter().position(|e| e == "text:error").expect("error traced");
        let t_close = trace.iter().position(|e| e.starts_with("close:")).expect("close traced");
        assert!(t_estop < t_err && t_err < t_close, "attempt order must be epoch_sync -> error -> close: {trace:?}");
    }

    // (b) Permanently stalled socket: in-progress write times out and is abandoned -> queued E-stop
    //     replies AND fatal frame are STILL attempted (each bounded) BEFORE CloseFrame(ESTOP_LATCHED).
    {
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
        let _guard = WriteHookGuard(conn.clone());
        let ep = sup.get_observation().await.epoch_id;

        armd::api::ws::enable_test_ws_write_trace(&conn);
        armd::api::ws::set_test_ws_write_timeout(&conn, Some(Duration::from_millis(120)));
        armd::api::ws::set_test_ws_write_paused(&conn, true);

        send(&mut ws, json!({"type": "command", "request_id": 1, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/home", "body": {}})).await;
        wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn) >= 1).await;

        send(&mut ws, json!({"type": "estop"})).await;
        wait_until(Duration::from_millis(80), || {
            sup.inner().try_read().is_ok_and(|g| *g.safety.state() == SafetyState::EStop)
        }).await;

        let mut close_reason = None;
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            match tokio::time::timeout(Duration::from_millis(400), ws.next()).await {
                Ok(Some(Ok(Message::Close(Some(cf))))) => {
                    close_reason = Some(cf.reason.to_string());
                    break;
                }
                Ok(Some(Ok(_))) => {}
                _ => break,
            }
        }
        let reason = close_reason.expect("client must receive CloseFrame even when writes remain stalled");
        assert!(reason.contains("ESTOP_LATCHED"), "CloseFrame must report ESTOP_LATCHED, got {reason:?}");
        wait_until(Duration::from_secs(1), || {
            !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn)
        }).await;

        let trace = armd::api::ws::take_test_ws_write_trace(&conn);
        let t_estop = trace.iter().position(|e| e == "text:epoch_sync").expect("queued E-stop reply must be attempted before Close");
        let t_err = trace.iter().position(|e| e == "text:error").expect("fatal error frame must be attempted before Close");
        let t_close = trace.iter().position(|e| e.starts_with("close:ESTOP_LATCHED")).expect("ESTOP_LATCHED Close must be attempted");
        assert!(t_estop < t_err && t_err < t_close, "permanent stall must attempt E-stop -> error -> Close(ESTOP_LATCHED): {trace:?}");
    }
}

// 22. Round-5 Item 5 (Teardown cannot leave motion):
//     (a) Owner-lock connection-closed flag refuses both new `check_admission` and any pre-created
//         stale `Admitted` token from a closed connection (`jog_action`, `enable_torque`,
//         `begin_policy_run`), leaving zero motion or policy installed.
//     (b) Policy start resuming after its deployment lookup (`active_scene_and_tool().await`)
//         once teardown began cannot install a policy run or leave motion behind.
//     (c) Acquire path hitting closing while this connection holds an active lease with running
//         motion stops that lease's motion first before releasing it (no unowned motion left).
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn teardown_closes_connection_under_owner_lock_and_acquire_release_stops_motion() {
    use armd::api::rest::ApiError;
    use armd::AdmissionStamp;

    // (a) Owner-lock connection-closed flag refuses `AdmissionStamp` from a closed connection
    //     (and `Admitted<'g>` itself cannot outlive the owner lock guard or span `mark_connection_closed`).
    {
        let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() });
        let gen = inner.acquire_lease("connection:42").unwrap();
        let s0 = AdmissionStamp { connection_id: 42, ..inner.current_admission_stamp() };
        let a_en = inner.check_admission(s0).unwrap();
        SupervisorInner::enable_torque(a_en).unwrap();
        let ep = inner.safety.epoch_id();
        let stamp_conn42 = AdmissionStamp {
            stop_gen: inner.current_stop_gen(),
            estop_epoch: ep,
            lease_gen: gen,
            connection_id: 42,
            request_id: armd::supervisor::next_admission_request_id(),
        };
        let stamp_conn42_second = AdmissionStamp {
            request_id: armd::supervisor::next_admission_request_id(),
            ..stamp_conn42
        };

        // Teardown marks connection 42 closed under the owner lock (and also exercise coalescing).
        inner.mark_connection_closed(41);
        inner.mark_connection_closed(43);
        inner.mark_connection_closed(42);
        assert!(inner.is_connection_closed(41) && inner.is_connection_closed(42) && inner.is_connection_closed(43));
        assert!(!inner.is_connection_closed(40) && !inner.is_connection_closed(44) && !inner.is_connection_closed(0));

        // Even while lease/epoch/stop_gen still match, `check_admission` and `preflight_admission`
        // for connection 42 MUST be refused with LEASE_LOST and leave zero motion installed.
        let err_pre = inner.preflight_admission(stamp_conn42).unwrap_err();
        assert_eq!(ApiError::from(ArmError::from(err_pre)).code.as_deref(), Some("LEASE_LOST"));
        let err_check = inner.check_admission(stamp_conn42).unwrap_err();
        assert_eq!(ApiError::from(ArmError::from(err_check)).code.as_deref(), Some("LEASE_LOST"));
        let err_jog = inner
            .check_admission(stamp_conn42_second)
            .map_err(ArmError::from)
            .and_then(|adm| SupervisorInner::jog_action(adm, INSPECT.to_vec(), Some(1.0), Some(ep), "closed_jog"))
            .unwrap_err();
        assert_eq!(ApiError::from(err_jog).code.as_deref(), Some("LEASE_LOST"));
        assert!(inner.active_trajectory.is_none());
        #[cfg(feature = "policy-runtime")]
        {
            let stamp_pol = AdmissionStamp {
                request_id: armd::supervisor::next_admission_request_id(),
                ..stamp_conn42
            };
            let err_pol = inner
                .check_admission(stamp_pol)
                .map_err(ArmError::from)
                .and_then(|adm| SupervisorInner::begin_policy_run(adm, armd::policy_runtime::PolicyRunStart {
                    epoch_id: ep,
                    connection_id: "connection:42".into(),
                    lease_generation: gen,
                    policy_id: "closed_pol".into(),
                    artifact_digest: "sha256:0000".into(),
                    backend: "mlp".into(),
                    mode: armd::policy_runtime::PolicyMode::Shadow,
                    sim_only: false,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: false,
                    verified_release_gate: None,
                }))
                .unwrap_err();
            assert_eq!(ApiError::from(err_pol).code.as_deref(), Some("LEASE_LOST"));
            assert!(inner.policy_run.is_none());
        }
    }

    // (b) WS policy/start resuming right after deployment lookup / before install lock once teardown
    //     began must be refused under the owner lock and leave no policy_run, trajectory, or lease.
    #[cfg(feature = "policy-runtime")]
    {
        use armd::api::create_router_with_sandbox;
        use armd::api::sandbox::SandboxState;
        use armd::policy_runtime::{encode_rmlp_bytes, Activation, MlpLayerSpec};

        let mut cfg = ArmConfig::default();
        cfg.lease_timeout_ms = 15_000;
        let jnames: Vec<&str> = cfg.limits.iter().map(|l| l.name.as_str()).collect();
        let dir = tempfile::tempdir().unwrap();
        let pack_dir = dir.path().join("policies").join("td_deploy_pol");
        std::fs::create_dir_all(&pack_dir).unwrap();
        let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
        std::fs::write(pack_dir.join("model.rmlp"), encode_rmlp_bytes(&layers).unwrap()).unwrap();
        std::fs::write(
            pack_dir.join("policy.json"),
            serde_json::to_vec(&json!({
                "format": "rebot-onnx-policy/v1",
                "id": "td_deploy_pol",
                "name": "td_deploy_pol",
                "unit_mode": "rad",
                "action_dim": 6,
                "action_space": "joint_positions",
                "joint_names": jnames,
                "inputs": {"state": {"shape": [1, 6], "joint_names": jnames}},
                "outputs": {"action": {"shape": [1, 6], "space": "joint_positions"}},
                "model_file": "model.rmlp"
            })).unwrap(),
        ).unwrap();

        let sandbox = Arc::new(SandboxState::new(dir.path().to_path_buf()));
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox);
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });

        let exec = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        wait_until(Duration::from_secs(1), || exec.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = armd::api::ws::test_ws_connection_id_for_supervisor(&sup).unwrap();
        let _worker_guard = WorkerLockHookGuard(conn.clone());
        let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

        // Arm the executor policy/start install-boundary pause hook (`src/api/ws/policy.rs:630-635`,
        // immediately before `ws_closed_c.load`) and confirm the worker reaches it before disconnect.
        armd::api::ws::set_test_ws_worker_before_lock_paused(&conn, true);
        send(&mut ws, json!({
            "type": "command", "request_id": 9301, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "td_deploy_pol", "mode": "shadow"}
        })).await;
        wait_until(Duration::from_secs(2), || {
            armd::api::ws::test_ws_worker_before_lock_blocked_count(&conn) >= 1
        }).await;

        // Disconnect while the policy task is paused right before the closed check / install,
        // wait deterministically for teardown to fence/release the lease, then unpause it.
        drop(ws);
        wait_until(Duration::from_secs(2), || {
            sup.hub().latest().is_some_and(|s| s.owner.lease_generation == 0)
        }).await;
        assert!(
            armd::api::ws::test_ws_worker_before_lock_blocked_count(&conn) >= 1,
            "policy worker must still be paused at the install boundary before unpausing"
        );
        armd::api::ws::set_test_ws_worker_before_lock_paused(&conn, false);
        wait_until(Duration::from_secs(2), || {
            !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn)
                && armd::api::ws::test_ws_worker_before_lock_blocked_count(&conn) == 0
        }).await;
        let snap = sup.fresh_snapshot(None).await.unwrap();
        assert_eq!(snap.owner.lease_generation, 0, "teardown must release lease");
        assert!(
            snap.obs.policy.as_ref().is_none_or(|p| !p.active),
            "resuming policy/start after teardown must NOT install"
        );
        // Verify live on the executor that neither a policy run nor a load reservation remains:
        // `/api/v1/action/policy/stop` reports `stopped: true` if either `policy_run` or
        // `policy_loading` is still set.
        {
            let (mut ws_check, gen_check) = controller(addr).await;
            let ep_check = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
            let stop_ack = rpc(&mut ws_check, gen_check, ep_check, "/api/v1/action/policy/stop", json!({})).await;
            assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
            assert_eq!(stop_ack["stopped"], false, "policy_run and policy_loading must both be clear on executor: {stop_ack}");
            drop(ws_check);
            wait_until(Duration::from_secs(2), || {
                sup.hub().latest().is_some_and(|s| s.owner.lease_generation == 0)
            }).await;
        }
        // Hand ownership back from the executor to inspect the live `SupervisorInner` directly.
        sup.handback_to_legacy(Duration::from_secs(2)).await.unwrap();
        assert_eq!(sup.owner_mode(), armd::supervisor::OWNER_LEGACY, "handback must restore real SupervisorInner");
        let inner = sup.inner().read().await;
        assert!(inner.active_lease.is_none(), "teardown must release lease");
        assert!(inner.policy_run.is_none(), "resuming policy/start after teardown must NOT install");
        assert!(!inner.policy_loading, "policy_loading must be cleared");
        drop(inner);
        drop(exec);
    }

    // (c) Acquire path releasing an existing lease during closing MUST stop that lease's motion first.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }));
        let addr = serve(sup.clone()).await;
        let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
        wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let (mut ws, gen) = controller(addr).await;
        let conn = armd::api::ws::test_ws_connection_id_for_supervisor(&sup).unwrap();
        let _worker_guard = WorkerLockHookGuard(conn.clone());
        let ep0 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep1 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        assert_eq!(
            rpc(&mut ws, gen, ep1, "/api/v1/motion/jog", json!({"target_positions": [0.4, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "duration_secs": 3.0})).await["type"],
            "command_ack"
        );
        assert!(sup.fresh_snapshot(None).await.unwrap().obs.action.as_ref().is_some_and(|a| a.is_running()), "motion must be active before acquire-during-close");

        // Pause worker right before owner call on a second `acquire_lease`, then close the socket
        // (setting `connection_closing = true` while worker waits to enter the acquire branch).
        armd::api::ws::set_test_ws_worker_before_lock_paused(&conn, true);
        send(&mut ws, json!({"type": "acquire_lease", "client_id": "test_controller", "seq": 99})).await;
        wait_until(Duration::from_secs(2), || {
            armd::api::ws::test_ws_worker_before_lock_blocked_count(&conn) >= 1
        }).await;
        drop(ws);
        tokio::time::sleep(Duration::from_millis(15)).await;
        armd::api::ws::set_test_ws_worker_before_lock_paused(&conn, false);
        wait_until(Duration::from_secs(2), || {
            !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn)
        }).await;
        wait_until(Duration::from_secs(2), || {
            sup.hub().latest().is_some_and(|s| s.owner.lease_generation == 0)
        }).await;
        let snap = sup.fresh_snapshot(None).await.unwrap();
        assert_eq!(snap.owner.lease_generation, 0, "lease must be released");
        assert!(snap.obs.action.as_ref().is_none_or(|a| !a.is_running()), "acquire-during-closing releasing existing lease must stop motion first");
        handle.stop_and_join();

        // Direct unit check on `release_lease_and_stop` / `release_lease_for_connection_and_stop`:
        let mut direct = SupervisorInner::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() });
        let g = direct.acquire_lease("connection:99").unwrap();
        let a1 = direct.check_admission(direct.current_admission_stamp()).unwrap();
        SupervisorInner::enable_torque(a1).unwrap();
        let ep_d = direct.safety.epoch_id();
        let a2 = direct.check_admission(direct.current_admission_stamp()).unwrap();
        SupervisorInner::jog_action(a2, vec![0.4, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], Some(2.0), Some(ep_d), "direct_jog").unwrap();
        assert!(direct.active_trajectory.is_some());
        assert!(direct.release_lease_for_connection_and_stop("connection:99"));
        assert!(direct.active_lease.is_none());
        assert!(direct.active_trajectory.is_none(), "release_lease_for_connection_and_stop must stop motion");

        let g2 = direct.acquire_lease("connection:100").unwrap();
        assert!(g2 > g);
        let a3 = direct.check_admission(direct.current_admission_stamp()).unwrap();
        SupervisorInner::jog_action(a3, vec![0.4, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], Some(2.0), Some(ep_d), "direct_jog2").unwrap();
        assert!(direct.active_trajectory.is_some());
        assert!(direct.release_lease_and_stop("connection:100", g2));
        assert!(direct.active_lease.is_none());
        assert!(direct.active_trajectory.is_none(), "release_lease_and_stop must stop motion");
    }
}

// 23. Round-5 Item 6 (Per-connection bounded FIFO of finished actions):
//     (a) Repeated rapid starts overwriting `previous_action` 19 times while dispatcher is paused
//         lose ZERO terminals: once dispatcher drains, BOTH controller and passive observer receive
//         ALL 20 finished actions in strict FIFO order.
//     (b) When the bounded FIFO is full, new starts are refused with `TERMINALS_BUSY` (503) without
//         dropping or overwriting any queued or running action; once drained, starts succeed again.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn per_connection_bounded_terminal_fifo_delivers_all_in_order_and_refuses_when_full() {
    use futures_util::StreamExt;
    use tokio_tungstenite::tungstenite::Message;

    async fn collect_terminals(
        ws: &mut common::TestSocket,
        out: &mut Vec<(u64, String, Option<String>)>,
        expected: usize,
        timeout: Duration,
    ) {
        let deadline = Instant::now() + timeout;
        while out.len() < expected && Instant::now() < deadline {
            if let Ok(Some(Ok(Message::Text(txt)))) =
                tokio::time::timeout(Duration::from_millis(200), ws.next()).await
            {
                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&txt) {
                    if v.get("type").is_none() {
                        if let Some(a) = v.get("action").filter(|a| a["state"].as_str() != Some("running")) {
                            if let (Some(id), Some(st)) = (a["id"].as_u64(), a["state"].as_str()) {
                                if !out.iter().any(|(seen_id, _, _)| *seen_id == id) {
                                    let code = a.get("code").and_then(|c| c.as_str()).map(str::to_owned);
                                    out.push((id, st.to_owned(), code));
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    async fn rpc_collecting_terminals(
        ws: &mut common::TestSocket,
        req_id: u64,
        generation: u64,
        epoch: u64,
        path: &str,
        body: serde_json::Value,
        terminals: &mut Vec<(u64, String, Option<String>)>,
    ) -> serde_json::Value {
        send(ws, json!({
            "type": "command", "request_id": req_id, "generation": generation,
            "epoch_id": epoch, "path": path, "body": body
        })).await;
        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: serde_json::Value = serde_json::from_str(&text).unwrap();
                if matches!(v.get("type").and_then(|t| t.as_str()), Some("command_ack" | "command_reject")) {
                    return v;
                }
                if v.get("type").is_none() {
                    if let Some(a) = v.get("action").filter(|a| a["state"].as_str() != Some("running")) {
                        if let (Some(id), Some(st)) = (a["id"].as_u64(), a["state"].as_str()) {
                            if !terminals.iter().any(|(seen_id, _, _)| *seen_id == id) {
                                let code = a.get("code").and_then(|c| c.as_str()).map(str::to_owned);
                                terminals.push((id, st.to_owned(), code));
                            }
                        }
                    }
                }
            }
        }).await.expect("Timed out waiting for command reply")
    }

    // (a) 20 rapid starts (overwriting `previous_action` 19 times) + second passive observer:
    //     ZERO terminals disappear; BOTH connections receive all 20 terminals in exact FIFO order.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }));
        let addr = serve(sup.clone()).await;
        let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
        wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let (mut ws_ctrl, gen) = controller(addr).await;
        let (mut ws_obs, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        // Wait until the observer socket has registered its terminal FIFO subscription.
        wait_until(Duration::from_secs(1), || sup.test_terminal_subscriber_count() >= 2).await;
        let ep0 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        assert_eq!(rpc(&mut ws_ctrl, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

        // Pause dispatcher draining so all 19 superseding starts + final stop pile up in the per-connection FIFOs
        // and repeatedly overwrite `previous_action`.
        sup.test_set_terminal_dispatch_paused(true);

        let mut next_rid = 100u64;
        let mut expected_ids = Vec::new();
        let mut ctrl_terms = Vec::new();
        for k in 0..20u64 {
            let mut target = vec![0.0f32; 7];
            target[0] = 0.02 * ((k % 10) + 1) as f32;
            let rid = next_rid;
            next_rid += 1;
            let ack = rpc_collecting_terminals(&mut ws_ctrl, rid, gen, ep, "/api/v1/motion/jog", json!({
                "target_positions": target,
                "duration_secs": 60.0
            }), &mut ctrl_terms).await;
            assert_eq!(ack["type"], "command_ack", "start {k}: {ack}");
            expected_ids.push(ack["action_id"].as_u64().expect("action_id"));
        }
        // Finish the 20th running action cleanly via urgent Stop.
        let stop_rid = next_rid;
        let stop_ack = rpc_collecting_terminals(&mut ws_ctrl, stop_rid, gen, ep, "/api/v1/motion/stop", json!({}), &mut ctrl_terms).await;
        assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
        // Each of the 2 subscribed connections has 20 queued terminals in TerminalBroadcaster (40 total).
        wait_until(Duration::from_secs(2), || sup.test_pending_terminal_count() == 40).await;

        // Resume dispatcher: BOTH connections must receive ALL 20 terminals in exact FIFO order!
        sup.test_set_terminal_dispatch_paused(false);
        let mut obs_terms = Vec::new();
        tokio::join!(
            collect_terminals(&mut ws_ctrl, &mut ctrl_terms, 20, Duration::from_secs(3)),
            collect_terminals(&mut ws_obs, &mut obs_terms, 20, Duration::from_secs(3)),
        );
        let ctrl_ids: Vec<u64> = ctrl_terms.iter().map(|(id, _, _)| *id).collect();
        let obs_ids: Vec<u64> = obs_terms.iter().map(|(id, _, _)| *id).collect();
        assert_eq!(ctrl_ids, expected_ids, "controller must receive every terminal in strict FIFO order: {ctrl_terms:?}");
        assert_eq!(obs_ids, expected_ids, "observer must receive every terminal in strict FIFO order: {obs_terms:?}");
        for (_, st, code) in &ctrl_terms[..19] {
            assert_eq!((st.as_str(), code.as_deref()), ("cancelled", Some("SUPERSEDED")));
        }
        assert_eq!((ctrl_terms[19].1.as_str(), ctrl_terms[19].2.as_deref()), ("cancelled", Some("STOPPED")));
        wait_until(Duration::from_secs(2), || sup.test_pending_terminal_count() == 0).await;
        handle.stop_and_join();
    }

    // (b) Bounded FIFO full -> refuse new starts with `TERMINALS_BUSY` (503) without dropping any
    //     queued or running action; once drained, new starts succeed again.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }));
        sup.test_set_terminal_fifo_capacity(4);
        let addr = serve(sup.clone()).await;
        let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
        wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let (mut ws, gen) = controller(addr).await;
        let ep0 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

        sup.test_set_terminal_dispatch_paused(true);

        // Start 4 actions: actions 1..3 are superseded into FIFO (len=3), action 4 is running
        // (1 slot reserved for action 4's eventual terminal so capacity=4 is never exceeded).
        let mut next_rid = 200u64;
        let mut ids = Vec::new();
        let mut terms = Vec::new();
        for k in 0..4u64 {
            let rid = next_rid;
            next_rid += 1;
            let ack = rpc_collecting_terminals(&mut ws, rid, gen, ep, "/api/v1/motion/jog", json!({
                "target_positions": [0.05 * (k + 1) as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "duration_secs": 60.0
            }), &mut terms).await;
            assert_eq!(ack["type"], "command_ack", "action {k}: {ack}");
            ids.push(ack["action_id"].as_u64().unwrap());
        }
        wait_until(Duration::from_secs(2), || sup.test_pending_terminal_count() == 3).await;

        // 5th start while FIFO has 3 + 1 running == 4 (full): MUST refuse with TERMINALS_BUSY (503)!
        let busy1 = rpc_collecting_terminals(&mut ws, next_rid, gen, ep, "/api/v1/motion/jog", json!({
            "target_positions": [0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "duration_secs": 60.0
        }), &mut terms).await;
        next_rid += 1;
        assert_eq!((busy1["type"].as_str(), busy1["status"].as_u64(), busy1["code"].as_str()),
            (Some("command_reject"), Some(503), Some("TERMINALS_BUSY")), "{busy1}");
        // Action 4 must still be running undisturbed and FIFO still holds 3 entries.
        assert_eq!(
            sup.fresh_snapshot(None).await.unwrap().obs.action.as_ref().map(|a| (a.id, a.is_running())),
            Some((ids[3], true))
        );
        assert_eq!(sup.test_pending_terminal_count(), 3);

        // Stop action 4 -> action 4 enters the reserved 4th FIFO slot (len=4 == cap, zero dropped!).
        let stop_ack = rpc_collecting_terminals(&mut ws, next_rid, gen, ep, "/api/v1/motion/stop", json!({}), &mut terms).await;
        next_rid += 1;
        assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
        wait_until(Duration::from_secs(2), || sup.test_pending_terminal_count() == 4).await;

        // Even while idle, starting a new action with FIFO len == 4/4 MUST refuse with TERMINALS_BUSY!
        let busy2 = rpc_collecting_terminals(&mut ws, next_rid, gen, ep, "/api/v1/motion/jog", json!({
            "target_positions": [0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "duration_secs": 2.0
        }), &mut terms).await;
        next_rid += 1;
        assert_eq!((busy2["type"].as_str(), busy2["status"].as_u64(), busy2["code"].as_str()),
            (Some("command_reject"), Some(503), Some("TERMINALS_BUSY")), "{busy2}");

        // Unpause dispatcher -> all 4 terminals drain in exact FIFO order!
        sup.test_set_terminal_dispatch_paused(false);
        collect_terminals(&mut ws, &mut terms, 4, Duration::from_secs(3)).await;
        let drained_ids: Vec<u64> = terms.iter().map(|(id, _, _)| *id).collect();
        assert_eq!(drained_ids, ids, "all 4 terminals must drain in order without loss: {terms:?}");
        wait_until(Duration::from_secs(2), || sup.test_pending_terminal_count() == 0).await;

        // Now that the FIFO drained, a new action start succeeds cleanly!
        let ack5 = rpc_collecting_terminals(&mut ws, next_rid, gen, ep, "/api/v1/motion/jog", json!({
            "target_positions": [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "duration_secs": 2.0
        }), &mut terms).await;
        next_rid += 1;
        assert_eq!(ack5["type"], "command_ack", "start after drain must succeed: {ack5}");
        let id5 = ack5["action_id"].as_u64().unwrap();
        let stop5 = rpc_collecting_terminals(&mut ws, next_rid, gen, ep, "/api/v1/motion/stop", json!({}), &mut terms).await;
        assert_eq!(stop5["type"], "command_ack", "{stop5}");
        collect_terminals(&mut ws, &mut terms, 5, Duration::from_secs(3)).await;
        assert_eq!(terms.len(), 5);
        assert_eq!(terms[4], (id5, "cancelled".into(), Some("STOPPED".into())));
        handle.stop_and_join();
    }
}

// 21. Merge invariants (A1 + B3/B3-F + I16):
//     (a) Every B3 SafetyManager::latch (new kind, repeat kind, E-stop) and clear_with_check
//         keeps epoch_mirror synchronized with epoch_id so lock-free capture_admission_stamp()
//         never drifts.
//     (b) WS /api/v1/action/gripper_calibrate rejects stale stamps after Stop/E-stop AND
//         respects TERMINALS_BUSY when the per-connection terminal FIFO is saturated.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn merge_b3_epoch_mirror_sync_and_i16_gripper_calibrate_admission_and_fifo() {
    use armd::safety::{ClearContext, FaultDetail, FaultKind};

    // (a) epoch_mirror stays in lockstep with epoch_id across latch (new, repeat, E-stop) and clear.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let mut inner = sup.inner().write().await;
        let mirror = inner.safety.epoch_mirror();
        assert_eq!(mirror.load(Ordering::SeqCst), inner.safety.epoch_id());

        let ep1 = inner.safety.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
        assert_eq!(ep1, inner.safety.epoch_id());
        assert_eq!(mirror.load(Ordering::SeqCst), ep1);
        assert_eq!(sup.capture_admission_stamp().estop_epoch, ep1);

        // Repeat latch of the same kind still advances epoch_id AND epoch_mirror.
        let ep2 = inner.safety.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
        assert_eq!(ep2, ep1 + 1);
        assert_eq!(mirror.load(Ordering::SeqCst), ep2);
        assert_eq!(sup.capture_admission_stamp().estop_epoch, ep2);

        // E-stop latch advances epoch_id AND epoch_mirror.
        let ep3 = inner.safety.latch(FaultKind::Estop, FaultDetail::Estop);
        assert_eq!(ep3, ep2 + 1);
        assert_eq!(mirror.load(Ordering::SeqCst), ep3);
        assert_eq!(sup.capture_admission_stamp().estop_epoch, ep3);

        // clear_with_check advances epoch_id AND epoch_mirror.
        let cleared = inner.safety.clear_with_check(&ClearContext::all_conditions_met()).unwrap();
        assert_eq!(cleared, SafetyState::Idle);
        let ep4 = inner.safety.epoch_id();
        assert_eq!(ep4, ep3 + 1);
        assert_eq!(mirror.load(Ordering::SeqCst), ep4);
        assert_eq!(sup.capture_admission_stamp().estop_epoch, ep4);
    }

    // (b) WS /api/v1/action/gripper_calibrate rejects stale stamp after Stop AND refuses when FIFO saturated.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 30_000;
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.test_set_terminal_fifo_capacity(2);
        let addr = serve(sup.clone()).await;
        let delay = Arc::new(Mutex::new(None));
        let handle = sup.start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(5)),
            PersistTestHooks { release_delay_once: Some(delay.clone()), ..Default::default() },
        ).await.unwrap();
        wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let (mut ws, gen) = controller(addr).await;
        let ep0 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

        // Saturated terminal FIFO refuses /api/v1/action/gripper_calibrate with 503 TERMINALS_BUSY.
        // Seed the FIFO with two stationary actions and wait for each terminal while dispatch is
        // paused so the arm never moves during planning and never races the start-state fence.
        let hold_pos = sup.fresh_snapshot(None).await.unwrap().rt.commanded_positions.clone();
        sup.test_set_terminal_dispatch_paused(true);
        for expected in 1..=2usize {
            let ack = rpc(&mut ws, gen, ep, "/api/v1/motion/jog", json!({
                "target_positions": hold_pos,
                "duration_secs": 0.05
            })).await;
            assert_eq!(ack["type"], "command_ack", "seed action {expected}: {ack}");
            wait_until(Duration::from_secs(2), || sup.test_pending_terminal_count() == expected).await;
            assert_eq!(sup.test_pending_terminal_count(), expected);
        }
        let busy = rpc(&mut ws, gen, ep, armd::gripper_calib::CALIBRATE_PATH, json!({})).await;
        assert_eq!(
            (busy["type"].as_str(), busy["status"].as_u64(), busy["code"].as_str()),
            (Some("command_reject"), Some(503), Some("TERMINALS_BUSY")),
            "{busy}"
        );
        let snap_busy = sup.fresh_snapshot(None).await.unwrap();
        assert!(!snap_busy.rt.calibration_busy);
        assert!(snap_busy.obs.action.as_ref().is_none_or(|a| !a.is_running() && a.kind != "gripper_calibrate"));
        sup.test_set_terminal_dispatch_paused(false);
        wait_until(Duration::from_secs(3), || sup.test_pending_terminal_count() == 0).await;

        // Stale stamp after urgent Stop while a paused RT release holds calibration admission.
        *delay.lock().unwrap() = Some(Duration::from_millis(120));
        wait_until(Duration::from_secs(1), || delay.lock().unwrap().is_none()).await;
        send(&mut ws, json!({
            "type": "command", "request_id": 9801, "generation": gen, "epoch_id": ep,
            "path": armd::gripper_calib::CALIBRATE_PATH, "body": {}
        })).await;
        tokio::time::sleep(Duration::from_millis(20)).await;
        send(&mut ws, json!({
            "type": "command", "request_id": 9802, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/motion/stop", "body": {}
        })).await;
        let mut got_9801 = None;
        let mut got_9802 = None;
        while got_9801.is_none() || got_9802.is_none() {
            let msg = next_of(&mut ws, &["command_ack", "command_reject"]).await;
            match msg["request_id"].as_u64() {
                Some(9801) => got_9801 = Some(msg),
                Some(9802) => got_9802 = Some(msg),
                _ => {}
            }
        }
        let stop_ack = got_9802.unwrap();
        assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
        let rej = got_9801.unwrap();
        assert_eq!(rej["type"], "command_reject", "{rej}");
        assert_eq!(rej["code"], "STOPPED", "{rej}");
        let snap_after = sup.fresh_snapshot(None).await.unwrap();
        assert!(!snap_after.rt.calibration_busy);
        assert!(snap_after.obs.action.as_ref().is_none_or(|a| !a.is_running() && a.kind != "gripper_calibrate"));
        handle.stop_and_join();
    }
}

// 22. Round-6 Item 1: auth-reply saturation signals fatal first, helper exit never aborts the
//     reader, urgent E-stop still latches while writer is stalled, and writer flushes the urgent
//     E-stop reply BEFORE the fatal error frame and Close.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn auth_reply_saturation_helper_exit_never_aborts_reader_and_flushes_urgent_estop() {
    use futures_util::StreamExt;
    use tokio_tungstenite::tungstenite::Message;

    let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
    let (mut ws, gen) = controller(addr).await;
    let conn_id = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
    let _guard = WriteHookGuard(conn_id.clone());
    let ep0 = sup.get_observation().await.epoch_id;
    assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let ep = sup.get_observation().await.epoch_id;

    // Stall the writer inside write_ws_frame_bounded with an ordinary command reply.
    armd::api::ws::set_test_ws_write_paused(&conn_id, true);
    send(&mut ws, json!({
        "type": "command", "request_id": 8000, "generation": gen, "epoch_id": ep,
        "path": "/api/v1/motion/jog",
        "body": {"target_positions": [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "duration_secs": 0.5}
    })).await;
    wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn_id) >= 1).await;

    // Overflow `auth_tx` (cap 16) + `auth_in_tx` (cap 16) so `auth_task` hits overflow, calls
    // `trigger_fatal`, and EXITS while `writer_task` is still stalled.
    for seq in 1..=24u64 {
        send(&mut ws, json!({"type": "auth", "seq": seq, "token": ""})).await;
    }
    // Give `auth_task` plenty of time to drain `auth_in_rx`, hit `auth_tx` Full, and exit.
    tokio::time::sleep(Duration::from_millis(60)).await;

    // Reader MUST still be alive (helper exit never aborts reader): urgent E-stop latches immediately.
    let t0 = Instant::now();
    send(&mut ws, json!({"type": "estop"})).await;
    wait_until(Duration::from_millis(120), || sup.e_stop_latched.load(Ordering::SeqCst)).await;
    assert!(t0.elapsed() < Duration::from_millis(120), "E-stop did not latch after auth_task exit");
    wait_until(Duration::from_secs(1), || {
        sup.inner().try_read().is_ok_and(|g| *g.safety.state() == SafetyState::EStop)
    }).await;

    // Unblock writer -> writer flushes urgent E-stop reply BEFORE fatal OUTBOUND_QUEUE_FULL and Close.
    armd::api::ws::set_test_ws_write_paused(&conn_id, false);
    let (mut estop_idx, mut fatal_idx, mut close_idx) = (None, None, None);
    let mut idx = 0usize;
    let deadline = Instant::now() + Duration::from_secs(3);
    let mut seen = Vec::new();
    while Instant::now() < deadline {
        match tokio::time::timeout(Duration::from_secs(1), ws.next()).await {
            Ok(Some(Ok(Message::Text(text)))) => {
                let v: serde_json::Value = serde_json::from_str(&text).unwrap();
                seen.push(format!("{idx}:Text({})", v.get("type").and_then(|t| t.as_str()).unwrap_or("obs")));
                if v["type"] == "epoch_sync" && v["safety_state"] == "EStop" && estop_idx.is_none() {
                    estop_idx = Some(idx);
                }
                if v["type"] == "error" && v["code"] == "OUTBOUND_QUEUE_FULL" && fatal_idx.is_none() {
                    fatal_idx = Some(idx);
                }
                idx += 1;
            }
            Ok(Some(Ok(Message::Close(cf)))) => {
                seen.push(format!("{idx}:Close({cf:?})"));
                close_idx = Some(idx);
                break;
            }
            _ => break,
        }
    }
    let e = estop_idx.unwrap_or_else(|| panic!("missing urgent E-stop reply before fatal/Close: {seen:?}"));
    let f = fatal_idx.unwrap_or_else(|| panic!("missing OUTBOUND_QUEUE_FULL fatal frame: {seen:?}"));
    let c = close_idx.unwrap_or_else(|| panic!("missing Close frame: {seen:?}"));
    assert!(e < f && f < c, "expected E-stop ({e}) < fatal ({f}) < Close ({c}); frames={seen:?}");
}

// 23. Round-6 Item 2: teardown marks `connection_closed` under the owner lock FIRST, before
//     awaiting any task join, so a racing install from the closing connection cannot win the
//     owner lock while teardown awaits writer/worker/child joins.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn teardown_marks_connection_closed_under_owner_lock_before_awaiting_joins() {
    let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
    let (mut ws, gen) = controller(addr).await;
    let conn_id_str = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
    let _guard = WriteHookGuard(conn_id_str.clone());
    let ep0 = sup.get_observation().await.epoch_id;
    assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");

    // Capture the numeric connection_id from the live connection string (`conn:<id>`).
    let numeric_conn_id: u64 = conn_id_str
        .rsplit(':')
        .next()
        .expect("numeric connection suffix")
        .parse()
        .unwrap();
    let mut stamp = sup.capture_admission_stamp();
    stamp.connection_id = numeric_conn_id;

    // Stall the writer and trigger fatal close so `writer_task` stays alive during teardown's
    // bounded fatal grace join.
    armd::api::ws::set_test_ws_write_paused(&conn_id_str, true);
    let ep = sup.get_observation().await.epoch_id;
    send(&mut ws, json!({
        "type": "command", "request_id": 8100, "generation": gen, "epoch_id": ep,
        "path": "/api/v1/motion/jog",
        "body": {"target_positions": [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "duration_secs": 0.5}
    })).await;
    wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn_id_str) >= 1).await;
    // Flood > (ORDINARY_IN_CAPACITY + ORDINARY_OUT_CAPACITY = 128) commands so `ordinary_tx`
    // overflows into `fatal_triggered = true` before dropping the client socket.
    for k in 0..150u64 {
        send(&mut ws, json!({
            "type": "command", "request_id": 8200 + k, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/motion/jog", "body": {}
        })).await;
    }
    tokio::time::sleep(Duration::from_millis(20)).await;

    // Drop the client socket so `reader_task` exits immediately and enters teardown while
    // `writer_task` is still blocked in its paused write / fatal flush grace.
    drop(ws);

    // Teardown MUST mark `numeric_conn_id` closed under the owner lock BEFORE `writer_task`
    // finishes joining, so any racing admission check fails immediately with `LeaseLost`.
    wait_until(Duration::from_millis(400), || {
        sup.inner().try_read().is_ok_and(|g| g.is_connection_closed(numeric_conn_id))
    }).await;
    // Still blocked inside writer join (has not exited yet):
    assert!(
        armd::api::ws::test_ws_writer_blocked_count(&conn_id_str) >= 1,
        "expected connection_closed to be set BEFORE writer_task finished joining"
    );
    {
        let mut inner = sup.inner().write().await;
        assert!(inner.is_connection_closed(numeric_conn_id));
        assert!(matches!(inner.check_admission(stamp), Err(armd::SafetyError::LeaseLost)));
    }
    armd::api::ws::set_test_ws_write_paused(&conn_id_str, false);
}
