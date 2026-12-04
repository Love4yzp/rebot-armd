
// 15. Round 3 Item 5 (Major): auth and heartbeat are never dropped when the ordinary backlog is
//     full, and fatal outbound overflow from reader/worker flushes the explicit error frame within <= 1 s.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn auth_and_heartbeat_bypass_full_ordinary_backlog_and_fatal_overflow_flushes_error() {
    use futures_util::StreamExt;

    // (a) Full 64-frame ordinary backlog + worker blocked in slow detector: auth & heartbeat still succeed!
    let det = SlowDetector::new();
    let mut cfg = config_with_slow_task();
    cfg.lease_timeout_ms = 250;
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let addr = serve_with_slow_detector(sup.clone(), det.clone()).await;
    let h1 = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
    wait_until(Duration::from_secs(1), || h1.stats().steps.load(Ordering::Relaxed) >= 2).await;
    let (mut ws, gen) = controller(addr).await;
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    assert_eq!(rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

    // Block worker inside slow dry-run, then saturate OrdinaryQueue (64 frames) + verify frame #65 hits BACKLOG_FULL.
    send(&mut ws, json!({"type": "command", "request_id": 100, "generation": gen, "epoch_id": ep, "path": "/api/v1/action/grasp", "body": slow_dry_run_body()})).await;
    wait_until(Duration::from_secs(1), || det.entered.load(Ordering::SeqCst)).await;
    for k in 0..65u64 {
        send(&mut ws, json!({"type": "command", "request_id": 101 + k, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/home", "body": {}})).await;
    }
    let bf = next_of(&mut ws, &["command_reject"]).await;
    assert_eq!((bf["request_id"].as_u64(), bf["code"].as_str()), (Some(165), Some("BACKLOG_FULL")), "{bf}");

    // `auth` must still be handled immediately despite full ordinary backlog.
    send(&mut ws, json!({"type": "auth", "seq": 42, "token": null})).await;
    let auth_ack = next_of(&mut ws, &["auth_ack"]).await;
    assert_eq!(auth_ack["seq"].as_u64(), Some(42), "{auth_ack}");

    // `heartbeat` must keep renewing the 250ms lease across 360ms while ordinary backlog stays 64/64 full!
    for _ in 0..8 {
        send(&mut ws, json!({"type": "heartbeat", "generation": gen, "epoch_id": ep})).await;
        tokio::time::sleep(Duration::from_millis(45)).await;
    }
    {
        let snap = sup.fresh_snapshot(None).await.unwrap();
        assert_ne!(snap.owner.lease_generation, 0, "lease expired while heartbeats were sent past full ordinary backlog");
        assert_eq!(snap.rt.watchdog_park_pending_gen, 0, "watchdog parked despite live heartbeats");
        assert!(snap.obs.action.is_none(), "watchdog park must not start");
    }
    det.release_now();
    h1.stop_and_join();

    // (b) Reader-triggered fatal overflow (inbound backlog full + outbound queue full): writer flushes
    //     explicit OUTBOUND_QUEUE_FULL error frame + Close(1013) within <= 1 s grace before teardown.
    let det2 = SlowDetector::new();
    let sup2 = Arc::new(ArmSupervisor::new(config_with_slow_task()));
    let addr2 = serve_with_slow_detector(sup2.clone(), det2.clone()).await;
    let h2 = sup2.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
    wait_until(Duration::from_secs(1), || h2.stats().steps.load(Ordering::Relaxed) >= 2).await;
    let (mut ws2, gen2) = controller(addr2).await;
    let conn2 = armd::api::ws::test_ws_connection_id_for_supervisor(&sup2).unwrap();
    let _guard2 = WriteHookGuard(conn2.clone());
    let ep2 = sup2.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    assert_eq!(rpc(&mut ws2, gen2, ep2, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let ep2 = sup2.fresh_snapshot(None).await.unwrap().obs.epoch_id;

    send(&mut ws2, json!({"type": "command", "request_id": 200, "generation": gen2, "epoch_id": ep2, "path": "/api/v1/action/grasp", "body": slow_dry_run_body()})).await;
    wait_until(Duration::from_secs(1), || det2.entered.load(Ordering::SeqCst)).await;
    // Pause writer and push 64 ordinary frames (fill inbound) + 66 overflow frames (1 enters writer, 64 fill outbound, #66 overflows outbound in READER!).
    armd::api::ws::set_test_ws_write_paused(&conn2, true);
    for k in 0..130u64 {
        send(&mut ws2, json!({"type": "command", "request_id": 201 + k, "generation": gen2, "epoch_id": ep2, "path": "/api/v1/motion/home", "body": {}})).await;
    }
    wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn2) >= 1).await;
    tokio::time::sleep(Duration::from_millis(40)).await;
    // Unpause writer well within the <= 1 s fatal flush grace: reader already exited, writer MUST flush error + Close!
    let t_unpause = Instant::now();
    armd::api::ws::set_test_ws_write_paused(&conn2, false);
    let mut saw_err = false;
    let mut saw_close = false;
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline {
        match tokio::time::timeout(Duration::from_millis(300), ws2.next()).await {
            Ok(Some(Ok(tokio_tungstenite::tungstenite::Message::Text(txt)))) => {
                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&txt) {
                    if v["type"] == "error" && v["code"] == "OUTBOUND_QUEUE_FULL" { saw_err = true; }
                }
            }
            Ok(Some(Ok(tokio_tungstenite::tungstenite::Message::Close(f)))) => {
                saw_close = true;
                if let Some(cf) = f { assert_eq!(u16::from(cf.code), 1013); }
                break;
            }
            Ok(None) | Ok(Some(Err(_))) => { saw_close = true; break; }
            _ => {}
        }
    }
    assert!(saw_err, "writer was aborted before flushing OUTBOUND_QUEUE_FULL error frame");
    assert!(saw_close, "connection must close after flushing fatal error frame");
    assert!(t_unpause.elapsed() < Duration::from_secs(1), "fatal flush exceeded 1 s grace");
    det2.release_now();
    h2.stop_and_join();
}

// 16. Round 3 Item 6 (Major): teardown tracks and joins all spawned connection tasks (macro
//     preflight + urgent completions), takes the owner lock first to release any lease held by
//     the connection, and releases any late acquire immediately.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn connection_teardown_joins_spawned_tasks_and_releases_late_acquire_under_lock() {
    // (a) Macro preflight task is aborted and joined BEFORE connection teardown completes.
    let det = SlowDetector::new();
    let sup = Arc::new(ArmSupervisor::new(config_with_slow_task()));
    {
        // Place the arm at a look-down pose so `grasp::plan` succeeds and enters `grasp::preflight`.
        let arm = armd::chain::ArmModel::REBOT_DEV_ARM;
        let inspect6: [f64; 6] = std::array::from_fn(|i| INSPECT[i] as f64);
        let p0 = arm.fk(&inspect6).p;
        let goal = armd::kinematics::Pose::new(armd::grasp::look_down(&arm.fk(&inspect6).r), [p0[0], p0[1], 0.24]);
        let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
        let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
        let mut q = inspect6;
        for _ in 0..20 {
            let sol = arm.solve_dls(&goal, &q, &lo, &hi, armd::kinematics::PAR.w);
            q = sol.q;
            if sol.ok { break; }
        }
        let q7: Vec<f32> = (0..7).map(|i| if i < 6 { q[i] as f32 } else { 0.0 }).collect();
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = q7.clone();
        inner.measured_positions = q7.clone();
        inner.target_positions = q7;
    }
    let addr = serve_with_slow_detector(sup.clone(), det.clone()).await;
    let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
    wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
    let (mut ws, gen) = controller(addr).await;
    let conn_id = armd::api::ws::test_ws_connection_id_for_supervisor(&sup).unwrap();
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let torque_ack = ws_reply(&mut ws, json!({"type": "command", "request_id": 1, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}), &["command_ack", "command_reject"]).await;
    assert_eq!(torque_ack["type"], "command_ack", "{torque_ack}");
    let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

    // Launch a real grasp macro whose preflight blocks inside `SlowDetector::mode_info()`.
    send(&mut ws, json!({
        "type": "command", "request_id": 10, "generation": gen, "epoch_id": ep,
        "path": "/api/v1/action/grasp",
        "body": {"task": "slow", "label": "cup", "box_norm": [0.48, 0.48, 0.52, 0.52], "frame_id": 1}
    })).await;
    wait_until(Duration::from_secs(1), || det.entered.load(Ordering::SeqCst)).await;
    assert_eq!(det.active_calls.load(Ordering::SeqCst), 1, "macro preflight must be running");

    // Drop WS while macro preflight is blocked: teardown must abort+join preflight AND release lease.
    drop(ws);
    wait_until(Duration::from_secs(1), || !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn_id)).await;
    assert_eq!(det.active_calls.load(Ordering::SeqCst), 0, "macro preflight task outlived connection teardown");
    wait_until(Duration::from_secs(1), || sup.hub().latest().is_some_and(|s| s.owner.lease_generation == 0)).await;
    let snap = sup.fresh_snapshot(None).await.unwrap();
    assert_eq!(snap.owner.lease_generation, 0, "lease must be released on teardown");
    assert!(snap.obs.action.is_none(), "aborted macro must never start");
    handle.stop_and_join();

    // (b) Late `acquire_lease` held at owner lock during disconnect is cleaned up (never leaks a lease).
    let (addr2, sup2) = spawn_server(ArmConfig { lease_timeout_ms: 5_000, ..ArmConfig::rebot_dm() }).await;
    let (mut ws2, gen2) = controller(addr2).await;
    let conn2 = sup2.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
    let _worker_guard = WorkerLockHookGuard(conn2.clone());
    let rel = ws_reply(&mut ws2, json!({"type": "release_lease", "generation": gen2}), &["lease_released"]).await;
    assert_eq!(rel["success"], true);
    assert!(sup2.inner().read().await.active_lease.is_none());

    // Pause worker right before `inner.write()`, send acquire_lease, then drop WS while acquire is pending.
    armd::api::ws::set_test_ws_worker_before_lock_paused(&conn2, true);
    send(&mut ws2, json!({"type": "acquire_lease", "client_id": "late-acquirer", "seq": 5})).await;
    wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_worker_before_lock_blocked_count(&conn2) >= 1).await;
    drop(ws2);
    // Unpause right after drop so worker either gets aborted or hits `worker_closing` under `inner.write()`.
    armd::api::ws::set_test_ws_worker_before_lock_paused(&conn2, false);
    wait_until(Duration::from_secs(1), || !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn2)).await;
    assert!(sup2.inner().read().await.active_lease.is_none(), "late acquire must never survive teardown");

    // (c) Urgent Stop completion task blocked behind owner lock is bounded-grace aborted and joined on disconnect.
    let (addr3, sup3) = spawn_server(ArmConfig { lease_timeout_ms: 5_000, ..ArmConfig::rebot_dm() }).await;
    let (mut ws3, gen3) = controller(addr3).await;
    let conn3 = sup3.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
    let ep3 = sup3.get_observation().await.epoch_id;
    let t_ack = ws_reply(&mut ws3, json!({"type": "command", "request_id": 1, "generation": gen3, "epoch_id": ep3, "path": "/api/v1/torque", "body": {"enable": true}}), &["command_ack", "command_reject"]).await;
    assert_eq!(t_ack["type"], "command_ack", "{t_ack}");
    let ep3 = sup3.get_observation().await.epoch_id;
    let held_sup = sup3.clone();
    let hold_guard = tokio::spawn(async move {
        let _w = held_sup.inner().write().await;
        tokio::time::sleep(Duration::from_millis(400)).await;
    });
    // Wait until the lock holder definitely owns `inner.write()`.
    wait_until(Duration::from_secs(1), || sup3.inner().try_read().is_err()).await;
    // Send urgent Stop while owner lock is held, then drop WS so the urgent task cannot complete within 250ms grace.
    send(&mut ws3, json!({"type": "command", "request_id": 2, "generation": gen3, "epoch_id": ep3, "path": "/api/v1/motion/stop", "body": {}})).await;
    tokio::time::sleep(Duration::from_millis(20)).await;
    drop(ws3);
    hold_guard.await.unwrap();
    wait_until(Duration::from_secs(1), || !armd::api::ws::connection_registry().lock().unwrap().contains_key(&conn3)).await;
    assert!(sup3.inner().read().await.active_lease.is_none(), "lease must be released after teardown");
    // The urgent Stop task was aborted and joined before the lock freed, so it never ran late.
    assert_eq!(sup3.inner().read().await.safety.epoch_id(), ep3, "aborted urgent Stop task must not run after teardown");

    // (d) Direct owner-lock-first `release_lease_for_connection` releases whichever generation a connection holds.
    let mut core = SupervisorInner::new(ArmConfig::rebot_dm());
    let g_a = core.acquire_lease("connection:late").unwrap();
    assert!(g_a >= 1 && core.active_lease.is_some());
    assert!(!core.release_lease_for_connection("connection:other"));
    assert!(core.release_lease_for_connection("connection:late"));
    assert!(core.active_lease.is_none());
}

// 15. Table over EVERY motion-start entry point: admit -> Stop -> deliver -> refused (STOPPED) + zero motion.
//     Also covers WS end-to-end policy/start & preset stop-vs-motion races and lease/epoch mismatches.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn motion_start_gate_table_refuses_every_entry_point_after_stop() {
    use armd::api::rest::ApiError;
    use armd::backlash::{Pre, Request as BacklashRequest};
    use armd::gravity_comp::GravityCompRequest;
    use armd::motion::{GripperCommand, GripperRequest, JointPath};
    use armd::recording::{EpisodeSidecar, RecordFrame};
    use armd::replay::ReplayRequest;
    use armd::{AdmissionStamp, MotionStartKind};
    use std::collections::HashSet;

    let assert_stopped = |err: ArmError, label: &str| {
        let api: ApiError = err.into();
        assert_eq!(api.code.as_deref(), Some("STOPPED"), "{label}: expected STOPPED, got {api:?}");
        assert_eq!(api.status.as_u16(), 409, "{label}: expected 409, got {api:?}");
    };

    let assert_no_motion = |inner: &SupervisorInner, prev_action_id: Option<u64>, label: &str| {
        assert!(inner.active_trajectory.is_none(), "{label}: active_trajectory must remain None");
        assert!(inner.servo_target.is_none(), "{label}: servo_target must remain None");
        assert!(!inner.gravity_comp_active(), "{label}: gravity_comp must remain inactive");
        assert_eq!(
            inner.last_action.as_ref().map(|a| a.id),
            prev_action_id,
            "{label}: no new action may start"
        );
        #[cfg(feature = "policy-runtime")]
        assert!(inner.policy_run.is_none(), "{label}: policy_run must remain None");
    };

    let dummy_path = || JointPath {
        dof: 7,
        arm_dof: 6,
        q: vec![INSPECT, INSPECT],
        s: vec![0.0, 1.0],
        duration: 0.4,
        power_scale: 1.0,
    };

    let make_armed = || async {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 30_000;
        let arm = TestArm::new();
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(arm)));
        let stops = armd::rt_core::urgent::StopRequests::new();
        let gen = sup.acquire_lease("conn:gate").await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        {
            let mut inner = sup.inner().write().await;
            inner.attach_stop_requests(stops.clone());
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
        }
        let ep = sup.get_observation().await.epoch_id;
        (sup, stops, gen, ep)
    };

    let mut covered = HashSet::new();
    for &kind in MotionStartKind::ALL {
        covered.insert(kind);
        match kind {
            MotionStartKind::Jog => {
                let (sup, stops, _, ep) = make_armed().await;
                let mut goal = INSPECT.to_vec();
                goal[0] += 0.2;
                let s1 = sup.capture_admission_stamp();
                {
                    let mut inner = sup.inner().write().await;
                    let adm1 = inner.check_admission(s1).unwrap();
                    let _ = stops.request();
                    assert_stopped(SupervisorInner::jog(adm1, goal.clone(), Some(0.5), Some(ep)).unwrap_err(), "jog");
                    assert_no_motion(&inner, None, "Jog(1)");
                }
                let (sup, stops, _, ep) = make_armed().await;
                let s2 = sup.capture_admission_stamp();
                let s_check = sup.capture_admission_stamp();
                {
                    let mut inner = sup.inner().write().await;
                    let adm2 = inner.check_admission(s2).unwrap();
                    let _ = stops.request();
                    assert_stopped(
                        SupervisorInner::jog_action_with_speed_scale(adm2, goal, Some(0.5), Some(ep), "joint_move", None).unwrap_err(),
                        "jog_action_with_speed_scale",
                    );
                    assert_stopped(inner.check_admission(s_check).unwrap_err().into(), "check_admission(Jog)");
                    assert_no_motion(&inner, None, "Jog(2)");
                }
            }
            MotionStartKind::Home => {
                let (sup, stops, _, ep) = make_armed().await;
                let s1 = sup.capture_admission_stamp();
                let s2 = sup.capture_admission_stamp();
                {
                    let mut inner = sup.inner().write().await;
                    let home = inner.config.home_positions.clone();
                    let adm = inner.check_admission(s1).unwrap();
                    let _ = stops.request();
                    assert_stopped(SupervisorInner::jog_action(adm, home, Some(0.5), Some(ep), "home").unwrap_err(), "home_inner");
                    assert_no_motion(&inner, None, "Home(inner)");
                }
                assert_stopped(sup.home(s2, Some(0.5), Some(ep)).await.unwrap_err(), "sup.home");
                let inner = sup.inner().read().await;
                assert_no_motion(&inner, None, "Home(sup)");
            }
            MotionStartKind::Park => {
                let (sup, stops, _, _) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(SupervisorInner::unload_action(adm).unwrap_err(), "unload_action");
                assert_no_motion(&inner, None, "Park");
            }
            MotionStartKind::Preset => {
                let sup = Arc::new(ArmSupervisor::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }));
                let addr = serve(sup.clone()).await;
                let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
                wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
                let (mut ws, gen) = controller(addr).await;
                let conn_id = armd::api::ws::test_ws_connection_id_for_supervisor(&sup).unwrap();
                let ep0 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
                assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
                let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;

                // Pause planner right after popping the preset (so Stop cannot drain it from the queue),
                // deliver urgent Stop, then resume planner: preset must still be refused via Authority stop_generation.
                armd::api::ws::set_test_ws_blocking_plan_paused(&conn_id, true);
                send(&mut ws, json!({"type": "preset", "generation": gen, "epoch_id": ep, "name": "home"})).await;
                wait_until(Duration::from_secs(1), || {
                    armd::api::ws::test_ws_blocking_plan_blocked_count(&conn_id) >= 1
                }).await;
                let stop_ack = rpc(&mut ws, gen, ep, "/api/v1/motion/stop", json!({})).await;
                assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
                armd::api::ws::set_test_ws_blocking_plan_paused(&conn_id, false);

                let reply = next_of(&mut ws, &["preset_ack", "preset_reject"]).await;
                assert_eq!(reply["type"], "preset_reject", "{reply}");
                assert_eq!(reply["code"], "STOPPED", "{reply}");
                assert!(sup.fresh_snapshot(None).await.unwrap().obs.action.is_none(), "Preset: no new action may start");
                handle.stop_and_join();
            }
            MotionStartKind::MoveTo => {
                let goal: [f64; 6] = std::array::from_fn(|i| f64::from(INSPECT[i]));
                for sub in 0..3 {
                    let (sup, stops, _, _) = make_armed().await;
                    let stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let input = inner.plan_input().unwrap();
                    let path = dummy_path();
                    let ep_cur = inner.safety.epoch_id();
                    let adm = inner.check_admission(stamp).unwrap();
                    let _ = stops.request();
                    match sub {
                        0 => assert_stopped(SupervisorInner::install_path(adm, &input, path, "move_to", None).unwrap_err(), "install_path"),
                        1 => assert_stopped(SupervisorInner::install_joint_goal(adm, &input, &goal, 0.5, "move_to", None, None).unwrap_err(), "install_joint_goal"),
                        _ => assert_stopped(SupervisorInner::start_path_motion_slice(adm, ep_cur, &INSPECT, 0.5).unwrap_err(), "start_path_motion_slice"),
                    }
                    assert_no_motion(&inner, None, "MoveTo");
                }
            }
            MotionStartKind::MoveRelative => {
                let (sup, stops, _, _) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let input = inner.plan_input().unwrap();
                let path = dummy_path();
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(
                    SupervisorInner::install_path_same_side(adm, &input, path, Pre::Off, None, "move_relative", None).unwrap_err(),
                    "install_path_same_side",
                );
                assert_no_motion(&inner, None, "MoveRelative");
            }
            MotionStartKind::MoveToPose => {
                for sub in 0..2 {
                    let (sup, stops, _, ep) = make_armed().await;
                    {
                        let mut inner = sup.inner().write().await;
                        let mut p = INSPECT.to_vec();
                        p[0] += 0.15;
                        armd::poses::save(&mut inner, &json!({"name": "gate_pose", "positions": p})).unwrap();
                    }
                    let stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(stamp).unwrap();
                    let _ = stops.request();
                    if sub == 0 {
                        assert_stopped(SupervisorInner::move_to_pose(adm, "gate_pose", false, 0.5, None, ep).unwrap_err(), "move_to_pose");
                    } else {
                        assert_stopped(armd::poses::start_action(adm, &json!({"name": "gate_pose"}), ep).unwrap_err(), "poses::start_action");
                    }
                    assert_no_motion(&inner, None, "MoveToPose");
                }
            }
            MotionStartKind::Place => {
                let (sup, stops, _, _) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let input = inner.plan_input().unwrap();
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(SupervisorInner::begin_macro(adm, "place", &input, None).unwrap_err(), "begin_macro(place)");
                assert_no_motion(&inner, None, "Place");
            }
            MotionStartKind::Grasp => {
                let (sup, stops, _, _) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let input = inner.plan_input().unwrap();
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(SupervisorInner::begin_macro(adm, "grasp", &input, None).unwrap_err(), "begin_macro(grasp)");
                assert_no_motion(&inner, None, "Grasp");
            }
            MotionStartKind::Replay => {
                for sub in 0..2 {
                    let (sup, stops, _, ep) = make_armed().await;
                    let dir = tempfile::tempdir().unwrap();
                    let (plan, req) = {
                        let mut inner = sup.inner().write().await;
                        inner.episodes = armd::recording::EpisodeStore::new(Some(dir.path().to_path_buf()));
                        let frames = vec![
                            RecordFrame { timestamp: 0.0, observation_state: INSPECT.to_vec(), action: INSPECT.to_vec() },
                            RecordFrame { timestamp: 0.1, observation_state: INSPECT.to_vec(), action: INSPECT.to_vec() },
                        ];
                        let sidecar = EpisodeSidecar {
                            id: "gate_ep".into(),
                            dataset: "gate".into(),
                            task: "gate".into(),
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
                        let req = ReplayRequest { episode: "gate_ep".into(), speed: 1.0, gripper: false, tag: None, allow_stale: true };
                        let inp = inner.replay_input(req.clone(), ep).unwrap();
                        (armd::replay::plan(inp).unwrap(), req)
                    };
                    let stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(stamp).unwrap();
                    let _ = stops.request();
                    if sub == 0 {
                        assert_stopped(SupervisorInner::install_replay(adm, plan).unwrap_err(), "install_replay");
                    } else {
                        assert_stopped(SupervisorInner::start_replay(adm, req, ep).unwrap_err(), "start_replay");
                    }
                    assert_no_motion(&inner, None, "Replay");
                }
            }
            MotionStartKind::Sequence => {
                for sub in 0..2 {
                    let (sup, stops, _, ep) = make_armed().await;
                    let run_plan = {
                        let mut inner = sup.inner().write().await;
                        let (saved_pose, _) = armd::poses::save(&mut inner, &json!({"name": "seq_p", "positions": INSPECT.to_vec()})).unwrap();
                        let (seq, _) = armd::sequences::save(&mut inner, &json!({
                            "name": "gate_seq",
                            "steps": [{"type": "pose", "pose_id": saved_pose.id}]
                        })).unwrap();
                        armd::sequences::prepare_run(&inner, &json!({"id": seq.id}), ep).unwrap()
                    };
                    let stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(stamp).unwrap();
                    let _ = stops.request();
                    if sub == 0 {
                        assert_stopped(SupervisorInner::begin_sequence_action(adm, None, ep).unwrap_err(), "begin_sequence_action");
                    } else {
                        assert_stopped(armd::sequences::begin(adm, &sup, run_plan).unwrap_err(), "sequences::begin");
                    }
                    assert_no_motion(&inner, None, "Sequence");
                }
            }
            MotionStartKind::CalibHover => {
                let (sup, stops, _, ep) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(
                    SupervisorInner::begin_orchestrated_action(adm, "calib_hover", None, ep).unwrap_err(),
                    "begin_orchestrated_action(calib_hover)",
                );
                assert_no_motion(&inner, None, "CalibHover");
            }
            MotionStartKind::MeasureMultiview => {
                let (sup, stops, _, ep) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(
                    SupervisorInner::begin_orchestrated_action(adm, "measure_multiview", None, ep).unwrap_err(),
                    "begin_orchestrated_action(measure_multiview)",
                );
                assert_no_motion(&inner, None, "MeasureMultiview");
            }
            MotionStartKind::MacroStart => {
                let (sup, stops, _, _) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let input = inner.plan_input().unwrap();
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(SupervisorInner::begin_macro(adm, "grasp", &input, None).unwrap_err(), "MacroStart");
                assert_no_motion(&inner, None, "MacroStart");
            }
            MotionStartKind::MacroChildPath => {
                for sub in 0..2 {
                    let (sup, stops, _, _) = make_armed().await;
                    let parent_stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let input = inner.plan_input().unwrap();
                    let adm0 = inner.check_admission(parent_stamp).unwrap();
                    let macro_id = SupervisorInner::begin_macro(adm0, "grasp", &input, None).unwrap();
                    let path = dummy_path();
                    let adm = inner.check_admission(parent_stamp.for_macro_child()).unwrap();
                    let _ = stops.request();
                    if sub == 0 {
                        assert_stopped(SupervisorInner::install_macro_path(adm, macro_id, &input, path).unwrap_err(), "install_macro_path");
                    } else {
                        assert_stopped(SupervisorInner::install_macro_path_same_side(adm, macro_id, &input, path, Pre::Off, None).unwrap_err(), "install_macro_path_same_side");
                    }
                    assert_no_motion(&inner, Some(macro_id), "MacroChildPath");
                }
            }
            MotionStartKind::MacroChildQuintic => {
                let (sup, stops, _, _) = make_armed().await;
                let parent_stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let input = inner.plan_input().unwrap();
                let adm0 = inner.check_admission(parent_stamp).unwrap();
                let macro_id = SupervisorInner::begin_macro(adm0, "grasp", &input, None).unwrap();
                let limits = inner.config.limits.clone();
                let adm1 = inner.check_admission(parent_stamp.for_macro_child()).unwrap();
                let _ = stops.request();
                assert_stopped(
                    SupervisorInner::install_macro_quintic(adm1, macro_id, INSPECT.to_vec(), &limits).unwrap_err(),
                    "install_macro_quintic",
                );
                assert_no_motion(&inner, Some(macro_id), "MacroChildQuintic");
            }
            MotionStartKind::MacroChildGripper => {
                let greq = GripperRequest { command: GripperCommand::Open, fraction: None, grasp: false, speed: 1.0, timeout_s: Some(2.0), tag: None };
                for sub in 0..4 {
                    let (sup, stops, _, _) = make_armed().await;
                    let parent_stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let input = inner.plan_input().unwrap();
                    let adm0 = inner.check_admission(parent_stamp).unwrap();
                    let macro_id = SupervisorInner::begin_macro(adm0, "grasp", &input, None).unwrap();
                    let adm = inner.check_admission(parent_stamp.for_macro_child()).unwrap();
                    let _ = stops.request();
                    match sub {
                        0 => assert_stopped(SupervisorInner::start_macro_gripper(adm, macro_id, greq.clone()).unwrap_err(), "start_macro_gripper"),
                        1 => assert_stopped(SupervisorInner::start_macro_gripper_within(adm, macro_id, greq.clone(), Some(5.0), true).unwrap_err(), "start_macro_gripper_within"),
                        2 => assert_stopped(SupervisorInner::start_macro_gripper_learning(adm, macro_id, greq.clone(), armd::motion::LearnMode::Calibration).unwrap_err(), "start_macro_gripper_learning"),
                        _ => assert_stopped(SupervisorInner::start_macro_gripper_learning_within(adm, macro_id, greq.clone(), armd::motion::LearnMode::Calibration, Some(5.0), false).unwrap_err(), "start_macro_gripper_learning_within"),
                    }
                    assert_no_motion(&inner, Some(macro_id), "MacroChildGripper");
                }
            }
            MotionStartKind::MacroChildReplay => {
                let (sup, stops, _, ep) = make_armed().await;
                let dir = tempfile::tempdir().unwrap();
                let (macro_id, plan, parent_stamp) = {
                    let mut inner = sup.inner().write().await;
                    inner.episodes = armd::recording::EpisodeStore::new(Some(dir.path().to_path_buf()));
                    let frames = vec![
                        RecordFrame { timestamp: 0.0, observation_state: INSPECT.to_vec(), action: INSPECT.to_vec() },
                        RecordFrame { timestamp: 0.1, observation_state: INSPECT.to_vec(), action: INSPECT.to_vec() },
                    ];
                    let sidecar = EpisodeSidecar {
                        id: "gate_ep_child".into(),
                        dataset: "gate".into(),
                        task: "gate".into(),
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
                    let stamp = inner.current_admission_stamp();
                    let adm0 = inner.check_admission(stamp).unwrap();
                    let id = SupervisorInner::begin_sequence_action(adm0, None, ep).unwrap();
                    let req = ReplayRequest { episode: "gate_ep_child".into(), speed: 1.0, gripper: false, tag: None, allow_stale: true };
                    let inp = inner.replay_input(req, ep).unwrap();
                    (id, armd::replay::plan(inp).unwrap(), stamp)
                };
                let mut inner = sup.inner().write().await;
                let adm = inner.check_admission(parent_stamp.for_macro_child()).unwrap();
                let _ = stops.request();
                assert_stopped(SupervisorInner::install_macro_replay(adm, macro_id, plan).unwrap_err(), "install_macro_replay");
                assert_no_motion(&inner, Some(macro_id), "MacroChildReplay");
            }
            MotionStartKind::Servo => {
                for sub in 0..3 {
                    let (sup, stops, gen, ep) = make_armed().await;
                    let stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(stamp).unwrap();
                    let _ = stops.request();
                    match sub {
                        0 => assert_stopped(SupervisorInner::servo(adm, INSPECT.to_vec(), ep).unwrap_err().into(), "servo"),
                        1 => assert_stopped(SupervisorInner::servo_slice(adm, &INSPECT, ep).unwrap_err().into(), "servo_slice"),
                        _ => assert_stopped(SupervisorInner::authorize_servo_stream(adm, gen).unwrap_err().into(), "authorize_servo_stream"),
                    }
                    assert_no_motion(&inner, None, "Servo");
                }
            }
            MotionStartKind::PolicyShadow => {
                #[cfg(feature = "policy-runtime")]
                {
                    let (sup, stops, gen, ep) = make_armed().await;
                    let stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(stamp).unwrap();
                    let _ = stops.request();
                    let err = SupervisorInner::begin_policy_run(adm, armd::policy_runtime::PolicyRunStart {
                        epoch_id: ep,
                        connection_id: "conn:gate".into(),
                        lease_generation: gen,
                        policy_id: "p_shadow".into(),
                        artifact_digest: "sha256:0000".into(),
                        backend: "mlp".into(),
                        mode: armd::policy_runtime::PolicyMode::Shadow,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    }).unwrap_err();
                    assert_stopped(err, "begin_policy_run(Shadow)");
                    assert_no_motion(&inner, None, "PolicyShadow");
                }
            }
            MotionStartKind::PolicyLive => {
                #[cfg(feature = "policy-runtime")]
                {
                    let (sup, stops, gen, ep) = make_armed().await;
                    let stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(stamp).unwrap();
                    let _ = stops.request();
                    let err = SupervisorInner::begin_policy_run(adm, armd::policy_runtime::PolicyRunStart {
                        epoch_id: ep,
                        connection_id: "conn:gate".into(),
                        lease_generation: gen,
                        policy_id: "p_live".into(),
                        artifact_digest: "sha256:0000".into(),
                        backend: "mlp".into(),
                        mode: armd::policy_runtime::PolicyMode::Live,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: true,
                        verified_release_gate: None,
                    }).unwrap_err();
                    assert_stopped(err, "begin_policy_run(Live)");
                    assert_no_motion(&inner, None, "PolicyLive");
                }
            }
            MotionStartKind::GravityComp => {
                let (sup, stops, _, _) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(
                    SupervisorInner::enter_gravity_comp(adm, GravityCompRequest { scale: None, damping_kd: None }).unwrap_err(),
                    "enter_gravity_comp",
                );
                assert_no_motion(&inner, None, "GravityComp");
            }
            MotionStartKind::Gripper => {
                let greq = GripperRequest { command: GripperCommand::Open, fraction: None, grasp: false, speed: 1.0, timeout_s: Some(2.0), tag: None };
                for sub in 0..2 {
                    let (sup, stops, _, ep) = make_armed().await;
                    let stamp = sup.capture_admission_stamp();
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(stamp).unwrap();
                    let _ = stops.request();
                    if sub == 0 {
                        assert_stopped(SupervisorInner::start_gripper(adm, greq.clone(), ep).unwrap_err(), "start_gripper");
                    } else {
                        assert_stopped(SupervisorInner::start_gripper_with_baseline(adm, greq.clone(), ep, armd::supervisor::GripperBaselineCmd::Reset).unwrap_err(), "start_gripper_with_baseline");
                    }
                    assert_no_motion(&inner, None, "Gripper");
                }
            }
            MotionStartKind::GripperCalibrate => {
                let (sup, stops, _, ep) = make_armed().await;
                let s1 = sup.capture_admission_stamp();
                let s2 = sup.capture_admission_stamp();
                {
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(s1).unwrap();
                    let _ = stops.request();
                    assert_stopped(
                        armd::gripper_calib::begin_calibration(adm, &sup, ep, None).unwrap_err(),
                        "gripper_calib::begin_calibration",
                    );
                    assert_no_motion(&inner, None, "GripperCalibrate(begin)");
                }
                assert_stopped(
                    armd::gripper_calib::start_calibration(&sup, s2).await.unwrap_err(),
                    "gripper_calib::start_calibration",
                );
                let inner = sup.inner().read().await;
                assert_no_motion(&inner, None, "GripperCalibrate(start)");
            }
            MotionStartKind::GripperZeroCheck => {
                let (sup, stops, _, ep) = make_armed().await;
                let stamp = sup.capture_admission_stamp();
                let mut inner = sup.inner().write().await;
                let adm = inner.check_admission(stamp).unwrap();
                let _ = stops.request();
                assert_stopped(
                    SupervisorInner::start_gripper_zero_check(adm, &json!({}), ep).unwrap_err(),
                    "start_gripper_zero_check",
                );
                assert_no_motion(&inner, None, "GripperZeroCheck");
            }
            MotionStartKind::TorqueEnable => {
                // Direct owner-lock & async facade check: stale stamp refuses enable_torque without
                // arming, while unstamped disable_torque remains allowed after a Stop.
                let mut cfg = ArmConfig::rebot_dm();
                cfg.lease_timeout_ms = 30_000;
                let sup = Arc::new(ArmSupervisor::new(cfg));
                let stops = armd::rt_core::urgent::StopRequests::new();
                sup.inner().write().await.attach_stop_requests(stops.clone());
                let _gen = sup.acquire_lease("conn:torque-gate").await.unwrap();
                let s1 = sup.capture_admission_stamp();
                let s2 = sup.capture_admission_stamp();
                {
                    let mut inner = sup.inner().write().await;
                    let adm = inner.check_admission(s1).unwrap();
                    let _ = stops.request();
                    assert_stopped(ArmError::from(SupervisorInner::enable_torque(adm).unwrap_err()), "enable_torque(inner)");
                    assert!(!inner.is_torqued, "stale enable_torque must not enable torque");
                }
                assert_stopped(sup.enable_torque(s2).await.unwrap_err(), "enable_torque(sup)");
                assert!(!sup.get_observation().await.is_torqued);

                // Enable cleanly with fresh stamp, then verify disable_torque stays unstamped after Stop.
                {
                    let mut inner = sup.inner().write().await;
                    inner.authorized_stop();
                }
                let fresh_stamp = sup.capture_admission_stamp();
                sup.enable_torque(fresh_stamp).await.unwrap();
                assert!(sup.get_observation().await.is_torqued);
                {
                    let mut inner = sup.inner().write().await;
                    assert!(inner.authorized_stop());
                    inner.disable_torque().expect("disable_torque stays unstamped after Stop");
                    assert!(!inner.is_torqued);
                }

                // End-to-end WS /api/v1/torque and /api/v1/arm (same path as calibration wizard):
                // enable admitted before Stop is refused under owner lock; disable admitted before
                // Stop still succeeds as a stop-direction action.
                let sup_ws = Arc::new(ArmSupervisor::new(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }));
                let addr = serve(sup_ws.clone()).await;
                let (mut ws, gen) = controller(addr).await;
                let conn_id = sup_ws.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
                let mut next_rid = 3000u64;
                for path in ["/api/v1/torque", "/api/v1/arm"] {
                    let ep = sup_ws.get_observation().await.epoch_id;
                    armd::api::ws::set_test_ws_worker_before_lock_paused(&conn_id, true);
                    let en_rid = next_rid;
                    next_rid += 1;
                    send(&mut ws, json!({
                        "type": "command", "request_id": en_rid, "generation": gen, "epoch_id": ep,
                        "path": path, "body": {"enable": true}
                    })).await;
                    wait_until(Duration::from_secs(2), || {
                        armd::api::ws::test_ws_worker_before_lock_blocked_count(&conn_id) >= 1
                    }).await;
                    let stop_rid = next_rid;
                    next_rid += 1;
                    send(&mut ws, json!({
                        "type": "command", "request_id": stop_rid, "generation": gen, "epoch_id": ep,
                        "path": "/api/v1/motion/stop", "body": {}
                    })).await;
                    let stop_ack = next_of(&mut ws, &["command_ack"]).await;
                    assert_eq!(stop_ack["request_id"], stop_rid, "{stop_ack}");
                    armd::api::ws::set_test_ws_worker_before_lock_paused(&conn_id, false);
                    let en_rej = next_of(&mut ws, &["command_ack", "command_reject"]).await;
                    assert_eq!(en_rej["request_id"], en_rid, "{path}: {en_rej}");
                    assert_eq!(en_rej["type"], "command_reject", "{path}: {en_rej}");
                    assert_eq!(en_rej["code"], "STOPPED", "{path}: {en_rej}");
                    assert!(!sup_ws.get_observation().await.is_torqued, "{path} must not arm after Stop");
                }
                // Arm cleanly, then verify WS torque disable admitted before Stop still succeeds.
                let ep = sup_ws.get_observation().await.epoch_id;
                let arm_rid = next_rid;
                next_rid += 1;
                send(&mut ws, json!({
                    "type": "command", "request_id": arm_rid, "generation": gen, "epoch_id": ep,
                    "path": "/api/v1/torque", "body": {"enable": true}
                })).await;
                let arm_ack = next_of(&mut ws, &["command_ack", "command_reject"]).await;
                assert_eq!((arm_ack["request_id"].as_u64(), arm_ack["type"].as_str()), (Some(arm_rid), Some("command_ack")), "{arm_ack}");
                assert!(sup_ws.get_observation().await.is_torqued);

                let ep2 = sup_ws.get_observation().await.epoch_id;
                armd::api::ws::set_test_ws_worker_before_lock_paused(&conn_id, true);
                let dis_rid = next_rid;
                next_rid += 1;
                send(&mut ws, json!({
                    "type": "command", "request_id": dis_rid, "generation": gen, "epoch_id": ep2,
                    "path": "/api/v1/torque", "body": {"enable": false}
                })).await;
                wait_until(Duration::from_secs(2), || {
                    armd::api::ws::test_ws_worker_before_lock_blocked_count(&conn_id) >= 1
                }).await;
                let stop_rid = next_rid;
                send(&mut ws, json!({
                    "type": "command", "request_id": stop_rid, "generation": gen, "epoch_id": ep2,
                    "path": "/api/v1/motion/stop", "body": {}
                })).await;
                let stop_ack = next_of(&mut ws, &["command_ack"]).await;
                assert_eq!(stop_ack["request_id"], stop_rid, "{stop_ack}");
                armd::api::ws::set_test_ws_worker_before_lock_paused(&conn_id, false);
                let dis_ack = next_of(&mut ws, &["command_ack", "command_reject"]).await;
                assert_eq!((dis_ack["request_id"].as_u64(), dis_ack["type"].as_str()), (Some(dis_rid), Some("command_ack")), "disable must remain unstamped after Stop: {dis_ack}");
                assert!(!sup_ws.get_observation().await.is_torqued);
            }
        }
    }
    assert_eq!(covered.len(), MotionStartKind::ALL.len(), "every MotionStartKind must be tested");

    // End-to-end WS policy/start race (round-3 finding): admit policy/start, apply urgent Stop
    // while worker is loading (and also when paused before inner.write), verify STOPPED & no policy run.
    #[cfg(feature = "policy-runtime")]
    {
        use armd::api::create_router_with_sandbox;
        use armd::api::sandbox::SandboxState;
        use armd::policy_runtime::{encode_rmlp_bytes, Activation, MlpLayerSpec};

        let mut cfg = ArmConfig::default();
        cfg.lease_timeout_ms = 15_000;
        let jnames: Vec<&str> = cfg.limits.iter().map(|l| l.name.as_str()).collect();
        let dir = tempfile::tempdir().unwrap();
        let pack_dir = dir.path().join("policies").join("gate_pol");
        std::fs::create_dir_all(&pack_dir).unwrap();
        let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
        std::fs::write(pack_dir.join("model.rmlp"), encode_rmlp_bytes(&layers).unwrap()).unwrap();
        std::fs::write(
            pack_dir.join("policy.json"),
            serde_json::to_vec(&json!({
                "format": "rebot-onnx-policy/v1",
                "id": "gate_pol",
                "name": "gate_pol",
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
        sandbox.set_policy_load_delay_ms(120);
        let sup = Arc::new(ArmSupervisor::new(cfg));
        tokio::spawn(async move {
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
            // Send policy/start (admitted at stop_gen=0), wait until loading starts, then send urgent Stop.
            send(&mut ws, json!({
                "type": "command", "request_id": 1001, "generation": gen, "epoch_id": ep,
                "path": "/api/v1/action/policy/start",
                "body": {"policy_id": "gate_pol", "mode": "shadow"}
            })).await;
            tokio::time::sleep(Duration::from_millis(30)).await;
            send(&mut ws, json!({
                "type": "command", "request_id": 1002, "generation": gen, "epoch_id": ep,
                "path": "/api/v1/motion/stop", "body": {}
            })).await;

            let mut saw_stop_ack = false;
            let mut saw_policy_stopped = false;
            let deadline = Instant::now() + Duration::from_secs(3);
            while !(saw_stop_ack && saw_policy_stopped) && Instant::now() < deadline {
                let msg = next_of(&mut ws, &["command_ack", "command_reject"]).await;
                if msg["request_id"] == 1002 {
                    assert_eq!(msg["type"], "command_ack", "{msg}");
                    assert!(msg["stop_generation"].as_u64().unwrap_or(0) >= 1, "{msg}");
                    saw_stop_ack = true;
                } else if msg["request_id"] == 1001 {
                    assert_eq!(msg["type"], "command_reject", "{msg}");
                    assert_eq!(msg["code"], "STOPPED", "{msg}");
                    saw_policy_stopped = true;
                }
            }
            assert!(saw_stop_ack && saw_policy_stopped, "stop={saw_stop_ack} policy={saw_policy_stopped}");
            assert!(
                sup.get_observation().await.policy.as_ref().is_none_or(|p| !p.active),
                "policy must NOT start after Stop"
            );
        }).await.unwrap();
    }

    // Also verify lease_gen mismatch -> LEASE_LOST and estop_epoch mismatch -> ESTOP_ACTIVE / EPOCH_MISMATCH.
    {
        let (sup, _stops, gen, ep) = make_armed().await;
        let mut inner = sup.inner().write().await;
        let sg = inner.current_stop_gen();
        let err_lease = inner.check_admission(AdmissionStamp {
            stop_gen: sg, estop_epoch: ep, lease_gen: gen + 1, connection_id: 0,
            request_id: armd::supervisor::next_admission_request_id(),
        }).unwrap_err();
        assert_eq!(ApiError::from(ArmError::from(err_lease)).code.as_deref(), Some("LEASE_LOST"));
        let err_ep = inner.check_admission(AdmissionStamp {
            stop_gen: sg, estop_epoch: ep + 9, lease_gen: gen, connection_id: 0,
            request_id: armd::supervisor::next_admission_request_id(),
        }).unwrap_err();
        assert_eq!(ApiError::from(ArmError::from(err_ep)).code.as_deref(), Some("EPOCH_MISMATCH"));
        drop(inner);
        let _ = sup.trigger_e_stop_checked().await.unwrap();
        let mut inner = sup.inner().write().await;
        let err_estop = inner.check_admission(AdmissionStamp {
            stop_gen: sg, estop_epoch: ep, lease_gen: gen, connection_id: 0,
            request_id: armd::supervisor::next_admission_request_id(),
        }).unwrap_err();
        assert_eq!(ApiError::from(ArmError::from(err_estop)).code.as_deref(), Some("ESTOP_ACTIVE"));
    }
    let _ = BacklashRequest::Profile;
}

// 16. Single start_motion(admitted, op) wrapper contract & static non-resampling / signature audit.
#[test]
fn start_motion_wrapper_enforces_stamp_and_no_motion_entry_point_resamples() {
    use armd::api::rest::ApiError;
    use armd::{AdmissionStamp, Admitted, MotionStartKind, MotionStartOp};

    struct CountedOp {
        kind: MotionStartKind,
        executed: Arc<AtomicBool>,
    }

    impl MotionStartOp for CountedOp {
        type Output = AdmissionStamp;
        fn kind(&self) -> MotionStartKind { self.kind }
        fn execute(self, admitted: Admitted<'_>) -> Result<Self::Output, ArmError> {
            self.executed.store(true, Ordering::SeqCst);
            Ok(admitted.stamp())
        }
    }

    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
    let stops = armd::rt_core::urgent::StopRequests::new();
    inner.attach_stop_requests(stops.clone());
    let gen = inner.acquire_lease("conn:op").unwrap();
    let stamp = inner.current_admission_stamp();
    assert_eq!(stamp.lease_gen, gen);

    // Valid stamp produces single-use Admitted, runs `execute`, and returns the validated stamp.
    let ran = Arc::new(AtomicBool::new(false));
    let admitted = inner.check_admission(stamp).unwrap();
    let out = SupervisorInner::start_motion(admitted, CountedOp { kind: MotionStartKind::Jog, executed: ran.clone() }).unwrap();
    assert!(ran.load(Ordering::SeqCst));
    assert_eq!(out, stamp);

    // Second use of the same copyable stamp MUST be refused with STAMP_REUSED.
    let err_reuse = inner.check_admission(stamp).unwrap_err();
    assert_eq!(ApiError::from(ArmError::from(err_reuse)).code.as_deref(), Some("STAMP_REUSED"));

    // Even an Admitted created before a lock-free Stop is refused after Stop and NEVER invokes `execute`.
    let stamp_before_stop = inner.current_admission_stamp();
    let stamp_check_after_stop = inner.current_admission_stamp();
    let stale_admitted = inner.check_admission(stamp_before_stop).unwrap();
    let _ = stops.request();
    let ran_stop = Arc::new(AtomicBool::new(false));
    let err = SupervisorInner::start_motion(stale_admitted, CountedOp { kind: MotionStartKind::PolicyLive, executed: ran_stop.clone() }).unwrap_err();
    assert!(!ran_stop.load(Ordering::SeqCst), "execute must NOT run on stale stop_gen");
    assert_eq!(ApiError::from(err).code.as_deref(), Some("STOPPED"));
    assert_eq!(ApiError::from(ArmError::from(inner.check_admission(stamp_check_after_stop).unwrap_err())).code.as_deref(), Some("STOPPED"));

    // Stale lease_gen refuses at check_admission with LEASE_LOST.
    let fresh = inner.current_admission_stamp();
    let err = inner.check_admission(AdmissionStamp { lease_gen: fresh.lease_gen + 1, ..fresh }).unwrap_err();
    assert_eq!(ApiError::from(ArmError::from(err)).code.as_deref(), Some("LEASE_LOST"));

    // Static audit via shared `tests/common/source_scan.rs` (`#[cfg(test)]`-aware production corpus).
    let manifest_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let required_signatures = [
        ("src/supervisor/driver_transitions/enable_prepare.rs", "pub fn enable_torque("),
        ("src/supervisor/driver_transitions/torque_off_gate.rs", "pub(crate) fn begin_enable_torque_transition_with_seq("),
        ("src/supervisor/motion.rs", "pub fn jog("),
        ("src/supervisor/motion.rs", "pub fn jog_action("),
        ("src/supervisor/motion.rs", "pub fn jog_action_with_speed_scale("),
        ("src/supervisor/motion.rs", "pub(crate) fn start_quintic("),
        ("src/supervisor/motion.rs", "pub fn install_path("),
        ("src/supervisor/motion.rs", "pub fn install_joint_goal("),
        ("src/supervisor/motion.rs", "pub fn start_path_motion_slice("),
        ("src/supervisor/actions/lifecycle.rs", "pub fn unload_action("),
        ("src/supervisor/actions/macros.rs", "pub fn begin_macro("),
        ("src/supervisor/actions/macros.rs", "pub fn begin_sequence_action("),
        ("src/supervisor/actions/macros.rs", "pub fn begin_orchestrated_action("),
        ("src/supervisor/actions/macros.rs", "pub fn install_macro_path("),
        ("src/supervisor/actions/macros.rs", "pub fn start_macro_gripper("),
        ("src/supervisor/actions/macros.rs", "pub fn start_macro_gripper_learning("),
        ("src/supervisor/actions/macros.rs", "pub fn start_macro_gripper_learning_within("),
        ("src/supervisor/actions/macros.rs", "pub fn install_macro_quintic("),
        ("src/supervisor/actions/gripper_reconcile.rs", "pub fn start_gripper("),
        ("src/supervisor/actions/gripper_reconcile.rs", "pub fn start_gripper_with_baseline("),
        ("src/supervisor/actions/gripper_reconcile.rs", "pub fn start_gripper_zero_check("),
        ("src/gripper_calib.rs", "pub fn begin_calibration("),
        ("src/supervisor/streams/mod.rs", "pub fn servo("),
        ("src/supervisor/streams/policy.rs", "pub fn begin_policy_run("),
        ("src/supervisor/streams/targets.rs", "pub fn authorize_servo_stream("),
        ("src/gravity_comp.rs", "pub fn enter_gravity_comp("),
        ("src/poses.rs", "pub fn move_to_pose("),
        ("src/poses.rs", "pub fn start_action("),
        ("src/replay.rs", "pub fn install_replay("),
        ("src/replay.rs", "pub fn install_macro_replay("),
        ("src/replay.rs", "pub fn start_replay("),
        ("src/replay.rs", "pub fn start_replay_motion("),
    ];
    let (audited_files, checked_sigs, test_only_n) =
        source_scan::audit_supervisor_admission_stamps(manifest_dir, &required_signatures);
    assert!(audited_files >= 25, "expected >= 25 audited production files, got {audited_files}");
    assert_eq!(checked_sigs, 32, "all 32 Admitted motion-start signatures must be verified");
    assert!(test_only_n >= 6, "all split test-only supervisor/driver/executor modules must be verified");
}

// 17. Item 2 (E-stop intake): off-reader auth, bounded O(1) registry, and urgent replies flushed
//     BEFORE fatal error + Close when a blocked writer recovers, or E-stop visible in CloseFrame
//     reason when a blocked writer never recovers within bounded grace.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn estop_intake_blocked_writer_recovers_vs_never_recovers_and_off_reader_auth() {
    use futures_util::StreamExt;
    use tokio_tungstenite::tungstenite::Message;

    // (a) Blocked writer that RECOVERS before grace: queued E-stop & Stop replies MUST arrive
    //     BEFORE the fatal OUTBOUND_QUEUE_FULL error frame and BEFORE Close.
    {
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, gen) = controller(addr).await;
        let conn_id = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
        let _guard = WriteHookGuard(conn_id.clone());
        let ep0 = sup.get_observation().await.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        let ep = sup.get_observation().await.epoch_id;

        armd::api::ws::set_test_ws_write_paused(&conn_id, true);
        // Trigger one ordinary reply so writer enters `write_ws_frame` and blocks.
        send(&mut ws, json!({"type": "command", "request_id": 7000, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/jog", "body": {"target_positions": [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "duration_secs": 0.5}})).await;
        wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn_id) >= 1).await;

        // Send urgent Stop + urgent E-stop while writer is blocked.
        send(&mut ws, json!({"type": "command", "request_id": 7001, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/stop", "body": {}})).await;
        let t_estop = Instant::now();
        send(&mut ws, json!({"type": "estop"})).await;
        wait_until(Duration::from_millis(80), || sup.e_stop_latched.load(Ordering::SeqCst)).await;
        assert!(t_estop.elapsed() < Duration::from_millis(80), "E-stop did not latch immediately");
        wait_until(Duration::from_secs(1), || sup.inner().try_read().is_ok_and(|g| *g.safety.state() == SafetyState::EStop)).await;

        // Overflow ordinary outbound queue (64 capacity + extra) to trigger FatalClose::outbound_queue_full().
        for k in 0..70u64 {
            send(&mut ws, json!({"type": "command", "request_id": 7100 + k, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/jog", "body": {}})).await;
        }
        tokio::time::sleep(Duration::from_millis(30)).await;

        // Writer recovers within grace: urgent replies MUST flush BEFORE fatal error and Close.
        armd::api::ws::set_test_ws_write_paused(&conn_id, false);
        let mut estop_idx: Option<usize> = None;
        let mut stop_idx: Option<usize> = None;
        let mut fatal_idx: Option<usize> = None;
        let mut close_idx: Option<usize> = None;
        let mut idx = 0usize;
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut seen_frames = Vec::new();
        while Instant::now() < deadline {
            match tokio::time::timeout(Duration::from_secs(1), ws.next()).await {
                Ok(Some(Ok(Message::Text(text)))) => {
                    let v: serde_json::Value = serde_json::from_str(&text).unwrap();
                    seen_frames.push(format!("{idx}:Text({})", v.get("type").and_then(|t| t.as_str()).unwrap_or("obs")));
                    if v["type"] == "epoch_sync" && v["safety_state"] == "EStop" && estop_idx.is_none() {
                        estop_idx = Some(idx);
                    }
                    if (v["type"] == "command_ack" || v["type"] == "command_reject") && v["request_id"] == 7001 && stop_idx.is_none() {
                        stop_idx = Some(idx);
                    }
                    if v["type"] == "error" && v["code"] == "OUTBOUND_QUEUE_FULL" && fatal_idx.is_none() {
                        fatal_idx = Some(idx);
                    }
                    idx += 1;
                }
                Ok(Some(Ok(Message::Close(cf)))) => {
                    seen_frames.push(format!("{idx}:Close({cf:?})"));
                    close_idx = Some(idx);
                    break;
                }
                Ok(other) => {
                    seen_frames.push(format!("{idx}:Other({other:?})"));
                    break;
                }
                Err(_) => {
                    seen_frames.push("TIMEOUT".into());
                    break;
                }
            }
        }
        let ei = estop_idx.unwrap_or_else(|| panic!("E-stop epoch_sync must be delivered when writer recovers; seen={seen_frames:?}"));
        let si = stop_idx.unwrap_or_else(|| panic!("Stop reply must be delivered when writer recovers; seen={seen_frames:?}"));
        let fi = fatal_idx.unwrap_or_else(|| panic!("fatal OUTBOUND_QUEUE_FULL error frame must be delivered; seen={seen_frames:?}"));
        let ci = close_idx.unwrap_or_else(|| panic!("Close frame must follow fatal error frame; seen={seen_frames:?}"));
        assert!(ei < fi && fi < ci, "expected estop({ei}) < fatal({fi}) < close({ci})");
        assert!(si < fi && fi < ci, "expected stop({si}) < fatal({fi}) < close({ci})");
        assert!(sup.e_stop_latched.load(Ordering::SeqCst));
        assert_eq!(*sup.inner().read().await.safety.state(), SafetyState::EStop);
    }

    // (b1) Blocked writer that NEVER recovers (write timeout): E-stop still latches immediately
    //      and client sees ESTOP_LATCHED in the CloseFrame reason after bounded grace.
    {
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, gen) = controller(addr).await;
        let conn_id = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
        let _guard = WriteHookGuard(conn_id.clone());
        let ep = sup.get_observation().await.epoch_id;

        armd::api::ws::set_test_ws_write_timeout(&conn_id, Some(Duration::from_millis(120)));
        armd::api::ws::set_test_ws_write_paused(&conn_id, true);
        send(&mut ws, json!({"type": "command", "request_id": 8000, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}})).await;
        wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn_id) >= 1).await;

        send(&mut ws, json!({"type": "estop"})).await;
        wait_until(Duration::from_millis(80), || sup.e_stop_latched.load(Ordering::SeqCst)).await;
        wait_until(Duration::from_secs(1), || sup.inner().try_read().is_ok_and(|g| *g.safety.state() == SafetyState::EStop)).await;

        // Never unpause writer: connection must close after grace with ESTOP_LATCHED in CloseFrame reason.
        let mut close_reason: Option<String> = None;
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            match tokio::time::timeout(Duration::from_millis(500), ws.next()).await {
                Ok(Some(Ok(Message::Close(Some(cf))))) => {
                    close_reason = Some(cf.reason.to_string());
                    break;
                }
                Ok(Some(Ok(_))) => {}
                _ => break,
            }
        }
        let reason = close_reason.expect("client must observe CloseFrame reason when blocked writer times out");
        assert!(reason.contains("ESTOP_LATCHED"), "expected ESTOP_LATCHED in close reason, got {reason:?}");
        assert!(sup.e_stop_latched.load(Ordering::SeqCst));
        assert_eq!(*sup.inner().read().await.safety.state(), SafetyState::EStop);
        wait_until(Duration::from_secs(1), || sup.inner().try_read().is_ok_and(|g| g.active_lease.is_none())).await;
    }

    // (b2) Blocked writer that NEVER recovers + fatal overflow: E-stop latched and visible in CloseFrame reason.
    {
        let (addr, sup) = spawn_server(ArmConfig { lease_timeout_ms: 15_000, ..ArmConfig::rebot_dm() }).await;
        let (mut ws, gen) = controller(addr).await;
        let conn_id = sup.inner().read().await.active_lease.as_ref().unwrap().client_id.clone();
        let _guard = WriteHookGuard(conn_id.clone());
        let ep = sup.get_observation().await.epoch_id;

        armd::api::ws::set_test_ws_write_timeout(&conn_id, Some(Duration::from_millis(140)));
        armd::api::ws::set_test_ws_write_paused(&conn_id, true);
        send(&mut ws, json!({"type": "command", "request_id": 8100, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}})).await;
        wait_until(Duration::from_secs(1), || armd::api::ws::test_ws_writer_blocked_count(&conn_id) >= 1).await;

        send(&mut ws, json!({"type": "estop"})).await;
        wait_until(Duration::from_millis(80), || sup.e_stop_latched.load(Ordering::SeqCst)).await;
        for k in 0..70u64 {
            send(&mut ws, json!({"type": "command", "request_id": 8101 + k, "generation": gen, "epoch_id": ep, "path": "/api/v1/motion/jog", "body": {}})).await;
        }

        let mut close_reason: Option<String> = None;
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            match tokio::time::timeout(Duration::from_millis(500), ws.next()).await {
                Ok(Some(Ok(Message::Close(Some(cf))))) => {
                    close_reason = Some(cf.reason.to_string());
                    break;
                }
                Ok(Some(Ok(_))) => {}
                _ => break,
            }
        }
        let reason = close_reason.expect("client must observe CloseFrame reason on fatal close while permanently blocked");
        assert!(reason.contains("ESTOP_LATCHED"), "expected ESTOP_LATCHED in close reason, got {reason:?}");
        assert!(sup.e_stop_latched.load(Ordering::SeqCst));
        wait_until(Duration::from_secs(1), || sup.inner().try_read().is_ok_and(|g| g.active_lease.is_none())).await;
    }

    // (c) Off-reader auth task: auth messages succeed via dedicated `auth_task`, never blocking reader.
    {
        let auth = OperatorAuth::enforced("1234", 300);
        let (tok, _) = auth.unlock("1234").unwrap();
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            axum::serve(listener, armd::create_router_with_auth(sup, auth)).await.unwrap();
        });
        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        let ack = ws_reply(&mut ws, json!({"type": "auth", "seq": 7, "token": tok}), &["auth_ack"]).await;
        assert_eq!(ack["seq"], 7, "{ack}");
        assert_eq!(ack["role"], "operator", "{ack}");
    }
}
