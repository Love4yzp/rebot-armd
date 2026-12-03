
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_r2_m3_legacy_ws_motor_zero_uses_scalar_gate_only() {
    let cfg = ArmConfig::rebot_dm();
    let home = cfg.home_positions.clone();

    // Part A: Executor WS motor_zero at +0.045 rad/joint (within 0.05 scalar, total_dev 0.27 > 0.22
    // canonical envelope, J2 tau 3.0 > 2.333) MUST SUCCEED via the scalar MotorZeroDisable gate!
    {
        let bus = DmBus::wall_clock();
        bus.with(|s| {
            for i in 0..6 {
                s.motors[i].q = home[i] + 0.045;
                s.motors[i].v = 0.0;
                s.motors[i].timeout_counts = 2000;
            }
            s.motors[1].tau = 3.0;
            s.push_all_fb();
        });
        let drv = make_damiao_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        let exec_handle = sup.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap();

        // Background feedback feeder keeps feedback fresh and builds K=3 scalar window.
        let stop_loop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let loop_stop = Arc::clone(&stop_loop);
        let loop_bus = bus.clone();
        let ticker = tokio::spawn(async move {
            while !loop_stop.load(std::sync::atomic::Ordering::Relaxed) {
                loop_bus.push_all_fb();
                tokio::time::sleep(ms(12)).await;
            }
        });
        tokio::time::sleep(ms(150)).await;

        let tmp_dir = tempfile::tempdir().unwrap();
        let calib_path = tmp_dir.path().join("calibration.json");
        let setup_path = tmp_dir.path().join("grasp_setup.json");
        let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
        let grasp_deps = armd::grasp::GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
        let cal_deps =
            armd::calibration::CalibrationDeps::new(calib_path, Some(setup_path), det_up.clone());
        let app = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            OperatorAuth::disabled(),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            axum::serve(listener, app).await.unwrap();
        });
        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
            .await
            .unwrap();
        ws.send(Message::Text(
            json!({"type": "acquire_lease", "client_id": "w1-r2-m3", "force": false, "seq": 1})
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
        let lease_msg = ws_next_non_state(&mut ws).await;
        assert_eq!(lease_msg["type"], "lease_granted", "lease failed: {lease_msg}");
        let gen = lease_msg["generation"].as_u64().unwrap();
        let epoch = lease_msg["epoch_id"].as_u64().unwrap_or(1);

        ws.send(Message::Text(
            json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": epoch,
                "path": armd::motor_zero::PATH,
                "body": { "joints": [1, 2], "method": "motor", "force": true, "dry_run": false }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let mz_reply = ws_next_non_state(&mut ws).await;
        assert_eq!(
            mz_reply["type"], "command_ack",
            "legacy WS motor_zero at +0.045 rad/joint (within 0.05 scalar) must succeed via scalar MotorZeroDisable gate, got: {mz_reply}"
        );
        assert_eq!(bus.set_zero_count(), 2, "legacy WS motor_zero must emit 2 CMD_SET_ZERO frames");

        stop_loop.store(true, std::sync::atomic::Ordering::Relaxed);
        let _ = ticker.await;
        server.abort();
        let _ = tokio::task::spawn_blocking(move || exec_handle.stop_and_join()).await;
    }

    // Part B: Executor WS motor_zero at J6 = -0.067 (inside 0.08 envelope, outside 0.05 scalar)
    // MUST STILL BE REFUSED with 0 CMD_SET_ZERO!
    {
        let bus = DmBus::wall_clock();
        bus.with(|s| {
            s.motors[5].q = home[5] - 0.067;
            s.motors[5].v = 0.0;
            s.push_all_fb();
        });
        let drv = make_damiao_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        let exec_handle = sup.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap();

        let stop_loop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let loop_stop = Arc::clone(&stop_loop);
        let loop_bus = bus.clone();
        let ticker = tokio::spawn(async move {
            while !loop_stop.load(std::sync::atomic::Ordering::Relaxed) {
                loop_bus.push_all_fb();
                tokio::time::sleep(ms(12)).await;
            }
        });
        tokio::time::sleep(ms(150)).await;

        let tmp_dir = tempfile::tempdir().unwrap();
        let calib_path = tmp_dir.path().join("calibration.json");
        let setup_path = tmp_dir.path().join("grasp_setup.json");
        let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
        let grasp_deps = armd::grasp::GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
        let cal_deps =
            armd::calibration::CalibrationDeps::new(calib_path, Some(setup_path), det_up.clone());
        let app = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            OperatorAuth::disabled(),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            axum::serve(listener, app).await.unwrap();
        });
        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
            .await
            .unwrap();
        ws.send(Message::Text(
            json!({"type": "acquire_lease", "client_id": "w1-r2-m3b", "force": false, "seq": 1})
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
        let lease_msg = ws_next_non_state(&mut ws).await;
        let gen = lease_msg["generation"].as_u64().unwrap();
        let epoch = lease_msg["epoch_id"].as_u64().unwrap_or(1);

        ws.send(Message::Text(
            json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": epoch,
                "path": armd::motor_zero::PATH,
                "body": { "joints": [6], "method": "motor", "force": true, "dry_run": false }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let mz_reply = ws_next_non_state(&mut ws).await;
        assert_eq!(
            mz_reply["type"], "command_reject",
            "legacy WS motor_zero at J6=-0.067 (> 0.05 scalar) must be refused, got: {mz_reply}"
        );
        assert_eq!(mz_reply["code"], "ARM_NOT_AT_RESTING_POSE", "{mz_reply}");
        assert_eq!(bus.set_zero_count(), 0);

        stop_loop.store(true, std::sync::atomic::Ordering::Relaxed);
        let _ = ticker.await;
        server.abort();
        let _ = tokio::task::spawn_blocking(move || exec_handle.stop_and_join()).await;
    }
}
