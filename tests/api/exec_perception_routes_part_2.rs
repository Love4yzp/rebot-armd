
#[tokio::test]
async fn dual_owner_single_view_measure_rest_and_ws_via_read_services() {
    let _vision_guard = VISION_TEST_LOCK.lock().await;
    let http = reqwest::Client::new();
    let detector = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let mut outputs = Vec::new();

    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount.offset_m = Some([0.0, -0.05, 0.02]);
        let setup = cfg.grasp.clone().unwrap();
        let cam = CamModel::assumed(&cfg.arm_model, &setup, &cfg.camera_mount);
        let sup_holder: Arc<Mutex<Option<Arc<ArmSupervisor>>>> = Arc::new(Mutex::new(None));
        // Build supervisor first so the synthetic camera can read it without locking inner.
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = common::INSPECT.to_vec();
            inner.measured_positions = common::INSPECT.to_vec();
            inner.target_positions = common::INSPECT.to_vec();
        }
        *sup_holder.lock().unwrap() = Some(sup.clone());
        let source = Arc::new(SyntheticMeasureSource {
            sup: sup.clone(),
            cam,
            trigger_delay_ms: AtomicU64::new(0),
        });
        let tmp = tempfile::tempdir().unwrap();
        let grasp_deps = GraspDeps {
            source: source.clone(),
            setup_path: Some(tmp.path().join("grasp_setup.json")),
        };
        let calib_deps = CalibrationDeps {
            path: tmp.path().join("calibration.json"),
            backup_dir: tmp.path().join("calib_backups"),
            sessions_dir: tmp.path().join("calib_sessions"),
            setup_path: grasp_deps.setup_path.clone(),
            upstream: detector.clone(),
            vision_timeout: Duration::from_secs(2),
        };
        let router = create_router_calibration_with_auth(
            sup.clone(),
            detector.clone(),
            grasp_deps,
            DiagnosticsState::global(),
            calib_deps,
            OperatorAuth::enforced("123456", 1800),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            let _ = axum::serve(listener, router).await;
        });

        let (exec_h, leg_t) = match owner {
            OwnerKind::Executor => {
                let h = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .unwrap();
                wait_for_service_ready(&sup).await;
                (Some(h), None)
            }
            OwnerKind::Legacy => {
                let s = sup.clone();
                let jh = tokio::spawn(async move {
                    let mut tick = tokio::time::interval(Duration::from_millis(5));
                    loop {
                        tick.tick().await;
                        if s.executor_handle().is_some() {
                            break;
                        }
                        let mut inner = s.inner().write().await;
                        let _ = inner.tick(0.005);
                    }
                });
                wait_for_service_ready(&sup).await;
                (None, Some(jh))
            }
        };

        let base = format!("http://{addr}");
        let tok = unlock_token(&http, addr, "123456").await;

        // REST measure: 403 without token, 200 with token.
        let unauth = http.post(format!("{base}/api/v1/grasp/measure")).json(&json!({})).send().await.unwrap();
        assert_eq!(unauth.status().as_u16(), 403);
        let rest_resp = http
            .post(format!("{base}/api/v1/grasp/measure"))
            .bearer_auth(&tok)
            .json(&json!({"label": "cup"}))
            .send()
            .await
            .unwrap();
        assert_eq!(rest_resp.status().as_u16(), 200);
        let mut rest_json: Value = rest_resp.json().await.unwrap();
        rest_json.as_object_mut().unwrap().remove("age_ms");

        // WS lease-free measure: 403 without auth, 200 after auth, 400 on duplicate request_id.
        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        let rej_auth = common::ws_reply(
            &mut ws,
            json!({"type":"command", "request_id": 1, "path":"/api/v1/grasp/measure", "body":{}}),
            &["command_reject"],
        )
        .await;
        assert_eq!(rej_auth["code"], "OPERATOR_REQUIRED");

        let auth_ack = common::ws_reply(
            &mut ws,
            json!({"type":"auth", "token": tok}),
            &["auth_ack"],
        )
        .await;
        assert_eq!(auth_ack["role"], "operator");

        let mut ws_ack = common::ws_reply(
            &mut ws,
            json!({"type":"command", "request_id": 2, "path":"/api/v1/grasp/measure", "body":{"label":"cup"}}),
            &["command_ack", "command_reject"],
        )
        .await;
        assert_eq!(ws_ack["type"], "command_ack", "{ws_ack}");
        ws_ack.as_object_mut().unwrap().remove("age_ms");

        let dup_rej = common::ws_reply(
            &mut ws,
            json!({"type":"command", "request_id": 2, "path":"/api/v1/grasp/measure", "body":{}}),
            &["command_reject"],
        )
        .await;
        assert_eq!(dup_rej["code"], "INVALID_COMMAND");

        // Causally post-capture motion detection: start a jog while trigger is in flight -> 409 ARM_MOVING.
        let (mut ctrl, gen) = common::controller(addr).await;
        let ep0 = sup.get_observation().await.epoch_id;
        assert_eq!(
            common::rpc(&mut ctrl, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"],
            "command_ack"
        );
        let ep1 = sup.get_observation().await.epoch_id;
        source.trigger_delay_ms.store(120, Ordering::SeqCst);
        let http_m = http.clone();
        let base_m = base.clone();
        let tok_m = tok.clone();
        let meas_fut = tokio::spawn(async move {
            let r = http_m
                .post(format!("{base_m}/api/v1/grasp/measure"))
                .bearer_auth(&tok_m)
                .json(&json!({}))
                .send()
                .await
                .unwrap();
            (r.status().as_u16(), r.json::<Value>().await.unwrap())
        });
        tokio::time::sleep(Duration::from_millis(30)).await;
        let mut target = common::INSPECT.to_vec();
        target[0] += 0.25;
        let jog_ack = common::rpc(
            &mut ctrl,
            gen,
            ep1,
            "/api/v1/motion/jog",
            json!({"target_positions": target, "duration_secs": 0.4}),
        )
        .await;
        assert_eq!(jog_ack["type"], "command_ack", "{jog_ack}");
        let (mv_status, mv_body) = meas_fut.await.unwrap();
        assert_eq!(mv_status, 409, "{owner:?}: {mv_body}");
        assert_eq!(mv_body["code"], "ARM_MOVING", "{owner:?}: {mv_body}");

        if let Some(h) = exec_h {
            h.stop_and_join();
        }
        if let Some(t) = leg_t {
            t.abort();
        }
        outputs.push((rest_json, ws_ack));
    }

    assert_eq!(outputs[0].0, outputs[1].0, "REST /api/v1/grasp/measure must match across Legacy and Executor");
    assert_eq!(outputs[0].1["table_fit"], outputs[1].1["table_fit"]);
    assert_eq!(outputs[0].1["detections"], outputs[1].1["detections"]);
    assert_eq!(outputs[0].1["calibration"], outputs[1].1["calibration"]);

    // Legacy compatibility: a legacy supervisor that ticked once manually (publish_seq == 1) with
    // NO periodic ticker must still satisfy post-capture read_services via fresh synthesis instead
    // of timing out with 503 OBSERVATION_UNAVAILABLE.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount.offset_m = Some([0.0, -0.05, 0.02]);
        let setup = cfg.grasp.clone().unwrap();
        let cam = CamModel::assumed(&cfg.arm_model, &setup, &cfg.camera_mount);
        let sup = Arc::new(ArmSupervisor::new(cfg));
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = common::INSPECT.to_vec();
            inner.measured_positions = common::INSPECT.to_vec();
            inner.target_positions = common::INSPECT.to_vec();
        }
        let _ = sup.tick(0.01).await; // publishes once (publish_seq == 1), no periodic ticker
        assert!(sup.hub().published_seq() >= 1);
        let src = SyntheticMeasureSource {
            sup: sup.clone(),
            cam,
            trigger_delay_ms: AtomicU64::new(0),
        };
        let res = armd::depth_measure::measure(&sup, &src, &json!({"label": "cup"}))
            .await
            .expect("single-manual-tick legacy measure must succeed without timing out");
        assert_eq!(res["detections"].as_array().unwrap().len(), 1);
    }
    assert_eq!(outputs[0].1["camera"], outputs[1].1["camera"]);
}

// ============================================================================
// 6. Multiview REST + home/jog/unload & migrated action REST stubs
// ============================================================================

#[tokio::test]
async fn dual_owner_multiview_and_motion_action_rest_stubs_lease_contract() {
    let http = reqwest::Client::new();
    let detector = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let mut results = Vec::new();

    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let run = spawn_owner(
            owner,
            ArmConfig::rebot_dm(),
            detector.clone(),
            None,
            Arc::new(DummySource),
            OperatorAuth::enforced("123456", 1800),
            None,
            None,
        )
        .await;
        let base = format!("http://{}", run.addr);
        let tok = unlock_token(&http, run.addr, "123456").await;

        let stubs: &[(&str, Value, bool)] = &[
            ("/api/v1/motion/jog", json!({"target_positions": [0,0,0,0,0,0,0]}), false),
            ("/api/v1/motion/home", json!({}), false),
            ("/api/v1/motion/unload", json!({}), false),
            ("/api/v1/action/measure_multiview", json!({}), true),
            ("/api/v1/action/move_to", json!({}), false),
            ("/api/v1/action/move_relative", json!({}), false),
            ("/api/v1/action/gripper", json!({}), false),
            ("/api/v1/action/move_to_pose", json!({}), false),
            ("/api/v1/action/place", json!({}), false),
            ("/api/v1/action/replay", json!({}), false),
            ("/api/v1/action/run_sequence", json!({}), false),
            ("/api/v1/mode/gravity_comp", json!({}), true),
        ];

        // 1) Without active lease -> 409 LEASE_REQUIRED (or 403 OPERATOR_REQUIRED if unauth on op-gated).
        let mut without_lease = Vec::new();
        for (path, body, needs_op) in stubs {
            if *needs_op {
                let unauth = http.post(format!("{base}{path}")).json(body).send().await.unwrap();
                assert_eq!(unauth.status().as_u16(), 403, "{owner:?} {path} must require operator");
            }
            let r = http
                .post(format!("{base}{path}"))
                .bearer_auth(&tok)
                .json(body)
                .send()
                .await
                .unwrap();
            let v: Value = r.json().await.unwrap();
            without_lease.push((*path, v["code"].as_str().unwrap().to_string()));
        }

        // 2) With active WS lease -> 409 LEASE_ACTIVE.
        let (_ws, _gen) = common::controller(run.addr).await;
        tokio::time::sleep(Duration::from_millis(25)).await;
        let mut with_lease = Vec::new();
        for (path, body, _) in stubs {
            let r = http
                .post(format!("{base}{path}"))
                .bearer_auth(&tok)
                .json(body)
                .send()
                .await
                .unwrap();
            let v: Value = r.json().await.unwrap();
            with_lease.push((*path, v["code"].as_str().unwrap().to_string()));
        }

        // 3) Remaining LegacyOnly REST route stays 503 EXECUTOR_ROUTING_PENDING on Executor.
        if owner == OwnerKind::Executor {
            let r = common::send_legacy_only_rest_probe(&http, &base, Some(&tok)).await;
            assert_eq!(
                r.status().as_u16(),
                503,
                "{} must fail closed on Executor",
                armd::api::routes::LEGACY_ONLY_REST_PROBE.1
            );
            assert_eq!(r.json::<Value>().await.unwrap()["code"], "EXECUTOR_ROUTING_PENDING");
            // GET /api/v1/diagnostics/power now serves live StateHub telemetry off-thread on Executor.
            let pwr = http.get(format!("{base}/api/v1/diagnostics/power")).send().await.unwrap();
            assert_eq!(pwr.status().as_u16(), 200, "/api/v1/diagnostics/power must be served on Executor");
        }

        results.push((without_lease, with_lease));
    }

    assert_eq!(results[0], results[1]);
    for (p, code) in &results[1].0 {
        assert_eq!(code, "LEASE_REQUIRED", "{p}");
    }
    for (p, code) in &results[1].1 {
        assert_eq!(code, "LEASE_ACTIVE", "{p}");
    }
}

// ============================================================================
// 7. Grasp ActionStatus diagnostics via rt_core::stream patch (dual-owner)
// ============================================================================

struct DualGraspSim {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    object_xy: [f64; 2],
    object_h: f64,
    frame_seq: AtomicU64,
}

impl DetectionSource for DualGraspSim {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        let v = json!({
            "api_version": 2,
            "mode": "yolo",
            "enabled": false,
            "per_request_pipelines": true,
            "available": {"yolo": true, "depth": true},
            "model": {"kind": "segment", "name": "seg"},
            "depth_model": {"metric": true}
        });
        Box::pin(async move { Ok(ModeInfo::parse(Some(&v))) })
    }
    fn trigger_with_focus(
        &self,
        pipelines: &'static [&'static str],
        wait_ms: u64,
        _focus: Option<&grasp::MaskFocus>,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        self.trigger(pipelines, wait_ms)
    }
    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        self.trigger(&["yolo"], 200)
    }
    fn trigger(
        &self,
        pipelines: &[&str],
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let sup = self.sup.clone();
        let cam = self.cam.clone();
        let obj_xy = self.object_xy;
        let obj_h = self.object_h;
        let with_depth = pipelines.contains(&"depth");
        let fid = self.frame_seq.fetch_add(1, Ordering::SeqCst) + 1;
        Box::pin(async move {
            let obs = sup.get_observation().await;
            let env = sup.hub().prep_env().unwrap();
            let pose = env.config.arm_model.fk_f32(&obs.positions).unwrap();
            let target_top = [obj_xy[0], obj_xy[1], obj_h];
            let p_px = cam.project(&pose, &target_top).unwrap_or([cam.cx, cam.cy]);
            let half_w = 24.0;
            let half_h = 18.0;
            let x0 = ((p_px[0] - half_w) / cam.size[0]).clamp(0.05, 0.90);
            let y0 = ((p_px[1] - half_h) / cam.size[1]).clamp(0.05, 0.90);
            let x1 = ((p_px[0] + half_w) / cam.size[0]).clamp(x0 + 0.02, 0.95);
            let y1 = ((p_px[1] + half_h) / cam.size[1]).clamp(y0 + 0.02, 0.95);

            let o = cam.origin(&pose);
            let r = cam.rotation(&pose);
            let z_top = kinematics::dot(&kinematics::sub(&target_top, &o), &kinematics::column(&r, 2)).max(0.08);
            let z_bg = kinematics::dot(&kinematics::sub(&[obj_xy[0], obj_xy[1], 0.0], &o), &kinematics::column(&r, 2)).max(z_top + 0.01);

            let depth = with_depth.then(|| {
                let mut table_samples = Vec::new();
                for row in 0..4 {
                    for col in 0..4 {
                        let u_n = 0.15 + 0.2 * col as f64;
                        let v_n = 0.2 + 0.2 * row as f64;
                        let px = cam.to_px([u_n, v_n]);
                        if let Some(pt) = cam.plane_point(&pose, px, 0.0) {
                            let zc = kinematics::dot(&kinematics::sub(&pt, &o), &kinematics::column(&r, 2));
                            if zc > 0.05 {
                                table_samples.push([u_n, v_n, 1.0 / zc]);
                            }
                        }
                    }
                }
                DepthFrameInfo {
                    metric_model: true,
                    table_samples,
                }
            });

            let det = Detection {
                label: "cup".into(),
                score: 0.95,
                raw_score_valid: true,
                box_norm: [x0, y0, x1, y1],
                angle_deg: Some(12.0),
                angle_conf: Some(0.92),
                grasp_width_px: Some(34.0),
                mask_focus: false,
                disp_fg: with_depth.then_some(1.0 / z_top),
                disp_bg: with_depth.then_some(1.0 / z_bg),
                depth_conf: with_depth.then_some(0.95),
                length_px: Some(48.0),
                jaw_clear: with_depth.then_some(true),
                depth_angle_deg: None,
                depth_angle_conf: None,
                depth_width_px: None,
                contour_norm: None,
            };
            // Gate evidence needs an upstream frame timestamp (W1-GRASP H2).
            let now = Instant::now();
            Ok(Some(DetectionFrame {
                frame_id: fid,
                captured_at: now,
                policy_captured_at: Some(now),
                image_size_px: cam.size,
                detections: vec![det],
                depth,
                model_generation: None,
            }))
        })
    }
}

#[tokio::test]
async fn dual_owner_grasp_action_status_diagnostics_via_stream_patch() {
    let _vision_guard = VISION_TEST_LOCK.lock().await;
    let detector = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let mut finals: Vec<ActionStatus> = Vec::new();

    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let mut cfg = ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        cfg.camera_mount.offset_m = Some([0.0, -0.05, 0.02]);
        cfg.camera_mount.tilt_deg = 0.0;
        // Start from a clean look-down pose directly above a reachable table point [0.30, 0.0].
        let inspect6 = [0.0_f64, -1.167, -1.565, 1.435, 0.0, 0.0];
        let r0 = grasp::look_down(&cfg.arm_model.fk(&inspect6).r);
        let start_pose = kinematics::Pose::new(r0, [0.30, 0.0, 0.25]);
        // Calibrate grip_pixel_norm to the object top point directly under the TCP at approach
        // height (matches tests/test_grasp/main.rs `calibrate_grip` and DualGraspSim's table z=0,
        // object_h=0.05; default [0.5, 0.5] + 50 mm lateral lens offset places the box off-TCP).
        if let Some(ref mut g) = cfg.grasp {
            g.table_z_m = 0.0;
            g.approach_height_m = 0.20;
            g.approach_speed_mps = 0.14;
            g.descend_speed_mps = 0.12;
            g.settle_delay_s = 0.01;
            g.stable_frames = 2;
            g.median_frames = 2;
            g.post_lift_settle_ms = 20;
            g.recentre_height_m = 0.0;
            g.height_sources = vec![grasp::HeightSource::Depth];
            g.width_sources = vec![grasp::WidthSource::Mask];
            g.yaw_sources = vec![grasp::YawSource::Mask, grasp::YawSource::Box];
            let tmp_cam = CamModel::assumed(&cfg.arm_model, g, &cfg.camera_mount);
            let app_pose = kinematics::Pose::new(r0, [0.30, 0.0, g.table_z_m + g.approach_height_m]);
            let grip_px = tmp_cam
                .project(&app_pose, &[0.30, 0.0, 0.05])
                .expect("object top under TCP visible at approach height");
            g.grip_pixel_norm = tmp_cam.to_norm(grip_px);
        }
        // Mock gripper close detects holding cleanly when closing against a virtual object.
        if let Some(ref mut pol) = cfg.gripper_policy {
            pol.holding_mode = armd::model::HoldingMode::PositionGap;
            pol.holding_gap_rad = 0.0; // mock arm reaches closed_rad (gap = 0.0 >= 0.0 => held)
            pol.close_speed_rad_s = Some(2.0);
        }
        if let Some(ref mut dg) = cfg.damiao_gripper {
            dg.close_speed_rad_s = 2.0;
        }
        let setup = cfg.grasp.clone().unwrap();
        let cam = CamModel::assumed(&cfg.arm_model, &setup, &cfg.camera_mount);
        let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
        let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
        let mut start_q6 = inspect6;
        for _ in 0..20 {
            let sol = cfg
                .arm_model
                .solve_dls(&start_pose, &start_q6, &lo, &hi, kinematics::PAR.w);
            start_q6 = sol.q;
            if sol.ok {
                break;
            }
        }
        let start_q = [
            start_q6[0] as f32,
            start_q6[1] as f32,
            start_q6[2] as f32,
            start_q6[3] as f32,
            start_q6[4] as f32,
            start_q6[5] as f32,
            -5.65_f32,
        ];

        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        let obj_xy = {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = start_q.to_vec();
            inner.measured_positions = start_q.to_vec();
            inner.target_positions = start_q.to_vec();
            let pose0 = inner.config.arm_model.fk_f32(&start_q).unwrap();
            let pt = cam.plane_point(&pose0, [cam.cx, cam.cy], 0.0).unwrap();
            [pt[0], pt[1]]
        };
        let sim = Arc::new(DualGraspSim {
            sup: sup.clone(),
            cam: cam.clone(),
            object_xy: obj_xy,
            object_h: 0.05,
            frame_seq: AtomicU64::new(0),
        });
        let tmp = tempfile::tempdir().unwrap();
        let grasp_deps = GraspDeps {
            source: sim.clone(),
            setup_path: Some(tmp.path().join("grasp_setup.json")),
        };
        let calib_deps = CalibrationDeps {
            path: tmp.path().join("calibration.json"),
            backup_dir: tmp.path().join("calib_backups"),
            sessions_dir: tmp.path().join("calib_sessions"),
            setup_path: grasp_deps.setup_path.clone(),
            upstream: detector.clone(),
            vision_timeout: Duration::from_secs(2),
        };
        let router = create_router_calibration_with_auth(
            sup.clone(),
            detector.clone(),
            grasp_deps,
            DiagnosticsState::global(),
            calib_deps,
            OperatorAuth::disabled(),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            let _ = axum::serve(listener, router).await;
        });

        let (exec_h, leg_t) = match owner {
            OwnerKind::Executor => {
                let h = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .unwrap();
                wait_for_service_ready(&sup).await;
                (Some(h), None)
            }
            OwnerKind::Legacy => {
                let s = sup.clone();
                let jh = tokio::spawn(async move {
                    let mut tick = tokio::time::interval(Duration::from_millis(5));
                    loop {
                        tick.tick().await;
                        if s.executor_handle().is_some() {
                            break;
                        }
                        let mut inner = s.inner().write().await;
                        let _ = inner.tick(0.005);
                    }
                });
                wait_for_service_ready(&sup).await;
                (None, Some(jh))
            }
        };

        let (mut ws, gen) = common::controller(addr).await;
        let ep0 = sup.get_observation().await.epoch_id;
        assert_eq!(
            common::rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"],
            "command_ack"
        );
        let ep1 = sup.get_observation().await.epoch_id;

        let ack = common::rpc(
            &mut ws,
            gen,
            ep1,
            "/api/v1/action/grasp",
            json!({"label": "cup", "box_norm": [0.45, 0.45, 0.55, 0.55]}),
        )
        .await;
        assert_eq!(ack["type"], "command_ack", "{owner:?}: {ack}");
        let action_id = ack["action_id"].as_u64().unwrap();

        // Wait for terminal observation on the WS stream (also keeps WS ping/pong alive)
        // and verify GET /api/v1/observation matches it.
        let mut ws_terminal: Option<ActionStatus> = None;
        let dl = Instant::now() + Duration::from_secs(35);
        while Instant::now() < dl {
            if let Ok(Some(Ok(Message::Text(txt)))) =
                tokio::time::timeout(Duration::from_millis(50), ws.next()).await
            {
                if let Ok(v) = serde_json::from_str::<Value>(&txt) {
                    if v.get("type").and_then(Value::as_str) == Some("observation") {
                        if let Some(act_val) = v.get("action").filter(|a| !a.is_null()) {
                            if let Ok(a) = serde_json::from_value::<ActionStatus>(act_val.clone()) {
                                if a.id == action_id && !a.is_running() {
                                    ws_terminal = Some(a);
                                    break;
                                }
                            }
                        }
                    }
                }
            }
            let obs = sup.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == action_id && !a.is_running()) {
                ws_terminal = Some(a);
                break;
            }
        }
        let action = match ws_terminal {
            Some(a) => a,
            None => {
                let latest = sup.get_observation().await.action;
                panic!("{owner:?} grasp {action_id} did not finish; latest={latest:?}");
            }
        };
        assert_eq!(action.state.as_str(), "done", "{owner:?}: {action:?}");

        if owner == OwnerKind::Executor {
            let stats = sup.hub().action_diag_stats();
            assert!(stats.pushed > 0 && stats.dropped == 0, "executor grasp diag stats: {stats:?}");
        }

        if let Some(h) = exec_h {
            h.stop_and_join();
        }
        if let Some(t) = leg_t {
            t.abort();
        }
        finals.push(action);
    }

    let (leg, exec) = (&finals[0], &finals[1]);
    // Core diagnostic parity between Legacy and Executor!
    assert_eq!(leg.phase, exec.phase);
    assert_eq!(leg.progress, exec.progress);
    assert_eq!(leg.holding, exec.holding);
    assert_eq!(leg.height_source, exec.height_source);
    assert_eq!(leg.depth_anchor, exec.depth_anchor);
    assert_eq!(leg.jaw_clear, exec.jaw_clear);
    assert_eq!(leg.align, exec.align);
    assert_eq!(leg.pre_open, exec.pre_open);
    assert_eq!(leg.recentre, exec.recentre);
    assert_eq!(leg.post_lift, exec.post_lift);
    assert_eq!(leg.descend_contact, exec.descend_contact);
    assert!(exec.descend_contact.is_none(), "no contact must leave descend_contact None (absent)");
    assert!(exec.object_height_m.is_some() && leg.object_height_m.is_some());
    assert!(exec.close_height_m.is_some() && leg.close_height_m.is_some());
    assert!(exec.object_depth_m.is_some() && leg.object_depth_m.is_some());
    assert!(exec.grasp_width_m.is_some() && leg.grasp_width_m.is_some());
    assert!(exec.held_width_m.is_some() && leg.held_width_m.is_some());
    assert_eq!(exec.height_estimates.len(), leg.height_estimates.len());
    assert!(!exec.height_estimates.is_empty());
    assert_eq!(exec.yaw_estimates.len(), leg.yaw_estimates.len());
    assert!(!exec.yaw_estimates.is_empty());
    assert_eq!(exec.width_estimates.len(), leg.width_estimates.len());
    assert!(!exec.width_estimates.is_empty());
    assert!(!exec.phase_ms.is_empty(), "phase_ms must be populated on executor");
    assert!(!exec.motions.is_empty(), "motions must be populated on executor");
    assert_eq!(exec.motions.len(), leg.motions.len());

    // Wire JSON check: absent descend_contact must NOT appear as `"descend_contact": false`.
    let exec_json = serde_json::to_value(exec).unwrap();
    assert!(exec_json.get("descend_contact").is_none(), "{exec_json}");
}

// ============================================================================
// 8. ActionDiagPatch stream overflow, atomic estimates, lossless strings & freeze
// ============================================================================

fn blank_action_status(id: u64, state: &str) -> ActionStatus {
    serde_json::from_value(json!({
        "id": id,
        "kind": "grasp",
        "state": state,
        "progress": 0.0,
        "started_at": 0.0,
    }))
    .expect("deserialize blank ActionStatus")
}

#[test]
fn action_diag_stream_overflow_atomic_estimates_lossless_strings_and_terminal_seal() {
    let (_pub, hub) = state_channel(7);
    assert!(std::mem::size_of::<ActionDiagPatch>() <= 128);

    // 1) Lossless >200-byte strings + WorkspaceViolation + Approach + 32-motion cap + absence semantics.
    let long_cid = "c".repeat(220);
    let long_gid = "g".repeat(220);
    let long_reason = "r".repeat(240);
    hub.push_action_workspace_violation(
        10,
        WorkspaceViolationDetail {
            constraint_id: Some(long_cid.clone()),
            geometry_id: Some(long_gid.clone()),
            violation_phase: Some("descend".into()),
            reason: Some(long_reason.clone()),
        },
    );
    let long_hr = hub.intern_action_diag_str(10, &"h".repeat(210));
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 10,
            kind: ActionDiagKind::HeightReason { reason: long_hr },
        })
        .is_ok());
    // DescendContact with contact_height_m: None MUST keep descend_contact == None (absent in JSON).
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 10,
            kind: ActionDiagKind::DescendContact {
                peak_residual_nm: Some([0.4, 0.5]),
                peak_tracking_rad: Some(0.01),
                contact_height_m: None,
            },
        })
        .is_ok());
    // Push 40 MotionDiag entries -> capped at 32.
    for i in 0..40u32 {
        assert!(hub
            .push_action_diag(ActionDiagPatch {
                action_id: 10,
                kind: ActionDiagKind::MotionDiag {
                    phase: ShortLabel::new_truncated("approach"),
                    ms: i,
                    track_mm: 0.5,
                    track_deg: 0.2,
                    goal_mm: 0.1,
                    goal_deg: 0.05,
                    contact: None,
                },
            })
            .is_ok());
    }
    // Approach with >1 flipped joint name, then interrupted by contact.
    hub.push_action_approach(
        10,
        &armd::backlash::Outcome::same_side(&[1, -1, 1, 0, 0, 0], 6, vec!["joint_2".into(), "joint_3".into()]),
    );
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 10,
            kind: ActionDiagKind::Border {
                kind: BorderKind::Shifted,
                shift_px: Some([12.0, -4.0]),
            },
        })
        .is_ok());
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 10,
            kind: ActionDiagKind::PostLift {
                kind: PostLiftKind::Held,
                gripper_gap_rad: None,
            },
        })
        .is_ok());

    let mut action = blank_action_status(10, "done");
    action.phase = Some(armd::model::HolderLabel::new("done"));
    action.progress = 1.0;
    hub.seal_and_attach_action_diag_to_action(&mut action);

    assert_eq!(action.constraint_id.as_deref(), Some(long_cid.as_str()));
    assert_eq!(action.geometry_id.as_deref(), Some(long_gid.as_str()));
    assert_eq!(action.reason.as_deref(), Some(long_reason.as_str()));
    assert_eq!(action.height_reason.as_deref(), Some("h".repeat(210).as_str()));
    assert_eq!(action.motions.len(), 32);
    assert_eq!(action.descend_contact, None);
    assert_eq!(action.descend_peak_residual_nm, Some([0.4, 0.5]));
    assert_eq!(action.approach.as_deref(), Some("same_side"));
    assert_eq!(action.approach_flipped, Some(vec!["joint_2".to_string(), "joint_3".to_string()]));
    assert_eq!(action.border.as_deref(), Some("shifted"));
    assert_eq!(action.border_shift_px, Some([12.0, -4.0]));
    assert_eq!(action.post_lift.as_deref(), Some("held"));
    assert_eq!(action.phase.as_ref().map(|p| p.as_str()), Some("done"));
    assert_eq!(action.progress, 1.0);
    let serialized = serde_json::to_value(&action).unwrap();
    assert!(serialized.get("descend_contact").is_none());

    // 2) Single terminal freeze cutoff: late patches pushed AFTER seal are ignored!
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 10,
            kind: ActionDiagKind::PostLift {
                kind: PostLiftKind::Dropped,
                gripper_gap_rad: Some(0.01),
            },
        })
        .is_ok());
    let mut action_again = blank_action_status(10, "done");
    hub.seal_and_attach_action_diag_to_action(&mut action_again);
    assert_eq!(action_again.post_lift.as_deref(), Some("held"));
    assert_eq!(action_again.gripper_gap_rad, None);

    // 3) Paused consumer overflow + drop-newest loss counters + sequence gaps + atomic estimate staging.
    hub.push_action_estimates(
        20,
        EstimateListKind::Height,
        &[EstimateEntry {
            source: "depth".into(),
            value: Some(0.05),
            used: true,
            record_only: false,
            reason: None,
        }],
    );
    hub.drain_action_diag();

    hub.set_action_diag_consumer_paused_for_tests(true);
    // Fill to cap - 1 so item 0 of the 2-item replacement IS admitted into the ring while item 1
    // overflows with StreamPushError::Full — proving a partially delivered batch never commits.
    for i in 0..(ACTION_DIAG_STREAM_CAP - 1) {
        let r = hub.push_action_diag(ActionDiagPatch {
            action_id: 20,
            kind: ActionDiagKind::Phase {
                phase: ShortLabel::new_truncated("centring"),
                progress: 0.3,
                iteration: Some(i as u32),
                error_px: Some(1.0),
                at: Instant::now(),
            },
        });
        assert!(r.is_ok(), "slot {i} before cap-1 must succeed: {r:?}");
    }
    // Item 0 of 2-item batch fits into the last free slot; item 1 overflows.
    let item0 = hub.push_action_diag(ActionDiagPatch {
        action_id: 20,
        kind: ActionDiagKind::EstimateBatchItem {
            list: EstimateListKind::Height,
            batch_gen: 99,
            index: 0,
            total_len: 2,
            source: ShortLabel::new_truncated("scale"),
            value: Some(0.09),
            used: true,
            record_only: false,
            reason: None,
        },
    });
    assert!(item0.is_ok(), "item 0 must be admitted into the ring: {item0:?}");
    let item1 = hub.push_action_diag(ActionDiagPatch {
        action_id: 20,
        kind: ActionDiagKind::EstimateBatchItem {
            list: EstimateListKind::Height,
            batch_gen: 99,
            index: 1,
            total_len: 2,
            source: ShortLabel::new_truncated("prior"),
            value: Some(0.06),
            used: false,
            record_only: false,
            reason: None,
        },
    });
    assert_eq!(item1, Err(StreamPushError::Full));
    let extra_drop = hub.push_action_diag(ActionDiagPatch {
        action_id: 20,
        kind: ActionDiagKind::CloseHeight { close_height_m: 0.99 },
    });
    assert_eq!(extra_drop, Err(StreamPushError::Full));

    let stats_mid = hub.action_diag_stats();
    assert!(stats_mid.dropped_full >= 2, "{stats_mid:?}");

    hub.set_action_diag_consumer_paused_for_tests(false);
    hub.drain_action_diag();
    // Push one post-gap frame so the consumer observes the exact sequence gap.
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 20,
            kind: ActionDiagKind::CloseHeight { close_height_m: 0.03 },
        })
        .is_ok());
    let mut a20 = blank_action_status(20, "done");
    hub.seal_and_attach_action_diag_to_action(&mut a20);
    let stats_end = hub.action_diag_stats();
    assert!(stats_end.sequence_gaps >= 1 && stats_end.lost_in_gaps >= 2, "{stats_end:?}");
    assert_eq!(a20.close_height_m, Some(0.03));
    // Previous valid estimate list remains intact (no half-replaced list!).
    assert_eq!(a20.height_estimates.len(), 1);
    assert_eq!(a20.height_estimates[0].source, "depth");

    // 4) ApproachKind::Direct roundtrip.
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 30,
            kind: ActionDiagKind::Approach {
                kind: ApproachKind::Direct,
                reason: Some(DiagStr::Inline(ShortLabel::new_truncated("request"))),
                signs: [0; 6],
                signs_len: 0,
                flipped_blob: None,
            },
        })
        .is_ok());
    let mut a30 = blank_action_status(30, "done");
    hub.seal_and_attach_action_diag_to_action(&mut a30);
    assert_eq!(a30.approach.as_deref(), Some("direct"));
    assert_eq!(a30.approach_reason.as_deref(), Some("request"));
    assert!(a30.approach_signs.is_none());

    // 5) RT terminal cutoff recorded BEFORE any reader reads:
    //    - late patch queued after RT termination and before first reader is discarded;
    //    - final phase timing closes at the RT terminal instant (not reader delay);
    //    - successful `done` action includes the `"done": 0` phase_ms entry (Legacy parity).
    let boot = Instant::now();
    hub.set_boot_instant(boot);
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 40,
            kind: ActionDiagKind::Phase {
                phase: ShortLabel::new_truncated("descend"),
                progress: 0.8,
                iteration: None,
                error_px: None,
                at: boot + Duration::from_millis(10),
            },
        })
        .is_ok());
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 40,
            kind: ActionDiagKind::PostLift {
                kind: PostLiftKind::Held,
                gripper_gap_rad: None,
            },
        })
        .is_ok());
    // RT commits terminal at t = 25ms (15ms into "descend") BEFORE any off-RT reader drains!
    hub.record_action_terminal_cutoff_rt(40, Duration::from_millis(25));
    // A worker emits a late patch AFTER RT terminal commit and BEFORE the first reader arrives.
    assert!(hub
        .push_action_diag(ActionDiagPatch {
            action_id: 40,
            kind: ActionDiagKind::PostLift {
                kind: PostLiftKind::Dropped,
                gripper_gap_rad: Some(0.42),
            },
        })
        .is_ok());
    // Simulate a 60ms reader delay before attaching to the terminal ActionStatus.
    std::thread::sleep(Duration::from_millis(60));
    let mut a40 = blank_action_status(40, "done");
    hub.seal_and_attach_action_diag_to_action(&mut a40);
    assert_eq!(a40.post_lift.as_deref(), Some("held"), "late patch after RT cutoff must be dropped");
    assert_eq!(a40.gripper_gap_rad, None);
    assert_eq!(a40.phase_ms.get("descend"), Some(&15), "phase_ms must anchor to RT terminal edge, not reader delay: {:?}", a40.phase_ms);
    assert_eq!(a40.phase_ms.get("done"), Some(&0), "successful done action must include done phase_ms entry");
}
