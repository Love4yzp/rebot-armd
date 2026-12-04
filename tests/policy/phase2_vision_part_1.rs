    use super::*;
    use armd::api::create_router_full_with_sandbox;
    use armd::api::proxy::DetectorUpstream;
    use armd::calibration::CalibrationDeps;
    use armd::diagnostics::DiagnosticsState;
    use armd::grasp::{BoxFuture, Detection, DetectionFrame, DetectionSource, GraspDeps};
    use armd::policy_runtime::{
        load_backend, PolicyVisionFrame, PolicyVisionSource, VisionLayout, VisionSourceKind,
        VisionStalePolicy, VisionTargetLostPolicy, MAX_VISION_STALENESS_MS,
    };

    pub(super) fn make_detection(label: &str, score: f64, box_norm: [f64; 4]) -> Detection {
        Detection {
            label: label.to_string(),
            score,
            raw_score_valid: true,
            box_norm,
            angle_deg: None,
            angle_conf: None,
            grasp_width_px: None,
            mask_focus: false,
            disp_fg: None,
            disp_bg: None,
            depth_conf: None,
            length_px: None,
            jaw_clear: None,
            depth_angle_deg: None,
            depth_angle_conf: None,
            depth_width_px: None, contour_norm: None,
        }
    }

    pub(super) struct MockVisionSource {
        handler: Arc<
            dyn Fn(u64, u64) -> BoxFuture<'static, Result<Option<PolicyVisionFrame>, String>>
                + Send
                + Sync,
        >,
    }

    impl MockVisionSource {
        fn new<F>(f: F) -> Arc<Self>
        where
            F: Fn(u64, u64) -> Result<Option<PolicyVisionFrame>, String> + Send + Sync + 'static,
        {
            Arc::new(Self {
                handler: Arc::new(move |after, wait| {
                    let res = f(after, wait);
                    Box::pin(async move { res })
                }),
            })
        }

        pub(super) fn new_async<F>(f: F) -> Arc<Self>
        where
            F: Fn(u64, u64) -> BoxFuture<'static, Result<Option<PolicyVisionFrame>, String>>
                + Send
                + Sync
                + 'static,
        {
            Arc::new(Self {
                handler: Arc::new(f),
            })
        }
    }

    impl PolicyVisionSource for MockVisionSource {
        fn next_frame<'a>(
            &'a self,
            after_frame_id: u64,
            wait_ms: u64,
        ) -> BoxFuture<'a, Result<Option<PolicyVisionFrame>, String>> {
            (self.handler)(after_frame_id, wait_ms)
        }
    }

    /// Weights matrix [6 x 12]: output[i] = proprio[i] + 0.1 * vision[i]
    pub(super) fn make_12_to_6_layers() -> Vec<MlpLayerSpec> {
        let mut weights = vec![0.0f32; 6 * 12];
        for r in 0..6 {
            weights[r * 12 + r] = 1.0;
            weights[r * 12 + (6 + r)] = 0.1;
        }
        vec![MlpLayerSpec::new(
            12,
            6,
            Activation::None,
            weights,
            vec![0.0; 6],
        )]
    }

    #[test]
    fn vision_manifest_strict_validation() {
        let base_vision = serde_json::json!({
            "format": "rebot-onnx-policy/v1",
            "name": "vis_policy",
            "unit_mode": "rad",
            "action_dim": 6,
            "action_space": "joint_positions",
            "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
            "model_file": "model.rmlp",
            "vision": {
                "source": "detector",
                "layout": "top1_box_norm_v1",
                "max_staleness_ms": 200
            }
        });

        let c = StrictPolicyContract::parse(&serde_json::to_vec(&base_vision).unwrap()).unwrap();
        let vis = c.vision.as_ref().expect("vision spec parsed");
        assert_eq!(vis.source, VisionSourceKind::Detector);
        assert_eq!(vis.layout, VisionLayout::Top1BoxNormV1);
        assert_eq!(vis.target_label, None);
        assert!((vis.min_score - 0.3).abs() < 1e-6);
        assert_eq!(vis.max_staleness_ms, 200);
        assert_eq!(vis.max_sync_skew_ms, 200);
        assert_eq!(vis.on_target_lost, VisionTargetLostPolicy::Hold);
        assert_eq!(vis.on_stale, VisionStalePolicy::Stop);
        assert!(vis.require_model_generation);
        assert_eq!(c.vision_feature_dim(), 6);
        assert_eq!(c.expected_input_dim(), 12);

        // Explicit null vision keeps Phase 1 compatibility.
        let mut null_v = base_vision.clone();
        null_v["vision"] = serde_json::Value::Null;
        let c_null = StrictPolicyContract::parse(&serde_json::to_vec(&null_v).unwrap()).unwrap();
        assert!(c_null.vision.is_none());
        assert_eq!(c_null.vision_feature_dim(), 0);
        assert_eq!(c_null.expected_input_dim(), 6);

        // Full explicit overrides
        let mut full = base_vision.clone();
        full["vision"] = serde_json::json!({
            "source": "detector",
            "layout": "top1_box_norm_v1",
            "target_label": "cube",
            "min_score": 0.65,
            "max_staleness_ms": 500,
            "max_sync_skew_ms": 120,
            "on_target_lost": "zero_features",
            "on_stale": "hold",
            "require_model_generation": false
        });
        let c_full = StrictPolicyContract::parse(&serde_json::to_vec(&full).unwrap()).unwrap();
        let v_full = c_full.vision.unwrap();
        assert_eq!(v_full.target_label.as_deref(), Some("cube"));
        assert!((v_full.min_score - 0.65).abs() < 1e-6);
        assert_eq!(v_full.max_staleness_ms, MAX_VISION_STALENESS_MS);
        assert_eq!(v_full.max_sync_skew_ms, 120);
        assert_eq!(v_full.on_target_lost, VisionTargetLostPolicy::ZeroFeatures);
        assert_eq!(v_full.on_stale, VisionStalePolicy::Hold);
        assert!(!v_full.require_model_generation);

        // Reject invalid variants
        let cases: Vec<serde_json::Value> = vec![
            serde_json::json!("not_an_object"),
            serde_json::json!({"source": "camera", "layout": "top1_box_norm_v1", "max_staleness_ms": 200}),
            serde_json::json!({"source": "detector", "layout": "rgb_chw_v1", "max_staleness_ms": 200}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1"}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 0}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 501}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200, "max_sync_skew_ms": 0}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200, "max_sync_skew_ms": 501}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200, "min_score": -0.01}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200, "min_score": 1.01}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200, "target_label": "   "}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200, "on_target_lost": "ignore"}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200, "on_stale": "zero_features"}),
            serde_json::json!({"source": "detector", "layout": "top1_box_norm_v1", "max_staleness_ms": 200, "require_model_generation": "yes"}),
        ];
        for bad_vis in cases {
            let mut m = base_vision.clone();
            m["vision"] = bad_vis.clone();
            assert!(
                StrictPolicyContract::parse(&serde_json::to_vec(&m).unwrap()).is_err(),
                "expected manifest rejection for vision={bad_vis}"
            );
        }

        // Verify backend input_dim validation against expected_input_dim() (12 vs 6).
        let dir_bad = tempdir().unwrap();
        let layers_6 = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
        write_rmlp_pack(
            dir_bad.path(),
            &["j1", "j2", "j3", "j4", "j5", "j6"],
            "rad",
            &layers_6,
            serde_json::json!({
                "vision": {
                    "source": "detector",
                    "layout": "top1_box_norm_v1",
                    "max_staleness_ms": 200
                }
            }),
        );
        let snap_bad = PolicySnapshot::load_from_dir(dir_bad.path()).unwrap();
        let contract_bad = StrictPolicyContract::parse(&snap_bad.policy_json_bytes).unwrap();
        let err = load_backend(&snap_bad, &contract_bad).err().unwrap();
        assert!(
            matches!(err, PolicyError::DimensionMismatch { expected: 12, actual: 6 }),
            "expected DimensionMismatch(12, 6), got {err:?}"
        );
    }

    #[tokio::test]
    async fn vision_policy_e2e_concatenates_proprio_and_top1_box_features() {
        let dir = tempdir().unwrap();
        let layers = make_12_to_6_layers();
        write_rmlp_pack(
            dir.path(),
            &["j1", "j2", "j3", "j4", "j5", "j6"],
            "rad",
            &layers,
            serde_json::json!({
                "vision": {
                    "source": "detector",
                    "layout": "top1_box_norm_v1",
                    "target_label": "cube",
                    "min_score": 0.4,
                    "max_staleness_ms": 300,
                    "on_target_lost": "hold",
                    "on_stale": "stop",
                    "require_model_generation": true
                }
            }),
        );

        let mut cfg = make_6dof_config();
        cfg.home_positions = vec![0.1, -0.2, 0.3, -0.4, 0.5, -0.6];
        let mut prepared = prepare_policy(dir.path(), &cfg).unwrap();

        // Direct unit check: step_infer without vision must fail on vision policy.
        assert!(matches!(
            prepared.step_infer(&[0.0; 6]),
            Err(PolicyError::DimensionMismatch { expected: 6, actual: 0 })
        ));

        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        let gen = sup.acquire_lease("conn-vis-e2e").await.unwrap();
        let epoch = sup.get_observation().await.epoch_id;
        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-vis-e2e".into(),
                    lease_generation: gen,
                    policy_id: "vis_e2e".into(),
                    artifact_digest: prepared.artifact_digest().to_string(),
                    backend: prepared.backend_name().to_string(),
                    mode: PolicyMode::Shadow,
                    sim_only: false,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: false,
                    verified_release_gate: None,
                })) } }
                .unwrap()
        };

        let next_fid = Arc::new(AtomicUsize::new(41));
        let src = MockVisionSource::new(move |after_id, _wait_ms| {
            let cur = next_fid.load(Ordering::SeqCst) as u64;
            if after_id >= cur {
                return Ok(None);
            }
            Ok(Some(PolicyVisionFrame {
                frame_id: cur,
                captured_at: Some(Instant::now()),
                detections: vec![
                    make_detection("other", 0.99, [0.0, 0.0, 0.1, 0.1]),
                    make_detection("cube", 0.50, [0.1, 0.1, 0.2, 0.2]),
                    make_detection("cube", 0.90, [0.2, 0.3, 0.6, 0.5]),
                ],
                model_generation: Some(7), instance_id: None
            }))
        });

        let runner = spawn_policy_runner(
            sup.clone(),
            action_id,
            prepared,
            25.0,
            compute_policy_deadline(Some(0.20)).unwrap(),
            Some(src),
            None,
        );
        let _ = runner.await;

        let obs = sup.get_observation().await;
        let pol = obs.policy.expect("policy observation present");
        assert_eq!(pol.stop_reason.as_deref(), Some("MAX_SECONDS"));
        assert!(pol.steps > 0);
        assert!(pol.last_vision_age_ms.is_some());
        assert_eq!(pol.vision_frame_id, Some(41));

        // Expected vision features for [0.2, 0.3, 0.6, 0.5] score 0.9:
        // [present=1.0, cx=0.4, cy=0.4, w=0.4, h=0.2, score=0.9]
        // Expected output[i] = home_positions[i] + 0.1 * vision[i]
        let expected_vis = [1.0f32, 0.4, 0.4, 0.4, 0.2, 0.9];
        let got = pol.last_shadow_target.expect("last_shadow_target present");
        for i in 0..6 {
            let exp = cfg.home_positions[i] + 0.1 * expected_vis[i];
            assert!(
                (got[i] - exp).abs() < 1e-5,
                "target[{i}] got={} expected={exp}",
                got[i]
            );
        }

        // Also test missing vision_source -> immediate VISION_UNAVAILABLE
        let prepared2 = prepare_policy(dir.path(), &cfg).unwrap();
        let sup2 = Arc::new(ArmSupervisor::new(cfg.clone()));
        let gen2 = sup2.acquire_lease("conn-vis-unavail").await.unwrap();
        let epoch2 = sup2.get_observation().await.epoch_id;
        let action_id2 = {
            let mut inner = sup2.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch2,
                    connection_id: "conn-vis-unavail".into(),
                    lease_generation: gen2,
                    policy_id: "vis_unavail".into(),
                    artifact_digest: prepared2.artifact_digest().to_string(),
                    backend: prepared2.backend_name().to_string(),
                    mode: PolicyMode::Shadow,
                    sim_only: false,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: false,
                    verified_release_gate: None,
                })) } }
                .unwrap()
        };
        let runner2 = spawn_policy_runner(sup2.clone(), action_id2, prepared2, 25.0, None, None, None);
        let _ = runner2.await;
        let inner2 = sup2.inner().read().await;
        assert_eq!(inner2.last_action.as_ref().unwrap().state, "failed");
        assert_eq!(
            inner2.policy_observation().unwrap().stop_reason.as_deref(),
            Some("VISION_UNAVAILABLE")
        );

        // Also verify WS wiring via DetectionSourceAdapter & GraspDeps
        struct TestDetSource;
        impl DetectionSource for TestDetSource {
            fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
                Box::pin(async { Ok(true) })
            }
            fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
                Box::pin(async { Ok(()) })
            }
            fn next_frame(
                &self,
                after: Option<u64>,
                _wait_ms: u64,
            ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
                Box::pin(async move {
                    if after.is_some_and(|a| a >= 100) {
                        return Ok(None);
                    }
                    let now = Instant::now();
                    Ok(Some(DetectionFrame {
                        frame_id: 100,
                        captured_at: now,
                        policy_captured_at: Some(now),
                        image_size_px: [640.0, 360.0],
                        detections: vec![make_detection("cube", 0.9, [0.2, 0.3, 0.6, 0.5])],
                        depth: None,
                        model_generation: Some(1), instance_id: None
                    }))
                })
            }
        }

        let sandbox_dir = tempdir().unwrap();
        let pack_dir = sandbox_dir.path().join("policies").join("ws_vis");
        fs::create_dir_all(&pack_dir).unwrap();
        write_rmlp_pack(
            &pack_dir,
            &["j1", "j2", "j3", "j4", "j5", "j6"],
            "rad",
            &layers,
            serde_json::json!({
                "vision": {
                    "source": "detector",
                    "layout": "top1_box_norm_v1",
                    "target_label": "cube",
                    "min_score": 0.4,
                    "max_staleness_ms": 300,
                    "require_model_generation": true
                }
            }),
        );
        let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
        let sup_ws = Arc::new(ArmSupervisor::new(cfg.clone()));
        let _exec_ws = sup_ws
            .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                Duration::from_millis(10),
            ))
            .await
            .unwrap();
        let upstream = DetectorUpstream::parse("http://127.0.0.1:1").unwrap();
        let deps = GraspDeps {
            source: Arc::new(TestDetSource),
            setup_path: None,
        };
        let app = create_router_full_with_sandbox(
            sup_ws.clone(),
            upstream.clone(),
            deps,
            DiagnosticsState::global(),
            CalibrationDeps::from_env(None, upstream),
            OperatorAuth::disabled(),
            sandbox,
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr: SocketAddr = listener.local_addr().unwrap();
        tokio::spawn(async move {
            axum::serve(listener, app).await.unwrap();
        });

        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        ws.send(Message::Text(
            serde_json::json!({"type": "acquire_lease", "client_id": "ws_vis_test"})
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
        let gen_ws = loop {
            let msg: serde_json::Value =
                serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg["type"] == "lease_granted" {
                break msg["generation"].as_u64().unwrap();
            }
        };
        let epoch_ws = sup_ws.get_observation().await.epoch_id;
        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": 1,
                "generation": gen_ws,
                "epoch_id": epoch_ws,
                "path": "/api/v1/action/policy/start",
                "body": {
                    "policy_id": "ws_vis",
                    "mode": "shadow",
                    "fps": 25.0,
                    "max_seconds": 0.2
                }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        loop {
            let msg: serde_json::Value =
                serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg["request_id"] == 1 {
                assert_eq!(msg["type"], "command_ack", "unexpected WS reply: {msg}");
                break;
            }
        }
        tokio::time::sleep(Duration::from_millis(260)).await;
        let pol_ws = sup_ws.get_observation().await.policy.unwrap();
        assert_eq!(pol_ws.vision_frame_id, Some(100));
        assert_eq!(pol_ws.stop_reason.as_deref(), Some("MAX_SECONDS"));
        let ws_got = pol_ws.last_shadow_target.unwrap();
        for i in 0..6 {
            let exp = cfg.home_positions[i] + 0.1 * expected_vis[i];
            assert!((ws_got[i] - exp).abs() < 1e-5);
        }
    }

    #[tokio::test]
    async fn vision_policy_stops_on_stale_frame_and_missing_timestamp() {
        let dir = tempdir().unwrap();
        let layers = make_12_to_6_layers();
        write_rmlp_pack(
            dir.path(),
            &["j1", "j2", "j3", "j4", "j5", "j6"],
            "rad",
            &layers,
            serde_json::json!({
                "vision": {
                    "source": "detector",
                    "layout": "top1_box_norm_v1",
                    "max_staleness_ms": 100,
                    "max_sync_skew_ms": 80,
                    "on_stale": "stop",
                    "require_model_generation": true
                }
            }),
        );
        let cfg = make_6dof_config();

        // Case A: Stale frame (captured 250 ms ago > max_staleness_ms 100)
        {
            let prepared = prepare_policy(dir.path(), &cfg).unwrap();
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let gen = sup.acquire_lease("conn-stale").await.unwrap();
            sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
            sup.tick(0.02).await;
            let epoch = sup.get_observation().await.epoch_id;
            let action_id = {
                let mut inner = sup.inner().write().await;
                { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                        epoch_id: epoch,
                        connection_id: "conn-stale".into(),
                        lease_generation: gen,
                        policy_id: "vis_stale".into(),
                        artifact_digest: prepared.artifact_digest().to_string(),
                        backend: prepared.backend_name().to_string(),
                        mode: PolicyMode::Live,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    })) } }
                    .unwrap()
            };
            let src = MockVisionSource::new(|after, _| {
                if after >= 1 {
                    return Ok(None);
                }
                Ok(Some(PolicyVisionFrame {
                    frame_id: 1,
                    captured_at: Some(Instant::now() - Duration::from_millis(250)),
                    detections: vec![make_detection("cube", 0.9, [0.2, 0.2, 0.4, 0.4])],
                    model_generation: Some(1), instance_id: None
                }))
            });
            let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 25.0, None, Some(src), None);
            let _ = runner.await;

            let inner = sup.inner().read().await;
            assert!(inner.servo_target.is_none(), "stale frame must not apply target");
            assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
            let pol = inner.policy_observation().unwrap();
            assert_eq!(pol.stop_reason.as_deref(), Some("VISION_STALE"));
            assert_eq!(pol.steps, 0);
        }

        // Case B: Missing timestamp (captured_at = None)
        {
            let prepared = prepare_policy(dir.path(), &cfg).unwrap();
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let gen = sup.acquire_lease("conn-missing-ts").await.unwrap();
            sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
            sup.tick(0.02).await;
            let epoch = sup.get_observation().await.epoch_id;
            let action_id = {
                let mut inner = sup.inner().write().await;
                { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                        epoch_id: epoch,
                        connection_id: "conn-missing-ts".into(),
                        lease_generation: gen,
                        policy_id: "vis_missing_ts".into(),
                        artifact_digest: prepared.artifact_digest().to_string(),
                        backend: prepared.backend_name().to_string(),
                        mode: PolicyMode::Live,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    })) } }
                    .unwrap()
            };
            let src = MockVisionSource::new(|after, _| {
                if after >= 2 {
                    return Ok(None);
                }
                Ok(Some(PolicyVisionFrame {
                    frame_id: 2,
                    captured_at: None,
                    detections: vec![make_detection("cube", 0.9, [0.2, 0.2, 0.4, 0.4])],
                    model_generation: Some(1), instance_id: None
                }))
            });
            let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 25.0, None, Some(src), None);
            let _ = runner.await;

            let inner = sup.inner().read().await;
            assert!(inner.servo_target.is_none(), "missing timestamp must not apply target");
            assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
            let pol = inner.policy_observation().unwrap();
            assert_eq!(pol.stop_reason.as_deref(), Some("VISION_TIMESTAMP_MISSING"));
            assert_eq!(pol.steps, 0);
        }

        // Case C: Sync skew (> max_sync_skew_ms 80) while within max_staleness_ms (100)
        {
            let prepared = prepare_policy(dir.path(), &cfg).unwrap();
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let gen = sup.acquire_lease("conn-skew").await.unwrap();
            let epoch = sup.get_observation().await.epoch_id;
            let action_id = {
                let mut inner = sup.inner().write().await;
                { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                        epoch_id: epoch,
                        connection_id: "conn-skew".into(),
                        lease_generation: gen,
                        policy_id: "vis_skew".into(),
                        artifact_digest: prepared.artifact_digest().to_string(),
                        backend: prepared.backend_name().to_string(),
                        mode: PolicyMode::Shadow,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    })) } }
                    .unwrap()
            };
            // Mock driver base_input_age_ms = 0, vision age = 90 ms -> skew 90 > 80.
            let src = MockVisionSource::new(|after, _| {
                if after >= 3 {
                    return Ok(None);
                }
                Ok(Some(PolicyVisionFrame {
                    frame_id: 3,
                    captured_at: Some(Instant::now() - Duration::from_millis(90)),
                    detections: vec![make_detection("cube", 0.9, [0.2, 0.2, 0.4, 0.4])],
                    model_generation: Some(1), instance_id: None
                }))
            });
            let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 25.0, None, Some(src), None);
            let _ = runner.await;

            let inner = sup.inner().read().await;
            assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
            let pol = inner.policy_observation().unwrap();
            assert_eq!(pol.stop_reason.as_deref(), Some("VISION_SYNC_SKEW"));
            assert_eq!(pol.steps, 0);
        }
    }

    #[tokio::test]
    async fn vision_policy_stops_on_model_generation_change() {
        let dir = tempdir().unwrap();
        let layers = make_12_to_6_layers();
        write_rmlp_pack(
            dir.path(),
            &["j1", "j2", "j3", "j4", "j5", "j6"],
            "rad",
            &layers,
            serde_json::json!({
                "vision": {
                    "source": "detector",
                    "layout": "top1_box_norm_v1",
                    "max_staleness_ms": 300,
                    "on_stale": "hold",
                    "require_model_generation": true
                }
            }),
        );
        let cfg = make_6dof_config();
        let prepared = prepare_policy(dir.path(), &cfg).unwrap();
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        let gen = sup.acquire_lease("conn-gen").await.unwrap();
        let epoch = sup.get_observation().await.epoch_id;
        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-gen".into(),
                    lease_generation: gen,
                    policy_id: "vis_gen".into(),
                    artifact_digest: prepared.artifact_digest().to_string(),
                    backend: prepared.backend_name().to_string(),
                    mode: PolicyMode::Shadow,
                    sim_only: false,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: false,
                    verified_release_gate: None,
                })) } }
                .unwrap()
        };

        let gen_counter = Arc::new(AtomicUsize::new(1));
        let gen_c = gen_counter.clone();
        let src = MockVisionSource::new_async(move |after, _| {
            let gen_c = gen_c.clone();
            Box::pin(async move {
                let cur_gen = gen_c.load(Ordering::SeqCst) as u64;
                let fid = after + 1;
                if fid > 1 && cur_gen == 1 {
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
                Ok(Some(PolicyVisionFrame {
                    frame_id: fid,
                    captured_at: Some(Instant::now()),
                    detections: vec![make_detection("cube", 0.9, [0.2, 0.2, 0.4, 0.4])],
                    model_generation: Some(gen_c.load(Ordering::SeqCst) as u64), instance_id: None
                }))
            })
        });

        let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 30.0, None, Some(src), None);
        for _ in 0..50 {
            if sup
                .get_observation()
                .await
                .policy
                .is_some_and(|p| p.steps >= 1)
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        gen_counter.store(2, Ordering::SeqCst);
        let _ = runner.await;

        let inner = sup.inner().read().await;
        assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
        let pol = inner.policy_observation().unwrap();
        assert!(pol.steps >= 1);
        assert_eq!(pol.stop_reason.as_deref(), Some("VISION_GENERATION_CHANGED"));

        // Also test missing generation when required -> VISION_GENERATION_MISSING
        let prepared_missing = prepare_policy(dir.path(), &cfg).unwrap();
        let sup_m = Arc::new(ArmSupervisor::new(cfg));
        let gen_m = sup_m.acquire_lease("conn-gen-miss").await.unwrap();
        let epoch_m = sup_m.get_observation().await.epoch_id;
        let id_m = {
            let mut inner = sup_m.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch_m,
                    connection_id: "conn-gen-miss".into(),
                    lease_generation: gen_m,
                    policy_id: "vis_gen_miss".into(),
                    artifact_digest: prepared_missing.artifact_digest().to_string(),
                    backend: prepared_missing.backend_name().to_string(),
                    mode: PolicyMode::Shadow,
                    sim_only: false,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: false,
                    verified_release_gate: None,
                })) } }
                .unwrap()
        };
        let src_m = MockVisionSource::new(|after, _| {
            if after >= 1 {
                return Ok(None);
            }
            Ok(Some(PolicyVisionFrame {
                frame_id: 1,
                captured_at: Some(Instant::now()),
                detections: vec![make_detection("cube", 0.9, [0.2, 0.2, 0.4, 0.4])],
                model_generation: None, instance_id: None
            }))
        });
        let runner_m = spawn_policy_runner(sup_m.clone(), id_m, prepared_missing, 25.0, None, Some(src_m), None);
        let _ = runner_m.await;
        let inner_m = sup_m.inner().read().await;
        assert_eq!(inner_m.last_action.as_ref().unwrap().state, "failed");
        assert_eq!(
            inner_m.policy_observation().unwrap().stop_reason.as_deref(),
            Some("VISION_GENERATION_MISSING")
        );
    }

    #[tokio::test]
    async fn vision_policy_target_lost_modes_zero_hold_and_stop() {
        let mut cfg = make_6dof_config();
        cfg.home_positions = vec![0.1, -0.1, 0.0, 0.0, 0.0, 0.0];
        let layers = make_12_to_6_layers();

        let empty_src = || {
            MockVisionSource::new_async(|after, _| {
                Box::pin(async move {
                    if after > 0 {
                        tokio::time::sleep(Duration::from_millis(10)).await;
                    }
                    Ok(Some(PolicyVisionFrame {
                        frame_id: after + 1,
                        captured_at: Some(Instant::now()),
                        detections: vec![make_detection("wrong_label", 0.95, [0.2, 0.2, 0.4, 0.4])],
                        model_generation: Some(1), instance_id: None
                    }))
                })
            })
        };

        // 1. zero_features -> emits output with [0.0; 6] vision features
        {
            let dir = tempdir().unwrap();
            write_rmlp_pack(
                dir.path(),
                &["j1", "j2", "j3", "j4", "j5", "j6"],
                "rad",
                &layers,
                serde_json::json!({
                    "vision": {
                        "source": "detector",
                        "layout": "top1_box_norm_v1",
                        "target_label": "cube",
                        "max_staleness_ms": 300,
                        "on_target_lost": "zero_features"
                    }
                }),
            );
            let prepared = prepare_policy(dir.path(), &cfg).unwrap();
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let gen = sup.acquire_lease("conn-zero").await.unwrap();
            let epoch = sup.get_observation().await.epoch_id;
            let id = {
                let mut inner = sup.inner().write().await;
                { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                        epoch_id: epoch,
                        connection_id: "conn-zero".into(),
                        lease_generation: gen,
                        policy_id: "vis_zero".into(),
                        artifact_digest: prepared.artifact_digest().to_string(),
                        backend: prepared.backend_name().to_string(),
                        mode: PolicyMode::Shadow,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    })) } }
                    .unwrap()
            };
            let runner = spawn_policy_runner(
                sup.clone(),
                id,
                prepared,
                25.0,
                compute_policy_deadline(Some(0.18)).unwrap(),
                Some(empty_src()),
                None,
            );
            let _ = runner.await;
            let pol = sup.get_observation().await.policy.unwrap();
            assert!(pol.steps > 0);
            assert_eq!(pol.stop_reason.as_deref(), Some("MAX_SECONDS"));
            let got = pol.last_shadow_target.unwrap();
            for i in 0..6 {
                assert!((got[i] - cfg.home_positions[i]).abs() < 1e-6);
            }
        }

        // 2. hold -> skips steps without failing or mutating servo_target
        {
            let dir = tempdir().unwrap();
            write_rmlp_pack(
                dir.path(),
                &["j1", "j2", "j3", "j4", "j5", "j6"],
                "rad",
                &layers,
                serde_json::json!({
                    "vision": {
                        "source": "detector",
                        "layout": "top1_box_norm_v1",
                        "target_label": "cube",
                        "max_staleness_ms": 300,
                        "on_target_lost": "hold"
                    }
                }),
            );
            let prepared = prepare_policy(dir.path(), &cfg).unwrap();
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let gen = sup.acquire_lease("conn-hold").await.unwrap();
            sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
            sup.tick(0.02).await;
            let epoch = sup.get_observation().await.epoch_id;
            let id = {
                let mut inner = sup.inner().write().await;
                { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                        epoch_id: epoch,
                        connection_id: "conn-hold".into(),
                        lease_generation: gen,
                        policy_id: "vis_hold".into(),
                        artifact_digest: prepared.artifact_digest().to_string(),
                        backend: prepared.backend_name().to_string(),
                        mode: PolicyMode::Live,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    })) } }
                    .unwrap()
            };
            let runner = spawn_policy_runner(
                sup.clone(),
                id,
                prepared,
                25.0,
                compute_policy_deadline(Some(0.18)).unwrap(),
                Some(empty_src()),
                None,
            );
            let _ = runner.await;
            let inner = sup.inner().read().await;
            assert!(inner.servo_target.is_none());
            assert_eq!(inner.last_action.as_ref().unwrap().state, "done");
            let pol = inner.policy_observation().unwrap();
            assert_eq!(pol.steps, 0);
            assert_eq!(pol.stop_reason.as_deref(), Some("MAX_SECONDS"));
        }

        // 3. stop -> terminates immediately with TARGET_LOST
        {
            let dir = tempdir().unwrap();
            write_rmlp_pack(
                dir.path(),
                &["j1", "j2", "j3", "j4", "j5", "j6"],
                "rad",
                &layers,
                serde_json::json!({
                    "vision": {
                        "source": "detector",
                        "layout": "top1_box_norm_v1",
                        "target_label": "cube",
                        "max_staleness_ms": 300,
                        "on_target_lost": "stop"
                    }
                }),
            );
            let prepared = prepare_policy(dir.path(), &cfg).unwrap();
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let gen = sup.acquire_lease("conn-stop").await.unwrap();
            let epoch = sup.get_observation().await.epoch_id;
            let id = {
                let mut inner = sup.inner().write().await;
                { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                        epoch_id: epoch,
                        connection_id: "conn-stop".into(),
                        lease_generation: gen,
                        policy_id: "vis_stop".into(),
                        artifact_digest: prepared.artifact_digest().to_string(),
                        backend: prepared.backend_name().to_string(),
                        mode: PolicyMode::Shadow,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    })) } }
                    .unwrap()
            };
            let runner = spawn_policy_runner(sup.clone(), id, prepared, 25.0, None, Some(empty_src()), None);
            let _ = runner.await;
            let inner = sup.inner().read().await;
            assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
            let pol = inner.policy_observation().unwrap();
            assert_eq!(pol.steps, 0);
            assert_eq!(pol.stop_reason.as_deref(), Some("TARGET_LOST"));
        }
    }
