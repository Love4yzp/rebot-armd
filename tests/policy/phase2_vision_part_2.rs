
    #[tokio::test]
    async fn vision_policy_allows_repeated_frame_within_staleness_window() {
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
                    "max_staleness_ms": 200,
                    "on_stale": "stop",
                    "require_model_generation": true
                }
            }),
        );
        let cfg = make_6dof_config();
        let prepared = prepare_policy(dir.path(), &cfg).unwrap();
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let gen = sup.acquire_lease("conn-repeat").await.unwrap();
        let epoch = sup.get_observation().await.epoch_id;
        let id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-repeat".into(),
                    lease_generation: gen,
                    policy_id: "vis_repeat".into(),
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

        // 15 Hz vision (~67 ms between frames) feeding 30 Hz policy (~33 ms) with 200 ms staleness window.
        let src = MockVisionSource::new_async(|after, _| {
            Box::pin(async move {
                if after > 0 {
                    tokio::time::sleep(Duration::from_millis(67)).await;
                }
                Ok(Some(PolicyVisionFrame {
                    frame_id: after + 1,
                    captured_at: Some(Instant::now()),
                    detections: vec![make_detection("cube", 0.85, [0.25, 0.25, 0.55, 0.55])],
                    model_generation: Some(1),
                }))
            })
        });

        let runner = spawn_policy_runner(
            sup.clone(),
            id,
            prepared,
            30.0,
            compute_policy_deadline(Some(0.35)).unwrap(),
            Some(src),
            None,
        );
        let _ = runner.await;

        let inner = sup.inner().read().await;
        assert_eq!(inner.last_action.as_ref().unwrap().state, "done");
        let pol = inner.policy_observation().unwrap();
        assert_eq!(pol.stop_reason.as_deref(), Some("MAX_SECONDS"));
        assert!(
            pol.steps >= 6,
            "expected >= 6 steps at 30 Hz over 350ms reusing 15 Hz vision frames, got {}",
            pol.steps
        );
        assert!(pol.vision_frame_id.is_some());
        assert!(pol.last_vision_age_ms.is_some_and(|a| a <= 200));
    }

    #[tokio::test]
    async fn http_detector_missing_or_negative_age_ms_stops_with_vision_timestamp_missing() {
        use armd::grasp::HttpDetectionSource;
        use armd::policy_runtime::DetectionSourceAdapter;
        use axum::{routing::get, Json, Router};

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
                    "max_staleness_ms": 200,
                    "on_stale": "stop",
                    "require_model_generation": true
                }
            }),
        );
        let cfg = make_6dof_config();

        for (case_name, payload) in [
            (
                "missing_age_ms",
                serde_json::json!({
                    "frame_id": 10,
                    "width": 640,
                    "height": 360,
                    "model_generation": 1,
                    "detections": [
                        {"label": "cube", "score": 0.9, "box_norm": [0.2, 0.3, 0.6, 0.5]}
                    ]
                }),
            ),
            (
                "negative_age_ms",
                serde_json::json!({
                    "frame_id": 11,
                    "age_ms": -5.0,
                    "width": 640,
                    "height": 360,
                    "model_generation": 1,
                    "detections": [
                        {"label": "cube", "score": 0.9, "box_norm": [0.2, 0.3, 0.6, 0.5]}
                    ]
                }),
            ),
        ] {
            let body = payload.clone();
            let app = Router::new().route(
                "/api/results/latest",
                get(move || {
                    let body = body.clone();
                    async move { Json(body) }
                }),
            );
            let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr: SocketAddr = listener.local_addr().unwrap();
            let server = tokio::spawn(async move {
                let _ = axum::serve(listener, app).await;
            });

            let http_src = Arc::new(HttpDetectionSource {
                upstream: DetectorUpstream::parse(&format!("http://{addr}")).unwrap(),
                image_size_px: [640.0, 360.0],
            });
            let adapter: Arc<dyn PolicyVisionSource> = Arc::new(DetectionSourceAdapter(http_src));

            let direct = adapter
                .next_frame(0, 200)
                .await
                .unwrap()
                .expect("expected frame from local HTTP detector");
            assert!(
                direct.captured_at.is_none(),
                "{case_name}: expected captured_at == None"
            );

            let prepared = prepare_policy(dir.path(), &cfg).unwrap();
            let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
            let conn_id = format!("conn-{case_name}");
            let gen = sup.acquire_lease(&conn_id).await.unwrap();
            sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
            sup.tick(0.02).await;
            let epoch = sup.get_observation().await.epoch_id;
            let action_id = {
                let mut inner = sup.inner().write().await;
                { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                        epoch_id: epoch,
                        connection_id: format!("conn-{case_name}"),
                        lease_generation: gen,
                        policy_id: format!("http_{case_name}"),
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

            let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 25.0, None, Some(adapter), None);
            let _ = runner.await;
            server.abort();

            let inner = sup.inner().read().await;
            assert!(
                inner.servo_target.is_none(),
                "{case_name}: missing/invalid age_ms must not apply target"
            );
            assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
            let pol = inner.policy_observation().unwrap();
            assert_eq!(
                pol.stop_reason.as_deref(),
                Some("VISION_TIMESTAMP_MISSING"),
                "{case_name}: unexpected stop_reason"
            );
            assert_eq!(pol.steps, 0, "{case_name}: expected 0 steps");
        }
    }

    #[tokio::test]
    async fn stale_vision_under_lock_contention_stops_without_applying_target() {
        use std::sync::mpsc;

        struct BlockingSignalBackend {
            entered_tx: Mutex<Option<mpsc::Sender<()>>>,
            proceed_rx: Mutex<Option<mpsc::Receiver<()>>>,
        }

        impl PolicyBackend for BlockingSignalBackend {
            fn backend_name(&self) -> &'static str {
                "blocking_signal"
            }
            fn input_dim(&self) -> usize {
                12
            }
            fn output_dim(&self) -> usize {
                6
            }
            fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
                if let Some(tx) = self.entered_tx.lock().unwrap().take() {
                    let _ = tx.send(());
                }
                if let Some(rx) = self.proceed_rx.lock().unwrap().take() {
                    let _ = rx.recv_timeout(Duration::from_secs(2));
                }
                output.copy_from_slice(&[0.05, 0.0, 0.0, 0.0, 0.0, 0.0]);
                Ok(())
            }
        }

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
                    "max_staleness_ms": 120,
                    "on_stale": "stop",
                    "require_model_generation": true
                }
            }),
        );
        let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
        let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();
        let cfg = make_6dof_config();

        let (entered_tx, entered_rx) = mpsc::channel();
        let (proceed_tx, proceed_rx) = mpsc::channel();
        let backend = Box::new(BlockingSignalBackend {
            entered_tx: Mutex::new(Some(entered_tx)),
            proceed_rx: Mutex::new(Some(proceed_rx)),
        });
        let prepared = PreparedPolicy::from_backend(snap, contract, backend, &cfg).unwrap();

        let sup = Arc::new(ArmSupervisor::new(cfg));
        let gen = sup.acquire_lease("conn-lock-stale").await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;
        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-lock-stale".into(),
                    lease_generation: gen,
                    policy_id: "vis_lock_stale".into(),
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
                captured_at: Some(Instant::now()),
                detections: vec![make_detection("cube", 0.9, [0.2, 0.2, 0.4, 0.4])],
                model_generation: Some(1),
            }))
        });

        let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 25.0, None, Some(src), None);

        // Wait until inference has started (after initial evaluate_vision_frame succeeded),
        // then hold the supervisor write lock past max_staleness_ms before allowing infer to return.
        tokio::task::spawn_blocking(move || {
            entered_rx
                .recv_timeout(Duration::from_secs(2))
                .expect("inference did not start in time");
        })
        .await
        .unwrap();

        let lock_guard = sup.inner().write().await;
        let _ = proceed_tx.send(());
        tokio::time::sleep(Duration::from_millis(180)).await;
        drop(lock_guard);

        let _ = runner.await;

        let inner = sup.inner().read().await;
        assert!(
            inner.servo_target.is_none(),
            "stale vision under lock contention must not apply target"
        );
        assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
        let pol = inner.policy_observation().unwrap();
        assert_eq!(pol.stop_reason.as_deref(), Some("VISION_STALE"));
        assert_eq!(pol.steps, 0);
    }

    #[test]
    fn evaluate_vision_frame_enforces_min_max_prop_age_range_and_fail_closed_none() {
        use armd::policy_runtime::{evaluate_vision_frame, VisionFeatureSpec, VisionStepDecision};

        let spec = VisionFeatureSpec {
            source: VisionSourceKind::Detector,
            layout: VisionLayout::Top1BoxNormV1,
            target_label: Some("cube".into()),
            min_score: 0.3,
            max_staleness_ms: 200,
            max_sync_skew_ms: 20,
            on_target_lost: VisionTargetLostPolicy::Stop,
            on_stale: VisionStalePolicy::Stop,
            require_model_generation: true,
        };
        let now = Instant::now();
        let run_started_at = now - Duration::from_millis(50);
        let frame = PolicyVisionFrame {
            frame_id: 7,
            captured_at: Some(now - Duration::from_millis(90)),
            detections: vec![make_detection("cube", 0.9, [0.2, 0.3, 0.6, 0.5])],
            model_generation: Some(1),
        };

        // 1. max_prop matches vision_age (90 ms), but min_prop (5 ms) skews by 85 ms > 20 ms -> Stop(VISION_SYNC_SKEW)
        let mut locked_gen = None;
        let d_range_skew = evaluate_vision_frame(
            Some(&frame),
            &spec,
            run_started_at,
            now,
            Some((5, 90)),
            &mut locked_gen,
        );
        assert!(
            matches!(
                d_range_skew,
                VisionStepDecision::Stop {
                    reason: "VISION_SYNC_SKEW",
                    ..
                }
            ),
            "expected VISION_SYNC_SKEW when min_prop skews, got {d_range_skew:?}"
        );

        // 2. Missing proprioception age (None) must fail-closed with VISION_SYNC_SKEW
        let mut locked_gen_none = None;
        let d_missing_age = evaluate_vision_frame(
            Some(&frame),
            &spec,
            run_started_at,
            now,
            None,
            &mut locked_gen_none,
        );
        assert!(
            matches!(
                d_missing_age,
                VisionStepDecision::Stop {
                    reason: "VISION_SYNC_SKEW",
                    ..
                }
            ),
            "expected fail-closed VISION_SYNC_SKEW for None prop_age_range_ms, got {d_missing_age:?}"
        );

        // 3. When both min_prop and max_prop are within 20 ms of 90 ms -> Ready
        let mut locked_gen_ok = None;
        let d_ok = evaluate_vision_frame(
            Some(&frame),
            &spec,
            run_started_at,
            now,
            Some((80, 100)),
            &mut locked_gen_ok,
        );
        assert!(
            matches!(d_ok, VisionStepDecision::Ready { frame_id: 7, .. }),
            "expected Ready when range is within skew, got {d_ok:?}"
        );
    }

    #[test]
    fn supervisor_policy_input_age_range_reports_min_max_and_none_on_missing() {
        struct SkewedAgeDriver {
            ages: Vec<Option<Duration>>,
        }
        impl ArmDriver for SkewedAgeDriver {
            fn capabilities(&self) -> DriverCapabilities {
                DriverCapabilities::default()
            }
            fn enable_state(&self) -> EnableState {
                EnableState::Enabled
            }
            fn is_feedback_valid(&self) -> bool {
                true
            }
            fn feedback_ages(&self) -> Vec<Option<Duration>> {
                self.ages.clone()
            }
            fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
                Ok(vec![JointState::default(); self.ages.len()])
            }
            fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
                Ok(())
            }
            fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> {
                Ok(())
            }
        }

        let cfg = make_6dof_config();
        let sup_skew = ArmSupervisor::new(cfg.clone()).with_driver(Box::new(SkewedAgeDriver {
            ages: vec![
                Some(Duration::from_millis(5)),
                Some(Duration::from_millis(20)),
                Some(Duration::from_millis(90)),
                Some(Duration::from_millis(12)),
                Some(Duration::from_millis(40)),
                Some(Duration::from_millis(15)),
            ],
        }));
        let range = sup_skew
            .inner()
            .try_read()
            .unwrap()
            .policy_input_age_range_ms();
        assert_eq!(range, Some((5, 90)));

        let sup_missing = ArmSupervisor::new(cfg).with_driver(Box::new(SkewedAgeDriver {
            ages: vec![
                Some(Duration::from_millis(5)),
                None,
                Some(Duration::from_millis(90)),
                Some(Duration::from_millis(12)),
                Some(Duration::from_millis(40)),
                Some(Duration::from_millis(15)),
            ],
        }));
        let range_missing = sup_missing
            .inner()
            .try_read()
            .unwrap()
            .policy_input_age_range_ms();
        assert_eq!(range_missing, None);
    }

    #[test]
    fn extract_top1_box_norm_v1_rejects_inverted_and_zero_area_boxes_before_ranking() {
        use armd::policy_runtime::{extract_top1_box_norm_v1, VisionFeatureSpec};

        let spec = VisionFeatureSpec {
            source: VisionSourceKind::Detector,
            layout: VisionLayout::Top1BoxNormV1,
            target_label: Some("cube".into()),
            min_score: 0.3,
            max_staleness_ms: 200,
            max_sync_skew_ms: 200,
            on_target_lost: VisionTargetLostPolicy::Stop,
            on_stale: VisionStalePolicy::Stop,
            require_model_generation: false,
        };

        let frame = PolicyVisionFrame {
            frame_id: 1,
            captured_at: Some(Instant::now()),
            detections: vec![
                make_detection("cube", 0.99, [0.6, 0.5, 0.2, 0.3]),
                make_detection("cube", 0.97, [0.2, 0.5, 0.6, 0.3]),
                make_detection("cube", 0.96, [0.6, 0.3, 0.2, 0.5]),
                make_detection("cube", 0.95, [0.5, 0.5, 0.5, 0.5]),
                make_detection("cube", 0.94, [0.2, 0.5, 0.6, 0.5]),
                make_detection("cube", 0.80, [0.2, 0.3, 0.6, 0.5]),
            ],
            model_generation: None,
        };

        let feats = extract_top1_box_norm_v1(&frame, &spec).expect("valid box should be selected");
        let expected = [1.0f32, 0.4, 0.4, 0.4, 0.2, 0.80];
        for i in 0..6 {
            assert!(
                (feats[i] - expected[i]).abs() < 1e-6,
                "feats[{i}]={} vs expected={}",
                feats[i],
                expected[i]
            );
        }

        let only_degenerate = PolicyVisionFrame {
            frame_id: 2,
            captured_at: Some(Instant::now()),
            detections: vec![
                make_detection("cube", 0.99, [0.6, 0.5, 0.2, 0.3]),
                make_detection("cube", 0.95, [0.5, 0.5, 0.5, 0.5]),
            ],
            model_generation: None,
        };
        assert_eq!(extract_top1_box_norm_v1(&only_degenerate, &spec), None);
    }

    #[tokio::test]
    async fn http_detector_delayed_response_penalizes_capture_time_and_stops_with_vision_stale() {
        use armd::grasp::HttpDetectionSource;
        use armd::policy_runtime::{
            evaluate_vision_frame, DetectionSourceAdapter, VisionFeatureSpec, VisionStepDecision,
        };
        use axum::{routing::get, Json, Router};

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
                    "on_stale": "stop",
                    "require_model_generation": true
                }
            }),
        );
        let cfg = make_6dof_config();

        let app = Router::new().route(
            "/api/results/latest",
            get(|| async {
                tokio::time::sleep(Duration::from_millis(150)).await;
                Json(serde_json::json!({
                    "frame_id": 10,
                    "age_ms": 5.0,
                    "width": 640,
                    "height": 360,
                    "model_generation": 1,
                    "detections": [
                        {"label": "cube", "score": 0.9, "box_norm": [0.2, 0.3, 0.6, 0.5]}
                    ]
                }))
            }),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr: SocketAddr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let _ = axum::serve(listener, app).await;
        });

        let http_src = Arc::new(HttpDetectionSource {
            upstream: DetectorUpstream::parse(&format!("http://{addr}")).unwrap(),
            image_size_px: [640.0, 360.0],
        });
        let adapter: Arc<dyn PolicyVisionSource> = Arc::new(DetectionSourceAdapter(http_src));

        // Direct adapter check: both initial poll (after=0) and long-poll (after=5, wait_ms=25)
        // penalize the 150 ms HTTP response latency so captured_at exceeds max_staleness_ms (100 ms).
        let spec = VisionFeatureSpec {
            source: VisionSourceKind::Detector,
            layout: VisionLayout::Top1BoxNormV1,
            target_label: None,
            min_score: 0.3,
            max_staleness_ms: 100,
            max_sync_skew_ms: 200,
            on_target_lost: VisionTargetLostPolicy::Hold,
            on_stale: VisionStalePolicy::Stop,
            require_model_generation: true,
        };
        let direct_after = adapter
            .next_frame(5, 25)
            .await
            .unwrap()
            .expect("expected delayed frame");
        let age_after_ms = direct_after
            .captured_at
            .expect("valid age_ms produces policy_captured_at")
            .elapsed()
            .as_millis() as u64;
        assert!(
            age_after_ms >= 120,
            "expected conservative age >= 120 ms for 150 ms sleep - 25 ms wait + 5 ms age, got {age_after_ms} ms"
        );
        let now = Instant::now();
        let mut locked_gen = None;
        let decision = evaluate_vision_frame(
            Some(&direct_after),
            &spec,
            now,
            now,
            Some((0, 0)),
            &mut locked_gen,
        );
        assert!(
            matches!(
                decision,
                VisionStepDecision::Stop {
                    reason: "VISION_STALE",
                    ..
                }
            ),
            "expected VISION_STALE for delayed HTTP response, got {decision:?}"
        );

        let prepared = prepare_policy(dir.path(), &cfg).unwrap();
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let gen = sup.acquire_lease("conn-http-delay").await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;
        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-http-delay".into(),
                    lease_generation: gen,
                    policy_id: "http_delay".into(),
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

        let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 12.0, None, Some(adapter), None);
        let _ = runner.await;
        server.abort();

        let inner = sup.inner().read().await;
        assert!(
            inner.servo_target.is_none(),
            "delayed HTTP response must not apply servo target"
        );
        assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
        let pol = inner.policy_observation().unwrap();
        assert_eq!(pol.stop_reason.as_deref(), Some("VISION_STALE"));
        assert_eq!(pol.steps, 0);
    }

    #[tokio::test]
    async fn vision_generation_change_during_slow_inference_aborts_without_committing_target() {
        use tokio::sync::Notify;

        struct SlowGenBackend {
            infer_entered: Arc<Notify>,
        }

        impl PolicyBackend for SlowGenBackend {
            fn backend_name(&self) -> &'static str {
                "slow_gen_backend"
            }
            fn input_dim(&self) -> usize {
                12
            }
            fn output_dim(&self) -> usize {
                6
            }
            fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
                self.infer_entered.notify_one();
                std::thread::sleep(Duration::from_millis(60));
                output.copy_from_slice(&[0.05, 0.0, 0.0, 0.0, 0.0, 0.0]);
                Ok(())
            }
        }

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
                    "max_staleness_ms": 400,
                    "on_stale": "stop",
                    "require_model_generation": true
                }
            }),
        );
        let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
        let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();
        let cfg = make_6dof_config();

        let infer_entered = Arc::new(Notify::new());
        let backend = Box::new(SlowGenBackend {
            infer_entered: infer_entered.clone(),
        });
        let prepared = PreparedPolicy::from_backend(snap, contract, backend, &cfg).unwrap();

        let sup = Arc::new(ArmSupervisor::new(cfg));
        let gen = sup.acquire_lease("conn-slow-gen").await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;
        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-slow-gen".into(),
                    lease_generation: gen,
                    policy_id: "vis_slow_gen".into(),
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

        let infer_entered_src = infer_entered.clone();
        let src = MockVisionSource::new_async(move |after, _| {
            let infer_entered_src = infer_entered_src.clone();
            Box::pin(async move {
                if after == 0 {
                    return Ok(Some(PolicyVisionFrame {
                        frame_id: 1,
                        captured_at: Some(Instant::now()),
                        detections: vec![make_detection("cube", 0.9, [0.2, 0.2, 0.4, 0.4])],
                        model_generation: Some(1),
                    }));
                }
                if after == 1 {
                    infer_entered_src.notified().await;
                    return Ok(Some(PolicyVisionFrame {
                        frame_id: 2,
                        captured_at: Some(Instant::now()),
                        detections: vec![make_detection("cube", 0.9, [0.2, 0.2, 0.4, 0.4])],
                        model_generation: Some(2),
                    }));
                }
                tokio::time::sleep(Duration::from_millis(20)).await;
                Ok(None)
            })
        });

        let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 25.0, None, Some(src), None);
        let _ = runner.await;

        let inner = sup.inner().read().await;
        assert!(
            inner.servo_target.is_none(),
            "target computed on old generation must not be committed after generation switch"
        );
        assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
        let pol = inner.policy_observation().unwrap();
        assert_eq!(pol.stop_reason.as_deref(), Some("VISION_GENERATION_CHANGED"));
        assert_eq!(pol.steps, 0);
    }

    #[tokio::test]
    async fn http_detector_invalid_out_of_range_score_rejected_before_ranking() {
        use armd::grasp::HttpDetectionSource;
        use armd::policy_runtime::{
            extract_top1_box_norm_v1, DetectionSourceAdapter, VisionFeatureSpec,
        };
        use axum::{routing::get, Json, Router};

        let app = Router::new().route(
            "/api/results/latest",
            get(|| async {
                Json(serde_json::json!({
                    "frame_id": 1,
                    "age_ms": 5.0,
                    "width": 640,
                    "height": 360,
                    "model_generation": 1,
                    "detections": [
                        {"label": "cube", "score": 2.0, "box_norm": [0.0, 0.0, 0.1, 0.1]},
                        {"label": "cube", "score": 0.7, "box_norm": [0.2, 0.3, 0.6, 0.5]}
                    ]
                }))
            }),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr: SocketAddr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let _ = axum::serve(listener, app).await;
        });

        let http_src = Arc::new(HttpDetectionSource {
            upstream: DetectorUpstream::parse(&format!("http://{addr}")).unwrap(),
            image_size_px: [640.0, 360.0],
        });
        let adapter = DetectionSourceAdapter(http_src);
        let frame = adapter
            .next_frame(0, 200)
            .await
            .unwrap()
            .expect("expected frame from local HTTP detector");
        server.abort();

        assert_eq!(frame.detections.len(), 2);
        // grasp.rs compatibility keeps clamped score=1.0, while raw_score_valid preserves rejection.
        assert!((frame.detections[0].score - 1.0).abs() < 1e-9);
        assert!(!frame.detections[0].raw_score_valid);
        assert!((frame.detections[1].score - 0.7).abs() < 1e-9);
        assert!(frame.detections[1].raw_score_valid);

        let spec = VisionFeatureSpec {
            source: VisionSourceKind::Detector,
            layout: VisionLayout::Top1BoxNormV1,
            target_label: Some("cube".into()),
            min_score: 0.3,
            max_staleness_ms: 200,
            max_sync_skew_ms: 200,
            on_target_lost: VisionTargetLostPolicy::Stop,
            on_stale: VisionStalePolicy::Stop,
            require_model_generation: false,
        };
        let feats = extract_top1_box_norm_v1(&frame, &spec)
            .expect("valid detection B should be selected after skipping out-of-range A");
        let expected = [1.0f32, 0.4, 0.4, 0.4, 0.2, 0.7];
        for i in 0..6 {
            assert!(
                (feats[i] - expected[i]).abs() < 1e-6,
                "feats[{i}]={} vs expected={}",
                feats[i],
                expected[i]
            );
        }
    }

    #[tokio::test]
    async fn vision_hold_clears_outstanding_live_servo_target() {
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
                    "max_staleness_ms": 500,
                    "on_target_lost": "hold",
                    "require_model_generation": false
                }
            }),
        );
        let cfg = make_6dof_config();
        let prepared = prepare_policy(dir.path(), &cfg).unwrap();

        let sup = Arc::new(ArmSupervisor::new(cfg));
        let gen = sup.acquire_lease("conn-vis-hold-clear").await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;

        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-vis-hold-clear".into(),
                    lease_generation: gen,
                    policy_id: "vis_hold_clear".into(),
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

        let stage = Arc::new(AtomicUsize::new(0));
        let stage_c = stage.clone();
        let src = MockVisionSource::new_async(move |after, _| {
            let stage_c = stage_c.clone();
            Box::pin(async move {
                if stage_c.load(Ordering::SeqCst) == 0 {
                    if after >= 1 {
                        tokio::time::sleep(Duration::from_millis(10)).await;
                        return Ok(None);
                    }
                    return Ok(Some(PolicyVisionFrame {
                        frame_id: 1,
                        captured_at: Some(Instant::now()),
                        detections: vec![make_detection("cube", 0.9, [0.2, 0.3, 0.6, 0.5])],
                        model_generation: Some(1),
                    }));
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
                Ok(Some(PolicyVisionFrame {
                    frame_id: after + 1,
                    captured_at: Some(Instant::now()),
                    detections: Vec::new(),
                    model_generation: Some(1),
                }))
            })
        });

        let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 50.0, None, Some(src), None);

        let mut saw_live_target = false;
        for _ in 0..100 {
            {
                let inner = sup.inner().read().await;
                if inner.servo_target.is_some()
                    && inner.policy_observation().is_some_and(|p| p.active && p.steps >= 1)
                {
                    saw_live_target = true;
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(saw_live_target, "expected first frame with target to set servo_target");

        stage.store(1, Ordering::SeqCst);

        let mut cleared_while_active = false;
        for _ in 0..100 {
            {
                let inner = sup.inner().read().await;
                if inner.servo_target.is_none() {
                    assert!(
                        inner.policy_run_active(),
                        "policy_run_active() must remain true on Hold"
                    );
                    cleared_while_active = true;
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            cleared_while_active,
            "expected Hold on empty detections to clear servo_target while policy remains active"
        );

        {
            let mut inner = sup.inner().write().await;
            assert!(inner.stop_policy_run(Some(action_id), "STOPPED"));
        }
        let _ = runner.await;
    }

    #[tokio::test]
    async fn http_detector_missing_score_is_rejected_even_with_min_score_zero() {
        use armd::grasp::HttpDetectionSource;
        use armd::policy_runtime::{
            extract_top1_box_norm_v1, DetectionSourceAdapter, VisionFeatureSpec,
        };
        use axum::{routing::get, Json, Router};

        let app = Router::new().route(
            "/api/results/latest",
            get(|| async {
                Json(serde_json::json!({
                    "frame_id": 1,
                    "age_ms": 5.0,
                    "width": 640,
                    "height": 360,
                    "model_generation": 1,
                    "detections": [
                        {"label": "cube", "box_norm": [0.0, 0.0, 0.1, 0.1]},
                        {"label": "cube", "score": 0.0, "box_norm": [0.2, 0.3, 0.6, 0.5]}
                    ]
                }))
            }),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr: SocketAddr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let _ = axum::serve(listener, app).await;
        });

        let http_src = Arc::new(HttpDetectionSource {
            upstream: DetectorUpstream::parse(&format!("http://{addr}")).unwrap(),
            image_size_px: [640.0, 360.0],
        });
        let adapter = DetectionSourceAdapter(http_src);
        let frame = adapter
            .next_frame(0, 200)
            .await
            .unwrap()
            .expect("expected frame from local HTTP detector");
        server.abort();

        assert_eq!(frame.detections.len(), 2);
        assert!(!frame.detections[0].raw_score_valid);
        assert!(frame.detections[1].raw_score_valid);
        assert!((frame.detections[1].score - 0.0).abs() < 1e-9);

        let spec = VisionFeatureSpec {
            source: VisionSourceKind::Detector,
            layout: VisionLayout::Top1BoxNormV1,
            target_label: Some("cube".into()),
            min_score: 0.0,
            max_staleness_ms: 200,
            max_sync_skew_ms: 200,
            on_target_lost: VisionTargetLostPolicy::Stop,
            on_stale: VisionStalePolicy::Stop,
            require_model_generation: false,
        };
        let feats = extract_top1_box_norm_v1(&frame, &spec)
            .expect("detection B with explicit score 0.0 should be selected after skipping missing-score A");
        let expected = [1.0f32, 0.4, 0.4, 0.4, 0.2, 0.0];
        for i in 0..6 {
            assert!(
                (feats[i] - expected[i]).abs() < 1e-6,
                "feats[{i}]={} vs expected={}",
                feats[i],
                expected[i]
            );
        }
    }
