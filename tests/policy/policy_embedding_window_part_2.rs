
async fn run_negative_ticket_case(mutation: MidInferenceMutation) -> (String, usize, usize, u64) {
    let mut weights = vec![0.0f32; 6 * 10];
    for r in 0..4 {
        weights[r * 10 + (6 + r)] = 0.05;
    }
    let layers = make_linear_layers(10, 6, weights);

    let dir = tempdir().unwrap();
    let digest = write_rmlp_pack(
        dir.path(),
        &layers,
        serde_json::json!({
            "fps": 10.0,
            "vision": {
                "source": "video_embedding",
                "layout": "embedding_v1",
                "embedding_dim": 2,
                "history_len": 2,
                "max_staleness_ms": 300,
                "max_window_span_ms": 400,
                "fps_staleness_budget_ms": 300,
                "encoder_artifact_sha256": sha_a(),
                "preprocess_config_sha256": sha_b()
            }
        }),
    );

    let cfg = make_6dof_config();
    let snapshot = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snapshot.policy_json_bytes).unwrap();
    let inner_backend = load_backend(&snapshot, &contract).unwrap();

    let infer_entered = Arc::new(Notify::new());
    let allow_finish = Arc::new((Mutex::new(false), Condvar::new()));
    let barrier_backend = Box::new(BarrierBackend {
        inner: inner_backend,
        infer_entered: infer_entered.clone(),
        allow_finish: allow_finish.clone(),
    });
    let prepared = PreparedPolicy::from_backend(snapshot, contract, barrier_backend, &cfg).unwrap();

    let writes = Arc::new(AtomicUsize::new(0));
    let non_home_writes = Arc::new(AtomicUsize::new(0));
    let drv = CountingRealDriver::new(vec![0.0; 6], writes.clone(), non_home_writes.clone());
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    sup.set_follower("so-arm101").await;

    let hub = embedding_hub_for_supervisor(&sup);
    let ttl_ms = match mutation {
        MidInferenceMutation::HandshakeExpired => 350,
        _ => 60_000,
    };
    hub.set_default_handshake_ttl_ms(ttl_ms);

    hub.set_test_now_ms(Some(1_000_000));
    let hs = hub_two_step_handshake(&hub, 1, 1_000_000, 1, true);

    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs.handshake_generation,
        producer_epoch: 1,
        frame_id: 1,
        captured_at_ms: 1_000_000,
        oldest_captured_at_ms: Some(1_000_000),
        embedding: vec![1.0, 1.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: Some(5),
    })
    .unwrap();

    let f2_ts = match mutation {
        MidInferenceMutation::WindowNewestExpired => 1_000_050,
        _ => 1_000_250,
    };
    hub.set_test_now_ms(Some(f2_ts));
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs.handshake_generation,
        producer_epoch: 1,
        frame_id: 2,
        captured_at_ms: f2_ts as i64,
        oldest_captured_at_ms: Some(f2_ts as i64),
        embedding: vec![1.0, 1.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: Some(5),
    })
    .unwrap();

    let raw_gate = make_valid_release_gate(&digest, &sha_a(), &sha_b(), 10);
    let gate = ReleaseGate::parse_and_verify(
        &raw_gate,
        &digest,
        &cfg,
        prepared.contract(),
        10.0,
        &ActiveDeploymentContext {
            scene_id: "pcb_suction".into(),
            tool_id: "suction".into(),
            calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
        },
    )
    .unwrap();

    let lease_gen = sup.acquire_lease("conn-neg").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-neg".into(),
                lease_generation: lease_gen,
                policy_id: "vid_neg".into(),
                artifact_digest: digest,
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: true,
                verified_release_gate: Some(gate),
            })) } }
            .unwrap()
    };

    // Reset total driver write counter right before spawning the policy runner (A12).
    let baseline_motion_frame = sup.inner().read().await.last_motion_frame;
    writes.store(0, Ordering::SeqCst);
    non_home_writes.store(0, Ordering::SeqCst);

    let runner = spawn_policy_runner(
        sup.clone(),
        action_id,
        prepared,
        10.0,
        compute_policy_deadline(Some(2.0)).unwrap(),
        None,
        None,
    );

    // Deterministic barrier with timeout: wait until inference has started inside `BarrierBackend::infer`.
    tokio::time::timeout(Duration::from_secs(5), infer_entered.notified())
        .await
        .expect("timed out waiting for BarrierBackend::infer to start");

    match mutation {
        MidInferenceMutation::HandshakeExpired => {
            hub.set_test_now_ms(Some(1_000_360));
        }
        MidInferenceMutation::LeaseChanged => {
            let _ = sup.preempt_lease("conn-hijack", "hijack").await.unwrap();
        }
        MidInferenceMutation::ModelGenerationChanged => {
            hub.set_model_generation(Some(999));
        }
        MidInferenceMutation::ProducerEpochChanged => {
            hub.set_producer_epoch(2);
        }
        MidInferenceMutation::InvalidationBumped => {
            hub.bump_invalidation_generation();
        }
        MidInferenceMutation::WindowNewestExpired => {
            hub.set_test_now_ms(Some(1_000_360));
        }
        MidInferenceMutation::WindowOldestExpired => {
            hub.set_test_now_ms(Some(1_000_420));
        }
        MidInferenceMutation::PolicyRebound => {
            hub.bind_policy(
                action_id + 1,
                VideoEmbeddingSpec {
                    embedding_dim: 2,
                    history_len: 2,
                    max_staleness_ms: 300,
                    max_window_span_ms: 400,
                    fps_staleness_budget_ms: Some(300),
                    encoder_artifact_sha256: sha_a(),
                    preprocess_config_sha256: sha_b(),
                    embedding_norm: None,
                    on_stale: armd::policy_runtime::VisionStalePolicy::Stop,
                },
                10.0,
            );
        }
    }

    // Release inference and wait (with timeout) for runner to exit at the commit critical section.
    {
        let (lock, cvar) = &*allow_finish;
        *lock.lock().unwrap() = true;
        cvar.notify_all();
    }
    tokio::time::timeout(Duration::from_secs(5), runner)
        .await
        .expect("timed out waiting for policy runner to exit")
        .expect("policy runner task panicked");

    let total_writes_before_tick = writes.load(Ordering::SeqCst);
    sup.tick(0.02).await;
    let total_writes_after_tick = writes.load(Ordering::SeqCst);
    // `sup.tick` emits at most 1 idle hold write when torqued, never a policy motion frame.
    assert!(
        total_writes_after_tick <= total_writes_before_tick + 1,
        "unexpected extra driver writes across tick: before={total_writes_before_tick}, after={total_writes_after_tick}"
    );
    assert_eq!(
        sup.inner().read().await.last_motion_frame,
        baseline_motion_frame,
        "last_motion_frame must not advance when ticket commit is rejected"
    );

    let obs = sup.get_observation().await;
    let pol = obs.policy.expect("policy observation");
    assert!(
        sup.inner().read().await.servo_target.is_none(),
        "servo_target must remain None on aborted commit"
    );
    assert!(
        pol.last_shadow_target.is_none(),
        "last_shadow_target must remain None on aborted commit"
    );
    (
        pol.stop_reason.unwrap_or_default().to_string(),
        total_writes_before_tick,
        non_home_writes.load(Ordering::SeqCst),
        pol.steps,
    )
}

#[tokio::test]
async fn negative_inference_ticket_commit_tests_emit_zero_targets() {
    for (mutation, expected_reason) in [
        (MidInferenceMutation::HandshakeExpired, "HANDSHAKE_EXPIRED"),
        (MidInferenceMutation::LeaseChanged, "LEASE_LOST"),
        (MidInferenceMutation::ModelGenerationChanged, "VISION_GENERATION_CHANGED"),
        (MidInferenceMutation::ProducerEpochChanged, "PRODUCER_EPOCH_CHANGED"),
        (MidInferenceMutation::InvalidationBumped, "WINDOW_INVALIDATED"),
        (MidInferenceMutation::WindowNewestExpired, "VISION_STALE"),
        (MidInferenceMutation::WindowOldestExpired, "VISION_STALE"),
        (MidInferenceMutation::PolicyRebound, "POLICY_INSTANCE_CHANGED"),
    ] {
        let (reason, total_writes, non_home_writes, steps) =
            run_negative_ticket_case(mutation).await;
        assert_eq!(reason, expected_reason);
        assert_eq!(total_writes, 0, "expected 0 total driver writes for {expected_reason}");
        assert_eq!(non_home_writes, 0);
        assert_eq!(steps, 0);
    }
}

#[test]
fn inference_ticket_verify_checks_all_nine_fields() {
    let ticket = InferenceTicket::new(10, 2, 3, Some(4), 5, 6, 1000, 1100, 1200);
    let base_ctx = TicketVerificationContext {
        policy_instance_id: Some(10),
        lease_generation: Some(2),
        producer_epoch: Some(3),
        model_generation: Some(4),
        invalidation_generation: 5,
        clock_handshake_generation: 6,
        now_armd_ms: 1000,
    };
    assert!(ticket.verify(&base_ctx).is_ok());

    let mut c = base_ctx.clone();
    c.policy_instance_id = Some(11);
    assert!(matches!(ticket.verify(&c), Err(TicketViolation::PolicyInstanceMismatch { .. })));

    let mut c = base_ctx.clone();
    c.clock_handshake_generation = 7;
    assert!(matches!(ticket.verify(&c), Err(TicketViolation::ClockHandshakeGenerationMismatch { .. })));
}

#[test]
fn release_gate_rejects_missing_or_mismatched_encoder_and_preprocess_sha256() {
    let dir = tempdir().unwrap();
    let layers = make_linear_layers(8, 6, vec![0.0; 48]);
    let digest = write_rmlp_pack(
        dir.path(),
        &layers,
        serde_json::json!({
            "fps": 10.0,
            "vision": {
                "source": "video_embedding",
                "layout": "embedding_v1",
                "embedding_dim": 2,
                "history_len": 1,
                "max_staleness_ms": 200,
                "max_window_span_ms": 200,
                "encoder_artifact_sha256": sha_a(),
                "preprocess_config_sha256": sha_b()
            }
        }),
    );

    let cfg = make_6dof_config();
    let prepared = prepare_policy(dir.path(), &cfg).unwrap();
    let deployment = ActiveDeploymentContext {
        scene_id: "pcb_suction".into(),
        tool_id: "suction".into(),
        calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
    };

    let ok_gate = make_valid_release_gate(&digest, &sha_a(), &sha_b(), 10);
    let verified = ReleaseGate::parse_and_verify(
        &ok_gate,
        &digest,
        &cfg,
        prepared.contract(),
        10.0,
        &deployment,
    )
    .unwrap();
    assert_eq!(verified.encoder_artifact_sha256(), Some(sha_a().as_str()));
    assert_eq!(verified.preprocess_config_sha256(), Some(sha_b().as_str()));

    let mut missing_enc = ok_gate.clone();
    missing_enc.as_object_mut().unwrap().remove("encoder_artifact_sha256");
    assert!(matches!(
        ReleaseGate::parse_and_verify(&missing_enc, &digest, &cfg, prepared.contract(), 10.0, &deployment),
        Err(PolicyError::ReleaseGate(_))
    ));

    let mut missing_prep = ok_gate.clone();
    missing_prep.as_object_mut().unwrap().remove("preprocess_config_sha256");
    assert!(matches!(
        ReleaseGate::parse_and_verify(&missing_prep, &digest, &cfg, prepared.contract(), 10.0, &deployment),
        Err(PolicyError::ReleaseGate(_))
    ));

    let bad_enc = make_valid_release_gate(&digest, &sha_c(), &sha_b(), 10);
    assert!(matches!(
        ReleaseGate::parse_and_verify(&bad_enc, &digest, &cfg, prepared.contract(), 10.0, &deployment),
        Err(PolicyError::ReleaseGate(_))
    ));

    let bad_prep = make_valid_release_gate(&digest, &sha_a(), &sha_c(), 10);
    assert!(matches!(
        ReleaseGate::parse_and_verify(&bad_prep, &digest, &cfg, prepared.contract(), 10.0, &deployment),
        Err(PolicyError::ReleaseGate(_))
    ));
}

#[tokio::test]
async fn b1_single_step_init_returns_challenge_without_activating_handshake() {
    let sup = Arc::new(ArmSupervisor::new(make_6dof_config()));
    let hub = embedding_hub_for_supervisor(&sup);
    hub.set_test_now_ms(Some(50_000));
    let addr = spawn_http_server(sup.clone(), OperatorAuth::disabled()).await;
    let client = reqwest::Client::new();

    let resp = client
        .post(format!("http://{addr}/api/v1/vision/clock-handshake"))
        .json(&serde_json::json!({
            "producer_epoch": 1,
            "producer_monotonic_ms": 49_950
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(resp.status(), reqwest::StatusCode::OK);
    let body: serde_json::Value = resp.json().await.unwrap();
    assert_eq!(body["phase"], "challenge");
    assert!(body["challenge_id"].as_str().is_some_and(|s| !s.is_empty()));
    assert_eq!(body["handshake_generation"], 0);
    assert_eq!(body["measured_rtt_ms"], serde_json::Value::Null);
    assert!(hub.handshake_state().is_none(), "init must not activate handshake");

    let ing = client
        .post(format!("http://{addr}/api/v1/vision/embedding"))
        .json(&serde_json::json!({
            "handshake_generation": 0,
            "producer_epoch": 1,
            "frame_id": 1,
            "captured_at_ms": 49_950,
            "oldest_captured_at_ms": 49_950,
            "embedding": [1.0, 2.0],
            "encoder_artifact_sha256": sha_a(),
            "preprocess_config_sha256": sha_b()
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(ing.status(), reqwest::StatusCode::CONFLICT);
    assert_eq!(
        ing.json::<serde_json::Value>().await.unwrap()["code"],
        "HANDSHAKE_MISMATCH"
    );
}

#[test]
fn b1_server_measured_rtt_sets_midpoint_offset_and_bounds_uncertainty() {
    let hub = VideoEmbeddingHub::new();
    hub.set_test_now_ms(Some(100_000));

    let init = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("init".into()),
                producer_epoch: 1,
                producer_monotonic_ms: Some(99_900),
                ..Default::default()
            },
            false,
        )
        .unwrap();
    assert_eq!(init.phase, "challenge");

    // Advance server clock by 10 ms between init and confirm.
    hub.set_test_now_ms(Some(100_010));
    let confirm = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("confirm".into()),
                challenge_id: init.challenge_id,
                producer_epoch: 1,
                producer_monotonic_ms: Some(99_910),
                producer_uncertainty_ms: Some(2),
                server_uncertainty_ms: None,
                ..Default::default()
            },
            false,
        )
        .unwrap();
    assert_eq!(confirm.phase, "confirmed");
    assert_eq!(confirm.measured_rtt_ms, Some(10));
    // midpoint = 100_000 + 10 / 2 = 100_005; offset = 100_005 - 99_910 = 95
    assert_eq!(confirm.clock_offset_ms, 95);
    assert_eq!(confirm.server_uncertainty_ms, 5);
    assert_eq!(confirm.effective_uncertainty_ms, 7);

    // Zero-RTT confirm still enforces server_uncertainty_ms >= 1 (never 0).
    let init2 = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("init".into()),
                producer_epoch: 1,
                producer_monotonic_ms: Some(99_910),
                ..Default::default()
            },
            true,
        )
        .unwrap();
    let confirm2 = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("confirm".into()),
                challenge_id: init2.challenge_id,
                producer_epoch: 1,
                producer_monotonic_ms: Some(99_910),
                producer_uncertainty_ms: Some(0),
                server_uncertainty_ms: Some(0),
                ..Default::default()
            },
            true,
        )
        .unwrap();
    assert_eq!(confirm2.measured_rtt_ms, Some(0));
    assert_eq!(confirm2.server_uncertainty_ms, 1);
    assert_eq!(confirm2.effective_uncertainty_ms, 1);
}

#[test]
fn b1_excessive_server_measured_rtt_rejected_without_clobbering_active_state() {
    let hub = VideoEmbeddingHub::new();
    hub.set_test_now_ms(Some(200_000));
    let hs = hub_two_step_handshake(&hub, 1, 200_000, 1, true);
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs.handshake_generation,
        producer_epoch: 1,
        frame_id: 1,
        captured_at_ms: 200_000,
        oldest_captured_at_ms: Some(200_000),
        embedding: vec![1.0, 2.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: None,
    })
    .unwrap();
    let prev_hs = hub.handshake_state().unwrap();

    // Same-host: 10 ms RTT -> server_unc=5 + producer_unc=1 = 6 > 5 -> UNCERTAINTY_EXCEEDED
    let init_local = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("init".into()),
                producer_epoch: 1,
                producer_monotonic_ms: Some(200_000),
                ..Default::default()
            },
            true,
        )
        .unwrap();
    hub.set_test_now_ms(Some(200_010));
    let err_local = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("confirm".into()),
                challenge_id: init_local.challenge_id,
                producer_epoch: 1,
                producer_monotonic_ms: Some(200_010),
                producer_uncertainty_ms: Some(1),
                ..Default::default()
            },
            true,
        )
        .unwrap_err();
    assert_eq!(err_local.code, "UNCERTAINTY_EXCEEDED");
    assert_eq!(hub.handshake_state().unwrap(), prev_hs);
    assert_eq!(hub.frame_ids(), vec![1]);

    // Remote: 50 ms RTT -> server_unc=25 + producer_unc=1 = 26 > 25 -> UNCERTAINTY_EXCEEDED
    let init_remote = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("init".into()),
                producer_epoch: 1,
                producer_monotonic_ms: Some(200_010),
                ..Default::default()
            },
            false,
        )
        .unwrap();
    hub.set_test_now_ms(Some(200_060));
    let err_remote = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("confirm".into()),
                challenge_id: init_remote.challenge_id,
                producer_epoch: 1,
                producer_monotonic_ms: Some(200_060),
                producer_uncertainty_ms: Some(1),
                ..Default::default()
            },
            false,
        )
        .unwrap_err();
    assert_eq!(err_remote.code, "UNCERTAINTY_EXCEEDED");
    assert_eq!(hub.handshake_state().unwrap(), prev_hs);
    assert_eq!(hub.frame_ids(), vec![1]);
}

#[test]
fn b1_replayed_expired_and_stale_challenge_rejected() {
    let hub = VideoEmbeddingHub::new();
    hub.set_test_now_ms(Some(300_000));

    // Replay check
    let init1 = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("init".into()),
                producer_epoch: 1,
                producer_monotonic_ms: Some(300_000),
                ..Default::default()
            },
            true,
        )
        .unwrap();
    let cid1 = init1.challenge_id.clone().unwrap();
    hub.clock_handshake(
        ClockHandshakeRequest {
            phase: Some("confirm".into()),
            challenge_id: Some(cid1.clone()),
            producer_epoch: 1,
            producer_monotonic_ms: Some(300_000),
            producer_uncertainty_ms: Some(1),
            ..Default::default()
        },
        true,
    )
    .unwrap();
    let replay = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("confirm".into()),
                challenge_id: Some(cid1),
                producer_epoch: 1,
                producer_monotonic_ms: Some(300_000),
                producer_uncertainty_ms: Some(1),
                ..Default::default()
            },
            true,
        )
        .unwrap_err();
    assert_eq!(replay.code, "INVALID_CHALLENGE");

    // Expired challenge check (> 5_000 ms)
    let init2 = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("init".into()),
                producer_epoch: 1,
                producer_monotonic_ms: Some(300_000),
                ..Default::default()
            },
            true,
        )
        .unwrap();
    hub.set_test_now_ms(Some(305_001));
    let expired = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("confirm".into()),
                challenge_id: init2.challenge_id,
                producer_epoch: 1,
                producer_monotonic_ms: Some(305_001),
                producer_uncertainty_ms: Some(1),
                ..Default::default()
            },
            true,
        )
        .unwrap_err();
    assert_eq!(expired.code, "CHALLENGE_EXPIRED");

    // Stale challenge check (superseded by a newer confirmed handshake generation)
    let init_a = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("init".into()),
                producer_epoch: 1,
                producer_monotonic_ms: Some(305_001),
                ..Default::default()
            },
            true,
        )
        .unwrap();
    let _hs_b = hub_two_step_handshake(&hub, 1, 305_001, 1, true);
    let stale = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("confirm".into()),
                challenge_id: init_a.challenge_id,
                producer_epoch: 1,
                producer_monotonic_ms: Some(305_001),
                producer_uncertainty_ms: Some(1),
                ..Default::default()
            },
            true,
        )
        .unwrap_err();
    assert_eq!(stale.code, "CHALLENGE_STALE");
}

#[tokio::test]
async fn b1_oldest_plausible_age_enforced_at_ingest_and_pre_commit() {
    let layers = make_linear_layers(8, 6, vec![0.05; 48]);
    let dir = tempdir().unwrap();
    let digest = write_rmlp_pack(
        dir.path(),
        &layers,
        serde_json::json!({
            "fps": 10.0,
            "vision": {
                "source": "video_embedding",
                "layout": "embedding_v1",
                "embedding_dim": 2,
                "history_len": 1,
                "max_staleness_ms": 50,
                "max_window_span_ms": 200,
                "fps_staleness_budget_ms": 50,
                "encoder_artifact_sha256": sha_a(),
                "preprocess_config_sha256": sha_b()
            }
        }),
    );

    let cfg = make_6dof_config();
    let snapshot = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snapshot.policy_json_bytes).unwrap();
    let inner_backend = load_backend(&snapshot, &contract).unwrap();
    let infer_entered = Arc::new(Notify::new());
    let allow_finish = Arc::new((Mutex::new(false), Condvar::new()));
    let barrier_backend = Box::new(BarrierBackend {
        inner: inner_backend,
        infer_entered: infer_entered.clone(),
        allow_finish: allow_finish.clone(),
    });
    let prepared = PreparedPolicy::from_backend(snapshot, contract, barrier_backend, &cfg).unwrap();

    let writes = Arc::new(AtomicUsize::new(0));
    let non_home_writes = Arc::new(AtomicUsize::new(0));
    let drv = CountingRealDriver::new(vec![0.0; 6], writes.clone(), non_home_writes.clone());
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    sup.set_follower("so-arm101").await;

    let hub = embedding_hub_for_supervisor(&sup);
    hub.set_test_now_ms(Some(1_000_000));
    let init = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("init".into()),
                producer_epoch: 1,
                producer_monotonic_ms: Some(1_000_000),
                ..Default::default()
            },
            true,
        )
        .unwrap();
    let hs = hub
        .clock_handshake(
            ClockHandshakeRequest {
                phase: Some("confirm".into()),
                challenge_id: init.challenge_id,
                producer_epoch: 1,
                producer_monotonic_ms: Some(1_000_000),
                producer_uncertainty_ms: Some(3),
                server_uncertainty_ms: Some(2),
                ..Default::default()
            },
            true,
        )
        .unwrap();
    assert_eq!(hs.effective_uncertainty_ms, 5);

    let spec = prepared.contract().video_embedding.clone().unwrap();
    hub.bind_policy(99, spec, 10.0);

    // At ingest: nominal age 46 <= 50, but 46 + 5 = 51 > 50 -> STALE_FRAME
    let err_ingest = hub
        .ingest_embedding(EmbeddingIngestRequest {
            handshake_generation: hs.handshake_generation,
            producer_epoch: 1,
            frame_id: 1,
            captured_at_ms: 1_000_000 - 46,
            oldest_captured_at_ms: Some(1_000_000 - 46),
            embedding: vec![1.0, 1.0],
            encoder_artifact_sha256: sha_a(),
            preprocess_config_sha256: sha_b(),
            model_generation: Some(1),
        })
        .unwrap_err();
    assert_eq!(err_ingest.code, "STALE_FRAME");

    // Ingest at nominal age 40 (40 + 5 = 45 <= 50 -> accepted)
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs.handshake_generation,
        producer_epoch: 1,
        frame_id: 2,
        captured_at_ms: 1_000_000 - 40,
        oldest_captured_at_ms: Some(1_000_000 - 40),
        embedding: vec![1.0, 1.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: Some(1),
    })
    .unwrap();

    let raw_gate = make_valid_release_gate(&digest, &sha_a(), &sha_b(), 10);
    let gate = ReleaseGate::parse_and_verify(
        &raw_gate,
        &digest,
        &cfg,
        prepared.contract(),
        10.0,
        &ActiveDeploymentContext {
            scene_id: "pcb_suction".into(),
            tool_id: "suction".into(),
            calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
        },
    )
    .unwrap();

    let lease_gen = sup.acquire_lease("conn-b1").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-b1".into(),
                lease_generation: lease_gen,
                policy_id: "vid_b1".into(),
                artifact_digest: digest,
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: true,
                verified_release_gate: Some(gate),
            })) } }
            .unwrap()
    };

    writes.store(0, Ordering::SeqCst);
    non_home_writes.store(0, Ordering::SeqCst);

    let runner = spawn_policy_runner(
        sup.clone(),
        action_id,
        prepared,
        10.0,
        compute_policy_deadline(Some(2.0)).unwrap(),
        None,
        None,
    );

    tokio::time::timeout(Duration::from_secs(5), infer_entered.notified())
        .await
        .expect("timed out waiting for BarrierBackend::infer");

    // Advance by 6 ms: nominal age = 46 <= 50, but 46 + 5 = 51 > 50 -> pre-commit rejects!
    hub.advance_test_now_ms(6);

    {
        let (lock, cvar) = &*allow_finish;
        *lock.lock().unwrap() = true;
        cvar.notify_all();
    }
    tokio::time::timeout(Duration::from_secs(5), runner)
        .await
        .expect("runner timeout")
        .expect("runner panic");

    assert_eq!(writes.load(Ordering::SeqCst), 0);
    assert_eq!(non_home_writes.load(Ordering::SeqCst), 0);
    let obs = sup.get_observation().await;
    let pol = obs.policy.expect("policy obs");
    assert_eq!(pol.stop_reason.as_deref(), Some("VISION_STALE"));
    assert_eq!(pol.steps, 0);
}

#[tokio::test]
async fn b2_http_ingest_enforces_oldest_endpoint_staleness_and_bounds() {
    let sup = Arc::new(ArmSupervisor::new(make_6dof_config()));
    let hub = embedding_hub_for_supervisor(&sup);
    hub.set_test_now_ms(Some(500_000));
    let addr = spawn_http_server(sup.clone(), OperatorAuth::disabled()).await;
    let client = reqwest::Client::new();

    let hs_resp = http_two_step_handshake(&client, addr, None, None, 1, 500_000, 1, Some(1), None).await;
    assert_eq!(hs_resp.status(), reqwest::StatusCode::OK);
    let hs_json: serde_json::Value = hs_resp.json().await.unwrap();
    assert_eq!(hs_json["effective_uncertainty_ms"], 2);
    let hs_gen = hs_json["handshake_generation"].as_u64().unwrap();

    hub.bind_policy(
        1,
        VideoEmbeddingSpec {
            embedding_dim: 2,
            history_len: 1,
            max_staleness_ms: 50,
            max_window_span_ms: 200,
            fps_staleness_budget_ms: Some(50),
            encoder_artifact_sha256: sha_a(),
            preprocess_config_sha256: sha_b(),
            embedding_norm: None,
            on_stale: armd::policy_runtime::VisionStalePolicy::Stop,
        },
        10.0,
    );

    // Invalid bounds: oldest_captured_at_ms > captured_at_ms -> 400 INVALID_CLIP_BOUNDS
    let bad_bounds = client
        .post(format!("http://{addr}/api/v1/vision/embedding"))
        .json(&serde_json::json!({
            "handshake_generation": hs_gen,
            "producer_epoch": 1,
            "frame_id": 1,
            "captured_at_ms": 499_990,
            "oldest_captured_at_ms": 499_995,
            "embedding": [1.0, 2.0],
            "encoder_artifact_sha256": sha_a(),
            "preprocess_config_sha256": sha_b()
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(bad_bounds.status(), reqwest::StatusCode::BAD_REQUEST);
    assert_eq!(
        bad_bounds.json::<serde_json::Value>().await.unwrap()["code"],
        "INVALID_CLIP_BOUNDS"
    );

    // Newest endpoint is fresh (age 5 ms), but oldest endpoint age 80 + unc 2 = 82 > eff_staleness 50 -> 400 STALE_FRAME
    let stale_oldest = client
        .post(format!("http://{addr}/api/v1/vision/embedding"))
        .json(&serde_json::json!({
            "handshake_generation": hs_gen,
            "producer_epoch": 1,
            "frame_id": 2,
            "captured_at_ms": 499_995,
            "oldest_captured_at_ms": 499_920,
            "embedding": [1.0, 2.0],
            "encoder_artifact_sha256": sha_a(),
            "preprocess_config_sha256": sha_b()
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(stale_oldest.status(), reqwest::StatusCode::BAD_REQUEST);
    assert_eq!(
        stale_oldest.json::<serde_json::Value>().await.unwrap()["code"],
        "STALE_FRAME"
    );

    // Accepted when oldest endpoint age 48 + unc 2 = 50 <= 50
    let ok_clip = client
        .post(format!("http://{addr}/api/v1/vision/embedding"))
        .json(&serde_json::json!({
            "handshake_generation": hs_gen,
            "producer_epoch": 1,
            "frame_id": 3,
            "captured_at_ms": 499_995,
            "oldest_captured_at_ms": 499_952,
            "embedding": [1.0, 2.0],
            "encoder_artifact_sha256": sha_a(),
            "preprocess_config_sha256": sha_b()
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(ok_clip.status(), reqwest::StatusCode::OK);
    let ok_json: serde_json::Value = ok_clip.json().await.unwrap();
    assert_eq!(ok_json["mapped_oldest_captured_at_ms"], 499_952);
}

#[tokio::test]
async fn b2_mid_inference_temporal_clip_oldest_endpoint_expires_blocks_commit() {
    let layers = make_linear_layers(8, 6, vec![0.05; 48]);
    let dir = tempdir().unwrap();
    let digest = write_rmlp_pack(
        dir.path(),
        &layers,
        serde_json::json!({
            "fps": 10.0,
            "vision": {
                "source": "video_embedding",
                "layout": "embedding_v1",
                "embedding_dim": 2,
                "history_len": 1,
                "max_staleness_ms": 100,
                "max_window_span_ms": 300,
                "fps_staleness_budget_ms": 100,
                "encoder_artifact_sha256": sha_a(),
                "preprocess_config_sha256": sha_b()
            }
        }),
    );

    let cfg = make_6dof_config();
    let snapshot = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snapshot.policy_json_bytes).unwrap();
    let inner_backend = load_backend(&snapshot, &contract).unwrap();
    let infer_entered = Arc::new(Notify::new());
    let allow_finish = Arc::new((Mutex::new(false), Condvar::new()));
    let barrier_backend = Box::new(BarrierBackend {
        inner: inner_backend,
        infer_entered: infer_entered.clone(),
        allow_finish: allow_finish.clone(),
    });
    let prepared = PreparedPolicy::from_backend(snapshot, contract, barrier_backend, &cfg).unwrap();

    let writes = Arc::new(AtomicUsize::new(0));
    let non_home_writes = Arc::new(AtomicUsize::new(0));
    let drv = CountingRealDriver::new(vec![0.0; 6], writes.clone(), non_home_writes.clone());
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    sup.set_follower("so-arm101").await;

    let hub = embedding_hub_for_supervisor(&sup);
    // Handshake with unc = 2 (server=1, producer=1)
    hub.set_test_now_ms(Some(1_000_000));
    let hs = hub_two_step_handshake(&hub, 1, 1_000_000, 1, true);
    assert_eq!(hs.effective_uncertainty_ms, 2);

    // Clip [oldest=999_910, newest=1_000_000].
    // eff_staleness = 100, unc = 2 -> exact deadline = 999_910 + 100 - 2 = 1_000_008.
    // Newest endpoint deadline would be 1_000_098 (plenty of slack).
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs.handshake_generation,
        producer_epoch: 1,
        frame_id: 1,
        captured_at_ms: 1_000_000,
        oldest_captured_at_ms: Some(999_910),
        embedding: vec![1.0, 1.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: Some(1),
    })
    .unwrap();

    // Advance to the exact oldest-endpoint deadline so sampling succeeds.
    hub.set_test_now_ms(Some(1_000_008));

    let raw_gate = make_valid_release_gate(&digest, &sha_a(), &sha_b(), 10);
    let gate = ReleaseGate::parse_and_verify(
        &raw_gate,
        &digest,
        &cfg,
        prepared.contract(),
        10.0,
        &ActiveDeploymentContext {
            scene_id: "pcb_suction".into(),
            tool_id: "suction".into(),
            calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
        },
    )
    .unwrap();

    let lease_gen = sup.acquire_lease("conn-b2").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-b2".into(),
                lease_generation: lease_gen,
                policy_id: "vid_b2".into(),
                artifact_digest: digest,
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: true,
                verified_release_gate: Some(gate),
            })) } }
            .unwrap()
    };

    writes.store(0, Ordering::SeqCst);
    non_home_writes.store(0, Ordering::SeqCst);

    let runner = spawn_policy_runner(
        sup.clone(),
        action_id,
        prepared,
        10.0,
        compute_policy_deadline(Some(2.0)).unwrap(),
        None,
        None,
    );

    tokio::time::timeout(Duration::from_secs(5), infer_entered.notified())
        .await
        .expect("timed out waiting for BarrierBackend::infer");

    // Advance by 1 ms: oldest endpoint expires (1_000_009 > 1_000_008) while newest (age 9+2=11 <= 100) is fresh!
    hub.set_test_now_ms(Some(1_000_009));

    {
        let (lock, cvar) = &*allow_finish;
        *lock.lock().unwrap() = true;
        cvar.notify_all();
    }
    tokio::time::timeout(Duration::from_secs(5), runner)
        .await
        .expect("runner timeout")
        .expect("runner panic");

    assert_eq!(writes.load(Ordering::SeqCst), 0);
    assert_eq!(non_home_writes.load(Ordering::SeqCst), 0);
    let obs = sup.get_observation().await;
    let pol = obs.policy.expect("policy obs");
    assert_eq!(pol.stop_reason.as_deref(), Some("VISION_STALE"));
    assert_eq!(pol.steps, 0);
}

#[tokio::test]
async fn m3_unbroken_renewal_mid_inference_discards_target_holds_and_resumes() {
    let mut weights = vec![0.0f32; 6 * 8];
    weights[6] = 0.05;
    weights[7] = 0.05;
    let layers = make_linear_layers(8, 6, weights);
    let dir = tempdir().unwrap();
    let digest = write_rmlp_pack(
        dir.path(),
        &layers,
        serde_json::json!({
            "fps": 20.0,
            "vision": {
                "source": "video_embedding",
                "layout": "embedding_v1",
                "embedding_dim": 2,
                "history_len": 1,
                "max_staleness_ms": 300,
                "max_window_span_ms": 300,
                "fps_staleness_budget_ms": 300,
                "encoder_artifact_sha256": sha_a(),
                "preprocess_config_sha256": sha_b()
            }
        }),
    );

    let cfg = make_6dof_config();
    let snapshot = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snapshot.policy_json_bytes).unwrap();
    let inner_backend = load_backend(&snapshot, &contract).unwrap();
    let infer_entered = Arc::new(Notify::new());
    let allow_finish = Arc::new((Mutex::new(false), Condvar::new()));
    let barrier_backend = Box::new(BarrierBackend {
        inner: inner_backend,
        infer_entered: infer_entered.clone(),
        allow_finish: allow_finish.clone(),
    });
    let prepared = PreparedPolicy::from_backend(snapshot, contract, barrier_backend, &cfg).unwrap();

    let writes = Arc::new(AtomicUsize::new(0));
    let non_home_writes = Arc::new(AtomicUsize::new(0));
    let drv = CountingRealDriver::new(vec![0.0; 6], writes.clone(), non_home_writes.clone());
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    sup.set_follower("so-arm101").await;

    let hub = embedding_hub_for_supervisor(&sup);
    hub.set_test_now_ms(Some(1_000_000));
    let hs1 = hub_two_step_handshake(&hub, 1, 1_000_000, 1, true);
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs1.handshake_generation,
        producer_epoch: 1,
        frame_id: 1,
        captured_at_ms: 1_000_000,
        oldest_captured_at_ms: Some(1_000_000),
        embedding: vec![1.0, 1.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: Some(1),
    })
    .unwrap();

    let raw_gate = make_valid_release_gate(&digest, &sha_a(), &sha_b(), 20);
    let gate = ReleaseGate::parse_and_verify(
        &raw_gate,
        &digest,
        &cfg,
        prepared.contract(),
        20.0,
        &ActiveDeploymentContext {
            scene_id: "pcb_suction".into(),
            tool_id: "suction".into(),
            calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
        },
    )
    .unwrap();

    let lease_gen = sup.acquire_lease("conn-m3").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-m3".into(),
                lease_generation: lease_gen,
                policy_id: "vid_m3".into(),
                artifact_digest: digest,
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: true,
                verified_release_gate: Some(gate),
            })) } }
            .unwrap()
    };

    writes.store(0, Ordering::SeqCst);
    non_home_writes.store(0, Ordering::SeqCst);

    let runner = spawn_policy_runner(
        sup.clone(),
        action_id,
        prepared,
        20.0,
        compute_policy_deadline(Some(0.35)).unwrap(),
        None,
        None,
    );

    tokio::time::timeout(Duration::from_secs(5), infer_entered.notified())
        .await
        .expect("timed out waiting for BarrierBackend::infer");

    // Unbroken same-epoch renewal while prior handshake is still valid (1_000_020 <= 1_060_000)
    hub.set_test_now_ms(Some(1_000_020));
    let hs2 = hub_two_step_handshake(&hub, 1, 1_000_020, 1, true);
    assert!(hs2.handshake_generation > hs1.handshake_generation);

    // Allow step 1 (and subsequent steps) to proceed
    {
        let (lock, cvar) = &*allow_finish;
        *lock.lock().unwrap() = true;
        cvar.notify_all();
    }

    // Step 1's target must be discarded and policy held while waiting for frames under hs2
    tokio::time::sleep(Duration::from_millis(80)).await;
    sup.tick(0.02).await;
    let mid_obs = sup.get_observation().await;
    let mid_pol = mid_obs.policy.expect("policy still running in hold");
    assert!(mid_pol.active, "policy must remain active during unbroken renewal hold");
    assert_eq!(mid_pol.steps, 0, "in-flight target from old handshake must be discarded");
    assert_eq!(non_home_writes.load(Ordering::SeqCst), 0);

    // Refill under hs2 and let the runner commit
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs2.handshake_generation,
        producer_epoch: 1,
        frame_id: 2,
        captured_at_ms: 1_000_020,
        oldest_captured_at_ms: Some(1_000_020),
        embedding: vec![1.0, 1.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: Some(1),
    })
    .unwrap();

    for _ in 0..8 {
        tokio::time::sleep(Duration::from_millis(45)).await;
        sup.tick(0.02).await;
    }
    tokio::time::timeout(Duration::from_secs(5), runner)
        .await
        .expect("runner timeout")
        .expect("runner panic");

    let end_obs = sup.get_observation().await;
    let end_pol = end_obs.policy.expect("policy obs");
    assert_eq!(end_pol.stop_reason.as_deref(), Some("MAX_SECONDS"));
    assert!(end_pol.steps >= 1);
    assert_eq!(end_pol.vision_frame_id, Some(2));
    assert!(non_home_writes.load(Ordering::SeqCst) >= 1);
}

#[test]
fn m3_repeated_renewal_without_frames_times_out_after_max_window_span() {
    let hub = VideoEmbeddingHub::new();
    let spec = VideoEmbeddingSpec {
        embedding_dim: 2,
        history_len: 1,
        max_staleness_ms: 200,
        max_window_span_ms: 250,
        fps_staleness_budget_ms: Some(200),
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        embedding_norm: None,
        on_stale: armd::policy_runtime::VisionStalePolicy::Stop,
    };
    hub.set_test_now_ms(Some(1_000_000));
    hub.bind_policy(1, spec.clone(), 20.0);
    let hs1 = hub_two_step_handshake(&hub, 1, 1_000_000, 1, true);
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs1.handshake_generation,
        producer_epoch: 1,
        frame_id: 1,
        captured_at_ms: 1_000_000,
        oldest_captured_at_ms: Some(1_000_000),
        embedding: vec![1.0, 2.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: None,
    })
    .unwrap();
    assert!(matches!(
        hub.sample_window(&spec, 1_000_000),
        armd::policy_runtime::vision::EmbeddingSampleDecision::Ready(_)
    ));

    // Unbroken renewal at 1_000_050 starts refill timer at 1_000_050
    hub.set_test_now_ms(Some(1_000_050));
    let _hs2 = hub_two_step_handshake(&hub, 1, 1_000_050, 1, true);
    assert!(matches!(
        hub.sample_window(&spec, 1_000_000),
        armd::policy_runtime::vision::EmbeddingSampleDecision::Hold
    ));

    // Repeated renewal at 1_000_200 without frames MUST NOT reset refill_started_at_ms
    hub.set_test_now_ms(Some(1_000_200));
    let _hs3 = hub_two_step_handshake(&hub, 1, 1_000_200, 1, true);
    assert!(matches!(
        hub.sample_window(&spec, 1_000_000),
        armd::policy_runtime::vision::EmbeddingSampleDecision::Hold
    ));

    // At 1_000_300 (elapsed 250 <= 250): still Hold
    hub.set_test_now_ms(Some(1_000_300));
    assert!(matches!(
        hub.sample_window(&spec, 1_000_000),
        armd::policy_runtime::vision::EmbeddingSampleDecision::Hold
    ));

    // At 1_000_301 (elapsed 251 > 250): bounded refill hold expires -> VISION_STALE
    hub.set_test_now_ms(Some(1_000_301));
    assert!(matches!(
        hub.sample_window(&spec, 1_000_000),
        armd::policy_runtime::vision::EmbeddingSampleDecision::Stop { reason: "VISION_STALE", .. }
    ));
}
