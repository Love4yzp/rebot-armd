
async fn run_m3_fail_closed_case(case: &str) -> (String, usize, usize, u64) {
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
    if case == "late_after_expiry" {
        hub.set_default_handshake_ttl_ms(50);
    }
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

    let lease_gen = sup.acquire_lease("conn-m3-fc").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-m3-fc".into(),
                lease_generation: lease_gen,
                policy_id: "vid_m3_fc".into(),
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

    match case {
        "late_after_expiry" => {
            hub.set_test_now_ms(Some(1_000_051));
            let _ = hub_two_step_handshake(&hub, 1, 1_000_051, 1, true);
        }
        "with_lease_loss" => {
            let _ = hub_two_step_handshake(&hub, 1, 1_000_000, 1, true);
            let _ = sup.preempt_lease("conn-hijack", "hijack").await.unwrap();
        }
        "with_model_change" => {
            let _ = hub_two_step_handshake(&hub, 1, 1_000_000, 1, true);
            hub.set_model_generation(Some(999));
        }
        _ => unreachable!(),
    }

    {
        let (lock, cvar) = &*allow_finish;
        *lock.lock().unwrap() = true;
        cvar.notify_all();
    }
    tokio::time::timeout(Duration::from_secs(5), runner)
        .await
        .expect("runner timeout")
        .expect("runner panic");

    let obs = sup.get_observation().await;
    let pol = obs.policy.expect("policy obs");
    (
        pol.stop_reason.unwrap_or_default().to_string(),
        writes.load(Ordering::SeqCst),
        non_home_writes.load(Ordering::SeqCst),
        pol.steps,
    )
}

#[tokio::test]
async fn m3_late_renewal_and_coincident_lease_or_model_change_fail_closed() {
    let (r1, w1, nh1, s1) = run_m3_fail_closed_case("late_after_expiry").await;
    assert_eq!(r1, "HANDSHAKE_EXPIRED");
    assert_eq!((w1, nh1, s1), (0, 0, 0));

    let (r2, w2, nh2, s2) = run_m3_fail_closed_case("with_lease_loss").await;
    assert_eq!(r2, "LEASE_LOST");
    assert_eq!((w2, nh2, s2), (0, 0, 0));

    let (r3, w3, nh3, s3) = run_m3_fail_closed_case("with_model_change").await;
    assert_eq!(r3, "VISION_GENERATION_CHANGED");
    assert_eq!((w3, nh3, s3), (0, 0, 0));
}

async fn run_m4_counter_case(
    initial_counters: Option<(u64, u64)>,
    initial_producer_model_gen: Option<u64>,
    mid_infer_action: impl FnOnce(&VideoEmbeddingHub, u64),
) -> (String, usize, usize, u64) {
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
        model_generation: initial_producer_model_gen,
    })
    .unwrap();

    if let Some((sme, inv)) = initial_counters {
        hub.set_counters_for_test(sme, inv);
    }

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

    let lease_gen = sup.acquire_lease("conn-m4").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-m4".into(),
                lease_generation: lease_gen,
                policy_id: "vid_m4".into(),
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

    mid_infer_action(&hub, hs.handshake_generation);

    {
        let (lock, cvar) = &*allow_finish;
        *lock.lock().unwrap() = true;
        cvar.notify_all();
    }
    tokio::time::timeout(Duration::from_secs(5), runner)
        .await
        .expect("runner timeout")
        .expect("runner panic");

    let obs = sup.get_observation().await;
    let pol = obs.policy.expect("policy obs");
    (
        pol.stop_reason.unwrap_or_default().to_string(),
        writes.load(Ordering::SeqCst),
        non_home_writes.load(Ordering::SeqCst),
        pol.steps,
    )
}

#[tokio::test]
async fn m4_producer_model_generation_u64_max_to_1_invalidates_ticket() {
    let (reason, writes, non_home, steps) = run_m4_counter_case(
        None,
        Some(u64::MAX),
        |hub, hs_gen| {
            hub.ingest_embedding(EmbeddingIngestRequest {
                handshake_generation: hs_gen,
                producer_epoch: 1,
                frame_id: 2,
                captured_at_ms: 1_000_000,
                oldest_captured_at_ms: Some(1_000_000),
                embedding: vec![1.0, 1.0],
                encoder_artifact_sha256: sha_a(),
                preprocess_config_sha256: sha_b(),
                model_generation: Some(1),
            })
            .unwrap();
        },
    )
    .await;
    assert_eq!(reason, "VISION_GENERATION_CHANGED");
    assert_eq!((writes, non_home, steps), (0, 0, 0));
}

#[tokio::test]
async fn m4_server_counters_wrap_from_u64_max_to_0_and_still_invalidate_tickets() {
    // Setting u64::MAX - 1 before spawn_policy_runner means bind_policy advances both to u64::MAX.
    let (r_model, w1, nh1, s1) = run_m4_counter_case(
        Some((u64::MAX - 1, u64::MAX - 1)),
        Some(1),
        |hub, _hs_gen| {
            assert_eq!(hub.live_ticket_state().model_generation, Some(u64::MAX));
            hub.set_model_generation(Some(2));
            assert_eq!(hub.live_ticket_state().model_generation, Some(0));
        },
    )
    .await;
    assert_eq!(r_model, "VISION_GENERATION_CHANGED");
    assert_eq!((w1, nh1, s1), (0, 0, 0));

    let (r_inv, w2, nh2, s2) = run_m4_counter_case(
        Some((u64::MAX - 1, u64::MAX - 1)),
        Some(1),
        |hub, _hs_gen| {
            assert_eq!(hub.invalidation_generation(), u64::MAX);
            let next = hub.bump_invalidation_generation();
            assert_eq!(next, 0);
        },
    )
    .await;
    assert_eq!(r_inv, "WINDOW_INVALIDATED");
    assert_eq!((w2, nh2, s2), (0, 0, 0));
}

#[tokio::test]
async fn m1_on_stale_hold_discards_expired_target_and_resumes_whereas_lease_loss_terminates() {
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
                "max_staleness_ms": 50,
                "max_window_span_ms": 300,
                "fps_staleness_budget_ms": 50,
                "on_stale": "hold",
                "encoder_artifact_sha256": sha_a(),
                "preprocess_config_sha256": sha_b()
            }
        }),
    );

    let cfg = make_6dof_config();

    // Part 1: on_stale = "hold" discards stale target mid-inference, holds, and resumes on fresh frame
    {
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
        let prepared =
            PreparedPolicy::from_backend(snapshot, contract, barrier_backend, &cfg).unwrap();

        let writes = Arc::new(AtomicUsize::new(0));
        let non_home_writes = Arc::new(AtomicUsize::new(0));
        let drv = CountingRealDriver::new(vec![0.0; 6], writes.clone(), non_home_writes.clone());
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
        sup.set_follower("so-arm101").await;

        let hub = embedding_hub_for_supervisor(&sup);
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

        let lease_gen = sup.acquire_lease("conn-m1-hold").await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;

        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-m1-hold".into(),
                    lease_generation: lease_gen,
                    policy_id: "vid_m1_hold".into(),
                    artifact_digest: digest.clone(),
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

        // Advance past frame 1 deadline (1_000_048 -> 1_000_049) while infer is running
        hub.set_test_now_ms(Some(1_000_049));

        {
            let (lock, cvar) = &*allow_finish;
            *lock.lock().unwrap() = true;
            cvar.notify_all();
        }

        tokio::time::sleep(Duration::from_millis(80)).await;
        sup.tick(0.02).await;
        let mid_obs = sup.get_observation().await;
        let mid_pol = mid_obs.policy.expect("policy still active in hold");
        assert!(mid_pol.active, "on_stale=hold must keep policy active on expiry");
        assert_eq!(mid_pol.steps, 0, "expired step target must be discarded");
        assert_eq!(non_home_writes.load(Ordering::SeqCst), 0);

        // Ingest fresh frame 2 -> policy resumes and commits targets
        hub.ingest_embedding(EmbeddingIngestRequest {
            handshake_generation: hs.handshake_generation,
            producer_epoch: 1,
            frame_id: 2,
            captured_at_ms: 1_000_049,
            oldest_captured_at_ms: Some(1_000_049),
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

    // Part 2: lease loss with on_stale = "hold" STILL terminates immediately with LEASE_LOST
    {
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
        let prepared =
            PreparedPolicy::from_backend(snapshot, contract, barrier_backend, &cfg).unwrap();

        let writes = Arc::new(AtomicUsize::new(0));
        let non_home_writes = Arc::new(AtomicUsize::new(0));
        let drv = CountingRealDriver::new(vec![0.0; 6], writes.clone(), non_home_writes.clone());
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
        sup.set_follower("so-arm101").await;

        let hub = embedding_hub_for_supervisor(&sup);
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

        let lease_gen = sup.acquire_lease("conn-m1-lease").await.unwrap();
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        sup.tick(0.02).await;
        let epoch = sup.get_observation().await.epoch_id;

        let action_id = {
            let mut inner = sup.inner().write().await;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: epoch,
                    connection_id: "conn-m1-lease".into(),
                    lease_generation: lease_gen,
                    policy_id: "vid_m1_lease".into(),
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
            compute_policy_deadline(Some(2.0)).unwrap(),
            None,
            None,
        );

        tokio::time::timeout(Duration::from_secs(5), infer_entered.notified())
            .await
            .expect("timed out waiting for BarrierBackend::infer");

        let _ = sup.preempt_lease("conn-hijack", "hijack").await.unwrap();

        {
            let (lock, cvar) = &*allow_finish;
            *lock.lock().unwrap() = true;
            cvar.notify_all();
        }
        tokio::time::timeout(Duration::from_secs(5), runner)
            .await
            .expect("runner timeout")
            .expect("runner panic");

        let obs = sup.get_observation().await;
        let pol = obs.policy.expect("policy obs");
        assert_eq!(pol.stop_reason.as_deref(), Some("LEASE_LOST"));
        assert_eq!(pol.steps, 0);
        assert_eq!(writes.load(Ordering::SeqCst), 0);
        assert_eq!(non_home_writes.load(Ordering::SeqCst), 0);
    }
}

#[tokio::test]
async fn b02_missing_oldest_captured_at_ms_rejected_400_without_mutation_or_target() {
    let mut weights = vec![0.0f32; 6 * 8];
    weights[6] = 0.1;
    weights[7] = 0.1;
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
                "max_staleness_ms": 200,
                "max_window_span_ms": 300,
                "fps_staleness_budget_ms": 200,
                "encoder_artifact_sha256": sha_a(),
                "preprocess_config_sha256": sha_b()
            }
        }),
    );

    let cfg = make_6dof_config();
    let prepared = prepare_policy(dir.path(), &cfg).unwrap();
    let writes = Arc::new(AtomicUsize::new(0));
    let non_home_writes = Arc::new(AtomicUsize::new(0));
    let drv = CountingRealDriver::new(vec![0.0; 6], writes.clone(), non_home_writes.clone());
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    sup.set_follower("so-arm101").await;

    let hub = embedding_hub_for_supervisor(&sup);
    hub.set_test_now_ms(Some(500_000));
    let addr = spawn_http_server(sup.clone(), OperatorAuth::disabled()).await;
    let client = reqwest::Client::new();

    let hs_resp = http_two_step_handshake(&client, addr, None, None, 1, 500_000, 1, None, None).await;
    assert_eq!(hs_resp.status(), reqwest::StatusCode::OK);
    let hs_gen = hs_resp.json::<serde_json::Value>().await.unwrap()["handshake_generation"]
        .as_u64()
        .unwrap();

    // 1. Omitting oldest_captured_at_ms on an empty ring returns 400 MISSING_OLDEST_TIMESTAMP
    // and never fills the ring or allows a policy runner to apply a target.
    let missing_empty = client
        .post(format!("http://{addr}/api/v1/vision/embedding"))
        .json(&serde_json::json!({
            "handshake_generation": hs_gen,
            "producer_epoch": 1,
            "frame_id": 1,
            "captured_at_ms": 500_000,
            "embedding": [1.0, 2.0],
            "encoder_artifact_sha256": sha_a(),
            "preprocess_config_sha256": sha_b()
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(missing_empty.status(), reqwest::StatusCode::BAD_REQUEST);
    let missing_json: serde_json::Value = missing_empty.json().await.unwrap();
    assert_eq!(missing_json["code"], "MISSING_OLDEST_TIMESTAMP");
    assert_eq!(hub.window_len(), 0);
    assert!(hub.frame_ids().is_empty());
    assert!(hub.window_deadlines().is_none());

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
    let lease_gen = sup.acquire_lease("conn-b02").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;
    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-b02".into(),
                lease_generation: lease_gen,
                policy_id: "vid_b02".into(),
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

    let baseline_motion_frame = sup.inner().read().await.last_motion_frame;
    writes.store(0, Ordering::SeqCst);
    non_home_writes.store(0, Ordering::SeqCst);
    let runner = spawn_policy_runner(
        sup.clone(),
        action_id,
        prepared,
        20.0,
        compute_policy_deadline(Some(0.08)).unwrap(),
        None,
        None,
    );
    tokio::time::timeout(Duration::from_secs(5), runner)
        .await
        .expect("runner timeout")
        .expect("runner panic");
    let obs = sup.get_observation().await;
    let pol = obs.policy.expect("policy obs");
    assert_eq!(pol.steps, 0);
    assert!(pol.last_shadow_target.is_none());
    assert_eq!(sup.inner().read().await.last_motion_frame, baseline_motion_frame);
    assert_eq!(writes.load(Ordering::SeqCst), 0);
    assert_eq!(non_home_writes.load(Ordering::SeqCst), 0);

    // 2. With an existing frame in the ring, a subsequent request omitting oldest_captured_at_ms
    // is rejected with 400 MISSING_OLDEST_TIMESTAMP and leaves ring contents and deadlines unchanged.
    hub.bind_policy(
        10,
        VideoEmbeddingSpec {
            embedding_dim: 2,
            history_len: 2,
            max_staleness_ms: 200,
            max_window_span_ms: 300,
            fps_staleness_budget_ms: Some(200),
            encoder_artifact_sha256: sha_a(),
            preprocess_config_sha256: sha_b(),
            embedding_norm: None,
            on_stale: armd::policy_runtime::VisionStalePolicy::Stop,
        },
        20.0,
    );
    let valid_first = client
        .post(format!("http://{addr}/api/v1/vision/embedding"))
        .json(&serde_json::json!({
            "handshake_generation": hs_gen,
            "producer_epoch": 1,
            "frame_id": 2,
            "captured_at_ms": 500_000,
            "oldest_captured_at_ms": 499_980,
            "embedding": [1.0, 2.0],
            "encoder_artifact_sha256": sha_a(),
            "preprocess_config_sha256": sha_b()
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(valid_first.status(), reqwest::StatusCode::OK);
    let frames_before = hub.frame_ids();
    let deadlines_before = hub.window_deadlines().unwrap();

    hub.set_test_now_ms(Some(500_020));
    let err_second = hub
        .ingest_embedding(EmbeddingIngestRequest {
            handshake_generation: hs_gen,
            producer_epoch: 1,
            frame_id: 3,
            captured_at_ms: 500_020,
            oldest_captured_at_ms: None,
            embedding: vec![3.0, 4.0],
            encoder_artifact_sha256: sha_a(),
            preprocess_config_sha256: sha_b(),
            model_generation: None,
        })
        .unwrap_err();
    assert_eq!(err_second.status, 400);
    assert_eq!(err_second.code, "MISSING_OLDEST_TIMESTAMP");
    assert_eq!(hub.frame_ids(), frames_before);
    assert_eq!(hub.window_deadlines().unwrap(), deadlines_before);
}

#[tokio::test]
async fn m02_unbroken_renewal_commit_past_old_ticket_expiry_holds_and_resumes() {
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
                "max_staleness_ms": 500,
                "max_window_span_ms": 500,
                "fps_staleness_budget_ms": 500,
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
    hub.set_default_handshake_ttl_ms(100);
    hub.set_test_now_ms(Some(1_000_000));
    let hs1 = hub_two_step_handshake(&hub, 1, 1_000_000, 1, true);
    assert_eq!(hs1.handshake_expires_at_ms, 1_000_100);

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

    let lease_gen = sup.acquire_lease("conn-m02").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;
    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-m02".into(),
                lease_generation: lease_gen,
                policy_id: "vid_m02".into(),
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
        compute_policy_deadline(Some(0.45)).unwrap(),
        None,
        None,
    );

    tokio::time::timeout(Duration::from_secs(5), infer_entered.notified())
        .await
        .expect("timed out waiting for BarrierBackend::infer");

    // On-time renewal at t = 1_000_090 (before hs1 expiry 1_000_100), extending to 1_000_290.
    hub.set_default_handshake_ttl_ms(200);
    hub.set_test_now_ms(Some(1_000_090));
    let hs2 = hub_two_step_handshake(&hub, 1, 1_000_090, 1, true);
    assert!(hs2.handshake_generation > hs1.handshake_generation);
    assert_eq!(hs2.handshake_expires_at_ms, 1_000_290);

    // Advance commit clock past old ticket expiry (1_000_120 > 1_000_100) while new hs2 is valid (<= 1_000_290).
    hub.set_test_now_ms(Some(1_000_120));

    {
        let (lock, cvar) = &*allow_finish;
        *lock.lock().unwrap() = true;
        cvar.notify_all();
    }

    tokio::time::sleep(Duration::from_millis(80)).await;
    sup.tick(0.02).await;
    let mid_obs = sup.get_observation().await;
    let mid_pol = mid_obs.policy.expect("policy still running in hold");
    assert!(
        mid_pol.active,
        "policy must hold cleanly across unbroken renewal even past old ticket expiry"
    );
    assert_eq!(mid_pol.steps, 0, "in-flight target from old ticket must be discarded");
    assert_eq!(non_home_writes.load(Ordering::SeqCst), 0);

    // Refill under hs2 and let the runner commit
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs2.handshake_generation,
        producer_epoch: 1,
        frame_id: 2,
        captured_at_ms: 1_000_120,
        oldest_captured_at_ms: Some(1_000_120),
        embedding: vec![1.0, 1.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: Some(1),
    })
    .unwrap();

    for _ in 0..10 {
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

#[tokio::test]
async fn r2_late_handshake_renewal_between_ticks_stops_with_handshake_expired() {
    let mut weights = vec![0.0f32; 6 * 8];
    weights[6] = 0.05;
    weights[7] = 0.05;
    let layers = make_linear_layers(8, 6, weights);
    let dir = tempdir().unwrap();
    let digest = write_rmlp_pack(
        dir.path(),
        &layers,
        serde_json::json!({
            "fps": 5.0,
            "vision": {
                "source": "video_embedding",
                "layout": "embedding_v1",
                "embedding_dim": 2,
                "history_len": 1,
                "max_staleness_ms": 500,
                "max_window_span_ms": 500,
                "fps_staleness_budget_ms": 500,
                "encoder_artifact_sha256": sha_a(),
                "preprocess_config_sha256": sha_b()
            }
        }),
    );

    let cfg = make_6dof_config();
    let prepared = prepare_policy(dir.path(), &cfg).unwrap();

    let writes = Arc::new(AtomicUsize::new(0));
    let non_home_writes = Arc::new(AtomicUsize::new(0));
    let drv = CountingRealDriver::new(vec![0.0; 6], writes.clone(), non_home_writes.clone());
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    sup.set_follower("so-arm101").await;

    let hub = embedding_hub_for_supervisor(&sup);
    hub.set_default_handshake_ttl_ms(100);
    hub.set_test_now_ms(Some(1_000_000));
    let hs1 = hub_two_step_handshake(&hub, 1, 1_000_000, 1, true);
    let initial_continuity_epoch = hub.live_ticket_state().handshake_continuity_epoch;
    assert_eq!(initial_continuity_epoch, 1);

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

    let raw_gate = make_valid_release_gate(&digest, &sha_a(), &sha_b(), 5);
    let gate = ReleaseGate::parse_and_verify(
        &raw_gate,
        &digest,
        &cfg,
        prepared.contract(),
        5.0,
        &ActiveDeploymentContext {
            scene_id: "pcb_suction".into(),
            tool_id: "suction".into(),
            calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
        },
    )
    .unwrap();

    let lease_gen = sup.acquire_lease("conn-r2-8").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;
    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-r2-8".into(),
                lease_generation: lease_gen,
                policy_id: "vid_r2_8".into(),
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
        5.0,
        compute_policy_deadline(Some(1.0)).unwrap(),
        None,
        None,
    );

    // Wait for step 1 to commit cleanly.
    let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    loop {
        sup.tick(0.02).await;
        if let Some(pol) = sup.get_observation().await.policy {
            if pol.steps >= 1 {
                break;
            }
        }
        assert!(
            tokio::time::Instant::now() < deadline,
            "timed out waiting for policy step 1 to commit"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let writes_after_step1 = non_home_writes.load(Ordering::SeqCst);
    assert_eq!(writes_after_step1, 1);

    // Between tick 1 and tick 2: hs1 expires (1_000_120 > 1_000_100), producer completes
    // a late handshake (hs2) and refills the ring buffer BEFORE tick 2 runs.
    hub.set_test_now_ms(Some(1_000_120));
    let hs2 = hub_two_step_handshake(&hub, 1, 1_000_120, 1, true);
    assert!(hs2.handshake_generation > hs1.handshake_generation);
    assert_eq!(
        hub.live_ticket_state().handshake_continuity_epoch,
        initial_continuity_epoch + 1,
        "late handshake after expiry must advance handshake_continuity_epoch"
    );
    hub.ingest_embedding(EmbeddingIngestRequest {
        handshake_generation: hs2.handshake_generation,
        producer_epoch: 1,
        frame_id: 2,
        captured_at_ms: 1_000_120,
        oldest_captured_at_ms: Some(1_000_120),
        embedding: vec![2.0, 2.0],
        encoder_artifact_sha256: sha_a(),
        preprocess_config_sha256: sha_b(),
        model_generation: Some(1),
    })
    .unwrap();

    // Tick 2 must immediately stop fail-closed with HANDSHAKE_EXPIRED and emit 0 additional targets.
    tokio::time::timeout(Duration::from_secs(5), runner)
        .await
        .expect("runner timeout")
        .expect("runner panic");

    let end_obs = sup.get_observation().await;
    let end_pol = end_obs.policy.expect("policy obs");
    assert!(!end_pol.active);
    assert_eq!(end_pol.stop_reason.as_deref(), Some("HANDSHAKE_EXPIRED"));
    assert_eq!(end_pol.steps, 1);
    assert_eq!(non_home_writes.load(Ordering::SeqCst), writes_after_step1);
}
