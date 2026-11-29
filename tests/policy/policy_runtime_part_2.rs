
#[tokio::test]
async fn inference_error_terminates_action_as_failed_with_code_and_message() {
    // Part A: NON_FINITE from NaN measured_positions
    let dir = tempdir().unwrap();
    let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
    write_rmlp_pack(dir.path(), &["j1", "j2", "j3", "j4", "j5", "j6"], "rad", &layers, serde_json::json!({}));
    let cfg = make_6dof_config();
    let prepared = prepare_policy(dir.path(), &cfg).unwrap();
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let gen = sup.acquire_lease("conn-nan").await.unwrap();
    let epoch = sup.get_observation().await.epoch_id;
    let action_id = {
        let mut inner = sup.inner().write().await;
        inner.measured_positions[0] = f32::NAN;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-nan".into(),
                lease_generation: gen,
                policy_id: "p_nan".into(),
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
    let runner = spawn_policy_runner(sup.clone(), action_id, prepared, 25.0, None, None, None);
    let _ = runner.await;

    {
        let inner = sup.inner().read().await;
        let act = inner.last_action.as_ref().expect("last_action present");
        assert_eq!(act.id, action_id);
        assert_eq!(act.state, "failed", "inference error must mark action failed, not cancelled");
        assert_eq!(act.code.as_deref(), Some("NON_FINITE"));
        assert!(act.message.as_deref().is_some_and(|m| !m.is_empty()), "expected non-empty error message");
        assert_eq!(
            inner.policy_observation().unwrap().stop_reason.as_deref(),
            Some("NON_FINITE")
        );
    }

    // Part B: INFERENCE_ERROR from backend failure
    struct FailingBackend;
    impl PolicyBackend for FailingBackend {
        fn backend_name(&self) -> &'static str { "mock-fail" }
        fn input_dim(&self) -> usize { 6 }
        fn output_dim(&self) -> usize { 6 }
        fn infer(&mut self, _input: &[f32], _output: &mut [f32]) -> Result<(), PolicyError> {
            Err(PolicyError::InferenceFailed("backend execution fault".into()))
        }
    }

    let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();
    let prepared_fail = PreparedPolicy::from_backend(snap, contract, Box::new(FailingBackend), &cfg).unwrap();

    let sup2 = Arc::new(ArmSupervisor::new(cfg));
    let gen2 = sup2.acquire_lease("conn-fail").await.unwrap();
    let epoch2 = sup2.get_observation().await.epoch_id;
    let action_id2 = {
        let mut inner = sup2.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch2,
                connection_id: "conn-fail".into(),
                lease_generation: gen2,
                policy_id: "p_fail".into(),
                artifact_digest: prepared_fail.artifact_digest().to_string(),
                backend: prepared_fail.backend_name().to_string(),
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
    let runner2 = spawn_policy_runner(sup2.clone(), action_id2, prepared_fail, 25.0, None, None, None);
    let _ = runner2.await;

    let inner2 = sup2.inner().read().await;
    let act2 = inner2.last_action.as_ref().expect("last_action present");
    assert_eq!(act2.id, action_id2);
    assert_eq!(act2.state, "failed", "backend error must mark action failed, not cancelled");
    assert_eq!(act2.code.as_deref(), Some("INFERENCE_ERROR"));
    assert!(
        act2.message.as_deref().is_some_and(|m| m.contains("backend execution fault")),
        "expected error message to preserve backend error, got {:?}",
        act2.message
    );
    assert_eq!(
        inner2.policy_observation().unwrap().stop_reason.as_deref(),
        Some("INFERENCE_ERROR")
    );
}

#[tokio::test]
async fn expired_deadline_before_submission_finishes_done_and_applies_no_target() {
    let dir = tempdir().unwrap();
    let layers = vec![MlpLayerSpec::new(
        6,
        6,
        Activation::None,
        vec![0.0; 36],
        vec![0.15, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    write_rmlp_pack(dir.path(), &["j1", "j2", "j3", "j4", "j5", "j6"], "rad", &layers, serde_json::json!({}));

    let cfg = make_6dof_config();

    // Part A: Deadline already expired at runner start.
    let prepared_a = prepare_policy(dir.path(), &cfg).unwrap();
    let sup_a = Arc::new(ArmSupervisor::new(cfg.clone()));
    let gen_a = sup_a.acquire_lease("conn-dl-a").await.unwrap();
    sup_a.enable_torque(sup_a.capture_admission_stamp()).await.unwrap();
    sup_a.tick(0.02).await;
    let epoch_a = sup_a.get_observation().await.epoch_id;
    let id_a = {
        let mut inner = sup_a.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch_a,
                connection_id: "conn-dl-a".into(),
                lease_generation: gen_a,
                policy_id: "p_dl_a".into(),
                artifact_digest: prepared_a.artifact_digest().to_string(),
                backend: prepared_a.backend_name().to_string(),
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
    let expired = Some(Instant::now() - Duration::from_millis(10));
    let runner_a = spawn_policy_runner(sup_a.clone(), id_a, prepared_a, 25.0, expired, None, None);
    let _ = runner_a.await;
    {
        let inner = sup_a.inner().read().await;
        assert!(inner.servo_target.is_none());
        let act = inner.last_action.as_ref().unwrap();
        assert_eq!(act.state, "done");
        let pol = inner.policy_observation().unwrap();
        assert_eq!(pol.stop_reason.as_deref(), Some("MAX_SECONDS"));
        assert_eq!(pol.steps, 0);
    }

    // Part B: Deadline expires DURING step_infer -> post-inference check under write lock blocks policy_step.
    struct SlowBackend {
        calls: Arc<AtomicUsize>,
    }
    impl PolicyBackend for SlowBackend {
        fn backend_name(&self) -> &'static str { "mock-slow" }
        fn input_dim(&self) -> usize { 6 }
        fn output_dim(&self) -> usize { 6 }
        fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
            self.calls.fetch_add(1, Ordering::SeqCst);
            std::thread::sleep(Duration::from_millis(60));
            output.copy_from_slice(&[0.15, 0.0, 0.0, 0.0, 0.0, 0.0]);
            Ok(())
        }
    }

    let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();
    let calls = Arc::new(AtomicUsize::new(0));
    let prepared_b = PreparedPolicy::from_backend(
        snap,
        contract,
        Box::new(SlowBackend { calls: calls.clone() }),
        &cfg,
    )
    .unwrap();
    let sup_b = Arc::new(ArmSupervisor::new(cfg));
    let gen_b = sup_b.acquire_lease("conn-dl-b").await.unwrap();
    sup_b.enable_torque(sup_b.capture_admission_stamp()).await.unwrap();
    sup_b.tick(0.02).await;
    let epoch_b = sup_b.get_observation().await.epoch_id;
    let id_b = {
        let mut inner = sup_b.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch_b,
                connection_id: "conn-dl-b".into(),
                lease_generation: gen_b,
                policy_id: "p_dl_b".into(),
                artifact_digest: prepared_b.artifact_digest().to_string(),
                backend: prepared_b.backend_name().to_string(),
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
    // Deadline is in the future at first check (~0ms), then expires while infer() sleeps 60ms.
    let tight_deadline = Some(Instant::now() + Duration::from_millis(20));
    let runner_b = spawn_policy_runner(sup_b.clone(), id_b, prepared_b, 25.0, tight_deadline, None, None);
    let _ = runner_b.await;

    assert_eq!(calls.load(Ordering::SeqCst), 1, "infer() must have run once before post-inference deadline check");
    let inner_b = sup_b.inner().read().await;
    assert!(inner_b.servo_target.is_none(), "post-inference deadline check must not set servo_target");
    assert_eq!(inner_b.last_action.as_ref().unwrap().state, "done");
    let pol_b = inner_b.policy_observation().unwrap();
    assert_eq!(pol_b.stop_reason.as_deref(), Some("MAX_SECONDS"));
    assert_eq!(pol_b.steps, 0);
}

#[tokio::test]
async fn deadline_races_tick_wait_and_slow_inference_wait() {
    let dir = tempdir().unwrap();
    let layers = vec![MlpLayerSpec::new(
        6,
        6,
        Activation::None,
        vec![0.0; 36],
        vec![0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    write_rmlp_pack(
        dir.path(),
        &["j1", "j2", "j3", "j4", "j5", "j6"],
        "rad",
        &layers,
        serde_json::json!({}),
    );

    let cfg = make_6dof_config();

    // Part A: 1 Hz shadow run with max_seconds = 0.05 finishes within ~150 ms (not 1 second!).
    let prepared_a = prepare_policy(dir.path(), &cfg).unwrap();
    let sup_a = Arc::new(ArmSupervisor::new(cfg.clone()));
    let gen_a = sup_a.acquire_lease("conn-race-tick").await.unwrap();
    let epoch_a = sup_a.get_observation().await.epoch_id;
    let id_a = {
        let mut inner = sup_a.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch_a,
                connection_id: "conn-race-tick".into(),
                lease_generation: gen_a,
                policy_id: "p_race_tick".into(),
                artifact_digest: prepared_a.artifact_digest().to_string(),
                backend: prepared_a.backend_name().to_string(),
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
    let t0_a = Instant::now();
    let runner_a = spawn_policy_runner(
        sup_a.clone(),
        id_a,
        prepared_a,
        1.0,
        compute_policy_deadline(Some(0.05)).unwrap(),
        None,
        None,
    );
    let _ = runner_a.await;
    let elapsed_a = t0_a.elapsed();
    assert!(
        elapsed_a < Duration::from_millis(150),
        "1 Hz shadow run with max_seconds=0.05 took {:?}, expected < 150ms",
        elapsed_a
    );
    {
        let inner = sup_a.inner().read().await;
        let pol = inner.policy_observation().unwrap();
        assert!(!pol.active);
        assert_eq!(pol.stop_reason.as_deref(), Some("MAX_SECONDS"));
    }

    // Part B: slow inference (200 ms) with max_seconds = 0.04 finishes near 40 ms with MAX_SECONDS and steps == 0.
    struct VerySlowBackend;
    impl PolicyBackend for VerySlowBackend {
        fn backend_name(&self) -> &'static str { "mock-very-slow" }
        fn input_dim(&self) -> usize { 6 }
        fn output_dim(&self) -> usize { 6 }
        fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
            std::thread::sleep(Duration::from_millis(200));
            output.copy_from_slice(&[0.05, 0.0, 0.0, 0.0, 0.0, 0.0]);
            Ok(())
        }
    }

    let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();
    let prepared_b = PreparedPolicy::from_backend(snap, contract, Box::new(VerySlowBackend), &cfg).unwrap();
    let sup_b = Arc::new(ArmSupervisor::new(cfg));
    let gen_b = sup_b.acquire_lease("conn-race-infer").await.unwrap();
    sup_b.enable_torque(sup_b.capture_admission_stamp()).await.unwrap();
    sup_b.tick(0.02).await;
    let epoch_b = sup_b.get_observation().await.epoch_id;
    let id_b = {
        let mut inner = sup_b.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch_b,
                connection_id: "conn-race-infer".into(),
                lease_generation: gen_b,
                policy_id: "p_race_infer".into(),
                artifact_digest: prepared_b.artifact_digest().to_string(),
                backend: prepared_b.backend_name().to_string(),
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
    let t0_b = Instant::now();
    let runner_b = spawn_policy_runner(
        sup_b.clone(),
        id_b,
        prepared_b,
        25.0,
        compute_policy_deadline(Some(0.04)).unwrap(),
        None,
        None,
    );
    let _ = runner_b.await;
    let elapsed_b = t0_b.elapsed();
    assert!(
        elapsed_b < Duration::from_millis(120),
        "slow 200ms inference with max_seconds=0.04 took {:?}, expected near 40ms (< 120ms)",
        elapsed_b
    );
    {
        let inner = sup_b.inner().read().await;
        assert!(inner.servo_target.is_none());
        let pol = inner.policy_observation().unwrap();
        assert!(!pol.active);
        assert_eq!(pol.stop_reason.as_deref(), Some("MAX_SECONDS"));
        assert_eq!(pol.steps, 0);
    }
}

#[tokio::test]
async fn live_policy_start_rejected_while_arm_braking_and_succeeds_when_settled() {
    let cfg = make_6dof_config();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let gen = sup.acquire_lease("conn-brake").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    // Drive nonzero velocity via servo + tick, then drop servo_target so the arm enters braking.
    {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, vec![0.25, 0.0, 0.0, 0.0, 0.0, 0.0], epoch)) } }.unwrap();
    }
    for _ in 0..3 {
        sup.tick(0.02).await;
    }
    {
        let mut inner = sup.inner().write().await;
        inner.servo_target = None;
        assert!(
            inner.commanded_velocities.iter().any(|v| v.abs() >= 1e-3),
            "expected nonzero braking velocity, got {:?}",
            inner.commanded_velocities
        );
        assert!(matches!(
            inner.check_policy_start_preconditions(PolicyMode::Live, epoch),
            Err(ArmError::Safety(SafetyError::MotionBusy))
        ));
        assert!(matches!(
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-brake".into(),
                lease_generation: gen,
                policy_id: "p_brake".into(),
                artifact_digest: "d_brake".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } },
            Err(ArmError::Safety(SafetyError::MotionBusy))
        ));
    }

    // Tick until braking settles commanded_velocities to 0.
    for _ in 0..100 {
        sup.tick(0.02).await;
        if sup
            .inner()
            .read()
            .await
            .commanded_velocities
            .iter()
            .all(|v| v.abs() < 1e-3)
        {
            break;
        }
    }

    let mut inner = sup.inner().write().await;
    assert!(
        inner.commanded_velocities.iter().all(|v| v.abs() < 1e-3),
        "velocities did not settle: {:?}",
        inner.commanded_velocities
    );
    inner
        .check_policy_start_preconditions(PolicyMode::Live, epoch)
        .expect("live policy start preconditions must pass once settled");
    let action_id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
            epoch_id: epoch,
            connection_id: "conn-brake".into(),
            lease_generation: gen,
            policy_id: "p_brake".into(),
            artifact_digest: "d_brake".into(),
            backend: "mlp".into(),
            mode: PolicyMode::Live,
            sim_only: false,
            max_first_step_rad: None,
            max_step_rad: None,
            tag: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
        })) } }
        .expect("live policy start must succeed once velocities settle to 0");
    assert!(inner.is_policy_run_active(action_id));
}

#[tokio::test]
async fn ws_policy_load_does_not_block_heartbeats_stop_or_disconnect() {
    let sandbox_dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    sandbox.set_policy_load_delay_ms(220);
    let mut cfg = make_6dof_config();
    cfg.lease_timeout_ms = 140; // Shorter than 220ms load delay: proves heartbeats keep lease alive!
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr: SocketAddr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    let tick_sup = sup.clone();
    let tick_stop = Arc::new(Mutex::new(false));
    let tick_stop_c = tick_stop.clone();
    let tick_task = tokio::spawn(async move {
        loop {
            if *tick_stop_c.lock().unwrap() {
                break;
            }
            tick_sup.tick(0.02).await;
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    });

    let client = reqwest::Client::new();
    upload_rmlp_pack(&client, addr, "p_nonblock", vec![0.05, 0.0, 0.0, 0.0, 0.0, 0.0], serde_json::json!({})).await;

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        serde_json::json!({"type": "acquire_lease", "client_id": "nb_ws"})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen = loop {
        let msg: serde_json::Value =
            serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if msg["type"] == "lease_granted" {
            break msg["generation"].as_u64().unwrap();
        }
    };

    // Enable torque.
    ws.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 1, "generation": gen, "epoch_id": 1,
            "path": "/api/v1/torque", "body": {"enable": true}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let _ = loop {
        let v: serde_json::Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if v["request_id"] == 1 { break v; }
    };

    // Case 1: Start policy (220ms load), send heartbeat + /api/v1/motion/stop immediately.
    // Stop ack must return well before 220ms, and pending policy start must be rejected with STOPPED.
    let t0 = Instant::now();
    ws.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 2, "generation": gen, "epoch_id": 1,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_nonblock", "mode": "live", "fps": 20.0}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    ws.send(Message::Text(
        serde_json::json!({"type": "heartbeat", "generation": gen, "epoch_id": 1})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    ws.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 3, "generation": gen, "epoch_id": 1,
            "path": "/api/v1/motion/stop", "body": {}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    let mut stop_ack_elapsed = None;
    let mut start_reply = None;
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut next_hb = Instant::now() + Duration::from_millis(45);
    while Instant::now() < deadline && (stop_ack_elapsed.is_none() || start_reply.is_none()) {
        if Instant::now() >= next_hb {
            ws.send(Message::Text(
                serde_json::json!({"type": "heartbeat", "generation": gen, "epoch_id": 1})
                    .to_string()
                    .into(),
            ))
            .await
            .unwrap();
            next_hb = Instant::now() + Duration::from_millis(45);
        }
        let step_timeout = next_hb.saturating_duration_since(Instant::now()).max(Duration::from_millis(5));
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(step_timeout, ws.next()).await {
            if let Ok(txt) = msg.into_text() {
                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&txt) {
                    if v["request_id"] == 3 {
                        assert_eq!(v["type"], "command_ack", "{v}");
                        stop_ack_elapsed = Some(t0.elapsed());
                    } else if v["request_id"] == 2 {
                        start_reply = Some(v);
                    }
                }
            }
        }
    }
    let elapsed = stop_ack_elapsed.expect("stop ack received");
    assert!(
        elapsed < Duration::from_millis(120),
        "stop ack took {:?}, WS loop was blocked by policy load!",
        elapsed
    );
    let r_start = start_reply.expect("start reply received");
    assert_eq!(r_start["type"], "command_reject", "{r_start}");
    assert_eq!(r_start["code"], "STOPPED", "{r_start}");
    assert!(sup.inner().read().await.policy_run.is_none());

    // Case 2: Start policy again, send heartbeats every 40ms while 220ms load runs (> 140ms watchdog!).
    // Heartbeats keep lease alive and policy starts cleanly.
    ws.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 4, "generation": gen, "epoch_id": 1,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_nonblock", "mode": "shadow", "fps": 20.0, "max_seconds": 0.2}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    let mut r4 = None;
    for _ in 0..8 {
        ws.send(Message::Text(
            serde_json::json!({"type": "heartbeat", "generation": gen, "epoch_id": 1})
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
        let wait_until = Instant::now() + Duration::from_millis(45);
        while Instant::now() < wait_until {
            if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(45), ws.next()).await {
                if let Ok(txt) = msg.into_text() {
                    if let Ok(v) = serde_json::from_str::<serde_json::Value>(&txt) {
                        if v["request_id"] == 4 {
                            r4 = Some(v);
                            break;
                        }
                    }
                }
            }
        }
        if r4.is_some() {
            break;
        }
    }
    let r4 = r4.expect("policy start reply received");
    assert_eq!(r4["type"], "command_ack", "heartbeats during load must prevent watchdog timeout: {r4}");

    // Wait for shadow max_seconds to finish.
    tokio::time::sleep(Duration::from_millis(260)).await;
    drop(ws);
    tokio::time::sleep(Duration::from_millis(50)).await;

    // Case 3: Start policy on a new WS and disconnect immediately while loading -> must NOT install PolicyRun.
    let (mut ws2, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws2.send(Message::Text(
        serde_json::json!({"type": "acquire_lease", "client_id": "nb_ws_disc"})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen2 = loop {
        let msg: serde_json::Value =
            serde_json::from_str(&ws2.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if msg["type"] == "lease_granted" {
            break msg["generation"].as_u64().unwrap();
        }
    };
    let epoch2 = sup.get_observation().await.epoch_id;
    ws2.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 1, "generation": gen2, "epoch_id": epoch2,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_nonblock", "mode": "shadow", "fps": 20.0}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    tokio::time::sleep(Duration::from_millis(30)).await;
    drop(ws2);
    tokio::time::sleep(Duration::from_millis(260)).await;
    assert!(sup.inner().read().await.policy_run.is_none(), "disconnected socket must not install PolicyRun");

    *tick_stop.lock().unwrap() = true;
    let _ = tick_task.await;
}

#[tokio::test]
async fn overlapping_policy_load_is_rejected_with_motion_busy() {
    // Part A: Supervisor-level preconditions, begin_policy_run, and servo reject while policy_loading == true.
    let cfg = make_6dof_config();
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let gen = sup.acquire_lease("conn-load").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    {
        let mut inner = sup.inner().write().await;
        inner.policy_loading = true;
        assert!(matches!(
            inner.check_policy_start_preconditions(PolicyMode::Shadow, epoch),
            Err(ArmError::Safety(SafetyError::MotionBusy))
        ));
        assert!(matches!(
            inner.check_policy_start_preconditions(PolicyMode::Live, epoch),
            Err(ArmError::Safety(SafetyError::MotionBusy))
        ));
        assert!(matches!(
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-load".into(),
                lease_generation: gen,
                policy_id: "p_overlap".into(),
                artifact_digest: "d".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Shadow,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } },
            Err(ArmError::Safety(SafetyError::MotionBusy))
        ));
        assert!(matches!(
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, vec![0.0; 6], epoch)) } },
            Err(SafetyError::MotionBusy)
        ));
        inner.policy_loading = false;
    }

    // Part B: Concurrent WS policy starts reject the second with MOTION_BUSY and always clear policy_loading.
    let sandbox_dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    sandbox.set_policy_load_delay_ms(220);
    let sup_ws = Arc::new(ArmSupervisor::new(cfg));
    let router = create_router_with_sandbox(sup_ws.clone(), OperatorAuth::disabled(), sandbox);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr: SocketAddr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    let client = reqwest::Client::new();
    upload_rmlp_pack(&client, addr, "p_overlap_ws", vec![0.0; 6], serde_json::json!({})).await;

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        serde_json::json!({"type": "acquire_lease", "client_id": "overlap_ws"})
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

    // First start: missing policy fails after 220ms; verify policy_loading is cleared on error exit path too.
    ws.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 1, "generation": gen_ws, "epoch_id": 1,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "missing_pack", "mode": "shadow", "fps": 10.0}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    // Overlapping second start while first is loading -> immediately rejected with MOTION_BUSY.
    ws.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 2, "generation": gen_ws, "epoch_id": 1,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_overlap_ws", "mode": "shadow", "fps": 10.0}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    let mut r1 = None;
    let mut r2 = None;
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline && (r1.is_none() || r2.is_none()) {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(500), ws.next()).await {
            if let Ok(txt) = msg.into_text() {
                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&txt) {
                    if v["request_id"] == 1 {
                        r1 = Some(v);
                    } else if v["request_id"] == 2 {
                        r2 = Some(v);
                    }
                }
            }
        }
    }
    let r2 = r2.expect("overlapping start reply");
    assert_eq!(r2["type"], "command_reject", "{r2}");
    assert_eq!(r2["code"], "MOTION_BUSY", "{r2}");
    let r1 = r1.expect("missing pack reply");
    assert_eq!(r1["type"], "command_reject", "{r1}");
    assert_eq!(r1["code"], "POLICY_NOT_FOUND", "{r1}");
    assert!(!sup_ws.inner().read().await.policy_loading, "policy_loading must be cleared after failed load");

    // Subsequent valid start succeeds and overlapping start is also rejected with MOTION_BUSY.
    ws.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 3, "generation": gen_ws, "epoch_id": 1,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_overlap_ws", "mode": "shadow", "fps": 10.0}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    // Wait briefly so request 3 has set policy_loading = true, then send request 4 on ws.
    tokio::time::sleep(Duration::from_millis(30)).await;
    assert!(sup_ws.inner().read().await.policy_loading);
    ws.send(Message::Text(
        serde_json::json!({
            "type": "command", "request_id": 4, "generation": gen_ws, "epoch_id": 1,
            "path": "/api/v1/action/policy/start",
            "body": {"policy_id": "p_overlap_ws", "mode": "shadow", "fps": 10.0}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    let mut r3 = None;
    let mut r4 = None;
    let deadline2 = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline2 && (r3.is_none() || r4.is_none()) {
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(500), ws.next()).await {
            if let Ok(txt) = msg.into_text() {
                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&txt) {
                    if v["request_id"] == 3 {
                        r3 = Some(v);
                    } else if v["request_id"] == 4 {
                        r4 = Some(v);
                    }
                }
            }
        }
    }
    let r4 = r4.expect("overlapping start #4 reply");
    assert_eq!(r4["type"], "command_reject", "{r4}");
    assert_eq!(r4["code"], "MOTION_BUSY", "{r4}");
    let r3 = r3.expect("valid start #3 reply");
    assert_eq!(r3["type"], "command_ack", "{r3}");
    assert!(!sup_ws.inner().read().await.policy_loading, "policy_loading must be cleared after successful start");
}

#[tokio::test]
async fn reciprocal_gravity_comp_and_policy_exclusion() {
    use armd::driver::JointMode;

    struct MitCapableDriver {
        q: [f32; 7],
        modes: [JointMode; 7],
        torqued: bool,
    }
    impl ArmDriver for MitCapableDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState {
            if self.torqued { EnableState::Enabled } else { EnableState::Disabled }
        }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); 7] }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok((0..7)
                .map(|i| JointState {
                    position: self.q[i],
                    velocity: 0.0,
                    torque: 0.0,
                    temperature: 30.0,
                })
                .collect())
        }
        fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
            self.torqued = enabled;
            if enabled {
                self.modes = [JointMode::Position; 7];
            }
            Ok(())
        }
        armd::ext_accessors!(joint_mode);
    }
    impl armd::driver::JointModeExt for MitCapableDriver {
        fn supports_mit_mode_switch(&self) -> bool { true }
        fn set_joint_modes(&mut self, modes: &[JointMode], _hold: &[JointTarget]) -> Result<(), ArmDriverError> {
            for (i, &m) in modes.iter().enumerate().take(7) { self.modes[i] = m; }
            Ok(())
        }
    }

    let cfg = ArmConfig::rebot_dm();
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(MitCapableDriver {
        q: [0.0, 0.0, 0.0, 0.0, 0.0, std::f32::consts::FRAC_PI_2, 0.0],
        modes: [JointMode::Position; 7],
        torqued: false,
    })));
    sup.set_follower("sim").await;
    let gen = sup.acquire_lease("conn-gc").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    for _ in 0..5 {
        let ep = sup.get_observation().await.epoch_id;
        let _ = sup.heartbeat("conn-gc", ep).await;
        sup.tick(0.02).await;
    }
    let epoch = sup.get_observation().await.epoch_id;
    assert!(sup.inner().read().await.gravity_comp_blocker().is_none());

    // 1. Active Shadow policy blocks gravity comp entry.
    let action_id = {
        let mut inner = sup.inner().write().await;
        let id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-gc".into(),
                lease_generation: gen,
                policy_id: "p_gc_shadow".into(),
                artifact_digest: "d_gc".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Shadow,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap();
        let blocker = inner.gravity_comp_blocker().expect("shadow policy must block gravity_comp");
        assert_eq!(blocker.code, "MOTION_BUSY");
        let err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::enter_gravity_comp(__a, Default::default())) } }.unwrap_err();
        assert!(
            matches!(err, ArmError::Rejected { ref code, .. } if code == "MOTION_BUSY"),
            "expected MOTION_BUSY, got {err:?}"
        );
        id
    };

    // Stop Shadow policy; policy_loading alone must also block gravity comp.
    {
        let mut inner = sup.inner().write().await;
        assert!(inner.stop_policy_run(Some(action_id), "STOPPED"));
        assert!(inner.gravity_comp_blocker().is_none());

        inner.policy_loading = true;
        let blocker = inner.gravity_comp_blocker().expect("policy_loading must block gravity_comp");
        assert_eq!(blocker.code, "MOTION_BUSY");
        let err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::enter_gravity_comp(__a, Default::default())) } }.unwrap_err();
        assert!(
            matches!(err, ArmError::Rejected { ref code, .. } if code == "MOTION_BUSY"),
            "expected MOTION_BUSY, got {err:?}"
        );
        inner.policy_loading = false;
    }

    // 2. Active gravity comp blocks starting either Shadow or Live policy.
    {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::enter_gravity_comp(__a, Default::default())) } }.unwrap();
        assert!(matches!(
            inner.check_policy_start_preconditions(PolicyMode::Shadow, epoch),
            Err(ArmError::Safety(SafetyError::MotionBusy))
        ));
        assert!(matches!(
            inner.check_policy_start_preconditions(PolicyMode::Live, epoch),
            Err(ArmError::Safety(SafetyError::MotionBusy))
        ));
        assert!(matches!(
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-gc".into(),
                lease_generation: gen,
                policy_id: "p_while_gc".into(),
                artifact_digest: "d_gc2".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Shadow,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } },
            Err(ArmError::Safety(SafetyError::MotionBusy))
        ));
        inner.exit_gravity_comp("REQUESTED", "test");
    }
}

#[tokio::test(flavor = "current_thread")]
async fn slow_inference_updates_input_age_ms_and_does_not_block_current_thread_runtime() {
    use std::sync::atomic::AtomicBool;

    let dir = tempdir().unwrap();
    let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], vec![0.0; 6])];
    write_rmlp_pack(
        dir.path(),
        &["j1", "j2", "j3", "j4", "j5", "j6"],
        "rad",
        &layers,
        serde_json::json!({}),
    );

    struct SlowBlockingBackend {
        calls: Arc<AtomicUsize>,
        infer_entered: Arc<AtomicBool>,
        timed_out: Arc<AtomicBool>,
        unblock_rx: Option<std::sync::mpsc::Receiver<()>>,
        sleep_ms: u64,
    }
    impl PolicyBackend for SlowBlockingBackend {
        fn backend_name(&self) -> &'static str { "mock-slow-blocking" }
        fn input_dim(&self) -> usize { 6 }
        fn output_dim(&self) -> usize { 6 }
        fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
            let call = self.calls.fetch_add(1, Ordering::SeqCst);
            std::thread::sleep(Duration::from_millis(self.sleep_ms));
            if call == 0 {
                self.infer_entered.store(true, Ordering::SeqCst);
                if let Some(rx) = self.unblock_rx.take() {
                    if rx.recv_timeout(Duration::from_secs(2)).is_err() {
                        self.timed_out.store(true, Ordering::SeqCst);
                    }
                }
            }
            output.copy_from_slice(&[0.05, 0.0, 0.0, 0.0, 0.0, 0.0]);
            Ok(())
        }
    }

    let cfg = make_6dof_config();
    let snap = PolicySnapshot::load_from_dir(dir.path()).unwrap();
    let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).unwrap();
    let calls = Arc::new(AtomicUsize::new(0));
    let infer_entered = Arc::new(AtomicBool::new(false));
    let timed_out = Arc::new(AtomicBool::new(false));
    let (unblock_tx, unblock_rx) = std::sync::mpsc::channel();
    let prepared = PreparedPolicy::from_backend(
        snap.clone(),
        contract.clone(),
        Box::new(SlowBlockingBackend {
            calls: calls.clone(),
            infer_entered: infer_entered.clone(),
            timed_out: timed_out.clone(),
            unblock_rx: Some(unblock_rx),
            sleep_ms: 30,
        }),
        &cfg,
    )
    .unwrap();

    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let gen = sup.acquire_lease("conn-slow-ct").await.unwrap();
    let epoch = sup.get_observation().await.epoch_id;
    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-slow-ct".into(),
                lease_generation: gen,
                policy_id: "p_slow_ct".into(),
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
        action_id,
        prepared,
        20.0,
        compute_policy_deadline(Some(0.25)).unwrap(),
        None,
        None,
    );

    // Wait on the single-threaded Tokio executor until infer() is active, prove the event loop
    // still ticks asynchronously, and unblock infer(). If step_infer ran on the Tokio worker,
    // this loop could not run while infer() waits on unblock_rx.
    while !infer_entered.load(Ordering::SeqCst) {
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    tokio::time::sleep(Duration::from_millis(5)).await;
    unblock_tx.send(()).unwrap();

    let _ = runner.await;
    assert!(!timed_out.load(Ordering::SeqCst), "infer blocked single-threaded Tokio runtime");
    assert!(calls.load(Ordering::SeqCst) >= 1);

    let obs = sup.get_observation().await;
    let pol = obs.policy.expect("policy observation present");
    assert!(pol.steps > 0, "expected at least one completed step");
    assert!(
        pol.last_input_age_ms.is_some_and(|age| age >= 25),
        "expected last_input_age_ms >= 25 (inference latency included), got {:?}",
        pol.last_input_age_ms
    );

    // Also verify None base input age stays None even when inference takes >= 25ms.
    struct UnknownAgeDriver;
    impl ArmDriver for UnknownAgeDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: false,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState { EnableState::Disabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![None; 6] }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 }; 6])
        }
        fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> { Ok(()) }
    }

    let prepared_none = PreparedPolicy::from_backend(
        snap,
        contract,
        Box::new(SlowBlockingBackend {
            calls: Arc::new(AtomicUsize::new(0)),
            infer_entered: Arc::new(AtomicBool::new(false)),
            timed_out: Arc::new(AtomicBool::new(false)),
            unblock_rx: None,
            sleep_ms: 30,
        }),
        &cfg,
    )
    .unwrap();
    let sup_none = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(UnknownAgeDriver)));
    let gen_none = sup_none.acquire_lease("conn-none-age").await.unwrap();
    let epoch_none = sup_none.get_observation().await.epoch_id;
    let action_none = {
        let mut inner = sup_none.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch_none,
                connection_id: "conn-none-age".into(),
                lease_generation: gen_none,
                policy_id: "p_none_age".into(),
                artifact_digest: prepared_none.artifact_digest().to_string(),
                backend: prepared_none.backend_name().to_string(),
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
    let runner_none = spawn_policy_runner(
        sup_none.clone(),
        action_none,
        prepared_none,
        20.0,
        compute_policy_deadline(Some(0.15)).unwrap(),
        None,
        None,
    );
    let _ = runner_none.await;
    let pol_none = sup_none.get_observation().await.policy.unwrap();
    assert!(pol_none.steps > 0);
    assert_eq!(pol_none.last_input_age_ms, None, "None base input age must stay None");
}
