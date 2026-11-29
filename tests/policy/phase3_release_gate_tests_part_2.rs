
    #[tokio::test]
    async fn release_gate_rejects_scene_tool_or_calibration_digest_mismatch() {
        let sha = "a1b2c3d4".repeat(8);
        let cfg = make_profiled_config(Some("b601dm"));
        let contract = make_contract("rad");
        let mut gate = make_valid_gate(&sha, "supervised_first_run", "b601dm", 20, 0.3, "rad");
        gate["scene_id"] = serde_json::json!("default");
        gate["tool_id"] = serde_json::json!("default");
        gate["calibration_digest"] = serde_json::json!(EMPTY_CALIBRATION_DIGEST);

        let matching = ActiveDeploymentContext {
            scene_id: "default".into(),
            tool_id: "default".into(),
            calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
        };
        assert!(ReleaseGate::parse_and_verify(&gate, &sha, &cfg, &contract, 20.0, &matching).is_ok());

        let bad_scene = ActiveDeploymentContext {
            scene_id: "pcb_suction".into(),
            ..matching.clone()
        };
        assert!(matches!(
            ReleaseGate::parse_and_verify(&gate, &sha, &cfg, &contract, 20.0, &bad_scene),
            Err(PolicyError::ReleaseGate(msg)) if msg.contains("scene_id")
        ));

        let bad_tool = ActiveDeploymentContext {
            tool_id: "suction".into(),
            ..matching.clone()
        };
        assert!(matches!(
            ReleaseGate::parse_and_verify(&gate, &sha, &cfg, &contract, 20.0, &bad_tool),
            Err(PolicyError::ReleaseGate(msg)) if msg.contains("tool_id")
        ));

        let bad_calib = ActiveDeploymentContext {
            calibration_digest: "d".repeat(64),
            ..matching.clone()
        };
        assert!(matches!(
            ReleaseGate::parse_and_verify(&gate, &sha, &cfg, &contract, 20.0, &bad_calib),
            Err(PolicyError::ReleaseGate(msg)) if msg.contains("calibration_digest")
        ));

        // Also test mid-load sandbox scene switch invalidating the verified gate under WS lock.
        let sandbox_dir = tempdir().unwrap();
        let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
        sandbox.set_policy_load_delay_ms(120);
        let mut cfg_ws = make_6dof_config();
        cfg_ws.profile_id = Some("b601dm".into());
        let sup = Arc::new(ArmSupervisor::new(cfg_ws).with_driver(Box::new(DummyRealDriver::new(6))));
        sup.set_follower("rebot-dm").await;
        assert_eq!(
            sup.inner().read().await.active_calibration_digest(),
            EMPTY_CALIBRATION_DIGEST
        );

        let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox.clone());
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
        upload_rmlp_pack(&client, addr, "ctx_switch_p", vec![0.05; 6], serde_json::json!({})).await;
        let digest = PolicySnapshot::load_from_dir(&sandbox.policy_dir("ctx_switch_p").unwrap())
            .unwrap()
            .release_digest;

        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        ws.send(Message::Text(
            serde_json::json!({"type": "acquire_lease", "client_id": "ctx_test"})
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

        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": 1,
                "path": "/api/v1/torque",
                "body": {"enable": true}
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        loop {
            let msg: serde_json::Value =
                serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg["type"] == "command_ack" {
                break;
            }
        }

        let mut gate_ws = make_valid_gate(&digest, "supervised_first_run", "b601dm", 20, 0.3, "rad");
        gate_ws["scene_id"] = serde_json::json!("default");
        gate_ws["tool_id"] = serde_json::json!("default");
        gate_ws["calibration_digest"] = serde_json::json!(EMPTY_CALIBRATION_DIGEST);

        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": 2,
                "generation": gen,
                "epoch_id": 1,
                "path": "/api/v1/action/policy/start",
                "body": {
                    "policy_id": "ctx_switch_p",
                    "mode": "live_gated",
                    "fps": 20.0,
                    "i_am_at_the_arm": true,
                    "release_gate": gate_ws
                }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();

        tokio::time::sleep(Duration::from_millis(30)).await;
        sandbox.active.write().await.active_scene = "pcb_suction".into();

        let rej = tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
                if v["type"] == "command_ack" || v["type"] == "command_reject" {
                    return v;
                }
            }
        })
        .await
        .unwrap();
        assert_eq!(rej["type"], "command_reject", "{rej}");
        assert_eq!(rej["code"], "RELEASE_GATE_INVALID", "{rej}");

        *tick_stop.lock().unwrap() = true;
        let _ = tick_task.await;
    }

    #[tokio::test]
    async fn live_sim_mode_rejected_on_real_driver_even_with_valid_gate() {
        let req_sim = parse_policy_start_request(&serde_json::json!({
            "policy_id": "p1",
            "mode": "live_sim",
            "fps": 20.0
        }))
        .unwrap();
        assert_eq!(req_sim.mode, PolicyMode::Live);
        assert!(req_sim.sim_only);

        let req_live = parse_policy_start_request(&serde_json::json!({
            "policy_id": "p1",
            "mode": "live_gated",
            "fps": 20.0
        }))
        .unwrap();
        assert_eq!(req_live.mode, PolicyMode::Live);
        assert!(!req_live.sim_only);

        let sandbox_dir = tempdir().unwrap();
        let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
        let mut cfg = make_6dof_config();
        cfg.profile_id = Some("b601dm".into());
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(DummyRealDriver::new(6))));
        sup.set_follower("rebot-dm").await;
        let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox.clone());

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
        upload_rmlp_pack(&client, addr, "live_sim_p", vec![0.05; 6], serde_json::json!({})).await;
        let pack_dir = sandbox.policy_dir("live_sim_p").unwrap();
        let digest = PolicySnapshot::load_from_dir(&pack_dir).unwrap().release_digest;

        let mut gate_json = make_valid_gate(&digest, "supervised_first_run", "b601dm", 20, 0.3, "rad");
        gate_json["scene_id"] = serde_json::json!("default");
        gate_json["tool_id"] = serde_json::json!("default");
        gate_json["calibration_digest"] = serde_json::json!(EMPTY_CALIBRATION_DIGEST);
        let verified_gate = ReleaseGate::parse_and_verify(
            &gate_json,
            &digest,
            &cfg,
            &make_contract("rad"),
            20.0,
            &ActiveDeploymentContext {
                scene_id: "default".into(),
                tool_id: "default".into(),
                calibration_digest: EMPTY_CALIBRATION_DIGEST.into(),
            },
        )
        .unwrap();

        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        ws.send(Message::Text(
            serde_json::json!({"type": "acquire_lease", "client_id": "live_sim_test"})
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

        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": 1,
                "path": "/api/v1/torque",
                "body": {"enable": true}
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        loop {
            let msg: serde_json::Value =
                serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg["type"] == "command_ack" {
                break;
            }
        }

        // Direct SupervisorInner check: sim_only rejected even with i_am_at_the_arm and valid gate.
        {
            let mut inner = sup.inner().write().await;
            let err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                    epoch_id: 1,
                    connection_id: "direct".into(),
                    lease_generation: gen,
                    policy_id: "live_sim_p".into(),
                    artifact_digest: digest.clone(),
                    backend: "mlp".into(),
                    mode: PolicyMode::Live,
                    sim_only: true,
                    max_first_step_rad: None,
                    max_step_rad: None,
                    tag: None,
                    i_am_at_the_arm: true,
                    verified_release_gate: Some(verified_gate),
                })) } }
                .unwrap_err();
            assert!(
                matches!(err, ArmError::Rejected { status: 403, ref code, .. } if code == "POLICY_SIM_ONLY"),
                "expected POLICY_SIM_ONLY, got {err:?}"
            );
        }

        // WS command check: mode = "live_sim" rejected with POLICY_SIM_ONLY even with i_am_at_the_arm + valid gate.
        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": 2,
                "generation": gen,
                "epoch_id": 1,
                "path": "/api/v1/action/policy/start",
                "body": {
                    "policy_id": "live_sim_p",
                    "mode": "live_sim",
                    "fps": 20.0,
                    "i_am_at_the_arm": true,
                    "release_gate": gate_json
                }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let rej = tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
                if v["type"] == "command_ack" || v["type"] == "command_reject" {
                    return v;
                }
            }
        })
        .await
        .unwrap();
        assert_eq!(rej["type"], "command_reject", "{rej}");
        assert_eq!(rej["status"], 403, "{rej}");
        assert_eq!(rej["code"], "POLICY_SIM_ONLY", "{rej}");

        *tick_stop.lock().unwrap() = true;
        let _ = tick_task.await;
    }

    #[test]
    fn release_gate_rejects_zero_seeds_passed_even_with_tiny_min_success_rate() {
        let sha = "a1b2c3d4".repeat(8);
        let cfg = make_profiled_config(Some("b601dm"));
        let contract = make_contract("rad");
        let deployment = ActiveDeploymentContext {
            scene_id: "pcb_suction".into(),
            tool_id: "suction".into(),
            calibration_digest: "c".repeat(64),
        };
        let mut gate = make_valid_gate(&sha, "supervised_first_run", "b601dm", 20, 0.3, "rad");
        gate["sim_eval"]["seeds_passed"] = serde_json::json!(0);
        gate["sim_eval"]["seeds_total"] = serde_json::json!(10);
        gate["sim_eval"]["min_success_rate"] = serde_json::json!(1e-13);

        let err = ReleaseGate::parse_and_verify(&gate, &sha, &cfg, &contract, 20.0, &deployment)
            .unwrap_err();
        assert!(matches!(err, PolicyError::ReleaseGate(_)), "{err:?}");

        // Also ensure no 1e-12 tolerance lets 7/10 pass min_success_rate = 0.7 + 5e-13.
        let mut borderline = make_valid_gate(&sha, "supervised_first_run", "b601dm", 20, 0.3, "rad");
        borderline["sim_eval"]["seeds_passed"] = serde_json::json!(7);
        borderline["sim_eval"]["seeds_total"] = serde_json::json!(10);
        borderline["sim_eval"]["min_success_rate"] = serde_json::json!(0.7 + 5e-13);
        let err2 =
            ReleaseGate::parse_and_verify(&borderline, &sha, &cfg, &contract, 20.0, &deployment)
                .unwrap_err();
        assert!(matches!(err2, PolicyError::ReleaseGate(_)), "{err2:?}");
    }

    #[tokio::test]
    async fn live_gated_policy_invalidated_on_mid_run_sandbox_scene_change() {
        let sandbox_dir = tempdir().unwrap();
        let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
        let mut cfg = make_6dof_config();
        cfg.profile_id = Some("b601dm".into());
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(DummyRealDriver::new(6))));
        sup.set_follower("rebot-dm").await;
        let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox.clone());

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
        upload_rmlp_pack(
            &client,
            addr,
            "mid_run_scene_p",
            vec![0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
            serde_json::json!({}),
        )
        .await;
        let digest = PolicySnapshot::load_from_dir(&sandbox.policy_dir("mid_run_scene_p").unwrap())
            .unwrap()
            .release_digest;

        let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
        ws.send(Message::Text(
            serde_json::json!({"type": "acquire_lease", "client_id": "mid_run_scene_test"})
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

        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": 1,
                "path": "/api/v1/torque",
                "body": {"enable": true}
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        loop {
            let msg: serde_json::Value =
                serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
            if msg["type"] == "command_ack" {
                break;
            }
        }

        let mut gate_ws = make_valid_gate(&digest, "supervised_first_run", "b601dm", 20, 0.3, "rad");
        gate_ws["scene_id"] = serde_json::json!("default");
        gate_ws["tool_id"] = serde_json::json!("default");
        gate_ws["calibration_digest"] = serde_json::json!(EMPTY_CALIBRATION_DIGEST);

        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": 2,
                "generation": gen,
                "epoch_id": 1,
                "path": "/api/v1/action/policy/start",
                "body": {
                    "policy_id": "mid_run_scene_p",
                    "mode": "live_gated",
                    "fps": 20.0,
                    "i_am_at_the_arm": true,
                    "release_gate": gate_ws
                }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();

        let ack = tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
                if v["type"] == "command_ack" || v["type"] == "command_reject" {
                    return v;
                }
            }
        })
        .await
        .unwrap();
        assert_eq!(ack["type"], "command_ack", "{ack}");

        let mut ran_step = false;
        for _ in 0..100 {
            let obs = sup.get_observation().await;
            if obs.policy.as_ref().is_some_and(|p| p.active && p.steps >= 1) {
                ran_step = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(ran_step, "expected live_gated policy to complete at least 1 step");

        sandbox.active.write().await.active_scene = "pcb_suction".into();

        let mut terminated = false;
        for _ in 0..150 {
            let obs = sup.get_observation().await;
            if obs.policy.as_ref().is_some_and(|p| !p.active) {
                terminated = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(terminated, "expected live_gated policy to terminate after scene change");

        {
            let inner = sup.inner().read().await;
            assert!(
                inner.servo_target.is_none(),
                "DEPLOYMENT_CHANGED must clear servo_target"
            );
            assert_eq!(inner.last_action.as_ref().unwrap().state, "failed");
            let pol = inner.policy_observation().unwrap();
            assert_eq!(pol.stop_reason.as_deref(), Some("DEPLOYMENT_CHANGED"));
            assert!(pol.steps >= 1);
        }

        *tick_stop.lock().unwrap() = true;
        let _ = tick_task.await;
    }
