
async fn run_sequence_pins_lifecycle_test(owner: RtOwner) {
    struct CleanupPauseReset;
    impl Drop for CleanupPauseReset {
        fn drop(&mut self) {
            armd::sequences::clear_test_cleanup_pause();
        }
    }
    let _reset = CleanupPauseReset;

    let dir = tempfile::tempdir().unwrap();
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    let sup = Arc::new(ArmSupervisor::new(cfg));
    armd::poses::load_into(&sup, &dir.path().join("poses.json")).await;
    armd::sequences::load_into(&sup, &dir.path().join("sequences.json")).await;
    {
        let mut inner = sup.inner().write().await;
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
    }

    let mut telemetry_rx = sup.subscribe_telemetry().expect("telemetry subscriber");

    if owner == RtOwner::Executor {
        let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(2));
        ecfg.alloc_timing = true;
        let handle = sup.start_executor(ecfg).await.expect("start RT executor");
        handle.attach_external_reply_sink(Arc::new(|_, _| {
            armd::rt_core::broker::DeliveryDecision::Delivered
        }));
        let init_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
        while sup.hub().latest().is_none() {
            let _ = tokio::time::timeout_at(init_deadline, telemetry_rx.recv())
                .await
                .expect("timed out waiting for initial executor snapshot");
        }
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
    }

    let _detached = if owner == RtOwner::Executor {
        Some(sup.inner().write().await)
    } else {
        None
    };

    let router = armd::create_router(sup.clone(), OperatorAuth::disabled());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server_jh = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });

    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    let lease_gen = ws_acquire_lease(&mut ws).await;
    let mut req_id = 10u64;
    let mut next_req = || {
        req_id += 1;
        req_id
    };

    let current_epoch = || -> u64 {
        sup.hub()
            .latest()
            .map_or_else(|| sup.estop_epoch(), |s| s.obs.epoch_id)
    };

    // Enable torque via WS (works on both Legacy and Executor owners).
    let epoch = if owner == RtOwner::Legacy {
        sup.get_observation().await.epoch_id
    } else {
        current_epoch()
    };
    let torque_ack = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/torque",
            "body": { "enable": true }
        }),
    )
    .await;
    assert_eq!(torque_ack["type"], "command_ack", "{torque_ack}");

    // Save pose P via WS.
    let pose_ack = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/poses/save",
            "body": { "name": "pin_pose", "positions": INSPECT }
        }),
    )
    .await;
    assert_eq!(pose_ack["type"], "command_ack", "{pose_ack}");
    let pose_id = pose_ack["pose"]["id"].as_str().unwrap().to_string();

    // ------------------------------------------------------------------------
    // Part A: While a sequence is running, deleting it is refused SEQUENCE_RUNNING
    // and poses pinned only by the running sequence are protected (IN_USE / PosesDelete).
    // ------------------------------------------------------------------------
    let seq_run_ack = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/sequences/save",
            "body": {
                "name": "seq_running_pins",
                "steps": [
                    { "type": "wait", "s": 10.0 },
                    { "type": "pose", "pose_id": pose_id }
                ]
            }
        }),
    )
    .await;
    assert_eq!(seq_run_ack["type"], "command_ack", "{seq_run_ack}");
    let seq_run_id = seq_run_ack["sequence"]["id"].as_str().unwrap().to_string();

    let (run_cleanup_entered_rx, run_cleanup_release_tx) =
        armd::sequences::arm_test_cleanup_pause(seq_run_id.clone());

    let run_action_id = if owner == RtOwner::Legacy {
        let ack = ws_send_recv(
            &mut ws,
            json!({
                "type": "command",
                "request_id": next_req(),
                "generation": lease_gen,
                "epoch_id": epoch,
                "path": "/api/v1/action/run_sequence",
                "body": { "id": seq_run_id }
            }),
        )
        .await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        ack["action_id"].as_u64().unwrap()
    } else {
        wait_executor_prep_env_synced(&mut telemetry_rx, &sup).await;
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 1;
        adm.lease_gen = lease_gen;
        adm.estop_epoch = epoch;
        let deadline = Instant::now() + Duration::from_secs(5);
        let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(&sup, adm, deadline)
            .await
            .expect("capture ActionSnapshot for running sequence");
        let plan = armd::sequences::prepare_run_from_snapshot(
            &snap,
            &json!({ "id": seq_run_id }),
            epoch,
            true,
        )
        .expect("prepare_run_from_snapshot");
        let (aid, _) = armd::sequences::begin_executor(&sup, adm, plan)
            .await
            .expect("begin_executor");
        aid
    };

    // 1. Delete while running MUST be refused with 409 SEQUENCE_RUNNING.
    let del_running = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/sequences/delete",
            "body": { "id": seq_run_id }
        }),
    )
    .await;
    assert_eq!(del_running["type"], "command_reject", "{del_running}");
    assert_eq!(del_running["status"], 409, "{del_running}");
    assert_eq!(del_running["code"], "SEQUENCE_RUNNING", "{del_running}");

    // 2. Edit the saved sequence to drop pose P while the running run still pins P in `RunPins`:
    //    `poses/delete` MUST STILL fail with 409 IN_USE (proving `RunPins::pose_ids` protects P
    //    in both `prepare_config_write_off_thread` and `ReservePrecheck::PosesDelete`).
    let edit_ack = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/sequences/save",
            "body": {
                "id": seq_run_id,
                "name": "seq_running_pins",
                "steps": [{ "type": "wait", "s": 10.0 }]
            }
        }),
    )
    .await;
    assert_eq!(edit_ack["type"], "command_ack", "{edit_ack}");

    let del_pose_running = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/poses/delete",
            "body": { "name": "pin_pose" }
        }),
    )
    .await;
    assert_eq!(del_pose_running["type"], "command_reject", "{del_pose_running}");
    assert_eq!(del_pose_running["status"], 409, "{del_pose_running}");
    assert_eq!(del_pose_running["code"], "IN_USE", "{del_pose_running}");

    // Cancel the running sequence so it reaches terminal (`cancelled`) and pauses in `cleanup()`.
    if owner == RtOwner::Legacy {
        let stop_ack = ws_send_recv(
            &mut ws,
            json!({
                "type": "command",
                "request_id": next_req(),
                "generation": lease_gen,
                "epoch_id": epoch,
                "path": "/api/v1/motion/stop",
                "body": {}
            }),
        )
        .await;
        assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
    } else {
        let handle = sup.executor_handle().expect("executor handle");
        let _ = handle.stop_requests().request();
    }

    tokio::task::spawn_blocking(move || {
        run_cleanup_entered_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("running sequence must enter cleanup() after stop")
    })
    .await
    .unwrap();

    if owner == RtOwner::Executor {
        wait_telemetry_action_terminal(&mut telemetry_rx, &sup, run_action_id, "cancelled").await;
    }

    // While `cleanup()` is STILL paused with stale `RunPins` intact:
    // pose P (no longer referenced by saved sequences) and `seq_run_id` MUST both delete cleanly.
    let del_pose_after = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/poses/delete",
            "body": { "name": "pin_pose" }
        }),
    )
    .await;
    assert_eq!(del_pose_after["type"], "command_ack", "{del_pose_after}");

    let del_run_after = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/sequences/delete",
            "body": { "id": seq_run_id }
        }),
    )
    .await;
    assert_eq!(del_run_after["type"], "command_ack", "{del_run_after}");

    let _ = run_cleanup_release_tx.send(());

    // ------------------------------------------------------------------------
    // Part B: Natural `done` terminal (`Step::Wait { s: 0.0 }`) with `cleanup()` held paused —
    // exact reproduction of the session 13 post-terminal delete race on BOTH owners.
    // ------------------------------------------------------------------------
    let seq_done_ack = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/sequences/save",
            "body": {
                "name": "seq_done_cleanup_pause",
                "steps": [{ "type": "wait", "s": 0.0 }]
            }
        }),
    )
    .await;
    assert_eq!(seq_done_ack["type"], "command_ack", "{seq_done_ack}");
    let seq_done_id = seq_done_ack["sequence"]["id"].as_str().unwrap().to_string();

    let (done_cleanup_entered_rx, done_cleanup_release_tx) =
        armd::sequences::arm_test_cleanup_pause(seq_done_id.clone());

    let done_action_id = if owner == RtOwner::Legacy {
        let ack = ws_send_recv(
            &mut ws,
            json!({
                "type": "command",
                "request_id": next_req(),
                "generation": lease_gen,
                "epoch_id": epoch,
                "path": "/api/v1/action/run_sequence",
                "body": { "id": seq_done_id }
            }),
        )
        .await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        ack["action_id"].as_u64().unwrap()
    } else {
        wait_executor_prep_env_synced(&mut telemetry_rx, &sup).await;
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 1;
        adm.lease_gen = lease_gen;
        adm.estop_epoch = epoch;
        let deadline = Instant::now() + Duration::from_secs(5);
        let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(&sup, adm, deadline)
            .await
            .expect("capture ActionSnapshot for done sequence");
        let plan = armd::sequences::prepare_run_from_snapshot(
            &snap,
            &json!({ "id": seq_done_id }),
            epoch,
            true,
        )
        .expect("prepare_run_from_snapshot");
        let (aid, _) = armd::sequences::begin_executor(&sup, adm, plan)
            .await
            .expect("begin_executor");
        aid
    };

    tokio::task::spawn_blocking(move || {
        done_cleanup_entered_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("done sequence must enter cleanup() after terminal")
    })
    .await
    .unwrap();

    if owner == RtOwner::Executor {
        wait_telemetry_action_terminal(&mut telemetry_rx, &sup, done_action_id, "done").await;
        // Raw hub still holds uncleared pins while `cleanup()` is paused, but `published_config()`
        // filters them out via active-pins rule.
        assert!(
            sup.published_config_hub()
                .latest()
                .unwrap()
                .sequences
                .pins
                .as_ref()
                .is_some_and(|p| p.action_id == done_action_id),
            "expected raw pins to remain uncleared while cleanup() is paused on Executor"
        );
        assert!(
            sup.published_config().await.unwrap().sequences.pins.is_none(),
            "published_config() must filter stale pins after terminal on Executor"
        );
    } else {
        let inner = sup.inner().read().await;
        assert!(
            inner
                .sequences
                .pins
                .as_ref()
                .is_some_and(|p| p.action_id == done_action_id),
            "expected raw pins to remain uncleared while cleanup() is paused on Legacy"
        );
        assert!(inner.active_sequence_pins().is_none());
        drop(inner);
        assert!(
            sup.published_config().await.unwrap().sequences.pins.is_none(),
            "published_config() must filter stale pins after terminal on Legacy"
        );
    }

    // Delete via WS while `cleanup()` is STILL paused MUST succeed with `command_ack`!
    let del_done = ws_send_recv(
        &mut ws,
        json!({
            "type": "command",
            "request_id": next_req(),
            "generation": lease_gen,
            "epoch_id": epoch,
            "path": "/api/v1/sequences/delete",
            "body": { "id": seq_done_id }
        }),
    )
    .await;
    assert_eq!(del_done["type"], "command_ack", "{del_done}");

    let _ = done_cleanup_release_tx.send(());

    if let Some(handle) = sup.executor_handle() {
        assert_eq!(
            handle.stats().total_allocs(),
            AllocCounts::ZERO,
            "armd-control must remain zero-alloc across sequence pin install/clear/delete"
        );
        assert_eq!(sup.inner().control_thread_attempts(), 0);
    }

    drop(_detached);
    server_jh.abort();
    if let Some(handle) = sup.executor_handle() {
        handle.stop_and_join();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sequence_pins_enforced_while_running_and_released_before_cleanup_executor() {
    run_sequence_pins_lifecycle_test(RtOwner::Executor).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_schema_reflects_live_floor_keepout_and_gripper_policy() {
    let (vision_addr, _vision_state, vision_jh) = spawn_mock_vision().await;
    let rig = Rig::new(RtOwner::Executor, |cfg| {
        cfg.lease_timeout_ms = 60_000;
    })
    .await;
    let det_up = armd::api::proxy::DetectorUpstream::parse(&format!("http://{vision_addr}")).unwrap();
    let cal_deps = CalibrationDeps::new(rig.calib_path.clone(), Some(rig.setup_path.clone()), det_up);
    // Hold the detached legacy write lock across every commit and schema read to prove zero
    // fallback to `SupervisorInner` on executor.
    let _detached = rig.sup.inner().write().await;

    let schema0 = rig.sup.schema().await.expect("initial executor schema");
    let ws0 = schema0.workspace.as_ref().expect("rebot_dm workspace");
    let floor0 = ws0.floor_z_m;
    assert!(
        !ws0.keepout_boxes.iter().any(|b| b.name == "schema_live_box"),
        "baseline schema must not already contain schema_live_box"
    );
    let gp0 = schema0.gripper_policy.as_ref().expect("rebot_dm gripper_policy");
    assert!(gp0.jaw_opening.as_ref().is_none_or(|j| !j.calibrated));

    // 1. Commit a runtime keep-out box on the executor and verify `schema().workspace` updates.
    let pub0 = rig.sup.published_config().await.unwrap();
    let (plan, pb, rb, eb) =
        keepout_plan(&rig, &pub0, vec![make_box("schema_live_box", 0.3)], 1, 10, rig.lease_gen, true);
    run_config_commit(&rig.sup, plan, || Ok(()), move |cfg, act| {
        if let Some(ws) = cfg.config.workspace.as_mut() {
            ws.keepout_boxes = eb;
        }
        cfg.keepout.profile = Some(pb);
        cfg.keepout.runtime_boxes = rb;
        cfg.keepout.runtime = true;
        cfg.keepout.revision = act.revision;
    })
    .await
    .expect("keepout commit");
    let schema1 = rig.sup.schema().await.expect("schema after keepout commit");
    assert!(
        schema1
            .workspace
            .as_ref()
            .expect("workspace after keepout")
            .keepout_boxes
            .iter()
            .any(|b| b.name == "schema_live_box"),
        "executor schema must expose newly committed keep-out box"
    );

    // 2. Commit a gripper calibration policy on the executor and verify `schema().gripper_policy` updates.
    let pub1 = rig.sup.published_config().await.unwrap();
    let jaw = armd::model::JawOpening {
        points: vec![[0.0, 0.0], [-5.0, 0.075]],
        calibrated: true,
    };
    let mut next_policy = pub1.config.gripper_policy.clone().expect("base gripper_policy");
    next_policy.jaw_opening = Some(jaw.clone());
    next_policy.closed_rad += 0.02;
    let adm = capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch));
    let prop = build_config_proposal(
        &rig.sup,
        ConfigDomain::GripperCalibration,
        pub1.gripper_calib_revision,
        adm,
        rig.lease_gen,
        pub1.workspace_revision,
    );
    let pol_pub = next_policy.clone();
    let jaw_pub = jaw.clone();
    run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop,
            auth: ConfigAuthContext {
                admission: adm,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::GripperCalibration {
                candidate_policy: Some(next_policy.clone()),
            },
            candidate: ConfigCandidate::GripperCalibration {
                offset_rad: Some(0.02),
                policy: next_policy.clone(),
                jaw_opening: Some(jaw),
                clear_stale: true,
            },
            write: ConfigWriteOp::from(Some(PendingWrite::new(
                rig.gripper_calib_path.clone(),
                serde_json::to_string_pretty(&armd::gripper_calib::GripperCalibFile {
                    offset_rad: Some(0.02),
                    jaw_opening: Some(jaw_pub.clone()),
                    ts: Some(1),
                    stale: None,
                    tool_id: Some(pub1.config.active_tool.id.clone()),
                    tool_config_digest: Some(pub1.config.active_tool.config_digest.clone()),
                })
                .unwrap(),
            ))),
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        move |cfg, act| {
            cfg.config.gripper_policy = Some(pol_pub);
            cfg.gripper_calib_offset = Some(0.02);
            cfg.gripper_calib_jaw_opening = Some(jaw_pub);
            cfg.gripper_calib_invalid = false;
            cfg.gripper_calib_revision = act.revision;
        },
    )
    .await
    .expect("gripper calibration commit");
    let schema2 = rig.sup.schema().await.expect("schema after gripper policy commit");
    let gp2 = schema2.gripper_policy.as_ref().expect("updated gripper_policy");
    assert!((gp2.closed_rad - next_policy.closed_rad).abs() < 1e-6);
    assert_eq!(gp2.jaw_opening.as_ref().map(|j| j.calibrated), Some(true));
    assert_eq!(gp2.jaw_opening.as_ref().map(|j| j.points.as_slice()), Some(next_policy.jaw_opening.as_ref().unwrap().points.as_slice()));

    // 3. Commit a calibration update with a new table_z_m (updating effective floor_z_m) and
    //    verify `schema().workspace` reflects the new floor while retaining keep-out boxes.
    let mut cal_body = sample_apply_body(false, false);
    cal_body["table_z_m"] = json!(0.045);
    let cal_req = armd::calibration::parse_apply(&cal_body).unwrap();
    let cal_auth = armd::calibration::ExecutorCalibAuth {
        admission: capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch)),
        lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
        operator_grant: armd::auth::OperatorGrant::unenforced(),
        auth_check: Arc::new(|| Ok(())),
        txn_id: None,
    };
    let _applied = armd::calibration::apply_executor(&rig.sup, &cal_deps, cal_req, cal_auth)
        .await
        .expect("calibration apply updating floor_z_m");
    let pub_after = rig.sup.published_config().await.unwrap();
    assert_eq!(pub_after.floor_source, "calibration_camera");
    let expected_floor = pub_after.config.workspace.as_ref().expect("published workspace").floor_z_m;
    assert!(
        (expected_floor - floor0).abs() > 1e-3,
        "test must move floor_z_m away from baseline ({floor0} -> {expected_floor})"
    );
    let schema3 = rig.sup.schema().await.expect("schema after floor commit");
    let ws3 = schema3.workspace.as_ref().expect("workspace after floor commit");
    assert!(
        (ws3.floor_z_m - expected_floor).abs() < 1e-6,
        "executor schema floor_z_m {} must equal committed effective floor {}",
        ws3.floor_z_m,
        expected_floor
    );
    assert!(
        ws3.keepout_boxes.iter().any(|b| b.name == "schema_live_box"),
        "executor schema must retain committed keep-out box after floor update"
    );

    drop(_detached);
    vision_jh.abort();
    rig.shutdown().await;
}
