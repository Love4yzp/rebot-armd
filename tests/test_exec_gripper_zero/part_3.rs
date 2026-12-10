
// ---------------------------------------------------------------------------
// 14. Major 3 regression: no-lease disconnect refuses persist via connection_id
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_no_lease_disconnect_refuses_persist_by_connection_id() {
    let rig = DualRig::start(
        RtOwner::Executor,
        OperatorAuth::disabled(),
        |_| {},
        |inner| {
            inner.lease_enabled = false;
            let adm = armd::supervisor::AdmissionStamp {
                stop_gen: 0,
                estop_epoch: inner.safety.epoch_id(),
                lease_gen: 0,
                connection_id: 0,
                request_id: 1,
            };
            let admitted = inner.check_admission(adm).unwrap();
            armd::SupervisorInner::enable_torque(admitted).unwrap();
            inner.set_mock_gripper_stall_offset(Some(0.05));
        },
        PersistTestHooks::default(),
    )
    .await;

    let handle = rig.sup.executor_handle().unwrap();
    handle.attach_external_reply_sink(Arc::new(|_, _| {
        armd::rt_core::broker::DeliveryDecision::Delivered
    }));

    // Open connection 42 with NO lease held (`lease_gen = 0`), submit zero_check(store_offset=true)
    // while holding `config_write_lock` so PR C pauses before Reserve, then disconnect conn 42.
    let conn_id = 42u64;
    handle.open_connection_async(conn_id).await.unwrap().unwrap();
    let svc = rig
        .sup
        .read_services(armd::rt_core::publish::ReadRequirements {
            require_within_valid_until: false,
            require_prep_env: true,
            ..armd::rt_core::publish::ReadRequirements::identity()
        })
        .await
        .unwrap();
    let pub_cfg = rig.sup.published_config().await.unwrap();
    let admission = armd::supervisor::AdmissionStamp {
        stop_gen: svc.applied_stop_generation,
        estop_epoch: svc.snapshot.owner.epoch,
        lease_gen: 0,
        connection_id: conn_id,
        request_id: 8888,
    };
    let deadline = Instant::now() + Duration::from_secs(5);
    let (prepared, persist_ctx) = armd::rt_core::requests::actions::prepare_gripper_zero_check(
        &svc,
        &pub_cfg,
        admission,
        deadline,
        &json!({"store_offset": true}),
        armd::auth::OperatorGrant::unenforced(),
        None,
    )
    .unwrap();
    let ctx_id = handle.stage_zero_check_context(persist_ctx.unwrap()).unwrap();
    let slot = prepared.to_plan_slot(ctx_id).unwrap();
    let write = |dst: &mut PlanSlot| *dst = slot.clone();

    let cw_guard = rig.sup.config_write_lock().lock_owned().await;
    let (_req_id, mut rx, _ack_guard) = handle
        .submit_external_action_with_zero_check_ctx(
            armd::rt_core::broker::ClientId(conn_id),
            0,
            prepared.stamp.broker_authority(),
            deadline,
            armd::rt_core::requests::actions::ActionSubmit::InstallPrepared {
                write: &write,
                kind: armd::rt_core::requests::actions::PreparedActionKind::GripperZeroCheck,
                prepared_boot: prepared.stamp.boot,
                admission_request_id: prepared.stamp.admission.request_id,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: prepared.stamp.calibration_revision,
                gripper_calib_revision: prepared.stamp.gripper_calib_revision,
                power_budget_revision: prepared.stamp.power_budget_revision,
                camera_epoch: None,
            },
            armd::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOrGlobal,
            false,
            None,
            ctx_id,
        )
        .unwrap();
    let ack_dl = Instant::now() + Duration::from_secs(5);
    let action_id = loop {
        handle.pump_broker_replies();
        match rx.try_recv() {
            Ok(Ok(armd::rt_core::broker::Reply::Ack { action: Some(aid), .. })) => break aid.0,
            Ok(other) => panic!("expected Ack for no-lease zero_check, got {other:?}"),
            Err(tokio::sync::oneshot::error::TryRecvError::Closed) => {
                panic!("broker ack channel closed unexpectedly");
            }
            Err(tokio::sync::oneshot::error::TryRecvError::Empty) => {
                assert!(Instant::now() < ack_dl, "timed out waiting for broker ACK");
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        }
    };

    // Wait deterministically until seek finishes and enters PR C persistence (`stop_rad` set
    // while `state == "running"`, blocked on `cw_guard`).
    let seek_dl = Instant::now() + Duration::from_secs(5);
    loop {
        let obs = rig.sup.get_observation().await;
        if obs
            .action
            .as_ref()
            .is_some_and(|a| a.id == action_id && a.stop_rad.is_some() && a.state == "running")
        {
            break;
        }
        assert!(
            Instant::now() < seek_dl,
            "seek did not enter PR C persistence phase: {:?}",
            obs.action
        );
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    // Disconnect conn 42 (no lease exists -> ONLY `connection_id` in PersistCmd::Reserve catches it!).
    let conn_handle = armd::rt_core::requests::lease::ConnectionHandle::from_ws_id(conn_id).unwrap();
    let _ = handle.disconnect_connection_async(conn_handle).await.unwrap();
    drop(cw_guard);

    let dl = Instant::now() + Duration::from_secs(5);
    loop {
        handle.pump_broker_replies();
        let obs = rig.sup.get_observation().await;
        if let Some(a) = obs.action.as_ref() {
            if a.id == action_id && a.state != "running" {
                assert_eq!(a.state, "cancelled", "{a:?}");
                assert_eq!(a.code.as_deref(), Some("LEASE_LOST"), "{a:?}");
                break;
            }
        }
        assert!(Instant::now() < dl, "disconnected no-lease zero_check did not terminate");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    assert!(
        !rig.calib_path.exists(),
        "disconnected connection must not persist calibration when no lease is held"
    );
    rig.wait_zero_check_ctx_empty("no_lease_disconnect").await;
    rig.assert_zero_rt_allocs("no_lease_disconnect");
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 15. Major 4 regression: config_write_mutex contention past deadline -> DEADLINE_EXPIRED
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_config_write_mutex_deadline_expired() {
    let rig = DualRig::start(
        RtOwner::Executor,
        OperatorAuth::disabled(),
        |_| {},
        |inner| {
            inner.set_mock_gripper_stall_offset(Some(0.05));
        },
        PersistTestHooks::default(),
    )
    .await;

    let mut ws = connect_ws(rig.addr, None).await;
    let gen = acquire_lease(&mut ws, "c-dl", false).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    let ep = rig.sup.get_observation().await.epoch_id;

    // Hold `config_write_lock` past `CONFIG_PROPOSAL_BUDGET` (5s): worker must fail promptly with
    // `DEADLINE_EXPIRED` instead of hanging indefinitely, and release `ExclusiveOutput`.
    let cw_guard = rig.sup.config_write_lock().lock_owned().await;
    let (_, term, _) = run_cmd_to_terminal(
        &mut ws,
        gen,
        ep,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
        Duration::from_secs(10),
    )
    .await;
    assert_eq!(term["state"], "failed", "{term}");
    assert_eq!(term["code"], "DEADLINE_EXPIRED", "{term}");
    assert!(!rig.calib_path.exists());
    rig.wait_zero_check_ctx_empty("deadline_expired").await;

    // Release mutex and verify SessionSlot::ExclusiveOutput was cleanly cleared.
    drop(cw_guard);
    let ep2 = rig.sup.get_observation().await.epoch_id;
    let (_, term_ok, _) = run_cmd_to_terminal(
        &mut ws,
        gen,
        ep2,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
        Duration::from_secs(8),
    )
    .await;
    assert_eq!(term_ok["state"], "done", "{term_ok}");
    assert_eq!(term_ok["durability_confirmed"], json!(true), "{term_ok}");
    assert!(rig.calib_path.exists());
    rig.wait_zero_check_ctx_empty("deadline_expired_recovery").await;
    rig.assert_zero_rt_allocs("deadline_expired");
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 16. Major 5 regression: stop during PR C persistence -> single terminal, no slot leak
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_stop_during_persist_settles_without_double_terminal_or_slot_leak() {
    let rig = DualRig::start(
        RtOwner::Executor,
        OperatorAuth::disabled(),
        |_| {},
        |inner| {
            inner.set_mock_gripper_stall_offset(Some(0.05));
        },
        PersistTestHooks::default(),
    )
    .await;

    let mut ws = connect_ws(rig.addr, None).await;
    let gen = acquire_lease(&mut ws, "c-stop-prc", false).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    let ep = rig.sup.get_observation().await.epoch_id;

    let cw_guard = rig.sup.config_write_lock().lock_owned().await;
    let req_id = next_req_id();
    send(
        &mut ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": gen,
            "epoch_id": ep,
            "path": "/api/v1/action/gripper_zero_check",
            "body": {"store_offset": true},
        }),
    )
    .await;
    let ack = tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if v.get("request_id").and_then(Value::as_u64) == Some(req_id) {
                return v;
            }
        }
    })
    .await
    .unwrap();
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let action_id = ack["action_id"].as_u64().unwrap();

    // Wait deterministically until seek finishes and enters PR C persistence (`stop_rad` set
    // while `state == "running"`, blocked on `cw_guard`).
    let seek_dl = Instant::now() + Duration::from_secs(5);
    loop {
        let obs = rig.sup.get_observation().await;
        if obs
            .action
            .as_ref()
            .is_some_and(|a| a.id == action_id && a.stop_rad.is_some() && a.state == "running")
        {
            break;
        }
        assert!(
            Instant::now() < seek_dl,
            "seek did not enter PR C persistence phase before stop: {:?}",
            obs.action
        );
        tokio::time::sleep(Duration::from_millis(15)).await;
    }

    // Issue authorized stop while PR C holds the action in `zero_check_persisting`.
    let stop_ack = send_cmd(&mut ws, gen, ep, "/api/v1/motion/stop", json!({})).await;
    assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
    tokio::time::sleep(Duration::from_millis(120)).await;
    drop(cw_guard);

    // Collect distinct terminal transitions `(state, code, finished_at)` for `action_id` and
    // assert exactly one transition to cancelled/STOPPED (no double-terminal).
    let mut terminal_keys: Vec<(Value, Value, Value)> = Vec::new();
    let mut first_term: Option<Value> = None;
    let collect_until = Instant::now() + Duration::from_secs(3);
    let mut saw_terminal_at: Option<Instant> = None;
    while Instant::now() < collect_until {
        if let Some(t) = saw_terminal_at {
            if t.elapsed() >= Duration::from_millis(350) {
                break;
            }
        }
        if let Ok(Some(Ok(msg))) = tokio::time::timeout(Duration::from_millis(50), ws.next()).await {
            let text = msg.into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if v.get("type").is_none() {
                if let Some(a) = v.get("action").filter(|a| !a.is_null()) {
                    if a["id"].as_u64() == Some(action_id) && a["state"] != "running" {
                        let key = (a["state"].clone(), a["code"].clone(), a["finished_at"].clone());
                        if !terminal_keys.contains(&key) {
                            terminal_keys.push(key);
                        }
                        if first_term.is_none() {
                            first_term = Some(a.clone());
                        }
                        saw_terminal_at.get_or_insert_with(Instant::now);
                    }
                }
            }
        }
    }
    assert_eq!(
        terminal_keys.len(),
        1,
        "expected exactly one terminal transition for stop during PR C, got: {terminal_keys:?}"
    );
    let term = first_term.expect("missing terminal payload");
    assert_eq!(term["state"], "cancelled", "{term}");
    assert_eq!(term["code"], "STOPPED", "{term}");
    assert!(!rig.calib_path.exists());
    rig.wait_zero_check_ctx_empty("stop_during_prc").await;

    // SessionSlot::ExclusiveOutput must be cleanly released for subsequent actions.
    let ep2 = rig.sup.get_observation().await.epoch_id;
    let (_, term_ok, _) = run_cmd_to_terminal(
        &mut ws,
        gen,
        ep2,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": false}),
        Duration::from_secs(8),
    )
    .await;
    assert_eq!(term_ok["state"], "done", "{term_ok}");
    rig.assert_zero_rt_allocs("stop_during_prc");
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 17. Major 6 regression: ThermalTrip and BusLossFallback emit failed + exact code
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_thermal_trip_and_bus_loss_report_failed_codes() {
    // (a) ThermalTrip -> state="failed", code="THERMAL_TRIP"
    {
        let driver = ZeroCheckDriver::new(-0.50);
        driver.state.lock().unwrap().never_stall_creep = true;
        let driver_for_inner = driver.clone();
        let rig = DualRig::start(
            RtOwner::Executor,
            OperatorAuth::disabled(),
            |_| {},
            move |inner| {
                let mut q = INSPECT;
                q[6] = -0.50;
                inner.measured_positions = q.to_vec();
                inner.commanded_positions = q.to_vec();
                inner.target_positions = q.to_vec();
                inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(driver_for_inner)));
            },
            PersistTestHooks::default(),
        )
        .await;

        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-thermal", false).await;
        let ep = rig.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        let ep = rig.sup.get_observation().await.epoch_id;

        let req_id = next_req_id();
        send(
            &mut ws,
            json!({
                "type": "command",
                "request_id": req_id,
                "generation": gen,
                "epoch_id": ep,
                "path": "/api/v1/action/gripper_zero_check",
                "body": {"store_offset": false},
            }),
        )
        .await;
        let ack = tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: Value = serde_json::from_str(&text).unwrap();
                if v.get("request_id").and_then(Value::as_u64) == Some(req_id) {
                    return v;
                }
            }
        })
        .await
        .unwrap();
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let action_id = ack["action_id"].as_u64().unwrap();

        tokio::time::sleep(Duration::from_millis(80)).await;
        driver.state.lock().unwrap().j7_temperature_c = 85.0;

        let term = wait_terminal_for_id(&mut ws, action_id, Duration::from_secs(4)).await;
        assert_eq!(term["state"], "failed", "{term}");
        assert_eq!(term["code"], "THERMAL_TRIP", "{term}");
        rig.assert_zero_rt_allocs("thermal_trip");
        rig.shutdown().await;
    }

    // (b) BusLossFallback -> state="failed", code="BUS_LOSS"
    {
        let driver = ZeroCheckDriver::new(-0.50);
        driver.state.lock().unwrap().never_stall_creep = true;
        let driver_for_inner = driver.clone();
        let rig = DualRig::start(
            RtOwner::Executor,
            OperatorAuth::disabled(),
            |_| {},
            move |inner| {
                let mut q = INSPECT;
                q[6] = -0.50;
                inner.measured_positions = q.to_vec();
                inner.commanded_positions = q.to_vec();
                inner.target_positions = q.to_vec();
                inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(driver_for_inner)));
            },
            PersistTestHooks::default(),
        )
        .await;

        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-busloss", false).await;
        let ep = rig.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        let ep = rig.sup.get_observation().await.epoch_id;

        let req_id = next_req_id();
        send(
            &mut ws,
            json!({
                "type": "command",
                "request_id": req_id,
                "generation": gen,
                "epoch_id": ep,
                "path": "/api/v1/action/gripper_zero_check",
                "body": {"store_offset": false},
            }),
        )
        .await;
        let ack = tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: Value = serde_json::from_str(&text).unwrap();
                if v.get("request_id").and_then(Value::as_u64) == Some(req_id) {
                    return v;
                }
            }
        })
        .await
        .unwrap();
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let action_id = ack["action_id"].as_u64().unwrap();

        tokio::time::sleep(Duration::from_millis(80)).await;
        driver.state.lock().unwrap().bus_loss_stale = true;

        let term = wait_terminal_for_id(&mut ws, action_id, Duration::from_secs(4)).await;
        assert_eq!(term["state"], "failed", "{term}");
        assert_eq!(term["code"], "BUS_LOSS", "{term}");
        rig.assert_zero_rt_allocs("bus_loss");
        rig.shutdown().await;
    }
}

// ---------------------------------------------------------------------------
// 18. Publication deadline expiry: fails closed, enters Reconciling, ignores late Published
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_publication_deadline_expires_reconciles_and_ignores_late_published() {
    let (at_rename_tx, at_rename_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (resume_tx, resume_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let resume_rx = Arc::new(Mutex::new(resume_rx));
    let (rig, token, _old_policy) = old_calib_rig(move |_, _| PersistTestHooks {
        before_publish_rename: Some(Arc::new(move || {
            let _ = at_rename_tx.send(());
            let _ = resume_rx.lock().unwrap().recv_timeout(Duration::from_secs(5));
        })),
        publish_deadline_budget: Some(Duration::from_millis(120)),
        ..Default::default()
    })
    .await;

    let mut ws = connect_ws(rig.addr, Some(&token)).await;
    let gen = acquire_lease(&mut ws, "c-pub-dl", false).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    let ep = rig.sup.get_observation().await.epoch_id;

    let req_id = next_req_id();
    send(
        &mut ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": gen,
            "epoch_id": ep,
            "path": "/api/v1/action/gripper_zero_check",
            "body": {"store_offset": true},
        }),
    )
    .await;
    let ack = tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if v.get("request_id").and_then(Value::as_u64) == Some(req_id) {
                return v;
            }
        }
    })
    .await
    .unwrap();
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let action_id = ack["action_id"].as_u64().unwrap();

    // Wait until live activation succeeded and the worker stalled inside `publish_pending`.
    tokio::task::spawn_blocking(move || at_rename_rx.recv_timeout(Duration::from_secs(5)).unwrap())
        .await
        .unwrap();

    // Without unblocking the stuck rename, the owner publication deadline (120 ms) must fire:
    // action fails with PERSIST_FAILED + durability_confirmed=false + active/unconfirmed message,
    // and the GripperCalibration hold moves to HoldState::Reconciling.
    let term = wait_terminal_for_id(&mut ws, action_id, Duration::from_secs(3)).await;
    assert_eq!(term["state"], "failed", "{term}");
    assert_eq!(term["code"], "PERSIST_FAILED", "{term}");
    assert_eq!(term["durability_confirmed"], json!(false), "{term}");
    let msg = term["message"].as_str().unwrap_or("");
    assert!(
        msg.contains("active") && msg.contains("unconfirmed"),
        "expected message saying value is active but persistence is unconfirmed, got: {msg}"
    );
    let obs_before = rig.sup.get_observation().await;
    let act_before = obs_before.action.clone().expect("terminal action present before late publish");
    assert_eq!(act_before.id, action_id);
    assert_eq!(act_before.state, "failed", "{act_before:?}");
    assert_eq!(act_before.code.as_deref(), Some("PERSIST_FAILED"), "{act_before:?}");
    assert_eq!(act_before.durability_confirmed, Some(false), "{act_before:?}");
    let hold_before = rig
        .sup
        .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
        .await
        .unwrap();
    assert!(
        matches!(
            hold_before,
            ConfigReply::HoldInspected {
                state: Some(HoldState::Reconciling),
                ..
            }
        ),
        "publication deadline expiry must move GripperCalibration hold to Reconciling"
    );

    // Now unblock the stuck worker so official rename + dir-fsync completes and sends a LATE
    // `PersistCmd::Published` to the owner.
    resume_tx.send(()).unwrap();
    let dl = Instant::now() + Duration::from_secs(3);
    while armd::gripper_calib::pending_path_for(&rig.calib_path).exists() {
        assert!(Instant::now() < dl, "late worker rename did not complete");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    // Give the owner time to receive and ignore the late `PersistCmd::Published`.
    tokio::time::sleep(Duration::from_millis(150)).await;

    // Late `Published` must NEVER alter the terminal record or clear the `Reconciling` hold.
    let obs_after = rig.sup.get_observation().await;
    let act_after = obs_after.action.as_ref().expect("terminal action present");
    assert_eq!(act_after.id, action_id);
    assert_eq!(act_after.state, "failed", "{act_after:?}");
    assert_eq!(act_after.code.as_deref(), Some("PERSIST_FAILED"), "{act_after:?}");
    assert_eq!(act_after.durability_confirmed, Some(false), "{act_after:?}");
    assert_eq!(act_after.message, act_before.message, "{act_after:?}");
    assert_eq!(act_after.finished_at, act_before.finished_at, "{act_after:?}");

    let hold_after = rig
        .sup
        .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
        .await
        .unwrap();
    assert!(
        matches!(
            hold_after,
            ConfigReply::HoldInspected {
                state: Some(HoldState::Reconciling),
                ..
            }
        ),
        "late Published must not clear Reconciling hold after publication deadline expiry"
    );

    rig.wait_zero_check_ctx_empty("publish_deadline_late_published").await;
    rig.assert_zero_rt_allocs("publish_deadline_late_published");
    rig.shutdown().await;
}
