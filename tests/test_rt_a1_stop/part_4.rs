
// 24. Round-6 Item 3: a Stop never cancels a queued torque disable on WS (`drain_cancellable`)
//     and never blocks RT broker `ImmediateOp::TorqueOff` or `TransitionOp::TorqueOff`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn stop_never_cancels_or_blocks_queued_torque_disable_on_ws_and_rt_broker() {
    // (a) WS queued `/api/v1/torque` and `/api/v1/arm` with `enable: false` survive urgent Stop.
    for (idx, disable_path) in ["/api/v1/torque", "/api/v1/arm"].iter().enumerate() {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 30_000;
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let addr = serve(sup.clone()).await;
        let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
        wait_until(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
        let (mut ws, gen) = controller(addr).await;
        let ep0 = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        assert_eq!(rpc(&mut ws, gen, ep0, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
        assert!(sup.fresh_snapshot(None).await.unwrap().obs.is_torqued);
        let ep = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        let conn_id = armd::api::ws::test_ws_connection_id_for_supervisor(&sup).unwrap();
        let _plan_guard = BlockingPlanHookGuard(conn_id.clone());
        let base_req = 8500 + (idx as u64) * 100;

        // Hold worker in off-lock jog planning so a queued jog AND a queued torque-off sit in `ordinary_queue`.
        armd::api::ws::set_test_ws_blocking_plan_paused(&conn_id, true);
        send(&mut ws, json!({
            "type": "command", "request_id": base_req + 1, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/motion/jog",
            "body": {"target_positions": [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "duration_secs": 0.5}
        })).await;
        wait_until(Duration::from_secs(1), || {
            armd::api::ws::test_ws_blocking_plan_blocked_count(&conn_id) >= 1
        }).await;
        send(&mut ws, json!({
            "type": "command", "request_id": base_req + 2, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/motion/jog",
            "body": {"target_positions": [0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "duration_secs": 0.5}
        })).await;
        send(&mut ws, json!({
            "type": "command", "request_id": base_req + 3, "generation": gen, "epoch_id": ep,
            "path": disable_path,
            "body": {"enable": false}
        })).await;
        tokio::time::sleep(Duration::from_millis(30)).await;

        // Send urgent Stop while both jog+2 and torque-disable+3 are sitting in `ordinary_queue`.
        send(&mut ws, json!({
            "type": "command", "request_id": base_req + 4, "generation": gen, "epoch_id": ep,
            "path": "/api/v1/motion/stop", "body": {}
        })).await;
        // Release worker after Stop has been applied.
        let mut replies = std::collections::HashMap::<u64, serde_json::Value>::new();
        let stop_deadline = Instant::now() + Duration::from_secs(2);
        while !replies.contains_key(&(base_req + 4)) && Instant::now() < stop_deadline {
            let v = next_of(&mut ws, &["command_ack", "command_reject"]).await;
            if let Some(id) = v.get("request_id").and_then(|r| r.as_u64()) {
                replies.insert(id, v);
            }
        }
        assert_eq!(replies.get(&(base_req + 4)).and_then(|v| v["type"].as_str()), Some("command_ack"));
        armd::api::ws::set_test_ws_blocking_plan_paused(&conn_id, false);

        let deadline = Instant::now() + Duration::from_secs(3);
        while replies.len() < 4 && Instant::now() < deadline {
            let v = next_of(&mut ws, &["command_ack", "command_reject"]).await;
            if let Some(id) = v.get("request_id").and_then(|r| r.as_u64()) {
                replies.insert(id, v);
            }
        }
        assert_eq!(replies[&(base_req + 1)]["type"], "command_reject", "{disable_path}: jog1 {:?}", replies[&(base_req + 1)]);
        assert_eq!(replies[&(base_req + 1)]["code"], "STOPPED");
        assert_eq!(replies[&(base_req + 2)]["type"], "command_reject", "{disable_path}: jog2 {:?}", replies[&(base_req + 2)]);
        assert_eq!(replies[&(base_req + 2)]["code"], "STOPPED");
        assert_eq!(replies[&(base_req + 3)]["type"], "command_ack", "{disable_path}: queued disable must execute after Stop: {:?}", replies[&(base_req + 3)]);
        assert!(!sup.fresh_snapshot(None).await.unwrap().obs.is_torqued, "{disable_path}: torque must be disabled");
        handle.stop_and_join();
    }

    // (b) RT broker ImmediateOp::TorqueOff (driverless) and TransitionOp::TorqueOff (with driver)
    //     both commit across an intervening Stop, while TorqueOn with stale stop_gen is refused.
    {
        use armd::rt_core::broker::{ImmediateOp, Submit, TransitionOp};
        use armd::rt_core::ops::ReleaseFixture;

        // Driverless: ImmediateOp::TorqueOff succeeds after Stop; ImmediateOp::TorqueOn fails STOPPED.
        let mut core = SupervisorInner::new(ArmConfig::rebot_dm());
        core.lease_enabled = false;
        core.register_live_connection(1).unwrap();
        let st = core.current_admission_stamp();
        let adm = core.check_admission(st).unwrap();
        armd::SupervisorInner::enable_torque(adm).unwrap();
        assert!(core.is_torqued);

        let (mut fx, mut broker, _tw, stop) = ReleaseFixture::new(core, BootId(1), Capacities::default());
        let auth_before_stop = Authority {
            lease_generation: 0,
            epoch: fx.core.safety.epoch_id(),
            stop_generation: 0,
            config_revision: fx.core.workspace_revision,
            parent_generation: 0,
        };
        let dl = fx.now() + Duration::from_secs(5);
        broker.submit(ClientId(1), 1, auth_before_stop, dl, Submit::Immediate(ImmediateOp::TorqueOff)).unwrap();
        // Urgent Stop advances stop_generation to 1 BEFORE Step 3 commits the queued TorqueOff.
        let _ = stop.request();
        let rep = fx.step();
        assert!(rep.stopped);
        assert!(matches!(rep.command, Some((_, Ok(_)))), "ImmediateOp::TorqueOff must commit after Stop: {:?}", rep.command);
        assert!(!fx.core.is_torqued);

        // Stale-stop ImmediateOp::TorqueOn MUST still be refused with STOPPED.
        broker.submit(ClientId(1), 2, auth_before_stop, dl, Submit::Immediate(ImmediateOp::TorqueOn)).unwrap();
        let rep_on = fx.step();
        assert!(matches!(rep_on.command, Some((_, Err("STOPPED")))), "stale ImmediateOp::TorqueOn must fail STOPPED: {:?}", rep_on.command);
        assert!(!fx.core.is_torqued);

        // With real DamiaoArmDriver<FakeBus>: TransitionOp::TorqueOff succeeds after Stop;
        // TransitionOp::TorqueOn with stale stop_generation fails STOPPED.
        let dm_lim: Vec<armd::protocol::damiao::DamiaoLimits> = ArmConfig::rebot_dm()
            .damiao_ranges
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let clock = armd::transport::MockClock::new();
        let cfg_drv = ArmConfig::rebot_dm();
        let rest_pos = cfg_drv.resting_positions().to_vec();
        let bus = FakeBus::with_clock(&dm_lim, clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            for (m, &q) in s.motors.iter_mut().zip(&rest_pos) {
                m.q = q;
            }
            s.push_all_feedback();
        });
        let mut drv = armd::driver::DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_lim)
            .unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        let mut core_drv = SupervisorInner::new(cfg_drv).with_driver(Box::new(drv));
        core_drv.lease_enabled = false;
        core_drv.register_live_connection(1).unwrap();
        core_drv.tick(0.02);
        let st = core_drv.current_admission_stamp();
        let adm = core_drv.check_admission(st).unwrap();
        armd::SupervisorInner::enable_torque(adm).unwrap();
        assert!(core_drv.is_torqued);

        let (mut fx_d, mut broker_d, _tw_d, stop_d) = ReleaseFixture::new(core_drv, BootId(2), Capacities::default());
        let auth_drv = Authority {
            lease_generation: 0,
            epoch: fx_d.core.safety.epoch_id(),
            stop_generation: 0,
            config_revision: fx_d.core.workspace_revision,
            parent_generation: 0,
        };
        let dl_d = fx_d.now() + Duration::from_secs(5);
        broker_d.submit(ClientId(1), 1, auth_drv, dl_d, Submit::Transition(TransitionOp::TorqueOff)).unwrap();
        let _ = stop_d.request();
        let rep_d = fx_d.step();
        assert!(rep_d.stopped);
        assert!(matches!(rep_d.command, Some((_, Ok(_)))), "TransitionOp::TorqueOff must commit after Stop: {:?}", rep_d.command);
        for _ in 0..10 {
            if !fx_d.core.is_torqued { break; }
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            let _ = fx_d.step();
        }
        assert!(!fx_d.core.is_torqued);

        broker_d.submit(ClientId(1), 2, auth_drv, dl_d, Submit::Transition(TransitionOp::TorqueOn)).unwrap();
        let rep_d_on = fx_d.step();
        assert!(matches!(rep_d_on.command, Some((_, Err("STOPPED")))), "stale TransitionOp::TorqueOn must fail STOPPED: {:?}", rep_d_on.command);
        assert!(!fx_d.core.is_torqued);
    }
}

// 25. Round-6 item 4: AdmissionStamp is copyable yet single-use (consuming its request_id under
//     the owner lock refuses a second use, refuses request_id == 0 fail-closed, refuses RT
//     broker RequestId replay, and never forgets consumed IDs across > 300 out-of-order stamps).
#[test]
fn single_use_admission_stamp_refuses_second_use_zero_id_and_broker_replay() {
    use armd::api::rest::ApiError;
    use armd::rt_core::broker::{Authority, BootId, ClientId, CommandKind, Descriptor, ImmediateOp, RequestId, Stamp};
    use armd::rt_core::ops::{CommitCtx, CoreOps};
    use armd::rt_core::requests::lease::{
        install_lease_acquire, ConnectionHandle, LeaseAcquire, LeaseInstallCtx, LeaseOutcome,
    };
    use armd::{AdmissionStamp, SafetyError};

    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 30_000, ..ArmConfig::rebot_dm() });
    inner.register_live_connection(1).unwrap();
    let conn = ConnectionHandle::from_ws_id(1).unwrap();
    let boot0 = BootId(7);
    let now0 = Instant::now();
    let gen = match install_lease_acquire(
        &mut inner,
        &LeaseAcquire {
            connection: conn,
            label: armd::model::HolderLabel::new("conn:single-use"),
            has_label: true,
        },
        &LeaseInstallCtx {
            expected_arm: ArmId::LOCAL,
            expected_boot: boot0,
            stamp_arm: ArmId::LOCAL,
            stamp_boot: boot0,
            now: now0,
            request_id: 1,
            client: ClientId(1),
            deadline: now0 + Duration::from_secs(5),
            enforce_single_use: false,
        },
    ) {
        Ok(LeaseOutcome::Granted { generation, .. }) => generation,
        other => panic!("unexpected lease acquire outcome: {other:?}"),
    };

    // (a) Copyable AdmissionStamp succeeds once and is refused on its second use.
    let s1 = inner.current_admission_stamp();
    let s1_copy = s1; // AdmissionStamp remains Copy
    assert_eq!(s1, s1_copy);
    assert_ne!(s1.request_id, 0);
    // preflight_admission is read-only and does not consume the stamp.
    inner.preflight_admission(s1).unwrap();
    inner.preflight_admission(s1_copy).unwrap();
    {
        let admitted = inner.check_admission(s1).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
    }
    assert!(inner.is_torqued);
    // Second check_admission and preflight_admission with the copied stamp MUST fail STAMP_REUSED.
    let err_pre = inner.preflight_admission(s1_copy).unwrap_err();
    assert_eq!(err_pre, SafetyError::StampAlreadyConsumed);
    let err_2nd = inner.check_admission(s1_copy).unwrap_err();
    assert_eq!(err_2nd, SafetyError::StampAlreadyConsumed);
    assert_eq!(ApiError::from(ArmError::from(err_2nd)).code.as_deref(), Some("STAMP_REUSED"));

    // (b) request_id == 0 is refused fail-closed, and for_macro_child preserves authority
    //     without laundering request_id == 0.
    let zero_stamp = AdmissionStamp { request_id: 0, ..inner.current_admission_stamp() };
    assert_eq!(inner.check_admission(zero_stamp).unwrap_err(), SafetyError::StampAlreadyConsumed);
    assert_eq!(zero_stamp.for_macro_child().request_id, 0);
    assert_eq!(
        inner.check_admission(zero_stamp.for_macro_child()).unwrap_err(),
        SafetyError::StampAlreadyConsumed,
    );
    let child = s1.for_macro_child();
    assert_eq!((child.stop_gen, child.estop_epoch, child.lease_gen, child.connection_id),
        (s1.stop_gen, s1.estop_epoch, s1.lease_gen, s1.connection_id));
    assert_ne!(child.request_id, s1.request_id);
    assert!(inner.check_admission(child).is_ok());
    assert_eq!(inner.check_admission(child).unwrap_err(), SafetyError::StampAlreadyConsumed);

    // (c) Failed authority check does NOT consume a fresh stamp's request_id.
    let bad_lease = AdmissionStamp { lease_gen: gen + 99, ..inner.current_admission_stamp() };
    assert_eq!(inner.check_admission(bad_lease).unwrap_err(), SafetyError::LeaseLost);
    let repaired = AdmissionStamp { lease_gen: gen, ..bad_lease };
    assert!(inner.check_admission(repaired).is_ok());
    assert_eq!(inner.check_admission(repaired).unwrap_err(), SafetyError::StampAlreadyConsumed);

    // (d) > 300 non-contiguous out-of-order stamps (> 256 interval cap): every consumed ID
    //     remains refused fail-closed and fresh IDs above the high-water mark succeed.
    let mut base = inner.current_admission_stamp();
    let start_id = base.request_id + 1000;
    let mut consumed_ids = Vec::new();
    for k in 0..320u64 {
        let id = start_id + k * 2;
        base.request_id = id;
        assert!(inner.check_admission(base).is_ok(), "fresh out-of-order id {id} must succeed");
        consumed_ids.push(id);
    }
    for &id in &consumed_ids {
        base.request_id = id;
        assert_eq!(
            inner.check_admission(base).unwrap_err(),
            SafetyError::StampAlreadyConsumed,
            "consumed id {id} must never be forgotten",
        );
    }
    base.request_id = start_id + 320 * 2 + 10;
    assert!(inner.check_admission(base).is_ok());

    // (e) RT broker RequestId namespace is single-use and isolated from global request_ids.
    inner.disable_torque().unwrap();
    let now = Instant::now();
    let boot = BootId(7);
    let ctx = CommitCtx { arm: ArmId::LOCAL, boot, now, stop_generation: inner.current_stop_gen() };
    let auth = Authority {
        lease_generation: gen,
        epoch: inner.safety.epoch_id(),
        stop_generation: inner.current_stop_gen(),
        config_revision: inner.workspace_revision,
        parent_generation: 0,
    };
    let make_desc = |req: u64| Descriptor {
        stamp: Stamp {
            arm: ArmId::LOCAL,
            boot,
            request: RequestId(req),
            client: ClientId(1),
            client_seq: req,
            authority: auth,
            deadline: now + Duration::from_secs(5),
        },
        kind: CommandKind::Immediate(ImmediateOp::TorqueOn),
    };
    assert_eq!(
        inner.commit_immediate(&make_desc(0), ImmediateOp::TorqueOn, &ctx),
        Err("STAMP_REUSED"),
        "broker RequestId(0) must be refused fail-closed",
    );
    let d1 = make_desc(1);
    assert!(inner.commit_immediate(&d1, ImmediateOp::TorqueOn, &ctx).is_ok());
    assert!(inner.is_torqued);
    inner.disable_torque().unwrap();
    assert_eq!(
        inner.commit_immediate(&d1, ImmediateOp::TorqueOn, &ctx),
        Err("STAMP_REUSED"),
        "replaying broker RequestId(1) must be refused with STAMP_REUSED",
    );
    assert!(!inner.is_torqued);
    assert!(inner.commit_immediate(&make_desc(2), ImmediateOp::TorqueOn, &ctx).is_ok());
    assert!(inner.is_torqued);
}
