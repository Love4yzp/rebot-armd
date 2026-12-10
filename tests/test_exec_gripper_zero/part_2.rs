
// ---------------------------------------------------------------------------
// 7. Executor cancellation: Stop, Lease Loss, and E-Stop + session slot reuse
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_stop_estop_and_lease_loss_cancellation_and_slot_reuse() {
    let drv = ZeroCheckDriver::new(-1.20);
    drv.state.lock().unwrap().stall_stop_q = Some(0.0);
    let drv_clone = drv.clone();
    let rig = DualRig::start(
        RtOwner::Executor,
        OperatorAuth::disabled(),
        |_| {},
        move |inner| {
            inner.measured_positions[6] = -1.20;
            inner.commanded_positions[6] = -1.20;
            inner.target_positions[6] = -1.20;
            inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(drv_clone)));
        },
        PersistTestHooks::default(),
    )
    .await;

    let mut ws = connect_ws(rig.addr, None).await;
    let gen = acquire_lease(&mut ws, "c-cancel", false).await;
    let epoch = rig.sup.get_observation().await.epoch_id;
    let ack_t = send_cmd(&mut ws, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack_t["type"], "command_ack", "{ack_t}");
    let epoch = rig.sup.get_observation().await.epoch_id;

    // (a) Stop mid-motion
    let ack1 = send_cmd(
        &mut ws,
        gen,
        epoch,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
    )
    .await;
    assert_eq!(ack1["type"], "command_ack", "{ack1}");
    let aid1 = ack1["action_id"].as_u64().unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;
    {
        let mut s = drv.state.lock().unwrap();
        s.recorded_j7_targets.clear();
        s.recorded_j7_at.clear();
        s.record_targets = true;
    }
    let stop_ack = send_cmd(&mut ws, gen, epoch, "/api/v1/motion/stop", json!({})).await;
    assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
    let term1 = wait_terminal_for_id(&mut ws, aid1, Duration::from_secs(4)).await;
    assert_eq!(term1["state"], "cancelled", "{term1}");
    assert_eq!(term1["code"], "STOPPED", "{term1}");
    assert!(!rig.calib_path.exists(), "stopped check must not persist");
    {
        let s = drv.state.lock().unwrap();
        // After stop, jaw targets must not continue closing toward 0.0.
        if let Some(&last_t) = s.recorded_j7_targets.last() {
            assert!(
                last_t < -0.20,
                "after stop, gripper must hold measured jaw instead of continuing to 0.0 (last={last_t})"
            );
        }
    }
    rig.wait_zero_check_ctx_empty("after_stop").await;

    // (b) Lease release mid-motion -> session clears so next controller can immediately run
    let epoch2 = rig.sup.get_observation().await.epoch_id;
    let ack2 = send_cmd(
        &mut ws,
        gen,
        epoch2,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
    )
    .await;
    assert_eq!(ack2["type"], "command_ack", "{ack2}");
    let aid2 = ack2["action_id"].as_u64().unwrap();
    tokio::time::sleep(Duration::from_millis(40)).await;
    let rel = ws_reply(
        &mut ws,
        json!({"type": "release_lease", "generation": gen, "seq": 2}),
        &["lease_released"],
    )
    .await;
    assert_eq!(rel["type"], "lease_released", "{rel}");
    let term2 = wait_terminal_for_id(&mut ws, aid2, Duration::from_secs(4)).await;
    assert_eq!(term2["state"], "cancelled", "{term2}");
    assert_eq!(term2["code"], "LEASE_LOST", "{term2}");
    rig.wait_zero_check_ctx_empty("after_lease_loss").await;

    // (c) New controller acquires lease and runs E-stop mid-motion
    let mut ws2 = connect_ws(rig.addr, None).await;
    let gen2 = acquire_lease(&mut ws2, "c-estop", false).await;
    let epoch3 = rig.sup.get_observation().await.epoch_id;
    let ack3 = send_cmd(
        &mut ws2,
        gen2,
        epoch3,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
    )
    .await;
    assert_eq!(ack3["type"], "command_ack", "{ack3}");
    let aid3 = ack3["action_id"].as_u64().unwrap();
    tokio::time::sleep(Duration::from_millis(40)).await;
    let _ = ws_reply(&mut ws2, json!({"type": "e_stop"}), &["epoch_sync"]).await;
    let term3 = wait_terminal_for_id(&mut ws2, aid3, Duration::from_secs(4)).await;
    assert_ne!(term3["state"], "done", "{term3}");
    assert!(!rig.calib_path.exists());
    rig.wait_zero_check_ctx_empty("after_estop").await;

    // Clear fault + re-enable torque + run a short successful check (proves slot reuse!)
    drv.state.lock().unwrap().q[6] = -0.10;
    let ep_es = rig.sup.get_observation().await.epoch_id;
    let clear_ack = send_cmd(&mut ws2, gen2, ep_es, "/api/v1/safety/clear_fault", json!({})).await;
    assert_eq!(clear_ack["type"], "command_ack", "{clear_ack}");
    let ep_cl = rig.sup.get_observation().await.epoch_id;
    let en_ack = send_cmd(&mut ws2, gen2, ep_cl, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(en_ack["type"], "command_ack", "{en_ack}");
    let ep_en = rig.sup.get_observation().await.epoch_id;
    let (_, term4, _) = run_cmd_to_terminal(
        &mut ws2,
        gen2,
        ep_en,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": false}),
        Duration::from_secs(6),
    )
    .await;
    assert_eq!(term4["state"], "done", "{term4}");

    rig.wait_zero_check_ctx_empty("after_reuse").await;
    rig.assert_zero_rt_allocs("stop_estop_lease_reuse");
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 8. Executor mid-motion operator lock aborts with OPERATOR_REQUIRED and 0 mutation
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_mid_motion_operator_lock_aborts_without_mutation() {
    let client = reqwest::Client::new();
    let auth = OperatorAuth::enforced("123456", 1800);
    let drv = ZeroCheckDriver::new(-1.0);
    drv.state.lock().unwrap().stall_stop_q = Some(0.02);
    let drv_clone = drv.clone();
    let rig = DualRig::start(
        RtOwner::Executor,
        auth,
        |_| {},
        move |inner| {
            inner.measured_positions[6] = -1.0;
            inner.commanded_positions[6] = -1.0;
            inner.target_positions[6] = -1.0;
            inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(drv_clone)));
        },
        PersistTestHooks::default(),
    )
    .await;
    let base = format!("http://{}", rig.addr);

    let unlock: Value = client
        .post(format!("{base}/api/v1/auth/unlock"))
        .json(&json!({"pin": "123456"}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let token = unlock["token"].as_str().unwrap().to_string();

    let mut ws = connect_ws(rig.addr, Some(&token)).await;
    let gen = acquire_lease(&mut ws, "c-oplock", false).await;
    let epoch = rig.sup.get_observation().await.epoch_id;
    let ack_t = send_cmd(&mut ws, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack_t["type"], "command_ack", "{ack_t}");
    let epoch = rig.sup.get_observation().await.epoch_id;

    let ack = send_cmd(
        &mut ws,
        gen,
        epoch,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
    )
    .await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let aid = ack["action_id"].as_u64().unwrap();

    // Lock operator session while gripper seek is still moving!
    tokio::time::sleep(Duration::from_millis(50)).await;
    let lock_res = client
        .post(format!("{base}/api/v1/auth/lock"))
        .header(AUTHORIZATION.as_str(), format!("Bearer {token}"))
        .send()
        .await
        .unwrap();
    assert_eq!(lock_res.status(), 200);

    let term = wait_terminal_for_id(&mut ws, aid, Duration::from_secs(4)).await;
    assert_eq!(term["code"], "OPERATOR_REQUIRED", "{term}");
    assert!(!rig.calib_path.exists(), "locked operator must not persist");
    rig.wait_zero_check_ctx_empty("mid_motion_op_lock").await;

    // Verify session slot is free: store_offset=false succeeds as Program right away.
    drv.state.lock().unwrap().q[6] = -0.10;
    let ep2 = rig.sup.get_observation().await.epoch_id;
    let (_, term2, _) = run_cmd_to_terminal(
        &mut ws,
        gen,
        ep2,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": false}),
        Duration::from_secs(6),
    )
    .await;
    assert_eq!(term2["state"], "done", "{term2}");

    rig.assert_zero_rt_allocs("mid_motion_op_lock");
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 9. Executor PR C boundaries: pre-rename revocation, dir-fsync EIO + reconcile, worker crash
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_prc_revocation_before_rename_dir_sync_retry_and_worker_crash() {
    let client = reqwest::Client::new();

    // (a) Pre-rename operator revocation via after_grant_before_rename hook
    {
        let auth = OperatorAuth::enforced("123456", 1800);
        let auth_hook = auth.clone();
        let tok_slot: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let tok_hook = Arc::clone(&tok_slot);
        let hooks = PersistTestHooks {
            after_grant_before_rename: Some(Arc::new(move || {
                if let Some(tok) = tok_hook.lock().unwrap().as_deref() {
                    auth_hook.lock(Some(tok));
                }
                false
            })),
            ..Default::default()
        };
        let rig = DualRig::start(
            RtOwner::Executor,
            auth,
            |_| {},
            |inner| {
                inner.set_mock_gripper_stall_offset(Some(0.05));
            },
            hooks,
        )
        .await;
        let base = format!("http://{}", rig.addr);
        let unlock: Value = client
            .post(format!("{base}/api/v1/auth/unlock"))
            .json(&json!({"pin": "123456"}))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let token = unlock["token"].as_str().unwrap().to_string();
        *tok_slot.lock().unwrap() = Some(token.clone());

        let mut ws = connect_ws(rig.addr, Some(&token)).await;
        let gen = acquire_lease(&mut ws, "c-rev", false).await;
        let ep = rig.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        let ep = rig.sup.get_observation().await.epoch_id;

        let (_, term, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            ep,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": true}),
            Duration::from_secs(8),
        )
        .await;
        assert_eq!(term["state"], "failed", "{term}");
        assert_eq!(term["code"], "OPERATOR_REQUIRED", "{term}");
        assert!(!rig.calib_path.exists(), "pre-rename revocation must not rename onto disk");
        rig.wait_zero_check_ctx_empty("pre_rename_revoke").await;
        rig.assert_zero_rt_allocs("pre_rename_revoke");
        rig.shutdown().await;
    }

    // (b) Staging dir-fsync EIO -> PERSIST_FAILED + durability_confirmed=false + warning +
    //     hold Cleared (official file untouched) + `.pending` unlinked
    {
        let sync_calls = Arc::new(AtomicUsize::new(0));
        let sync_calls_h = Arc::clone(&sync_calls);
        let hooks = PersistTestHooks {
            dir_sync_override: Some(Arc::new(move |_| {
                let n = sync_calls_h.fetch_add(1, Ordering::AcqRel);
                if n == 0 {
                    Err(std::io::Error::from_raw_os_error(libc::EIO))
                } else {
                    Ok(())
                }
            })),
            ..Default::default()
        };
        let rig = DualRig::start(
            RtOwner::Executor,
            OperatorAuth::disabled(),
            |_| {},
            |inner| {
                inner.set_mock_gripper_stall_offset(Some(0.05));
            },
            hooks,
        )
        .await;

        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-eio", false).await;
        let ep = rig.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        let ep = rig.sup.get_observation().await.epoch_id;

        let (_, term, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            ep,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": true}),
            Duration::from_secs(8),
        )
        .await;
        assert_eq!(term["state"], "failed", "{term}");
        assert_eq!(term["code"], "PERSIST_FAILED", "{term}");
        assert_eq!(term["durability_confirmed"], json!(false), "{term}");
        assert!(
            term["durability_warning"].as_str().is_some_and(|w| !w.is_empty()),
            "expected non-empty durability_warning: {term}"
        );

        // Official file is untouched: hold is released (Cleared), never left Reconciling.
        let reply = rig
            .sup
            .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
            .await
            .unwrap();
        assert!(
            matches!(reply, ConfigReply::HoldInspected { state: None, .. }),
            "staging dir-fsync failure must clear GripperCalibration hold"
        );
        assert_eq!(sync_calls.load(Ordering::Acquire), 1);
        assert!(!rig.calib_path.exists(), "official file must stay untouched");
        let pending = armd::gripper_calib::pending_path_for(&rig.calib_path);
        let dl = Instant::now() + Duration::from_secs(2);
        while pending.exists() {
            assert!(Instant::now() < dl, "staged .pending file must be unlinked on staging dir-fsync failure");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        rig.wait_zero_check_ctx_empty("dir_sync_retry").await;
        rig.assert_zero_rt_allocs("dir_sync_retry");
        rig.shutdown().await;
    }

    // (c) Worker crash after reservation (before official rename) -> PERSIST_FAILED + hold Cleared + 0 leak + 0 RT alloc
    {
        let hooks = PersistTestHooks {
            after_grant_before_rename: Some(Arc::new(|| true)),
            ..Default::default()
        };
        let rig = DualRig::start(
            RtOwner::Executor,
            OperatorAuth::disabled(),
            |_| {},
            |inner| {
                inner.set_mock_gripper_stall_offset(Some(0.05));
            },
            hooks,
        )
        .await;

        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-crash", false).await;
        let ep = rig.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        let ep = rig.sup.get_observation().await.epoch_id;

        let (_, term, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            ep,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": true}),
            Duration::from_secs(8),
        )
        .await;
        assert_eq!(term["state"], "failed", "{term}");
        assert_eq!(term["code"], "PERSIST_FAILED", "{term}");

        let reply = rig
            .sup
            .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
            .await
            .unwrap();
        match reply {
            ConfigReply::HoldInspected { state: None, .. } => {}
            _ => panic!("expected Cleared hold (state: None) after pre-activation worker crash"),
        }
        assert!(!rig.calib_path.exists());
        assert!(!armd::gripper_calib::pending_path_for(&rig.calib_path).exists());
        rig.wait_zero_check_ctx_empty("worker_crash").await;
        rig.assert_zero_rt_allocs("worker_crash");
        rig.shutdown().await;
    }
}

/// Staging dir-fsync failure settles the action and releases the GripperCalibration hold (Cleared)
/// without leaving a `Reconciling` retry or activating the stored offset, even when the operator
/// session is revoked afterward.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_reconcile_refuses_activation_after_operator_revoked() {
    let client = reqwest::Client::new();
    let auth = OperatorAuth::enforced("123456", 1800);
    let sync_calls = Arc::new(AtomicUsize::new(0));
    let sync_calls_h = Arc::clone(&sync_calls);
    let hooks = PersistTestHooks {
        dir_sync_override: Some(Arc::new(move |_| {
            if sync_calls_h.fetch_add(1, Ordering::AcqRel) == 0 {
                Err(std::io::Error::from_raw_os_error(libc::EIO))
            } else {
                Ok(())
            }
        })),
        ..Default::default()
    };
    let rig = DualRig::start(
        RtOwner::Executor,
        auth.clone(),
        |_| {},
        |inner| {
            inner.set_mock_gripper_stall_offset(Some(0.05));
        },
        hooks,
    )
    .await;
    let base = format!("http://{}", rig.addr);
    let unlock: Value = client
        .post(format!("{base}/api/v1/auth/unlock"))
        .json(&json!({"pin": "123456"}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let token = unlock["token"].as_str().unwrap().to_string();
    let cal_rev = || async {
        let v: Value = client
            .get(format!("{base}/api/v1/gripper/calibration"))
            .bearer_auth(&token)
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        v["revision"].as_u64().unwrap()
    };
    let rev_before = cal_rev().await;

    let mut ws = connect_ws(rig.addr, Some(&token)).await;
    let gen = acquire_lease(&mut ws, "c-rec-rev", false).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let (_, term, _) = run_cmd_to_terminal(
        &mut ws,
        gen,
        ep,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
        Duration::from_secs(8),
    )
    .await;
    assert_eq!(term["state"], "failed", "{term}");
    assert_eq!(term["code"], "PERSIST_FAILED", "{term}");

    // Lock operator session and verify no background reconciliation activates the offset and
    // no Reconciling hold was left stranded for the untouched official file.
    auth.lock(Some(&token));
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert_eq!(
        cal_rev().await,
        rev_before,
        "staging dir-fsync failure must not activate the offset"
    );
    let reply = rig
        .sup
        .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
        .await
        .unwrap();
    assert!(
        matches!(reply, ConfigReply::HoldInspected { state: None, .. }),
        "GripperCalibration hold must be Cleared (not Reconciling) when official file is untouched"
    );
    assert!(!rig.calib_path.exists());
    assert!(!armd::gripper_calib::pending_path_for(&rig.calib_path).exists());
    rig.wait_zero_check_ctx_empty("reconcile_revoked").await;
    rig.shutdown().await;
}

const OLD_CALIB: &str = "{\"offset_rad\":0.02}";

/// Policy a fresh supervisor loads at startup from `path` (restart behavior).
async fn policy_after_restart(path: &std::path::Path) -> (f32, f32) {
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    armd::gripper_calib::load_into(&sup, path).await;
    let inner = sup.inner().read().await;
    assert!(!inner.gripper_calib_invalid, "calibration file must load");
    let p = inner.config.gripper_policy.as_ref().expect("gripper policy");
    (p.closed_rad, p.open_rad)
}

/// Executor rig with `OLD_CALIB` on disk, operator auth enforced and an unlocked token.
async fn old_calib_rig(
    hooks: impl FnOnce(OperatorAuth, Arc<Mutex<Option<String>>>) -> PersistTestHooks,
) -> (DualRig, String, (f32, f32)) {
    let auth = OperatorAuth::enforced("123456", 1800);
    let tok_slot: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let hooks = hooks(auth.clone(), Arc::clone(&tok_slot));
    let rig = DualRig::start_with_calib(
        RtOwner::Executor,
        auth,
        |_| {},
        |inner| inner.set_mock_gripper_stall_offset(Some(0.05)),
        hooks,
        Some(OLD_CALIB),
    )
    .await;
    let old_policy = policy_after_restart(&rig.calib_path).await;
    let unlock: Value = reqwest::Client::new()
        .post(format!("http://{}/api/v1/auth/unlock", rig.addr))
        .json(&json!({"pin": "123456"}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let token = unlock["token"].as_str().unwrap().to_string();
    *tok_slot.lock().unwrap() = Some(token.clone());
    (rig, token, old_policy)
}

async fn run_store_check(rig: &DualRig, token: &str, client_id: &str) -> Value {
    let mut ws = connect_ws(rig.addr, Some(token)).await;
    let gen = acquire_lease(&mut ws, client_id, false).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let (_, term, _) = run_cmd_to_terminal(
        &mut ws,
        gen,
        ep,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
        Duration::from_secs(8),
    )
    .await;
    term
}

/// The owner refuses activation (operator revoked after the candidate is staged): the official
/// file keeps the old contents, the `.pending` candidate is removed, and a restart loads the old
/// calibration.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_refused_activation_leaves_official_file_and_restart_loads_old() {
    let (rig, token, old_policy) = old_calib_rig(|auth, tok| PersistTestHooks {
        after_rename_before_activate: Some(Arc::new(move || {
            if let Some(t) = tok.lock().unwrap().as_deref() {
                auth.lock(Some(t));
            }
            false
        })),
        ..Default::default()
    })
    .await;
    let term = run_store_check(&rig, &token, "c-refuse").await;
    assert_eq!(term["state"], "failed", "{term}");
    assert_eq!(term["code"], "OPERATOR_REQUIRED", "{term}");
    assert_eq!(std::fs::read_to_string(&rig.calib_path).unwrap(), OLD_CALIB);
    let pending = armd::gripper_calib::pending_path_for(&rig.calib_path);
    let dl = Instant::now() + Duration::from_secs(2);
    while pending.exists() {
        assert!(Instant::now() < dl, "refused candidate must be unlinked");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(policy_after_restart(&rig.calib_path).await, old_policy);
    rig.wait_zero_check_ctx_empty("refused_activation").await;
    rig.assert_zero_rt_allocs("refused_activation");
    rig.shutdown().await;
}

/// Crash after activation, before the rename: while publication is paused the action stays
/// running (no premature `done`); once the worker crashes, the action fails closed
/// (`PERSIST_FAILED`, honest unconfirmed-persistence message), the candidate stays at `.pending`,
/// the hold is released, and a restart loads the old calibration and removes the stale candidate.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_crash_after_activation_restarts_with_old_and_removes_pending() {
    let crashed = Arc::new(AtomicBool::new(false));
    let crashed_h = Arc::clone(&crashed);
    let (at_pause_tx, at_pause_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (resume_tx, resume_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let resume_rx = Arc::new(Mutex::new(resume_rx));
    let (rig, token, old_policy) = old_calib_rig(move |_, _| PersistTestHooks {
        after_activate_before_publish: Some(Arc::new(move || {
            let _ = at_pause_tx.send(());
            let _ = resume_rx.lock().unwrap().recv();
            crashed_h.store(true, Ordering::Release);
            true
        })),
        ..Default::default()
    })
    .await;
    let mut ws = connect_ws(rig.addr, Some(&token)).await;
    let gen = acquire_lease(&mut ws, "c-crash-act", false).await;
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

    // Wait until live activation succeeded and the worker is paused before `publish_pending`.
    tokio::task::spawn_blocking(move || at_pause_rx.recv_timeout(Duration::from_secs(5)).unwrap())
        .await
        .unwrap();
    // Action must STILL be running (no premature Durable completion before official publish).
    let mid_obs = rig.sup.get_observation().await;
    let mid_act = mid_obs.action.as_ref().expect("action present");
    assert_eq!(mid_act.id, action_id);
    assert_eq!(mid_act.state, "running", "action must stay running until publication: {mid_act:?}");
    assert_eq!(mid_act.durability_confirmed, None, "{mid_act:?}");
    // Hold is already released by live activation.
    let mid_hold = rig
        .sup
        .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
        .await
        .unwrap();
    assert!(
        matches!(mid_hold, ConfigReply::HoldInspected { state: None, .. }),
        "hold must be released after live activation"
    );

    // Release the worker to crash before `publish_pending`.
    resume_tx.send(()).unwrap();
    let term = wait_terminal_for_id(&mut ws, action_id, Duration::from_secs(5)).await;
    assert_eq!(term["state"], "failed", "{term}");
    assert_eq!(term["code"], "PERSIST_FAILED", "{term}");
    assert_eq!(term["durability_confirmed"], json!(false), "{term}");
    assert!(
        !term["message"].as_str().unwrap_or("").contains("old calibration remains on disk"),
        "worker-disconnect message must not falsely claim old file remains on disk: {term}"
    );
    assert!(crashed.load(Ordering::Acquire), "worker must stop between activation and rename");
    let hold = rig
        .sup
        .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
        .await
        .unwrap();
    assert!(
        matches!(hold, ConfigReply::HoldInspected { state: None, .. }),
        "hold must be released after activation"
    );
    let pending = armd::gripper_calib::pending_path_for(&rig.calib_path);
    assert!(pending.exists(), "candidate stays staged after the crash");
    assert_eq!(std::fs::read_to_string(&rig.calib_path).unwrap(), OLD_CALIB);
    assert_eq!(policy_after_restart(&rig.calib_path).await, old_policy);
    assert!(!pending.exists(), "startup must remove the stale candidate");
    rig.shutdown().await;
}

/// Official rename failure after live activation: action fails closed with `PERSIST_FAILED`
/// reporting that the old calibration remains on disk, the hold is released, `.pending` is
/// discarded, and a restart loads the old calibration.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_official_rename_failure_fails_closed_and_restart_loads_old() {
    let (rig, token, old_policy) = old_calib_rig(|_, _| PersistTestHooks {
        fail_publish_rename_once: Some(Arc::new(AtomicBool::new(true))),
        ..Default::default()
    })
    .await;
    let term = run_store_check(&rig, &token, "c-pub-rename-fail").await;
    assert_eq!(term["state"], "failed", "{term}");
    assert_eq!(term["code"], "PERSIST_FAILED", "{term}");
    assert_eq!(term["durability_confirmed"], json!(false), "{term}");
    let msg = term["message"].as_str().unwrap_or("");
    assert!(
        msg.contains("old calibration remains on disk"),
        "expected message to state old calibration remains on disk, got: {msg}"
    );
    let hold = rig
        .sup
        .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
        .await
        .unwrap();
    assert!(
        matches!(hold, ConfigReply::HoldInspected { state: None, .. }),
        "hold must be released after official rename failure"
    );
    assert_eq!(std::fs::read_to_string(&rig.calib_path).unwrap(), OLD_CALIB);
    let pending = armd::gripper_calib::pending_path_for(&rig.calib_path);
    let dl = Instant::now() + Duration::from_secs(2);
    while pending.exists() {
        assert!(Instant::now() < dl, "unrenamed candidate must be discarded");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(policy_after_restart(&rig.calib_path).await, old_policy);
    rig.wait_zero_check_ctx_empty("official_rename_failure").await;
    rig.assert_zero_rt_allocs("official_rename_failure");
    rig.shutdown().await;
}

/// Official parent-directory fsync failure after live activation and rename: action finishes `done`
/// with `durability_confirmed=false`, warning and message stating the calibration is active but
/// persistence is unconfirmed, the hold is released, and a restart loads the new calibration.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_official_dir_sync_failure_reports_unconfirmed_and_restart_loads_new() {
    let (rig, token, old_policy) = old_calib_rig(|_, _| PersistTestHooks {
        fail_publish_dir_sync_once: Some(Arc::new(AtomicBool::new(true))),
        ..Default::default()
    })
    .await;
    let term = run_store_check(&rig, &token, "c-pub-dirsync-fail").await;
    assert_eq!(term["state"], "done", "{term}");
    assert_eq!(term["durability_confirmed"], json!(false), "{term}");
    let warn = term["durability_warning"].as_str().unwrap_or("");
    assert!(
        warn.contains("active")
            && warn.contains("unconfirmed")
            && warn.contains("simulated official dir fsync failure"),
        "expected unconfirmed persistence warning, got: {warn}"
    );
    let msg = term["message"].as_str().unwrap_or("");
    assert!(
        msg.contains("active") && msg.contains("unconfirmed"),
        "expected message stating value is active but persistence is unconfirmed, got: {msg}"
    );
    let hold = rig
        .sup
        .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
        .await
        .unwrap();
    assert!(
        matches!(hold, ConfigReply::HoldInspected { state: None, .. }),
        "hold must be released after official dir-fsync failure"
    );
    assert!(
        !armd::gripper_calib::pending_path_for(&rig.calib_path).exists(),
        ".pending must have been renamed over the official file"
    );
    let on_disk: Value =
        serde_json::from_str(&std::fs::read_to_string(&rig.calib_path).unwrap()).unwrap();
    assert!(
        (on_disk["offset_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2,
        "official file must hold new calibration: {on_disk}"
    );
    let restarted_policy = policy_after_restart(&rig.calib_path).await;
    assert_ne!(restarted_policy, old_policy, "restart must load the new calibration");
    let live_cal: Value = reqwest::Client::new()
        .get(format!("http://{}/api/v1/gripper/calibration", rig.addr))
        .bearer_auth(&token)
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let live_closed = live_cal["policy"]["closed_rad"].as_f64().unwrap() as f32;
    let live_open = live_cal["policy"]["open_rad"].as_f64().unwrap() as f32;
    assert!(
        (restarted_policy.0 - live_closed).abs() < 1e-5
            && (restarted_policy.1 - live_open).abs() < 1e-5,
        "restart policy {restarted_policy:?} must match live ({live_closed}, {live_open})"
    );
    rig.wait_zero_check_ctx_empty("official_dir_sync_failure").await;
    rig.assert_zero_rt_allocs("official_dir_sync_failure");
    rig.shutdown().await;
}

/// A stop and a lease change both land after the candidate is staged: the refusal code is the
/// live activation check's (`check_zero_check_authority`), and the official file is unchanged.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_stop_and_lease_change_refusal_uses_live_check_code() {
    let rt = tokio::runtime::Handle::current();
    let addr_slot: Arc<Mutex<Option<(SocketAddr, Arc<ArmSupervisor>)>>> = Arc::new(Mutex::new(None));
    let stop_ack: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
    let stop_ack_h = Arc::clone(&stop_ack);
    let addr_h = Arc::clone(&addr_slot);
    let (rig, token, _old) = old_calib_rig(move |_, tok| PersistTestHooks {
        after_rename_before_activate: Some(Arc::new(move || {
            let (addr, sup) = addr_h.lock().unwrap().clone().expect("addr set");
            let t = tok.lock().unwrap().clone();
            let ack_slot = Arc::clone(&stop_ack_h);
            rt.block_on(async move {
                let mut ws2 = connect_ws(addr, t.as_deref()).await;
                let gen2 = acquire_lease(&mut ws2, "c-thief", true).await;
                let ep = sup.get_observation().await.epoch_id;
                let ack = send_cmd(&mut ws2, gen2, ep, "/api/v1/motion/stop", json!({})).await;
                *ack_slot.lock().unwrap() = Some(ack);
                std::mem::forget(ws2);
            });
            false
        })),
        ..Default::default()
    })
    .await;
    *addr_slot.lock().unwrap() = Some((rig.addr, Arc::clone(&rig.sup)));
    let term = run_store_check(&rig, &token, "c-stop-lease").await;
    let ack = stop_ack.lock().unwrap().clone().expect("stop sent");
    assert_eq!(ack["type"], "command_ack", "stop by the new lease holder: {ack}");
    assert_eq!(term["state"], "cancelled", "{term}");
    assert_eq!(term["code"], "STOPPED", "{term}");
    assert_eq!(std::fs::read_to_string(&rig.calib_path).unwrap(), OLD_CALIB);
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 10. Stream saturation, 20x repeated failure zero-leak proof, PlanSlot size
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_stream_saturation_repeated_failures_zero_leak_and_plan_slot_size() {
    // Bounded PlanSlot size invariant (ensure StagedAction::GripperZeroCheck did not bloat PlanSlot).
    let slot_bytes = std::mem::size_of::<PlanSlot>();
    assert!(
        slot_bytes <= 16_384,
        "PlanSlot unexpectedly bloated: {slot_bytes} bytes"
    );

    let fail_push = Arc::new(AtomicBool::new(true));
    let hooks = PersistTestHooks {
        fail_zero_check_stream_push_once: Some(Arc::clone(&fail_push)),
        ..Default::default()
    };
    let rig = DualRig::start(
        RtOwner::Executor,
        OperatorAuth::disabled(),
        |_| {},
        |inner| {
            inner.set_mock_gripper_stall_offset(Some(0.05));
        },
        hooks,
    )
    .await;

    let mut ws = connect_ws(rig.addr, None).await;
    let gen = acquire_lease(&mut ws, "c-sat", false).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    let ep = rig.sup.get_observation().await.epoch_id;

    // 1. Injected stream saturation -> PERSIST_FAILED + context reclaimed + slot cleared
    let (_, term_sat, _) = run_cmd_to_terminal(
        &mut ws,
        gen,
        ep,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
        Duration::from_secs(8),
    )
    .await;
    assert_eq!(term_sat["state"], "failed", "{term_sat}");
    assert_eq!(term_sat["code"], "PERSIST_FAILED", "{term_sat}");
    assert!(!rig.calib_path.exists());
    rig.wait_zero_check_ctx_empty("stream_saturation").await;

    // 2. 20x consecutive post-staging store_offset=true refusals (exceeding ZERO_CHECK_CTX_CAPACITY=16!)
    //    Hold `config_write_lock` while one store_offset=true check is in PR C persistence so
    //    `ExclusiveOutput` is occupied: every subsequent valid command passes off-RT preparation,
    //    calls `stage_zero_check_context`, submits to the broker, and is refused on RT
    //    (`MOTION_BUSY` / `SESSION_BUSY`), proving `BrokerDispatcher` reclaims every staged context.
    let cw_guard = rig.sup.config_write_lock().lock_owned().await;
    let first_req = next_req_id();
    send(
        &mut ws,
        json!({
            "type": "command",
            "request_id": first_req,
            "generation": gen,
            "epoch_id": ep,
            "path": "/api/v1/action/gripper_zero_check",
            "body": {"store_offset": true},
        }),
    )
    .await;
    let first_ack = tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if v.get("request_id").and_then(Value::as_u64) == Some(first_req) {
                return v;
            }
        }
    })
    .await
    .unwrap();
    assert_eq!(first_ack["type"], "command_ack", "{first_ack}");
    let first_action_id = first_ack["action_id"].as_u64().unwrap();

    for i in 0..20u64 {
        let cur_ep = rig.sup.get_observation().await.epoch_id;
        let rej = send_cmd(
            &mut ws,
            gen,
            cur_ep,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": true}),
        )
        .await;
        assert_eq!(rej["type"], "command_reject", "iter {i}: {rej}");
        let code = rej["code"].as_str().unwrap_or("");
        assert!(
            code == "MOTION_BUSY" || code == "SESSION_BUSY" || code == "BUSY",
            "iter {i}: expected RT busy refusal after staging, got {rej}"
        );
    }
    drop(cw_guard);
    let term_first = wait_terminal_for_id(&mut ws, first_action_id, Duration::from_secs(8)).await;
    assert_eq!(term_first["state"], "done", "{term_first}");
    assert_eq!(term_first["durability_confirmed"], json!(true), "{term_first}");
    assert!(rig.calib_path.exists());
    rig.wait_zero_check_ctx_empty("post_staging_20x_refusals").await;

    // 3. Subsequent valid store_offset=true succeeds cleanly after saturation + 20 post-staging refusals!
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

    rig.wait_zero_check_ctx_empty("after_recovery").await;
    rig.assert_zero_rt_allocs("stream_sat_and_20x_refusals");
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 11. Blocker 1 regression: E-stop with stale J7 feedback preserves commanded hold
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_estop_preserves_commanded_when_j7_feedback_stale() {
    let driver = ZeroCheckDriver::new(-0.50);
    let driver_for_inner = driver.clone();
    let rig = DualRig::start(
        RtOwner::Executor,
        OperatorAuth::disabled(),
        |cfg| {
            // Disable close torque-cap watchdog so RT ingests the 350ms stale J7 sample
            // before E-stop arrives instead of aborting early on FEEDBACK_UNAVAILABLE.
            if let Some(gp) = cfg.gripper_policy.as_mut() {
                gp.max_close_torque_nm = None;
            }
        },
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
    let gen = acquire_lease(&mut ws, "c-estop-stale", false).await;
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

    // Wait until seek advances J7 commanded target above -0.44 rad.
    let dl = Instant::now() + Duration::from_secs(2);
    loop {
        let last_j7 = driver.state.lock().unwrap().last_written_j7;
        if last_j7.is_some_and(|v| v > -0.44) {
            break;
        }
        assert!(Instant::now() < dl, "J7 seek did not advance: {last_j7:?}");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    // Freeze J7 feedback at age 350 ms (> E-stop's 250 ms freshness gate, < 500 ms BUS_LOSS_TIMEOUT)
    // with cached measured_positions[6] = -0.80 rad (far behind commanded ~ -0.42 rad).
    {
        let mut s = driver.state.lock().unwrap();
        s.stale_j7 = Some((Duration::from_millis(350), -0.80));
        s.recorded_j7_targets.clear();
        s.recorded_j7_at.clear();
        s.record_targets = true;
    }
    tokio::time::sleep(Duration::from_millis(25)).await;

    let _ = ws_reply(&mut ws, json!({"type": "e_stop"}), &["epoch_sync"]).await;
    let term = wait_terminal_for_id(&mut ws, action_id, Duration::from_secs(4)).await;
    assert_eq!(term["state"], "failed", "{term}");
    assert_eq!(term["code"], "ESTOP_ACTIVE", "{term}");

    // Let several post-E-stop ticks execute and verify no target ever snapped to stale -0.80 rad.
    tokio::time::sleep(Duration::from_millis(60)).await;
    let recorded = driver.state.lock().unwrap().recorded_j7_targets.clone();
    assert!(!recorded.is_empty(), "expected J7 targets recorded across E-stop");
    for &t in &recorded {
        assert!(
            t > -0.60,
            "E-stop overwrote J7 hold target with stale cached feedback (-0.80): recorded={recorded:?}"
        );
    }

    rig.assert_zero_rt_allocs("estop_stale_j7");
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 12. Major 1 regression: oversized durability_warning -> 0 RT alloc + full mirror
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_oversized_durability_warning_zero_rt_alloc_and_full_mirror() {
    let calls = Arc::new(AtomicUsize::new(0));
    let calls_hook = Arc::clone(&calls);
    let long_tail = "Z".repeat(420);
    let long_tail_hook = long_tail.clone();
    let hooks = PersistTestHooks {
        dir_sync_override: Some(Arc::new(move |_| {
            let n = calls_hook.fetch_add(1, Ordering::AcqRel);
            if n == 0 {
                Err(std::io::Error::other(format!("dir_sync_eio: {long_tail_hook}")))
            } else {
                Ok(())
            }
        })),
        ..Default::default()
    };
    let rig = DualRig::start(
        RtOwner::Executor,
        OperatorAuth::disabled(),
        |_| {},
        |inner| {
            inner.set_mock_gripper_stall_offset(Some(0.05));
        },
        hooks,
    )
    .await;

    let mut ws = connect_ws(rig.addr, None).await;
    let gen = acquire_lease(&mut ws, "c-big-warn", false).await;
    let ep = rig.sup.get_observation().await.epoch_id;
    let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    let ep = rig.sup.get_observation().await.epoch_id;

    let (_, term, _) = run_cmd_to_terminal(
        &mut ws,
        gen,
        ep,
        "/api/v1/action/gripper_zero_check",
        json!({"store_offset": true}),
        Duration::from_secs(8),
    )
    .await;
    assert_eq!(term["state"], "failed", "{term}");
    assert_eq!(term["code"], "PERSIST_FAILED", "{term}");
    assert_eq!(term["durability_confirmed"], json!(false), "{term}");
    let msg = term["message"].as_str().unwrap_or("");
    assert!(
        msg.contains("Parent directory fsync failed"),
        "expected non-empty dir-sync failure message alongside warning, got: {term}"
    );
    let warn = term["durability_warning"].as_str().unwrap_or("");
    assert!(
        warn.contains(&long_tail),
        "expected full untruncated >420-byte durability_warning in WS mirror, got len={}: {warn}",
        warn.len()
    );

    // Wait for background reconciliation to clear HoldState::Reconciling.
    let dl = Instant::now() + Duration::from_secs(6);
    loop {
        let reply = rig
            .sup
            .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::GripperCalibration))
            .await
            .unwrap();
        if let ConfigReply::HoldInspected { state: None, .. } = reply {
            break;
        }
        assert!(Instant::now() < dl, "GripperCalibration did not reconcile");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    // Run two follow-up actions to force full rollover of `action` and `prev_action` in ObservationSpares.
    for _ in 0..2 {
        let ep_next = rig.sup.get_observation().await.epoch_id;
        let (_, t2, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            ep_next,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": false}),
            Duration::from_secs(8),
        )
        .await;
        assert_eq!(t2["state"], "done", "{t2}");
    }

    rig.wait_zero_check_ctx_empty("oversized_warning_rollover").await;
    rig.assert_zero_rt_allocs("oversized_warning_rollover");
    rig.shutdown().await;
}

// ---------------------------------------------------------------------------
// 13. Major 2 regression: drop waiter after broker admit + fail-closed after worker exit
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_zero_check_drop_waiter_preserves_admitted_ctx_and_worker_exit_fails_closed() {
    // Part A: dropping the broker submission oneshot receiver immediately after admission must
    // NOT delete the staged ZeroCheckPersistContext; the admitted action finishes & persists.
    {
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
            connection_id: 0,
            request_id: 7777,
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
        let (_req_id, rx, ack_guard) = handle
            .submit_external_action_with_zero_check_ctx(
                armd::rt_core::broker::ClientId(0),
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
        // Simulate caller future dropped right after broker admission: drop `rx` and `ack_guard`!
        drop(rx);
        drop(ack_guard);

        // Wait until the admitted action completes and persists cleanly.
        let dl = Instant::now() + Duration::from_secs(8);
        loop {
            handle.pump_broker_replies();
            let obs = rig.sup.get_observation().await;
            if let Some(a) = obs.action.as_ref() {
                if a.kind == "gripper_zero_check" && a.state != "running" {
                    assert_eq!(a.state, "done", "{a:?}");
                    assert_eq!(a.durability_confirmed, Some(true), "{a:?}");
                    break;
                }
            }
            assert!(Instant::now() < dl, "admitted zero_check did not complete after caller drop");
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(rig.calib_path.exists());
        rig.wait_zero_check_ctx_empty("drop_waiter_admitted").await;
        rig.assert_zero_rt_allocs("drop_waiter_admitted");
        rig.shutdown().await;
    }

    // Part B: once `armd-persist` exits cleanly after a job (`exit_after_first_job`),
    // subsequent `store_offset=true` staging fails closed immediately with `PERSIST_FAILED`.
    {
        let hooks = PersistTestHooks {
            exit_after_first_job: true,
            ..Default::default()
        };
        let rig = DualRig::start(
            RtOwner::Executor,
            OperatorAuth::disabled(),
            |_| {},
            |inner| {
                inner.set_mock_gripper_stall_offset(Some(0.05));
            },
            hooks,
        )
        .await;

        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-exit-closed", false).await;
        let ep = rig.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        let ep = rig.sup.get_observation().await.epoch_id;

        let (_, term, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            ep,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": true}),
            Duration::from_secs(8),
        )
        .await;
        assert_eq!(term["state"], "done", "{term}");
        assert_eq!(term["durability_confirmed"], json!(true), "{term}");
        rig.wait_zero_check_ctx_empty("after_worker_exit").await;

        // Wait briefly for `ExitFlag::drop` on `armd-persist` to mark `ZeroCheckContextStore` closed.
        let handle = rig.sup.executor_handle().unwrap();
        let exit_dl = Instant::now() + Duration::from_secs(2);
        while !handle.persist_worker_exited() {
            assert!(Instant::now() < exit_dl, "armd-persist did not exit after first job");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        let ep2 = rig.sup.get_observation().await.epoch_id;
        let rej = send_cmd(
            &mut ws,
            gen,
            ep2,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": true}),
        )
        .await;
        assert_eq!(rej["type"], "command_reject", "{rej}");
        assert_eq!(rej["code"], "PERSIST_FAILED", "{rej}");
        rig.wait_zero_check_ctx_empty("fail_closed_after_worker_exit").await;
        rig.assert_zero_rt_allocs("fail_closed_after_worker_exit");
        rig.shutdown().await;
    }
}
