
// ============================================================================
// 21. Plan Review Major 1 & Major 3: Dual-owner MIT recovery authority
//     revocation (ordinary & applied E-stop latch) + NEW E-stop mid-recovery
//     abort on Executor
// ============================================================================

#[test]
fn dual_owner_mit_recovery_authority_revocation_and_new_estop_abort() {
    // Run on an 8 MiB stack: the merged observation/torque state overflows the default 2 MiB test thread.
    std::thread::Builder::new()
        .name("dual-owner-mit-recovery".to_string())
        .stack_size(8 * 1024 * 1024)
        .spawn(|| {
            let rt = tokio::runtime::Builder::new_multi_thread()
                .worker_threads(2)
                .enable_all()
                .build()
                .expect("build tokio runtime");
            rt.block_on(async move {
    // Subcase C: NEW E-stop mid-recovery on Executor under an applied E-stop latch ->
    // `new_estop_since(recovery_baseline)` fires at the pre-TX gate and aborts cleanly!
    {
        let cfg = mit_config_j4();
        let rest = rest_pose_of(&cfg);
        let qual = valid_mit_qualification_j4(&cfg);

        // Hook arms on the 2nd CMD_DISABLE attempt to J1 (so release 1 already captured
        // `recovery_baseline` and paused mid-flight!), triggers `sup.trigger_e_stop()`, and
        // spins briefly until `test_requested_estop_count()` advances so `pre_tx_gate` sees
        // `owner.new_estop_since(recovery_baseline) == true` at the exact CAN TX gate!
        let fire_estop = Arc::new(AtomicBool::new(false));
        let estop_fired = Arc::new(AtomicBool::new(false));
        let j1_dis_attempts = Arc::new(AtomicUsize::new(0));
        let sup_slot: Arc<std::sync::OnceLock<Arc<ArmSupervisor>>> = Arc::new(std::sync::OnceLock::new());
        let trigger_tx_slot: Arc<std::sync::Mutex<Option<tokio::sync::mpsc::UnboundedSender<()>>>> =
            Arc::new(std::sync::Mutex::new(None));

        let fire_cb = Arc::clone(&fire_estop);
        let fired_cb = Arc::clone(&estop_fired);
        let j1_cnt_cb = Arc::clone(&j1_dis_attempts);
        let sup_hook_cb = Arc::clone(&sup_slot);
        let tx_hook_cb = Arc::clone(&trigger_tx_slot);
        let hook: Arc<dyn Fn(&CanFrame) + Send + Sync> = Arc::new(move |frame: &CanFrame| {
            if !fire_cb.load(Ordering::Acquire) {
                return;
            }
            if frame.id == 1 && frame.data == damiao::CMD_DISABLE {
                let n = j1_cnt_cb.fetch_add(1, Ordering::SeqCst) + 1;
                if n == 2 && !fired_cb.swap(true, Ordering::SeqCst) {
                    if let Some(sup) = sup_hook_cb.get() {
                        let base_cnt = sup.test_requested_estop_count();
                        if let Some(tx) = tx_hook_cb.lock().unwrap().as_ref() {
                            let _ = tx.send(());
                        }
                        let dl = Instant::now() + Duration::from_millis(100);
                        while sup.test_requested_estop_count() == base_cnt && Instant::now() < dl {
                            std::hint::spin_loop();
                        }
                    }
                }
            }
        });

        let rig = LiveRig::start_with_hook(
            OwnerKind::Executor,
            cfg,
            rest,
            OperatorAuth::disabled(),
            Some(qual),
            false,
            Some(hook),
        )
        .await;
        let _ = sup_slot.set(Arc::clone(&rig.sup));
        let (trig_tx, mut trig_rx) = tokio::sync::mpsc::unbounded_channel::<()>();
        *trigger_tx_slot.lock().unwrap() = Some(trig_tx);
        let sup_trig = Arc::clone(&rig.sup);
        let trig_task = tokio::spawn(async move {
            if trig_rx.recv().await.is_some() {
                let _ = sup_trig.trigger_e_stop().await;
            }
        });

        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "mit-new-estop", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let ep0 = rig.sup.get_observation().await.epoch_id;
        let arm_ack = ws_rpc(&mut ws, 1, gen, ep0, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(arm_ack["type"], "command_ack", "{arm_ack}");

        let dl_mit = Instant::now() + Duration::from_secs(3);
        while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT {
            assert!(Instant::now() < dl_mit);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        tokio::time::sleep(Duration::from_millis(80)).await;

        induce_j4_mit_expiry_fault(&rig, OwnerKind::Executor).await;
        let es_msg = ws_send_wait_types(&mut ws, json!({"type": "e_stop", "seq": 2}), &["epoch_sync"]).await;
        let es_ep = es_msg["epoch_id"].as_u64().unwrap();
        let dl_es = Instant::now() + Duration::from_secs(2);
        while rig.sup.get_observation().await.epoch_id < es_ep {
            assert!(Instant::now() < dl_es);
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        tokio::time::sleep(Duration::from_millis(300)).await;
        for _ in 0..5 {
            rig.bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let applied_estop_epoch = rig.sup.get_observation().await.epoch_id;

        // Pause recovery mid-flight across releases by dropping J1's first disable frame,
        // and arm `fire_estop` so the 2nd J1 disable attempt triggers a NEW E-stop right at
        // the pre-TX gate (`new_estop_since(recovery_baseline)`).
        rig.bus.with(|s| {
            s.motors[0].drop_torque_frames = 1;
        });
        fire_estop.store(true, Ordering::Release);

        let keep_fresh = Arc::new(AtomicBool::new(true));
        let kf_flag = Arc::clone(&keep_fresh);
        let kf_bus = rig.bus.clone();
        let feeder = tokio::spawn(async move {
            while kf_flag.load(Ordering::Acquire) {
                kf_bus.with(|s| {
                    for (i, m) in s.motors.iter_mut().enumerate() {
                        m.q = rest[i];
                        m.v = 0.0;
                    }
                    s.push_all_feedback();
                });
                tokio::time::sleep(Duration::from_millis(25)).await;
            }
        });

        let aborted = ws_rpc(
            &mut ws,
            2,
            gen,
            applied_estop_epoch,
            "/api/v1/safety/clear_fault",
            json!({"mit_recovery": "torque_off_all"}),
        )
        .await;
        keep_fresh.store(false, Ordering::Release);
        let _ = feeder.await;
        let _ = trig_task.await;

        assert!(
            estop_fired.load(Ordering::Acquire),
            "pre-TX gate hook must have triggered new E-stop mid-recovery"
        );
        assert_eq!(
            aborted["type"], "command_reject",
            "new E-stop mid-recovery must abort cleanly: {aborted}"
        );
        let code = aborted["code"].as_str().unwrap_or("");
        assert!(
            matches!(code, "ESTOP_ACTIVE" | "EPOCH_MISMATCH"),
            "expected ESTOP_ACTIVE or EPOCH_MISMATCH on mid-recovery E-stop abort, got {aborted}"
        );
        let obs_aborted = rig.sup.get_observation().await;
        assert!(
            matches!(obs_aborted.safety_state, SafetyState::Fault(_)),
            "new E-stop mid-recovery must abort before clearing MIT_LOST fault, got {:?}",
            obs_aborted.safety_state
        );
        assert_eq!(
            obs_aborted.gravity_comp.blocker.as_ref().map(|b| b.code.as_str()),
            Some("ESTOP_ACTIVE"),
            "new E-stop mid-recovery must latch ESTOP_ACTIVE blocker: {obs_aborted:?}"
        );
        assert!(
            obs_aborted.epoch_id > applied_estop_epoch,
            "new E-stop mid-recovery must advance epoch past {applied_estop_epoch} (got {})",
            obs_aborted.epoch_id
        );
        // J1 was NOT confirmed disabled because the 2nd disable aborted at pre_tx_gate,
        // and a subsequent clear_fault at the new EStop epoch now completes recovery!
        assert!(
            rig.bus.with(|s| s.motors[0].enabled),
            "J1 disable TX must have been aborted by pre_tx_gate new_estop_since"
        );
        for _ in 0..4 {
            rig.bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let clr_new1 = ws_rpc(
            &mut ws,
            3,
            gen,
            obs_aborted.epoch_id,
            "/api/v1/safety/clear_fault",
            json!({"mit_recovery": "torque_off_all"}),
        )
        .await;
        assert_eq!(clr_new1["code"], "ESTOP_ACTIVE", "{clr_new1}");
        for _ in 0..4 {
            rig.bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let clr_new2 = ws_rpc(
            &mut ws,
            4,
            gen,
            rig.sup.get_observation().await.epoch_id,
            "/api/v1/safety/clear_fault",
            json!({}),
        )
        .await;
        assert_eq!(clr_new2["type"], "command_ack", "{clr_new2}");
        assert_eq!(rig.sup.get_observation().await.safety_state, SafetyState::Idle);
        rig.assert_rt_clean("Executor MIT recovery mid-flight new E-stop abort");
        rig.shutdown().await;
    }

    // Subcase A1 (R1 Major 1): Mid-TX per-frame `pre_tx_gate` revocation on BOTH Legacy and Executor.
    // Revoke operator token on the 1st CMD_DISABLE frame so the 2nd CMD_DISABLE aborts at `pre_tx_gate`,
    // proving per-frame pre-TX authority gating aborts remaining CAN TX identically on both owners.
    for owner in [OwnerKind::Executor, OwnerKind::Legacy] {
        let cfg = mit_config_j4();
        let rest = rest_pose_of(&cfg);
        let qual = valid_mit_qualification_j4(&cfg);
        let auth = OperatorAuth::enforced("123456", 1800);
        let rig = LiveRig::start(
            owner,
            cfg,
            rest,
            auth.clone(),
            Some(qual),
            false,
        )
        .await;

        let tok = unlock_operator_token(&rig.base_url, "123456").await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "mit-midtx-rev", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let auth_ack = ws_send_wait_types(
            &mut ws,
            json!({"type": "auth", "seq": 2, "token": tok}),
            &["auth_ack"],
        )
        .await;
        assert_eq!(auth_ack["role"], "operator");
        let ep0 = rig.sup.get_observation().await.epoch_id;

        let arm_ack = ws_rpc(&mut ws, 1, gen, ep0, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(arm_ack["type"], "command_ack", "{owner:?}: {arm_ack}");
        let dl_mit = Instant::now() + Duration::from_secs(3);
        while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT {
            assert!(Instant::now() < dl_mit);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        tokio::time::sleep(Duration::from_millis(80)).await;

        induce_j4_mit_expiry_fault(&rig, owner).await;
        tokio::time::sleep(Duration::from_millis(300)).await;
        for _ in 0..5 {
            rig.bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let rec_epoch = rig.sup.get_observation().await.epoch_id;
        rig.clear_bus_log();

        let dis_cnt = Arc::new(AtomicUsize::new(0));
        let dis_cb = Arc::clone(&dis_cnt);
        let grant_live = auth.operator_grant(Some(&tok));
        let (rev_tx, rev_rx) = mpsc::sync_channel::<()>(1);
        let auth_task = auth.clone();
        let tok_task = tok.clone();
        let rev_jh = thread::spawn(move || {
            if rev_rx.recv().is_ok() {
                auth_task.lock(Some(&tok_task));
            }
        });
        rig.bus.with(|s| {
            s.on_disable = Some(Arc::new(move || {
                if dis_cb.fetch_add(1, Ordering::SeqCst) + 1 == 1 {
                    let _ = rev_tx.send(());
                    let dl = Instant::now() + Duration::from_millis(200);
                    while grant_live.is_valid_at(Instant::now(), true) && Instant::now() < dl {
                        std::hint::spin_loop();
                    }
                }
            }));
        });

        let rej = ws_rpc(
            &mut ws,
            2,
            gen,
            rec_epoch,
            "/api/v1/safety/clear_fault",
            json!({"mit_recovery": "torque_off_all"}),
        )
        .await;
        rig.bus.with(|s| s.on_disable = None);
        let _ = rev_jh.join();
        assert!(!grant_live.is_valid_at(Instant::now(), true));
        assert_eq!(rej["type"], "command_reject", "{owner:?}: {rej}");
        assert_eq!(rej["status"], 403, "{owner:?}: {rej}");
        assert_eq!(rej["code"], "OPERATOR_REQUIRED", "{owner:?}: {rej}");

        let (disable_count, barrier_non_j4_after_dis, first_dis_idx, cc_after_dis) = rig.bus.with(|s| {
            let dis = s.tx_log.iter().filter(|f| f.data == damiao::CMD_DISABLE).count();
            let first_dis = s.tx_log.iter().position(|f| f.data == damiao::CMD_DISABLE);
            let (bar_post, cc_post) = first_dis.map_or((0, 0), |idx| {
                let tail = &s.tx_log[idx + 1..];
                // Background L2 `enforce_unverified_mode_readback_parts` only probes unverified J4 (MIT),
                // whereas recovery barrier probes disabled axes starting from J1 (`data[0] == 1`).
                let bar = tail
                    .iter()
                    .filter(|f| {
                        f.id == 0x7FF
                            && f.data[0] != 4
                            && f.data[2] == damiao::REG_READ
                            && f.data[3] == damiao::RID_CTRL_MODE
                    })
                    .count();
                let cc = tail
                    .iter()
                    .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                    .count();
                (bar, cc)
            });
            (dis, bar_post, first_dis, cc_post)
        });
        assert!(first_dis_idx.is_some(), "{owner:?}: expected 1st CMD_DISABLE before revocation");
        assert!(
            disable_count < 7,
            "{owner:?}: mid-TX pre_tx_gate revocation must abort remaining CMD_DISABLE frames (got {disable_count})"
        );
        assert_eq!(
            barrier_non_j4_after_dis, 0,
            "{owner:?}: zero post-disable REG_READ(RID_CTRL_MODE) recovery barrier frames allowed after revocation"
        );
        assert_eq!(
            cc_after_dis, 0,
            "{owner:?}: zero post-disable 0xCC frames allowed after revocation"
        );

        let obs_after = rig.sup.get_observation().await;
        assert!(
            matches!(obs_after.safety_state, SafetyState::Fault(_)),
            "{owner:?}: safety fault must stay latched after mid-TX revocation, got {:?}",
            obs_after.safety_state
        );

        // Re-unlock operator and verify subsequent clear_fault completes cleanly to Idle.
        let tok2 = unlock_operator_token(&rig.base_url, "123456").await;
        let auth_ack2 = ws_send_wait_types(
            &mut ws,
            json!({"type": "auth", "seq": 3, "token": tok2}),
            &["auth_ack"],
        )
        .await;
        assert_eq!(auth_ack2["role"], "operator");
        for _ in 0..4 {
            rig.bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let clr_ok = ws_rpc(
            &mut ws,
            3,
            gen,
            rig.sup.get_observation().await.epoch_id,
            "/api/v1/safety/clear_fault",
            json!({"mit_recovery": "torque_off_all"}),
        )
        .await;
        assert_eq!(clr_ok["type"], "command_ack", "{owner:?}: {clr_ok}");
        assert_eq!(rig.sup.get_observation().await.safety_state, SafetyState::Idle);
        rig.assert_rt_clean(&format!("MIT recovery mid-TX revocation ({owner:?})"));
        rig.shutdown().await;
    }

    // Subcase A2 (ordinary completion branch) & Subcase B (applied E-stop latch branch):
    // Post-confirmation revocation AFTER the 7th post-barrier `0xCC` frame passes `pre_tx_gate`
    // (before final logical clear) across BOTH OwnerKind::Executor and OwnerKind::Legacy.
    for applied_estop in [false, true] {
        for owner in [OwnerKind::Executor, OwnerKind::Legacy] {
            let cfg = mit_config_j4();
            let rest = rest_pose_of(&cfg);
            let qual = valid_mit_qualification_j4(&cfg);
            let auth = OperatorAuth::enforced("123456", 1800);

            let watch_post_confirm = Arc::new(AtomicBool::new(false));
            let arm_revoke_after_tx = Arc::new(AtomicBool::new(false));
            let barrier_cnt = Arc::new(AtomicUsize::new(0));
            let cc_cnt = Arc::new(AtomicUsize::new(0));
            let watch_cb = Arc::clone(&watch_post_confirm);
            let arm_cb = Arc::clone(&arm_revoke_after_tx);
            let bar_cb = Arc::clone(&barrier_cnt);
            let cc_cb = Arc::clone(&cc_cnt);
            let hook: Arc<dyn Fn(&CanFrame) + Send + Sync> = Arc::new(move |frame: &CanFrame| {
                if !watch_cb.load(Ordering::Acquire) {
                    return;
                }
                if frame.id == 0x7FF
                    && frame.data[2] == damiao::REG_READ
                    && frame.data[3] == damiao::RID_CTRL_MODE
                {
                    bar_cb.fetch_add(1, Ordering::SeqCst);
                } else if bar_cb.load(Ordering::SeqCst) >= 7
                    && frame.id == 0x7FF
                    && frame.data[2] == 0xCC
                    && cc_cb.fetch_add(1, Ordering::SeqCst) + 1 == 14
                {
                    arm_cb.store(true, Ordering::SeqCst);
                }
            });

            let rig = LiveRig::start_with_hook(
                owner,
                cfg,
                rest,
                auth.clone(),
                Some(qual),
                false,
                Some(hook),
            )
            .await;

            let tok = unlock_operator_token(&rig.base_url, "123456").await;
            let mut ws = ws_connect(&rig.ws_url).await;
            let granted = ws_send_wait_types(
                &mut ws,
                json!({"type": "acquire_lease", "client_id": "mit-auth-rev", "seq": 1}),
                &["lease_granted"],
            )
            .await;
            let gen = granted["generation"].as_u64().unwrap();
            let auth_ack = ws_send_wait_types(
                &mut ws,
                json!({"type": "auth", "seq": 2, "token": tok}),
                &["auth_ack"],
            )
            .await;
            assert_eq!(auth_ack["role"], "operator");
            let ep0 = rig.sup.get_observation().await.epoch_id;

            let arm_ack = ws_rpc(&mut ws, 1, gen, ep0, "/api/v1/torque", json!({"enable": true})).await;
            assert_eq!(arm_ack["type"], "command_ack", "{owner:?}: {arm_ack}");
            let dl_mit = Instant::now() + Duration::from_secs(3);
            while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT {
                assert!(Instant::now() < dl_mit);
                tokio::time::sleep(Duration::from_millis(15)).await;
            }
            tokio::time::sleep(Duration::from_millis(80)).await;

            induce_j4_mit_expiry_fault(&rig, owner).await;
            if applied_estop {
                let es_msg = ws_send_wait_types(&mut ws, json!({"type": "e_stop", "seq": 3}), &["epoch_sync"]).await;
                let es_ep = es_msg["epoch_id"].as_u64().unwrap();
                let dl_es = Instant::now() + Duration::from_secs(2);
                while rig.sup.get_observation().await.epoch_id < es_ep {
                    assert!(Instant::now() < dl_es);
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            }
            // Wait past MIT quiet period and feed fresh rest-pose feedback.
            tokio::time::sleep(Duration::from_millis(300)).await;
            for _ in 0..5 {
                rig.bus.with(|s| s.push_all_feedback());
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            let obs_pre_rec = rig.sup.get_observation().await;
            let rec_epoch = obs_pre_rec.epoch_id;

            // Revoke operator token strictly AFTER the 7th post-barrier `0xCC` frame passes
            // `pre_tx_gate` (all 7 motors disabled and confirmed, BEFORE final logical clear).
            let grant_live = auth.operator_grant(Some(&tok));
            let (rev_tx, rev_rx) = mpsc::sync_channel::<()>(1);
            let auth_task = auth.clone();
            let tok_task = tok.clone();
            let rev_jh = thread::spawn(move || {
                if rev_rx.recv().is_ok() {
                    auth_task.lock(Some(&tok_task));
                }
            });
            let arm_tx_cb = Arc::clone(&arm_revoke_after_tx);
            let grant_tx_cb = grant_live;
            let prev_on_tx = rig.bus.with(|s| s.on_tx.take());
            rig.bus.with(|s| {
                s.on_tx = Some(Arc::new(move || {
                    if let Some(ref prev) = prev_on_tx {
                        prev();
                    }
                    if arm_tx_cb.swap(false, Ordering::SeqCst) {
                        let _ = rev_tx.send(());
                        let dl = Instant::now() + Duration::from_millis(200);
                        while grant_tx_cb.is_valid_at(Instant::now(), true) && Instant::now() < dl {
                            std::hint::spin_loop();
                        }
                    }
                }));
            });
            watch_post_confirm.store(true, Ordering::Release);

            let rej = ws_rpc(
                &mut ws,
                2,
                gen,
                rec_epoch,
                "/api/v1/safety/clear_fault",
                json!({"mit_recovery": "torque_off_all"}),
            )
            .await;
            watch_post_confirm.store(false, Ordering::Release);
            let _ = rev_jh.join();
            assert!(
                !grant_live.is_valid_at(Instant::now(), true),
                "{owner:?} applied_estop={applied_estop}: operator grant must have been revoked on 7th post-barrier 0xCC (motor_errors={:?})",
                obs_pre_rec.motor_errors
            );
            assert_eq!(
                rej["type"], "command_reject",
                "{owner:?} applied_estop={applied_estop}: revoked operator before commit must reject: {rej}"
            );
            assert_eq!(rej["status"], 403, "{owner:?}: {rej}");
            assert_eq!(rej["code"], "OPERATOR_REQUIRED", "{owner:?}: {rej}");

            // (i) Physical disable sync MUST be preserved!
            let obs_after_rev = rig.sup.get_observation().await;
            assert!(
                !obs_after_rev.is_torqued,
                "{owner:?} applied_estop={applied_estop}: physical disable sync must set !is_torqued"
            );
            if owner == OwnerKind::Legacy {
                assert!(
                    !rig.sup.inner().read().await.is_torqued,
                    "Legacy inner.is_torqued must be false after physical disable"
                );
            }
            assert!(
                rig.bus.with(|s| s.motors.iter().all(|m| !m.enabled)),
                "{owner:?} applied_estop={applied_estop}: all motors must be disabled on bus"
            );

            // (ii) Logical fault / E-stop latch MUST remain latched!
            if applied_estop {
                assert!(
                    matches!(obs_after_rev.safety_state, SafetyState::EStop | SafetyState::Fault(_)),
                    "{owner:?}: EStop/fault latch must stay latched on operator revocation, got {:?}",
                    obs_after_rev.safety_state
                );
                assert_eq!(
                    obs_after_rev.gravity_comp.blocker.as_ref().map(|b| b.code.as_str()),
                    Some("ESTOP_ACTIVE"),
                    "{owner:?}: applied E-stop latch must remain active on operator revocation: {obs_after_rev:?}"
                );
            } else {
                assert!(
                    matches!(obs_after_rev.safety_state, SafetyState::Fault(_)),
                    "{owner:?}: safety fault must remain latched on operator revocation, got {:?}",
                    obs_after_rev.safety_state
                );
            }

            // Re-unlock operator and verify subsequent clear_fault recovers cleanly to Idle.
            let tok2 = unlock_operator_token(&rig.base_url, "123456").await;
            let auth_ack2 = ws_send_wait_types(
                &mut ws,
                json!({"type": "auth", "seq": 4, "token": tok2}),
                &["auth_ack"],
            )
            .await;
            assert_eq!(auth_ack2["role"], "operator");
            for _ in 0..4 {
                rig.bus.with(|s| s.push_all_feedback());
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            let clr1 = ws_rpc(
                &mut ws,
                3,
                gen,
                rig.sup.get_observation().await.epoch_id,
                "/api/v1/safety/clear_fault",
                json!({"mit_recovery": "torque_off_all"}),
            )
            .await;
            if applied_estop {
                let settle_ep = if owner == OwnerKind::Legacy {
                    assert_eq!(clr1["type"], "command_ack", "{owner:?}: {clr1}");
                    assert_eq!(clr1["safety_state"], "EStop", "{owner:?}: {clr1}");
                    clr1["epoch_id"].as_u64().unwrap()
                } else {
                    assert_eq!(clr1["code"], "ESTOP_ACTIVE", "{owner:?}: {clr1}");
                    0
                };
                let dl_settle = Instant::now() + Duration::from_secs(2);
                let obs_settled = loop {
                    let o = rig.sup.get_observation().await;
                    if o.safety_state == SafetyState::EStop && o.epoch_id >= settle_ep {
                        break o;
                    }
                    assert!(
                        Instant::now() < dl_settle,
                        "{owner:?}: first clear must settle into EStop, got {o:?}"
                    );
                    tokio::time::sleep(Duration::from_millis(10)).await;
                };
                for _ in 0..4 {
                    rig.bus.with(|s| s.push_all_feedback());
                    tokio::time::sleep(Duration::from_millis(20)).await;
                }
                let clr2 = ws_rpc(
                    &mut ws,
                    4,
                    gen,
                    obs_settled.epoch_id,
                    "/api/v1/safety/clear_fault",
                    json!({}),
                )
                .await;
                assert_eq!(clr2["type"], "command_ack", "{owner:?}: {clr2}");
            } else {
                assert_eq!(clr1["type"], "command_ack", "{owner:?}: {clr1}");
            }
            assert_eq!(rig.sup.get_observation().await.safety_state, SafetyState::Idle);
            rig.assert_rt_clean(&format!("MIT recovery operator revocation ({owner:?}, estop={applied_estop})"));
            rig.shutdown().await;
        }
    }

    // R2 Major 1: A driver implementing only legacy `mit_expiry_recover()` without
    // overriding `mit_expiry_recover_with_gate()` MUST fail closed (never fall back
    // to ungated recovery).
    {
        struct LegacyOnlyMitRecoverDriver {
            legacy_called: Arc<AtomicBool>,
        }
        impl ArmDriver for LegacyOnlyMitRecoverDriver {
            fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
                Ok(Vec::new())
            }
            fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
                Ok(())
            }
            fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> {
                Ok(())
            }
            armd::ext_accessors!(mit);
        }
        impl armd::driver::MitExt for LegacyOnlyMitRecoverDriver {
            fn mit_expiry_recover(&mut self) -> Result<(), String> {
                self.legacy_called.store(true, Ordering::SeqCst);
                Ok(())
            }
        }
        let legacy_called = Arc::new(AtomicBool::new(false));
        let mut drv = LegacyOnlyMitRecoverDriver {
            legacy_called: Arc::clone(&legacy_called),
        };
        let mut gate = || Ok(());
        let res = drv.mit_expiry_recover_with_gate(&mut gate);
        assert!(
            res.is_err(),
            "mit_expiry_recover_with_gate default must fail closed when not overridden, got {res:?}"
        );
        assert!(
            !legacy_called.load(Ordering::SeqCst),
            "default mit_expiry_recover_with_gate must NOT call ungated mit_expiry_recover()"
        );
    }
            });
        })
        .expect("spawn test thread")
        .join()
        .expect("test thread panicked");
}

// ============================================================================
// 22. Plan Review Major 2: Combined RX + TX budget exhaustion across
//     Step 2 `read_joint_states()` + `commissioning_drain_rx_step` + `mit_expiry_recover_budgeted`
// ============================================================================

#[test]
fn mit_expiry_recover_combined_rx_and_tx_budget_exhaustion() {
    let cfg = ArmConfig::rebot_dm();
    let rest = rest_pose_of(&cfg);
    let limits = b601_limits();
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.poll_feeds_watchdog = false;
        s.immediate_replies = true;
        s.tx_step = Duration::from_micros(50);
        for (i, m) in s.motors.iter_mut().enumerate() {
            m.q = rest[i];
            m.v = 0.0;
            m.enabled = !matches!(i, 2..=4);
            if matches!(i, 2..=4) {
                // 3 faulted motors -> 3 ClearFault + 7 Disable = 10 TX frames > max_frames(4)
                m.state_override = Some(0xD);
            }
        }
        s.push_all_feedback();
    });

    let mut drv = build_standalone_mit_recovery_driver(bus.clone(), &rest);
    let mut invalid_tb = TxBudget::default();
    // 3 faulted motors + 4 energized (3 arm + J7) requires max_frames >= 5; verify admission refusal at 4.
    invalid_tb.max_frames = 4;
    drv.set_tx_budget(invalid_tb);

    let started_at = clock.now();
    for rel in 1..=3 {
        clock.advance(Duration::from_millis(25));
        drv.begin_control_release(rel);
        bus.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
    }
    {
        let dl_refuse = clock.now() + Duration::from_millis(500);
        let mut gate_refuse = || Ok(());
        let refused = drv.mit_expiry_recover_budgeted(dl_refuse, started_at, &mut gate_refuse);
        assert!(
            matches!(
                refused,
                Err(ArmDriverError::WatchdogBudgetInsufficient {
                    max_frames: 4,
                    required: 5
                })
            ),
            "expected WatchdogBudgetInsufficient(4 < 5) at MIT recovery admission, got {refused:?}"
        );
    }
    // Use the exact minimum valid cap (`max_frames = 5` for 4 energized axes + 1):
    // 3 ClearFault + 7 MitRecoveryDisable + 7 Barrier(0x33) + 7 Refresh(0xCC) = 24 TX frames
    // (> max_frames=5), proving EVERY TX frame respects the hard TxBudget.max_frames = 5 ceiling.
    let mut tight_tb = TxBudget::default();
    tight_tb.max_frames = 5;
    drv.set_tx_budget(tight_tb);

    // Release 4: Step 2 `read_joint_states` consumes 30 RX frames, `commissioning_drain_rx_step`
    // consumes 20 RX frames (50 total, 14 remaining), then 30 more RX frames are queued so
    // `mit_expiry_recover_budgeted` exhausts the shared 64-frame RX_FRAME_BUDGET cleanly!
    clock.advance(Duration::from_millis(25));
    bus.clear_log();
    drv.begin_control_release(4);
    let dl4 = clock.now() + Duration::from_millis(500);
    drv.set_tx_release_deadline(Some(dl4));
    bus.with(|s| {
        s.rx.clear();
        for k in 0..30 {
            s.push_feedback(k % 7);
        }
    });
    drv.read_joint_states().unwrap();
    bus.with(|s| {
        for k in 0..20 {
            s.push_feedback(k % 7);
        }
    });
    let (drained_mid, is_empty_mid) = drv.commissioning_drain_rx_step(64, dl4).unwrap();
    assert_eq!(drained_mid, 20);
    assert!(is_empty_mid);

    bus.with(|s| {
        for k in 0..30 {
            s.push_feedback(k % 7);
        }
    });
    let mut gate = || Ok(());
    let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
    drv.set_tx_release_deadline(None);
    assert!(!r4, "release 4 must pause on shared 64-frame RX budget exhaustion");
    let rx_rem4 = bus.with(|s| s.rx.len());
    let total_rx4 = 30 + 20 + (30 - rx_rem4);
    assert!(
        total_rx4 <= usize::from(armd::rt_core::ops::RX_FRAME_BUDGET),
        "release 4 RX frames ({total_rx4}) exceeded RX_FRAME_BUDGET"
    );
    assert_eq!(rx_rem4, 16, "expected 14 recovery RX frames consumed (16 left)");
    let tx_rel4 = bus.with(|s| s.tx_log.len());
    assert!(tx_rel4 <= 5, "release 4 TX ({tx_rel4}) exceeded TxBudget.max_frames=5");

    // Releases 5..=25: Step 2 drains remaining 16 frames, then recovery advances under
    // `TxBudget { max_frames: 5 }` across multiple releases with EVERY TX frame counted.
    let mut finished = false;
    let mut paused_on_tx_budget = false;
    for rel in 5..=25 {
        clock.advance(Duration::from_millis(10));
        let tx_before = bus.with(|s| s.tx_log.len());
        drv.begin_control_release(rel);
        let dl = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl));
        drv.read_joint_states().unwrap();
        let step = drv.mit_expiry_recover_budgeted(dl, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        let total_tx_this_rel = bus.with(|s| s.tx_log[tx_before..].len());
        assert!(
            total_tx_this_rel <= 5,
            "release {rel} sent {total_tx_this_rel} TX frames, exceeding TxBudget.max_frames=5"
        );
        if !step && total_tx_this_rel == 5 {
            paused_on_tx_budget = true;
        }
        if step {
            finished = true;
            break;
        }
    }
    assert!(
        paused_on_tx_budget,
        "expected recovery to pause at least once after hitting TxBudget.max_frames=5"
    );
    assert!(finished, "recovery must finish across subsequent TX-budgeted releases");

    let (clear_count, disable_count, all_disabled_clean) = bus.with(|s| {
        let clr = s.tx_log.iter().filter(|f| f.data == damiao::CMD_CLEAR_FAULTS).count();
        let dis = s.tx_log.iter().filter(|f| f.data == damiao::CMD_DISABLE).count();
        let ok = s.motors.iter().all(|m| !m.enabled && m.state_override.is_none());
        (clr, dis, ok)
    });
    assert_eq!(
        clear_count, 3,
        "ClearFault must be sent exactly once per faulted motor (3) across TX-budget pauses, got {clear_count}"
    );
    assert_eq!(
        disable_count, 7,
        "CMD_DISABLE must be sent once per motor (7) across TX-budget pauses, got {disable_count}"
    );
    assert!(all_disabled_clean, "all 7 motors must end disabled with no fault state");
}

// ============================================================================
// 23. Major 6 Executor half: Sync-MIT-only driver on OWNER_EXECUTOR fails
//     closed with 422 UNSUPPORTED, advertises gravity_comp unsupported,
//     issues 0 `set_joint_modes` calls, and keeps 0 RT allocs/locks.
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_sync_mit_only_driver_fails_closed_unsupported() {
    let mode_history = Arc::new(Mutex::new(Vec::new()));
    let drv = SyncMitSimLikeDriver {
        pose: RAISED_POSE,
        enabled: false,
        modes: vec![JointMode::Position; 7],
        mode_history: mode_history.clone(),
        fail_next_switch: Arc::new(AtomicBool::new(false)),
    };
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;

    let mut ecfg = ExecutorConfig::for_tests(PERIOD_50HZ);
    ecfg.alloc_timing = true;
    ecfg.panic_policy = PanicPolicy::StopExecutor;
    let exec = sup.start_executor(ecfg).await.unwrap();
    armd::driver::rt_contract::testing::arm_executor(&exec).await;
    let allocs_at_ready = exec.stats().total_allocs();
    let dl = Instant::now() + Duration::from_secs(2);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < dl);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    assert!(
        !sup.get_observation().await.gravity_comp.supported,
        "Executor obs.gravity_comp.supported must be false for sync-MIT-only driver"
    );
    assert!(
        !sup.get_schema().await.capabilities.gravity_comp,
        "Executor schema.capabilities.gravity_comp must be false for sync-MIT-only driver"
    );
    assert!(
        !sup.published_config().await.unwrap().gravity_comp_supported,
        "Executor published_config.gravity_comp_supported must be false for sync-MIT-only driver"
    );

    let stamp = capture_config_admission(&sup, 0, 0, None);
    let err = gravity_comp_command_with_auth(
        &sup,
        stamp,
        None,
        OperatorRequirement::Required(OperatorGrant::unenforced()),
        ClientId(0),
        true,
        Some(0.5),
        None,
    )
    .await
    .expect_err("sync-MIT-only driver on Executor must fail closed with 422 UNSUPPORTED");
    match err {
        armd::ArmError::Rejected { status, code, .. } => {
            assert_eq!(status, 422, "expected 422, got {status}/{code}");
            assert_eq!(code, "UNSUPPORTED", "expected UNSUPPORTED, got {code}");
        }
        other => panic!("expected 422 UNSUPPORTED, got {other:?}"),
    }
    assert!(
        mode_history.lock().unwrap().is_empty(),
        "0 set_joint_modes calls allowed on Executor for sync-MIT-only driver"
    );
    assert_eq!(exec.stats().total_allocs().delta_since(allocs_at_ready), AllocCounts::ZERO);
    assert_eq!(sup.inner().control_thread_attempts(), 0);
    tokio::task::spawn_blocking(move || exec.stop_and_join()).await.unwrap();
}
