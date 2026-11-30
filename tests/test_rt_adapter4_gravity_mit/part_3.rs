
// ============================================================================
// 11. Major 11: Executor Park from holding_after_clear MIT qualification gate
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_park_after_clear_mit_qualification_gate() {
    // 11a. Qualified MIT profile: arm -> e_stop -> clear_fault (enters holding_after_clear) ->
    //      WS /api/v1/motion/unload must run run_mit_qualification_for_enable_executor, pass
    //      enable_prepare_rt_precheck, and receive command_ack!
    {
        let cfg = mit_config_j4();
        let qual = valid_mit_qualification_j4(&cfg);
        let rig = LiveRig::start(
            OwnerKind::Executor,
            cfg,
            RAISED_POSE,
            OperatorAuth::disabled(),
            Some(qual),
            false,
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "park-mit-ok", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        // Arm (stays in POS_VEL before MIT activates), then E-stop while torqued -> clear_fault
        // enters Idle + is_torqued + holding_after_clear!
        let arm_ack = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(arm_ack["type"], "command_ack", "{arm_ack}");

        // E-stop while torqued, then clear_fault -> Idle + is_torqued + holding_after_clear
        let _es = ws_send_wait_types(&mut ws, json!({"type": "e_stop", "seq": 2}), &["epoch_sync"]).await;
        let dl_es = Instant::now() + Duration::from_secs(2);
        let es_epoch = loop {
            let obs = rig.sup.get_observation().await;
            if obs.safety_state == SafetyState::EStop {
                break obs.epoch_id;
            }
            assert!(Instant::now() < dl_es);
            tokio::time::sleep(Duration::from_millis(10)).await;
        };
        let clr = ws_rpc(&mut ws, 2, gen, es_epoch, "/api/v1/safety/clear_fault", json!({})).await;
        assert_eq!(clr["type"], "command_ack", "{clr}");

        let dl_hold = Instant::now() + Duration::from_secs(2);
        let clear_epoch = loop {
            let snap = rig.sup.hub().latest().expect("snap");
            if snap.rt.holding_after_clear && snap.obs.safety_state == SafetyState::Idle {
                break snap.obs.epoch_id;
            }
            assert!(Instant::now() < dl_hold, "never entered holding_after_clear");
            tokio::time::sleep(Duration::from_millis(15)).await;
        };
        // Allow energized stationarity evidence to settle after clear_fault.
        tokio::time::sleep(Duration::from_millis(160)).await;

        // WS /api/v1/motion/unload from holding_after_clear MUST pass MIT qualification & ack!
        let unload_ack = ws_rpc(&mut ws, 3, gen, clear_epoch, "/api/v1/motion/unload", json!({})).await;
        if unload_ack["type"] != "command_ack" {
            let dbg_obs = rig.sup.get_observation().await;
            let dbg_modes: Vec<u32> = rig.bus.with(|s| s.motors.iter().map(|m| m.ctrl_mode()).collect());
            let dbg_cmds: Vec<usize> = rig.bus.with(|s| s.motors.iter().map(|m| m.commands).collect());
            let dbg_en: Vec<bool> = rig.bus.with(|s| s.motors.iter().map(|m| m.enabled).collect());
            panic!(
                "qualified MIT Executor Park from holding_after_clear failed: {unload_ack}\nobs.is_torqued={} obs.safety={:?} obs.vel={:?} modes={dbg_modes:?} cmds={dbg_cmds:?} en={dbg_en:?}",
                dbg_obs.is_torqued, dbg_obs.safety_state, dbg_obs.velocities
            );
        }
        rig.assert_rt_clean("Executor Park holding_after_clear qualified MIT");
        rig.shutdown().await;
    }

    // 11b. Unqualified MIT profile (stale/mismatched TIMEOUT on motor after clear):
    //      WS /api/v1/motion/unload from holding_after_clear MUST fail closed with MIT_UNQUALIFIED!
    {
        let cfg = mit_config_j4();
        let qual = valid_mit_qualification_j4(&cfg);
        let rig = LiveRig::start(
            OwnerKind::Executor,
            cfg,
            RAISED_POSE,
            OperatorAuth::disabled(),
            Some(qual),
            false,
        )
        .await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "park-mit-bad", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let epoch = rig.sup.get_observation().await.epoch_id;

        let arm_ack = ws_rpc(&mut ws, 1, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(arm_ack["type"], "command_ack", "{arm_ack}");

        let _es = ws_send_wait_types(&mut ws, json!({"type": "e_stop", "seq": 2}), &["epoch_sync"]).await;
        let dl_es = Instant::now() + Duration::from_secs(2);
        let es_epoch = loop {
            let obs = rig.sup.get_observation().await;
            if obs.safety_state == SafetyState::EStop {
                break obs.epoch_id;
            }
            assert!(Instant::now() < dl_es);
            tokio::time::sleep(Duration::from_millis(10)).await;
        };
        let clr = ws_rpc(&mut ws, 2, gen, es_epoch, "/api/v1/safety/clear_fault", json!({})).await;
        assert_eq!(clr["type"], "command_ack", "{clr}");

        let dl_hold = Instant::now() + Duration::from_secs(2);
        let clear_epoch = loop {
            let snap = rig.sup.hub().latest().expect("snap");
            if snap.rt.holding_after_clear && snap.obs.safety_state == SafetyState::Idle {
                break snap.obs.epoch_id;
            }
            assert!(Instant::now() < dl_hold);
            tokio::time::sleep(Duration::from_millis(15)).await;
        };
        tokio::time::sleep(Duration::from_millis(160)).await;

        // Tamper J4 TIMEOUT register to 0 so qualification gate rejects Park rearm fail-closed!
        rig.bus.with(|s| {
            s.motors[3].set_reg_u32(damiao::RID_TIMEOUT, 0);
        });
        let unload_rej = ws_rpc(&mut ws, 3, gen, clear_epoch, "/api/v1/motion/unload", json!({})).await;
        assert_eq!(
            unload_rej["type"], "command_reject",
            "unqualified MIT Executor Park from holding_after_clear must reject: {unload_rej}"
        );
        let msg = unload_rej["message"].as_str().unwrap_or("");
        assert!(
            msg.contains("MIT_UNQUALIFIED") || msg.contains("TIMEOUT"),
            "expected MIT_UNQUALIFIED refusal, got {unload_rej}"
        );
        rig.assert_rt_clean("Executor Park holding_after_clear unqualified MIT");
        rig.shutdown().await;
    }
}

// ============================================================================
// 12. Major 4 regression: PositionLead, park ramp-out (keepout_only), and
//     fallback with keepout boxes + >256 workspace constraint slots must execute
//     AND do zero heap allocations/deallocations on armd-control.
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_tracking_keepout_and_large_workspace_zero_alloc() {
    let mut cfg = ArmConfig::rebot_dm();
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    jt.joints[0].strategy = TrackingStrategy::PositionLead;
    jt.joints[0].lag_s = 0.08;
    jt.joints[0].max_lead_rad = 0.03;
    cfg.joint_tracking = Some(jt);

    // Configure > 256 workspace constraint slots (30 end points + 2 keepout boxes =>
    // (1 + 30 + link_capsules) * (7 + 2) >= 279 > MAX_STACK_WORKSPACE_SLOTS = 256)
    // AND keepout boxes well outside the arm's working envelope so normal motion passes.
    let ws = cfg.workspace.as_mut().expect("rebot_dm has workspace");
    ws.floor_z_m = -1.0;
    ws.box_min_m = [-1.5, -1.5, -1.0];
    ws.box_max_m = [1.5, 1.5, 1.5];
    ws.max_reach_m = Some(2.0);
    ws.check_points_end_m = (0..30)
        .map(|i| [0.0001 * i as f32, 0.0, 0.0])
        .collect();
    ws.keepout_boxes = vec![
        KeepoutBox {
            name: "far_obstacle_a".into(),
            min_m: [0.80, 0.80, 0.80],
            max_m: [0.95, 0.95, 0.95],
        },
        KeepoutBox {
            name: "far_obstacle_b".into(),
            min_m: [-0.95, 0.80, 0.80],
            max_m: [-0.80, 0.95, 0.95],
        },
    ];
    // Confirm total_slots > 256 so SlotBuf::Heap path is guaranteed active.
    let eval = armd::chain::WorkspaceEvaluator::new_with_tcp(
        &cfg.arm_model,
        ws,
        &cfg.camera_mount,
        cfg.tcp_offset,
    );
    assert!(
        eval.total_slots > armd::kinematics::MAX_STACK_WORKSPACE_SLOTS,
        "test workspace must exceed 256 slots, got {}",
        eval.total_slots
    );

    let rig = LiveRig::start(
        OwnerKind::Executor,
        cfg,
        RAISED_POSE,
        OperatorAuth::disabled(),
        None,
        true,
    )
    .await;
    let mut ws_sock = ws_connect(&rig.ws_url).await;
    let granted = ws_send_wait_types(
        &mut ws_sock,
        json!({"type": "acquire_lease", "client_id": "trk-large-ws", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = granted["generation"].as_u64().unwrap();
    let epoch = rig.sup.get_observation().await.epoch_id;

    // 1) PositionLead normal motion (>256 slots): exercises compute_position_lead_output_inline.
    let mut target = RAISED_POSE.to_vec();
    target[0] = RAISED_POSE[0] + 0.12;
    let ack1 = ws_rpc(
        &mut ws_sock,
        1,
        gen,
        epoch,
        "/api/v1/motion/jog",
        json!({"target_positions": target, "duration_secs": 0.60, "speed_scale": 1.0}),
    )
    .await;
    assert_eq!(ack1["type"], "command_ack", "{ack1}");
    let dl_move = Instant::now() + Duration::from_secs(1);
    while rig.sup.get_observation().await.commanded_positions[0] <= RAISED_POSE[0] + 0.01 {
        assert!(Instant::now() < dl_move, "PositionLead jog never advanced J1");
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    rig.assert_rt_clean("PositionLead with >256 workspace slots");

    // 2) Park mid-motion while residual lead is active: exercises compute_lead_ramp_out_inline
    //    with keepout_only = true (no ws.keepout_only() clone + >256 slots)!
    let obs_pre_park = rig.sup.get_observation().await;
    let park_ack = ws_rpc(&mut ws_sock, 2, gen, obs_pre_park.epoch_id, "/api/v1/motion/unload", json!({})).await;
    assert_eq!(
        park_ack["type"],
        "command_ack",
        "pre_park={:?}/ep={} post_park={:?}/ep={} reply={park_ack}",
        obs_pre_park.safety_state,
        obs_pre_park.epoch_id,
        rig.sup.get_observation().await.safety_state,
        rig.sup.get_observation().await.epoch_id,
    );
    tokio::time::sleep(Duration::from_millis(200)).await;
    rig.assert_rt_clean("PositionLead + park ramp-out with keepout boxes and >256 workspace slots");
    rig.shutdown().await;

    // 3) Rejection fallback path with keepout boxes + >256 workspace slots:
    //    tight J1 upper limit + fast lead triggers fallback_workspace_check_inline under Executor.
    let mut cfg_fb = ArmConfig::rebot_dm();
    let mut jt_fb = JointTrackingConfig::rebot_dm();
    jt_fb.enabled = true;
    jt_fb.joints[0].strategy = TrackingStrategy::PositionLead;
    jt_fb.joints[0].lag_s = 0.08;
    jt_fb.joints[0].max_lead_rad = 0.03;
    cfg_fb.joint_tracking = Some(jt_fb);
    cfg_fb.limits[0].max_position = RAISED_POSE[0] + 0.025;
    let ws_fb = cfg_fb.workspace.as_mut().expect("rebot_dm has workspace");
    ws_fb.floor_z_m = -1.0;
    ws_fb.check_points_end_m = (0..30).map(|i| [0.0001 * i as f32, 0.0, 0.0]).collect();
    ws_fb.keepout_boxes = vec![KeepoutBox { name: "far_obstacle_fb".into(), min_m: [0.80, 0.80, 0.80], max_m: [0.95, 0.95, 0.95] }];
    let eval_fb = armd::chain::WorkspaceEvaluator::new_with_tcp(&cfg_fb.arm_model, ws_fb, &cfg_fb.camera_mount, cfg_fb.tcp_offset);
    assert!(eval_fb.total_slots > armd::kinematics::MAX_STACK_WORKSPACE_SLOTS, "fallback workspace must exceed 256 slots, got {}", eval_fb.total_slots);

    let rig_fb = LiveRig::start(OwnerKind::Executor, cfg_fb, RAISED_POSE, OperatorAuth::disabled(), None, true).await;
    let mut ws_fb_sock = ws_connect(&rig_fb.ws_url).await;
    let granted_fb = ws_send_wait_types(&mut ws_fb_sock, json!({"type": "acquire_lease", "client_id": "trk-large-fb", "seq": 1}), &["lease_granted"]).await;
    let gen_fb = granted_fb["generation"].as_u64().unwrap();
    let ep_fb = rig_fb.sup.get_observation().await.epoch_id;
    let mut target_fb = RAISED_POSE.to_vec();
    target_fb[0] = RAISED_POSE[0] + 0.024;
    rig_fb.clear_bus_log();
    let ack_fb = ws_rpc(
        &mut ws_fb_sock,
        1,
        gen_fb,
        ep_fb,
        "/api/v1/motion/jog",
        json!({"target_positions": target_fb, "duration_secs": 0.25, "speed_scale": 1.0}),
    )
    .await;
    assert_eq!(ack_fb["type"], "command_ack", "{ack_fb}");
    let dl_fb = Instant::now() + Duration::from_secs(2);
    let obs_fb = loop {
        let obs = rig_fb.sup.get_observation().await;
        if matches!(obs.safety_state, SafetyState::Fault(_)) {
            break obs;
        }
        assert!(Instant::now() < dl_fb, "tracking rejection fallback did not execute: {obs:?}");
        tokio::time::sleep(Duration::from_millis(15)).await;
    };
    // Explicitly assert TrackingReject + fallback braking executed (Minor 2 — not just zero allocs!).
    assert!(
        obs_fb.fault.as_ref().is_some_and(|f| {
            (f.code == FaultCode::JointLimit
                && f.message.as_str().contains("Joint tracking output rejected"))
                || (f.code == FaultCode::ServoNoBrake
                    && f.message.as_str().contains("Joint tracking fallback cannot brake"))
        }),
        "TrackingReject + fallback braking must record fault message, got {:?}",
        obs_fb.fault
    );
    assert!(
        obs_fb.commanded_positions[0] <= RAISED_POSE[0] + 0.025 + 1e-4,
        "fallback braking must clamp/hold J1 within limit (got {})",
        obs_fb.commanded_positions[0]
    );
    let ctrl_frames = rig_fb.bus.with(|s| {
        s.tx_log
            .iter()
            .filter(|f| (0x101..=0x106).contains(&f.id))
            .count()
    });
    assert!(
        ctrl_frames > 0,
        "fallback braking must emit control frames after TrackingReject"
    );

    rig_fb.assert_rt_clean("Fallback with keepout boxes and >256 workspace slots");
    rig_fb.shutdown().await;
}

// ============================================================================
// 13. Major 2 regression: mit_expiry_recover_budgeted must subtract Step 2's
//     already-spent release_rx_frames from the 64-frame per-release RX budget.
// ============================================================================

#[test]
fn mit_expiry_recover_budgeted_respects_step2_release_rx_frame_budget() {
    let cfg = ArmConfig::rebot_dm();
    let rest = rest_pose_of(&cfg);
    let limits = b601_limits();
    let bus = FakeBus::new(&limits);
    bus.with(|s| {
        s.poll_feeds_watchdog = false;
        s.immediate_replies = true;
        s.tx_step = Duration::from_micros(50);
        for (i, m) in s.motors.iter_mut().enumerate() {
            m.q = rest[i];
            m.v = 0.0;
            m.enabled = i != 3;
            if i == 3 {
                m.state_override = Some(0xD);
            }
        }
        s.push_all_feedback();
    });
    let mut drv = build_standalone_mit_recovery_driver(bus.clone(), &rest);
    let started_at = Instant::now();
    // Warm up K=3 causal rest-pose evidence window strictly after `started_at` so Rule A′ passes.
    for rel in 1..=3 {
        std::thread::sleep(Duration::from_millis(25));
        drv.begin_control_release(rel);
        bus.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
    }

    // Release 4: Step 2 consumes 50 RX frames (leaving 64 - 50 = 14 frames in the release budget).
    std::thread::sleep(Duration::from_millis(25));
    drv.begin_control_release(4);
    bus.with(|s| {
        s.rx.clear();
        for k in 0..50 {
            s.push_feedback(k % 7);
        }
    });
    let rel4_now = Instant::now();
    drv.set_tx_release_deadline(Some(rel4_now + Duration::from_millis(500)));
    drv.read_joint_states().unwrap();
    assert_eq!(bus.with(|s| s.rx.len()), 0, "Step 2 should drain all 50 frames");

    // Enqueue 30 more RX frames before mit_expiry_recover_budgeted runs in the SAME release.
    bus.with(|s| {
        for k in 0..30 {
            s.push_feedback(k % 7);
        }
    });
    let now = Instant::now();
    let mut gate = || Ok(());
    drv.set_tx_release_deadline(Some(now + Duration::from_millis(500)));
    let res = drv.mit_expiry_recover_budgeted(
        now + Duration::from_millis(500),
        started_at,
        &mut gate,
    );
    drv.set_tx_release_deadline(None);
    let remaining_rx = bus.with(|s| s.rx.len());
    let consumed_by_recover = 30usize.saturating_sub(remaining_rx);
    let total_rx_in_release = 50 + consumed_by_recover;
    assert!(
        !res.unwrap(),
        "mit_expiry_recover_budgeted must pause (Pending) once the shared 64-frame release RX budget is exhausted"
    );
    assert!(
        total_rx_in_release <= usize::from(armd::rt_core::ops::RX_FRAME_BUDGET),
        "total RX frames in release 4 ({total_rx_in_release} = 50 Step 2 + {consumed_by_recover} recover) exceeded RX_FRAME_BUDGET ({})",
        armd::rt_core::ops::RX_FRAME_BUDGET
    );
    assert_eq!(
        remaining_rx, 16,
        "expected exactly 14 frames consumed by recovery (16 remaining in RX queue), got remaining={remaining_rx}"
    );

    // Release 5+: Step 2 drains the remaining 16 frames with a fresh 64-frame budget and
    // mit_expiry_recover_budgeted completes recovery cleanly.
    let mut finished = false;
    for rel in 5..=10 {
        drv.begin_control_release(rel);
        let t = Instant::now();
        drv.set_tx_release_deadline(Some(t + Duration::from_millis(500)));
        drv.read_joint_states().unwrap();
        finished = drv
            .mit_expiry_recover_budgeted(t + Duration::from_millis(500), started_at, &mut gate)
            .unwrap();
        drv.set_tx_release_deadline(None);
        if finished {
            break;
        }
    }
    assert!(
        finished,
        "recovery must complete cleanly on subsequent releases; bus={:?}",
        bus.with(|s| (
            s.tx_log.len(),
            s.rx.len(),
            s.motors.iter().map(|m| (m.enabled, m.state_override)).collect::<Vec<_>>()
        ))
    );
    assert!(bus.with(|s| s.motors.iter().all(|m| !m.enabled)));
}

// ============================================================================
// 14. Major 1 regression: A fault predating a fault-permitted gravity-comp
//     handback session must NOT satisfy mode_switch_stop_applied on timeout
//     between axes (must classify partial switch as Ambiguous + SAFE-HOLD,
//     not StoppedRecovered).
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn predating_fault_does_not_prove_applied_stop_for_gravity_comp_handback_timeout() {
    use armd::motor_mode::ModeProgress;
    use armd::rt_core::session::{SessionKind, SessionSlot};

    let cfg = ArmConfig::rebot_dm();
    let bus = configure_damiao_bus(RAISED_POSE, Duration::ZERO, 0);
    let drv = build_damiao_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();

    // Enter hardware gravity comp via PR0C ModeSwitch (J1..J6 -> MIT).
    let enter_sup = sup.clone();
    let enter_bus = bus.clone();
    let enter_task = tokio::spawn(async move {
        gravity_comp_command_with_auth(
            &enter_sup,
            enter_sup.capture_admission_stamp(),
            None,
            OperatorRequirement::Required(OperatorGrant::unenforced()),
            ClientId(51),
            true,
            Some(0.5),
            None,
        )
        .await
    });
    let dl = Instant::now() + Duration::from_secs(3);
    while !enter_task.is_finished() {
        assert!(Instant::now() < dl, "gravity comp enter timed out");
        enter_bus.with(|s| s.push_all_feedback());
        let _ = sup.tick(0.02).await;
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let enter_reply = enter_task.await.unwrap().expect("gravity comp enter must succeed");
    assert!(enter_reply.active);
    assert!(bus.with(|s| (0..6).all(|i| s.motors[i].ctrl_mode() == damiao::CTRL_MODE_MIT)));

    // Switch FakeBus to deferred replies (`immediate_replies = false`) and latch a predating
    // non-E-stop fault BEFORE gravity-comp handback starts.
    bus.with(|s| {
        s.immediate_replies = false;
    });
    {
        let mut inner = sup.inner().write().await;
        inner.safety.latch(
            FaultKind::Other,
            armd::safety::FaultDetail::formatted(armd::safety::FaultCode::Other, |b| {
                let _ = std::fmt::Write::write_str(b, "predating fault");
            }),
        );
    }

    // Trigger fault-permitted GravityCompExit handback session; once admitted, cap driver TX
    // budget to 6 frames/release and space ticks by 25 ms so energized hold refreshes consume all
    // 6 frames on the tick J1 confirms, pausing strictly between J1 Confirmed and J2 NeedWrite.
    let mut exit_sid: Option<u64> = None;
    let mut j1_switched_between_axes = false;
    for _ in 0..40 {
        if exit_sid.is_some() && bus.with(|s| s.motors[0].ctrl_mode() == damiao::CTRL_MODE_POS_VEL) {
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
        bus.with(|s| s.push_all_feedback());
        let _ = sup.tick(0.02).await;
        if exit_sid.is_none() {
            let mut inner = sup.inner().write().await;
            if let Some(s) = inner.sessions().slot(SessionSlot::ExclusiveOutput) {
                if s.is_live() && s.kind == SessionKind::ModeSwitch {
                    exit_sid = Some(s.id.0);
                    if let Some(slot) = inner.driver.as_mut() {
                        let mut b = TxBudget::default();
                        // Energized 6 arm + J7 requires max_frames >= 8 (7 continuity + 1 register slot).
                        b.max_frames = 8;
                        let _ = slot.try_with_mut(|d| d.tx_mut().set_tx_budget(b));
                    }
                }
            }
        }
        if let Some(sid) = exit_sid {
            let snap = sup.poll_mode_switch_session(sid).await.unwrap().unwrap();
            if snap.running && (snap.confirmed_mask & 1) != 0 && (snap.confirmed_mask & 2) == 0 {
                j1_switched_between_axes = true;
                break;
            }
        }
    }
    let sid = exit_sid.expect("fault must launch fault-permitted GravityCompExit ModeSwitch session");
    assert!(
        j1_switched_between_axes,
        "expected J1 confirmed in POS_VEL while J2 is still in MIT during handback; snap={:?}",
        sup.poll_mode_switch_session(sid).await
    );

    // Wait past the 2 s handback session deadline WITHOUT any new stop/E-stop/fault so
    // SessionDriver revokes it with TIMEOUT right between axes.
    tokio::time::sleep(Duration::from_millis(2100)).await;
    bus.with(|s| s.push_all_feedback());
    let _ = sup.tick(0.02).await;

    let terminal = sup
        .poll_mode_switch_session(sid)
        .await
        .unwrap()
        .expect("terminal mode switch snapshot");
    assert!(!terminal.running, "session must be terminal after timeout");
    assert!(
        matches!(terminal.progress, ModeProgress::Ambiguous { .. }),
        "predating fault must NOT count as applied-stop proof on timeout between axes; expected Ambiguous, got {:?}",
        terminal.progress
    );
    assert!(
        sup.inner().read().await.sessions().is_safe_hold_requested(),
        "partial ModeSwitch timeout with only a predating fault must escalate to SAFE-HOLD"
    );
}

// ============================================================================
// 15. Major 3 regression: Dual-owner MIT expiry recovery parity when an E-stop
//     latch is ALREADY applied (only a NEW unapplied E-stop request may abort
//     clear_fault's MIT recovery; an applied E-stop latch must clear identically
//     on Legacy and Executor).
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_mit_expiry_recovery_after_applied_estop_latch() {
    let mut results = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let cfg = mit_config_j4();
        let rest = rest_pose_of(&cfg);
        let qual = valid_mit_qualification_j4(&cfg);
        let rig = LiveRig::start(
            owner,
            cfg,
            rest,
            OperatorAuth::disabled(),
            Some(qual),
            false,
        )
        .await;

        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "mit-estop-rec", "seq": 1}),
            &["lease_granted"],
        )
        .await;
        let gen = granted["generation"].as_u64().unwrap();
        let ep0 = rig.sup.get_observation().await.epoch_id;

        let arm_ack = ws_rpc(&mut ws, 1, gen, ep0, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(arm_ack["type"], "command_ack", "{owner:?}: {arm_ack}");

        let dl_mit = Instant::now() + Duration::from_secs(3);
        while rig.bus.with(|s| s.motors[3].ctrl_mode()) != damiao::CTRL_MODE_MIT {
            assert!(Instant::now() < dl_mit, "{owner:?}: MIT did not activate");
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        tokio::time::sleep(Duration::from_millis(80)).await;

        // Induce J4 0xD expiry -> MitOwner::Lost + Fault.
        induce_j4_mit_expiry_fault(&rig, owner).await;
        let fault_epoch = rig.sup.get_observation().await.epoch_id;

        // Now apply E-stop while MIT is Lost: produces an ALREADY-APPLIED E-stop latch.
        let es_msg = ws_send_wait_types(&mut ws, json!({"type": "e_stop", "seq": 2}), &["epoch_sync"]).await;
        let es_epoch = es_msg["epoch_id"].as_u64().unwrap();
        assert!(es_epoch > fault_epoch, "{owner:?}: E-stop must advance epoch past {fault_epoch}");
        let dl_es = Instant::now() + Duration::from_secs(2);
        loop {
            let obs = rig.sup.get_observation().await;
            if obs.epoch_id >= es_epoch {
                break;
            }
            assert!(Instant::now() < dl_es, "{owner:?}: E-stop epoch did not publish");
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        // Wait out the MIT quiet period (~200 ms) while pushing periodic rest-pose feedback.
        for _ in 0..16 {
            rig.bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let clear_epoch = rig.sup.get_observation().await.epoch_id;

        // Call 1: clear_fault with mit_recovery = "torque_off_all" while MIT is Lost AND E-stop
        // latch is already applied. Both Legacy and Executor must run MIT expiry recovery (clearing
        // 0xD and disabling all motors, resetting MitOwner::Off), re-latch EStop, and return
        // 409 ESTOP_ACTIVE (never stranding Executor at pre_tx_gate with motors still enabled).
        let clr1 = ws_rpc(
            &mut ws,
            2,
            gen,
            clear_epoch,
            "/api/v1/safety/clear_fault",
            json!({"mit_recovery": "torque_off_all"}),
        )
        .await;
        assert_eq!(
            clr1["type"], "command_reject",
            "{owner:?}: first clear_fault with applied E-stop latch must preserve EStopLatch, got {clr1}"
        );
        assert_eq!(clr1["code"], "ESTOP_ACTIVE", "{owner:?}: {clr1}");
        assert_eq!(clr1["safety_state"], "EStop", "{owner:?}: {clr1}");
        assert!(
            rig.bus.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())),
            "{owner:?}: first clear_fault must execute MIT recovery (clear 0xD and disable all motors)"
        );

        // Call 2: clear_fault at the new EStop epoch now clears EStop cleanly to Idle on BOTH owners!
        for _ in 0..4 {
            rig.bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let estop_epoch2 = rig.sup.get_observation().await.epoch_id;
        let clr2 = ws_rpc(
            &mut ws,
            3,
            gen,
            estop_epoch2,
            "/api/v1/safety/clear_fault",
            json!({}),
        )
        .await;
        assert_eq!(
            clr2["type"], "command_ack",
            "{owner:?}: second clear_fault after MIT recovery must clear EStop to Idle, got {clr2}"
        );
        let obs_after = rig.sup.get_observation().await;
        assert_eq!(obs_after.safety_state, SafetyState::Idle, "{owner:?}: must return to Idle");
        assert!(!obs_after.is_torqued, "{owner:?}: torque must be off after MIT expiry recovery");
        assert!(
            rig.bus.with(|s| s.motors.iter().all(|m| !m.enabled)),
            "{owner:?}: all motors must be disabled after MIT expiry recovery"
        );
        rig.assert_rt_clean(&format!("MIT expiry recovery after applied E-stop ({owner:?})"));
        results.push((
            clr1["code"].clone(),
            clr1["safety_state"].clone(),
            clr2["type"].clone(),
            obs_after.is_torqued,
        ));
        rig.shutdown().await;
    }
    assert_eq!(results[0], results[1], "Legacy and Executor MIT recovery after applied E-stop must match");
}

// ============================================================================
// 16. Major 5 regression: GravityCompOp::Enter (driverless / non-ModeSwitch
//     fallback) must carry the live OperatorGrant and re-check it at owner
//     admission on BOTH Legacy and Executor (revoked/expired grant fails closed
//     with 403 OPERATOR_REQUIRED).
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_gravity_comp_op_enter_rechecks_revoked_operator_grant() {
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let cfg = ArmConfig::rebot_dm();
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_lease_enabled(false).await;
        sup.set_operator_auth_enforced(true).await;
        {
            let mut inner = sup.inner().write().await;
            inner.measured_positions = RAISED_POSE.to_vec();
            inner.commanded_positions = RAISED_POSE.to_vec();
            inner.target_positions = RAISED_POSE.to_vec();
            inner.measured_velocities = vec![0.0; 7];
            inner.feedback_numeric_valid = true;
        }
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();

        let exec = if owner == OwnerKind::Executor {
            let mut ecfg = ExecutorConfig::for_tests(PERIOD_50HZ);
            ecfg.alloc_timing = true;
            ecfg.panic_policy = PanicPolicy::StopExecutor;
            let h = sup.start_executor(ecfg).await.unwrap();
            let dl = Instant::now() + Duration::from_secs(2);
            while sup.hub().latest().is_none() {
                assert!(Instant::now() < dl);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            Some(h)
        } else {
            None
        };

        let auth = OperatorAuth::enforced("123456", 1800);
        let (tok, _) = auth.unlock("123456").unwrap();
        let grant = auth.operator_grant(Some(&tok));
        assert!(grant.is_valid_at(Instant::now(), true));
        // Revoke the operator session between WS/REST precheck and owner admission.
        auth.lock(Some(&tok));
        assert!(!grant.is_valid_at(Instant::now(), true));

        let stamp = capture_config_admission(&sup, 0, 0, None);
        let err = gravity_comp_command_with_auth(
            &sup,
            stamp,
            None,
            OperatorRequirement::Required(grant),
            ClientId(0),
            true,
            Some(0.5),
            None,
        )
        .await
        .expect_err(&format!(
            "{owner:?}: GravityCompOp::Enter with revoked OperatorGrant must fail closed"
        ));
        match err {
            armd::ArmError::Rejected { status, code, .. } => {
                assert_eq!(status, 403, "{owner:?}: expected 403, got {status}/{code}");
                assert_eq!(code, "OPERATOR_REQUIRED", "{owner:?}: expected OPERATOR_REQUIRED, got {code}");
            }
            other => panic!("{owner:?}: expected 403 OPERATOR_REQUIRED, got {other:?}"),
        }
        assert_ne!(
            sup.get_observation().await.control_mode,
            ControlMode::GravityComp,
            "{owner:?}: gravity_comp must remain inactive after revoked-grant refusal"
        );

        // With a fresh live grant, GravityCompOp::Enter must succeed.
        let (tok2, _) = auth.unlock("123456").unwrap();
        let valid_grant = auth.operator_grant(Some(&tok2));
        let stamp2 = capture_config_admission(&sup, 0, 0, None);
        let ok = gravity_comp_command_with_auth(
            &sup,
            stamp2,
            None,
            OperatorRequirement::Required(valid_grant),
            ClientId(0),
            true,
            Some(0.5),
            None,
        )
        .await
        .unwrap_or_else(|e| panic!("{owner:?}: live OperatorGrant must be admitted: {e:?}"));
        assert!(ok.active, "{owner:?}: gravity_comp should be active with valid grant");

        if let Some(h) = exec {
            assert_eq!(h.stats().total_allocs(), AllocCounts::ZERO, "Executor GravityCompOp::Enter must be zero-alloc");
            tokio::task::spawn_blocking(move || h.stop_and_join()).await.unwrap();
        }
    }
}

// ============================================================================
// 17. Major 6 regression: A Legacy driver with synchronous MIT mode switching
//     (`supports_mit_mode_switch() == true`) and NO non-blocking PR0C support
//     (`supports_nonblocking_mode_switch() == false`, like `SimDriver`) must
//     switch driver modes via `set_joint_modes` on gravity-comp entry instead
//     of falling into the driverless no-op branch.
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_sync_mit_driver_gravity_comp_enter_switches_driver_modes() {
    let mode_history = Arc::new(Mutex::new(Vec::new()));
    let fail_next = Arc::new(AtomicBool::new(false));
    let drv = SyncMitSimLikeDriver {
        pose: INSIDE_RAISED_POSE,
        enabled: false,
        modes: vec![JointMode::Position; 7],
        mode_history: mode_history.clone(),
        fail_next_switch: fail_next.clone(),
    };
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    let _ = sup.tick(0.02).await;

    // 1) If sync `set_joint_modes` fails, entry MUST fail closed (never ack active=true).
    fail_next.store(true, Ordering::SeqCst);
    let stamp_fail = capture_config_admission(&sup, 0, 0, None);
    let fail_res = gravity_comp_command_with_auth(
        &sup,
        stamp_fail,
        None,
        OperatorRequirement::Required(OperatorGrant::unenforced()),
        ClientId(0),
        true,
        Some(0.5),
        None,
    )
    .await;
    assert!(
        fail_res.is_err(),
        "Legacy sync-MIT driver failure in set_joint_modes must reject gravity comp entry, got {fail_res:?}"
    );
    assert_ne!(sup.get_observation().await.control_mode, ControlMode::GravityComp);

    // Clear the latched fault from failed switch, re-arm, and enter cleanly.
    let _ = sup.tick(0.02).await;
    let _ = sup.clear_fault().await;
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    let _ = sup.tick(0.02).await;
    mode_history.lock().unwrap().clear();

    // 2) Healthy sync-MIT driver entry MUST call `set_joint_modes([Mit; 6, Position])`.
    let stamp_ok = capture_config_admission(&sup, 0, 0, None);
    let ok = gravity_comp_command_with_auth(
        &sup,
        stamp_ok,
        None,
        OperatorRequirement::Required(OperatorGrant::unenforced()),
        ClientId(0),
        true,
        Some(0.5),
        None,
    )
    .await
    .expect("Legacy sync-MIT driver gravity comp entry must succeed");
    assert!(ok.active, "gravity comp must be active");
    {
        let hist = mode_history.lock().unwrap();
        assert_eq!(
            hist.len(),
            1,
            "sync-MIT driver must receive exactly 1 set_joint_modes call on entry, got {hist:?}"
        );
        let expected_mit = vec![
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Position,
        ];
        assert_eq!(hist[0], expected_mit, "entry must switch J1..J6 to MIT and keep J7 Position");
    }

    // 3) Exiting gravity comp switches J1..J7 back to Position via set_joint_modes.
    let stamp_exit = capture_config_admission(&sup, 0, 0, None);
    let _ = gravity_comp_command_with_auth(
        &sup,
        stamp_exit,
        None,
        OperatorRequirement::NotRequired,
        ClientId(0),
        false,
        None,
        None,
    )
    .await
    .expect("Legacy sync-MIT driver gravity comp exit request must succeed");
    for _ in 0..20 {
        let _ = sup.tick(0.02).await;
        if sup.get_observation().await.control_mode != ControlMode::GravityComp {
            break;
        }
    }
    assert_ne!(sup.get_observation().await.control_mode, ControlMode::GravityComp);
    let hist = mode_history.lock().unwrap();
    assert!(
        hist.last() == Some(&vec![JointMode::Position; 7]),
        "exit must switch sync-MIT driver back to Position on all joints, history={hist:?}"
    );
}

// ============================================================================
// 18. Major 7 regression: On OWNER_EXECUTOR, `NoDestination` from router
//     terminal reservation MUST fail closed (`503 EXECUTOR_ROUTING_PENDING`)
//     and NEVER admit a ModeSwitch session without a staged router terminal.
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_gravity_comp_no_destination_fails_closed_without_admitting_session() {
    let cfg = ArmConfig::rebot_dm();
    let bus = configure_damiao_bus(RAISED_POSE, Duration::ZERO, TIMEOUT_2000_COUNTS);
    let drv = build_damiao_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;

    // Start Executor WITHOUT attaching a global sink and WITHOUT registering ClientId(777)
    // in ActionReplyRouter, so both ClientId(0) and ClientId(777) hit `ExternalSubmitError::NoDestination`.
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

    for client in [ClientId(0), ClientId(777)] {
        let stamp = capture_config_admission(&sup, client.0, 0, None);
        let err = gravity_comp_command_with_auth(
            &sup,
            stamp,
            None,
            OperatorRequirement::Required(OperatorGrant::unenforced()),
            client,
            true,
            Some(0.5),
            None,
        )
        .await
        .expect_err(&format!(
            "NoDestination for {client:?} must fail closed without admitting a ModeSwitch session"
        ));
        match err {
            armd::ArmError::Rejected { status, code, .. } => {
                assert_eq!(status, 503, "{client:?}: expected 503, got {status}/{code}");
                assert_eq!(
                    code, "EXECUTOR_ROUTING_PENDING",
                    "{client:?}: expected EXECUTOR_ROUTING_PENDING, got {code}"
                );
            }
            other => panic!("{client:?}: expected 503 EXECUTOR_ROUTING_PENDING, got {other:?}"),
        }
        assert_ne!(
            sup.get_observation().await.control_mode,
            ControlMode::GravityComp,
            "{client:?}: gravity comp must NOT be active after NoDestination refusal"
        );
        assert!(
            bus.with(|s| (0..6).all(|i| s.motors[i].ctrl_mode() == damiao::CTRL_MODE_POS_VEL)),
            "{client:?}: motors must remain in POS_VEL (zero mode switches admitted)"
        );
    }

    assert_eq!(exec.stats().total_allocs().delta_since(allocs_at_ready), AllocCounts::ZERO);
    tokio::task::spawn_blocking(move || exec.stop_and_join()).await.unwrap();
}

// ============================================================================
// 19. Major 8 regression: Per-release J7 audit catches duplicate 0x307 frames
//     in the same release (even spaced >10 ms apart, which a 10 ms sliding
//     window misses), and strict 40 ms gap check rejects 41 ms gaps.
// ============================================================================

#[test]
fn audit_bus_log_per_release_j7_and_strict_40ms_gap_check() {
    let t0 = Instant::now();
    let j7 = CanFrame::new_standard(0x307, &[0; 8]).unwrap();
    let j1 = CanFrame::new_standard(0x101, &[0; 8]).unwrap();

    // Case 1: Two J7 frames emitted 15 ms apart inside the SAME release_id (rel=7).
    // A 10 ms sliding window would report 1, but per-release ID audit MUST report 2!
    let log_dup = vec![j7, j7];
    let meta_dup = vec![Some((t0 + Duration::from_millis(1), 7)), Some((t0 + Duration::from_millis(16), 7))];
    let audit_dup = audit_bus_log(&log_dup, &meta_dup, [damiao::CTRL_MODE_POS_VEL; 6], t0, t0 + Duration::from_millis(20));
    assert_eq!(audit_dup.j7_total_frames, 2);
    assert_eq!(
        audit_dup.j7_max_per_release, 2,
        "two J7 frames in the same release_id must be caught even when spaced >10 ms apart"
    );

    // Case 2: Two J7 frames emitted 5 ms apart across DISTINCT release_ids (rel=7 and rel=8)
    // must pass with j7_max_per_release == 1.
    let meta_ok = vec![Some((t0 + Duration::from_millis(1), 7)), Some((t0 + Duration::from_millis(6), 8))];
    let audit_ok = audit_bus_log(&log_dup, &meta_ok, [damiao::CTRL_MODE_POS_VEL; 6], t0, t0 + Duration::from_millis(20));
    assert_eq!(audit_ok.j7_max_per_release, 1);

    // Case 3: A 41 ms gap on J1 MUST exceed the strict 40 ms bound (0 ms jitter slack).
    let log_gap = vec![j1, j1];
    let meta_gap = vec![Some((t0, 1)), Some((t0 + Duration::from_millis(41), 3))];
    let audit_gap = audit_bus_log(&log_gap, &meta_gap, [damiao::CTRL_MODE_POS_VEL; 6], t0, t0 + Duration::from_millis(41));
    assert!(
        audit_gap.max_gap[0] > Duration::from_millis(40),
        "41 ms gap must exceed strict 40 ms watchdog continuity bound (got {:?})",
        audit_gap.max_gap[0]
    );
}
