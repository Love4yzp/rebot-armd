
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn review_m11_m12_m13_m14_production_adapters_detached_shell_and_same_side_joint_parity() {
    // --- Part A (Major 14): Same-side joint parity across Legacy & RT Executor ---
    {
        let mut cfg = ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        cfg.backlash_approach = Some(armd::backlash::BacklashApproach::default());
        let mut leg_inner = common::sim_at(cfg.clone(), &INSPECT);
        let mut target_pose = INSPECT.to_vec();
        target_pose[0] += 0.12;
        armd::poses::save(&mut leg_inner, &json!({"name": "ss_pose", "positions": target_pose})).unwrap();
        let adm = leg_inner.current_admission_stamp();
        let snap = ActionSnapshot::from_inner(&leg_inner, adm, Instant::now() + DEFAULT_ACTION_DEADLINE);
        let prep = prepare_saved_pose(&snap, &json!({"name": "ss_pose", "speed_scale": 1.0})).unwrap();
        assert!(prep.approach_leg.is_some(), "same-side joint move must prepare approach_leg off-thread");
        let slot = prep.to_plan_slot(None).unwrap();
        match slot.primitive {
            armd::rt_core::ops::Primitive::Action(armd::rt_core::requests::actions::StagedAction::Joint {
                approach_then,
                target,
                ..
            }) => {
                assert!(approach_then.is_some(), "RT joint slot must stage approach_then leg");
                assert!(
                    (target[0] - target_pose[0]).abs() > 1e-3,
                    "leg 1 target must be pre-target, not final target"
                );
                assert!(
                    (approach_then.unwrap().target[0] - target_pose[0]).abs() < 1e-5,
                    "leg 2 target must equal final target"
                );
            }
            other => panic!("expected StagedAction::Joint, got {other:?}"),
        }
        // Install on Legacy and run to completion.
        let ctx = armd::rt_core::requests::actions::OwnerCheckCtx::for_legacy(&leg_inner);
        let (leg_id, leg_dur) = armd::rt_core::requests::actions::install_move_joint(
            &mut leg_inner,
            &prep.stamp,
            &ctx,
            armd::rt_core::requests::actions::JointInstallPayload::Legacy(Box::new(prep.clone())),
        )
        .unwrap();
        assert!(leg_dur > 0.5);
        for _ in 0..300 {
            leg_inner.tick(DT);
            if leg_inner.last_action.as_ref().is_some_and(|a| a.id == leg_id && !a.is_running()) {
                break;
            }
        }
        assert_eq!(leg_inner.last_action.as_ref().unwrap().state, "done");
        assert_eq!(leg_inner.last_action.as_ref().unwrap().approach.as_deref(), Some("same_side"));

        // Install the SAME prepared slot on RT Executor and run to completion.
        let (mut fx, mut b, _clk, _st) = fixture();
        fx.core.rt_executor_owned = true;
        fx.core.prewarm_rt_buffers();
        fx.core.config.backlash_approach = Some(armd::backlash::BacklashApproach::default());
        armd::poses::save(&mut fx.core, &json!({"name": "ss_pose", "positions": target_pose})).unwrap();
        let snap_rt = snap_of(&fx);
        let prep_rt = prepare_saved_pose(&snap_rt, &json!({"name": "ss_pose", "speed_scale": 1.0})).unwrap();
        let slot_rt = prep_rt.to_plan_slot(None).unwrap();
        let r = submit_slot_prepared(
            &mut b,
            ClientId(1),
            1,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            PreparedActionKind::MoveToPose,
            BOOT,
            slot_rt,
            true,
            prep_rt.stamp.poses_revision,
            prep_rt.stamp.power_budget_revision,
        )
        .unwrap();
        assert!(matches!(fx.step().command, Some((req, Ok(_))) if req == r));
        let (_, outcome) = step_until_ended(&mut fx, 300);
        assert_eq!(outcome, Outcome::Completed);
        for i in 0..6 {
            assert!(
                (fx.core.commanded_positions[i] - leg_inner.commanded_positions[i]).abs() < 1e-3,
                "joint {i} parity mismatch: rt={} legacy={}",
                fx.core.commanded_positions[i],
                leg_inner.commanded_positions[i]
            );
        }
    }

    // --- Part B (Majors 11, 12, 13 + Minor 2): Real production adapters on live OWNER_EXECUTOR ---
    let mut exec_cfg = ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    // Use fast valid close speed on both gripper_policy and damiao_gripper (pos_force clamps
    // to min(gripper_policy.close_speed_rad_s, damiao_gripper.close_speed_rad_s)) and start
    // the jaw open so the authentic rebot_dm grasp lifecycle finishes in ~12s wall-clock.
    if let Some(gp) = exec_cfg.gripper_policy.as_mut() {
        gp.close_speed_rad_s = Some(2.0);
    }
    if let Some(dg) = exec_cfg.damiao_gripper.as_mut() {
        dg.close_speed_rad_s = 2.0;
    }
    let open_j7 = exec_cfg.gripper_policy.as_ref().map_or(0.0, |g| g.open_rad);
    let sup = Arc::new(ArmSupervisor::new(exec_cfg));
    sup.set_lease_enabled(false).await;
    let mut start_q = INSPECT.to_vec();
    start_q[6] = open_j7;
    let mut pose_q = start_q.clone();
    pose_q[0] += 0.05;
    let seq_id;
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = start_q.clone();
        inner.measured_positions = start_q.clone();
        inner.target_positions = start_q.clone();
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
        for _ in 0..3 {
            inner.tick(DT);
        }
        let (saved_pose, _) = armd::poses::save(&mut inner, &json!({"name": "seq_p1", "positions": pose_q})).unwrap();
        let (saved_seq, _) = armd::sequences::save(
            &mut inner,
            &json!({
                "name": "exec_seq",
                "steps": [
                    {"type": "pose", "pose_id": saved_pose.id, "speed_scale": 1.0, "gripper": "keep"},
                    {"type": "wait", "s": 0.02}
                ]
            }),
        )
        .unwrap();
        seq_id = saved_seq.id;
    }

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    for id in 31..=36 {
        sup.register_ws_connection(id).await.unwrap();
    }
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    // Verify legacy shell rejects lock-path admission (`OWNER_TRANSFERRED`).
    assert!(
        sup.inner().write().await.acquire_lease("probe").is_err(),
        "legacy shell MUST be detached"
    );
    for _ in 0..100 {
        if sup.hub().latest().is_some_and(|s| !s.rt.owner.boot.is_zero()) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // Plug in a test external reply sink via PR L's single hook so macro terminals are delivered.
    let sink_replies = Arc::new(Mutex::new(Vec::<(ClientId, Reply)>::new()));
    {
        let sink_out = Arc::clone(&sink_replies);
        handle.attach_external_reply_sink(Arc::new(move |c, r| {
            sink_out.lock().unwrap().push((c, r));
            DeliveryDecision::Delivered
        }));
    }

    let wait_macro_end = |sup: Arc<ArmSupervisor>, handle: armd::rt_core::executor::RtExecutorHandle, action_id: u64| {
        let sink_replies = Arc::clone(&sink_replies);
        async move {
            let dl = Instant::now() + Duration::from_secs(45);
            while Instant::now() < dl {
                handle.pump_broker_replies();
                if let Some(o) = sink_replies.lock().unwrap().iter().find_map(|(_, r)| match r {
                    Reply::Terminal { action, outcome, .. } if *action == ActionId(action_id) => Some(*outcome),
                    _ => None,
                }) {
                    return o;
                }
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
            let latest = sup.hub().latest();
            panic!(
                "macro {action_id} did not emit terminal in time; macro={:?} motion_active={:?} safety={:?}",
                latest.as_ref().map(|s| s.rt.owner.macro_state),
                latest.as_ref().map(|s| s.rt.owner.motion_active),
                latest.as_ref().map(|s| &s.obs.safety_state),
            );
        }
    };

    // 1) Adapter 2: sequences::prepare_run_from_snapshot refuses a missing recording dataset
    //    (404 DATASET_NOT_FOUND) BEFORE starting any parent macro on executor!
    {
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 31;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE).await.unwrap();
        let err = armd::sequences::prepare_run_from_snapshot(
            &snap,
            &json!({"id": seq_id, "record": {"dataset": "missing_demo"}}),
            snap.owner.authority.epoch,
            true,
        )
        .expect_err("missing recording dataset must be refused BEFORE BeginMacro on executor");
        let api = armd::api::rest::ApiError::from(err);
        assert_eq!(api.code.as_deref(), Some("DATASET_NOT_FOUND"), "{api:?}");
        assert!(!sup.hub().latest().unwrap().rt.owner.macro_state.alive, "no parent macro may start");
    }

    // 2) Major 11: Real sequences::begin_executor end-to-end on detached shell!
    {
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 32;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE).await.unwrap();
        let plan = armd::sequences::prepare_run_from_snapshot(&snap, &json!({"id": seq_id}), snap.owner.authority.epoch, true).unwrap();
        let (id, _) = armd::sequences::begin_executor(&sup, adm, plan).await.unwrap();
        let outcome = wait_macro_end(sup.clone(), handle.clone(), id).await;
        assert_eq!(outcome, Outcome::Completed, "sequences::begin_executor must complete");
        let q_end = sup.hub().latest().unwrap().rt.commanded_positions[0];
        assert!((q_end - pose_q[0]).abs() < 5e-3, "expected J1={}, got {q_end}", pose_q[0]);
    }

    // 3) Major 11: Real place::begin_executor end-to-end on detached shell!
    {
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 33;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE).await.unwrap();
        let tcp0 = armd::motion::start_pose(&snap.plan_input_in(GoalFrame::Tcp).unwrap()).p;
        let pending = armd::place::prepare_from_snapshot(
            &snap,
            &json!({"position": [tcp0[0] + 0.02, tcp0[1], tcp0[2]], "approach_height_m": 0.02, "release": false, "retreat": false}),
            snap.owner.authority.epoch,
        )
        .unwrap();
        let planned = armd::place::plan(pending).unwrap();
        let (id, _) = armd::place::begin_executor(&sup, adm, planned).await.unwrap();
        let outcome = wait_macro_end(sup.clone(), handle.clone(), id).await;
        assert_eq!(outcome, Outcome::Completed, "place::begin_executor must complete");
    }

    // 4) Majors 11 & 12: Real grasp::begin_executor on detached shell (runs approach/centring/align/preopen/descend/close/lift without touching sup.inner()!)
    {
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 34;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE).await.unwrap();
        let setup = snap.env.grasp_setup.clone().unwrap();
        let pose_end = snap.env.config.arm_model.fk_f32(&snap.commanded_positions).unwrap();
        let cam = armd::grasp::CamModel::resolved(&snap.env.config.arm_model, &setup, &snap.env.config.camera_mount, &armd::camera_orientation::CamView::sensor());
        // Project a reachable table point directly below the current end-link so approach is always IK-reachable!
        let target_pt = [pose_end.p[0], pose_end.p[1], setup.table_z_m + setup.grasp_height_m];
        let proj = cam.project(&pose_end, &target_pt).unwrap_or([cam.cx, cam.cy]);
        let uv = cam.to_norm(proj);
        let box_norm = [
            (uv[0] - 0.04).clamp(0.05, 0.90),
            (uv[1] - 0.04).clamp(0.05, 0.90),
            (uv[0] + 0.04).clamp(0.10, 0.95),
            (uv[1] + 0.04).clamp(0.10, 0.95),
        ];
        let vision: Arc<dyn armd::grasp::DetectionSource> = Arc::new(DetachedMockVision::new());
        let pending = armd::grasp::prepare_from_snapshot(
            &snap,
            &json!({
                "label": "cube",
                "box_norm": box_norm,
                "approach": "direct",
                "overrides": {
                    "approach_speed_mps": 0.15,
                    "descend_speed_mps": 0.15,
                    "settle_delay_s": 0.05,
                    "height_probe_m": 0.0,
                    "recentre_height_m": 0.0,
                    "post_lift_settle_ms": 50
                }
            }),
            snap.owner.authority.epoch,
        )
        .unwrap();
        let planned = armd::grasp::plan(pending).unwrap();
        let (id, _) = armd::grasp::begin_executor(&sup, adm, vision, planned).await.unwrap();
        let outcome = wait_macro_end(sup.clone(), handle.clone(), id).await;
        // In sim without a physical cube in the jaws, grasp runs through approach/centring/align/
        // preopen/descend/close/held_width_m -> NOT_HOLDING (or CENTRING_FAILED if mock detection
        // stays centered); crucially it MUST NOT fail with OWNER_TRANSFERRED or INTERNAL!
        assert!(
            matches!(
                outcome,
                Outcome::Completed
                    | Outcome::Failed("NOT_HOLDING")
                    | Outcome::Failed("DROPPED")
                    | Outcome::Failed("CENTRING_FAILED")
            ),
            "grasp::begin_executor must run cleanly on detached shell without touching SupervisorLock, got {outcome:?}"
        );
    }

    // 5) Majors 11 & 12: Real measure_multiview::begin_executor on detached shell!
    {
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 35;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE).await.unwrap();
        let vision: Arc<dyn armd::grasp::DetectionSource> = Arc::new(DetachedMockVision::new());
        let plan = armd::measure_multiview::prepare_from_snapshot(
            &snap,
            &json!({"label": "cube", "views": 2, "settle_min_s": 0.5}),
            snap.owner.authority.epoch,
        )
        .unwrap();
        let (id, _) = armd::measure_multiview::begin_executor(&sup, adm, plan, vision).await.unwrap();
        let outcome = wait_macro_end(sup.clone(), handle.clone(), id).await;
        // Mock vision has no snapshot JPEG server, so settle completes cleanly and capture stops
        // cleanly at SNAPSHOT_FAILED / DETECTION_UNAVAILABLE (or completes with measurement stored
        // via owner-aware `sup.action_measurement(id)` — never touching detached `sup.inner()`).
        assert!(
            !matches!(outcome, Outcome::Failed("INTERNAL") | Outcome::Failed("OWNER_TRANSFERRED")),
            "measure_multiview::begin_executor failed with unexpected detached-shell error: {outcome:?}"
        );
        // Verify owner-aware record_action_measurement / action_measurement works with detached shell!
        sup.record_action_measurement(id, json!({"ok": true, "height_m": 0.042})).await;
        let m = sup.action_measurement(id).await.expect("owner-aware measurement readback");
        assert_eq!(m["height_m"], json!(0.042));
    }

    // 6) Major 11 + Minor 2: Real calib_hover::begin_executor + cancellation readback!
    {
        let dir = tempfile::tempdir().unwrap();
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 36;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE).await.unwrap();
        let tcp0 = armd::motion::start_pose(&snap.plan_input_in(GoalFrame::EndLink).unwrap()).p;
        let plan = armd::calib_hover::prepare_from_snapshot(
            &snap,
            &[],
            &json!({
                "candidate_fingerprint": "fp-exec-test",
                "rpy_rad": [0.0, 1.57, 0.0],
                "points": [{
                    "id": "p1",
                    "approach_m": [tcp0[0], tcp0[1], tcp0[2] + 0.04],
                    "hover_m": [tcp0[0], tcp0[1], tcp0[2] + 0.01]
                }]
            }),
            snap.owner.authority.epoch,
        )
        .unwrap();
        let upstream = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:1").unwrap();
        let (id, _, job_id) = armd::calib_hover::begin_executor(
            &sup,
            adm,
            plan,
            upstream,
            dir.path().to_path_buf(),
        )
        .await
        .unwrap();
        // Cancel via Step-1 StopRequests and wait for hover worker to persist & update job readback.
        tokio::time::sleep(Duration::from_millis(50)).await;
        let _ = handle.stop_requests().request();
        let outcome = wait_macro_end(sup.clone(), handle.clone(), id).await;
        assert_eq!(outcome, Outcome::Stopped);
        let mut found = None;
        for _ in 0..100 {
            let jobs = sup.hover_jobs_snapshot().await;
            if let Some(j) = jobs.into_iter().find(|j| j.id == job_id && j.state != "running") {
                found = Some(j);
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let job = found.expect("Minor 2: calib_hover job must be updated on executor cancellation");
        assert_eq!(job.state, "cancelled");
        assert!(job.end.is_some(), "Minor 2: cancelled hover job must record end arm state");
        assert!(job.code.is_some(), "Minor 2: cancelled hover job must record owner cancellation code");
    }

    handle.stop_and_join();
}

#[test]
fn review_m15_rt_gripper_opening_records_baseline_samples_and_recycles_spares() {
    let (mut fx, mut b, _clock, _stop) = fixture();
    let g_idx = fx.core.config.gripper_index().unwrap();
    let policy = fx.core.config.gripper_policy.clone().unwrap();
    // Start closed, open fully so opening travel qualifies for free-torque baseline learning.
    fx.core.commanded_positions[g_idx] = policy.closed_rad;
    fx.core.measured_positions[g_idx] = policy.closed_rad;
    fx.core.target_positions[g_idx] = policy.closed_rad;
    assert!(fx.core.gripper_baseline_pending.is_empty());

    let snap = snap_of(&fx);
    let prep = prepare_gripper(&snap, &json!({"command": "open", "speed": 1.0}), GripperBaselineCmd::None).unwrap();
    let slot = prep.to_plan_slot(None).unwrap();
    let w = |dst: &mut PlanSlot| *dst = slot.clone();
    let r = b
        .submit(
            ClientId(1),
            1,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::InstallPrepared {
                write: &w,
                kind: PreparedActionKind::Gripper,
                prepared_boot: BOOT,
                admission_request_id: 0,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: None,
                gripper_calib_revision: prep.stamp.gripper_calib_revision,
                power_budget_revision: None, camera_epoch: None,
            }),
        )
        .unwrap();
    assert!(matches!(fx.step().command, Some((req, Ok(_))) if req == r));
    let (_, outcome) = step_until_ended(&mut fx, 400);
    assert_eq!(outcome, Outcome::Completed);
    assert!(
        !fx.core.gripper_baseline_pending.is_empty(),
        "Major 15: qualifying RT gripper opening must record MoveSamples into gripper_baseline_pending"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r2_m1_executor_macro_refused_503_without_reply_sink_and_commits_with_hook() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    }));
    sup.set_lease_enabled(false).await;
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
        for _ in 0..3 {
            inner.tick(DT);
        }
    }
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    sup.register_ws_connection(41).await.unwrap();
    for _ in 0..100 {
        if sup.hub().latest().is_some_and(|s| !s.rt.owner.boot.is_zero()) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(!handle.has_external_reply_sink(), "fresh executor must start without a reply sink");

    // 1) Without a reply sink attached, both begin_macro_executor and place::begin_executor MUST
    //    fail at admission with 503 EXECUTOR_ROUTING_PENDING and commit NOTHING.
    let mut adm = sup.capture_admission_stamp();
    adm.connection_id = 41;
    let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE)
        .await
        .unwrap();
    let begin = BeginMacroSpec::new(MacroKind::Place, handle.boot());
    let err = armd::macro_action::begin_macro_executor(
        &sup,
        &snap.stamp,
        begin,
        Instant::now() + DEFAULT_ACTION_DEADLINE,
    )
    .await
    .expect_err("BeginMacro must refuse at admission when no external reply sink is attached");
    assert!(
        matches!(err, armd::ArmError::Rejected { status: 503, ref code, .. } if code == "EXECUTOR_ROUTING_PENDING"),
        "expected 503 EXECUTOR_ROUTING_PENDING, got {err:?}"
    );
    let tcp0 = armd::motion::start_pose(&snap.plan_input_in(GoalFrame::Tcp).unwrap()).p;
    let pending = armd::place::prepare_from_snapshot(
        &snap,
        &json!({"position": [tcp0[0] + 0.02, tcp0[1], tcp0[2]], "approach_height_m": 0.02, "release": false, "retreat": false}),
        snap.owner.authority.epoch,
    )
    .unwrap();
    let planned = armd::place::plan(pending).unwrap();
    let err_place = armd::place::begin_executor(&sup, adm, planned)
        .await
        .expect_err("place::begin_executor must refuse 503 without reply sink");
    assert!(
        matches!(err_place, armd::ArmError::Rejected { status: 503, ref code, .. } if code == "EXECUTOR_ROUTING_PENDING"),
        "expected 503 EXECUTOR_ROUTING_PENDING, got {err_place:?}"
    );
    tokio::time::sleep(Duration::from_millis(25)).await;
    let ms = sup.hub().latest().unwrap().rt.owner.macro_state;
    assert!(!ms.alive && ms.active_id == 0, "refused macro must not commit: {ms:?}");

    // 2) Attach PR L's reply sink hook -> place::begin_executor admits, commits, and delivers
    //    Reply::Terminal directly to the attached sink.
    let delivered = Arc::new(Mutex::new(Vec::<(ClientId, Reply)>::new()));
    {
        let out = Arc::clone(&delivered);
        handle.attach_external_reply_sink(Arc::new(move |c, r| {
            out.lock().unwrap().push((c, r));
            DeliveryDecision::Delivered
        }));
    }
    assert!(handle.has_external_reply_sink());
    let pending2 = armd::place::prepare_from_snapshot(
        &snap,
        &json!({"position": [tcp0[0] + 0.02, tcp0[1], tcp0[2]], "approach_height_m": 0.02, "release": false, "retreat": false}),
        snap.owner.authority.epoch,
    )
    .unwrap();
    let planned2 = armd::place::plan(pending2).unwrap();
    let (id, _) = armd::place::begin_executor(&sup, adm, planned2).await.unwrap();
    let wait_dl = Instant::now() + Duration::from_secs(10);
    let mut found_outcome = None;
    while Instant::now() < wait_dl {
        handle.pump_broker_replies();
        if let Some(o) = delivered.lock().unwrap().iter().find_map(|(c, r)| match r {
            Reply::Terminal { action, outcome, .. } if *c == ClientId(41) && *action == ActionId(id) => Some(*outcome),
            _ => None,
        }) {
            found_outcome = Some(o);
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(found_outcome, Some(Outcome::Completed));

    // 3) Detaching the sink restores fail-closed 503 EXECUTOR_ROUTING_PENDING.
    handle.detach_external_reply_sink();
    assert!(!handle.has_external_reply_sink());
    let snap2 = ActionSnapshot::capture(&sup, sup.capture_admission_stamp(), Instant::now() + DEFAULT_ACTION_DEADLINE)
        .await
        .unwrap();
    let err_after = armd::macro_action::begin_macro_executor(
        &sup,
        &snap2.stamp,
        BeginMacroSpec::new(MacroKind::Place, handle.boot()),
        Instant::now() + DEFAULT_ACTION_DEADLINE,
    )
    .await
    .expect_err("detached sink must refuse 503 again");
    assert!(
        matches!(err_after, armd::ArmError::Rejected { status: 503, ref code, .. } if code == "EXECUTOR_ROUTING_PENDING"),
        "{err_after:?}"
    );
    handle.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r2_m2_legacy_gripper_and_move_to_pose_ack_precedes_stop_terminal() {
    use futures_util::StreamExt;
    use serde_json::Value;
    struct ResetDelay;
    impl Drop for ResetDelay {
        fn drop(&mut self) {
            armd::api::ws::TEST_DEFERRED_ACK_DELAY_MS.store(0, std::sync::atomic::Ordering::SeqCst);
        }
    }
    let _reset = ResetDelay;

    let sup = Arc::new(ArmSupervisor::new(ArmConfig {
        collision: None,
        lease_timeout_ms: 60_000,
        ..ArmConfig::rebot_dm()
    }));
    let mut pose_q = INSPECT.to_vec();
    pose_q[0] += 0.08;
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
        armd::poses::save(&mut inner, &json!({"name": "m2_pose", "positions": pose_q})).unwrap();
        for _ in 0..3 {
            inner.tick(DT);
        }
    }
    let (addr, sup, guard) = common::spawn_executor_server_with_supervisor(sup).await;
    let wait_pub = Instant::now() + Duration::from_secs(3);
    while sup.hub().latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
        assert!(Instant::now() < wait_pub, "executor did not publish initial snapshot");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    let (mut ws, gen) = common::controller(addr).await;
    common::drain(&mut ws, 40).await;

    armd::api::ws::TEST_DEFERRED_ACK_DELAY_MS.store(120, std::sync::atomic::Ordering::SeqCst);

    for (req_id, path, body, expected_kind) in [
        (101u64, "/api/v1/action/gripper", json!({"command": "open", "speed": 1.0}), "gripper"),
        (102u64, "/api/v1/action/move_to_pose", json!({"name": "m2_pose", "speed_scale": 1.0}), "move_to_pose"),
    ] {
        let epoch = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
        let prev_id = sup
            .hub()
            .latest()
            .and_then(|s| s.obs.action.as_ref().map(|a| a.id))
            .unwrap_or(0);

        common::send(
            &mut ws,
            json!({
                "type": "command",
                "request_id": req_id,
                "generation": gen,
                "epoch_id": epoch,
                "path": path,
                "body": body,
            }),
        )
        .await;

        // Wait until the executor commits the new action on RT, while TEST_DEFERRED_ACK_DELAY_MS
        // holds back the ACK from ordinary_out_tx.
        let mut installed_id = None;
        let wait_dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < wait_dl {
            if let Some(a) = sup.hub().latest().and_then(|s| s.obs.action.clone()) {
                if a.id > prev_id && a.kind == expected_kind && a.is_running() {
                    installed_id = Some(a.id);
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        let action_id = installed_id.expect("deferred action must install before delay expires");

        // Immediately trigger an urgent Stop right after install (BEFORE the 120ms ACK delay finishes!)
        // so the broker delivers the `cancelled` terminal while the wire-ACK barrier is active.
        let stop_gen = sup.executor_handle().unwrap().stop_requests().request();
        let stop_dl = Instant::now() + Duration::from_secs(1);
        while sup.executor_handle().unwrap().stop_requests().applied() < stop_gen
            && Instant::now() < stop_dl
        {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }

        // Read WS frames in wire order: ACK for `action_id` MUST arrive strictly BEFORE any
        // terminal observation (`state != "running"`) for `action_id`!
        let mut saw_ack = false;
        let mut saw_cancelled_terminal = false;
        let read_dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < read_dl && !(saw_ack && saw_cancelled_terminal) {
            let remaining = read_dl.saturating_duration_since(Instant::now());
            let frame = tokio::time::timeout(remaining, ws.next())
                .await
                .expect("timed out waiting for ACK + cancelled terminal")
                .expect("ws stream ended")
                .expect("ws error")
                .into_text()
                .unwrap();
            let v: Value = serde_json::from_str(&frame).unwrap();
            if v.get("type").and_then(Value::as_str) == Some("command_ack")
                && v.get("request_id").and_then(Value::as_u64) == Some(req_id)
            {
                assert_eq!(v.get("action_id").and_then(Value::as_u64), Some(action_id));
                assert!(
                    !saw_cancelled_terminal,
                    "M2 violation for {expected_kind}: cancelled terminal overtook command_ack!"
                );
                saw_ack = true;
            }
            if let Some(act) = v.get("action") {
                if act.get("id").and_then(Value::as_u64) == Some(action_id)
                    && act.get("state").and_then(Value::as_str) == Some("cancelled")
                {
                    assert!(
                        saw_ack,
                        "M2 violation for {expected_kind}: cancelled terminal arrived BEFORE command_ack! frame={v}"
                    );
                    assert_eq!(act.get("code").and_then(Value::as_str), Some("STOPPED"));
                    saw_cancelled_terminal = true;
                }
            }
        }
        assert!(saw_ack, "must receive command_ack for {expected_kind}");
        assert!(saw_cancelled_terminal, "must receive cancelled terminal for {expected_kind}");
    }
    drop(guard);
}

#[test]
fn r2_m3_macro_parent_deadline_stops_output_pre_tx_with_no_advance() {
    let clock = VirtualClock::starting_at(Instant::now());
    let drv = RejectingBusDriver::new(&INSPECT, clock.clone());
    let mut core = SupervisorInner::new(ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    });
    core.lease_enabled = false;
    core.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(drv.clone())));
    core.commanded_positions = INSPECT.to_vec();
    core.measured_positions = INSPECT.to_vec();
    core.target_positions = INSPECT.to_vec();
    {
        let s = core.current_admission_stamp();
        let a = core.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
    }
    for _ in 0..3 {
        core.tick(DT);
    }
    core.register_live_connection(1).unwrap();
    let (mut fx, mut b, _tw, _stop) = ReleaseFixture::new_with_clock(
        core,
        BOOT,
        Capacities {
            commands: 8,
            plans: 4,
            replies: 32,
        },
        clock.clone(),
    );
    fx.step();

    // Begin macro with whole-action parent deadline = now + 50ms, and install a long joint child
    // moving J1 from 0.0 -> +0.40 rad (child timeout = 10s >> parent deadline).
    let mut begin = BeginMacroSpec::new(MacroKind::Place, BOOT);
    begin.macro_deadline = Some(fx.now() + Duration::from_millis(50));
    begin.timeout_code = armd::safety::BoundedText::new("PLACE_TIMEOUT");
    let r_b = b
        .submit(
            ClientId(1),
            1,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::BeginMacro(begin)),
        )
        .unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let parent = fx.active().unwrap();
    let _ = drain_all(&mut b);

    let snap = snap_of(&fx);
    let mut target = snap.commanded_positions.clone();
    target[0] += 0.40;
    let max_vel: Vec<f32> = snap.env.planning_limits(None).iter().map(|l| l.max_velocity).collect();
    let c = ChildSpec {
        ticket: ChildTicket { parent, child_seq: 1 },
        timeout_s: 10.0,
        timeout_code: "CHILD_TIMEOUT",
        contact: None,
    };
    let slot = workspace_rt_support::certified_joint_child(&snap, &target, &max_vel, 0.2, None, c);
    submit_child(&mut b, ClientId(1), 2, auth(&fx), fx.now() + DEFAULT_ACTION_DEADLINE, BOOT, slot, true).unwrap();
    // Tick 1 (t = 20ms, before 50ms parent deadline): installs child and advances one step.
    assert!(fx.step().command.unwrap().1.is_ok());
    let _ = drain_all(&mut b);
    // Tick 2 (t = 40ms, still before 50ms parent deadline): advances cleanly while alive.
    let rep_mid = fx.step();
    assert!(rep_mid.ended.is_none());
    let q_before_expiry = fx.core.commanded_positions.clone();
    let written_before_expiry = drv.last_written.lock().unwrap().clone();
    assert!(
        q_before_expiry[0] > INSPECT[0] + 1e-4,
        "child must be actively advancing before parent deadline: q0={} inspect={}",
        q_before_expiry[0],
        INSPECT[0]
    );
    assert!(
        (written_before_expiry[0] - q_before_expiry[0]).abs() < 1e-5,
        "pre-expiry bus write matches commanded pose"
    );

    // Tick 3 (t = 60ms > 50ms parent deadline): pre-output parent expiry MUST fire BEFORE
    // trajectory stepping and BEFORE bus TX -> ZERO reference advance, stationary hold written,
    // and macro terminates with PLACE_TIMEOUT in THAT tick!
    let rep_exp = fx.step();
    assert_eq!(
        rep_exp.ended,
        Some((parent, Outcome::Failed("PLACE_TIMEOUT"))),
        "expired parent must end with PLACE_TIMEOUT once hold write is accepted"
    );
    assert!(
        (fx.core.commanded_positions[0] - q_before_expiry[0]).abs() < 1e-6,
        "M3 violation: reference advanced after parent deadline! before={} after={}",
        q_before_expiry[0],
        fx.core.commanded_positions[0]
    );
    assert!(
        fx.core.commanded_velocities.iter().all(|v| v.abs() < 1e-6),
        "M3 violation: velocities must be zeroed on expired parent tick: {:?}",
        fx.core.commanded_velocities
    );
    let written_on_expiry = drv.last_written.lock().unwrap().clone();
    assert!(
        (written_on_expiry[0] - q_before_expiry[0]).abs() < 1e-6,
        "M3 violation: driver transmitted a post-deadline motion target! before={} written={}",
        q_before_expiry[0],
        written_on_expiry[0]
    );
    let reps = drain_all(&mut b);
    assert!(reps.iter().any(|(_, r)| matches!(
        r,
        Reply::Terminal { request, action, outcome: Outcome::Failed("PLACE_TIMEOUT"), .. }
            if *request == r_b && *action == parent
    )));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r2_m6_multiview_measurement_published_before_terminal_on_both_owners() {
    // M6: on BOTH Legacy and Executor owners, `record_action_measurement(id, value)` before
    // terminal commit MUST populate `obs.action.measurement` (and `obs.previous_action.measurement`
    // if a subsequent action starts) BEFORE the terminal is delivered via `TerminalBroadcaster`,
    // `subscribe_telemetry`, `sup.observation()`, and `sup.get_observation()`.
    let payload = json!({
        "method": "motion_stereo",
        "table_z_m": 0.01,
        "objects": [{"label": "mug", "height_m": 0.085, "views_used": 3}]
    });

    // --- 1) Legacy owner ---
    {
        let cfg = ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
            inner.tick(DT);
        }
        sup.start_dispatcher().unwrap();
        let delivered = Arc::new(Mutex::new(Vec::<armd::ArmObservation>::new()));
        let delivered_sink = Arc::clone(&delivered);
        let _sub = sup.test_subscribe_action_terminals(move |obs| {
            delivered_sink.lock().unwrap().push(obs.clone());
            true
        });

        let id = {
            let mut inner = sup.inner().write().await;
            let ep = inner.safety.epoch_id();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::begin_orchestrated_action(a, "measure_multiview", None, ep).unwrap()
        };
        sup.record_action_measurement(id, payload.clone()).await;
        {
            let mut inner = sup.inner().write().await;
            inner.finish_macro(id, "done", None, None, None, None);
        }
        sup.tick(DT).await;

        let deadline = Instant::now() + Duration::from_secs(3);
        let term = loop {
            if let Some(obs) = delivered
                .lock()
                .unwrap()
                .iter()
                .find(|o| o.action.as_ref().is_some_and(|a| a.id == id))
                .cloned()
            {
                break obs;
            }
            assert!(Instant::now() < deadline, "legacy terminal not delivered");
            tokio::time::sleep(Duration::from_millis(5)).await;
        };
        assert_eq!(
            term.action.as_ref().and_then(|a| a.measurement.as_ref()),
            Some(&payload),
            "legacy terminal must carry action.measurement"
        );
        let obs = sup.observation().await.unwrap();
        assert_eq!(obs.action.as_ref().and_then(|a| a.measurement.as_ref()), Some(&payload));
        let obs2 = sup.get_observation().await;
        assert_eq!(obs2.action.as_ref().and_then(|a| a.measurement.as_ref()), Some(&payload));
    }

    // --- 2) Executor owner ---
    {
        let cfg = ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
            inner.tick(DT);
        }
        sup.start_dispatcher().unwrap();
        let handle = sup
            .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                Duration::from_millis(20),
            ))
            .await
            .unwrap();
        sup.register_ws_connection(88).await.unwrap();
        sup.register_ws_connection(89).await.unwrap();
        let sink_fired = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let sink_fired_c = Arc::clone(&sink_fired);
        handle.attach_external_reply_sink(Arc::new(move |_cid, reply| {
            if matches!(reply, Reply::Terminal { outcome: Outcome::Completed, .. }) {
                sink_fired_c.store(true, std::sync::atomic::Ordering::Release);
            }
            armd::rt_core::broker::DeliveryDecision::Delivered
        }));

        let delivered = Arc::new(Mutex::new(Vec::<armd::ArmObservation>::new()));
        let delivered_sink = Arc::clone(&delivered);
        let _sub = sup.test_subscribe_action_terminals(move |obs| {
            delivered_sink.lock().unwrap().push(obs.clone());
            true
        });
        let mut tel_rx = sup.subscribe_telemetry().unwrap();

        let wait_pub = Instant::now() + Duration::from_secs(3);
        while sup.hub().published_seq() == 0 {
            assert!(Instant::now() < wait_pub);
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 88;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let boot = handle.boot();
        let mut spec = BeginMacroSpec::new(MacroKind::MeasureMultiview, boot);
        spec.admission_request_id = adm.request_id;
        let (id, _) = armd::macro_action::begin_macro_executor(
            &sup,
            &snap.stamp,
            spec,
            Instant::now() + DEFAULT_ACTION_DEADLINE,
        )
        .await
        .unwrap();

        // Publish sidecar measurement BEFORE finishing the macro (exact measure_multiview.rs:2637 order).
        sup.record_action_measurement(id, payload.clone()).await;

        // Even before terminal commit, `sup.observation()` reflects the recorded measurement on the running action.
        let running_obs = sup.observation().await.unwrap();
        assert_eq!(
            running_obs.action.as_ref().and_then(|a| a.measurement.as_ref()),
            Some(&payload),
            "executor observation must reflect action.measurement immediately after record_action_measurement"
        );

        let ctx = armd::macro_action::MacroCtx {
            sup: sup.clone(),
            id,
            stamp: adm,
            deadline: Instant::now() + Duration::from_secs(30),
            phase_timeout_s: 30.0,
            timeout_code: "MEASURE_TIMEOUT",
            timeout_message: String::new(),
        };
        ctx.finish(
            armd::rt_core::requests::actions::FinishState::Done,
            None,
            None,
            None,
            None,
            HeldUpdate::Unchanged,
        )
        .await;

        // Wait for TerminalBroadcaster to deliver the terminal observation for `id`.
        let deadline = Instant::now() + Duration::from_secs(5);
        let term = loop {
            if let Some(obs) = delivered
                .lock()
                .unwrap()
                .iter()
                .find(|o| o.action.as_ref().is_some_and(|a| a.id == id))
                .cloned()
            {
                break obs;
            }
            assert!(Instant::now() < deadline, "executor terminal not delivered");
            tokio::time::sleep(Duration::from_millis(5)).await;
        };
        assert_eq!(
            term.action.as_ref().map(|a| (a.kind.as_str(), a.state.as_str())),
            Some(("measure_multiview", "done"))
        );
        assert_eq!(
            term.action.as_ref().and_then(|a| a.measurement.as_ref()),
            Some(&payload),
            "M6: executor terminal observation MUST carry action.measurement before delivery"
        );

        // `sup.observation()`, `sup.get_observation()`, and telemetry stream must ALL carry it.
        let obs = sup.observation().await.unwrap();
        assert_eq!(obs.action.as_ref().and_then(|a| a.measurement.as_ref()), Some(&payload));
        let obs2 = sup.get_observation().await;
        assert_eq!(obs2.action.as_ref().and_then(|a| a.measurement.as_ref()), Some(&payload));
        let mut saw_tel_measurement = false;
        while let Ok(o) = tel_rx.try_recv() {
            if o.action.as_ref().is_some_and(|a| a.id == id && !a.is_running() && a.measurement.as_ref() == Some(&payload)) {
                saw_tel_measurement = true;
            }
        }
        assert!(saw_tel_measurement, "telemetry stream must also carry action.measurement on executor");

        // Starting a subsequent action pushes `id` to `previous_action`; measurement must remain attached!
        let mut adm2 = sup.capture_admission_stamp();
        adm2.connection_id = 89;
        let snap2 = ActionSnapshot::capture(&sup, adm2, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let mut spec2 = BeginMacroSpec::new(MacroKind::Grasp, boot);
        spec2.admission_request_id = adm2.request_id;
        let (id2, _) = armd::macro_action::begin_macro_executor(
            &sup,
            &snap2.stamp,
            spec2,
            Instant::now() + DEFAULT_ACTION_DEADLINE,
        )
        .await
        .unwrap();
        assert_ne!(id2, id);
        let wait_prev = Instant::now() + Duration::from_secs(3);
        let obs_after = loop {
            let o = sup.observation().await.unwrap();
            if o.action.as_ref().is_some_and(|a| a.id == id2) {
                break o;
            }
            assert!(Instant::now() < wait_prev);
            tokio::time::sleep(Duration::from_millis(5)).await;
        };
        assert_eq!(
            obs_after.previous_action.as_ref().and_then(|a| a.measurement.as_ref()),
            Some(&payload),
            "previous_action.measurement must remain attached on executor after next action starts"
        );

        handle.stop_and_join();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r3_m4_replay_pose_change_during_planning_refused_never_installs_unswept_curve() {
    // Round 3 M4: if commanded_positions changes while replay planning runs off-thread,
    // BOTH Legacy and Executor `MacroCtx::install_replay_child` MUST compare against the
    // prepared approach's original start (`plan.input.start` / `plan.prepared_approach.start`)
    // and refuse with `PLAN_STALE` — NEVER substituting a newer snapshot's start or rebuilding
    // an unswept curve at commit. After re-planning from the new pose, the freshly fitted &
    // swept approach commits and completes cleanly. Also proves unswept approaches are refused
    // when workspace policy is active.
    let tmp = tempfile::tempdir().unwrap();
    let mut frame0 = INSPECT;
    frame0[0] += 0.14;
    let mut frames = Vec::new();
    for k in 0..=20 {
        let f = k as f32 / 20.0;
        let mut q = frame0.to_vec();
        q[0] -= 0.05 * f;
        frames.push(armd::recording::RecordFrame {
            timestamp: 10.0 + k as f64 * 0.02,
            observation_state: q.clone(),
            action: q,
        });
    }
    armd::recording::write_frames_to_parquet(&tmp.path().join("ep_r3_m4.parquet"), &frames)
        .unwrap();

    // --- 1) Legacy owner: pose drifts during off-thread planning -> PLAN_STALE ---
    {
        let cfg = ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        assert!(cfg.workspace.is_some());
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_lease_enabled(false).await;
        let (parent_id, ws_rev, cal_rev, epoch, adm) = {
            let mut inner = sup.inner().write().await;
            inner.episodes = armd::recording::EpisodeStore::new(Some(tmp.path().to_path_buf()));
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
            inner.tick(DT);
            let env = armd::rt_core::requests::actions::ActionPrepEnv::from_inner(&inner);
            sup.hub().update_prep_env(Arc::new(env));
            let ep = inner.safety.epoch_id();
            let ws_rev = inner.workspace_revision;
            let cal_rev = inner.calibration_revision;
            let adm = inner.current_admission_stamp();
            let a2 = inner.check_admission(adm).unwrap();
            let id = SupervisorInner::begin_sequence_action(a2, None, ep).unwrap();
            (id, ws_rev, cal_rev, ep, adm)
        };
        let ctx = armd::macro_action::MacroCtx {
            sup: sup.clone(),
            id: parent_id,
            stamp: adm,
            deadline: Instant::now() + Duration::from_secs(30),
            phase_timeout_s: 20.0,
            timeout_code: "SEQUENCE_TIMEOUT",
            timeout_message: String::new(),
        };
        // Plan replay off-thread at INSPECT (`Q_old`).
        let snap_old = ctx.snapshot(ctx.deadline).await.unwrap();
        let req_r = armd::replay::ReplayRequest {
            episode: "ep_r3_m4".into(),
            speed: 1.0,
            gripper: false,
            tag: None,
            allow_stale: false,
        };
        let input_old = snap_old.replay_input(req_r.clone(), epoch).unwrap();
        let plan_old = armd::replay::plan(input_old).unwrap();
        assert!(
            plan_old.prepared_approach.as_ref().is_some_and(|a| a.workspace_swept),
            "off-thread replay plan must record workspace_swept = true"
        );
        // Simulate commanded pose changing to `Q_new` while planning ran!
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions[0] += 0.08;
            inner.measured_positions[0] += 0.08;
            inner.target_positions[0] += 0.08;
            inner.tick(DT);
        }
        let err = ctx
            .install_replay_child("replay", plan_old, Some(ws_rev), Some(cal_rev))
            .await
            .expect_err("Legacy install_replay_child MUST refuse PLAN_STALE when pose changed during planning");
        assert!(
            matches!(err, armd::macro_action::Stop::Fail(ref code, _) if code == "PLAN_STALE"),
            "expected PLAN_STALE on legacy owner, got {err:?}"
        );
        assert!(
            sup.inner().read().await.active_trajectory.is_none(),
            "no unswept curve may be installed on legacy owner"
        );
    }

    // --- 2) Executor owner: pose moves via child motion during off-thread planning -> PLAN_STALE ---
    {
        let cfg = ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        assert!(cfg.workspace.is_some());
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.episodes = armd::recording::EpisodeStore::new(Some(tmp.path().to_path_buf()));
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
            inner.tick(DT);
            let env = armd::rt_core::requests::actions::ActionPrepEnv::from_inner(&inner);
            sup.hub().update_prep_env(Arc::new(env));
        }
        let handle = sup
            .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                Duration::from_millis(5),
            ))
            .await
            .unwrap();
        sup.register_ws_connection(91).await.unwrap();
        handle.attach_external_reply_sink(Arc::new(|_cid, _reply| {
            armd::rt_core::broker::DeliveryDecision::Delivered
        }));
        let wait_pub = Instant::now() + Duration::from_secs(3);
        while sup.hub().published_seq() == 0 {
            assert!(Instant::now() < wait_pub);
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 91;
        let snap0 = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let ws_rev = snap0.owner.authority.config_revision;
        let cal_rev = snap0.owner.calibration_revision;
        let epoch = snap0.owner.authority.epoch;
        let mut begin = BeginMacroSpec::new(MacroKind::Sequence, handle.boot());
        begin.admission_request_id = adm.request_id;
        let (parent_id, _) = armd::macro_action::begin_macro_executor(
            &sup,
            &snap0.stamp,
            begin,
            Instant::now() + DEFAULT_ACTION_DEADLINE,
        )
        .await
        .unwrap();
        let ctx = armd::macro_action::MacroCtx {
            sup: sup.clone(),
            id: parent_id,
            stamp: adm,
            deadline: Instant::now() + Duration::from_secs(30),
            phase_timeout_s: 20.0,
            timeout_code: "SEQUENCE_TIMEOUT",
            timeout_message: String::new(),
        };

        // Plan replay off-thread at INSPECT (`Q_old`).
        let snap_old = ctx.snapshot(ctx.deadline).await.unwrap();
        let req_r = armd::replay::ReplayRequest {
            episode: "ep_r3_m4".into(),
            speed: 1.0,
            gripper: false,
            tag: None,
            allow_stale: false,
        };
        let input_old = snap_old.replay_input(req_r.clone(), epoch).unwrap();
        let plan_old = armd::replay::plan(input_old).unwrap();

        // While `plan_old` was prepared for `Q_old`, move the arm to `Q_new` via a real child!
        let mut q_new = snap_old.commanded_positions.clone();
        q_new[0] += 0.08;
        let limits = snap_old.env.planning_limits(Some(0.8));
        ctx.install_joint_child("drift", q_new.clone(), limits, true, Some(ws_rev), Some(cal_rev))
            .await
            .expect("drift child must complete");
        let q_at_new = sup.get_observation().await.positions;
        assert!((q_at_new[0] - q_new[0]).abs() < 2e-3);

        // Now call `install_replay_child` with the stale `plan_old` -> MUST refuse `PLAN_STALE`
        // (even though `install_replay_child` captures a fresh snapshot at `Q_new` internally!).
        let err = ctx
            .install_replay_child("replay", plan_old, Some(ws_rev), Some(cal_rev))
            .await
            .expect_err("Executor install_replay_child MUST refuse PLAN_STALE when pose moved during planning");
        assert!(
            matches!(err, armd::macro_action::Stop::Fail(ref code, _) if code == "PLAN_STALE"),
            "expected PLAN_STALE on executor owner, got {err:?}"
        );
        // Arm must NOT have moved along any unswept curve!
        let q_after_refusal = sup.get_observation().await.positions;
        assert!(
            (q_after_refusal[0] - q_new[0]).abs() < 2e-3,
            "refused stale replay must not move arm from Q_new"
        );

        // Re-plan off-thread from fresh `Q_new` -> newly fitted & swept curve commits & completes!
        let snap_fresh = ctx.snapshot(ctx.deadline).await.unwrap();
        let input_fresh = snap_fresh.replay_input(req_r, epoch).unwrap();
        let plan_fresh = armd::replay::plan(input_fresh).unwrap();
        assert!(plan_fresh.prepared_approach.as_ref().is_some_and(|a| a.workspace_swept));
        ctx.install_replay_child("replay", plan_fresh, Some(ws_rev), Some(cal_rev))
            .await
            .expect("re-planned & re-swept replay from Q_new must succeed");

        ctx.finish(
            armd::rt_core::requests::actions::FinishState::Done,
            None,
            None,
            None,
            None,
            HeldUpdate::Unchanged,
        )
        .await;
        handle.stop_and_join();
    }

    // --- 3) Direct RT check: unswept approach with active workspace -> PLAN_STALE ---
    {
        let (mut fx, mut b, _clock, _stop) = fixture();
        assert!(fx.core.workspace_policy().is_some());
        let start = fx.core.commanded_positions.clone();
        let mut first = start.clone();
        first[0] += 0.05;
        let mut slot = PlanSlot::default();
        for k in 0..=10 {
            let mut q = first.clone();
            q[0] += 0.01 * (k as f32 / 10.0);
            slot.path.push(&q, k as f64).unwrap();
        }
        let unswept = armd::replay::PreparedReplayApproach::from_endpoints(
            &start, &first, 0.25, None, false,
        )
        .unwrap();
        slot.replay_approach = Some(unswept);
        let tool_digest =
            armd::rt_core::ops::tool_digest_hash(&fx.core.config.active_tool.config_digest);
        slot.primitive = armd::rt_core::ops::Primitive::Action(
            armd::rt_core::requests::actions::StagedAction::Replay {
                child: None,
                dof: start.len() as u8,
                start: unswept.start,
                episode: armd::rt_core::ops::EpisodeRef::new("ep_unswept").unwrap(),
                speed: 1.0,
                gripper: false,
                sample_dt: 0.02,
                duration_s: 0.2,
                power_scale: None,
                approach_duration_s: 0.25,
                approach_power_scale: None,
                tool_digest,
            },
        );
        let req = submit_slot_prepared(
            &mut b,
            ClientId(1),
            1,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            PreparedActionKind::Replay,
            BOOT,
            slot,
            true,
            None,
            None,
        )
        .unwrap();
        let rep = fx.step();
        assert_eq!(
            rep.command,
            Some((req, Err("PLAN_STALE"))),
            "unswept PreparedReplayApproach must be refused PLAN_STALE when workspace policy is active"
        );
        assert!(fx.core.active_trajectory.is_none());
    }
}

#[derive(Clone)]
struct RecordingHoldDriver {
    q: Arc<Mutex<Vec<f32>>>,
    written: Arc<Mutex<Vec<(Vec<f32>, Vec<f32>)>>>,
    read_sleep_ms: Arc<std::sync::atomic::AtomicU64>,
    /// When `Some((limit, step))`, once `set_tx_release_deadline(Some(cap))` installs a cutoff
    /// `<= limit`, the next `gripper_pos_force_info()` inside `mit.rs:823`'s final driver lock
    /// advances `clock` by `step` (simulating a deadline falling inside the TX critical section).
    bump_when_cutoff_le: Arc<Mutex<Option<(Instant, Duration)>>>,
    armed_cutoff: Arc<Mutex<Option<Instant>>>,
    clock: Option<VirtualClock>,
}

impl RecordingHoldDriver {
    fn new(init_q: &[f32], clock: Option<VirtualClock>) -> Self {
        Self {
            q: Arc::new(Mutex::new(init_q.to_vec())),
            written: Arc::new(Mutex::new(Vec::new())),
            read_sleep_ms: Arc::new(std::sync::atomic::AtomicU64::new(0)),
            bump_when_cutoff_le: Arc::new(Mutex::new(None)),
            armed_cutoff: Arc::new(Mutex::new(None)),
            clock,
        }
    }

    fn now(&self) -> Instant {
        self.clock.as_ref().map_or_else(Instant::now, VirtualClock::now)
    }

    fn clear_writes(&self) {
        self.written.lock().unwrap().clear();
    }

    fn last_write(&self) -> (Vec<f32>, Vec<f32>) {
        self.written
            .lock()
            .unwrap()
            .last()
            .cloned()
            .expect("driver must have recorded at least one write")
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_sequence_terminal_reports_phase_ms() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig {
        collision: None,
        ..ArmConfig::rebot_dm()
    }));
    sup.set_lease_enabled(false).await;
    let sequence_id = {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        let stamp = inner.current_admission_stamp();
        SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
        inner.tick(DT);
        armd::sequences::save(
            &mut inner,
            &json!({"name": "phase_ms", "steps": [{"type": "wait", "s": 0.04}]}),
        )
        .unwrap()
        .0
        .id
    };
    sup.start_dispatcher().unwrap();
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    handle.attach_external_reply_sink(Arc::new(|_, _| DeliveryDecision::Delivered));
    let (terminal_tx, mut terminal_rx) = tokio::sync::mpsc::unbounded_channel();
    let _subscription = sup.test_subscribe_action_terminals(move |obs| {
        if let Some(action) = &obs.action {
            let _ = terminal_tx.send(action.clone());
        }
        true
    });
    sup.register_ws_connection(1).await.unwrap();
    let mut stamp = sup.capture_admission_stamp();
    stamp.connection_id = 1;
    let snapshot = ActionSnapshot::capture(&sup, stamp, Instant::now() + DEFAULT_ACTION_DEADLINE)
        .await
        .unwrap();
    let plan = armd::sequences::prepare_run_from_snapshot(
        &snapshot,
        &json!({"id": sequence_id, "repeat": 2}),
        snapshot.owner.authority.epoch,
        true,
    )
    .unwrap();
    let (id, _) = armd::sequences::begin_executor(&sup, stamp, plan).await.unwrap();
    let terminal = tokio::time::timeout(Duration::from_secs(3), terminal_rx.recv())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(terminal.id, id);
    assert_eq!(terminal.state, "done");
    assert_eq!(
        terminal.phase_ms.keys().map(String::as_str).collect::<Vec<_>>(),
        ["done", "start", "wait"],
    );
    assert_eq!(terminal.phase_ms["done"], 0);
    assert!(terminal.phase_ms["wait"] >= 80, "{:?}", terminal.phase_ms);
    handle.stop_and_join();
}

#[test]
fn executor_sequence_phase_ms_closes_at_owner_cancellation() {
    use armd::rt_core::action_diag::{ActionDiagKind, ActionDiagPatch, ShortLabel};

    let (_publish, hub) = armd::rt_core::publish::state_channel(7);
    let boot = Instant::now();
    hub.set_boot_instant(boot);
    let phase = |name, ms| {
        hub.push_action_diag(ActionDiagPatch {
            action_id: 1,
            kind: ActionDiagKind::Phase {
                phase: ShortLabel::new_truncated(name),
                progress: 0.0,
                iteration: None,
                error_px: None,
                at: boot + Duration::from_millis(ms),
            },
        })
        .unwrap();
    };
    phase("wait", 12);
    phase("wait", 16);
    phase("pose", 22);
    hub.record_action_terminal_cutoff_rt(1, Duration::from_millis(38));
    phase("replay", 42);

    let mut cancelled = serde_json::from_value::<armd::motion::ActionStatus>(json!({
        "id": 1, "kind": "sequence", "state": "cancelled", "phase": "start",
        "progress": 0.0, "started_at": 0.005, "finished_at": 0.038,
    }))
    .unwrap();
    hub.seal_and_attach_action_diag_to_action(&mut cancelled);
    assert_eq!(cancelled.phase.as_deref(), Some("pose"));
    assert_eq!(
        cancelled.phase_ms,
        [("pose".into(), 16), ("start".into(), 7), ("wait".into(), 10)].into(),
    );

    hub.record_action_terminal_cutoff_rt(2, Duration::from_millis(20));
    let mut before_first_step = serde_json::from_value::<armd::motion::ActionStatus>(json!({
        "id": 2, "kind": "sequence", "state": "cancelled", "phase": "start",
        "progress": 0.0, "started_at": 0.005, "finished_at": 0.020,
    }))
    .unwrap();
    hub.seal_and_attach_action_diag_to_action(&mut before_first_step);
    assert_eq!(before_first_step.phase_ms, [("start".into(), 15)].into());
}
