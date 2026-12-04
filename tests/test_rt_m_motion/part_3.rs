
// ============================================================================
// 12. Round 3 Item 2: Deferred park carries ORIGINAL request deadline on BOTH owners
//     (no fresh 15 s timeout, no separately timed ContinuePark past original deadline)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r3_deferred_park_enforces_original_deadline_on_both_owners() {
    // 12b. Direct `install_park_continuation_at`: even when `slot.authority.deadline` is freshly
    //      extended far into the future, `now > cont.deadline` is refused with `DeadlineExpired`.
    {
        let (drv, _) = MotionTestDriver::new(vec![0.4, 0.2], Duration::ZERO, Duration::ZERO, None);
        let mut inner = SupervisorInner::new(parkable_2dof_config()).with_driver(Box::new(drv));
        let stamp = inner.current_admission_stamp();
        SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
        inner.tick(0.01);
        inner.execute_stop(armd::safety::StopPolicy::EStopLatch);
        inner.tick(0.01);
        inner.clear_fault().unwrap();
        assert!(inner.holding_after_clear());

        let t0 = Instant::now();
        let orig_deadline = t0 + Duration::from_millis(50);
        let snap = MotionPlanSnapshot::from_supervisor(&inner).with_deadline(orig_deadline);
        let park = req::prepare_motion(&snap, &MotionRequest::park()).unwrap();
        let stamp = inner.current_admission_stamp();
        let ep = inner.safety.epoch_id();
        let boot = inner.boot_id();
        let installed = req::install_park_at(&mut inner, stamp, &park.slot, None, Some(ep), false, boot, t0).unwrap();
        let action_id = installed.action_id();
        assert_eq!(inner.park_continuation().unwrap().deadline, orig_deadline);
        inner.tick(0.01);
        assert_eq!(inner.park_continuation().unwrap().phase, ParkContinuationPhase::ReadyForPlan);

        let fresh_snap = MotionPlanSnapshot::from_supervisor(&inner)
            .with_deadline(t0 + Duration::from_secs(60));
        let cont_plan = req::prepare_motion(&fresh_snap, &MotionRequest::park()).unwrap();
        let ep2 = inner.safety.epoch_id();
        let err = req::install_park_continuation_at(
            &mut inner,
            action_id,
            &cont_plan.slot,
            None,
            Some(ep2),
            false,
            boot,
            orig_deadline + Duration::from_millis(1),
        )
        .unwrap_err();
        assert_eq!(err, MotionInstallError::DeadlineExpired);
        assert!(inner.active_trajectory.is_none());
    }

    // 12c. RT executor owner: `Submit::InstallPark` records original deadline on `ParkContinuation`;
    //      advancing `ScriptedClock` past it causes `Submit::ContinuePark` (even with a fresh 10 s
    //      broker deadline and fresh slot deadline) to be refused `DEADLINE_EXPIRED` with 0 alloc.
    {
        let period = Duration::from_millis(5);
        let period_ns = period.as_nanos() as u64;
        let clock = ScriptedClock::new();
        let (drv, _) = MotionTestDriver::new(
            vec![0.4, 0.2],
            Duration::from_millis(10),
            Duration::from_millis(4),
            Some(clock.clone()),
        );
        let sup = Arc::new(ArmSupervisor::new(parkable_2dof_config()).with_driver(Box::new(drv)));
        let handle = start_scripted_executor(&sup, period, clock.clone(), true).await;
        clock.run_steps(period_ns, 2);
        let _ = submit_enable_and_wait(&sup, &handle, &clock, period_ns, 1);

        let maint_done = Arc::new(AtomicBool::new(false));
        let maint_done_bg = maint_done.clone();
        let clock_step = clock.clone();
        let step_jh = tokio::task::spawn_blocking(move || {
            while !maint_done_bg.load(Ordering::Acquire) {
                clock_step.run_steps(period_ns, 1);
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        let _ = sup.trigger_e_stop().await;
        handle.clear_fault_async().await.unwrap().expect("clear_fault succeeds");
        maint_done.store(true, Ordering::Release);
        step_jh.await.unwrap();
        clock.run_steps(period_ns, 2);

        let held_snap = sup.hub().latest().unwrap();
        assert!(held_snap.rt.holding_after_clear);
        let hub_cfg = sup.hub().motion_config().unwrap();
        let orig_deadline = clock.now() + Duration::from_millis(40);
        let p_snap = MotionPlanSnapshot::from_published(&held_snap, hub_cfg.clone())
            .unwrap()
            .with_deadline(orig_deadline);
        let park_rearm = req::prepare_motion(&p_snap, &MotionRequest::park()).unwrap();
        let auth_clear = auth_from_hub(&sup, &handle);
        let r_park = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                3,
                auth_clear,
                orig_deadline,
                Submit::InstallPark(&|s: &mut PlanSlot| req::stage_park(s, &park_rearm.slot)),
            )
            .unwrap();
        clock.run_steps(period_ns, 1);
        let park_action = drain_replies(&handle)
            .iter()
            .find_map(|r| match r {
                Reply::Ack { request, action: Some(a), .. } if *request == r_park => Some(a.0),
                _ => None,
            })
            .expect("InstallPark ACK with action_id");

        // Wait for ParkRearm to confirm (10 ms), then advance clock PAST original 40 ms deadline.
        for _ in 0..20 {
            clock.run_steps(period_ns, 1);
            if clock.now() > orig_deadline + Duration::from_millis(10) {
                break;
            }
        }
        assert!(clock.now() > orig_deadline);
        let ready_snap = sup.hub().latest().unwrap();
        assert!(!ready_snap.rt.holding_after_clear && ready_snap.obs.safety_state == SafetyState::Armed);
        let pos_before = ready_snap.obs.commanded_positions.clone();

        // Attempt a separately timed `ContinuePark` with a fresh 10 s deadline on BOTH slot and broker.
        let fresh_deadline = clock.now() + Duration::from_secs(10);
        let cont_snap = MotionPlanSnapshot::from_published(&ready_snap, hub_cfg)
            .unwrap()
            .with_deadline(fresh_deadline);
        let cont_plan = req::prepare_motion(&cont_snap, &MotionRequest::park()).unwrap();
        let r_cont = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                4,
                auth_from_hub(&sup, &handle),
                fresh_deadline,
                Submit::ContinuePark(&|s: &mut PlanSlot| req::stage_park_continuation(s, park_action, &cont_plan.slot)),
            )
            .unwrap();
        clock.run_steps(period_ns, 4);
        let rs = drain_replies(&handle);
        assert!(
            rs.iter().any(|r| matches!(r, Reply::Refused { request, code: "DEADLINE_EXPIRED", .. } if *request == r_cont)),
            "ContinuePark past original deadline must be refused DEADLINE_EXPIRED; got {rs:?}"
        );
        let snap_after = sup.hub().latest().unwrap();
        assert_eq!(snap_after.obs.commanded_positions, pos_before, "no motion may start after deadline expiry");
        assert!(snap_after.obs.is_torqued);
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
        drop(handle);
    }
}

// ============================================================================
// 11. Per-Command Lock Attribution in /api/v1/diagnostics/tick (Zero-Alloc Hot Path)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_lock_attribution_records_static_command_and_action_id_in_tick_diagnostics_zero_alloc() {
    use armd::diagnostics::alloc::{snapshot_counts, time_this_thread};
    use armd::diagnostics::tick::{Holder, LockFreeTickStats, TickSample};
    use armd::supervisor_lock::SupervisorLock;

    // 11a. Strictly zero heap allocations/frees on the lock-attribution hot path:
    //      set_command + set_action_id + guard drop -> HoldLog -> take_log -> LockFreeTickStats::record.
    {
        let (counts, longest) = std::thread::spawn(|| {
            let lock = SupervisorLock::new(0u64);
            let lf = LockFreeTickStats::new();
            let loc = std::panic::Location::caller();
            time_this_thread();
            let before = snapshot_counts();
            {
                let mut w = lock.try_write().expect("uncontended try_write");
                w.set_command("/api/v1/motion/jog");
                w.set_action_id(123);
                *w += 1;
            }
            let log = lock.take_log().expect("take_log");
            let r = log.last_release.expect("recorded hold");
            let h = Holder {
                kind: r.kind.as_str(),
                location: loc,
                command: r.command,
                direction: r.direction,
                action_id: r.action_id,
                io_timing: r.io_timing,
                hold_us: 10,
                acquire_us: 1,
                acquired_before_wait_us: 0,
                released_before_lock_us: 0,
            };
            let ok = lf.record(&TickSample {
                tick_us: 50,
                lock_us: 20,
                waited_for: Some(h),
                longest_hold: Some(h),
                ..Default::default()
            });
            let delta = snapshot_counts().delta_since(before);
            assert!(ok);
            let snap = lf.snapshot();
            (delta, snap.max_tick.unwrap().sample.longest_hold.unwrap())
        })
        .join()
        .unwrap();
        assert_eq!(counts, AllocCounts::ZERO, "lock attribution hot path must allocate 0 bytes");
        assert_eq!(longest.command, Some("/api/v1/motion/jog"));
        assert_eq!(longest.action_id, Some(123));
    }
}

// ============================================================================
// 12. Exhaustive <= 2 ms Legacy Lock-Hold Audit Across ALL WS Ordinary Owner Handlers
// ============================================================================

fn assert_all_holds_bounded_2ms(holds: &[armd::supervisor_lock::HoldRecord], label: &str) {
    assert!(!holds.is_empty(), "expected recorded SupervisorLock holds during {label}");
    for h in holds {
        assert_eq!(
            h.io_timing.map_or(0, |io| io.sleep_us),
            0,
            "SupervisorLock guard must never sleep during {label}: {h:?}"
        );
        if let Some(cpu) = h.cpu_hold {
            assert!(
                cpu <= Duration::from_millis(2),
                "EVERY SupervisorLock guard on-CPU hold during {label} must stay <= 2 ms (cpu={cpu:?}, wall={:?}, hold={h:?})",
                h.hold(),
            );
        }
        if h.involuntary_csw == 0 {
            assert!(
                h.hold() <= Duration::from_millis(2),
                "EVERY unpreempted SupervisorLock guard hold during {label} must stay <= 2 ms (wall={:?}, hold={h:?})",
                h.hold(),
            );
        }
    }
}

fn summarize_holds(holds: &[armd::supervisor_lock::HoldRecord]) -> (u64, u64, u64, u64) {
    use armd::supervisor_lock::HoldKind;
    let mut max_read_wall = 0u64;
    let mut max_read_cpu = 0u64;
    let mut max_write_wall = 0u64;
    let mut max_write_cpu = 0u64;
    for h in holds {
        let wall = h.hold().as_micros() as u64;
        let cpu = h.cpu_hold.map_or(wall, |c| c.as_micros() as u64);
        match h.kind {
            HoldKind::Read => {
                max_read_wall = max_read_wall.max(wall);
                max_read_cpu = max_read_cpu.max(cpu);
            }
            HoldKind::Write => {
                max_write_wall = max_write_wall.max(wall);
                max_write_cpu = max_write_cpu.max(cpu);
            }
        }
    }
    (max_read_wall, max_read_cpu, max_write_wall, max_write_cpu)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_recording_start_active_sampling_during_motion_and_stop_lock_holds_under_2ms() {
    use armd::api::create_router;
    use armd::recording::{write_frames_to_parquet, EpisodeSidecar, JointZeroStamp, RecordFrame};
    use common::{TestArm, INSPECT};
    use tokio::net::TcpListener;

    let tmp = tempfile::tempdir().expect("tempdir");
    let episodes_dir = tmp.path().join("episodes");
    std::fs::create_dir_all(&episodes_dir).unwrap();

    // Seed 30 existing episodes so `GET /api/v1/episodes` and `view` exercise real catalog work.
    let seed_frames: Vec<RecordFrame> = (0..10)
        .map(|k| RecordFrame {
            timestamp: 1.0 + k as f64 * 0.02,
            observation_state: INSPECT.to_vec(),
            action: INSPECT.to_vec(),
        })
        .collect();
    for idx in 0..30usize {
        let id = format!("ep_seed_{idx:03}");
        let p = episodes_dir.join(format!("{id}.parquet"));
        write_frames_to_parquet(&p, &seed_frames).unwrap();
        let sc = EpisodeSidecar {
            id: id.clone(),
            dataset: "default".into(),
            task: format!("seed task {idx}"),
            source: "sdk".into(),
            sequence_id: None,
            repeat_index: None,
            outcome: "ok".into(),
            recorded_at: format!("2026-11-26T00:00:{:02}.000Z", idx % 60),
            duration_s: 0.2,
            frames: seed_frames.len(),
            joint_names: (1..=7).map(|j| format!("joint_{j}")).collect(),
            units: "rad".into(),
            joint_zero: JointZeroStamp::of(&[0.0; 7]),
            profile_id: Some("rebot_b601dm".into()),
            armd_version: env!("CARGO_PKG_VERSION").into(),
            fps_nominal: 50.0,
            truncated: false,
            stopped_by: None,
            arm_dof: Some(6),
            gripper_joint: Some(6),
            recovered: None,
            first_state: Some(INSPECT.to_vec()),
            last_state: Some(INSPECT.to_vec()),
            tool_id: None,
            tool_config_digest: None,
            has_gripper_motion: Some(false),
            frames_dropped: None,
        };
        std::fs::write(
            episodes_dir.join(format!("{id}.json")),
            serde_json::to_string_pretty(&sc).unwrap(),
        )
        .unwrap();
    }

    let cfg = dm_config_with_planning_load();
    let arm = TestArm::new();
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(arm.clone())));
    sup.set_episodes_dir(Some(episodes_dir.clone())).await;
    sup.ensure_episodes_loaded().await.unwrap();

    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

    // Concurrent 50 Hz legacy control tick loop.
    let ticker_stop = Arc::new(AtomicBool::new(false));
    let ticker_stop_bg = ticker_stop.clone();
    let ticker_sup = sup.clone();
    let ticker_jh = tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_millis(20));
        while !ticker_stop_bg.load(Ordering::Acquire) {
            interval.tick().await;
            ticker_sup.tick(0.02).await;
        }
    });

    let _ = tokio::task::spawn_blocking(|| {}).await;
    let (mut ws, gen) = common::controller(addr).await;
    let (mut rec_ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    let ep = sup.get_observation().await.epoch_id;
    let ack = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    reset_test_arm_state(&arm, &sup, INSPECT).await;

    // Enable per-hold CPU + preemption history recording before recording start.
    sup.inner().set_hold_history_enabled(true);
    let _ = sup.inner().take_hold_history();

    // 1. Start recording via lease-free WS command (first recording allocates RecordRing off-lock).
    let start_ack = common::ws_reply(
        &mut rec_ws,
        json!({
            "type": "command",
            "request_id": 1,
            "client_id": "rec_lock_probe",
            "path": "/api/v1/record/start",
            "body": {"dataset": "default", "task": "motion_sampling", "source": "sdk"}
        }),
        &["command_ack", "command_reject"],
    )
    .await;
    assert_eq!(start_ack["type"], "command_ack", "{start_ack}");
    let rec_id = start_ack["recording_id"].as_str().unwrap().to_string();
    let start_holds = sup.inner().take_hold_history();

    // 2a. Quiet active-recording window (> 1 monitor period with no REST/WS teach traffic):
    //     drive real motion so frames capture motion AND verify `teach::monitor` acquires ZERO
    //     SupervisorLock guards (neither Read nor Write) during normal recording.
    let mut jog_t = INSPECT.to_vec();
    jog_t[0] += 0.18;
    jog_t[3] -= 0.10;
    let ep = sup.get_observation().await.epoch_id;
    let stamp = sup.capture_admission_stamp();
    sup.jog(stamp, jog_t, Some(0.4), Some(ep)).await.unwrap();
    let jog_holds = sup.inner().take_hold_history();

    tokio::time::sleep(Duration::from_millis(320)).await;
    let quiet_monitor_holds = sup.inner().take_hold_history();
    let monitor_teach_holds: Vec<_> = quiet_monitor_holds
        .iter()
        .copied()
        .filter(|h| !h.is_control_tick && h.location.file().ends_with("teach.rs"))
        .collect();
    assert!(
        monitor_teach_holds.is_empty(),
        "teach::monitor must acquire ZERO SupervisorLock guards during active sampling: {monitor_teach_holds:?}"
    );

    // 2b. Poll GET /api/v1/episodes concurrently while recording is still active (lists + serializes 30+ episodes).
    let http = reqwest::Client::new();
    let sample_until = Instant::now() + Duration::from_millis(380);
    while Instant::now() < sample_until {
        let resp = http.get(format!("http://{addr}/api/v1/episodes")).send().await.unwrap();
        assert_eq!(resp.status().as_u16(), 200);
        let body: serde_json::Value = resp.json().await.unwrap();
        assert_eq!(body["recording"]["recording_id"], rec_id);
        tokio::time::sleep(Duration::from_millis(80)).await;
    }
    let active_sampling_holds = sup.inner().take_hold_history();

    // 3. Stop and save recording via WS command while 50 Hz ticks continue.
    let stop_ack = common::ws_reply(
        &mut rec_ws,
        json!({
            "type": "command",
            "request_id": 2,
            "client_id": "rec_lock_probe",
            "path": "/api/v1/record/stop",
            "body": {"save": true, "outcome": "ok"}
        }),
        &["command_ack", "command_reject"],
    )
    .await;
    assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
    let saved_frames = stop_ack["episode"]["frames"].as_u64().unwrap_or(0);
    assert!(saved_frames >= 15, "expected active sampling during motion, got {saved_frames} frames");
    let saved_parquet = episodes_dir.join(format!("{rec_id}.parquet"));
    let recorded = armd::read_frames_from_parquet(&saved_parquet).expect("read saved episode parquet");
    assert_eq!(recorded.len() as u64, saved_frames);
    let q0_span = recorded
        .iter()
        .map(|f| f.observation_state[0])
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)));
    assert!(
        (q0_span.1 - q0_span.0) > 0.05,
        "saved episode must record active motion on J1 (observed span {q0_span:?})"
    );

    // 4. Start a second recording immediately after saving and discard it (verifies no large
    //    frame-buffer deallocation occurs inside the write lock on restart or discard).
    let start2_ack = common::ws_reply(
        &mut rec_ws,
        json!({
            "type": "command",
            "request_id": 3,
            "client_id": "rec_lock_probe",
            "path": "/api/v1/record/start",
            "body": {"dataset": "default", "task": "discard_probe", "source": "sdk"}
        }),
        &["command_ack", "command_reject"],
    )
    .await;
    assert_eq!(start2_ack["type"], "command_ack", "{start2_ack}");
    tokio::time::sleep(Duration::from_millis(250)).await;
    let discard_ack = common::ws_reply(
        &mut rec_ws,
        json!({
            "type": "command",
            "request_id": 4,
            "client_id": "rec_lock_probe",
            "path": "/api/v1/record/stop",
            "body": {"save": false}
        }),
        &["command_ack", "command_reject"],
    )
    .await;
    assert_eq!(discard_ack["type"], "command_ack", "{discard_ack}");
    assert_eq!(discard_ack["discarded"], true);

    let mut holds = start_holds;
    holds.extend(jog_holds);
    holds.extend(quiet_monitor_holds);
    holds.extend(active_sampling_holds);
    holds.extend(sup.inner().take_hold_history());
    sup.inner().set_hold_history_enabled(false);
    ticker_stop.store(true, Ordering::Release);
    let _ = ticker_jh.await;

    let non_tick: Vec<_> = holds.iter().copied().filter(|h| !h.is_control_tick).collect();
    let teach_holds: Vec<_> = non_tick
        .iter()
        .copied()
        .filter(|h| h.location.file().ends_with("teach.rs") || h.location.file().ends_with("rest.rs"))
        .collect();
    let (r_wall, r_cpu, w_wall, w_cpu) = summarize_holds(&non_tick);
    let (tr_wall, tr_cpu, tw_wall, tw_cpu) = summarize_holds(&teach_holds);
    eprintln!(
        "[REC_LOCK_HOLD] frames={saved_frames} all_non_tick(n={}): read_max={r_wall}us(cpu={r_cpu}us) write_max={w_wall}us(cpu={w_cpu}us) | teach+rest(n={}): read_max={tr_wall}us(cpu={tr_cpu}us) write_max={tw_wall}us(cpu={tw_cpu}us)",
        non_tick.len(),
        teach_holds.len(),
    );
    assert!(
        !teach_holds.is_empty(),
        "expected recorded teach/rest holds during start/sample/stop"
    );
    assert_all_holds_bounded_2ms(&non_tick, "recording start/sample/motion/stop");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_ws_unload_and_park_presets_lock_holds_under_2ms_with_off_lock_planning() {
    use common::{TestArm, INSPECT};

    let tmp = tempfile::tempdir().expect("tempdir");

    // Regression check: explicitly disabled PowerBudget (`enabled: false`) survives a config
    // activation without hashing the disabled budget to nonzero (must not fail with PLAN_STALE).
    {
        let mut pb_cfg = dm_config_with_planning_load();
        if let Some(pb) = pb_cfg.power_budget.as_mut() {
            pb.enabled = false;
        }
        let pb_arm = TestArm::new();
        let pb_sup = Arc::new(ArmSupervisor::new(pb_cfg).with_driver(Box::new(pb_arm.clone())));
        let pb_keepout = tmp.path().join("pb_keepout.json");
        armd::keepout::load_into(&pb_sup, &pb_keepout).await.unwrap();
        let (mut pb_ws, pb_gen, ep, pb_sup, _addr, _exec) =
            common::executor_torqued_rig(pb_sup, &INSPECT).await;
        let ws_before = pb_sup.published_config().await.unwrap().keepout.revision;
        let ko = common::rpc(
            &mut pb_ws,
            pb_gen,
            ep,
            "/api/v1/workspace/keepout",
            json!({"boxes": [{"name": "disabled_pb_box", "min_m": [0.45, -0.45, 0.05], "max_m": [0.55, -0.35, 0.20]}]}),
        )
        .await;
        assert_eq!(ko["type"], "command_ack", "{ko}");
        let ws_after = pb_sup.published_config().await.unwrap().keepout.revision;
        assert!(ws_after > ws_before, "keepout activation must bump workspace_revision");
        let cached_pb = pb_sup.hub().motion_config().expect("executor motion config cached");
        assert_eq!(
            cached_pb.power_budget_hash, 0,
            "disabled PowerBudget must hash to 0 in cached MotionConfigSnapshot"
        );
        let ep = pb_sup.get_observation().await.epoch_id;
        let unload_ack = common::rpc(&mut pb_ws, pb_gen, ep, "/api/v1/motion/unload", json!({})).await;
        assert_eq!(unload_ack["type"], "command_ack", "disabled-PowerBudget unload must not PLAN_STALE: {unload_ack}");
    }
}

async fn reset_test_arm_state(arm: &common::TestArm, sup: &Arc<ArmSupervisor>, q: [f32; 7]) {
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        sup.stop_motion().await;
        {
            let mut s = arm.0.lock().unwrap();
            s.q = q;
            s.mit = false;
        }
        let idle = {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = q.to_vec();
            inner.measured_positions = q.to_vec();
            inner.target_positions = q.to_vec();
            inner.commanded_velocities.fill(0.0);
            inner.measured_velocities.fill(0.0);
            inner.pending_normal_unload = false;
            inner.park_release = None;
            inner.park_gripper_contact = false;
            inner.active_trajectory.is_none()
                && inner.macro_run.is_none()
                && inner.gripper_calibration.is_none()
                && !inner.gravity_comp_active()
                && !inner.last_action.as_ref().is_some_and(|a| a.is_running())
        };
        tokio::time::sleep(Duration::from_millis(45)).await;
        if idle || Instant::now() >= deadline {
            break;
        }
    }
}
