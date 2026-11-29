
// ============================================================================
// 12. Round 3 Item 2: Deferred park carries ORIGINAL request deadline on BOTH owners
//     (no fresh 15 s timeout, no separately timed ContinuePark past original deadline)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r3_deferred_park_enforces_original_deadline_on_both_owners() {
    // 12a. Legacy WS owner: deferred park continuation uses the ORIGINAL request deadline
    //      (80 ms here, NOT a fresh 15 s timeout); when rearm outlives the original deadline,
    //      continuation fails DEADLINE_EXPIRED with no motion, and direct install past
    //      `cont.deadline` is refused even with a freshly-extended slot deadline.
    {
        let (drv, _knobs) = MotionTestDriver::new(
            vec![0.4, 0.2],
            Duration::from_millis(200), // longer than the 80 ms original request deadline
            Duration::from_millis(5),
            None,
        );
        let sup = Arc::new(ArmSupervisor::new(parkable_2dof_config()).with_driver(Box::new(drv)));
        let (mut ws, gen, _, sup, _) = common::torqued_rig(sup, &[0.4, 0.2]).await;

        // Enter holding_after_clear via E-stop + clear_fault.
        let _ = sup.trigger_e_stop().await;
        sup.inner().write().await.tick(0.01);
        sup.clear_fault().await.expect("clear_fault -> holding_after_clear");
        assert!(sup.inner().read().await.holding_after_clear());

        sup.set_motion_plan_deadline(Duration::from_millis(80)).await;
        let epoch = sup.get_observation().await.epoch_id;
        let req_started = Instant::now();
        let ack = common::rpc(&mut ws, gen, epoch, "/api/v1/motion/unload", json!({})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");

        let cont = sup
            .inner()
            .read()
            .await
            .park_continuation()
            .expect("deferred park continuation installed");
        assert_eq!(cont.phase, ParkContinuationPhase::WaitingRearm);
        assert!(
            cont.deadline <= req_started + Duration::from_millis(500),
            "continuation deadline must reflect the original ~80 ms request deadline, not a fresh 15 s timeout"
        );

        // Wait past the original 80 ms deadline (well under 15 s) without letting rearm complete first.
        tokio::time::sleep(Duration::from_millis(140)).await;
        for _ in 0..10 {
            sup.inner().write().await.tick(0.01);
            tokio::time::sleep(Duration::from_millis(10)).await;
            if sup.inner().read().await.park_continuation().is_none() {
                break;
            }
        }
        let inner = sup.inner().read().await;
        assert!(inner.park_continuation().is_none(), "expired park continuation must be cleared");
        assert!(inner.active_trajectory.is_none(), "no motion may start after original deadline");
        assert_eq!(inner.last_action.as_ref().and_then(|a| a.code.as_deref()), Some("DEADLINE_EXPIRED"));
        assert!(inner.is_torqued && !inner.pending_normal_unload);
    }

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

    // 11b. Real WS + HTTP GET /api/v1/diagnostics/tick: verify lock breakdowns name the WS
    //      command path and action_id when the tick observes/waits on a WS write hold.
    {
        let cfg = dm_config_with_planning_load();
        let mut q0 = cfg.home_positions.clone();
        q0[0] += 0.20;
        let sup = Arc::new(ArmSupervisor::new(cfg));
        let (mut ws, gen, _, sup, addr) = common::torqued_rig(sup, &q0).await;
        // Inject a 25 ms hold (> 20 ms tick period) inside Lock #2 of `/api/v1/motion/jog` so
        // the 50 Hz control tick deterministically blocks on this write guard, guaranteeing that
        // `max_tick` in `GET /api/v1/diagnostics/tick` names `/api/v1/motion/jog` and its action_id
        // in both `waited_for` and `longest_hold`.
        {
            let mut inner = sup.inner().write().await;
            inner.before_install_hook = Some(Box::new(|_| {
                std::thread::sleep(Duration::from_millis(25));
            }));
        }
        let ep = sup.get_observation().await.epoch_id;
        let mut jog_t = q0.clone();
        jog_t[0] -= 0.08;
        let ack = common::rpc(
            &mut ws,
            gen,
            ep,
            "/api/v1/motion/jog",
            json!({"target_positions": jog_t, "duration_secs": 0.4}),
        )
        .await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let action_id = ack["action_id"].as_u64().expect("jog action_id");
        // Wait for at least two 50 Hz ticks so the hold log is drained into `LockFreeTickStats`.
        tokio::time::sleep(Duration::from_millis(80)).await;

        let resp = reqwest::get(format!("http://{addr}/api/v1/diagnostics/tick"))
            .await
            .expect("GET /api/v1/diagnostics/tick");
        assert!(resp.status().is_success());
        let body: serde_json::Value = resp.json().await.expect("tick diagnostics JSON");

        // Verify raw tick samples captured BOTH command path and action_id on the jog Lock #2 hold.
        let samples = sup.tick_samples();
        let jog_holder = samples
            .iter()
            .flat_map(|s| s.longest_hold.into_iter().chain(s.waited_for))
            .find(|h| h.command == Some("/api/v1/motion/jog") && h.action_id == Some(action_id));
        assert!(
            jog_holder.is_some(),
            "expected tick_samples to attribute /api/v1/motion/jog action_id={action_id}; samples={:?}",
            samples
                .iter()
                .filter_map(|s| s.longest_hold.map(|h| (h.command, h.action_id, h.hold_us)))
                .collect::<Vec<_>>()
        );

        // Verify the HTTP JSON lock breakdowns (`max_tick` / `max_release`) expose `command` and `action_id`.
        let mt = &body["max_tick"];
        let breakdown_holder = mt
            .get("longest_hold")
            .filter(|h| h.get("command").and_then(|c| c.as_str()) == Some("/api/v1/motion/jog"))
            .or_else(|| {
                mt.get("waited_for")
                    .filter(|h| h.get("command").and_then(|c| c.as_str()) == Some("/api/v1/motion/jog"))
            })
            .or_else(|| {
                body["max_release"]
                    .get("longest_hold")
                    .filter(|h| h.get("command").and_then(|c| c.as_str()) == Some("/api/v1/motion/jog"))
            });
        let h_json = breakdown_holder.unwrap_or_else(|| {
            panic!("expected /api/v1/diagnostics/tick lock breakdown to name /api/v1/motion/jog; body={body}")
        });
        assert_eq!(h_json["command"], "/api/v1/motion/jog", "{h_json}");
        assert_eq!(h_json["action_id"], action_id, "{h_json}");
        assert_eq!(h_json["kind"], "write", "{h_json}");
    }
}

// ============================================================================
// 12. Exhaustive <= 2 ms Legacy Lock-Hold Audit Across ALL WS Ordinary Owner Handlers
// ============================================================================

struct StubDetectionSource;

impl armd::grasp::DetectionSource for StubDetectionSource {
    fn inference_enabled(&self) -> armd::grasp::BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn set_inference(&self, _enabled: bool) -> armd::grasp::BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn next_frame(
        &self,
        after: Option<u64>,
        _wait_ms: u64,
    ) -> armd::grasp::BoxFuture<'_, Result<Option<armd::grasp::DetectionFrame>, String>> {
        Box::pin(async move {
            Ok(Some(armd::grasp::DetectionFrame {
                frame_id: after.unwrap_or(0) + 1,
                captured_at: Instant::now(),
                policy_captured_at: Some(Instant::now()),
                image_size_px: [640.0, 360.0],
                detections: Vec::new(),
                depth: None,
                model_generation: None,
            }))
        })
    }
}

/// Preemption-aware 2 ms bound matching `tests/test_legacy_torque_lock/main.rs` (`fix/flaky-rc`):
/// every hold must have `sleep_us == 0`, on-CPU hold (`CLOCK_THREAD_CPUTIME_ID`) <= 2 ms,
/// and unpreempted (`involuntary_csw == 0`) wall hold <= 2 ms.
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
async fn legacy_ws_ordinary_owner_handlers_lock_hold_under_2ms_with_real_planning() {
    Box::pin(run_legacy_ws_ordinary_owner_handlers_lock_hold_audit()).await;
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
    let jog_ack = common::rpc(
        &mut ws,
        gen,
        ep,
        "/api/v1/motion/jog",
        json!({"target_positions": jog_t, "duration_secs": 0.4}),
    )
    .await;
    assert_eq!(jog_ack["type"], "command_ack", "{jog_ack}");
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
    use armd::api::create_router_calibration;
    use armd::api::proxy::DetectorUpstream;
    use armd::calibration::CalibrationDeps;
    use armd::diagnostics::DiagnosticsState;
    use armd::grasp::GraspDeps;
    use common::{TestArm, INSPECT};
    use tokio::net::TcpListener;

    let tmp = tempfile::tempdir().expect("tempdir");
    let keepout_path = tmp.path().join("keepout.json");
    let gripper_calib_path = tmp.path().join("gripper_calib.json");
    let commissioning_path = tmp.path().join("tool_commissioning.json");
    let calib_path = tmp.path().join("calibration.json");
    let setup_path = tmp.path().join("grasp_setup.json");

    let mut cfg = dm_config_with_planning_load();
    if let Some(ws) = cfg.workspace.as_mut() {
        ws.keepout_boxes.push(KeepoutBox {
            name: "rear_box".into(),
            min_m: [-0.55, -0.45, 0.05],
            max_m: [-0.35, -0.25, 0.25],
        });
    }
    let arm = TestArm::new();
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(arm.clone())));
    // Run startup loaders exactly like real boot to verify the very first unload hits the cache.
    armd::keepout::load_into(&sup, &keepout_path).await.unwrap();
    armd::gripper_calib::load_into(&sup, &gripper_calib_path).await;
    armd::tool::load_commissioning_into(&sup, &commissioning_path).await;
    armd::calibration::load_into(&sup, &calib_path, None).await.unwrap();

    let up = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let grasp_deps = GraspDeps {
        source: Arc::new(StubDetectionSource),
        setup_path: Some(setup_path.clone()),
    };
    let mut calib_deps = CalibrationDeps::new(calib_path.clone(), Some(setup_path.clone()), up.clone());
    calib_deps.backup_dir = tmp.path().join("backups");
    let router = create_router_calibration(
        sup.clone(),
        up,
        grasp_deps,
        DiagnosticsState::global(),
        calib_deps,
        OperatorAuth::disabled(),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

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
    let ep = sup.get_observation().await.epoch_id;
    let ack = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    reset_test_arm_state(&arm, &sup, INSPECT).await;

    let cases: [(&str, bool, &str, Option<Vec<f32>>); 5] = [
        ("/api/v1/motion/unload", false, "/api/v1/motion/unload", None),
        ("preset:unload", true, "unload", None),
        ("preset:park", true, "park", None),
        ("preset:home", true, "home", None),
        ("preset:custom", true, "custom_pose", Some({ let mut q = INSPECT.to_vec(); q[0] -= 0.18; q })),
    ];

    for (label, is_preset, target, pos_opt) in cases {
        let pq_before = sup.inner().read().await.prepared_quintics_used;
        sup.inner().set_hold_history_enabled(true);
        let _ = sup.inner().take_hold_history();

        let ep = sup.get_observation().await.epoch_id;
        if is_preset {
            let r = common::preset(&mut ws, gen, ep, target, pos_opt).await;
            assert_eq!(r["type"], "preset_ack", "{label}: {r}");
        } else {
            let r = common::rpc(&mut ws, gen, ep, target, json!({})).await;
            assert_eq!(r["type"], "command_ack", "{label}: {r}");
        }
        tokio::time::sleep(Duration::from_millis(60)).await;

        let holds = sup.inner().take_hold_history();
        sup.inner().set_hold_history_enabled(false);
        let non_tick: Vec<_> = holds.iter().copied().filter(|h| !h.is_control_tick).collect();
        let (r_wall, r_cpu, w_wall, w_cpu) = summarize_holds(&non_tick);
        eprintln!(
            "[UNLOAD_LOCK_HOLD] {label:<24} n={:<3} read_max={r_wall:>4}us(cpu={r_cpu:>4}us) write_max={w_wall:>4}us(cpu={w_cpu:>4}us)",
            non_tick.len(),
        );
        assert_all_holds_bounded_2ms(&non_tick, label);
        assert!(
            sup.inner().read().await.prepared_quintics_used > pq_before,
            "{label} must install via off-lock PreparedMotionSlot"
        );

        reset_test_arm_state(&arm, &sup, INSPECT).await;
        if !sup.get_observation().await.is_torqued {
            let ep = sup.get_observation().await.epoch_id;
            let ack = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
            assert_eq!(ack["type"], "command_ack", "re-torque after {label}: {ack}");
            reset_test_arm_state(&arm, &sup, INSPECT).await;
        }
    }

    // 2. Runtime config mutation (keepout activation) -> very first unload afterwards must hit
    //    the refreshed off-lock motion config cache and stay <= 2 ms.
    let ep = sup.get_observation().await.epoch_id;
    let ko_ack = common::rpc(
        &mut ws,
        gen,
        ep,
        "/api/v1/workspace/keepout",
        json!({"boxes": [{"name": "post_mut_box", "min_m": [0.45, -0.45, 0.05], "max_m": [0.55, -0.35, 0.20]}]}),
    )
    .await;
    assert_eq!(ko_ack["type"], "command_ack", "keepout activation: {ko_ack}");
    {
        let pq_before = sup.inner().read().await.prepared_quintics_used;
        sup.inner().set_hold_history_enabled(true);
        let _ = sup.inner().take_hold_history();
        let ep = sup.get_observation().await.epoch_id;
        let r = common::rpc(&mut ws, gen, ep, "/api/v1/motion/unload", json!({})).await;
        assert_eq!(r["type"], "command_ack", "post-mutation unload: {r}");
        tokio::time::sleep(Duration::from_millis(60)).await;
        let holds = sup.inner().take_hold_history();
        sup.inner().set_hold_history_enabled(false);
        let non_tick: Vec<_> = holds.iter().copied().filter(|h| !h.is_control_tick).collect();
        let (r_wall, r_cpu, w_wall, w_cpu) = summarize_holds(&non_tick);
        eprintln!(
            "[UNLOAD_LOCK_HOLD] {:<24} n={:<3} read_max={r_wall:>4}us(cpu={r_cpu:>4}us) write_max={w_wall:>4}us(cpu={w_cpu:>4}us)",
            "unload(post_keepout)",
            non_tick.len(),
        );
        assert_all_holds_bounded_2ms(&non_tick, "unload(post_keepout)");
        assert!(sup.inner().read().await.prepared_quintics_used > pq_before);
        reset_test_arm_state(&arm, &sup, INSPECT).await;
        if !sup.get_observation().await.is_torqued {
            let ep = sup.get_observation().await.epoch_id;
            let ack = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
            assert_eq!(ack["type"], "command_ack", "{ack}");
            reset_test_arm_state(&arm, &sup, INSPECT).await;
        }
    }

    // 3. Deferred park continuation (`holding_after_clear` -> `/api/v1/motion/unload` ->
    //    `spawn_park_continuation` off-lock planning + short install) must keep every hold <= 2 ms.
    {
        let ep = sup.get_observation().await.epoch_id;
        let estop_res = sup.trigger_e_stop().await;
        assert!(estop_res.1 > ep);
        let ep = sup.get_observation().await.epoch_id;
        let clr = common::rpc(&mut ws, gen, ep, "/api/v1/safety/clear_fault", json!({})).await;
        assert_eq!(clr["type"], "command_ack", "clear_fault for holding_after_clear: {clr}");
        assert!(sup.inner().read().await.holding_after_clear());

        let pq_before = sup.inner().read().await.prepared_quintics_used;
        sup.inner().set_hold_history_enabled(true);
        let _ = sup.inner().take_hold_history();
        let ep = sup.get_observation().await.epoch_id;
        let r = common::rpc(&mut ws, gen, ep, "/api/v1/motion/unload", json!({})).await;
        assert_eq!(r["type"], "command_ack", "deferred continuation unload: {r}");
        let wait_until = Instant::now() + Duration::from_secs(2);
        while sup.inner().read().await.prepared_quintics_used == pq_before && Instant::now() < wait_until {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(
            sup.inner().read().await.prepared_quintics_used > pq_before,
            "deferred park continuation must install planned quintic off-lock"
        );
        let holds = sup.inner().take_hold_history();
        sup.inner().set_hold_history_enabled(false);
        let non_tick: Vec<_> = holds.iter().copied().filter(|h| !h.is_control_tick).collect();
        let (r_wall, r_cpu, w_wall, w_cpu) = summarize_holds(&non_tick);
        eprintln!(
            "[UNLOAD_LOCK_HOLD] {:<24} n={:<3} read_max={r_wall:>4}us(cpu={r_cpu:>4}us) write_max={w_wall:>4}us(cpu={w_cpu:>4}us)",
            "unload(deferred_cont)",
            non_tick.len(),
        );
        assert_all_holds_bounded_2ms(&non_tick, "unload(deferred_cont)");
    }

    ticker_stop.store(true, Ordering::Release);
    let _ = ticker_jh.await;

    // 4. Regression check: explicitly disabled PowerBudget (`enabled: false`) survives a config
    //    activation without hashing the disabled budget to nonzero (must not fail with PLAN_STALE).
    {
        let mut pb_cfg = dm_config_with_planning_load();
        if let Some(pb) = pb_cfg.power_budget.as_mut() {
            pb.enabled = false;
        }
        let pb_arm = TestArm::new();
        let pb_sup = Arc::new(ArmSupervisor::new(pb_cfg).with_driver(Box::new(pb_arm.clone())));
        let pb_keepout = tmp.path().join("pb_keepout.json");
        armd::keepout::load_into(&pb_sup, &pb_keepout).await.unwrap();
        let pb_router = create_router(pb_sup.clone(), OperatorAuth::disabled());
        let pb_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let pb_addr = pb_listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(pb_listener, pb_router).await.unwrap() });
        let pb_stop = Arc::new(AtomicBool::new(false));
        let pb_stop_bg = pb_stop.clone();
        let pb_tick_sup = pb_sup.clone();
        let pb_jh = tokio::spawn(async move {
            let mut interval = tokio::time::interval(Duration::from_millis(20));
            while !pb_stop_bg.load(Ordering::Acquire) {
                interval.tick().await;
                pb_tick_sup.tick(0.02).await;
            }
        });
        let (mut pb_ws, pb_gen) = common::controller(pb_addr).await;
        let ep = pb_sup.get_observation().await.epoch_id;
        let ack = common::rpc(&mut pb_ws, pb_gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        reset_test_arm_state(&pb_arm, &pb_sup, INSPECT).await;
        let ws_before = pb_sup.inner().read().await.workspace_revision;
        let ep = pb_sup.get_observation().await.epoch_id;
        let ko = common::rpc(
            &mut pb_ws,
            pb_gen,
            ep,
            "/api/v1/workspace/keepout",
            json!({"boxes": [{"name": "disabled_pb_box", "min_m": [0.45, -0.45, 0.05], "max_m": [0.55, -0.35, 0.20]}]}),
        )
        .await;
        assert_eq!(ko["type"], "command_ack", "{ko}");
        let ws_after = pb_sup.inner().read().await.workspace_revision;
        assert!(ws_after > ws_before, "keepout activation must bump workspace_revision");
        let cached_pb = pb_sup.hub().legacy_motion_config().expect("legacy motion config cached");
        assert_eq!(
            cached_pb.workspace_revision, ws_after,
            "config activation must refresh legacy_motion_config to the activated workspace_revision"
        );
        assert_eq!(
            cached_pb.power_budget_hash, 0,
            "disabled PowerBudget must hash to 0 in cached MotionConfigSnapshot"
        );
        let ep = pb_sup.get_observation().await.epoch_id;
        let unload_ack = common::rpc(&mut pb_ws, pb_gen, ep, "/api/v1/motion/unload", json!({})).await;
        assert_eq!(unload_ack["type"], "command_ack", "disabled-PowerBudget unload must not PLAN_STALE: {unload_ack}");
        pb_stop.store(true, Ordering::Release);
        let _ = pb_jh.await;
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

async fn measure_ws_rpc(
    ws: &mut common::TestSocket,
    gen: u64,
    sup: &Arc<ArmSupervisor>,
    label: &'static str,
    path: &str,
    body: serde_json::Value,
    expect_ack: bool,
    measurements: &mut Vec<(&'static str, u32, String)>,
) -> serde_json::Value {
    let before = sup.tick_samples().len();
    let ep = sup.get_observation().await.epoch_id;
    let r = common::rpc(ws, gen, ep, path, body).await;
    if expect_ack {
        assert_eq!(r["type"], "command_ack", "{label}: {r}");
    }
    tokio::time::sleep(Duration::from_millis(45)).await;
    let samples = sup.tick_samples();
    let slice = &samples[before.min(samples.len())..];
    let mut max_hold = 0u32;
    let mut max_holder_desc = String::new();
    for s in slice {
        if s.writer_hold_us >= max_hold {
            max_hold = s.writer_hold_us;
            if let Some(h) = s.longest_hold.filter(|h| h.kind == "write").or(s.waited_for.filter(|h| h.kind == "write")) {
                max_holder_desc = format!(
                    "{}:{} cmd={:?} action={:?}",
                    h.location.file(),
                    h.location.line(),
                    h.command,
                    h.action_id
                );
            }
        }
    }
    measurements.push((label, max_hold, format!("{} ({})", r["type"], max_holder_desc)));
    r
}

async fn run_legacy_ws_ordinary_owner_handlers_lock_hold_audit() {
    use armd::api::create_router_calibration;
    use armd::api::proxy::DetectorUpstream;
    use armd::calibration::CalibrationDeps;
    use armd::diagnostics::DiagnosticsState;
    use armd::grasp::GraspDeps;
    use armd::recording::{write_frames_to_parquet, RecordFrame};
    use common::{TestArm, INSPECT};
    use tokio::net::TcpListener;

    let tmp = tempfile::tempdir().expect("tempdir");
    let keepout_path = tmp.path().join("keepout.json");
    let collision_path = tmp.path().join("collision.json");
    let gripper_calib_path = tmp.path().join("gripper_calib.json");
    let poses_path = tmp.path().join("poses.json");
    let sequences_path = tmp.path().join("sequences.json");
    let setup_path = tmp.path().join("grasp_setup.json");
    let commissioning_path = tmp.path().join("tool_commissioning.json");
    let calib_path = tmp.path().join("calibration.json");
    let episodes_dir = tmp.path().join("episodes");
    std::fs::create_dir_all(&episodes_dir).unwrap();

    // Seed a real 4 s 50 Hz episode parquet (201 frames) for /api/v1/action/replay & sequences.
    let ep_frames: Vec<RecordFrame> = (0..=200)
        .map(|k| {
            let t = k as f64 * 0.02;
            let s = (1.0 - (2.0 * std::f64::consts::PI * t / 4.0).cos()) as f32 / 2.0;
            let mut q = INSPECT.to_vec();
            q[0] += 0.25 * s;
            q[3] += 0.15 * s;
            RecordFrame { timestamp: 100.0 + t, observation_state: q.clone(), action: q }
        })
        .collect();
    write_frames_to_parquet(&episodes_dir.join("ep_wave.parquet"), &ep_frames).unwrap();

    // Real planning load: B601-DM 7-DOF profile + URDF kinematics + workspace + 2 extra keepout
    // boxes + power budget + resting pose policy + TestArm driver (torque/velocity/MIT caps).
    let mut cfg = dm_config_with_planning_load();
    if let Some(ws) = cfg.workspace.as_mut() {
        ws.keepout_boxes.push(KeepoutBox {
            name: "rear_box".into(),
            min_m: [-0.55, -0.45, 0.05],
            max_m: [-0.35, -0.25, 0.25],
        });
    }
    let arm = TestArm::new();
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(arm.clone())));
    sup.set_episodes_dir(Some(episodes_dir.clone())).await;
    {
        let inner = sup.inner().read().await;
        let _ = inner.episodes.get_or_adopt(
            "ep_wave",
            &inner.joint_zero_offsets,
            &inner.config.joint_names,
            inner.config.profile_id.as_deref(),
            50.0,
        ).expect("adopt ep_wave parquet");
    }
    armd::keepout::load_into(&sup, &keepout_path).await.unwrap();
    armd::collision::load_into(&sup, &collision_path).await;
    armd::gripper_calib::load_into(&sup, &gripper_calib_path).await;
    armd::poses::load_into(&sup, &poses_path).await;
    armd::sequences::load_into(&sup, &sequences_path).await;
    armd::grasp::load_into(&sup, &setup_path).await;
    armd::tool::load_commissioning_into(&sup, &commissioning_path).await;
    armd::calibration::load_into(&sup, &calib_path, None).await.unwrap();

    let up = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let grasp_deps = GraspDeps {
        source: Arc::new(StubDetectionSource),
        setup_path: Some(setup_path.clone()),
    };
    let mut calib_deps = CalibrationDeps::new(calib_path.clone(), Some(setup_path.clone()), up.clone());
    calib_deps.backup_dir = tmp.path().join("backups");
    let router = create_router_calibration(
        sup.clone(),
        up,
        grasp_deps,
        DiagnosticsState::global(),
        calib_deps,
        OperatorAuth::disabled(),
    );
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

    // Warm up Tokio blocking pool & first-call dispatch tables before measuring holds.
    let _ = tokio::task::spawn_blocking(|| {}).await;
    let (mut ws, mut gen) = common::controller(addr).await;
    let ep = sup.get_observation().await.epoch_id;
    let ack = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    reset_test_arm_state(&arm, &sup, INSPECT).await;

    // Seed an initial grasp_setup + saved pose + sequence so grasp/place/move_to_pose/measure_multiview/run_sequence
    // execute REAL planning rather than rejecting with MISSING_SETUP / POSE_NOT_FOUND.
    let ep = sup.get_observation().await.epoch_id;
    let setup_ack = common::rpc(&mut ws, gen, ep, "/api/v1/grasp/setup", json!({"table_z_m": 0.01})).await;
    assert_eq!(setup_ack["type"], "command_ack", "seed grasp_setup: {setup_ack}");
    let mut pose_q = INSPECT.to_vec();
    pose_q[0] += 0.18;
    pose_q[3] -= 0.12;
    let pose_ack = common::rpc(
        &mut ws,
        gen,
        sup.get_observation().await.epoch_id,
        "/api/v1/poses/save",
        json!({"name": "seed_pose", "positions": pose_q}),
    )
    .await;
    assert_eq!(pose_ack["type"], "command_ack", "seed pose: {pose_ack}");
    let seed_pose_id = pose_ack["pose"]["id"].as_str().unwrap().to_string();
    let seq_ack = common::rpc(
        &mut ws,
        gen,
        sup.get_observation().await.epoch_id,
        "/api/v1/sequences/save",
        json!({
            "name": "seed_seq",
            "steps": [
                {"type": "pose", "pose_id": seed_pose_id},
                {"type": "gripper", "action": "open"},
                {"type": "replay", "episode_id": "ep_wave", "speed": 1.0, "gripper": true}
            ]
        }),
    )
    .await;
    assert_eq!(seq_ack["type"], "command_ack", "seed sequence: {seq_ack}");
    let seed_seq_id = seq_ack["sequence"]["id"].as_str().unwrap().to_string();
    let tcp = sup.inner().read().await.config.tcp_pose_f32(&INSPECT).expect("FK TCP pose at INSPECT");
    let tcp_pos = tcp.p;
    let tcp_rpy = armd::kinematics::r_to_rpy(&tcp.r);

    let mut measurements: Vec<(&'static str, u32, String)> = Vec::new();
    tokio::time::sleep(Duration::from_millis(45)).await;
    sup.inner().set_hold_history_enabled(true);
    let _ = sup.inner().take_hold_history();

    // --- 1. Motion family (jog/move_joints, home, unload, presets, gravity_comp) ---
    let mut jog_t = INSPECT.to_vec();
    jog_t[0] += 0.22;
    jog_t[1] += 0.12;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/motion/jog", "/api/v1/motion/jog", json!({"target_positions": jog_t, "duration_secs": 0.6}), true, &mut measurements).await;
    reset_test_arm_state(&arm, &sup, INSPECT).await;

    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/motion/home", "/api/v1/motion/home", json!({"duration_secs": 0.6}), true, &mut measurements).await;
    reset_test_arm_state(&arm, &sup, INSPECT).await;

    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/motion/unload", "/api/v1/motion/unload", json!({}), true, &mut measurements).await;
    reset_test_arm_state(&arm, &sup, INSPECT).await;
    if !sup.get_observation().await.is_torqued {
        let ep = sup.get_observation().await.epoch_id;
        let _ = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        reset_test_arm_state(&arm, &sup, INSPECT).await;
    }

    for (label, name, pos_opt) in [
        ("preset:home", "home", None),
        ("preset:park", "park", None),
        ("preset:unload", "unload", None),
        ("preset:custom", "custom_pose", Some({ let mut q = INSPECT.to_vec(); q[0] -= 0.20; q })),
    ] {
        let before = sup.tick_samples().len();
        let ep = sup.get_observation().await.epoch_id;
        let r = common::preset(&mut ws, gen, ep, name, pos_opt).await;
        assert_eq!(r["type"], "preset_ack", "{label}: {r}");
        tokio::time::sleep(Duration::from_millis(45)).await;
        let samples = sup.tick_samples();
        let max_hold = samples[before.min(samples.len())..].iter().map(|s| s.writer_hold_us).max().unwrap_or(0);
        measurements.push((label, max_hold, r["type"].to_string()));
        reset_test_arm_state(&arm, &sup, INSPECT).await;
        if !sup.get_observation().await.is_torqued {
            let ep = sup.get_observation().await.epoch_id;
            let _ = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
            reset_test_arm_state(&arm, &sup, INSPECT).await;
        }
    }

    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/mode/gravity_comp(on)", "/api/v1/mode/gravity_comp", json!({"enable": true}), false, &mut measurements).await;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/mode/gravity_comp(off)", "/api/v1/mode/gravity_comp", json!({"enable": false}), false, &mut measurements).await;
    reset_test_arm_state(&arm, &sup, INSPECT).await;

    // --- 2. Servo family (FrameKind::Servo, FrameKind::ImplicitServo, /api/v1/motion/servo) ---
    {
        let mut s_q = INSPECT;
        s_q[0] += 0.02;
        let before = sup.tick_samples().len();
        let ep = sup.get_observation().await.epoch_id;
        common::send(
            &mut ws,
            json!({"type": "servo", "generation": gen, "epoch_id": ep, "sequence_id": 100, "positions": s_q}),
        )
        .await;
        let rej = common::servo_reject_within(&mut ws, 50).await;
        assert!(rej.is_none(), "frame:servo rejected: {rej:?}");
        let samples = sup.tick_samples();
        let max_hold = samples[before.min(samples.len())..].iter().map(|s| s.writer_hold_us).max().unwrap_or(0);
        measurements.push(("frame:servo", max_hold, "accepted".into()));
        reset_test_arm_state(&arm, &sup, INSPECT).await;
    }
    {
        let mut s_q = INSPECT;
        s_q[0] += 0.015;
        let before = sup.tick_samples().len();
        let ep = sup.get_observation().await.epoch_id;
        common::send(
            &mut ws,
            json!({"type": "joint_positions", "generation": gen, "epoch_id": ep, "sequence_id": 101, "positions": s_q}),
        )
        .await;
        let rej = common::servo_reject_within(&mut ws, 50).await;
        assert!(rej.is_none(), "frame:implicit_servo rejected: {rej:?}");
        let samples = sup.tick_samples();
        let max_hold = samples[before.min(samples.len())..].iter().map(|s| s.writer_hold_us).max().unwrap_or(0);
        measurements.push(("frame:implicit_servo", max_hold, "accepted".into()));
        reset_test_arm_state(&arm, &sup, INSPECT).await;
    }
    {
        let mut s_q = INSPECT;
        s_q[0] += 0.015;
        measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/motion/servo", "/api/v1/motion/servo", json!({"targets": s_q}), true, &mut measurements).await;
        reset_test_arm_state(&arm, &sup, INSPECT).await;
    }

    // --- 3. Actions family (all 12 DispatchHandler::Owner entries with real planning) ---
    let action_cases: Vec<(&'static str, &'static str, serde_json::Value, bool)> = vec![
        ("/api/v1/action/move_to(cartesian)", "/api/v1/action/move_to", json!({"position": [tcp_pos[0], tcp_pos[1] + 0.03, tcp_pos[2] + 0.02], "rpy": tcp_rpy, "speed": {"linear": 0.10, "angular": 0.5}}), true),
        ("/api/v1/action/move_to(joint)", "/api/v1/action/move_to", json!({"position": [tcp_pos[0], tcp_pos[1] - 0.03, tcp_pos[2] + 0.02], "rpy": tcp_rpy, "path": "joint", "speed_scale": 0.5}), true),
        ("/api/v1/action/move_relative", "/api/v1/action/move_relative", json!({"frame": "base", "d": [0.0, 0.02, 0.02], "speed": {"linear": 0.10, "angular": 0.5}}), true),
        ("/api/v1/action/move_to_pose", "/api/v1/action/move_to_pose", json!({"name": "seed_pose", "speed_scale": 0.5}), true),
        ("/api/v1/action/gripper", "/api/v1/action/gripper", json!({"command": "open", "speed": 1.0}), true),
        ("/api/v1/action/gripper_zero_check", "/api/v1/action/gripper_zero_check", json!({"store_offset": false}), true),
        ("/api/v1/action/grasp(dry_run)", "/api/v1/action/grasp", json!({"dry_run": true, "label": "cup", "box_norm": [0.45, 0.70, 0.55, 0.80], "overrides": {"table_z_m": 0.10}}), true),
        ("/api/v1/action/grasp", "/api/v1/action/grasp", json!({"label": "cup", "box_norm": [0.45, 0.70, 0.55, 0.80], "overrides": {"table_z_m": 0.10}}), true),
        ("/api/v1/action/place", "/api/v1/action/place", json!({"position": [0.30, 0.0, 0.05]}), true),
        ("/api/v1/action/replay", "/api/v1/action/replay", json!({"episode": "ep_wave", "speed": 1.0, "gripper": true}), true),
        ("/api/v1/action/run_sequence", "/api/v1/action/run_sequence", json!({"id": seed_seq_id}), true),
        (armd::calib_hover::PATH, armd::calib_hover::PATH, json!({"candidate_fingerprint": "cafe0123", "points": [{"id": "p0", "approach_m": [0.30, 0.0, 0.08], "hover_m": [0.30, 0.0, 0.06]}], "rpy_rad": [std::f64::consts::PI, 0.0, 0.0], "approach_speed_mps": 0.05, "descent_speed_mps": 0.015, "settle_s": 2.5}), true),
        (armd::gripper_calib::CALIBRATE_PATH, armd::gripper_calib::CALIBRATE_PATH, json!({}), true),
        (armd::measure_multiview::PATH, armd::measure_multiview::PATH, json!({"motion": "orbit", "axes": "x", "views": 3, "baseline_m": 0.08}), true),
    ];
    for (label, path, body, expect_ack) in action_cases {
        let pq_before = sup.inner().read().await.prepared_quintics_used;
        let samples_before = sup.tick_samples().len();
        measure_ws_rpc(&mut ws, gen, &sup, label, path, body, expect_ack, &mut measurements).await;
        if label == "/api/v1/action/run_sequence" {
            let wait_deadline = Instant::now() + Duration::from_millis(500);
            while sup.inner().read().await.prepared_quintics_used == pq_before
                && Instant::now() < wait_deadline
            {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
            assert!(
                sup.inner().read().await.prepared_quintics_used > pq_before,
                "run_sequence pose child must install via off-lock PreparedQuintic (zero in-lock planning fallback)"
            );
            tokio::time::sleep(Duration::from_millis(25)).await;
            let samples = sup.tick_samples();
            let post_max = samples[samples_before.min(samples.len())..]
                .iter()
                .map(|s| s.writer_hold_us)
                .max()
                .unwrap_or(0);
            if let Some(last) = measurements.last_mut() {
                last.1 = last.1.max(post_max);
            }
        }
        reset_test_arm_state(&arm, &sup, INSPECT).await;
    }

    // --- 4. Config family (all 10 DispatchHandler::Owner entries with real persistence + EvalBufs) ---
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/workspace/keepout", "/api/v1/workspace/keepout", json!({"boxes": [{"name": "dyn_box", "min_m": [0.45, -0.45, 0.05], "max_m": [0.55, -0.35, 0.20]}]}), true, &mut measurements).await;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/safety/collision", "/api/v1/safety/collision", json!({"enabled": true, "sensitivity": "medium"}), true, &mut measurements).await;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/gripper/calibration", "/api/v1/gripper/calibration", json!({"jaw_opening": {"points": [[0.0, 0.0], [-5.7, 0.08]], "calibrated": true}, "offset_rad": 0.02}), true, &mut measurements).await;
    let saved_pose = measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/poses/save", "/api/v1/poses/save", json!({"name": "tmp_pose", "positions": INSPECT}), true, &mut measurements).await;
    let tmp_pose_id = saved_pose["pose"]["id"].as_str().unwrap().to_string();
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/poses/rename", "/api/v1/poses/rename", json!({"id": tmp_pose_id, "name": "tmp_pose_renamed"}), true, &mut measurements).await;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/poses/delete", "/api/v1/poses/delete", json!({"name": "tmp_pose_renamed"}), true, &mut measurements).await;
    let saved_seq = measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/sequences/save", "/api/v1/sequences/save", json!({"name": "tmp_seq", "steps": [{"type": "wait", "s": 0.1}]}), true, &mut measurements).await;
    let tmp_seq_id = saved_seq["sequence"]["id"].as_str().unwrap().to_string();
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/sequences/delete", "/api/v1/sequences/delete", json!({"id": tmp_seq_id}), true, &mut measurements).await;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/grasp/setup", "/api/v1/grasp/setup", json!({"table_z_m": 0.015}), true, &mut measurements).await;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/tool/commissioning/confirm", "/api/v1/tool/commissioning/confirm", json!({"operator_confirmed": true}), false, &mut measurements).await;

    // --- 5. Policy family (when policy-runtime feature is enabled) ---
    #[cfg(feature = "policy-runtime")]
    {
        measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/action/policy/start", "/api/v1/action/policy/start", json!({"policy_id": "probe_missing_policy", "mode": "shadow"}), false, &mut measurements).await;
        measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/action/policy/stop", "/api/v1/action/policy/stop", json!({}), true, &mut measurements).await;
    }

    // --- 6. Torque off + Calibration / MotorZero / MIT family (all 6 DispatchHandler::Owner entries) ---
    arm.set_residual(2, 7.62);
    reset_test_arm_state(&arm, &sup, [0.0; 7]).await;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/torque(off)", "/api/v1/torque", json!({"enable": false}), true, &mut measurements).await;
    arm.clear();
    let calib_cases: Vec<(&'static str, &'static str, serde_json::Value)> = vec![
        ("/api/v1/calibration/apply", "/api/v1/calibration/apply", json!({
            "intrinsics": {"fx": 831.5, "fy": 829.0, "cx": 318.2, "cy": 183.4, "k1": 0.05, "k2": -0.1, "p1": 0.0, "p2": 0.0, "k3": 0.0, "width": 640, "height": 360, "marker_size": 0.0495},
            "camera_mount": {"offset_m": [-0.0728, 0.0012, 0.0655], "q_end_cam": [0.0, 0.0, 0.0, 1.0]},
            "table_z_m": 0.012,
            "rms": {"intrinsics_px": 0.21, "hand_eye_mm": 1.4, "hand_eye_deg": 0.3},
            "dry_run": true
        })),
        ("/api/v1/calibration/restore", "/api/v1/calibration/restore", json!({"backup": "none"})),
        (armd::motor_zero::PATH, armd::motor_zero::PATH, json!({"joints": [1, 2, 3], "dry_run": true})),
        (armd::motor_zero::RESTORE_PATH, armd::motor_zero::RESTORE_PATH, json!({"backup": "2026-01-01T00-00-00Z"})),
        (armd::mit::TIMEOUT_PATH, armd::mit::TIMEOUT_PATH, json!({})),
        (armd::mit::QUALIFICATION_PATH, armd::mit::QUALIFICATION_PATH, json!({"joints": [1]})),
    ];
    for (label, path, body) in calib_cases {
        measure_ws_rpc(&mut ws, gen, &sup, label, path, body, false, &mut measurements).await;
    }

    // --- 7. SessionAsync & CommandAsync ordinary worker handlers ---
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/arm", "/api/v1/arm", json!({"enable": true}), true, &mut measurements).await;
    measure_ws_rpc(&mut ws, gen, &sup, "/api/v1/safety/clear_fault", "/api/v1/safety/clear_fault", json!({}), false, &mut measurements).await;
    {
        let before = sup.tick_samples().len();
        let r = common::ws_reply(&mut ws, json!({"type": "release_lease", "generation": gen}), &["lease_released"]).await;
        assert_eq!(r["success"], json!(true), "release_lease: {r}");
        tokio::time::sleep(Duration::from_millis(45)).await;
        let samples = sup.tick_samples();
        let max_hold = samples[before.min(samples.len())..].iter().map(|s| s.writer_hold_us).max().unwrap_or(0);
        measurements.push(("release_lease", max_hold, "lease_released".into()));
    }
    {
        let before = sup.tick_samples().len();
        let r = common::ws_reply(&mut ws, json!({"type": "acquire_lease", "client_id": "reacquire_probe"}), &["lease_granted"]).await;
        gen = r["generation"].as_u64().unwrap();
        let _ = gen;
        tokio::time::sleep(Duration::from_millis(45)).await;
        let samples = sup.tick_samples();
        let max_hold = samples[before.min(samples.len())..].iter().map(|s| s.writer_hold_us).max().unwrap_or(0);
        measurements.push(("acquire_lease", max_hold, "lease_granted".into()));
    }

    let audit_holds = sup.inner().take_hold_history();
    sup.inner().set_hold_history_enabled(false);
    ticker_stop.store(true, Ordering::Release);
    let _ = ticker_jh.await;

    for (label, hold_us, tag) in &measurements {
        eprintln!("[WS_LOCK_HOLD] {label:<36} writer_hold_us={hold_us:>6} reply={tag}");
    }
    let non_tick: Vec<_> = audit_holds.iter().copied().filter(|h| !h.is_control_tick).collect();
    assert_all_holds_bounded_2ms(&non_tick, "WS ordinary owner handlers audit");
}
