
/// I16 Item 4: Automatic baseline learning must consume queued `MoveRecord`s off the control
/// thread under BOTH `RtOwner::Executor` and `RtOwner::Legacy`, without allocating on
/// `armd-control`, enforcing tool/follower isolation, updating the owner's live baseline
/// observation, and persisting to disk.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_owner_consumes_queued_baseline_records_off_control_thread() {
    use armd::gripper_baseline::{FreeTorqueBaseline, MoveRecord, MoveSamples};
    use armd::rt_core::broker::{ClientId, DeliveryDecision, Reply};
    use armd::rt_core::executor::ExecutorConfig;
    use armd::rt_core::reply_router::ExternalDestinationPolicy;
    use armd::rt_core::requests::actions::{
        prepare_gripper_request, ActionSnapshot, ActionSubmit, PreparedActionKind,
    };
    use armd::ArmSupervisor;

    // Positive control proving `TimedAlloc` is active as #[global_allocator] in this test binary
    // so `lock_alloc_calls == 0` below cannot be vacuously zero.
    std::thread::spawn(|| {
        armd::diagnostics::alloc::time_this_thread();
        let _ = armd::diagnostics::alloc::take();
        let probe: Vec<u8> = vec![0xAB; 64];
        std::hint::black_box(&probe);
        drop(probe);
        let stats = armd::diagnostics::alloc::take();
        assert!(stats.calls > 0, "TimedAlloc positive control failed: calls={}", stats.calls);
    })
    .join()
    .unwrap();

    let make_open_record = |tau_nm: f32| -> MoveRecord {
        let mut samples = MoveSamples::default();
        for i in 0..=200 {
            let q = 0.0 + (-5.7) * (i as f32 / 200.0);
            samples.push(q, tau_nm, 1.0);
        }
        MoveRecord {
            direction: Direction::Open,
            start_rad: 0.0,
            end_rad: -5.7,
            samples,
            calibration: false,
        }
    };

    // The live executor queues an unloaded full opening move (0.0 -> -5.7).
    // Seed a foreign baseline before the stroke finishes so the consumer must
    // filter it out and reclaim it off the control thread.
    let dir = tempfile::tempdir().unwrap();
    let baseline_path = dir.path().join("gripper_baseline.rig.json");

    let mut q_closed = INSPECT;
    q_closed[6] = 0.0;
    let live_rig = Arc::new(Mutex::new(Rig {
        q: q_closed,
        v: [0.0; 7],
        tau: [0.0; 7],
        enabled: EnableState::Disabled,
        finger: Finger::Old,
        load: Load::Free,
        seed: 7,
        offset: 0.0,
        broke: false,
        peak_tau: 0.0,
        pressed: 0,
    }));
    let sup = Arc::new(
        ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(RigDriver(live_rig.clone()))),
    );
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        inner.follower = Some("rig".into());
        inner.gripper_baseline_path = Some(baseline_path.clone());
        inner.tick(DT);
    }

    let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg.alloc_timing = true;
    let handle = sup.start_executor(cfg).await.unwrap();
    armd::driver::rt_contract::testing::arm_executor(&handle).await;
    let measured_from = sup.tick_samples().last().map_or(3, |sample| sample.release_seq.max(3));

    let client = ClientId(1);
    handle
        .open_connection_with_reply_sink_async(
            client.0,
            Arc::new(|_, _| DeliveryDecision::Delivered),
        )
        .await
        .unwrap()
        .unwrap();
    let mut stamp = sup.capture_admission_stamp();
    stamp.connection_id = client.0;
    let deadline = std::time::Instant::now() + Duration::from_secs(2);
    let snap = ActionSnapshot::capture(&sup, stamp, deadline).await.unwrap();
    let prepared = prepare_gripper_request(
        &snap,
        GripperRequest {
            command: GripperCommand::Open,
            fraction: None,
            grasp: false,
            speed: 3.0,
            timeout_s: Some(10.0),
            tag: None,
        },
        None,
        armd::supervisor::GripperBaselineCmd::None,
        None,
        false,
    )
    .unwrap();
    let plan = prepared.to_plan_slot(None).unwrap();
    let (_, ack, commit) = handle
        .submit_external_action(
            client,
            1,
            prepared.stamp.broker_authority(),
            prepared.stamp.deadline,
            ActionSubmit::InstallPrepared {
                write: &|slot| *slot = plan.clone(),
                kind: PreparedActionKind::Gripper,
                prepared_boot: prepared.stamp.boot,
                admission_request_id: prepared.stamp.admission.request_id,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: prepared.stamp.calibration_revision,
                gripper_calib_revision: prepared.stamp.gripper_calib_revision,
                power_budget_revision: prepared.stamp.power_budget_revision,
                camera_epoch: None,
            },
            ExternalDestinationPolicy::ConnectionOnly,
            false,
            None,
        )
        .unwrap();
    let reply = tokio::time::timeout(Duration::from_secs(2), ack)
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    assert!(matches!(reply, Reply::Ack { action: Some(_), .. }), "{reply:?}");
    commit.confirm_enqueued();

    // Install after the start, which otherwise reconciles the baseline when
    // selecting the learned model for the gripper action.
    let mut foreign = FreeTorqueBaseline::new(
        0.0,
        -5.7,
        Some("other-tool".into()),
        Some("deadbeef".into()),
        Some("rig".into()),
    );
    foreign.learn(&make_open_record(0.99), 2.0);
    foreign.open_moves = 7;
    let prior = handle.take_baseline_pending_async().await.unwrap();
    assert!(handle.store_baseline_async(foreign, prior.generation).await.unwrap());

    // Let the live full-stroke opening motion finish on `armd-control` first: the control thread
    // only queues the MoveRecord (never learns synchronously on `armd-control`), so `open_moves`
    // stays 0 until the off-thread consumer starts.
    let motion_deadline = std::time::Instant::now() + Duration::from_secs(6);
    while std::time::Instant::now() < motion_deadline {
        let obs = sup.get_observation().await;
        if obs.action.as_ref().is_some_and(|a| !a.is_running()) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let pre_obs = sup.get_observation().await;
    assert!(pre_obs.action.as_ref().is_some_and(|a| a.state.as_str() == "done"), "{:?}", pre_obs.action);
    assert_eq!(pre_obs.gripper.as_ref().and_then(|g| g.baseline).unwrap().open_moves, 0);

    let consumer = armd::gripper_calib::spawn_baseline_persister_with_interval(
        sup.clone(),
        Duration::from_millis(20),
    );

    // Wait until the consumer drains the live queued record, updates the owner's live baseline,
    // and persists the JSON file to disk (read published StateHub observations so every
    // maintenance release in `tick_samples` is a baseline op).
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    let mut learned_obs = None;
    while std::time::Instant::now() < deadline {
        let obs = sup.get_observation().await;
        if let Some(b) = obs.gripper.and_then(|g| g.baseline) {
            if b.open_moves >= 1 && b.state.as_str() == "learning" && baseline_path.exists() {
                learned_obs = Some(b);
                break;
            }
        }
        tokio::time::sleep(Duration::from_millis(15)).await;
    }
    let obs_b = learned_obs.expect("executor baseline consumer did not drain/learn/persist queued records");
    assert_eq!(obs_b.open_moves, 1, "expected 1 live open move (not foreign tool's 7): {obs_b:?}");
    assert_eq!(obs_b.state.as_str(), "learning", "{obs_b:?}");

    // Persisted file parses cleanly, belongs to the active tool (not "other-tool"), and learned
    // the live Finger::Old opening stroke (~0.40 N·m, not the foreign 0.99 N·m table).
    let raw = std::fs::read_to_string(&baseline_path).unwrap();
    let persisted: FreeTorqueBaseline = serde_json::from_str(&raw).unwrap();
    persisted.validate().unwrap();
    assert_eq!(persisted.open_moves, 1, "{persisted:?}");
    assert_ne!(persisted.tool_id.as_deref(), Some("other-tool"));
    let est = persisted.estimate(-3.0, Direction::Open, 1.0).expect("open bin learned from live stroke");
    assert!((est.baseline_nm - 0.40).abs() < 0.08, "expected ~0.40 N·m live open baseline (not foreign 0.99): {est:?}");

    // Queue must now be empty on the executor owner, and a stale-generation StoreBaseline must
    // be refused without mutating live state.
    let taken_after = handle
        .take_baseline_pending_async()
        .await
        .unwrap();
    assert!(taken_after.moves.is_empty(), "queued records were not drained: {}", taken_after.moves.len());
    assert!(taken_after.generation >= 1, "expected generation bump after store");
    let stale_stored = handle
        .store_baseline_async(persisted.clone(), taken_after.generation - 1)
        .await
        .unwrap();
    assert!(!stale_stored, "stale generation StoreBaseline must be refused");

    // Verify EVERY tick (including the live opening motion completion tick and EVERY maintenance
    // release servicing TakeBaselinePending / StoreBaseline) did 0 allocations/frees on
    // `armd-control` (measured by active `TimedAlloc` global allocator).
    tokio::time::sleep(Duration::from_millis(20)).await;
    let samples = sup.tick_samples();
    let maint_allocs: Vec<(u64, u32)> = samples
        .iter()
        .filter(|s| s.release_seq > measured_from && s.maint_req_id != 0)
        .map(|s| (s.maint_req_id, s.usage.lock_alloc_calls))
        .collect();
    assert!(maint_allocs.len() >= 2, "expected >= 2 baseline maintenance releases, got {maint_allocs:?}");
    assert!(
        maint_allocs.iter().all(|&(_, calls)| calls == 0),
        "baseline maintenance op allocated on armd-control: {maint_allocs:?}"
    );
    // Verify every tick after fixture arming and observation warmup, covering the live opening motion, its completion
    // tick retiring `ActiveTrajectory` off-thread, and every baseline maintenance op) did 0
    // allocations/frees on `armd-control` (measured by active `TimedAlloc` global allocator).
    let post_warmup = samples.iter().filter(|s| s.release_seq > measured_from).count();
    assert!(post_warmup >= 50, "expected >= 50 post-warmup ticks, got {post_warmup}");
    let nonzero_ticks: Vec<(u64, u64, u32)> = samples
        .iter()
        .filter(|s| s.release_seq > measured_from && s.usage.lock_alloc_calls != 0)
        .map(|s| (s.release_seq, s.maint_req_id, s.usage.lock_alloc_calls))
        .collect();
    assert!(
        nonzero_ticks.is_empty(),
        "post-warmup control tick allocated/freed on armd-control (release_seq, maint_req_id, calls): {nonzero_ticks:?}"
    );

    // Stopping the executor causes the spawned consumer task to exit cleanly (no hang/panic).
    handle.stop_and_join();
    tokio::time::timeout(Duration::from_secs(2), consumer)
        .await
        .expect("baseline consumer did not exit after executor stop")
        .unwrap();

    // 2. Legacy owner parity: the same consumer helper drains & persists queued records in Legacy mode.
    let dir_leg = tempfile::tempdir().unwrap();
    let leg_path = dir_leg.path().join("gripper_baseline.legacy.json");
    let sup_leg = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    {
        let mut inner = sup_leg.inner().write().await;
        inner.follower = Some("legacy".into());
        inner.gripper_baseline_path = Some(leg_path.clone());
        inner.gripper_baseline_pending.push(make_open_record(0.32));
    }
    assert!(armd::gripper_calib::step_baseline_persister_once(&sup_leg).await);
    assert!(leg_path.exists(), "legacy baseline file not written");
    let leg_obs = sup_leg.inner().read().await.gripper_baseline_observation();
    assert_eq!(leg_obs.open_moves, 1, "{leg_obs:?}");
    assert!(sup_leg.inner().read().await.gripper_baseline_pending.is_empty());
}
