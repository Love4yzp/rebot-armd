
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn handback_publish_gate_serializes_in_flight_rename_and_bounds_stuck_fs() {
    // (a) Worker passes the stop check inside `publish_gate` and pauses right before the official
    //     rename: handback MUST wait for the publish gate (not transfer ownership while rename +
    //     dir fsync is in flight), and once the worker finishes, Legacy receives ownership with
    //     the official file already updated and no concurrent rename in flight.
    {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gripper_calib_gate_wait.json");
        let (sup, _action_id) = prepare_zero_check_supervisor(path.clone()).await;
        let (entered_tx, entered_rx) = mpsc::sync_channel::<()>(1);
        let (resume_tx, resume_rx) = mpsc::sync_channel::<()>(1);
        let resume_rx = Arc::new(Mutex::new(resume_rx));
        let hooks = PersistTestHooks {
            before_publish_rename: Some(Arc::new(move || {
                let _ = entered_tx.send(());
                let _ = resume_rx.lock().unwrap().recv_timeout(Duration::from_secs(5));
            })),
            handback_publish_gate_timeout: Some(Duration::from_secs(2)),
            ..Default::default()
        };
        let h = sup
            .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
            .await
            .unwrap();

        tokio::task::spawn_blocking(move || entered_rx.recv_timeout(Duration::from_secs(5)).unwrap())
            .await
            .unwrap();

        let sup_hb = Arc::clone(&sup);
        let hb_done = Arc::new(AtomicBool::new(false));
        let hb_done_t = Arc::clone(&hb_done);
        let hb_task = tokio::spawn(async move {
            let res = sup_hb
                .handback_to_legacy_with_live_loop(Duration::from_secs(3), Duration::from_millis(5))
                .await;
            hb_done_t.store(true, Ordering::Release);
            res
        });

        // Give handback time to set `persist_stop` and block on `publish_gate`: ownership MUST
        // NOT transfer while the worker is still inside the publish critical section.
        tokio::time::sleep(Duration::from_millis(120)).await;
        assert!(
            !hb_done.load(Ordering::Acquire),
            "handback must not transfer ownership while official publish is in flight"
        );
        assert!(
            !path.exists(),
            "worker is still paused before official rename"
        );

        // Unblock worker -> rename + dir fsync completes -> publish gate releases -> handback completes.
        resume_tx.send(()).unwrap();
        let (legacy_stop, legacy_join) = hb_task
            .await
            .unwrap()
            .expect("handback must succeed once in-flight publish completes");
        h.stop_and_join();

        assert!(
            path.exists(),
            "in-flight official rename must have completed BEFORE handback transferred ownership"
        );
        let file_json: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        assert!((file_json["offset_rad"].as_f64().unwrap() - 0.05).abs() < 1e-3);
        assert!(
            !armd::gripper_calib::pending_path_for(&path).exists(),
            ".pending must have been renamed onto the official path"
        );
        {
            let inner = sup.inner().read().await;
            assert!(inner.zero_check_persisting.is_none());
            assert!(
                !inner.core.motion_inhibited_by_config(),
                "completed in-flight publish before handback must leave Legacy uninhibited"
            );
        }
        legacy_stop.store(true, Ordering::Release);
        let _ = legacy_join.join();
    }

    // (b) Stuck filesystem (worker stays blocked inside `publish_gate` past the gate timeout):
    //     handback proceeds after the bounded timeout and Legacy starts with GripperCalibration
    //     marked unconfirmed (`HoldState::Reconciling` + `durability_confirmed == Some(false)`).
    {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gripper_calib_gate_timeout.json");
        let (sup, action_id) = prepare_zero_check_supervisor(path.clone()).await;
        let (entered_tx, entered_rx) = mpsc::sync_channel::<()>(1);
        let (release_tx, release_rx) = mpsc::sync_channel::<()>(1);
        let release_rx = Arc::new(Mutex::new(release_rx));
        let hooks = PersistTestHooks {
            before_publish_rename: Some(Arc::new(move || {
                let _ = entered_tx.send(());
                let _ = release_rx.lock().unwrap().recv_timeout(Duration::from_secs(5));
            })),
            handback_publish_gate_timeout: Some(Duration::from_millis(80)),
            ..Default::default()
        };
        let h = sup
            .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
            .await
            .unwrap();

        tokio::task::spawn_blocking(move || entered_rx.recv_timeout(Duration::from_secs(5)).unwrap())
            .await
            .unwrap();

        // Handback while worker remains stuck past the 80 ms publish-gate timeout.
        let t0 = Instant::now();
        let (legacy_stop, legacy_join) = sup
            .handback_to_legacy_with_live_loop(Duration::from_millis(600), Duration::from_millis(5))
            .await
            .expect("handback must proceed after bounded publish-gate timeout on stuck filesystem");
        let elapsed = t0.elapsed();
        assert!(
            elapsed >= Duration::from_millis(70),
            "handback returned too early before publish-gate timeout: {elapsed:?}"
        );

        {
            let inner = sup.inner().read().await;
            assert!(inner.zero_check_persisting.is_none());
            assert!(
                inner.core.motion_inhibited_by_config(),
                "Legacy must start with motion inhibited (Reconciling) after publish-gate timeout"
            );
            assert_eq!(
                inner
                    .core
                    .config_held(ConfigDomain::GripperCalibration)
                    .map(|h| h.state),
                Some(armd::rt_core::config_iface::HoldState::Reconciling),
                "GripperCalibration must be Reconciling on Legacy after publish-gate timeout"
            );
            let a = inner.last_action.as_ref().expect("last_action present");
            assert_eq!(a.id, action_id);
            assert_eq!(a.durability_confirmed, Some(false), "{a:?}");
        }

        // Release the simulated stuck filesystem so the detached persist worker exits cleanly.
        let _ = release_tx.send(());
        wait_until_async(Duration::from_secs(2), || h.persist_worker_exited()).await;
        h.stop_and_join();
        legacy_stop.store(true, Ordering::Release);
        let _ = legacy_join.join();
    }
}

// ============================================================================
// 11. Off-thread reclamation (> 30 ops) and diagnostics under paused dispatcher
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn off_thread_reclamation_and_diagnostics_under_paused_dispatcher() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(2)))
        .await
        .unwrap();
    let exec_tid = handle.executor_thread_id();
    // Wait until dispatcher has started and served at least one sample.
    wait_until_async(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 5).await;

    // Pause `armd-dispatch` by holding `hub.reader_guard()` on a helper thread.
    let (held_tx, held_rx) = mpsc::sync_channel::<()>(1);
    let (rel_tx, rel_rx) = mpsc::sync_channel::<()>(1);
    let hub = sup.hub().clone();
    let pauser = thread::spawn(move || {
        let _g = hub.reader_guard();
        let _ = held_tx.send(());
        let _ = rel_rx.recv();
    });
    held_rx.recv_timeout(Duration::from_secs(2)).unwrap();

    // Issue 32 maintenance calls with heap/DropProbe payloads while dispatcher is paused!
    // Must never deadlock and EVERY DropProbe must drop on a thread != `exec_tid`.
    let dropped_on = Arc::new(Mutex::new(Vec::new()));
    for i in 0..32 {
        let probe = Box::new(DropProbe { dropped_on: dropped_on.clone() });
        handle.probe_owned_payload(probe).expect("probe maintenance op succeeds while dispatcher paused");
        if i % 4 == 0 {
            let err = handle
                .set_joint_zero_offsets(vec![0.0; 7])
                .unwrap()
                .expect_err("joint zero must be refused on RT executor");
            assert!(
                err.contains("EXECUTOR_UNSUPPORTED"),
                "expected EXECUTOR_UNSUPPORTED refusal, got: {err}"
            );
        }
    }
    let tids = dropped_on.lock().unwrap().clone();
    assert_eq!(tids.len(), 32);
    assert!(
        tids.iter().all(|&tid| tid != exec_tid),
        "maintenance payload dropped on armd-control ({exec_tid:?}): {tids:?}"
    );

    // Let >= 320 releases run while dispatcher is paused -> 256-slot diag ring overflows cleanly!
    let start_steps = handle.stats().steps.load(Ordering::Relaxed);
    wait_until_async(Duration::from_secs(3), || {
        handle.stats().steps.load(Ordering::Relaxed) >= start_steps + 320
    })
    .await;
    assert!(
        handle.stats().diag_dropped.load(Ordering::Relaxed) > 0,
        "expected diag_dropped > 0 while dispatcher paused past 256-slot ring"
    );

    // Unpause dispatcher and verify diagnostics drain into `TickStats`.
    rel_tx.send(()).unwrap();
    pauser.join().unwrap();
    wait_until_async(Duration::from_secs(2), || sup.tick_stats().window > 0).await;
    assert!(!sup.tick_samples().is_empty());

    handle.stop_and_join();
}

// ============================================================================
// 12. CLI startup gate smoke test (`ARMD_RT_OWNER=executor`)
// ============================================================================

#[tokio::test]
async fn cli_startup_gate_allows_mock_and_rejects_non_mock_and_invalid_env() {
    let run_fail = |env_val: &str, follower: &str| -> String {
        let out = Command::new(env!("CARGO_BIN_EXE_armd"))
            .args(["--follower", follower, "--port", "0", "--no-operator-auth"])
            .env("ARMD_RT_OWNER", env_val)
            .env_remove("PORT")
            .output()
            .unwrap();
        assert!(!out.status.success(), "expected failure for ARMD_RT_OWNER={env_val} --follower {follower}");
        format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr))
    };

    let sim_err = run_fail("executor", "sim");
    assert!(sim_err.contains("only qualified for '--follower rebot-dm' and '--follower mock'"), "{sim_err}");
    let so101_err = run_fail("executor", "so-arm101");
    assert!(so101_err.contains("only qualified for '--follower rebot-dm' and '--follower mock'"), "{so101_err}");
    assert!(run_fail("invalid_owner", "mock").contains("ARMD_RT_OWNER"));

    // Positive smoke: `ARMD_RT_OWNER=executor --follower mock` starts on an ephemeral port,
    // serves `/api/v1/observation` (200), gates `/api/v1/torque` (503), and exits cleanly on SIGTERM.
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    assert!(port != 18765 && port != 18001 && port != 18990);
    drop(listener);

    let temp_dir = tempfile::tempdir().unwrap();
    let mut child = Command::new(env!("CARGO_BIN_EXE_armd"))
        .args([
            "--follower",
            "mock",
            "--port",
            &port.to_string(),
            "--no-operator-auth",
            "--log-dir",
            temp_dir.path().to_str().unwrap(),
            "--blackbox-dir",
            temp_dir.path().to_str().unwrap(),
        ])
        .env("ARMD_RT_OWNER", "executor")
        .env_remove("PORT")
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();

    let client = reqwest::Client::builder()
        .timeout(Duration::from_millis(500))
        .build()
        .unwrap();
    let obs_url = format!("http://127.0.0.1:{port}/api/v1/observation");
    let torque_url = format!("http://127.0.0.1:{port}/api/v1/torque");
    let jog_url = format!("http://127.0.0.1:{port}/api/v1/motion/jog");

    let ready_deadline = Instant::now() + Duration::from_secs(5);
    let mut ready = false;
    while Instant::now() < ready_deadline {
        if let Ok(resp) = client.get(&obs_url).send().await {
            if resp.status() == reqwest::StatusCode::OK {
                ready = true;
                break;
            }
        }
        if let Some(status) = child.try_wait().unwrap() {
            panic!("armd exited early with {status}");
        }
        tokio::time::sleep(Duration::from_millis(25)).await;
    }
    assert!(ready, "armd with ARMD_RT_OWNER=executor did not serve /api/v1/observation");

    let torque_resp = client.post(&torque_url).json(&json!({"enable": true})).send().await.unwrap();
    assert_eq!(torque_resp.status(), reqwest::StatusCode::CONFLICT);
    assert!(torque_resp.text().await.unwrap().contains("LEASE_REQUIRED"));

    let jog_resp = client
        .post(&jog_url)
        .json(&json!({"target_positions": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}))
        .send()
        .await
        .unwrap();
    assert_eq!(jog_resp.status(), reqwest::StatusCode::CONFLICT);
    assert!(jog_resp.text().await.unwrap().contains("LEASE_REQUIRED"));

    let legacy_resp = common::send_legacy_only_rest_probe(
        &client,
        &format!("http://127.0.0.1:{port}"),
        None,
    )
    .await;
    assert_eq!(legacy_resp.status(), reqwest::StatusCode::SERVICE_UNAVAILABLE);
    assert!(legacy_resp.text().await.unwrap().contains("EXECUTOR_ROUTING_PENDING"));

    // Send SIGTERM and verify clean shutdown exit (0).
    // SAFETY: valid PID of child process spawned above.
    unsafe {
        libc::kill(child.id() as libc::pid_t, libc::SIGTERM);
    }
    wait_until_async(Duration::from_secs(5), || child.try_wait().unwrap().is_some()).await;
    let status = child.wait().unwrap();
    assert!(status.success(), "armd executor did not exit cleanly on SIGTERM: {status}");
}

// ============================================================================
// 13. Safety, non-blocking torque, auth-before-rename, off-thread drops & legacy E-stop regressions
// ============================================================================

#[test]
fn estop_aborts_pending_damiao_enable_without_tx_and_preserves_torque_state() {
    let clock = MockClock::new();

    // (a) E-stop during `DrainBeforeEnable`: ZERO `CMD_ENABLE` frames transmitted,
    // transition ends `Outcome::Failed("ESTOP_ACTIVE")`, `is_torqued == false`.
    let raw_bus_a = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_bus_a.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv_a = DamiaoArmDriver::new_without_timeout_check(raw_bus_a.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    drv_a.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    drv_a.read_joint_states().unwrap();
    for _ in 0..2 {
        clock.advance(Duration::from_millis(10));
        raw_bus_a.with(|s| s.push_all_feedback());
        drv_a.read_joint_states().unwrap();
    }
    drv_a.set_torque(false).unwrap();
    drv_a.check_mapping_ranges();
    let mut inner_a = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_a));
    inner_a.lease_enabled = false;
    inner_a.register_live_connection(1).unwrap();
    inner_a.rt_executor_owned = true;
    inner_a.tick(0.02);

    let (mut fx_a, mut broker_a, _tw_a, _stop_a) =
        ReleaseFixture::new(inner_a, BootId(31), Capacities { commands: 4, plans: 2, replies: 8 });
    raw_bus_a.clear_log();
    // Queue backlog so Step 2 leaves RX undrained -> Step 3 enters `DrainBeforeEnable` with 0 enable TX.
    raw_bus_a.with(|s| {
        for _ in 0..12 {
            s.push_all_feedback();
        }
    });
    let auth_a = fx_a.core.authority(&fx_a.ctx(fx_a.now()));
    let req_a = broker_a
        .submit(ClientId(1), 1, auth_a, fx_a.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    let r1 = fx_a.step();
    assert!(r1.command.unwrap().1.is_ok());
    assert_eq!(
        raw_bus_a.tx_log().iter().filter(|f| f.data == armd::protocol::damiao::CMD_ENABLE).count(),
        0
    );
    // Latch E-stop BEFORE the next release drains the backlog.
    fx_a.core.e_stop_latched.store(true, Ordering::SeqCst);
    fx_a.core.requested_estop_count.fetch_add(1, Ordering::SeqCst);
    let r2 = fx_a.step();
    assert_eq!(r2.transition_ended, Some((armd::rt_core::broker::ActionId(req_a.0), Outcome::Failed("ESTOP_ACTIVE"))));
    assert_eq!(
        raw_bus_a.tx_log().iter().filter(|f| f.data == armd::protocol::damiao::CMD_ENABLE).count(),
        0,
        "E-stop during DrainBeforeEnable must transmit ZERO CMD_ENABLE frames"
    );
    assert_eq!(fx_a.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    assert!(fx_a.core.safety.has_latched_fault_kind(armd::safety::FaultKind::Estop));
    assert!(fx_a.core.safety.has_latched_fault_code(armd::FaultCode::EnableFailed));
    assert!(
        fx_a.core.is_torqued && fx_a.core.torque_intent == armd::TorqueIntent::On,
        "holds are the default on failed/interrupted enable until an explicit disable is accepted"
    );

    // (b) E-stop AFTER `CMD_ENABLE` transmitted and motors enabled, BEFORE confirmation poll finishes:
    // transition ends `Outcome::Failed("ESTOP_ACTIVE")`, zero extra enable frames, AND honest
    // physical torque state (`is_torqued == true`, `pending_rearm == true`) is preserved!
    let raw_bus_b = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_bus_b.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv_b = DamiaoArmDriver::new_without_timeout_check(raw_bus_b.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_b.read_joint_states().unwrap();
    drv_b.check_mapping_ranges();
    let mut inner_b = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_b));
    inner_b.lease_enabled = false;
    inner_b.register_live_connection(1).unwrap();
    inner_b.rt_executor_owned = true;
    inner_b.tick(0.02);

    let (mut fx_b, mut broker_b, _tw_b, _stop_b) =
        ReleaseFixture::new(inner_b, BootId(32), Capacities { commands: 4, plans: 2, replies: 8 });
    // Delay torque reply beyond release 1 so `begin_torque_budgeted` sends CMD_ENABLE and stays Pending.
    raw_bus_b.with(|s| {
        for m in &mut s.motors {
            m.torque_reply_delay = Duration::from_millis(50);
        }
    });
    raw_bus_b.clear_log();
    let auth_b = fx_b.core.authority(&fx_b.ctx(fx_b.now()));
    let req_b = broker_b
        .submit(ClientId(1), 1, auth_b, fx_b.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    let rb1 = fx_b.step();
    assert!(rb1.command.unwrap().1.is_ok());
    let tx_after_begin = raw_bus_b
        .tx_log()
        .iter()
        .filter(|f| f.data == armd::protocol::damiao::CMD_ENABLE)
        .count();
    assert_eq!(tx_after_begin, 7, "all 7 motors received initial CMD_ENABLE");

    // Motors physically enabled (replies queued after 50ms), then E-stop triggers before confirmation!
    clock.advance(Duration::from_millis(60));
    fx_b.core.e_stop_latched.store(true, Ordering::SeqCst);
    fx_b.core.requested_estop_count.fetch_add(1, Ordering::SeqCst);
    let rb2 = fx_b.step();
    assert_eq!(rb2.transition_ended, Some((armd::rt_core::broker::ActionId(req_b.0), Outcome::Failed("ESTOP_ACTIVE"))));
    assert_eq!(
        raw_bus_b.tx_log().iter().filter(|f| f.data == armd::protocol::damiao::CMD_ENABLE).count(),
        tx_after_begin,
        "no further CMD_ENABLE frames allowed after E-stop"
    );
    assert_eq!(fx_b.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    assert!(fx_b.core.safety.has_latched_fault_kind(armd::safety::FaultKind::Estop));
    assert!(fx_b.core.safety.has_latched_fault_code(armd::FaultCode::EnableFailed));
    assert!(fx_b.core.is_torqued, "honest physical torque state must stay true after partial/complete enable + E-stop");
    assert!(fx_b.core.pending_rearm);

    // (c) Concurrent `e_stop_latched` inside `send_enable` TX loop aborts remaining motors with ESTOP_ACTIVE,
    // enters FailedHold + ENABLE_FAILED while preserving the E-stop latch.
    let raw_bus_c2 = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_bus_c2.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut inner_c2 = SupervisorInner::new(ArmConfig::rebot_dm());
    inner_c2.lease_enabled = false;
    inner_c2.register_live_connection(1).unwrap();
    inner_c2.rt_executor_owned = true;
    let mut bus_c2 = CountingBus::new(raw_bus_c2.clone(), Some(clock.clone()));
    bus_c2.estop_state_on_tx = Some((inner_c2.estop_state.clone(), 3));
    let mut drv_c2 = DamiaoArmDriver::new_without_timeout_check(bus_c2.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_c2.read_joint_states().unwrap();
    drv_c2.check_mapping_ranges();
    // Reset counters after setup range-check TXs so E-stop triggers on the 3rd CMD_ENABLE frame.
    bus_c2.tx_seen.store(0, Ordering::SeqCst);
    inner_c2.requested_estop_count.store(0, Ordering::SeqCst);
    inner_c2 = inner_c2.with_driver(Box::new(drv_c2));
    inner_c2.tick(0.02);
    bus_c2.tx_seen.store(0, Ordering::SeqCst);
    inner_c2.requested_estop_count.store(0, Ordering::SeqCst);
    raw_bus_c2.clear_log();
    let (mut fx_c, mut broker_c, _tw_c, _stop_c) =
        ReleaseFixture::new(inner_c2, BootId(33), Capacities { commands: 4, plans: 2, replies: 8 });
    let auth_c = fx_c.core.authority(&fx_c.ctx(fx_c.now()));
    let req_c = broker_c
        .submit(ClientId(1), 1, auth_c, fx_c.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    let rc1 = fx_c.step();
    assert!(rc1.command.unwrap().1.is_ok(), "started enable transition reports terminal outcome");
    let ended = rc1.transition_ended.or_else(|| fx_c.step().transition_ended);
    assert_eq!(
        ended,
        Some((armd::rt_core::broker::ActionId(req_c.0), Outcome::Failed("ESTOP_ACTIVE")))
    );
    assert_eq!(
        raw_bus_c2.tx_log().iter().filter(|f| f.data == armd::protocol::damiao::CMD_ENABLE).count(),
        3,
        "must stop transmitting CMD_ENABLE immediately when E-stop latches on frame 3"
    );
    assert_eq!(fx_c.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    assert!(fx_c.core.safety.has_latched_fault_kind(armd::safety::FaultKind::Estop), "E-stop latch must be preserved");
    assert!(fx_c.core.safety.has_latched_fault_code(armd::FaultCode::EnableFailed), "interruption enters unified ENABLE_FAILED");
    assert!(fx_c.core.is_torqued, "partial enable before E-stop must preserve is_torqued=true");
}

#[test]
fn rt_torque_paths_refuse_blocking_immediate_and_use_budgeted_disable_cleanup() {
    let clock = MockClock::new();
    let raw_bus = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let bus = CountingBus::new(raw_bus.clone(), Some(clock.clone()));
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();

    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.rt_executor_owned = true;
    inner.tick(0.02);

    let (mut fx, mut broker, _tw, _stop) =
        ReleaseFixture::new(inner, BootId(34), Capacities { commands: 4, plans: 2, replies: 8 });

    // (a) ImmediateOp::TorqueOn / TorqueOff refused with UNSUPPORTED when driver is attached (0 TX/RX).
    raw_bus.clear_log();
    let auth = fx.core.authority(&fx.ctx(fx.now()));
    broker
        .submit(ClientId(1), 1, auth, fx.now() + Duration::from_secs(5), Submit::Immediate(ImmediateOp::TorqueOn))
        .unwrap();
    let r_on = fx.step();
    assert_eq!(r_on.command.unwrap().1, Err("UNSUPPORTED"));
    broker
        .submit(ClientId(1), 2, auth, fx.now() + Duration::from_secs(5), Submit::Immediate(ImmediateOp::TorqueOff))
        .unwrap();
    let r_off = fx.step();
    assert_eq!(r_off.command.unwrap().1, Err("UNSUPPORTED"));
    assert_eq!(raw_bus.tx_log().len(), 0, "refused ImmediateOp torque must transmit 0 bus frames");

    // (b) Enable failure at rest with fresh feedback uses the single budgeted reducer
    // (no blocking read_joint_states / sleep, NO automatic rollback at any pose) and enters
    // FailedHold + ENABLE_FAILED; an explicit TorqueOff at rest uses budgeted disable and
    // completes within Step 2's single RX pass!
    raw_bus.with(|s| {
        s.motors[3].drop_torque_frames = 10;
    });
    let auth_fail = fx.core.authority(&fx.ctx(fx.now()));
    broker
        .submit(ClientId(1), 3, auth_fail, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    let r_start = fx.step();
    assert!(r_start.command.unwrap().1.is_ok());

    // Advance past Damiao enable confirmation timeout while all motors report fresh feedback
    // at rest -> transition fails without extra blocking RX and enters FailedHold (0 disables!).
    let mut failed_outcome = None;
    for _ in 0..30 {
        clock.advance(Duration::from_millis(20));
        raw_bus.with(|s| s.push_all_feedback());
        bus.rx_calls.store(0, Ordering::SeqCst);
        let r = fx.step();
        assert!(bus.rx_calls.load(Ordering::SeqCst) <= 64, "step exceeded single RX budget");
        if let Some((_, o)) = r.transition_ended {
            failed_outcome = Some(o);
            break;
        }
    }
    assert_eq!(failed_outcome, Some(Outcome::Failed("ENABLE_FAILED")));
    assert_eq!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    assert!(!fx.core.disable_pending, "failed enable must not trigger automatic rollback disable");
    assert!(fx.core.is_torqued);
    assert_eq!(
        raw_bus.tx_log().iter().filter(|f| f.data == armd::protocol::damiao::CMD_DISABLE).count(),
        0,
        "failed enable at rest must send ZERO automatic rollback disable frames"
    );

    // Explicit TorqueOff at rest goes through the rest gate (K=3 rest-pose ticks) and completes within the single RX budget.
    raw_bus.with(|s| {
        s.motors[3].drop_torque_frames = 0;
    });
    for _ in 0..3 {
        clock.advance(Duration::from_millis(10));
        raw_bus.with(|s| s.push_all_feedback());
        let _ = fx.step();
    }
    let auth_off = fx.core.authority(&fx.ctx(fx.now()));
    broker
        .submit(ClientId(1), 4, auth_off, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOff))
        .unwrap();
    let r_off_start = fx.step();
    assert!(r_off_start.command.unwrap().1.is_ok());
    let mut off_outcome = None;
    for _ in 0..20 {
        clock.advance(Duration::from_millis(20));
        raw_bus.with(|s| s.push_all_feedback());
        bus.rx_calls.store(0, Ordering::SeqCst);
        let r = fx.step();
        assert!(bus.rx_calls.load(Ordering::SeqCst) <= 64);
        if let Some((_, o)) = r.transition_ended {
            off_outcome = Some(o);
            break;
        }
    }
    assert_eq!(off_outcome, Some(Outcome::Completed));
    assert!(!fx.core.disable_pending && !fx.core.is_torqued, "explicit TorqueOff must confirm in Step 2");

    // (c) Thermal trip under `rt_executor_owned == true` triggers non-blocking `request_disable()`
    // with 0 RX in Step 5 and finishes disable confirmation in Step 2!
    let cleared = fx.core.clear_fault_executor(fx.now() + Duration::from_millis(50));
    assert_eq!(cleared.unwrap(), SafetyState::Idle);
    let auth_re = fx.core.authority(&fx.ctx(fx.now()));
    broker
        .submit(ClientId(1), 4, auth_re, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    for _ in 0..10 {
        clock.advance(Duration::from_millis(20));
        let r = fx.step();
        if r.transition_ended.is_some() {
            break;
        }
    }
    assert!(fx.core.is_torqued);

    // Inject over-temperature on motor 0 -> Step 5 triggers ThermalTrip -> non-blocking request_disable().
    clock.advance(Duration::from_millis(20));
    raw_bus.with(|s| s.push_all_feedback());
    let _ = fx.core.poll_hardware(&ServiceBudget::for_release(fx.now(), fx.now() + Duration::from_millis(20)));
    fx.core.temperatures[0] = 95.0;
    bus.rx_calls.store(0, Ordering::SeqCst);
    let _ = fx.core.advance_output(0.02, 99);
    assert_eq!(
        bus.rx_calls.load(Ordering::SeqCst),
        0,
        "ThermalTrip request_disable under rt_executor_owned must perform 0 RX calls"
    );
    assert!(matches!(fx.core.safety.state(), SafetyState::Fault(_)));
    raw_bus.with(|s| s.push_all_feedback());
    for _ in 0..10 {
        clock.advance(Duration::from_millis(20));
        let _ = fx.step();
        if !fx.core.disable_pending && !fx.core.is_torqued {
            break;
        }
    }
    assert!(!fx.core.disable_pending && !fx.core.is_torqued, "thermal-trip background disable must confirm");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn two_phase_persistence_rechecks_operator_auth_before_rename_and_drops_payloads_off_thread() {
    // (a) Enforced OperatorAuth unlocked at zero_check start, then locked AFTER reservation grant
    // and BEFORE `staged.rename_only()` -> file NOT renamed on disk, action fails OPERATOR_REQUIRED,
    // config hold released (`config_inhibited == false`).
    let dir_a = tempfile::tempdir().unwrap();
    let path_a = dir_a.path().join("gripper_calib_auth.json");
    let auth = OperatorAuth::enforced("4321", 60);
    let (token, _ttl) = auth.unlock("4321").unwrap();

    let sup_a = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let id_a = {
        let mut inner = sup_a.inner().write().await;
        inner.lease_enabled = false;
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.measured_positions[6] = -0.05;
        inner.commanded_positions[6] = -0.05;
        inner.target_positions[6] = -0.05;
        inner.gripper_calib_path = Some(path_a.clone());
        inner.set_mock_gripper_stall_offset(Some(0.05));
        let epoch = inner.safety.epoch_id();
        let (id, _) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper_zero_check_with_auth(__a,
                &json!({"threshold_rad": 0.10, "store_offset": true}),
                epoch,
                Some((auth.clone(), Some(token.clone()))),
            )) } }
            .unwrap();
        id
    };

    let (at_barrier_tx, at_barrier_rx) = mpsc::sync_channel::<()>(1);
    let (go_tx, go_rx) = mpsc::sync_channel::<()>(1);
    let go_rx = Arc::new(Mutex::new(go_rx));
    let payload_drops_a = Arc::new(Mutex::new(Vec::new()));
    let payload_probe_a: Box<dyn std::any::Any + Send> =
        Box::new(DropProbe { dropped_on: payload_drops_a.clone() });
    let hooks_a = PersistTestHooks {
        after_grant_before_rename: Some(Arc::new(move || {
            let _ = at_barrier_tx.send(());
            let _ = go_rx.lock().unwrap().recv();
            false
        })),
        payload_drop_probe: Some(Arc::new(Mutex::new(Some(payload_probe_a)))),
        ..Default::default()
    };
    let h_a = sup_a
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_a)
        .await
        .unwrap();
    let exec_tid_a = h_a.executor_thread_id();
    at_barrier_rx.recv_timeout(Duration::from_secs(3)).unwrap();
    // Lock operator session while worker is paused between grant and rename!
    auth.lock(Some(&token));
    go_tx.send(()).unwrap();

    let a_res = wait_action_terminal(&h_a, id_a).await;
    assert_eq!(a_res.state, "failed", "{a_res:?}");
    assert_eq!(a_res.code.as_deref(), Some("OPERATOR_REQUIRED"), "{a_res:?}");
    assert!(!path_a.exists(), "locked operator session before rename must NOT rename file onto disk");
    assert!(!h_a.planning_snapshot().unwrap().config_inhibited, "abort before rename must clear config hold");
    let tids_a = payload_drops_a.lock().unwrap().clone();
    assert_eq!(tids_a.len(), 1);
    assert_ne!(tids_a[0], exec_tid_a, "Reserve payload probe dropped on armd-control!");
    h_a.stop_and_join();

    // (b) Payload probe on REFUSED Reserve (E-stop before grant) also drops strictly off `armd-control`.
    let dir_b = tempfile::tempdir().unwrap();
    let path_b = dir_b.path().join("gripper_calib_refused.json");
    let (sup_b, _id_b) = prepare_zero_check_supervisor(path_b.clone()).await;
    let cw_lock = sup_b.config_write_lock();
    let cw_guard = cw_lock.lock().await;
    let payload_drops_b = Arc::new(Mutex::new(Vec::new()));
    let payload_probe_b: Box<dyn std::any::Any + Send> =
        Box::new(DropProbe { dropped_on: payload_drops_b.clone() });
    let hooks_b = PersistTestHooks {
        payload_drop_probe: Some(Arc::new(Mutex::new(Some(payload_probe_b)))),
        ..Default::default()
    };
    let h_b = sup_b
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_b)
        .await
        .unwrap();
    let exec_tid_b = h_b.executor_thread_id();
    wait_until_async(Duration::from_secs(3), || {
        h_b.observation().is_ok_and(|o| o.gripper_zero.as_ref().is_some_and(|g| g.state == "checked"))
    })
    .await;
    sup_b.trigger_e_stop_checked().await.unwrap();
    drop(cw_guard);
    wait_until_async(Duration::from_secs(2), || !payload_drops_b.lock().unwrap().is_empty()).await;
    let tids_b = payload_drops_b.lock().unwrap().clone();
    assert_eq!(tids_b.len(), 1);
    assert_ne!(tids_b[0], exec_tid_b, "refused Reserve payload probe dropped on armd-control!");
    assert!(!path_b.exists());
    h_b.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_estop_waiter_keeps_pinned_epoch_after_intervening_clear_fault() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    // Hold `inner.write()` so FIFO write waiters queue in exact order:
    //   1. Caller B (`trigger_e_stop_checked`, req = 1)
    //   2. `clear_fault()` (waits behind Caller B)
    //   3. Caller A (`trigger_e_stop_checked`, req = 2; registered BEFORE Caller B runs!)
    // When `hold` drops:
    //   - Caller B runs `consume_pending_estop()` which sees `req = 2` and resolves BOTH Caller B
    //     and Caller A at `(EStop, epoch_B)`.
    //   - `clear_fault()` then runs, transitioning the supervisor to `(Idle, epoch_after_clear)`.
    //   - Caller A wakes up last and MUST return its pinned `(EStop, epoch_B)`, NOT `(Idle, epoch_after_clear)`!
    let hold = sup.inner().write().await;

    let sup_b = sup.clone();
    let task_b = tokio::spawn(async move { sup_b.trigger_e_stop_checked().await });
    tokio::time::sleep(Duration::from_millis(15)).await;

    let sup_clear = sup.clone();
    let task_clear = tokio::spawn(async move { sup_clear.clear_fault().await });
    tokio::time::sleep(Duration::from_millis(15)).await;

    let sup_a = sup.clone();
    let task_a = tokio::spawn(async move { sup_a.trigger_e_stop_checked().await });
    tokio::time::sleep(Duration::from_millis(15)).await;

    drop(hold);

    let (res_b, res_clear, res_a) = tokio::time::timeout(Duration::from_secs(3), async {
        tokio::join!(task_b, task_clear, task_a)
    })
    .await
    .expect("legacy E-stop + intervening clear_fault must not hang");

    let (st_b, ep_b) = res_b.unwrap().expect("Caller B succeeded");
    let cleared_state = res_clear.unwrap().expect("intervening clear_fault succeeded");
    let (st_a, ep_a) = res_a.unwrap().expect("Caller A succeeded");
    let final_epoch = sup.inner().read().await.safety.epoch_id();

    assert_eq!(st_b, SafetyState::EStop);
    assert_eq!(cleared_state, SafetyState::Idle);
    assert!(final_epoch > ep_b, "clear_fault must have advanced epoch past E-stop ({final_epoch} <= {ep_b})");
    assert_eq!(st_a, SafetyState::EStop, "Caller A must return pinned EStop, not post-clear Idle");
    assert_eq!(ep_a, ep_b, "Caller A must return pinned E-stop epoch, not post-clear epoch");
}

// ============================================================================
// 14. Convergence invariants (R2 + Plan Review): mid-retry/mode-restore E-stop,
//     immutable E-stop journal + full-ring ClearFault, RT capability gates & legacy
//     SLCAN preservation, post-publish supersession, zero-alloc releases & wakes,
//     atomic CommitShutdown, and stop-aware persistence lock
// ============================================================================

#[test]
fn damiao_mid_retry_and_mode_restore_estop_and_legacy_gravity_comp_exit() {
    use armd::driver::GripperPosForce;
    use armd::protocol::damiao::CMD_ENABLE;

    let clock = MockClock::new();

    // (a) Mid-retry E-stop inside `retransmit_enable`: motors drop the initial enable frame so
    // `poll_enable` enters `Service::Retry` at +25ms; E-stop latches on retry frame 2 ->
    // 0 further CMD_ENABLE frames sent, `torque_hs` abandoned, 0 alloc/free under TimedAlloc!
    let raw_bus_r = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_bus_r.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
        for m in &mut s.motors {
            m.drop_torque_frames = 1;
        }
    });
    let mut inner_r = SupervisorInner::new(ArmConfig::rebot_dm());
    inner_r.lease_enabled = false;
    inner_r.register_live_connection(1).unwrap();
    inner_r.rt_executor_owned = true;
    let mut bus_r = CountingBus::new(raw_bus_r.clone(), Some(clock.clone()));
    // 7 initial CMD_ENABLE + 7 urgent watchdog POS_VEL holds at +30ms + 2 retry CMD_ENABLE = 16
    bus_r.estop_state_on_tx = Some((inner_r.estop_state.clone(), 16));
    let mut drv_r = DamiaoArmDriver::new_without_timeout_check(bus_r.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_r.read_joint_states().unwrap();
    drv_r.check_mapping_ranges();
    drv_r.set_rt_mode(true);
    bus_r.tx_seen.store(0, Ordering::SeqCst);
    inner_r.requested_estop_count.store(0, Ordering::SeqCst);
    inner_r = inner_r.with_driver(Box::new(drv_r));
    inner_r.tick(0.02);
    bus_r.tx_seen.store(0, Ordering::SeqCst);
    inner_r.requested_estop_count.store(0, Ordering::SeqCst);
    raw_bus_r.clear_log();

    let (mut fx_r, mut broker_r, _tw_r, _stop_r) =
        ReleaseFixture::new(inner_r, BootId(41), Capacities { commands: 4, plans: 2, replies: 8 });
    let auth_r = fx_r.core.authority(&fx_r.ctx(fx_r.now()));
    let req_r = broker_r
        .submit(ClientId(1), 1, auth_r, fx_r.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    let r1 = fx_r.step();
    assert!(r1.command.unwrap().1.is_ok());
    assert_eq!(raw_bus_r.tx_log().iter().filter(|f| f.data == CMD_ENABLE).count(), 7);

    // Advance 30ms past first retry offset (25ms), time allocator across the retry step!
    clock.advance(Duration::from_millis(30));
    armd::diagnostics::alloc::time_this_thread();
    let _ = armd::diagnostics::alloc::take();
    let p_retry = fx_r.core.poll_hardware(&ServiceBudget::for_release(fx_r.now(), fx_r.now() + Duration::from_millis(20)));
    let retry_allocs = armd::diagnostics::alloc::take();
    assert_eq!(p_retry.torque, Some(Err("ESTOP_ACTIVE")), "{p_retry:?}");
    assert_eq!(
        raw_bus_r.tx_log().iter().filter(|f| f.data == CMD_ENABLE).count(),
        9,
        "mid-retry E-stop on retry frame 2 must stop remaining 5 retries (7 initial + 2 retries = 9)"
    );
    assert!(!fx_r.core.torque_transition_pending(), "torque_hs must be abandoned after mid-retry E-stop");
    assert_eq!(retry_allocs.calls, 0, "mid-retry E-stop abandonment must perform 0 alloc/free: {retry_allocs:?}");
    let _ = req_r;

    // (b) Unwarmed Damiao PosForce mode-restore completion AND mid-TX E-stop abandonment:
    // 0 alloc/free on the very first restore/readback without prior buffer warming!
    let make_pf_drv = |bus: CountingBus| {
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap()
            .with_gripper_pos_force(GripperPosForce {
                joint: 6,
                current_raw: 1500,
                close_speed_rad_s: 1.0,
                closed_rad: -0.2,
                open_rad: 0.6,
                calibrated: true,
                ceiling_torque_nm: Some(1.0),
                torque_reference: Some("bench".into()),
            })
            .unwrap();
        d.read_joint_states().unwrap();
        d.set_rt_mode(true);
        d
    };

    // (b1) First-time unwarmed mode-restore + readback completion -> 0 alloc/free!
    let raw_pf1 = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_pf1.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let bus_pf1 = CountingBus::new(raw_pf1.clone(), Some(clock.clone()));
    let mut drv_pf1 = make_pf_drv(bus_pf1.clone());
    // Clear range check to verified without warming register_replies/register_reply_log!
    // Mark range check done via check_mapping_ranges? No — test directly on a fresh driver whose
    // range_check is None (only set when check_mapping_ranges ran), so register_replies is UNWARMED!
    assert_eq!(drv_pf1.range_check(), None);
    let _ = armd::diagnostics::alloc::take();
    let p0 = drv_pf1.begin_torque_budgeted(true, 0).unwrap();
    assert!(matches!(p0, TorqueProgress::Pending { .. }));
    let mut done = false;
    for _ in 0..15 {
        clock.advance(Duration::from_millis(5));
        match drv_pf1.poll_torque_budgeted(clock.now() + Duration::from_millis(20), 64).unwrap() {
            TorqueProgress::Done(TorqueOutcome::Confirmed) => {
                done = true;
                break;
            }
            TorqueProgress::Pending { .. } => {}
            other => panic!("unexpected torque outcome: {other:?}"),
        }
    }
    let pf1_allocs = armd::diagnostics::alloc::take();
    assert!(done, "unwarmed PosForce mode-restore + readback + enable must confirm");
    assert_eq!(pf1_allocs.calls, 0, "unwarmed mode-restore + readback + enable must do 0 alloc/free: {pf1_allocs:?}");

    // (b2) Mid-TX E-stop inside `write_modes_send` (after initial urgent checkpoint) -> 0 alloc/free,
    // 0 further frames, `EstopInhibited`!
    let raw_pf2 = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_pf2.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let estop_req_pf2 = Arc::new(std::sync::atomic::AtomicU64::new(0));
    let estop_app_pf2 = Arc::new(std::sync::atomic::AtomicU64::new(0));
    let mut bus_pf2 = CountingBus::new(raw_pf2.clone(), Some(clock.clone()));
    bus_pf2.estop_on_tx = Some((estop_req_pf2.clone(), 1)); // latch on very first mode-write frame!
    let mut drv_pf2 = make_pf_drv(bus_pf2.clone());
    // Establish an empty-queue receive bound before pushing fresh J7 feedback so
    // `begin_torque_budgeted(true, 0)` enters `write_modes_send` directly (testing mid-TX E-stop).
    raw_pf2.with(|s| s.push_all_feedback());
    drv_pf2.read_joint_states().unwrap();
    drv_pf2.set_estop_gate(armd::rt_core::urgent::EstopGate::new(estop_req_pf2.clone(), estop_app_pf2));
    // Ensure flush gets inhibited right after the 1st mode write frame!
    bus_pf2.tx_seen.store(0, Ordering::SeqCst);
    estop_req_pf2.store(0, Ordering::SeqCst);
    raw_pf2.clear_log();
    let _ = armd::diagnostics::alloc::take();
    let err_pf2 = drv_pf2.begin_torque_budgeted(true, 0).unwrap_err();
    let pf2_allocs = armd::diagnostics::alloc::take();
    assert!(armd::driver::is_estop_inhibited(&err_pf2), "{err_pf2:?}");
    assert!(!drv_pf2.torque_transition_pending());
    assert_eq!(raw_pf2.tx_log().len(), 1, "must abort before flush / further frames on frame 1 E-stop");
    assert_eq!(pf2_allocs.calls, 0, "mid-mode-restore E-stop abandonment must do 0 alloc/free: {pf2_allocs:?}");

    // (c) Legacy `set_joint_modes` (used by gravity-comp exit AFTER E-stop has latched) STILL succeeds!
    let raw_gc = FakeBus::with_clock(&dm_limits(), clock.clone());
    raw_gc.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv_gc = DamiaoArmDriver::new_without_timeout_check(raw_gc.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let latched = Arc::new(AtomicBool::new(true));
    drv_gc.set_abort_flag(latched);
    drv_gc.read_joint_states().unwrap();
    let modes = vec![armd::driver::JointMode::Position; 7];
    let hold: Vec<JointTarget> = vec![JointTarget::position(0.0); 7];
    drv_gc
        .set_joint_modes(&modes, &hold)
        .expect("legacy set_joint_modes (gravity-comp exit after E-stop) must remain allowed");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn immutable_estop_ack_journal_clear_fault_full_ring_and_legacy_handoff() {
    use armd::safety::{FaultCode, FaultReason};

    // (a) `consume_pending_estop` + `apply_stop_policy(EStopLatch)` under TimedAlloc (with default
    // `policy-runtime` enabled) from Idle, Armed, EStop, Fault(Other(String)), and Fault(JointLimitExceeded) -> 0 alloc/free!
    armd::diagnostics::alloc::time_this_thread();
    for case in ["idle", "armed", "estop", "fault_other", "fault_joint_limit"] {
        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
        inner.lease_enabled = false;
        match case {
            "idle" => {}
            "armed" => {
                { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
            }
            "estop" => {
                inner.safety.trigger_e_stop();
            }
            "fault_other" => {
                inner.safety.trigger_fault_coded(
                    FaultCode::Other,
                    FaultReason::Other("pre-existing heap fault reason".into()),
                );
            }
            "fault_joint_limit" => {
                inner.safety.trigger_fault_coded(
                    FaultCode::JointLimit,
                    FaultReason::JointLimitExceeded {
                        joint_idx: 2,
                        joint_name: "joint_3_elbow".into(),
                        value: 3.2,
                        min: -2.0,
                        max: 2.0,
                    },
                );
            }
            _ => unreachable!(),
        }
        inner.requested_estop_count.fetch_add(1, Ordering::SeqCst);
        let _ = armd::diagnostics::alloc::take();
        assert!(inner.apply_estop());
        let allocs = armd::diagnostics::alloc::take();
        assert_eq!(allocs.calls, 0, "consume_pending_estop allocated/freed in state {case}: {allocs:?}");

        // Also directly prove `clear_fault_executor` + `take_retired_state_arc` does 0 alloc/free
        // even when `SafetyManager::state_arc` holds the SOLE strong reference (refcount == 1)
        // to a heap-bearing Fault!
        if matches!(case, "fault_other" | "fault_joint_limit") {
            let mut sole = SupervisorInner::new(ArmConfig::rebot_dm());
            sole.lease_enabled = false;
            sole.safety.set_off_thread_reclaim(true);
            match case {
                "fault_other" => {
                    sole.safety.trigger_fault_coded(
                        FaultCode::Other,
                        FaultReason::Other("sole-ref heap fault reason".into()),
                    );
                }
                "fault_joint_limit" => {
                    sole.safety.trigger_fault_coded(
                        FaultCode::JointLimit,
                        FaultReason::JointLimitExceeded {
                            joint_idx: 2,
                            joint_name: "joint_3_elbow".into(),
                            value: 3.2,
                            min: -2.0,
                            max: 2.0,
                        },
                    );
                }
                _ => unreachable!(),
            }
            let _ = armd::diagnostics::alloc::take();
            let cleared = sole.clear_fault_executor(Instant::now() + Duration::from_millis(20)).unwrap();
            let retired = sole.safety.pop_retired_state_arc();
            let clear_allocs = armd::diagnostics::alloc::take();
            assert_eq!(cleared, SafetyState::Idle);
            assert!(retired.is_some(), "heap-bearing Fault must be retired via pop_retired_state_arc");
            assert_eq!(
                clear_allocs.calls, 0,
                "sole-ref clear_fault_executor allocated/freed in state {case}: {clear_allocs:?}"
            );
            drop(retired);
        }
    }

    // (b) Full 64-slot ack ring + heap-bearing Fault(Other(String)) AND Fault(JointLimitExceeded) +
    // overflow + ClearFault maintenance:
    //   - All 72 full-ring / overflow Fault E-stop releases do 0 alloc/free on `armd-control`
    //   - `trigger_e_stop_checked()` before ClearFault pins exact `(Fault(fault_case), fault_epoch)`
    //   - Two-step ClearFault transitions `Fault -> EStop -> Idle` while `armd-dispatch` is paused,
    //     retiring the Fault `Arc<SafetyState>` off-thread via `MaintReply`
    for fault_case in [
        FaultReason::Other("heap fault other payload".into()),
        FaultReason::JointLimitExceeded {
            joint_idx: 1,
            joint_name: "joint_2_shoulder".into(),
            value: 3.1,
            min: -2.5,
            max: 2.5,
        },
    ] {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let req_ctr = {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            inner.safety.trigger_fault_coded(FaultCode::Other, fault_case.clone());
            inner.requested_estop_count.clone()
        };
        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(4));
        cfg.alloc_timing = true;
        let handle = sup.start_executor(cfg.clone()).await.unwrap();
        // Warm all 3 observation triple-buffer slots before measuring steady-state Fault E-stop releases.
        wait_until_async(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 6).await;

        let fault_epoch = sup.observation().await.unwrap().epoch_id;

        // First verify a real `trigger_e_stop_checked()` while in Fault preserves `Fault(fault_case)` and advances epoch.
        let (es0_st, es0_ep) = sup.trigger_e_stop_checked().await.unwrap();
        assert_eq!(es0_st, SafetyState::Fault(fault_case.clone()));
        assert_eq!(es0_ep, fault_epoch + 1);
        // Let all 3 triple-buffer observation slots settle after the initial E-stop latch.
        let settled_at = handle.stats().steps.load(Ordering::Relaxed);
        wait_until_async(Duration::from_secs(1), || {
            handle.stats().steps.load(Ordering::Relaxed) >= settled_at + 4
        })
        .await;
        let _ = sup.observation().await;
        let settled_at2 = handle.stats().steps.load(Ordering::Relaxed);
        wait_until_async(Duration::from_secs(1), || {
            handle.stats().steps.load(Ordering::Relaxed) >= settled_at2 + 4
        })
        .await;

        // Pause `armd-dispatch` so the 64-slot `estop_ack_tx` SPSC ring is NOT drained!
        let (held_tx, held_rx) = mpsc::sync_channel::<()>(1);
        let (rel_tx, rel_rx) = mpsc::sync_channel::<()>(1);
        let hub = sup.hub().clone();
        let pauser = thread::spawn(move || {
            let _g = hub.reader_guard();
            let _ = held_tx.send(());
            let _ = rel_rx.recv();
        });
        held_rx.recv_timeout(Duration::from_secs(2)).unwrap();

        let pre_flood_samples = sup.tick_samples().len();
        // Pump 72 distinct E-stop generations across 72 releases while `armd-dispatch` is paused
        // (no caller calls `reg.drain()`): fills ALL 64 slots of `estop_ack_tx` with `Arc<SafetyState>`
        // clones of `Fault(fault_case)` and overflows 8 more into `estop_overflow_gen`!
        for _ in 0..72 {
            req_ctr.fetch_add(1, Ordering::SeqCst);
            let st_now = handle.stats().steps.load(Ordering::Relaxed);
            wait_until_async(Duration::from_secs(1), || {
                handle.stats().steps.load(Ordering::Relaxed) > st_now
            })
            .await;
        }
        // Unpause dispatcher briefly to inspect the 72 full-ring + overflow releases' alloc counts,
        // wait: keep it paused through ClearFault too so ClearFault runs WHILE the ring is full!
        let clear_1 = handle.clear_fault_async().await.unwrap();
        assert_eq!(clear_1.unwrap(), SafetyState::EStop, "Fault + latched EStop clears to EStop first");
        let clear_2 = handle.clear_fault_async().await.unwrap();
        assert_eq!(clear_2.unwrap(), SafetyState::Idle, "second clear_fault clears EStop to Idle");

        // Unpause dispatcher so off-thread draining consumes all 64 queued Fault acks + overflow watermark
        // and drops every `Arc<SafetyState>` strictly off `armd-control`!
        rel_tx.send(()).unwrap();
        pauser.join().unwrap();

        // Wait for diagnostics ring drain and assert ZERO allocator calls across all 72 full-ring + overflow
        // Fault E-stop releases (skipping the initial triple-buffer warm-up and final ClearFault triple-buffer
        // slot string transition in pre-existing `write_observation_into`, which is Step 5 scope).
        let st_done = handle.stats().steps.load(Ordering::Relaxed);
        wait_until_async(Duration::from_secs(1), || {
            handle.stats().steps.load(Ordering::Relaxed) >= st_done + 3
        })
        .await;
        let samples = sup.tick_samples();
        assert!(samples.len() >= pre_flood_samples + 72, "expected >= 72 flood samples, got {}", samples.len());
        let nonzero: Vec<(usize, u32)> = samples
            .iter()
            .enumerate()
            .filter(|(_, s)| s.usage.lock_alloc_calls > 0)
            .map(|(i, s)| (i, s.usage.lock_alloc_calls))
            .collect();
        let flood_slice = &samples[pre_flood_samples..pre_flood_samples + 72];
        let max_flood_allocs = flood_slice.iter().map(|s| s.usage.lock_alloc_calls).max().unwrap_or(0);
        assert_eq!(
            max_flood_allocs, 0,
            "all 72 full-ring + overflow Fault E-stop releases must do 0 alloc/free on armd-control (pre={pre_flood_samples}, total={}, nonzero={nonzero:?})",
            samples.len()
        );
        assert_eq!(sup.observation().await.unwrap().safety_state, SafetyState::Idle);
        handle.stop_and_join();
    }

    // (c) Legacy `control_tick()` applies E-stop BEFORE `start_executor` handoff ->
    // queued `trigger_e_stop_checked()` resolves to exact `(EStop, epoch)` without hanging across handoff!
    let sup_leg = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let hold = sup_leg.inner().write().await;
    let s_tick = sup_leg.clone();
    let t_tick = tokio::spawn(async move { s_tick.control_tick(0.02).await });
    tokio::time::sleep(Duration::from_millis(10)).await;
    let s_es = sup_leg.clone();
    let t_es = tokio::spawn(async move { s_es.trigger_e_stop_checked().await });
    tokio::time::sleep(Duration::from_millis(10)).await;
    let s_xf = sup_leg.clone();
    let t_xf = tokio::spawn(async move {
        s_xf.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await
    });
    tokio::time::sleep(Duration::from_millis(10)).await;
    drop(hold);

    let (tick_res, es_res, xf_res) = tokio::time::timeout(Duration::from_secs(3), async {
        tokio::join!(t_tick, t_es, t_xf)
    })
    .await
    .expect("legacy tick E-stop + handoff must not hang waiter");
    tick_res.unwrap();
    let (st, ep) = es_res.unwrap().expect("waiter resolved with exact pinned E-stop");
    assert_eq!(st, SafetyState::EStop);
    assert!(ep > 0);
    xf_res.unwrap().unwrap().stop_and_join();

    // (d) Unapplied urgent E-stop arriving AFTER Step 6 publish and BEFORE `PersistCmd::Activate`:
    // we inject `e_stop_latched + requested_estop_count` inside `after_rename_before_activate`
    // (without waiting for the next release Step 1 to apply it!) -> `Activate` MUST refuse,
    // keep live policy/revision unchanged, release the hold (`config_inhibited == false`, since
    // the candidate is only at `.pending` and the official file is intact), and keep E-stop latched.
    let dir_u = tempfile::tempdir().unwrap();
    let path_u = dir_u.path().join("gripper_calib_urgent.json");
    let (sup_u, id_u) = prepare_zero_check_supervisor(path_u.clone()).await;
    let estop_latch_u = sup_u.inner().read().await.e_stop_latched.clone();
    let estop_req_u = sup_u.inner().read().await.requested_estop_count.clone();
    let hooks_u = PersistTestHooks {
        after_rename_before_activate: Some(Arc::new(move || {
            // Set urgent E-stop latch + counter directly right as Activate is pushed (unapplied yet!).
            estop_latch_u.store(true, Ordering::SeqCst);
            estop_req_u.fetch_add(1, Ordering::SeqCst);
            false
        })),
        ..Default::default()
    };
    let h_u = sup_u
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(10)), hooks_u)
        .await
        .unwrap();
    let res_u = wait_action_terminal(&h_u, id_u).await;
    assert!(
        matches!(res_u.state.as_str(), "failed" | "cancelled"),
        "post-rename unapplied urgent E-stop must refuse activation (never completed): {res_u:?}"
    );
    assert!(
        matches!(res_u.code.as_deref(), Some("STOPPED" | "ESTOP_ACTIVE" | "ESTOP")),
        "expected STOPPED/ESTOP refusal code, got {res_u:?}"
    );
    wait_until_async(Duration::from_secs(3), || {
        h_u.planning_snapshot().is_ok_and(|s| !s.config_inhibited)
    })
    .await;
    assert!(!path_u.exists(), "refused candidate must not reach the official path");
    wait_until_async(Duration::from_secs(2), || !armd::gripper_calib::pending_path_for(&path_u).exists()).await;
    assert!(!armd::gripper_calib::pending_path_for(&path_u).exists(), "refused candidate must be unlinked");
    assert_eq!(
        sup_u.observation().await.unwrap().safety_state,
        SafetyState::EStop,
        "urgent E-stop must be latched"
    );
    h_u.stop_and_join();
}
