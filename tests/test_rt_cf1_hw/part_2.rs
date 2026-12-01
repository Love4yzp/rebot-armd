
// ============================================================================
// 11. Code-Review Blocker Regressions (B1 ambiguous reply, B2 direct RT gate,
//     B3 unknown post-start marker preservation, B4 mid-batch rest-pose drift)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn blocker_regressions_b1_b2_b3_b4() {
    // B1: Duplicate/ambiguous post-TX register ACK (matching value injected twice on REG_WRITE)
    // must NEVER be promoted to Applied -> fails closed as MIT_TIMEOUT_FAILED + uncertain: [1].
    {
        let rig = HwRig::new(RtOwner::Executor, true, None, |_| {}).await;
        let mut ws = rig.connect_ws().await;
        let (gen, epoch) = ws_acquire_lease(&mut ws, "c-b1-dup").await;
        let dup_ack = CanFrame::new_standard(
            0x11,
            &[1, 0, damiao::REG_WRITE, damiao::RID_TIMEOUT, 0xD0, 0x07, 0, 0],
        )
        .unwrap();
        rig.bus.with(|s| {
            s.immediate_replies = true;
            s.inject_on_reg_write.push(dup_ack);
        });
        let bad = ws_cmd(
            &mut ws,
            1,
            gen,
            epoch,
            mit::TIMEOUT_PATH,
            json!({ "joints": [1], "timeout_counts": 2000, "dry_run": false }),
        )
        .await;
        assert_eq!(bad["type"], "command_reject", "{bad}");
        assert_eq!(bad["code"], "MIT_TIMEOUT_FAILED");
        assert_eq!(bad["uncertain"], json!([1]));
        assert_eq!(rig.hold_state().await, Some(HoldState::Reconciling));
        assert!(pending_commit_marker_path(&rig.calib_path).exists());
        rig.assert_zero_alloc("B1 ambiguous duplicate reply");
        rig.shutdown().await;
    }

    // B2: Direct `StartCommissioning(WriteTimeout | MotorZeroWriteVerify)` through the public
    // config dispatcher with missing `txn_id: 0` / `grant_id: None` / unbound marker is refused
    // fail-closed with 0 TX emitted.
    {
        let rig = HwRig::new(RtOwner::Executor, true, None, |_| {}).await;
        let mut ws = rig.connect_ws().await;
        let (gen, epoch) = ws_acquire_lease(&mut ws, "c-b2-direct").await;
        let mut joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        joints[0] = 0;
        let mut req = armd::mit::CommissioningStartRequest {
            kind: armd::mit::CommissioningOpKind::WriteTimeout,
            joints,
            joint_len: 1,
            timeout_counts: 2000,
            references: [0.0; armd::rt_core::mailbox::MAX_DOF],
            authority: armd::mit::CommissioningAuthority {
                conn_id: 0,
                lease_holder: Some((armd::model::HolderLabel::new("c-b2-direct"), gen)),
                operator_grant: armd::auth::OperatorGrant::unenforced(),
                expected_epoch: epoch,
                expected_stop_gen: 0,
                grant_id: None,
                txn_id: 0,
            },
            txn_deadline: Instant::now() + Duration::from_secs(5),
            prior_disk_mutated: false,
        };
        rig.bus.clear_log();
        let r1 = rig
            .sup
            .dispatch_config_request_owned_reliable(ConfigRequest::StartCommissioning(req))
            .await
            .unwrap();
        assert!(
            matches!(r1, ConfigReply::CommissioningStarted(Err(_))),
            "missing txn_id & grant_id must be refused by RT write gate"
        );
        req.kind = armd::mit::CommissioningOpKind::MotorZeroWriteVerify;
        let r2 = rig
            .sup
            .dispatch_config_request_owned_reliable(ConfigRequest::StartCommissioning(req))
            .await
            .unwrap();
        assert!(
            matches!(r2, ConfigReply::CommissioningStarted(Err(_))),
            "missing txn_id & grant_id must be refused for MotorZeroWriteVerify"
        );
        assert!(
            rig.bus.tx_log().is_empty(),
            "refused direct StartCommissioning must emit 0 TX frames"
        );
        rig.assert_zero_alloc("B2 direct RT write gate");
        rig.shutdown().await;
    }

    // B3: If the RT executor disappears after accepting a TIMEOUT write (unknown post-start
    // outcome while polling), `.calibration_commit.pending` MUST survive on disk (not unlinked).
    {
        let mut rig = HwRig::new(RtOwner::Executor, true, None, |_| {}).await;
        let mut ws = rig.connect_ws().await;
        let (gen, epoch) = ws_acquire_lease(&mut ws, "c-b3-drop").await;
        rig.bus.with(|s| {
            // Stall REG_WRITE ack long enough that we can stop the executor mid-op after TX.
            s.motors[0].no_write_ack = true;
        });
        let handle = rig.handle.take().unwrap();
        let bus_watch = rig.bus.clone();
        let killer = tokio::spawn(async move {
            let dl = Instant::now() + Duration::from_secs(5);
            while Instant::now() < dl {
                let sent = bus_watch.tx_log().iter().any(|f| {
                    f.id == 0x7FF && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_TIMEOUT
                });
                if sent {
                    tokio::task::spawn_blocking(move || handle.stop_and_join())
                        .await
                        .unwrap();
                    return true;
                }
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
            tokio::task::spawn_blocking(move || handle.stop_and_join())
                .await
                .unwrap();
            false
        });

        let res = ws_cmd(
            &mut ws,
            1,
            gen,
            epoch,
            mit::TIMEOUT_PATH,
            json!({ "joints": [1], "timeout_counts": 2000, "dry_run": false }),
        )
        .await;
        let killed_after_tx = killer.await.unwrap();
        assert!(killed_after_tx, "executor must have sent REG_WRITE before stop");
        assert_eq!(res["type"], "command_reject", "{res}");
        assert!(
            pending_commit_marker_path(&rig.calib_path).exists(),
            "B3: unknown post-start poll failure MUST preserve .calibration_commit.pending on disk"
        );
        rig.shutdown().await;
    }

    // B4: During the 100 ms inter-joint gap of a multi-joint hardware motor_zero (J1, J2),
    // if an arm joint drifts out of rest pose after J1 is zeroed, J2 MUST be refused with
    // ARM_NOT_AT_RESTING_POSE (set_zero_count == 0) while preserving Reconciling + pending marker.
    {
        let rig = HwRig::new(RtOwner::Executor, true, None, |_| {}).await;
        let mut ws = rig.connect_ws().await;
        let (gen, epoch) = ws_acquire_lease(&mut ws, "c-b4-drift").await;
        let bus_watch = rig.bus.clone();
        let drifter = tokio::spawn(async move {
            let dl = Instant::now() + Duration::from_secs(5);
            while Instant::now() < dl {
                let j1_zeroed = bus_watch.with(|s| s.motors[0].set_zero_count >= 1);
                if j1_zeroed {
                    // Disturb J3 well outside rest_pose_tolerance_rad (0.05 rad) during the 100 ms gap.
                    bus_watch.with(|s| {
                        s.motors[2].q += 0.25;
                        s.push_all_feedback();
                    });
                    return true;
                }
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
            false
        });

        let err = ws_cmd(
            &mut ws,
            1,
            gen,
            epoch,
            motor_zero::PATH,
            json!({ "joints": [1, 2], "method": "motor", "dry_run": false }),
        )
        .await;
        let drifted = drifter.await.unwrap();
        assert!(drifted, "drifter must have disturbed arm after J1 zero");
        assert_eq!(err["type"], "command_reject", "{err}");
        assert_eq!(err["code"], "ARM_NOT_AT_RESTING_POSE", "{err}");
        assert_eq!(rig.bus.with(|s| s.motors[0].set_zero_count), 1);
        assert_eq!(
            rig.bus.with(|s| s.motors[1].set_zero_count),
            0,
            "B4: J2 MUST NOT be zeroed after arm left resting pose during inter-joint gap"
        );
        assert_eq!(rig.hold_state().await, Some(HoldState::Reconciling));
        assert!(pending_commit_marker_path(&rig.calib_path).exists());
        rig.assert_zero_alloc("B4 mid-batch rest-pose drift refusal");
        rig.shutdown().await;
    }
}

/// Blocker 4 regression (`src/mit.rs` + `src/driver.rs` TIMEOUT write deadline & drain gaps):
/// 1. Authority revocation AND transaction-deadline expiry injected strictly AFTER section-6
///    bookkeeping and immediately BEFORE `can.transmit` MUST abort before any `REG_WRITE` hits
///    the CAN bus (0 `REG_WRITE` frames, marker cleanly removed).
/// 2. A late `REG_WRITE` ACK arriving at/after `COMM_REG_REPLY_TIMEOUT` (50 ms) MUST NOT be
///    accepted even when already present in the RX buffer on the poll.
/// 3. A duplicate `REG_WRITE` ACK sitting beyond a single release's 16-frame RX drain budget
///    MUST be caught by completing the RX drain before accepting, failing closed as `Uncertain`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn cf1_blocker4_timeout_write_pre_tx_revocation_late_reply_and_duplicate_beyond_drain_budget() {
    // Part A1: Authority revocation (E-stop) injected strictly AFTER section-6 bookkeeping,
    // immediately before `can.transmit` on `REG_WRITE RID_TIMEOUT`.
    {
        let dir = tempfile::tempdir().unwrap();
        let calib_path = dir.path().join("calibration.json");
        let setup_path = dir.path().join("grasp_setup.json");
        let poses_path = dir.path().join("poses.json");
        let gripper_calib_path = dir.path().join("gripper_calib.json");

        let cfg = ArmConfig::rebot_dm();
        let rest_pos = cfg.resting_positions();
        let limits = b601_limits();
        let bus = FakeBus::new(&limits);
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest_pos.get(i).copied().unwrap_or(0.0);
                m.v = 0.0;
                m.enabled = false;
            }
            s.immediate_replies = true;
            s.push_all_feedback();
        });

        let hook_fired = Arc::new(AtomicBool::new(false));
        let estop_cell: Arc<std::sync::Mutex<Option<Arc<armd::rt_core::urgent::EstopState>>>> =
            Arc::new(std::sync::Mutex::new(None));
        let hook_fired_c = Arc::clone(&hook_fired);
        let estop_cell_c = Arc::clone(&estop_cell);
        let mut raw_drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap()
            .with_before_final_tx_gate_hook(Arc::new(move |frame: &CanFrame| {
                if frame.id == 0x7FF
                    && frame.data[2] == damiao::REG_WRITE
                    && frame.data[3] == damiao::RID_TIMEOUT
                    && !hook_fired_c.swap(true, Ordering::AcqRel)
                {
                    if let Some(es) = estop_cell_c.lock().unwrap().as_ref() {
                        es.request_and_latch();
                    }
                }
            }));
        let _ = raw_drv.read_joint_states();
        let zero_drv = ZeroOffsetDriver::new(Box::new(raw_drv), &vec![0.0; cfg.dof]);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(zero_drv)));
        *estop_cell.lock().unwrap() = Some(Arc::clone(&sup.estop_state));
        {
            let mut inner = sup.inner().write().await;
            inner.poses.path = Some(poses_path);
            inner.gripper_calib_path = Some(gripper_calib_path);
            let gate = inner.stopped_disable_gate();
            if let Some(d) = inner.driver.as_mut() {
                let _ = d.with_mut(|drv| drv.set_stopped_disable_gate(gate));
            }
        }
        for _ in 0..4 {
            bus.with(|s| s.push_all_feedback());
            let mut inner = sup.inner().write().await;
            if let Some(d) = inner.driver.as_mut() {
                let _ = d.with_mut(|drv| drv.read_joint_states());
            }
        }
        bus.clear_log();

        let feeder_stop = Arc::new(AtomicBool::new(false));
        let b = bus.clone();
        let stop = Arc::clone(&feeder_stop);
        let feeder_jh = tokio::spawn(async move {
            while !stop.load(Ordering::Acquire) {
                b.with(|s| {
                    if s.rx.len() < 16 && s.pending.len() < 16 {
                        s.push_all_feedback();
                    }
                });
                tokio::time::sleep(Duration::from_millis(8)).await;
            }
        });

        let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(8));
        ecfg.alloc_timing = true;
        let handle = sup.start_executor(ecfg).await.unwrap();
        tokio::time::sleep(Duration::from_millis(40)).await;

        let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
        let grasp_deps = GraspDeps::http(det_up.clone(), Some(setup_path));
        let cal_deps = CalibrationDeps::new(calib_path.clone(), None, det_up.clone());
        let router = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            OperatorAuth::disabled(),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server_jh = tokio::spawn(async move {
            let _ = axum::serve(listener, router).await;
        });

        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
            .await
            .unwrap();
        let (gen, epoch) = ws_acquire_lease(&mut ws, "b4-pre-tx-revoke").await;
        let res = ws_cmd(
            &mut ws,
            1,
            gen,
            epoch,
            mit::TIMEOUT_PATH,
            json!({ "joints": [1], "timeout_counts": 2000, "dry_run": false }),
        )
        .await;
        assert!(hook_fired.load(Ordering::Acquire), "pre-TX hook must have run right before REG_WRITE");
        assert_eq!(res["type"], "command_reject", "revoked pre-TX must reject: {res}");
        assert_eq!(res["code"], "STOPPED", "{res}");
        let reg_writes = bus.tx_log().iter().filter(|f| {
            f.id == 0x7FF && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_TIMEOUT
        }).count();
        assert_eq!(
            reg_writes, 0,
            "authority revocation immediately before send MUST emit 0 REG_WRITE frames"
        );
        assert_eq!(
            bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)),
            0,
            "motor TIMEOUT RAM must remain untouched"
        );
        assert!(
            !pending_commit_marker_path(&calib_path).exists(),
            "unmutated pre-TX revocation should cleanly remove .calibration_commit.pending"
        );

        feeder_stop.store(true, Ordering::Release);
        let _ = feeder_jh.await;
        server_jh.abort();
        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part A2: Transaction deadline expiry injected strictly AFTER bookkeeping and immediately
    // before `can.transmit` MUST abort before any `REG_WRITE` hits the bus.
    {
        use std::sync::atomic::AtomicU64;
        struct OffsetExecClock {
            base: Instant,
            offset_ns: AtomicU64,
        }
        impl armd::rt_core::executor::ExecutorClock for OffsetExecClock {
            fn now(&self) -> Instant {
                Instant::now() + Duration::from_nanos(self.offset_ns.load(Ordering::Acquire))
            }
            fn now_ns(&self) -> u64 {
                self.base
                    .elapsed()
                    .as_nanos()
                    .min(u128::from(u64::MAX)) as u64
            }
            fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
                let now = self.now_ns();
                if now >= target_ns {
                    return false;
                }
                let rem = Duration::from_nanos(target_ns - now).min(Duration::from_millis(5));
                if !stop.load(Ordering::Acquire) {
                    std::thread::sleep(rem);
                }
                true
            }
            fn sleep(&self, dur: Duration, stop: &AtomicBool) {
                if !stop.load(Ordering::Acquire) {
                    std::thread::sleep(dur.min(Duration::from_millis(5)));
                }
            }
        }

        let dir = tempfile::tempdir().unwrap();
        let calib_path = dir.path().join("calibration.json");
        let setup_path = dir.path().join("grasp_setup.json");
        let poses_path = dir.path().join("poses.json");
        let gripper_calib_path = dir.path().join("gripper_calib.json");

        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 60_000;
        let rest_pos = cfg.resting_positions();
        let limits = b601_limits();
        let bus = FakeBus::new(&limits);
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest_pos.get(i).copied().unwrap_or(0.0);
                m.v = 0.0;
                m.enabled = false;
            }
            s.immediate_replies = true;
            s.push_all_feedback();
        });

        let exec_clock = Arc::new(OffsetExecClock {
            base: Instant::now(),
            offset_ns: AtomicU64::new(0),
        });
        let hook_fired = Arc::new(AtomicBool::new(false));
        let hook_fired_c = Arc::clone(&hook_fired);
        let clock_c = Arc::clone(&exec_clock);
        let mut raw_drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap()
            .with_before_final_tx_gate_hook(Arc::new(move |frame: &CanFrame| {
                if frame.id == 0x7FF
                    && frame.data[2] == damiao::REG_WRITE
                    && frame.data[3] == damiao::RID_TIMEOUT
                    && !hook_fired_c.swap(true, Ordering::AcqRel)
                {
                    // Jump owner clock +20 s (> 15 s COMMISSIONING_TXN_TIMEOUT) strictly AFTER
                    // section-6 bookkeeping and right BEFORE the terminal pre-TX check + transmit.
                    clock_c.offset_ns.store(20_000_000_000, Ordering::Release);
                }
            }));
        let _ = raw_drv.read_joint_states();
        let zero_drv = ZeroOffsetDriver::new(Box::new(raw_drv), &vec![0.0; cfg.dof]);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(zero_drv)));
        {
            let mut inner = sup.inner().write().await;
            inner.poses.path = Some(poses_path);
            inner.gripper_calib_path = Some(gripper_calib_path);
            let gate = inner.stopped_disable_gate();
            if let Some(d) = inner.driver.as_mut() {
                let _ = d.with_mut(|drv| drv.set_stopped_disable_gate(gate));
            }
        }
        for _ in 0..4 {
            bus.with(|s| s.push_all_feedback());
            let mut inner = sup.inner().write().await;
            if let Some(d) = inner.driver.as_mut() {
                let _ = d.with_mut(|drv| drv.read_joint_states());
            }
        }
        bus.clear_log();

        let feeder_stop = Arc::new(AtomicBool::new(false));
        let b = bus.clone();
        let stop = Arc::clone(&feeder_stop);
        let feeder_jh = tokio::spawn(async move {
            while !stop.load(Ordering::Acquire) {
                b.with(|s| {
                    if s.rx.len() < 16 && s.pending.len() < 16 {
                        s.push_all_feedback();
                    }
                });
                tokio::time::sleep(Duration::from_millis(8)).await;
            }
        });

        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(8)),
                armd::rt_core::executor::PersistTestHooks {
                    clock: Some(exec_clock),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        tokio::time::sleep(Duration::from_millis(40)).await;

        let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
        let grasp_deps = GraspDeps::http(det_up.clone(), Some(setup_path));
        let cal_deps = CalibrationDeps::new(calib_path.clone(), None, det_up.clone());
        let router = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            OperatorAuth::disabled(),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server_jh = tokio::spawn(async move {
            let _ = axum::serve(listener, router).await;
        });

        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
            .await
            .unwrap();
        let (gen, epoch) = ws_acquire_lease(&mut ws, "b4-txn-dl").await;
        let res = ws_cmd(
            &mut ws,
            1,
            gen,
            epoch,
            mit::TIMEOUT_PATH,
            json!({ "joints": [1], "timeout_counts": 2000, "dry_run": false }),
        )
        .await;
        assert!(hook_fired.load(Ordering::Acquire), "pre-TX hook must have run right before REG_WRITE");
        assert_eq!(res["type"], "command_reject", "expired txn_deadline before send must reject: {res}");
        assert_eq!(res["code"], "MIT_TIMEOUT_FAILED", "{res}");
        let reg_writes = bus.tx_log().iter().filter(|f| {
            f.id == 0x7FF && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_TIMEOUT
        }).count();
        assert_eq!(
            reg_writes, 0,
            "expired txn_deadline immediately before send MUST emit 0 REG_WRITE frames"
        );
        assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 0);
        assert!(
            !pending_commit_marker_path(&calib_path).exists(),
            "unmutated pre-TX deadline expiry should cleanly remove .calibration_commit.pending"
        );

        feeder_stop.store(true, Ordering::Release);
        let _ = feeder_jh.await;
        server_jh.abort();
        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part B: Late reply (arriving after `COMM_REG_REPLY_TIMEOUT` = 50 ms) MUST NOT be accepted
    // even when already present in the RX buffer during `AwaitWriteAck`.
    {
        let rig = HwRig::new(RtOwner::Executor, true, None, |_| {}).await;
        let mut ws = rig.connect_ws().await;
        let (gen, epoch) = ws_acquire_lease(&mut ws, "b4-late-reply").await;

        // Pause the periodic feeder so the first RX read in AwaitWriteAck triggers our 70 ms
        // delayed valid ACK strictly past the 50 ms COMM_REG_REPLY_TIMEOUT.
        rig.bus.with(|s| {
            s.immediate_replies = true;
            s.delay_next_reg_write_ack = Some(Duration::from_millis(70));
        });

        let res = ws_cmd(
            &mut ws,
            1,
            gen,
            epoch,
            mit::TIMEOUT_PATH,
            json!({ "joints": [1], "timeout_counts": 2000, "dry_run": false }),
        )
        .await;
        assert_eq!(
            res["type"], "command_reject",
            "late REG_WRITE ACK past req_deadline MUST be rejected, never accepted: {res}"
        );
        assert_eq!(res["code"], "MIT_TIMEOUT_FAILED", "{res}");
        assert_eq!(rig.hold_state().await, Some(HoldState::Reconciling));
        assert!(pending_commit_marker_path(&rig.calib_path).exists());
        rig.shutdown().await;
    }

    // Part C: Duplicate reply sitting BEYOND the 16-frame per-release RX drain budget MUST be
    // caught by completing the RX drain before accepting, failing closed as Uncertain/Ambiguous.
    {
        let rig = HwRig::new(RtOwner::Executor, true, None, |_| {}).await;
        let mut ws = rig.connect_ws().await;
        let (gen, epoch) = ws_acquire_lease(&mut ws, "b4-dup-beyond-drain").await;

        rig.bus.with(|s| {
            s.immediate_replies = true;
            let [lo, hi] = 1u16.to_le_bytes();
            let val = 2000u32.to_le_bytes();
            let first_ack = CanFrame::new_standard(
                0x11,
                &[lo, hi, damiao::REG_WRITE, damiao::RID_TIMEOUT, val[0], val[1], val[2], val[3]],
            )
            .unwrap();
            // Queue: [ACK #1, 19 filler feedback frames (> 16-frame drain budget)], then
            // `FakeBus::handle` appends the real ACK #2 at index 20 (frame #21!).
            s.inject_on_reg_write.clear();
            s.inject_on_reg_write.push(first_ack);
            for _ in 0..19 {
                s.inject_on_reg_write.push(s.motors[1].feedback_frame());
            }
        });

        let res = ws_cmd(
            &mut ws,
            1,
            gen,
            epoch,
            mit::TIMEOUT_PATH,
            json!({ "joints": [1], "timeout_counts": 2000, "dry_run": false }),
        )
        .await;
        assert_eq!(
            res["type"], "command_reject",
            "duplicate ACK beyond 16-frame RX drain budget MUST fail closed, never accept: {res}"
        );
        assert_eq!(res["code"], "MIT_TIMEOUT_FAILED", "{res}");
        assert!(
            res["message"]
                .as_str()
                .unwrap_or("")
                .contains("ambiguous"),
            "expected ambiguous duplicate rejection message, got: {res}"
        );
        assert_eq!(rig.hold_state().await, Some(HoldState::Reconciling));
        assert!(pending_commit_marker_path(&rig.calib_path).exists());
        rig.assert_zero_alloc("Blocker 4 duplicate beyond RX drain budget");
        rig.shutdown().await;
    }
}

// ============================================================================
// 11. Fix 1: Disarmed idle TIMEOUT commissioning actively gathers K=3 rest evidence
//     via bounded read-only 0xCC polls (no artificial unsolicited feedback feeder)
// ============================================================================

/// Builds an executor-owned 50 Hz `DamiaoArmDriver<FakeBus>` rig with NO unsolicited feedback
/// feeder — motors reply ONLY to host frames (`0xCC`, `0x33`, `0x55`), matching real B601-DM
/// idle disarmed behavior where only the 1-slot `RefreshScheduler` runs.
async fn spawn_disarmed_idle_50hz_rig(
    configure_bus: impl FnOnce(&mut mit_support::FakeBusState, &[f32]),
) -> HwRig {
    spawn_disarmed_idle_50hz_rig_with_estop(configure_bus, None).await.0
}

struct IdleDuplexListener(Option<tokio::io::DuplexStream>);

impl axum::serve::Listener for IdleDuplexListener {
    type Io = tokio::io::DuplexStream;
    type Addr = ();

    async fn accept(&mut self) -> (Self::Io, Self::Addr) {
        match self.0.take() {
            Some(stream) => (stream, ()),
            None => std::future::pending().await,
        }
    }

    fn local_addr(&self) -> std::io::Result<()> { Ok(()) }
}

async fn spawn_disarmed_idle_50hz_rig_with_estop(
    configure_bus: impl FnOnce(&mut mit_support::FakeBusState, &[f32]),
    gather_estop: Option<(Arc<AtomicBool>, Arc<AtomicBool>)>,
) -> (HwRig, Option<tokio::io::DuplexStream>) {
    let dir = tempfile::tempdir().unwrap();
    let calib_path = dir.path().join("calibration.json");
    let setup_path = dir.path().join("grasp_setup.json");
    let poses_path = dir.path().join("poses.json");
    let gripper_calib_path = dir.path().join("gripper_calib.json");

    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 60_000;
    let rest_pos = cfg.resting_positions();
    let limits = b601_limits();
    let bus = FakeBus::new(&limits);
    bus.with(|s| {
        for (i, m) in s.motors.iter_mut().enumerate() {
            m.q = rest_pos.get(i).copied().unwrap_or(0.0);
            m.v = 0.0;
            m.enabled = false;
        }
        configure_bus(s, rest_pos);
        // Single initial feedback snapshot at boot, no unsolicited feeder afterward.
        s.push_all_feedback();
    });

    let mut raw_drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    let duplex = gather_estop.is_some().then(|| tokio::io::duplex(16 * 1024));
    let owner = Arc::new(std::sync::OnceLock::<std::sync::Weak<ArmSupervisor>>::new());
    if let Some((armed, fired)) = gather_estop {
        let owner = Arc::clone(&owner);
        let previous_release = std::sync::atomic::AtomicU64::new(u64::MAX);
        raw_drv = raw_drv.with_before_final_tx_gate_hook(Arc::new(move |frame| {
            if !armed.load(Ordering::Acquire) || frame.id != 0x7FF || frame.data[2] != 0xCC {
                return;
            }
            if let Some(sup) = owner.get().and_then(std::sync::Weak::upgrade) {
                // Idle refresh sends at most one probe per release. The second probe in
                // a release is part of the commissioning burst.
                let release = sup.hub().published_seq();
                if previous_release.swap(release, Ordering::Relaxed) == release
                    && !fired.swap(true, Ordering::AcqRel) {
                    sup.estop_state.request_and_latch();
                }
            }
        }));
    }
    let _ = raw_drv.read_joint_states();
    let zero_drv = ZeroOffsetDriver::new(Box::new(raw_drv), &vec![0.0; cfg.dof]);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(zero_drv)));
    assert!(owner.set(Arc::downgrade(&sup)).is_ok());
    {
        let mut inner = sup.inner().write().await;
        inner.poses.path = Some(poses_path);
        inner.gripper_calib_path = Some(gripper_calib_path);
        let gate = inner.stopped_disable_gate();
        if let Some(d) = inner.driver.as_mut() {
            let _ = d.with_mut(|drv| drv.set_stopped_disable_gate(gate));
        }
    }
    bus.clear_log();

    let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(20));
    ecfg.alloc_timing = true;
    let handle = sup.start_executor(ecfg).await.unwrap();
    let dl = Instant::now() + Duration::from_secs(3);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < dl, "executor never published initial snapshot");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let grasp_deps = GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
    let cal_deps = CalibrationDeps::new(calib_path.clone(), Some(setup_path.clone()), det_up.clone());
    let router = armd::api::create_router_calibration(
        sup.clone(),
        det_up,
        grasp_deps,
        armd::diagnostics::DiagnosticsState::global(),
        cal_deps.clone(),
        OperatorAuth::disabled(),
    );
    let (ws_url, server_jh, client) = if let Some((client, server)) = duplex {
        let server_jh = tokio::spawn(async move {
            axum::serve(IdleDuplexListener(Some(server)), router).await.unwrap();
        });
        (String::new(), server_jh, Some(client))
    } else {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server_jh = tokio::spawn(async move {
            let _ = axum::serve(listener, router).await;
        });
        (format!("ws://{addr}/api/v1/ws"), server_jh, None)
    };

    (HwRig {
        sup,
        bus,
        handle: Some(handle),
        feeder_stop: Arc::new(AtomicBool::new(false)),
        feeder_jh: None,
        server_jh,
        ws_url,
        _dir: dir,
        calib_path,
        setup_path,
        cal_deps,
    }, client)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_timeout_estop_during_disarmed_idle_gather_emits_no_register_writes() {
    let armed = Arc::new(AtomicBool::new(false));
    let fired = Arc::new(AtomicBool::new(false));
    let (rig, client) = spawn_disarmed_idle_50hz_rig_with_estop(
        |_, _| {},
        Some((armed.clone(), fired.clone())),
    )
    .await;
    let (mut ws, _) = tokio_tungstenite::client_async(
        "ws://localhost/api/v1/ws", client.unwrap(),
    )
    .await
    .unwrap();
    let (gen, epoch) = ws_acquire_lease(&mut ws, "c-gather-estop").await;
    rig.bus.clear_log();
    armed.store(true, Ordering::Release);
    let reply = ws_cmd(
        &mut ws,
        1,
        gen,
        epoch,
        mit::TIMEOUT_PATH,
        json!({ "joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false }),
    )
    .await;
    eprintln!("FAKEBUS_TIMEOUT_GATHER_ESTOP_OUTPUT={reply}");
    assert!(fired.load(Ordering::Acquire));
    assert_eq!(reply["type"], "command_reject");
    assert!(matches!(reply["code"].as_str(),
        Some("ESTOP_ACTIVE" | "EPOCH_MISMATCH" | "STOPPED")), "{reply}");
    let log = rig.bus.tx_log();
    assert_no_flash_write(&log);
    assert!(!log.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE));
    assert!(!pending_commit_marker_path(&rig.calib_path).exists());
    assert_eq!(rig.hold_state().await, None);
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_timeout_disarmed_idle_10s_at_rest_succeeds_all_axes_applied() {
    let rig = spawn_disarmed_idle_50hz_rig(|_, _| {}).await;

    // Sit disarmed and Idle for 10 s at 50 Hz with only the 1-slot RefreshScheduler running.
    tokio::time::sleep(Duration::from_secs(10)).await;

    // Connect, acquire lease, and commission TIMEOUT = 2000 counts on J1-J6 (RAM only, torque off).
    let mut ws = rig.connect_ws().await;
    let (gen, epoch) = ws_acquire_lease(&mut ws, "c-idle-10s").await;

    rig.bus.clear_log();
    let wr = ws_cmd(
        &mut ws,
        1,
        gen,
        epoch,
        mit::TIMEOUT_PATH,
        json!({ "joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false }),
    )
    .await;
    eprintln!("FAKEBUS_TIMEOUT_IDLE_10S_OUTPUT={wr}");
    assert_eq!(
        wr["type"], "command_ack",
        "disarmed 10s-idle arm at rest must gather rest evidence and succeed: {wr}"
    );
    assert_eq!(wr["dry_run"], false);
    assert_eq!(wr["timeout_counts"], 2000);
    let comm = wr["commissioning"].as_array().unwrap();
    assert_eq!(comm.len(), 6, "all 6 arm axes J1-J6 must be Applied: {wr}");
    for (idx, row) in comm.iter().enumerate() {
        let j = idx + 1;
        assert_eq!(row["before"]["joint"], j, "row {idx}: {row}");
        assert_eq!(row["written_raw"], 2000, "row {idx}: {row}");
        assert_eq!(row["ack_raw"], 2000, "row {idx}: {row}");
        assert_eq!(row["readback"]["joint"], j, "row {idx}: {row}");
        assert_eq!(row["readback"]["timeout_raw"], 2000, "row {idx}: {row}");
    }

    let log = rig.bus.tx_log();
    assert_no_flash_write(&log);
    let cc_probes = log
        .iter()
        .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
        .count();
    assert!(
        cc_probes >= 18,
        "expected bounded read-only 0xCC rest-evidence probes across J1-J6 (got {cc_probes})"
    );
    let writes: Vec<CanFrame> = log
        .iter()
        .copied()
        .filter(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_TIMEOUT)
        .collect();
    assert_eq!(writes.len(), 6, "expected exactly 1 RAM REG_WRITE per axis J1-J6");
    for j in 0..6 {
        assert_eq!(
            rig.bus.with(|s| s.motors[j].reg_u32(damiao::RID_TIMEOUT)),
            2000,
            "motor J{} RAM RID_TIMEOUT must equal 2000",
            j + 1
        );
    }
    // J7 (gripper) must remain untouched (TIMEOUT = 0) and rejected if requested.
    assert_eq!(rig.bus.with(|s| s.motors[6].reg_u32(damiao::RID_TIMEOUT)), 0);
    let j7_err = ws_cmd(
        &mut ws,
        2,
        gen,
        epoch,
        mit::TIMEOUT_PATH,
        json!({ "joints": [7], "timeout_counts": 2000, "dry_run": false }),
    )
    .await;
    assert_eq!(j7_err["type"], "command_reject", "J7 must be excluded: {j7_err}");
    assert_eq!(j7_err["status"], 400);

    assert!(!pending_commit_marker_path(&rig.calib_path).exists());
    assert_eq!(rig.hold_state().await, None);
    rig.assert_zero_alloc("disarmed idle 10s TIMEOUT commissioning");
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_timeout_disarmed_idle_one_axis_off_rest_rejected_zero_writes() {
    // Subcase A: axis J3 off rest after idle refresh -> rejected with 0 writes.
    // Subcase B: axis J3 moves off rest while its cached feedback is stale (> 100 ms), so
    // GatherRestEvidence must actively probe 0xCC and still reject with 0 writes.
    for move_after_stale in [false, true] {
        let rig = spawn_disarmed_idle_50hz_rig(|s, rest_pos| {
            if !move_after_stale {
                s.motors[2].q = rest_pos[2] + 0.35;
            }
        })
        .await;

        tokio::time::sleep(Duration::from_millis(350)).await;
        if move_after_stale {
            let rest_j3 = ArmConfig::rebot_dm().resting_positions()[2];
            rig.bus.with(|s| {
                s.motors[2].q = rest_j3 + 0.35;
            });
        }

        let mut ws = rig.connect_ws().await;
        let (gen, epoch) = ws_acquire_lease(&mut ws, "c-off-rest").await;

        rig.bus.clear_log();
        let err = ws_cmd(
            &mut ws,
            1,
            gen,
            epoch,
            mit::TIMEOUT_PATH,
            json!({ "joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false }),
        )
        .await;
        assert_eq!(
            err["type"], "command_reject",
            "one axis off rest (move_after_stale={move_after_stale}) must reject: {err}"
        );
        assert_eq!(err["status"], 409, "{err}");
        assert_eq!(err["code"], "ARM_NOT_AT_RESTING_POSE", "{err}");
        let log = rig.bus.tx_log();
        assert_no_flash_write(&log);
        assert!(
            !log.iter()
                .any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE),
            "off-rest refusal must emit 0 register writes (move_after_stale={move_after_stale})"
        );
        for j in 0..7 {
            assert_eq!(rig.bus.with(|s| s.motors[j].reg_u32(damiao::RID_TIMEOUT)), 0);
        }
        assert!(!pending_commit_marker_path(&rig.calib_path).exists());
        assert_eq!(rig.hold_state().await, None);
        rig.assert_zero_alloc("disarmed idle one axis off rest");
        rig.shutdown().await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_timeout_disarmed_idle_silent_axis_rejected_zero_writes() {
    let rig = spawn_disarmed_idle_50hz_rig(|_, _| {}).await;
    tokio::time::sleep(Duration::from_millis(350)).await;
    // Silence J4 after boot while the arm sits disarmed at rest.
    rig.bus.with(|s| {
        s.motors[3].silent = true;
    });
    tokio::time::sleep(Duration::from_millis(200)).await;

    let mut ws = rig.connect_ws().await;
    let (gen, epoch) = ws_acquire_lease(&mut ws, "c-silent-axis").await;

    rig.bus.clear_log();
    let err = ws_cmd(
        &mut ws,
        1,
        gen,
        epoch,
        mit::TIMEOUT_PATH,
        json!({ "joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false }),
    )
    .await;
    assert_eq!(
        err["type"], "command_reject",
        "silent axis must reject TIMEOUT commissioning: {err}"
    );
    let status = err["status"].as_u64().unwrap_or(0);
    let code = err["code"].as_str().unwrap_or("");
    assert!(
        matches!((status, code), (409, "ARM_NOT_AT_RESTING_POSE") | (502, "MIT_TIMEOUT_FAILED")),
        "expected fail-closed rest/feedback refusal on silent axis, got: {err}"
    );
    let log = rig.bus.tx_log();
    assert_no_flash_write(&log);
    assert!(
        log.iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
        "expected read-only 0xCC probes before failing closed on silent axis"
    );
    assert!(
        !log.iter()
            .any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE),
        "silent axis refusal must emit 0 register writes"
    );
    for j in 0..7 {
        assert_eq!(rig.bus.with(|s| s.motors[j].reg_u32(damiao::RID_TIMEOUT)), 0);
    }
    assert!(!pending_commit_marker_path(&rig.calib_path).exists());
    assert_eq!(rig.hold_state().await, None);
    rig.assert_zero_alloc("disarmed idle silent axis");
    rig.shutdown().await;

    // Subcase B (Blocker regression): J4 stops replying right before WriteTimeout while its
    // pre-existing K=3 rest window is STILL fresh (< 100 ms). GatherRestEvidence MUST require a
    // causal post-probe reply from every arm axis and refuse with 0 writes instead of reusing
    // pre-gather cached samples.
    let rig2 = HwRig::new(RtOwner::Executor, true, None, |_| {}).await;
    // Stop the artificial feeder and immediately silence J4 while its K=3 window is fresh (< 40 ms).
    rig2.feeder_stop.store(true, Ordering::Release);
    tokio::time::sleep(Duration::from_millis(12)).await;
    rig2.bus.with(|s| {
        s.motors[3].silent = true;
    });
    let mut ws2 = rig2.connect_ws().await;
    let (gen2, epoch2) = ws_acquire_lease(&mut ws2, "c-silent-fresh-cache").await;
    rig2.bus.clear_log();
    let err2 = ws_cmd(
        &mut ws2,
        1,
        gen2,
        epoch2,
        mit::TIMEOUT_PATH,
        json!({ "joints": [1], "timeout_counts": 2000, "dry_run": false }),
    )
    .await;
    assert_eq!(
        err2["type"], "command_reject",
        "newly silent J4 with still-fresh cached K=3 window MUST be rejected: {err2}"
    );
    let log2 = rig2.bus.tx_log();
    assert_no_flash_write(&log2);
    assert!(
        !log2
            .iter()
            .any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE),
        "newly silent axis must emit 0 REG_WRITE frames"
    );
    assert_eq!(rig2.bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 0);
    assert!(!pending_commit_marker_path(&rig2.calib_path).exists());
    assert_eq!(rig2.hold_state().await, None);
    rig2.assert_zero_alloc("newly silent axis cached-window regression");
    rig2.shutdown().await;
}
