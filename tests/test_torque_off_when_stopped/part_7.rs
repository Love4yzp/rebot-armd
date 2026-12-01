
/// R10 Test 6: Feetech defers an incomplete rest-pose window (or poisoned serial line) within the
/// 1 s request lifetime, transmitting 0 `REG_TORQUE_ENABLE=0` packets until K=3 releases confirm,
/// while immediately refusing real non-rest poses and expiring cleanly past 1 s. Tested both
/// standalone and through the RT supervisor `ReleaseFixture`.
#[test]
fn r10_feetech_defers_incomplete_rest_window_within_1s_lifetime() {
    use armd::driver::{
        ArmDriver, ArmDriverError, DisableKind, FeetechArmDriver, RestPoseGateStatus,
        StoppedDisableGate, TorqueOutcome, TorqueProgress,
    };
    use armd::protocol::feetech;
    use armd::rt_core::broker::{BootId, Capacities, ClientId, Outcome, Submit, TransitionOp};
    use armd::rt_core::ops::{CoreOps, ReleaseFixture};
    use armd::transport::MockTransport;
    use armd::TorqueIntent;

    #[derive(Clone)]
    struct SharedSerial(Arc<std::sync::Mutex<MockTransport>>);
    impl armd::transport::Transport for SharedSerial {
        fn write(&mut self, buf: &[u8]) -> Result<usize, armd::transport::TransportError> {
            self.0.lock().unwrap().write(buf)
        }
        fn write_all(&mut self, buf: &[u8]) -> Result<(), armd::transport::TransportError> {
            self.0.lock().unwrap().write_all(buf)
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
            self.0.lock().unwrap().read(buf)
        }
        fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
            self.0.lock().unwrap().flush()
        }
        fn clear_input_buffer(&mut self) {
            self.0.lock().unwrap().clear_input_buffer();
        }
        fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
            armd::transport::Transport::clock(&*self.0.lock().unwrap())
        }
    }

    let make_gate = |dof: usize| -> StoppedDisableGate {
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        for (i, slot) in arm_joints.iter_mut().take(dof).enumerate() {
            *slot = i;
        }
        StoppedDisableGate {
            safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: dof,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        }
    };

    // Part A: Standalone Feetech defers with 1 rest sample, stays Pending on release 2, completes on release 3.
    {
        let clock = MockClock::new();
        let serial = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let pos_req = feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
        let en_req = feetech::build_read(1, feetech::REG_TORQUE_ENABLE, 1);
        {
            let mut ser = serial.lock().unwrap();
            ser.stage_reply(&pos_req, &feetech_feedback_bytes(&[1], &[2048]));
            ser.stage_reply(&en_req, &feetech_reg_u8_resp(1, 0));
        }
        let mut drv = FeetechArmDriver::new(SharedSerial(Arc::clone(&serial)), vec![1])
            .with_calibrated(true)
            .with_tx_echo(Some(false));
        set_feetech_rest_gate(&mut drv, make_gate(1));
        assert!(drv.supports_budgeted_disable_await());

        // Only 1 rest sample -> window incomplete (`PendingDrainOrWindow`).
        drv.read_joint_states().unwrap();
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::PendingDrainOrWindow);
        let _ = serial.lock().unwrap().take_tx();

        let started_at = clock.now();
        let p0 = drv
            .begin_disable_torque(DisableKind::DisableRequested { started_at })
            .expect("incomplete rest window must defer, not fail");
        assert!(matches!(p0, TorqueProgress::Pending { .. }));
        assert!(drv.torque_transition_pending());
        assert_eq!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()), 0);

        // Release 2 (+20 ms): still Pending, 0 disable packets.
        clock.advance(Duration::from_millis(20));
        let p1 = drv.poll_torque(clock.now() + Duration::from_millis(10)).unwrap();
        assert!(matches!(p1, TorqueProgress::Pending { .. }));
        assert_eq!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()), 0);

        // Release 3 (+20 ms): K=3 spanning 40 ms confirmed inside 1 s -> Done + TORQUE_ENABLE=0 written!
        clock.advance(Duration::from_millis(20));
        let p2 = drv.poll_torque(clock.now() + Duration::from_millis(10)).unwrap();
        assert_eq!(p2, TorqueProgress::Done(TorqueOutcome::Confirmed));
        assert!(!drv.torque_transition_pending());
        assert_eq!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()), 1);
    }

    // Part B: Poisoned line (timeout -> 20 ms quiet required) defers cleanly and completes after recovery.
    {
        let clock = MockClock::new();
        let serial = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let pos_req = feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
        let en_req = feetech::build_read(1, feetech::REG_TORQUE_ENABLE, 1);
        let mut drv = FeetechArmDriver::new(SharedSerial(Arc::clone(&serial)), vec![1])
            .with_calibrated(true)
            .with_tx_echo(Some(false));
        set_feetech_rest_gate(&mut drv, make_gate(1));

        // Empty RX -> chunk timeout poisons the line.
        drv.read_joint_states().unwrap();
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::PendingDrainOrWindow);

        let started_at = clock.now();
        let p0 = drv
            .begin_disable_torque(DisableKind::DisableRequested { started_at })
            .expect("poisoned line must defer within 1 s lifetime");
        assert!(matches!(p0, TorqueProgress::Pending { .. }));

        // At +10 ms (still inside 20 ms poison quiet window): even with replies staged, stays Pending with 0 disables.
        {
            let mut ser = serial.lock().unwrap();
            ser.stage_reply(&pos_req, &feetech_feedback_bytes(&[1], &[2048]));
            ser.stage_reply(&en_req, &feetech_reg_u8_resp(1, 0));
        }
        clock.advance(Duration::from_millis(10));
        let p_poison = drv.poll_torque(clock.now() + Duration::from_millis(10)).unwrap();
        assert!(matches!(p_poison, TorqueProgress::Pending { .. }));
        assert_eq!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()), 0);

        // After 25 ms quiet + 3 releases inside 1 s -> clears poison, completes K=3, and writes disable!
        clock.advance(Duration::from_millis(25));
        let mut done = false;
        for _ in 0..5 {
            match drv.poll_torque(clock.now() + Duration::from_millis(10)).unwrap() {
                TorqueProgress::Done(TorqueOutcome::Confirmed) => {
                    done = true;
                    break;
                }
                TorqueProgress::Done(TorqueOutcome::Unconfirmed) => {
                    panic!("Feetech rest-gated disable must complete Confirmed, not Unconfirmed");
                }
                TorqueProgress::Pending { .. } => clock.advance(Duration::from_millis(20)),
            }
        }
        assert!(done, "poisoned Feetech line must recover and complete disable within 1 s");
        assert_eq!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()), 1);
    }

    // Part C & D: Raised pose refuses immediately (`TorqueOffWouldDrop`); 1 s expiry returns `DisableRequestExpired`.
    {
        let clock = MockClock::new();
        let serial = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let pos_req = feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
        serial.lock().unwrap().stage_reply(&pos_req, &feetech_feedback_bytes(&[1], &[2600]));
        let mut drv = FeetechArmDriver::new(SharedSerial(Arc::clone(&serial)), vec![1])
            .with_calibrated(true)
            .with_tx_echo(Some(false));
        set_feetech_rest_gate(&mut drv, make_gate(1));
        drv.read_joint_states().unwrap();
        let _ = serial.lock().unwrap().take_tx();
        let err = drv
            .begin_disable_torque(DisableKind::DisableRequested {
                started_at: clock.now(),
            })
            .unwrap_err();
        assert!(matches!(err, ArmDriverError::TorqueOffWouldDrop), "raised pose must refuse immediately: {err:?}");
        assert_eq!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()), 0);

        // Now switch to rest on a new release, then advance past 1 s -> DisableRequestExpired.
        clock.advance(Duration::from_millis(20));
        {
            let mut ser = serial.lock().unwrap();
            ser.clear();
            ser.clear_write_responses();
            ser.stage_reply(&pos_req, &feetech_feedback_bytes(&[1], &[2048]));
        }
        drv.read_joint_states().unwrap();
        let started_at = clock.now();
        let p0 = drv
            .begin_disable_torque(DisableKind::DisableRequested { started_at })
            .unwrap();
        assert!(matches!(p0, TorqueProgress::Pending { .. }));
        clock.advance(Duration::from_millis(1050));
        let _ = serial.lock().unwrap().take_tx();
        let exp_err = drv.poll_torque(clock.now() + Duration::from_millis(10)).unwrap_err();
        assert!(
            matches!(exp_err, ArmDriverError::DisableRequestExpired),
            "incomplete Feetech rest window past 1 s must expire: {exp_err:?}"
        );
        assert_eq!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()), 0);
    }

    // Part E: RT supervisor (`ReleaseFixture`) with Feetech defers incomplete rest window and completes inside 1 s.
    {
        let clock = MockClock::new();
        let servo_ids: Vec<u8> = (1..=6).collect();
        let serial = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let req1 = feetech::build_sync_read(&servo_ids[..3], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
        let req2 = feetech::build_sync_read(&servo_ids[3..], feetech::REG_PRESENT_POSITION_L, 8).unwrap();
        {
            let mut ser = serial.lock().unwrap();
            ser.stage_reply(&req1, &feetech_feedback_bytes(&servo_ids[..3], &[2048; 3]));
            ser.stage_reply(&req2, &feetech_feedback_bytes(&servo_ids[3..], &[2048; 3]));
            for id in 1..=6u8 {
                let r_en = feetech::build_read(id, feetech::REG_TORQUE_ENABLE, 1);
                ser.stage_reply(&r_en, &feetech_reg_u8_resp(id, 0));
            }
        }
        let mut drv = FeetechArmDriver::new(SharedSerial(Arc::clone(&serial)), servo_ids.clone())
            .with_calibrated(true)
            .with_tx_echo(Some(false))
            .with_gripper_index(Some(5));
        drv.read_joint_states().unwrap(); // only 1 rest sample so far!

        let mut inner = SupervisorInner::new(feetech_6dof_config()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.rt_executor_owned = true;
        inner.apply_stop_policy(StopPolicy::EStopLatch);

        let (mut fx, mut b, _tw, _stop) = ReleaseFixture::new(
            inner,
            BootId(91),
            Capacities { commands: 8, plans: 1, replies: 16 },
        );
        let _ = serial.lock().unwrap().take_tx();
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOff),
        )
        .unwrap();

        // Release 1 (still < 3 rest releases): accepted as Pending with 0 disable packets!
        clock.advance(Duration::from_millis(20));
        let r1 = fx.step();
        assert!(r1.command.as_ref().is_some_and(|(_, res)| res.is_ok()));
        assert!(fx.core.torque_transition_pending(), "RT Feetech TorqueOff must defer while K=3 completes");
        assert_eq!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()), 0);

        // Subsequent releases inside 1 s complete K=3 and disable torque cleanly!
        let mut outcome = r1.transition_ended.map(|(_, o)| o);
        for _ in 0..8 {
            if outcome.is_some() {
                break;
            }
            clock.advance(Duration::from_millis(20));
            if let Some((_, o)) = fx.step().transition_ended {
                outcome = Some(o);
                break;
            }
        }
        assert_eq!(outcome, Some(Outcome::Completed));
        assert_eq!(fx.core.torque_intent, TorqueIntent::Off);
        assert!(!fx.core.is_torqued);
        assert!(spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()) >= 6);

        // Next release emits 0 hold SYNC_WRITE packets.
        let _ = serial.lock().unwrap().take_tx();
        clock.advance(Duration::from_millis(20));
        fx.step();
        assert!(
            parse_feetech_sync_write_goal_steps(&serial.lock().unwrap().take_tx()).is_empty(),
            "Feetech holds must stop after accepted deferred TorqueOff"
        );
    }
}

/// R10 Test 7: `try_lock` contention on stopped-hold TX escalates after `N = 25` consecutive
/// skips (0.5 s at 50 Hz) with a counted warning + non-recoverable `HardwareFault`, latches once
/// per streak, and resets on a successful uncontended hold pass.
#[test]
fn r10_try_lock_contention_escalates_after_25_consecutive_skips() {
    use armd::diagnostics::tick::{
        reset_stopped_hold_contention_escalations, reset_stopped_hold_lock_contended,
        stopped_hold_contention_escalations_count, stopped_hold_lock_contended_count,
    };
    use armd::rt_core::ops::ServiceBudget;

    assert_eq!(armd::STOPPED_HOLD_CONTENTION_ESCALATE_SKIPS, 25);

    let mut r = ExecRig::new();
    r.bus.with(|s| {
        s.follow_commands = false;
        s.motors[1].q = 0.35;
        s.push_all_feedback();
    });
    r.arm_now();
    // Use recoverable WatchdogTimeout so we can assert escalation upgrades to non-recoverable HardwareFault.
    r.fx.core.safety.latch(
        armd::safety::FaultKind::WatchdogTimeout,
        armd::safety::FaultDetail::WatchdogTimeout,
    );
    assert!(r.fx.core.safety.recoverable());

    // Populate owner snapshot with fresh verified joints so hold_mask != 0.
    r.bus.with(|s| s.push_all_feedback());
    let b0 = ServiceBudget::for_release(r.fx.now(), r.fx.now() + Duration::from_millis(20));
    let _ = r.fx.core.poll_hardware(&b0);
    assert!(r.fx.core.service_stopped_measured_hold_complete(0.02, false));
    assert_ne!(r.fx.core.owner_hold_mask(), 0);

    reset_stopped_hold_lock_contended();
    reset_stopped_hold_contention_escalations();

    // Streak 1: 24 skips -> no escalation; 25th skip -> escalates once; 26th skip -> does not double-count.
    r.fx.core.with_contended_driver_for_test(|core| {
        for skip in 1..=24u32 {
            assert!(!core.service_stopped_measured_hold_complete(0.02, false));
            assert_eq!(stopped_hold_lock_contended_count(), u64::from(skip));
            assert_eq!(
                stopped_hold_contention_escalations_count(),
                0,
                "must NOT escalate before N=25 (at skip {skip})"
            );
            assert!(core.safety.recoverable(), "must stay recoverable before N=25 (at skip {skip})");
        }

        // 25th consecutive skip: escalates with counted warning + non-recoverable HardwareFault!
        assert!(!core.service_stopped_measured_hold_complete(0.02, false));
        assert_eq!(stopped_hold_lock_contended_count(), 25);
        assert_eq!(stopped_hold_contention_escalations_count(), 1);
        assert!(
            core.safety.has_latched_fault_code(FaultCode::HardwareFault),
            "25th consecutive contended skip must latch HardwareFault"
        );
        assert!(
            !core.safety.recoverable(),
            "25th consecutive contended skip fault must be non-recoverable"
        );

        // 26th skip in the same unbroken streak does not re-increment the escalation counter.
        assert!(!core.service_stopped_measured_hold_complete(0.02, false));
        assert_eq!(stopped_hold_lock_contended_count(), 26);
        assert_eq!(stopped_hold_contention_escalations_count(), 1);
    });

    // One successful uncontended hold pass resets the streak counter!
    r.clock.advance(Duration::from_millis(20));
    r.bus.with(|s| s.push_all_feedback());
    let b1 = ServiceBudget::for_release(r.fx.now(), r.fx.now() + Duration::from_millis(20));
    let _ = r.fx.core.poll_hardware(&b1);
    assert!(r.fx.core.service_stopped_measured_hold_complete(0.02, false));

    // Streak 2: 24 more skips stay at 1 escalation; 25th skip increments to 2.
    r.fx.core.with_contended_driver_for_test(|core| {
        for _ in 1..=24 {
            assert!(!core.service_stopped_measured_hold_complete(0.02, false));
        }
        assert_eq!(stopped_hold_contention_escalations_count(), 1);
        assert!(!core.service_stopped_measured_hold_complete(0.02, false));
        assert_eq!(stopped_hold_contention_escalations_count(), 2);
    });
}

/// L1: An exhausted RX drain or incomplete K=3 rest-pose window keeps a stopped disable request
/// pending and retries on subsequent RT releases inside the 1 s lifetime. Refuses ONLY on a real
/// non-rest pose or when the 1 s lifetime expires.
#[test]
fn l1_exhausted_drain_retries_and_completes_disable_within_1s_lifetime() {
    use armd::transport::CanFrame;
    let junk_frame = CanFrame::new_standard(0x500, &[0u8; 8]).unwrap();

    // 1. 7-motor RT executor bus at rest with an 80-frame burst exhausting Step 2's 64-frame drain:
    //    `TransitionOp::TorqueOff` stays pending with 0 CMD_DISABLE frames during the exhausted
    //    release, drains the burst, collects K=3 post-drain rest samples across >= 2 ticks, and
    //    completes disable (`Outcome::Completed`) well within the 1 s lifetime.
    {
        let mut r = ExecRig::new();
        r.arm_now();
        r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
        r.bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
            for m in &mut s.motors {
                m.q = 0.0;
            }
        });
        // Clear the 20 ms post-motion settle (plus 1-tick delayed reply on FakeBus) and fill K=3.
        for _ in 0..5 {
            r.step_with_feedback();
        }
        assert_eq!(r.fx.core.may_disable_torque_while_stopped(), Ok(()));

        // Inject an 80-frame burst so Step 2's 64-frame RX budget exhausts (`more = true`).
        r.bus.with(|s| {
            s.tx_log.clear();
            for _ in 0..80 {
                s.rx.push_back(junk_frame);
            }
        });
        let t0 = r.clock.now();
        r.submit_transition(TransitionOp::TorqueOff);
        let first = r.step();
        assert!(
            first.command.as_ref().is_some_and(|(_, res)| res.is_ok()),
            "L1: TorqueOff behind exhausted drain must be accepted as pending, got {first:?}"
        );
        assert!(
            r.fx.core.torque_transition_pending(),
            "L1: TorqueOff must stay pending while drain + K-window completes"
        );
        assert_eq!(
            spec_count_damiao_disables(&r.bus),
            0,
            "L1: ZERO CMD_DISABLE frames allowed while RX drain is still incomplete"
        );

        // Advance releases inside 1 s: drain finishes, K=3 rest window + K=3 OffConfirmed complete.
        let mut outcome = first.transition_ended.map(|(_, o)| o);
        for _ in 0..25 {
            if outcome.is_some() {
                break;
            }
            let rep = r.step();
            if let Some((_, o)) = rep.transition_ended {
                outcome = Some(o);
                break;
            }
        }
        let elapsed = r.clock.now().saturating_duration_since(t0);
        assert_eq!(
            outcome,
            Some(Outcome::Completed),
            "L1: 7-motor disable after exhausted burst drain must complete within 1 s (elapsed={elapsed:?})"
        );
        assert!(
            elapsed < Duration::from_secs(1),
            "L1: disable must finish strictly inside the 1 s lifetime, took {elapsed:?}"
        );
        assert!(!r.fx.core.is_torqued);
        assert!(matches!(r.fx.core.safety.state(), SafetyState::EStop));
    }

    // 2. Contrast: incomplete K-window (only 1 fresh rest sample so far) ALSO stays pending and
    //    completes within 1 s once K=3 samples arrive.
    {
        let mut r = ExecRig::new();
        r.arm_now();
        r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
        r.bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
            for m in &mut s.motors {
                m.q = 0.0;
            }
        });
        // Advance > 100 ms so prior arm-now window resets, observe empty queue, then deliver only 1 sample.
        r.clock.advance(Duration::from_millis(120));
        r.step(); // empty RX boundary
        r.step_with_feedback(); // 1 rest sample only -> K-window incomplete!
        assert_eq!(
            r.fx.core.may_disable_torque_while_stopped(),
            Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback)
        );
        r.bus.with(|s| s.tx_log.clear());
        let t0 = r.clock.now();
        r.submit_transition(TransitionOp::TorqueOff);
        let first = r.step();
        assert!(
            first.command.as_ref().is_some_and(|(_, res)| res.is_ok()),
            "L1: incomplete K-window must keep TorqueOff pending, got {first:?}"
        );
        assert_eq!(spec_count_damiao_disables(&r.bus), 0, "L1: 0 CMD_DISABLE before K=3 completes");
        let mut outcome = first.transition_ended.map(|(_, o)| o);
        for _ in 0..25 {
            if outcome.is_some() {
                break;
            }
            let rep = r.step();
            if let Some((_, o)) = rep.transition_ended {
                outcome = Some(o);
                break;
            }
        }
        assert_eq!(outcome, Some(Outcome::Completed));
        assert!(r.clock.now().saturating_duration_since(t0) < Duration::from_secs(1));
    }

    // 3. Contrast: burst hiding a REAL raised arm (J1 = 0.45 rad) MUST refuse with
    //    TORQUE_OFF_WOULD_DROP and transmit ZERO CMD_DISABLE frames!
    {
        let mut r = ExecRig::new();
        r.arm_now();
        r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
        r.bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
            for m in &mut s.motors {
                m.q = 0.0;
            }
        });
        for _ in 0..3 {
            r.step_with_feedback();
        }
        // Arm actually moved to 0.45 rad while an 80-frame burst fills RX.
        r.bus.with(|s| {
            s.tx_log.clear();
            s.motors[0].q = 0.45;
            for _ in 0..80 {
                s.rx.push_back(junk_frame);
            }
        });
        r.submit_transition(TransitionOp::TorqueOff);
        let first = r.step();
        assert!(first.command.as_ref().is_some_and(|(_, res)| res.is_ok()));
        let mut outcome = first.transition_ended.map(|(_, o)| o);
        for _ in 0..10 {
            if outcome.is_some() {
                break;
            }
            let rep = r.step();
            if let Some((_, o)) = rep.transition_ended {
                outcome = Some(o);
                break;
            }
        }
        assert_eq!(
            outcome,
            Some(Outcome::Failed("TORQUE_OFF_WOULD_DROP")),
            "L1: burst hiding real raised pose must refuse once drained"
        );
        assert_eq!(spec_count_damiao_disables(&r.bus), 0, "L1: ZERO CMD_DISABLE frames on raised arm");
        assert!(r.fx.core.is_torqued);
    }

    // 4. Contrast: continuous bus flood exhausting every drain until the 1 s lifetime expires
    //    refuses cleanly with TORQUE_OFF_WOULD_DROP and ZERO CMD_DISABLE frames.
    {
        let mut r = ExecRig::new();
        r.arm_now();
        r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
        r.bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
            for m in &mut s.motors {
                m.q = 0.0;
            }
        });
        for _ in 0..3 {
            r.step_with_feedback();
        }
        r.bus.with(|s| {
            s.tx_log.clear();
            for _ in 0..80 {
                s.rx.push_back(junk_frame);
            }
        });
        r.submit_transition(TransitionOp::TorqueOff);
        let first = r.step();
        assert!(first.command.as_ref().is_some_and(|(_, res)| res.is_ok()));
        let mut outcome = first.transition_ended.map(|(_, o)| o);
        for _ in 0..60 {
            if outcome.is_some() {
                break;
            }
            r.bus.with(|s| {
                for _ in 0..80 {
                    s.rx.push_back(junk_frame);
                }
            });
            let rep = r.step();
            if let Some((_, o)) = rep.transition_ended {
                outcome = Some(o);
                break;
            }
        }
        assert_eq!(
            outcome,
            Some(Outcome::Failed("TORQUE_OFF_WOULD_DROP")),
            "L1: permanently flooded bus must refuse when 1 s lifetime expires"
        );
        assert_eq!(spec_count_damiao_disables(&r.bus), 0, "L1: ZERO CMD_DISABLE frames on 1 s expiry");
        assert!(r.fx.core.is_torqued);
    }
}

/// L2 (part 1): Enable requires causal `verified_modes` for every joint it energizes (not just
/// assumed `joint_modes`). When `PMAX`/`VMAX`/`TMAX` range replies arrive while `RID_CTRL_MODE`
/// is missing, enable transmits ZERO `CMD_ENABLE` frames; and a failed enable NEVER clears a
/// `verified_modes` flag established by a causal readback after this daemon started.
#[test]
fn l2_missing_ctrl_mode_with_range_replies_never_energizes() {
    use armd::driver::RangeCheckStatus;

    // 1. PMAX/VMAX/TMAX reply OK on all 7 motors while J3 drops RID_CTRL_MODE:
    //    `check_mapping_ranges()` reports Passed, yet J3 `verified_modes` stays None, and
    //    BOTH legacy and RT enable transmit ZERO `CMD_ENABLE` frames to any motor.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            s.motors[2].regs.remove(&damiao::RID_CTRL_MODE);
            for m in &mut s.motors {
                m.enabled = false;
            }
            s.push_all_feedback();
        });
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        let rc = dm.check_mapping_ranges().clone();
        assert_eq!(
            rc.status,
            RangeCheckStatus::Passed,
            "precondition: PMAX/VMAX/TMAX range replies all arrived and passed"
        );
        assert!(dm.joint_hold_mode_verified(0), "J1 causal CTRL_MODE readback must verify");
        assert!(!dm.joint_hold_mode_verified(2), "J3 missing CTRL_MODE must stay unverified");

        // Legacy blocking `set_torque(true)` must fail with ZERO CMD_ENABLE frames.
        bus.clear_log();
        assert!(dm.set_torque(true).is_err(), "L2: enable with missing CTRL_MODE must fail");
        let enables: Vec<_> = bus
            .tx_log()
            .into_iter()
            .filter(|f| f.data == damiao::CMD_ENABLE)
            .collect();
        assert!(
            enables.is_empty(),
            "L2: missing CTRL_MODE with passing ranges must send ZERO CMD_ENABLE frames, got {enables:?}"
        );
        // Failed enable must NOT clear J1..J2/J4..J7 causally verified flags!
        for j in [0usize, 1, 3, 4, 5, 6] {
            assert!(
                dm.joint_hold_mode_verified(j),
                "L2: failed enable must NOT clear causally verified J{}",
                j + 1
            );
        }

        // RT executor `TransitionOp::TorqueOn` must also fail with ZERO CMD_ENABLE frames.
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(dm));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.tick(0.02);
        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new(
            inner,
            BOOT,
            Capacities { commands: 8, plans: 1, replies: 16 },
        );
        bus.clear_log();
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        broker
            .submit(
                ClientId(1),
                1,
                auth,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        let mut outcome = None;
        for _ in 0..10 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            let rep = fx.step();
            if let Some((_, o)) = rep.transition_ended {
                outcome = Some(o);
                break;
            }
        }
        assert_eq!(outcome, Some(Outcome::Failed("ENABLE_FAILED")));
        let rt_enables: Vec<_> = bus
            .tx_log()
            .into_iter()
            .filter(|f| f.data == damiao::CMD_ENABLE)
            .collect();
        assert!(
            rt_enables.is_empty(),
            "L2: RT enable with missing CTRL_MODE must send ZERO CMD_ENABLE frames, got {rt_enables:?}"
        );
    }

    // 2. Failed enable on a joint that WAS causally verified after daemon start (e.g. J7
    //    drops CMD_ENABLE or times out a later readback) MUST NOT clear its verified flag.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            s.push_all_feedback();
        });
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        for j in 0..7 {
            assert!(dm.joint_hold_mode_verified(j), "J{} causally verified at startup", j + 1);
        }
        // Fail enable on J7 (drop enable frames) -> every joint's verified flag stays true!
        bus.with(|s| s.motors[6].drop_torque_frames = 10);
        assert!(dm.set_torque(true).is_err());
        for j in 0..7 {
            assert!(
                dm.joint_hold_mode_verified(j),
                "L2: failed enable must preserve causal verified_modes on J{}",
                j + 1
            );
        }
    }
}

/// L2 (part 2): An energized joint whose control mode is unverified receives a `RID_CTRL_MODE`
/// readback request every tick. If still unverified after 200 ms, latches a non-recoverable fault
/// naming the joint (`J3`) and reports it unheld (`UnheldNoVerifiedMode`). If it answers before
/// 200 ms, it becomes verified and held with no fault.
#[test]
fn l2_energized_unverified_mode_readback_200ms_bound_latches_non_recoverable_fault() {
    use armd::driver::JointHoldStatus;

    let is_j3_ctrl_mode_read = |f: &armd::transport::CanFrame| -> bool {
        f.id == 0x7FF
            && f.data[0] == 3
            && f.data[1] == 0
            && f.data[2] == damiao::REG_READ
            && f.data[3] == damiao::RID_CTRL_MODE
    };

    // 1. Silent RID_CTRL_MODE on energized J3: every tick requests readback; < 200 ms no fault;
    //    at >= 200 ms latches non-recoverable fault naming J3 and keeps J3 unheld.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = if i < 6 { 0.25 } else { 0.0 };
            }
            s.push_all_feedback();
        });
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(dm));
        inner.lease_enabled = false;
        inner.tick(0.02);
        enable_torque_admitted(&mut inner).unwrap();

        // Fail a mode switch on energized J3 while J3 drops RID_CTRL_MODE -> J3 remains
        // physically energized (`OnConfirmed`) with `verified_modes[2] == None`!
        bus.with(|s| {
            s.motors[2].regs.remove(&damiao::RID_CTRL_MODE);
            s.fail_tx_ids.push(0x7FF); // fail mode write to invalidate J3 mode verification
        });
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let hold = vec![armd::driver::JointTarget::position(0.25); 7];
            let modes = [
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Mit,
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Position,
            ];
            let _ = drv.joint_mode_mut().set_joint_modes_confirmed(&modes, &hold);
            assert!(!drv.joint_mode().joint_hold_mode_verified(2), "precondition: J3 mode unverified while energized");
        }
        bus.with(|s| {
            s.fail_tx_ids.clear();
            s.motors[2].regs.remove(&damiao::RID_CTRL_MODE);
        });
        // Enter recoverable WatchdogTimeout so stopped-hold is active (J1..J2/J4..J7 held,
        // unverified J3 must stay UnheldNoVerifiedMode with 0 hold frames and receive a
        // RID_CTRL_MODE readback request every tick until 200 ms latches a non-recoverable fault).
        inner.safety.latch(
            armd::safety::FaultKind::WatchdogTimeout,
            armd::safety::FaultDetail::WatchdogTimeout,
        );
        assert!(inner.safety.recoverable(), "precondition: WatchdogTimeout is recoverable");

        // Tick 0..9 (0 ms .. 180 ms): every tick sends RID_CTRL_MODE readback to J3, J3 is
        // unheld (`UnheldNoVerifiedMode`), and no non-recoverable fault latches yet.
        for tick_idx in 0..10 {
            if tick_idx > 0 {
                clock.advance(Duration::from_millis(20));
            }
            bus.with(|s| s.push_all_feedback());
            bus.clear_log();
            inner.tick(0.02);
            let reads = bus.tx_log().iter().filter(|f| is_j3_ctrl_mode_read(f)).count();
            assert!(
                reads >= 1,
                "L2: tick {tick_idx} ({} ms) must send RID_CTRL_MODE readback to unverified energized J3",
                tick_idx * 20
            );
            assert_eq!(
                inner.joint_hold_status()[2],
                JointHoldStatus::UnheldNoVerifiedMode,
                "L2: unverified J3 must be reported unheld at tick {tick_idx}"
            );
            assert!(
                !bus.tx_log().iter().any(|f| f.id == 0x103 || f.id == 3),
                "L2: unverified J3 must receive ZERO hold frames at tick {tick_idx}"
            );
            assert!(
                inner.safety.recoverable(),
                "L2: non-recoverable fault must NOT latch before 200 ms (tick {tick_idx}, {} ms): {:?}",
                tick_idx * 20,
                inner.safety.fault()
            );
        }

        // Tick 10 (200 ms elapsed): non-recoverable fault naming J3 MUST latch and J3 stays unheld!
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        let fault = inner
            .safety
            .fault()
            .expect("L2: 200 ms unverified energized joint MUST latch a fault");
        assert_eq!(fault.code, FaultCode::HardwareFault, "expected HardwareFault, got {fault:?}");
        assert!(
            !fault.recoverable && !inner.safety.recoverable(),
            "L2: 200 ms unverified-mode fault MUST be non-recoverable: {fault:?}"
        );
        assert!(
            fault.message.as_str().contains("J3"),
            "L2: 200 ms unverified-mode fault must name J3, got: {}",
            fault.message
        );
        assert_eq!(
            inner.joint_hold_status()[2],
            JointHoldStatus::UnheldNoVerifiedMode,
            "L2: timed-out unverified J3 must remain reported unheld"
        );
        assert!(
            !bus.tx_log().iter().any(|f| f.id == 0x103 || f.id == 3),
            "L2: timed-out unverified J3 must still receive ZERO hold frames"
        );
    }

    // 2. Contrast: if J3 answers the per-tick RID_CTRL_MODE readback before 200 ms (at 60 ms),
    //    it becomes verified causally, transitions from UnheldNoVerifiedMode to Held, and no
    //    non-recoverable 200 ms fault ever latches.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = if i < 6 { 0.25 } else { 0.0 };
            }
            s.push_all_feedback();
        });
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(dm));
        inner.lease_enabled = false;
        inner.tick(0.02);
        enable_torque_admitted(&mut inner).unwrap();

        bus.with(|s| {
            s.motors[2].regs.remove(&damiao::RID_CTRL_MODE);
            s.fail_tx_ids.push(0x7FF);
        });
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let hold = vec![armd::driver::JointTarget::position(0.25); 7];
            let modes = [
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Mit,
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Position,
                armd::driver::JointMode::Position,
            ];
            let _ = drv.joint_mode_mut().set_joint_modes_confirmed(&modes, &hold);
            assert!(!drv.joint_mode().joint_hold_mode_verified(2));
        }
        bus.with(|s| {
            s.fail_tx_ids.clear();
            s.motors[2].regs.remove(&damiao::RID_CTRL_MODE);
        });
        inner.safety.latch(
            armd::safety::FaultKind::WatchdogTimeout,
            armd::safety::FaultDetail::WatchdogTimeout,
        );
        assert!(inner.safety.recoverable());

        // 3 ticks (0, 20, 40 ms): unanswered -> still unverified, recoverable.
        for tick_idx in 0..3 {
            if tick_idx > 0 {
                clock.advance(Duration::from_millis(20));
            }
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
            assert_eq!(inner.joint_hold_status()[2], JointHoldStatus::UnheldNoVerifiedMode);
            assert!(inner.safety.recoverable());
        }
        // At 60 ms, restore J3's CTRL_MODE register so the per-tick readback succeeds!
        bus.with(|s| s.motors[2].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL));
        for _ in 0..2 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
        }
        assert!(
            inner.driver.as_ref().unwrap().read().unwrap().joint_mode().joint_hold_mode_verified(2),
            "L2: causal on-tick readback reply before 200 ms must verify J3"
        );
        assert_eq!(
            inner.joint_hold_status()[2],
            JointHoldStatus::Held,
            "L2: verified J3 must transition from UnheldNoVerifiedMode to Held"
        );
        // Advance past 200 ms -> NO non-recoverable fault ever latches because J3 is now verified!
        for _ in 0..10 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
        }
        assert!(
            inner.safety.recoverable(),
            "L2: no non-recoverable fault after J3 verified before 200 ms: {:?}",
            inner.safety.fault()
        );
    }
}

/// R11 B1: A pending disable (`AwaitRestGate` while collecting the K=3 rest window) must NOT
/// suppress stationary holds. Holds continue on every tick until the rest gate passes and the
/// first disable frame is dispatched (`torque_intent = Off`), after which holds stop immediately.
#[test]
fn r11_b1_pending_disable_continues_holds_until_first_disable_frame_accepted() {
    use armd::TorqueIntent;

    let mut r = ExecRig::new();
    r.bus.with(|s| {
        s.follow_commands = false;
        s.immediate_replies = false;
        for m in &mut s.motors {
            m.q = 0.0;
            m.v = 0.0;
        }
        s.push_all_feedback();
    });
    r.arm_now();
    assert!(r.fx.core.is_torqued);
    assert_eq!(r.fx.core.torque_intent, armd::TorqueIntent::On);

    // Latch E-stop first, then momentarily report off-rest to reset the K=3 window, then return
    // to rest (clearing stale delayed replies from the off-rest pose) with ONLY 1 fresh rest
    // sample (K=1 < 3 -> `PendingDrainOrWindow`).
    r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
    r.bus.with(|s| {
        s.motors[0].q = 0.30;
    });
    r.step_with_feedback();
    r.bus.with(|s| {
        s.rx.clear();
        s.pending.clear();
        s.motors[0].q = 0.0;
    });
    r.step_with_feedback(); // K=1 (< 3)
    // Clear delayed hold-replies from the K=1 tick so the TorqueOff submission tick stays at K=1.
    r.bus.with(|s| {
        s.rx.clear();
        s.pending.clear();
    });

    // Submit TorqueOff while K=1 (< 3): enters `AwaitRestGate` (Pending, 0 CMD_DISABLE frames).
    // Holds MUST continue on this tick!
    let gate_before = r.fx.core.driver.as_ref().unwrap().read().unwrap().rest_pose_gate_status();
    let eval_before = r.fx.core.may_disable_torque_while_stopped();
    r.bus.clear_log();
    r.submit_transition(TransitionOp::TorqueOff);
    let r_submit = r.step();
    let cmd_res = r_submit.command.unwrap().1;
    assert!(
        cmd_res.is_ok(),
        "TorqueOff must defer into AwaitRestGate, got {cmd_res:?} (gate_before={gate_before:?}, eval_before={eval_before:?})"
    );
    assert!(r_submit.transition_ended.is_none(), "K<3 must stay pending in AwaitRestGate");
    assert!(r.fx.core.disable_pending);
    assert_eq!(r.fx.core.torque_intent, TorqueIntent::On);
    assert_eq!(
        spec_count_damiao_disables(&r.bus),
        0,
        "0 CMD_DISABLE frames while awaiting K=3 rest window"
    );
    let holds_tick1 = r.bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count();
    assert_eq!(
        holds_tick1, 7,
        "B1: all 7 joints must keep receiving hold frames while disable is pending in AwaitRestGate"
    );

    // Tick with K=2 (< 3): still AwaitRestGate, 0 CMD_DISABLE, holds MUST continue!
    r.bus.with(|s| {
        s.rx.clear();
        s.pending.clear();
    });
    r.bus.clear_log();
    let r_k2 = r.step_with_feedback();
    assert!(r_k2.transition_ended.is_none(), "K=2 must still stay pending in AwaitRestGate");
    assert_eq!(r.fx.core.torque_intent, TorqueIntent::On);
    assert_eq!(spec_count_damiao_disables(&r.bus), 0);
    let holds_tick2 = r.bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count();
    assert_eq!(holds_tick2, 7, "B1: all 7 joints must continue receiving hold frames on K=2 tick");

    // Tick with K=3: rest gate confirms and first CMD_DISABLE batch dispatches!
    // Once accepted (`torque_intent == Off`), ZERO hold frames may be emitted on this or later ticks.
    r.bus.with(|s| {
        s.rx.clear();
        s.pending.clear();
    });
    r.bus.clear_log();
    let r_k3 = r.step_with_feedback();
    let disables_k3 = spec_count_damiao_disables(&r.bus);
    assert!(
        disables_k3 >= 7,
        "K=3 confirmed must dispatch first CMD_DISABLE batch (got {disables_k3})"
    );
    let (drv_dispatched, drv_pending) = {
        let d = r.fx.core.driver.as_ref().unwrap().read().unwrap();
        (d.disable_frames_dispatched(), d.torque_transition_pending())
    };
    assert_eq!(
        r.fx.core.torque_intent,
        TorqueIntent::Off,
        "B1: torque_intent must flip to Off as soon as first disable frame is dispatched (disables_k3={disables_k3}, drv_dispatched={drv_dispatched}, drv_pending={drv_pending}, sup_trans={}, r_k3={r_k3:?}, tx_log={:?})",
        r.fx.core.torque_transition_pending(),
        r.bus.tx_log()
    );
    let holds_after_accept =
        r.bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count();
    assert_eq!(
        holds_after_accept, 0,
        "B1: holds must stop immediately once the first disable frame is dispatched"
    );

    // Step until bounded repeats complete; zero holds throughout and clean Done.
    let mut completed = false;
    for _ in 0..10 {
        r.bus.clear_log();
        let step = r.step_with_feedback();
        let any_hold = r.bus.tx_log().iter().any(|f| (0x101..=0x107).contains(&f.id));
        assert!(!any_hold, "B1: no holds during disable repeat frames");
        if step.transition_ended.map(|(_, o)| o) == Some(Outcome::Completed) {
            completed = true;
            break;
        }
    }
    assert!(completed, "B1: disable transition must complete cleanly after repeats");
    assert!(!r.fx.core.disable_pending);
    assert_eq!(r.fx.core.torque_intent, TorqueIntent::Off);
}

/// R11 B2: Holds must NEVER be dropped while `torque_intent == On`:
/// 1. J3 loses feedback -> J1, J2, J4–J7 are still held, and J3 keeps holding its LAST captured
///    hold target and is reported `HeldStaleTarget` ("hold target stale").
/// 2. When MIT ownership is `MitOwner::Lost`, `service_stopped_measured_hold` does NOT return
///    early: MIT joints are excluded while ALL non-MIT position joints (J1–J3, J5–J7) stay held!
#[test]
fn r11_b2_holds_never_dropped_on_stale_feedback_or_mit_owner_lost() {
    use armd::driver::JointHoldStatus;
    use armd::mit::MitOwner;
    use armd::TorqueIntent;

    // Part 1: J3 loses feedback -> J1, J2, J4–J7 remain held; J3 keeps its last captured target
    // and reports `HeldStaleTarget` ("hold target stale").
    {
        let (mut inner, bus, clock) = make_driver_rig();
        let captured_pose = [0.12_f32, -0.25, 0.42, -0.18, 0.20, -0.10, 0.05];
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = captured_pose[i];
            }
            s.push_all_feedback();
        });
        inner.tick(0.02);
        enable_torque_admitted(&mut inner).unwrap();
        inner.apply_stop_policy(StopPolicy::EStopLatch);

        // Capture holds on all 7 joints while fresh.
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        assert_eq!(inner.torque_intent, TorqueIntent::On);
        assert_eq!(inner.joint_hold_status(), &[JointHoldStatus::Held; 7]);

        // Mute ONLY J3 and advance past 100 ms (140 ms, below 500 ms BUS_LOSS) while feeding J1, J2, J4–J7.
        bus.with(|s| {
            s.motors[2].silent = true;
        });
        for _ in 0..7 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| {
                for j in [0, 1, 3, 4, 5, 6] {
                    s.push_feedback(j);
                }
            });
            bus.clear_log();
            inner.tick(0.02);
        }

        // J3 must report `HeldStaleTarget` ("hold target stale") AND keep sending its last target 0.42!
        assert_eq!(inner.joint_hold_status()[2], JointHoldStatus::HeldStaleTarget);
        assert_eq!(inner.joint_hold_status()[2].short_tag(), "hold target stale");
        for j in [0, 1, 3, 4, 5, 6] {
            assert_eq!(
                inner.joint_hold_status()[j],
                JointHoldStatus::Held,
                "B2: joint J{} must remain Held when J3 goes stale",
                j + 1
            );
        }
        let tx = bus.tx_log();
        for (j, &expected_q) in captured_pose.iter().enumerate() {
            let can_id = 0x101u32 + j as u32;
            let f = tx
                .iter()
                .find(|f| f.id == can_id)
                .unwrap_or_else(|| panic!("B2: expected hold frame 0x{can_id:03X}, log={tx:?}"));
            let sent_q = decode_damiao_pos_vel_pos(f);
            assert!(
                (sent_q - expected_q).abs() < 2e-3,
                "B2: J{} must hold captured target {expected_q}, got {sent_q}",
                j + 1
            );
        }
    }

    // Part 2: MIT ownership Lost while J4 is configured as MIT with verified `PosVel` mode ->
    // R12 B2: MIT Lost MUST NOT mask out J4; J4 falls back to verified `PosVel` hold (`0x104`)
    // with ZERO MIT frames (`0x004`), and all other position joints stay held.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        let mut jt = armd::tracking::JointTrackingConfig::rebot_dm();
        jt.enabled = false;
        jt.joints[3].strategy = armd::tracking::TrackingStrategy::Mit; // J4 is MIT
        jt.joints[3].kp = 10.0;
        jt.joints[3].kd = 0.5;
        jt.joints[3].effort_limit_nm = 3.0;
        jt.joints[3].gravity_scale = 0.0;
        jt.joints[3].hold_kp = Some(10.0);
        jt.joints[3].hold_kd = Some(0.5);
        cfg.joint_tracking = Some(jt);

        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        let hold_pose = [0.10_f32, 0.20, -0.15, 0.30, -0.20, 0.05, 0.0];
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = hold_pose[i];
            }
            s.push_all_feedback();
        });
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(dm));
        inner.lease_enabled = false;
        inner.tick(0.02);
        enable_torque_admitted(&mut inner).unwrap();
        inner.config.joint_tracking.as_mut().unwrap().enabled = true;

        // Simulate MIT ownership loss + armed driver MIT fence while stopped; J4 is verified `PosVel`.
        inner.mit.owner = MitOwner::Lost;
        inner.apply_stop_policy(StopPolicy::EStopLatch);
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            drv.mit_mut().set_mit_deadline_fence(Some(Duration::from_millis(50)), Duration::ZERO);
        }

        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);

        let tx = bus.tx_log();
        // J4 MUST NOT receive any MIT frame (`0x004`), and MUST fall back to verified `PosVel` (`0x104`).
        assert!(
            tx.iter().all(|f| f.id != 0x004),
            "R12 B2: MIT-lost joint J4 must not receive MIT frames (0x004): {tx:?}"
        );
        // Every joint including J4 (0x101..=0x107) MUST be held in verified `PosVel` mode!
        for j in 0..7usize {
            let can_id = 0x101u32 + j as u32;
            let f = tx
                .iter()
                .find(|f| f.id == can_id)
                .unwrap_or_else(|| panic!("R12 B2: joint J{} (0x{can_id:03X}) must be held in PosVel under MitOwner::Lost: {tx:?}", j + 1));
            let sent_q = decode_damiao_pos_vel_pos(f);
            assert!(
                (sent_q - hold_pose[j]).abs() < 2e-3,
                "R12 B2: J{} must hold {}, got {sent_q}",
                j + 1,
                hold_pose[j]
            );
            assert_eq!(inner.joint_hold_status()[j], JointHoldStatus::Held);
        }
    }
}

/// R11 B3: Watchdog `NormalUnload` must NOT bypass the K=3 rest-pose gate after a park settle:
/// 1. If the park settles where the static policy allows it (e.g. wider policy tolerance) or the
///    driver's rest-pose gate refuses (joint outside `rest_pose_tolerance_rad`, or K<3 / non-rest),
///    the post-settle disable is REFUSED with 0 `CMD_DISABLE` frames, `torque_intent` stays `On`,
///    holds continue, and `WatchdogTimeout` latches.
/// 2. When the park genuinely reaches rest and completes K=3, the rest gate accepts the disable,
///    transmits `CMD_DISABLE`, records `torque_intent = Off` by decision, and enters `Idle`.
#[test]
fn r11_b3_watchdog_normal_unload_enforces_rest_pose_gate_and_holds_on_refusal() {
    use armd::TorqueIntent;

    // Part 1: Rest gate refuses when park settles at 0.12 rad (outside 0.10 rad resting_pose
    // tolerance), holding torque on and latching WatchdogTimeout with 0 CMD_DISABLE frames.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for m in &mut s.motors {
                m.q = 0.0;
                m.v = 0.0;
            }
            s.motors[0].q = 0.12; // > 0.10 rad resting_pose.position_tolerances[0]!
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        let mut cfg = ArmConfig {
            lease_timeout_ms: 50,
            rest_pose_tolerance_rad: 0.05,
            ..ArmConfig::rebot_dm()
        };
        if let Some(ref mut rp) = cfg.resting_pose {
            rp.position_tolerances = vec![0.10; 7];
            rp.max_total_deviation = 0.50;
        }
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(d));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.tick(0.02);
        enable_torque_admitted(&mut inner).unwrap();

        // Trigger watchdog NormalUnload park: settle at rest with 15 ms steps (< 20 ms settle so
        // driver enters AwaitRestGate), then disturb J1 to 0.12 rad (> 0.10 resting_pose limit).
        inner.lease_enabled = true;
        inner.last_heartbeat = Instant::now() - Duration::from_millis(200);
        bus.clear_log();
        for _ in 0..200 {
            let disturbed = inner.disable_pending;
            clock.advance(Duration::from_millis(if disturbed { 25 } else { 15 }));
            bus.with(|s| {
                s.motors[0].q = if disturbed { 0.12 } else { 0.0 };
                s.motors[0].v = 0.0;
                s.push_all_feedback();
            });
            inner.tick(0.02);
            if matches!(inner.safety.state(), SafetyState::Fault(FaultReason::WatchdogTimeout)) {
                break;
            }
        }
        assert_eq!(
            spec_count_damiao_disables(&bus),
            0,
            "B3: watchdog NormalUnload must NOT bypass rest-pose gate when J1 is at 0.12 > 0.10 rad"
        );
        assert_eq!(
            inner.torque_intent,
            TorqueIntent::On,
            "B3: torque_intent must remain On when rest gate refuses post-settle unload"
        );
        assert!(inner.is_torqued, "B3: arm must remain torqued and holding");
        assert!(
            matches!(inner.safety.state(), SafetyState::Fault(FaultReason::WatchdogTimeout)),
            "B3: refused watchdog unload must report failure by latching WatchdogTimeout, got {:?}",
            inner.safety.state()
        );
        assert!(
            matches!(
                inner.last_stopped_torque_off_refusal(),
                Some(StoppedTorqueOffRefusal::JointOutsideRest { joint_index: 0, .. })
            ),
            "B3: refusal reason must record JointOutsideRest for J1, got {:?}",
            inner.last_stopped_torque_off_refusal()
        );
        // Subsequent tick keeps holding all 7 joints!
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        assert_eq!(
            bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
            7,
            "B3: arm must keep holding after watchdog NormalUnload rest-gate refusal"
        );
    }

    // Part 2: Park genuinely reaches rest (0.0 rad) and passes K=3 rest-pose gate -> accepted,
    // CMD_DISABLE sent, `torque_intent = Off` recorded by decision, and enters Idle!
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        bus.with(|s| {
            s.follow_commands = true;
            s.immediate_replies = true;
            for m in &mut s.motors {
                m.q = 0.0;
                m.v = 0.0;
            }
            s.motors[0].q = 0.25;
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        let cfg = ArmConfig {
            lease_timeout_ms: 50,
            ..ArmConfig::rebot_dm()
        };
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(d));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.tick(0.02);
        enable_torque_admitted(&mut inner).unwrap();
        inner.lease_enabled = true;
        inner.last_heartbeat = Instant::now() - Duration::from_millis(200);
        bus.clear_log();
        for _ in 0..200 {
            clock.advance(Duration::from_millis(21));
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
            if *inner.safety.state() == SafetyState::Idle && !inner.is_torqued {
                break;
            }
        }
        assert_eq!(*inner.safety.state(), SafetyState::Idle);
        assert!(!inner.is_torqued);
        assert_eq!(inner.torque_intent, TorqueIntent::Off);
        assert!(
            spec_count_damiao_disables(&bus) >= 7,
            "B3: watchdog NormalUnload at rest must transmit CMD_DISABLE after passing K=3 gate"
        );
    }
}
