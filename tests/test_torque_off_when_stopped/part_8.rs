
/// R11 B4: Feetech `write_torque_off` must recheck stopped state, 1 s lifetime, and K=3 rest
/// evidence IMMEDIATELY before transmitting `TORQUE_ENABLE = 0`, strictly AFTER any RX
/// clear/drain inside the same function.
/// 1. An E-stop latching during RX drain while the arm lacks rest evidence -> refuses with
///    `TorqueOffWouldDrop` and writes ZERO `TORQUE_ENABLE = 0` packets.
/// 2. Request lifetime expiring during RX drain while stopped at rest -> refuses with
///    `DisableRequestExpired` and writes ZERO `TORQUE_ENABLE = 0` packets.
#[test]
fn r11_b4_feetech_disable_rechecks_stopped_state_and_rest_evidence_after_drain() {
    use armd::driver::{ArmDriverError, DisableKind, FeetechArmDriver, StoppedDisableGate};
    use armd::transport::MockTransport;

    #[derive(Clone)]
    struct DrainHookSerial {
        inner: Arc<std::sync::Mutex<MockTransport>>,
        on_clear: Arc<std::sync::Mutex<Option<Box<dyn FnMut() + Send>>>>,
    }
    impl armd::transport::Transport for DrainHookSerial {
        fn write(&mut self, buf: &[u8]) -> Result<usize, armd::transport::TransportError> {
            self.inner.lock().unwrap().write(buf)
        }
        fn write_all(&mut self, buf: &[u8]) -> Result<(), armd::transport::TransportError> {
            self.inner.lock().unwrap().write_all(buf)
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
            self.inner.lock().unwrap().read(buf)
        }
        fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
            self.inner.lock().unwrap().flush()
        }
        fn clear_input_buffer(&mut self) {
            self.inner.lock().unwrap().clear_input_buffer();
            if let Some(ref mut hook) = *self.on_clear.lock().unwrap() {
                hook();
            }
        }
        fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
            armd::transport::Transport::clock(&*self.inner.lock().unwrap())
        }
    }

    let servo_ids: Vec<u8> = (1..=6).collect();
    let cfg = feetech_6dof_config();
    let sync_pos_req_1 = armd::protocol::feetech::build_sync_read(
        &servo_ids[..3],
        armd::protocol::feetech::REG_PRESENT_POSITION_L,
        8,
    )
    .unwrap();
    let sync_pos_req_2 = armd::protocol::feetech::build_sync_read(
        &servo_ids[3..],
        armd::protocol::feetech::REG_PRESENT_POSITION_L,
        8,
    )
    .unwrap();

    let make_gate = |stopped: bool| StoppedDisableGate {
        safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(stopped)),
        has_resting_pose: true,
        arm_joints: {
            let mut a = [0usize; armd::rt_core::mailbox::MAX_DOF];
            for i in 0..5 {
                a[i] = i;
            }
            a
        },
        arm_joints_len: 5,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: cfg.rest_pose_tolerance_rad,
    };

    // Case 1: Operational arm at raised pose (no rest evidence); E-stop latches DURING the RX
    // clear/drain inside `write_torque_off` -> post-drain recheck MUST refuse with 0 writes!
    {
        let clock = MockClock::new();
        let serial_inner = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let on_clear: Arc<std::sync::Mutex<Option<Box<dyn FnMut() + Send>>>> =
            Arc::new(std::sync::Mutex::new(None));
        let estop_state = Arc::new(armd::rt_core::urgent::EstopState::new());
        let raised_steps: [u16; 6] = [2600, 2048, 2048, 2048, 2048, 2048];
        {
            let mut ser = serial_inner.lock().unwrap();
            ser.stage_reply(
                &sync_pos_req_1,
                &feetech_feedback_bytes(&servo_ids[..3], &raised_steps[..3]),
            );
            ser.stage_reply(
                &sync_pos_req_2,
                &feetech_feedback_bytes(&servo_ids[3..], &raised_steps[3..]),
            );
        }
        let mut drv = FeetechArmDriver::new(
            DrainHookSerial {
                inner: Arc::clone(&serial_inner),
                on_clear: Arc::clone(&on_clear),
            },
            servo_ids.clone(),
        )
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_gripper_index(Some(5));
        drv.set_estop_state(Arc::clone(&estop_state));
        drv.set_stopped_disable_gate(make_gate(false));
        drv.read_joint_states().unwrap();
        let _ = serial_inner.lock().unwrap().take_tx();

        // Latch E-stop during `clear_input_buffer()` (between pre-drain check and `write_all`).
        let estop_hook = Arc::clone(&estop_state);
        *on_clear.lock().unwrap() = Some(Box::new(move || {
            let _ = estop_hook.request_and_latch();
        }));

        let started_at = drv.clock_now();
        let res = drv.disable_torque(DisableKind::DisableRequested {
            started_at,
        });
        assert!(
            matches!(res, Err(ArmDriverError::TorqueOffWouldDrop)),
            "B4: E-stop latching during RX drain without rest evidence must refuse with TorqueOffWouldDrop, got {res:?}"
        );
        let tx = serial_inner.lock().unwrap().take_tx();
        assert_eq!(
            spec_count_feetech_torque_off_writes(&tx),
            0,
            "B4: ZERO TORQUE_ENABLE=0 writes permitted when E-stop latches between drain and write"
        );
    }

    // Case 2: Stopped arm at rest with K=3 evidence; 1 s lifetime expires DURING RX drain ->
    // post-drain recheck MUST refuse with `DisableRequestExpired` and write ZERO packets!
    {
        let clock = MockClock::new();
        let serial_inner = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let on_clear: Arc<std::sync::Mutex<Option<Box<dyn FnMut() + Send>>>> =
            Arc::new(std::sync::Mutex::new(None));
        let rest_steps: [u16; 6] = [2048; 6];
        let mut drv = FeetechArmDriver::new(
            DrainHookSerial {
                inner: Arc::clone(&serial_inner),
                on_clear: Arc::clone(&on_clear),
            },
            servo_ids.clone(),
        )
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_gripper_index(Some(5));
        drv.set_stopped_disable_gate(make_gate(true));
        for step in 0..3 {
            if step > 0 {
                clock.advance(Duration::from_millis(12));
            }
            {
                let mut ser = serial_inner.lock().unwrap();
                ser.stage_reply(
                    &sync_pos_req_1,
                    &feetech_feedback_bytes(&servo_ids[..3], &rest_steps[..3]),
                );
                ser.stage_reply(
                    &sync_pos_req_2,
                    &feetech_feedback_bytes(&servo_ids[3..], &rest_steps[3..]),
                );
            }
            drv.read_joint_states().unwrap();
        }
        let _ = serial_inner.lock().unwrap().take_tx();

        // Advance clock past 1 s request lifetime during `clear_input_buffer()`.
        let clock_hook = clock.clone();
        *on_clear.lock().unwrap() = Some(Box::new(move || {
            clock_hook.advance(Duration::from_millis(1100));
        }));

        let started_at = drv.clock_now();
        let res = drv.disable_torque(DisableKind::DisableRequested {
            started_at,
        });
        assert!(
            matches!(res, Err(ArmDriverError::DisableRequestExpired)),
            "B4: 1 s request expiry during RX drain must refuse with DisableRequestExpired, got {res:?}"
        );
        let tx = serial_inner.lock().unwrap().take_tx();
        assert_eq!(
            spec_count_feetech_torque_off_writes(&tx),
            0,
            "B4: ZERO TORQUE_ENABLE=0 writes permitted when 1 s lifetime expires between drain and write"
        );
    }
}

/// R11 M1: Reported `enable_state()` is telemetry only when holding/stopped (never latches
/// `UnexpectedTorqueLoss` or drops holds), while during active motion `UnexpectedTorqueLoss`
/// stays a fault AND the arm keeps sending holds (`torque_intent == On`).
#[test]
fn r11_m1_reported_enable_state_is_telemetry_when_holding_and_keeps_holds_on_motion_fault() {
    use armd::TorqueIntent;

    let (mut inner, bus, clock) = make_driver_rig();
    bus.with(|s| {
        s.follow_commands = false;
        s.immediate_replies = true;
        for m in &mut s.motors {
            m.q = 0.0;
            m.v = 0.0;
        }
        s.push_all_feedback();
    });
    inner.tick(0.02);
    enable_torque_admitted(&mut inner).unwrap();
    assert_eq!(*inner.safety.state(), SafetyState::Armed);
    assert_eq!(inner.torque_intent, TorqueIntent::On);

    // Part 1: Stationary / holding (no active motion) — motor feedback reports disabled (status=0).
    // Must NOT latch `UnexpectedTorqueLoss` and must keep sending control/hold frames while
    // exposing `EnableState::Disabled` in telemetry!
    bus.with(|s| {
        for m in &mut s.motors {
            m.enabled = false;
        }
    });
    for _ in 0..3 {
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        assert_eq!(
            *inner.safety.state(),
            SafetyState::Armed,
            "M1: reported enable_state == Disabled while holding must NOT latch UnexpectedTorqueLoss"
        );
        assert_eq!(inner.torque_intent, TorqueIntent::On);
        assert_eq!(
            inner.current_observation().enable_state,
            EnableState::Disabled,
            "M1: reported enable_state must still be published in telemetry"
        );
        assert_eq!(
            bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
            7,
            "M1: holding frames must continue when feedback claims disabled"
        );
    }

    // Restore reported enabled=true, start active motion (jog trajectory), then inject status=0:
    // During active motion, `UnexpectedTorqueLoss` MUST latch as a fault AND the arm MUST keep
    // sending stopped holds (`torque_intent == On`)!
    bus.with(|s| {
        for m in &mut s.motors {
            m.enabled = true;
        }
        s.push_all_feedback();
    });
    clock.advance(Duration::from_millis(20));
    inner.tick(0.02);

    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).unwrap();
    SupervisorInner::jog(admitted, vec![0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], Some(1.0), None)
        .unwrap();
    assert!(inner.active_trajectory.is_some());

    // Sample 1 during active motion: stops motion immediately, keeps holds (`torque_intent == On`),
    // and does NOT latch `UnexpectedTorqueLoss` on a single report (R12 M2).
    bus.with(|s| {
        for m in &mut s.motors {
            m.enabled = false;
        }
    });
    clock.advance(Duration::from_millis(20));
    bus.with(|s| s.push_all_feedback());
    bus.clear_log();
    inner.tick(0.02);

    assert!(inner.active_trajectory.is_none(), "M2: active motion must stop on sample 1");
    assert_eq!(
        *inner.safety.state(),
        SafetyState::Armed,
        "M2: single reported torque-loss sample must NOT latch UnexpectedTorqueLoss"
    );
    assert_eq!(inner.torque_intent, TorqueIntent::On, "M2: torque_intent stays On so holds continue");
    assert_eq!(
        bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
        7,
        "M2: arm must keep sending stationary holds after stopping active motion"
    );

    // Sample 2: still < K=3 -> no fault yet, holds continue.
    clock.advance(Duration::from_millis(20));
    bus.with(|s| s.push_all_feedback());
    bus.clear_log();
    inner.tick(0.02);
    assert_eq!(
        *inner.safety.state(),
        SafetyState::Armed,
        "M2: 2nd causal sample (< K=3) must NOT latch UnexpectedTorqueLoss"
    );
    assert_eq!(
        bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
        7,
    );

    // Sample 3 (K=3): latches `UnexpectedTorqueLoss` while keeping holds active (`torque_intent == On`).
    clock.advance(Duration::from_millis(20));
    bus.with(|s| s.push_all_feedback());
    bus.clear_log();
    inner.tick(0.02);

    assert!(
        inner.safety.state().is_stopped(),
        "M2: 3rd consecutive causal sample must latch UnexpectedTorqueLoss fault"
    );
    assert_eq!(
        inner.safety.fault().map(|f| f.message.to_string()),
        Some("Unexpected motor torque loss detected while operational".to_string()),
        "M2: fault message must be UnexpectedTorqueLoss"
    );
    assert_eq!(inner.torque_intent, TorqueIntent::On, "M2: torque_intent stays On so holds continue");
    assert_eq!(
        bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
        7,
        "M2: arm must keep sending stationary holds on the UnexpectedTorqueLoss tick"
    );

    // Subsequent tick while faulted also keeps sending holds on all 7 joints!
    clock.advance(Duration::from_millis(20));
    bus.with(|s| s.push_all_feedback());
    bus.clear_log();
    inner.tick(0.02);
    assert_eq!(
        bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
        7,
        "M2: arm must continue sending holds after UnexpectedTorqueLoss"
    );
}

#[test]
fn r11_m2_damiao_rest_gate_checks_arm_joints_only_and_probes_silent_arm_joint() {
    // Part A: A silent/stale J7 gripper alone MUST NOT block rest-pose disable when J1..J6
    // have K=3 fresh causal rest samples.
    {
        let mut r = ExecRig::new();
        r.arm_now();
        r.fx.core.safety.trigger_fault_coded(FaultCode::BusLoss, FaultReason::BusLoss);

        r.bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
            s.delayed.clear();
            s.motors[6].silent = true;
        });
        r.clock.advance(Duration::from_millis(120));
        r.step(); // observe empty RX queue boundary
        for _ in 0..3 {
            r.clock.advance(Duration::from_millis(10));
            r.bus.with(|s| {
                for j in 0..6 {
                    s.push_feedback(j);
                }
            });
            r.step();
        }

        r.bus.clear_log();
        r.submit_transition(TransitionOp::TorqueOff);
        let rep0 = r.step();
        assert!(
            matches!(rep0.command, Some((_, Ok(_)))),
            "silent J7 with K=3 fresh rest J1..J6 must admit TorqueOff, got {:?}",
            rep0.command
        );
        // Let motors reply to CMD_DISABLE (J7 stays silent, so unmute J7 only for disable-ack
        // or check CMD_DISABLE was already dispatched immediately on J1..J6 rest confirmation).
        let disable_count = r
            .bus
            .tx_log()
            .iter()
            .filter(|f| f.data == damiao::CMD_DISABLE)
            .count();
        assert!(
            disable_count >= 7,
            "silent J7 must NOT block CMD_DISABLE dispatch when J1..J6 are confirmed at rest (sent {disable_count})"
        );
    }

    // Part B: A silent/stale arm joint (J6, index 5) MUST still block rest-pose disable,
    // defer into AwaitRestGate with 0 CMD_DISABLE frames, emit 0xCC probes for J6, and
    // complete only once J6 reaches K=3 fresh causal rest samples across 3 distinct releases.
    let mut r = ExecRig::new();
    r.arm_now();
    r.fx.core.safety.trigger_fault_coded(FaultCode::BusLoss, FaultReason::BusLoss);

    r.bus.with(|s| {
        s.follow_commands = false;
        s.rx.clear();
        s.pending.clear();
        s.delayed.clear();
        s.motors[5].silent = true;
    });
    r.clock.advance(Duration::from_millis(120));
    r.step(); // observe empty RX queue boundary
    for _ in 0..3 {
        r.clock.advance(Duration::from_millis(10));
        r.bus.with(|s| {
            for j in [0usize, 1, 2, 3, 4, 6] {
                s.push_feedback(j);
            }
        });
        r.step();
    }

    r.bus.clear_log();
    r.submit_transition(TransitionOp::TorqueOff);
    let rep0 = r.step();
    assert!(
        matches!(rep0.command, Some((_, Ok(_)))),
        "M3: TorqueOff with silent J6 defers in AwaitRestGate, got {:?}",
        rep0.command
    );
    assert!(rep0.transition_ended.is_none());
    for _ in 0..3 {
        let rep = r.step();
        assert!(
            rep.transition_ended.is_none(),
            "TorqueOff must remain pending while arm joint J6 is silent"
        );
    }
    assert_eq!(
        r.bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
        0,
        "silent J6 must prevent CMD_DISABLE transmission"
    );
    assert!(
        r.bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[0] == 6 && f.data[2] == 0xCC),
        "poll_await_rest_gate must emit 0xCC probe for silent arm joint J6 (motor 6)"
    );
    assert!(r.fx.core.is_torqued);
    assert_eq!(r.fx.core.torque_intent, armd::TorqueIntent::On);

    // Unmute J6 at rest (0.0 rad): 1st sample is NOT enough (K=3 causal window required);
    // once probes collect K=3 fresh J6 samples across 3 releases, TorqueOff completes!
    r.bus.with(|s| {
        s.motors[5].silent = false;
        s.motors[5].q = 0.0;
    });
    let rep1 = r.step();
    assert!(
        rep1.transition_ended.is_none(),
        "single J6 sample must not satisfy K=3 rest gate yet"
    );
    assert_eq!(
        r.bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
        0,
        "0 CMD_DISABLE frames before J6 reaches K=3"
    );

    let mut completed = false;
    for _ in 0..10 {
        let rep = r.step();
        if let Some((_, outcome)) = rep.transition_ended {
            assert_eq!(
                outcome,
                Outcome::Completed,
                "TorqueOff must complete once J6 reaches K=3 at rest: {outcome:?}"
            );
            completed = true;
            break;
        }
    }
    assert!(completed, "TorqueOff must complete after J6 probes collect K=3 samples");
    assert!(
        r.bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count() >= 7,
        "all 7 motors receive CMD_DISABLE once J1..J6 reach K=3"
    );
    assert!(!r.fx.core.is_torqued);
    assert_eq!(r.fx.core.torque_intent, armd::TorqueIntent::Off);
}

#[test]
fn r11_m3_drained_bus_stale_or_missing_defers_and_probes_within_1s_lifetime() {
    // Part A: Drained bus with stale (> 100 ms) feedback while stopped & motors alive at rest ->
    // TorqueOff MUST defer (Pending, 0 CMD_DISABLE), run 0xCC probe loop, and succeed within 1 s!
    let mut r = ExecRig::new();
    r.arm_now();
    r.fx.core.safety.trigger_fault_coded(FaultCode::BusLoss, FaultReason::BusLoss);
    r.bus.with(|s| {
        s.follow_commands = false;
        s.rx.clear();
        s.pending.clear();
        s.delayed.clear();
    });
    // Advance > 100 ms without pushing new feedback (bus is drained and stale).
    r.clock.advance(Duration::from_millis(150));
    {
        let drv = r.fx.core.driver.as_ref().unwrap().read().unwrap();
        assert_eq!(
            drv.rest_pose_gate_status(),
            armd::driver::RestPoseGateStatus::StaleOrMissing,
            "precondition: drained bus with >100ms feedback must report StaleOrMissing"
        );
    }

    r.bus.clear_log();
    r.submit_transition(TransitionOp::TorqueOff);
    let rep0 = r.step();
    assert!(
        matches!(rep0.command, Some((_, Ok(_)))),
        "M3: drained stale bus must defer TorqueOff instead of refusing immediately, got {:?}",
        rep0.command
    );
    assert!(rep0.transition_ended.is_none(), "M3: must wait in AwaitRestGate probe loop");
    assert_eq!(
        r.bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
        0,
        "M3: 0 CMD_DISABLE frames before probe loop gathers K=3 fresh rest samples"
    );

    // Subsequent releases run the 0xCC probe loop, collect K=3 fresh rest replies, and disable!
    let mut done = false;
    for _ in 0..10 {
        let rep = r.step();
        if let Some((_, outcome)) = rep.transition_ended {
            assert_eq!(outcome, Outcome::Completed, "M3: probe loop must confirm rest and disable: {outcome:?}");
            done = true;
            break;
        }
    }
    assert!(done, "M3: deferred stale-bus disable must complete via probe loop within 1 s");
    assert!(
        r.bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
        "M3: must transmit read-only 0xCC status probes while awaiting stale/missing evidence"
    );
    assert!(!r.fx.core.is_torqued);
    assert_eq!(r.fx.core.torque_intent, armd::TorqueIntent::Off);

    // Part B: Drained bus with silent motors -> defers and probes, then expires at 1 s with
    // TORQUE_OFF_WOULD_DROP and 0 CMD_DISABLE frames.
    let mut r_silent = ExecRig::new();
    r_silent.arm_now();
    r_silent.fx.core.safety.trigger_fault_coded(FaultCode::BusLoss, FaultReason::BusLoss);
    r_silent.bus.with(|s| {
        s.follow_commands = false;
        s.rx.clear();
        s.pending.clear();
        s.delayed.clear();
        for m in &mut s.motors {
            m.silent = true;
        }
    });
    r_silent.clock.advance(Duration::from_millis(150));
    r_silent.bus.clear_log();
    r_silent.submit_transition(TransitionOp::TorqueOff);
    let rep_s0 = r_silent.step();
    assert!(matches!(rep_s0.command, Some((_, Ok(_)))), "M3: silent bus must defer first");
    assert!(rep_s0.transition_ended.is_none());

    // Advance through probes until the 1 s lifetime expires (50 Hz = 50 releases = 1.0 s).
    let mut expired = false;
    for _ in 0..60 {
        let rep = r_silent.step();
        if let Some((_, outcome)) = rep.transition_ended {
            assert!(
                matches!(outcome, Outcome::Failed("TORQUE_OFF_WOULD_DROP")),
                "M3: silent bus must expire at 1 s with TORQUE_OFF_WOULD_DROP, got {outcome:?}"
            );
            expired = true;
            break;
        }
    }
    assert!(expired, "M3: silent bus disable must expire at 1 s lifetime");
    assert!(
        r_silent.bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
        "M3: silent bus must still have run 0xCC probes before expiry"
    );
    assert_eq!(
        r_silent.bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
        0,
        "M3: silent bus expiry must emit 0 CMD_DISABLE frames"
    );
    assert!(r_silent.fx.core.is_torqued);
    assert_eq!(r_silent.fx.core.torque_intent, armd::TorqueIntent::On);

    // Part C: Real non-rest pose refuses IMMEDIATELY (no 1 s wait, 0 CMD_DISABLE frames).
    let mut r_raised = ExecRig::new();
    r_raised.arm_now();
    r_raised.bus.with(|s| {
        s.follow_commands = false;
        s.rx.clear();
        s.pending.clear();
        s.motors[1].q = 0.45;
        s.push_all_feedback();
    });
    r_raised.step();
    r_raised.fx.core.safety.trigger_fault_coded(FaultCode::BusLoss, FaultReason::BusLoss);
    r_raised.bus.clear_log();
    r_raised.submit_transition(TransitionOp::TorqueOff);
    let rep_r = r_raised.step();
    assert_eq!(
        rep_r.command.map(|(_, r)| r),
        Some(Err("TORQUE_OFF_WOULD_DROP")),
        "M3: real non-rest pose must still refuse IMMEDIATELY without deferring"
    );
    assert_eq!(
        r_raised.bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
        0
    );
}

/// Round 12 Decision / B5: ALL `DisableRequested` go through the single K=3 rest-pose gate in
/// EVERY safety state (operational `Armed` / `Idle` as well as stopped `EStop` / `Fault`).
/// The ONLY ungated disable is `DisableProtective` (`Thermal` / `ProcessExit`).
#[test]
fn r12_b5_operational_torque_off_enforces_rest_gate_on_both_owners_and_drivers() {
    use armd::driver::{DisableKind, DisableProtectiveReason, TorqueProgress};
    use armd::rt_core::broker::{Outcome, TransitionOp};

    // 1. Operational RT owner at raised pose -> refused with 0 CMD_DISABLE frames.
    let mut rt_raised = ExecRig::new();
    rt_raised.arm_now();
    rt_raised.bus.with(|s| {
        s.follow_commands = false;
        s.rx.clear();
        s.pending.clear();
        s.motors[1].q = 0.45;
        s.push_all_feedback();
    });
    rt_raised.step();
    assert!(rt_raised.fx.core.safety.state().is_operational());
    rt_raised.bus.clear_log();
    rt_raised.submit_transition(TransitionOp::TorqueOff);
    let rep = rt_raised.step();
    assert!(
        matches!(rep.command, Some((_, Err("ARM_NOT_AT_RESTING_POSE" | "TORQUE_OFF_WOULD_DROP")))),
        "B5: operational RT TorqueOff at raised pose must refuse, got {rep:?}"
    );
    assert_eq!(
        rt_raised.bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
        0,
        "B5: operational RT TorqueOff at raised pose must transmit 0 CMD_DISABLE frames"
    );
    assert_eq!(rt_raised.fx.core.torque_intent, armd::TorqueIntent::On);

    // 2. Operational RT owner at rest with < K=3 samples -> defers (0 CMD_DISABLE on submit),
    //    then completes once K=3 rest samples arrive.
    let mut rt_rest = ExecRig::new();
    rt_rest.arm_now();
    assert!(rt_rest.fx.core.safety.state().is_operational());
    rt_rest.bus.clear_log();
    rt_rest.submit_transition(TransitionOp::TorqueOff);
    let rep0 = rt_rest.step();
    assert!(
        matches!(rep0.command, Some((_, Ok(_)))),
        "B5: operational RT TorqueOff at rest with incomplete K=3 must defer, got {rep0:?}"
    );
    assert_eq!(
        rt_rest.bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
        0,
        "B5: operational RT TorqueOff must emit 0 CMD_DISABLE frames before K=3 rest confirmation"
    );
    let mut completed = false;
    for _ in 0..20 {
        let rep = rt_rest.step();
        if let Some((_, Outcome::Completed)) = rep.transition_ended {
            completed = true;
            break;
        }
    }
    assert!(completed, "B5: operational RT TorqueOff at rest must complete after K=3");
    assert_eq!(rt_rest.fx.core.torque_intent, armd::TorqueIntent::Off);
    assert!(!rt_rest.fx.core.is_torqued);

    // 3. Direct driver choke point while safety_stopped == false:
    //    DisableRequested at raised pose -> TorqueOffWouldDrop (0 TX);
    //    DisableProtective at raised pose -> succeeds (ungated).
    let (mut inner_leg, bus_leg, clock_leg) = make_driver_rig();
    enable_torque_admitted(&mut inner_leg).unwrap();
    assert!(inner_leg.safety.state().is_operational());
    bus_leg.with(|s| {
        s.follow_commands = false;
        s.motors[2].q = 0.50;
        s.push_all_feedback();
    });
    clock_leg.advance(Duration::from_millis(20));
    inner_leg.tick(0.02);
    bus_leg.clear_log();
    // Legacy operational disable_torque at raised pose refuses with 0 CMD_DISABLE.
    assert!(inner_leg.disable_torque().is_err());
    assert_eq!(
        bus_leg.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
        0,
        "B5: legacy operational disable_torque at raised pose must send 0 CMD_DISABLE"
    );
    // Direct driver begin_disable_torque(DisableRequested) while operational + raised also refuses (0 TX).
    {
        let mut drv = inner_leg.driver.as_mut().unwrap().write().unwrap();
        let started_at = drv.clock_now();
        let err = drv
            .begin_disable_torque(DisableKind::DisableRequested { started_at })
            .unwrap_err();
        assert!(
            matches!(err, armd::driver::ArmDriverError::TorqueOffWouldDrop),
            "B5: direct operational DisableRequested at raised pose must refuse with TorqueOffWouldDrop, got {err:?}"
        );
        assert_eq!(
            bus_leg.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
            0
        );
        // DisableProtective remains ungated at raised pose.
        let prog = drv
            .begin_disable_torque(DisableKind::DisableProtective {
                reason: DisableProtectiveReason::Thermal,
            })
            .expect("B5: DisableProtective must remain ungated at raised pose");
        assert!(matches!(prog, TorqueProgress::Pending { .. } | TorqueProgress::Done(_)));
        assert!(
            bus_leg.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count() >= 7,
            "B5: DisableProtective must transmit CMD_DISABLE to all motors even at raised pose"
        );
    }
}

/// Round 12 B1: Feetech (legacy) disable waiting for K=3 must NOT hold the driver mutex while
/// collecting evidence or sleeping, and must NOT starve measured-position holds between releases.
#[test]
fn r12_b1_feetech_legacy_pending_disable_continues_holds_without_starvation() {
    use armd::driver::{ArmDriver, FeetechArmDriver};
    use armd::protocol::feetech;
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

    let clock = MockClock::new();
    let serial = Arc::new(std::sync::Mutex::new(
        MockTransport::new().with_clock(clock.clone()),
    ));
    let servo_ids = vec![1u8, 2, 3, 4, 5, 6];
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
    drv.read_joint_states().unwrap(); // only 1 sample so far (K < 3)

    // Legacy owner (`rt_executor_owned == false`, as Feetech always runs on legacy).
    let mut inner = SupervisorInner::new(feetech_6dof_config()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    assert!(!inner.rt_executor_owned);
    inner.apply_stop_policy(StopPolicy::EStopLatch);

    // Trigger disable while K=3 is still incomplete: MUST return immediately without sleeping
    // or advancing the mock clock, leaving `disable_pending == true`, `torque_intent == On`,
    // and 0 `TORQUE_ENABLE = 0` writes.
    let _ = serial.lock().unwrap().take_tx();
    let t_before = clock.now();
    let st = inner
        .disable_torque()
        .expect("B1: legacy Feetech disable awaiting K=3 must defer cleanly");
    assert_eq!(st, SafetyState::EStop);
    assert_eq!(
        clock.now(),
        t_before,
        "B1: legacy Feetech disable_torque must NOT sleep while awaiting K=3"
    );
    assert!(inner.disable_pending, "B1: disable must remain pending until K=3 completes");
    assert_eq!(inner.torque_intent, TorqueIntent::On);
    assert_eq!(
        spec_count_feetech_torque_off_writes(&serial.lock().unwrap().take_tx()),
        0,
        "B1: zero TORQUE_ENABLE=0 writes before K=3"
    );

    // Driver mutex MUST be free immediately after `disable_torque()` returned.
    assert!(
        inner.driver.as_ref().unwrap().try_read().is_some(),
        "B1: driver mutex must be released immediately after begin_disable_torque"
    );

    // Release 1 (+20 ms, sample 1 of 3 after gate installed): disable stays pending AND holds ARE transmitted!
    let _ = serial.lock().unwrap().take_tx();
    clock.advance(Duration::from_millis(20));
    inner.tick(0.02);
    let tx_r1 = serial.lock().unwrap().take_tx();
    assert!(
        !parse_feetech_sync_write_goal_steps(&tx_r1).is_empty(),
        "B1: legacy Feetech holds MUST continue on pending release 1 (not starved)"
    );
    assert_eq!(
        spec_count_feetech_torque_off_writes(&tx_r1),
        0,
        "B1: zero disable writes while K=1 < 3"
    );
    assert!(inner.disable_pending);
    assert_eq!(inner.torque_intent, TorqueIntent::On);

    // Release 2 (+20 ms, sample 2 of 3): disable STILL pending AND holds CONTINUE!
    clock.advance(Duration::from_millis(20));
    inner.tick(0.02);
    let tx_r2 = serial.lock().unwrap().take_tx();
    assert!(
        !parse_feetech_sync_write_goal_steps(&tx_r2).is_empty(),
        "B1: legacy Feetech holds MUST continue on pending release 2 (not starved)"
    );
    assert_eq!(
        spec_count_feetech_torque_off_writes(&tx_r2),
        0,
        "B1: zero disable writes while K=2 < 3"
    );
    assert!(inner.disable_pending);
    assert_eq!(inner.torque_intent, TorqueIntent::On);

    // Release 3 (+20 ms, sample 3 of 3 spanning 40 ms >= 20 ms): K=3 confirmed -> TORQUE_ENABLE=0 written!
    clock.advance(Duration::from_millis(20));
    inner.tick(0.02);
    let tx_r3 = serial.lock().unwrap().take_tx();
    assert_eq!(
        spec_count_feetech_torque_off_writes(&tx_r3),
        6,
        "B1: all 6 Feetech servos must receive TORQUE_ENABLE=0 once K=3 confirms"
    );
    assert!(!inner.disable_pending);
    assert_eq!(inner.torque_intent, TorqueIntent::Off);
    assert!(!inner.is_torqued);

    // Release 4 (+20 ms): holds MUST stop after accepted disable.
    clock.advance(Duration::from_millis(20));
    inner.tick(0.02);
    let tx_r4 = serial.lock().unwrap().take_tx();
    assert!(
        parse_feetech_sync_write_goal_steps(&tx_r4).is_empty(),
        "B1: Feetech holds must stop after accepted disable"
    );
}

/// R12 B2: `MitOwner::Lost` must NEVER mask out held joints:
/// 1. When J4 (configured as MIT) has verified `PosVel` mode, it falls back to `0x104`
///    `PosVel` hold at its captured position (0 `0x004` MIT frames).
/// 2. When J4 is still in `Mit` mode (no verified non-MIT hold mode), it stays unheld ONLY
///    under L2's 200 ms `RID_CTRL_MODE` readback bound and latches a non-recoverable
///    `HardwareFault` at 200 ms while all other joints stay held.
/// 3. If J4 reports `PosVel` (`CTRL_MODE = 2`) on L2's `RID_CTRL_MODE` readback before 200 ms,
///    it immediately resumes verified `0x104` `PosVel` holds at its preserved captured target
///    without faulting.
#[test]
fn r12_b2_mit_lost_falls_back_to_verified_posvel_hold_or_faults_under_l2_bound() {
    use armd::driver::{JointHoldStatus, JointMode, JointTarget};
    use armd::mit::MitOwner;

    let make_rig = |j4_in_mit_mode: bool| {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        let mut jt = armd::tracking::JointTrackingConfig::rebot_dm();
        jt.enabled = false;
        jt.joints[3].strategy = armd::tracking::TrackingStrategy::Mit;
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
        if j4_in_mit_mode {
            // Switch J4 into MIT mode with verified mode evidence.
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let modes = [
                JointMode::Position,
                JointMode::Position,
                JointMode::Position,
                JointMode::Mit,
                JointMode::Position,
                JointMode::Position,
                JointMode::Position,
            ];
            let targets: Vec<JointTarget> = hold_pose
                .iter()
                .map(|&p| JointTarget {
                    position: p,
                    velocity: Some(0.0),
                    kp: Some(10.0),
                    kd: Some(0.5),
                    torque: Some(0.0),
                })
                .collect();
            drv.joint_mode_mut().set_joint_modes(&modes, &targets).unwrap();
        }
        // Capture initial stopped hold targets before MIT loss so J4 has a captured target.
        inner.apply_stop_policy(StopPolicy::EStopLatch);
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
        (inner, bus, clock, hold_pose)
    };

    // Case 1: J4 verified in `PosVel` + `MitOwner::Lost` -> falls back directly to `0x104`.
    {
        let (mut inner, bus, clock, hold_pose) = make_rig(false);
        inner.mit.owner = MitOwner::Lost;
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        let tx = bus.tx_log();
        assert!(tx.iter().all(|f| f.id != 0x004), "Case 1: zero MIT frames on J4: {tx:?}");
        let j4_frame = tx
            .iter()
            .find(|f| f.id == 0x104)
            .expect("Case 1: J4 must hold in verified PosVel (0x104) under MitOwner::Lost");
        assert!((decode_damiao_pos_vel_pos(j4_frame) - hold_pose[3]).abs() < 2e-3);
        assert_eq!(inner.joint_hold_status()[3], JointHoldStatus::Held);
    }

    // Case 2: J4 still in `Mit` mode + `MitOwner::Lost` -> unheld under L2 200 ms bound -> HardwareFault.
    {
        let (mut inner, bus, clock, hold_pose) = make_rig(true);
        inner.mit.owner = MitOwner::Lost;
        // Tick 1 under MIT loss: J4 stays unheld (0x004 & 0x104 absent), L2 probes RID_CTRL_MODE.
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        let tx1 = bus.tx_log();
        assert!(
            tx1.iter().all(|f| f.id != 0x004 && f.id != 0x104),
            "Case 2: J4 in Mit mode under MitOwner::Lost must stay unheld until non-MIT mode verified: {tx1:?}"
        );
        assert!(
            tx1.iter().any(|f| f.id == 0x7FF && f.data[..4] == [4, 0, 0x33, 10]),
            "Case 2: L2 must probe RID_CTRL_MODE for unverified J4: {tx1:?}"
        );
        assert_eq!(inner.joint_hold_status()[3], JointHoldStatus::UnheldNoVerifiedMode);
        assert!(
            !inner.safety.has_latched_fault_code(FaultCode::HardwareFault),
            "Case 2: L2 must not fault before 200 ms bound"
        );
        // Advance past 200 ms with J4 still reporting CTRL_MODE=1 (Mit): L2 latches non-recoverable HardwareFault.
        for _ in 0..10 {
            clock.advance(Duration::from_millis(25));
            bus.with(|s| s.push_all_feedback());
            bus.clear_log();
            inner.tick(0.02);
            let tx = bus.tx_log();
            assert!(tx.iter().all(|f| f.id != 0x004 && f.id != 0x104));
            for j in [0usize, 1, 2, 4, 5, 6] {
                let id = 0x101u32 + j as u32;
                let f = tx.iter().find(|f| f.id == id).expect("other joints remain held");
                assert!((decode_damiao_pos_vel_pos(f) - hold_pose[j]).abs() < 2e-3);
            }
        }
        assert!(
            inner.safety.has_latched_fault_code(FaultCode::HardwareFault),
            "Case 2: L2 must raise HardwareFault at 200 ms when J4 has no verified non-MIT hold mode"
        );
        let fault = inner.safety.fault().expect("fault latched");
        assert!(!fault.recoverable, "Case 2: L2 unverified-mode fault must be non-recoverable");
    }

    // Case 3: J4 in `Mit` mode + `MitOwner::Lost`, then J4 reports `CTRL_MODE=2 (PosVel)` before 200 ms ->
    // falls back immediately to verified `0x104` hold at its preserved captured target without L2 fault!
    {
        let (mut inner, bus, clock, hold_pose) = make_rig(true);
        inner.mit.owner = MitOwner::Lost;
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
        assert_eq!(inner.joint_hold_status()[3], JointHoldStatus::UnheldNoVerifiedMode);

        // Motor switches to PosVel (CTRL_MODE=2); next L2 RID_CTRL_MODE readback verifies it.
        bus.with(|s| {
            s.motors[3].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL);
            s.push_all_feedback();
        });
        clock.advance(Duration::from_millis(20));
        inner.tick(0.02); // sends RID_CTRL_MODE readback & queues reply (or receives it next tick)
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);

        let tx = bus.tx_log();
        assert!(tx.iter().all(|f| f.id != 0x004), "Case 3: zero MIT frames on J4: {tx:?}");
        let j4_frame = tx
            .iter()
            .find(|f| f.id == 0x104)
            .expect("Case 3: once PosVel is verified via L2 readback, J4 must resume 0x104 hold");
        assert!(
            (decode_damiao_pos_vel_pos(j4_frame) - hold_pose[3]).abs() < 2e-3,
            "Case 3: J4 must hold its preserved captured target {}",
            hold_pose[3]
        );
        assert_eq!(inner.joint_hold_status()[3], JointHoldStatus::Held);
        assert!(
            !inner.safety.has_latched_fault_code(FaultCode::HardwareFault),
            "Case 3: no L2 fault when PosVel verifies within 200 ms"
        );
    }
}

/// R12 B3: Partial disable dispatch (expiry right after J1):
/// 1. Once J1 receives `CMD_DISABLE` for an accepted request and the 1 s lifetime expires before
///    J2, the disable is committed immediately: `torque_intent == TorqueIntent::Off`, per-motor
///    dispatch progress (`disable_dispatched_mask == 0b0000001`) is recorded, and NO hold frame
///    is ever sent to J1 (neither through supervisor ticks nor direct `write_measured_hold_masked`).
/// 2. Subsequent releases retry the remaining undispatched motors (J2..J7) to completion on BOTH
///    RT executor (`service_background_disable`) and legacy (`service_legacy_pending_disable`)
///    owners without ever reverting `torque_intent` to `On`.
#[test]
fn r12_b3_partial_disable_commits_intent_off_retries_remaining_and_skips_holds_on_disabled_motors() {
    use armd::driver::{JointHoldStatus, JointTarget};
    use armd::transport::CanFrame;
    use armd::TorqueIntent;
    use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};

    // Part 1: RT executor owner — mid-batch expiry right after J1.
    {
        let mut r = ExecRig::new();
        r.arm_now();
        r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
        for _ in 0..4 {
            r.bus.with(|s| {
                s.rx.clear();
                s.push_all_feedback();
            });
            r.step();
        }
        let tripped = Arc::new(AtomicBool::new(false));
        let tripped_cb = tripped.clone();
        let clock_cb = r.clock.clone();
        r.bus.with(|s| {
            // Advance clock past the 1 s request lifetime immediately when J1 transmits CMD_DISABLE.
            // `on_disable` fires right before J1's reply is processed; use `on_disable_state` to
            // advance AFTER J1's transmit succeeded (wait: `on_disable` fires during J1's `transmit`
            // AFTER `send()` already passed J1's pre-TX 1 s check, so J1 succeeds and J2 hits expiry!).
            s.on_disable = Some(Arc::new(move || {
                if !tripped_cb.swap(true, AtomicOrdering::SeqCst) {
                    clock_cb.advance(Duration::from_millis(1_050));
                }
            }));
        });
        r.bus.clear_log();
        r.submit_transition(TransitionOp::TorqueOff);
        let step1 = r.step();
        assert!(
            matches!(step1.transition_ended, Some((_, Outcome::Failed(_)))),
            "R12 B3 (RT): mid-batch expiry after J1 must report transition failure on initial pass: {step1:?}"
        );
        assert!(tripped.load(AtomicOrdering::SeqCst), "expiry hook must have fired after J1");
        assert_eq!(
            r.fx.core.torque_intent,
            TorqueIntent::Off,
            "R12 B3 (RT): partial dispatch after J1 must commit torque_intent=Off"
        );
        assert!(
            r.fx.core.disable_pending,
            "R12 B3 (RT): disable_pending must stay true to retry remaining motors"
        );
        {
            let drv = r.fx.core.driver.as_ref().unwrap().read().unwrap();
            assert!(drv.disable_frames_dispatched());
            assert_eq!(
                drv.disable_dispatched_mask(),
                0b0000_0001,
                "R12 B3 (RT): only J1 (bit 0) should be recorded dispatched after expiry"
            );
        }
        let tx_initial = r.bus.tx_log();
        assert!(tx_initial.iter().any(|f| f.id == 1 && f.data == damiao::CMD_DISABLE));
        assert!(
            (2u32..=7).all(|id| !tx_initial.iter().any(|f| f.id == id && f.data == damiao::CMD_DISABLE)),
            "R12 B3 (RT): J2..J7 must NOT have been dispatched after 1s expiry: {tx_initial:?}"
        );
        // Direct driver hold call must skip already-disabled J1.
        {
            r.bus.clear_log();
            let mut drv = r.fx.core.driver.as_mut().unwrap().write().unwrap();
            let targets = vec![
                JointTarget {
                    position: 0.0,
                    velocity: Some(0.0),
                    kp: None,
                    kd: None,
                    torque: Some(0.0),
                };
                7
            ];
            let report = drv.write_measured_hold_masked(0b111_1111, &targets).unwrap();
            assert_eq!(report.joint_status[0], JointHoldStatus::SkippedOff);
            assert!(r.bus.tx_log().iter().all(|f| f.id != 0x101 && f.id != 0x001));
        }
        // Subsequent RT releases retry J2..J7 to completion with zero holds on J1.
        let mut all_retry_tx: Vec<CanFrame> = Vec::new();
        for _ in 0..16 {
            r.bus.with(|s| {
                s.rx.clear();
                s.push_all_feedback();
            });
            r.bus.clear_log();
            r.step();
            let step_tx = r.bus.tx_log();
            assert!(
                step_tx.iter().all(|f| f.id != 0x101),
                "R12 B3 (RT): zero hold frames allowed on already-disabled J1 during retry: {step_tx:?}"
            );
            all_retry_tx.extend(step_tx);
            assert_eq!(r.fx.core.torque_intent, TorqueIntent::Off);
            if !r.fx.core.disable_pending && !r.fx.core.is_torqued {
                break;
            }
        }
        assert!(
            !r.fx.core.disable_pending && !r.fx.core.is_torqued,
            "R12 B3 (RT): remaining motors J2..J7 must complete disable through retry path"
        );
        for id in 2u32..=7 {
            assert!(
                all_retry_tx.iter().any(|f| f.id == id && f.data == damiao::CMD_DISABLE),
                "R12 B3 (RT): remaining motor J{id} must receive CMD_DISABLE on retry: {all_retry_tx:?}"
            );
        }
        let drv = r.fx.core.driver.as_ref().unwrap().read().unwrap();
        assert_eq!(drv.disable_dispatched_mask(), 0);
    }

    // Part 2: Legacy owner — mid-batch expiry right after J1.
    {
        let (mut inner, bus, clock) = make_driver_rig();
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for m in s.motors.iter_mut() {
                m.q = 0.0;
            }
        });
        enable_torque_admitted(&mut inner).unwrap();
        inner.apply_stop_policy(StopPolicy::EStopLatch);
        for _ in 0..4 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| {
                s.rx.clear();
                s.push_all_feedback();
            });
            inner.tick(0.02);
        }
        let tripped = Arc::new(AtomicBool::new(false));
        let tripped_cb = tripped.clone();
        let clock_cb = clock.clone();
        bus.with(|s| {
            s.on_disable = Some(Arc::new(move || {
                if !tripped_cb.swap(true, AtomicOrdering::SeqCst) {
                    clock_cb.advance(Duration::from_millis(1_050));
                }
            }));
        });
        bus.clear_log();
        let res = inner.disable_torque();
        assert!(
            res.is_err(),
            "R12 B3 (legacy): mid-batch expiry after J1 must report error on initial pass"
        );
        assert!(tripped.load(AtomicOrdering::SeqCst));
        assert_eq!(inner.torque_intent, TorqueIntent::Off);
        assert!(inner.disable_pending);
        {
            let drv = inner.driver.as_ref().unwrap().read().unwrap();
            assert!(drv.disable_frames_dispatched());
            assert_eq!(drv.disable_dispatched_mask(), 0b0000_0001);
        }
        let mut all_retry_tx: Vec<CanFrame> = Vec::new();
        for _ in 0..16 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| {
                s.rx.clear();
                s.push_all_feedback();
            });
            bus.clear_log();
            inner.tick(0.02);
            let step_tx = bus.tx_log();
            assert!(
                step_tx.iter().all(|f| f.id != 0x101),
                "R12 B3 (legacy): zero hold frames allowed on already-disabled J1 during retry: {step_tx:?}"
            );
            all_retry_tx.extend(step_tx);
            assert_eq!(inner.torque_intent, TorqueIntent::Off);
            if !inner.disable_pending && !inner.is_torqued {
                break;
            }
        }
        assert!(
            !inner.disable_pending && !inner.is_torqued,
            "R12 B3 (legacy): remaining motors J2..J7 must complete disable through retry path"
        );
        for id in 2u32..=7 {
            assert!(
                all_retry_tx.iter().any(|f| f.id == id && f.data == damiao::CMD_DISABLE),
                "R12 B3 (legacy): remaining motor J{id} must receive CMD_DISABLE on retry: {all_retry_tx:?}"
            );
        }
        let drv = inner.driver.as_ref().unwrap().read().unwrap();
        assert_eq!(drv.disable_dispatched_mask(), 0);
    }
}
