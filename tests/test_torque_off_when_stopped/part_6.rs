
/// Rule T2: A thermal trip must not discard a pending `Disable`.
/// Verifies:
/// 1. Broker submits `TransitionOp::TorqueOff` (in-flight `TorqueTransition::Disable`); `< 250 ms`
///    later, over-temperature arrives on Step 2 (even while the arm drifts to a raised pose where
///    `DisableRequested` retries would refuse): `ThermalTrip` latches, the 250 ms rate limit is
///    bypassed, `DisableProtective` transmits immediately, `TorqueTransition::Disable` completes,
///    and the broker receives `Reply::Terminal` **EXACTLY ONCE** (never dropped / never duplicated).
/// 2. Thermal trip during a pending broker `Disable` when protective transmit fails with a bus
///    error delivers **EXACTLY ONE** `Reply::Terminal` (`Outcome::Failed`) to the broker while
///    keeping `disable_pending` + `DisableProtective` armed for background recovery once the bus
///    recovers.
#[test]
fn t2_thermal_trip_upgrades_pending_disable_with_single_broker_terminal() {
    use armd::rt_core::broker::{Outcome, Reply};
    use armd::rt_core::ops::VirtualClock;

    // 1. In-flight broker `TransitionOp::TorqueOff` interrupted < 250 ms later by over-temperature
    //    at a raised pose: MUST NOT discard the pending Disable, MUST bypass the 250 ms throttle
    //    to transmit `DisableProtective`, MUST confirm disable, and MUST deliver exactly 1 terminal.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        let rest = ArmConfig::rebot_dm().resting_positions().to_vec();
        bus.with(|s| {
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.enabled = true;
                m.temperature_c = 35;
            }
            s.push_all_feedback();
        });
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 600_000,
            max_temperature: 70.0,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.rt_executor_owned = true;
        // Arm normally first.
        inner.tick(0.02);
        assert!(enable_torque_admitted(&mut inner).is_ok());
        assert!(inner.is_torqued);

        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
            inner,
            BootId(201),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(clock.clone()),
        );
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        let req_id = broker
            .submit(
                ClientId(1),
                1,
                auth,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert!(fx.core.torque_transition_pending(), "T2: Disable must be in flight");
        assert!(fx.transition().is_some(), "T2: ReleaseEngine must hold installed Disable");

        // Advance 1 step so `AwaitRestGate` is still collecting K=3 (pending); J2 hits 94 °C
        // (> 70 °C) while `Disable` is pending, upgrading the pending broker transition to
        // `DisableProtective { Thermal }`. Then the arm drifts to a raised pose (`0.50 rad`),
        // proving `DisableProtective` completes at a raised pose and delivers exactly 1 terminal.
        bus.clear_log();
        bus.with(|s| {
            s.motors[1].temperature_c = 94;
            s.push_all_feedback();
        });
        let _ = fx.step();
        bus.with(|s| {
            for m in &mut s.motors {
                m.q = 0.50; // raised pose (rest-pose gate would refuse DisableRequested)
                m.drop_torque_frames = 0;
            }
            s.push_all_feedback();
        });

        let mut terminals = Vec::new();
        broker.poll(|_, r| {
            if let Reply::Terminal { request, outcome, .. } = r {
                terminals.push((request, outcome));
            }
            true
        });
        for _ in 0..8 {
            let _ = fx.step();
            broker.poll(|_, r| {
                if let Reply::Terminal { request, outcome, .. } = r {
                    terminals.push((request, outcome));
                }
                true
            });
        }
        assert!(
            fx.core.safety.has_latched_fault_kind(armd::safety::FaultKind::ThermalTrip),
            "T2: over-temperature during pending Disable must latch ThermalTrip"
        );
        assert!(
            spec_count_damiao_disables(&bus) >= 7,
            "T2: thermal upgrade must bypass 250 ms throttle and transmit DisableProtective at raised pose"
        );
        assert!(!fx.core.is_torqued, "T2: DisableProtective must confirm torque off");
        assert!(!fx.core.disable_pending, "T2: disable_pending must clear after confirmation");
        assert!(fx.transition().is_none(), "T2: ReleaseEngine must not retain orphaned transition");
        assert_eq!(
            terminals,
            vec![(req_id, Outcome::Completed)],
            "T2: broker request for pending Disable must receive terminal EXACTLY ONCE"
        );
    }

    // 2. Thermal trip during a pending broker `Disable` while CAN TX returns errors:
    //    broker receives EXACTLY ONE terminal (`Outcome::Failed`), `ThermalTrip` latches, and
    //    `disable_pending` + `DisableProtective` remain armed so disable confirms once TX recovers.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        let rest = ArmConfig::rebot_dm().resting_positions().to_vec();
        bus.with(|s| {
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.enabled = true;
                m.temperature_c = 35;
            }
            s.push_all_feedback();
        });
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 600_000,
            max_temperature: 70.0,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.rt_executor_owned = true;
        inner.tick(0.02);
        assert!(enable_torque_admitted(&mut inner).is_ok());

        bus.with(|s| {
            for m in &mut s.motors {
                m.drop_torque_frames = 10;
            }
        });

        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
            inner,
            BootId(202),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(clock.clone()),
        );
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        let req_id = broker
            .submit(
                ClientId(1),
                2,
                auth,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert!(fx.core.torque_transition_pending());

        // Inject bus TX error + over-temperature on Step 2.
        bus.with(|s| {
            s.tx_error = true;
            s.motors[0].temperature_c = 95;
            s.push_all_feedback();
        });
        let mut terminals = Vec::new();
        for _ in 0..3 {
            let _ = fx.step();
            broker.poll(|_, r| {
                if let Reply::Terminal { request, outcome, .. } = r {
                    terminals.push((request, outcome));
                }
                true
            });
        }
        assert!(fx.core.safety.has_latched_fault_kind(armd::safety::FaultKind::ThermalTrip));
        assert!(fx.core.disable_pending, "T2: protective disable must stay pending after TX error");
        assert_eq!(
            terminals.len(),
            1,
            "T2: broker must receive EXACTLY ONE terminal on thermal TX error, got {terminals:?}"
        );
        assert_eq!(terminals[0].0, req_id);
        assert!(matches!(terminals[0].1, Outcome::Failed(_)));

        // Restore CAN bus and advance past the 250 ms background retry cadence (wall-clock retry
        // check on `last_disable_attempt`): clear `last_disable_attempt` to trigger background retry
        // deterministically without sleeping, then step past the 20 ms settle window.
        bus.clear_log();
        bus.with(|s| {
            s.tx_error = false;
            for m in &mut s.motors {
                m.drop_torque_frames = 0;
                m.q = 0.50; // raised pose
            }
        });
        fx.core.last_disable_attempt = None;
        for _ in 0..9 {
            let _ = fx.step();
            broker.poll(|_, r| {
                if let Reply::Terminal { request, outcome, .. } = r {
                    terminals.push((request, outcome));
                }
                true
            });
        }
        assert!(
            spec_count_damiao_disables(&bus) >= 7,
            "T2: background thermal DisableProtective retry must transmit at raised pose"
        );
        assert!(!fx.core.is_torqued && !fx.core.disable_pending, "T2: background protective disable must confirm");
        assert_eq!(
            terminals.len(),
            1,
            "T2: background thermal completion must NEVER emit a second broker terminal"
        );
    }
}

/// R10 Test 1: Holds are the default — after stop, fault, E-stop, or FailedHold, every joint
/// continues receiving measured-position hold frames on every tick even when motor feedback
/// claims every motor is off (`state=0` / `EnableState::Disabled`). Reported enable state is
/// telemetry only and never stops holds or makes `shutdown_ready()` true.
#[test]
fn r10_holds_continue_after_stop_and_fault_when_feedback_claims_all_motors_off() {
    use armd::driver::{FeetechArmDriver, JointHoldStatus};
    use armd::transport::MockTransport;
    use armd::TorqueIntent;

    let pose = [0.20_f32, 0.35, -0.25, 0.15, -0.10, 0.12, 0.0];

    // Part A: Damiao legacy owner — Fault + E-stop with all 7 motors reporting state=0 (Disabled telemetry).
    {
        let (mut inner, bus, clock) = make_driver_rig();
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = pose[i];
                m.enabled = false;
            }
            s.push_all_feedback();
        });
        inner.tick(0.02);
        enable_torque_admitted(&mut inner).unwrap();
        assert_eq!(inner.torque_intent, TorqueIntent::On);

        // Fault the supervisor and force EVERY motor's telemetry to claim state=0 (Disabled).
        inner.safety.latch(
            armd::safety::FaultKind::WatchdogTimeout,
            armd::safety::FaultDetail::WatchdogTimeout,
        );
        bus.with(|s| {
            for m in &mut s.motors {
                m.enabled = false;
            }
        });

        for tick_idx in 0..5 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            bus.clear_log();
            inner.tick(0.02);

            let obs = inner.current_observation();
            assert_eq!(
                obs.enable_state,
                EnableState::Disabled,
                "telemetry must honestly report motor state=0 on tick {tick_idx}"
            );
            assert_eq!(inner.torque_intent, TorqueIntent::On);
            assert!(inner.is_torqued, "holds must stay active despite state=0 telemetry");
            assert!(
                !inner.shutdown_ready(),
                "shutdown_ready must remain false until an explicit disable is accepted"
            );
            let hold_ids: Vec<u32> = bus
                .tx_log()
                .iter()
                .filter(|f| (0x101..=0x107).contains(&f.id))
                .map(|f| f.id)
                .collect();
            assert_eq!(
                hold_ids.len(),
                7,
                "tick {tick_idx}: EVERY joint must receive a hold frame even with state=0 telemetry, got {hold_ids:?}"
            );
            assert_eq!(inner.joint_hold_status(), &[JointHoldStatus::Held; 7]);
        }

        // Clearing the recoverable fault keeps torque_intent=On and holds active (never drops torque).
        inner.clear_fault().unwrap();
        assert_eq!(inner.torque_intent, TorqueIntent::On);
        assert!(inner.is_torqued);
        assert!(!inner.shutdown_ready());
    }

    // Part B: Damiao RT executor owner — E-stop with all 7 motors reporting state=0 keeps holding every tick.
    {
        let mut r = ExecRig::new();
        r.bus.with(|s| {
            s.follow_commands = false;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = pose[i];
            }
            s.push_all_feedback();
        });
        r.arm_now();
        r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
        r.bus.with(|s| {
            for m in &mut s.motors {
                m.enabled = false;
            }
        });
        for tick_idx in 0..4 {
            r.bus.clear_log();
            r.step_with_feedback();
            let obs = r.fx.core.current_observation();
            assert_eq!(obs.enable_state, EnableState::Disabled);
            assert_eq!(r.fx.core.torque_intent, TorqueIntent::On);
            assert!(r.fx.core.is_torqued);
            let hold_ids: Vec<u32> = r
                .bus
                .tx_log()
                .iter()
                .filter(|f| (0x101..=0x107).contains(&f.id))
                .map(|f| f.id)
                .collect();
            assert_eq!(
                hold_ids.len(),
                7,
                "RT tick {tick_idx}: EVERY joint must receive a hold frame despite state=0 telemetry"
            );
        }
    }

    // Part C: Feetech — after fault with all 6 servos reporting REG_TORQUE_ENABLE=0, holds continue for ALL 6 servos.
    {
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
        let servo_ids: Vec<u8> = (1..=6).collect();
        let raised_steps: [u16; 6] = [2250, 2400, 1900, 2150, 2000, 2100];
        let serial = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let req1 = armd::protocol::feetech::build_sync_read(
            &servo_ids[..3],
            armd::protocol::feetech::REG_PRESENT_POSITION_L,
            8,
        )
        .unwrap();
        let req2 = armd::protocol::feetech::build_sync_read(
            &servo_ids[3..],
            armd::protocol::feetech::REG_PRESENT_POSITION_L,
            8,
        )
        .unwrap();
        {
            let mut ser = serial.lock().unwrap();
            ser.stage_reply(&req1, &feetech_feedback_bytes(&servo_ids[..3], &raised_steps[..3]));
            ser.stage_reply(&req2, &feetech_feedback_bytes(&servo_ids[3..], &raised_steps[3..]));
            for id in 1..=6u8 {
                let r_en = armd::protocol::feetech::build_read(
                    id,
                    armd::protocol::feetech::REG_TORQUE_ENABLE,
                    1,
                );
                ser.stage_reply(&r_en, &feetech_reg_u8_resp(id, 1));
            }
        }
        let mut drv = FeetechArmDriver::new(SharedSerial(Arc::clone(&serial)), servo_ids.clone())
            .with_calibrated(true)
            .with_tx_echo(Some(false))
            .with_gripper_index(Some(5));
        drv.read_joint_states().unwrap();

        let mut inner = SupervisorInner::new(feetech_6dof_config()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        enable_torque_admitted(&mut inner).unwrap();
        assert!(inner.is_torqued);

        // Now flip Feetech REG_TORQUE_ENABLE telemetry to 0 (Disabled) while raised and E-stop.
        {
            let mut ser = serial.lock().unwrap();
            ser.clear();
            ser.clear_write_responses();
            ser.stage_reply(&req1, &feetech_feedback_bytes(&servo_ids[..3], &raised_steps[..3]));
            ser.stage_reply(&req2, &feetech_feedback_bytes(&servo_ids[3..], &raised_steps[3..]));
            for id in 1..=6u8 {
                let r_en = armd::protocol::feetech::build_read(
                    id,
                    armd::protocol::feetech::REG_TORQUE_ENABLE,
                    1,
                );
                ser.stage_reply(&r_en, &feetech_reg_u8_resp(id, 0));
            }
        }
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            assert_eq!(drv.refresh_enable_state().unwrap(), EnableState::Disabled);
        }
        inner.apply_stop_policy(StopPolicy::EStopLatch);
        let _ = serial.lock().unwrap().take_tx();

        clock.advance(Duration::from_millis(20));
        inner.tick(0.02);
        let tx = serial.lock().unwrap().take_tx();
        let sync_writes = parse_feetech_sync_write_goal_steps(&tx);
        assert_eq!(sync_writes.len(), 1, "Feetech must emit measured hold SYNC_WRITE despite Disabled telemetry");
        assert_eq!(
            sync_writes[0].iter().map(|&(id, _)| id).collect::<Vec<_>>(),
            vec![1, 2, 3, 4, 5, 6],
            "ALL 6 Feetech servos must be held despite Disabled telemetry"
        );
        assert_eq!(inner.torque_intent, TorqueIntent::On);
        assert!(inner.is_torqued);
    }
}

/// R10 Test 2: Disable at rest is accepted, transmits bounded repeats (`DAMIAO_DISABLE_REPEATS`),
/// records `torque_intent = Off`, and stops holds; disable at a raised pose is refused with
/// `TORQUE_OFF_WOULD_DROP` (`0` disable frames) and holds continue.
#[test]
fn r10_disable_at_rest_accepted_stops_holds_while_raised_refused_and_holds_continue() {
    use armd::driver::DAMIAO_DISABLE_REPEATS;
    use armd::TorqueIntent;

    // Part A: Legacy owner (raised refused + holds continue; rest accepted + bounded repeats + holds stop).
    {
        let (mut inner, bus, clock) = make_driver_rig();
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = if i == 1 { 0.45 } else { 0.0 };
            }
            s.push_all_feedback();
        });
        inner.tick(0.02);
        enable_torque_admitted(&mut inner).unwrap();
        inner.apply_stop_policy(StopPolicy::EStopLatch);

        for _ in 0..3 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
        }

        // Raised pose: disable refused with TorqueOffWouldDrop, 0 disables, holds continue.
        bus.clear_log();
        let err = inner.disable_torque().unwrap_err();
        assert!(matches!(err, SafetyError::TorqueOffWouldDrop { .. }), "expected TorqueOffWouldDrop, got {err:?}");
        assert_eq!(spec_count_damiao_disables(&bus), 0);
        assert_eq!(inner.torque_intent, TorqueIntent::On);
        assert!(inner.is_torqued);

        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        assert_eq!(
            bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
            7,
            "holds must continue after refused raised disable"
        );

        // Move to rest pose and collect K=3 releases spanning >= 20 ms.
        bus.with(|s| {
            for m in &mut s.motors {
                m.q = 0.0;
            }
        });
        for _ in 0..3 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
        }
        // Even if motors never reply to CMD_DISABLE, bounded repeats finish and stop holds by decision!
        bus.with(|s| {
            s.immediate_replies = false;
            for m in &mut s.motors {
                m.drop_torque_frames = 20;
            }
        });
        bus.clear_log();
        let st = inner.disable_torque().expect("disable at rest must succeed");
        assert!(matches!(st, SafetyState::EStop));
        assert_eq!(
            spec_count_damiao_disables(&bus),
            7 * usize::from(DAMIAO_DISABLE_REPEATS),
            "accepted disable must transmit bounded DAMIAO_DISABLE_REPEATS per motor"
        );
        assert_eq!(inner.torque_intent, TorqueIntent::Off);
        assert!(!inner.is_torqued);
        assert!(inner.shutdown_ready());

        // Subsequent ticks emit ZERO hold frames!
        for _ in 0..3 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| s.push_all_feedback());
            bus.clear_log();
            inner.tick(0.02);
            assert_eq!(
                bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
                0,
                "accepted disable must stop all hold frames on subsequent ticks"
            );
        }
    }

    // Part B: RT executor owner (raised refused + holds continue; rest accepted + holds stop; re-enable -> On).
    {
        let mut r = ExecRig::new();
        r.bus.with(|s| {
            s.follow_commands = false;
            s.motors[1].q = 0.45;
            s.push_all_feedback();
        });
        r.arm_now();
        r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
        for _ in 0..3 {
            r.step_with_feedback();
        }
        r.bus.clear_log();
        r.submit_transition(TransitionOp::TorqueOff);
        let first = r.step();
        let err = first.command.expect("command reply").1.unwrap_err();
        assert_eq!(err, "TORQUE_OFF_WOULD_DROP");
        assert_eq!(spec_count_damiao_disables(&r.bus), 0);
        assert_eq!(r.fx.core.torque_intent, TorqueIntent::On);
        assert!(r.fx.core.is_torqued);
        r.bus.clear_log();
        r.step_with_feedback();
        assert_eq!(
            r.bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
            7,
            "RT holds must continue after refused raised disable"
        );

        // Move to rest pose -> K=3 releases -> TorqueOff accepted -> holds stop!
        r.bus.with(|s| {
            for m in &mut s.motors {
                m.q = 0.0;
            }
        });
        for _ in 0..3 {
            r.step_with_feedback();
        }
        r.bus.clear_log();
        r.submit_transition(TransitionOp::TorqueOff);
        let mut outcome = r.step().transition_ended.map(|(_, o)| o);
        for _ in 0..10 {
            if outcome.is_some() {
                break;
            }
            if let Some((_, o)) = r.step_with_feedback().transition_ended {
                outcome = Some(o);
                break;
            }
        }
        assert_eq!(outcome, Some(Outcome::Completed));
        assert_eq!(spec_count_damiao_disables(&r.bus), 7 * usize::from(DAMIAO_DISABLE_REPEATS));
        assert_eq!(r.fx.core.torque_intent, TorqueIntent::Off);
        assert!(!r.fx.core.is_torqued);

        r.bus.clear_log();
        r.step_with_feedback();
        assert_eq!(
            r.bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
            0,
            "RT holds must stop after accepted TorqueOff"
        );
    }
}

/// R10 Test 3: `CLOCK_REALTIME` step (> 1 ms) between motion/enable write and decode discards the
/// sample, restarts the rest-pose window, and re-anchors the boundary (nothing accepted until a
/// fresh stable post-settle K=3 window completes). Also verifies S1 pre-write kernel timestamp
/// rejection and 20 ms settle window on both Damiao and RobStride.
#[test]
fn r10_realtime_clock_step_between_write_and_decode_restarts_rest_window() {
    use armd::driver::{
        ArmDriver, DamiaoArmDriver, JointTarget, RestPoseGateStatus, RobStrideArmDriver,
        StoppedDisableGate,
    };
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::protocol::robstride::{self, RobStrideLimits};
    use armd::transport::{
        CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, RxClockSample, TransportError,
    };
    use std::collections::VecDeque;

    struct KernelTsBus {
        clock: MockClock,
        base_real_ns: i128,
        realtime_step_ns: i128,
        base_mono: std::time::Instant,
        rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    }

    impl KernelTsBus {
        fn new(clock: MockClock) -> Self {
            let base_mono = clock.now();
            Self {
                clock,
                base_real_ns: 1_700_000_000_000_000_000,
                realtime_step_ns: 0,
                base_mono,
                rx: VecDeque::new(),
            }
        }
        fn mono_elapsed_ns(&self) -> i128 {
            self.clock.now().saturating_duration_since(self.base_mono).as_nanos() as i128
        }
        fn current_kernel_ns(&self) -> i128 {
            self.base_real_ns + self.mono_elapsed_ns() + self.realtime_step_ns
        }
        fn current_offset_ns(&self) -> i128 {
            self.base_real_ns + self.realtime_step_ns
        }
        fn step_realtime_ns(&mut self, delta_ns: i128) {
            self.realtime_step_ns += delta_ns;
        }
        fn push_kernel_ts(&mut self, frame: CanFrame, kernel_ns: i128) {
            self.rx.push_back((frame, Some(CanRxTime::KernelRealtimeNs(kernel_ns))));
        }
        fn push_untimestamped(&mut self, frame: CanFrame) {
            self.rx.push_back((frame, None));
        }
    }

    impl CanTransport for KernelTsBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(Arc::new(self.clock.clone()))
        }
        fn rx_clock_now(&self) -> Option<CanRxTime> {
            Some(CanRxTime::KernelRealtimeNs(self.current_kernel_ns()))
        }
        fn rx_clock_sample(&self) -> Option<RxClockSample> {
            Some(RxClockSample {
                rx_now: CanRxTime::KernelRealtimeNs(self.current_kernel_ns()),
                realtime_minus_monotonic_ns: Some(self.current_offset_ns()),
            })
        }
        fn transmit(&mut self, _frame: &CanFrame) -> Result<(), TransportError> {
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.rx.pop_front().map(|(f, _)| f).ok_or(TransportError::WouldBlock)
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.rx.pop_front().ok_or(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn supports_bounded_flush(&self) -> bool { true }
        fn flush_is_noop(&self) -> bool { true }
        fn supports_nonblocking_rt(&self) -> bool { true }
    }

    let make_gate = || -> StoppedDisableGate {
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        arm_joints[0] = 0;
        StoppedDisableGate {
            safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 1,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        }
    };

    let dm_limits = DamiaoLimits::default();
    let dm_fb = |id: u16, state: u8, pos: f32| -> CanFrame {
        let p = damiao::float_to_uint(pos, dm_limits.p_min, dm_limits.p_max, 16);
        let v = damiao::float_to_uint(0.0, dm_limits.v_min, dm_limits.v_max, 12);
        let t = damiao::float_to_uint(0.0, dm_limits.t_min, dm_limits.t_max, 12);
        CanFrame::new_standard(
            0x10 + id,
            &[
                ((state & 0x0f) << 4) | (id as u8 & 0x0f),
                (p >> 8) as u8,
                p as u8,
                (v >> 4) as u8,
                (((v & 0x0f) << 4) | ((t >> 8) & 0x0f)) as u8,
                t as u8,
                30,
                30,
            ],
        )
        .unwrap()
    };

    // Part A: Damiao — pre-write rejection, settle window, +2 ms and -2 ms CLOCK_REALTIME steps restart window.
    {
        let clock = MockClock::new();
        let bus = KernelTsBus::new(clock.clone());
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1]).with_limits(dm_limits);
        drv.set_stopped_disable_gate(make_gate());

        // Motion write stamps `rest_pose_boundary` with `write_done` + `anchor_offset_ns`.
        let t_pre_write = drv.can_mut().current_kernel_ns();
        clock.advance(Duration::from_millis(2));
        drv.write_joint_targets(&[JointTarget::position(0.0)]).unwrap();
        let t_write_done = drv.can_mut().current_kernel_ns();

        // Advance 25 ms: pre-write, exact +20 ms (strict >), and untimestamped frames are all rejected.
        let mut fresh_pos = [0.0f32; 1];
        clock.advance(Duration::from_millis(25));
        drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), t_pre_write);
        let _ = drv.read_joint_states();
        assert!(
            !drv.fresh_joint_positions_into(&[0], Duration::from_millis(100), &mut fresh_pos),
            "pre-write kernel ts must be rejected from fresh pose / rest gate"
        );
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), t_write_done + 20_000_000);
        let _ = drv.read_joint_states();
        assert!(
            !drv.fresh_joint_positions_into(&[0], Duration::from_millis(100), &mut fresh_pos),
            "exact write_done + 20 ms must be rejected (strict >)"
        );
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        drv.can_mut().push_untimestamped(dm_fb(1, 1, 0.0));
        let _ = drv.read_joint_states();
        assert!(
            !drv.fresh_joint_positions_into(&[0], Duration::from_millis(100), &mut fresh_pos),
            "untimestamped frame must be rejected"
        );
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        // Accumulate 2 valid post-settle rest samples across 2 releases (window count = 2, not yet confirmed).
        let ts1 = drv.can_mut().current_kernel_ns();
        drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), ts1);
        drv.read_joint_states().unwrap();
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        clock.advance(Duration::from_millis(20));
        let ts2 = drv.can_mut().current_kernel_ns();
        drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), ts2);
        drv.read_joint_states().unwrap();
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        // Now step CLOCK_REALTIME by +2 ms (> 1 ms tolerance) before decoding release 3!
        clock.advance(Duration::from_millis(20));
        drv.can_mut().step_realtime_ns(2_000_000);
        let ts3_stepped = drv.can_mut().current_kernel_ns();
        drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), ts3_stepped);
        drv.read_joint_states().unwrap();
        assert_ne!(
            drv.rest_pose_gate_status(),
            RestPoseGateStatus::Confirmed,
            "CLOCK_REALTIME +2 ms step between write and decode MUST discard sample and restart window"
        );

        // Immediately after re-anchor (+5 ms inside new 20 ms settle window), frames are still rejected.
        clock.advance(Duration::from_millis(5));
        let ts_in_settle = drv.can_mut().current_kernel_ns();
        drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), ts_in_settle);
        drv.read_joint_states().unwrap();
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        // Wait past new 20 ms settle window, deliver 2 samples, then test negative -2 ms step too!
        clock.advance(Duration::from_millis(20));
        for _ in 0..2 {
            let ts = drv.can_mut().current_kernel_ns();
            drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), ts);
            drv.read_joint_states().unwrap();
            clock.advance(Duration::from_millis(15));
        }
        drv.can_mut().step_realtime_ns(-2_000_000);
        let ts_neg_step = drv.can_mut().current_kernel_ns();
        drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), ts_neg_step);
        drv.read_joint_states().unwrap();
        assert_ne!(
            drv.rest_pose_gate_status(),
            RestPoseGateStatus::Confirmed,
            "CLOCK_REALTIME -2 ms step MUST discard sample and restart window"
        );

        // After settling > 20 ms with stable offset and 3 fresh rest releases spanning >= 20 ms -> Confirmed!
        clock.advance(Duration::from_millis(25));
        for _ in 0..3 {
            let ts = drv.can_mut().current_kernel_ns();
            drv.can_mut().push_kernel_ts(dm_fb(1, 1, 0.0), ts);
            drv.read_joint_states().unwrap();
            clock.advance(Duration::from_millis(15));
        }
        assert_eq!(
            drv.rest_pose_gate_status(),
            RestPoseGateStatus::Confirmed,
            "stable post-settle K=3 releases after re-anchor must confirm rest pose"
        );
    }

    // Part B: RobStride — pre-write rejection, 20 ms settle window, and +2 ms CLOCK_REALTIME step restarts window.
    {
        let rs_limits = RobStrideLimits::default();
        let rs_fb = |motor_id: u8, pos_rad: f32| -> CanFrame {
            let id = robstride::build_feedback_extended_id(0, motor_id, 0xFD);
            let p_raw = ((pos_rad - rs_limits.p_min) / (rs_limits.p_max - rs_limits.p_min) * 65535.0)
                .clamp(0.0, 65535.0) as u16;
            CanFrame::new_extended(
                id,
                &[(p_raw >> 8) as u8, p_raw as u8, 0x80, 0, 0x80, 0, 0x01, 0x2C],
            )
            .unwrap()
        };

        let clock = MockClock::new();
        let bus = KernelTsBus::new(clock.clone());
        let mut drv = RobStrideArmDriver::new(bus, vec![1]);
        drv.set_stopped_disable_gate(make_gate());

        let t_pre_write = drv.can_mut().current_kernel_ns();
        clock.advance(Duration::from_millis(2));
        drv.write_joint_targets(&[JointTarget::position(0.0)])
            .expect("RobStride motion write stamps rest_pose_boundary");

        // Pre-write and untimestamped frames rejected even 25 ms later.
        let mut fresh_pos = [0.0f32; 1];
        clock.advance(Duration::from_millis(25));
        drv.can_mut().push_kernel_ts(rs_fb(1, 0.0), t_pre_write);
        let mut out = Vec::new();
        let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
        assert!(
            !drv.fresh_joint_positions_into(&[0], Duration::from_millis(100), &mut fresh_pos),
            "RobStride pre-write frame must be rejected from fresh pose / rest gate"
        );
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        drv.can_mut().push_untimestamped(rs_fb(1, 0.0));
        let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
        assert!(
            !drv.fresh_joint_positions_into(&[0], Duration::from_millis(100), &mut fresh_pos),
            "RobStride untimestamped frame must be rejected from fresh pose / rest gate"
        );
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        // Accumulate 2 valid post-settle rest samples.
        for _ in 0..2 {
            let ts = drv.can_mut().current_kernel_ns();
            drv.can_mut().push_kernel_ts(rs_fb(1, 0.0), ts);
            let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
            clock.advance(Duration::from_millis(20));
        }
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        // Step CLOCK_REALTIME by +2 ms -> 3rd sample discarded and window restarted!
        drv.can_mut().step_realtime_ns(2_000_000);
        let ts3 = drv.can_mut().current_kernel_ns();
        drv.can_mut().push_kernel_ts(rs_fb(1, 0.0), ts3);
        let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
        assert_ne!(
            drv.rest_pose_gate_status(),
            RestPoseGateStatus::Confirmed,
            "RobStride: CLOCK_REALTIME step > 1 ms must discard sample and restart window"
        );

        // After settling > 20 ms with stable offset + 3 releases -> Confirmed!
        clock.advance(Duration::from_millis(25));
        for _ in 0..3 {
            let ts = drv.can_mut().current_kernel_ns();
            drv.can_mut().push_kernel_ts(rs_fb(1, 0.0), ts);
            let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
            clock.advance(Duration::from_millis(15));
        }
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    }
}

/// R10 Test 4: Future-dated RX timestamps (`rx_ts > now`) are REJECTED on both `KernelRealtimeNs`
/// and `Monotonic` clock domains (NEVER clamped to `now`), and `KernelRealtimeNs` without a
/// same-clock `CLOCK_REALTIME - CLOCK_MONOTONIC` offset fails closed.
#[test]
fn r10_future_dated_timestamps_rejected_never_clamped() {
    use armd::driver::{
        ArmDriver, DamiaoArmDriver, RestPoseGateStatus, RobStrideArmDriver, StoppedDisableGate,
    };
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::protocol::robstride::{self, RobStrideLimits};
    use armd::transport::{
        CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, RxClockSample, TransportError,
    };
    use std::collections::VecDeque;

    struct CustomTsBus {
        clock: MockClock,
        base_real_ns: i128,
        base_mono: std::time::Instant,
        provide_offset: bool,
        rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    }

    impl CustomTsBus {
        fn new(clock: MockClock, provide_offset: bool) -> Self {
            let base_mono = clock.now();
            Self {
                clock,
                base_real_ns: 1_700_000_000_000_000_000,
                base_mono,
                provide_offset,
                rx: VecDeque::new(),
            }
        }
        fn current_kernel_ns(&self) -> i128 {
            let elapsed = self.clock.now().saturating_duration_since(self.base_mono).as_nanos() as i128;
            self.base_real_ns + elapsed
        }
        fn push(&mut self, frame: CanFrame, ts: Option<CanRxTime>) {
            self.rx.push_back((frame, ts));
        }
    }

    impl CanTransport for CustomTsBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(Arc::new(self.clock.clone()))
        }
        fn rx_clock_now(&self) -> Option<CanRxTime> {
            Some(CanRxTime::KernelRealtimeNs(self.current_kernel_ns()))
        }
        fn rx_clock_sample(&self) -> Option<RxClockSample> {
            if self.provide_offset {
                Some(RxClockSample {
                    rx_now: CanRxTime::KernelRealtimeNs(self.current_kernel_ns()),
                    realtime_minus_monotonic_ns: Some(self.base_real_ns),
                })
            } else {
                None
            }
        }
        fn transmit(&mut self, _frame: &CanFrame) -> Result<(), TransportError> { Ok(()) }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.rx.pop_front().map(|(f, _)| f).ok_or(TransportError::WouldBlock)
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.rx.pop_front().ok_or(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn supports_bounded_flush(&self) -> bool { true }
        fn flush_is_noop(&self) -> bool { true }
        fn supports_nonblocking_rt(&self) -> bool { true }
    }

    let make_gate = || -> StoppedDisableGate {
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        arm_joints[0] = 0;
        StoppedDisableGate {
            safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 1,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        }
    };

    let dm_limits = DamiaoLimits::default();
    let dm_fb = |pos: f32| -> CanFrame {
        let p = damiao::float_to_uint(pos, dm_limits.p_min, dm_limits.p_max, 16);
        let v = damiao::float_to_uint(0.0, dm_limits.v_min, dm_limits.v_max, 12);
        let t = damiao::float_to_uint(0.0, dm_limits.t_min, dm_limits.t_max, 12);
        CanFrame::new_standard(
            0x11,
            &[0x11, (p >> 8) as u8, p as u8, (v >> 4) as u8, (((v & 0x0f) << 4) | ((t >> 8) & 0x0f)) as u8, t as u8, 30, 30],
        )
        .unwrap()
    };

    // 1. Damiao: future KernelRealtimeNs (+5 ms) & future Monotonic (+5 ms) across 3 releases NEVER accepted.
    {
        let clock = MockClock::new();
        let bus = CustomTsBus::new(clock.clone(), true);
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1]).with_limits(dm_limits);
        drv.set_stopped_disable_gate(make_gate());
        drv.read_joint_states().unwrap();

        for _ in 0..3 {
            clock.advance(Duration::from_millis(20));
            let future_k = drv.can_mut().current_kernel_ns() + 5_000_000;
            let future_m = clock.now() + Duration::from_millis(5);
            drv.can_mut().push(dm_fb(0.0), Some(CanRxTime::KernelRealtimeNs(future_k)));
            drv.can_mut().push(dm_fb(0.0), Some(CanRxTime::Monotonic(future_m)));
            drv.read_joint_states().unwrap();
            assert!(
                drv.feedback_ages()[0].is_none(),
                "Damiao future-dated timestamps MUST be rejected, never clamped to now"
            );
            assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
        }

        // Valid non-future frames across 3 releases DO confirm.
        for _ in 0..3 {
            clock.advance(Duration::from_millis(20));
            let valid_k = drv.can_mut().current_kernel_ns();
            drv.can_mut().push(dm_fb(0.0), Some(CanRxTime::KernelRealtimeNs(valid_k)));
            drv.read_joint_states().unwrap();
        }
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    }

    // 2. Damiao: KernelRealtimeNs without offset sample fails closed (rejected).
    {
        let clock = MockClock::new();
        let bus = CustomTsBus::new(clock.clone(), false);
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1]).with_limits(dm_limits);
        drv.read_joint_states().unwrap();
        let ts = drv.can_mut().current_kernel_ns();
        drv.can_mut().push(dm_fb(0.0), Some(CanRxTime::KernelRealtimeNs(ts)));
        drv.read_joint_states().unwrap();
        assert!(
            drv.feedback_ages()[0].is_none(),
            "KernelRealtimeNs without rx_clock_sample offset must fail closed"
        );
    }

    // 3. RobStride: future KernelRealtimeNs (+5 ms) & future Monotonic (+5 ms) rejected, never clamped.
    {
        let rs_limits = RobStrideLimits::default();
        let rs_fb = |pos_rad: f32| -> CanFrame {
            let id = robstride::build_feedback_extended_id(0, 1, 0xFD);
            let p_raw = ((pos_rad - rs_limits.p_min) / (rs_limits.p_max - rs_limits.p_min) * 65535.0)
                .clamp(0.0, 65535.0) as u16;
            CanFrame::new_extended(id, &[(p_raw >> 8) as u8, p_raw as u8, 0x80, 0, 0x80, 0, 1, 0x2C]).unwrap()
        };

        let clock = MockClock::new();
        let bus = CustomTsBus::new(clock.clone(), true);
        let mut drv = RobStrideArmDriver::new(bus, vec![1]);
        drv.set_stopped_disable_gate(make_gate());
        let mut out = Vec::new();
        let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);

        for _ in 0..3 {
            clock.advance(Duration::from_millis(20));
            let future_k = drv.can_mut().current_kernel_ns() + 5_000_000;
            let future_m = clock.now() + Duration::from_millis(5);
            drv.can_mut().push(rs_fb(0.0), Some(CanRxTime::KernelRealtimeNs(future_k)));
            drv.can_mut().push(rs_fb(0.0), Some(CanRxTime::Monotonic(future_m)));
            let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
            assert!(
                drv.feedback_ages()[0].is_none(),
                "RobStride future-dated timestamps MUST be rejected, never clamped to now"
            );
            assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
        }
    }
}

/// R10 Test 5: Two or more queued samples drained inside ONE control release count as only 1 tick
/// (NOT 2 ticks), even when their RX timestamps span >= 20 ms. Also verifies K=3 distinct control
/// releases + disagreeing-sample reset across Damiao, RobStride, Feetech, and FashionStar.
#[test]
fn r10_two_queued_samples_in_one_release_do_not_count_as_two_ticks() {
    use armd::driver::{
        ArmDriver, DamiaoArmDriver, FashionStarArmDriver, FeetechArmDriver, RestPoseGateStatus,
        RobStrideArmDriver, StoppedDisableGate,
    };
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::protocol::fashionstar;
    use armd::protocol::feetech;
    use armd::protocol::robstride::{self, RobStrideLimits};
    use armd::transport::{
        CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, MockTransport, TransportError,
    };
    use std::collections::VecDeque;

    struct QueuedMonoBus {
        clock: MockClock,
        rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    }
    impl QueuedMonoBus {
        fn new(clock: MockClock) -> Self {
            Self { clock, rx: VecDeque::new() }
        }
        fn push_at(&mut self, frame: CanFrame, ts: Instant) {
            self.rx.push_back((frame, Some(CanRxTime::Monotonic(ts))));
        }
    }
    impl CanTransport for QueuedMonoBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(Arc::new(self.clock.clone()))
        }
        fn transmit(&mut self, _frame: &CanFrame) -> Result<(), TransportError> { Ok(()) }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.rx.pop_front().map(|(f, _)| f).ok_or(TransportError::WouldBlock)
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.rx.pop_front().ok_or(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn supports_bounded_flush(&self) -> bool { true }
        fn flush_is_noop(&self) -> bool { true }
        fn supports_nonblocking_rt(&self) -> bool { true }
    }

    let make_gate = || -> StoppedDisableGate {
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        arm_joints[0] = 0;
        StoppedDisableGate {
            safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 1,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        }
    };

    // 1. Damiao with owner-managed `begin_control_release`:
    //    - Release 1 drains TWO queued frames spanning 10 ms (plus even a second read in the same release!)
    //    - Release 2 at +25 ms adds 1 frame -> total 3 frames spanning 25 ms, ONLY 2 releases -> NOT confirmed!
    //    - Release 3 at +40 ms adds 1 frame -> 3 distinct releases spanning >= 20 ms -> Confirmed!
    {
        let dm_limits = DamiaoLimits::default();
        let dm_fb = |pos: f32| -> CanFrame {
            let p = damiao::float_to_uint(pos, dm_limits.p_min, dm_limits.p_max, 16);
            let v = damiao::float_to_uint(0.0, dm_limits.v_min, dm_limits.v_max, 12);
            let t = damiao::float_to_uint(0.0, dm_limits.t_min, dm_limits.t_max, 12);
            CanFrame::new_standard(
                0x11,
                &[0x11, (p >> 8) as u8, p as u8, (v >> 4) as u8, (((v & 0x0f) << 4) | ((t >> 8) & 0x0f)) as u8, t as u8, 30, 30],
            )
            .unwrap()
        };

        let clock = MockClock::new();
        let mut drv = DamiaoArmDriver::new_without_timeout_check(QueuedMonoBus::new(clock.clone()), vec![1]).with_limits(dm_limits);
        drv.set_stopped_disable_gate(make_gate());
        drv.begin_control_release(1);
        drv.read_joint_states().unwrap(); // establish empty RX boundary

        // Release 2: TWO queued frames separated by 15 ms, PLUS even a 3rd frame spanning 30 ms, all in release 2!
        let t0 = clock.now();
        clock.advance(Duration::from_millis(30));
        drv.begin_control_release(2);
        drv.can_mut().push_at(dm_fb(0.0), t0);
        drv.can_mut().push_at(dm_fb(0.0), t0 + Duration::from_millis(15));
        drv.can_mut().push_at(dm_fb(0.0), t0 + Duration::from_millis(30));
        drv.read_joint_states().unwrap();
        assert_ne!(
            drv.rest_pose_gate_status(),
            RestPoseGateStatus::Confirmed,
            "3 queued frames spanning 30 ms inside ONE release must count as 1 tick, never Confirmed"
        );

        // Release 3 (+20 ms): 1 more frame -> total 4 frames spanning 50 ms across ONLY 2 releases -> STILL NOT Confirmed!
        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(3);
        drv.can_mut().push_at(dm_fb(0.0), clock.now());
        drv.read_joint_states().unwrap();
        assert_ne!(
            drv.rest_pose_gate_status(),
            RestPoseGateStatus::Confirmed,
            "queued samples in release 2 + 1 sample in release 3 = only 2 distinct releases, MUST NOT confirm"
        );

        // Release 4 (+20 ms): 3rd distinct release -> Confirmed!
        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(4);
        drv.can_mut().push_at(dm_fb(0.0), clock.now());
        drv.read_joint_states().unwrap();
        assert_eq!(
            drv.rest_pose_gate_status(),
            RestPoseGateStatus::Confirmed,
            "3 distinct control releases spanning >= 20 ms must confirm rest pose"
        );

        // Disagreeing non-rest sample resets the window immediately.
        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(5);
        drv.can_mut().push_at(dm_fb(0.40), clock.now());
        drv.read_joint_states().unwrap();
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::RefusedNonRest);
    }

    // 2. RT Owner (`ReleaseFixture::step()`) stamps `begin_control_release` per release:
    //    2 queued rest frames in release 1 + 1 frame in release 2 -> still NOT confirmed until release 3!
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
        // Expire old window and observe empty boundary.
        r.clock.advance(Duration::from_millis(120));
        r.step();

        // Release 1 (t = 0): queue TWO full bursts of rest feedback frames in the same control release.
        // (`r.step()` advances `r.clock` by 20 ms = `RELEASE` after each release.)
        r.bus.with(|s| {
            s.push_all_feedback();
            s.push_all_feedback();
        });
        r.step();
        assert_eq!(
            r.fx.core.may_disable_torque_while_stopped(),
            Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback),
            "2 queued frames in release 1 must count as only 1 tick"
        );

        // Release 2 (+20 ms from `r.step()`): 1 more frame -> STILL only 2 distinct releases!
        r.bus.with(|s| s.push_all_feedback());
        r.step();
        assert_eq!(
            r.fx.core.may_disable_torque_while_stopped(),
            Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback),
            "only 2 distinct control releases must STILL refuse rest gate"
        );

        // Release 3 (+20 ms from `r.step()`, span 40 ms, all 3 samples <= 60 ms old): confirmed!
        r.bus.with(|s| s.push_all_feedback());
        r.step();
        assert_eq!(r.fx.core.may_disable_torque_while_stopped(), Ok(()));
    }

    // 3. RobStride with `begin_control_release`: 2 queued frames in 1 release != 2 ticks; 3 releases confirms.
    {
        let rs_limits = RobStrideLimits::default();
        let rs_fb = |pos_rad: f32| -> CanFrame {
            let id = robstride::build_feedback_extended_id(0, 1, 0xFD);
            let p_raw = ((pos_rad - rs_limits.p_min) / (rs_limits.p_max - rs_limits.p_min) * 65535.0)
                .clamp(0.0, 65535.0) as u16;
            CanFrame::new_extended(id, &[(p_raw >> 8) as u8, p_raw as u8, 0x80, 0, 0x80, 0, 1, 0x2C]).unwrap()
        };
        let clock = MockClock::new();
        let mut drv = RobStrideArmDriver::new(QueuedMonoBus::new(clock.clone()), vec![1]);
        drv.set_stopped_disable_gate(make_gate());
        let mut out = Vec::new();
        drv.begin_control_release(1);
        let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);

        let t0 = clock.now();
        clock.advance(Duration::from_millis(25));
        drv.begin_control_release(2);
        drv.can_mut().push_at(rs_fb(0.0), t0);
        drv.can_mut().push_at(rs_fb(0.0), t0 + Duration::from_millis(25));
        let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(3);
        drv.can_mut().push_at(rs_fb(0.0), clock.now());
        let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
        assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(4);
        drv.can_mut().push_at(rs_fb(0.0), clock.now());
        let _ = drv.read_joint_states_budgeted(&mut out, clock.now() + Duration::from_millis(5), 64);
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    }

    // 4. Feetech & FashionStar: K=3 distinct releases spanning >= 20 ms required for rest gate.
    {
        let ft_pos_reply = |id: u8, steps: u16| -> Vec<u8> {
            let p = steps.to_le_bytes();
            let params = [p[0], p[1], 0, 0, 0, 0, 70, 35];
            let cs = feetech::calculate_checksum(id, 10, 0, &params);
            let mut v = vec![0xFF, 0xFF, id, 10, 0];
            v.extend_from_slice(&params);
            v.push(cs);
            v
        };
        let clock = MockClock::new();
        let mock = MockTransport::new_preserving().with_clock(clock.clone());
        let mut drv = FeetechArmDriver::new(mock, vec![1]).with_calibrated(true);
        set_feetech_rest_gate(&mut drv, make_gate());

        // Two reads inside the same control release count as 1 tick!
        drv.begin_control_release(1);
        drv.transport_mut().provide_rx(&ft_pos_reply(1, 2048));
        drv.read_joint_states().unwrap();
        clock.advance(Duration::from_millis(25));
        drv.transport_mut().provide_rx(&ft_pos_reply(1, 2048));
        drv.read_joint_states().unwrap();
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::PendingDrainOrWindow);

        // Release 2 -> still 2 ticks!
        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(2);
        drv.transport_mut().provide_rx(&ft_pos_reply(1, 2048));
        drv.read_joint_states().unwrap();
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::PendingDrainOrWindow);

        // Release 3 -> Confirmed!
        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(3);
        drv.transport_mut().provide_rx(&ft_pos_reply(1, 2048));
        drv.read_joint_states().unwrap();
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        // FashionStar K=3 releases.
        let fs_angle_reply = |id: u8, tenth_deg: i16| -> Vec<u8> {
            let [lo, hi] = tenth_deg.to_le_bytes();
            let mut pkt = vec![0x05, 0x1C, fashionstar::CMD_QUERY_SERVO_ANGLE, 3, id, lo, hi];
            let cs: u8 = pkt.iter().fold(0u8, |a, &b| a.wrapping_add(b));
            pkt.push(cs);
            pkt
        };
        let clock_fs = MockClock::new();
        let mock_fs = MockTransport::new_preserving().with_clock(clock_fs.clone());
        let mut drv_fs = FashionStarArmDriver::new(mock_fs, vec![0]);
        drv_fs.set_stopped_disable_gate(make_gate());

        drv_fs.begin_control_release(1);
        drv_fs.transport_mut().provide_rx(&fs_angle_reply(0, 0));
        drv_fs.read_joint_states().unwrap();
        assert_ne!(drv_fs.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        clock_fs.advance(Duration::from_millis(20));
        drv_fs.begin_control_release(2);
        drv_fs.transport_mut().provide_rx(&fs_angle_reply(0, 0));
        drv_fs.read_joint_states().unwrap();
        assert_ne!(drv_fs.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

        clock_fs.advance(Duration::from_millis(20));
        drv_fs.begin_control_release(3);
        drv_fs.transport_mut().provide_rx(&fs_angle_reply(0, 0));
        drv_fs.read_joint_states().unwrap();
        assert_eq!(drv_fs.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    }
}
