
/// Review Majors M-01, M-06, M-07, M-08, M-09, M-11 regression:
/// - M-01: Unverified Damiao arm joint (`joint_modes[i] == None`) gets 0 hold frames & `UnheldNoVerifiedMode`.
/// - M-06: `StopPolicy::ThermalTrip` interrupts in-flight enable cleanly via reducer (preserving ThermalTrip + EnableFailed).
/// - M-07: Live observation `ENABLE_FAILED` updates without epoch bump and survives subsequent `HardwareFault`.
/// - M-08 / M-11: Feetech late 1-byte reply after timed-out read stays `Unknown` until `PING` barrier; duplicate 1-byte reply -> `Unknown`.
/// - M-09: Feedback continuity gap > 100 ms with resumed feedback before next tick recaptures the new measured position.
#[test]
fn review_m01_m06_m07_m08_m09_unverified_mode_thermal_late_reply_and_gap_recapture() {
    use armd::driver::{DamiaoArmDriver, EnableState, FeetechArmDriver, JointHoldStatus};
    use armd::rt_core::broker::{BootId, Capacities, ClientId, Submit, TransitionOp};
    use armd::rt_core::ops::{CoreOps, ReleaseFixture};
    use armd::transport::MockTransport;

    // M-01 + M-07 + M-09 on Damiao FailedHold:
    {
        let (mut inner, bus, clock) = make_driver_rig();
        let pose = [0.10f32, 0.30, -0.20, 0.25, -0.15, 0.12, 0.0];
        bus.with(|s| {
            s.follow_commands = false;
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = pose[i];
                m.enabled = false;
            }
            // Motor 7 drops enable so enable fails into FailedHold; motors 1..6 enable.
            s.motors[6].drop_torque_frames = 10;
            s.push_all_feedback();
        });
        inner.tick(0.02);

        // M-01: When an arm joint's mode is unverified (`joint_modes[2] == None` after a failed
        // mode write on J3), `joint_hold_mode_verified(2)` MUST be false and
        // `write_measured_hold_masked` MUST emit ZERO frames (`0x103` or `0x003`) for J3 while
        // still holding verified peers!
        {
            let m01_clock = MockClock::new();
            let m01_bus = FakeBus::with_clock(&limits(), m01_clock.clone());
            m01_bus.with(|s| {
                s.immediate_replies = true;
                for (i, m) in s.motors.iter_mut().enumerate() {
                    m.q = pose[i];
                }
                s.push_all_feedback();
            });
            let mut m01_drv = DamiaoArmDriver::new_without_timeout_check(m01_bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(limits())
                .unwrap();
            // Simulate J3 in unexpected CTRL_MODE = MIT (1) during range check -> leaves
            // `joint_modes[2] == None` while peers remain verified `PosVel` (exact M-01 trigger!).
            m01_bus.with(|s| {
                s.motors[2].regs.insert(
                    armd::protocol::damiao::RID_CTRL_MODE,
                    armd::protocol::damiao::CTRL_MODE_MIT.to_le_bytes(),
                );
            });
            m01_drv.check_mapping_ranges();
            assert!(
                !m01_drv.joint_hold_mode_verified(2),
                "M-01: arm joint with joint_modes[2] == None must NOT be hold-mode verified"
            );
            m01_bus.with(|s| s.push_all_feedback());
            m01_drv.read_joint_states().unwrap();
            let hold_t: Vec<_> = pose.iter().map(|&p| armd::driver::JointTarget::position(p)).collect();
            m01_bus.clear_log();
            let rep = m01_drv.write_measured_hold_masked(0b0111_1111, &hold_t).unwrap();
            assert_eq!(rep.joint_status[2], JointHoldStatus::UnheldNoVerifiedMode);
            assert_eq!(rep.joint_status[1], JointHoldStatus::Held);
            let j3_tx: Vec<_> = m01_bus
                .tx_log()
                .into_iter()
                .filter(|f| f.id == 0x103 || f.id == 0x003)
                .collect();
            assert!(
                j3_tx.is_empty(),
                "M-01: unverified J3 must receive ZERO POS_VEL or MIT hold frames: {j3_tx:?}"
            );
        }

        // Trigger FailedHold via blocking set_torque(true).
        let err = enable_torque_admitted(&mut inner).unwrap_err();
        assert!(matches!(err, SafetyError::ClearFaultRejected(_)));
        assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        // Watchdog hold continuity keeps already-enabled arm joints (J1–J6) refreshed across the
        // 150 ms enable timeout while waiting on J7, so J2 enters FailedHold with fresh feedback
        // (`Queued`) and advances `Queued -> Held` on the next tick without bumping the epoch.
        assert_eq!(inner.joint_hold_status()[1], JointHoldStatus::Queued);
        let epoch_at_latch = inner.safety.epoch_id();

        // M-07: Tick transmits hold at pose[1] = 0.30 -> live observation fault updates to `held`
        // with ZERO epoch bump!
        clock.advance(Duration::from_millis(10));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        assert_eq!(inner.joint_hold_status()[1], JointHoldStatus::Held);
        assert_eq!(inner.safety.epoch_id(), epoch_at_latch, "live hold status update must not bump epoch");
        let obs_fault = inner.current_observation().fault.expect("live ENABLE_FAILED expected");
        assert_eq!(obs_fault.code, FaultCode::EnableFailed);
        assert!(
            obs_fault.message.contains("J2:held"),
            "live ENABLE_FAILED must update from queued to held: {}",
            obs_fault.message
        );
        let j2_before_gap: Vec<f32> = bus
            .tx_log()
            .into_iter()
            .filter(|f| f.id == 0x102)
            .map(|f| decode_damiao_pos_vel_pos(&f))
            .collect();
        assert!(!j2_before_gap.is_empty());
        assert!((j2_before_gap[0] - 0.30).abs() < 2e-3, "initial hold must be 0.30: {j2_before_gap:?}");

        // M-09: Unobserved > 100 ms gap (120 ms) with NO intermediate tick, J2 moves to 0.55 and
        // feedback resumes: under R11 B2, the first tick (whose empty-queue bound is still stale)
        // keeps holding J2's last captured target 0.30 (`HeldStaleTarget`, never dropping holds
        // while torque_intent == On), then fresh post-empty feedback at 0.55 recaptures 0.55!
        clock.advance(Duration::from_millis(120));
        bus.with(|s| {
            s.motors[1].q = 0.55;
            s.push_all_feedback();
        });
        bus.clear_log();
        inner.tick(0.02);
        assert_eq!(inner.joint_hold_status()[1], JointHoldStatus::HeldStaleTarget);
        let j2_stale_bound: Vec<f32> = bus
            .tx_log()
            .into_iter()
            .filter(|f| f.id == 0x102)
            .map(|f| decode_damiao_pos_vel_pos(&f))
            .collect();
        assert!(
            !j2_stale_bound.is_empty() && (j2_stale_bound[0] - 0.30).abs() < 2e-3,
            "B2: stale empty-queue bound after 120 ms gap must keep last captured 0.30 hold: {j2_stale_bound:?}"
        );
        clock.advance(Duration::from_millis(5));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        let j2_after_gap: Vec<f32> = bus
            .tx_log()
            .into_iter()
            .filter(|f| f.id == 0x102)
            .map(|f| decode_damiao_pos_vel_pos(&f))
            .collect();
        assert!(!j2_after_gap.is_empty(), "J2 must transmit recaptured hold after continuity break");
        assert!(
            (j2_after_gap[0] - 0.55).abs() < 2e-3,
            "M-09: >100 ms gap with resumed feedback must recapture 0.55, not old 0.30: {j2_after_gap:?}"
        );

        // M-07: Subsequent HardwareFault latching into FaultKind::Other must NOT clobber EnableFailed detail!
        inner.safety.latch(
            armd::safety::FaultKind::Other,
            armd::safety::FaultDetail::formatted(FaultCode::HardwareFault, |b| b.push_str("later hw fault")),
        );
        assert!(inner.safety.has_latched_fault_code(FaultCode::EnableFailed));
        let post_hw_fault = inner.current_observation().fault.expect("ENABLE_FAILED must remain preserved");
        assert_eq!(post_hw_fault.code, FaultCode::EnableFailed);
    }

    // M-06: ThermalTrip during an in-flight RT enable cancels cleanly through the reducer,
    // preserving ThermalTrip + EnableFailed and running protective disable.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            for m in &mut s.motors {
                m.q = 0.35;
                m.enabled = false;
                m.drop_torque_frames = 10; // keep TorqueOn pending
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
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.rt_executor_owned = true;
        inner.tick(0.02);

        let (mut fx, mut b, _tw, _stop) = ReleaseFixture::new(
            inner,
            BootId(88),
            Capacities { commands: 8, plans: 1, replies: 16 },
        );
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert!(fx.core.torque_transition_pending(), "enable must be in flight before thermal trip");

        bus.clear_log();
        fx.core.apply_stop_policy(StopPolicy::ThermalTrip);
        assert!(
            fx.core.safety.has_latched_fault_kind(armd::safety::FaultKind::ThermalTrip),
            "ThermalTrip latch must be preserved"
        );
        assert!(
            fx.core.safety.has_latched_fault_code(FaultCode::EnableFailed),
            "M-06: ThermalTrip interrupting in-flight enable must record ENABLE_FAILED via reducer"
        );
        assert!(
            spec_count_damiao_disables(&bus) >= 7,
            "M-06: ThermalTrip protective disable frames must still be transmitted"
        );
    }

    // M-08 + M-11: Feetech late 1-byte reply after timed-out read MUST NOT promote to OffConfirmed/OnConfirmed
    // until a 0-byte PING barrier clears the FIFO; duplicate back-to-back 1-byte reply -> Unknown.
    {
        let clock = MockClock::new();
        let mock = MockTransport::new().with_clock(clock.clone());
        let mut drv = FeetechArmDriver::new(mock, vec![1])
            .with_calibrated(true)
            .with_tx_echo(Some(false));

        // 1. Timeout on REG_TORQUE_ENABLE read arms `unmatched_1b_read[0] = true`.
        let st1 = drv.refresh_enable_state().unwrap();
        assert_eq!(st1, EnableState::Unknown);

        // 2. Next refresh has ONLY a late 1-byte `0` reply queued (no 0-byte PING reply):
        //    PING barrier MUST time out and reject the late 1-byte reply -> stays Unknown!
        let ping_req = armd::protocol::feetech::build_ping(1);
        let read_req = armd::protocol::feetech::build_read(1, armd::protocol::feetech::REG_TORQUE_ENABLE, 1);
        let late_off = feetech_reg_u8_resp(1, 0);
        drv.transport_mut().stage_reply(&ping_req, &late_off);
        drv.transport_mut().stage_reply(&read_req, &late_off);
        let st2 = drv.refresh_enable_state().unwrap();
        assert_eq!(st2, EnableState::Unknown, "late 1-byte reply without PING barrier must stay Unknown");

        // 3. Now stage late 1-byte `0` followed by 0-byte PING reply on PING, plus genuine `1` on
        //    REG_TORQUE_ENABLE: PING barrier drains the late `0`, then readback reports Enabled!
        let ping_cs = armd::protocol::feetech::calculate_checksum(1, 2, 0x00, &[]);
        let ping_ok = [0xFF, 0xFF, 1, 2, 0x00, ping_cs];
        let mut ping_with_late = late_off.clone();
        ping_with_late.extend_from_slice(&ping_ok);
        let mock2 = MockTransport::new().with_clock(clock.clone());
        let mut drv2 = FeetechArmDriver::new(mock2, vec![1])
            .with_calibrated(true)
            .with_tx_echo(Some(false));
        let _ = drv2.refresh_enable_state().unwrap(); // arm unmatched_1b_read[0]
        drv2.transport_mut().stage_reply(&ping_req, &ping_with_late);
        drv2.transport_mut().stage_reply(&read_req, &feetech_reg_u8_resp(1, 1));
        let st3 = drv2.refresh_enable_state().unwrap();
        assert_eq!(st3, EnableState::Enabled, "after PING FIFO barrier, genuine 1 reports Enabled");
    }
}

/// Rule E2: The rest-pose disable gate requires a completed RX drain.
/// A cached resting pose MUST NEVER authorize a disable while newer frames (e.g. a queued
/// raised-pose frame behind an exhausted drain) may still be queued.
#[test]
fn e2_rest_pose_disable_gate_refuses_queued_raised_pose_behind_exhausted_drain() {
    use armd::driver::{
        ArmDriverError, DisableKind, DisableProtectiveReason, RobStrideArmDriver, StoppedDisableGate,
        TorqueProgress,
    };
    use armd::protocol::robstride;
    use armd::transport::{CanFrame, MockCanTransport};
    use std::sync::atomic::AtomicBool;

    let dm_limits = limits();
    let make_dm_fb = |id: u16, state: u8, q: f32| -> CanFrame {
        let l = &dm_limits[usize::from(id - 1)];
        let p = damiao::float_to_uint(q, l.p_min, l.p_max, 16);
        let v = damiao::float_to_uint(0.0, l.v_min, l.v_max, 12);
        let t = damiao::float_to_uint(0.0, l.t_min, l.t_max, 12);
        CanFrame::new_standard(
            0x10 + id,
            &[
                (state << 4) | (id as u8 & 0x0f),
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
    let junk_frame = CanFrame::new_standard(0x500, &[0u8; 8]).unwrap();

    // 1. Damiao: cached resting pose (0.0) + queued raised-pose frame (0.45) behind an exhausted drain.
    {
        let (mut inner, bus, clock) = make_driver_rig();
        enable_torque_admitted(&mut inner).unwrap();
        inner.apply_stop_policy(StopPolicy::EStopLatch);

        // Fresh resting pose (0.0 rad) with completed drain and K=3 spaced causal samples (S2).
        bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
            for m in &mut s.motors {
                m.q = 0.0;
            }
        });
        for step in 0..3 {
            if step > 0 {
                clock.advance(Duration::from_millis(10));
            }
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
        }
        assert_eq!(inner.may_disable_torque_while_stopped(), Ok(()));

        // Enqueue 70 unrelated bus frames followed by a REAL raised-pose frame for J1 (q = 0.45 rad).
        // First: a budgeted Step-2 read of 64 frames exhausts BEFORE reaching the raised-pose frame!
        bus.with(|s| {
            s.tx_log.clear();
            for _ in 0..70 {
                s.rx.push_back(junk_frame);
            }
            s.rx.push_back(make_dm_fb(1, 1, 0.45));
        });
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let mut out = Vec::new();
            let dl = drv.clock_now() + Duration::from_millis(10);
            let (frames, more) = drv.read_joint_states_budgeted(&mut out, dl, 64).unwrap();
            assert_eq!(frames, 64);
            assert!(more, "drain must report exhaustion");
            // L1: Zero-RX-budget disable behind exhausted drain holds the request pending
            // (`AwaitRestGate`) inside the 1 s lifetime with ZERO CMD_DISABLE frames!
            let started = drv.clock_now();
            let p = drv
                .begin_disable_torque_budgeted(
                    DisableKind::DisableRequested {
                        started_at: started,
                    },
                    0,
                )
                .expect("L1: exhausted drain must keep stopped disable pending, not fail");
            assert!(
                matches!(p, TorqueProgress::Pending { .. }),
                "expected Pending awaiting rest-pose drain, got {p:?}"
            );
        }
        assert_eq!(
            bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
            0,
            "zero-RX-budget pending behind exhausted drain must send ZERO CMD_DISABLE frames"
        );
        // Supervisor gate (`may_disable_torque_while_stopped`) must still refuse while not drained!
        assert_eq!(
            inner.may_disable_torque_while_stopped(),
            Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback),
            "cached rest pose must NEVER pass supervisor gate while RX drain is incomplete"
        );

        // Second: bounded pre-disable drain (`max_rx_frames = 4`) also exhausts BEFORE reaching
        // the queued raised-pose frame -> STILL stays Pending with ZERO CMD_DISABLE frames!
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let started = drv.clock_now();
            let p = drv
                .begin_disable_torque_budgeted(
                    DisableKind::DisableRequested {
                        started_at: started,
                    },
                    4,
                )
                .expect("L1: exhausted pre-disable drain must keep stopped disable pending");
            assert!(
                matches!(p, TorqueProgress::Pending { .. }),
                "expected Pending behind exhausted pre-disable drain, got {p:?}"
            );
        }
        assert_eq!(
            bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
            0,
            "exhausted pre-disable drain must send ZERO CMD_DISABLE frames"
        );

        // Next tick finishes draining the backlog (`mark_rx_empty` clears untrusted backlog
        // timestamps -> M3 defers in AwaitRestGate with 0 CMD_DISABLE frames). Then fresh
        // post-boundary feedback at the raised pose (0.45 rad) refuses immediately as TorqueOffWouldDrop!
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let _ = drv.read_joint_states().unwrap();
            let started = drv.clock_now();
            let p = drv
                .begin_disable_torque_budgeted(
                    DisableKind::DisableRequested {
                        started_at: started,
                    },
                    0,
                )
                .expect("M3: drained stale/missing backlog must defer into AwaitRestGate");
            assert!(matches!(p, TorqueProgress::Pending { .. }));
        }
        assert_eq!(
            bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
            0
        );
        assert_eq!(
            inner.may_disable_torque_while_stopped(),
            Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback)
        );
        bus.with(|s| {
            s.motors[0].q = 0.45;
            s.push_all_feedback();
        });
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let dl = drv.clock_now() + Duration::from_millis(5);
            let err = drv.poll_torque_budgeted(dl, 64).unwrap_err();
            assert!(
                matches!(err, ArmDriverError::TorqueOffWouldDrop),
                "M3: fresh raised pose arriving during AwaitRestGate must refuse immediately, got {err:?}"
            );
        }
        assert!(matches!(
            inner.may_disable_torque_while_stopped(),
            Err(StoppedTorqueOffRefusal::JointOutsideRest { joint_index: 0, .. })
        ));

        // Third: contrast case — if the queued traffic behind an exhausted drain turns out to be
        // harmless (arm genuinely remains at rest 0.0), retrying on the next tick after the drain
        // completes and fresh post-boundary feedback arrives (within the 1 s lifetime) SUCCEEDS!
        bus.with(|s| {
            s.rx.clear();
            s.pending.clear();
            s.tx_log.clear();
            s.motors[0].q = 0.0;
            s.push_all_feedback();
        });
        inner.tick(0.02);
        let req_started = clock.now();
        bus.with(|s| {
            for _ in 0..10 {
                s.rx.push_back(junk_frame);
            }
            s.rx.push_back(make_dm_fb(1, 1, 0.0));
        });
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            // Tick 1: 4-frame drain exhausts -> Pending (`AwaitRestGate`, 0 CMD_DISABLE frames).
            let p1 = drv
                .begin_disable_torque_budgeted(
                    DisableKind::DisableRequested {
                        started_at: req_started,
                    },
                    4,
                )
                .expect("L1: exhausted drain must keep disable pending inside 1 s lifetime");
            assert!(matches!(p1, TorqueProgress::Pending { .. }));
            assert_eq!(bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(), 0);

            // Tick 2+ (within 1 s lifetime): polling finishes drain and collects K=3 fresh
            // post-boundary rest samples spanning >= 20 ms -> transmits all 7 CMD_DISABLE frames!
            let mut sent_disables = false;
            for step in 0..8u64 {
                clock.advance(Duration::from_millis(12));
                drv.begin_control_release(100 + step);
                let dl = drv.clock_now() + Duration::from_millis(5);
                let _ = drv
                    .poll_torque_budgeted(dl, 64)
                    .expect("L1 retry poll at rest within 1 s lifetime must not fail");
                if bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count() >= 7 {
                    sent_disables = true;
                    break;
                }
            }
            assert!(sent_disables, "L1 poll must transmit all 7 CMD_DISABLE frames after drain + K=3 rest window");
        }
        assert_eq!(
            bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
            7
        );

        // Fourth: protective disable (`DisableProtective::Thermal`) still bypasses even behind an
        // exhausted drain.
        bus.with(|s| {
            s.tx_log.clear();
            for _ in 0..20 {
                s.rx.push_back(junk_frame);
            }
        });
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let p = drv
                .begin_disable_torque_budgeted(
                    DisableKind::DisableProtective {
                        reason: DisableProtectiveReason::Thermal,
                    },
                    4,
                )
                .expect("protective thermal disable must not be blocked by exhausted drain");
            assert!(matches!(p, TorqueProgress::Pending { .. }));
        }
        assert_eq!(
            bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
            7
        );
    }

    // 2. RobStride: queued raised-pose frame behind an exhausted drain MUST ALSO refuse!
    {
        let clock = MockClock::new();
        let can = MockCanTransport::new().with_clock(clock.clone());
        let mut rs = RobStrideArmDriver::new(can, vec![1]);
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        arm_joints[0] = 0;
        rs.set_stopped_disable_gate(StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 1,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });
        let fb_id = robstride::build_feedback_extended_id(0x00, 1, 0xFD);
        // 0x8000 = 0.0 rad (rest); 0xA000 = raised (~3.14 rad)
        let fb_rest = CanFrame::new_extended(fb_id, &[0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x00, 250]).unwrap();
        let fb_raised = CanFrame::new_extended(fb_id, &[0xA0, 0x00, 0x80, 0x00, 0x80, 0x00, 0x00, 250]).unwrap();

        // Establish empty-queue bound + fresh resting pose.
        let _ = rs.read_joint_states().unwrap();
        rs.can_mut().provide_rx_frame(fb_rest);
        let _ = rs.read_joint_states().unwrap();
        let _ = rs.can_mut().take_tx_frames();

        // Queue 10 junk frames + raised-pose frame behind them; 4-frame budgeted disable MUST refuse!
        for _ in 0..10 {
            rs.can_mut().provide_rx_frame(junk_frame);
        }
        rs.can_mut().provide_rx_frame(fb_raised);
        let err = rs
            .begin_disable_torque_budgeted(
                DisableKind::DisableRequested {
                    started_at: clock.now(),
                },
                4,
            )
            .unwrap_err();
        assert!(
            matches!(err, ArmDriverError::TorqueOffWouldDrop),
            "RobStride exhausted drain must refuse disable: {err:?}"
        );
        assert!(
            rs.can_mut().take_tx_frames().is_empty(),
            "RobStride exhausted drain refusal must emit 0 stop frames"
        );
    }
}

/// Rule E3: Feetech request/reply correlation.
/// - Before every request, pending RX bytes are discarded.
/// - Replies are accepted ONLY if received within that request's timeout window, after write.
/// - A timed-out request poisons the line: discard until idle before the next request.
/// - Each reply is stamped with ITS OWN receive time, never poll start.
#[test]
fn e3_feetech_delayed_torque_read_rejected_and_delayed_position_never_fresh() {
    use armd::driver::FeetechArmDriver;
    use armd::protocol::feetech;
    use armd::transport::{DriverClock, Transport, TransportError};
    use std::collections::VecDeque;
    use std::sync::Mutex;

    struct TimedReply {
        deliver_at: Instant,
        bytes: Vec<u8>,
    }

    struct ScriptedSerialState {
        clock: MockClock,
        rx: VecDeque<u8>,
        scheduled: Vec<TimedReply>,
        tx_log: Vec<Vec<u8>>,
        /// Optional hook invoked on write to schedule replies relative to write time.
        on_write: Option<Box<dyn FnMut(&[u8], Instant, &mut Vec<TimedReply>) + Send>>,
        /// Step added to clock on empty read (default 1 ms).
        idle_step: Duration,
    }

    #[derive(Clone)]
    struct ScriptedSerial(Arc<Mutex<ScriptedSerialState>>);

    impl ScriptedSerial {
        fn new(clock: MockClock) -> Self {
            Self(Arc::new(Mutex::new(ScriptedSerialState {
                clock,
                rx: VecDeque::new(),
                scheduled: Vec::new(),
                tx_log: Vec::new(),
                on_write: None,
                idle_step: Duration::from_millis(1),
            })))
        }
        fn with<R>(&self, f: impl FnOnce(&mut ScriptedSerialState) -> R) -> R {
            f(&mut self.0.lock().unwrap())
        }
    }

    impl Transport for ScriptedSerial {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(Arc::new(self.0.lock().unwrap().clock.clone()))
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
            let mut s = self.0.lock().unwrap();
            let now = s.clock.now();
            let mut ready = Vec::new();
            let mut pending = Vec::new();
            for item in s.scheduled.drain(..) {
                if item.deliver_at <= now {
                    ready.push(item);
                } else {
                    pending.push(item);
                }
            }
            s.scheduled = pending;
            for item in ready {
                s.rx.extend(item.bytes);
            }
            let avail = s.rx.len().min(buf.len());
            if avail == 0 {
                let step = s.idle_step;
                s.clock.advance(step);
                return Ok(0);
            }
            for b in buf.iter_mut().take(avail) {
                *b = s.rx.pop_front().unwrap();
            }
            Ok(avail)
        }
        fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
            let mut s = self.0.lock().unwrap();
            s.tx_log.push(buf.to_vec());
            let now = s.clock.now();
            let mut scheduled = std::mem::take(&mut s.scheduled);
            if let Some(ref mut cb) = s.on_write {
                cb(buf, now, &mut scheduled);
            }
            s.scheduled = scheduled;
            Ok(buf.len())
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clear_input_buffer(&mut self) {
            self.0.lock().unwrap().rx.clear();
        }
    }

    // 1. Delayed torque-read reply arriving after timeout / during next request is REJECTED:
    //    timed-out request poisons the line, forcing discard-until-idle before the next request.
    {
        let clock = MockClock::new();
        let serial = ScriptedSerial::new(clock.clone());
        let late_zero = feetech_reg_u8_resp(1, 0);
        let req_count = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let req_count_cb = req_count.clone();
        let late_zero_cb = late_zero.clone();
        serial.with(|s| {
            s.on_write = Some(Box::new(move |buf, now, sched| {
                // Only fire on REG_TORQUE_ENABLE read requests.
                if buf == feetech::build_read(1, feetech::REG_TORQUE_ENABLE, 1).as_slice() {
                    let n = req_count_cb.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                    if n == 0 {
                        // Request 1 reply arrives at +27 ms (2 ms PAST the 25 ms read timeout),
                        // right in the middle of Request 2's pre-request window!
                        sched.push(TimedReply {
                            deliver_at: now + Duration::from_millis(27),
                            bytes: late_zero_cb.clone(),
                        });
                    }
                    // Request 2 itself receives NO genuine reply from the servo.
                }
            }));
        });
        let mut drv = FeetechArmDriver::new(serial.clone(), vec![1])
            .with_calibrated(true)
            .with_tx_echo(Some(false));

        // Request 1: times out at 25 ms -> poisons the line!
        let err1 = drv
            .read_register_u8_direct(1, feetech::REG_TORQUE_ENABLE)
            .unwrap_err();
        assert!(
            matches!(err1, armd::driver::ArmDriverError::Timeout(1)),
            "first torque read must time out: {err1:?}"
        );

        // Request 2 immediately after: MUST discard Request 1's late 0x0 reply (arriving at +27 ms)
        // during its poisoned-line discard-until-idle pass BEFORE writing Request 2, and because
        // Request 2 gets no genuine reply of its own, MUST fail (NEVER accept 0x0 as OffConfirmed)!
        let err2 = drv
            .read_register_u8_direct(1, feetech::REG_TORQUE_ENABLE)
            .unwrap_err();
        assert!(
            matches!(err2, armd::driver::ArmDriverError::Timeout(1)),
            "delayed torque-read reply from request 1 MUST be discarded/rejected, not returned to request 2: {err2:?}"
        );
        assert_eq!(drv.enable_state(), EnableState::Unknown);

        // Also verify pre-queued stale RX bytes already in the buffer before a request are discarded.
        serial.with(|s| {
            s.rx.extend(late_zero.iter().copied());
        });
        let err3 = drv
            .read_register_u8_direct(1, feetech::REG_TORQUE_ENABLE)
            .unwrap_err();
        assert!(
            matches!(err3, armd::driver::ArmDriverError::Timeout(1)),
            "pending pre-request RX bytes must be discarded before transmitting: {err3:?}"
        );
    }

    // 2. Delayed position reply (arriving past the 4 ms CHUNK_TIMEOUT) is NEVER accepted or
    //    stamped as fresh!
    {
        let clock = MockClock::new();
        let serial = ScriptedSerial::new(clock.clone());
        let pos_bytes = feetech_feedback_bytes(&[1], &[2048]);
        serial.with(|s| {
            s.idle_step = Duration::from_micros(500);
            let pos_bytes = pos_bytes.clone();
            s.on_write = Some(Box::new(move |buf, now, sched| {
                if buf
                    == feetech::build_sync_read(&[1], feetech::REG_PRESENT_POSITION_L, 8)
                        .unwrap()
                        .as_slice()
                {
                    // Reply arrives at +4.2 ms (PAST the 4 ms CHUNK_TIMEOUT, inside the old
                    // 500 us post-timeout drain window that previously stamped it fresh!).
                    sched.push(TimedReply {
                        deliver_at: now + Duration::from_micros(4200),
                        bytes: pos_bytes.clone(),
                    });
                }
            }));
        });
        let mut drv = FeetechArmDriver::new(serial.clone(), vec![1])
            .with_calibrated(true)
            .with_tx_echo(Some(false));

        let _ = drv.read_joint_states().unwrap();
        assert!(
            drv.feedback_receive_instants()[0].is_none(),
            "delayed position reply past CHUNK_TIMEOUT must NEVER be accepted or stamped fresh"
        );
        let mut pos_out = [0.0f32; 1];
        assert!(
            !drv.fresh_joint_positions_into(&[0], Duration::from_millis(100), &mut pos_out),
            "delayed position reply must never produce fresh rest-pose evidence"
        );
    }

    // 3. Per-reply receive timestamps (NEVER poll start): in one SYNC_READ poll for servos [1, 2],
    //    servo 1 arrives at req_written + 1 ms and servo 2 arrives at req_written + 3 ms.
    //    Each servo MUST be stamped with ITS OWN receive instant!
    {
        let clock = MockClock::new();
        let serial = ScriptedSerial::new(clock.clone());
        let fb1 = feetech_feedback_bytes(&[1], &[2048]);
        let fb2 = feetech_feedback_bytes(&[2], &[2100]);
        let written_at = Arc::new(Mutex::new(None::<Instant>));
        let written_at_cb = written_at.clone();
        serial.with(|s| {
            s.idle_step = Duration::from_millis(1);
            s.on_write = Some(Box::new(move |buf, now, sched| {
                if buf
                    == feetech::build_sync_read(&[1, 2], feetech::REG_PRESENT_POSITION_L, 8)
                        .unwrap()
                        .as_slice()
                {
                    *written_at_cb.lock().unwrap() = Some(now);
                    sched.push(TimedReply {
                        deliver_at: now + Duration::from_millis(1),
                        bytes: fb1.clone(),
                    });
                    sched.push(TimedReply {
                        deliver_at: now + Duration::from_millis(3),
                        bytes: fb2.clone(),
                    });
                }
            }));
        });
        let mut drv = FeetechArmDriver::new(serial.clone(), vec![1, 2])
            .with_calibrated(true)
            .with_tx_echo(Some(false));

        let poll_start = clock.now();
        let _ = drv.read_joint_states().unwrap();
        let req_ts = written_at.lock().unwrap().expect("sync read written");
        let rx_instants = drv.feedback_receive_instants();
        let t1 = rx_instants[0].expect("servo 1 timestamp");
        let t2 = rx_instants[1].expect("servo 2 timestamp");
        assert!(t1 > poll_start, "servo 1 must not be stamped with poll_start");
        assert_eq!(
            t1.saturating_duration_since(req_ts),
            Duration::from_millis(1),
            "servo 1 must be stamped with its own receive instant (+1 ms)"
        );
        assert_eq!(
            t2.saturating_duration_since(req_ts),
            Duration::from_millis(3),
            "servo 2 must be stamped with its own receive instant (+3 ms)"
        );
        assert!(t2 > t1, "distinct reply arrivals must carry distinct receive timestamps");
    }
}

/// Rule E4: Damiao mode evidence.
/// A Damiao hold is sent ONLY in a VERIFIED mode, from a CTRL_MODE readback after this daemon
/// start. If the mode is not verified, the joint is unheld (`UnheldNoVerifiedMode`, 0 frames),
/// never assumed `PosVel`.
#[test]
fn e4_damiao_unverified_mode_unheld_never_assumed_posvel() {
    use armd::driver::{DamiaoControlMode, JointHoldStatus, JointTarget};

    // 1. Fresh DamiaoArmDriver after daemon start (no CTRL_MODE readback yet, even with
    //    `with_control_mode(PosVel)`): every joint MUST be unverified, reported
    //    `UnheldNoVerifiedMode`, and transmit ZERO hold frames!
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits(), clock.clone());
    bus.with(|s| {
        s.follow_commands = false;
        for m in &mut s.motors {
            m.q = 0.25;
            m.enabled = false;
        }
        s.push_all_feedback();
    });
    let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits())
        .unwrap()
        .with_control_mode(DamiaoControlMode::PosVel);
    // Establish empty-queue receive bound first, then deliver fresh position feedback.
    dm.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    dm.read_joint_states().unwrap();
    for j in 0..7 {
        assert!(
            !dm.joint_hold_mode_verified(j),
            "fresh driver without CTRL_MODE readback must NOT claim verified hold mode on J{}",
            j + 1
        );
    }
    let targets: Vec<JointTarget> = (0..7).map(|_| JointTarget::position(0.25)).collect();
    bus.clear_log();
    let report = dm.write_measured_hold_masked(0b111_1111, &targets).unwrap();
    assert!(!report.sent_any, "unverified driver must transmit ZERO hold frames");
    assert_eq!(
        report.joint_status[..7],
        [JointHoldStatus::UnheldNoVerifiedMode; 7],
        "unverified joints must be reported UnheldNoVerifiedMode, never assumed PosVel"
    );
    assert!(
        bus.tx_log().iter().all(|f| !(0x101..=0x107).contains(&f.id) && !(1..=7).contains(&f.id)),
        "unverified mode must emit ZERO POS_VEL or MIT hold frames: {:?}",
        bus.tx_log()
    );

    // 2. Startup `check_mapping_ranges()` with J3 silent (no CTRL_MODE readback on J3) and
    //    J1, J2, J4..J7 answering CTRL_MODE=2: J3 MUST remain unheld (`UnheldNoVerifiedMode`,
    //    0 frames to J3) while answering peers ARE held!
    bus.with(|s| {
        s.motors[2].silent = true;
    });
    let _ = dm.check_mapping_ranges();
    assert!(!dm.joint_hold_mode_verified(2), "silent J3 must remain unverified");
    for j in [0, 1, 3, 4, 5, 6] {
        assert!(
            dm.joint_hold_mode_verified(j),
            "J{} answered CTRL_MODE=2 readback and must be verified",
            j + 1
        );
    }
    bus.with(|s| {
        s.motors[2].silent = false;
        s.push_all_feedback();
    });
    dm.read_joint_states().unwrap();
    bus.clear_log();
    let report2 = dm.write_measured_hold_masked(0b111_1111, &targets).unwrap();
    assert!(report2.sent_any);
    assert_eq!(
        report2.joint_status[2],
        JointHoldStatus::UnheldNoVerifiedMode,
        "silent J3 must stay UnheldNoVerifiedMode even after receiving fresh position feedback"
    );
    for j in [0, 1, 3, 4, 5, 6] {
        assert_eq!(report2.joint_status[j], JointHoldStatus::Held);
    }
    let hold_ids: Vec<u32> = bus
        .tx_log()
        .iter()
        .filter(|f| (0x101..=0x107).contains(&f.id) || (1..=7).contains(&f.id))
        .map(|f| f.id)
        .collect();
    assert!(
        !hold_ids.contains(&0x103) && !hold_ids.contains(&3),
        "unverified J3 must receive ZERO hold frames, got {hold_ids:?}"
    );
    assert_eq!(hold_ids.len(), 6, "only the 6 verified peers may receive hold frames: {hold_ids:?}");

    // 3. Supervisor `FailedHold` propagates `UnheldNoVerifiedMode` into `joint_hold_status()` and
    //    `ENABLE_FAILED` fault message when J3 provides fresh feedback but never answers
    //    `RID_CTRL_MODE`; once J3 subsequently answers causal `CTRL_MODE` readback, J3 becomes held!
    bus.with(|s| {
        s.motors[2].regs.remove(&damiao::RID_CTRL_MODE);
        s.motors[2].drop_torque_frames = 10; // fail enable so supervisor enters FailedHold
        s.push_all_feedback();
    });
    let mut inner = SupervisorInner::new(ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    })
    .with_driver(Box::new(dm));
    inner.lease_enabled = false;
    assert!(enable_torque_admitted(&mut inner).is_err());
    assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
    assert_eq!(
        inner.joint_hold_status()[2],
        JointHoldStatus::UnheldNoVerifiedMode,
        "supervisor must report unverified J3 as UnheldNoVerifiedMode"
    );
    let fault_msg = inner.safety.fault().expect("ENABLE_FAILED").message;
    assert!(
        fault_msg.contains("J3:unheld(no_mode)"),
        "ENABLE_FAILED fault message must report J3 unheld(no_mode): {fault_msg}"
    );
    // Tick while J3 mode is still unverified -> J3 receives ZERO hold frames while peers hold.
    bus.with(|s| s.push_all_feedback());
    bus.clear_log();
    inner.tick(0.02);
    assert_eq!(inner.joint_hold_status()[2], JointHoldStatus::UnheldNoVerifiedMode);
    assert!(
        !bus.tx_log().iter().any(|f| f.id == 0x103 || f.id == 3),
        "FailedHold tick must emit ZERO hold frames for unverified J3"
    );
}

/// Rule T1: Thermal checks are active during `Enabling`.
/// Verifies:
/// 1. RT `TransitionOp::TorqueOn` in `Enabling` (pending motor reply) receiving an over-temperature
///    frame trips `ThermalTrip`, delivers `Outcome::Failed("THERMAL_TRIP")` to the broker, never
///    arms, and transmits protective `CMD_DISABLE` even at a raised pose.
/// 2. RT `TransitionOp::TorqueOn` whose confirming feedback frame carries an over-temperature
///    sample trips inside `step_enable_validate` BEFORE arming (never returns `Completed` or arms).
/// 3. Blocking `enable_torque()` trips `ThermalTrip` while `Enabling` when an over-temperature
///    sample arrives, never arms, and transmits protective `CMD_DISABLE`.
#[test]
fn t1_thermal_checks_active_during_enabling_rt_and_legacy() {
    use armd::rt_core::broker::{Outcome, Reply};
    use armd::rt_core::ops::VirtualClock;

    // 1. RT `TransitionOp::TorqueOn` still Pending in `Enabling` when J1 reports 92 °C (> 70 °C):
    //    thermal protection MUST trip immediately, fail the transition with `THERMAL_TRIP`,
    //    never arm, and send protective `CMD_DISABLE` at a raised pose.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            for m in &mut s.motors {
                m.q = 0.40; // raised pose (not at rest)
                m.enabled = false;
                m.temperature_c = 35;
                m.drop_torque_frames = 10; // keep TorqueOn pending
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

        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
            inner,
            BootId(101),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(clock.clone()),
        );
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
        assert_eq!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::Enabling);
        assert!(fx.core.torque_transition_pending());
        assert!(!fx.core.is_torqued);

        // Inject over-temperature on J1 while enable is still Pending in Enabling.
        bus.clear_log();
        bus.with(|s| {
            s.motors[0].temperature_c = 92;
            s.push_all_feedback();
        });
        let rep = fx.step();
        assert!(
            fx.core.safety.has_latched_fault_kind(armd::safety::FaultKind::ThermalTrip),
            "T1: over-temp during Pending Enabling must latch ThermalTrip"
        );
        assert_eq!(fx.core.safety.fault_code(), Some(FaultCode::ThermalTrip));
        assert!(
            !matches!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::Armed),
            "T1: thermal trip during Enabling must never arm"
        );
        assert!(
            spec_count_damiao_disables(&bus) >= 7,
            "T1: thermal trip during Enabling must transmit protective CMD_DISABLE at raised pose"
        );
        assert_eq!(
            rep.transition_ended.map(|(_, o)| o),
            Some(Outcome::Failed("THERMAL_TRIP")),
            "T1: broker transition must end with THERMAL_TRIP"
        );
        let mut terminals = Vec::new();
        broker.poll(|_, r| {
            if let Reply::Terminal { outcome, .. } = r {
                terminals.push(outcome);
            }
            true
        });
        assert_eq!(
            terminals,
            vec![Outcome::Failed("THERMAL_TRIP")],
            "T1: broker must receive exactly one THERMAL_TRIP terminal"
        );
    }

    // 2. RT `TransitionOp::TorqueOn` where the confirming feedback frame itself carries 95 °C:
    //    `step_enable_validate` MUST trip ThermalTrip BEFORE arming (never returns Completed).
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            for m in &mut s.motors {
                m.q = 0.40;
                m.enabled = false;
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

        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
            inner,
            BootId(102),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(clock.clone()),
        );
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        // Delay J3's enable confirmation reply by 25 ms AND set its temperature to 95 °C before
        // `CMD_ENABLE` is transmitted (without pushing feedback yet), so release 1 stays in
        // `Enabling` and release 2 receives the delayed confirming frame carrying 95 °C.
        bus.with(|s| {
            s.motors[2].torque_reply_delay = Duration::from_millis(25);
            s.motors[2].temperature_c = 95;
        });
        broker
            .submit(
                ClientId(1),
                2,
                auth,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());

        bus.clear_log();
        let mut terminal_outcomes = Vec::new();
        for _ in 0..4 {
            let _ = fx.step();
            broker.poll(|_, r| {
                if let Reply::Terminal { outcome, .. } = r {
                    terminal_outcomes.push(outcome);
                }
                true
            });
        }
        assert!(
            fx.core.safety.has_latched_fault_kind(armd::safety::FaultKind::ThermalTrip),
            "T1: confirming enable frame with 95 °C must latch ThermalTrip before arming"
        );
        assert!(
            !matches!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::Armed),
            "T1: arm must NEVER reach Armed when confirming frame is over-temperature"
        );
        assert_eq!(
            terminal_outcomes,
            vec![Outcome::Failed("THERMAL_TRIP")],
            "T1: confirming over-temp frame must deliver THERMAL_TRIP, never Completed"
        );
        assert!(
            spec_count_damiao_disables(&bus) >= 7,
            "T1: protective CMD_DISABLE must be sent when confirming frame trips thermal"
        );
    }

    // 3. Blocking `enable_torque()` when over-temperature arrives during `Enabling`:
    //    must fail (never arm), latch `ThermalTrip`, and transmit protective `CMD_DISABLE`.
    {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            for m in &mut s.motors {
                m.q = 0.40;
                m.enabled = false;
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
        inner.tick(0.02);

        // Over-temperature arrives on the motor replies during blocking enable_torque().
        bus.clear_log();
        bus.with(|s| {
            s.motors[1].temperature_c = 88;
        });
        let res = enable_torque_admitted(&mut inner);
        assert!(res.is_err(), "T1: blocking enable_torque must fail on over-temperature during Enabling");
        assert!(
            inner.safety.has_latched_fault_kind(armd::safety::FaultKind::ThermalTrip),
            "T1: blocking enable_torque must latch ThermalTrip"
        );
        assert!(!inner.is_torqued, "T1: blocking enable_torque must confirm protective disable");
        assert!(
            !matches!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::Armed),
            "T1: blocking enable_torque must never arm on over-temperature"
        );
        assert!(
            spec_count_damiao_disables(&bus) >= 7,
            "T1: blocking enable_torque thermal trip must transmit protective CMD_DISABLE"
        );
    }
}
