
/// Comprehensive choke-point matrix over every disable entry point and retry path
/// (legacy handshake resend, RT poll retry, periodic retry, pre-stop-started request,
/// rollback with Unknown prior state, Feetech reset/disable, SimArmDriver, and protective
/// reasons) × {AtRest, Raised, Stale}, asserting directly on the bus / transport trace.
#[test]
fn chokepoint_matrix_all_disable_paths_by_pose_asserts_bus_trace() {
    use armd::driver::{
        DisableKind, DisableProtectiveReason, FeetechArmDriver, StoppedDisableGate,
    };
    use armd::protocol::feetech::{calculate_checksum, INST_WRITE, REG_TORQUE_ENABLE};
    use armd::sim_driver::{SimArmDriver, SimCommand, SimState};
    use armd::transport::MockTransport;
    use std::net::{SocketAddr, UdpSocket};
    use std::sync::atomic::AtomicBool;
    use std::sync::Mutex;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum PoseCase {
        AtRest,
        Raised,
        Stale,
    }

    const ALL_POSES: [PoseCase; 3] = [PoseCase::AtRest, PoseCase::Raised, PoseCase::Stale];

    fn count_damiao_disables(bus: &FakeBus) -> usize {
        bus.tx_log()
            .iter()
            .filter(|f| f.data == damiao::CMD_DISABLE)
            .count()
    }

    fn count_feetech_torque_off_writes(tx: &[u8]) -> usize {
        // Feetech WRITE packet to REG_TORQUE_ENABLE (0x28) with value 0:
        // [0xFF, 0xFF, id, 0x04, INST_WRITE (0x03), REG_TORQUE_ENABLE (0x28), 0x00, cs]
        tx.windows(8)
            .filter(|w| {
                w[0] == 0xFF
                    && w[1] == 0xFF
                    && w[3] == 0x04
                    && w[4] == INST_WRITE
                    && w[5] == REG_TORQUE_ENABLE
                    && w[6] == 0x00
            })
            .count()
    }

    // -------------------------------------------------------------------------
    // 1. Legacy handshake resend (`DamiaoArmDriver::poll_disable`) × {AtRest, Raised, Stale}
    // -------------------------------------------------------------------------
    for pose in ALL_POSES {
        let (mut inner, bus, clock) = make_driver_rig();
        enable_torque_admitted(&mut inner).unwrap();
        inner.apply_stop_policy(StopPolicy::EStopLatch);

        // Start a DisableRequested handshake at rest (S2: K=3 spaced rest samples) while motor 2
        // stays silent (never replies state-0), so DamiaoTorque::Disable waits for the 25 ms retry.
        bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
        });
        for step in 0..3 {
            if step > 0 {
                clock.advance(Duration::from_millis(10));
            }
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
        }
        bus.with(|s| {
            s.motors[1].torque_reply_delay = Duration::from_secs(10);
            s.tx_log.clear();
        });
        let started_at = {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let t0 = drv.clock_now();
            let p = drv
                .begin_disable_torque(DisableKind::DisableRequested {
                    started_at: t0,
                })
                .expect("initial disable at rest must start");
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            t0
        };
        assert_eq!(count_damiao_disables(&bus), 7, "initial send emits 7 disable frames");

        // Clear bus trace before the 25 ms handshake resend, then set pose case.
        // Restore motor 2 `enabled = true` to simulate a lost disable frame on the wire so the
        // motor is still physically energized (0x1) and `poll_torque` must issue a retry.
        bus.with(|s| {
            s.tx_log.clear();
            s.rx.clear();
            s.pending.clear();
            s.motors[1].enabled = true;
        });
        match pose {
            PoseCase::AtRest => {
                clock.advance(Duration::from_millis(30));
                bus.with(|s| s.push_all_feedback());
            }
            PoseCase::Raised => {
                clock.advance(Duration::from_millis(30));
                bus.with(|s| {
                    s.motors[1].q = 0.40;
                    s.push_all_feedback();
                });
            }
            PoseCase::Stale => {
                // Past 100 ms feedback bound, still within 150 ms confirm window -> hits 25 ms retry.
                clock.advance(Duration::from_millis(110));
            }
        }
        let poll_res = {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let dl = drv.clock_now() + Duration::from_millis(5);
            drv.poll_torque(dl)
        };
        let disables = count_damiao_disables(&bus);
        match pose {
            PoseCase::AtRest => {
                assert!(poll_res.is_ok(), "legacy handshake resend at rest failed: {poll_res:?}");
                assert!(disables > 0, "legacy handshake resend at rest must transmit retry disable");
            }
            PoseCase::Raised => {
                assert!(
                    matches!(poll_res, Err(armd::driver::ArmDriverError::TorqueOffWouldDrop)),
                    "legacy handshake resend (Raised) must refuse immediately with TorqueOffWouldDrop, got {poll_res:?}"
                );
                assert_eq!(
                    disables, 0,
                    "legacy handshake resend (Raised) must transmit ZERO disable frames"
                );
            }
            PoseCase::Stale => {
                // M3: Stale evidence defers within 1 s with ZERO disable frames and refuses on 1 s expiry.
                assert!(
                    matches!(poll_res, Ok(armd::driver::TorqueProgress::Pending { .. })),
                    "legacy handshake resend (Stale) must defer within 1 s lifetime, got {poll_res:?}"
                );
                assert_eq!(
                    disables, 0,
                    "legacy handshake resend (Stale) must transmit ZERO disable frames"
                );
                clock.advance(Duration::from_secs(1));
                let exp_res = {
                    let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
                    let dl = drv.clock_now() + Duration::from_millis(5);
                    drv.poll_torque(dl)
                };
                assert!(
                    matches!(exp_res, Err(armd::driver::ArmDriverError::DisableRequestExpired)),
                    "legacy handshake resend (Stale) must refuse on 1 s expiry, got {exp_res:?}"
                );
                assert_eq!(
                    count_damiao_disables(&bus),
                    0,
                    "legacy handshake resend (Stale) past 1 s expiry must transmit ZERO disable frames"
                );
            }
        }
        let _ = started_at;
    }

    // Also verify legacy handshake resend past 1 s total request lifetime sends 0 frames even at rest.
    {
        let (mut inner, bus, clock) = make_driver_rig();
        enable_torque_admitted(&mut inner).unwrap();
        inner.apply_stop_policy(StopPolicy::EStopLatch);
        bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
            s.push_all_feedback();
        });
        inner.tick(0.02);
        let t_req = clock.now();
        // Start the handshake at t+985 ms (still < 1 s), then poll retry at t+1015 ms (> 1 s).
        clock.advance(Duration::from_millis(950));
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
        for step in 0..2 {
            clock.advance(Duration::from_millis(if step == 0 { 15 } else { 20 }));
            if step == 1 {
                bus.with(|s| s.motors[1].torque_reply_delay = Duration::from_secs(10));
            }
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
        }
        {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let p = drv
                .begin_disable_torque(DisableKind::DisableRequested {
                    started_at: t_req,
                })
                .expect("disable started within 1 s must start");
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
        }
        bus.with(|s| {
            s.tx_log.clear();
            s.rx.clear();
            s.pending.clear();
            s.motors[1].enabled = true;
        });
        clock.advance(Duration::from_millis(30)); // now t_req + 1015 ms, feedback is fresh (30 ms)!
        bus.with(|s| s.push_all_feedback());
        let res = {
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            let dl = drv.clock_now() + Duration::from_millis(5);
            drv.poll_torque(dl)
        };
        assert!(
            matches!(res, Err(armd::driver::ArmDriverError::DisableRequestExpired)),
            "legacy handshake resend past 1 s must return DisableRequestExpired, got {res:?}"
        );
        assert_eq!(count_damiao_disables(&bus), 0, "0 disable frames after 1 s lifetime");
    }

    // -------------------------------------------------------------------------
    // 2. RT poll retry (`service_torque_transition`) × {AtRest, Raised, Stale}
    // -------------------------------------------------------------------------
    for pose in ALL_POSES {
        let mut r = ExecRig::new();
        r.arm_now();
        r.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
        r.bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
        });
        // 1 release clears the 20 ms post-motion settle after `arm_now`, then 3 releases fill K=3.
        for _ in 0..4 {
            r.step_with_feedback();
        }
        r.bus.with(|s| {
            s.motors[2].torque_reply_delay = Duration::from_secs(10);
            s.push_all_feedback();
        });
        r.submit_transition(TransitionOp::TorqueOff);
        let first = r.step();
        assert!(first.command.unwrap().1.is_ok(), "{first:?}");
        assert!(r.fx.core.torque_transition_pending());

        r.bus.with(|s| {
            s.tx_log.clear();
            s.rx.clear();
            s.pending.clear();
            s.motors[2].enabled = true;
        });
        match pose {
            PoseCase::AtRest => {
                r.clock.advance(Duration::from_millis(30));
                r.bus.with(|s| s.push_all_feedback());
            }
            PoseCase::Raised => {
                r.clock.advance(Duration::from_millis(30));
                r.bus.with(|s| {
                    s.motors[1].q = 0.40;
                    s.push_all_feedback();
                });
            }
            PoseCase::Stale => {
                r.clock.advance(Duration::from_millis(110));
            }
        }
        let rep = r.step();
        let disables = count_damiao_disables(&r.bus);
        match pose {
            PoseCase::AtRest => {
                assert!(disables > 0, "RT poll retry at rest must transmit disable retry frame");
            }
            PoseCase::Raised => {
                assert_eq!(
                    rep.transition_ended.map(|(_, o)| o),
                    Some(Outcome::Failed("TORQUE_OFF_WOULD_DROP")),
                    "RT poll retry (Raised) must fail immediately with TORQUE_OFF_WOULD_DROP"
                );
                assert!(!r.fx.core.disable_pending);
                assert_eq!(
                    disables, 0,
                    "RT poll retry (Raised) must transmit ZERO disable frames"
                );
            }
            PoseCase::Stale => {
                // M3: Stale evidence defers within 1 s with ZERO disable frames and expires at 1 s.
                assert_eq!(
                    rep.transition_ended, None,
                    "RT poll retry (Stale) must defer within 1 s lifetime"
                );
                assert_eq!(
                    disables, 0,
                    "RT poll retry (Stale) must transmit ZERO disable frames"
                );
                r.clock.advance(Duration::from_secs(1));
                let rep_exp = r.step();
                assert_eq!(
                    rep_exp.transition_ended.map(|(_, o)| o),
                    Some(Outcome::Failed("TORQUE_OFF_WOULD_DROP")),
                    "RT poll retry (Stale) must fail at 1 s expiry with TORQUE_OFF_WOULD_DROP"
                );
                assert!(!r.fx.core.disable_pending);
                assert_eq!(
                    count_damiao_disables(&r.bus),
                    0,
                    "RT poll retry (Stale) past 1 s expiry must transmit ZERO disable frames"
                );
            }
        }
    }

    // -------------------------------------------------------------------------
    // 3. Periodic retry & request-started-before-stop × {AtRest, Raised, Stale}
    // -------------------------------------------------------------------------
    for started_before_stop in [false, true] {
        for pose in ALL_POSES {
            let (mut inner, bus, clock) = make_driver_rig();
            enable_torque_admitted(&mut inner).unwrap();
            bus.with(|s| {
                s.follow_commands = false;
                s.rx.clear();
                s.pending.clear();
            });
            if !started_before_stop {
                inner.apply_stop_policy(StopPolicy::EStopLatch);
                // Clear post-motion settle (> 20 ms) and build K=3 rest samples while stopped.
                clock.advance(Duration::from_millis(25));
                for step in 0..3 {
                    if step > 0 {
                        clock.advance(Duration::from_millis(10));
                    }
                    bus.with(|s| s.push_all_feedback());
                    inner.tick(0.02);
                }
            } else {
                bus.with(|s| s.push_all_feedback());
                inner.tick(0.02);
                // Under B5, operational `disable_torque()` also requires K=3 post-motion rest
                // samples before attempting `CMD_DISABLE`. Establish K=3 directly on the driver
                // after the > 20 ms post-motion settle so the subsequent `tx_error` fails the
                // `CMD_DISABLE` transmission itself (leaving `disable_pending == true`).
                clock.advance(Duration::from_millis(25));
                {
                    let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
                    let _ = drv.read_joint_states();
                    for step in 0..3 {
                        if step > 0 {
                            clock.advance(Duration::from_millis(12));
                        }
                        bus.with(|s| s.push_all_feedback());
                        drv.begin_control_release(100 + step as u64);
                        let _ = drv.read_joint_states();
                    }
                }
            }
            bus.with(|s| {
                s.tx_error = true;
                s.rx.clear();
                s.pending.clear();
                s.push_all_feedback();
            });
            assert!(inner.disable_torque().is_err());
            assert!(inner.disable_pending);

            if started_before_stop {
                inner.apply_stop_policy(StopPolicy::EStopLatch);
            }
            bus.with(|s| {
                s.tx_error = false;
                s.tx_log.clear();
                s.rx.clear();
                s.pending.clear();
            });
            inner.last_disable_attempt = Some(Instant::now() - Duration::from_millis(300));
            match pose {
                PoseCase::AtRest => {
                    if started_before_stop {
                        // Establish post-motion K=3 rest window after entering E-stop before retry fires.
                        clock.advance(Duration::from_millis(25));
                        for step in 0..3 {
                            if step > 0 {
                                clock.advance(Duration::from_millis(10));
                            }
                            bus.with(|s| s.push_all_feedback());
                            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
                            drv.begin_control_release(200 + step as u64);
                            let _ = drv.read_joint_states();
                        }
                    } else {
                        clock.advance(Duration::from_millis(30));
                        bus.with(|s| s.push_all_feedback());
                    }
                }
                PoseCase::Raised => {
                    clock.advance(Duration::from_millis(30));
                    bus.with(|s| {
                        s.motors[1].q = 0.40;
                        s.push_all_feedback();
                    });
                }
                PoseCase::Stale => {
                    bus.with(|s| {
                        for m in &mut s.motors {
                            m.silent = true;
                        }
                    });
                    clock.advance(Duration::from_millis(110));
                }
            }
            inner.tick(0.02);
            if pose == PoseCase::Stale {
                // R12 B1: Stale periodic retry defers per-release without blocking under mutex;
                // step through the 1 s request lifetime so it expires with 0 CMD_DISABLE frames.
                for _ in 0..55 {
                    if !inner.disable_pending {
                        break;
                    }
                    clock.advance(Duration::from_millis(20));
                    inner.tick(0.02);
                }
            }
            let disables = count_damiao_disables(&bus);
            match pose {
                PoseCase::AtRest => {
                    assert!(
                        disables > 0,
                        "periodic retry (pre_stop={started_before_stop}) at rest must transmit disable"
                    );
                    assert!(!inner.disable_pending);
                }
                PoseCase::Raised | PoseCase::Stale => {
                    assert_eq!(
                        disables, 0,
                        "periodic retry (pre_stop={started_before_stop}, {pose:?}) must send ZERO disable frames"
                    );
                    assert!(!inner.disable_pending);
                    assert!(inner.is_torqued);
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // 4. Failed enable (BOTH previously-disabled AND Unknown prior state) × {AtRest, Raised, Stale}
    //    §2 / §4 / §5: Failed enable NEVER rolls back automatically at any pose (0 disable frames),
    //    enters `FailedHold` with measured-position holds, and latches non-recoverable `ENABLE_FAILED`.
    // -------------------------------------------------------------------------
    for prior_all_off in [false, true] {
        for pose in ALL_POSES {
            let clock = MockClock::new();
            let bus = FakeBus::with_clock(&limits(), clock.clone());
            let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(limits())
                .unwrap();
            // Establish initial empty-queue bound.
            d.read_joint_states().unwrap();
            d.check_mapping_ranges();
            let mut inner = SupervisorInner::new(ArmConfig {
                lease_timeout_ms: 600_000,
                ..ArmConfig::rebot_dm()
            })
            .with_driver(Box::new(d));
            inner.lease_enabled = false;

            // Set arm pose and prior enable state:
            // - prior_all_off = true: verified disable transaction -> EnableState::Disabled.
            // - prior_all_off = false: J1..J6 freshly report status 0x8 and J7 is silent -> Unknown.
            // Both MUST enter `FailedHold` + `ENABLE_FAILED` with ZERO automatic rollback!
            let target_q = if pose == PoseCase::Raised { 0.40 } else { 0.0 };
            bus.with(|s| {
                s.follow_commands = false;
                s.rx.clear();
                s.pending.clear();
                for m in &mut s.motors {
                    m.enabled = false;
                    m.state_override = if prior_all_off { None } else { Some(0x8) };
                    m.q = target_q;
                }
                if prior_all_off {
                    s.push_all_feedback();
                } else {
                    for j in 0..6 {
                        s.push_feedback(j);
                    }
                }
            });
            {
                let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
                drv.read_joint_states().unwrap();
                if prior_all_off {
                    assert_eq!(drv.enable_state(), EnableState::Disabled);
                } else {
                    assert_eq!(drv.enable_state(), EnableState::Unknown);
                }
            }

            // Fail the enable handshake on motor 4 (CAN ID 4) so `enable_failed` triggers rollback.
            if pose == PoseCase::Stale {
                bus.with(|s| {
                    s.rx.clear();
                    s.pending.clear();
                    s.fail_tx_ids = vec![4];
                    s.tx_lost = true;
                    s.tx_step = Duration::from_millis(40);
                });
            } else {
                bus.with(|s| {
                    s.fail_tx_ids = vec![4];
                });
            }
            bus.clear_log();
            let err = enable_torque_admitted(&mut inner).unwrap_err();
            assert!(
                matches!(err, SafetyError::ClearFaultRejected(_)),
                "expected enable failure, got {err:?}"
            );
            assert!(matches!(inner.safety.state(), SafetyState::Fault(_)));
            let disables = count_damiao_disables(&bus);
            // No automatic rollback at ANY pose (including AtRest): enters FailedHold + non-recoverable ENABLE_FAILED.
            assert_eq!(
                disables, 0,
                "failed enable (prior_all_off={prior_all_off}, {pose:?}) must transmit ZERO automatic rollback disable frames"
            );
            assert_eq!(
                inner.enable_lifecycle(),
                armd::supervisor::EnableLifecycle::FailedHold,
                "failed enable (prior_all_off={prior_all_off}, {pose:?}) must enter FailedHold"
            );
            assert!(inner.is_torqued, "failed enable after writes must keep holding");
            assert!(!inner.disable_pending, "failed enable must not leave disable_pending");
            assert_eq!(
                inner.safety.fault().map(|f| f.code),
                Some(FaultCode::EnableFailed),
                "failed enable (prior_all_off={prior_all_off}, {pose:?}) must latch EnableFailed"
            );
            assert!(
                !inner.safety.recoverable(),
                "EnableFailed must be NON-recoverable (operator inspection, explicit clear, re-enable)"
            );
        }
    }

    // -------------------------------------------------------------------------
    // 5. Feetech reset (`clear_fault`) & `disable_torque` × {AtRest, Raised, Stale}
    // -------------------------------------------------------------------------
    for pose in ALL_POSES {
        let clock = MockClock::new();
        let mock = MockTransport::new_preserving().with_clock(clock.clone());
        let servo_ids: Vec<u8> = (1..=6).collect();
        let mut drv = FeetechArmDriver::new(mock, servo_ids.clone())
            .with_calibrated(true)
            .with_tx_echo(Some(false))
            .with_gripper_index(Some(5));

        let safety_stopped = Arc::new(AtomicBool::new(true));
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        for i in 0..5 {
            arm_joints[i] = i;
        }
        set_feetech_rest_gate(&mut drv, StoppedDisableGate {
            safety_stopped: Arc::clone(&safety_stopped),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 5,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });

        // Push fresh feedback with servo 2 reporting overload error (0x20) at target pose:
        // 2048 steps = 0.0 rad (rest), 2400 steps ≈ +0.54 rad (raised).
        let pos_steps: u16 = if pose == PoseCase::Raised { 2400 } else { 2048 };
        let pos_le = pos_steps.to_le_bytes();
        let mut rx_fb = Vec::new();
        for &id in &servo_ids {
            let err_byte = if id == 2 { 0x20 } else { 0x00 };
            let params = [pos_le[0], pos_le[1], 0, 0, 0, 0, 70, 35];
            let cs = calculate_checksum(id, 10, err_byte, &params);
            rx_fb.extend_from_slice(&[0xFF, 0xFF, id, 10, err_byte]);
            rx_fb.extend_from_slice(&params);
            rx_fb.push(cs);
        }
        // Feetech read_joint_states loops over both 3-servo chunks in one call.
        // S2: provide K=3 causal position reads spanning >= 20 ms for rest-pose window.
        for step in 0..3 {
            if step > 0 {
                clock.advance(Duration::from_millis(10));
            }
            drv.transport_mut().provide_rx(&rx_fb);
            drv.read_joint_states().unwrap();
        }
        let _ = drv.transport_mut().take_tx();

        if pose == PoseCase::Stale {
            clock.advance(Duration::from_millis(120));
        }

        // 5a. Feetech `clear_fault()` hardware reset (routes through DisableRequested choke point).
        let mut rx_rb = Vec::new();
        for &id in &servo_ids {
            let cs = calculate_checksum(id, 3, 0x00, &[0]);
            rx_rb.extend_from_slice(&[0xFF, 0xFF, id, 3, 0x00, 0, cs]);
        }
        for _ in 0..3 {
            drv.transport_mut().provide_rx(&rx_rb);
        }
        let cf_res = drv.clear_fault();
        let cf_tx = drv.transport_mut().take_tx();
        let cf_disables = count_feetech_torque_off_writes(&cf_tx);
        match pose {
            PoseCase::AtRest => {
                assert!(cf_res.is_ok(), "Feetech clear_fault at rest failed: {cf_res:?}");
                assert_eq!(cf_disables, 1, "Feetech clear_fault at rest disables faulted servo 2");
            }
            PoseCase::Raised | PoseCase::Stale => {
                assert!(
                    matches!(cf_res, Err(armd::driver::ArmDriverError::TorqueOffWouldDrop)),
                    "Feetech clear_fault ({pose:?}) must refuse with TorqueOffWouldDrop, got {cf_res:?}"
                );
                assert_eq!(
                    cf_disables, 0,
                    "Feetech clear_fault ({pose:?}) must write ZERO TORQUE_ENABLE=0 packets"
                );
            }
        }

        // 5b. Feetech `disable_torque(DisableRequested)` vs `DisableProtective`.
        for _ in 0..3 {
            drv.transport_mut().provide_rx(&rx_rb);
        }
        let req_res = drv.disable_torque(DisableKind::DisableRequested {
            started_at: drv.clock_now(),
        });
        let req_tx = drv.transport_mut().take_tx();
        let req_disables = count_feetech_torque_off_writes(&req_tx);
        match pose {
            PoseCase::AtRest => {
                assert!(req_res.is_ok(), "Feetech DisableRequested at rest failed: {req_res:?}");
                assert_eq!(req_disables, 6);
            }
            PoseCase::Raised => {
                assert!(
                    matches!(req_res, Err(armd::driver::ArmDriverError::TorqueOffWouldDrop)),
                    "Feetech DisableRequested (Raised) must refuse immediately, got {req_res:?}"
                );
                assert_eq!(req_disables, 0, "Feetech DisableRequested (Raised) must send 0 packets");
            }
            PoseCase::Stale => {
                assert!(
                    matches!(req_res, Err(armd::driver::ArmDriverError::DisableRequestExpired)),
                    "Feetech DisableRequested (Stale) must defer/probe and expire at 1 s, got {req_res:?}"
                );
                assert_eq!(req_disables, 0, "Feetech DisableRequested (Stale) must send 0 packets");
            }
        }

        // Protective reasons (`Thermal`, `ProcessExit`) bypass Rule A′ on Feetech in all poses.
        for reason in [
            DisableProtectiveReason::Thermal,
            DisableProtectiveReason::ProcessExit,
        ] {
            for _ in 0..3 {
                drv.transport_mut().provide_rx(&rx_rb);
            }
            drv.disable_torque(DisableKind::DisableProtective { reason })
                .unwrap();
            let prot_tx = drv.transport_mut().take_tx();
            assert_eq!(
                count_feetech_torque_off_writes(&prot_tx),
                6,
                "Feetech DisableProtective({reason:?}) ({pose:?}) must send disable to all servos"
            );
        }
    }

    // -------------------------------------------------------------------------
    // 6. SimArmDriver (`DisableRequested` vs `DisableProtective`) × {AtRest, Raised, Stale}
    // -------------------------------------------------------------------------
    for pose in ALL_POSES {
        let udp = UdpSocket::bind("127.0.0.1:0").unwrap();
        let peer_addr: SocketAddr = udp.local_addr().unwrap();
        udp.set_read_timeout(Some(Duration::from_millis(5))).unwrap();

        let target_q = if pose == PoseCase::Raised {
            vec![0.0, 0.40, 0.0, 0.0, 0.0, 0.0, 0.0]
        } else {
            vec![0.0; 7]
        };
        let disable_cmds = Arc::new(Mutex::new(Vec::<u64>::new()));
        let send_state = Arc::new(AtomicBool::new(true));
        let stop_peer = Arc::new(AtomicBool::new(false));
        let peer_thread = {
            let disable_cmds = Arc::clone(&disable_cmds);
            let send_state = Arc::clone(&send_state);
            let stop_peer = Arc::clone(&stop_peer);
            let target_q = target_q.clone();
            std::thread::spawn(move || {
                let mut buf = [0u8; 4096];
                let mut seq = 0u64;
                let mut ack = 0u64;
                let mut enable_seq = 0u64;
                let mut hello_nonce = None;
                let mut enabled = true;
                let mut client: Option<SocketAddr> = None;
                let mut last_tx = Instant::now() - Duration::from_secs(1);
                while !stop_peer.load(Ordering::Relaxed) {
                    if let Ok((n, src)) = udp.recv_from(&mut buf) {
                        client = Some(src);
                        if let Ok(cmd) = serde_json::from_slice::<SimCommand>(&buf[..n]) {
                            if cmd.kind == "hello" { hello_nonce = Some(cmd.seq); }
                            if cmd.kind == "cmd" && cmd.seq > ack && cmd.session == Some(1) && cmd.writer_id == Some(1) {
                                ack = cmd.seq;
                                if cmd.enable.is_some() { enable_seq = cmd.seq; }
                                if cmd.enable == Some(false) {
                                    disable_cmds.lock().unwrap().push(cmd.seq);
                                    enabled = false;
                                } else if cmd.enable == Some(true) {
                                    enabled = true;
                                }
                            }
                        }
                    }
                    if send_state.load(Ordering::Relaxed) && last_tx.elapsed() >= Duration::from_millis(5) {
                        if let Some(dst) = client {
                            seq += 1;
                            let reply = SimState {
                                v: 2,
                                kind: "state".into(),
                                session: 1,
                                writer_id: 1,
                                hello_nonce,
                                seq,
                                applied_seq: ack,
                                enable_seq,
                                modes: vec![armd::sim_driver::SimMode::PosVel; 7],
                                mode_seq: vec![0; 7],
                                enabled,
                                q: target_q.clone(),
                                dq: vec![0.0; 7],
                                tau: vec![0.0; 7],
                                temp: vec![30.0; 7],
                                loads: None,
                                t: 0.0,
                            };
                            let bytes = serde_json::to_vec(&reply).unwrap();
                            let _ = udp.send_to(&bytes, dst);
                            last_tx = Instant::now();
                        }
                    }
                }
            })
        };

        let mut sim = SimArmDriver::connect(&peer_addr.to_string(), 7).unwrap();
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        for i in 0..6 {
            arm_joints[i] = i;
        }
        sim.set_stopped_disable_gate(StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 6,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });

        // Wait for fresh feedback packet from peer.
        let mut got_fb = false;
        for _ in 0..100 {
            let _ = sim.read_joint_states();
            if sim.is_feedback_valid() {
                got_fb = true;
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(got_fb, "sim peer did not deliver initial feedback");

        if pose == PoseCase::Stale {
            send_state.store(false, Ordering::Relaxed);
            std::thread::sleep(Duration::from_millis(120));
        }
        disable_cmds.lock().unwrap().clear();

        let req_res = sim.begin_disable_torque(DisableKind::DisableRequested {
            started_at: Instant::now(),
        });
        std::thread::sleep(Duration::from_millis(25));
        let req_count = disable_cmds.lock().unwrap().len();
        match pose {
            PoseCase::AtRest => {
                assert!(req_res.is_ok(), "Sim DisableRequested at rest failed: {req_res:?}");
                assert_eq!(req_count, 1, "Sim DisableRequested at rest must transmit enable=false");
            }
            PoseCase::Raised | PoseCase::Stale => {
                assert!(
                    matches!(req_res, Err(armd::driver::ArmDriverError::TorqueOffWouldDrop)),
                    "Sim DisableRequested ({pose:?}) must refuse with TorqueOffWouldDrop, got {req_res:?}"
                );
                assert_eq!(
                    req_count, 0,
                    "Sim DisableRequested ({pose:?}) must transmit ZERO UDP disable commands"
                );
            }
        }

        // Protective reasons (`Thermal`, `ProcessExit`) bypass Rule A′ on SimArmDriver across all poses.
        for reason in [
            DisableProtectiveReason::Thermal,
            DisableProtectiveReason::ProcessExit,
        ] {
            disable_cmds.lock().unwrap().clear();
            sim.begin_disable_torque(DisableKind::DisableProtective { reason })
                .unwrap();
            let mut seen = false;
            for _ in 0..40 {
                if !disable_cmds.lock().unwrap().is_empty() {
                    seen = true;
                    break;
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(
                seen,
                "Sim DisableProtective({reason:?}) ({pose:?}) must transmit UDP disable command"
            );
        }

        stop_peer.store(true, Ordering::Relaxed);
        let _ = peer_thread.join();
    }

    // -------------------------------------------------------------------------
    // 7. Protective reasons (`Thermal`, `ProcessExit`) on Damiao × {AtRest, Raised, Stale}
    // -------------------------------------------------------------------------
    for reason in [
        DisableProtectiveReason::Thermal,
        DisableProtectiveReason::ProcessExit,
    ] {
        for pose in ALL_POSES {
            let (mut inner, bus, clock) = make_driver_rig();
            enable_torque_admitted(&mut inner).unwrap();
            inner.apply_stop_policy(StopPolicy::EStopLatch);
            bus.with(|s| {
                s.follow_commands = false;
                s.rx.clear();
                s.pending.clear();
                if pose == PoseCase::Raised {
                    s.motors[1].q = 0.50;
                }
                s.push_all_feedback();
            });
            inner.tick(0.02);
            if pose == PoseCase::Stale {
                clock.advance(Duration::from_millis(120));
            }
            bus.clear_log();
            {
                let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
                drv.begin_disable_torque(DisableKind::DisableProtective { reason })
                    .unwrap();
            }
            assert_eq!(
                count_damiao_disables(&bus),
                7,
                "Damiao DisableProtective({reason:?}) ({pose:?}) must transmit all 7 disable frames"
            );
        }
    }
}

/// Partial enable at a raised pose followed by a post-enable validation failure (both
/// `read_res.is_err()` and `!is_feedback_valid() / enable_state != Enabled` branches while
/// safety is still `Idle`) MUST route through the unified reducer's `FailedHold` transition:
/// 0 disable frames transmitted, motors remain holding at measured poses, and non-recoverable
/// `ENABLE_FAILED` is latched.
#[test]
fn partial_enable_at_raised_pose_then_validation_failure_enters_failed_hold_and_non_recoverable_enable_failed() {
    use armd::driver::{ArmDriverError, DisableKind, JointTarget, StoppedDisableGate};
    use armd::model::JointState;
    use std::sync::atomic::AtomicBool;

    struct EnableFinishFailWrapper {
        inner: DamiaoArmDriver<FakeBus>,
        bus: FakeBus,
        fail_read_err: bool,
        post_enable_armed: bool,
        in_post_enable: bool,
    }

    impl ArmDriver for EnableFinishFailWrapper {
        fn capabilities(&self) -> armd::driver::DriverCapabilities {
            self.inner.capabilities()
        }
        fn enable_state(&self) -> EnableState {
            self.inner.enable_state()
        }
        fn has_driver_fresh_position_api(&self) -> bool {
            self.inner.has_driver_fresh_position_api()
        }
        fn fresh_measured_position_for(&self, joint: usize, max_age: Duration) -> Option<f32> {
            self.inner.fresh_measured_position_for(joint, max_age)
        }
        fn write_measured_hold_masked(
            &mut self,
            hold_mask: u64,
            targets: &[JointTarget],
        ) -> Result<armd::driver::HoldPassReport, ArmDriverError> {
            self.inner.write_measured_hold_masked(hold_mask, targets)
        }
        fn has_any_joint_enabled(&self) -> bool {
            self.inner.has_any_joint_enabled()
        }
        fn has_known_partial_enable(&self) -> bool {
            self.inner.has_known_partial_enable()
        }
        fn clock_now(&self) -> Instant {
            self.inner.clock_now()
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            self.inner.feedback_ages()
        }
        fn feedback_instants(&self) -> Vec<Option<Instant>> {
            self.inner.feedback_instants()
        }
        fn feedback_seqs(&self) -> Vec<u64> {
            self.inner.feedback_seqs()
        }
        fn feedback_queue_bounds(&self) -> Vec<Option<Instant>> {
            self.inner.feedback_queue_bounds()
        }
        fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
            self.inner.feedback_receive_instants()
        }
        fn is_feedback_valid(&self) -> bool {
            self.inner.is_feedback_valid()
        }
        fn fresh_joint_positions_into(
            &self,
            joints: &[usize],
            max_age: Duration,
            out: &mut [f32],
        ) -> bool {
            self.inner.fresh_joint_positions_into(joints, max_age, out)
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            self.inner.read_cached_joint_states_into(out)
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            if self.in_post_enable && self.fail_read_err {
                return Err(ArmDriverError::HardwareFault(
                    "injected post-enable read failure".into(),
                ));
            }
            self.inner.read_joint_states()
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.inner.write_joint_targets(targets)
        }
        fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
            if enabled && self.post_enable_armed {
                // Partially enable J1..J6 via the real Damiao handshake (J7 stays silent) so
                // motors 1..6 are physically enabled (`0x1`) at the raised pose with causal
                // per-motor evidence recorded, then return `Ok(())` so the unified enable reducer
                // enters `step_enable_validate` while `safety.state()` is STILL `Idle`.
                let _ = self.inner.begin_torque(true)?;
                // Advance past the 20 ms E1/S1 causal settle window and deliver K=3 consecutive
                // post-settle state-1 samples spanning >= 2 ticks (>= 20 ms, S2) so J1..J6
                // establish causal `OnConfirmed` evidence before `step_enable_validate`.
                for step in 0..3 {
                    self.bus.with(|s| {
                        if let Some(c) = &s.clock {
                            c.advance(if step == 0 {
                                Duration::from_millis(22)
                            } else {
                                Duration::from_millis(10)
                            });
                        }
                        for j in 0..6 {
                            s.motors[j].state_override = None;
                            s.motors[j].enabled = true;
                            s.push_feedback(j);
                        }
                    });
                    let dl = self.inner.clock_now() + Duration::from_millis(5);
                    let _ = self.inner.poll_torque(dl);
                }
                self.inner.abort_enable();
                self.in_post_enable = true;
                return Ok(());
            }
            self.inner.set_torque(enabled)
        }
        fn disable_torque(&mut self, kind: DisableKind) -> Result<(), ArmDriverError> {
            self.inner.disable_torque(kind)
        }
        fn set_stopped_disable_gate(&mut self, gate: StoppedDisableGate) { self.inner.set_stopped_disable_gate(gate); }
        fn set_abort_flag(&mut self, flag: Arc<AtomicBool>) { self.inner.set_abort_flag(flag); }
        armd::ext_accessors!(tx, joint_mode);
    }
    impl armd::driver::BoundedTxExt for EnableFinishFailWrapper {
        fn drop_pending_holds_outside_mask(&mut self, hold_mask: u64) {
            self.inner.drop_pending_holds_outside_mask(hold_mask);
        }
    }
    impl armd::driver::JointModeExt for EnableFinishFailWrapper {
        fn joint_hold_mode_verified(&self, joint: usize) -> bool { self.inner.joint_hold_mode_verified(joint) }
    }

    for fail_read_err in [true, false] {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits(), clock.clone());
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits())
            .unwrap();
        dm.read_joint_states().unwrap();
        dm.check_mapping_ranges();
        // Advance past 100 ms so silent J7's startup feedback is genuinely stale before enable.
        clock.advance(Duration::from_millis(120));
        // Start with Unknown prior state at raised pose q = 0.40 (J1..J6 status 0x8, J7 silent).
        bus.with(|s| {
            s.follow_commands = false;
            s.rx.clear();
            s.pending.clear();
            s.motors[6].silent = true;
            for j in 0..6 {
                s.motors[j].enabled = false;
                s.motors[j].state_override = Some(0x8);
                s.motors[j].q = 0.40;
                s.push_feedback(j);
            }
        });
        dm.read_joint_states().unwrap();
        assert_eq!(dm.enable_state(), EnableState::Unknown);

        let wrapper = EnableFinishFailWrapper {
            inner: dm,
            bus: bus.clone(),
            fail_read_err,
            post_enable_armed: true,
            in_post_enable: false,
        };
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(wrapper));
        inner.lease_enabled = false;
        assert_eq!(*inner.safety.state(), SafetyState::Idle);

        bus.clear_log();
        let err = enable_torque_admitted(&mut inner).unwrap_err();
        assert!(
            matches!(err, SafetyError::FeedbackUnavailable),
            "fail_read_err={fail_read_err}: expected FeedbackUnavailable, got {err:?}"
        );

        // 1. ZERO disable frames transmitted to any enabled motor (J1..J6)!
        let disable_frames_to_enabled: Vec<u32> = bus
            .tx_log()
            .iter()
            .filter(|f| f.data == damiao::CMD_DISABLE && (1..=6).contains(&f.id))
            .map(|f| f.id)
            .collect();
        assert!(
            disable_frames_to_enabled.is_empty(),
            "fail_read_err={fail_read_err}: rollback while Idle at raised pose MUST NOT send disable frames to enabled motors, got {disable_frames_to_enabled:?}"
        );

        // 2. Enabled motors remain physically enabled & holding at raised pose!
        assert!(bus.with(|s| (0..6).all(|j| s.motors[j].enabled)));
        assert!(inner.is_torqued);
        assert!(!inner.disable_pending);
        for j in 0..6 {
            assert!(
                (inner.commanded_positions[j] - 0.40).abs() < 0.02,
                "fail_read_err={fail_read_err}: holding commanded_positions[{j}] must stay at raised pose ~0.40, got {}",
                inner.commanded_positions[j]
            );
        }

        // 3. Non-recoverable `ENABLE_FAILED` with per-joint torque and hold status explains the
        //    failure and enters FailedHold.
        assert_eq!(
            inner.enable_lifecycle(),
            armd::supervisor::EnableLifecycle::FailedHold,
            "fail_read_err={fail_read_err}: post-enable validation failure must enter FailedHold"
        );
        assert!(
            matches!(inner.safety.state(), SafetyState::Fault(_)),
            "fail_read_err={fail_read_err}: must latch Fault, got {:?}",
            inner.safety.state()
        );
        let fault = inner.safety.fault().expect("ENABLE_FAILED fault expected");
        assert_eq!(
            fault.code,
            FaultCode::EnableFailed,
            "fault code must be EnableFailed"
        );
        assert!(
            !inner.safety.recoverable(),
            "ENABLE_FAILED must be non-recoverable"
        );
        assert!(
            !fault.recoverable,
            "observation fault.recoverable must be false"
        );
        assert!(
            fault.message.contains("J1:queued") && fault.message.contains("J7:unheld(no_fresh_fb)"),
            "ENABLE_FAILED message must include per-joint hold status: {}",
            fault.message
        );

        // 4. Holding targets are sent to all motors with fresh feedback on tick() while in
        //    FailedHold, and explicit `clear_fault()` succeeds AT THE RAISED POSE (keeping motors
        //    holding) once all 7 motors respond with fresh feedback!
        if !fail_read_err {
            bus.with(|s| {
                s.motors[6].silent = false;
                s.rx.clear();
                s.pending.clear();
                for j in 0..7 {
                    s.motors[j].state_override = None;
                }
            });
            bus.clear_log();
            clock.advance(Duration::from_millis(25));
            bus.with(|s| s.push_all_feedback());
            inner.tick(0.02);
            let hold_frames: Vec<u32> = bus
                .tx_log()
                .iter()
                .filter(|f| f.id >= 0x101 && f.id <= 0x107)
                .map(|f| f.id)
                .collect();
            assert_eq!(
                hold_frames.len(),
                7,
                "tick() while in FailedHold must send hold targets to all 7 OnConfirmed/Unknown motors with fresh feedback, got {hold_frames:?}"
            );
            assert!(bus.with(|s| (0..6).all(|j| s.motors[j].enabled)));

            // Explicit `clear_fault()` succeeds while raised without dropping torque!
            clock.advance(Duration::from_millis(10));
            bus.with(|s| s.push_all_feedback());
            let cleared = inner
                .clear_fault()
                .expect("ENABLE_FAILED must be clearable via explicit clear_fault while raised");
            assert_eq!(cleared, SafetyState::Idle);
            assert!(inner.is_torqued, "arm stays holding after clear_fault at raised pose");
            assert_eq!(inner.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        }
    }
}

/// Round 6 (Decision 1): enforce at source level that ONLY thermal trip and process-exit/panic
/// paths construct `DisableProtective`, and ZERO already-off bypass mechanisms remain in `src/`.
///
/// Threat model: guards against accidental regressions in ordinary code, not adversarial source;
/// no new parser dependency.
#[test]
fn only_thermal_and_process_exit_construct_disable_protective_and_no_already_off_bypasses_exist() {
    use std::path::Path;

    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let src_dir = manifest_dir.join("src");
    let mut files = Vec::new();
    source_scan::collect_rs_files(&src_dir, &mut files);

    let forbidden = [
        "EnableRollbackProven", "prior_proven_off", "motor_freshly_physically_off",
        "all_motors_watchdog_expired_or_disabled", "EnableRollbackHeld", "ENABLE_ROLLBACK_HELD",
        "sync_torque_state_after_stop", "all_motors_confirmed_off_after_enable_writes",
        "apply_refused_enable_rollback", "enable_failed_budgeted", "last_enable_write_seq",
        "OffConfirmed", "OnConfirmed", "MotorTorqueEvidence", "DisableConfirm", "DAMIAO_DISABLE_CONFIRM",
    ];
    let assert_disable_protective = |src_files: &[(String, String)]| {
        let (corpus, test_only) = source_scan::build_production_corpus(src_files);
        assert!(source_scan::assert_split_test_only_files(&test_only, "src/") >= 6);
        for (rel, full) in src_files {
            if test_only.contains(rel) {
                continue;
            }
            for needle in forbidden {
                assert!(!full.contains(needle), "forbidden already-off symbol `{needle}` found in {rel}");
            }
        }
        let mut protective_constructions: Vec<(String, usize, String)> = Vec::new();
        for (rel, prod_cleaned) in &corpus {
            let prod: Vec<(usize, &str)> = prod_cleaned
                .lines()
                .enumerate()
                .map(|(idx, line)| (idx + 1, line))
                .collect();
            for (pos, &(line_no, line)) in prod.iter().enumerate() {
                let trimmed = line.trim();
                if trimmed.is_empty() {
                    continue;
                }
                // FeetechEnableVerification: a just-enabled Feetech servo failed goal readback or moved away
                // uncommanded (2026-12-02 J4 runaway); cutting torque at once is the third explicit exception.
                if trimmed.contains("DisableProtectiveReason::Thermal")
                    || trimmed.contains("DisableProtectiveReason::ProcessExit")
                    || trimmed.contains("DisableProtectiveReason::FeetechEnableVerification")
                {
                    protective_constructions.push((rel.clone(), line_no, trimmed.to_string()));
                }
                if trimmed.contains("DisableProtective {")
                    && !trimmed.starts_with("DisableProtective {")
                    && !trimmed.contains("=>")
                    && !trimmed.contains("matches!(")
                    && !trimmed.contains("DisableProtective { .. }")
                {
                    let is_allowed_passthrough = (rel == "src/driver/can_servo/torque.rs"
                        && trimmed == "TxKind::DisableProtective { reason }")
                        || (rel == "src/sim_driver.rs"
                            && trimmed == "SendGate::DisableProtective { reason }");
                    if !is_allowed_passthrough && !trimmed.contains("DisableProtectiveReason::") {
                        let next = prod.get(pos + 1).map(|(_, l)| l.trim()).unwrap_or("");
                        assert!(
                            next.contains("DisableProtectiveReason::Thermal")
                                || next.contains("DisableProtectiveReason::ProcessExit")
                                || next.contains("DisableProtectiveReason::FeetechEnableVerification"),
                            "unexpected DisableProtective construction at {rel}:{line_no}: `{trimmed}` / `{next}`"
                        );
                    }
                }
            }
        }
        let mut actual: Vec<(String, &'static str)> = protective_constructions
            .iter()
            .map(|(rel, _, line)| {
                (
                    rel.clone(),
                    if line.contains("DisableProtectiveReason::Thermal") {
                        "Thermal"
                    } else if line.contains("DisableProtectiveReason::FeetechEnableVerification") {
                        "FeetechEnableVerification"
                    } else {
                        "ProcessExit"
                    },
                )
            })
            .collect();
        actual.sort();
        let mut expected: Vec<(String, &'static str)> = vec![
            ("src/driver/bus_servo/feetech/rt/goal_protection.rs".to_string(), "FeetechEnableVerification"),  // construction
            ("src/driver/bus_servo/feetech/rt/goal_protection.rs".to_string(), "FeetechEnableVerification"), // matches! pattern in rt_goal_protection_pending
            ("src/driver/bus_servo/feetech/rt/shutdown_rest.rs".to_string(), "ProcessExit"),
            ("src/driver/can_servo/engine/recovery.rs".to_string(), "ProcessExit"),
            ("src/rt_core/safe_hold/mod.rs".to_string(), "Thermal"),
            ("src/supervisor/driver_transitions/mod.rs".to_string(), "ProcessExit"),
            ("src/supervisor/driver_transitions/panic_disable.rs".to_string(), "ProcessExit"),
            ("src/supervisor/motion.rs".to_string(), "Thermal"),
            ("src/supervisor/shutdown_park.rs".to_string(), "ProcessExit"),
        ];
        expected.sort();
        assert_eq!(
            actual, expected,
            "ONLY thermal trip and process-exit/panic paths may construct DisableProtective; found: {protective_constructions:#?}"
        );
    };

    let src_files: Vec<(String, String)> = files
        .iter()
        .map(|path| {
            let rel = path.strip_prefix(manifest_dir).unwrap().to_string_lossy().replace('\\', "/");
            (rel, std::fs::read_to_string(path).unwrap())
        })
        .collect();
    assert_disable_protective(&src_files);

    // Negative fixtures:
    // 1. Split-line ungated `#[path = "..."]` + `mod ...;`
    let mut bad_split_path = src_files.clone();
    bad_split_path.push(("src/driver/leak_mod.rs".into(), "#[\n  path =\n    \"tx_chokepoint_tests.rs\"\n]\nmod\n  leak\n;".into()));
    assert!(std::panic::catch_unwind(|| assert_disable_protective(&bad_split_path)).is_err(), "must reject split-line ungated #[path] include");
    // 2. `#[cfg_attr(any(), cfg(test))]` gate counts as production
    let mut bad_cfg_attr = src_files.clone();
    bad_cfg_attr.push(("src/driver/leak_cfg_attr.rs".into(), "#[cfg_attr(any(), cfg(test))]\n#[path = \"tx_chokepoint_tests.rs\"]\nmod leak;".into()));
    assert!(std::panic::catch_unwind(|| assert_disable_protective(&bad_cfg_attr)).is_err(), "must treat #[cfg_attr(any(), cfg(test))] as production");
    // 3. `/* { */` inside a `#[cfg(test)] mod` must NOT hide following production code
    let mut bad_comment_brace = src_files.clone();
    bad_comment_brace.push(("src/driver/can_servo/brace_hide.rs".into(), "#[cfg(test)]\nmod t {\n    /* { */\n}\nfn sneaky() { let _ = DisableKind::DisableProtective { reason: DisableProtectiveReason::Thermal }; }".into()));
    assert!(std::panic::catch_unwind(|| assert_disable_protective(&bad_comment_brace)).is_err(), "/* {{ */ inside #[cfg(test)] mod must not hide following production DisableProtective");
    // 4. Extra DisableProtective in `src/driver/**`
    let mut bad = src_files.clone();
    bad.push(("src/driver/can_servo/injected_dp.rs".into(), "fn sneaky() { let _ = DisableKind::DisableProtective { reason: DisableProtectiveReason::Thermal }; }".into()));
    assert!(std::panic::catch_unwind(|| assert_disable_protective(&bad)).is_err(), "must reject extra DisableProtective in src/driver/**");
    // 5. Unlisted DisableProtective passthrough in `src/driver/**`
    let mut bad_pt = src_files;
    bad_pt.push(("src/driver/bus_servo/injected_dp.rs".into(), "fn sneaky(reason: DisableProtectiveReason) { let _ = TxKind::DisableProtective { reason }; }".into()));
    assert!(std::panic::catch_unwind(|| assert_disable_protective(&bad_pt)).is_err(), "must reject unlisted DisableProtective passthrough in src/driver/**");
}
