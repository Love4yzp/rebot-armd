
/// Coordinator decision (round 4) + Rule A′ (2026-11-24): clear_fault at the resting pose recovers
/// under operator control: clear-error to the faulted motor, a fenced disable of every motor
/// confirmed per motor, then Idle with torque off and the MIT group reset; no MIT or POS_VEL
/// target frame after the loss.
#[test]
fn mit_expiry_recovery_clears_to_idle_with_torque_off() {
    let (mut inner, bus, clock) = expired_after_loss_at_rest();
    let msg = inner.safety.fault().unwrap().message;
    assert!(msg.contains("torque off"), "the fault must say the recovery turns torque off: {msg}");
    bus.clear_log();
    let mut ok = None;
    for _ in 0..6 {
        match inner.clear_fault_confirmed(true) { Ok(s) => { ok = Some(s); break; } Err(_) => { clock.advance(std::time::Duration::from_millis(120)); inner.tick(DT); } }
    }
    assert!(ok.is_some(), "no recovery: {:?}", inner.clear_fault_confirmed(true));
    assert!(matches!(inner.safety.state(), armd::SafetyState::Idle), "{:?}", inner.safety.state());
    assert!(!inner.is_torqued);
    assert!(bus.with(|s| s.motors.iter().all(|m| !m.enabled)), "every motor disabled");
    let log = bus.tx_log();
    assert!(log.iter().any(|f| f.id == 4 && f.data == damiao::CMD_CLEAR_FAULTS), "clear-error to J4");
    assert!(motion_frames(&log).is_empty(), "motion frames during the recovery: {:?}", motion_frames(&log));
    assert_eq!(inner.mit.owner, mit::MitOwner::Off);
    assert!(inner.tracking.last_issued_positions.is_none());
    assert!(inner.calibration.as_ref().unwrap().mit_record().unwrap().unwrap().invalidated.is_none(), "record untouched");
}

/// A motor that never confirms the disable keeps the fault latched and is named; no retry loop.
#[test]
fn mit_expiry_recovery_keeps_the_fault_when_a_motor_does_not_confirm() {
    let (mut inner, bus, clock) = expired_after_loss_at_rest();
    bus.with(|s| s.motors[1].no_feedback = true); // J2 answers nothing any more
    let mut last = None;
    for _ in 0..4 {
        let r = inner.clear_fault_confirmed(true);
        assert!(r.is_err(), "cleared without J2's confirmation");
        last = r.err().map(|e| e.to_string());
        clock.advance(std::time::Duration::from_millis(120));
        inner.tick(DT);
    }
    assert!(last.as_deref().is_some_and(|m| m.contains("J2")), "{last:?}");
    assert!(inner.safety.state().is_stopped());
    let disables = bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count();
    assert!(disables < 60, "retry loop: {disables} disable frames");
}

fn recovery_commands(log: &[armd::transport::CanFrame]) -> usize {
    log.iter().filter(|f| (1..=7).contains(&f.id) && [damiao::CMD_DISABLE, damiao::CMD_CLEAR_FAULTS].contains(&f.data)).count()
}

/// Round 6, #1b: at the resting pose, without the explicit confirmation the expiry recovery is
/// refused with a specific code and a message that every joint loses torque; nothing but
/// read-only polls goes out.
#[test]
fn mit_expiry_recovery_needs_the_operator_confirmation() {
    let (mut inner, bus, _clock) = expired_after_loss_at_rest();
    // the full log since the loss: only read-only polls, no recovery command, no motion
    let start = bus.tx_log().len();
    let e = inner.clear_fault_confirmed(false).unwrap_err();
    let (code, msg) = match &e { armd::ArmError::Rejected { code, message, .. } => (code.clone(), message.clone()), other => (String::new(), other.to_string()) };
    assert_eq!(code, "MIT_RECOVERY_CONFIRM_REQUIRED", "{e}");
    assert!(msg.contains("torque off on every joint") && msg.to_lowercase().contains("support"), "{msg}");
    let log = bus.tx_log();
    assert_eq!(recovery_commands(&log), 0, "recovery commands without confirmation");
    assert!(
        log.iter().all(|f| f.id != 4 && f.id != 0x104),
        "MIT joint J4 must receive zero frames: {:?}",
        log
    );
    assert!(log[start..].iter().all(|f| f.id == 0x7FF && f.data[2] == 0xCC), "{:?}", &log[start..]);
    assert!(inner.safety.state().is_stopped());
}

/// Round 6, #1a: the trigger is evaluated from fresh feedback read for the request: stale feedback
/// refuses with no recovery command; fresh feedback that no longer shows the expiry state (here
/// every motor disabled, no error) takes the ordinary clear path instead of the recovery.
#[test]
fn mit_expiry_recovery_reads_fresh_feedback_first() {
    // stale: no motor answers the fresh read
    let (mut inner, bus, _clock) = expired_after_loss_at_rest();
    bus.with(|s| for m in s.motors.iter_mut() { m.silent = true; });
    bus.clear_log();
    assert!(inner.clear_fault_confirmed(true).is_err());
    assert_eq!(recovery_commands(&bus.tx_log()), 0, "recovery command on stale feedback");
    assert!(inner.safety.state().is_stopped());
    // the cache says expiry, the motors now report: all disabled, no error
    let (mut inner, bus, _clock) = expired_after_loss_at_rest();
    bus.with(|s| for m in s.motors.iter_mut() { m.enabled = false; m.state_override = None; });
    bus.clear_log();
    let _ = inner.clear_fault_confirmed(true);
    assert_eq!(recovery_commands(&bus.tx_log()), 0, "recovery ran although fresh feedback shows no expiry");
}

/// Round 6, #2: an E-stop that arrives mid-recovery aborts remaining CAN TX at `pre_tx_gate`
/// (preserving the `MIT_LOST` fault while motors remain enabled) and latches `EStop`, so the
/// subsequent completion of recovery lands in `EStop` rather than `Idle`.
#[test]
fn mit_expiry_recovery_honours_an_estop_arriving_mid_recovery() {
    let (mut inner, bus, _clock) = expired_after_loss_at_rest();
    let (count, latched) = (inner.requested_estop_count.clone(), inner.e_stop_latched.clone());
    bus.with(|s| s.on_disable = Some(std::sync::Arc::new(move || {
        count.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        latched.store(true, std::sync::atomic::Ordering::SeqCst);
    })));
    let r = inner.clear_fault_confirmed(true);
    assert!(r.is_err(), "the recovery reported success with an E-stop pending: {r:?}");
    assert!(inner.e_stop_latched.load(Ordering::SeqCst));
    assert!(inner.safety.has_latched_fault_kind(armd::FaultKind::Estop));
    assert!(inner.safety.state().is_stopped());

    // Once the remaining motors are disabled through a fresh recovery call, the fault resolves
    // into `SafetyState::EStop` (never `Idle`).
    bus.with(|s| { s.on_disable = None; s.push_all_feedback(); });
    let r2 = inner.clear_fault_confirmed(true);
    assert!(r2.is_err(), "second clear must still return EStopActive: {r2:?}");
    assert_eq!(*inner.safety.state(), armd::SafetyState::EStop, "{:?}", inner.safety.state());
}

/// Round 6, #3: during `PosVelHandback` (`ModeSwitchRecovery::FailClosed`), the pre-switch
/// MIT hold frame's `tau_ff` slews from `last_ff` within 15 N·m/s (`15 * dt`), and when the
/// forward write gets a wrong acknowledgement (`WriteAckMismatch`), `PosVelHandback` fails closed
/// (`Ambiguous` -> `MitOwner::Lost`, `BusLoss`) without emitting an unslewed MIT frame or rolling
/// back via dual-format `CTRL_MODE_MIT`.
#[test]
fn mit_rollback_tau_is_the_slew_reference_of_the_next_frame() {
    let mut cfg = mit_config_j4();
    { let j4 = &mut cfg.joint_tracking.as_mut().unwrap().joints[3]; j4.effort_limit_nm = 0.6; }
    let (mut inner, bus) = active_rig(cfg, 0.0);
    let qc = inner.commanded_positions[3];
    // the joint sits 33 mrad above its command: pd ~ -0.4 N·m, tau_ff held up at -L - pd ~ -0.2
    bus.with(|s| { s.follow_commands = false; s.motors[3].v = 0.0; });
    for d in [0.01_f32, 0.02, 0.0333, 0.0333, 0.0333, 0.0333] {
        bus.with(|s| { s.motors[3].q = qc + d; s.push_all_feedback(); });
        inner.tick(DT);
    }
    assert!(inner.mit_active() && !inner.safety.state().is_stopped(), "{:?}", inner.safety.fault());
    bus.clear_log();
    // the forward hand back gets a wrong acknowledgement once; PosVelHandback uses FailClosed so
    // an unexpected write ACK escalates to Ambiguous (MitOwner::Lost, BusLoss) after sending the
    // slewed MIT hold frame
    bus.with(|s| s.motors[3].ack_value_override_once = Some(99));
    inner.apply_stop_policy(armd::StopPolicy::NormalUnload);
    for _ in 0..10 {
        bus.with(|s| s.push_all_feedback());
        inner.tick(DT);
        if inner.mit.owner == mit::MitOwner::Lost {
            break;
        }
    }
    assert_eq!(inner.mit.owner, mit::MitOwner::Lost, "{:?}", inner.mit.handover_error);
    assert_eq!(inner.safety.fault().map(|f| f.code), Some(armd::FaultCode::HardwareFault));
    assert!(
        !bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data == damiao::build_set_control_mode_frame(4, damiao::CTRL_MODE_MIT).data),
        "FailClosed PosVelHandback must never write CTRL_MODE_MIT rollback"
    );
    // subsequent ticks while joint moves further do not emit unchecked MIT frames after loss
    let frames_before = mit_frames(&bus.tx_log(), 4).len();
    for _ in 0..3 { bus.with(|s| { s.motors[3].q = qc + 0.0417; s.push_all_feedback(); }); inner.tick(DT); }
    let lsb_t = 20.0 / 4095.0;
    let frames = mit_frames(&bus.tx_log(), 4);
    assert_eq!(frames.len(), frames_before, "no MIT frame emitted after MitOwner::Lost");
    assert!(frames.len() >= 2, "{frames:?}");
    for w in frames.windows(2) {
        assert!((w[1].4 - w[0].4).abs() <= 15.0 * DT as f32 + lsb_t + 1e-4, "tau_ff stepped {} -> {} (frames {frames:?})", w[0].4, w[1].4);
    }
}

/// Round 7: a clear_fault inside the post-trip quiet period (>= 250 ms, 2 x measured expiry)
/// sends nothing at all and is refused with MIT_QUIET_PERIOD; after it the fresh read proceeds.
#[test]
fn mit_clear_inside_the_quiet_period_sends_nothing() {
    let (mut inner, bus, clock) = active_rig_clocked(mit_config_j4(), 0.0);
    bus.with(|s| s.fail_tx_after = Some(3));
    inner.tick(DT);
    assert_eq!(inner.mit.owner, mit::MitOwner::Lost);
    bus.with(|s| s.fail_tx_after = None);
    bus.clear_log();
    let e = inner.clear_fault_confirmed(false).unwrap_err();
    let code = match &e { armd::ArmError::Rejected { code, .. } => code.clone(), other => other.to_string() };
    assert_eq!(code, "MIT_QUIET_PERIOD", "{e}");
    assert!(e.to_string().contains("ms"), "{e}");
    assert!(bus.tx_log().is_empty(), "frames inside the quiet period: {:?}", bus.tx_log());
    clock.advance(std::time::Duration::from_millis(300));
    inner.tick(DT);
    let r = inner.clear_fault_confirmed(false);
    let polls = bus.tx_log().iter().filter(|f| f.id == 0x7FF && f.data[2] == 0xCC).count();
    assert!(polls > 0, "no fresh read after the quiet period: {r:?}");
    assert!(motion_frames(&bus.tx_log()).is_empty(), "{:?}", bus.tx_log());
}

/// Torque-off round 2, item 1: MIT expiry recovery (`mit_recovery: "torque_off_all"`) is an
/// operator torque-off request, so away from the resting pose while any arm joint is still
/// enabled it MUST be refused with `TORQUE_OFF_WOULD_DROP` with NO override, sending no disable
/// or clear-error frames and leaving the fault record and epoch untouched.
#[test]
fn mit_expiry_recovery_refused_away_from_rest_with_torque_off_would_drop_no_override() {
    let (mut inner, bus, _clock) = expired_after_loss();
    bus.with(|s| {
        s.follow_commands = false;
        s.motors[1].q = 0.35;
        s.push_all_feedback();
    });
    inner.tick(DT);
    let epoch_before = inner.safety.epoch_id();
    let kinds_before = inner.safety.latched_fault_kinds();
    let fault_before = inner.safety.fault();
    bus.clear_log();

    // Even with explicit mit_recovery: "torque_off_all", raised arm is refused with TORQUE_OFF_WOULD_DROP.
    for confirmed in [false, true] {
        let err = inner.clear_fault_confirmed(confirmed).unwrap_err();
        match err {
            armd::ArmError::Safety(armd::safety::SafetyError::TorqueOffWouldDrop {
                joint: Some(ref j),
                position: Some(p),
                ..
            }) => {
                assert_eq!(j, "joint_2");
                assert!((p - 0.35).abs() < 0.02, "expected ~0.35 rad, got {p}");
            }
            other => panic!("expected TorqueOffWouldDrop (confirmed={confirmed}), got {other:?}"),
        }
    }
    assert_eq!(recovery_commands(&bus.tx_log()), 0, "no disable or clear-error frame may be sent");
    assert_eq!(inner.safety.epoch_id(), epoch_before);
    assert_eq!(inner.safety.latched_fault_kinds(), kinds_before);
    assert_eq!(inner.safety.fault(), fault_before);
    assert!(inner.is_torqued);
}

/// Round 6 (Decision 1): there is NO "already-off proof" bypass for MIT expiry recovery.
/// Even when fresh feedback reports every motor as disabled (`0`) or watchdog-expired (`0xD`),
/// MIT expiry recovery away from rest MUST be refused with `TORQUE_OFF_WOULD_DROP` and 0 recovery
/// frames; it succeeds ONLY at the rest pose with fresh feedback.
#[test]
fn mit_expiry_recovery_refuses_raised_even_when_all_motors_report_0_or_0xd_and_succeeds_at_rest() {
    // 1. Status 0x8 (overvoltage), mixed enabled, AND all 0/0xD at a raised pose MUST ALL be refused.
    for case in ["overvoltage_0x8", "j7_enabled", "all_0_or_0xd"] {
        let (mut inner, bus, _clock) = expired_after_loss();
        bus.with(|s| {
            s.follow_commands = false;
            s.motors[1].q = 0.35;
            match case {
                "overvoltage_0x8" => {
                    for (j, m) in s.motors.iter_mut().enumerate() {
                        m.enabled = false;
                        m.state_override = Some(if j == 2 { 0x8 } else { 0xD });
                    }
                }
                "j7_enabled" => {
                    for j in 0..6 {
                        s.motors[j].enabled = false;
                        s.motors[j].state_override = Some(0xD);
                    }
                    s.motors[6].enabled = true;
                    s.motors[6].state_override = Some(1);
                }
                "all_0_or_0xd" => {
                    for (j, m) in s.motors.iter_mut().enumerate() {
                        m.enabled = false;
                        m.state_override = Some(if j % 2 == 0 { 0xD } else { 0 });
                    }
                }
                _ => unreachable!(),
            }
            s.push_all_feedback();
        });
        inner.tick(DT);
        let epoch_before = inner.safety.epoch_id();
        bus.clear_log();
        let err = inner.clear_fault_confirmed(true).unwrap_err();
        assert!(
            matches!(
                err,
                armd::ArmError::Safety(armd::safety::SafetyError::TorqueOffWouldDrop {
                    joint: Some(ref j),
                    ..
                }) if j == "joint_2"
            ),
            "case={case}: raised MIT expiry recovery must refuse with TORQUE_OFF_WOULD_DROP, got {err:?}"
        );
        assert_eq!(recovery_commands(&bus.tx_log()), 0, "case={case}: zero recovery frames may be sent");
        assert_eq!(inner.safety.epoch_id(), epoch_before);
    }

    // 2. At rest with fresh K=3 feedback spanning >= 20 ms -> proceeds and clears to Idle with torque off.
    let (mut inner, bus, clock) = expired_after_loss();
    bus.with(|s| {
        s.follow_commands = false;
        for (j, m) in s.motors.iter_mut().enumerate() {
            m.q = 0.0;
            m.enabled = false;
            m.state_override = Some(if j % 2 == 0 { 0xD } else { 0 });
        }
    });
    for i in 0..3 {
        if i > 0 {
            clock.advance(std::time::Duration::from_millis(12));
        }
        bus.with(|s| s.push_all_feedback());
        inner.tick(DT);
    }
    let mut cleared = None;
    for _ in 0..6 {
        match inner.clear_fault_confirmed(true) {
            Ok(s) => {
                cleared = Some(s);
                break;
            }
            Err(_) => {
                clock.advance(std::time::Duration::from_millis(20));
                inner.tick(DT);
            }
        }
    }
    assert!(
        matches!(cleared, Some(armd::SafetyState::Idle)),
        "MIT recovery at rest with fresh feedback must clear to Idle, got: {:?}",
        inner.clear_fault_confirmed(true)
    );
    assert!(!inner.is_torqued);
}
