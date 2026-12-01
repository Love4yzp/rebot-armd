#![cfg(all(feature = "testing", not(target_arch = "wasm32")))]

use super::rt_contract_conformance::{Rig, assert_observed, zero_tx_allowance};

use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{
    ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, StopOutput, TorqueEvidence, TorqueReg,
};
use armd::driver::{
    ArmDriver, ArmDriverError, DisableKind, DisableProtectiveReason, JointTarget, TorqueOutcome,
    TorqueProgress,
};
use armd::sim_driver::{SimArmDriver, SimCommand, SimMode, SimState};

#[path = "../common/sim_bootstrap.rs"]
mod sim_bootstrap;

const DOF: usize = 3;

struct Peer {
    socket: UdpSocket,
    driver_addr: SocketAddr,
    state: SimState,
}

impl Peer {
    fn connect() -> (Self, SimArmDriver) {
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        socket
            .set_read_timeout(Some(Duration::from_millis(250)))
            .unwrap();
        let (driver, driver_addr) = sim_bootstrap::connect(&socket, DOF, 8);
        let peer = Self {
            socket,
            driver_addr,
            state: SimState {
                v: 2,
                kind: "state".into(),
                session: 8,
                writer_id: 1,
                hello_nonce: None,
                seq: 1,
                applied_seq: 0,
                enable_seq: 0,
                modes: vec![SimMode::PosVel; DOF],
                mode_seq: vec![0; DOF],
                enabled: false,
                q: vec![0.0; DOF],
                dq: vec![0.0; DOF],
                tau: vec![0.0; DOF],
                temp: vec![30.0; DOF],
                loads: None,
                t: 0.0,
            },
        };
        wait_until(|| driver.is_feedback_valid());
        (peer, driver)
    }

    fn publish(&self) {
        self.socket
            .send_to(&serde_json::to_vec(&self.state).unwrap(), self.driver_addr)
            .unwrap();
    }

    fn command(&self) -> (SimCommand, serde_json::Value) {
        let mut packet = [0u8; 4096];
        loop {
            let (n, _) = self.socket.recv_from(&mut packet).unwrap();
            let cmd: SimCommand = serde_json::from_slice(&packet[..n]).unwrap();
            if cmd.kind == "cmd" {
                return (cmd, serde_json::from_slice(&packet[..n]).unwrap());
            }
        }
    }
}

/// Wait until the feedback is older than `max_age` and no axis is reported fresh. A bare
/// `fresh_measured_position_for(..).is_none()` is also true when the RT `try_lock` on the receiver
/// state is contended (fail closed), which under load ends the wait while feedback is still fresh.
/// The peer publishes nothing after connect, so the age only grows.
fn wait_until_feedback_stale(driver: &SimArmDriver) {
    use armd::driver::STOPPED_DISABLE_FEEDBACK_MAX_AGE as MAX_AGE;
    wait_until(|| {
        driver
            .feedback_ages()
            .first()
            .copied()
            .flatten()
            .is_some_and(|age| age > MAX_AGE)
            && (0..DOF).all(|axis| driver.fresh_measured_position_for(axis, MAX_AGE).is_none())
    });
}

fn wait_until(mut condition: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_millis(500);
    while !condition() {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
}

impl Rig for SimArmDriver {
    fn adapter(&mut self) -> &mut dyn armd::driver::rt_contract::RtDriverExt {
        self.rt_ext_mut().unwrap()
    }

    fn now(&self) -> Instant {
        Instant::now()
    }

    fn attempted(&self) -> usize {
        self.test_owner_send_attempts()
    }
}

fn release(driver: &mut SimArmDriver, seq: u64, tx: u16, cutoff: Instant) {
    driver.rt_ext_mut().unwrap().begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: cutoff,
        rx_remaining: 0,
        tx_remaining: tx,
    });
}

fn end(driver: &mut SimArmDriver, tx: u16) {
    assert_eq!(
        driver.rt_ext_mut().unwrap().end_release(),
        ReleaseIoUsed {
            tx,
            rx: 0,
            rx_drained: true
        }
    );
}

fn hold() -> [JointTarget; DOF] {
    std::array::from_fn(|i| JointTarget::position(0.1 * i as f32))
}

#[test]
fn adapter_enforces_allowance_cutoff_backpressure_and_stop_priority() {
    let (peer, mut driver) = Peer::connect();
    driver.set_rt_mode(true);
    wait_until(|| driver.rt_writer_state() == armd::driver::RtWriterState::Confirmed);
    let bounds = driver.rt_ext().unwrap().rt_io_bounds();
    assert_eq!(
        (
            bounds.unit,
            bounds.max_rx_per_release,
            bounds.max_tx_per_release
        ),
        (IoUnit::UdpPacket, 0, 3)
    );
    for class in [
        ExemptTxClass::RequestedDisable,
        ExemptTxClass::ProtectiveDisable,
    ] {
        let bound = bounds.exempt_tx[class as usize];
        assert!(bound.may_cross_cutoff);
        assert_eq!(bound.max_attempts, 1);
    }

    let output = |driver: &mut SimArmDriver| {
        driver
            .rt_ext_mut()
            .unwrap()
            .write_stop_hold(&hold())
            .unwrap()
    };
    zero_tx_allowance(&mut driver, &hold());
    release(&mut driver, 2, 1, Instant::now());
    assert_eq!(output(&mut driver), StopOutput::Deferred { unsent_mask: 7 });
    end(&mut driver, 0);
    release(&mut driver, 3, 1, Instant::now() + Duration::from_secs(1));
    driver.test_defer_next_datagram();
    assert_eq!(output(&mut driver), StopOutput::Deferred { unsent_mask: 7 });
    end(&mut driver, 1);

    std::thread::sleep(Duration::from_millis(25));
    release(&mut driver, 4, 1, Instant::now() + Duration::from_secs(1));
    let keepalives_before = driver.owner_keepalives_sent();
    let mut received = Vec::with_capacity(DOF);
    driver
        .read_joint_states_budgeted(&mut received, Instant::now(), 0)
        .unwrap();
    assert_eq!(driver.owner_keepalives_sent(), keepalives_before);
    assert_eq!(output(&mut driver), StopOutput::Sent { mask: 7 });
    end(&mut driver, 1);
    assert_eq!(driver.owner_keepalives_sent(), keepalives_before);
    let (cmd, wire) = peer.command();
    assert_eq!(cmd.seq, 2, "only one preceding socket attempt");
    assert_eq!(cmd.enable, None);
    assert_eq!(wire["hold_targets"].as_array().unwrap().len(), DOF);

    release(&mut driver, 5, 1, Instant::now() + Duration::from_secs(1));
    let report = driver.write_measured_hold_masked(0b101, &hold()).unwrap();
    end(&mut driver, 1);
    assert!(report.sent_any);
    let (_, wire) = peer.command();
    assert!(wire["hold_targets"][1].is_null());
}

#[test]
fn adapter_disable_classes_each_get_one_attempt_past_cutoff() {
    let (mut peer, mut driver) = Peer::connect();
    configure_rest_pose(&mut driver);
    driver.set_rt_mode(true);
    wait_until(|| driver.rt_writer_state() == armd::driver::RtWriterState::Confirmed);

    peer.state.seq += 1;
    peer.state.q[0] = 0.2;
    peer.publish();
    wait_until(|| driver.fresh_measured_position_for(0, Duration::from_millis(200)) == Some(0.2));
    release(&mut driver, 1, 0, Instant::now());
    let requested = || DisableKind::DisableRequested {
        started_at: Instant::now(),
    };
    let attempts_before = driver.test_owner_send_attempts();
    assert!(matches!(
        driver.begin_disable_torque(requested()),
        Err(ArmDriverError::TorqueOffWouldDrop)
    ));
    assert_eq!(driver.test_owner_send_attempts(), attempts_before);
    let protective = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::Thermal,
    };
    // Thermal protection is allowed even while the fixture is away from rest.
    driver.begin_disable_torque(protective).unwrap();
    assert!(matches!(
        driver.begin_disable_torque(protective),
        Err(ArmDriverError::TxDeferred { .. })
    ));

    // Receive a real rest sample before spending the requested-disable allowance.
    peer.state.seq += 1;
    peer.state.q[0] = 0.0;
    peer.publish();
    wait_until(|| driver.fresh_measured_position_for(0, Duration::from_millis(200)) == Some(0.0));
    driver.begin_disable_torque(requested()).unwrap();
    assert!(matches!(
        driver.begin_disable_torque(requested()),
        Err(ArmDriverError::TxDeferred { .. })
    ));
    assert_eq!(driver.test_owner_send_attempts(), attempts_before + 2);
    end(&mut driver, 0);
    assert_eq!(peer.command().0.enable, Some(false));
    assert_eq!(peer.command().0.enable, Some(false));
}

fn configure_rest_pose(driver: &mut SimArmDriver) {
    let mut arm_joints = [0; armd::rt_core::mailbox::MAX_DOF];
    arm_joints[..DOF].copy_from_slice(&[0, 1, 2]);
    driver.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: DOF,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
}

#[test]
fn torque_evidence_requires_the_specific_applied_command_and_session() {
    let (mut peer, mut driver) = Peer::connect();
    let evidence = |driver: &SimArmDriver| {
        let mut out = [TorqueEvidence::UNKNOWN; DOF];
        assert_eq!(driver.rt_ext().unwrap().torque_evidence_into(&mut out), DOF);
        assert!(out.iter().all(|e| e.state == out[0].state));
        out[0]
    };
    driver.begin_torque(true).unwrap();
    let (lost, _) = peer.command();
    assert_eq!(lost.session, Some(8));

    // A later target was applied and the peer is already on. Neither fact confirms this enable.
    peer.state.seq = 2;
    peer.state.applied_seq = lost.seq + 1;
    peer.state.enabled = true;
    peer.state.q[0] = 0.2;
    peer.publish();
    wait_until(|| driver.fresh_measured_position_for(0, Duration::from_millis(200)) == Some(0.2));
    assert_eq!(evidence(&driver).state, TorqueReg::Unknown);
    let deadline = Instant::now() + Duration::from_secs(1);
    wait_until(|| {
        assert!(Instant::now() < deadline);
        matches!(
            driver.poll_torque(deadline).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Unconfirmed)
        )
    });

    driver.begin_torque(true).unwrap();
    let (matched, _) = peer.command();
    peer.state.seq = 3;
    peer.state.applied_seq = matched.seq;
    peer.state.enable_seq = matched.seq;
    peer.publish();
    wait_until(|| evidence(&driver).state == TorqueReg::On);
    let matched_evidence = evidence(&driver);
    assert_eq!(matched_evidence.last_torque_tx_seq, matched.seq);
    assert_eq!(matched_evidence.request_seq, 3);
    assert_observed(matched_evidence, TorqueReg::On, 1);

    let retired = peer.state.clone();
    peer.state.session = 9;
    peer.state.seq = 1;
    peer.state.applied_seq = 0;
    peer.state.enable_seq = 0;
    peer.state.enabled = false;
    peer.publish();
    wait_until(|| evidence(&driver).state == TorqueReg::Unknown);

    let rejected = driver.rejected_datagrams();
    peer.state = retired;
    peer.state.seq += 1;
    peer.publish();
    wait_until(|| driver.rejected_datagrams() > rejected);
    assert_eq!(evidence(&driver).state, TorqueReg::Unknown);
}

#[test]
fn sim_mit_identity_readback_is_unsupported() {
    let (_, mut driver) = Peer::connect();
    let error = driver
        .commissioning_ext_mut()
        .unwrap()
        .read_motor_identity(&[0])
        .unwrap_err();
    assert!(
        error
            .to_string()
            .contains("motor identity readback is not supported")
    );
}

#[test]
fn sim_mit_nonblocking_commissioning_is_unsupported() {
    let (_, driver) = Peer::connect();
    assert!(
        !driver
            .commissioning_ext()
            .unwrap()
            .supports_nonblocking_commissioning()
    );
}

#[test]
fn reconnect_rejects_matching_enable_sequence_from_retired_writer() {
    let (mut peer, mut old_driver) = Peer::connect();
    old_driver.begin_torque(true).unwrap();
    let (delayed, _) = peer.command();

    // The simulator remains up. Its next writer also starts command sequencing at one.
    let (mut driver, addr) = sim_bootstrap::connect_with_writer(&peer.socket, DOF, 8, 2);
    peer.driver_addr = addr;
    driver.begin_torque(true).unwrap();
    let (current, _) = peer.command();
    assert_eq!(delayed.session, current.session);
    assert_eq!(delayed.seq, current.seq);
    assert_eq!(delayed.writer_id, Some(1));
    assert_eq!(current.writer_id, Some(2));

    // Even if stale applied state reaches the new driver's socket, the sequence alone
    // cannot confirm the new enable. The Python peer also rejects the delayed command.
    peer.state.seq = 2;
    peer.state.applied_seq = delayed.seq;
    peer.state.enable_seq = delayed.seq;
    peer.state.enabled = true;
    peer.state.q[0] = 0.25;
    peer.publish();
    wait_until(|| driver.fresh_measured_position_for(0, Duration::from_millis(200)) == Some(0.25));
    let mut evidence = [TorqueEvidence::UNKNOWN; DOF];
    driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
    assert!(evidence.iter().all(|axis| axis.state == TorqueReg::Unknown));

    peer.state.seq = 3;
    peer.state.writer_id = 2;
    peer.publish();
    wait_until(|| {
        driver.rt_ext().unwrap().torque_evidence_into(&mut evidence);
        evidence.iter().all(|axis| axis.state == TorqueReg::On)
    });
}

#[test]
fn rt_torque_proof_from_retired_session_is_unusable_during_rx_contention() {
    use armd::driver::RtWriterState;

    let (mut peer, mut driver) = Peer::connect();
    driver.set_rt_mode(true);
    wait_until(|| driver.rt_writer_state() == RtWriterState::Confirmed);
    release(&mut driver, 1, 1, Instant::now() + Duration::from_secs(1));
    assert!(matches!(
        driver.begin_torque(true).unwrap(),
        TorqueProgress::Pending { .. }
    ));
    end(&mut driver, 1);
    let (enable, _) = peer.command();
    peer.state.seq += 1;
    peer.state.applied_seq = enable.seq;
    peer.state.enable_seq = enable.seq;
    peer.state.enabled = true;
    peer.state.q[0] = 0.125;
    peer.publish();

    let evidence = |driver: &SimArmDriver| {
        let mut out = [TorqueEvidence::UNKNOWN; DOF];
        assert_eq!(driver.rt_ext().unwrap().torque_evidence_into(&mut out), DOF);
        out
    };
    let mut cached = Vec::with_capacity(DOF);
    wait_until(|| {
        driver
            .read_joint_states_budgeted(&mut cached, Instant::now(), 0)
            .unwrap();
        cached[0].position == 0.125
            && evidence(&driver)
                .iter()
                .all(|axis| axis.state == TorqueReg::On && axis.last_torque_tx_seq == enable.seq)
    });
    let observed_at = evidence(&driver)[0].at.unwrap();

    // Rejecting the duplicate proves the RX thread already published the restart.
    // Do not let the owner refresh before taking the RX lock.
    let rejected_before = driver.rejected_datagrams();
    peer.state.session += 1;
    peer.state.seq = 1;
    peer.publish();
    peer.publish();
    wait_until(|| driver.rejected_datagrams() > rejected_before);

    let rx = driver.test_rx_lock_handle();
    let (held_tx, held_rx) = std::sync::mpsc::sync_channel(1);
    let (unlock_tx, unlock_rx) = std::sync::mpsc::sync_channel(1);
    let holder = std::thread::spawn(move || {
        let _guard = rx.lock();
        held_tx.send(()).unwrap();
        unlock_rx.recv_timeout(Duration::from_secs(1))
    });
    held_rx.recv_timeout(Duration::from_secs(1)).unwrap();

    assert!(observed_at.elapsed() < armd::sim_driver::SIM_FEEDBACK_STALE);
    let proof = evidence(&driver);
    let progress = driver.poll_torque(Instant::now());
    let _ = unlock_tx.send(());
    holder.join().unwrap().expect("RT torque read waited for RX");

    assert!(proof.iter().all(|axis| axis.state == TorqueReg::Unknown));
    assert!(matches!(
        progress.unwrap(),
        TorqueProgress::Pending { .. } | TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    ));
}

#[test]
fn legacy_sim_modes_require_current_per_axis_application() {
    use armd::driver::{JointMode, JointModeExt};

    let (mut peer, mut driver) = Peer::connect();
    let modes = [JointMode::Mit, JointMode::Position, JointMode::Mit];
    let requested = vec![SimMode::Mit, SimMode::PosVel, SimMode::Mit];
    let err = std::thread::scope(|scope| {
        scope.spawn(|| {
            let (command, _) = peer.command();
            peer.state.seq += 1;
            peer.state.applied_seq = command.seq;
            peer.state.modes.clone_from(&requested);
            peer.state.mode_seq.fill(command.seq);
            peer.state.mode_seq[1] = command.seq - 1;
            peer.publish();
        });
        driver.set_joint_modes(&modes, &hold()).unwrap_err()
    });
    assert!(err.to_string().contains("Simulator did not confirm the joint modes"));
    assert!(driver.joint_modes_uncertain());

    std::thread::scope(|scope| {
        scope.spawn(|| {
            let (command, _) = peer.command();
            peer.state.seq += 1;
            peer.state.applied_seq = command.seq;
            peer.state.mode_seq.fill(command.seq);
            peer.publish();
        });
        driver.set_joint_modes(&modes, &hold()).unwrap();
    });
    assert!(!driver.joint_modes_uncertain());
}

#[test]
fn empty_stop_hold_reports_all_axes_unsent_without_a_datagram_attempt() {
    use armd::driver::RtWriterState;

    let (_peer, mut driver) = Peer::connect();
    driver.set_rt_mode(true);
    wait_until(|| driver.rt_writer_state() == RtWriterState::Confirmed);
    wait_until_feedback_stale(&driver);
    release(&mut driver, 1, 1, Instant::now() + Duration::from_secs(1));
    let before = driver.test_owner_send_attempts();
    let unavailable: [JointTarget; DOF] =
        std::array::from_fn(|_| JointTarget::position(f32::NAN));
    assert_eq!(
        driver
            .rt_ext_mut()
            .unwrap()
            .write_stop_hold(&unavailable)
            .unwrap(),
        StopOutput::Deferred { unsent_mask: 0b111 }
    );
    assert_eq!(driver.test_owner_send_attempts(), before);
    let _ = driver.rt_ext_mut().unwrap().end_release();
}

#[test]
fn failed_sim_torque_and_hold_sends_keep_their_dispatch_outcomes() {
    use armd::driver::{JointHoldStatus, TxBatchOutcome};
    use armd::mit::CommissioningDisableStep;

    let (_peer, mut driver) = Peer::connect();
    driver.test_defer_next_datagram();
    assert!(matches!(
        driver.begin_torque(true),
        Err(ArmDriverError::TxDeferred { pending: 1 })
    ));
    assert!(!driver.torque_transition_pending());

    let start = Instant::now();
    let cutoff = start + Duration::from_secs(1);
    driver.test_fail_next_datagram();
    let thermal = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::Thermal,
    };
    assert!(matches!(driver.begin_disable_torque(thermal), Err(ArmDriverError::Transport(_))));
    assert!(!driver.disable_frames_dispatched());
    assert!(!driver.torque_transition_pending());

    // Commissioning needs the same requested-disable rest gate as other callers.
    configure_rest_pose(&mut driver);
    driver.test_defer_next_datagram();
    assert_eq!(
        driver.commissioning_ext_mut().unwrap().commissioning_disable_step(start, cutoff, &mut || Ok(())),
        CommissioningDisableStep::InProgress { dispatched_mask: 0 },
    );
    assert!(!driver.disable_frames_dispatched());
    assert!(!driver.torque_transition_pending());

    driver.set_rt_mode(true);
    wait_until(|| driver.rt_writer_state() == armd::driver::RtWriterState::Confirmed);
    release(&mut driver, 1, 1, Instant::now() + Duration::from_secs(1));
    let before = driver.test_owner_send_attempts();
    driver.test_fail_next_datagram();
    let report = driver.write_measured_hold_masked(0b111, &hold()).unwrap();
    assert_eq!(report.outcome, TxBatchOutcome::Expired { dropped: 1, pending: 0 });
    assert!(!report.sent_any);
    assert_eq!(&report.joint_status[..DOF], &[JointHoldStatus::UnheldTxFailed; DOF]);
    assert_eq!(driver.test_owner_send_attempts(), before + 1);
    end(&mut driver, 1);
}

#[test]
fn startup_deadline_expires_with_sim_rx_writer_stuck() {
    use armd::driver::RtWriterState;

    let (_peer, mut driver) = Peer::connect();
    let stuck_rx_writer = driver.test_hold_rx_keepalive();
    let (done_tx, done_rx) = std::sync::mpsc::sync_channel(1);
    let startup = std::thread::spawn(move || {
        let deadline = Instant::now() + Duration::from_millis(20);
        driver.set_rt_mode(true);
        while driver.rt_writer_state() == RtWriterState::Unconfirmed && Instant::now() < deadline {
            std::thread::yield_now();
        }
        done_tx.send((driver, deadline)).unwrap();
    });

    let (mut driver, deadline) = match done_rx.recv_timeout(Duration::from_secs(1)) {
        Ok(completed) => completed,
        Err(err) => {
            drop(stuck_rx_writer);
            startup.join().unwrap();
            panic!("could not observe startup deadline with RX still writing: {err}");
        }
    };
    startup.join().unwrap();
    assert!(Instant::now() >= deadline);
    assert_eq!(driver.rt_writer_state(), RtWriterState::Unconfirmed);
    release(&mut driver, 1, 1, Instant::now() + Duration::from_secs(1));
    let before = driver.test_owner_send_attempts();
    assert!(matches!(
        driver.write_joint_targets(&hold()),
        Err(ArmDriverError::TxDeferred { pending: 1 })
    ));
    assert_eq!(driver.test_owner_send_attempts(), before);

    end(&mut driver, 0);

    drop(stuck_rx_writer);
    assert_eq!(driver.rt_writer_state(), RtWriterState::Confirmed);
}

#[test]
fn aborted_handback_defers_hold_until_sim_writer_is_reacquired() {
    use armd::driver::RtWriterState;

    let (peer, mut driver) = Peer::connect();
    driver.set_rt_mode(true);
    wait_until(|| driver.rt_writer_state() == RtWriterState::Confirmed);

    driver.set_rt_mode(false);
    let in_flight = driver.test_hold_rx_keepalive();
    let before = driver.test_owner_send_attempts();
    driver.set_rt_mode(true);
    assert_eq!(driver.rt_writer_state(), RtWriterState::Unconfirmed);

    release(&mut driver, 1, 1, Instant::now() + Duration::from_secs(1));
    assert_eq!(
        driver
            .rt_ext_mut()
            .unwrap()
            .write_stop_hold(&hold())
            .unwrap(),
        StopOutput::Deferred { unsent_mask: 0b111 }
    );
    end(&mut driver, 0);
    assert_eq!(driver.test_owner_send_attempts(), before);

    drop(in_flight);
    assert_eq!(driver.rt_writer_state(), RtWriterState::Confirmed);
    release(&mut driver, 2, 1, Instant::now() + Duration::from_secs(1));
    assert_eq!(
        driver
            .rt_ext_mut()
            .unwrap()
            .write_stop_hold(&hold())
            .unwrap(),
        StopOutput::Sent { mask: 0b111 }
    );
    end(&mut driver, 1);
    assert_eq!(driver.test_owner_send_attempts(), before + 1);
    let (_, wire) = peer.command();
    assert!(wire["hold_targets"]
        .as_array()
        .unwrap()
        .iter()
        .all(|axis| !axis.is_null()));
}

#[test]
fn stop_hold_stalls_on_the_missing_axis_and_recovers_after_success() {
    use armd::driver::RtWriterState;

    let (peer, mut driver) = Peer::connect();
    driver.set_rt_mode(true);
    wait_until(|| driver.rt_writer_state() == RtWriterState::Confirmed);
    wait_until_feedback_stale(&driver);

    let stall_limit = driver.rt_ext().unwrap().rt_io_bounds().stall_limit;
    let mut sparse = hold();
    sparse[1].position = f32::NAN;
    let mut attempt = |seq, targets: &[JointTarget; DOF]| {
        release(&mut driver, seq, 1, Instant::now() + Duration::from_secs(1));
        let output = driver
            .rt_ext_mut()
            .unwrap()
            .write_stop_hold(targets)
            .unwrap();
        end(&mut driver, 1);
        let (_, wire) = peer.command();
        assert_eq!(
            wire["hold_targets"][1].is_null(),
            !targets[1].position.is_finite()
        );
        output
    };
    assert_eq!(
        attempt(1, &sparse),
        StopOutput::Deferred { unsent_mask: 0b010 }
    );
    std::thread::sleep(stall_limit);
    assert_eq!(attempt(2, &sparse), StopOutput::Stalled { axis: 1 });
    assert_eq!(attempt(3, &hold()), StopOutput::Sent { mask: 0b111 });
    assert_eq!(
        attempt(4, &sparse),
        StopOutput::Deferred { unsent_mask: 0b010 }
    );
}

#[test]
fn confirmed_rt_writer_needs_an_open_grant_for_ordinary_and_requested_sends() {
    let (_peer, mut driver) = Peer::connect();
    configure_rest_pose(&mut driver);
    driver.set_rt_mode(true);
    wait_until(|| driver.rt_writer_state() == armd::driver::RtWriterState::Confirmed);

    let before = driver.test_owner_send_attempts();
    assert!(matches!(
        driver.write_joint_targets(&hold()),
        Err(ArmDriverError::TxDeferred { pending: 1 })
    ));
    assert!(!driver.write_measured_hold_masked(0b111, &hold()).unwrap().sent_any);
    assert!(matches!(
        driver.begin_torque(true),
        Err(ArmDriverError::TxDeferred { pending: 1 })
    ));
    assert!(matches!(
        driver.begin_disable_torque(DisableKind::DisableRequested { started_at: Instant::now() }),
        Err(ArmDriverError::TxDeferred { pending: 1 })
    ));
    assert_eq!(driver.test_owner_send_attempts(), before);
    assert!(!driver.torque_transition_pending());
}
