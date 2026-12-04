use crate::driver::{CommissioningExt, JointModeExt};
use super::*;

#[test]
fn sim_datagram_outcomes_preserve_failure_and_backpressure() {
    use crate::driver::TxBatchOutcome;

    assert_eq!(datagram_batch_outcome(MotorWriteOutcome::Sent), TxBatchOutcome::Complete);
    assert_eq!(
        datagram_batch_outcome(MotorWriteOutcome::Deferred),
        TxBatchOutcome::Deferred { pending: 1 },
    );
    assert_eq!(
        datagram_batch_outcome(MotorWriteOutcome::Failed),
        TxBatchOutcome::Expired { dropped: 1, pending: 0 },
    );
    assert!(require_torque_send(MotorWriteOutcome::Sent).is_ok());
    assert!(matches!(
        require_torque_send(MotorWriteOutcome::Deferred),
        Err(ArmDriverError::TxDeferred { pending: 1 }),
    ));
    assert!(matches!(
        require_torque_send(MotorWriteOutcome::Failed),
        Err(ArmDriverError::Transport(crate::transport::TransportError::Io(err)))
            if err.raw_os_error() == Some(libc::EIO)
    ));
}

/// Fake simulator: a UDP socket the driver is connected to.
struct Peer {
    socket: UdpSocket,
    armd: Option<SocketAddr>,
    hello_nonce: Option<u64>,
    dof: usize,
}

impl Peer {
    fn new() -> Self {
        Self::with_dof(3)
    }
    fn with_dof(dof: usize) -> Self {
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        socket.set_read_timeout(Some(Duration::from_millis(200))).unwrap();
        Self { socket, armd: None, hello_nonce: None, dof }
    }
    fn addr(&self) -> String { format!("udp://{}", self.socket.local_addr().unwrap()) }
    fn connect(&mut self, session: u64) -> SimArmDriver {
        let addr = self.addr();
        let dof = self.dof;
        std::thread::scope(|scope| {
            let bootstrap = scope.spawn(|| self.send_state(session, 0, 0, false, 0.0));
            let driver = SimArmDriver::connect(&addr, dof).unwrap();
            bootstrap.join().unwrap();
            driver
        })
    }
    /// Next datagram from the driver (learns its address).
    fn recv(&mut self) -> SimCommand {
        let mut buf = [0u8; 4096];
        let (n, from) = self.socket.recv_from(&mut buf).unwrap();
        self.armd = Some(from);
        let command: SimCommand = serde_json::from_slice(&buf[..n]).unwrap();
        if command.kind == "hello" { self.hello_nonce = Some(command.seq); }
        command
    }
    fn recv_kind(&mut self, kind: &str) -> SimCommand {
        loop { let c = self.recv(); if c.kind == kind { return c; } }
    }
    fn send_raw(&mut self, bytes: &[u8]) {
        if self.armd.is_none() { self.recv(); }
        self.socket.send_to(bytes, self.armd.unwrap()).unwrap();
    }
    fn send_state(&mut self, session: u64, seq: u64, ack: u64, enabled: bool, q0: f32) {
        if self.armd.is_none() { self.recv(); }
        let mut q = vec![q0, 0.1, 0.2];
        q.resize(self.dof, 0.0);
        let state = SimState { v: 2, kind: "state".into(), session, writer_id: 1, hello_nonce: self.hello_nonce.take(), seq, applied_seq: ack, enable_seq: ack, modes: vec![SimMode::PosVel; self.dof], mode_seq: vec![0; self.dof], enabled,
            q, dq: vec![0.0; self.dof], tau: vec![0.5; self.dof], temp: vec![35.0; self.dof], loads: None, t: 0.0 };
        self.send_raw(&serde_json::to_vec(&state).unwrap());
    }
}

fn settle() { std::thread::sleep(Duration::from_millis(30)); }

#[test]
fn state_datagram_fills_joint_states_and_ages() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(7);
    drv.shared.lock().unwrap().received_at = Some(Instant::now() - SIM_FEEDBACK_STALE);
    assert!(!drv.is_feedback_valid());
    assert_eq!(drv.enable_state(), EnableState::Unknown);
    peer.send_state(7, 1, 0, false, 0.3);
    settle();
    let states = drv.read_joint_states().unwrap();
    assert_eq!(states[0].position, 0.3);
    assert_eq!(states[2].temperature, 35.0);
    assert!(drv.is_feedback_valid());
    assert_eq!(drv.enable_state(), EnableState::Disabled);
    assert!(drv.feedback_ages().iter().all(|a| a.is_some_and(|a| a < SIM_FEEDBACK_STALE)));
}

#[test]
fn stale_state_reads_as_lost_feedback() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    peer.send_state(1, 1, 0, true, 0.0);
    settle();
    assert!(drv.is_feedback_valid());
    std::thread::sleep(SIM_FEEDBACK_STALE + Duration::from_millis(30));
    assert!(!drv.is_feedback_valid());
    assert_eq!(drv.enable_state(), EnableState::Unknown);
    assert!(drv.feedback_ages()[0].unwrap() > SIM_FEEDBACK_STALE);
    // the cached values stay readable, as on the Damiao driver
    assert_eq!(drv.read_joint_states().unwrap().len(), 3);
}

#[test]
fn reordered_and_duplicate_datagrams_are_dropped_until_a_new_session() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    peer.send_state(1, 10, 0, false, 1.0);
    peer.send_state(1, 9, 0, false, 2.0);
    peer.send_state(1, 10, 0, false, 3.0);
    settle();
    assert_eq!(drv.read_joint_states().unwrap()[0].position, 1.0);
    assert_eq!(drv.rejected_datagrams(), 2);
    // a restarted simulator (new session) starts from seq 1 again
    peer.send_state(2, 1, 0, false, 4.0);
    settle();
    assert_eq!(drv.read_joint_states().unwrap()[0].position, 4.0);
}

#[test]
fn malformed_datagrams_are_ignored() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    peer.send_state(1, 1, 0, false, 0.5);
    peer.send_raw(b"not json");
    peer.send_raw(br#"{"v":1,"type":"state","session":1,"seq":2,"ack":0,"enabled":false,"q":[9,9],"dq":[0,0],"tau":[0,0],"temp":[0,0]}"#);
    peer.send_raw(br#"{"v":2,"type":"state","session":1,"seq":3,"ack":0,"enabled":false,"q":[9,9,9],"dq":[0,0,0],"tau":[0,0,0],"temp":[0,0,0]}"#);
    settle();
    assert_eq!(drv.read_joint_states().unwrap()[0].position, 0.5);
    assert_eq!(drv.rejected_datagrams(), 3);
    let error = decode_state(br#"{"v":1,"type":"state","session":1,"seq":1,"ack":0,"enabled":false,"q":[1,2,3],"dq":[0,0,0],"tau":[0,0,0],"temp":[0,0,0]}"#, 3).unwrap_err();
    assert_eq!(error.to_string(), "update rebot-sim to protocol v2");
}

#[test]
fn enable_waits_for_acknowledged_state_and_fails_without_simulator() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    let handle = std::thread::spawn(move || {
        let cmd = peer.recv_kind("cmd");
        assert_eq!(cmd.enable, Some(true));
        assert!(cmd.targets.is_none());
        peer.send_state(1, 1, cmd.seq, true, 0.0);
        peer
    });
    drv.set_torque(true).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Enabled);
    assert!(drv.is_enabled());
    let _peer = handle.join().unwrap();

    let mut silent = Peer::new();
    let mut drv = silent.connect(1);
    assert!(drv.set_torque(true).is_err());
}

#[test]
fn targets_carry_mode_per_joint() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    drv.write_joint_targets(&[JointTarget::position(0.1), JointTarget::position(0.2), JointTarget::position(0.3)]).unwrap();
    let cmd = peer.recv_kind("cmd");
    assert_eq!(cmd.targets.unwrap()[1], SimTarget::PosVel { q: 0.2, vlim: POS_VEL_VLIM });
    let hold = [JointTarget::position(0.0), JointTarget::mit(0.5, 0.0, 10.0, 1.0, 2.5), JointTarget::position(0.0)];
    let cmd = std::thread::scope(|scope| {
        let responder = scope.spawn(|| {
            let cmd = peer.recv_kind("cmd");
            let state = SimState {
                v: 2, kind: "state".into(), session: 1, writer_id: 1, hello_nonce: None,
                seq: 1, applied_seq: cmd.seq, enable_seq: 0,
                modes: vec![SimMode::PosVel, SimMode::Mit, SimMode::PosVel],
                mode_seq: vec![cmd.seq; 3], enabled: false, q: vec![0.0; 3],
                dq: vec![0.0; 3], tau: vec![0.0; 3], temp: vec![30.0; 3], loads: None, t: 0.0,
            };
            peer.send_raw(&serde_json::to_vec(&state).unwrap());
            cmd
        });
        drv.set_joint_modes(&[JointMode::Position, JointMode::Mit, JointMode::Position], &hold).unwrap();
        responder.join().unwrap()
    });
    assert_eq!(cmd.targets.unwrap()[1], SimTarget::Mit { q: 0.5, dq: 0.0, kp: 10.0, kd: 1.0, tau: 2.5 });
    assert_eq!(drv.max_command_velocity(1), None);
    assert_eq!(drv.max_command_velocity(0), Some(POS_VEL_VLIM));
    assert!(drv.write_joint_targets(&[JointTarget::position(0.0)]).is_err());
}

#[test]
fn set_zero_offsets_the_simulated_encoder() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    peer.send_state(1, 1, 0, false, 0.3);
    settle();
    assert_eq!(drv.read_joint_states().unwrap()[0].position, 0.3);
    assert!(drv.motor_zero_support().supported);
    drv.set_zero_position(0).unwrap();
    // the simulator still reports 0.3 (the arm did not move); armd reads 0
    peer.send_state(1, 2, 0, false, 0.3);
    settle();
    let s = drv.read_joint_states().unwrap();
    assert!(s[0].position.abs() < 1e-6 && s[1].position == 0.1, "{s:?}");
    // targets go out in simulator angles
    drv.write_joint_targets(&[JointTarget::position(0.1), JointTarget::position(0.2), JointTarget::position(0.3)]).unwrap();
    let cmd = peer.recv_kind("cmd");
    assert_eq!(cmd.targets.unwrap()[0], SimTarget::PosVel { q: 0.1 + 0.3, vlim: POS_VEL_VLIM });
    assert!(drv.set_zero_position(3).is_err());
    // refused while torque is requested on
    drv.set_torque_flag(true);
    assert!(drv.set_zero_position(1).is_err());
}

#[test]
fn keepalive_reaches_the_simulator_without_commands() {
    let mut peer = Peer::new();
    let _drv = peer.connect(1);
    assert_eq!(peer.recv().kind, "poll");
}

#[test]
fn fresh_joint_positions_reads_timestamp_and_positions_from_same_packet() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    // Packet 1: rest pose (q0 = 0.0), synced into owner-local `self.cached`.
    peer.send_state(1, 1, 0, true, 0.0);
    settle();
    assert_eq!(drv.read_joint_states().unwrap()[0].position, 0.0);

    // Packet 2: raised pose (q0 = 0.45), received on the background thread WITHOUT calling
    // `read_joint_states()` again so `self.cached` still holds 0.0.
    peer.send_state(1, 2, 0, true, 0.45);
    settle();
    assert_eq!(drv.cached[0].position, 0.0, "owner cache must still hold packet 1");

    // Legacy mode MUST read BOTH timestamp and position from packet 2 (0.45), never 0.0.
    let mut out = [0.0f32; 2];
    assert!(drv.fresh_joint_positions_into(&[0, 1], Duration::from_millis(200), &mut out));
    assert!((out[0] - 0.45).abs() < 1e-5, "expected packet 2 position 0.45, got {}", out[0]);

    // RT mode MUST also read BOTH timestamp and position from the receiver's latest packet
    // (packet 2, 0.45), never the superseded owner cache (packet 1, 0.0).
    drv.set_rt_mode(true);
    let mut out_rt = [0.0f32; 2];
    assert!(drv.fresh_joint_positions_into(&[0, 1], Duration::from_millis(200), &mut out_rt));
    assert!(
        (out_rt[0] - 0.45).abs() < 1e-5,
        "RT mode must read receiver's latest packet 2 (0.45), not superseded cache (0.0); got {}",
        out_rt[0]
    );

    // Stale receiver timestamp in RT mode is refused even if owner cache looks fresh.
    drv.cached_received_at = Some(Instant::now());
    drv.shared.lock().unwrap().received_at = Some(Instant::now() - Duration::from_millis(500));
    assert!(
        !drv.fresh_joint_positions_into(&[0, 1], Duration::from_millis(100), &mut out_rt),
        "stale receiver packet timestamp in RT mode must be refused"
    );
}

#[test]
fn rt_sim_send_gate_reads_latest_receiver_packet_and_fails_closed_when_contended() {
    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    let mut arm_joints = [0usize; crate::rt_core::mailbox::MAX_DOF];
    arm_joints[0] = 0;
    arm_joints[1] = 1;
    arm_joints[2] = 2;
    drv.set_stopped_disable_gate(crate::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 3,
        rest_positions: [0.0, 0.1, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
        rest_pose_tolerance_rad: 0.05,
    });
    // 1. Packet 1: at rest (`q = [0.0, 0.1, 0.2]`), let peer discover armd's UDP port via
    //    the hello, then switch into RT mode and sync into owner-local cache.
    peer.send_state(1, 1, 0, true, 0.0);
    settle();
    drv.set_rt_mode(true);
    drv.rt_ext_mut().unwrap().begin_release(crate::driver::rt_contract::ReleaseIo {
        release_seq: 1,
        tx_cutoff: Instant::now() + Duration::from_secs(1),
        rx_remaining: 0,
        tx_remaining: 0,
    });
    let mut states = Vec::with_capacity(3);
    drv.read_joint_states_budgeted(&mut states, Instant::now() + Duration::from_millis(5), 64)
        .unwrap();
    assert!((drv.cached[0].position - 0.0).abs() < 1e-5);

    // Drain any initial keepalive polls from peer.
    peer.socket.set_read_timeout(Some(Duration::from_millis(25))).unwrap();
    let mut drain_buf = [0u8; 4096];
    while peer.socket.recv(&mut drain_buf).is_ok() {}

    // 2. Packet 2: newer RAISED pose (`q0 = 0.50`) arrives at receiver WITHOUT calling
    //    `read_joint_states` so `self.cached` still holds the superseded rest pose (`0.0`)!
    peer.send_state(1, 2, 0, true, 0.50);
    settle();
    assert!((drv.cached[0].position - 0.0).abs() < 1e-5, "owner cache still holds superseded rest pose");

    let res_raised = drv.begin_disable_torque(crate::driver::DisableKind::DisableRequested {
        started_at: Instant::now(),
    });
    assert!(
        matches!(res_raised, Err(ArmDriverError::TorqueOffWouldDrop)),
        "RT sim send gate must refuse using receiver's newer raised pose, got {res_raised:?}"
    );
    // Verify zero UDP `cmd` datagrams reached the simulator peer.
    while let Ok(n) = peer.socket.recv(&mut drain_buf) {
        if let Ok(cmd) = serde_json::from_slice::<SimCommand>(&drain_buf[..n]) {
            assert_ne!(cmd.kind, "cmd", "unexpected cmd datagram transmitted on raised pose: {cmd:?}");
        }
    }

    // 3. Packet 3 returns to rest (`q0 = 0.0`), but receiver mutex is contended -> RT send
    //    gate must NOT block and must fail closed (`TorqueOffWouldDrop`, 0 cmd datagrams).
    peer.send_state(1, 3, 0, true, 0.0);
    settle();
    let lock = drv.test_rx_lock_handle();
    let _held = lock.lock();
    let t0 = Instant::now();
    let res_contended = drv.begin_disable_torque(crate::driver::DisableKind::DisableRequested {
        started_at: Instant::now(),
    });
    let elapsed = t0.elapsed();
    drop(_held);
    assert!(
        matches!(res_contended, Err(ArmDriverError::TorqueOffWouldDrop)),
        "contended RT receiver lock must fail closed, got {res_contended:?}"
    );
    assert!(elapsed < Duration::from_millis(10), "contended RT send gate blocked: {elapsed:?}");

    // 4. Uncontended at rest (packet 3) -> succeeds and transmits enable=false!
    drv.begin_disable_torque(crate::driver::DisableKind::DisableRequested {
        started_at: Instant::now(),
    })
    .expect("uncontended fresh rest pose in RT mode must transmit disable");
    peer.socket.set_read_timeout(Some(Duration::from_millis(200))).unwrap();
    let cmd = peer.recv_kind("cmd");
    assert_eq!(cmd.enable, Some(false));
    drv.rt_ext_mut().unwrap().end_release();
}

#[test]
fn requested_disable_rejects_off_rest_feedback_injected_before_datagram() {
    let mut peer = Peer::new();
    let mut driver = peer.connect(1);
    driver.set_stopped_disable_gate(crate::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints: [0; crate::rt_core::mailbox::MAX_DOF],
        arm_joints_len: 1,
        rest_positions: [0.0; crate::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    driver.set_rt_mode(true);
    driver.rt_ext_mut().unwrap().begin_release(crate::driver::rt_contract::ReleaseIo {
        release_seq: 1,
        tx_cutoff: Instant::now() + Duration::from_secs(1),
        rx_remaining: 0,
        tx_remaining: 0,
    });
    assert_eq!(driver.cached_stamp.unwrap().seq, 0);
    let ready_by = Instant::now() + Duration::from_millis(200);
    while driver.rt_writer_state() != RtWriterState::Confirmed {
        assert!(Instant::now() < ready_by);
        std::thread::yield_now();
    }
    let rx = Arc::clone(&driver.shared);
    driver.set_before_send_hook(Some(Arc::new(move || {
        // The command already uses the original rest sample's metadata at this point.
        let mut rx = rx.lock().unwrap();
        let state = rx.latest.as_mut().unwrap();
        assert_eq!(state.q[0], 0.0);
        state.seq += 1;
        state.q[0] = 0.5;
        rx.received_at = Some(Instant::now());
    })));
    assert!(matches!(
        driver.begin_disable_torque(crate::driver::DisableKind::DisableRequested {
            started_at: Instant::now(),
        }),
        Err(ArmDriverError::TorqueOffWouldDrop)
    ));
    peer.socket.set_read_timeout(Some(Duration::from_millis(25))).unwrap();
    let mut buf = [0; 4096];
    loop {
        match peer.socket.recv(&mut buf) {
            Ok(n) => {
                let cmd: SimCommand = serde_json::from_slice(&buf[..n]).unwrap();
                assert_ne!(cmd.enable, Some(false));
            }
            Err(err) if matches!(err.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => break,
            Err(err) => panic!("reading peer: {err}"),
        }
    }

    // Restore rest, then try publishing another off-rest sample after validation.
    driver.set_before_send_hook(None);
    let rx = Arc::clone(&driver.shared);
    {
        let mut rx = rx.lock().unwrap();
        let state = rx.latest.as_mut().unwrap();
        state.seq += 1;
        state.q[0] = 0.0;
        rx.received_at = Some(Instant::now());
    }
    driver.at_socket_send_hook = Some(Arc::new(move || {
        match rx.try_lock() {
            Err(std::sync::TryLockError::WouldBlock) => {}
            Ok(mut rx) => {
                let state = rx.latest.as_mut().unwrap();
                state.seq += 1;
                state.q[0] = 0.5;
                panic!("RX could publish an off-rest sample after validation");
            }
            Err(err) => panic!("unexpected RX lock error: {err}"),
        }
    }));
    driver.begin_disable_torque(crate::driver::DisableKind::DisableRequested {
        started_at: Instant::now(),
    }).unwrap();
    assert_eq!(peer.recv_kind("cmd").enable, Some(false));
    driver.rt_ext_mut().unwrap().end_release();
}

#[test]
fn pending_torque_stop_hold_defers_all_axes_and_ages_to_stalled() {
    use crate::driver::rt_contract::{RtDriverExt, StopOutput};

    let mut peer = Peer::new();
    let mut driver = peer.connect(1);
    driver.torque_hs = Some((true, Deadline::after(Instant::now(), ENABLE_CONFIRM_TIMEOUT)));
    let hold = [0.0, 0.1, 0.2].map(JointTarget::position);
    let seq = driver.seq;
    assert_eq!(
        driver.write_stop_hold(&hold).unwrap(),
        StopOutput::Deferred { unsent_mask: 0b111 },
    );
    assert!(driver.stop_unsent_since[..3].iter().all(Option::is_some));
    driver.stop_unsent_since[0] = Some(Instant::now() - Duration::from_millis(50));
    assert_eq!(driver.write_stop_hold(&hold).unwrap(), StopOutput::Stalled { axis: 0 });
    assert_eq!(driver.seq, seq);

    driver.abort_enable();
    assert_eq!(driver.write_stop_hold(&hold).unwrap(), StopOutput::Sent { mask: 0b111 });
    assert!(driver.stop_unsent_since[..3].iter().all(Option::is_none));
}

#[test]
fn torque_handshake_uses_first_ack_receipt_including_the_deadline() {
    let mut peer = Peer::new();
    let mut driver = peer.connect(1);
    let deadline = Instant::now() - Duration::from_millis(5);
    for (seq, first_ack_at, expected) in [
        (1, deadline - Duration::from_millis(1), TorqueOutcome::Confirmed),
        (2, deadline, TorqueOutcome::Confirmed),
        (3, deadline + Duration::from_millis(1), TorqueOutcome::Unconfirmed),
    ] {
        driver.enable_seq = seq;
        driver.torque_hs = Some((true, Deadline { at: deadline }));
        {
            let mut rx = driver.shared.lock().unwrap();
            let mut ack = rx.latest.clone().unwrap();
            ack.enabled = true;
            ack.enable_seq = seq;
            ack.applied_seq = seq;
            ack.seq += 1;
            rx.replace_state(ack.clone(), first_ack_at);
            ack.seq += 1;
            rx.replace_state(ack, Instant::now());
        }
        assert_eq!(
            driver.poll_torque(Instant::now()).unwrap(),
            TorqueProgress::Done(expected),
        );
        assert!(!driver.torque_transition_pending());
    }
}

#[test]
fn sim_torque_proof_tolerates_transient_late_sample_and_fails_closed_after_consecutive_misses() {
    use crate::driver::rt_contract::{TorqueEvidence, TorqueReg};

    let mut peer = Peer::new();
    let mut drv = peer.connect(1);
    let enable_seq = std::thread::scope(|scope| {
        let responder = scope.spawn(|| {
            let cmd = peer.recv_kind("cmd");
            assert_eq!(cmd.enable, Some(true));
            peer.send_state(1, 1, cmd.seq, true, 0.0);
            cmd.seq
        });
        drv.set_torque(true).unwrap();
        responder.join().unwrap()
    });
    assert_eq!(drv.enable_seq, enable_seq);
    assert_eq!(drv.enable_state(), EnableState::Enabled);

    // Tick 1: single late sample (stale past SIM_FEEDBACK_STALE) -> tolerated even across
    // repeated `enable_state()` calls in the same control tick.
    let mut states = Vec::with_capacity(3);
    drv.read_joint_states_into(&mut states).unwrap();
    drv.shared.lock().unwrap().received_at = Some(Instant::now() - SIM_FEEDBACK_STALE - Duration::from_millis(20));
    assert_eq!(drv.enable_state(), EnableState::Enabled);
    assert_eq!(drv.enable_state(), EnableState::Enabled);
    assert_eq!(drv.enable_state(), EnableState::Enabled);

    // Tick 2: second consecutive late tick -> still tolerated (< SIM_TORQUE_PROOF_MISS_THRESHOLD).
    drv.read_joint_states_into(&mut states).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Enabled);

    // A fresh valid sample resets the consecutive miss counter back to zero.
    drv.shared.lock().unwrap().received_at = Some(Instant::now());
    drv.read_joint_states_into(&mut states).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Enabled);

    // Now simulate SIM_TORQUE_PROOF_MISS_THRESHOLD consecutive late ticks -> fails closed on tick N.
    drv.shared.lock().unwrap().received_at = Some(Instant::now() - SIM_FEEDBACK_STALE - Duration::from_millis(20));
    for miss in 1..SIM_TORQUE_PROOF_MISS_THRESHOLD {
        drv.read_joint_states_into(&mut states).unwrap();
        assert_eq!(
            drv.enable_state(),
            EnableState::Enabled,
            "miss {miss} of {} must remain tolerated",
            SIM_TORQUE_PROOF_MISS_THRESHOLD
        );
    }
    drv.read_joint_states_into(&mut states).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Unknown);

    // Reconfirm with a fresh sample, then switch to RT mode and contend the RX mutex for one tick:
    // `enable_state()` tolerates the single contended tick, while strict `torque_evidence_into()`
    // still fails closed immediately.
    drv.shared.lock().unwrap().received_at = Some(Instant::now());
    drv.set_rt_mode(true);
    drv.read_joint_states_into(&mut states).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Enabled);

    let lock = drv.test_rx_lock_handle();
    let _held = lock.lock();
    drv.read_joint_states_into(&mut states).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Enabled);
    let mut ev = [TorqueEvidence::UNKNOWN; 3];
    assert_eq!(drv.rt_ext().unwrap().torque_evidence_into(&mut ev), 3);
    assert!(ev.iter().all(|e| e.state == TorqueReg::Unknown));
    drop(_held);

    // A peer restart (session mismatch) fails closed immediately on the first check (zero grace).
    drv.shared.lock().unwrap().latest.as_mut().unwrap().session = 2;
    drv.read_joint_states_into(&mut states).unwrap();
    assert_eq!(drv.enable_state(), EnableState::Unknown);
}

#[path = "writer_keepalive_tests.rs"]
mod writer_keepalive_tests;
