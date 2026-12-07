//! Simulator socket and writer-session bootstrap.

use super::*;

impl SimArmDriver {
    /// Connect to the simulator at `addr` (`udp://host:port` or `host:port`).
    pub fn connect(addr: &str, dof: usize) -> std::io::Result<Self> {
        Self::connect_inner(resolve(addr)?, dof, None, Self::prespawn_receiver()?)
    }

    /// Acquire custody of the resolved peer before opening the UDP socket.
    pub fn connect_locked(
        addr: &str,
        dof: usize,
        lock_peer: impl FnOnce(SocketAddr) -> std::io::Result<std::fs::File>,
    ) -> std::io::Result<Self> {
        let peer = resolve(addr)?;
        let receiver = Self::prespawn_receiver()?;
        Self::connect_inner(peer, dof, Some(lock_peer(peer)?), receiver)
    }

    fn prespawn_receiver() -> std::io::Result<crate::rt_core::executor::ParkedWorker> {
        crate::rt_core::executor::ParkedWorker::spawn("armd-sim-rx", false).map_err(|error| {
            std::io::Error::other(format!(
                "failed to spawn armd-sim-rx: {error}; check OS thread limits and retry simulator startup"
            ))
        })
    }

    fn connect_inner(
        peer: SocketAddr,
        dof: usize,
        lock: Option<std::fs::File>,
        receiver: crate::rt_core::executor::ParkedWorker,
    ) -> std::io::Result<Self> {
        let bind: SocketAddr = if peer.is_ipv4() { "0.0.0.0:0" } else { "[::]:0" }.parse().expect("literal");
        let socket = UdpSocket::bind(bind)?;
        socket.connect(peer)?;
        // HELLO and the receiver share the same socket timeout. Configure it before
        // sending HELLO so an accepted writer session needs no socket setup.
        socket.set_read_timeout(Some(Duration::from_millis(10)))?;
        let shared = Arc::new(Mutex::new(Shared {
            latest: None,
            received_at: None,
            enable_ack_at: None,
            continuity_epoch: 1,
            incompatible: false,
        }));
        let rejected = Arc::new(AtomicU64::new(0));
        let stop = Arc::new(AtomicBool::new(false));
        let writer = Arc::new(Writer::default());
        let rx_keepalives_sent = Arc::new(AtomicU64::new(0));
        let last_send_ms = Arc::new(AtomicU64::new(0));
        let epoch = Instant::now();
        let keepalive_bytes = serde_json::to_vec(&SimCommand {
            v: PROTOCOL_VERSION,
            kind: "poll".into(),
            seq: 0,
            session: None,
            writer_id: None,
            enable: None,
            targets: None,
        })
        .expect("serialisable");
        let (hello_pending, wait_for_hello) = std::sync::mpsc::channel::<std::convert::Infallible>();
        let thread = {
            let (socket, shared, rejected, stop, writer, rx_keepalives_sent, last_send_ms, keepalive) = (
                socket.try_clone()?,
                shared.clone(),
                rejected.clone(),
                stop.clone(),
                writer.clone(),
                rx_keepalives_sent.clone(),
                last_send_ms.clone(),
                keepalive_bytes.clone(),
            );
            receiver.start(move || {
                // Dropping the gate wakes RX on both HELLO outcomes. Only a
                // published bootstrap state grants permission to run the receiver.
                let _ = wait_for_hello.recv();
                if shared.lock().unwrap_or_else(|e| e.into_inner()).latest.is_none() {
                    return;
                }
                receiver_loop(
                    socket,
                    dof,
                    shared,
                    rejected,
                    stop,
                    writer,
                    rx_keepalives_sent,
                    last_send_ms,
                    epoch,
                    keepalive,
                )
            })?
        };
        let bootstrap = connect_state(&socket, dof)?;
        let writer_session = bootstrap.session;
        let writer_id = bootstrap.writer_id;
        {
            let mut state = shared.lock().unwrap_or_else(|e| e.into_inner());
            state.latest = Some(bootstrap);
            state.received_at = Some(Instant::now());
        }
        drop(hello_pending);
        let mut driver = Self {
            socket, dof, shared, rejected, stop, writer, rx_keepalives_sent,
            owner_keepalives_sent: 0, last_send_ms, epoch, thread: Some(thread),
            seq: 0, enable_requested: false, enable_seq: 0, writer_session, writer_id,
            rx_poll_epoch: 1,
            last_confirmed_torque_seq: AtomicU64::new(0),
            last_confirmed_torque_enabled: AtomicBool::new(false),
            torque_proof_misses: AtomicU8::new(0),
            torque_proof_miss_epoch: AtomicU64::new(u64::MAX),
            modes: vec![JointMode::Position; dof],
            modes_uncertain: false,
            cached: vec![JointState::default(); dof],
            cached_loads: vec![0.0; dof],
            cached_torques: vec![0.0; dof],
            cached_ack: 0,
            cached_enabled: false,
            cached_received_at: None,
            cached_continuity_epoch: 0,
            cached_stamp: None,
            cached_incompatible: false,
            cmd_targets: Vec::with_capacity(dof),
            cmd_hold_targets: Vec::with_capacity(dof),
            tx_buf: Vec::with_capacity(1024),
            keepalive_bytes,
            load_only_feedback: false,
            zero_offsets: Some(vec![0.0; dof]),
            torque_hs: None,
            abort_flag: None,
            estop_state: None,
            estop_gate: None,
            stopped_disable_gate: None,
            tx_release_deadline: None,
            release: None,
            safe_hold_release_affected: 0,
            startup_hold_modes: [None; crate::rt_core::mailbox::MAX_DOF],
            startup_hold_tx: None,
            startup_hold_tracking: false,
            control_release_seq: None,
            release_tx_attempts: 0,
            release_tx_limit: None,
            stop_unsent_since: [None; crate::rt_core::mailbox::MAX_DOF],
            #[cfg(any(test, feature = "testing"))]
            test_next_datagram_outcome: None,
            #[cfg(feature = "testing")]
            test_owner_send_attempts: 0,
            before_send_hook: None,
            #[cfg(test)]
            test_clock: None,
            #[cfg(test)]
            at_socket_send_hook: None,
            last_shadow_sample: None,
            #[cfg(not(target_arch = "wasm32"))]
            shadow_staging: crate::torque::shadow::ShadowDriverStaging::new(false),
            _startup_lock: lock,
        };
        driver.refresh_from_rx();
        Ok(driver)
    }
}
