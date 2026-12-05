use super::*;

use std::ffi::CStr;
use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{AxisProbe, RtDriverExt};
use armd::driver::{ArmDriver, FashionStarArmDriver, JointTarget, TxBatchOutcome};
use armd::protocol::fashionstar as wire;
use armd::transport::serial::{HalfDuplexProfile, HalfDuplexRecoveryState};
use armd::transport::{SerialTransport, SerialTransportConfig, TransportError};

fn pty_pair(baud_rate: u32, profile: HalfDuplexProfile) -> (File, SerialTransport) {
    // SAFETY: posix_openpt takes flag bits; a successful result is an owned file descriptor.
    let fd = unsafe {
        libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC | libc::O_NONBLOCK)
    };
    assert!(fd >= 0, "posix_openpt: {}", std::io::Error::last_os_error());
    // SAFETY: fd is newly opened and uniquely owned here.
    let master = unsafe { File::from_raw_fd(fd) };
    // SAFETY: fd is a live PTY master.
    assert_eq!(unsafe { libc::grantpt(fd) }, 0);
    // SAFETY: fd is a live PTY master.
    assert_eq!(unsafe { libc::unlockpt(fd) }, 0);
    let mut path = [0; 256];
    // SAFETY: path is writable for 256 bytes and fd is a live PTY master.
    assert_eq!(
        unsafe { libc::ptsname_r(fd, path.as_mut_ptr(), path.len()) },
        0
    );
    // SAFETY: successful ptsname_r writes a NUL-terminated path string.
    let path = unsafe { CStr::from_ptr(path.as_ptr()) };
    let serial = SerialTransport::open(SerialTransportConfig {
        port: path.to_str().unwrap().to_owned(),
        baud_rate,
        timeout: Duration::from_millis(50),
        low_latency_1ms: false,
        rs485_rts_on_send: None,
    })
    .unwrap()
    .with_half_duplex_profile(profile);
    (master, serial)
}

fn master_readable(master: &File, timeout_ms: libc::c_int) -> bool {
    let mut pfd = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    // SAFETY: pfd is one valid pollfd for a live file descriptor.
    match unsafe { libc::poll(&mut pfd, 1, timeout_ms) } {
        0 => false,
        1 => (pfd.revents & libc::POLLIN) != 0,
        _ => panic!("PTY poll failed: {}", std::io::Error::last_os_error()),
    }
}

fn read_exact_master(master: &mut File, out: &mut [u8], timeout: Duration) {
    let deadline = Instant::now() + timeout;
    let mut got = 0;
    while got < out.len() {
        let rem = deadline.saturating_duration_since(Instant::now());
        assert!(
            !rem.is_zero() && master_readable(master, rem.as_millis().max(1) as libc::c_int),
            "timed out waiting for PTY bytes ({got}/{})",
            out.len()
        );
        let n = master.read(&mut out[got..]).unwrap();
        assert!(n > 0, "PTY master EOF after {got} bytes");
        got += n;
    }
}

fn fast_pty_profile() -> HalfDuplexProfile {
    HalfDuplexProfile {
        tx_fifo_allowance: Some(Duration::from_micros(100)),
        rx_fifo_drain_allowance: Duration::from_millis(2),
        reply_wire_window: Duration::from_millis(25),
        device_parser_reset_quiet: Duration::from_millis(10),
        rx_to_tx_turnaround: Duration::from_millis(1),
        local_echo: false,
        expect_reply_on_set_commands: false,
    }
}

#[test]
fn pty_half_duplex_blocks_tx_while_reply_window_open_with_empty_rx() {
    let (mut master, mut serial) = pty_pair(1_000_000, fast_pty_profile());
    let query1 = wire::build_query_angle(1);
    let query2 = wire::build_query_angle(2);

    assert_eq!(serial.half_duplex_write(&query1).unwrap(), query1.len());
    let mut wire_rx = [0u8; 6];
    read_exact_master(&mut master, &mut wire_rx, Duration::from_millis(200));
    assert_eq!(wire_rx.as_slice(), query1.as_slice());

    // Host RX is completely empty, yet the previous query's reply_wire_window (25 ms) is still open.
    let mut buf = [0u8; 16];
    assert_eq!(serial.half_duplex_read(&mut buf).unwrap(), 0);
    assert!(matches!(
        serial.half_duplex_write(&query2),
        Err(TransportError::WouldBlock)
    ));
    assert!(!master_readable(&master, 5));

    // After reply_wire_window elapses, TX admits query2 cleanly.
    std::thread::sleep(Duration::from_millis(30));
    assert_eq!(serial.half_duplex_write(&query2).unwrap(), query2.len());
    read_exact_master(&mut master, &mut wire_rx, Duration::from_millis(200));
    assert_eq!(wire_rx.as_slice(), query2.as_slice());
}

#[test]
fn pty_complete_reply_unlocks_next_tx_before_full_reply_window() {
    let profile = HalfDuplexProfile {
        reply_wire_window: Duration::from_millis(250),
        rx_to_tx_turnaround: Duration::from_millis(2),
        ..fast_pty_profile()
    };
    let (mut master, mut serial) = pty_pair(1_000_000, profile);

    let query1 = wire::build_query_angle(1);
    let query2 = wire::build_query_angle(2);
    assert_eq!(serial.half_duplex_write(&query1).unwrap(), query1.len());
    let mut req = [0u8; 6];
    read_exact_master(&mut master, &mut req, Duration::from_millis(200));

    // Peer sends half-duplex echo + valid response frame for ID 1.
    let reply = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &450_i16.to_le_bytes(),
    );
    master.write_all(&req).unwrap();
    master.write_all(&reply).unwrap();

    let mut rx = [0u8; 32];
    let mut total = 0;
    let deadline = Instant::now() + Duration::from_millis(200);
    while total < req.len() + reply.len() && Instant::now() < deadline {
        total += serial.half_duplex_read(&mut rx[total..]).unwrap();
        if total < req.len() + reply.len() {
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    assert_eq!(total, req.len() + reply.len());

    // After turnaround (2 ms) — far below the 250 ms reply_wire_window — next TX succeeds.
    std::thread::sleep(Duration::from_millis(4));
    assert_eq!(serial.half_duplex_write(&query2).unwrap(), query2.len());
    read_exact_master(&mut master, &mut req, Duration::from_millis(200));
    assert_eq!(req.as_slice(), query2.as_slice());
}

#[test]
fn pty_clean_recovery_preserves_queued_tx_and_drains_stale_rx() {
    let profile = HalfDuplexProfile {
        tx_fifo_allowance: Some(Duration::from_micros(200)),
        rx_fifo_drain_allowance: Duration::from_millis(5),
        reply_wire_window: Duration::from_millis(5),
        device_parser_reset_quiet: Duration::from_millis(10),
        rx_to_tx_turnaround: Duration::from_millis(1),
        local_echo: false,
        expect_reply_on_set_commands: false,
    };
    let (mut master, mut serial) = pty_pair(1_000_000, profile);

    let torque = wire::build_set_torque(1, true);
    assert_eq!(serial.half_duplex_write(&torque).unwrap(), torque.len());

    // Before master reads, TIOCOUTQ > 0; clean recover() must return false and preserve TX bytes!
    assert!(!serial.half_duplex_recover().unwrap());
    assert_eq!(
        serial.half_duplex_recovery_state(),
        HalfDuplexRecoveryState::RecoveringClean
    );

    // Master must still receive the entire uncorrupted torque command.
    let mut got_tx = [0u8; 7];
    read_exact_master(&mut master, &mut got_tx, Duration::from_millis(200));
    assert_eq!(got_tx.as_slice(), torque.as_slice());

    // Inject stale RX bytes while clean recovery is active; recovery must drain and extend quiet window.
    let stale = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &123_i16.to_le_bytes(),
    );
    master.write_all(&stale).unwrap();
    let drain_deadline = Instant::now() + Duration::from_millis(200);
    while serial.rx_inq_bytes().unwrap_or(0) < stale.len() && Instant::now() < drain_deadline {
        std::thread::sleep(Duration::from_millis(1));
    }
    assert!(!serial.half_duplex_recover().unwrap());
    assert_eq!(
        serial.half_duplex_diagnostics().recovery_rx_bytes_discarded,
        stale.len() as u64
    );

    // Wait out the extended clean quiet window; recover() certifies true with empty RX.
    std::thread::sleep(Duration::from_millis(10));
    assert!(serial.half_duplex_recover().unwrap());
    assert_eq!(
        serial.half_duplex_recovery_state(),
        HalfDuplexRecoveryState::Idle
    );
    assert_eq!(serial.rx_inq_bytes(), Some(0));
}

#[test]
fn pty_disconnect_fails_closed_on_read_write_and_recover() {
    let (master, mut serial) = pty_pair(1_000_000, fast_pty_profile());
    drop(master);

    let mut rx = [0u8; 16];
    assert!(matches!(
        serial.half_duplex_read(&mut rx),
        Err(TransportError::Io(_))
    ));
    assert!(matches!(
        serial.half_duplex_recover(),
        Err(TransportError::Io(_))
    ));

    let pkt = wire::build_set_torque(1, false);
    assert!(matches!(
        serial.half_duplex_write(&pkt),
        Err(TransportError::Io(_))
    ));
    // Follow-up write also fails closed (either `Io` from `TIOCOUTQ` on hangup or `Protocol` if
    // the write itself latched `DirtyPartialTx`).
    assert!(matches!(
        serial.half_duplex_write(&pkt),
        Err(TransportError::Io(_) | TransportError::Protocol(_))
    ));
}

#[test]
fn pty_fashionstar_driver_round_trip_preserves_unqualified_flag_and_decodes_angles() {
    let profile = HalfDuplexProfile {
        // PTY has zero transceiver turnaround; `rt_service_survey` immediately issues the next
        // axis query upon receiving the previous reply without sleeping for a turnaround guard.
        rx_to_tx_turnaround: Duration::ZERO,
        ..fast_pty_profile()
    };
    let (mut master, serial) = pty_pair(1_000_000, profile);
    let mut driver = FashionStarArmDriver::new(serial, vec![1, 2]).with_bounded_serial_io(
        SerialTransport::half_duplex_read,
        SerialTransport::half_duplex_write,
        SerialTransport::half_duplex_recover,
    );
    assert!(driver.rt_ext().unwrap().doc_based_unqualified());

    // 1) Motion command on axis 1 over real PTY.
    let targets = [JointTarget::position(0.3), JointTarget::position(-0.3)];
    begin(&mut driver, 1, Instant::now() + Duration::from_millis(50), 16, 8);
    let outcome = driver.write_joint_targets_bounded(&targets).unwrap();
    assert!(matches!(
        outcome,
        TxBatchOutcome::Deferred { pending: 1 } | TxBatchOutcome::Complete
    ));
    driver.end_release();

    let mut m1 = [0u8; 12];
    read_exact_master(&mut master, &mut m1, Duration::from_millis(200));
    assert_eq!(
        m1.as_slice(),
        wire::build_set_angle(1, wire::rad_to_tenth_deg(0.3), 20, 1000).as_slice()
    );

    if matches!(outcome, TxBatchOutcome::Deferred { .. }) {
        std::thread::sleep(Duration::from_millis(2));
        begin(&mut driver, 2, Instant::now() + Duration::from_millis(50), 16, 8);
        assert_eq!(
            driver.write_joint_targets_bounded(&targets).unwrap(),
            TxBatchOutcome::Complete
        );
        driver.end_release();
        let mut m2 = [0u8; 12];
        read_exact_master(&mut master, &mut m2, Duration::from_millis(200));
        assert_eq!(
            m2.as_slice(),
            wire::build_set_angle(2, wire::rad_to_tenth_deg(-0.3), 20, 1000).as_slice()
        );
    }

    // 2) Angle query + fragmented half-duplex echo + response over real PTY.
    std::thread::sleep(Duration::from_millis(5));
    let mut states = Vec::with_capacity(2);
    let cutoff = Instant::now() + Duration::from_millis(50);
    begin(&mut driver, 3, cutoff, 16, 8);
    driver.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    driver.service_post_output().unwrap();
    driver.end_release();

    let mut q1 = [0u8; 6];
    read_exact_master(&mut master, &mut q1, Duration::from_millis(200));
    assert_eq!(q1.as_slice(), wire::build_query_angle(1).as_slice());

    let reply1 = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &(-300_i16).to_le_bytes(),
    );
    master.write_all(&q1).unwrap();
    master.write_all(&reply1[..3]).unwrap();
    std::thread::sleep(Duration::from_millis(3));
    let cutoff = Instant::now() + Duration::from_millis(50);
    begin(&mut driver, 4, cutoff, 16, 0);
    driver.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    driver.end_release();
    assert_eq!(states[0].position, 0.0);

    master.write_all(&reply1[3..]).unwrap();
    std::thread::sleep(Duration::from_millis(3));
    let cutoff = Instant::now() + Duration::from_millis(50);
    begin(&mut driver, 5, cutoff, 16, 0);
    driver.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    driver.end_release();
    assert!((states[0].position - wire::tenth_deg_to_rad(-300)).abs() < 1e-5);

    // 3) Startup status survey over real PTY with responder thread (keep PTY master alive until
    // `startup_probe` finishes draining the final reply).
    std::thread::sleep(Duration::from_millis(10));
    let done = Arc::new(AtomicBool::new(false));
    let done_bg = done.clone();
    let responder = std::thread::spawn(move || {
        for expected_id in [1u8, 2u8] {
            let mut req = [0u8; 6];
            read_exact_master(&mut master, &mut req, Duration::from_millis(500));
            assert_eq!(req.as_slice(), wire::build_query_status(expected_id).as_slice());
            let resp = wire::build_packet_with_header(
                wire::FASHIONSTAR_RESPONSE_HEADER,
                expected_id,
                wire::CMD_QUERY_STATUS,
                &[0xD8, 0x1D, 32, 0, 0, 0],
            );
            master.write_all(&resp).unwrap();
        }
        while !done_bg.load(Ordering::Acquire) {
            std::thread::sleep(Duration::from_millis(1));
        }
        master
    });
    let mut probes = [AxisProbe::Silent; 2];
    let report = driver
        .rt_ext_mut()
        .unwrap()
        .startup_probe(Instant::now() + Duration::from_millis(500), &mut probes);
    done.store(true, Ordering::Release);
    let _master = responder.join().unwrap();
    assert!(report.complete, "{report:?}");
    assert!(probes.iter().all(|p| matches!(p, AxisProbe::Answered { .. })));
}

#[test]
fn pty_open_locked_holds_flock_until_transport_dropped() {
    let dir = tempfile::tempdir().unwrap();
    let lock_path = dir.path().join("fs-serial.lock");
    let lock_file = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .open(&lock_path)
        .unwrap();
    // SAFETY: lock_file owns a live descriptor.
    assert_eq!(
        unsafe { libc::flock(lock_file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) },
        0
    );

    // Create PTY and open with `open_locked`.
    let fd = unsafe {
        libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC | libc::O_NONBLOCK)
    };
    assert!(fd >= 0);
    let _master = unsafe { File::from_raw_fd(fd) };
    assert_eq!(unsafe { libc::grantpt(fd) }, 0);
    assert_eq!(unsafe { libc::unlockpt(fd) }, 0);
    let mut path = [0; 256];
    assert_eq!(unsafe { libc::ptsname_r(fd, path.as_mut_ptr(), path.len()) }, 0);
    let path = unsafe { CStr::from_ptr(path.as_ptr()) };

    let serial = SerialTransport::open_locked(
        SerialTransportConfig {
            port: path.to_str().unwrap().to_owned(),
            baud_rate: 1_000_000,
            timeout: Duration::from_millis(50),
            low_latency_1ms: false,
            rs485_rts_on_send: None,
        },
        lock_file,
    )
    .unwrap();

    // Competing flock must fail with EWOULDBLOCK while transport is open.
    let probe = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(&lock_path)
        .unwrap();
    assert_ne!(
        unsafe { libc::flock(probe.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) },
        0
    );
    assert_eq!(
        std::io::Error::last_os_error().kind(),
        std::io::ErrorKind::WouldBlock
    );

    drop(serial);
    assert_eq!(
        unsafe { libc::flock(probe.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) },
        0
    );
}
