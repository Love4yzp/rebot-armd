#![cfg(target_os = "linux")]

use std::ffi::CStr;
use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::time::{Duration, Instant};

use armd::transport::{BoundedIoError, SerialTransport, SerialTransportConfig, Transport};

fn pty_serial_pair() -> (File, SerialTransport) {
    // SAFETY: posix_openpt takes flag bits; a successful result is an owned file descriptor.
    let fd = unsafe {
        libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC | libc::O_NONBLOCK)
    };
    assert!(fd >= 0, "posix_openpt: {}", std::io::Error::last_os_error());
    // SAFETY: fd is newly opened and has no other owner.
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
    // SAFETY: a successful ptsname_r writes a NUL-terminated string into path.
    let path = unsafe { CStr::from_ptr(path.as_ptr()) };
    let serial = SerialTransport::open(SerialTransportConfig {
        port: path.to_str().unwrap().to_owned(),
        baud_rate: 1_000_000,
        timeout: Duration::from_millis(50),
        low_latency_1ms: false,
        rs485_rts_on_send: None,
    })
    .unwrap();
    (master, serial)
}

fn master_readable(master: &File, timeout_ms: libc::c_int) -> bool {
    let mut readiness = libc::pollfd {
        fd: master.as_raw_fd(),
        events: libc::POLLIN,
        revents: 0,
    };
    // SAFETY: readiness is one writable pollfd for a live descriptor.
    match unsafe { libc::poll(&mut readiness, 1, timeout_ms) } {
        0 => false,
        1 => {
            assert_eq!(readiness.revents, libc::POLLIN);
            true
        }
        _ => panic!("PTY poll failed: {}", std::io::Error::last_os_error()),
    }
}

#[test]
fn expired_and_fenced_writes_leave_the_pty_empty() {
    let (master, mut serial) = pty_serial_pair();
    assert!(serial.supports_bounded_io());
    let request = [0xff, 0xff, 1, 2, 1, 0xfb];
    let mut called = false;
    let result = serial.write_bounded_fenced(&request, Instant::now(), &mut || {
        called = true;
        true
    });
    assert_eq!(result, Err(BoundedIoError::BudgetExhausted));
    assert!(!called);
    assert!(!master_readable(&master, 20));
    assert_eq!(
        serial.write_bounded_fenced(
            &request,
            Instant::now() + Duration::from_secs(1),
            &mut || false,
        ),
        Err(BoundedIoError::Fenced),
    );
    assert!(!master_readable(&master, 20));
}

#[test]
fn bounded_serial_round_trip_transfers_exact_bytes() {
    let (mut master, mut serial) = pty_serial_pair();
    let request = [0xff, 0xff, 1, 2, 1, 0xfb];
    let response = [0xff, 0xff, 1, 2, 0, 0xfc];
    let deadline = Instant::now() + Duration::from_secs(1);

    serial.write_bounded(&request, deadline).unwrap();
    let mut sent = [0; 6];
    let mut filled = 0;
    while filled < sent.len() {
        let remaining = deadline.saturating_duration_since(Instant::now());
        assert!(master_readable(
            &master,
            remaining.as_millis() as libc::c_int
        ));
        let count = master.read(&mut sent[filled..]).unwrap();
        assert!(count > 0, "PTY request stopped after {filled} bytes");
        filled += count;
    }
    assert_eq!(sent, request);
    let mut buffer = [0; 16];
    assert_eq!(serial.try_read_nonblocking(&mut buffer), Ok(0));

    master.write_all(&response).unwrap();
    let mut received = [0; 6];
    let mut filled = 0;
    while filled < received.len() {
        let count = serial
            .read_bounded(&mut received[filled..], deadline)
            .unwrap();
        assert!(count > 0, "PTY response stopped after {filled} bytes");
        filled += count;
    }
    assert_eq!(received, response);
    assert_eq!(serial.try_read_nonblocking(&mut buffer), Ok(0));
}

#[test]
fn cutoff_crossed_during_fence_leaves_the_pty_empty() {
    let (mut master, mut serial) = pty_serial_pair();
    let deadline = Instant::now() + Duration::from_millis(50);
    let mut called = false;
    let result = serial.write_bounded_fenced(&[0xff; 6], deadline, &mut || {
        called = true;
        std::thread::sleep(deadline.saturating_duration_since(Instant::now()));
        true
    });
    assert!(called);
    assert_eq!(result, Err(BoundedIoError::BudgetExhausted));
    assert_eq!(
        master.read(&mut [0; 16]).unwrap_err().kind(),
        std::io::ErrorKind::WouldBlock
    );
}

#[test]
fn disconnected_pty_does_not_report_a_drained_queue() {
    let (master, mut serial) = pty_serial_pair();
    drop(master);
    let mut buffer = [0; 16];

    assert_eq!(
        serial.try_read_nonblocking(&mut buffer),
        Err(BoundedIoError::OsError(libc::EIO)),
    );
    assert_eq!(
        serial.read_bounded(&mut buffer, Instant::now() + Duration::from_secs(1)),
        Err(BoundedIoError::OsError(libc::EIO)),
    );
}

#[test]
fn bounded_read_expires_when_no_bytes_arrive() {
    let (_master, mut serial) = pty_serial_pair();
    let mut buffer = [0; 16];
    let deadline = Instant::now() + Duration::from_millis(2);

    assert_eq!(serial.read_bounded(&mut buffer, deadline), Ok(0));
    assert!(Instant::now() >= deadline);
}

#[test]
fn sc16is752_fifo_allowance_grows_at_lower_baud() {
    let mut config = SerialTransportConfig {
        port: "/dev/ttySC0".to_owned(),
        baud_rate: 1_000_000,
        ..SerialTransportConfig::default()
    };
    assert_eq!(
        config.default_tx_fifo_allowance(),
        Duration::from_micros(700)
    );

    config.baud_rate = 115_200;
    assert_eq!(
        config.default_tx_fifo_allowance(),
        Duration::from_nanos(5_615_556)
    );
}

#[test]
fn bounded_read_checks_fence_again_after_wait_before_consuming_rx() {
    let (mut master, mut serial) = pty_serial_pair();
    let mut checks = 0;
    let mut buffer = [0; 1];
    let result = serial.read_bounded_fenced(
        &mut buffer,
        Instant::now() + Duration::from_secs(1),
        &mut || {
            checks += 1;
            if checks == 2 {
                master.write_all(&[0x5a]).unwrap();
            }
            checks < 3
        },
    );
    assert_eq!(result, Err(BoundedIoError::Fenced));
    assert_eq!(checks, 3);
    assert_eq!(
        serial.read_bounded(&mut buffer, Instant::now() + Duration::from_secs(1)),
        Ok(1)
    );
    assert_eq!(buffer, [0x5a]);
}

#[cfg(feature = "testing")]
#[test]
fn pty_line_enforces_goal_echo_interlock_and_62b_pose_ceiling() {
    use armd::driver::rt_contract::ReleaseIo;
    use armd::protocol::feetech::testing_line::{
        ClosureOutcome, EchoMode, FenceSources, Line, PumpBudget, RxSinkBuf, Tx, TxClass, TxFence,
        TxRefusal, TxRequest, WriteClosure, DEFAULT_BYTE_CEILING,
    };
    use armd::protocol::feetech::{
        build_sync_read, build_sync_write_positions, calculate_checksum, REG_PRESENT_POSITION,
        REG_TORQUE_ENABLE,
    };

    let (mut master, serial) = pty_serial_pair();
    let mut line = Line::new(serial);
    line.set_echo_mode(EchoMode::Required);
    line.set_strict_byte_gate(true);
    let (srcs, ids) = (FenceSources::default(), [1u8, 2, 3, 4, 5, 6]);
    let goal = build_sync_write_positions(&ids.map(|id| (id, 2048u16))).unwrap();
    let pose = build_sync_read(&ids, REG_PRESENT_POSITION, 2).unwrap();
    let bad98 = build_sync_read(&ids, REG_PRESENT_POSITION, 8).unwrap();
    let ret = build_sync_read(&ids, REG_TORQUE_ENABLE, 2).unwrap();
    let mk_req = |class, reply| TxRequest {
        class, expect_reply: reply, tx_deadline: Instant::now() + Duration::from_millis(500),
        close_deadline: Some(Instant::now() + Duration::from_secs(1)),
        positive_window: reply.then_some(Duration::from_millis(500)),
        reply_window: reply.then_some(Duration::from_millis(800)), min_close_reserve: Duration::from_millis(5),
    };
    let read_exact_pty = |m: &mut File, out: &mut [u8]| {
        let mut got = 0;
        while got < out.len() { assert!(master_readable(m, 200)); got += m.read(&mut out[got..]).unwrap(); }
    };

    let now = Instant::now();
    line.begin_release(ReleaseIo { release_seq: 1, tx_cutoff: now + Duration::from_secs(1), rx_remaining: 64, tx_remaining: 3 });
    let mut sink = RxSinkBuf::new(now);
    assert!(line.pump_bounded(PumpBudget { max_probes: 4, deadline: now + Duration::from_millis(20), allow_bounded_wait: false }, &mut sink, &mut || true).unwrap().saw_empty);

    // Pre-TX 62 B gate & retired 0x28/2 emit zero bytes on the PTY.
    assert_eq!(line.tx_exchange(mk_req(TxClass::AncillaryRead, true), &bad98, &TxFence::NONE, &srcs).tx, Tx::NotSent(TxRefusal::ByteCeilingExceeded { bytes: 98, ceiling: DEFAULT_BYTE_CEILING }));
    assert_eq!(line.tx_exchange(mk_req(TxClass::AuthorityRead, true), &ret, &TxFence::NONE, &srcs).tx, Tx::NotSent(TxRefusal::InvalidShape("FEETECH_RETIRED_SHAPE_0X28_2")));
    assert!(!master_readable(&master, 10));

    // Send 26 B goal; without echo drain (even on next release), 62 B PoseRead fails with EchoPending + 0 PTY bytes.
    assert!(matches!(line.tx_exchange(mk_req(TxClass::Hold, false), &goal, &TxFence::NONE, &srcs).tx, Tx::Proven { .. }));
    let mut sent = [0u8; 26];
    read_exact_pty(&mut master, &mut sent);
    assert_eq!(sent.as_slice(), goal.as_slice());
    line.end_release();
    line.begin_release(ReleaseIo { release_seq: 2, tx_cutoff: Instant::now() + Duration::from_secs(1), rx_remaining: 64, tx_remaining: 3 });
    assert_eq!(line.tx_exchange(mk_req(TxClass::PoseRead, true), &pose, &TxFence::NONE, &srcs).tx, Tx::NotSent(TxRefusal::EchoPending));
    assert!(!master_readable(&master, 10));

    // Drain exact 26 B echo + real TIOCOUTQ == 0 -> 62 B 6-ID PoseRead succeeds cleanly.
    master.write_all(&sent).unwrap();
    let drained = line.pump_bounded(PumpBudget { max_probes: 8, deadline: Instant::now() + Duration::from_millis(200), allow_bounded_wait: true }, &mut sink, &mut || true).unwrap();
    assert!(drained.echo_complete && drained.saw_empty);
    assert!(matches!(line.close_write(None), WriteClosure::Clean { .. }));
    let opened = line.tx_exchange(mk_req(TxClass::PoseRead, true), &pose, &TxFence::NONE, &srcs);
    assert!(matches!(opened.tx, Tx::Proven { .. }) && opened.total_wire_bytes == 62);
    let mut req_rx = [0u8; 14];
    read_exact_pty(&mut master, &mut req_rx);
    assert_eq!(req_rx.as_slice(), pose.as_slice());

    let mut wire = req_rx.to_vec();
    for id in ids {
        let p = (2048u16 + u16::from(id)).to_le_bytes();
        wire.extend_from_slice(&[0xff, 0xff, id, 4, 0, p[0], p[1], calculate_checksum(id, 4, 0, &p)]);
    }
    assert_eq!(wire.len(), 62);
    master.write_all(&wire).unwrap();
    let mut psink = RxSinkBuf::new(Instant::now());
    let pumped = line.pump_bounded(PumpBudget { max_probes: 17, deadline: Instant::now() + Duration::from_millis(300), allow_bounded_wait: true }, &mut psink, &mut || true).unwrap();
    assert!(pumped.saw_empty && pumped.exchange_complete && psink.as_slice().len() == 6, "{pumped:?}");
    assert_eq!(line.close_exchange(Some(Instant::now() + Duration::from_millis(50))).outcome, ClosureOutcome::CleanComplete);
}
