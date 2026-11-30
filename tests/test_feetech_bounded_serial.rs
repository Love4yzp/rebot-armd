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
