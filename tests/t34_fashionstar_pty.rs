//! Linux PTY end-to-end tests for `FashionStarArmDriver::from_serial_transport` over real
//! half-duplex bounded serial I/O (`doc_based_unqualified`).

#![cfg(target_os = "linux")]

use std::ffi::CStr;
use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
use armd::driver::{ArmDriver, FashionStarArmDriver, JointTarget, TxBatchOutcome};
use armd::protocol::fashionstar::{
    self as wire, FashionStarConfigError, FashionStarDriverConfig, FashionStarJointConfig,
    FashionStarModelCheckConfig, FashionStarStatusPollConfig,
};
use armd::transport::serial::HalfDuplexProfile;
use armd::transport::{SerialTransport, SerialTransportConfig};

fn open_pty() -> (File, String, SerialTransport) {
    // SAFETY: posix_openpt returns a newly owned master fd on success.
    let fd = unsafe {
        libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC | libc::O_NONBLOCK)
    };
    assert!(fd >= 0);
    // SAFETY: fd is uniquely owned here.
    let master = unsafe { File::from_raw_fd(fd) };
    // SAFETY: fd is a live PTY master.
    assert_eq!(unsafe { libc::grantpt(fd) }, 0);
    // SAFETY: fd is a live PTY master.
    assert_eq!(unsafe { libc::unlockpt(fd) }, 0);
    let mut path_buf = [0; 256];
    // SAFETY: path_buf is writable for 256 bytes and fd is a live PTY master.
    assert_eq!(
        unsafe { libc::ptsname_r(fd, path_buf.as_mut_ptr(), path_buf.len()) },
        0
    );
    // SAFETY: ptsname_r writes a NUL-terminated path string on success.
    let path = unsafe { CStr::from_ptr(path_buf.as_ptr()) }
        .to_str()
        .unwrap()
        .to_owned();
    let serial = SerialTransport::open(SerialTransportConfig {
        port: path.clone(),
        baud_rate: 1_000_000,
        timeout: Duration::from_millis(20),
        low_latency_1ms: false,
        rs485_rts_on_send: None,
    })
    .unwrap();
    (master, path, serial)
}

#[test]
fn pty_from_serial_transport_port_baud_check_discovery_status_and_profile_params() {
    // A) Port/baud mismatch must fail closed.
    let (_m0, path0, serial0) = open_pty();
    let wrong_cfg = FashionStarDriverConfig {
        port: path0,
        baud_rate: 115_200, // baud mismatch vs 1_000_000
        joints: vec![
            FashionStarJointConfig {
                servo_id: 5,
                interval_ms: 40,
                power_limit: 850,
                zero_offset: 2048,
                measure_note: None,
            },
            FashionStarJointConfig {
                servo_id: 6,
                interval_ms: 55,
                power_limit: 920,
                zero_offset: 2048,
                measure_note: None,
            },
        ],
        half_duplex: HalfDuplexProfile::fashionstar_unqualified(),
        status_poll: FashionStarStatusPollConfig::default(),
        model_check: None,
    };
    let validated_wrong = wrong_cfg.validate().unwrap();
    assert!(matches!(
        FashionStarArmDriver::from_serial_transport(serial0, validated_wrong),
        Err(FashionStarConfigError::TransportMismatch { .. })
    ));

    // B) Matching port/baud wires half-duplex transport and runs Ping + model check + status + motion.
    let (mut master, path, serial) = open_pty();
    let cfg = FashionStarDriverConfig {
        port: path,
        baud_rate: 1_000_000,
        joints: vec![
            FashionStarJointConfig {
                servo_id: 5,
                interval_ms: 40,
                power_limit: 850,
                zero_offset: 2048,
                measure_note: None,
            },
            FashionStarJointConfig {
                servo_id: 6,
                interval_ms: 55,
                power_limit: 920,
                zero_offset: 2048,
                measure_note: None,
            },
        ],
        half_duplex: HalfDuplexProfile {
            tx_fifo_allowance: Some(Duration::from_micros(100)),
            rx_fifo_drain_allowance: Duration::from_millis(2),
            reply_wire_window: Duration::from_millis(15),
            device_parser_reset_quiet: Duration::from_millis(8),
            rx_to_tx_turnaround: Duration::from_millis(1),
            local_echo: false,
            expect_reply_on_set_commands: false,
        },
        status_poll: FashionStarStatusPollConfig::default(),
        model_check: Some(FashionStarModelCheckConfig {
            cmd_id: wire::CMD_QUERY_RAW_MAGNETIC,
            request_payload: vec![],
            expected_response_content: vec![0x42, 0x10],
            measure_note: Some("measure on hardware".into()),
        }),
    };
    let validated = cfg.validate().unwrap();
    let mut drv = FashionStarArmDriver::from_serial_transport(serial, validated).unwrap();

    let stop = Arc::new(AtomicBool::new(false));
    let stop_bg = stop.clone();
    let captured_motion = Arc::new(std::sync::Mutex::new(Vec::<Vec<u8>>::new()));
    let captured_bg = captured_motion.clone();

    let responder = std::thread::spawn(move || {
        let mut rx_buf = Vec::new();
        let mut chunk = [0u8; 64];
        while !stop_bg.load(Ordering::Acquire) {
            let mut pfd = libc::pollfd {
                fd: master.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: pfd is a valid single pollfd for a live file descriptor.
            let prc = unsafe { libc::poll(&mut pfd, 1, 5) };
            if prc > 0 && (pfd.revents & libc::POLLIN) != 0 {
                if let Ok(n) = master.read(&mut chunk) {
                    rx_buf.extend_from_slice(&chunk[..n]);
                    while let Ok((pkt, consumed)) = wire::parse_packet(&rx_buf) {
                        let raw_frame = rx_buf[..consumed].to_vec();
                        rx_buf.drain(..consumed);
                        match pkt.cmd_id {
                            wire::CMD_PING => {
                                let resp = wire::build_packet_with_header(
                                    wire::FASHIONSTAR_RESPONSE_HEADER,
                                    pkt.id,
                                    wire::CMD_PING,
                                    &[],
                                );
                                let _ = master.write_all(&resp);
                            }
                            wire::CMD_QUERY_RAW_MAGNETIC => {
                                let resp = wire::build_packet_with_header(
                                    wire::FASHIONSTAR_RESPONSE_HEADER,
                                    pkt.id,
                                    wire::CMD_QUERY_RAW_MAGNETIC,
                                    &[0x42, 0x10],
                                );
                                let _ = master.write_all(&resp);
                            }
                            wire::CMD_QUERY_STATUS => {
                                let mut payload = [0u8; 6];
                                payload[0..2].copy_from_slice(&12_300u16.to_le_bytes());
                                payload[2] = 37;
                                payload[3..5].copy_from_slice(&180i16.to_le_bytes());
                                payload[5] = 0;
                                let resp = wire::build_packet_with_header(
                                    wire::FASHIONSTAR_RESPONSE_HEADER,
                                    pkt.id,
                                    wire::CMD_QUERY_STATUS,
                                    &payload,
                                );
                                let _ = master.write_all(&resp);
                            }
                            wire::CMD_SET_SERVO_ANGLE => {
                                captured_bg.lock().unwrap().push(raw_frame);
                            }
                            _ => {}
                        }
                    }
                }
            }
        }
        master
    });

    // 1) Discovery + model verification over real PTY.
    let report = drv
        .verify_configured_servos(Duration::from_millis(800), Duration::from_millis(100))
        .expect("PTY discovery + model check");
    assert!(report.configured_all_present);
    assert!(report.model_mismatches.is_empty());

    // 2) Status poll over real PTY.
    std::thread::sleep(Duration::from_millis(5));
    let sample = drv
        .poll_status_bounded(0, Instant::now() + Duration::from_millis(300), 8)
        .unwrap()
        .expect("PTY status sample");
    assert_eq!(sample.id, 5);
    assert_eq!(sample.temperature_c, 37.0);
    assert!((sample.voltage_v - 12.3).abs() < 1e-4);
    assert_eq!(sample.current_ma, 180.0);

    // 3) Motion write uses configured per-axis interval/power (40/850 and 55/920).
    let targets = [JointTarget::position(0.25), JointTarget::position(-0.25)];
    for seq in 1..=6u64 {
        std::thread::sleep(Duration::from_millis(5));
        let cutoff = Instant::now() + Duration::from_millis(40);
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 16,
            tx_remaining: 6,
        });
        let outcome = drv.write_joint_targets_bounded(&targets).unwrap();
        drv.end_release();
        if outcome == TxBatchOutcome::Complete {
            break;
        }
    }
    std::thread::sleep(Duration::from_millis(20));
    stop.store(true, Ordering::Release);
    let _master = responder.join().unwrap();

    let frames = captured_motion.lock().unwrap().clone();
    assert_eq!(
        frames,
        [
            wire::build_set_angle(5, wire::rad_to_tenth_deg(0.25), 40, 850),
            wire::build_set_angle(6, wire::rad_to_tenth_deg(-0.25), 55, 920),
        ]
    );
}
