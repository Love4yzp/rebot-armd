//! Mock UART and Linux PTY integration tests for FashionStar driver/codec on the half-duplex
//! bounded serial transport (`doc_based_unqualified`).

use std::collections::VecDeque;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{AxisProbe, ReleaseIo, RtDriverExt, TorqueReg};
use armd::driver::{
    ArmDriver, ArmDriverError, FashionStarArmDriver, JointTarget, RestPoseGateStatus,
    StoppedDisableGate, TxBatchOutcome,
};
use armd::model::ArmConfig;
use armd::protocol::fashionstar::{
    self as wire, FashionStarAngleParams, FashionStarAxisTelemetry, FashionStarConfigError,
    FashionStarDiscoveryOptions, FashionStarDriverConfig, FashionStarJointConfig,
    FashionStarModelCheckConfig, FashionStarStatusBitsConfig, FashionStarStatusPollConfig,
    ModelCheckOutcome, QUALIFICATION_STATUS,
};
use armd::transport::serial::{
    HalfDuplexOps, HalfDuplexProfile, HalfDuplexRecoveryState, HalfDuplexState,
};
use armd::transport::{DriverClock, MockClock, MockTransport, Transport, TransportError};

// =========================================================================
// Stateful Mock Half-Duplex UART Bus (backed by real `HalfDuplexState`)
// =========================================================================

#[derive(Clone)]
struct MockServo {
    id: u8,
    angle_tenth_deg: i16,
    voltage_mv: u16,
    temp_c: u8,
    current_ma: i16,
    status: u8,
    model_cmd: Option<u8>,
    model_reply: Vec<u8>,
    online: bool,
    silent_angle: bool,
    silent_status: bool,
    silent_ping: bool,
    silent_model: bool,
    delay_angle: Option<Duration>,
    delay_status: Option<Duration>,
    delay_ping: Option<Duration>,
    duplicate_angle_reply: Option<i16>,
}

impl MockServo {
    fn new(id: u8) -> Self {
        Self {
            id,
            angle_tenth_deg: 0,
            voltage_mv: 12_100,
            temp_c: 31,
            current_ma: 140,
            status: 0,
            model_cmd: None,
            model_reply: Vec::new(),
            online: true,
            silent_angle: false,
            silent_status: false,
            silent_ping: false,
            silent_model: false,
            delay_angle: None,
            delay_status: None,
            delay_ping: None,
            duplicate_angle_reply: None,
        }
    }

    fn status_payload(&self) -> [u8; 6] {
        let [v0, v1] = self.voltage_mv.to_le_bytes();
        let [c0, c1] = self.current_ma.to_le_bytes();
        [v0, v1, self.temp_c, c0, c1, self.status]
    }
}

struct ScheduledRx {
    deliver_at: Instant,
    bytes: Vec<u8>,
}

struct MockUartOps {
    clock: MockClock,
    baud_rate: u32,
    base_tx_fifo: Duration,
    local_echo: bool,
    outq: usize,
    rx_ready: VecDeque<Vec<u8>>,
    rx_scheduled: Vec<ScheduledRx>,
    tx_log: Vec<Vec<u8>>,
    delivered_frames: Vec<Vec<u8>>,
    servos: Vec<MockServo>,
    next_write: Option<Result<usize, TransportError>>,
    read_error: Option<i32>,
    write_error: Option<i32>,
    outq_error: Option<i32>,
    flush_input_calls: usize,
    flush_both_calls: usize,
}

impl MockUartOps {
    fn new(clock: MockClock, baud_rate: u32, servos: Vec<MockServo>) -> Self {
        Self {
            clock,
            baud_rate,
            base_tx_fifo: Duration::from_micros(100),
            local_echo: false,
            outq: 0,
            rx_ready: VecDeque::new(),
            rx_scheduled: Vec::new(),
            tx_log: Vec::new(),
            delivered_frames: Vec::new(),
            servos,
            next_write: None,
            read_error: None,
            write_error: None,
            outq_error: None,
            flush_input_calls: 0,
            flush_both_calls: 0,
        }
    }

    fn pump_scheduled(&mut self) {
        let now = self.clock.now();
        let mut remaining = Vec::new();
        for item in self.rx_scheduled.drain(..) {
            if item.deliver_at <= now {
                self.rx_ready.push_back(item.bytes);
            } else {
                remaining.push(item);
            }
        }
        self.rx_scheduled = remaining;
    }

    fn servo_mut(&mut self, id: u8) -> Option<&mut MockServo> {
        self.servos.iter_mut().find(|s| s.id == id)
    }

    fn enqueue_reply(&mut self, delay: Option<Duration>, bytes: Vec<u8>) {
        match delay {
            Some(d) if !d.is_zero() => {
                self.rx_scheduled.push(ScheduledRx {
                    deliver_at: self.clock.now() + d,
                    bytes,
                });
            }
            _ => self.rx_ready.push_back(bytes),
        }
    }

    fn handle_complete_tx(&mut self, packet: &[u8]) {
        self.delivered_frames.push(packet.to_vec());
        if self.local_echo {
            self.rx_ready.push_back(packet.to_vec());
        }
        let Ok((pkt, _)) = wire::parse_packet(packet) else {
            return;
        };
        if pkt.header != wire::FASHIONSTAR_REQUEST_HEADER {
            return;
        }
        let Some(servo) = self.servos.iter().find(|s| s.id == pkt.id).cloned() else {
            return;
        };
        if !servo.online {
            return;
        }
        match pkt.cmd_id {
            wire::CMD_PING if !servo.silent_ping => {
                let resp = wire::build_packet_with_header(
                    wire::FASHIONSTAR_RESPONSE_HEADER,
                    servo.id,
                    wire::CMD_PING,
                    &[],
                );
                self.enqueue_reply(servo.delay_ping, resp);
            }
            wire::CMD_QUERY_SERVO_ANGLE if !servo.silent_angle => {
                let resp = wire::build_packet_with_header(
                    wire::FASHIONSTAR_RESPONSE_HEADER,
                    servo.id,
                    wire::CMD_QUERY_SERVO_ANGLE,
                    &servo.angle_tenth_deg.to_le_bytes(),
                );
                self.enqueue_reply(servo.delay_angle, resp);
                if let Some(dup_angle) = servo.duplicate_angle_reply {
                    let dup = wire::build_packet_with_header(
                        wire::FASHIONSTAR_RESPONSE_HEADER,
                        servo.id,
                        wire::CMD_QUERY_SERVO_ANGLE,
                        &dup_angle.to_le_bytes(),
                    );
                    self.enqueue_reply(servo.delay_angle, dup);
                }
            }
            wire::CMD_QUERY_STATUS if !servo.silent_status => {
                let resp = wire::build_packet_with_header(
                    wire::FASHIONSTAR_RESPONSE_HEADER,
                    servo.id,
                    wire::CMD_QUERY_STATUS,
                    &servo.status_payload(),
                );
                self.enqueue_reply(servo.delay_status, resp);
            }
            cmd if servo.model_cmd == Some(cmd) && !servo.silent_model => {
                let resp = wire::build_packet_with_header(
                    wire::FASHIONSTAR_RESPONSE_HEADER,
                    servo.id,
                    cmd,
                    &servo.model_reply,
                );
                self.enqueue_reply(None, resp);
            }
            _ => {}
        }
    }
}

impl HalfDuplexOps for MockUartOps {
    fn now(&self) -> Instant {
        self.clock.now()
    }

    fn baud_rate(&self) -> u32 {
        self.baud_rate
    }

    fn base_tx_fifo_allowance(&self) -> Duration {
        self.base_tx_fifo
    }

    fn tx_outq_bytes(&self) -> Result<usize, TransportError> {
        if let Some(code) = self.outq_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        Ok(self.outq)
    }

    fn rx_inq_bytes(&self) -> Result<usize, TransportError> {
        if let Some(code) = self.read_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        let now = self.clock.now();
        let ready: usize = self.rx_ready.iter().map(Vec::len).sum();
        let due: usize = self
            .rx_scheduled
            .iter()
            .filter(|item| item.deliver_at <= now)
            .map(|item| item.bytes.len())
            .sum();
        Ok(ready + due)
    }

    fn read_nonblocking(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        self.pump_scheduled();
        if let Some(code) = self.read_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        let Some(mut chunk) = self.rx_ready.pop_front() else {
            return Ok(0);
        };
        let n = buf.len().min(chunk.len());
        buf[..n].copy_from_slice(&chunk[..n]);
        if n < chunk.len() {
            self.rx_ready.push_front(chunk.split_off(n));
        }
        Ok(n)
    }

    fn write_nonblocking(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        if let Some(code) = self.write_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        if let Some(res) = self.next_write.take() {
            if let Ok(n) = res {
                let take = n.min(buf.len());
                if take > 0 {
                    self.tx_log.push(buf[..take].to_vec());
                }
            }
            return res;
        }
        self.tx_log.push(buf.to_vec());
        self.handle_complete_tx(buf);
        Ok(buf.len())
    }

    fn flush_input(&mut self) -> Result<(), TransportError> {
        self.flush_input_calls += 1;
        self.rx_ready.clear();
        Ok(())
    }

    fn flush_both(&mut self) -> Result<(), TransportError> {
        self.flush_both_calls += 1;
        self.rx_ready.clear();
        self.rx_scheduled.clear();
        Ok(())
    }
}

struct HalfDuplexBus {
    ops: MockUartOps,
    hd: HalfDuplexState,
}

impl HalfDuplexBus {
    fn new(clock: MockClock, baud_rate: u32, profile: HalfDuplexProfile, servos: Vec<MockServo>) -> Self {
        let mut ops = MockUartOps::new(clock, baud_rate, servos);
        ops.local_echo = profile.local_echo;
        Self {
            ops,
            hd: HalfDuplexState::new(profile),
        }
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        self.hd.read(&mut self.ops, buf)
    }

    fn write(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
        self.hd.write(&mut self.ops, packet)
    }

    fn recover(&mut self) -> Result<bool, TransportError> {
        self.hd.recover(&mut self.ops)
    }
}

impl Transport for HalfDuplexBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(Arc::new(self.ops.clock.clone()))
    }
    fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
        panic!("unexpected legacy read on HalfDuplexBus")
    }
    fn write(&mut self, _: &[u8]) -> Result<usize, TransportError> {
        panic!("unexpected legacy write on HalfDuplexBus")
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        panic!("unexpected legacy flush on HalfDuplexBus")
    }
    fn clear_input_buffer(&mut self) {
        panic!("unexpected legacy clear on HalfDuplexBus")
    }
}

fn fast_hd_profile() -> HalfDuplexProfile {
    HalfDuplexProfile {
        tx_fifo_allowance: Some(Duration::from_micros(100)),
        rx_fifo_drain_allowance: Duration::from_millis(1),
        reply_wire_window: Duration::from_millis(4),
        device_parser_reset_quiet: Duration::from_millis(6),
        rx_to_tx_turnaround: Duration::from_micros(200),
        local_echo: false,
        expect_reply_on_set_commands: false,
    }
}

fn begin_release(
    driver: &mut FashionStarArmDriver<HalfDuplexBus>,
    clock: &MockClock,
    seq: u64,
    tx: u16,
) -> Instant {
    let cutoff = clock.now() + Duration::from_millis(10);
    driver.begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: cutoff,
        rx_remaining: driver.rt_io_bounds().max_rx_per_release,
        tx_remaining: tx,
    });
    cutoff
}

fn make_config(ids: &[u8], baud_rate: u32) -> FashionStarDriverConfig {
    FashionStarDriverConfig {
        port: "/dev/ttyUSB0".into(),
        baud_rate,
        joints: ids
            .iter()
            .map(|&servo_id| FashionStarJointConfig {
                servo_id,
                interval_ms: 20,
                power_limit: 1000,
                zero_offset: wire::DEFAULT_ZERO_OFFSET,
                measure_note: Some("measure on hardware".into()),
            })
            .collect(),
        half_duplex: fast_hd_profile(),
        status_poll: FashionStarStatusPollConfig::default(),
        model_check: None,
    }
}

// =========================================================================
// 1. Profile, Configured IDs, Port/Baud, and Per-Axis Interval/Power
// =========================================================================

#[test]
fn star_arm102_profile_builds_validated_driver_and_preserves_unqualified() {
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/profiles/star_arm102.json"
    ))
    .expect("read profiles/star_arm102.json");
    let profile: ArmConfig = serde_json::from_str(&raw).expect("parse star_arm102.json");
    let cfg = FashionStarDriverConfig::from_arm_profile(
        &profile,
        "/dev/ttyUSB7",
        115_200,
        vec![1, 2, 3, 4, 5, 6],
    )
    .expect("build FashionStarDriverConfig from star_arm102.json");

    let clock = MockClock::new();
    let servos = (1..=6).map(MockServo::new).collect();
    let bus = HalfDuplexBus::new(clock, 115_200, cfg.half_duplex.clone(), servos);
    let drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    assert_eq!(drv.qualification(), QUALIFICATION_STATUS);
    assert!(drv.rt_ext().unwrap().doc_based_unqualified());
    assert_eq!(drv.enable_state(), armd::driver::EnableState::Unknown);
    assert!(drv.hold_cadence_blocks_release());
    assert_eq!(drv.serial_port(), Some("/dev/ttyUSB7"));
    assert_eq!(drv.baud_rate(), Some(115_200));
    assert_eq!(drv.servo_ids(), &[1, 2, 3, 4, 5, 6]);
    for axis in 0..6 {
        assert_eq!(
            drv.angle_params(axis),
            Some(FashionStarAngleParams {
                interval_ms: 20,
                power_limit: 1000,
            })
        );
    }
}

#[test]
fn configured_ids_and_per_axis_interval_power_used_in_all_output_paths() {
    let clock = MockClock::new();
    let cfg = FashionStarDriverConfig {
        port: "/dev/ttyUSB3".into(),
        baud_rate: 1_000_000,
        joints: vec![
            FashionStarJointConfig {
                servo_id: 11,
                interval_ms: 15,
                power_limit: 450,
                zero_offset: 2000,
                measure_note: None,
            },
            FashionStarJointConfig {
                servo_id: 13,
                interval_ms: 35,
                power_limit: 750,
                zero_offset: 2048,
                measure_note: None,
            },
            FashionStarJointConfig {
                servo_id: 15,
                interval_ms: 60,
                power_limit: 1200,
                zero_offset: 2100,
                measure_note: None,
            },
        ],
        half_duplex: HalfDuplexProfile {
            tx_fifo_allowance: Some(Duration::ZERO),
            rx_to_tx_turnaround: Duration::ZERO,
            ..fast_hd_profile()
        },
        status_poll: FashionStarStatusPollConfig::default(),
        model_check: None,
    };

    // A) RT bounded motion + stop hold paths
    let servos = [11, 13, 15].into_iter().map(MockServo::new).collect();
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), servos);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg.clone())
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    let targets = [
        JointTarget::position(0.1),
        JointTarget::position(-0.2),
        JointTarget::position(0.3),
    ];
    // Send one axis per release to advance past wire time cleanly on the real HalfDuplexState.
    for seq in 1..=3 {
        begin_release(&mut drv, &clock, seq, 3);
        let outcome = drv.write_joint_targets_bounded(&targets).unwrap();
        drv.end_release();
        if seq < 3 {
            assert_eq!(outcome, TxBatchOutcome::Deferred { pending: 3 - seq as usize });
        } else {
            assert_eq!(outcome, TxBatchOutcome::Complete);
        }
        clock.advance(Duration::from_millis(2));
    }
    assert_eq!(
        drv.transport().ops.delivered_frames,
        [
            wire::build_set_angle(11, wire::rad_to_tenth_deg(0.1), 15, 450),
            wire::build_set_angle(13, wire::rad_to_tenth_deg(-0.2), 35, 750),
            wire::build_set_angle(15, wire::rad_to_tenth_deg(0.3), 60, 1200),
        ]
    );

    drv.transport_mut().ops.delivered_frames.clear();
    let hold_targets = [
        JointTarget::position(0.4),
        JointTarget::position(0.5),
        JointTarget::position(-0.6),
    ];
    for (axis, seq) in (4..=6).enumerate() {
        begin_release(&mut drv, &clock, seq, 3);
        let report = drv
            .write_measured_hold_masked(1u64 << axis, &hold_targets)
            .unwrap();
        drv.end_release();
        assert_eq!(report.outcome, TxBatchOutcome::Complete);
        assert!(report.sent_any);
        clock.advance(Duration::from_millis(2));
    }
    assert_eq!(
        drv.transport().ops.delivered_frames,
        [
            wire::build_set_angle(11, wire::rad_to_tenth_deg(0.4), 15, 450),
            wire::build_set_angle(13, wire::rad_to_tenth_deg(0.5), 35, 750),
            wire::build_set_angle(15, wire::rad_to_tenth_deg(-0.6), 60, 1200),
        ]
    );

    // B) Legacy write_joint_targets and write_measured_hold_masked also use configured params.
    let mock = MockTransport::new().with_clock(clock.clone());
    let mut legacy = FashionStarArmDriver::from_config(mock, cfg).unwrap();
    legacy.write_joint_targets(&targets).unwrap();
    let mut expected = Vec::new();
    expected.extend(wire::build_set_angle(11, wire::rad_to_tenth_deg(0.1), 15, 450));
    expected.extend(wire::build_set_angle(13, wire::rad_to_tenth_deg(-0.2), 35, 750));
    expected.extend(wire::build_set_angle(15, wire::rad_to_tenth_deg(0.3), 60, 1200));
    assert_eq!(legacy.transport_mut().take_tx(), expected);

    legacy.write_measured_hold_masked(0b101, &hold_targets).unwrap();
    let mut expected_hold = Vec::new();
    expected_hold.extend(wire::build_set_angle(11, wire::rad_to_tenth_deg(0.4), 15, 450));
    expected_hold.extend(wire::build_set_angle(15, wire::rad_to_tenth_deg(-0.6), 60, 1200));
    assert_eq!(legacy.transport_mut().take_tx(), expected_hold);
}

#[test]
fn config_validation_fails_closed_on_invalid_inputs() {
    let mut cfg = make_config(&[1, 2], 115_200);
    cfg.port = "   ".into();
    assert_eq!(cfg.validate(), Err(FashionStarConfigError::EmptyPort));

    let cfg = make_config(&[1, 2], 0);
    assert_eq!(cfg.validate(), Err(FashionStarConfigError::InvalidBaudRate));

    let cfg = make_config(&[], 115_200);
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidJointCount { actual: 0, .. })
    ));

    let cfg = make_config(&[1, 2, 1], 115_200);
    assert_eq!(
        cfg.validate(),
        Err(FashionStarConfigError::DuplicateServoId {
            servo_id: 1,
            first_axis: 0,
            second_axis: 2,
        })
    );

    for bad_id in [wire::BROADCAST_ID, 0xFF] {
        let cfg = make_config(&[bad_id], 115_200);
        assert_eq!(
            cfg.validate(),
            Err(FashionStarConfigError::InvalidServoId {
                axis: 0,
                servo_id: bad_id,
            })
        );
    }

    let mut cfg = make_config(&[1], 115_200);
    cfg.joints[0].zero_offset = 4096;
    assert_eq!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidZeroOffset {
            axis: 0,
            zero_offset: 4096,
        })
    );

    let mut cfg = make_config(&[1], 115_200);
    cfg.joints[0].interval_ms = 0;
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidOutputParams { axis: 0, .. })
    ));

    let mut cfg = make_config(&[1], 115_200);
    cfg.joints[0].power_limit = 0;
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidOutputParams { axis: 0, .. })
    ));

    let mut cfg = make_config(&[1], 115_200);
    cfg.status_poll.telemetry_max_age = Duration::ZERO;
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidStatusConfig(_))
    ));

    let mut cfg = make_config(&[1], 115_200);
    cfg.status_poll.status_bits.brownout_voltage_v = Some(-1.0);
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidStatusConfig(_))
    ));

    // Model check must enforce the strict protocol-level allowlist of documented read-only queries
    // and their payload/response shape constraints, naming the offending field.
    for bad_cmd in [
        wire::CMD_RESET,
        wire::CMD_SET_SERVO_ANGLE,
        wire::CMD_SET_TORQUE,
        0x03,
        0x05,
        0x10,
        0xFF,
    ] {
        let mut cfg = make_config(&[1], 115_200);
        cfg.model_check = Some(FashionStarModelCheckConfig {
            cmd_id: bad_cmd,
            request_payload: vec![],
            expected_response_content: vec![0x01, 0x02],
            measure_note: None,
        });
        let err = cfg.validate().unwrap_err();
        assert!(
            matches!(err, FashionStarConfigError::InvalidModelCheck(ref msg) if msg.contains("model_check.cmd_id")),
            "expected InvalidModelCheck naming model_check.cmd_id for 0x{bad_cmd:02X}, got {err}"
        );
    }

    // Non-empty request_payload rejected for zero-arg read-only queries.
    for zero_arg_cmd in [
        wire::CMD_PING,
        wire::CMD_QUERY_SERVO_ANGLE,
        wire::CMD_QUERY_RAW_MAGNETIC,
        wire::CMD_QUERY_STATUS,
    ] {
        let mut cfg = make_config(&[1], 115_200);
        cfg.model_check = Some(FashionStarModelCheckConfig {
            cmd_id: zero_arg_cmd,
            request_payload: vec![0x00],
            expected_response_content: vec![0x01, 0x02],
            measure_note: None,
        });
        let err = cfg.validate().unwrap_err();
        assert!(
            matches!(err, FashionStarConfigError::InvalidModelCheck(ref msg) if msg.contains("model_check.request_payload")),
            "expected request_payload error for 0x{zero_arg_cmd:02X}, got {err}"
        );
    }

    // Wrong expected_response_content length rejected for fixed-shape queries.
    let mut cfg = make_config(&[1], 115_200);
    cfg.model_check = Some(FashionStarModelCheckConfig {
        cmd_id: wire::CMD_QUERY_STATUS,
        request_payload: vec![],
        expected_response_content: vec![0x01, 0x02], // must be 6 bytes
        measure_note: None,
    });
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidModelCheck(ref msg)) if msg.contains("model_check.expected_response_content")
    ));

    // CMD_BATCH_QUERY_ANGLES requires 1..=64 unique unicast IDs and non-empty response.
    let mut cfg = make_config(&[1], 115_200);
    cfg.model_check = Some(FashionStarModelCheckConfig {
        cmd_id: wire::CMD_BATCH_QUERY_ANGLES,
        request_payload: vec![],
        expected_response_content: vec![0x01, 0x02],
        measure_note: None,
    });
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidModelCheck(ref msg)) if msg.contains("model_check.request_payload")
    ));
    cfg.model_check = Some(FashionStarModelCheckConfig {
        cmd_id: wire::CMD_BATCH_QUERY_ANGLES,
        request_payload: vec![1, wire::BROADCAST_ID],
        expected_response_content: vec![0x01, 0x02],
        measure_note: None,
    });
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidModelCheck(ref msg)) if msg.contains("model_check.request_payload")
    ));
    cfg.model_check = Some(FashionStarModelCheckConfig {
        cmd_id: wire::CMD_BATCH_QUERY_ANGLES,
        request_payload: vec![1, 1],
        expected_response_content: vec![0x01, 0x02],
        measure_note: None,
    });
    assert!(matches!(
        cfg.validate(),
        Err(FashionStarConfigError::InvalidModelCheck(ref msg)) if msg.contains("model_check.request_payload")
    ));
    cfg.model_check = Some(FashionStarModelCheckConfig {
        cmd_id: wire::CMD_BATCH_QUERY_ANGLES,
        request_payload: vec![1, 2],
        expected_response_content: vec![0x01, 0x02, 0x03, 0x04],
        measure_note: None,
    });
    assert!(cfg.validate().is_ok());

    // Profile-level ArmConfig::validate() rejects non-allowlisted model_check naming the field.
    let raw = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/profiles/star_arm102.json"
    ))
    .unwrap();
    let mut profile: ArmConfig = serde_json::from_str(&raw).unwrap();
    assert!(profile.fashionstar.as_ref().unwrap().model_check.is_none());
    profile.fashionstar.as_mut().unwrap().model_check = Some(FashionStarModelCheckConfig {
        cmd_id: 0x05,
        request_payload: vec![],
        expected_response_content: vec![0xAA, 0x55],
        measure_note: None,
    });
    let prof_err = profile.validate().unwrap_err();
    assert!(
        prof_err.contains("model_check.cmd_id"),
        "expected profile error naming model_check.cmd_id, got {prof_err}"
    );
    profile.fashionstar.as_mut().unwrap().model_check = None;
    profile.control_mode = None;
    assert!(matches!(
        FashionStarDriverConfig::from_arm_profile(&profile, "/dev/ttyUSB0", 115_200, vec![1, 2, 3, 4, 5, 6]),
        Err(FashionStarConfigError::ProfileError(_))
    ));
}

// =========================================================================
// 2. Delayed Same-Shape Reply Rejection
// =========================================================================

#[test]
fn delayed_same_shape_angle_reply_rejected_and_fenced_through_half_duplex() {
    let clock = MockClock::new();
    let mut s1 = MockServo::new(11);
    s1.angle_tenth_deg = 900; // stale 90.0 deg
    s1.delay_angle = Some(Duration::from_millis(120)); // exceeds 100 ms STALL_LIMIT
    let cfg = make_config(&[11], 1_000_000);
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    let mut states = Vec::with_capacity(1);
    // Release 1: issue angle query for ID 11; reply is delayed 120 ms.
    let cutoff = begin_release(&mut drv, &clock, 1, 2);
    drv.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    drv.service_post_output().unwrap();
    assert_eq!(drv.end_release().tx, 1);

    // Advance 125 ms: query expired (>100 ms) AND delayed same-shape reply arrives in host RX.
    clock.advance(Duration::from_millis(125));
    let cutoff = begin_release(&mut drv, &clock, 2, 2);
    let (rx, _) = drv.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    assert_eq!(rx, 1);
    // Delayed same-shape reply MUST be rejected (not accepted into position!).
    assert_eq!(states[0].position, 0.0);
    assert_eq!(drv.feedback_ages()[0], None);
    assert_eq!(drv.diagnostics().query_timeouts, 1);
    assert_eq!(drv.diagnostics().stale_or_unexpected_replies, 1);

    // Trying to re-query ID 11 immediately starts a clean HalfDuplex fence; quiet window has not
    // elapsed yet so ID 11 is NOT re-queried on release 2.
    drv.service_post_output().unwrap();
    assert_eq!(drv.end_release().tx, 0);
    assert_eq!(drv.diagnostics().fences_deferred, 1);

    // Advance past clean recovery quiet window and switch servo 11 to immediate fresh angle +45.0 deg.
    clock.advance(Duration::from_millis(10));
    {
        let s = drv.transport_mut().ops.servo_mut(11).unwrap();
        s.angle_tenth_deg = 450;
        s.delay_angle = None;
    }
    let cutoff = begin_release(&mut drv, &clock, 3, 2);
    drv.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    drv.service_post_output().unwrap();
    let used = drv.end_release();
    assert_eq!((used.tx, used.rx), (1, 1));
    assert_eq!(drv.diagnostics().fences_completed, 1);
    assert!((drv.cached_states_pos(0) - wire::tenth_deg_to_rad(450)).abs() < 1e-5);
}

#[test]
fn duplicate_same_shape_reply_is_rejected_without_overwriting_position() {
    let clock = MockClock::new();
    let mut s1 = MockServo::new(1);
    s1.angle_tenth_deg = 200; // +20 deg
    s1.duplicate_angle_reply = Some(-900); // trailing duplicate -90 deg
    let cfg = make_config(&[1], 1_000_000);
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    let mut states = Vec::with_capacity(1);
    let cutoff = begin_release(&mut drv, &clock, 1, 2);
    drv.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    drv.service_post_output().unwrap();
    let used = drv.end_release();
    assert_eq!((used.tx, used.rx), (1, 2));
    assert!((drv.cached_states_pos(0) - wire::tenth_deg_to_rad(200)).abs() < 1e-5);
    assert_eq!(drv.feedback_seqs()[0], 1);
    assert_eq!(drv.diagnostics().angle_replies_accepted, 1);
    assert_eq!(drv.diagnostics().stale_or_unexpected_replies, 1);
}

#[test]
fn delayed_same_shape_status_reply_rejected_until_fenced() {
    let clock = MockClock::new();
    let mut s1 = MockServo::new(5);
    s1.temp_c = 95;
    s1.voltage_mv = 15_000;
    s1.delay_status = Some(Duration::from_millis(50));
    let mut cfg = make_config(&[5], 1_000_000);
    cfg.status_poll.poll_interval = Some(Duration::from_millis(100));
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    // Poll with 15 ms deadline -> times out before the 50 ms delayed reply arrives.
    let res = drv
        .poll_status_bounded(0, clock.now() + Duration::from_millis(15), 8)
        .unwrap();
    assert!(res.is_none());
    assert_eq!(drv.fresh_temperature(0, Duration::from_secs(1)), None);
    assert_eq!(drv.fresh_voltage(0, Duration::from_secs(1)), None);

    // Advance 45 ms so the delayed 95 C / 15 V status reply arrives in RX.
    clock.advance(Duration::from_millis(45));
    // Re-poll with fresh servo values (34 C, 12.1 V, -250 mA): driver MUST drain/reject the
    // stale 95 C reply and run a clean half-duplex fence before re-issuing CMD_QUERY_STATUS(5).
    {
        let s = drv.transport_mut().ops.servo_mut(5).unwrap();
        s.temp_c = 34;
        s.voltage_mv = 12_100;
        s.current_ma = -250;
        s.delay_status = None;
    }
    let sample = drv
        .poll_status_bounded(0, clock.now() + Duration::from_millis(30), 8)
        .unwrap()
        .expect("fresh status reply after fence");
    assert_eq!(sample.temperature_c, 34.0);
    assert!((sample.voltage_v - 12.1).abs() < 1e-4);
    assert_eq!(sample.current_ma, -250.0);
    assert!(drv.diagnostics().stale_or_unexpected_replies >= 1);
    assert!(drv.diagnostics().fences_completed >= 1);
}

#[test]
fn legacy_read_joint_states_rejects_pre_query_buffered_same_shape_reply() {
    struct Responder {
        clock: MockClock,
        rx: VecDeque<u8>,
        on_query: Option<Vec<u8>>,
    }
    impl Transport for Responder {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(Arc::new(self.clock.clone()))
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
            let n = buf.len().min(self.rx.len());
            if n == 0 {
                return Ok(0);
            }
            for b in &mut buf[..n] {
                *b = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
            if buf.len() >= 3 && buf[2] == wire::CMD_QUERY_SERVO_ANGLE {
                if let Some(reply) = self.on_query.take() {
                    self.rx.extend(reply);
                }
            }
            Ok(buf.len())
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clear_input_buffer(&mut self) {
            self.rx.clear();
        }
    }

    let clock = MockClock::new();
    let stale_reply = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &900_i16.to_le_bytes(),
    );
    let fresh_reply = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &150_i16.to_le_bytes(),
    );

    // Tick 1 (t = 0): only the first 4 bytes of `stale_reply` arrive, leaving `rx_buffer` with
    // pre-query bytes stamped at t = 0.
    let mut rx_init = VecDeque::new();
    rx_init.extend(&stale_reply[..4]);
    let mut drv = FashionStarArmDriver::new(
        Responder {
            clock: clock.clone(),
            rx: rx_init,
            on_query: None,
        },
        vec![1],
    );
    drv.read_joint_states().unwrap();
    assert_eq!(drv.feedback_ages()[0], None);

    // Tick 2 (t = 10 ms, inside quiet window): after the new query is written at t = 10 ms,
    // the remaining 4 bytes of `stale_reply` arrive followed by `fresh_reply` (+150).
    clock.advance(Duration::from_millis(10));
    let mut combined = stale_reply[4..].to_vec();
    combined.extend_from_slice(&fresh_reply);
    drv.transport_mut().on_query = Some(combined);
    let states = drv.read_joint_states().unwrap();
    // Stale pre-query reply (900, first byte at t=0 < req_written_at=10ms) MUST be rejected;
    // fresh reply (150) is accepted.
    assert!((states[0].position - wire::tenth_deg_to_rad(150)).abs() < 1e-5);
    assert_eq!(drv.diagnostics().stale_or_unexpected_replies, 1);
}

// =========================================================================
// 3. Bounded Status Polling & Age-Aware Temp/Voltage/Current Publication
// =========================================================================

#[test]
fn status_decoder_and_unverified_vs_verified_status_bits() {
    // Raw decoder verifies voltage (mV -> V), temperature (C), signed current (mA), and status.
    let mut payload = [0u8; 6];
    payload[0..2].copy_from_slice(&11_850u16.to_le_bytes());
    payload[2] = 43;
    payload[3..5].copy_from_slice(&(-320i16).to_le_bytes());
    payload[5] = 0xFF;
    let decoded = wire::decode_status_content(2, &payload).unwrap();
    assert_eq!(decoded.id, 2);
    assert!((decoded.voltage_v - 11.85).abs() < 1e-4);
    assert_eq!(decoded.temperature_c, 43.0);
    assert_eq!(decoded.current_ma, -320.0);
    assert_eq!(decoded.status, 0xFF);

    // A) Unverified default status bits (0 = measure on hardware): 0xFF must NOT fabricate faults
    //    or inherit Damiao fault names, and torque stays Unknown.
    let clock = MockClock::new();
    let mut s1 = MockServo::new(2);
    s1.voltage_mv = 11_850;
    s1.temp_c = 43;
    s1.current_ma = -320;
    s1.status = 0xFF;
    let cfg_unverified = make_config(&[2], 1_000_000);
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg_unverified.half_duplex.clone(), vec![s1.clone()]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg_unverified)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);
    assert_eq!(drv.decode_motor_error_static(8), None); // must NOT report Damiao Overvoltage
    assert_eq!(drv.decode_motor_error(0xFF), None);

    let mut probes = [AxisProbe::Silent; 1];
    let report = drv.startup_probe(clock.now() + Duration::from_millis(20), &mut probes);
    assert!(report.complete);
    assert!(matches!(
        probes[0],
        AxisProbe::Answered {
            torque: TorqueReg::Unknown,
            fault: None,
            ..
        }
    ));
    assert!(drv.check_hardware_status().is_ok());
    assert_eq!(drv.fresh_temperature(0, Duration::from_secs(1)), Some(43.0));
    assert_eq!(drv.fresh_current_ma(0, Duration::from_secs(1)), Some(-320.0));
    assert!((drv.fresh_voltage(0, Duration::from_secs(1)).unwrap() - 11.85).abs() < 1e-4);

    // B) Profile-configured verified status bits report the exact fault while torque stays Unknown.
    let mut cfg_verified = make_config(&[2], 1_000_000);
    cfg_verified.status_poll.status_bits = FashionStarStatusBitsConfig {
        overtemp_mask: 0x04,
        overvoltage_mask: 0x01,
        ..Default::default()
    };
    s1.status = 0x04;
    let bus2 = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg_verified.half_duplex.clone(), vec![s1]);
    let mut drv2 = FashionStarArmDriver::from_config(bus2, cfg_verified)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);
    assert_eq!(
        drv2.decode_motor_error_static(0x04),
        Some("FashionStar Overtemperature")
    );
    let mut probes2 = [AxisProbe::Silent; 1];
    let report2 = drv2.startup_probe(clock.now() + Duration::from_millis(20), &mut probes2);
    assert!(report2.complete);
    assert!(matches!(
        probes2[0],
        AxisProbe::Answered {
            torque: TorqueReg::Unknown,
            fault: Some(0x04),
            ..
        }
    ));
    assert!(matches!(
        drv2.check_hardware_status(),
        Err(ArmDriverError::HardwareFault(_))
    ));
}

#[test]
fn bounded_rt_status_polling_and_age_aware_telemetry_expiry() {
    let clock = MockClock::new();
    let mut s1 = MockServo::new(1);
    s1.angle_tenth_deg = 100;
    s1.voltage_mv = 12_200;
    s1.temp_c = 36;
    s1.current_ma = 210;
    let mut s2 = MockServo::new(2);
    s2.angle_tenth_deg = -150;
    s2.voltage_mv = 12_050;
    s2.temp_c = 38;
    s2.current_ma = -125;

    let mut cfg = make_config(&[1, 2], 1_000_000);
    cfg.half_duplex.rx_to_tx_turnaround = Duration::ZERO;
    cfg.half_duplex.tx_fifo_allowance = Some(Duration::ZERO);
    cfg.status_poll.poll_interval = Some(Duration::from_millis(100));
    cfg.status_poll.telemetry_max_age = Duration::from_millis(250);

    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1, s2]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    // Before status polling: temperature_feedback is false and telemetry is empty.
    assert!(!drv.capabilities().temperature_feedback);
    assert_eq!(drv.motor_status(), None);
    assert!(!drv.axis_telemetry(0).unwrap().fresh);

    let mut states = Vec::with_capacity(2);
    // Release 1: angle poll + 1 bounded status poll (axis 0).
    let cutoff = begin_release(&mut drv, &clock, 1, 6);
    drv.read_joint_states_budgeted(&mut states, cutoff, 16).unwrap();
    drv.service_post_output().unwrap();
    drv.end_release();
    assert_eq!(drv.fresh_temperature(0, Duration::from_millis(250)), Some(36.0));
    assert_eq!(drv.fresh_temperature(1, Duration::from_millis(250)), None);
    assert!(!drv.capabilities().temperature_feedback);

    // Advance 20 ms -> Release 2 polls axis 1 status (bounded 1 status query/release).
    clock.advance(Duration::from_millis(20));
    let cutoff = begin_release(&mut drv, &clock, 2, 6);
    drv.read_joint_states_budgeted(&mut states, cutoff, 16).unwrap();
    drv.service_post_output().unwrap();
    drv.end_release();

    assert!(drv.capabilities().temperature_feedback);
    assert_eq!(drv.motor_status(), Some(vec![0, 0]));
    let mut temps = [None; 2];
    let mut volts = [None; 2];
    let mut currs = [None; 2];
    let mut snaps = [FashionStarAxisTelemetry::empty(0); 2];
    assert_eq!(drv.temperatures_into(&mut temps), 2);
    assert_eq!(drv.bus_voltages_into(&mut volts), 2);
    assert_eq!(drv.bus_currents_ma_into(&mut currs), 2);
    assert_eq!(drv.all_axis_telemetry_into(&mut snaps), 2);
    assert_eq!(temps, [Some(36.0), Some(38.0)]);
    assert!((volts[0].unwrap() - 12.2).abs() < 1e-4);
    assert!((volts[1].unwrap() - 12.05).abs() < 1e-4);
    assert_eq!(currs, [Some(210.0), Some(-125.0)]);
    assert!(snaps[0].fresh && snaps[1].fresh);

    // Advance past telemetry_max_age (250 ms) without polling -> all telemetry expires to None.
    clock.advance(Duration::from_millis(260));
    assert!(!drv.capabilities().temperature_feedback);
    assert_eq!(drv.motor_status(), None);
    assert_eq!(drv.temperatures_into(&mut temps), 2);
    assert_eq!(drv.bus_voltages_into(&mut volts), 2);
    assert_eq!(drv.bus_currents_ma_into(&mut currs), 2);
    assert_eq!(temps, [None, None]);
    assert_eq!(volts, [None, None]);
    assert_eq!(currs, [None, None]);
    let t0 = drv.axis_telemetry(0).unwrap();
    assert!(!t0.fresh);
    assert_eq!(t0.temperature_c, None);
    assert_eq!(t0.voltage_v, None);
    assert_eq!(t0.current_ma, None);
    assert_eq!(t0.raw_status, None);
    assert!(t0.age.unwrap() > Duration::from_millis(250));
}

#[test]
fn off_rt_poll_all_status_bounded_and_refusal_during_rt() {
    let clock = MockClock::new();
    let s1 = MockServo::new(1);
    let mut s2 = MockServo::new(2);
    s2.temp_c = 41;
    s2.voltage_mv = 11_900;
    let cfg = make_config(&[1, 2], 1_000_000);
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1, s2]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    let results = drv
        .poll_all_status_bounded(clock.now() + Duration::from_millis(40), 8)
        .unwrap();
    assert_eq!(results.len(), 2);
    assert_eq!(results[0].unwrap().temperature_c, 31.0);
    assert_eq!(results[1].unwrap().temperature_c, 41.0);

    // Must refuse while an RT release is active.
    begin_release(&mut drv, &clock, 1, 4);
    assert!(drv
        .poll_status_bounded(0, clock.now() + Duration::from_millis(10), 8)
        .is_err());
    drv.end_release();

    // Must refuse out-of-range axis.
    assert!(matches!(
        drv.poll_status_bounded(5, clock.now() + Duration::from_millis(10), 8),
        Err(ArmDriverError::JointCountMismatch { expected: 2, actual: 6 })
    ));
}

// =========================================================================
// 4. Bounded Ping Discovery + Model Check
// =========================================================================

#[test]
fn discover_servos_ping_and_unconfigured_model_check() {
    let clock = MockClock::new();
    let cfg = make_config(&[1, 2, 3], 1_000_000);
    // Bus has IDs 1, 3, and unexpected 7; configured ID 2 is missing.
    let servos = [1, 3, 7].into_iter().map(MockServo::new).collect();
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), servos);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    let opts = FashionStarDiscoveryOptions::for_id_range(1, 8).unwrap();
    let report = drv.discover_servos(&opts).unwrap();
    assert!(report.complete);
    assert_eq!(report.qualification, QUALIFICATION_STATUS);
    assert!(!report.configured_all_present);
    assert_eq!(report.missing_configured_ids, vec![2]);
    assert_eq!(report.unexpected_responding_ids, vec![7]);
    assert!(report.model_mismatches.is_empty());

    let s1 = report.servos.iter().find(|s| s.id == 1).unwrap();
    assert!(s1.ping_responded);
    assert_eq!(s1.configured_axis, Some(0));
    assert_eq!(s1.model_check, ModelCheckOutcome::UnconfiguredMeasureOnHardware);

    let s2 = report.servos.iter().find(|s| s.id == 2).unwrap();
    assert!(!s2.ping_responded);
    assert_eq!(s2.model_check, ModelCheckOutcome::SkippedNoPing);

    // Only read-only CMD_PING frames were ever sent.
    assert!(drv
        .transport()
        .ops
        .delivered_frames
        .iter()
        .all(|f| f[2] == wire::CMD_PING));
}

#[test]
fn discover_servos_with_model_check_match_mismatch_and_verify() {
    let clock = MockClock::new();
    let model_cmd = wire::CMD_QUERY_RAW_MAGNETIC; // allowlisted read-only query (0x0C)
    let mut s1 = MockServo::new(1);
    s1.model_cmd = Some(model_cmd);
    s1.model_reply = vec![0xAA, 0x05];
    let mut s2 = MockServo::new(2);
    s2.model_cmd = Some(model_cmd);
    s2.model_reply = vec![0xBB, 0x01]; // mismatch
    let mut s3 = MockServo::new(3);
    s3.model_cmd = Some(model_cmd);
    s3.silent_model = true; // answers ping, silent on model check

    let mut cfg = make_config(&[1, 2, 3], 1_000_000);
    cfg.model_check = Some(FashionStarModelCheckConfig {
        cmd_id: model_cmd,
        request_payload: vec![],
        expected_response_content: vec![0xAA, 0x05],
        measure_note: Some("measure on hardware".into()),
    });
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1, s2, s3]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    let opts = FashionStarDiscoveryOptions::for_ids(vec![1, 2, 3]);
    let report = drv.discover_servos(&opts).unwrap();
    assert!(report.complete);
    assert!(report.configured_all_present);
    assert_eq!(report.model_mismatches, vec![2]);
    assert_eq!(
        report.servos[0].model_check,
        ModelCheckOutcome::Matched {
            observed: vec![0xAA, 0x05]
        }
    );
    assert_eq!(
        report.servos[1].model_check,
        ModelCheckOutcome::Mismatch {
            expected: vec![0xAA, 0x05],
            observed: vec![0xBB, 0x01]
        }
    );
    assert_eq!(report.servos[2].model_check, ModelCheckOutcome::NoReply);

    // verify_configured_servos fails closed on mismatch.
    let err = drv
        .verify_configured_servos(Duration::from_millis(200), Duration::from_millis(15))
        .unwrap_err();
    assert!(err.to_string().contains("model check mismatch"), "{err}");

    // Fix servos 2 and 3 -> verify_configured_servos succeeds.
    {
        let s2 = drv.transport_mut().ops.servo_mut(2).unwrap();
        s2.model_reply = vec![0xAA, 0x05];
        let s3 = drv.transport_mut().ops.servo_mut(3).unwrap();
        s3.silent_model = false;
        s3.model_reply = vec![0xAA, 0x05];
    }
    let ok_report = drv
        .verify_configured_servos(Duration::from_millis(200), Duration::from_millis(15))
        .unwrap();
    assert!(ok_report.configured_all_present);
    assert!(ok_report.model_mismatches.is_empty());
}

#[test]
fn discovery_rejects_stale_replies_echo_noise_and_enforces_bounds_and_estop() {
    let clock = MockClock::new();
    let mut s1 = MockServo::new(1);
    s1.delay_ping = Some(Duration::from_millis(25)); // delayed past per_id_timeout (10 ms)
    let s2 = MockServo::new(2);

    let mut cfg = make_config(&[1, 2], 1_000_000);
    cfg.half_duplex.local_echo = true;
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1, s2]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    // Pre-stage a stale Ping reply for ID 1 + garbage bytes before discovery starts.
    let stale_ping_1 = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_PING,
        &[],
    );
    drv.transport_mut().ops.rx_ready.push_back(vec![0xFF, 0xAA]);
    drv.transport_mut().ops.rx_ready.push_back(stale_ping_1);

    let opts = FashionStarDiscoveryOptions {
        candidate_ids: vec![1, 2],
        total_timeout: Duration::from_millis(120),
        per_id_timeout: Duration::from_millis(10),
        max_rx_packets: 32,
        model_check: None,
    };
    let report = drv.discover_servos(&opts).unwrap();
    assert!(report.complete);
    // ID 1's pre-existing stale Ping reply was discarded and its delayed reply timed out.
    assert!(!report.servos[0].ping_responded);
    // ID 2 succeeded despite local echo and ID 1's delayed reply.
    assert!(report.servos[1].ping_responded);
    assert!(report.stale_or_corrupt_discarded >= 2);

    // Active RT release refusal.
    begin_release(&mut drv, &clock, 1, 2);
    assert!(drv.discover_servos(&opts).is_err());
    drv.end_release();

    // E-stop abort flag refuses discovery with zero bus TX.
    let tx_before = drv.transport().ops.tx_log.len();
    let flag = Arc::new(AtomicBool::new(true));
    drv.set_abort_flag(flag);
    assert!(matches!(
        drv.discover_servos(&opts),
        Err(ArmDriverError::EstopInhibited)
    ));
    assert_eq!(drv.transport().ops.tx_log.len(), tx_before);
}

// =========================================================================
// 5. Mock UART Faults: Parser Recovery, Disconnect, Power Reset
// =========================================================================

#[test]
fn parser_recovery_from_noise_false_headers_bad_checksum_fragmentation_and_short_write() {
    let clock = MockClock::new();
    let mut s1 = MockServo::new(1);
    s1.angle_tenth_deg = 325;
    let mut cfg = make_config(&[1], 1_000_000);
    cfg.half_duplex.local_echo = true;
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    // Step 1: Corrupt noise + false response header + zero-length frame + bad checksum +
    // fragmented real reply after a query.
    drv.transport_mut().ops.servo_mut(1).unwrap().silent_angle = true;
    let mut states = Vec::with_capacity(1);
    let cutoff = begin_release(&mut drv, &clock, 1, 2);
    drv.read_joint_states_budgeted(&mut states, cutoff, 16).unwrap();
    drv.service_post_output().unwrap();
    assert_eq!(drv.end_release().tx, 1);

    let valid = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &325_i16.to_le_bytes(),
    );
    let mut bad_cs = valid.clone();
    *bad_cs.last_mut().unwrap() ^= 0x55;
    let zero_len = vec![0x05, 0x1C, wire::CMD_QUERY_SERVO_ANGLE, 0x00, 0x01, 0x2C];

    {
        let rx = &mut drv.transport_mut().ops.rx_ready;
        rx.push_back(vec![0xDE, 0xAD, 0x05, 0x1C, 0x99]); // noise + false header
        rx.push_back(zero_len);
        rx.push_back(bad_cs);
        rx.push_back(valid[..4].to_vec()); // first half of valid reply
    }
    clock.advance(Duration::from_millis(5));
    let cutoff = begin_release(&mut drv, &clock, 2, 0);
    drv.read_joint_states_budgeted(&mut states, cutoff, 16).unwrap();
    drv.end_release();
    assert_eq!(states[0].position, 0.0); // still fragmented

    drv.transport_mut().ops.rx_ready.push_back(valid[4..].to_vec());
    clock.advance(Duration::from_millis(5));
    let cutoff = begin_release(&mut drv, &clock, 3, 0);
    drv.read_joint_states_budgeted(&mut states, cutoff, 16).unwrap();
    drv.end_release();
    assert!((states[0].position - wire::tenth_deg_to_rad(325)).abs() < 1e-5);
    assert!(drv.diagnostics().framing_noise_bytes > 0);
    assert!(drv.diagnostics().checksum_errors > 0);

    // Step 2: Short write triggers DirtyPartialTx -> destructive TCIOFLUSH + quiet recovery.
    clock.advance(Duration::from_millis(10));
    drv.transport_mut().ops.next_write = Some(Ok(3));
    begin_release(&mut drv, &clock, 4, 2);
    assert_eq!(
        drv.write_joint_targets_bounded(&[JointTarget::position(0.5)]).unwrap(),
        TxBatchOutcome::Deferred { pending: 1 }
    );
    drv.end_release();
    assert_eq!(drv.diagnostics().partial_writes, 1);
    assert_eq!(
        drv.transport().hd.recovery_state(),
        HalfDuplexRecoveryState::DirtyPartialTx
    );

    // Recovery starts destructive flush; cannot send until quiet window elapses.
    begin_release(&mut drv, &clock, 5, 2);
    assert_eq!(
        drv.write_joint_targets_bounded(&[JointTarget::position(0.5)]).unwrap(),
        TxBatchOutcome::Deferred { pending: 1 }
    );
    drv.end_release();
    assert_eq!(drv.transport().ops.flush_both_calls, 1);

    clock.advance(Duration::from_millis(20));
    begin_release(&mut drv, &clock, 6, 2);
    assert_eq!(
        drv.write_joint_targets_bounded(&[JointTarget::position(0.5)]).unwrap(),
        TxBatchOutcome::Complete
    );
    drv.end_release();
    assert_eq!(drv.transport().hd.recovery_state(), HalfDuplexRecoveryState::Idle);
}

#[test]
fn uart_disconnect_and_reconnect_fails_closed_until_destructive_recovery() {
    let clock = MockClock::new();
    let cfg = make_config(&[1], 1_000_000);
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![MockServo::new(1)]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);

    // Read disconnect (EIO) surfaces as Transport(Io), never disguised as empty queue.
    drv.transport_mut().ops.read_error = Some(libc::EIO);
    let mut states = Vec::with_capacity(1);
    let cutoff = begin_release(&mut drv, &clock, 1, 2);
    assert!(matches!(
        drv.read_joint_states_budgeted(&mut states, cutoff, 8),
        Err(ArmDriverError::Transport(TransportError::Io(_)))
    ));
    drv.end_release();

    // Write disconnect (ENXIO) fails closed and latches DirtyPartialTx.
    drv.transport_mut().ops.read_error = None;
    drv.transport_mut().ops.write_error = Some(libc::ENXIO);
    begin_release(&mut drv, &clock, 2, 2);
    assert!(matches!(
        drv.write_joint_targets_bounded(&[JointTarget::position(0.2)]),
        Err(ArmDriverError::Transport(TransportError::Io(_)))
    ));
    drv.end_release();
    assert_eq!(
        drv.transport().hd.recovery_state(),
        HalfDuplexRecoveryState::DirtyPartialTx
    );

    // Reconnect transport; first pass starts destructive recovery, next pass after quiet succeeds.
    drv.transport_mut().ops.write_error = None;
    begin_release(&mut drv, &clock, 3, 2);
    assert_eq!(
        drv.write_joint_targets_bounded(&[JointTarget::position(0.2)]).unwrap(),
        TxBatchOutcome::Deferred { pending: 1 }
    );
    drv.end_release();
    assert_eq!(drv.transport().ops.flush_both_calls, 1);

    clock.advance(Duration::from_millis(20));
    begin_release(&mut drv, &clock, 4, 2);
    assert_eq!(
        drv.write_joint_targets_bounded(&[JointTarget::position(0.2)]).unwrap(),
        TxBatchOutcome::Complete
    );
    drv.end_release();
}

#[test]
fn servo_power_reset_brownout_and_reboot_invalidates_rest_and_bumps_continuity() {
    let clock = MockClock::new();
    let mut s1 = MockServo::new(1);
    s1.angle_tenth_deg = 0;
    s1.voltage_mv = 12_000;
    let mut cfg = make_config(&[1], 1_000_000);
    cfg.half_duplex.rx_to_tx_turnaround = Duration::ZERO;
    cfg.half_duplex.tx_fifo_allowance = Some(Duration::ZERO);
    cfg.status_poll.status_bits = FashionStarStatusBitsConfig {
        power_reset_mask: 0x80,
        brownout_voltage_v: Some(6.5),
        ..Default::default()
    };
    let bus = HalfDuplexBus::new(clock.clone(), 1_000_000, cfg.half_duplex.clone(), vec![s1]);
    let mut drv = FashionStarArmDriver::from_config(bus, cfg)
        .unwrap()
        .with_bounded_serial_io(HalfDuplexBus::read, HalfDuplexBus::write, HalfDuplexBus::recover);
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints: [0; 8],
        arm_joints_len: 1,
        rest_positions: [0.0; 8],
        rest_pose_tolerance_rad: 0.05,
    });

    // Establish confirmed K=3 rest pose at 0.0 rad.
    let mut states = Vec::with_capacity(1);
    for seq in 1..=3 {
        let cutoff = begin_release(&mut drv, &clock, seq, 2);
        drv.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
        drv.service_post_output().unwrap();
        drv.end_release();
        clock.advance(Duration::from_millis(20));
    }
    assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    let (_, epoch_before) = drv
        .fresh_measured_sample_for(0, Duration::from_millis(100))
        .unwrap();

    // Case A: Servo brownout voltage (5.2 V < 6.5 V) + power-reset status bit (0x80) reported.
    {
        let s = drv.transport_mut().ops.servo_mut(1).unwrap();
        s.voltage_mv = 5_200;
        s.status = 0x80;
    }
    let sample = drv
        .poll_status_bounded(0, clock.now() + Duration::from_millis(25), 8)
        .unwrap()
        .expect("brownout status reply");
    assert!((sample.voltage_v - 5.2).abs() < 1e-4);
    assert_eq!(drv.power_reset_detected_mask(), 0b1);
    assert_eq!(drv.diagnostics().power_resets_detected, 1);
    // Rest window MUST be invalidated on power reset and continuity epoch MUST bump.
    assert_ne!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    let (_, epoch_after_brownout) = drv
        .fresh_measured_sample_for(0, Duration::from_millis(100))
        .unwrap();
    assert!(epoch_after_brownout > epoch_before);
    assert_eq!(drv.enable_state(), armd::driver::EnableState::Unknown);

    // Case B: Servo loses power completely (goes offline), then reboots at +10.0 deg.
    drv.clear_power_reset_detected();
    drv.transport_mut().ops.servo_mut(1).unwrap().online = false;
    clock.advance(Duration::from_millis(20));
    let cutoff = begin_release(&mut drv, &clock, 4, 2);
    drv.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    drv.service_post_output().unwrap();
    drv.end_release();

    // Wait past STALL_LIMIT (100 ms) so the offline query expires.
    clock.advance(Duration::from_millis(120));
    let cutoff = begin_release(&mut drv, &clock, 5, 0);
    drv.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    drv.end_release();
    assert_eq!(drv.fresh_measured_sample_for(0, Duration::from_millis(100)), None);
    assert!(drv.diagnostics().query_timeouts >= 1);

    // Servo reboots online with healthy 12.0 V and shifted position (+10.0 deg).
    {
        let s = drv.transport_mut().ops.servo_mut(1).unwrap();
        s.online = true;
        s.voltage_mv = 12_000;
        s.status = 0x00;
        s.angle_tenth_deg = 100;
    }
    clock.advance(Duration::from_millis(20));
    let cutoff = begin_release(&mut drv, &clock, 6, 2);
    drv.read_joint_states_budgeted(&mut states, cutoff, 8).unwrap();
    drv.service_post_output().unwrap();
    drv.end_release();
    let (pos_after_reboot, epoch_after_reboot) = drv
        .fresh_measured_sample_for(0, Duration::from_millis(100))
        .unwrap();
    assert!((pos_after_reboot - wire::tenth_deg_to_rad(100)).abs() < 1e-5);
    assert!(epoch_after_reboot > epoch_after_brownout);
}

// Helper to inspect cached position cleanly.
trait CachedPosExt {
    fn cached_states_pos(&self, axis: usize) -> f32;
}
impl<T: Transport> CachedPosExt for FashionStarArmDriver<T> {
    fn cached_states_pos(&self, axis: usize) -> f32 {
        let mut out = Vec::new();
        self.read_cached_joint_states_into(&mut out).unwrap();
        out[axis].position
    }
}
