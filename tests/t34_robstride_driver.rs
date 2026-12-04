use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{AxisProbe, ReleaseIo, RtDriverExt, TorqueEvidence, TorqueReg};
use armd::driver::{
    ArmDriver, DisableKind, DisableProtectiveReason, EnableState, JointTarget, RobStrideArmDriver,
    StoppedDisableGate, TorqueOutcome, TorqueProgress, TxBatchOutcome,
};
use armd::motor_mode::ControlMode;
use armd::protocol::robstride::{
    self, RobStrideConfigError, RobStrideDriverConfig, RobStrideError, RobStrideJointConfig,
    RobStrideLimits, RobStrideModeStatus, RobStrideModel, RobStrideParamValue, RobStrideRunMode,
    RobStrideWatchdogConfig,
};
use armd::rt_core::mailbox::MAX_DOF;
use armd::safety::{BoundedText, SAFETY_LOG_TEXT_CAPACITY};
use armd::transport::{CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, TransportError};

const PERIOD: Duration = Duration::from_millis(20);

#[derive(Clone)]
struct SimulatedRobStrideMotor {
    motor_id: u8,
    host_id: u8,
    #[allow(dead_code)]
    model: RobStrideModel,
    limits: RobStrideLimits,
    enabled: bool,
    mode_status: RobStrideModeStatus,
    position: f32,
    velocity: f32,
    torque: f32,
    mos_temp_c: f32,
    type2_fault_bits: u8,
    type21_fault_bits: u32,
    type21_warning_bits: u32,
    bus_voltage_v: Option<f32>,
    mcu_uid: [u8; 8],
    default_ram_params: HashMap<u16, [u8; 4]>,
    ram_params: HashMap<u16, [u8; 4]>,
    drop_next_replies: usize,
    reply_delay: Duration,
    override_reply_host_id: Option<u8>,
    override_reply_motor_id: Option<u8>,
}

impl SimulatedRobStrideMotor {
    fn new(motor_id: u8, host_id: u8, model: RobStrideModel, limits: RobStrideLimits) -> Self {
        let mut default_ram_params = HashMap::new();
        default_ram_params.insert(
            robstride::PARAM_RUN_MODE,
            RobStrideParamValue::U8(RobStrideRunMode::Operation.to_raw()).to_le_bytes(),
        );
        let bus_voltage_v = model.supports_vbus_read().then_some(48.0);
        Self {
            motor_id,
            host_id,
            model,
            limits,
            enabled: false,
            mode_status: RobStrideModeStatus::Reset,
            position: 0.0,
            velocity: 0.0,
            torque: 0.0,
            mos_temp_c: 31.5,
            type2_fault_bits: 0,
            type21_fault_bits: 0,
            type21_warning_bits: 0,
            bus_voltage_v,
            mcu_uid: [0xA0, 0xB1, 0xC2, 0xD3, 0x00, 0x00, 0x00, motor_id],
            ram_params: default_ram_params.clone(),
            default_ram_params,
            drop_next_replies: 0,
            reply_delay: Duration::ZERO,
            override_reply_host_id: None,
            override_reply_motor_id: None,
        }
    }

    fn reply_host_id(&self) -> u8 {
        self.override_reply_host_id.unwrap_or(self.host_id)
    }

    fn reply_motor_id(&self) -> u8 {
        self.override_reply_motor_id.unwrap_or(self.motor_id)
    }

    fn feedback_frame(&self) -> CanFrame {
        let p_raw =
            robstride::float_to_uint(self.position, self.limits.p_min, self.limits.p_max, 16);
        let v_raw =
            robstride::float_to_uint(self.velocity, self.limits.v_min, self.limits.v_max, 16);
        let t_raw = robstride::float_to_uint(self.torque, self.limits.t_min, self.limits.t_max, 16);
        let temp_raw = (self.mos_temp_c * 10.0).round().clamp(0.0, 65535.0) as u16;
        let mut data = [0u8; 8];
        data[0..2].copy_from_slice(&p_raw.to_be_bytes());
        data[2..4].copy_from_slice(&v_raw.to_be_bytes());
        data[4..6].copy_from_slice(&t_raw.to_be_bytes());
        data[6..8].copy_from_slice(&temp_raw.to_be_bytes());
        let id = robstride::build_feedback_extended_id_with_mode(
            self.mode_status,
            self.type2_fault_bits,
            self.reply_motor_id(),
            self.reply_host_id(),
        );
        CanFrame::new_extended(id, &data).unwrap()
    }
}

struct StatefulRobStrideBus {
    clock: MockClock,
    motors: Vec<SimulatedRobStrideMotor>,
    tx_log: Vec<CanFrame>,
    pending_rx: VecDeque<(Instant, Option<CanRxTime>, CanFrame)>,
}

impl StatefulRobStrideBus {
    fn new(clock: MockClock, motors: Vec<SimulatedRobStrideMotor>) -> Self {
        Self {
            clock,
            motors,
            tx_log: Vec::new(),
            pending_rx: VecDeque::new(),
        }
    }

    fn motor_mut(&mut self, motor_id: u8) -> &mut SimulatedRobStrideMotor {
        self.motors
            .iter_mut()
            .find(|m| m.motor_id == motor_id)
            .expect("simulated motor id")
    }

    fn motor(&self, motor_id: u8) -> &SimulatedRobStrideMotor {
        self.motors
            .iter()
            .find(|m| m.motor_id == motor_id)
            .expect("simulated motor id")
    }

    fn enqueue_at(&mut self, deliver_at: Instant, frame: CanFrame) {
        self.pending_rx
            .push_back((deliver_at, Some(CanRxTime::Monotonic(deliver_at)), frame));
    }

    fn enqueue_untimestamped(&mut self, frame: CanFrame) {
        self.pending_rx.push_back((self.clock.now(), None, frame));
    }

    fn push_all_feedback_now(&mut self) {
        let now = self.clock.now();
        let frames: Vec<_> = self.motors.iter().map(|m| m.feedback_frame()).collect();
        for f in frames {
            self.enqueue_at(now, f);
        }
    }

    /// Simulate a brownout / power-cycle reset on one motor: drops torque, reverts mode to Reset,
    /// clears volatile RAM params, optionally latches Type-2 and Type-21 faults, and emits frames.
    fn simulate_motor_reset(
        &mut self,
        motor_id: u8,
        type2_fault_bits: u8,
        type21_fault_bits: u32,
        type21_warning_bits: u32,
    ) {
        let now = self.clock.now();
        let (fb, detailed) = {
            let m = self.motor_mut(motor_id);
            m.enabled = false;
            m.mode_status = RobStrideModeStatus::Reset;
            m.velocity = 0.0;
            m.torque = 0.0;
            m.ram_params = m.default_ram_params.clone();
            m.type2_fault_bits = type2_fault_bits;
            m.type21_fault_bits = type21_fault_bits;
            m.type21_warning_bits = type21_warning_bits;
            let fb = m.feedback_frame();
            let detailed = (type21_fault_bits != 0 || type21_warning_bits != 0).then(|| {
                robstride::build_fault_feedback_frame(
                    m.reply_motor_id(),
                    m.reply_host_id(),
                    type21_fault_bits,
                    type21_warning_bits,
                )
            });
            (fb, detailed)
        };
        self.enqueue_at(now, fb);
        if let Some(frame) = detailed {
            self.enqueue_at(now, frame);
        }
    }

    fn emit_type21(&mut self, motor_id: u8, fault_bits: u32, warning_bits: u32) {
        let now = self.clock.now();
        let frame = {
            let m = self.motor_mut(motor_id);
            m.type21_fault_bits = fault_bits;
            m.type21_warning_bits = warning_bits;
            robstride::build_fault_feedback_frame(
                m.reply_motor_id(),
                m.reply_host_id(),
                fault_bits,
                warning_bits,
            )
        };
        self.enqueue_at(now, frame);
    }

    fn schedule_motor_reply(&mut self, motor_idx: usize, frame: CanFrame) {
        let now = self.clock.now();
        let m = &mut self.motors[motor_idx];
        if m.drop_next_replies > 0 {
            m.drop_next_replies -= 1;
            return;
        }
        let deliver_at = now + m.reply_delay;
        self.enqueue_at(deliver_at, frame);
    }
}

impl CanTransport for StatefulRobStrideBus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        self.tx_log.push(*frame);
        if !frame.is_extended || frame.is_rtr || frame.dlc < 8 {
            return Ok(());
        }
        let (comm_type, data_field, target_motor_id) = robstride::parse_extended_id(frame.id);
        let Some(idx) = self
            .motors
            .iter()
            .position(|m| m.motor_id == target_motor_id)
        else {
            return Ok(());
        };
        let frame_host = (data_field & 0xFF) as u8;
        match comm_type {
            robstride::TYPE_MOTION_CONTROL => {
                let fb = {
                    let m = &mut self.motors[idx];
                    if m.enabled && m.type2_fault_bits == 0 && m.type21_fault_bits == 0 {
                        let p_raw = u16::from_be_bytes([frame.data[0], frame.data[1]]);
                        let v_raw = u16::from_be_bytes([frame.data[2], frame.data[3]]);
                        m.position =
                            robstride::uint_to_float(p_raw, m.limits.p_min, m.limits.p_max, 16);
                        m.velocity =
                            robstride::uint_to_float(v_raw, m.limits.v_min, m.limits.v_max, 16);
                        m.torque =
                            robstride::uint_to_float(data_field, m.limits.t_min, m.limits.t_max, 16);
                    }
                    m.feedback_frame()
                };
                self.schedule_motor_reply(idx, fb);
            }
            robstride::TYPE_ENABLE => {
                if frame_host != self.motors[idx].host_id {
                    return Ok(());
                }
                let fb = {
                    let m = &mut self.motors[idx];
                    if m.type2_fault_bits == 0 && m.type21_fault_bits == 0 {
                        m.enabled = true;
                        m.mode_status = RobStrideModeStatus::Motor;
                    }
                    m.feedback_frame()
                };
                self.schedule_motor_reply(idx, fb);
            }
            robstride::TYPE_STOP => {
                if frame_host != self.motors[idx].host_id {
                    return Ok(());
                }
                let clear_fault = frame.data[0] == 1;
                let (fb, clear_t21) = {
                    let m = &mut self.motors[idx];
                    m.enabled = false;
                    m.mode_status = RobStrideModeStatus::Reset;
                    m.velocity = 0.0;
                    m.torque = 0.0;
                    let had_t21 = m.type21_fault_bits != 0;
                    if clear_fault {
                        m.type2_fault_bits = 0;
                        m.type21_fault_bits = 0;
                    }
                    let t21 = (clear_fault && had_t21).then(|| {
                        robstride::build_fault_feedback_frame(
                            m.reply_motor_id(),
                            m.reply_host_id(),
                            0,
                            m.type21_warning_bits,
                        )
                    });
                    (m.feedback_frame(), t21)
                };
                self.schedule_motor_reply(idx, fb);
                if let Some(frame) = clear_t21 {
                    self.schedule_motor_reply(idx, frame);
                }
            }
            robstride::TYPE_GET_DEVICE_ID => {
                if frame_host != self.motors[idx].host_id {
                    return Ok(());
                }
                let reply = {
                    let m = &self.motors[idx];
                    robstride::build_get_device_id_reply_frame(
                        m.reply_motor_id(),
                        robstride::BROADCAST_CAN_ID,
                        m.mcu_uid,
                    )
                };
                self.schedule_motor_reply(idx, reply);
            }
            robstride::TYPE_PARAM_READ => {
                if frame_host != self.motors[idx].host_id {
                    return Ok(());
                }
                let index = u16::from_le_bytes([frame.data[0], frame.data[1]]);
                let reply = {
                    let m = &self.motors[idx];
                    match index {
                        robstride::PARAM_VBUS => match m.bus_voltage_v {
                            Some(v) => robstride::build_param_read_reply_frame(
                                m.reply_motor_id(),
                                m.reply_host_id(),
                                0,
                                index,
                                RobStrideParamValue::F32(v),
                            ),
                            None => robstride::build_param_read_reply_frame(
                                m.reply_motor_id(),
                                m.reply_host_id(),
                                1,
                                index,
                                RobStrideParamValue::U32(0),
                            ),
                        },
                        robstride::PARAM_MECH_POS => robstride::build_param_read_reply_frame(
                            m.reply_motor_id(),
                            m.reply_host_id(),
                            0,
                            index,
                            RobStrideParamValue::F32(m.position),
                        ),
                        other => match m.ram_params.get(&other) {
                            Some(&raw) => robstride::build_param_read_reply_frame(
                                m.reply_motor_id(),
                                m.reply_host_id(),
                                0,
                                index,
                                RobStrideParamValue::U32(u32::from_le_bytes(raw)),
                            ),
                            None => robstride::build_param_read_reply_frame(
                                m.reply_motor_id(),
                                m.reply_host_id(),
                                1,
                                index,
                                RobStrideParamValue::U32(0),
                            ),
                        },
                    }
                };
                self.schedule_motor_reply(idx, reply);
            }
            robstride::TYPE_PARAM_WRITE => {
                if frame_host != self.motors[idx].host_id {
                    return Ok(());
                }
                let index = u16::from_le_bytes([frame.data[0], frame.data[1]]);
                let raw = [frame.data[4], frame.data[5], frame.data[6], frame.data[7]];
                let fb = {
                    let m = &mut self.motors[idx];
                    m.ram_params.insert(index, raw);
                    m.feedback_frame()
                };
                self.schedule_motor_reply(idx, fb);
            }
            _ => {}
        }
        Ok(())
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.receive_with_rx_time().map(|(f, _)| f)
    }

    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        let now = self.clock.now();
        if let Some(pos) = self
            .pending_rx
            .iter()
            .position(|(deliver_at, _, _)| *deliver_at <= now)
        {
            let (_, rx_time, frame) = self.pending_rx.remove(pos).unwrap();
            Ok((frame, rx_time))
        } else {
            Err(TransportError::WouldBlock)
        }
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(Arc::new(self.clock.clone()))
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }

    fn supports_nonblocking_rt(&self) -> bool {
        true
    }

    fn supports_bounded_flush(&self) -> bool {
        true
    }

    fn flush_is_noop(&self) -> bool {
        true
    }
}

fn joint_cfg(motor_id: u8, model: RobStrideModel) -> RobStrideJointConfig {
    RobStrideJointConfig {
        motor_id,
        model,
        control_mode: ControlMode::Impedance,
        limits: None,
        supports_voltage: None,
        voltage_param_index: None,
        measure_note: None,
    }
}

fn build_stateful_driver(
    config: RobStrideDriverConfig,
) -> (RobStrideArmDriver<StatefulRobStrideBus>, MockClock) {
    let clock = MockClock::new();
    let validated = config.validate().expect("valid test config");
    let motors = validated
        .joints
        .iter()
        .map(|j| SimulatedRobStrideMotor::new(j.motor_id, validated.host_id, j.model, j.limits))
        .collect();
    let bus = StatefulRobStrideBus::new(clock.clone(), motors);
    let drv = RobStrideArmDriver::from_validated_config(bus, validated);
    (drv, clock)
}

fn begin_rt(
    drv: &mut RobStrideArmDriver<StatefulRobStrideBus>,
    clock: &MockClock,
    seq: u64,
    rx: u16,
    tx: u16,
) {
    drv.begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: clock.now() + PERIOD,
        rx_remaining: rx,
        tx_remaining: tx,
    });
}

#[test]
fn config_rejects_invalid_motor_ids_host_collision_modes_limits_and_watchdog_restore() {
    // 1. Empty joints / > MAX_DOF joints.
    let empty = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![],
        watchdog: None,
    };
    assert_eq!(
        empty.validate().unwrap_err(),
        RobStrideConfigError::InvalidJointCount {
            max: MAX_DOF,
            actual: 0
        }
    );

    let too_many = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: (1..=(MAX_DOF as u8 + 1))
            .map(|id| joint_cfg(id, RobStrideModel::Rs00))
            .collect(),
        watchdog: None,
    };
    assert_eq!(
        too_many.validate().unwrap_err(),
        RobStrideConfigError::InvalidJointCount {
            max: MAX_DOF,
            actual: MAX_DOF + 1
        }
    );

    // 2. Out-of-range motor IDs: 0, 0x80, 0xFE, 0xFF.
    for bad_id in [0u8, 0x80, 0xFE, 0xFF] {
        let cfg = RobStrideDriverConfig {
            host_id: 0xAA,
            default_kp: 40.0,
            default_kd: 1.0,
            joints: vec![joint_cfg(bad_id, RobStrideModel::Rs00)],
            watchdog: None,
        };
        assert_eq!(
            cfg.validate().unwrap_err(),
            RobStrideConfigError::InvalidMotorId {
                axis: 0,
                motor_id: bad_id
            }
        );
    }

    // 3. Duplicate motor ID.
    let dup = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![
            joint_cfg(11, RobStrideModel::Rs00),
            joint_cfg(11, RobStrideModel::Rs01),
        ],
        watchdog: None,
    };
    assert_eq!(
        dup.validate().unwrap_err(),
        RobStrideConfigError::DuplicateMotorId {
            motor_id: 11,
            first_axis: 0,
            second_axis: 1
        }
    );

    // 4. Host ID colliding with configured motor ID.
    let collision = RobStrideDriverConfig {
        host_id: 22,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![
            joint_cfg(11, RobStrideModel::Rs00),
            joint_cfg(22, RobStrideModel::Rs00),
        ],
        watchdog: None,
    };
    assert_eq!(
        collision.validate().unwrap_err(),
        RobStrideConfigError::HostIdCollision {
            host_id: 22,
            axis: 1
        }
    );

    // 5. Unsupported control modes rejected on every model.
    for bad_mode in [
        ControlMode::Position,
        ControlMode::PositionVelocity,
        ControlMode::PositionForce,
    ] {
        let mut j = joint_cfg(11, RobStrideModel::Rs03);
        j.control_mode = bad_mode;
        let cfg = RobStrideDriverConfig {
            host_id: 0xAA,
            default_kp: 40.0,
            default_kd: 1.0,
            joints: vec![j],
            watchdog: None,
        };
        assert_eq!(
            cfg.validate().unwrap_err(),
            RobStrideConfigError::UnsupportedControlMode {
                axis: 0,
                model: "rs-03",
                mode: bad_mode
            }
        );
    }

    // 6. Custom model requires explicit profile limits (never guessed).
    let custom_no_limits = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![joint_cfg(11, RobStrideModel::Custom)],
        watchdog: None,
    };
    assert_eq!(
        custom_no_limits.validate().unwrap_err(),
        RobStrideConfigError::MissingModelLimits {
            axis: 0,
            model: "custom"
        }
    );

    // 7. Invalid limits (NaN / reversed bounds / negative kp_min).
    let mut bad_limits_joint = joint_cfg(11, RobStrideModel::Rs00);
    bad_limits_joint.limits = Some(RobStrideLimits {
        t_min: 10.0,
        t_max: 5.0,
        ..RobStrideLimits::default()
    });
    assert!(matches!(
        RobStrideDriverConfig {
            host_id: 0xAA,
            default_kp: 40.0,
            default_kd: 1.0,
            joints: vec![bad_limits_joint],
            watchdog: None,
        }
        .validate(),
        Err(RobStrideConfigError::InvalidLimits(_))
    ));

    // 8. Voltage config conflict (param index set while supports_voltage=false).
    let mut bad_vbus = joint_cfg(11, RobStrideModel::Rs00);
    bad_vbus.supports_voltage = Some(false);
    bad_vbus.voltage_param_index = Some(robstride::PARAM_VBUS);
    assert_eq!(
        RobStrideDriverConfig {
            host_id: 0xAA,
            default_kp: 40.0,
            default_kd: 1.0,
            joints: vec![bad_vbus],
            watchdog: None,
        }
        .validate()
        .unwrap_err(),
        RobStrideConfigError::VoltageConfigConflict { axis: 0 }
    );

    // 9. Watchdog restore stays fail-closed disabled until hardware verification.
    let wd_restore = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![joint_cfg(11, RobStrideModel::Rs00)],
        watchdog: Some(RobStrideWatchdogConfig {
            param_index: Some(0x300C),
            expected_raw: Some(500),
            restore_enabled: true,
            measure_note: Some("measure on hardware".into()),
        }),
    };
    assert_eq!(
        wd_restore.validate().unwrap_err(),
        RobStrideConfigError::WatchdogRestoreUnqualified
    );

    // 10. JSON profile deserialization with custom IDs, host_id, mixed models, and measure notes.
    let json = r#"{
        "host_id": 170,
        "default_kp": 35.0,
        "default_kd": 1.2,
        "joints": [
            { "motor_id": 11, "model": "rs-03", "measure_note": "verify v_max on hardware" },
            { "motor_id": 22, "model": "rs-00" },
            { "motor_id": 33, "model": "custom", "limits": {
                "p_min": -12.56637, "p_max": 12.56637,
                "v_min": -25.0, "v_max": 25.0,
                "kp_min": 0.0, "kp_max": 500.0,
                "kd_min": 0.0, "kd_max": 5.0,
                "t_min": -12.0, "t_max": 12.0
            }}
        ],
        "watchdog": {
            "param_index": 12300,
            "expected_raw": 500,
            "restore_enabled": false,
            "measure_note": "confirm CAN timeout register on hardware"
        }
    }"#;
    let parsed: RobStrideDriverConfig = serde_json::from_str(json).unwrap();
    let validated = parsed.validate().unwrap();
    assert_eq!(validated.host_id, 0xAA);
    assert_eq!(validated.joints[0].limits.t_max, 60.0);
    assert_eq!(validated.joints[1].limits.t_max, 14.0);
    assert_eq!(validated.joints[2].limits.t_max, 12.0);
    assert_eq!(validated.joints[0].voltage_param_index, Some(robstride::PARAM_VBUS));
    assert_eq!(validated.joints[2].voltage_param_index, None);
}

#[test]
fn configured_ids_custom_host_id_per_axis_limits_and_model_supported_modes() {
    let cfg = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![
            joint_cfg(11, RobStrideModel::Rs03), // t_max = 60, kp_max = 5000
            joint_cfg(22, RobStrideModel::Rs02), // t_max = 17, kp_max = 500
            joint_cfg(33, RobStrideModel::Rs00), // t_max = 14, kp_max = 500
            joint_cfg(44, RobStrideModel::Rs05), // t_max = 5.5, kp_max = 500
        ],
        watchdog: None,
    };
    let (mut drv, clock) = build_stateful_driver(cfg);
    assert_eq!(drv.motor_ids(), &[11, 22, 33, 44]);
    assert_eq!(drv.host_id(), 0xAA);
    assert!(drv.rt_ext().unwrap().doc_based_unqualified());

    // Model-supported modes only: Impedance only, others refused.
    for axis in 0..4 {
        assert_eq!(drv.supported_modes(axis), &[ControlMode::Impedance]);
        assert_eq!(drv.active_mode(axis), Some(ControlMode::Impedance));
        assert!(drv.validate_mode_request(axis, ControlMode::Impedance).is_ok());
        assert!(drv.validate_mode_request(axis, ControlMode::Position).is_err());
        assert!(drv
            .validate_mode_request(axis, ControlMode::PositionVelocity)
            .is_err());
        assert!(drv
            .validate_mode_request(axis, ControlMode::PositionForce)
            .is_err());
    }
    assert_eq!(
        robstride::encode_control_command(
            11,
            RobStrideModel::Rs03,
            ControlMode::PositionVelocity,
            0.0,
            0.0,
            40.0,
            1.0,
            0.0,
            &RobStrideModel::Rs03.documented_limits().unwrap(),
        ),
        Err(RobStrideError::UnsupportedMode {
            model: "rs-03",
            mode: ControlMode::PositionVelocity
        })
    );
    assert_eq!(
        robstride::encode_control_command(
            0,
            RobStrideModel::Rs03,
            ControlMode::Impedance,
            0.0,
            0.0,
            40.0,
            1.0,
            0.0,
            &RobStrideModel::Rs03.documented_limits().unwrap(),
        ),
        Err(RobStrideError::InvalidMotorId(0))
    );
    assert_eq!(
        robstride::encode_control_command(
            11,
            RobStrideModel::Rs03,
            ControlMode::Impedance,
            f32::NAN,
            0.0,
            40.0,
            1.0,
            0.0,
            &RobStrideModel::Rs03.documented_limits().unwrap(),
        ),
        Err(RobStrideError::NonFiniteInput)
    );

    // Enable uses configured IDs [11, 22, 33, 44] and host_id 0xAA (never 1..6 or 0xFD).
    drv.set_torque(true).unwrap();
    assert_eq!(
        drv.can_mut().tx_log,
        [11, 22, 33, 44].map(|id| robstride::build_enable_frame(id, 0xAA))
    );
    drv.can_mut().tx_log.clear();

    // Write distinct torque feedforwards and verify per-axis RS03 (60 Nm) vs RS05 (5.5 Nm) scaling.
    let targets = [
        JointTarget {
            position: 0.5,
            velocity: Some(1.0),
            kp: Some(100.0),
            kd: Some(2.0),
            torque: Some(30.0), // half of RS03 t_max=60 -> ~0.75 of uint16
        },
        JointTarget {
            position: -0.25,
            velocity: Some(0.0),
            kp: Some(40.0),
            kd: Some(1.0),
            torque: Some(8.5), // half of RS02 t_max=17
        },
        JointTarget {
            position: 0.1,
            velocity: Some(0.0),
            kp: Some(40.0),
            kd: Some(1.0),
            torque: Some(-7.0), // -half of RS00 t_max=14
        },
        JointTarget {
            position: -0.5,
            velocity: Some(0.0),
            kp: Some(20.0),
            kd: Some(0.5),
            torque: Some(2.75), // half of RS05 t_max=5.5
        },
    ];
    drv.write_joint_targets(&targets).unwrap();
    let tx_snapshot = drv.can_mut().tx_log.clone();
    assert_eq!(tx_snapshot.len(), 4);
    for (axis, (frame, expected_id)) in tx_snapshot
        .iter()
        .zip([11u8, 22, 33, 44])
        .enumerate()
    {
        let (ct, t_raw, id) = robstride::parse_extended_id(frame.id);
        assert_eq!(ct, robstride::TYPE_MOTION_CONTROL);
        assert_eq!(id, expected_id);
        let lim = drv.axis_limits(axis).unwrap();
        let decoded_t = robstride::uint_to_float(t_raw, lim.t_min, lim.t_max, 16);
        assert!(
            (decoded_t - targets[axis].torque.unwrap()).abs() < 0.01,
            "axis {axis} torque decode mismatch: {decoded_t}"
        );
    }

    // Read feedback back through per-axis limits and verify positions + torques round-trip.
    clock.advance(Duration::from_millis(2));
    let states = drv.read_joint_states().unwrap();
    assert!((states[0].torque - 30.0).abs() < 0.02);
    assert!((states[1].torque - 8.5).abs() < 0.01);
    assert!((states[2].torque - (-7.0)).abs() < 0.01);
    assert!((states[3].torque - 2.75).abs() < 0.005);
    assert!((states[0].position - 0.5).abs() < 0.005);
    assert!((states[3].position - (-0.5)).abs() < 0.005);
}

#[test]
fn model_specific_fault_bit_decoding_and_mode_status_not_misread_as_fault() {
    let cfg = RobStrideDriverConfig {
        host_id: 0xBB,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![
            joint_cfg(10, RobStrideModel::Rs03), // HighTorque profile
            joint_cfg(20, RobStrideModel::Rs00), // CompactQdd profile
        ],
        watchdog: None,
    };
    let (mut drv, clock) = build_stateful_driver(cfg);

    // 1. Normal running feedback carries mode_status = Motor (bits 23..22 = 0b10 -> 0x80).
    //    Must NOT be misread as a hardware fault!
    drv.set_torque(true).unwrap();
    let _ = drv.read_joint_states().unwrap();
    assert_eq!(drv.axis_mode_status(0), Some(RobStrideModeStatus::Motor));
    assert_eq!(drv.axis_mode_status(1), Some(RobStrideModeStatus::Motor));
    assert_eq!(drv.motor_status(), Some(vec![0, 0]));
    assert!(!drv.has_hardware_fault());
    assert!(drv.check_hardware_status().is_ok());

    // 2. Verify model-specific Type-2 bit 4 (0x10) and bit 1 (0x02) naming differences.
    assert_eq!(
        robstride::decode_type2_fault_bits(RobStrideModel::Rs03, 0x12),
        vec!["three_phase_overcurrent", "overload_stall"]
    );
    assert_eq!(
        robstride::decode_type2_fault_bits(RobStrideModel::Rs00, 0x12),
        vec!["driver_or_overcurrent", "hall_encoder_or_overload"]
    );
    // Driver-level decode_motor_error must decode RobStride bits (never Damiao names).
    assert_eq!(drv.decode_motor_error(0x04), Some("overtemperature".into()));
    assert_eq!(
        drv.decode_motor_error_static(0x01),
        Some("undervoltage")
    );
    assert_eq!(
        drv.decode_motor_error_static(0x05),
        Some("multiple_faults")
    );

    // 3. Fault on RS03 (axis 0): bits 1 + 4 -> three_phase_overcurrent, overload_stall.
    drv.can_mut().motor_mut(10).type2_fault_bits = 0x12;
    clock.advance(Duration::from_millis(5));
    drv.can_mut().push_all_feedback_now();
    let _ = drv.read_joint_states().unwrap();
    assert!(drv.has_hardware_fault());
    let mut status_buf = Vec::new();
    assert!(drv.motor_status_into(&mut status_buf));
    assert_eq!(status_buf, vec![0x12, 0x00]);
    let err_msg = drv.check_hardware_status().unwrap_err().to_string();
    assert!(err_msg.contains("model rs-03"), "{err_msg}");
    assert!(err_msg.contains("three_phase_overcurrent"), "{err_msg}");
    assert!(err_msg.contains("overload_stall"), "{err_msg}");
    let mut bounded: BoundedText<SAFETY_LOG_TEXT_CAPACITY> = BoundedText::new("");
    assert!(drv.hardware_fault_detail_bounded(&mut bounded));
    let bounded_s = bounded.as_str();
    assert!(bounded_s.contains("model rs-03"), "{bounded_s}");
    assert!(bounded_s.contains("three_phase_overcurrent"), "{bounded_s}");
    assert!(bounded_s.contains("overload_stall"), "{bounded_s}");

    // 4. Clear axis 0 Type-2 fault, inject Type-2 fault on RS00 (axis 1) -> CompactQdd naming.
    drv.can_mut().motor_mut(10).type2_fault_bits = 0;
    drv.can_mut().motor_mut(20).type2_fault_bits = 0x12;
    clock.advance(Duration::from_millis(5));
    drv.can_mut().push_all_feedback_now();
    let _ = drv.read_joint_states().unwrap();
    let err_msg = drv.check_hardware_status().unwrap_err().to_string();
    assert!(err_msg.contains("model rs-00"), "{err_msg}");
    assert!(err_msg.contains("driver_or_overcurrent"), "{err_msg}");
    assert!(err_msg.contains("hall_encoder_or_overload"), "{err_msg}");

    // 5. Type-21 detailed fault (Overvoltage bit 3 + I2t stall bit 14 + Phase-A bit 16 + unknown bit 29)
    //    and warning bit 0 on RS03 (axis 0), even while Type-2 fault_flags == 0!
    drv.can_mut().motor_mut(20).type2_fault_bits = 0;
    clock.advance(Duration::from_millis(5));
    drv.can_mut().push_all_feedback_now();
    let t21_mask = (1u32 << 3) | (1u32 << 14) | (1u32 << 16) | (1u32 << 29);
    drv.can_mut().emit_type21(10, t21_mask, 1u32 << 0);
    let _ = drv.read_joint_states().unwrap();
    assert!(drv.has_hardware_fault());
    assert_eq!(drv.detailed_fault_bits(), &[t21_mask, 0]);
    assert_eq!(drv.detailed_warning_bits(), &[1, 0]);
    let err_msg = drv.check_hardware_status().unwrap_err().to_string();
    assert!(err_msg.contains("overvoltage"), "{err_msg}");
    assert!(err_msg.contains("stall_i2t_overload"), "{err_msg}");
    assert!(err_msg.contains("phase_a_overcurrent"), "{err_msg}");
    assert!(err_msg.contains("unknown_bit_29"), "{err_msg}");
    assert_eq!(
        robstride::decode_type21_warning_bit_name(0),
        Some("motor_overtemperature_warning")
    );

    // Clean Type-2 frame alone must NOT clear an active Type-21 fault (e.g. overvoltage isn't in Type-2).
    clock.advance(Duration::from_millis(5));
    drv.can_mut().push_all_feedback_now();
    let _ = drv.read_joint_states().unwrap();
    assert!(drv.has_hardware_fault());

    // Only a clean Type-21 frame clears detailed_fault_bits.
    drv.can_mut().emit_type21(10, 0, 0);
    let _ = drv.read_joint_states().unwrap();
    assert!(!drv.has_hardware_fault());
    assert!(drv.check_hardware_status().is_ok());
}

#[test]
fn voltage_readback_supported_vs_unsupported_and_causal_filtering() {
    let mut custom_joint = joint_cfg(20, RobStrideModel::Custom);
    custom_joint.limits = Some(RobStrideLimits::default());
    let cfg = RobStrideDriverConfig {
        host_id: 0xCC,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![joint_cfg(10, RobStrideModel::Rs03), custom_joint],
        watchdog: None,
    };
    let (mut drv, clock) = build_stateful_driver(cfg);
    drv.can_mut().motor_mut(10).bus_voltage_v = Some(48.25);

    assert!(drv.supports_voltage(0));
    assert!(!drv.supports_voltage(1));
    assert!(drv.any_supports_voltage());

    // Unsupported axis: returns Ok(false) / Ok(None) and transmits ZERO frames.
    assert!(!drv.request_bus_voltage(1).unwrap());
    assert_eq!(
        drv.poll_bus_voltage(1, clock.now() + PERIOD, 8).unwrap(),
        None
    );
    assert!(drv.can_mut().tx_log.is_empty());

    // Pre-fence stale VBUS reply, wrong-host reply, wrong-index reply, and NaN reply must all be ignored.
    let stale_at = clock.now();
    clock.advance(Duration::from_millis(5));
    let now = clock.now();
    drv.can_mut().enqueue_at(
        stale_at,
        robstride::build_param_read_reply_frame(
            10,
            0xCC,
            0,
            robstride::PARAM_VBUS,
            RobStrideParamValue::F32(11.0),
        ),
    );
    drv.can_mut().enqueue_at(
        now,
        robstride::build_param_read_reply_frame(
            10,
            0xFD, // wrong host ID
            0,
            robstride::PARAM_VBUS,
            RobStrideParamValue::F32(12.0),
        ),
    );
    drv.can_mut().enqueue_at(
        now,
        robstride::build_param_read_reply_frame(
            10,
            0xCC,
            1, // error status
            robstride::PARAM_VBUS,
            RobStrideParamValue::F32(13.0),
        ),
    );
    drv.can_mut().enqueue_at(
        now,
        robstride::build_param_read_reply_frame(
            10,
            0xCC,
            0,
            robstride::PARAM_VBUS,
            RobStrideParamValue::F32(f32::NAN),
        ),
    );
    drv.can_mut().enqueue_at(
        now,
        robstride::build_param_read_reply_frame(
            10,
            0xCC,
            0,
            robstride::PARAM_VBUS,
            RobStrideParamValue::F32(-5.0),
        ),
    );

    // Poll voltage on supported axis 0 (motor 10, host 0xCC).
    let v = drv
        .poll_bus_voltage(0, clock.now() + PERIOD, 16)
        .unwrap()
        .expect("expected valid VBUS reading");
    assert!((v - 48.25).abs() < 1e-4, "got {v}");
    assert_eq!(drv.bus_voltages(), vec![Some(48.25), None]);
    let mut v_buf = [None; 2];
    assert_eq!(drv.bus_voltages_into(&mut v_buf), 2);
    assert_eq!(v_buf, [Some(48.25), None]);
    assert_eq!(
        drv.fresh_bus_voltage(0, Duration::from_millis(50)),
        Some(48.25)
    );
    clock.advance(Duration::from_millis(60));
    assert_eq!(drv.fresh_bus_voltage(0, Duration::from_millis(50)), None);
    assert_eq!(
        drv.can_mut().tx_log,
        [robstride::build_param_read_frame(
            10,
            0xCC,
            robstride::PARAM_VBUS
        )]
    );
}

#[test]
fn documented_param_codecs_and_watchdog_readback_with_restore_disabled() {
    let wd_index = 0x300Cu16;
    let cfg = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![joint_cfg(15, RobStrideModel::Rs02)],
        watchdog: Some(RobStrideWatchdogConfig {
            param_index: Some(wd_index),
            expected_raw: Some(250),
            restore_enabled: false,
            measure_note: Some("verify register index and unit on hardware".into()),
        }),
    };
    let (mut drv, clock) = build_stateful_driver(cfg);
    drv.can_mut()
        .motor_mut(15)
        .ram_params
        .insert(wd_index, 250u32.to_le_bytes());

    // 1. Type-0 identity probe returns MCU UID.
    let ident = drv
        .probe_device_id(0, clock.now() + PERIOD, 8)
        .unwrap()
        .expect("device identity reply");
    assert_eq!(ident.motor_id, 15);
    assert_eq!(ident.mcu_uid[7], 15);

    // 2. Type-17 read of PARAM_RUN_MODE returns Operation (0).
    let mode_reply = drv
        .poll_param_read(0, robstride::PARAM_RUN_MODE, clock.now() + PERIOD, 8)
        .unwrap()
        .expect("run_mode reply");
    assert!(mode_reply.is_ok());
    assert_eq!(
        RobStrideRunMode::from_raw(mode_reply.as_u8()),
        RobStrideRunMode::Operation
    );

    // 3. Type-17 watchdog readback reads configured index without writing.
    let wd_reply = drv
        .read_watchdog_param(0, clock.now() + PERIOD, 8)
        .unwrap()
        .expect("watchdog readback");
    assert_eq!(wd_reply.index, wd_index);
    assert_eq!(wd_reply.as_u32(), 250);

    // 4. Startup watchdog restore stays disabled until hardware verification.
    let mut ok = || Ok(());
    let err = drv.reconcile_startup_timeout(0, 250, &mut ok).unwrap_err();
    assert!(
        err.to_string().contains("disabled until hardware verification"),
        "{err}"
    );

    // 5. Type-18 write frame codec wire-byte check (not transmitted automatically by driver).
    let write_frame = robstride::build_param_write_frame(
        15,
        0xAA,
        robstride::PARAM_RUN_MODE,
        RobStrideParamValue::U8(RobStrideRunMode::Operation.to_raw()),
    );
    let (ct, host_field, motor_id) = robstride::parse_extended_id(write_frame.id);
    assert_eq!((ct, host_field, motor_id), (robstride::TYPE_PARAM_WRITE, 0xAA, 15));
    assert_eq!(write_frame.data, [0x05, 0x70, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn stateful_bus_dropped_delayed_and_wrong_id_replies() {
    let cfg = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![
            joint_cfg(11, RobStrideModel::Rs00),
            joint_cfg(22, RobStrideModel::Rs00),
            joint_cfg(33, RobStrideModel::Rs00),
        ],
        watchdog: None,
    };
    let (mut drv, clock) = build_stateful_driver(cfg);

    // Motor 11 replies with 5 ms delay; motor 22 drops its next 2 replies; motor 33 replies immediately.
    drv.can_mut().motor_mut(11).reply_delay = Duration::from_millis(5);
    drv.can_mut().motor_mut(22).drop_next_replies = 2;

    // Inject noise frames: wrong motor ID (0x55), wrong host ID (0xFD), standard frame, RTR, short DLC, untimestamped.
    let now = clock.now();
    drv.can_mut().enqueue_at(
        now,
        CanFrame::new_extended(
            robstride::build_feedback_extended_id(0x04, 0x55, 0xAA),
            &[0x90, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap(),
    );
    drv.can_mut().enqueue_at(
        now,
        CanFrame::new_extended(
            robstride::build_feedback_extended_id(0x04, 11, 0xFD), // wrong host ID
            &[0x90, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap(),
    );
    drv.can_mut()
        .enqueue_at(now, CanFrame::new_standard(0x11, &[0; 8]).unwrap());
    let mut rtr = CanFrame::new_extended(
        robstride::build_feedback_extended_id(0x04, 11, 0xAA),
        &[0; 8],
    )
    .unwrap();
    rtr.is_rtr = true;
    drv.can_mut().enqueue_at(now, rtr);
    drv.can_mut().enqueue_at(
        now,
        CanFrame::new_extended(
            robstride::build_feedback_extended_id(0x04, 11, 0xAA),
            &[0; 4],
        )
        .unwrap(),
    );
    drv.can_mut().enqueue_untimestamped(
        CanFrame::new_extended(
            robstride::build_feedback_extended_id(0x04, 22, 0xAA),
            &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap(),
    );

    drv.set_torque(true).unwrap();

    // Immediate read at t=0: only motor 33 has replied; motor 11 is delayed (5 ms); motor 22 dropped;
    // all injected wrong-ID / wrong-host / malformed / untimestamped faults were ignored!
    let _ = drv.read_joint_states().unwrap();
    assert!(!drv.has_hardware_fault());
    assert_eq!(drv.feedback_instants(), [None, None, Some(now)]);
    assert!(!drv.is_feedback_valid());

    // Advance 5 ms -> delayed reply from motor 11 arrives; motor 22 still missing.
    clock.advance(Duration::from_millis(5));
    let delayed_at = clock.now();
    let _ = drv.read_joint_states().unwrap();
    assert_eq!(drv.feedback_instants(), [Some(delayed_at), None, Some(now)]);
    assert!(!drv.is_feedback_valid());

    // Delayed voltage poll on motor 11 succeeds when delay (5 ms) < deadline (20 ms),
    // and times out cleanly when delay (25 ms) > deadline (10 ms).
    let v_ok = drv
        .poll_bus_voltage(0, clock.now() + PERIOD, 16)
        .unwrap();
    assert_eq!(v_ok, Some(48.0));

    drv.can_mut().motor_mut(11).reply_delay = Duration::from_millis(25);
    let v_late = drv
        .poll_bus_voltage(0, clock.now() + Duration::from_millis(10), 16)
        .unwrap();
    assert_eq!(v_late, None);

    // Wrong-ID reply override on motor 33 is rejected by driver.
    drv.can_mut().motor_mut(33).override_reply_host_id = Some(0xFD);
    let prev_seq = drv.feedback_seqs()[2];
    drv.write_joint_targets(&[
        JointTarget::position(0.0),
        JointTarget::position(0.0),
        JointTarget::position(0.2),
    ])
    .unwrap();
    let _ = drv.read_joint_states().unwrap();
    assert_eq!(
        drv.feedback_seqs()[2],
        prev_seq,
        "reply addressed to wrong host_id must be ignored"
    );
}

#[test]
fn stateful_bus_motor_reset_and_unconfirmed_torque_invariants() {
    let wd_index = 0x300Cu16;
    let cfg = RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![
            joint_cfg(11, RobStrideModel::Rs03),
            joint_cfg(22, RobStrideModel::Rs00),
        ],
        watchdog: Some(RobStrideWatchdogConfig {
            param_index: Some(wd_index),
            expected_raw: Some(500),
            restore_enabled: false,
            measure_note: None,
        }),
    };
    let (mut drv, clock) = build_stateful_driver(cfg);
    drv.can_mut()
        .motor_mut(22)
        .ram_params
        .insert(wd_index, 500u32.to_le_bytes());

    // Attach rest gate so requested disable can run later.
    let mut arm_joints = [0; MAX_DOF];
    arm_joints[1] = 1;
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 2,
        rest_positions: [0.0; MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });

    // 1. Passive startup probe sends 0 TX and reports TorqueReg::Unknown.
    let mut axes = [AxisProbe::Unknown; 2];
    let probe_rep = drv.startup_probe(clock.now() + Duration::from_millis(5), &mut axes);
    assert!(!probe_rep.queried);
    assert_eq!(probe_rep.tx, 0);
    assert!(drv.can_mut().tx_log.is_empty());

    // 2. Enable via RT path: simulated motors physically enter Motor mode,
    //    yet driver MUST still report TorqueOutcome::Unconfirmed + EnableState::Unknown + doc_based_unqualified.
    begin_rt(&mut drv, &clock, 1, 16, 4);
    assert_eq!(
        drv.begin_torque_budgeted(true, 0).unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    let mut states = Vec::with_capacity(2);
    drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 16)
        .unwrap();
    drv.end_release();
    assert!(drv.can_mut().motor(11).enabled);
    assert!(drv.can_mut().motor(22).enabled);
    assert_eq!(drv.axis_mode_status(0), Some(RobStrideModeStatus::Motor));
    assert_eq!(drv.axis_mode_status(1), Some(RobStrideModeStatus::Motor));
    assert_eq!(drv.enable_state(), EnableState::Unknown);
    assert!(!drv.capabilities().enable_feedback);
    assert!(drv.rt_ext().unwrap().doc_based_unqualified());
    let mut ev = [TorqueEvidence::UNKNOWN; 2];
    assert_eq!(drv.torque_evidence_into(&mut ev), 2);
    assert_eq!(ev[0].state, TorqueReg::Unknown);
    assert_eq!(ev[1].state, TorqueReg::Unknown);
    assert_eq!(drv.reset_detected_mask(), 0);

    // 3. Simulate brownout / motor reset on axis 1 (motor 22):
    //    motor drops to Reset, reverts RAM params, latches Undervoltage (Type-2 bit 0 + Type-21 bit 2).
    clock.advance(Duration::from_millis(5));
    drv.can_mut().simulate_motor_reset(22, 0x01, 1u32 << 2, 0);
    begin_rt(&mut drv, &clock, 2, 16, 4);
    drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 16)
        .unwrap();
    drv.end_release();

    assert_eq!(drv.axis_mode_status(1), Some(RobStrideModeStatus::Reset));
    assert_eq!(drv.reset_detected_mask(), 1 << 1);
    assert!(drv.has_hardware_fault());
    let err = drv.check_hardware_status().unwrap_err().to_string();
    assert!(err.contains("undervoltage"), "{err}");
    assert_eq!(drv.enable_state(), EnableState::Unknown);

    // Verify motor 22 lost its volatile watchdog RAM param on reset (readback returns status error).
    let wd_after_reset = drv
        .read_watchdog_param(1, clock.now() + PERIOD, 8)
        .unwrap()
        .expect("param read error reply");
    assert!(!wd_after_reset.is_ok());

    // 4. Protective disable succeeds on RT path, motors physically disarm to Reset,
    //    yet driver still reports TorqueOutcome::Unconfirmed and EnableState::Unknown.
    begin_rt(&mut drv, &clock, 3, 16, 0);
    assert_eq!(
        drv.begin_disable_torque_budgeted(
            DisableKind::DisableProtective {
                reason: DisableProtectiveReason::Thermal,
            },
            0,
        )
        .unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 16)
        .unwrap();
    drv.end_release();
    assert!(!drv.can_mut().motor(11).enabled);
    assert!(!drv.can_mut().motor(22).enabled);
    assert_eq!(drv.enable_state(), EnableState::Unknown);

    // 5. After re-enabling (with clean motor), reset_detected_mask clears and motion works.
    drv.can_mut().motor_mut(22).type2_fault_bits = 0;
    drv.can_mut().motor_mut(22).type21_fault_bits = 0;
    begin_rt(&mut drv, &clock, 4, 16, 4);
    assert_eq!(
        drv.begin_torque_budgeted(true, 0).unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    assert_eq!(drv.reset_detected_mask(), 0);
    assert_eq!(
        drv.write_joint_targets_bounded(&[
            JointTarget::position(0.2),
            JointTarget::position(-0.2),
        ])
        .unwrap(),
        TxBatchOutcome::Complete
    );
    drv.end_release();
}
