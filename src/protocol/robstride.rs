use std::f32::consts::PI;

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::motor_mode::ControlMode;
use crate::rt_core::mailbox::MAX_DOF;
use crate::transport::CanFrame;

// Communication types for RobStride extended 29-bit CAN IDs (private protocol).
pub const TYPE_GET_DEVICE_ID: u8 = 0;
pub const TYPE_MOTION_CONTROL: u8 = 1;
pub const TYPE_FEEDBACK: u8 = 2;
pub const TYPE_ENABLE: u8 = 3;
pub const TYPE_STOP: u8 = 4;
pub const TYPE_SET_ZERO: u8 = 6;
pub const TYPE_PARAM_READ: u8 = 17;
pub const TYPE_PARAM_WRITE: u8 = 18;
/// Documented Type-21 (`0x15`) detailed 32-bit fault and warning feedback frame.
pub const TYPE_FAULT_FEEDBACK: u8 = 21;
/// Documented Type-22 (`0x16`) parameter-save command (not sent automatically until verified on hardware).
pub const TYPE_SAVE_PARAMS: u8 = 22;

/// Documented default host/master CAN ID in RobStride manuals (not hardcoded; profile configures `host_id`).
pub const DEFAULT_HOST_ID: u8 = 0xFD;
/// Documented factory-default RobStride motor CAN ID (`0x7F` = 127).
pub const FACTORY_DEFAULT_MOTOR_ID: u8 = 0x7F;
/// Maximum valid unicast RobStride motor CAN ID (`1..=0x7F`; `0x00` is unassigned, `0xFE`/`0xFF` are broadcast/special).
pub const MAX_MOTOR_ID: u8 = 0x7F;
/// Broadcast/responder ID observed on Type-0 device-ID replies in vendor docs.
pub const BROADCAST_CAN_ID: u8 = 0xFE;

/// Mask for the 6 fault bits (CAN ID bits 21..16) inside a Type-2 feedback frame.
/// Bits 23..22 carry the 2-bit [`RobStrideModeStatus`] (`Reset` / `Calibration` / `Motor`), not fault flags.
pub const TYPE2_FAULT_MASK: u8 = 0x3F;

// Documented RobStride runtime parameter indices (Type 17 read / Type 18 write, little-endian payload).
/// `run_mode` (`u8`/`i8`): 0 = operation/MIT impedance, 1 = PP position, 2 = velocity, 3 = current, 5 = CSP position.
pub const PARAM_RUN_MODE: u16 = 0x7005;
/// `mechPos` (`f32`, read-only): mechanical output shaft position in radians.
pub const PARAM_MECH_POS: u16 = 0x7019;
/// `VBUS` (`f32`, read-only): DC bus voltage in Volts.
pub const PARAM_VBUS: u16 = 0x701C;

/// Default physical limits for RobStride actuators (legacy B601-RS compatibility default).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobStrideLimits {
    pub p_min: f32,
    pub p_max: f32,
    pub v_min: f32,
    pub v_max: f32,
    pub kp_min: f32,
    pub kp_max: f32,
    pub kd_min: f32,
    pub kd_max: f32,
    pub t_min: f32,
    pub t_max: f32,
}

impl Default for RobStrideLimits {
    fn default() -> Self {
        Self {
            p_min: -4.0 * PI, // -12.56637 rad
            p_max: 4.0 * PI,  // +12.56637 rad
            v_min: -30.0,
            v_max: 30.0,
            kp_min: 0.0,
            kp_max: 500.0,
            kd_min: 0.0,
            kd_max: 5.0,
            t_min: -18.0,
            t_max: 18.0,
        }
    }
}

impl RobStrideLimits {
    /// Validate that every scaling range is finite, strictly ordered, and non-negative for gains.
    pub fn validate(&self) -> Result<(), RobStrideConfigError> {
        let fields = [
            self.p_min,
            self.p_max,
            self.v_min,
            self.v_max,
            self.kp_min,
            self.kp_max,
            self.kd_min,
            self.kd_max,
            self.t_min,
            self.t_max,
        ];
        if !fields.iter().all(|v| v.is_finite()) {
            return Err(RobStrideConfigError::InvalidLimits(
                "all limit endpoints must be finite".into(),
            ));
        }
        if self.p_min >= self.p_max {
            return Err(RobStrideConfigError::InvalidLimits(
                "p_min must be strictly less than p_max".into(),
            ));
        }
        if self.v_min >= self.v_max {
            return Err(RobStrideConfigError::InvalidLimits(
                "v_min must be strictly less than v_max".into(),
            ));
        }
        if self.kp_min < 0.0 || self.kp_min >= self.kp_max {
            return Err(RobStrideConfigError::InvalidLimits(
                "kp_min must be >= 0 and strictly less than kp_max".into(),
            ));
        }
        if self.kd_min < 0.0 || self.kd_min >= self.kd_max {
            return Err(RobStrideConfigError::InvalidLimits(
                "kd_min must be >= 0 and strictly less than kd_max".into(),
            ));
        }
        if self.t_min >= self.t_max {
            return Err(RobStrideConfigError::InvalidLimits(
                "t_min must be strictly less than t_max".into(),
            ));
        }
        Ok(())
    }
}

/// RobStride actuator model family.
///
/// Protocol scaling ranges and fault-bit interpretations are taken from vendor documentation
/// (`doc_based_unqualified`); profiles may override `limits` when hardware firmware differs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum RobStrideModel {
    #[serde(rename = "rs-00", alias = "RS00", alias = "rs00")]
    Rs00,
    #[serde(rename = "rs-01", alias = "RS01", alias = "rs01")]
    Rs01,
    #[serde(rename = "rs-02", alias = "RS02", alias = "rs02")]
    Rs02,
    #[serde(rename = "rs-03", alias = "RS03", alias = "rs03")]
    Rs03,
    #[serde(rename = "rs-04", alias = "RS04", alias = "rs04")]
    Rs04,
    #[serde(rename = "rs-05", alias = "RS05", alias = "rs05")]
    Rs05,
    #[serde(rename = "rs-06", alias = "RS06", alias = "rs06")]
    Rs06,
    /// Unlisted or custom RobStride-compatible actuator: limits must be supplied explicitly in the
    /// profile (never guessed) and voltage readback stays disabled unless explicitly enabled.
    #[serde(rename = "custom")]
    Custom,
}

/// Fault-bit naming tier across RobStride RS actuator series.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RobStrideFaultProfile {
    /// Compact QDD series (`RS00`, `RS01`, `RS02`, `RS05`): Type-2 bit 20 is documented as hall/overload
    /// and bit 17 as driver/overcurrent fault.
    CompactQdd,
    /// High-torque series (`RS03`, `RS04`, `RS06`): Type-2 bit 20 is documented as overload/stall
    /// protection and bit 17 as three-phase overcurrent.
    HighTorque,
    /// Custom/unlisted model: generic documented RobStride bit names.
    Generic,
}

/// Documented `run_mode` (`0x7005`) hardware enum values (for parameter readback codecs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RobStrideRunMode {
    /// `0`: Operation / MIT impedance control (Type-1 motion control frame).
    Operation,
    /// `1`: Profile Position (PP) mode (not implemented in `armd` runtime control).
    PositionPp,
    /// `2`: Velocity mode (not implemented in `armd` runtime control).
    Velocity,
    /// `3`: Current (`Iq`) mode (not implemented in `armd` runtime control).
    Current,
    /// `5`: Cyclic Synchronous Position (CSP) mode (firmware-dependent; not implemented in `armd`).
    PositionCsp,
    /// Any other raw register byte.
    Unknown(u8),
}

impl RobStrideRunMode {
    pub const fn from_raw(raw: u8) -> Self {
        match raw {
            0 => Self::Operation,
            1 => Self::PositionPp,
            2 => Self::Velocity,
            3 => Self::Current,
            5 => Self::PositionCsp,
            other => Self::Unknown(other),
        }
    }

    pub const fn to_raw(self) -> u8 {
        match self {
            Self::Operation => 0,
            Self::PositionPp => 1,
            Self::Velocity => 2,
            Self::Current => 3,
            Self::PositionCsp => 5,
            Self::Unknown(raw) => raw,
        }
    }
}

/// Mode-status bits (CAN ID bits 23..22) reported inside Type-2 feedback frames.
///
/// Advisory telemetry only while `doc_based_unqualified` holds: never used to claim causal
/// hardware torque confirmation without bench qualification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RobStrideModeStatus {
    /// `0b00`: Reset / disarmed state.
    Reset,
    /// `0b01`: Calibration state.
    Calibration,
    /// `0b10`: Motor / run state.
    Motor,
    /// `0b11`: Reserved / undocumented bit combination.
    Reserved,
}

impl RobStrideModeStatus {
    pub const fn from_bits(bits: u8) -> Self {
        match bits & 0x03 {
            0 => Self::Reset,
            1 => Self::Calibration,
            2 => Self::Motor,
            _ => Self::Reserved,
        }
    }

    pub const fn to_bits(self) -> u8 {
        match self {
            Self::Reset => 0,
            Self::Calibration => 1,
            Self::Motor => 2,
            Self::Reserved => 3,
        }
    }
}

const SUPPORTED_CONTROL_MODES_IMPEDANCE_ONLY: [ControlMode; 1] = [ControlMode::Impedance];
const DOCUMENTED_RUN_MODES_RS_STANDARD: [RobStrideRunMode; 4] = [
    RobStrideRunMode::Operation,
    RobStrideRunMode::PositionPp,
    RobStrideRunMode::Velocity,
    RobStrideRunMode::Current,
];
const DOCUMENTED_RUN_MODES_CUSTOM: [RobStrideRunMode; 1] = [RobStrideRunMode::Operation];

impl RobStrideModel {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Rs00 => "rs-00",
            Self::Rs01 => "rs-01",
            Self::Rs02 => "rs-02",
            Self::Rs03 => "rs-03",
            Self::Rs04 => "rs-04",
            Self::Rs05 => "rs-05",
            Self::Rs06 => "rs-06",
            Self::Custom => "custom",
        }
    }

    /// Control modes currently supported and exposed by `armd` for this model.
    ///
    /// Only Type-1 MIT/impedance control is implemented; position/velocity/current parameter modes
    /// are intentionally withheld until verified on hardware.
    pub const fn supported_control_modes(self) -> &'static [ControlMode] {
        &SUPPORTED_CONTROL_MODES_IMPEDANCE_ONLY
    }

    pub fn supports_control_mode(self, mode: ControlMode) -> bool {
        self.supported_control_modes().contains(&mode)
    }

    /// Vendor-documented hardware `run_mode` (`0x7005`) values for parameter readback validation.
    pub const fn documented_run_modes(self) -> &'static [RobStrideRunMode] {
        match self {
            Self::Custom => &DOCUMENTED_RUN_MODES_CUSTOM,
            _ => &DOCUMENTED_RUN_MODES_RS_STANDARD,
        }
    }

    /// Whether vendor documentation specifies `PARAM_VBUS` (`0x701C`) bus-voltage readback for this model.
    pub const fn supports_vbus_read(self) -> bool {
        !matches!(self, Self::Custom)
    }

    pub const fn fault_profile(self) -> RobStrideFaultProfile {
        match self {
            Self::Rs00 | Self::Rs01 | Self::Rs02 | Self::Rs05 => RobStrideFaultProfile::CompactQdd,
            Self::Rs03 | Self::Rs04 | Self::Rs06 => RobStrideFaultProfile::HighTorque,
            Self::Custom => RobStrideFaultProfile::Generic,
        }
    }

    /// Vendor-documented Type-1 MIT wire scaling limits for known RS models (`None` for `Custom`).
    ///
    /// Note: velocity/gain ceilings can vary across firmware revisions; verify on hardware or
    /// supply explicit per-axis `limits` in the profile.
    pub const fn documented_limits(self) -> Option<RobStrideLimits> {
        let p_max = 4.0 * PI;
        match self {
            Self::Rs00 => Some(RobStrideLimits {
                p_min: -p_max,
                p_max,
                v_min: -33.0,
                v_max: 33.0,
                kp_min: 0.0,
                kp_max: 500.0,
                kd_min: 0.0,
                kd_max: 5.0,
                t_min: -14.0,
                t_max: 14.0,
            }),
            Self::Rs01 | Self::Rs02 => Some(RobStrideLimits {
                p_min: -p_max,
                p_max,
                v_min: -44.0,
                v_max: 44.0,
                kp_min: 0.0,
                kp_max: 500.0,
                kd_min: 0.0,
                kd_max: 5.0,
                t_min: -17.0,
                t_max: 17.0,
            }),
            Self::Rs03 => Some(RobStrideLimits {
                p_min: -p_max,
                p_max,
                v_min: -20.0,
                v_max: 20.0,
                kp_min: 0.0,
                kp_max: 5000.0,
                kd_min: 0.0,
                kd_max: 100.0,
                t_min: -60.0,
                t_max: 60.0,
            }),
            Self::Rs04 => Some(RobStrideLimits {
                p_min: -p_max,
                p_max,
                v_min: -15.0,
                v_max: 15.0,
                kp_min: 0.0,
                kp_max: 5000.0,
                kd_min: 0.0,
                kd_max: 100.0,
                t_min: -120.0,
                t_max: 120.0,
            }),
            Self::Rs05 => Some(RobStrideLimits {
                p_min: -p_max,
                p_max,
                v_min: -50.0,
                v_max: 50.0,
                kp_min: 0.0,
                kp_max: 500.0,
                kd_min: 0.0,
                kd_max: 5.0,
                t_min: -5.5,
                t_max: 5.5,
            }),
            Self::Rs06 => Some(RobStrideLimits {
                p_min: -p_max,
                p_max,
                v_min: -50.0,
                v_max: 50.0,
                kp_min: 0.0,
                kp_max: 5000.0,
                kd_min: 0.0,
                kd_max: 100.0,
                t_min: -36.0,
                t_max: 36.0,
            }),
            Self::Custom => None,
        }
    }
}

/// Optional profile configuration for RobStride watchdog/CAN-timeout parameter readback.
///
/// RobStride firmware does not share a single uniformly documented watchdog register across all
/// models; specify `param_index` and `expected_raw` after measuring on hardware. Startup restore
/// stays disabled (`restore_enabled: false`) until bench-qualified.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobStrideWatchdogConfig {
    /// Profile-configured Type-17 parameter index (measure/verify on hardware).
    #[serde(default)]
    pub param_index: Option<u16>,
    /// Expected raw 32-bit register value for readback comparison (measure/verify on hardware).
    #[serde(default)]
    pub expected_raw: Option<u32>,
    /// Startup write/restore switch — must remain `false` until hardware qualification.
    #[serde(default)]
    pub restore_enabled: bool,
    /// Optional human note reminding operators what must be verified on hardware.
    #[serde(default)]
    pub measure_note: Option<String>,
}

const fn default_impedance_mode() -> ControlMode {
    ControlMode::Impedance
}

const fn default_kp() -> f32 {
    40.0
}

const fn default_kd() -> f32 {
    1.0
}

/// Profile configuration for one RobStride axis.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobStrideJointConfig {
    pub motor_id: u8,
    pub model: RobStrideModel,
    #[serde(default = "default_impedance_mode")]
    pub control_mode: ControlMode,
    /// Explicit wire scaling limits. Required for `RobStrideModel::Custom`; optional override for
    /// documented `RS00..RS06` models when firmware scaling differs (measure/verify on hardware).
    #[serde(default)]
    pub limits: Option<RobStrideLimits>,
    /// Override whether this axis supports bus-voltage (`VBUS`) parameter reads.
    #[serde(default)]
    pub supports_voltage: Option<bool>,
    /// Override parameter index for bus-voltage reads (defaults to `PARAM_VBUS = 0x701C` when supported).
    #[serde(default)]
    pub voltage_param_index: Option<u16>,
    /// Optional note for profile fields that require hardware measurement/verification.
    #[serde(default)]
    pub measure_note: Option<String>,
}

/// Profile configuration for a [`crate::driver::RobStrideArmDriver`] instance.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobStrideDriverConfig {
    /// Configured host/master CAN ID (no hardcoded `0xFD`; must not collide with any `motor_id`).
    pub host_id: u8,
    #[serde(default = "default_kp")]
    pub default_kp: f32,
    #[serde(default = "default_kd")]
    pub default_kd: f32,
    pub joints: Vec<RobStrideJointConfig>,
    #[serde(default)]
    pub watchdog: Option<RobStrideWatchdogConfig>,
}

/// Validated per-axis configuration produced by [`RobStrideDriverConfig::validate`].
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedRobStrideJoint {
    pub motor_id: u8,
    pub model: RobStrideModel,
    pub control_mode: ControlMode,
    pub limits: RobStrideLimits,
    pub voltage_param_index: Option<u16>,
}

/// Validated driver configuration produced by [`RobStrideDriverConfig::validate`].
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedRobStrideConfig {
    pub host_id: u8,
    pub default_kp: f32,
    pub default_kd: f32,
    pub joints: Vec<ValidatedRobStrideJoint>,
    pub watchdog: Option<RobStrideWatchdogConfig>,
}

#[derive(Debug, Error, PartialEq)]
pub enum RobStrideConfigError {
    #[error("RobStride configuration requires 1..={max} joints, got {actual}")]
    InvalidJointCount { max: usize, actual: usize },

    #[error("RobStride joint {axis} motor_id 0x{motor_id:02X} is outside valid unicast range 0x01..=0x7F")]
    InvalidMotorId { axis: usize, motor_id: u8 },

    #[error("RobStride duplicate motor_id 0x{motor_id:02X} on joints {first_axis} and {second_axis}")]
    DuplicateMotorId {
        motor_id: u8,
        first_axis: usize,
        second_axis: usize,
    },

    #[error("RobStride host_id 0x{host_id:02X} collides with joint {axis} motor_id")]
    HostIdCollision { host_id: u8, axis: usize },

    #[error("RobStride joint {axis} ({model}): control mode '{mode}' is not supported (supported: impedance)")]
    UnsupportedControlMode {
        axis: usize,
        model: &'static str,
        mode: ControlMode,
    },

    #[error("RobStride joint {axis} ({model}) requires explicit profile limits (measure/verify on hardware)")]
    MissingModelLimits { axis: usize, model: &'static str },

    #[error("invalid RobStride limits: {0}")]
    InvalidLimits(String),

    #[error("RobStride joint {axis}: default_kp ({kp}) / default_kd ({kd}) outside configured gain limits")]
    InvalidDefaultGains { axis: usize, kp: f32, kd: f32 },

    #[error("RobStride joint {axis}: voltage_param_index was set while supports_voltage is false")]
    VoltageConfigConflict { axis: usize },

    #[error("RobStride startup watchdog restore is disabled until hardware verification (set restore_enabled=false)")]
    WatchdogRestoreUnqualified,
}

/// Validate a single unicast RobStride motor CAN ID (`1..=0x7F`).
pub const fn is_valid_motor_id(motor_id: u8) -> bool {
    motor_id >= 1 && motor_id <= MAX_MOTOR_ID
}

impl RobStrideDriverConfig {
    /// Validate all motor IDs, host ID, model-supported modes, per-axis limits, voltage settings,
    /// and watchdog restore gating before opening transport or creating a driver.
    pub fn validate(&self) -> Result<ValidatedRobStrideConfig, RobStrideConfigError> {
        if self.joints.is_empty() || self.joints.len() > MAX_DOF {
            return Err(RobStrideConfigError::InvalidJointCount {
                max: MAX_DOF,
                actual: self.joints.len(),
            });
        }
        if !self.default_kp.is_finite() || !self.default_kd.is_finite() {
            return Err(RobStrideConfigError::InvalidDefaultGains {
                axis: 0,
                kp: self.default_kp,
                kd: self.default_kd,
            });
        }
        if self.watchdog.as_ref().is_some_and(|w| w.restore_enabled) {
            return Err(RobStrideConfigError::WatchdogRestoreUnqualified);
        }

        let mut seen_ids: Vec<(usize, u8)> = Vec::with_capacity(self.joints.len());
        let mut validated_joints = Vec::with_capacity(self.joints.len());

        for (axis, joint) in self.joints.iter().enumerate() {
            if !is_valid_motor_id(joint.motor_id) {
                return Err(RobStrideConfigError::InvalidMotorId {
                    axis,
                    motor_id: joint.motor_id,
                });
            }
            if let Some(&(first_axis, _)) = seen_ids.iter().find(|&&(_, id)| id == joint.motor_id) {
                return Err(RobStrideConfigError::DuplicateMotorId {
                    motor_id: joint.motor_id,
                    first_axis,
                    second_axis: axis,
                });
            }
            if self.host_id == joint.motor_id {
                return Err(RobStrideConfigError::HostIdCollision {
                    host_id: self.host_id,
                    axis,
                });
            }
            seen_ids.push((axis, joint.motor_id));

            if !joint.model.supports_control_mode(joint.control_mode) {
                return Err(RobStrideConfigError::UnsupportedControlMode {
                    axis,
                    model: joint.model.name(),
                    mode: joint.control_mode,
                });
            }

            let limits = match joint.limits.or_else(|| joint.model.documented_limits()) {
                Some(lim) => {
                    lim.validate()?;
                    lim
                }
                None => {
                    return Err(RobStrideConfigError::MissingModelLimits {
                        axis,
                        model: joint.model.name(),
                    });
                }
            };

            if self.default_kp < limits.kp_min
                || self.default_kp > limits.kp_max
                || self.default_kd < limits.kd_min
                || self.default_kd > limits.kd_max
            {
                return Err(RobStrideConfigError::InvalidDefaultGains {
                    axis,
                    kp: self.default_kp,
                    kd: self.default_kd,
                });
            }

            let supports_voltage = joint
                .supports_voltage
                .unwrap_or_else(|| joint.model.supports_vbus_read());
            if !supports_voltage && joint.voltage_param_index.is_some() {
                return Err(RobStrideConfigError::VoltageConfigConflict { axis });
            }
            let voltage_param_index = if supports_voltage {
                Some(joint.voltage_param_index.unwrap_or(PARAM_VBUS))
            } else {
                None
            };

            validated_joints.push(ValidatedRobStrideJoint {
                motor_id: joint.motor_id,
                model: joint.model,
                control_mode: joint.control_mode,
                limits,
                voltage_param_index,
            });
        }

        Ok(ValidatedRobStrideConfig {
            host_id: self.host_id,
            default_kp: self.default_kp,
            default_kd: self.default_kd,
            joints: validated_joints,
            watchdog: self.watchdog.clone(),
        })
    }
}

#[derive(Debug, Error, PartialEq, Eq)]
pub enum RobStrideError {
    #[error("Incomplete frame: expected at least {expected} bytes, got {actual}")]
    IncompleteFrame { expected: usize, actual: usize },

    #[error("Unexpected frame type: expected extended feedback frame (0x02), got comm_type {comm_type:#x}, extended={is_extended}")]
    UnexpectedType { comm_type: u8, is_extended: bool },

    #[error("Protocol violation: invalid or RTR frame received")]
    ProtocolViolation,

    #[error("Fault reported in actuator feedback: 0x{0:02X}")]
    Fault(u8),

    #[error("Parameter error: {0}")]
    ParameterError(String),

    #[error("Invalid motor ID 0x{0:02X}: must be in 0x01..=0x7F")]
    InvalidMotorId(u8),

    #[error("Control mode '{mode}' is not supported by RobStride model '{model}'")]
    UnsupportedMode {
        model: &'static str,
        mode: ControlMode,
    },

    #[error("Non-finite control input")]
    NonFiniteInput,

    #[error("Invalid scaling limits: {0}")]
    InvalidLimits(String),
}

/// Parsed Type-2 feedback telemetry from a RobStride actuator.
#[derive(Debug, Clone, PartialEq)]
pub struct RobStrideFeedback {
    pub motor_id: u8,
    pub host_id: u8,
    pub mode_status: RobStrideModeStatus,
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
    pub mos_temperature: f32,
    /// 6-bit fault mask (CAN ID bits 21..16; `0` = no fault).
    pub fault_flags: u8,
}

/// Parsed Type-21 detailed fault and warning frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RobStrideDetailedFault {
    pub motor_id: u8,
    pub host_id: u8,
    pub fault_bits: u32,
    pub warning_bits: u32,
}

/// Parsed Type-0 device identity frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RobStrideDeviceIdentity {
    pub motor_id: u8,
    pub responder_id: u8,
    pub mcu_uid: [u8; 8],
}

/// Typed value for Type-18 parameter writes (little-endian in bytes 4..8).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RobStrideParamValue {
    U8(u8),
    I8(i8),
    U16(u16),
    U32(u32),
    F32(f32),
}

impl RobStrideParamValue {
    pub fn to_le_bytes(self) -> [u8; 4] {
        match self {
            Self::U8(v) => [v, 0, 0, 0],
            Self::I8(v) => [v as u8, 0, 0, 0],
            Self::U16(v) => {
                let b = v.to_le_bytes();
                [b[0], b[1], 0, 0]
            }
            Self::U32(v) => v.to_le_bytes(),
            Self::F32(v) => v.to_le_bytes(),
        }
    }
}

/// Parsed Type-17 parameter read reply frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RobStrideParamReply {
    pub motor_id: u8,
    pub host_id: u8,
    /// Bits 23..16 of the reply CAN ID (`0` = ok; non-zero = parameter read error/status).
    pub status: u8,
    pub index: u16,
    pub raw: [u8; 4],
}

impl RobStrideParamReply {
    pub const fn is_ok(&self) -> bool {
        self.status == 0
    }

    pub const fn as_u8(&self) -> u8 {
        self.raw[0]
    }

    pub const fn as_i8(&self) -> i8 {
        self.raw[0] as i8
    }

    pub const fn as_u16(&self) -> u16 {
        u16::from_le_bytes([self.raw[0], self.raw[1]])
    }

    pub const fn as_u32(&self) -> u32 {
        u32::from_le_bytes(self.raw)
    }

    pub fn as_f32(&self) -> f32 {
        f32::from_le_bytes(self.raw)
    }
}

/// Decode one Type-2 fault bit (`0..=5`, corresponding to CAN ID bits 16..21) for a specific model.
pub const fn decode_type2_fault_bit_name(model: RobStrideModel, bit: u8) -> Option<&'static str> {
    match (model.fault_profile(), bit) {
        (_, 0) => Some("undervoltage"),
        (RobStrideFaultProfile::CompactQdd, 1) => Some("driver_or_overcurrent"),
        (RobStrideFaultProfile::HighTorque, 1) => Some("three_phase_overcurrent"),
        (RobStrideFaultProfile::Generic, 1) => Some("overcurrent"),
        (_, 2) => Some("overtemperature"),
        (_, 3) => Some("magnetic_encoder"),
        (RobStrideFaultProfile::CompactQdd, 4) => Some("hall_encoder_or_overload"),
        (RobStrideFaultProfile::HighTorque, 4) => Some("overload_stall"),
        (RobStrideFaultProfile::Generic, 4) => Some("overload_or_hall"),
        (_, 5) => Some("uncalibrated"),
        _ => None,
    }
}

/// Decode all set Type-2 fault bits (`fault_flags & 0x3F`) into model-specific fault names.
pub fn decode_type2_fault_bits(model: RobStrideModel, fault_flags: u8) -> Vec<&'static str> {
    let masked = fault_flags & TYPE2_FAULT_MASK;
    let mut names = Vec::new();
    for bit in 0..6u8 {
        if (masked & (1 << bit)) != 0 {
            if let Some(name) = decode_type2_fault_bit_name(model, bit) {
                names.push(name);
            }
        }
    }
    names
}

/// Zero-allocation single static label for Type-2 fault flags on RT paths.
pub const fn decode_type2_fault_single_static(
    model: RobStrideModel,
    fault_flags: u8,
) -> Option<&'static str> {
    let masked = fault_flags & TYPE2_FAULT_MASK;
    if masked == 0 {
        return None;
    }
    if masked.is_power_of_two() {
        decode_type2_fault_bit_name(model, masked.trailing_zeros() as u8)
    } else {
        Some("multiple_faults")
    }
}

/// Zero-allocation formatter for Type-2 fault bits (comma-separated model-specific names).
/// Returns `true` if at least one fault bit was written.
pub fn write_type2_fault_summary_into(
    model: RobStrideModel,
    fault_flags: u8,
    out: &mut impl core::fmt::Write,
) -> bool {
    let masked = fault_flags & TYPE2_FAULT_MASK;
    if masked == 0 {
        return false;
    }
    let mut first = true;
    for bit in 0..6u8 {
        if (masked & (1 << bit)) == 0 {
            continue;
        }
        if !first {
            let _ = out.write_str(", ");
        }
        first = false;
        if let Some(name) = decode_type2_fault_bit_name(model, bit) {
            let _ = out.write_str(name);
        }
    }
    !first
}

/// Decode one Type-21 (`0x15`) 32-bit detailed fault bit for a specific model.
pub const fn decode_type21_fault_bit_name(model: RobStrideModel, bit: u8) -> Option<&'static str> {
    match (model.fault_profile(), bit) {
        (_, 0) => Some("motor_overtemperature"),
        (_, 1) => Some("driver_chip"),
        (_, 2) => Some("undervoltage"),
        (_, 3) => Some("overvoltage"),
        (_, 4) => Some("phase_b_overcurrent"),
        (_, 5) => Some("phase_c_overcurrent"),
        (_, 7) => Some("encoder_uncalibrated"),
        (_, 8) => Some("hardware_id"),
        (_, 9) => Some("position_init"),
        (RobStrideFaultProfile::HighTorque, 14) => Some("stall_i2t_overload"),
        (_, 14) => Some("overload_stall"),
        (_, 16) => Some("phase_a_overcurrent"),
        _ => None,
    }
}

/// Decode one Type-21 (`0x15`) 32-bit warning bit.
pub const fn decode_type21_warning_bit_name(bit: u8) -> Option<&'static str> {
    match bit {
        0 => Some("motor_overtemperature_warning"),
        _ => None,
    }
}

/// Zero-allocation formatter for Type-21 32-bit detailed fault bits (preserves unknown set bits).
pub fn write_type21_fault_summary_into(
    model: RobStrideModel,
    fault_bits: u32,
    out: &mut impl core::fmt::Write,
) -> bool {
    if fault_bits == 0 {
        return false;
    }
    let mut first = true;
    for bit in 0..32u8 {
        if (fault_bits & (1u32 << bit)) == 0 {
            continue;
        }
        if !first {
            let _ = out.write_str(", ");
        }
        first = false;
        match decode_type21_fault_bit_name(model, bit) {
            Some(name) => {
                let _ = out.write_str(name);
            }
            None => {
                let _ = write!(out, "unknown_bit_{bit}");
            }
        }
    }
    !first
}

/// Linear quantization from float to uint
pub fn float_to_uint(val: f32, min_val: f32, max_val: f32, bits: u32) -> u16 {
    let span = max_val - min_val;
    if span <= 0.0 {
        return 0;
    }
    let clamped = val.clamp(min_val, max_val);
    let max_int = ((1u32 << bits) - 1) as f32;
    ((clamped - min_val) * max_int / span).round() as u16
}

/// Linear de-quantization from uint to float
pub fn uint_to_float(raw: u16, min_val: f32, max_val: f32, bits: u32) -> f32 {
    let span = max_val - min_val;
    let max_int = ((1u32 << bits) - 1) as f32;
    min_val + (raw as f32) * span / max_int
}

/// Construct 29-bit extended CAN ID: `(comm_type << 24) | (data_field << 8) | motor_id`
/// bits 28..24: comm_type (5-bit)
/// bits 23..8:  data_field (16-bit)
/// bits 7..0:   motor_id (8-bit)
pub fn make_extended_id(comm_type: u8, data_field: u16, motor_id: u8) -> u32 {
    ((comm_type as u32 & 0x1F) << 24) | ((data_field as u32 & 0xFFFF) << 8) | (motor_id as u32)
}

/// Extract fields from 29-bit extended CAN ID
pub fn parse_extended_id(can_id: u32) -> (u8, u16, u8) {
    let comm_type = ((can_id >> 24) & 0x1F) as u8;
    let data_field = ((can_id >> 8) & 0xFFFF) as u16;
    let motor_id = (can_id & 0xFF) as u8;
    (comm_type, data_field, motor_id)
}

/// Build RobStride Type-0 device-ID query frame (read-only identity scan).
pub fn build_get_device_id_frame(motor_id: u8, host_id: u8) -> CanFrame {
    let ext_id = make_extended_id(TYPE_GET_DEVICE_ID, host_id as u16, motor_id);
    CanFrame::new_extended(ext_id, &[0u8; 8]).unwrap()
}

/// Build RobStride Type-0 device-ID reply frame (for test fixtures and protocol vectors).
pub fn build_get_device_id_reply_frame(
    motor_id: u8,
    responder_id: u8,
    mcu_uid: [u8; 8],
) -> CanFrame {
    let ext_id = make_extended_id(TYPE_GET_DEVICE_ID, motor_id as u16, responder_id);
    CanFrame::new_extended(ext_id, &mcu_uid).unwrap()
}

/// Unpack a Type-0 device-ID reply frame.
pub fn unpack_get_device_id_reply(frame: &CanFrame) -> Result<RobStrideDeviceIdentity, RobStrideError> {
    validate_extended_8byte_frame(frame, TYPE_GET_DEVICE_ID)?;
    let motor_id = ((frame.id >> 8) & 0xFF) as u8;
    let responder_id = (frame.id & 0xFF) as u8;
    Ok(RobStrideDeviceIdentity {
        motor_id,
        responder_id,
        mcu_uid: frame.data,
    })
}

/// Build RobStride actuator enable frame
/// host_id is directly passed as low 8 bits of data_field
pub fn build_enable_frame(motor_id: u8, master_id: u8) -> CanFrame {
    let ext_id = make_extended_id(TYPE_ENABLE, master_id as u16, motor_id);
    CanFrame::new_extended(ext_id, &[0u8; 8]).unwrap()
}

/// Build RobStride actuator stop / disable frame
/// host_id is directly passed as low 8 bits of data_field
pub fn build_stop_frame(motor_id: u8, master_id: u8) -> CanFrame {
    let ext_id = make_extended_id(TYPE_STOP, master_id as u16, motor_id);
    CanFrame::new_extended(ext_id, &[0u8; 8]).unwrap()
}

/// Build RobStride actuator clear faults frame
pub fn build_clear_fault_frame(motor_id: u8, master_id: u8) -> CanFrame {
    let ext_id = make_extended_id(TYPE_STOP, master_id as u16, motor_id);
    let mut data = [0u8; 8];
    data[0] = 1; // Clear fault flag in RobStride protocol
    CanFrame::new_extended(ext_id, &data).unwrap()
}

/// Build RobStride Type-17 single parameter read request frame.
pub fn build_param_read_frame(motor_id: u8, host_id: u8, index: u16) -> CanFrame {
    let ext_id = make_extended_id(TYPE_PARAM_READ, host_id as u16, motor_id);
    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&index.to_le_bytes());
    CanFrame::new_extended(ext_id, &data).unwrap()
}

/// Build RobStride Type-17 single parameter read reply frame (for test fixtures).
pub fn build_param_read_reply_frame(
    motor_id: u8,
    host_id: u8,
    status: u8,
    index: u16,
    value: RobStrideParamValue,
) -> CanFrame {
    let ext_id = ((TYPE_PARAM_READ as u32 & 0x1F) << 24)
        | ((status as u32) << 16)
        | ((motor_id as u32) << 8)
        | (host_id as u32);
    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&index.to_le_bytes());
    data[4..8].copy_from_slice(&value.to_le_bytes());
    CanFrame::new_extended(ext_id, &data).unwrap()
}

/// Unpack a Type-17 single parameter read reply frame.
pub fn unpack_param_read_reply(frame: &CanFrame) -> Result<RobStrideParamReply, RobStrideError> {
    validate_extended_8byte_frame(frame, TYPE_PARAM_READ)?;
    let status = ((frame.id >> 16) & 0xFF) as u8;
    let motor_id = ((frame.id >> 8) & 0xFF) as u8;
    let host_id = (frame.id & 0xFF) as u8;
    let index = u16::from_le_bytes([frame.data[0], frame.data[1]]);
    let raw = [frame.data[4], frame.data[5], frame.data[6], frame.data[7]];
    Ok(RobStrideParamReply {
        motor_id,
        host_id,
        status,
        index,
        raw,
    })
}

/// Build RobStride Type-18 single parameter RAM write frame.
///
/// Note: Type-18 writes stay in RAM unless saved with Type 22 (`TYPE_SAVE_PARAMS`);
/// startup parameter restore remains disabled until verified on hardware.
pub fn build_param_write_frame(
    motor_id: u8,
    host_id: u8,
    index: u16,
    value: RobStrideParamValue,
) -> CanFrame {
    let ext_id = make_extended_id(TYPE_PARAM_WRITE, host_id as u16, motor_id);
    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&index.to_le_bytes());
    data[4..8].copy_from_slice(&value.to_le_bytes());
    CanFrame::new_extended(ext_id, &data).unwrap()
}

/// Build RobStride Type-21 (`0x15`) detailed fault and warning feedback frame (for test fixtures).
pub fn build_fault_feedback_frame(
    motor_id: u8,
    host_id: u8,
    fault_bits: u32,
    warning_bits: u32,
) -> CanFrame {
    let ext_id = ((TYPE_FAULT_FEEDBACK as u32 & 0x1F) << 24)
        | ((motor_id as u32) << 8)
        | (host_id as u32);
    let mut data = [0u8; 8];
    data[0..4].copy_from_slice(&fault_bits.to_le_bytes());
    data[4..8].copy_from_slice(&warning_bits.to_le_bytes());
    CanFrame::new_extended(ext_id, &data).unwrap()
}

/// Unpack a Type-21 (`0x15`) detailed fault and warning feedback frame.
pub fn unpack_fault_feedback_frame(
    frame: &CanFrame,
) -> Result<RobStrideDetailedFault, RobStrideError> {
    validate_extended_8byte_frame(frame, TYPE_FAULT_FEEDBACK)?;
    let motor_id = ((frame.id >> 8) & 0xFF) as u8;
    let host_id = (frame.id & 0xFF) as u8;
    let fault_bits = u32::from_le_bytes([
        frame.data[0],
        frame.data[1],
        frame.data[2],
        frame.data[3],
    ]);
    let warning_bits = u32::from_le_bytes([
        frame.data[4],
        frame.data[5],
        frame.data[6],
        frame.data[7],
    ]);
    Ok(RobStrideDetailedFault {
        motor_id,
        host_id,
        fault_bits,
        warning_bits,
    })
}

/// Build RobStride Type-1 motion control CAN frame:
/// Extended CAN ID:
///   - comm_type = 1 (bits 28..24)
///   - torque T quantized as 16-bit unsigned integer (0..65535, zero torque at 32768, bits 23..8)
///   - motor_id (bits 7..0)
///
/// 8-byte Data Payload: 4 x 16-bit big-endian unsigned integers:
///   - byte 0-1: p_des (16-bit be)
///   - byte 2-3: v_des (16-bit be)
///   - byte 4-5: Kp (16-bit be)
///   - byte 6-7: Kd (16-bit be)
pub fn build_mit_frame(
    motor_id: u8,
    pos: f32,
    vel: f32,
    kp: f32,
    kd: f32,
    torque: f32,
    limits: &RobStrideLimits,
) -> CanFrame {
    let p_int = float_to_uint(pos, limits.p_min, limits.p_max, 16);
    let v_int = float_to_uint(vel, limits.v_min, limits.v_max, 16);
    let kp_int = float_to_uint(kp, limits.kp_min, limits.kp_max, 16);
    let kd_int = float_to_uint(kd, limits.kd_min, limits.kd_max, 16);
    let t_int = float_to_uint(torque, limits.t_min, limits.t_max, 16);

    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&p_int.to_be_bytes());
    data[2..4].copy_from_slice(&v_int.to_be_bytes());
    data[4..6].copy_from_slice(&kp_int.to_be_bytes());
    data[6..8].copy_from_slice(&kd_int.to_be_bytes());

    let ext_id = make_extended_id(TYPE_MOTION_CONTROL, t_int, motor_id);
    CanFrame::new_extended(ext_id, &data).unwrap()
}

/// Mode-checked, input-validated RobStride control command encoder.
///
/// Refuses any `ControlMode` not supported by `model`, invalid motor IDs, non-finite inputs, or
/// invalid scaling limits.
pub fn encode_control_command(
    motor_id: u8,
    model: RobStrideModel,
    mode: ControlMode,
    pos: f32,
    vel: f32,
    kp: f32,
    kd: f32,
    torque: f32,
    limits: &RobStrideLimits,
) -> Result<CanFrame, RobStrideError> {
    if !is_valid_motor_id(motor_id) {
        return Err(RobStrideError::InvalidMotorId(motor_id));
    }
    if !model.supports_control_mode(mode) {
        return Err(RobStrideError::UnsupportedMode {
            model: model.name(),
            mode,
        });
    }
    if ![pos, vel, kp, kd, torque].iter().all(|v| v.is_finite()) {
        return Err(RobStrideError::NonFiniteInput);
    }
    limits
        .validate()
        .map_err(|e| RobStrideError::InvalidLimits(e.to_string()))?;
    Ok(build_mit_frame(motor_id, pos, vel, kp, kd, torque, limits))
}

/// Construct RobStride Type-2 feedback extended CAN ID (29-bit):
///   - bit 28..24 (5 bit): 0x02 (Type 2 Feedback)
///   - bit 23..16 (8 bit): `(mode_status << 6) | (fault_flags & 0x3F)`
///   - bit 15..8  (8 bit): motor_id
///   - bit 7..0   (8 bit): host_id / master_id
pub fn build_feedback_extended_id(fault_flags: u8, motor_id: u8, master_id: u8) -> u32 {
    ((TYPE_FEEDBACK as u32 & 0x1F) << 24)
        | ((fault_flags as u32) << 16)
        | ((motor_id as u32) << 8)
        | (master_id as u32)
}

/// Construct RobStride Type-2 feedback extended CAN ID with explicit mode status (bits 23..22)
/// and 6-bit fault flags (bits 21..16).
pub fn build_feedback_extended_id_with_mode(
    mode_status: RobStrideModeStatus,
    fault_flags: u8,
    motor_id: u8,
    host_id: u8,
) -> u32 {
    let status_byte = (mode_status.to_bits() << 6) | (fault_flags & TYPE2_FAULT_MASK);
    build_feedback_extended_id(status_byte, motor_id, host_id)
}

fn validate_extended_8byte_frame(frame: &CanFrame, expected_type: u8) -> Result<(), RobStrideError> {
    if frame.dlc < 8 {
        return Err(RobStrideError::IncompleteFrame {
            expected: 8,
            actual: frame.dlc as usize,
        });
    }

    if frame.is_rtr {
        return Err(RobStrideError::ProtocolViolation);
    }

    if !frame.is_extended {
        return Err(RobStrideError::UnexpectedType {
            comm_type: 0,
            is_extended: false,
        });
    }

    let comm_type = ((frame.id >> 24) & 0x1F) as u8;
    if comm_type != expected_type {
        return Err(RobStrideError::UnexpectedType {
            comm_type,
            is_extended: true,
        });
    }
    Ok(())
}

/// Unpack feedback frame from RobStride actuator
/// Type-2 Feedback Extended CAN ID (29-bit):
///   - bit 28..24: Type 2 (0x02)
///   - bit 23..22: mode_status (0=Reset, 1=Cali, 2=Motor)
///   - bit 21..16: 6-bit fault_flags (`0x3F` mask)
///   - bit 15..8:  motor_id
///   - bit 7..0:   host_id / master_id
///
/// Data Payload:
///   - byte 0-1: position (16-bit be)
///   - byte 2-3: velocity (16-bit be)
///   - byte 4-5: torque (16-bit be)
///   - byte 6-7: temperature (16-bit be, unit 0.1°C, mos_temperature = raw as f32 / 10.0)
pub fn unpack_feedback_frame(
    frame: &CanFrame,
    limits: &RobStrideLimits,
) -> Result<RobStrideFeedback, RobStrideError> {
    validate_extended_8byte_frame(frame, TYPE_FEEDBACK)?;

    let motor_id = ((frame.id >> 8) & 0xFF) as u8;
    let host_id = (frame.id & 0xFF) as u8;
    let mode_status = RobStrideModeStatus::from_bits(((frame.id >> 22) & 0x03) as u8);
    let fault_flags = ((frame.id >> 16) & u32::from(TYPE2_FAULT_MASK)) as u8;

    let data = &frame.data;
    let p_raw = u16::from_be_bytes([data[0], data[1]]);
    let v_raw = u16::from_be_bytes([data[2], data[3]]);
    let t_raw = u16::from_be_bytes([data[4], data[5]]);
    let temp_raw = u16::from_be_bytes([data[6], data[7]]);

    let position = uint_to_float(p_raw, limits.p_min, limits.p_max, 16);
    let velocity = uint_to_float(v_raw, limits.v_min, limits.v_max, 16);
    let torque = uint_to_float(t_raw, limits.t_min, limits.t_max, 16);
    let mos_temperature = (temp_raw as f32) / 10.0;

    Ok(RobStrideFeedback {
        motor_id,
        host_id,
        mode_status,
        position,
        velocity,
        torque,
        mos_temperature,
        fault_flags,
    })
}
