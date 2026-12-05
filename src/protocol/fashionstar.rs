use std::f32::consts::PI;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::model::ArmConfig;
use crate::motor_mode::{
    ControlMode, ModeLimits, FASHIONSTAR_DEFAULT_INTERVAL_MS, FASHIONSTAR_DEFAULT_POWER,
    MAX_12BIT_STEP,
};
use crate::rt_core::mailbox::MAX_DOF;
use crate::transport::serial::HalfDuplexProfile;

/// Explicit qualification tag for the FashionStar protocol and adapter (`doc_based_unqualified`).
pub const QUALIFICATION_STATUS: &str = "doc_based_unqualified";

/// Header bytes for FashionStar UART/RS485 bus servo protocol
pub const FASHIONSTAR_HEADER: [u8; 2] = [0x12, 0x4C];
pub const FASHIONSTAR_REQUEST_HEADER: [u8; 2] = [0x12, 0x4C];
pub const FASHIONSTAR_RESPONSE_HEADER: [u8; 2] = [0x05, 0x1C];
/// Maximum valid unicast servo ID (`0x00..=0xFD`; `0xFE` is broadcast, `0xFF` is reserved).
pub const MAX_SERVO_ID: u8 = 0xFD;
/// Broadcast ID
pub const BROADCAST_ID: u8 = 0xFE;

/// Documented default baud rate (`measure on hardware` before opening a physical bus).
pub const DEFAULT_BAUD_RATE: u32 = 115_200;
/// Default `CMD_SET_SERVO_ANGLE` move duration interval (ms); profile configures per-axis value (`measure on hardware`).
pub const DEFAULT_ANGLE_INTERVAL_MS: u16 = FASHIONSTAR_DEFAULT_INTERVAL_MS;
/// Default `CMD_SET_SERVO_ANGLE` power parameter; profile configures per-axis value (`measure on hardware`).
pub const DEFAULT_ANGLE_POWER_LIMIT: u16 = FASHIONSTAR_DEFAULT_POWER;
/// Default maximum age after which `CMD_QUERY_STATUS` temperature/voltage/current samples expire (`measure on hardware`).
pub const DEFAULT_STATUS_MAX_AGE: Duration = Duration::from_millis(1000);
/// Maximum payload bytes allowed in a configured read-only model-check request.
pub const MAX_MODEL_CHECK_PAYLOAD: usize = 64;
/// Maximum response content bytes allowed in a configured read-only model-check reply.
pub const MAX_MODEL_CHECK_RESPONSE: usize = 254;

// Command IDs
pub const CMD_PING: u8 = 0x01;
pub const CMD_RESET: u8 = 0x02;
pub const CMD_SET_SERVO_ANGLE: u8 = 0x08;
pub const CMD_QUERY_SERVO_ANGLE: u8 = 0x0A;
pub const CMD_QUERY_RAW_MAGNETIC: u8 = 0x0C;
pub const CMD_SET_TORQUE: u8 = 0x1A;
pub const CMD_QUERY_STATUS: u8 = 0x1E;
pub const CMD_BATCH_QUERY_ANGLES: u8 = 0x20;

/// Documented read-only FashionStar commands permitted in `fashionstar.model_check`.
///
/// Any command ID outside this allowlist (including all write/motion/reset commands and
/// undocumented vendor opcodes) is rejected fail-closed during profile validation and
/// discovery.
pub const MODEL_CHECK_ALLOWED_READ_ONLY_CMDS: &[u8] = &[
    CMD_PING,
    CMD_QUERY_SERVO_ANGLE,
    CMD_QUERY_RAW_MAGNETIC,
    CMD_QUERY_STATUS,
    CMD_BATCH_QUERY_ANGLES,
];

/// Total resolution steps in one full revolution for magnetic encoder
pub const STEPS_PER_REVOLUTION: f32 = 4096.0;
/// Default center position (0.0 rad)
pub const DEFAULT_ZERO_OFFSET: u16 = 2048;

#[derive(Debug, Error, PartialEq, Eq)]
pub enum FashionStarError {
    #[error("Header mismatch: expected [0x12, 0x4C] or [0x05, 0x1C]")]
    InvalidHeader,

    #[error("Incomplete frame: expected at least {expected} bytes, got {actual}")]
    IncompleteFrame { expected: usize, actual: usize },

    #[error("Checksum mismatch: expected 0x{expected:02X}, calculated 0x{calculated:02X}")]
    ChecksumMismatch { expected: u8, calculated: u8 },

    #[error("Parameter error: {0}")]
    ParameterError(String),
}

/// Parsed FashionStar packet
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FashionStarPacket {
    pub header: [u8; 2],
    pub id: u8,
    pub cmd_id: u8,
    pub content: Vec<u8>,
}

/// Calculate FashionStar checksum: `(header[0] + header[1] + cmd_id + length + id + sum(payload)) & 0xFF`
pub fn calculate_checksum(header: [u8; 2], cmd_id: u8, length: u8, id: u8, payload: &[u8]) -> u8 {
    let mut sum: u32 = header[0] as u32 + header[1] as u32 + cmd_id as u32 + length as u32 + id as u32;
    for &b in payload {
        sum += b as u32;
    }
    (sum & 0xFF) as u8
}

/// Build a FashionStar packet with a specified header
/// Wire frame: `[Header0, Header1, Cmd, Length, Id, ...payload, Checksum]`
/// where `Length = payload.len() + 1` (includes Id byte)
pub fn build_packet_with_header(header: [u8; 2], id: u8, cmd_id: u8, content: &[u8]) -> Vec<u8> {
    let length = (content.len() + 1) as u8;
    let checksum = calculate_checksum(header, cmd_id, length, id, content);

    let mut packet = Vec::with_capacity(6 + content.len());
    packet.extend_from_slice(&header);
    packet.push(cmd_id);
    packet.push(length);
    packet.push(id);
    packet.extend_from_slice(content);
    packet.push(checksum);
    packet
}

/// Encode a small request into caller-owned storage.
pub(crate) fn encode_request<'a>(
    out: &'a mut [u8; 12], id: u8, cmd: u8, payload: &[u8],
) -> &'a [u8] {
    encode_request_slice(out, id, cmd, payload).expect("FashionStar request fits in 12-byte buffer")
}

/// Encode a FashionStar request frame into a caller-owned slice without heap allocation.
pub(crate) fn encode_request_slice<'a>(
    out: &'a mut [u8],
    id: u8,
    cmd: u8,
    payload: &[u8],
) -> Option<&'a [u8]> {
    if payload.len() > 254 || out.len() < 6 + payload.len() {
        return None;
    }
    let header = FASHIONSTAR_REQUEST_HEADER;
    let length = (payload.len() + 1) as u8;
    let end = 5 + payload.len();
    out[..5].copy_from_slice(&[header[0], header[1], cmd, length, id]);
    out[5..end].copy_from_slice(payload);
    out[end] = calculate_checksum(header, cmd, length, id, payload);
    Some(&out[..=end])
}

pub(crate) fn angle_content(angle: i16, interval: u16, power: u16) -> [u8; 6] {
    let [a0, a1] = angle.to_le_bytes();
    let [i0, i1] = interval.to_le_bytes();
    let [p0, p1] = power.to_le_bytes();
    [a0, a1, i0, i1, p0, p1]
}

/// Build a FashionStar request packet (default request header [0x12, 0x4C])
pub fn build_packet(id: u8, cmd_id: u8, content: &[u8]) -> Vec<u8> {
    build_packet_with_header(FASHIONSTAR_REQUEST_HEADER, id, cmd_id, content)
}

/// Build Ping packet
pub fn build_ping(id: u8) -> Vec<u8> {
    build_packet(id, CMD_PING, &[])
}

/// Build Set Torque packet (1 byte: 1=on, 0=off)
pub fn build_set_torque(id: u8, enabled: bool) -> Vec<u8> {
    let val = if enabled { 1u8 } else { 0u8 };
    build_packet(id, CMD_SET_TORQUE, &[val])
}

/// Build Query Angle packet (CMD 0x0A)
pub fn build_query_angle(id: u8) -> Vec<u8> {
    build_packet(id, CMD_QUERY_SERVO_ANGLE, &[])
}

/// Build Query Raw Magnetic Encoder packet (CMD 0x0C)
pub fn build_query_magnetic(id: u8) -> Vec<u8> {
    build_packet(id, CMD_QUERY_RAW_MAGNETIC, &[])
}

/// Build Query Status packet (CMD 0x1E)
pub fn build_query_status(id: u8) -> Vec<u8> {
    build_packet(id, CMD_QUERY_STATUS, &[])
}

/// Build Batch Query packet for multiple servo IDs
pub fn build_batch_query(ids: &[u8]) -> Vec<u8> {
    build_packet(BROADCAST_ID, CMD_BATCH_QUERY_ANGLES, ids)
}

/// Exact expected response payload length (after servo ID) for an allowlisted read-only
/// `model_check` command, or `None` if `cmd_id` is not allowlisted.
pub const fn expected_model_check_response_len(cmd_id: u8) -> Option<usize> {
    match cmd_id {
        CMD_PING => Some(0),
        CMD_QUERY_SERVO_ANGLE => Some(2),
        CMD_QUERY_RAW_MAGNETIC => Some(2),
        CMD_QUERY_STATUS => Some(6),
        CMD_BATCH_QUERY_ANGLES => Some(2),
        _ => None,
    }
}

/// Encode a per-axis allowlisted read-only `model_check` request into caller-owned storage
/// without heap allocation, keeping `CMD_BATCH_QUERY_ANGLES (0x20)` wire-consistent with
/// [`build_batch_query`] (`BROADCAST_ID` header + single `[axis_id]` payload).
pub(crate) fn encode_model_check_request_slice<'a>(
    out: &'a mut [u8],
    axis_id: u8,
    cmd_id: u8,
    request_payload: &[u8],
) -> Option<&'a [u8]> {
    if cmd_id == CMD_BATCH_QUERY_ANGLES {
        if !request_payload.is_empty() || axis_id > MAX_SERVO_ID {
            return None;
        }
        encode_request_slice(out, BROADCAST_ID, CMD_BATCH_QUERY_ANGLES, &[axis_id])
    } else {
        encode_request_slice(out, axis_id, cmd_id, request_payload)
    }
}

/// Build a per-axis allowlisted read-only `model_check` request packet consistent with the
/// protocol builders (`build_batch_query(&[axis_id])` for `0x20`, unicast `axis_id` otherwise).
pub fn build_model_check_request(axis_id: u8, mc: &FashionStarModelCheckConfig) -> Vec<u8> {
    if mc.cmd_id == CMD_BATCH_QUERY_ANGLES {
        build_batch_query(&[axis_id])
    } else {
        build_packet(axis_id, mc.cmd_id, &mc.request_payload)
    }
}

/// Build Set Angle packet (angle in 0.1 degrees, interval in ms, power)
pub fn build_set_angle(id: u8, angle_tenth_deg: i16, interval_ms: u16, power: u16) -> Vec<u8> {
    build_packet(
        id, CMD_SET_SERVO_ANGLE, &angle_content(angle_tenth_deg, interval_ms, power),
    )
}

/// Parse a FashionStar packet from a byte stream, matching either request header [0x12, 0x4C] or response header [0x05, 0x1C]
/// Wire frame: `[Header0, Header1, Cmd, Length, Id, ...payload, Checksum]`
pub fn parse_packet(buf: &[u8]) -> Result<(FashionStarPacket, usize), FashionStarError> {
    let header_pos = match buf.windows(2).position(|w| w == FASHIONSTAR_REQUEST_HEADER || w == FASHIONSTAR_RESPONSE_HEADER) {
        Some(pos) => pos,
        None => {
            return Err(FashionStarError::IncompleteFrame {
                expected: 6,
                actual: buf.len(),
            });
        }
    };

    let slice = &buf[header_pos..];
    // Minimum frame: Header(2) + Cmd(1) + Length(1) + Id(1) + Checksum(1) = 6 bytes
    if slice.len() < 6 {
        return Err(FashionStarError::IncompleteFrame {
            expected: 6,
            actual: slice.len(),
        });
    }

    let header = [slice[0], slice[1]];
    let cmd_id = slice[2];
    let length = slice[3] as usize;
    if length < 1 {
        return Err(FashionStarError::ParameterError(format!(
            "Invalid FashionStar length field: {}",
            length
        )));
    }
    let total_len = 5 + length; // Header(2) + Cmd(1) + Length(1) + payload_and_id(length) + Checksum(1)

    if slice.len() < total_len {
        return Err(FashionStarError::IncompleteFrame {
            expected: total_len,
            actual: slice.len(),
        });
    }

    let id = slice[4];
    let payload = if length > 1 {
        slice[5..4 + length].to_vec()
    } else {
        Vec::new()
    };
    let expected_checksum = slice[4 + length];
    let calculated_checksum = calculate_checksum(header, cmd_id, length as u8, id, &payload);

    if calculated_checksum != expected_checksum {
        return Err(FashionStarError::ChecksumMismatch {
            expected: expected_checksum,
            calculated: calculated_checksum,
        });
    }

    let consumed = header_pos + total_len;
    Ok((
        FashionStarPacket {
            header,
            id,
            cmd_id,
            content: payload,
        },
        consumed,
    ))
}

// =========================================================================
// Physical Unit Conversions (Radians <-> Tenth-degrees / Magnetic Encoder)
// =========================================================================

/// Convert angle in 0.1 degrees (-1800..1800) to radians
pub fn tenth_deg_to_rad(tenth_deg: i16) -> f32 {
    (tenth_deg as f32) * 0.1 * (PI / 180.0)
}

/// Convert radians to angle in 0.1 degrees
pub fn rad_to_tenth_deg(rad: f32) -> i16 {
    (rad * (180.0 / PI) * 10.0).round() as i16
}

/// Convert raw 12-bit magnetic encoder reading (0..4095) to radians around zero offset
pub fn magnetic_to_rad(encoder: u16, zero_offset: u16) -> f32 {
    let diff = encoder as f32 - zero_offset as f32;
    diff * (2.0 * PI / STEPS_PER_REVOLUTION)
}

/// Convert radians to raw 12-bit magnetic encoder reading (clamped to 0..4095)
pub fn rad_to_magnetic(rad: f32, zero_offset: u16) -> u16 {
    let raw = (rad * STEPS_PER_REVOLUTION / (2.0 * PI) + zero_offset as f32).round();
    raw.clamp(0.0, 4095.0) as u16
}

/// Parsed status telemetry for a FashionStar servo
#[derive(Debug, Clone, PartialEq)]
pub struct FashionStarTelemetry {
    pub id: u8,
    pub angle_rad: f32,
    pub temperature_c: f32,
    pub voltage_v: f32,
    pub current_ma: f32,
    pub status: u8,
}

/// Decode status telemetry from CMD_QUERY_STATUS response content
/// Content: [volt_lo, volt_hi (mV), temp (C), curr_lo, curr_hi (mA), status]
///
/// Note (`doc_based_unqualified`): voltage mV scaling, temperature byte representation,
/// current mA sign/scaling, and raw `status` bit definitions must be measured on hardware.
pub fn decode_status_content(id: u8, content: &[u8]) -> Result<FashionStarTelemetry, FashionStarError> {
    if content.len() < 6 {
        return Err(FashionStarError::IncompleteFrame {
            expected: 6,
            actual: content.len(),
        });
    }

    let volt_mv = u16::from_le_bytes([content[0], content[1]]);
    let temp_c = content[2] as f32;
    let curr_ma = i16::from_le_bytes([content[3], content[4]]) as f32;
    let status = content[5];

    Ok(FashionStarTelemetry {
        id,
        angle_rad: 0.0,
        temperature_c: temp_c,
        voltage_v: volt_mv as f32 / 1000.0,
        current_ma: curr_ma,
        status,
    })
}

/// Decode angle payload (little-endian `i16` in 0.1 degree units) from an exact 2-byte
/// `CMD_QUERY_SERVO_ANGLE` response payload.
pub fn decode_angle_content(content: &[u8]) -> Result<i16, FashionStarError> {
    if content.len() != 2 {
        return Err(FashionStarError::ParameterError(format!(
            "CMD_QUERY_SERVO_ANGLE payload must be 2 bytes, got {}",
            content.len()
        )));
    }
    Ok(i16::from_le_bytes([content[0], content[1]]))
}

/// Per-axis `CMD_SET_SERVO_ANGLE (0x08)` output parameters (no hardcoded `20` / `1000`).
///
/// Sourced from profile `control_mode[i].limits` (`interval_ms`, `power_limit`).
/// ACK semantics and `power_limit = 0` behavior are unverified — measure on hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FashionStarAngleParams {
    /// Move duration interval in milliseconds (`>= 1`; measure on hardware).
    pub interval_ms: u16,
    /// Servo drive power limit (`>= 1`; `0` semantics unverified — measure on hardware).
    pub power_limit: u16,
}

impl Default for FashionStarAngleParams {
    fn default() -> Self {
        Self {
            interval_ms: DEFAULT_ANGLE_INTERVAL_MS,
            power_limit: DEFAULT_ANGLE_POWER_LIMIT,
        }
    }
}

impl FashionStarAngleParams {
    pub fn validate(&self, axis: usize) -> Result<(), FashionStarConfigError> {
        if self.interval_ms == 0 {
            return Err(FashionStarConfigError::InvalidOutputParams {
                axis,
                detail: "interval_ms must be >= 1 (measure on hardware)".into(),
            });
        }
        if self.power_limit == 0 {
            return Err(FashionStarConfigError::InvalidOutputParams {
                axis,
                detail: "power_limit must be >= 1 (power=0 semantics unverified; measure on hardware)"
                    .into(),
            });
        }
        Ok(())
    }
}

/// Profile-configurable bitmasks for decoding the `CMD_QUERY_STATUS (0x1E)` status byte
/// (`doc_based_unqualified`).
///
/// Vendor docs do not provide a hardware-verified bit map across all FashionStar firmware
/// revisions. Every mask defaults to `0` (unverified — measure on hardware) so unverified
/// raw status bits never fabricate faults or torque confirmation.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FashionStarStatusBitsConfig {
    /// Generic fault bitmask in raw status byte (`0` = unverified; measure on hardware).
    #[serde(default)]
    pub fault_mask: u8,
    /// Over-voltage fault bitmask (`0` = unverified; measure on hardware).
    #[serde(default)]
    pub overvoltage_mask: u8,
    /// Under-voltage fault bitmask (`0` = unverified; measure on hardware).
    #[serde(default)]
    pub undervoltage_mask: u8,
    /// Over-temperature fault bitmask (`0` = unverified; measure on hardware).
    #[serde(default)]
    pub overtemp_mask: u8,
    /// Over-current / overload fault bitmask (`0` = unverified; measure on hardware).
    #[serde(default)]
    pub overcurrent_mask: u8,
    /// Stall / blocked-rotor fault bitmask (`0` = unverified; measure on hardware).
    #[serde(default)]
    pub stall_mask: u8,
    /// Advisory power-reset / brownout indicator bitmask (`0` = unverified; measure on hardware).
    #[serde(default)]
    pub power_reset_mask: u8,
    /// Advisory minimum operating bus voltage (V) below which brownout/power-reset is flagged
    /// (`None` = unverified; measure supply rating on hardware).
    #[serde(default)]
    pub brownout_voltage_v: Option<f32>,
    /// Optional operator reminder noting what must be verified on hardware.
    #[serde(default)]
    pub measure_note: Option<String>,
}

impl FashionStarStatusBitsConfig {
    /// Combined mask of all configured fault bits (`0` when unverified).
    #[inline]
    pub const fn effective_fault_mask(&self) -> u8 {
        self.fault_mask
            | self.overvoltage_mask
            | self.undervoltage_mask
            | self.overtemp_mask
            | self.overcurrent_mask
            | self.stall_mask
    }

    pub fn validate(&self) -> Result<(), FashionStarConfigError> {
        if let Some(v) = self.brownout_voltage_v {
            if !v.is_finite() || v <= 0.0 {
                return Err(FashionStarConfigError::InvalidStatusConfig(
                    "brownout_voltage_v must be positive finite (measure on hardware)".into(),
                ));
            }
        }
        Ok(())
    }
}

/// Decoded fault/reset flags extracted from a `CMD_QUERY_STATUS (0x1E)` status byte using
/// [`FashionStarStatusBitsConfig`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FashionStarStatusFlags {
    pub raw: u8,
    pub active_fault_bits: u8,
    pub overvoltage: bool,
    pub undervoltage: bool,
    pub overtemp: bool,
    pub overcurrent: bool,
    pub stall: bool,
    pub power_reset: bool,
    pub bits_verified: bool,
}

impl FashionStarStatusFlags {
    /// Zero-allocation static fault label for the RT control thread.
    /// Returns `None` when status bits are unverified or no configured fault bit is set.
    #[inline]
    pub const fn fault_label(&self) -> Option<&'static str> {
        if !self.bits_verified || self.active_fault_bits == 0 {
            return None;
        }
        if self.overvoltage {
            Some("FashionStar Overvoltage")
        } else if self.undervoltage {
            Some("FashionStar Undervoltage")
        } else if self.overtemp {
            Some("FashionStar Overtemperature")
        } else if self.overcurrent {
            Some("FashionStar Overcurrent")
        } else if self.stall {
            Some("FashionStar Stall")
        } else {
            Some("FashionStar Status Fault")
        }
    }
}

/// Decode a raw `CMD_QUERY_STATUS (0x1E)` status byte against profile-configured bitmasks.
#[inline]
pub const fn decode_status_flags(
    raw: u8,
    cfg: &FashionStarStatusBitsConfig,
) -> FashionStarStatusFlags {
    let fault_mask = cfg.effective_fault_mask();
    FashionStarStatusFlags {
        raw,
        active_fault_bits: raw & fault_mask,
        overvoltage: (raw & cfg.overvoltage_mask) != 0,
        undervoltage: (raw & cfg.undervoltage_mask) != 0,
        overtemp: (raw & cfg.overtemp_mask) != 0,
        overcurrent: (raw & cfg.overcurrent_mask) != 0,
        stall: (raw & cfg.stall_mask) != 0,
        power_reset: (raw & cfg.power_reset_mask) != 0,
        bits_verified: fault_mask != 0,
    }
}

/// Age-stamped status telemetry sample accepted from a causally matched `CMD_QUERY_STATUS (0x1E)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FashionStarStatusSample {
    pub id: u8,
    pub temperature_c: f32,
    pub voltage_v: f32,
    pub current_ma: f32,
    pub raw_status: u8,
    pub active_fault_bits: u8,
    pub status_bits_verified: bool,
    pub received_at: Instant,
    pub seq: u64,
}

/// Age-aware public telemetry snapshot for one FashionStar axis.
///
/// When `fresh` is `false` (no sample yet or sample age exceeded `telemetry_max_age`),
/// `temperature_c`, `voltage_v`, `current_ma`, and `raw_status` are published as `None`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FashionStarAxisTelemetry {
    pub servo_id: u8,
    pub temperature_c: Option<f32>,
    pub voltage_v: Option<f32>,
    pub current_ma: Option<f32>,
    pub raw_status: Option<u8>,
    pub active_fault_bits: u8,
    pub status_bits_verified: bool,
    pub age: Option<Duration>,
    pub fresh: bool,
    pub seq: u64,
}

impl FashionStarAxisTelemetry {
    pub const fn empty(servo_id: u8) -> Self {
        Self {
            servo_id,
            temperature_c: None,
            voltage_v: None,
            current_ma: None,
            raw_status: None,
            active_fault_bits: 0,
            status_bits_verified: false,
            age: None,
            fresh: false,
            seq: 0,
        }
    }
}

const fn default_status_max_age() -> Duration {
    DEFAULT_STATUS_MAX_AGE
}

/// Bounded status polling cadence, telemetry expiry age, and status-bit configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FashionStarStatusPollConfig {
    /// Minimum per-axis period between automatic bounded `CMD_QUERY_STATUS (0x1E)` polls inside
    /// `service_post_output`. `None` disables automatic status polling while keeping explicit
    /// bounded poll methods and `startup_probe` decoding active (measure bus budget on hardware).
    #[serde(default)]
    pub poll_interval: Option<Duration>,
    /// Maximum age after which temperature/voltage/current telemetry expires and publishes as `None`
    /// (measure thermal/power monitoring budget on hardware).
    #[serde(default = "default_status_max_age")]
    pub telemetry_max_age: Duration,
    /// Bitmasks for interpreting the `CMD_QUERY_STATUS` status byte (measure on hardware).
    #[serde(default)]
    pub status_bits: FashionStarStatusBitsConfig,
    /// Optional operator reminder noting what must be verified on hardware.
    #[serde(default)]
    pub measure_note: Option<String>,
}

impl Default for FashionStarStatusPollConfig {
    fn default() -> Self {
        Self {
            poll_interval: None,
            telemetry_max_age: DEFAULT_STATUS_MAX_AGE,
            status_bits: FashionStarStatusBitsConfig::default(),
            measure_note: None,
        }
    }
}

impl FashionStarStatusPollConfig {
    pub fn validate(&self) -> Result<(), FashionStarConfigError> {
        if self.telemetry_max_age.is_zero() {
            return Err(FashionStarConfigError::InvalidStatusConfig(
                "telemetry_max_age must be > 0".into(),
            ));
        }
        if let Some(interval) = self.poll_interval {
            if interval.is_zero() {
                return Err(FashionStarConfigError::InvalidStatusConfig(
                    "poll_interval must be > 0 when enabled".into(),
                ));
            }
        }
        self.status_bits.validate()
    }
}

/// Profile-configurable read-only model/identity check for bounded Ping discovery
/// (`doc_based_unqualified`).
///
/// FashionStar servo series do not share one hardware-verified model-ID command/register across
/// all firmware revisions. Populate `cmd_id`, `request_payload`, and `expected_response_content`
/// after capturing a bench response (`measure on hardware`). Write/motion/reset commands are
/// rejected fail-closed so discovery stays strictly read-only.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FashionStarModelCheckConfig {
    /// Read-only command ID for model/version query (measure on hardware).
    pub cmd_id: u8,
    /// Request payload bytes after the servo ID (measure on hardware).
    #[serde(default)]
    pub request_payload: Vec<u8>,
    /// Exact expected response payload bytes after the servo ID (measure on hardware).
    pub expected_response_content: Vec<u8>,
    /// Optional operator reminder noting what must be verified on hardware.
    #[serde(default)]
    pub measure_note: Option<String>,
}

/// Zero-allocation protocol-level validation for `fashionstar.model_check`.
///
/// Permits only the documented read-only queries in [`MODEL_CHECK_ALLOWED_READ_ONLY_CMDS`]
/// with command-specific request/response payload length and shape constraints.
pub fn validate_model_check_parts(
    cmd_id: u8,
    request_payload: &[u8],
    expected_response_content: &[u8],
) -> Result<(), &'static str> {
    if request_payload.len() > MAX_MODEL_CHECK_PAYLOAD {
        return Err("model_check.request_payload exceeds maximum length (64 bytes)");
    }
    if expected_response_content.len() > MAX_MODEL_CHECK_RESPONSE {
        return Err("model_check.expected_response_content exceeds maximum length (254 bytes)");
    }
    match cmd_id {
        CMD_PING => {
            if !request_payload.is_empty() {
                return Err("model_check.request_payload must be empty for CMD_PING (0x01)");
            }
            if !expected_response_content.is_empty() {
                return Err("model_check.expected_response_content must be empty for CMD_PING (0x01)");
            }
        }
        CMD_QUERY_SERVO_ANGLE => {
            if !request_payload.is_empty() {
                return Err("model_check.request_payload must be empty for CMD_QUERY_SERVO_ANGLE (0x0A)");
            }
            if expected_response_content.len() != 2 {
                return Err("model_check.expected_response_content must be 2 bytes for CMD_QUERY_SERVO_ANGLE (0x0A)");
            }
        }
        CMD_QUERY_RAW_MAGNETIC => {
            if !request_payload.is_empty() {
                return Err("model_check.request_payload must be empty for CMD_QUERY_RAW_MAGNETIC (0x0C)");
            }
            if expected_response_content.len() != 2 {
                return Err("model_check.expected_response_content must be 2 bytes for CMD_QUERY_RAW_MAGNETIC (0x0C)");
            }
        }
        CMD_QUERY_STATUS => {
            if !request_payload.is_empty() {
                return Err("model_check.request_payload must be empty for CMD_QUERY_STATUS (0x1E)");
            }
            if expected_response_content.len() != 6 {
                return Err("model_check.expected_response_content must be 6 bytes for CMD_QUERY_STATUS (0x1E)");
            }
        }
        CMD_BATCH_QUERY_ANGLES => {
            if !request_payload.is_empty() {
                return Err("model_check.request_payload must be empty for CMD_BATCH_QUERY_ANGLES (0x20); per-axis scan encodes build_batch_query(&[axis_id])");
            }
            if expected_response_content.len() != 2 {
                return Err("model_check.expected_response_content must be 2 bytes (single-axis angle response) for CMD_BATCH_QUERY_ANGLES (0x20)");
            }
        }
        _ => {
            return Err("model_check.cmd_id is not in the documented read-only allowlist (0x01, 0x0A, 0x0C, 0x1E, 0x20)");
        }
    }
    Ok(())
}

impl FashionStarModelCheckConfig {
    pub fn validate(&self) -> Result<(), FashionStarConfigError> {
        validate_model_check_parts(
            self.cmd_id,
            &self.request_payload,
            &self.expected_response_content,
        )
        .map_err(|detail| {
            FashionStarConfigError::InvalidModelCheck(format!(
                "{detail} (cmd_id=0x{:02X}, request_payload_len={}, expected_response_content_len={})",
                self.cmd_id,
                self.request_payload.len(),
                self.expected_response_content.len(),
            ))
        })
    }
}

const fn default_zero_offset() -> u16 {
    DEFAULT_ZERO_OFFSET
}

/// Per-axis profile configuration for a FashionStar bus servo.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FashionStarJointConfig {
    /// Unique unicast servo ID (`0..=253`; never broadcast `0xFE` or reserved `0xFF`).
    pub servo_id: u8,
    /// Move duration interval in ms for `CMD_SET_SERVO_ANGLE` (from profile `control_mode`).
    pub interval_ms: u16,
    /// Drive power parameter for `CMD_SET_SERVO_ANGLE` (from profile `control_mode`).
    pub power_limit: u16,
    /// 12-bit magnetic encoder zero offset (`0..=4095`; measure on hardware).
    #[serde(default = "default_zero_offset")]
    pub zero_offset: u16,
    /// Optional operator reminder noting what must be verified on hardware.
    #[serde(default)]
    pub measure_note: Option<String>,
}

/// Profile configuration for a [`crate::driver::FashionStarArmDriver`] instance.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FashionStarDriverConfig {
    /// Serial port path (e.g. `"/dev/ttyUSB0"`; measure/verify on hardware).
    pub port: String,
    /// Serial baud rate in bits/s (e.g. `115200`; measure/verify on hardware).
    pub baud_rate: u32,
    /// Per-axis servo IDs and angle command output parameters (1..=MAX_DOF).
    pub joints: Vec<FashionStarJointConfig>,
    /// Half-duplex bounded serial timing profile (`doc_based_unqualified`; measure on hardware).
    #[serde(default)]
    pub half_duplex: HalfDuplexProfile,
    /// Status polling cadence, telemetry expiry age, and status-bit masks.
    #[serde(default)]
    pub status_poll: FashionStarStatusPollConfig,
    /// Optional read-only model/identity check during discovery (`measure on hardware`).
    #[serde(default)]
    pub model_check: Option<FashionStarModelCheckConfig>,
}

/// Validated per-axis configuration produced by [`FashionStarDriverConfig::validate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ValidatedFashionStarJoint {
    pub servo_id: u8,
    pub angle_params: FashionStarAngleParams,
    pub zero_offset: u16,
}

/// Validated driver configuration produced by [`FashionStarDriverConfig::validate`].
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedFashionStarConfig {
    pub port: String,
    pub baud_rate: u32,
    pub joints: Vec<ValidatedFashionStarJoint>,
    pub half_duplex: HalfDuplexProfile,
    pub status_poll: FashionStarStatusPollConfig,
    pub model_check: Option<FashionStarModelCheckConfig>,
}

#[derive(Debug, Error, PartialEq, Eq)]
pub enum FashionStarConfigError {
    #[error("FashionStar serial port must be non-empty (measure/verify on hardware)")]
    EmptyPort,

    #[error("FashionStar serial baud_rate must be > 0 (measure/verify on hardware)")]
    InvalidBaudRate,

    #[error("FashionStar transport mismatch: configured port='{expected_port}' baud={expected_baud}, transport port='{actual_port}' baud={actual_baud}")]
    TransportMismatch {
        expected_port: String,
        expected_baud: u32,
        actual_port: String,
        actual_baud: u32,
    },

    #[error("FashionStar configuration requires 1..={max} joints, got {actual}")]
    InvalidJointCount { max: usize, actual: usize },

    #[error("FashionStar joint {axis} servo_id 0x{servo_id:02X} is outside valid unicast range 0x00..=0xFD")]
    InvalidServoId { axis: usize, servo_id: u8 },

    #[error("FashionStar duplicate servo_id 0x{servo_id:02X} on joints {first_axis} and {second_axis}")]
    DuplicateServoId {
        servo_id: u8,
        first_axis: usize,
        second_axis: usize,
    },

    #[error("FashionStar joint {axis} zero_offset {zero_offset} exceeds 12-bit max {MAX_12BIT_STEP}")]
    InvalidZeroOffset { axis: usize, zero_offset: u16 },

    #[error("FashionStar joint {axis} invalid output params: {detail}")]
    InvalidOutputParams { axis: usize, detail: String },

    #[error("FashionStar profile mismatch: {0}")]
    ProfileError(String),

    #[error("FashionStar invalid status poll config: {0}")]
    InvalidStatusConfig(String),

    #[error("FashionStar invalid model check config: {0}")]
    InvalidModelCheck(String),
}

impl FashionStarDriverConfig {
    /// Validate port, baud rate, unique unicast servo IDs, per-axis interval/power limits,
    /// status-poll settings, and optional read-only model check.
    pub fn validate(&self) -> Result<ValidatedFashionStarConfig, FashionStarConfigError> {
        let port = self.port.trim();
        if port.is_empty() {
            return Err(FashionStarConfigError::EmptyPort);
        }
        if self.baud_rate == 0 {
            return Err(FashionStarConfigError::InvalidBaudRate);
        }
        if self.joints.is_empty() || self.joints.len() > MAX_DOF {
            return Err(FashionStarConfigError::InvalidJointCount {
                max: MAX_DOF,
                actual: self.joints.len(),
            });
        }
        self.status_poll.validate()?;
        if let Some(mc) = &self.model_check {
            mc.validate()?;
        }

        let mut seen = [Option::<usize>::None; 256];
        let mut joints = Vec::with_capacity(self.joints.len());
        for (axis, joint) in self.joints.iter().enumerate() {
            if joint.servo_id > MAX_SERVO_ID {
                return Err(FashionStarConfigError::InvalidServoId {
                    axis,
                    servo_id: joint.servo_id,
                });
            }
            if let Some(first_axis) = seen[usize::from(joint.servo_id)] {
                return Err(FashionStarConfigError::DuplicateServoId {
                    servo_id: joint.servo_id,
                    first_axis,
                    second_axis: axis,
                });
            }
            seen[usize::from(joint.servo_id)] = Some(axis);

            if joint.zero_offset > MAX_12BIT_STEP {
                return Err(FashionStarConfigError::InvalidZeroOffset {
                    axis,
                    zero_offset: joint.zero_offset,
                });
            }
            let angle_params = FashionStarAngleParams {
                interval_ms: joint.interval_ms,
                power_limit: joint.power_limit,
            };
            angle_params.validate(axis)?;
            joints.push(ValidatedFashionStarJoint {
                servo_id: joint.servo_id,
                angle_params,
                zero_offset: joint.zero_offset,
            });
        }

        Ok(ValidatedFashionStarConfig {
            port: port.to_string(),
            baud_rate: self.baud_rate,
            joints,
            half_duplex: self.half_duplex.clone(),
            status_poll: self.status_poll.clone(),
            model_check: self.model_check.clone(),
        })
    }

    /// Build a validated driver configuration from a loaded [`ArmConfig`] (such as
    /// `profiles/star_arm102.json`), explicit serial `port`/`baud_rate`, and configured `servo_ids`.
    ///
    /// Fails closed if `control_mode` is absent, does not match `profile.dof`, declares a
    /// non-`Position` mode, or omits explicit `interval_ms` / `power_limit` (no fixed output
    /// parameter fallback).
    pub fn from_arm_profile(
        profile: &ArmConfig,
        port: impl Into<String>,
        baud_rate: u32,
        servo_ids: Vec<u8>,
    ) -> Result<Self, FashionStarConfigError> {
        if profile.dof != servo_ids.len() {
            return Err(FashionStarConfigError::ProfileError(format!(
                "profile dof ({}) does not match configured servo_ids count ({})",
                profile.dof,
                servo_ids.len()
            )));
        }
        let Some(control_modes) = profile.control_mode.as_ref() else {
            return Err(FashionStarConfigError::ProfileError(
                "profile is missing control_mode entries with interval_ms and power_limit".into(),
            ));
        };
        if control_modes.len() != profile.dof {
            return Err(FashionStarConfigError::ProfileError(format!(
                "profile control_mode length ({}) does not match dof ({})",
                control_modes.len(),
                profile.dof
            )));
        }

        let mut joints = Vec::with_capacity(profile.dof);
        for (axis, (&servo_id, entry)) in servo_ids.iter().zip(control_modes.iter()).enumerate() {
            let Some(cfg) = entry.as_ref() else {
                return Err(FashionStarConfigError::ProfileError(format!(
                    "joint {axis} control_mode is null; explicit Position limits (interval_ms, power_limit) are required"
                )));
            };
            if cfg.mode != ControlMode::Position {
                return Err(FashionStarConfigError::ProfileError(format!(
                    "joint {axis} control_mode '{}' is unsupported for FashionStar (supported: position)",
                    cfg.mode
                )));
            }
            let Some(ModeLimits::Position(pos_limits)) = cfg.limits.as_ref() else {
                return Err(FashionStarConfigError::ProfileError(format!(
                    "joint {axis} is missing position limits (interval_ms, power_limit)"
                )));
            };
            let interval_ms = pos_limits.interval_ms.ok_or_else(|| {
                FashionStarConfigError::ProfileError(format!(
                    "joint {axis} is missing position.limits.interval_ms (measure on hardware)"
                ))
            })?;
            let power_limit = pos_limits.power_limit.ok_or_else(|| {
                FashionStarConfigError::ProfileError(format!(
                    "joint {axis} is missing position.limits.power_limit (measure on hardware)"
                ))
            })?;
            joints.push(FashionStarJointConfig {
                servo_id,
                interval_ms,
                power_limit,
                zero_offset: DEFAULT_ZERO_OFFSET,
                measure_note: Some("measure on hardware".into()),
            });
        }

        let config = Self {
            port: port.into(),
            baud_rate,
            joints,
            half_duplex: HalfDuplexProfile::fashionstar_unqualified(),
            status_poll: FashionStarStatusPollConfig::default(),
            model_check: profile
                .fashionstar
                .as_ref()
                .and_then(|fs| fs.model_check.clone()),
        };
        let _ = config.validate()?;
        Ok(config)
    }
}

/// Bounds and targets for a read-only FashionStar Ping discovery + optional model check.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FashionStarDiscoveryOptions {
    /// Candidate unicast servo IDs to probe (`0..=253`, unique, non-empty).
    pub candidate_ids: Vec<u8>,
    /// Total deadline budget for the entire scan.
    pub total_timeout: Duration,
    /// Per-query timeout for Ping and (if configured) model-check queries.
    pub per_id_timeout: Duration,
    /// Hard upper bound on RX frames parsed across the entire scan.
    pub max_rx_packets: u16,
    /// Optional model-check override (`None` falls back to driver's configured `model_check`).
    pub model_check: Option<FashionStarModelCheckConfig>,
}

impl FashionStarDiscoveryOptions {
    /// Default bounded scan over the provided servo IDs (250 ms total, 20 ms per ID, 64 RX max).
    pub fn for_ids(candidate_ids: Vec<u8>) -> Self {
        Self {
            candidate_ids,
            total_timeout: Duration::from_millis(250),
            per_id_timeout: Duration::from_millis(20),
            max_rx_packets: 64,
            model_check: None,
        }
    }

    /// Bounded scan over an inclusive unicast ID range (`start_id..=end_id_inclusive`).
    pub fn for_id_range(
        start_id: u8,
        end_id_inclusive: u8,
    ) -> Result<Self, FashionStarConfigError> {
        if start_id > end_id_inclusive || end_id_inclusive > MAX_SERVO_ID {
            return Err(FashionStarConfigError::InvalidServoId {
                axis: 0,
                servo_id: end_id_inclusive,
            });
        }
        Ok(Self::for_ids((start_id..=end_id_inclusive).collect()))
    }
}

/// Result of the optional read-only model/identity check during FashionStar discovery.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ModelCheckOutcome {
    /// Servo responded with exact expected model/identity payload.
    Matched { observed: Vec<u8> },
    /// Servo responded with a different model/identity payload than configured (fail-closed mismatch).
    Mismatch {
        expected: Vec<u8>,
        observed: Vec<u8>,
    },
    /// Model/identity query timed out without a valid reply.
    NoReply,
    /// Profile did not configure a model-check command/expected payload (`measure on hardware`).
    UnconfiguredMeasureOnHardware,
    /// Skipped because the servo did not answer `CMD_PING`.
    SkippedNoPing,
}

/// Discovery record for one probed FashionStar servo ID.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FashionStarDiscoveredServo {
    pub id: u8,
    pub configured_axis: Option<usize>,
    pub ping_responded: bool,
    pub model_check: ModelCheckOutcome,
    pub ping_rtt_us: Option<u64>,
}

/// Summary report returned by bounded read-only FashionStar Ping discovery.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FashionStarDiscoveryReport {
    pub qualification: &'static str,
    pub probed_ids: Vec<u8>,
    pub servos: Vec<FashionStarDiscoveredServo>,
    pub configured_all_present: bool,
    pub missing_configured_ids: Vec<u8>,
    pub unexpected_responding_ids: Vec<u8>,
    pub model_mismatches: Vec<u8>,
    pub complete: bool,
    pub tx_sent: u16,
    pub rx_packets: u16,
    pub stale_or_corrupt_discarded: u16,
}

/// Zero-allocation diagnostic counters tracked by [`crate::driver::FashionStarArmDriver`].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FashionStarDiagnostics {
    pub angle_replies_accepted: u64,
    pub status_replies_accepted: u64,
    pub stale_or_unexpected_replies: u64,
    pub checksum_errors: u64,
    pub framing_noise_bytes: u64,
    pub query_timeouts: u64,
    pub partial_writes: u64,
    pub fences_completed: u64,
    pub fences_deferred: u64,
    pub power_resets_detected: u64,
}
