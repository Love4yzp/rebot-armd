//! Shared contract types for live Damiao motor-settings detection and recovery
//! (`ArmObservation.motor_settings` and Restore-terminal retirement watermarks).
//! All observation types here are fixed-size and `Copy` (zero heap allocation on RT).

use serde::{Deserialize, Deserializer, Serialize, Serializer};

/// Maximum per-axis rows in [`MotorSettingsObservation`] (J1–J6 TIMEOUT + J7 CTRL_MODE).
pub const MOTOR_SETTINGS_MAX_ROWS: usize = 7;

/// Ordinary proactive idle scan sweep period (5 s).
pub const MOTOR_SETTINGS_SWEEP_PERIOD_MS: u64 = 5_000;

/// Per-sweep completion deadline cap (1 s).
pub const MOTOR_SETTINGS_SWEEP_DEADLINE_MS: u64 = 1_000;

/// Freshness ageing threshold for a matching row (`11_000 ms` = two 5 s sweeps + 1 s deadline).
///
/// Each 5 s sweep makes at most one attempt per row with no catch-up. Ageing at 6 s would
/// flap `ok -> unknown -> ok` on a single missed reply and publish the row array in between;
/// 11 s absorbs one dropped reply while still expiring stale matches after two missed sweeps.
/// Age alone never clears a confirmed `mismatch` row.
pub const MOTOR_SETTINGS_MATCH_AGE_MS: u64 =
    2 * MOTOR_SETTINGS_SWEEP_PERIOD_MS + MOTOR_SETTINGS_SWEEP_DEADLINE_MS;

/// Wire key for [`MotorSettingsRestoreWatermark`] on WS `/api/v1/calibration/mit_timeout`
/// commissioning terminals (success replies and partial-failure `CalibError.extra` payloads).
pub const MOTOR_SETTINGS_RESTORE_WATERMARK_KEY: &str = "restore_watermark";

#[inline]
pub const fn is_match_row_fresh(age_ms: u64) -> bool { age_ms <= MOTOR_SETTINGS_MATCH_AGE_MS }

/// Overall derived motor-settings state on a supported observation.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorSettingsState {
    Ok,
    ReadyToEnable,
    #[default]
    Unknown,
    Mismatch,
}

impl MotorSettingsState {
    /// Compact healthy states (`ok`, `ready_to_enable`) omit `rows` and incident details.
    #[inline]
    pub const fn publishes_rows(self) -> bool { matches!(self, Self::Unknown | Self::Mismatch) }
}

/// First-applicable advisory gate priority for the cockpit Restore action.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorSettingsRestoreGate {
    #[default]
    Unsupported,
    Stopped,
    Busy,
    FeedbackStale,
    /// A joint is near folded rest but its velocity is above the rest limit: wait and retry.
    Settling,
    OffRest,
    TorqueOn,
    Ready,
}

/// Hardware torque evidence projected alongside the advisory gate.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorSettingsTorqueEvidence {
    Off,
    On,
    #[default]
    Unknown,
}

/// Advisory rest-pose evidence projected from latest current-epoch arm positions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorSettingsRestEvidence {
    InEnvelope,
    OffRest,
    #[default]
    Unknown,
}

/// Qualified Damiao register identifier tracked by live motor-settings recovery.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum MotorSettingsRegister {
    #[default]
    #[serde(rename = "TIMEOUT")]
    Timeout,
    #[serde(rename = "CTRL_MODE")]
    CtrlMode,
}

/// Per-axis evidence status for a TIMEOUT (J1–J6) or CTRL_MODE (J7) row.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorSettingsRowStatus {
    Match,
    Suspect,
    Mismatch,
    PendingEnable,
    #[default]
    Unknown,
}

/// One per-axis register evidence row (1-based `joint`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotorSettingsRow {
    pub joint: u8,
    pub register: MotorSettingsRegister,
    pub expected: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub observed: Option<u32>,
    pub status: MotorSettingsRowStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sampled_at_ms: Option<u64>,
}

impl MotorSettingsRow {
    const EMPTY: Self = Self {
        joint: 0,
        register: MotorSettingsRegister::Timeout,
        expected: 0,
        observed: None,
        status: MotorSettingsRowStatus::Unknown,
        sampled_at_ms: None,
    };
}

/// Fixed-capacity (`<= 7`), `Copy` row buffer sorted ascending by `(joint, register)`.
#[derive(Debug, Clone, Copy, Eq)]
pub struct MotorSettingsRows {
    buf: [MotorSettingsRow; MOTOR_SETTINGS_MAX_ROWS],
    len: u8,
}

impl Default for MotorSettingsRows {
    fn default() -> Self { Self::new() }
}

impl PartialEq for MotorSettingsRows {
    fn eq(&self, other: &Self) -> bool { self.as_slice() == other.as_slice() }
}

impl MotorSettingsRows {
    #[inline]
    pub const fn new() -> Self { Self { buf: [MotorSettingsRow::EMPTY; MOTOR_SETTINGS_MAX_ROWS], len: 0 } }
    #[inline]
    pub const fn len(&self) -> usize { self.len as usize }
    #[inline]
    pub const fn is_empty(&self) -> bool { self.len == 0 }
    #[inline]
    pub fn as_slice(&self) -> &[MotorSettingsRow] { &self.buf[..self.len()] }

    /// Inserts or replaces a row, keeping ascending `(joint, register)` order.
    pub fn upsert(&mut self, row: MotorSettingsRow) -> bool {
        let key = (row.joint, row.register);
        let len = self.len();
        for i in 0..len {
            let cur = (self.buf[i].joint, self.buf[i].register);
            if cur == key {
                self.buf[i] = row;
                return true;
            }
            if key < cur {
                if len >= MOTOR_SETTINGS_MAX_ROWS { return false; }
                for j in (i..len).rev() { self.buf[j + 1] = self.buf[j]; }
                self.buf[i] = row;
                self.len += 1;
                return true;
            }
        }
        if len >= MOTOR_SETTINGS_MAX_ROWS { return false; }
        self.buf[len] = row;
        self.len += 1;
        true
    }

    pub fn try_from_iter<I: IntoIterator<Item = MotorSettingsRow>>(iter: I) -> Result<Self, usize> {
        let mut out = Self::new();
        for (idx, row) in iter.into_iter().enumerate() {
            if !out.upsert(row) { return Err(idx + 1); }
        }
        Ok(out)
    }
}

impl Serialize for MotorSettingsRows {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> { self.as_slice().serialize(s) }
}

impl<'de> Deserialize<'de> for MotorSettingsRows {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let raw = Vec::<MotorSettingsRow>::deserialize(d)?;
        if raw.len() > MOTOR_SETTINGS_MAX_ROWS {
            return Err(serde::de::Error::custom(format!(
                "motor_settings.rows exceeds maximum of {MOTOR_SETTINGS_MAX_ROWS} entries (got {})", raw.len()
            )));
        }
        Self::try_from_iter(raw).map_err(|n| serde::de::Error::custom(format!(
            "motor_settings.rows exceeds maximum of {MOTOR_SETTINGS_MAX_ROWS} entries (got {n})"
        )))
    }
}

/// Compact homogeneous TIMEOUT restore target descriptor for J1–J6.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotorSettingsRestoreTarget {
    pub joints: [u8; 6],
    pub timeout_counts: u32,
}

/// Server-projected per-joint folded-rest placement mask (bits 0..6 for J1..J6).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotorSettingsRestPlacement {
    pub in_range_mask: u8,
    /// Joints with fresh position feedback for placement guidance.
    pub feedback_valid_mask: u8,
    pub combined_in_envelope: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub failing_check: Option<MotorSettingsRestFailure>,
}

/// First failed rest check, with a one-based joint number where applicable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "check", rename_all = "snake_case")]
pub enum MotorSettingsRestFailure {
    Position { joint: u8 },
    TotalDeviation,
    Velocity { joint: u8 },
    SupportTorque { joint: u8 },
    SupportLoad { joint: u8 },
    FeedbackUnavailable,
}

/// Monotonic ordering and freshness watermark on [`MotorSettingsObservation`].
/// Shares the service-monotonic uptime base and `driver_generation` with [`MotorSettingsRestoreWatermark`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotorSettingsWatermark {
    pub driver_generation: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sweep_start_uptime_ms: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub oldest_sample_uptime_ms: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_sample_uptime_ms: Option<u64>,
    /// Newest mismatch witness, independent of subsequent partial matches.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_mismatch_uptime_ms: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first_seen_uptime_ms: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clock_synchronised: Option<bool>,
}

/// Retirement watermark for WS `/api/v1/calibration/mit_timeout` commissioning terminals,
/// serialized under [`MOTOR_SETTINGS_RESTORE_WATERMARK_KEY`] (`"restore_watermark"`) on both
/// success replies and partial-failure `CalibError.extra` payloads (wired in milestone 2b).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotorSettingsRestoreWatermark {
    pub retired_uptime_ms: u64,
    pub epoch_id: u64,
    pub driver_generation: u64,
}

impl MotorSettingsRestoreWatermark {
    #[inline]
    pub const fn matches_scope(&self, obs_epoch_id: u64, obs_driver_generation: u64) -> bool {
        self.epoch_id == obs_epoch_id && self.driver_generation == obs_driver_generation
    }

    /// True iff a scan sweep started strictly after transaction retirement in the same fence.
    #[inline]
    pub fn is_superseded_by_sweep(&self, obs_epoch_id: u64, obs_wm: &MotorSettingsWatermark) -> bool {
        self.matches_scope(obs_epoch_id, obs_wm.driver_generation)
            && obs_wm.sweep_start_uptime_ms.is_some_and(|start| start > self.retired_uptime_ms)
    }
}

/// Optional `ArmObservation.motor_settings` contract payload (fixed-size and `Copy` on RT).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MotorSettingsObservation {
    pub state: MotorSettingsState,
    /// Startup reconciliation stopped early. Only observed register values determine `state`.
    pub startup_restore_interrupted: bool,
    pub restore_gate: MotorSettingsRestoreGate,
    pub torque_evidence: MotorSettingsTorqueEvidence,
    pub rest_evidence: MotorSettingsRestEvidence,
    pub last_sample_at_ms: Option<u64>,
    /// Age of the oldest fresh joint feedback behind the torque/rest evidence when published
    /// (ms, saturating; anything above 250 ms is stale).
    pub sample_age_ms: Option<u16>,
    pub restore_target: Option<MotorSettingsRestoreTarget>,
    pub rest_placement: Option<MotorSettingsRestPlacement>,
    pub rows: MotorSettingsRows,
    pub watermark: Option<MotorSettingsWatermark>,
}

#[derive(Serialize, Deserialize)]
struct MotorSettingsObservationWire {
    state: MotorSettingsState,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    startup_restore_interrupted: Option<bool>,
    restore_gate: MotorSettingsRestoreGate,
    torque_evidence: MotorSettingsTorqueEvidence,
    rest_evidence: MotorSettingsRestEvidence,
    #[serde(default)]
    last_sample_at_ms: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    sample_age_ms: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    restore_target: Option<MotorSettingsRestoreTarget>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    rest_placement: Option<MotorSettingsRestPlacement>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    rows: Option<MotorSettingsRows>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    watermark: Option<MotorSettingsWatermark>,
}

impl Serialize for MotorSettingsObservation {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        let show_rows = self.state.publishes_rows() && !self.rows.is_empty();
        let watermark = self.watermark.map(|mut wm| {
            if !self.state.publishes_rows() { wm.first_seen_uptime_ms = None; wm.last_mismatch_uptime_ms = None; }
            wm
        });
        MotorSettingsObservationWire {
            state: self.state,
            startup_restore_interrupted: self.startup_restore_interrupted.then_some(true),
            restore_gate: self.restore_gate,
            torque_evidence: self.torque_evidence,
            rest_evidence: self.rest_evidence,
            last_sample_at_ms: self.last_sample_at_ms,
            sample_age_ms: self.sample_age_ms,
            restore_target: self.restore_target,
            rest_placement: self.rest_placement,
            rows: if show_rows { Some(self.rows) } else { None },
            watermark,
        }
        .serialize(s)
    }
}

impl<'de> Deserialize<'de> for MotorSettingsObservation {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let w = MotorSettingsObservationWire::deserialize(d)?;
        let rows = if w.state.publishes_rows() { w.rows.unwrap_or_default() } else { MotorSettingsRows::new() };
        let watermark = w.watermark.map(|mut wm| {
            if !w.state.publishes_rows() { wm.first_seen_uptime_ms = None; wm.last_mismatch_uptime_ms = None; }
            wm
        });
        Ok(Self {
            state: w.state,
            startup_restore_interrupted: w.startup_restore_interrupted.unwrap_or(false),
            restore_gate: w.restore_gate,
            torque_evidence: w.torque_evidence,
            rest_evidence: w.rest_evidence,
            last_sample_at_ms: w.last_sample_at_ms,
            sample_age_ms: w.sample_age_ms,
            restore_target: w.restore_target,
            rest_placement: w.rest_placement,
            rows,
            watermark,
        })
    }
}

/// Fixed-size evidence captured by the control owner in event order.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct MotorSettingsSample {
    pub(crate) epoch: u64,
    pub(crate) generation: u64,
    pub(crate) startup_restore_interrupted: bool,
    pub(crate) counts: [Option<MotorSettingsReadback>; 6],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MotorSettingsReadback {
    pub(crate) expected: u32,
    pub(crate) observed: u32,
    pub(crate) sampled_uptime_ms: u64,
}
