//! Types, request schema, quality codes, and expiring proposal/latch store for servo identification.

use std::collections::VecDeque;
use std::sync::Mutex;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

use crate::jog::lag::{JogLagPolicy, ResolvedJogLag};

/// WS command path for per-joint servo identification (executor-owned macro action).
pub const PATH: &str = "/api/v1/action/identify_servo";

pub const DEFAULT_STEP_AMPLITUDE_RAD: f64 = 0.02;
pub const MIN_STEP_AMPLITUDE_RAD: f64 = 0.005;
pub const MAX_STEP_AMPLITUDE_RAD: f64 = 0.05;
pub const MAX_SPEED_SCALE: f64 = 0.3;
pub const MIN_SPEED_SCALE: f64 = 0.01;
pub const DAMIAO_DEFAULT_SPEED_SCALE: f64 = 0.1;
pub const DEFAULT_STEP_REPEATS: u32 = 2;
pub const MAX_STEP_REPEATS: u32 = 5;
pub const DEFAULT_SETTLE_S: f64 = 1.5;
pub const MIN_SETTLE_S: f64 = 0.2;
pub const MAX_SETTLE_S: f64 = 5.0;
pub const PROPOSAL_TTL_S: u64 = 600;
pub const MAX_STORED_PROPOSALS: usize = 8;
pub const MAX_FIT_DELAY_TICKS: usize = 16;
pub const REPEATABILITY_TAU_MAX_SPREAD: f64 = 0.25;
pub const OFF_AXIS_MOTION_LIMIT_RAD: f64 = 0.01;
pub const RAMP_SUSTAINED_MIN_SAMPLES: usize = 5;

pub const CODE_INSUFFICIENT_EXCITATION: &str = "INSUFFICIENT_EXCITATION";
pub const CODE_UNIDENTIFIABLE_DELAY: &str = "UNIDENTIFIABLE_DELAY";
pub const CODE_POOR_FIT: &str = "POOR_FIT";
pub const CODE_NON_REPEATABLE: &str = "NON_REPEATABLE";
pub const CODE_FEEDBACK_CAPTURE_INCOMPLETE: &str = "FEEDBACK_CAPTURE_INCOMPLETE";

/// Request payload for `/api/v1/action/identify_servo`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct IdentifyServoRequest {
    /// Optional 0-based arm joint indices to identify (defaults to profile qualified axes; gripper excluded).
    #[serde(default)]
    pub joints: Option<Vec<usize>>,
    /// Signed step amplitude in radians (default 0.02; bounded by profile `servo_identification.max_amplitude_rad`).
    #[serde(default)]
    pub step_amplitude_rad: Option<f64>,
    /// Bidirectional ramp half-amplitude in radians (defaults to `step_amplitude_rad`).
    #[serde(default)]
    pub ramp_amplitude_rad: Option<f64>,
    /// Number of signed (+A / -A) step pairs per joint (default 2, range 1..=5).
    #[serde(default)]
    pub step_repeats: Option<u32>,
    /// Joint speed scale cap (bounded by profile `servo_identification.max_speed_scale`, <= 0.3).
    #[serde(default)]
    pub speed_scale: Option<f64>,
    /// Post-step settle wait in seconds (default 1.5, range 0.2..=5.0).
    #[serde(default)]
    pub settle_s: Option<f64>,
    /// Optional pose name restriction (`"rest"` or `"inspect"`; profile-owned poses only).
    #[serde(default)]
    pub allow_pose_name: Option<String>,
    /// Required `true` on real followers confirming operator presence at the power cutoff.
    #[serde(default)]
    pub operator_present: bool,
    /// Required `true` to clear a latched safety-abort inspection gate (`SERVO_ID_INSPECT_REQUIRED`).
    #[serde(default)]
    pub inspected: bool,
    /// Optional caller action tag.
    #[serde(default)]
    pub tag: Option<String>,
}

/// Kind of excitation trial recorded for a joint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SegmentKind {
    StepPos,
    StepNeg,
    RampPos,
    RampNeg,
    Return,
}

/// Bounded sample range (by control release sequence) for one excitation segment.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TrialSegment {
    pub joint: usize,
    pub kind: SegmentKind,
    pub repeat: u32,
    pub baseline_rad: f64,
    pub target_rad: f64,
    pub start_release_seq: u64,
    pub end_release_seq: u64,
}

/// Outcome of fitting one arm joint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointIdStatus {
    Identified,
    Refused,
    Failed,
}

/// Per-joint identification fit and quality report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointFitResult {
    pub joint_index: usize,
    pub joint_name: String,
    pub status: JointIdStatus,
    pub quality_codes: Vec<String>,
    pub tau_s: Option<f64>,
    pub tau_trials_s: Vec<f64>,
    pub tau_spread_ratio: Option<f64>,
    pub delay_s: Option<f64>,
    pub delay_ticks: Option<usize>,
    pub delay_uncertainty_s: Option<f64>,
    pub dead_band_rad: Option<f64>,
    pub break_away_rad: Option<f64>,
    pub encoder_quantum_rad: Option<f64>,
    pub feedback_period_p50_s: Option<f64>,
    pub feedback_period_p95_s: Option<f64>,
    pub feedback_hold_ticks: Option<u32>,
    pub effective_latency_s: Option<f64>,
    pub held_out_rms_rad: Option<f64>,
    pub held_out_rms_gate_rad: Option<f64>,
    pub max_observed_motion_rad: f64,
    pub commanded_span_rad: f64,
    pub max_sustained_ramp_vel_rad_s: Option<f64>,
    pub hardware_max_vel_status: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damiao_reference_tau_s: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damiao_hypothesis_tau_s: Option<f64>,
}

/// Exact JSON schema accepted by `ARMD_MOCK_SERVO_MODEL` (`MockServoModel::parse`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MockServoModelExport {
    pub tau_s: Vec<f64>,
    pub delay_ticks: Vec<usize>,
    pub dead_band_rad: Vec<f64>,
    pub stick_rad: Vec<f64>,
    pub feedback_hold_ticks: Vec<u32>,
    pub quant_rad: Vec<f64>,
}

/// Revision and identity binding for an expiring preview proposal.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ProposalBinding {
    pub proposal_id: String,
    pub boot_id: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile_id: Option<String>,
    pub follower: String,
    pub calibration_revision: u64,
    pub profile_revision: u64,
    pub created_at_unix_s: u64,
    pub expires_at_unix_s: u64,
}

/// Validated preview proposal ready for operator review (and phase-2 apply).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ServoIdentificationProposal {
    pub binding: ProposalBinding,
    pub jog_lag: JogLagPolicy,
    pub derived_caps: ResolvedJogLag,
    pub mock_servo_model: MockServoModelExport,
    pub tick_period_s: f64,
    pub rounding_notes: String,
    pub partial_axes: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub refused_axes: Vec<usize>,
}

/// Complete report published on `ActionStatus::measurement` when `identify_servo` ends.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ServoIdentificationReport {
    pub complete: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub abort_reason: Option<String>,
    pub capture_complete: bool,
    #[serde(default)]
    pub sequence_unverified: bool,
    pub dropped_samples: u64,
    pub coalesced_axes: Vec<usize>,
    pub tick_period_s: f64,
    pub joints: Vec<JointFitResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lag_validation_error: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub proposal: Option<ServoIdentificationProposal>,
}

#[derive(Debug, Clone)]
struct StoredProposal {
    proposal: ServoIdentificationProposal,
    expires_at: Instant,
}

/// Off-RT bounded store of expiring servo-identification preview proposals and the post-safety-abort
/// operator inspection latch. Never touched by `armd-control`.
#[derive(Debug, Default)]
pub struct ServoIdProposalStore {
    entries: Mutex<VecDeque<StoredProposal>>,
    safety_abort_reason: Mutex<Option<String>>,
}

impl ServoIdProposalStore {
    pub fn new() -> Self {
        Self {
            entries: Mutex::new(VecDeque::with_capacity(MAX_STORED_PROPOSALS)),
            safety_abort_reason: Mutex::new(None),
        }
    }

    pub fn insert(&self, proposal: ServoIdentificationProposal, ttl: Duration) {
        let now = Instant::now();
        let mut g = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        g.retain(|e| e.expires_at > now);
        while g.len() >= MAX_STORED_PROPOSALS {
            g.pop_front();
        }
        g.push_back(StoredProposal {
            proposal,
            expires_at: now + ttl,
        });
    }

    pub fn get_valid(&self, proposal_id: &str) -> Option<ServoIdentificationProposal> {
        let now = Instant::now();
        let mut g = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        g.retain(|e| e.expires_at > now);
        g.iter()
            .find(|e| e.proposal.binding.proposal_id == proposal_id)
            .map(|e| e.proposal.clone())
    }

    pub fn latest_valid(&self) -> Option<ServoIdentificationProposal> {
        let now = Instant::now();
        let mut g = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        g.retain(|e| e.expires_at > now);
        g.back().map(|e| e.proposal.clone())
    }

    /// Latch operator inspection requirement after a safety abort (tracking/off-axis/stale/fault/collision).
    pub fn latch_safety_abort(&self, reason: impl Into<String>) {
        let mut g = self.safety_abort_reason.lock().unwrap_or_else(|e| e.into_inner());
        *g = Some(reason.into());
    }

    /// Current latched safety-abort reason, if operator inspection is still required.
    pub fn safety_abort_latched(&self) -> Option<String> {
        self.safety_abort_reason
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// Clear the safety-abort latch after operator explicitly supplies `inspected: true`.
    pub fn clear_safety_abort(&self) {
        let mut g = self.safety_abort_reason.lock().unwrap_or_else(|e| e.into_inner());
        *g = None;
    }
}

pub fn unix_now_s() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}
