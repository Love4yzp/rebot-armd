use serde::{Deserialize, Serialize};
use super::{EnableState, HolderLabel};

/// Wire error/observation code for Feetech RT per-axis position inhibit latches.
pub const FEETECH_POSITION_INHIBITED_CODE: &str = "FEETECH_POSITION_INHIBITED";

/// Cause that latched a per-axis position inhibit until explicit recovery Enable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PositionInhibitReason { TorqueOff, AdverseStatus }

/// Source of the last attributable torque sample reported on an inhibited axis.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TorqueSampleSource { #[default] Unknown, AuthorityRead, PoseRead, TransitionVerify, AncillaryRead, DiagnosticProbe }

/// Bounded per-axis record published in `ArmObservation::position_inhibits` and refusal details.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PositionInhibitRecord {
    pub joint: usize,
    pub joint_name: HolderLabel,
    pub motor_id: u16,
    pub reason: PositionInhibitReason,
    pub latched_status_bits: u8,
    pub live_status_bits: u8,
    pub last_attributable_torque: EnableState,
    pub sample_age_ms: Option<u64>,
    pub sample_source: TorqueSampleSource,
    pub triggering_release: u64,
}

/// Additive optional owner observation payload when any axis has an active position inhibit.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PositionInhibitsObservation {
    pub code: HolderLabel,
    pub entries: Vec<PositionInhibitRecord>,
    pub recovery_ready: bool,
    pub blocking_live_status_mask: u64,
}

impl PositionInhibitsObservation {
    pub fn empty() -> Self {
        Self { code: HolderLabel::new(FEETECH_POSITION_INHIBITED_CODE), entries: Vec::new(), recovery_ready: false, blocking_live_status_mask: 0 }
    }
}

/// Bounded per-axis record for a silent ID isolated from ordinary membership (Fable m-4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct IsolatedAxisRecord {
    pub joint: usize,
    pub joint_name: HolderLabel,
    pub motor_id: u16,
    pub consecutive_clean_misses: u8,
    pub last_sample_age_ms: Option<u64>,
    pub bus_loss_latched: bool,
}

/// Admission metric payload for goal-write closure overruns (Fable M-1).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct GoalWriteOverrunMetrics {
    pub overrun_count: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub admission_limit: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_observed_us: Option<u64>,
}

/// Machine-readable reason why an explicit recovery Enable was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PositionInhibitRefusalKind {
    DisarmAndRestRequired,
    RestRequired,
    BlockingLiveStatus,
    CallerNotAuthorized,
    RecoveryUnconfirmed,
}

/// Per-axis live blocking status summary in `FEETECH_POSITION_INHIBITED` API refusal details.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BlockingLiveJointDetail {
    pub joint: usize,
    pub joint_name: HolderLabel,
    pub motor_id: u16,
    pub live_status_bits: u8,
}

/// Prerequisite snapshot returned in `FEETECH_POSITION_INHIBITED` API refusal details.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RecoveryPrerequisites {
    pub disarmed_confirmed: bool,
    pub at_verified_rest: bool,
    pub live_status_clear: bool,
}

/// Wire details payload attached to `ApiError.details` for `FEETECH_POSITION_INHIBITED`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PositionInhibitRefusalDetails {
    pub refusal_kind: PositionInhibitRefusalKind,
    pub on_site_recovery: bool,
    pub recovery_action: HolderLabel,
    pub joints: Vec<HolderLabel>,
    pub inhibits: Vec<PositionInhibitRecord>,
    pub blocking_live_joints: Vec<BlockingLiveJointDetail>,
    pub prerequisites: RecoveryPrerequisites,
}
