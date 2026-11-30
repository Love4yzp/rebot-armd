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

/// First unmet recovery prerequisite while `recovery_ready` is false (owner evaluation order).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RecoveryNotReadyReason {
    /// Whole-arm torque Off is not confirmed (commanded, intent or hardware evidence).
    NotDisarmed,
    /// E-stop pending or the safety state is stopped (fault / E-stop).
    Stopped,
    /// A trajectory, servo target, torque transition or disable is in progress.
    Busy,
    /// A live blocking motor status, an unreadable status set, or a driver hardware fault.
    Status,
    /// Feedback invalid or older than the stopped-disable freshness bound.
    FeedbackStale,
    /// A drain or the rest evidence window is incomplete.
    EvidencePending,
    /// Velocity is the only rest envelope violation.
    Settling,
    /// A real non-rest pose was observed.
    OffRest,
}

/// Additive optional owner observation payload when any axis has an active position inhibit.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PositionInhibitsObservation {
    pub code: HolderLabel,
    pub entries: Vec<PositionInhibitRecord>,
    pub recovery_ready: bool,
    pub blocking_live_status_mask: u64,
    /// Why `recovery_ready` is false; omitted when ready or not evaluated (SAFE-HOLD projection).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub not_ready_reason: Option<RecoveryNotReadyReason>,
    /// Arm joint (0-based) above its rest-pose velocity limit when `not_ready_reason` is `settling`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub settling_joint: Option<usize>,
    /// Arm joint (0-based) responsible for an off-rest refusal, when attributable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub off_rest_joint: Option<usize>,
}

impl PositionInhibitsObservation {
    pub fn empty() -> Self {
        Self { code: HolderLabel::new(FEETECH_POSITION_INHIBITED_CODE), entries: Vec::new(), recovery_ready: false, blocking_live_status_mask: 0, not_ready_reason: None, settling_joint: None, off_rest_joint: None }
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
