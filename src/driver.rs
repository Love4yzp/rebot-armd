use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::model::JointState;
pub use crate::model::{DriverCapabilities, DriverRangeCheck, EnableState, JointRangeReading, MotorZeroSupport, RangeCheckStatus};
pub use crate::protocol::damiao::DAMIAO_GRIPPER_POSFORCE_VEL_RAW;
use crate::transport::{TransportError, MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS};
#[cfg(test)] use crate::transport::Transport;
#[cfg(test)] use crate::protocol::damiao::{self, DamiaoLimits};

pub mod ext;
pub mod zero_offset;
pub mod handshake;
pub mod rt_contract;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RtWriterState {
    Confirmed,
    Unconfirmed,
}
pub(crate) mod common;
pub(crate) mod bus_servo;
pub use bus_servo::FashionStarArmDriver;
pub use bus_servo::FeetechArmDriver;
pub(crate) mod can_servo;
pub use can_servo::{
    gripper_drive_from_profile, validate_damiao_timeout_counts, DamiaoArmDriver, DamiaoControlMode, GripperDrive,
    GripperPosForce, GripperPosForceInfo, MotorCurrentCap, RobStrideArmDriver,
};
pub(crate) use can_servo::{PosForceSendToken, OPTIONAL_WORK_RELEASE_MARGIN};
use can_servo::ENABLE_FRESHEN_TIMEOUT;
#[cfg(test)]
use can_servo::{
    pos_force_emitter, ContinuityBypass, ModeWrite, TxKind, TxRefusal, MAX_MODE_JOINTS,
    POS_FORCE_FEEDBACK_MAX_AGE, REGISTER_REPLY_TIMEOUT,
};
pub use handshake::{TorqueOutcome, TorqueProgress};
pub use ext::{
    BoundedTxExt, BusRecoveryExt, CommissioningExt, JointModeExt, JointZeroExt, MitExt, ModeSwitchExt,
    NoExt, PosForceExt,
};
#[cfg(not(target_arch = "wasm32"))]
pub use ext::ShadowExt;
use handshake::{ConfirmWindow, Deadline, Service, TorqueDirection};

/// Stack-only, `Copy` hold target passed into `ModeSwitch` watchdog holds (zero heap alloc).
/// Preserves exact MIT `(position, velocity, kp, kd, torque)` parameters for axes verified in
/// `Impedance` mode while axes verified in `PositionVelocity` use `position`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModeSwitchHoldTarget {
    pub position: f32,
    pub velocity: f32,
    pub kp: f32,
    pub kd: f32,
    pub torque: f32,
    pub is_mit: bool,
}

impl ModeSwitchHoldTarget {
    #[inline]
    pub const fn position(position: f32) -> Self {
        Self {
            position,
            velocity: 0.0,
            kp: 0.0,
            kd: 0.0,
            torque: 0.0,
            is_mit: false,
        }
    }

    #[inline]
    pub const fn mit(position: f32, velocity: f32, kp: f32, kd: f32, torque: f32) -> Self {
        Self {
            position,
            velocity,
            kp,
            kd,
            torque,
            is_mit: true,
        }
    }

    #[inline]
    pub fn to_joint_target(self) -> JointTarget {
        if self.is_mit {
            JointTarget::mit(self.position, self.velocity, self.kp, self.kd, self.torque)
        } else {
            JointTarget::position(self.position)
        }
    }
}

/// Desired control target for a single joint
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointTarget {
    /// Target position in radians
    pub position: f32,
    /// Target velocity in rad/s (optional)
    pub velocity: Option<f32>,
    /// Target feedforward torque in Nm (optional)
    pub torque: Option<f32>,
    /// Position stiffness gain Kp (optional, used in impedance/MIT control)
    pub kp: Option<f32>,
    /// Velocity damping gain Kd (optional, used in impedance/MIT control)
    pub kd: Option<f32>,
}

impl JointTarget {
    /// Create a pure position target
    pub fn position(position: f32) -> Self {
        Self {
            position,
            velocity: None,
            torque: None,
            kp: None,
            kd: None,
        }
    }

    /// Create an MIT/impedance control target
    pub fn mit(position: f32, velocity: f32, kp: f32, kd: f32, torque: f32) -> Self {
        Self {
            position,
            velocity: Some(velocity),
            torque: Some(torque),
            kp: Some(kp),
            kd: Some(kd),
        }
    }
}

/// Errors occurring at the unified driver layer
/// Transport failure kind stored inline in [`MitFenceTripReason`] (zero heap allocation).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxFailKind {
    WouldBlock,
    Enobufs,
    Timeout,
    Other,
}

impl TxFailKind {
    #[inline]
    fn from_transport(e: &TransportError) -> Self {
        match e {
            TransportError::WouldBlock => Self::WouldBlock,
            TransportError::NoBufferSpace => Self::Enobufs,
            TransportError::Timeout => Self::Timeout,
            _ => Self::Other,
        }
    }
}

impl std::fmt::Display for TxFailKind {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::WouldBlock => f.write_str("Operation would block"),
            Self::Enobufs => f.write_str("Transmit queue full (ENOBUFS)"),
            Self::Timeout => f.write_str("Timeout error"),
            Self::Other => f.write_str("transport error"),
        }
    }
}

/// Inline zero-allocation reason that tripped the Damiao MIT deadline fence.
/// Formatted to a `String` only outside the RT tick (`Display` / `ArmDriver::mit_fence_trip`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MitFenceTripReason {
    FeedbackStale { joint: u8, age: Option<Duration>, deadline: Duration },
    OutputGap { gap: Duration, deadline: Duration },
    RxBacklog { frames: u16 },
    EstopBeforeBatch { total_joints: u8 },
    EstopDuringBatch { completed_joints: u8, total_joints: u8 },
    EstopBetweenAttempts { joint: u8, completed_joints: u8, total_joints: u8 },
    EstopBeforeFlush { total_joints: u8 },
    EstopAfterFlush { total_joints: u8 },
    TxBackpressuredBeforeBatch,
    TxBudgetExceededPreflight { needed: u16, remaining: u16, max: u16 },
    TxBudgetDeadlineBeforeBatch,
    TxBudgetExhausted { completed_joints: u8, total_joints: u8 },
    TargetUnavailable { joint: u8, completed_joints: u8, total_joints: u8 },
    TransmitFailed { joint: u8, completed_joints: u8, total_joints: u8, kind: TxFailKind },
    FlushFailed { kind: TxFailKind },
    PreflightRejected,
}

impl std::fmt::Display for MitFenceTripReason {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::FeedbackStale { joint, age, deadline } => {
                write!(f, "joint {joint} feedback age {age:?} reached {deadline:?}")
            }
            Self::OutputGap { gap, deadline } => {
                write!(f, "gap between dynamic outputs {gap:?} reached {deadline:?}")
            }
            Self::RxBacklog { frames } => {
                write!(f, "RX backlog: queue not drained after {frames} frames")
            }
            Self::EstopBeforeBatch { total_joints } => {
                write!(f, "E-stop before the batch (0 of {total_joints} joints)")
            }
            Self::EstopDuringBatch { completed_joints, total_joints } => {
                write!(f, "E-stop during the batch after {completed_joints} of {total_joints} joints")
            }
            Self::EstopBetweenAttempts { joint, completed_joints, total_joints } => {
                write!(f, "E-stop between transmit attempts to joint {joint} after {completed_joints} of {total_joints} joints")
            }
            Self::EstopBeforeFlush { total_joints } => {
                write!(f, "E-stop before target batch flush after {total_joints} of {total_joints} joints")
            }
            Self::EstopAfterFlush { total_joints } => {
                write!(f, "E-stop during final transmit or flush after {total_joints} of {total_joints} joints")
            }
            Self::TxBackpressuredBeforeBatch => {
                f.write_str("TX pass already backpressured before MIT batch")
            }
            Self::TxBudgetExceededPreflight { needed, remaining, max } => {
                write!(f, "MIT batch needs {needed} frames, exceeds remaining TX budget ({remaining} of {max})")
            }
            Self::TxBudgetDeadlineBeforeBatch => {
                f.write_str("TX budget deadline expired before MIT batch")
            }
            Self::TxBudgetExhausted { completed_joints, total_joints } => {
                write!(f, "TX budget exhausted after {completed_joints} of {total_joints} joints")
            }
            Self::TargetUnavailable { joint, completed_joints, total_joints } => {
                write!(f, "joint {joint} target unavailable after {completed_joints} of {total_joints} joints")
            }
            Self::TransmitFailed { joint, completed_joints, total_joints, kind } => {
                write!(f, "transmit to joint {joint} failed after {completed_joints} of {total_joints} joints: {kind}")
            }
            Self::FlushFailed { kind } => {
                write!(f, "flush failed: {kind}")
            }
            Self::PreflightRejected => {
                f.write_str("target batch rejected at preflight")
            }
        }
    }
}

/// Repair guidance attached to `MOTOR_TIMEOUT_UNSET` zero-frame enable refusals.
pub const MOTOR_TIMEOUT_UNSET_REPAIR_HINT: &str =
    "At the rest pose, run the TIMEOUT write in the cockpit Calibration page (WS /api/v1/calibration/mit_timeout) or restart the service.";

/// Fixed-size, `Copy` details for a zero-frame `MOTOR_TIMEOUT_UNSET` enable refusal (0 allocs on RT).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MotorTimeoutUnsetInfo {
    /// Bitmask of 0-based joint indices whose `RID_TIMEOUT` did not match configured `expected`.
    pub joint_mask: u32,
    /// Per-joint expected TIMEOUT counts (valid for indices set in `joint_mask`).
    pub expected: [u32; crate::rt_core::mailbox::MAX_DOF],
    /// Per-joint observed TIMEOUT counts (valid for indices set in `joint_mask`).
    pub observed: [u32; crate::rt_core::mailbox::MAX_DOF],
}

impl MotorTimeoutUnsetInfo {
    #[inline]
    pub const fn empty() -> Self {
        Self {
            joint_mask: 0,
            expected: [0; crate::rt_core::mailbox::MAX_DOF],
            observed: [0; crate::rt_core::mailbox::MAX_DOF],
        }
    }

    #[inline]
    pub fn record(&mut self, joint: usize, expected: u32, observed: u32) {
        if joint < crate::rt_core::mailbox::MAX_DOF {
            self.joint_mask |= 1u32 << joint;
            self.expected[joint] = expected;
            self.observed[joint] = observed;
        }
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.joint_mask == 0
    }

    #[inline]
    pub fn first(&self) -> Option<(usize, u32, u32)> {
        if self.joint_mask == 0 {
            return None;
        }
        let j = self.joint_mask.trailing_zeros() as usize;
        if j < crate::rt_core::mailbox::MAX_DOF {
            Some((j, self.expected[j], self.observed[j]))
        } else {
            None
        }
    }

    pub fn write_summary(&self, f: &mut impl std::fmt::Write) -> std::fmt::Result {
        let mut mask = self.joint_mask;
        let mut first = true;
        while mask != 0 {
            let j = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if j >= crate::rt_core::mailbox::MAX_DOF {
                break;
            }
            if !first {
                f.write_str("; ")?;
            }
            first = false;
            write!(
                f,
                "joint {} TIMEOUT readback mismatch: expected {} counts, observed {} counts",
                j + 1,
                self.expected[j],
                self.observed[j]
            )?;
        }
        if first {
            f.write_str("motor TIMEOUT readback mismatch")?;
        }
        Ok(())
    }
}

impl std::fmt::Display for MotorTimeoutUnsetInfo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.write_summary(f)
    }
}

/// Owned, wire-formatted details for a zero-frame `MOTOR_TIMEOUT_UNSET` refusal (off-RT only).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotorTimeoutUnsetDetails {
    pub joints: Vec<String>,
    pub expected: std::collections::BTreeMap<String, u32>,
    pub observed: std::collections::BTreeMap<String, u32>,
    pub repair: String,
    pub message: String,
}

/// Advisory observations from a submitted startup RAM TIMEOUT write.
#[derive(Debug)]
pub struct StartupTimeoutSubmission {
    pub motor_id: u16,
    pub before: Option<u32>,
    pub ack: Option<u32>,
    pub readback: Option<u32>,
    /// A transport or stop error interrupted the advisory exchanges after submission.
    pub interrupted: Option<ArmDriverError>,
}

/// Outcome of one startup reconciliation before ownership handoff.
#[derive(Debug)]
pub enum StartupTimeoutOutcome {
    AlreadyMatches,
    Written(StartupTimeoutSubmission),
    DeliveryUncertain { motor_id: u16, error: ArmDriverError },
}

/// One arm joint for which the driver submitted a startup RAM TIMEOUT write.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StartupTimeoutJointWrite {
    pub joint: usize,
    pub joint_name: String,
    pub motor_id: u16,
    pub counts: u32,
    pub before: Option<u32>,
    pub ack: Option<u32>,
    pub readback: Option<u32>,
}

/// Outcome of startup Damiao RAM `RID_TIMEOUT` reconciliation.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct StartupTimeoutRestoreReport {
    /// Submitted RAM `0x55` writes with advisory observations. Enable re-verifies TIMEOUT.
    pub written: Vec<StartupTimeoutJointWrite>,
    /// Submitted overwrites of an advisory nonzero mismatch, as (joint, requested, observed).
    pub overwritten: Vec<(usize, u32, u32)>,
    /// Writes attempted with an ambiguous delivery error, as (joint, error).
    pub uncertain: Vec<(usize, String)>,
    /// Arm joints where a pre-send failure or post-submit interruption stopped reconciliation.
    pub failed: Vec<(usize, String)>,
    /// Present when startup restore was skipped before any register write.
    pub skipped_reason: Option<String>,
    /// True when startup causally confirmed all axes physically disarmed (`state == 0`).
    pub disarmed_confirmed: bool,
}

impl std::fmt::Display for MotorTimeoutUnsetDetails {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

impl MotorTimeoutUnsetInfo {
    pub fn into_details(self, joint_names: &[String]) -> MotorTimeoutUnsetDetails {
        let mut joints = Vec::new();
        let mut expected = std::collections::BTreeMap::new();
        let mut observed = std::collections::BTreeMap::new();
        let mut mask = self.joint_mask;
        while mask != 0 {
            let j = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if j >= crate::rt_core::mailbox::MAX_DOF {
                break;
            }
            let name = joint_names
                .get(j)
                .cloned()
                .unwrap_or_else(|| format!("J{}", j + 1));
            expected.insert(name.clone(), self.expected[j]);
            observed.insert(name.clone(), self.observed[j]);
            joints.push(name);
        }
        let summary = self.to_string();
        let named = if joints.is_empty() {
            String::new()
        } else {
            let items: Vec<String> = joints
                .iter()
                .map(|name| format!("{name}={}", observed[name]))
                .collect();
            format!(" ({})", items.join(", "))
        };
        let message = format!("{summary}{named}. {MOTOR_TIMEOUT_UNSET_REPAIR_HINT}");
        MotorTimeoutUnsetDetails {
            joints,
            expected,
            observed,
            repair: MOTOR_TIMEOUT_UNSET_REPAIR_HINT.to_string(),
            message,
        }
    }
}

#[derive(Debug, Error)]
pub enum ArmDriverError {
    #[error("Transport error: {0}")]
    Transport(#[from] TransportError),

    #[error("Protocol error: {0}")]
    Protocol(String),

    #[error("Protocol error: {0}")]
    ProtocolStatic(&'static str),

    #[error("Protocol error: ambiguous duplicate 1-byte register reply from servo {0}")]
    AmbiguousDuplicateReply(u8),

    #[error("Hardware fault: Feetech torque-enable readback failed ({error_code}) on servo {servo_id}")]
    FeetechReadbackFailed { servo_id: u8, error_code: &'static str },

    #[error("Joint count mismatch: expected {expected}, got {actual}")]
    JointCountMismatch { expected: usize, actual: usize },

    #[error("Hardware fault: {0}")]
    HardwareFault(String),

    #[error("Timeout waiting for response from joint {0}")]
    Timeout(u8),

    #[error("Transmit deferred by TX budget or queue backpressure ({pending} frames queued)")]
    TxDeferred { pending: usize },

    #[error("{ESTOP_INHIBITED}")]
    EstopInhibited,

    #[error("motion target dropped: lease generation fenced")]
    LeaseFenced,

    #[error("MIT deadline fence tripped: {0}")]
    MitFenceTripped(MitFenceTripReason),

    #[error("torque transition pending: no target before its confirmation")]
    TorqueTransitionPending,

    #[error("pending TX drain is disabled while the MIT fence is active")]
    PendingTxDisabledUnderMitFence,

    #[error("joint {} position-force mode not confirmed: capped operation unavailable, no frame sent", joint + 1)]
    PosForceModeUnconfirmed { joint: usize },

    #[error("joint {} position-force feedback stale: holding (no motion), no frame sent", joint + 1)]
    PosForceFeedbackStale { joint: usize },

    #[error("joint {} position-force feedback stale before transmit", joint + 1)]
    PosForceFeedbackStaleBeforeTransmit { joint: usize },

    #[error("joint {} position-force feedback stale or target invalid, no frame sent", joint + 1)]
    PosForceTargetUnavailable { joint: usize },

    #[error("joint {} position-force target is not finite, no frame sent", joint + 1)]
    PosForceTargetNotFinite { joint: usize },

    #[error("joint {} position-force speed encodes to 0 on the wire, no frame sent", joint + 1)]
    PosForceSpeedZero { joint: usize },

    #[error("joint {} CTRL_MODE readback: request not sent: {kind}; capped operation unavailable", joint + 1)]
    PosForceReadbackTxFailed { joint: usize, kind: TxFailKind },

    #[error("joint {} CTRL_MODE readback: reads {observed}, expected {expected}; capped operation unavailable", joint + 1)]
    CtrlModeReadbackMismatch { joint: usize, expected: u32, observed: u32 },

    #[error("joint {} CTRL_MODE readback: no fresh reply within {timeout_ms} ms; capped operation unavailable", joint + 1)]
    CtrlModeReadbackMissing { joint: usize, timeout_ms: u64 },

    #[error("joint {} CTRL_MODE readback: ambiguous or conflicting reply; capped operation unavailable", joint + 1)]
    CtrlModeReadbackAmbiguous { joint: usize },

    #[error("joint {} CTRL_MODE readback: no fresh measured position for pre-enable hold; capped operation unavailable", joint + 1)]
    PosForcePreEnableRefreshMissing { joint: usize },

    #[error("joint {} CTRL_MODE readback: pre-enable refresh not sent: {kind}; capped operation unavailable", joint + 1)]
    PosForcePreEnableRefreshTxFailed { joint: usize, kind: TxFailKind },

    #[error("joint {} CTRL_MODE readback: pre-enable hold refused: needs stationary torque-off feedback (still {still}, torque off {off}, status {status}); capped operation unavailable", joint + 1)]
    PosForcePreEnableHoldUnsafe { joint: usize, still: bool, off: bool, status: u8 },

    #[error("joint {} CTRL_MODE readback: pre-enable hold frame unavailable; capped operation unavailable", joint + 1)]
    PosForcePreEnableHoldUnavailable { joint: usize },

    #[error("joint {} TIMEOUT readback mismatch: expected {expected} counts, observed {observed} counts", joint + 1)]
    TimeoutReadbackMismatch { joint: usize, expected: u32, observed: u32 },

    #[error("joint {} TIMEOUT readback: no fresh reply within {timeout_ms} ms", joint + 1)]
    TimeoutReadbackMissing { joint: usize, timeout_ms: u64 },

    #[error("joint {} TIMEOUT readback: ambiguous or conflicting reply", joint + 1)]
    TimeoutReadbackAmbiguous { joint: usize },

    #[error("joint {} TIMEOUT readback: request not sent: {kind}", joint + 1)]
    TimeoutReadbackTxFailed { joint: usize, kind: TxFailKind },

    #[error("joint {} CTRL_MODE readback: pre-enable hold not sent: TX budget exhausted; capped operation unavailable", joint + 1)]
    PosForcePreEnableHoldBudgetExhausted { joint: usize },

    #[error("joint {} CTRL_MODE readback: pre-enable hold not sent: {kind}; capped operation unavailable", joint + 1)]
    PosForcePreEnableHoldTxFailed { joint: usize, kind: TxFailKind },

    #[error("TX pending queue capacity ({capacity}) exceeded (queued {queued}, new {new})")]
    TxQueueFull { queued: usize, new: usize, capacity: usize },

    #[error("Torque stays on: arm is not proven at resting pose (TORQUE_OFF_WOULD_DROP)")]
    TorqueOffWouldDrop,

    #[error("Torque disable request expired after 1 s while stopped (TORQUE_OFF_WOULD_DROP)")]
    DisableRequestExpired,

    #[error("Hardware fault: mapping range check unverified before budgeted enable")]
    RangeCheckUnverified,

    #[error("WATCHDOG_BUDGET_INSUFFICIENT: tx_budget.max_frames ({max_frames}) < required ({required}) for energized watchdog continuity")]
    WatchdogBudgetInsufficient { max_frames: usize, required: usize },

    #[error("WATCHDOG_CONTINUITY_ABORT: failed to service due continuity hold on joint {} within release budget", joint + 1)]
    WatchdogContinuityMissed { joint: usize },

    #[error("Hardware fault: mapping range mismatch before enable")]
    RangeCheckMismatch,

    #[error("Hardware fault: CAN RX buffer not drained before handshake")]
    RxDrainTimeout,

    #[error(
        "Hardware fault: Not all Damiao motors entered enabled state within {} ms: feedback_valid={feedback_valid}, status={:?}",
        DAMIAO_ENABLE_CONFIRM.as_millis(),
        &statuses[..usize::from(*dof)]
    )]
    EnableTimeout {
        feedback_valid: bool,
        statuses: [u8; crate::rt_core::mailbox::MAX_DOF],
        dof: u8,
    },

    #[error(
        "Hardware fault: Joint {joint} (CAN ID 0x{motor_id:X}) reported fault: {}",
        damiao_fault_name(*status).unwrap_or("Motor Hardware Fault")
    )]
    MotorHardwareFault {
        joint: usize,
        motor_id: u16,
        status: u8,
    },

    #[error("Hardware fault: Disable failed to complete; the MIT fence stays")]
    DisableMitFenceUnconfirmed,

    #[error("Enable authority expired before hardware transmit")]
    EnableAuthorityExpired,

    #[error(
        "Hardware fault: joint {} pre-enable freshen failed: no fresh measured position within {} ms (needs fresh stationary feedback: fresh false)",
        joint + 1,
        ENABLE_FRESHEN_TIMEOUT.as_millis()
    )]
    EnableFreshenTimeout { joint: usize },

    #[error(
        "Hardware fault: joint {} pre-enable freshen refused: needs fresh stationary feedback with torque off (fresh true, still {still}, torque off {off}, status {status}); capped operation unavailable",
        joint + 1
    )]
    EnableFreshenUnsafeGripper {
        joint: usize,
        still: bool,
        off: bool,
        status: u8,
    },

    #[error("{}", format_partial_disable(*reason, *applied_mask, *uncertain_mask, *remaining_mask, *dof))]
    PartialDisable {
        reason: PartialDisableReason,
        applied_mask: u64,
        uncertain_mask: u64,
        remaining_mask: u64,
        dof: u8,
    },

    #[error(
        "Hardware fault: joint {} watchdog continuity abort: no control frame transmitted for {} ms during enable (fail-closed before Damiao TIMEOUT expiry)",
        joint + 1,
        age_ms
    )]
    WatchdogContinuityAbort { joint: usize, age_ms: u64 },
}

/// Reason a multi-tick torque-disable sequence aborted after dispatching one or more motors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PartialDisableReason {
    Estop,
    Stopped,
    LeaseLost,
    DeadlineExpired,
    MotionBeyondRest { joint: u8 },
    TransportError,
}

fn write_joint_mask_list(f: &mut std::fmt::Formatter<'_>, mask: u64, dof: u8) -> std::fmt::Result {
    f.write_str("[")?;
    let mut first = true;
    let limit = usize::from(dof).min(64);
    for i in 0..limit {
        if (mask & (1u64 << i)) != 0 {
            if !first {
                f.write_str(", ")?;
            }
            first = false;
            write!(f, "J{}", i + 1)?;
        }
    }
    f.write_str("]")
}

struct PartialDisableDisplay {
    reason: PartialDisableReason,
    applied_mask: u64,
    uncertain_mask: u64,
    remaining_mask: u64,
    dof: u8,
}

impl std::fmt::Display for PartialDisableDisplay {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.reason {
            PartialDisableReason::Estop => f.write_str("Torque disable aborted (E-stop mid-sequence); applied ")?,
            PartialDisableReason::Stopped => f.write_str("Torque disable aborted (stop mid-sequence); applied ")?,
            PartialDisableReason::LeaseLost => f.write_str("Torque disable aborted (lease lost mid-sequence); applied ")?,
            PartialDisableReason::DeadlineExpired => f.write_str("Torque disable aborted (deadline expired mid-sequence); applied ")?,
            PartialDisableReason::MotionBeyondRest { joint } => {
                write!(f, "Torque disable aborted (J{} moved beyond rest tolerance); applied ", usize::from(joint) + 1)?;
            }
            PartialDisableReason::TransportError => f.write_str("Torque disable aborted (transport error mid-sequence); applied ")?,
        }
        write_joint_mask_list(f, self.applied_mask, self.dof)?;
        f.write_str(", uncertain ")?;
        write_joint_mask_list(f, self.uncertain_mask, self.dof)?;
        f.write_str(", not attempted ")?;
        write_joint_mask_list(f, self.remaining_mask, self.dof)
    }
}

fn format_partial_disable(
    reason: PartialDisableReason,
    applied_mask: u64,
    uncertain_mask: u64,
    remaining_mask: u64,
    dof: u8,
) -> PartialDisableDisplay {
    PartialDisableDisplay {
        reason,
        applied_mask,
        uncertain_mask,
        remaining_mask,
        dof,
    }
}

/// Maximum feedback age accepted at the transmit choke point for proving the arm is at
/// the rest pose before transmitting `DisableRequested` while stopped.
pub const STOPPED_DISABLE_FEEDBACK_MAX_AGE: Duration = Duration::from_millis(100);

/// Single bounded total lifetime of a `DisableRequested` request while stopped, checked
/// at send time in the transmit choke point from the request's `started_at`.
pub const STOPPED_DISABLE_REQUEST_LIFETIME: Duration = Duration::from_secs(1);

/// Exhaustive reasons that authorize a protective torque disable bypassing the stopped
/// rest-pose rule and 1 s request lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisableProtectiveReason {
    /// Over-temperature protection (`StopPolicy::ThermalTrip`).
    Thermal,
    /// Actual process exit / panic / forced teardown disable.
    ProcessExit,
}

/// Intent of a hardware torque-disable operation, enforced at the driver transmit choke point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisableKind {
    /// User, program, operational TorqueOff, MIT recovery, or fault-clear disable: unconditionally
    /// gated at send time in EVERY safety state (operational and stopped alike) by the K=3
    /// rest-pose gate from fresh (`<= 100 ms`) feedback plus the single 1 s request lifetime from
    /// `started_at`.
    DisableRequested {
        /// Request start time on the driver's clock (`ArmDriver::clock_now`).
        started_at: Instant,
    },
    /// Protective disable exempt from the rest-pose gate and 1 s request lifetime:
    /// used ONLY by `Thermal` and `ProcessExit`.
    DisableProtective {
        reason: DisableProtectiveReason,
    },
}

/// Zero-allocation violation returned by [`RestPoseEnvelope`] checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RestEnvelopeViolation {
    NoRestingPoseConfigured,
    InvalidOrMissingFeedback,
    MissingVelocityFeedback,
    MissingTorqueFeedback,
    MissingLoadFeedback,
    JointOutsideTolerance {
        joint: usize,
        position: f32,
        rest: f32,
        tolerance: f32,
    },
    TotalDeviationExceeded {
        total: f32,
        max_total: f32,
    },
    JointMoving {
        joint: usize,
        velocity: f32,
        max_velocity: f32,
    },
    SupportTorqueExceeded {
        joint: usize,
        torque: f32,
        max_torque: f32,
    },
    SupportLoadExceeded {
        joint: usize,
        load: f32,
        max_load: f32,
    },
}

/// Canonical zero-allocation rest-pose envelope derived from `ArmConfig::resting_pose`
/// (per-joint `position_tolerances`, aggregate `max_total_deviation`, per-joint `max_velocity`,
/// `support_torque_limits`, `support_load_limits`, and capability fail-closed checks).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RestPoseEnvelope {
    pub has_resting_pose: bool,
    pub policy_valid: bool,
    pub arm_joints: [usize; crate::rt_core::mailbox::MAX_DOF],
    pub arm_joints_len: usize,
    pub rest_positions: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub position_tolerances: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub max_total_deviation: f32,
    pub max_velocities: [f32; crate::rt_core::mailbox::MAX_DOF],
    /// Per-joint support torque ceiling (N·m); `f32::INFINITY` means no limit on that joint.
    pub support_torque_limits: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub has_support_torque_limits: bool,
    /// Per-joint support load ceiling (normalized fraction); `f32::INFINITY` means no limit.
    pub support_load_limits: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub has_support_load_limits: bool,
    pub feedback_max_age: Duration,
}

impl RestPoseEnvelope {
    pub fn from_config(config: &crate::model::ArmConfig) -> Self {
        let mut arm_joints = [0usize; crate::rt_core::mailbox::MAX_DOF];
        let mut arm_joints_len = 0usize;
        let gripper = config.gripper_index();
        for j in 0..config.dof {
            if gripper == Some(j) {
                continue;
            }
            if arm_joints_len < arm_joints.len() {
                arm_joints[arm_joints_len] = j;
                arm_joints_len += 1;
            }
        }
        let mut rest_positions = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let rest = config.resting_positions();
        for (i, &v) in rest.iter().enumerate().take(rest_positions.len()) {
            rest_positions[i] = v;
        }
        let Some(rp) = config.resting_pose.as_ref() else {
            return Self {
                has_resting_pose: false,
                policy_valid: false,
                arm_joints,
                arm_joints_len,
                rest_positions,
                position_tolerances: [0.0; crate::rt_core::mailbox::MAX_DOF],
                max_total_deviation: 0.0,
                max_velocities: [0.0; crate::rt_core::mailbox::MAX_DOF],
                support_torque_limits: [f32::INFINITY; crate::rt_core::mailbox::MAX_DOF],
                has_support_torque_limits: false,
                support_load_limits: [f32::INFINITY; crate::rt_core::mailbox::MAX_DOF],
                has_support_load_limits: false,
                feedback_max_age: STOPPED_DISABLE_FEEDBACK_MAX_AGE,
            };
        };
        let mut policy_valid = arm_joints_len > 0
            && rest.len() >= config.dof
            && rp.max_total_deviation.is_finite()
            && rp.max_total_deviation > 0.0;
        let mut position_tolerances = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let mut max_velocities = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        for &j in &arm_joints[..arm_joints_len] {
            if j >= crate::rt_core::mailbox::MAX_DOF || !rest_positions[j].is_finite() {
                policy_valid = false;
                continue;
            }
            let tol = rp.position_tolerances.get(j).copied().unwrap_or(f32::NAN);
            if !tol.is_finite() || tol <= 0.0 {
                policy_valid = false;
            } else {
                position_tolerances[j] = tol;
            }
            let vmax = rp.max_velocity_of(j);
            if !vmax.is_finite() || vmax <= 0.0 {
                policy_valid = false;
            } else {
                max_velocities[j] = vmax;
            }
        }
        let mut support_torque_limits = [f32::INFINITY; crate::rt_core::mailbox::MAX_DOF];
        let mut has_support_torque_limits = false;
        for &(j, lim) in &rp.support_torque_limits {
            has_support_torque_limits = true;
            if j >= crate::rt_core::mailbox::MAX_DOF || !lim.is_finite() || lim < 0.0 {
                policy_valid = false;
            } else {
                support_torque_limits[j] = support_torque_limits[j].min(lim);
            }
        }
        let mut support_load_limits = [f32::INFINITY; crate::rt_core::mailbox::MAX_DOF];
        let mut has_support_load_limits = false;
        for &(j, lim) in &rp.support_load_limits {
            has_support_load_limits = true;
            if j >= crate::rt_core::mailbox::MAX_DOF || !lim.is_finite() || lim < 0.0 {
                policy_valid = false;
            } else {
                support_load_limits[j] = support_load_limits[j].min(lim);
            }
        }
        let feedback_max_age = if rp.feedback_max_age_ms == 0 {
            STOPPED_DISABLE_FEEDBACK_MAX_AGE
        } else {
            Duration::from_millis(rp.feedback_max_age_ms).min(STOPPED_DISABLE_FEEDBACK_MAX_AGE)
        };
        Self {
            has_resting_pose: true,
            policy_valid,
            arm_joints,
            arm_joints_len,
            rest_positions,
            position_tolerances,
            max_total_deviation: rp.max_total_deviation,
            max_velocities,
            support_torque_limits,
            has_support_torque_limits,
            support_load_limits,
            has_support_load_limits,
            feedback_max_age,
        }
    }

    #[inline]
    pub fn arm_joint_indices(&self) -> &[usize] {
        &self.arm_joints[..self.arm_joints_len]
    }

    #[inline]
    pub fn arm_mask(&self) -> u32 {
        let mut mask = 0u32;
        for &j in self.arm_joint_indices() {
            if j < 32 {
                mask |= 1u32 << j;
            }
        }
        mask
    }

    #[inline]
    pub fn is_arm_joint(&self, joint: usize) -> bool {
        self.arm_joints[..self.arm_joints_len].contains(&joint)
    }

    /// Returns a copy with `rest_positions[i]` shifted into motor coordinates (`rest + offset`).
    pub fn with_motor_offsets(&self, offsets: &[f32]) -> Self {
        let mut out = *self;
        for (i, slot) in out.rest_positions.iter_mut().enumerate() {
            let o = offsets.get(i).copied().unwrap_or(0.0);
            if o != 0.0 {
                *slot += o;
            }
        }
        out
    }

    #[inline]
    pub fn check_capabilities(&self, caps: DriverCapabilities) -> Result<(), RestEnvelopeViolation> {
        if !self.has_resting_pose {
            return Err(RestEnvelopeViolation::NoRestingPoseConfigured);
        }
        if !self.policy_valid || self.arm_joints_len == 0 {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        if !caps.velocity_feedback {
            return Err(RestEnvelopeViolation::MissingVelocityFeedback);
        }
        if self.has_support_torque_limits && !caps.torque_feedback {
            return Err(RestEnvelopeViolation::MissingTorqueFeedback);
        }
        if self.has_support_load_limits && !caps.load_feedback {
            return Err(RestEnvelopeViolation::MissingLoadFeedback);
        }
        Ok(())
    }

    /// Evaluates one arm joint against per-joint tolerance, velocity limit, support torque limit,
    /// and support load limit, returning its absolute position deviation on success.
    #[inline]
    pub fn check_joint(
        &self,
        joint: usize,
        state: &JointState,
        caps: DriverCapabilities,
        load: Option<f32>,
    ) -> Result<f32, RestEnvelopeViolation> {
        self.check_capabilities(caps)?;
        if joint >= crate::rt_core::mailbox::MAX_DOF {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        let rest = self.rest_positions[joint];
        let tol = self.position_tolerances[joint];
        if !state.position.is_finite() || !rest.is_finite() || !tol.is_finite() || tol <= 0.0 {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        let dev = (state.position - rest).abs();
        if !dev.is_finite() || dev > tol {
            return Err(RestEnvelopeViolation::JointOutsideTolerance {
                joint,
                position: state.position,
                rest,
                tolerance: tol,
            });
        }
        let vmax = self.max_velocities[joint];
        if !state.velocity.is_finite() || !vmax.is_finite() || vmax <= 0.0 {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        if state.velocity.abs() > vmax {
            return Err(RestEnvelopeViolation::JointMoving {
                joint,
                velocity: state.velocity,
                max_velocity: vmax,
            });
        }
        let tlim = self.support_torque_limits[joint];
        if tlim.is_finite() {
            if !state.torque.is_finite() {
                return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
            }
            if state.torque.abs() > tlim {
                return Err(RestEnvelopeViolation::SupportTorqueExceeded {
                    joint,
                    torque: state.torque,
                    max_torque: tlim,
                });
            }
        }
        let llim = self.support_load_limits[joint];
        if llim.is_finite() {
            let Some(ld) = load else {
                return Err(RestEnvelopeViolation::MissingLoadFeedback);
            };
            if !ld.is_finite() {
                return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
            }
            if ld.abs() > llim {
                return Err(RestEnvelopeViolation::SupportLoadExceeded {
                    joint,
                    load: ld,
                    max_load: llim,
                });
            }
        }
        Ok(dev)
    }

    /// Evaluates a whole-arm sample (`arm_states[k]` matches `arm_joint_indices()[k]`), checking
    /// capabilities, per-joint position/velocity/torque/load, and aggregate `max_total_deviation`.
    pub fn check_arm_sample(
        &self,
        arm_states: &[JointState],
        caps: DriverCapabilities,
        arm_loads: Option<&[f32]>,
    ) -> Result<(), RestEnvelopeViolation> {
        self.check_capabilities(caps)?;
        if arm_states.len() < self.arm_joints_len {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        let mut total_dev = 0.0f32;
        for (pos_idx, &joint) in self.arm_joint_indices().iter().enumerate() {
            let load = arm_loads.and_then(|l| l.get(pos_idx).copied());
            let dev = self.check_joint(joint, &arm_states[pos_idx], caps, load)?;
            total_dev += dev;
        }
        if !total_dev.is_finite() || total_dev > self.max_total_deviation {
            return Err(RestEnvelopeViolation::TotalDeviationExceeded {
                total: total_dev,
                max_total: self.max_total_deviation,
            });
        }
        Ok(())
    }
}

/// Driver-side stopped-disable policy injected by the supervisor so every driver transmit
/// choke point enforces Rule A′ at send time without locks or heap allocations.
#[derive(Clone, Debug)]
pub struct StoppedDisableGate {
    /// Atomic safety-stopped signal (`SafetyState::is_stopped() || has_latched_fault()`).
    pub safety_stopped: Arc<AtomicBool>,
    /// Whether the active profile has a calibrated `resting_pose` configured.
    pub has_resting_pose: bool,
    /// Arm joint indices checked by Rule A′ (excluding the gripper), inline up to `MAX_DOF`.
    pub arm_joints: [usize; crate::rt_core::mailbox::MAX_DOF],
    pub arm_joints_len: usize,
    /// Rest pose positions indexed by joint index (shifted into motor coordinates by
    /// `ZeroOffsetDriver` for hardware drivers whose internal cache is in raw motor space).
    pub rest_positions: [f32; crate::rt_core::mailbox::MAX_DOF],
    /// Per-joint tolerance around `rest_positions` (rad).
    pub rest_pose_tolerance_rad: f32,
}

impl StoppedDisableGate {
    #[inline]
    pub fn is_safety_stopped(&self) -> bool {
        self.safety_stopped.load(Ordering::SeqCst)
    }

    #[inline]
    pub fn arm_joint_indices(&self) -> &[usize] {
        &self.arm_joints[..self.arm_joints_len]
    }

    /// Returns a copy with `rest_positions[i]` shifted into motor coordinates (`rest + offset`)
    /// so inner drivers comparing raw cached motor positions match calibrated joint-space rest.
    pub fn with_motor_offsets(&self, offsets: &[f32]) -> Self {
        let mut out = self.clone();
        for (i, slot) in out.rest_positions.iter_mut().enumerate() {
            let o = offsets.get(i).copied().unwrap_or(0.0);
            if o != 0.0 {
                *slot += o;
            }
        }
        out
    }

    #[inline]
    pub fn is_arm_joint(&self, joint: usize) -> bool {
        self.arm_joints[..self.arm_joints_len].contains(&joint)
    }

    #[inline]
    pub fn joint_at_rest(&self, joint: usize, position: f32) -> bool {
        if !self.has_resting_pose
            || !self.rest_pose_tolerance_rad.is_finite()
            || self.rest_pose_tolerance_rad <= 0.0
            || joint >= self.rest_positions.len()
        {
            return false;
        }
        let rest = self.rest_positions[joint];
        position.is_finite() && rest.is_finite() && (position - rest).abs() <= self.rest_pose_tolerance_rad
    }

    /// True when `position` satisfies the rest-pose predicate for motor `joint`:
    /// - Arm joints (`is_arm_joint(joint)`, J1–J6): finite position within
    ///   `rest_pose_tolerance_rad` of `rest_positions[joint]`.
    /// - Non-arm motors (e.g., J7 gripper): excluded from the rest-pose disable gate
    ///   (`evaluate_rest_pose_gate` checks `arm_joint_indices()` only); this helper still treats
    ///   any finite jaw position as rest when queried directly.
    #[inline]
    pub fn motor_at_rest(&self, joint: usize, position: f32) -> bool {
        if self.is_arm_joint(joint) {
            self.joint_at_rest(joint, position)
        } else {
            self.has_resting_pose && position.is_finite()
        }
    }

    /// Evaluates Rule A′ pose check against fresh arm-joint positions matching `arm_joint_indices()`.
    #[inline]
    pub fn check_positions(&self, positions: &[f32]) -> bool {
        if !self.has_resting_pose
            || !self.rest_pose_tolerance_rad.is_finite()
            || self.rest_pose_tolerance_rad <= 0.0
            || self.arm_joints_len == 0
            || positions.len() < self.arm_joints_len
        {
            return false;
        }
        for (&joint_idx, &pos) in self
            .arm_joints[..self.arm_joints_len]
            .iter()
            .zip(positions.iter())
        {
            if joint_idx >= self.rest_positions.len() {
                return false;
            }
            let rest = self.rest_positions[joint_idx];
            if !pos.is_finite()
                || !rest.is_finite()
                || (pos - rest).abs() > self.rest_pose_tolerance_rad
            {
                return false;
            }
        }
        true
    }
}

impl ArmDriverError {
    /// Writes this error's exact `Display` output into `out` without heap allocation.
    ///
    /// Lives alongside [`ArmDriverError`] and delegates to its `Display` implementation so every
    /// variant (including future variants) renders identically to API/log text without a second
    /// match table to keep in sync.
    pub fn write_bounded<const N: usize>(&self, out: &mut crate::safety::BoundedText<N>) {
        match self {
            Self::Transport(TransportError::Io(io_err)) => {
                if let Some(code) = io_err.raw_os_error() {
                    let _ = core::fmt::write(
                        out,
                        format_args!(
                            "Transport error: I/O error: {}",
                            crate::transport::format_os_error(Some(code), io_err.kind())
                        ),
                    );
                    return;
                }
                let _ = core::fmt::write(out, format_args!("{self}"));
            }
            _ => {
                let _ = core::fmt::write(out, format_args!("{self}"));
            }
        }
    }

    /// Converts this error into a bounded, allocation-free [`crate::safety::ClearFaultDriverError`]
    /// whose off-thread `Display` output matches [`ArmDriverError`]'s `Display` verbatim.
    pub fn to_clear_fault_error(&self) -> crate::safety::ClearFaultDriverError {
        use crate::safety::{BoundedText, ClearFaultDriverError as C};
        match self {
            Self::Transport(TransportError::Timeout) => C::TransportTimeout,
            Self::Transport(TransportError::WouldBlock) => C::TransportWouldBlock,
            Self::Transport(TransportError::NotOpen) => C::TransportNotOpen,
            Self::Transport(TransportError::ChecksumMismatch { expected, actual }) => {
                C::TransportChecksumMismatch { expected: *expected, actual: *actual }
            }
            Self::Transport(TransportError::FrameTooShort { expected, actual }) => {
                C::TransportFrameTooShort { expected: *expected, actual: *actual }
            }
            Self::JointCountMismatch { expected, actual } => {
                C::JointCountMismatch { expected: *expected, actual: *actual }
            }
            Self::Timeout(id) => C::JointTimeout(*id),
            Self::EstopInhibited => C::EstopInhibited,
            Self::Protocol(s) => C::Protocol(BoundedText::new(s)),
            Self::ProtocolStatic(s) => C::Protocol(BoundedText::new(s)),
            Self::HardwareFault(s) => C::HardwareFault(BoundedText::new(s)),
            other => {
                let mut buf = BoundedText::empty();
                other.write_bounded(&mut buf);
                C::Formatted(buf)
            }
        }
    }
}

/// Outcome of a bounded target write ([`ArmDriver::write_joint_targets_bounded`]) or pending
/// queue drain ([`DamiaoArmDriver::drain_pending_tx`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxBatchOutcome {
    /// Every frame of the batch (and any carried-over pending frames) was transmitted and flushed
    /// with zero expired or deferred frames.
    Complete,
    /// Queue backpressure (`WouldBlock` / `ENOBUFS`) or the per-tick TX budget stopped the pass;
    /// `pending` fresh frames remain queued for the next tick. Callers must not treat this as
    /// accepted/completed motion output.
    Deferred { pending: usize },
    /// One or more queued frames expired (`age >= frame_max_age`) and were dropped instead of
    /// being transmitted; `pending` fresher frames (if any) remain queued. Never reported as
    /// `Complete`.
    Expired { dropped: usize, pending: usize },
}

/// Default maximum CAN transmit attempts started in one tick (shared across RX recovery/refresh,
/// J7 handshake TX, and target writes; safety disable / fault-clear frames are exempt).
pub const DAMIAO_TX_MAX_FRAMES: usize = 16;
/// Default cutoff elapsed time for starting new CAN transmit attempts in one tick (and any
/// non-no-op transport `flush()`). An in-flight `transmit()` started before this cutoff may
/// complete after it.
///
/// Sized from real SG2002 B601-DM measurements (`qual-smoke-20261124T000133Z`, `1.6.0-dev11` /
/// `df7487d`, `can0` `mcp251xfd` over SPI at 1 Mbit/s, `SCHED_FIFO` 45, ERROR-ACTIVE, `berr 0/0`,
/// `bus-off 0`):
/// - `tx_us`: p50 3.915 ms, p99 8.123 ms, max 13.383 ms
/// - `tx.send_us` (1000-tick window): p50 3.622 ms, p99 7.763 ms, max 13.184 ms
///   (`send_cpu_us`: p50 0.593 ms, p99 0.757 ms, max 1.259 ms)
/// - `tx.frame_max_us`: p50 1.058 ms, p99 6.104 ms, window max 11.554 ms
///   (`max_tx` peak frame 11.381 ms)
/// - `max_tick`: 7 target frames in `tx_send_us` 3.114 ms (`tx_frame_max_us` 0.994 ms)
///
/// The previous 5 ms cutoff deferred healthy 7-motor + refresh batches under normal SPI
/// preemption (`SCHED_FIFO` 45 vs SPI IRQ 50). 10 ms is a frame-start cutoff sized for the
/// common 7-target + 1-refresh case (~8 ms with margin inside the 20 ms release period); an
/// isolated >10 ms in-flight SPI tail completes cleanly and defers any remaining unstarted
/// frames to the next tick (bounded by `DAMIAO_TX_FRAME_MAX_AGE` = 45 ms). Overridable per
/// profile via `ArmConfig::tx_budget_ms`.
pub const DAMIAO_TX_MAX_DURATION: Duration = Duration::from_millis(10);
/// Publication margin reserved at the end of a control release when bounding the per-tick CAN TX
/// start-cutoff (`tx_deadline = min(first_tx + tx_budget, release_deadline - margin)`).
///
/// Measured on SG2002 B601-DM (`qual-smoke-20261124T000133Z`, `1.6.0-dev11`, `SCHED_FIFO` 45,
/// 1000-tick window): `finish_us` p50 7 µs / p99 298 µs, `obs_us` p50 751 µs / p99 1,257 µs,
/// `publish_us` p50 59 µs / p99 116 µs (combined p50 0.817 ms, p99 1.671 ms → 2 ms margin).
pub const DAMIAO_TX_RELEASE_PUBLISH_MARGIN: Duration = Duration::from_millis(2);
/// Default inclusive maximum age of a queued target frame before it is dropped as stale
/// (`age >= frame_max_age` drops).
pub const DAMIAO_TX_FRAME_MAX_AGE: Duration = Duration::from_millis(45);
/// Fixed inline capacity of the Damiao driver's pending CAN TX queue (zero heap allocation;
/// holds up to 16 dual-mode joints).
pub const DAMIAO_PENDING_TX_CAPACITY: usize = 32;

/// Per-tick CAN transmit budget for [`DamiaoArmDriver`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxBudget {
    /// Maximum CAN transmit attempts started in one tick.
    pub max_frames: usize,
    /// Cutoff elapsed time for starting new CAN transmit attempts in one tick (not a syscall
    /// interrupt: the final in-flight transmit or flush may finish past this duration).
    pub max_duration: Duration,
    /// Inclusive maximum age of a queued motion frame before expiry (`age >= frame_max_age`).
    pub frame_max_age: Duration,
}

impl Default for TxBudget {
    fn default() -> Self {
        Self {
            max_frames: DAMIAO_TX_MAX_FRAMES,
            max_duration: DAMIAO_TX_MAX_DURATION,
            frame_max_age: DAMIAO_TX_FRAME_MAX_AGE,
        }
    }
}

/// Message of the error `write_joint_targets` returns when the E-stop gate stopped the
/// batch (an E-stop request arrived during the transmit; the tick applies it at once).
pub const ESTOP_INHIBITED: &str = "E-stop requested during the target batch; remaining frames not sent";

/// Universal robotic arm hardware driver trait
/// Name of a Damiao feedback state code that reports a fault (8 and above); None for
/// the normal states (0 disabled, 1 enabled).
/// The error is the E-stop gate's refusal ([`ESTOP_INHIBITED`]).
pub fn is_estop_inhibited(e: &ArmDriverError) -> bool {
    matches!(e, ArmDriverError::EstopInhibited)
        || matches!(e, ArmDriverError::Protocol(m) if m == ESTOP_INHIBITED)
        || matches!(e, ArmDriverError::ProtocolStatic(m) if *m == ESTOP_INHIBITED)
}

pub fn damiao_fault_name(code: u8) -> Option<&'static str> {
    Some(match code {
        0..=7 => return None,
        8 => "Overvoltage",
        9 => "Undervoltage",
        0xA => "Overcurrent",
        0xB => "MOS Overtemperature",
        0xC => "Rotor Overtemperature",
        0xD => "CAN Communication Loss",
        0xE => "Overload",
        _ => "Motor Hardware Fault",
    })
}

/// Damiao enable handshake: how long to wait for every motor to report state 1, and when to resend the
/// enable frame to motors not yet confirmed.
pub const DAMIAO_ENABLE_CONFIRM: Duration = Duration::from_millis(150);
/// Resend times of the enable frame to motors not yet confirmed.
const DAMIAO_ENABLE_RETRY_AT: [Duration; 2] = [Duration::from_millis(25), Duration::from_millis(75)];
/// Number of bounded `CMD_DISABLE` transmit passes sent per accepted Damiao disable (initial +
/// 2 repeats within the single 1 s request lifetime; no 150 ms early-abort confirmation deadline).
pub const DAMIAO_DISABLE_REPEATS: u8 = 3;
/// Spacing between bounded `CMD_DISABLE` repeats within the 1 s request lifetime.
pub const DAMIAO_DISABLE_REPEAT_INTERVAL: Duration = Duration::from_millis(20);
/// Causal settle window inside the rest-pose gate for CAN drivers (Damiao, RobStride): after a
/// motion command or enable write returns from `transmit()`, frames whose kernel/transport receive
/// time is not strictly greater than `write_done + TORQUE_CAUSAL_SETTLE_WINDOW` are never evidence
/// for the rest-pose gate.
pub const TORQUE_CAUSAL_SETTLE_WINDOW: Duration = Duration::from_millis(20);
/// Number of consecutive agreeing causal samples (distinct control releases) required before
/// `"at rest pose"` is confirmed by the rest-pose gate. A single sample never confirms.
pub const EVIDENCE_WINDOW_SAMPLES: u8 = 3;
/// Minimum time span between the 1st and K-th causal sample of the rest-pose evidence window
/// (spanning at least 2 control ticks at 50 Hz = 20 ms; prevents same-tick bursts from confirming).
pub const EVIDENCE_WINDOW_MIN_SPAN: Duration = Duration::from_millis(20);
/// Spacing between read-only causal status probes while awaiting the rest-pose gate.
const EVIDENCE_PROBE_INTERVAL: Duration = Duration::from_millis(10);
/// Time bound of one Damiao receive pass (with at most 64 frames).
pub const DAMIAO_RX_PASS: Duration = Duration::from_millis(5);
/// Maximum age for Damiao joint feedback to still be considered valid.
const DAMIAO_FEEDBACK_VALID_WINDOW: Duration = Duration::from_millis(250);

/// Zero-allocation per-pass rest compliance check on not-yet-disabled arm joints once K=3 rest
/// evidence was established before the first disable frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RemainingRestStatus {
    AllAtRest,
    NeedFreshFeedback,
    MovedBeyondRest { joint: usize },
}

/// Zero-allocation status of a driver's K=3 causal rest-pose evidence window (S2 / L1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestPoseGateStatus {
    /// Completed RX drain and every arm joint has K=3 consecutive causal samples spanning >= 2
    /// control ticks within the rest-pose tolerance.
    Confirmed,
    /// No arm joint has been observed outside the rest pose; confirmation is waiting ONLY on
    /// completing an exhausted RX drain / poisoned line drain OR accumulating the remaining
    /// K=3 consecutive causal rest-pose samples across >= 2 control ticks. Retryable within
    /// the 1 s stopped-disable request lifetime (L1).
    PendingDrainOrWindow,
    /// RX drain is complete and no arm joint disagrees with rest, yet at least one arm joint
    /// lacks fresh (<= 100 ms) feedback (silent/stale bus).
    StaleOrMissing,
    /// Missing rest-pose configuration, non-finite feedback, or a real non-rest pose was observed.
    RefusedNonRest,
}

/// Result of feeding one agreeing rest-pose sample into [`CausalWindow`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::driver) enum WindowRecord {
    Accepted,
    IgnoredOlder,
    OffsetDrifted,
}

/// Fixed capacity for distinct-release timestamps tracked inside [`CausalWindow`] (zero-alloc).
const CAUSAL_WINDOW_CAP: usize = 32;

/// Zero-allocation K=3 consecutive causal rest-pose evidence accumulator shared across all drivers.
///
/// Confirmation requires at least `EVIDENCE_WINDOW_SAMPLES` (3) **distinct control releases**
/// whose timestamps ALL lie within `max_age` of `now`, spanning at least
/// `EVIDENCE_WINDOW_MIN_SPAN` (20 ms) from the oldest still-fresh sample to the newest sample.
/// Multiple queued frames within the same control release update the current release's timestamp
/// without incrementing the distinct-release count. Any disagreeing sample, gap `> max_gap`, or
/// `CLOCK_REALTIME - CLOCK_MONOTONIC` offset change `> 1 ms` resets the window.
#[derive(Clone, Copy, Debug)]
struct CausalWindow {
    len: u8,
    samples: [Option<Instant>; CAUSAL_WINDOW_CAP],
    last_release: u64,
    anchor_offset_ns: Option<i128>,
}

impl Default for CausalWindow {
    fn default() -> Self {
        Self {
            len: 0,
            samples: [None; CAUSAL_WINDOW_CAP],
            last_release: 0,
            anchor_offset_ns: None,
        }
    }
}

impl CausalWindow {
    #[inline]
    fn reset(&mut self) {
        *self = Self::default();
    }

    #[inline]
    fn last_rx(&self) -> Option<Instant> {
        self.len.checked_sub(1).and_then(|i| self.samples[usize::from(i)])
    }

    #[inline]
    fn record_agree(
        &mut self,
        rx_at: Instant,
        release_id: u64,
        max_gap: Duration,
        offset_ns: Option<i128>,
    ) -> WindowRecord {
        if self.len > 0 {
            match (self.anchor_offset_ns, offset_ns) {
                (Some(anchor), Some(cur))
                    if (cur - anchor).abs() > MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS =>
                {
                    self.reset();
                    return WindowRecord::OffsetDrifted;
                }
                (Some(_), None) | (None, Some(_)) => {
                    self.reset();
                    return WindowRecord::OffsetDrifted;
                }
                _ => {}
            }
        }
        if self.last_rx().is_some_and(|prev| rx_at < prev) {
            return WindowRecord::IgnoredOlder;
        }
        if self.len == 0
            || self
                .last_rx()
                .is_some_and(|prev| rx_at.saturating_duration_since(prev) > max_gap)
        {
            self.samples = [None; CAUSAL_WINDOW_CAP];
            self.samples[0] = Some(rx_at);
            self.len = 1;
            self.last_release = release_id;
            self.anchor_offset_ns = offset_ns;
        } else if release_id == self.last_release {
            // Same control release: multiple queued samples never count as > 1 tick.
            self.samples[usize::from(self.len - 1)] = Some(rx_at);
        } else {
            // Evict any prefix samples already older than `max_gap` relative to `rx_at`:
            // timestamps are monotonically non-decreasing, so aged-out entries can never be fresh.
            let len = usize::from(self.len);
            let mut keep_from = 0usize;
            while keep_from < len {
                if self.samples[keep_from]
                    .is_some_and(|ts| rx_at.saturating_duration_since(ts) > max_gap)
                {
                    keep_from += 1;
                } else {
                    break;
                }
            }
            if keep_from > 0 {
                let remaining = len - keep_from;
                for i in 0..remaining {
                    self.samples[i] = self.samples[keep_from + i];
                }
                for i in remaining..len {
                    self.samples[i] = None;
                }
                self.len = remaining as u8;
            }
            // If > CAUSAL_WINDOW_CAP distinct releases arrived inside `max_gap`, drop an interior
            // entry (`samples[1]`) so the oldest fresh timestamp (`samples[0]`) and all newest
            // entries remain exact without falsely shrinking the span.
            if usize::from(self.len) == CAUSAL_WINDOW_CAP {
                for i in 1..(CAUSAL_WINDOW_CAP - 1) {
                    self.samples[i] = self.samples[i + 1];
                }
                self.samples[CAUSAL_WINDOW_CAP - 1] = None;
                self.len -= 1;
            }
            let idx = usize::from(self.len);
            self.samples[idx] = Some(rx_at);
            self.len += 1;
            self.last_release = release_id;
        }
        WindowRecord::Accepted
    }

    #[inline]
    fn record_disagree(&mut self) {
        self.reset();
    }

    #[inline]
    fn is_confirmed(&self, now: Instant, max_age: Duration) -> bool {
        let len = usize::from(self.len);
        if len < usize::from(EVIDENCE_WINDOW_SAMPLES) {
            return false;
        }
        let Some(last) = self.samples[len - 1] else {
            return false;
        };
        if last > now || now.saturating_duration_since(last) > max_age {
            return false;
        }
        let mut first_fresh_idx = None;
        for i in 0..len {
            if let Some(ts) = self.samples[i] {
                if ts <= now && now.saturating_duration_since(ts) <= max_age {
                    first_fresh_idx = Some(i);
                    break;
                }
            }
        }
        let Some(start) = first_fresh_idx else {
            return false;
        };
        let fresh_count = len - start;
        let Some(first_fresh) = self.samples[start] else {
            return false;
        };
        fresh_count >= usize::from(EVIDENCE_WINDOW_SAMPLES)
            && last.saturating_duration_since(first_fresh) >= EVIDENCE_WINDOW_MIN_SPAN
    }
}

/// Whole-arm K=3 causal confirmation window shared by CAN drivers (`DamiaoArmDriver`,
/// `RobStrideArmDriver`). Supports both simultaneous and staggered multi-release updates while
/// requiring every arm joint to agree on the full [`RestPoseEnvelope`] (including aggregate
/// `max_total_deviation`, per-joint velocity, and support torque) within `env.feedback_max_age`
/// inter-axis skew before crediting a round toward K=3. Zero heap allocations.
#[derive(Clone, Copy, Debug)]
pub(crate) struct WholeArmRestWindow {
    window: CausalWindow,
    round_seen_mask: u32,
    round_oldest_rx: Option<Instant>,
    round_newest_rx: Option<Instant>,
    round_offset_ns: Option<i128>,
    last_agree_rx: [Option<Instant>; crate::rt_core::mailbox::MAX_DOF],
}

impl Default for WholeArmRestWindow {
    fn default() -> Self {
        Self {
            window: CausalWindow::default(),
            round_seen_mask: 0,
            round_oldest_rx: None,
            round_newest_rx: None,
            round_offset_ns: None,
            last_agree_rx: [None; crate::rt_core::mailbox::MAX_DOF],
        }
    }
}

impl WholeArmRestWindow {
    #[inline]
    pub(crate) fn reset(&mut self) {
        self.window.reset();
        self.clear_round();
        self.last_agree_rx = [None; crate::rt_core::mailbox::MAX_DOF];
    }

    #[inline]
    fn clear_round(&mut self) {
        self.round_seen_mask = 0;
        self.round_oldest_rx = None;
        self.round_newest_rx = None;
        self.round_offset_ns = None;
    }

    /// Retains only arm joints in `round_seen_mask` whose `last_agree_rx` is at least `min_rx`
    /// and matches `pose_feedback_instant`, recomputing `round_oldest_rx` / `round_newest_rx`.
    /// Prevents older queued hold replies (`IgnoredOlder` / stale skew) from discarding already-
    /// decoded newer joints in the same release before the remaining joints of that batch arrive.
    fn prune_round_older_than(
        &mut self,
        env: &RestPoseEnvelope,
        pose_feedback_instant: &[Option<Instant>],
        min_rx: Instant,
    ) {
        let mut mask = 0u32;
        let mut oldest: Option<Instant> = None;
        let mut newest: Option<Instant> = None;
        for &j in env.arm_joint_indices() {
            if j < 32 && (self.round_seen_mask & (1u32 << j)) != 0 {
                if let (Some(at), Some(cur)) = (
                    self.last_agree_rx.get(j).copied().flatten(),
                    pose_feedback_instant.get(j).copied().flatten(),
                ) {
                    if at == cur && at >= min_rx {
                        mask |= 1u32 << j;
                        oldest = Some(oldest.map_or(at, |o| o.min(at)));
                        newest = Some(newest.map_or(at, |n| n.max(at)));
                    }
                }
            }
        }
        self.round_seen_mask = mask;
        self.round_oldest_rx = oldest;
        self.round_newest_rx = newest;
        if mask == 0 {
            self.round_offset_ns = None;
        }
    }

    #[inline]
    pub(crate) fn round_seen_mask(&self) -> u32 {
        self.round_seen_mask
    }

    #[inline]
    pub(crate) fn is_confirmed(&self, now: Instant, max_age: Duration) -> bool {
        self.window.is_confirmed(now, max_age)
    }

    #[inline]
    fn offset_drifted(anchor: Option<i128>, cur: Option<i128>) -> bool {
        match (anchor, cur) {
            (Some(a), Some(c)) => (c - a).abs() > MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS,
            (Some(_), None) | (None, Some(_)) => true,
            (None, None) => false,
        }
    }

    fn eval_whole_arm_snapshot(
        &self,
        env: &RestPoseEnvelope,
        cached_states: &[JointState],
        pose_feedback_instant: &[Option<Instant>],
        feedback_queue_bound: &[Option<Instant>],
        caps: DriverCapabilities,
    ) -> Result<Option<Instant>, ()> {
        let arm_joints = env.arm_joint_indices();
        let mut states = [JointState::default(); crate::rt_core::mailbox::MAX_DOF];
        let mut min_rx: Option<Instant> = None;
        let mut max_rx: Option<Instant> = None;
        for (k, &j) in arm_joints.iter().enumerate() {
            let (Some(s), Some(t), Some(agree_t), Some(_qb)) = (
                cached_states.get(j),
                pose_feedback_instant.get(j).copied().flatten(),
                self.last_agree_rx.get(j).copied().flatten(),
                feedback_queue_bound.get(j).copied().flatten(),
            ) else {
                return Ok(None);
            };
            if agree_t != t {
                return Ok(None);
            }
            if !joint_state_valid(s, caps) {
                return Err(());
            }
            states[k] = *s;
            min_rx = Some(min_rx.map_or(t, |m| m.min(t)));
            max_rx = Some(max_rx.map_or(t, |m| m.max(t)));
        }
        let (Some(oldest_rx), Some(newest_rx)) = (min_rx, max_rx) else {
            return Ok(None);
        };
        if newest_rx.saturating_duration_since(oldest_rx) > env.feedback_max_age {
            return Ok(None);
        }
        for &j in arm_joints {
            if !feedback_queue_bound
                .get(j)
                .copied()
                .flatten()
                .is_some_and(|qb| newest_rx.saturating_duration_since(qb) <= env.feedback_max_age)
            {
                return Ok(None);
            }
        }
        if env
            .check_arm_sample(&states[..arm_joints.len()], caps, None)
            .is_err()
        {
            return Err(());
        }
        Ok(Some(oldest_rx))
    }

    #[allow(clippy::too_many_arguments)]
    pub(in crate::driver) fn observe_arm_sample(
        &mut self,
        joint: usize,
        rx_at: Instant,
        release_id: u64,
        decode_offset_ns: Option<i128>,
        env: &RestPoseEnvelope,
        cached_states: &[JointState],
        pose_feedback_instant: &[Option<Instant>],
        feedback_queue_bound: &[Option<Instant>],
        caps: DriverCapabilities,
    ) -> WindowRecord {
        let Some(st) = cached_states.get(joint) else {
            self.reset();
            return WindowRecord::Accepted;
        };
        if env.check_joint(joint, st, caps, None).is_err() {
            self.reset();
            return WindowRecord::Accepted;
        }
        if (self.round_seen_mask != 0 && Self::offset_drifted(self.round_offset_ns, decode_offset_ns))
            || (self.window.len > 0 && Self::offset_drifted(self.window.anchor_offset_ns, decode_offset_ns))
        {
            self.reset();
            return WindowRecord::OffsetDrifted;
        }
        if joint < self.last_agree_rx.len() {
            self.last_agree_rx[joint] = Some(rx_at);
        }
        // If this control release already credited a round, do NOT bleed the remaining frames of
        // the same release into `round_seen_mask` for the next round; instead keep checking the
        // whole-arm envelope and advance this release's credited timestamp if `oldest_rx` moved.
        if self.window.len > 0 && release_id == self.window.last_release {
            match self.eval_whole_arm_snapshot(
                env,
                cached_states,
                pose_feedback_instant,
                feedback_queue_bound,
                caps,
            ) {
                Ok(Some(oldest_rx)) => {
                    let rec = self.window.record_agree(
                        oldest_rx,
                        release_id,
                        env.feedback_max_age,
                        decode_offset_ns,
                    );
                    if rec == WindowRecord::OffsetDrifted {
                        self.reset();
                    }
                    return rec;
                }
                Ok(None) => return WindowRecord::Accepted,
                Err(()) => {
                    self.reset();
                    return WindowRecord::Accepted;
                }
            }
        }
        if self.round_seen_mask == 0 {
            self.round_oldest_rx = Some(rx_at);
            self.round_newest_rx = Some(rx_at);
            self.round_offset_ns = decode_offset_ns;
        } else {
            let oldest = self.round_oldest_rx.map_or(rx_at, |o| o.min(rx_at));
            let newest = self.round_newest_rx.map_or(rx_at, |n| n.max(rx_at));
            if newest.saturating_duration_since(oldest) > env.feedback_max_age {
                self.round_seen_mask = 0;
                self.round_oldest_rx = Some(rx_at);
                self.round_newest_rx = Some(rx_at);
                self.round_offset_ns = decode_offset_ns;
            } else {
                self.round_oldest_rx = Some(oldest);
                self.round_newest_rx = Some(newest);
            }
        }
        if joint < 32 {
            self.round_seen_mask |= 1u32 << joint;
        }
        let arm_mask = env.arm_mask();
        if arm_mask == 0 || (self.round_seen_mask & arm_mask) != arm_mask {
            return WindowRecord::Accepted;
        }
        let oldest_rx = match self.eval_whole_arm_snapshot(
            env,
            cached_states,
            pose_feedback_instant,
            feedback_queue_bound,
            caps,
        ) {
            Ok(Some(t)) => t,
            Ok(None) => {
                let min_keep = rx_at
                    .checked_sub(env.feedback_max_age)
                    .unwrap_or(rx_at);
                self.prune_round_older_than(env, pose_feedback_instant, min_keep);
                return WindowRecord::Accepted;
            }
            Err(()) => {
                self.reset();
                return WindowRecord::Accepted;
            }
        };
        let rec = self
            .window
            .record_agree(oldest_rx, release_id, env.feedback_max_age, decode_offset_ns);
        match rec {
            WindowRecord::OffsetDrifted => self.reset(),
            WindowRecord::IgnoredOlder => {
                let min_keep = self.window.last_rx().unwrap_or(rx_at);
                self.prune_round_older_than(env, pose_feedback_instant, min_keep);
            }
            WindowRecord::Accepted => self.clear_round(),
        }
        rec
    }
}

/// Per-joint hold status reported by measured-position hold servicing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointHoldStatus {
    /// Hold intentionally skipped by owner decision (`torque_intent == Off` or omitted from `hold_mask`).
    SkippedOff,
    /// Motor has fresh measured feedback and a verified hold mode; hold target is queued or
    /// pending transmission (not yet confirmed transmitted/flushed on the bus).
    Queued,
    /// Motor has fresh measured feedback and a verified hold mode; hold frame transmitted and
    /// flushed on the bus.
    Held,
    /// Motor feedback is missing or stale (> 100 ms), so the owner continues holding at its last
    /// captured hold target (never dropping holds while `torque_intent == On`).
    HeldStaleTarget,
    /// Motor could not be held: feedback has never been captured (missing/stale/unbounded).
    UnheldNoFreshFeedback,
    /// Motor could not be held: control mode is unverified/unavailable.
    UnheldNoVerifiedMode,
    /// Motor hold frame failed or expired at the transport boundary.
    UnheldTxFailed,
}

impl JointHoldStatus {
    #[inline]
    pub const fn short_tag(self) -> &'static str {
        match self {
            Self::SkippedOff => "skip",
            Self::Queued => "queued",
            Self::Held => "held",
            Self::HeldStaleTarget => "hold target stale",
            Self::UnheldNoFreshFeedback => "unheld(no_fresh_fb)",
            Self::UnheldNoVerifiedMode => "unheld(no_mode)",
            Self::UnheldTxFailed => "unheld(tx_err)",
        }
    }
}

/// Zero-allocation summary of one masked measured-position hold pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HoldPassReport {
    pub outcome: TxBatchOutcome,
    pub dof: usize,
    pub sent_any: bool,
    pub joint_status: [JointHoldStatus; crate::rt_core::mailbox::MAX_DOF],
}

impl HoldPassReport {
    pub fn empty(dof: usize) -> Self {
        Self {
            outcome: TxBatchOutcome::Complete,
            dof: dof.min(crate::rt_core::mailbox::MAX_DOF),
            sent_any: false,
            joint_status: [JointHoldStatus::SkippedOff; crate::rt_core::mailbox::MAX_DOF],
        }
    }
}

/// Per-joint numeric validity check for the driver's advertised feedback capabilities.
#[inline]
pub(crate) fn joint_state_valid(s: &JointState, caps: DriverCapabilities) -> bool {
    s.position.is_finite()
        && (!caps.velocity_feedback || s.velocity.is_finite())
        && (!caps.torque_feedback || s.torque.is_finite())
        && (!caps.temperature_feedback || s.temperature.is_finite())
}

/// Position-force gripper freshness status observed during the most recent bounded TX pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PosForceTxStatus {
    /// No active `PosForce` joint was checked in this pass (or pass did not run).
    #[default]
    Unobserved,
    /// Active `PosForce` joint had provably fresh (`<= 100 ms`) feedback throughout the pass.
    Fresh,
    /// Active `PosForce` joint feedback was stale (`> 100 ms` or missing receive-queue bound);
    /// a `0x307` freeze frame (or documented boot fallback when no fresh sample has been decoded
    /// since boot) was selected instead of any new target, and a `0xCC` refresh was scheduled.
    /// `fresh_gen` identifies the most recent provably fresh J7 feedback episode so a fresh RX
    /// sample arriving between two stale output passes always starts a new staleness episode.
    Stale { joint: usize, age: Option<Duration>, fresh_gen: u64 },
}

/// Boot fallback policy when an active `PosForce` J7 gripper has NEVER decoded a provably fresh
/// (`<= 100 ms`, bounded, finite) feedback sample since this `armd` process started
/// (`pf_last_fresh_position == None`).
///
/// - [`Self::NoOutputUntilFresh`]: send NO `0x307` frame to J7 until the first provably fresh
///   J7 feedback sample has been decoded (J7 has `TIMEOUT=0`, so any existing grip stays held),
///   while continuing to request `0xCC` status refreshes. Once the first fresh sample is decoded,
///   hold at that measured position (`vel_raw = 0`) with the configured `current_ceiling_raw`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PosForceBootFallback {
    NoOutputUntilFresh,
}

/// Active boot fallback when no provably fresh J7 sample has been decoded since this `armd`
/// process started.
pub const POS_FORCE_BOOT_FALLBACK: PosForceBootFallback =
    PosForceBootFallback::NoOutputUntilFresh;

/// Stop-generation and E-stop/safety epoch stamp captured when a J7 [`PosForceIntent`] is
/// produced. Every J7 intent carries this stamp; the single J7 emitter treats any `Target`
/// whose stamp is older than the current `(stop_gen, estop_epoch)` as `Hold` (never re-stamping
/// an old `Target` with a newer generation).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PosForceIntentStamp {
    /// Owner stop generation (`SupervisorInner::current_stop_gen()` / `EstopGate::stop_gen`).
    pub stop_gen: u64,
    /// Safety / E-stop epoch (`SupervisorInner::safety.epoch_id()` / `EstopGate::estop_gen`).
    pub estop_epoch: u64,
    /// Lease generation under which a `Target` intent was produced (`0` when hold/stop-class
    /// or not bound to a client lease).
    pub lease_gen: u64,
}

impl PosForceIntentStamp {
    /// True when a `Target` intent stamped with `self` is stale relative to `current`:
    /// stop generation or safety epoch changed, or a client-lease target (`self.lease_gen != 0`)
    /// no longer matches `current.lease_gen`.
    #[inline]
    pub const fn is_stale_against(self, current: Self) -> bool {
        self.stop_gen != current.stop_gen
            || self.estop_epoch != current.estop_epoch
            || (self.lease_gen != 0 && self.lease_gen != current.lease_gen)
    }
}

/// Desired position-force J7 gripper action before stop-generation / epoch resolution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PosForceIntentKind {
    /// Drive the gripper toward `position` with requested `velocity` (rad/s, clamped by the
    /// active `PosForce` close/open ceiling) and optional `current_raw` cap (always clamped to
    /// `<= configured current_raw`).
    Target {
        position: f32,
        velocity: Option<f32>,
        current_raw: Option<u16>,
    },
    /// Stationary hold at the current fresh measured J7 position (`vel_raw = 0`, configured
    /// current cap) when fresh, or the freeze / boot-fallback frame when stale.
    Hold,
    /// Stopped / E-stop hold at the current fresh measured J7 position (`vel_raw = 0`, configured
    /// current cap) when fresh, or the freeze / boot-fallback frame when stale.
    Stop,
}

/// Stamped position-force J7 gripper intent for a control tick or driver operation.
///
/// Control-loop paths (motion, servo, stopped hold, E-stop, replay, policy, gripper actions,
/// MIT, gravity compensation) ONLY set a stamped `PosForceIntent` and NEVER construct or write a
/// `0x307` frame directly. The single J7 emitter ([`ArmDriver::emit_pos_force_j7`]) resolves
/// `(intent, current_stamp, freshness)` into the exact `0x307` wire frame inside the private
/// `pos_force_emitter` module, which holds the unconstructible `PosForceSendToken`.
///
/// Compile-time enforcement — callers outside `driver::pos_force_emitter` cannot access the
/// private emitter module or construct a `PosForceSendToken`:
///
/// ```compile_fail
/// use armd::driver::pos_force_emitter;
/// let _ = pos_force_emitter::PosForceSendToken;
/// ```
///
/// Nor is `build_pos_force_frame` re-exported from `armd::driver` or callable from outside
/// `driver::pos_force_emitter`:
///
/// ```compile_fail
/// let _ = armd::driver::build_pos_force_frame;
/// ```
///
/// ```compile_fail
/// let _ = armd::protocol::damiao::build_pos_force_frame;
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PosForceIntent {
    pub kind: PosForceIntentKind,
    pub stamp: PosForceIntentStamp,
}

impl PosForceIntent {
    pub const fn target(
        position: f32,
        velocity: Option<f32>,
        current_raw: Option<u16>,
        stamp: PosForceIntentStamp,
    ) -> Self {
        Self {
            kind: PosForceIntentKind::Target { position, velocity, current_raw },
            stamp,
        }
    }

    pub const fn hold(stamp: PosForceIntentStamp) -> Self {
        Self { kind: PosForceIntentKind::Hold, stamp }
    }

    pub const fn stop(stamp: PosForceIntentStamp) -> Self {
        Self { kind: PosForceIntentKind::Stop, stamp }
    }
}

/// Outcome of the single J7 position-force tick emitter ([`ArmDriver::emit_pos_force_j7`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PosForceEmitOutcome {
    /// Driver has no active/enabled `PosForce` gripper (complete no-op).
    NotApplicable,
    /// No provably fresh J7 sample has been decoded since this `armd` process started
    /// (`POS_FORCE_BOOT_FALLBACK == NoOutputUntilFresh`): no `0x307` frame was transmitted
    /// (J7 keeps its last command under `TIMEOUT=0`) while `0xCC` refresh polling stays active.
    AwaitingFirstFresh { joint: usize, pf_status: PosForceTxStatus },
    /// J7 `0x307` frame was transmitted and flushed to the transport.
    Sent { joint: usize, freeze: bool, pf_status: PosForceTxStatus },
    /// A requested J7 `Target` motion intent hit the per-release cutoff or budget under an armed
    /// MIT fence and degraded to a stationary continuity `Hold` frame that was transmitted and
    /// flushed. Continuity is preserved, while the requested `Target` was NOT accepted and stays
    /// pending/deferred for the next release.
    SentHoldInsteadOfTarget { joint: usize, freeze: bool, pf_status: PosForceTxStatus },
    /// J7 `0x307` frame was deferred by per-tick TX budget or backpressure.
    Deferred { joint: usize, pf_status: PosForceTxStatus },
}

/// Bounded maximum window for an active read-only shutdown disarm proof probe (`0xCC` polls).
pub const SHUTDOWN_DISARM_PROOF_WINDOW: Duration = Duration::from_millis(300);

/// Bounded zero-allocation outcome of clearing carried-over motor hardware errors on a disarmed arm
/// (`CMD_CLEAR_FAULTS` sent to affected motors only, then verified on a fresh post-clear status reply).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CarryoverMotorClearOutcome {
    /// No motor reported an active hardware fault bit.
    NoErrors,
    /// Every affected motor accepted `CMD_CLEAR_FAULTS`, replied with a fresh post-clear status,
    /// cleared its error bit, and remained disabled (`status == 0`).
    Cleared,
    /// At least one motor still reported a hardware fault code in a fresh post-clear reply.
    ErrorPersists { joint: usize, code: u8 },
    /// At least one motor reported torque enabled (`status == 1`) after the clear attempt.
    MotorEnabled { joint: usize },
    /// At least one affected motor did not return a fresh post-clear status reply within the bound.
    Unconfirmed { joint: usize },
    /// Pre-transmit live authority/stop gate revoked immediately before `can.transmit`.
    Revoked(&'static str),
}

pub trait ArmDriver: Send {
    fn capabilities(&self) -> DriverCapabilities { DriverCapabilities::default() }

    /// Reported enable state from motor feedback (TELEMETRY ONLY for observation and UI;
    /// never an input to hold, disable, rollback, or recovery decisions).
    fn enable_state(&self) -> EnableState { EnableState::Unknown }

    /// Driver-owned physical disarm proof for lifecycle teardown / replacement (DRV-F1 B6):
    /// returns `true` ONLY when hardware has confirmed all joints disabled with fresh, causal
    /// evidence (invalidated by staleness, ambiguous writes, or subsequent enable/motion writes).
    fn is_hardware_disarmed_confirmed(&self) -> bool {
        self.enable_state() == EnableState::Disabled
            && self.is_feedback_valid()
            && !self.has_any_joint_enabled()
            && !self.has_known_partial_enable()
            && !self.torque_transition_pending()
    }

    /// Actively obtain fresh causal per-axis physical disarm proof within `deadline` using ONLY
    /// read-only status polls (NEVER transmitting enable, motion, or disable frames).
    /// Returns `true` ONLY when [`Self::is_hardware_disarmed_confirmed`] holds after probing;
    /// otherwise logs which axis/axes failed proof and returns `false`.
    fn probe_hardware_disarmed_until(&mut self, _deadline: Instant) -> bool {
        self.is_hardware_disarmed_confirmed()
    }

    /// Monotonic counter incremented strictly when a fresh causal hardware sample carrying
    /// non-enabled torque state (`enable_state != Enabled`) is decoded from the bus (R12 M2).
    /// Returns `None` for drivers without an explicit per-sample counter.
    fn reported_torque_loss_sample_seq(&self) -> Option<u64> {
        None
    }

    /// True when this driver implements [`Self::fresh_measured_position_for`] directly from
    /// its own transport-provenance feedback cache (true for all real hardware and sim drivers).
    fn has_driver_fresh_position_api(&self) -> bool { false }

    /// Fresh, finite measured position for a single `joint` no older than `max_age`, with
    /// transport provenance (receive-queue bound when tracked). Zero heap allocations.
    fn fresh_measured_position_for(&self, joint: usize, max_age: Duration) -> Option<f32> {
        let mut pos = [0.0f32; 1];
        self.fresh_joint_positions_into(&[joint], max_age, &mut pos)
            .then_some(pos[0])
    }

    /// Returns `(position, continuity_epoch)` for joint `joint` when its transport-provenance
    /// feedback is finite and at most `max_age` old. `continuity_epoch` advances whenever
    /// feedback continuity breaks (`> 100 ms` gap or non-finite feedback).
    fn fresh_measured_sample_for(&self, joint: usize, max_age: Duration) -> Option<(f32, u64)> {
        self.fresh_measured_position_for(joint, max_age).map(|p| (p, 0))
    }

    /// Status of the driver's K=3 causal rest-pose evidence window for `StoppedDisableGate` (S2/L1).
    fn rest_pose_gate_status(&self) -> RestPoseGateStatus {
        RestPoseGateStatus::Confirmed
    }

    /// Scalar `rest_pose_tolerance_rad` (default 0.05 rad) K=3 rest-pose gate status for
    /// motor-zero commissioning paths (`M3`: motor-zero uses scalar tolerance only, never
    /// the canonical `resting_pose` envelope). Non-CAN drivers already evaluate the scalar in
    /// [`Self::rest_pose_gate_status`].
    fn scalar_rest_pose_gate_status(&self) -> RestPoseGateStatus {
        self.rest_pose_gate_status()
    }

    /// True when `begin_disable_torque_budgeted` + `poll_torque_budgeted` can hold a stopped
    /// disable request pending while an exhausted RX drain or incomplete K=3 rest-pose window
    /// completes within the 1 s request lifetime (L1).
    fn supports_budgeted_disable_await(&self) -> bool {
        false
    }

    /// Notify the driver that a new control release (`release_seq`) has begun.
    /// Once invoked by the owner, rest-pose K=3 ticks count distinct `release_seq` values
    /// rather than individual receive/drain passes.
    fn begin_control_release(&mut self, _release_seq: u64) {}

    /// End-of-release watchdog continuity fallback: after normal control/hold output has run,
    /// emit an urgent stationary hold ONLY for owner-authorized (`authorized_mask`) already-enabled
    /// arm joints that did NOT receive a confirmed control frame in this release and whose
    /// watchdog deadline needs service. When `hold_targets` is `Some`, ONLY finite owner-captured
    /// targets from that slice are permitted (no fallback to driver-cached positions).
    fn service_release_watchdog_fallback(
        &mut self,
        _authorized_mask: u64,
        _hold_targets: Option<&[Option<f32>]>,
    ) {}

    /// Age of the last received sample for each joint. Reading a cache does not refresh it.
    /// Implementation primitive (allocates): owners call `feedback_ages_into` (or the
    /// `dyn ArmDriver` snapshot helper); kept until the test doubles are regrouped (S6).
    fn feedback_ages(&self) -> Vec<Option<Duration>> { Vec::new() }

    /// Monotonic receive instant of the last received sample for each joint.
    /// Reading a cache does not refresh it. Default derives it from [`Self::feedback_ages`].
    /// Implementation primitive (allocates): owners call `feedback_instants_into` (or the
    /// `dyn ArmDriver` snapshot helper); kept until the test doubles are regrouped (S6).
    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        let now = Instant::now();
        self.feedback_ages().into_iter().map(|a| a.and_then(|age| now.checked_sub(age))).collect()
    }

    /// Monotonic per-joint hardware feedback sequence counter, incremented once per decoded
    /// hardware reply for that joint. Reading a cache does not advance it. Empty means the
    /// driver does not report explicit counters (supervisor falls back to instant advances).
    /// Implementation primitive (allocates): owners call `feedback_seqs_into` (or the
    /// `dyn ArmDriver` snapshot helper); kept until the test doubles are regrouped (S6).
    fn feedback_seqs(&self) -> Vec<u64> { Vec::new() }

    /// Per joint, a monotonic instant at which the driver saw its receive queue empty before it
    /// read that joint's last decoded sample, so the sample was enqueued after this instant
    /// (None: no empty queue was seen before it). Decode-time instants cannot bound queued
    /// frames: a bounded drain can decode a backlog several ticks after it arrived. Empty means
    /// the driver has no receive queue between bus and decode (request/response transports);
    /// callers then use [`Self::feedback_instants`].
    /// Implementation primitive (allocates): owners call `feedback_queue_bounds_into` (or the
    /// `dyn ArmDriver` snapshot helper); kept until the test doubles are regrouped (S6).
    fn feedback_queue_bounds(&self) -> Vec<Option<Instant>> { Vec::new() }

    /// Hardware receive timestamps for each joint's latest feedback packet (if tracked).
    /// Implementation primitive (allocates): owners call `feedback_receive_instants_into` (or the
    /// `dyn ArmDriver` snapshot helper); kept until the test doubles are regrouped (S6).
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> { Vec::new() }

    // Allocation-free forms of the per-tick reads (the RT executor calls these with
    // preallocated buffers; armd 1.6 RT core). Each fills `out` with what the allocating
    // method returns. The defaults call the allocating method; drivers on the control path
    // override them so a steady-state tick does not touch the allocator.

    /// Every one of the first `dof` joints has feedback no older than `max_age` (and there are
    /// exactly `dof` ages): [`Self::feedback_ages`] without building the vector.
    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        let ages = self.feedback_ages();
        ages.len() == dof && ages.iter().all(|a| a.is_some_and(|age| age <= max_age))
    }
    /// Every listed joint index has feedback no older than `max_age`
    /// (without allocating in `DamiaoArmDriver`).
    fn feedback_joints_within(&self, joints: &[usize], max_age: Duration) -> bool {
        let ages = self.feedback_ages();
        joints.iter().all(|&i| ages.get(i).copied().flatten().is_some_and(|age| age <= max_age))
    }
    /// Read fresh positions for the listed `joints` from the same driver feedback snapshot whose
    /// timestamps (and receive-queue bounds, when tracked) are checked against `max_age`.
    ///
    /// Writes each listed joint's latest driver-cached position into `out[k]` (matching
    /// `joints[k]`). Returns `true` only when every listed joint has a non-missing timestamp
    /// within `max_age` and a finite cached position from that same feedback snapshot; unlisted
    /// joints (such as the gripper) are ignored. Zero heap allocations when overridden.
    fn fresh_joint_positions_into(
        &self,
        _joints: &[usize],
        _max_age: Duration,
        _out: &mut [f32],
    ) -> bool {
        false
    }
    /// Read fresh [`JointState`]s (position, velocity, torque, temperature) for `joints` from the
    /// same driver feedback snapshot checked against `max_age`. Zero heap allocations when
    /// overridden (or when `read_cached_joint_states_into` returns `None`).
    fn fresh_joint_states_into(
        &self,
        joints: &[usize],
        max_age: Duration,
        out: &mut [JointState],
    ) -> bool {
        let mut scratch = Vec::new();
        self.fresh_joint_states_with_scratch(joints, max_age, &mut scratch, out)
    }
    /// Zero-allocation variant of [`Self::fresh_joint_states_into`] reusing a caller-owned
    /// preallocated `scratch` buffer when a driver falls back to `read_cached_joint_states_into`.
    fn fresh_joint_states_with_scratch(
        &self,
        joints: &[usize],
        max_age: Duration,
        scratch: &mut Vec<JointState>,
        out: &mut [JointState],
    ) -> bool {
        let n = joints.len();
        if n == 0 || n > crate::rt_core::mailbox::MAX_DOF || out.len() < n {
            return false;
        }
        let mut pos = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        if !self.fresh_joint_positions_into(joints, max_age, &mut pos[..n]) {
            return false;
        }
        let has_cached = self.read_cached_joint_states_into(scratch).is_some();
        for (k, &j) in joints.iter().enumerate() {
            let mut st = if has_cached {
                scratch.get(j).copied().unwrap_or_default()
            } else {
                JointState::default()
            };
            st.position = pos[k];
            out[k] = st;
        }
        true
    }
    /// [`Self::feedback_ages`] as whole milliseconds (the observation's `feedback_age_ms`).
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        out.extend(self.feedback_ages().iter().map(|a| a.map(|v| v.as_millis().min(u64::MAX as u128) as u64)));
    }
    /// [`Self::read_joint_states`] into `out`.
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let states = self.read_joint_states()?;
        out.clear();
        out.extend_from_slice(&states);
        Ok(())
    }
    /// Budgeted single-pass hardware receive into `out`, stopping at `deadline` (driver clock)
    /// or `max_rx_frames`. Returns `(rx_frames_serviced, budget_exhausted)`.
    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _deadline: Instant,
        _max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.read_joint_states_into(out)?;
        Ok((0, false))
    }
    /// Bounded live RX pass used by SAFE-HOLD so every supported legacy/RT driver (including
    /// serial Feetech, RobStride, and Damiao) maintains live thermal/freshness monitoring without
    /// heap allocation (DRV-F1 B9). Defaults to [`Self::read_joint_states_budgeted`].
    fn read_joint_states_safe_hold(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.read_joint_states_budgeted(out, deadline, max_rx_frames)
    }
    /// Copy the driver's already-cached joint states into `out` without touching the bus.
    /// Returns `None` if the driver does not maintain an inspectable cache.
    fn read_cached_joint_states_into(&self, _out: &mut Vec<JointState>) -> Option<()> {
        None
    }
    /// [`Self::feedback_ages`] into `out`.
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { out.clear(); out.extend_from_slice(&self.feedback_ages()); }
    /// [`Self::feedback_instants`] into `out`.
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) { out.clear(); out.extend_from_slice(&self.feedback_instants()); }
    /// [`Self::feedback_seqs`] into `out`.
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) { out.clear(); out.extend_from_slice(&self.feedback_seqs()); }
    /// [`Self::feedback_queue_bounds`] into `out`.
    fn feedback_queue_bounds_into(&self, out: &mut Vec<Option<Instant>>) { out.clear(); out.extend_from_slice(&self.feedback_queue_bounds()); }
    /// [`Self::feedback_receive_instants`] into `out`.
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) { out.clear(); out.extend_from_slice(&self.feedback_receive_instants()); }
    /// [`Self::joint_loads`] into `out`; false (and `out` empty) when the driver has none.
    fn joint_loads_into(&self, out: &mut Vec<f32>) -> bool {
        out.clear();
        match self.joint_loads() { Some(l) => { out.extend_from_slice(&l); true } None => false }
    }
    /// [`Self::motor_status`] into `out`; false (and `out` empty) when the driver has none.
    fn motor_status_into(&self, out: &mut Vec<u8>) -> bool {
        out.clear();
        match self.motor_status() { Some(s) => { out.extend_from_slice(&s); true } None => false }
    }
    /// True when [`Self::clear_fault_disables_joints`] includes any joint index `< arm_dof`,
    /// without allocating a `Vec`.
    fn clear_fault_disables_arm_joint(&self, arm_dof: usize) -> bool {
        self.clear_fault_disables_joints().into_iter().any(|j| j < arm_dof)
    }
    /// True when [`Self::check_hardware_status`] would report a hardware fault, without
    /// allocating a formatted error string.
    fn has_hardware_fault(&self) -> bool {
        self.check_hardware_status().is_err()
    }

    /// Fixed device-side velocity ceiling, when the active output mode has one.
    fn max_command_velocity(&self, _joint: usize) -> Option<f32> { None }

    /// Device-side position limits (min, max) in radians, when the hardware derives them.
    fn position_limits(&self, _joint: usize) -> Option<(f32, f32)> { None }

    /// Read real-time telemetry / joint states for all joints
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError>;

    /// Read real-time telemetry / joint states by draining RX only, without transmitting any
    /// autonomous `0xCC` refresh or recovery frame. Defaults to [`Self::read_joint_states`].
    fn read_joint_states_rx_only(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        self.read_joint_states()
    }

    /// Send target positions / commands to all joints
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError>;

    /// Write stationary restorative hold frames while a stop/E-stop is latched (anti-fall
    /// hold on a brakeless arm). Defaults to [`Self::write_joint_targets`] for mock/sim drivers;
    /// [`DamiaoArmDriver`] discards any queued motion, refuses pending stops, and routes every
    /// frame through [`DamiaoArmDriver::send`] with `TxKind::RollbackHold`, rebuilding each
    /// hold at send time from fresh (`<= 100 ms`) measured feedback.
    fn write_estop_hold(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        self.write_joint_targets(targets)
    }

    /// Bounded stopped-hold write: carries deferred hold frames in an inline hold queue across
    /// ticks instead of spamming errors or re-latching faults. Drivers without a bounded hold
    /// queue default to [`Self::write_estop_hold`] -> [`TxBatchOutcome::Complete`].
    fn write_estop_hold_bounded(&mut self, targets: &[JointTarget]) -> Result<TxBatchOutcome, ArmDriverError> {
        self.write_estop_hold(targets).map(|()| TxBatchOutcome::Complete)
    }

    /// Masked measured-position hold pass: services EVERY joint with bit set in `hold_mask`
    /// that has fresh (`<= 100 ms`) finite feedback with transport provenance and a verified
    /// hold mode. Never skips a joint based on feedback-reported enable state.
    fn write_measured_hold_masked(
        &mut self,
        hold_mask: u64,
        targets: &[JointTarget],
    ) -> Result<HoldPassReport, ArmDriverError> {
        let dof = targets.len().min(crate::rt_core::mailbox::MAX_DOF);
        let mut report = HoldPassReport::empty(dof);
        let mut eff_mask = 0u64;
        for i in 0..dof {
            if (hold_mask & (1u64 << i)) == 0 {
                report.joint_status[i] = if !self.joint_mode_ext().unwrap_or(&NoExt).joint_hold_mode_verified(i) {
                    JointHoldStatus::UnheldNoVerifiedMode
                } else {
                    JointHoldStatus::UnheldNoFreshFeedback
                };
            } else if !self.joint_mode_ext().unwrap_or(&NoExt).joint_hold_mode_verified(i) {
                report.joint_status[i] = JointHoldStatus::UnheldNoVerifiedMode;
            } else {
                eff_mask |= 1u64 << i;
                report.joint_status[i] = JointHoldStatus::Queued;
            }
        }
        match self.tx_ext_mut() {
            Some(tx) => tx.drop_pending_holds_outside_mask(eff_mask),
            None => NoExt.drop_pending_holds_outside_mask(eff_mask),
        }
        if eff_mask == 0 {
            return Ok(report);
        }
        let all_mask = if dof >= 64 { u64::MAX } else { (1u64 << dof) - 1 };
        // Fail closed for drivers that do not override masked hold writes: never forward a
        // partial mask to an unmasked whole-arm writer that would transmit placeholder targets
        // to excluded joints.
        if eff_mask != all_mask {
            for i in 0..dof {
                if (eff_mask & (1u64 << i)) != 0 {
                    report.joint_status[i] = JointHoldStatus::UnheldNoVerifiedMode;
                }
            }
            return Ok(report);
        }
        let outcome = self.write_estop_hold_bounded(targets)?;
        let sent_any = self.tx_ext().unwrap_or(&NoExt).last_hold_tx_sent_any();
        let fb_fresh = self.is_feedback_valid();
        for i in 0..dof {
            if (eff_mask & (1u64 << i)) != 0 {
                report.joint_status[i] = match outcome {
                    TxBatchOutcome::Complete if sent_any => {
                        if fb_fresh {
                            JointHoldStatus::Held
                        } else {
                            JointHoldStatus::HeldStaleTarget
                        }
                    }
                    TxBatchOutcome::Deferred { .. } => {
                        if fb_fresh {
                            JointHoldStatus::Queued
                        } else {
                            JointHoldStatus::HeldStaleTarget
                        }
                    }
                    _ => JointHoldStatus::UnheldTxFailed,
                };
            }
        }
        report.outcome = outcome;
        report.sent_any = sent_any;
        Ok(report)
    }

    /// Bounded target write: distinguishes complete submission ([`TxBatchOutcome::Complete`])
    /// from transient deferral ([`TxBatchOutcome::Deferred`]) without faulting or authorizing
    /// motion completion on deferral. Drivers and wrappers that support pending-queue carry-over
    /// override this method; the default forwards to fail-closed [`Self::write_joint_targets`].
    /// Stages unfenced motion targets into the driver's carry-over TX queue with zero bus TX when
    /// the release TX cutoff already expired before output started (avoids staging an already-expired
    /// driver deadline while preserving carry-over parity).
    fn defer_motion_targets_past_cutoff(&mut self, _targets: &[JointTarget]) {}

    fn write_joint_targets_bounded(&mut self, targets: &[JointTarget]) -> Result<TxBatchOutcome, ArmDriverError> {
        self.write_joint_targets(targets).map(|()| TxBatchOutcome::Complete)
    }

    /// Sets an absolute driver-clock ceiling on the active release's TX start-cutoff
    /// (`tx_deadline = min(first_tx + tx_budget, ceiling)`). Pass `None` when leaving a
    /// control release so off-tick calls are never clipped by a prior release deadline.
    fn set_tx_release_deadline(&mut self, _deadline: Option<Instant>) {}

    /// Enable or disable torque / power across all joints
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError>;

    /// Blocking hardware torque disable with an explicit [`DisableKind`] enforced at the
    /// driver's transmit choke point.
    fn disable_torque(&mut self, kind: DisableKind) -> Result<(), ArmDriverError> {
        let _ = kind;
        self.set_torque(false)
    }

    /// Disable torque specifically for hardware motor-zero commissioning (`R2-M3`): enforces
    /// the 1 s request lifetime + scalar `rest_pose_tolerance_rad` K=3 gate only (never the
    /// canonical `RestPoseEnvelope`), matching RT `MotorZeroDisable`. Non-CAN drivers already
    /// enforce the scalar in [`Self::disable_torque`].
    fn disable_torque_motor_zero(&mut self, started_at: Instant) -> Result<(), ArmDriverError> {
        self.disable_torque(DisableKind::DisableRequested { started_at })
    }

    /// Start a torque transition without waiting for its confirmation. `Pending { wake }`: serve
    /// it with [`ArmDriver::poll_torque`] no later than `wake` (absolute, driver clock) until it
    /// returns `Done`; nothing else may be sent to the arm meanwhile except a disable, which
    /// replaces a pending enable. Default: the blocking [`ArmDriver::set_torque`], `Done` on success.
    fn begin_torque(&mut self, enabled: bool) -> Result<TorqueProgress, ArmDriverError> {
        self.set_torque(enabled).map(|()| {
            let outcome = if self.capabilities().enable_feedback {
                TorqueOutcome::Confirmed
            } else {
                TorqueOutcome::Unconfirmed
            };
            TorqueProgress::Done(outcome)
        })
    }

    /// Non-blocking hardware torque disable with an explicit [`DisableKind`].
    /// Defaults to [`Self::begin_torque`]`(false)` so mock/custom drivers implementing
    /// non-blocking `begin_torque` preserve their async confirmation handshake; real
    /// hardware drivers override this to forward `kind` to their transmit choke point.
    fn begin_disable_torque(&mut self, kind: DisableKind) -> Result<TorqueProgress, ArmDriverError> {
        let _ = kind;
        self.begin_torque(false)
    }

    /// Budgeted [`Self::begin_torque`]: when `max_rx_frames == 0`, performs no bus RX drain
    /// before transmitting (relying on the release's Step-2 poll boundary).
    fn begin_torque_budgeted(&mut self, enabled: bool, _max_rx_frames: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.begin_torque(enabled)
    }

    /// Budgeted [`Self::begin_torque`] that also allows a bounded, ticked retry of an unverified
    /// startup mapping-range check (legacy WS path; RT executor keeps [`Self::begin_torque_budgeted`]).
    fn begin_torque_budgeted_with_range_retry(
        &mut self,
        enabled: bool,
        max_rx_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.begin_torque_budgeted(enabled, max_rx_frames)
    }

    /// Budgeted non-blocking hardware torque disable with an explicit [`DisableKind`].
    fn begin_disable_torque_budgeted(
        &mut self,
        kind: DisableKind,
        max_rx_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let _ = kind;
        self.begin_torque_budgeted(false, max_rx_frames)
    }

    /// Starts a client-initiated park disable routed through the single `DisableRequested`
    /// rest-pose gate whose EVERY per-motor disable write is also gated against pending Stop,
    /// E-stop latch, and `expected_stop_gen` immediately before transmit (e.g.,
    /// `DamiaoArmDriver::send(TxKind::ClientParkDisable)` and
    /// `FeetechArmDriver::write_torque_off_checked_budgeted`).
    /// Watchdog / fault disables continue using [`Self::begin_disable_torque_budgeted`] /
    /// [`Self::begin_disable_torque`].
    fn begin_client_park_disable(
        &mut self,
        max_rx_frames: Option<u16>,
        expected_stop_gen: Option<u64>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let kind = DisableKind::DisableRequested {
            started_at: self.clock_now(),
        };
        self.begin_client_park_disable_with_kind(kind, max_rx_frames, expected_stop_gen)
    }

    /// Starts or retries a client-initiated park disable carrying an explicit [`DisableKind`]
    /// (preserving the original request `started_at` lifetime) and Stop generation fence.
    fn begin_client_park_disable_with_kind(
        &mut self,
        kind: DisableKind,
        max_rx_frames: Option<u16>,
        _expected_stop_gen: Option<u64>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        match max_rx_frames {
            Some(limit) => self.begin_disable_torque_budgeted(kind, limit),
            None => self.begin_disable_torque(kind),
        }
    }

    /// Serve the pending torque transition once: one receive pass ending by `deadline` (and the
    /// driver's own frame / time bound), at most one retransmit per joint, no sleep. Err when the
    /// transition failed (or none is pending).
    fn poll_torque(&mut self, _deadline: Instant) -> Result<TorqueProgress, ArmDriverError> {
        Err(ArmDriverError::ProtocolStatic("no torque transition pending"))
    }

    /// Budgeted [`Self::poll_torque`] capping bus RX to `max_rx_frames` and `deadline`.
    fn poll_torque_budgeted(&mut self, deadline: Instant, _max_rx_frames: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.poll_torque(deadline)
    }

    /// Returns `(rx_frames, budget_exhausted)` from the most recent `poll_torque_budgeted` if
    /// it performed a bus receive pass that refreshed the driver's feedback cache.
    fn take_last_poll_rx(&mut self) -> Option<(u16, bool)> {
        None
    }

    /// A transition started by [`ArmDriver::begin_torque`] is not finished.
    fn torque_transition_pending(&self) -> bool { false }

    /// True once an active disable handshake has passed its rest-pose gate and transmitted at
    /// least one disable frame (e.g. `DamiaoTorque::Disable` repeat passes or partial per-motor
    /// dispatch). False while still awaiting rest-pose evidence (`AwaitRestGate`) or idle.
    fn disable_frames_dispatched(&self) -> bool { false }

    /// Bitmask of 0-based joint indices that have already received a disable frame in the
    /// active/partial disable sequence (R12 B3). Cleared when all joints complete or on enable.
    fn disable_dispatched_mask(&self) -> u64 { 0 }

    /// Aborts any pending enable handshake without transmitting further enable frames
    /// (called when E-stop or a fault intervenes mid-enable).
    fn abort_enable(&mut self) {}

    /// Last wire-committed target position for `joint` as `(commit_seq, tx_at, user_space_rad)`,
    /// recorded strictly at the confirmed transmit/flush boundary for non-skipped control frames
    /// (after zero-offset conversion and wire quantization). Zero heap allocations.
    fn last_committed_wire_position(&self, _joint: usize) -> Option<(u64, Instant, f32)> {
        None
    }
    /// Prepares an exclusively owned driver on SAFE-HOLD entry: aborts any interrupted enable
    /// handshake AND reconciles any abandoned disable handshake while preserving
    /// `disable_dispatched_mask` so remaining energized axes keep receiving measured-position holds
    /// (DRV-F1 B10), and switches PosForce J7 into standalone emitter mode.
    fn prepare_safe_hold(&mut self) {
        self.abort_enable();
        match self.pos_force_ext_mut() {
            Some(pf) => pf.set_external_pos_force_emitter(false),
            None => NoExt.set_external_pos_force_emitter(false),
        }
    }

    /// True if any enable command frame (`CMD_ENABLE`) has already been transmitted for the
    /// active enable handshake or any joint is known enabled. False while the handshake is still
    /// in pre-enable validation/drain phases before transmitting enable frames.
    fn enable_frames_dispatched(&self) -> bool {
        self.has_any_joint_enabled() || self.has_known_partial_enable()
    }

    /// Attempt-scoped multi-joint `RID_TIMEOUT` mismatch recorded by the most recent enable
    /// preflight (`None` when the attempt did not fail on TIMEOUT mismatch).
    fn last_timeout_unset(&self) -> Option<MotorTimeoutUnsetInfo> {
        None
    }

    /// Compare one advisory TIMEOUT read to the profile and gate any needed RAM write on
    /// fresh whole-arm rest and disarm evidence. After submission, ACK and readback are advisory.
    fn reconcile_startup_timeout(
        &mut self,
        _joint: usize,
        _counts: u32,
        _estop_ok: &mut dyn FnMut() -> Result<(), ArmDriverError>,
    ) -> Result<StartupTimeoutOutcome, ArmDriverError> {
        Err(ArmDriverError::ProtocolStatic("startup TIMEOUT restore not supported by this driver"))
    }

    /// Aborts a pending non-protective disable handshake ONLY if no disable frame has been
    /// transmitted yet (`!disable_frames_dispatched()`). Returns `true` when aborted or idle,
    /// and `false` when disable frames have already been dispatched or the disable is protective
    /// (so hardware completion must continue).
    fn abort_pending_disable(&mut self) -> bool {
        !self.disable_frames_dispatched()
    }

    /// 0-based joint indices whose torque-off is NOT yet confirmed by fresh state-0 feedback
    /// after the last enable/disable command (empty when all confirmed).
    fn unconfirmed_disable_joints(&self) -> Vec<usize> {
        if self.enable_state() == EnableState::Disabled {
            return Vec::new();
        }
        match self.motor_status() {
            Some(status) => {
                let non_zero: Vec<usize> = status
                    .iter()
                    .enumerate()
                    .filter_map(|(i, &st)| (st != 0).then_some(i))
                    .collect();
                if non_zero.is_empty() {
                    (0..status.len()).collect()
                } else {
                    non_zero
                }
            }
            None => Vec::new(),
        }
    }

    /// Ok when this driver and its underlying transport support non-blocking synchronous
    /// RT executor ownership (`armd-control`).
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Err("driver does not support non-blocking RT executor ownership")
    }

    /// Enables or disables strict non-sleeping RT mode on the driver (set `true` once
    /// ownership transfers to `armd-control`).
    fn set_rt_mode(&mut self, _rt: bool) {}

    fn rt_writer_state(&self) -> RtWriterState { RtWriterState::Confirmed }

    /// Check if real physical telemetry feedback has been received for all joints
    fn is_feedback_valid(&self) -> bool {
        false
    }

    /// Check if any motor hardware fault is reported
    fn check_hardware_status(&self) -> Result<(), ArmDriverError> {
        Ok(())
    }

    /// Reset internal fault state flags when clearing safety faults
    fn clear_fault(&mut self) -> Result<(), ArmDriverError> {
        Ok(())
    }

    /// Time-bounded [`Self::clear_fault`] for the RT executor; defaults fail closed with
    /// `UNSUPPORTED` until a driver implements bounded transmission and flush checks.
    fn clear_fault_budgeted(&mut self, _deadline: Instant) -> Result<(), ArmDriverError> {
        Err(ArmDriverError::Protocol("UNSUPPORTED: driver has no bounded clear_fault".into()))
    }

    /// Return indices of joints disabled during clear_fault
    fn clear_fault_disables_joints(&self) -> Vec<usize> {
        Vec::new()
    }

    /// True when clear_fault left some joints enabled and some disabled
    fn has_known_partial_enable(&self) -> bool {
        false
    }

    /// True when any joint is known to have torque enabled
    fn has_any_joint_enabled(&self) -> bool {
        self.enable_state() == EnableState::Enabled
    }

    /// Re-read physical enable state of all joints from hardware
    fn refresh_enable_state(&mut self) -> Result<EnableState, ArmDriverError> {
        Ok(self.enable_state())
    }

    /// Set an atomic abort flag that hardware loops should check to abort early on E-stop
    fn set_abort_flag(&mut self, _flag: std::sync::Arc<std::sync::atomic::AtomicBool>) {}

    /// Attach the arm's single packed [`crate::rt_core::urgent::EstopState`] so hardware loops
    /// observe the authoritative atomic E-stop latch bit without a separate mirror flag.
    fn set_estop_state(&mut self, _state: std::sync::Arc<crate::rt_core::urgent::EstopState>) {}

    /// The arm's E-stop gate ([`crate::rt_core::urgent::EstopGate`]): a driver that sends a
    /// target batch frame by frame checks it before each frame and stops the batch while an
    /// E-stop request is not yet applied by the tick (`write_joint_targets` then fails with
    /// [`ESTOP_INHIBITED`]). Default: the driver does not check (the tick checks before its
    /// output).
    fn set_estop_gate(&mut self, _gate: crate::rt_core::urgent::EstopGate) {}

    /// Inject the supervisor's stopped-disable policy so the driver's transmit choke point
    /// enforces Rule A′ at send time for `DisableRequested` frames while stopped.
    fn set_stopped_disable_gate(&mut self, _gate: StoppedDisableGate) {}

    /// Inject the canonical [`RestPoseEnvelope`] derived from `ArmConfig::resting_pose` (C1:
    /// enforced directly in `DamiaoArmDriver` and `RobStrideArmDriver`; non-CAN drivers keep
    /// conservative scalar checks beneath the supervisor's full envelope check).
    fn set_rest_envelope(&mut self, _envelope: RestPoseEnvelope) {}

    /// Set the gripper joint index if the arm model defines a gripper
    fn set_gripper_index(&mut self, _index: Option<usize>) {}

    /// Check whether driver / hardware is actively enabled and online
    fn is_enabled(&self) -> bool {
        false
    }

    /// Return per-joint motor status or error code if supported by the driver
    /// Implementation primitive (allocates): owners call `motor_status_into` (or the
    /// `dyn ArmDriver` snapshot helper); kept until the test doubles are regrouped (S6).
    fn motor_status(&self) -> Option<Vec<u8>> {
        None
    }

    /// Return per-joint load telemetry (normalized fraction in [-1.0, 1.0]) if supported
    /// Implementation primitive (allocates): owners call `joint_loads_into` (or the
    /// `dyn ArmDriver` snapshot helper); kept until the test doubles are regrouped (S6).
    fn joint_loads(&self) -> Option<Vec<f32>> {
        None
    }

    /// Decode motor fault/status code into descriptive string.
    /// Implementation primitive (allocates): kept for the 3 legacy owner sites until S5;
    /// RT paths call [`Self::decode_motor_error_static`].
    fn decode_motor_error(&self, code: u8) -> Option<String> {
        damiao_fault_name(code).map(str::to_string)
    }

    /// Zero-allocation static motor fault name for the RT control thread.
    fn decode_motor_error_static(&self, code: u8) -> Option<&'static str> {
        damiao_fault_name(code)
    }

    /// Update internal software enabled flag without transmitting physical frames
    fn set_torque_flag(&mut self, _enabled: bool) {}

    /// What the motor zero tool can do with this driver (`calibration_tools.motor_zero`).
    fn motor_zero_support(&self) -> MotorZeroSupport {
        MotorZeroSupport::unsupported("this driver has no motor zero command")
    }

    /// Current time of the driver's clock (the transport's deterministic clock in tests).
    fn clock_now(&self) -> Instant { Instant::now() }

    /// Optional lock-free handle to the driver's underlying clock for RT off-thread forwarding
    /// timestamps (returns `None` when the driver uses wall-clock `Instant::now()`).
    fn driver_clock(&self) -> Option<std::sync::Arc<dyn crate::transport::DriverClock>> { None }

    /// Wait `d` on the driver's clock (the transport's deterministic clock advances in tests).
    fn clock_pause(&self, d: Duration) {
        if crate::diagnostics::tick::hold_io_active() {
            let t0 = Instant::now();
            std::thread::sleep(d);
            let wall_ns = t0.elapsed().as_nanos().min(u128::from(u64::MAX)) as u64;
            let d_ns = d.as_nanos().min(u128::from(u64::MAX)) as u64;
            crate::diagnostics::tick::record_hold_sleep_ns(wall_ns.max(d_ns));
        } else {
            std::thread::sleep(d);
        }
    }

    // Capability extensions (src/driver/ext.rs). Drivers override the pair for each
    // extension they implement; owners call the `dyn ArmDriver` getters (`drv.tx()`, ...).
    /// [`BoundedTxExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    fn rt_ext(&self) -> Option<&dyn rt_contract::RtDriverExt> { None }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn rt_contract::RtDriverExt> { None }
    fn tx_ext(&self) -> Option<&dyn BoundedTxExt> { None }
    fn tx_ext_mut(&mut self) -> Option<&mut dyn BoundedTxExt> { None }
    /// [`ModeSwitchExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    fn mode_switch_ext(&self) -> Option<&dyn ModeSwitchExt> { None }
    fn mode_switch_ext_mut(&mut self) -> Option<&mut dyn ModeSwitchExt> { None }
    /// [`CommissioningExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    fn commissioning_ext(&self) -> Option<&dyn CommissioningExt> { None }
    fn commissioning_ext_mut(&mut self) -> Option<&mut dyn CommissioningExt> { None }
    /// [`JointModeExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    fn joint_mode_ext(&self) -> Option<&dyn JointModeExt> { None }
    fn joint_mode_ext_mut(&mut self) -> Option<&mut dyn JointModeExt> { None }
    /// [`MitExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    fn mit_ext(&self) -> Option<&dyn MitExt> { None }
    fn mit_ext_mut(&mut self) -> Option<&mut dyn MitExt> { None }
    /// [`PosForceExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    fn pos_force_ext(&self) -> Option<&dyn PosForceExt> { None }
    fn pos_force_ext_mut(&mut self) -> Option<&mut dyn PosForceExt> { None }
    /// [`BusRecoveryExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    fn bus_recovery_ext(&self) -> Option<&dyn BusRecoveryExt> { None }
    fn bus_recovery_ext_mut(&mut self) -> Option<&mut dyn BusRecoveryExt> { None }
    /// [`ShadowExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    #[cfg(not(target_arch = "wasm32"))]
    fn shadow_ext(&self) -> Option<&dyn ShadowExt> { None }
    #[cfg(not(target_arch = "wasm32"))]
    fn shadow_ext_mut(&mut self) -> Option<&mut dyn ShadowExt> { None }
    /// [`JointZeroExt`] of this driver; `None` = the trait's default bodies ([`NoExt`]).
    fn joint_zero_ext(&self) -> Option<&dyn JointZeroExt> { None }
    fn joint_zero_ext_mut(&mut self) -> Option<&mut dyn JointZeroExt> { None }
}

/// Allocating snapshots for non-RT owner paths, built on the `_into` methods. The `Vec`
/// returning trait methods (`feedback_ages`, `motor_status`, ...) are implementation
/// primitives of drivers and doubles; owners call these helpers or the `_into` forms.
///
/// S6 note (Fable M3): because these helpers read `*_into` rather than the `Vec` primitives,
/// test doubles that override only `*_into` surface their `_into` data through these helpers
/// (while pre-split legacy fault-clear freshness/resting-pose gates call `feedback_ages()`
/// directly). Delete the `Vec` primitives once S6 regroups the doubles.
impl dyn ArmDriver + '_ {
    pub fn feedback_ages_snapshot(&self) -> Vec<Option<Duration>> {
        let mut out = Vec::new();
        self.feedback_ages_into(&mut out);
        out
    }
    pub fn feedback_seqs_snapshot(&self) -> Vec<u64> {
        let mut out = Vec::new();
        self.feedback_seqs_into(&mut out);
        out
    }
    pub fn joint_loads_snapshot(&self) -> Option<Vec<f32>> {
        let mut out = Vec::new();
        self.joint_loads_into(&mut out).then_some(out)
    }
    pub fn motor_status_snapshot(&self) -> Option<Vec<u8>> {
        let mut out = Vec::new();
        self.motor_status_into(&mut out).then_some(out)
    }
}

/// Feedback no older than this confirms a motor disabled for a set-zero command.
pub const ZERO_FEEDBACK_MAX_AGE: Duration = Duration::from_millis(250);

/// Output mode of one joint on drivers that can switch at runtime.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum JointMode {
    /// The driver's position mode (Damiao POS_VEL).
    Position,
    /// MIT impedance: kp, kd, velocity and torque feed-forward from the JointTarget.
    Mit,
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone, Copy)]
struct PendingDisableShadowBatch {
    kind: crate::torque::WriteKind,
    target_mask: crate::torque::ChannelMask,
    outcomes: [crate::torque::MotorWriteOutcome; crate::torque::MAX_CHANNELS],
    ambiguous_gap: bool,
    write_done: Option<Instant>,
}

#[cfg(not(target_arch = "wasm32"))]
impl PendingDisableShadowBatch {
    fn flush_into(
        slot: &mut Option<Self>,
        staging: &mut crate::torque::shadow::ShadowDriverStaging,
        fallback_now: Instant,
    ) {
        if let Some(batch) = slot.take() {
            if staging.is_enabled() && !batch.target_mask.is_empty() {
                let ts = batch.write_done.unwrap_or(fallback_now);
                staging.push(crate::torque::shadow::ShadowDriverObs::WriteResult {
                    device: 0,
                    kind: batch.kind,
                    write_done: ts,
                    now: ts,
                    target_mask: batch.target_mask,
                    outcomes: batch.outcomes,
                    ambiguous_gap: batch.ambiguous_gap,
                });
            }
        }
    }

    fn merge_batch(slot: &mut Option<Self>, incoming: Self) {
        if let Some(existing) = slot.as_mut() {
            if existing.kind == incoming.kind {
                existing.target_mask = crate::torque::ChannelMask(
                    existing.target_mask.raw() | incoming.target_mask.raw(),
                );
                for ch in incoming.target_mask.iter() {
                    existing.outcomes[ch as usize] = incoming.outcomes[ch as usize];
                }
                existing.ambiguous_gap |= incoming.ambiguous_gap;
                if incoming.write_done.is_some() {
                    existing.write_done = incoming.write_done;
                }
                return;
            }
        }
        *slot = Some(incoming);
    }
}


#[cfg(test)]
mod tx_chokepoint_tests;
