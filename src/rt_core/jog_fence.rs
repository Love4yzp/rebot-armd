//! Monotonic per-arm `jog_gen` gesture fence and atomic cause code (wasm-jog §2.1).
//!
//! Packs the 56-bit monotonic generation (starting at 1, never 0) and 8-bit [`JogCauseCode`]
//! into a single `AtomicU64` so observation snapshots read `(jog_gen, jog_cause)` atomically
//! with zero tearing, zero allocations, and zero locks.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

const GEN_MASK: u64 = (1u64 << 56) - 1;

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JogCauseCode {
    Init = 0,
    Stop = 1,
    Epoch = 2,
    Lease = 3,
    MotionTimeout = 4,
    DirtyJump = 5,
    BlockedHold = 6,
    KeepoutHold = 7,
    StaticLoadHold = 8,
    Superseded = 9,
    ModelStale = 10,
    BacklogFull = 11,
    JogRequired = 12,
    InvalidJog = 13,
    InvalidModelRev = 14,
    NotRtExecutor = 15,
    OwnerFailed = 16,
    MissingGeneration = 17,
    LeaseLost = 18,
    NoLease = 19,
    EpochMismatch = 20,
    CalibrationBusy = 21,
    MissingSequenceId = 22,
    InvalidSequenceId = 23,
    MotionBusy = 24,
    ConfigBusy = 25,
    StreamsFull = 26,
    DeadlineExpired = 27,
    StreamNotAuthorized = 28,
    SafetyError = 29,
    JointLimit = 30,
    WorkspaceViolation = 31,
    InvalidCommand = 32,
    WrongTarget = 33,
    JogEnded = 34,
    TargetClosed = 35,
    Refused = 36,
}

impl JogCauseCode {
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Init => "INIT",
            Self::Stop => "STOPPED",
            Self::Epoch => "EPOCH_CHANGE",
            Self::Lease => "LEASE_CHANGE",
            Self::MotionTimeout => "MOTION_TIMEOUT",
            Self::DirtyJump => "DIRTY_JUMP",
            Self::BlockedHold => "BLOCKED_HOLD",
            Self::KeepoutHold => "KEEPOUT_HOLD",
            Self::StaticLoadHold => "STATIC_LOAD_HOLD",
            Self::Superseded => "SUPERSEDED",
            Self::ModelStale => "MODEL_STALE",
            Self::BacklogFull => "BACKLOG_FULL",
            Self::JogRequired => "JOG_REQUIRED",
            Self::InvalidJog => "INVALID_JOG",
            Self::InvalidModelRev => "INVALID_MODEL_REV",
            Self::NotRtExecutor => "NOT_RT_EXECUTOR",
            Self::OwnerFailed => "OWNER_FAILED",
            Self::MissingGeneration => "MISSING_GENERATION",
            Self::LeaseLost => "LEASE_LOST",
            Self::NoLease => "NO_LEASE",
            Self::EpochMismatch => "EPOCH_MISMATCH",
            Self::CalibrationBusy => "CALIBRATION_BUSY",
            Self::MissingSequenceId => "MISSING_SEQUENCE_ID",
            Self::InvalidSequenceId => "INVALID_SEQUENCE_ID",
            Self::MotionBusy => "MOTION_BUSY",
            Self::ConfigBusy => "CONFIG_BUSY",
            Self::StreamsFull => "STREAMS_FULL",
            Self::DeadlineExpired => "DEADLINE_EXPIRED",
            Self::StreamNotAuthorized => "STREAM_NOT_AUTHORIZED",
            Self::SafetyError => "SAFETY_ERROR",
            Self::JointLimit => "JOINT_LIMIT",
            Self::WorkspaceViolation => "WORKSPACE_VIOLATION",
            Self::InvalidCommand => "INVALID_COMMAND",
            Self::WrongTarget => "WRONG_TARGET",
            Self::JogEnded => "JOG_ENDED",
            Self::TargetClosed => "TARGET_CLOSED",
            Self::Refused => "REFUSED",
        }
    }

    #[inline]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Init,
            1 => Self::Stop,
            2 => Self::Epoch,
            3 => Self::Lease,
            4 => Self::MotionTimeout,
            5 => Self::DirtyJump,
            6 => Self::BlockedHold,
            7 => Self::KeepoutHold,
            8 => Self::StaticLoadHold,
            9 => Self::Superseded,
            10 => Self::ModelStale,
            11 => Self::BacklogFull,
            12 => Self::JogRequired,
            13 => Self::InvalidJog,
            14 => Self::InvalidModelRev,
            15 => Self::NotRtExecutor,
            16 => Self::OwnerFailed,
            17 => Self::MissingGeneration,
            18 => Self::LeaseLost,
            19 => Self::NoLease,
            20 => Self::EpochMismatch,
            21 => Self::CalibrationBusy,
            22 => Self::MissingSequenceId,
            23 => Self::InvalidSequenceId,
            24 => Self::MotionBusy,
            25 => Self::ConfigBusy,
            26 => Self::StreamsFull,
            27 => Self::DeadlineExpired,
            28 => Self::StreamNotAuthorized,
            29 => Self::SafetyError,
            30 => Self::JointLimit,
            31 => Self::WorkspaceViolation,
            32 => Self::InvalidCommand,
            33 => Self::WrongTarget,
            34 => Self::JogEnded,
            35 => Self::TargetClosed,
            _ => Self::Refused,
        }
    }

    /// Maps an RT refusal code or WS reply `code` / `reason` / `type` string into a [`JogCauseCode`].
    pub fn from_refusal_code(code: &str) -> Self {
        match code {
            "INIT" => Self::Init,
            "STOPPED" | "stopped" => Self::Stop,
            "EPOCH_CHANGE" => Self::Epoch,
            "LEASE_CHANGE" => Self::Lease,
            "MOTION_TIMEOUT" => Self::MotionTimeout,
            "DIRTY_JUMP" => Self::DirtyJump,
            "BLOCKED_HOLD" => Self::BlockedHold,
            "KEEPOUT_HOLD" => Self::KeepoutHold,
            "STATIC_LOAD_HOLD" | "STATIC_LOAD_LIMIT" => Self::StaticLoadHold,
            "SUPERSEDED" => Self::Superseded,
            "MODEL_STALE" | "model_stale" => Self::ModelStale,
            "BACKLOG_FULL" | "backlog_full" => Self::BacklogFull,
            "JOG_REQUIRED" | "jog_required" => Self::JogRequired,
            "INVALID_JOG" | "invalid_jog" => Self::InvalidJog,
            "INVALID_MODEL_REV" | "invalid_model_rev" => Self::InvalidModelRev,
            "NOT_RT_EXECUTOR" | "not_rt_executor" => Self::NotRtExecutor,
            "OWNER_FAILED"
            | "EXECUTOR_UNAVAILABLE"
            | "EXECUTOR_ROUTING_PENDING"
            | "ARM_SILENT"
            | "arm_silent"
            | "executor_routing_pending" => Self::OwnerFailed,
            "MISSING_GENERATION" | "missing_generation" => Self::MissingGeneration,
            "LEASE_LOST" | "lease_lost" => Self::LeaseLost,
            "NO_LEASE" => Self::NoLease,
            "EPOCH_MISMATCH" | "epoch_sync" => Self::EpochMismatch,
            "CALIBRATION_BUSY" | "calibration_busy" => Self::CalibrationBusy,
            "MISSING_SEQUENCE_ID" | "missing_sequence_id" => Self::MissingSequenceId,
            "INVALID_SEQUENCE_ID" | "invalid_sequence_id" => Self::InvalidSequenceId,
            "MOTION_BUSY" => Self::MotionBusy,
            "CONFIG_BUSY" => Self::ConfigBusy,
            "STREAMS_FULL" => Self::StreamsFull,
            "DEADLINE_EXPIRED" => Self::DeadlineExpired,
            "STREAM_NOT_AUTHORIZED" => Self::StreamNotAuthorized,
            "SAFETY_ERROR"
            | "ESTOP_ACTIVE"
            | "FAULT_ACTIVE"
            | "NOT_ARMED"
            | "HANDOVER_SETTLING"
            | "COLLISION_HOLD"
            | "COMMISSIONING_REQUIRED"
            | "MOTION_FORBIDDEN_IN_FAULT_STATE"
            | "TERMINALS_BUSY"
            | "STAMP_REUSED" => Self::SafetyError,
            "JOINT_LIMIT" | "SOFT_LIMIT_EXCEEDED" => Self::JointLimit,
            "WORKSPACE_VIOLATION" => Self::WorkspaceViolation,
            "INVALID_COMMAND" => Self::InvalidCommand,
            "WRONG_TARGET" => Self::WrongTarget,
            "JOG_ENDED" | "jog_ended" => Self::JogEnded,
            "TARGET_CLOSED" => Self::TargetClosed,
            _ => Self::Refused,
        }
    }
}

#[inline]
const fn pack(gen: u64, code: JogCauseCode) -> u64 {
    ((code as u64) << 56) | (gen & GEN_MASK)
}

#[inline]
const fn next_gen(cur: u64) -> u64 {
    let next = (cur & GEN_MASK).wrapping_add(1) & GEN_MASK;
    if next == 0 { 1 } else { next }
}

/// Shared lock-free, zero-allocation monotonic `jog_gen` fence with atomic cause tracking.
#[derive(Debug, Clone)]
pub struct JogFence {
    state: Arc<AtomicU64>,
}

impl Default for JogFence {
    fn default() -> Self {
        Self::new()
    }
}

impl JogFence {
    pub fn new() -> Self {
        Self {
            state: Arc::new(AtomicU64::new(pack(1, JogCauseCode::Init))),
        }
    }

    #[inline]
    pub fn current(&self) -> u64 {
        self.state.load(Ordering::Acquire) & GEN_MASK
    }

    #[inline]
    pub fn snapshot(&self) -> (u64, JogCauseCode) {
        let word = self.state.load(Ordering::Acquire);
        (word & GEN_MASK, JogCauseCode::from_u8((word >> 56) as u8))
    }

    /// Unconditionally advances `jog_gen` by 1 and records `code`.
    #[inline]
    pub fn advance(&self, code: JogCauseCode) -> u64 {
        let mut out = 1;
        let _ = self.state.fetch_update(Ordering::SeqCst, Ordering::SeqCst, |cur| {
            let next = next_gen(cur);
            out = next;
            Some(pack(next, code))
        });
        out
    }

    /// Compare-and-advance `armed -> armed + 1` with `code`.
    ///
    /// Returns `Ok(new_gen)` if `jog_gen` equalled `armed`, or `Err(current_gen)` without
    /// modifying state if `armed == 0` or `jog_gen` already differs.
    #[inline]
    pub fn abort(&self, armed: u64, code: JogCauseCode) -> Result<u64, u64> {
        if armed == 0 || armed > GEN_MASK {
            return Err(self.current());
        }
        let next = next_gen(armed);
        match self.state.fetch_update(Ordering::SeqCst, Ordering::SeqCst, |cur| {
            if (cur & GEN_MASK) == armed {
                Some(pack(next, code))
            } else {
                None
            }
        }) {
            Ok(_) => Ok(next),
            Err(cur) => Err(cur & GEN_MASK),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn initial_state_and_advance_and_conditional_abort() {
        let fence = JogFence::new();
        assert_eq!(fence.current(), 1);
        assert_eq!(fence.snapshot(), (1, JogCauseCode::Init));
        assert_eq!(fence.abort(0, JogCauseCode::Refused), Err(1));
        assert_eq!(fence.abort(2, JogCauseCode::Refused), Err(1));
        assert_eq!(fence.snapshot(), (1, JogCauseCode::Init));
        assert_eq!(fence.abort(1, JogCauseCode::BacklogFull), Ok(2));
        assert_eq!(fence.snapshot(), (2, JogCauseCode::BacklogFull));
        assert_eq!(fence.abort(1, JogCauseCode::ModelStale), Err(2));
        assert_eq!(fence.snapshot(), (2, JogCauseCode::BacklogFull));
        assert_eq!(fence.advance(JogCauseCode::Stop), 3);
        assert_eq!(fence.snapshot(), (3, JogCauseCode::Stop));
    }
}
