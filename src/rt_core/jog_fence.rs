//! Monotonic per-arm `jog_gen` gesture fence and atomic cause code (wasm-jog §2.1).
//!
//! Packs `(code: 6 bits, lease_gen: 26 bits, gen: 32 bits)` into a single `AtomicU64` so
//! lease transitions, lease-bound aborts, and `(jog_gen, jog_cause)` observation snapshots
//! linearize atomically with zero tearing, zero allocations, and zero locks.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

const GEN_BITS: u32 = 32;
const GEN_MASK: u64 = (1u64 << GEN_BITS) - 1;
const LEASE_SHIFT: u32 = GEN_BITS;
const LEASE_BITS: u32 = 26;
const LEASE_MASK: u64 = (1u64 << LEASE_BITS) - 1;
const CODE_SHIFT: u32 = LEASE_SHIFT + LEASE_BITS;
const CODE_MASK: u64 = (1u64 << (64 - CODE_SHIFT)) - 1;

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

const _: () = assert!((JogCauseCode::Refused as u64) <= CODE_MASK);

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
const fn pack(gen: u64, lease_gen: u64, code: JogCauseCode) -> u64 {
    (((code as u64) & CODE_MASK) << CODE_SHIFT)
        | ((lease_gen & LEASE_MASK) << LEASE_SHIFT)
        | (gen & GEN_MASK)
}

#[inline]
const fn packed_gen(word: u64) -> u64 {
    word & GEN_MASK
}

#[inline]
const fn packed_lease(word: u64) -> u64 {
    (word >> LEASE_SHIFT) & LEASE_MASK
}

#[inline]
const fn packed_code(word: u64) -> JogCauseCode {
    JogCauseCode::from_u8(((word >> CODE_SHIFT) & CODE_MASK) as u8)
}

#[inline]
const fn next_gen(cur: u64) -> u64 {
    let next = (cur & GEN_MASK).wrapping_add(1) & GEN_MASK;
    if next == 0 { 1 } else { next }
}

/// Shared lock-free, zero-allocation monotonic `jog_gen` fence with atomic lease and cause tracking.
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
            state: Arc::new(AtomicU64::new(pack(1, 0, JogCauseCode::Init))),
        }
    }

    #[inline]
    pub fn current(&self) -> u64 {
        packed_gen(self.state.load(Ordering::Acquire))
    }

    #[inline]
    pub fn snapshot(&self) -> (u64, JogCauseCode) {
        let word = self.state.load(Ordering::Acquire);
        (packed_gen(word), packed_code(word))
    }

    #[inline]
    pub fn active_lease(&self) -> u64 {
        packed_lease(self.state.load(Ordering::Acquire))
    }

    /// Unconditionally advances `jog_gen` by 1 and records `code`, preserving the packed lease.
    #[inline]
    pub fn advance(&self, code: JogCauseCode) -> u64 {
        let mut out = 1;
        let _ = self.state.fetch_update(Ordering::SeqCst, Ordering::SeqCst, |cur| {
            let next = next_gen(cur);
            out = next;
            Some(pack(next, packed_lease(cur), code))
        });
        out
    }

    /// Atomically updates the packed lease generation to `new_lease`.
    ///
    /// Returns `None` without bumping `jog_gen` if the packed lease already equals `new_lease`;
    /// otherwise atomically sets `lease = new_lease`, increments `jog_gen`, and records
    /// [`JogCauseCode::Lease`].
    #[inline]
    pub fn set_lease(&self, new_lease: u64) -> Option<u64> {
        let target_lease = new_lease & LEASE_MASK;
        let mut out = None;
        let _ = self.state.fetch_update(Ordering::SeqCst, Ordering::SeqCst, |cur| {
            if packed_lease(cur) == target_lease {
                out = None;
                None
            } else {
                let next = next_gen(cur);
                out = Some(next);
                Some(pack(next, target_lease, JogCauseCode::Lease))
            }
        });
        out
    }

    /// Atomically clears the packed lease to `0` and advances `jog_gen` with
    /// [`JogCauseCode::Lease`] iff the packed lease currently equals `expected_lease` (`!= 0`).
    #[inline]
    pub fn clear_lease_if(&self, expected_lease: u64) -> Option<u64> {
        if expected_lease == 0 || expected_lease > LEASE_MASK {
            return None;
        }
        let mut out = None;
        let _ = self.state.fetch_update(Ordering::SeqCst, Ordering::SeqCst, |cur| {
            if packed_lease(cur) == expected_lease {
                let next = next_gen(cur);
                out = Some(next);
                Some(pack(next, 0, JogCauseCode::Lease))
            } else {
                out = None;
                None
            }
        });
        out
    }

    /// Compare-and-advance `armed -> armed + 1` with `code`, preserving the packed lease.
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
            if packed_gen(cur) == armed {
                Some(pack(next, packed_lease(cur), code))
            } else {
                None
            }
        }) {
            Ok(_) => Ok(next),
            Err(cur) => Err(packed_gen(cur)),
        }
    }

    /// Lease-bound compare-and-advance `armed -> armed + 1` with `code` in a single atomic CAS.
    ///
    /// Succeeds iff `lease_gen` is non-zero, equals the packed active lease, and `armed` equals
    /// the current `jog_gen`. Displaced sockets and non-holders are guaranteed no-ops.
    #[inline]
    pub fn abort_for_lease(
        &self,
        lease_gen: u64,
        armed: u64,
        code: JogCauseCode,
    ) -> Result<u64, u64> {
        if lease_gen == 0 || lease_gen > LEASE_MASK || armed == 0 || armed > GEN_MASK {
            return Err(self.current());
        }
        let next = next_gen(armed);
        match self.state.fetch_update(Ordering::SeqCst, Ordering::SeqCst, |cur| {
            if packed_lease(cur) == lease_gen && packed_gen(cur) == armed {
                Some(pack(next, lease_gen, code))
            } else {
                None
            }
        }) {
            Ok(_) => Ok(next),
            Err(cur) => Err(packed_gen(cur)),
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

    #[test]
    fn lease_bound_set_clear_and_abort_linearize_atomically() {
        let fence = JogFence::new();
        assert_eq!(fence.active_lease(), 0);

        // set_lease(1) advances jog_gen and packs lease 1; repeat is a no-op.
        assert_eq!(fence.set_lease(1), Some(2));
        assert_eq!(fence.active_lease(), 1);
        assert_eq!(fence.snapshot(), (2, JogCauseCode::Lease));
        assert_eq!(fence.set_lease(1), None);
        assert_eq!(fence.current(), 2);

        // Preemption: set_lease(2) advances jog_gen and packs lease 2.
        assert_eq!(fence.set_lease(2), Some(3));
        assert_eq!(fence.active_lease(), 2);
        assert_eq!(fence.snapshot(), (3, JogCauseCode::Lease));

        // Major 1: late clear_lease_if(1) from displaced socket is a strict no-op.
        assert_eq!(fence.clear_lease_if(1), None);
        assert_eq!(fence.clear_lease_if(0), None);
        assert_eq!(fence.active_lease(), 2);
        assert_eq!(fence.snapshot(), (3, JogCauseCode::Lease));

        // Blocker 1: abort_for_lease with stale lease (1) or un-leased (0) is a strict no-op.
        assert_eq!(fence.abort_for_lease(1, 3, JogCauseCode::BacklogFull), Err(3));
        assert_eq!(fence.abort_for_lease(0, 3, JogCauseCode::BacklogFull), Err(3));
        assert_eq!(fence.active_lease(), 2);
        assert_eq!(fence.snapshot(), (3, JogCauseCode::Lease));

        // Active lease holder (2) aborting current gen (3) succeeds and preserves packed lease 2.
        assert_eq!(fence.abort_for_lease(2, 3, JogCauseCode::BacklogFull), Ok(4));
        assert_eq!(fence.active_lease(), 2);
        assert_eq!(fence.snapshot(), (4, JogCauseCode::BacklogFull));

        // Duplicate abort for old gen (3) is a no-op.
        assert_eq!(fence.abort_for_lease(2, 3, JogCauseCode::ModelStale), Err(4));
        assert_eq!(fence.snapshot(), (4, JogCauseCode::BacklogFull));

        // Current lease holder disconnect clears lease and advances jog_gen with Lease cause.
        assert_eq!(fence.clear_lease_if(2), Some(5));
        assert_eq!(fence.active_lease(), 0);
        assert_eq!(fence.snapshot(), (5, JogCauseCode::Lease));
        assert_eq!(fence.clear_lease_if(2), None);
    }
}
