//! Unified post-mutex dispatch authority for external end-effector I/O (`tool_io`).
//!
//! Every non-teardown actuation request (leased WS, macro sequence/grasp/place, or operator
//! escape hatch) must present a [`ToolIoAuthority`] captured at ingress/admission and verified
//! **after** acquiring `ToolIoRuntime::commands` against a fresh lock-free [`ArmSafetyView`] and
//! [`ArmSupervisor`] disconnect fences. This eliminates check-before-wait TOCTOU races across
//! urgent Stop, E-Stop, Fault, SAFE-HOLD, lease loss/preemption, socket close, and macro
//! cancellation.

use crate::supervisor::{AdmissionStamp, ArmSupervisor};

use super::safety::{ArmSafetyView, ToolIoRuntime};
use super::EndEffectorError;

/// Semantic class of an external tool I/O actuation command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ToolIoDispatchKind {
    Engage,
    Release,
    EmergencyCut,
    Takeover,
}

/// Authoritative dispatch proof presented to [`ToolIoRuntime`] and re-verified after acquiring
/// the command serialization mutex.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToolIoAuthority {
    /// Leased WebSocket command (`/api/v1/tool/io`) carrying its ingress-captured [`AdmissionStamp`].
    LeasedWs {
        stamp: AdmissionStamp,
        lease_generation: u64,
        supplied_epoch: Option<u64>,
    },
    /// Active macro action (`sequences`, `grasp`, `place`) carrying its parent `MacroCtx` action ID
    /// and immutable admission [`AdmissionStamp`].
    MacroAction {
        action_id: u64,
        stamp: AdmissionStamp,
    },
    /// Operator-authenticated escape hatch (`POST /api/v1/tool/io/release` or WS
    /// `/api/v1/tool/io/release`), permitted only under E-Stop/Fault/SAFE-HOLD/EStopRetention or
    /// disarmed-unleased states.
    OperatorEscape {
        stamp: AdmissionStamp,
        lease_generation: u64,
    },
}

/// Typed refusal returned by authorized [`ToolIoRuntime`] commands after acquiring `commands`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ToolIoCommandError {
    EStopOrFault { epoch: u64, message: &'static str },
    Stopped { epoch: u64 },
    ActionCancelled { epoch: u64 },
    LeaseLost { epoch: u64 },
    EpochMismatch { epoch: u64 },
    LeaseRequired { epoch: u64, message: &'static str },
    OperatorRequired { epoch: u64, operation: &'static str },
    EndEffector(EndEffectorError),
}

impl ToolIoCommandError {
    /// True when the error indicates that the caller's dispatch authority was superseded by a
    /// stop, safety transition, lease change, or action cancellation (macro callers map this to
    /// `Stop::Cancelled`).
    pub fn is_authority_revoked(&self) -> bool {
        matches!(
            self,
            Self::EStopOrFault { .. }
                | Self::Stopped { .. }
                | Self::ActionCancelled { .. }
                | Self::LeaseLost { .. }
                | Self::EpochMismatch { .. }
                | Self::LeaseRequired { .. }
        )
    }
}

/// Verify `authority` against fresh live state **while holding `ToolIoRuntime::commands`**.
pub(crate) fn verify_dispatch_authority<F>(
    rt: &ToolIoRuntime,
    supervisor: &ArmSupervisor,
    live: ArmSafetyView,
    authority: ToolIoAuthority,
    kind: ToolIoDispatchKind,
    recheck_auth: F,
) -> Result<(), ToolIoCommandError>
where
    F: FnOnce() -> Result<(), &'static str>,
{
    match authority {
        ToolIoAuthority::LeasedWs {
            stamp,
            lease_generation,
            supplied_epoch,
        } => {
            if live.in_safe_hold {
                return Err(ToolIoCommandError::EStopOrFault {
                    epoch: live.epoch,
                    message: "cannot send leased tool I/O command while arm is in SAFE-HOLD; use operator release escape hatch",
                });
            }
            if kind == ToolIoDispatchKind::Engage && live.is_estop_or_fault() {
                return Err(ToolIoCommandError::EStopOrFault {
                    epoch: live.epoch,
                    message: "cannot engage suction while arm is in E-Stop or Fault",
                });
            }
            if supplied_epoch.is_some_and(|e| e != live.epoch) || live.epoch != stamp.estop_epoch {
                return Err(ToolIoCommandError::EpochMismatch { epoch: live.epoch });
            }
            if live.stop_generation != stamp.stop_gen {
                return Err(ToolIoCommandError::Stopped { epoch: live.epoch });
            }
            if stamp.connection_id != 0 && supervisor.is_connection_fenced_closed(stamp.connection_id)
            {
                return Err(ToolIoCommandError::LeaseLost { epoch: live.epoch });
            }
            if !live.lease_active
                || live.lease_generation != lease_generation
                || (stamp.lease_gen != 0 && live.lease_generation != stamp.lease_gen)
            {
                return Err(ToolIoCommandError::LeaseLost { epoch: live.epoch });
            }
            Ok(())
        }
        ToolIoAuthority::MacroAction { action_id, stamp } => {
            // Macros must never actuate (neither engage nor vent/drop a held payload) once E-Stop,
            // Fault, or SAFE-HOLD is active; BoundedRetention governs safety behavior instead.
            if live.is_estop_or_fault() {
                return Err(ToolIoCommandError::EStopOrFault {
                    epoch: live.epoch,
                    message: "macro tool I/O refused while arm is in E-Stop, Fault, or SAFE-HOLD",
                });
            }
            if live.epoch != stamp.estop_epoch {
                return Err(ToolIoCommandError::EpochMismatch { epoch: live.epoch });
            }
            if live.stop_generation != stamp.stop_gen {
                return Err(ToolIoCommandError::Stopped { epoch: live.epoch });
            }
            if stamp.connection_id != 0 && supervisor.is_connection_fenced_closed(stamp.connection_id)
            {
                return Err(ToolIoCommandError::LeaseLost { epoch: live.epoch });
            }
            if stamp.lease_gen != 0 {
                if !live.lease_active || live.lease_generation != stamp.lease_gen {
                    return Err(ToolIoCommandError::LeaseLost { epoch: live.epoch });
                }
            } else if live.lease_enabled {
                return Err(ToolIoCommandError::LeaseLost { epoch: live.epoch });
            }
            if live.active_macro_id != Some(action_id) {
                return Err(ToolIoCommandError::ActionCancelled { epoch: live.epoch });
            }
            Ok(())
        }
        ToolIoAuthority::OperatorEscape {
            stamp,
            lease_generation,
        } => {
            if let Err(operation) = recheck_auth() {
                return Err(ToolIoCommandError::OperatorRequired {
                    epoch: live.epoch,
                    operation,
                });
            }
            if stamp.connection_id != 0 && supervisor.is_connection_fenced_closed(stamp.connection_id)
            {
                return Err(ToolIoCommandError::LeaseLost { epoch: live.epoch });
            }
            if !rt.allow_lease_free_release(live) {
                return Err(ToolIoCommandError::LeaseRequired {
                    epoch: live.epoch,
                    message: "lease-free vacuum release is only permitted during E-Stop/Fault, bounded retention, or when no lease is held and the arm is disarmed; use leased /api/v1/tool/io",
                });
            }
            if live.epoch != stamp.estop_epoch {
                return Err(ToolIoCommandError::EpochMismatch { epoch: live.epoch });
            }
            if live.lease_generation != 0 && live.lease_generation != lease_generation {
                return Err(ToolIoCommandError::LeaseRequired {
                    epoch: live.epoch,
                    message: "lease ownership changed while awaiting release; retry with current state",
                });
            }
            Ok(())
        }
    }
}
