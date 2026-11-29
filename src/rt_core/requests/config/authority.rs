//! Owner-side configuration mutation authority and revision checks.

use super::*;

/// Reuses A1's `AdmissionStamp`, `ClosedConnections`, and `ConsumedStamps` alongside
/// `ConfigProposal::check` (`arm`, `boot`, `deadline`, `stop_generation`, `epoch`,
/// `lease_generation`) with zero heap allocations.
pub(crate) fn check_config_authority(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    proposal: &ConfigProposal,
    auth: &ConfigAuthContext,
    enforce_unused_stamp: bool,
) -> Result<(), ConfigError> {
    check_config_authority_inner(core, ctx, proposal, auth, enforce_unused_stamp, true)
}

pub(crate) fn check_config_authority_inner(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    proposal: &ConfigProposal,
    auth: &ConfigAuthContext,
    enforce_unused_stamp: bool,
    enforce_deadline: bool,
) -> Result<(), ConfigError> {
    if crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane) {
        return Err(ConfigError::CalibPrecondition {
            status: 503,
            code: "SAFE_HOLD",
            message: "Configuration mutations are fenced while the arm is in SAFE-HOLD",
        });
    }
    if proposal.stamp.boot.is_zero() || ctx.boot.is_zero() {
        return Err(ConfigError::WrongTarget);
    }
    if auth.admission.connection_id != 0 && core.is_connection_closed(auth.admission.connection_id) {
        return Err(ConfigError::ConnectionClosed);
    }
    if core.estop_request_unapplied() {
        return Err(ConfigError::EpochMismatch {
            current_epoch: core.safety.epoch_id(),
        });
    }
    if core.urgent_stop_unapplied() {
        return Err(ConfigError::Stopped);
    }
    let current = core.authority(ctx);
    let check_now = if enforce_deadline {
        ctx.now
    } else {
        proposal.stamp.deadline
    };
    if let Some(code) = proposal.check(ctx.arm, ctx.boot, check_now, &current) {
        return Err(match code {
            "WRONG_TARGET" => ConfigError::WrongTarget,
            "DEADLINE_EXPIRED" => ConfigError::DeadlineExpired,
            "STOPPED" => ConfigError::Stopped,
            "EPOCH_MISMATCH" => ConfigError::EpochMismatch {
                current_epoch: current.epoch,
            },
            "LEASE_LOST" => ConfigError::LeaseLost,
            _ => ConfigError::WrongTarget,
        });
    }
    if let Some((conn, gen)) = auth.lease_holder {
        if gen == 0 || !core.validate_lease_at(conn.as_str(), gen, ctx.now) {
            return Err(ConfigError::LeaseLost);
        }
    } else if proposal.domain == ConfigDomain::Calibration {
        return Err(ConfigError::LeaseLost);
    }
    if enforce_unused_stamp && core.is_stamp_consumed(auth.admission.request_id) {
        return Err(ConfigError::StampConsumed);
    }
    Ok(())
}

// ============================================================================
// Request, Candidate, Reply, and Exchange payloads (zero-alloc/zero-free on RT)
// ============================================================================
