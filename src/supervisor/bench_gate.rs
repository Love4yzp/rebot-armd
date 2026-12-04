//! Bench-only admission gate for `doc_based_unqualified` motor adapters (RobStride, FashionStar).
//!
//! While a driver is `doc_based_unqualified`, admission permits only:
//! - enable / disable, stop / E-stop, clear fault, and `motor_scan`
//! - single-joint joint-space jog with `speed_scale <= 0.1` and per-step amplitude `<= 0.1 rad`
//!
//! All other motion families (Cartesian jog, park/home, gravity compensation, policies,
//! sequences, grasp/place, `measure_multiview`, teleop servo streams, and multi-joint or
//! fast/large joint jogs) are refused with `ADAPTER_UNQUALIFIED`.

use crate::supervisor::{ArmError, SupervisorInner};

/// Canonical refusal code for operations disallowed in `doc_based_unqualified` bench-only mode.
pub const ADAPTER_UNQUALIFIED_CODE: &str = "ADAPTER_UNQUALIFIED";

/// Maximum permitted `speed_scale` for single-joint joint-space jog in bench-only mode.
pub const BENCH_ONLY_MAX_SPEED_SCALE: f64 = 0.1;

/// Maximum permitted per-step joint delta (rad) for single-joint joint-space jog in bench-only mode.
pub const BENCH_ONLY_MAX_STEP_RAD: f32 = 0.1;

const SPEED_SCALE_EPS: f64 = 1e-6;
const STEP_RAD_EPS: f32 = 1e-5;
const AXIS_MOVED_EPS: f32 = 1e-5;
const VEL_MOVING_EPS: f32 = 1e-4;

/// Operator-facing English refusal message explaining bench-only limits and what evidence lifts them.
pub const ADAPTER_UNQUALIFIED_MESSAGE: &str = "Motor adapter is doc_based_unqualified (bench-only mode: only enable/disable, stop/E-stop, motor_scan, and single-joint joint-space jog at speed_scale <= 0.1 with step <= 0.1 rad, one axis at a time, are allowed). Complete hardware bench and assembled-arm qualification evidence (causal torque feedback, fault/status verification, and bring-up checklist Stage 6) to lift this restriction.";

/// Zero-allocation check for whether a joint-space jog target satisfies bench-only bounds:
/// explicit `speed_scale <= 0.1`, no active trajectory, no axis with nonzero commanded velocity,
/// at most one axis moved from `commanded`, and `|delta| <= 0.1 rad`.
pub fn check_bench_only_joint_jog(
    commanded: &[f32],
    commanded_velocities: &[f32],
    has_active_trajectory: bool,
    target: &[f32],
    speed_scale: Option<f64>,
) -> Result<(), &'static str> {
    if has_active_trajectory {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    }
    if commanded_velocities.len() != commanded.len()
        || commanded_velocities
            .iter()
            .any(|&v| !v.is_finite() || v.abs() > VEL_MOVING_EPS)
    {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    }
    let Some(scale) = speed_scale else {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    };
    if !scale.is_finite() || scale <= 0.0 || scale > BENCH_ONLY_MAX_SPEED_SCALE + SPEED_SCALE_EPS {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    }
    if commanded.len() != target.len() {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    }
    let mut changed_axes = 0usize;
    for (&c, &t) in commanded.iter().zip(target.iter()) {
        if !c.is_finite() || !t.is_finite() {
            return Err(ADAPTER_UNQUALIFIED_CODE);
        }
        let delta = (t - c).abs();
        if delta > AXIS_MOVED_EPS {
            changed_axes += 1;
            if changed_axes > 1 || delta > BENCH_ONLY_MAX_STEP_RAD + STEP_RAD_EPS {
                return Err(ADAPTER_UNQUALIFIED_CODE);
            }
        }
    }
    Ok(())
}

/// Builds the canonical `409 ADAPTER_UNQUALIFIED` [`ArmError`] naming the refused operation.
pub fn adapter_unqualified_arm_error(operation: &str) -> ArmError {
    ArmError::Rejected {
        status: 409,
        code: ADAPTER_UNQUALIFIED_CODE.into(),
        message: format!("{operation} refused in bench-only mode: {ADAPTER_UNQUALIFIED_MESSAGE}"),
    }
}

impl SupervisorInner {
    /// Zero-allocation check: true iff the attached motor driver is `doc_based_unqualified`.
    /// Damiao, Feetech, Sim, and driverless Mock always return `false`.
    #[inline]
    pub(crate) fn is_doc_based_unqualified(&self) -> bool {
        if self.core.doc_based_unqualified() {
            return true;
        }
        let Some(ref slot) = self.driver else {
            return false;
        };
        slot.try_with_ref(|drv| drv.is_doc_based_unqualified())
            .unwrap_or(false)
    }
}
