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

/// Default still-velocity tolerance (rad/s) for bench-only overlap checks when a profile
/// does not declare `resting_pose.max_velocity` / `resting_pose.joint_max_velocities`.
pub const BENCH_ONLY_DEFAULT_STILL_VEL_RAD_S: f32 = 0.01;

const SPEED_SCALE_EPS: f64 = 1e-6;
const STEP_RAD_EPS: f32 = 1e-5;
const AXIS_MOVED_EPS: f32 = 1e-5;

/// Operator-facing English refusal message explaining bench-only limits and what evidence lifts them.
pub const ADAPTER_UNQUALIFIED_MESSAGE: &str = "Motor adapter is doc_based_unqualified (bench-only mode: only enable/disable, stop/E-stop, motor_scan, and single-joint joint-space jog at speed_scale <= 0.1 with step <= 0.1 rad, one axis at a time, are allowed). Complete hardware bench and assembled-arm qualification evidence (causal torque feedback, fault/status verification, and bring-up checklist Stage 6) to lift this restriction.";

/// Still-velocity tolerance (rad/s) for `axis`: uses profile `resting_pose` velocity
/// tolerance when positive and finite, otherwise [`BENCH_ONLY_DEFAULT_STILL_VEL_RAD_S`] (`0.01`).
#[inline]
pub fn bench_still_velocity_tol(cfg: &crate::model::ArmConfig, axis: usize) -> f32 {
    cfg.resting_pose
        .as_ref()
        .and_then(|rp| {
            let v = rp
                .joint_max_velocities
                .get(axis)
                .copied()
                .unwrap_or(rp.max_velocity);
            (v.is_finite() && v > 0.0).then_some(v)
        })
        .unwrap_or(BENCH_ONLY_DEFAULT_STILL_VEL_RAD_S)
}

/// Zero-allocation check for whether a joint-space jog target satisfies bench-only bounds:
/// explicit `speed_scale <= 0.1`, no active trajectory, no other axis exceeding still-velocity
/// tolerance (`measured_velocities` / `commanded_velocities`), at most one axis moved from
/// `commanded`, and `|delta| <= 0.1 rad`.
pub fn check_bench_only_joint_jog(
    arm_cfg: &crate::model::ArmConfig,
    commanded: &[f32],
    commanded_velocities: &[f32],
    measured_velocities: &[f32],
    has_active_trajectory: bool,
    target: &[f32],
    speed_scale: Option<f64>,
) -> Result<(), &'static str> {
    if has_active_trajectory {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    }
    let Some(scale) = speed_scale else {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    };
    if !scale.is_finite() || scale <= 0.0 || scale > BENCH_ONLY_MAX_SPEED_SCALE + SPEED_SCALE_EPS {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    }
    if commanded.len() != target.len()
        || commanded_velocities.len() != commanded.len()
        || measured_velocities.len() != commanded.len()
    {
        return Err(ADAPTER_UNQUALIFIED_CODE);
    }
    let mut moved_axis: Option<usize> = None;
    for (i, (&c, &t)) in commanded.iter().zip(target.iter()).enumerate() {
        if !c.is_finite() || !t.is_finite() {
            return Err(ADAPTER_UNQUALIFIED_CODE);
        }
        let delta = (t - c).abs();
        if delta > AXIS_MOVED_EPS {
            if moved_axis.is_some() || delta > BENCH_ONLY_MAX_STEP_RAD + STEP_RAD_EPS {
                return Err(ADAPTER_UNQUALIFIED_CODE);
            }
            moved_axis = Some(i);
        }
    }
    for i in 0..commanded.len() {
        if moved_axis == Some(i) {
            continue;
        }
        let tol = bench_still_velocity_tol(arm_cfg, i);
        let mv = measured_velocities[i];
        let cv = commanded_velocities[i];
        if !mv.is_finite() || mv.abs() > tol || !cv.is_finite() || cv.abs() > tol {
            return Err(ADAPTER_UNQUALIFIED_CODE);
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
