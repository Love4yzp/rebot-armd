//! Joint-limit diagnostics for a failed bounded Cartesian sample.

use super::{
    check_planning_limits_f64, hard_ik_search_bounds, solve_ik_in_frame, JointLimit, MotionError,
    PlanInput, PlanningScope, Pose, MAX_SAMPLE_JUMP_RAD,
};

/// Re-solve the failed sample for diagnostics only. The caller always refuses the sample.
pub(super) fn check_sample_limit(
    input: &PlanInput,
    sample: &Pose,
    seed: &[f64; 6],
    bounds: (&[f64; 6], &[f64; 6]),
    yaw_free: bool,
    s: f64,
) -> Result<(), MotionError> {
    let arm_dof = input.arm.arm_dof();
    let solve_nearby = |lo: &[f64; 6], hi: &[f64; 6]| {
        let sol = solve_ik_in_frame(input, sample, seed, lo, hi, yaw_free);
        let nearby = (0..arm_dof).all(|i| (sol.q[i] - seed[i]).abs() <= MAX_SAMPLE_JUMP_RAD);
        (sol.ok && nearby).then_some(sol.q)
    };

    if input
        .limits
        .iter()
        .take(arm_dof)
        .any(JointLimit::has_custom_planning_limits)
    {
        let (hard_lo, hard_hi) = hard_ik_search_bounds(&input.limits, arm_dof);
        if let Some(q) = solve_nearby(&hard_lo, &hard_hi) {
            check_planning_limits_f64(&q, &input.limits, PlanningScope::first_n(arm_dof), Some(s))?;
        }
    }

    let Some(q) = solve_nearby(&[f64::NEG_INFINITY; 6], &[f64::INFINITY; 6]) else {
        return Ok(());
    };
    let (lo, hi) = bounds;
    for (i, limit) in input.limits.iter().take(arm_dof).enumerate() {
        // Bounded IK already permits recovering from a seed in the limit margin. Identify
        // a joint that would need to move past what that solve allows.
        if q[i] < lo[i].min(seed[i]) || q[i] > hi[i].max(seed[i]) {
            return Err(MotionError::PlanningLimitExceeded {
                joint: limit.name.clone(),
                value: q[i],
                min: lo[i],
                max: hi[i],
                s: Some(s),
            });
        }
    }
    Ok(())
}
