//! Table-floor clamp and candidate-pose bisection for the WASM jog step (1.6.5 A3).
//!
//! Pure and alloc-free: checks the end-link origin and every end-frame check point
//! (`workspace.check_points_end_m`, including gripper corners across the jaw opening) against
//! `workspace.floor_z_m + jog_floor_margin_m`. Moving up from below the floor is always allowed:
//! each check point's per-step lower bound is `min(jog_floor_z_m, z_ref[i])`.

use super::snapshot::{JogModel, JOG_MAX_DOF};
use crate::kinematics::{Pose, Vec3};

/// Upper bound on deduplicated end-frame check points stored in a `JogModel` (stack-allocated).
pub const MAX_FLOOR_CHECK_POINTS: usize = 64;
/// Distance above `jog_floor_z_m` below which a downward velocity component clamps straight to 0 (m).
pub const FLOOR_SNAP_M: f64 = 5e-5;
/// Numerical slack for floor intrusion checks (m).
pub const FLOOR_EPS_M: f64 = 1e-6;
/// Bisection iterations to land a candidate step on the floor plane (Fable spec §2.2).
pub const FLOOR_BISECT_ITERS: usize = 4;
/// Maximum vertical lift compensation for pure-horizontal FK/scaling bowing at the floor (m).
pub const MAX_LATERAL_BOW_COMP_M: f64 = 2e-3;

/// Per-step floor lower bounds computed at `q_ref`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct FloorLimits {
    pub floor_z: f64,
    pub z_ref_min: f64,
    limits: [f64; MAX_FLOOR_CHECK_POINTS],
    count: usize,
}

#[inline]
fn point_world_z(end: &Pose, pt: &[f64; 3]) -> f64 {
    end.p[2] + end.r[2][0] * pt[0] + end.r[2][1] * pt[1] + end.r[2][2] * pt[2]
}

impl FloorLimits {
    /// Compute per-check-point lower bounds `min(jog_floor_z_m, z_ref[i])` at `f_ref_end`.
    /// Returns `None` when the model has no workspace floor.
    pub fn compute(m: &JogModel, f_ref_end: &Pose) -> Option<Self> {
        let floor_z = m.jog_floor_z_m?;
        let pts = &m.floor_check_points;
        let count = pts.len().min(MAX_FLOOR_CHECK_POINTS);
        let mut limits = [floor_z; MAX_FLOOR_CHECK_POINTS];
        let mut z_ref_min = f64::INFINITY;
        for (i, pt) in pts.iter().enumerate().take(count) {
            let z = point_world_z(f_ref_end, pt);
            if z < z_ref_min {
                z_ref_min = z;
            }
            limits[i] = floor_z.min(z);
        }
        if count == 0 {
            z_ref_min = f_ref_end.p[2];
            limits[0] = floor_z.min(z_ref_min);
            return Some(Self { floor_z, z_ref_min, limits, count: 1 });
        }
        Some(Self { floor_z, z_ref_min, limits, count })
    }

    /// Maximum downward intrusion below `limits[i]` across all check points at `end` (m, >= 0).
    pub fn intrusion(&self, m: &JogModel, end: &Pose) -> f64 {
        let pts = &m.floor_check_points;
        if pts.is_empty() {
            return (self.limits[0] - end.p[2]).max(0.0);
        }
        let mut worst = 0.0f64;
        for (i, pt) in pts.iter().enumerate().take(self.count) {
            let z = point_world_z(end, pt);
            let d = self.limits[i] - z;
            if d > worst {
                worst = d;
            }
        }
        worst
    }

    /// Clamp a negative base-frame vertical velocity `v_b[2]` so the commanded step stays at or
    /// above `floor_z`, preserving lateral `(v_b[0], v_b[1])` motion along the table.
    /// When `clamp_step` is false, only clamps when already at or below `floor_z + FLOOR_SNAP_M`.
    pub fn clamp_downward_velocity(&self, v_b: &mut Vec3, dt: f64, clamp_step: bool) -> bool {
        if v_b[2] >= 0.0 {
            return false;
        }
        let room_z = (self.z_ref_min - self.floor_z).max(0.0);
        if room_z <= FLOOR_SNAP_M {
            v_b[2] = 0.0;
            return true;
        }
        if clamp_step && -v_b[2] * dt > room_z {
            v_b[2] = -(room_z / dt);
            return true;
        }
        false
    }

    /// Check candidate joint pose `q_cand` against `self.limits`; if any check point drops below
    /// its bound by more than `FLOOR_EPS_M`, bisect along `[q_ref, q_cand]` for
    /// [`FLOOR_BISECT_ITERS`] iterations to land on the plane.
    /// Returns `(q_clamped, t_factor, clamped)`.
    pub fn bisect_to_floor(
        &self,
        m: &JogModel,
        q_ref: &[f64; JOG_MAX_DOF],
        q_cand: &[f64; JOG_MAX_DOF],
    ) -> ([f64; JOG_MAX_DOF], f64, bool) {
        if self.intrusion(m, &m.frames(q_cand).end) <= FLOOR_EPS_M {
            return (*q_cand, 1.0, false);
        }
        let n = m.arm_dof;
        let mut lo = 0.0f64;
        let mut hi = 1.0f64;
        for _ in 0..FLOOR_BISECT_ITERS {
            let mid = 0.5 * (lo + hi);
            let mut q_mid = *q_ref;
            for j in 0..n {
                q_mid[j] = q_ref[j] + mid * (q_cand[j] - q_ref[j]);
            }
            if self.intrusion(m, &m.frames(&q_mid).end) <= FLOOR_EPS_M {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let mut q_out = *q_ref;
        for j in 0..n {
            q_out[j] = q_ref[j] + lo * (q_cand[j] - q_ref[j]);
        }
        (q_out, lo, true)
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
#[path = "floor_tests.rs"]
mod tests;
