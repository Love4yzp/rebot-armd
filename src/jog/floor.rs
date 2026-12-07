//! Table-floor clamp and candidate-pose bisection for the WASM jog step (1.6.5 A3).
//!
//! Pure and alloc-free: checks the end-link origin, every end-frame check point
//! (`workspace.check_points_end_m`, including gripper corners across the jaw opening), and
//! non-base `workspace.link_capsules` against `workspace.floor_z_m + jog_floor_margin_m`.
//! Moving up from below the floor is always allowed: each checked element's per-step lower
//! bound is `min(jog_floor_z_m, z_ref[i])`.

use super::snapshot::{JogModel, JOG_MAX_DOF};
use crate::chain::ChainFrames;
use crate::kinematics::{Pose, Vec3};
use crate::model::MAX_LINK_CAPSULES;

/// Upper bound on deduplicated end-frame check points stored in a `JogModel` (stack-allocated).
pub const MAX_FLOOR_CHECK_POINTS: usize = 64;
const MAX_FLOOR_ITEMS: usize = MAX_FLOOR_CHECK_POINTS + MAX_LINK_CAPSULES;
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
    limits: [f64; MAX_FLOOR_ITEMS],
    z_refs: [f64; MAX_FLOOR_ITEMS],
    pt_count: usize,
    cap_count: usize,
}

#[inline]
fn point_world_z(pose: &Pose, pt: &[f64; 3]) -> f64 {
    pose.p[2] + pose.r[2][0] * pt[0] + pose.r[2][1] * pt[1] + pose.r[2][2] * pt[2]
}

#[inline]
fn capsule_min_z(cap: &super::snapshot::FloorCapsule, f: &ChainFrames) -> f64 {
    let pose = cap.frame.pose(f);
    let za = point_world_z(&pose, &cap.a_m);
    let zb = point_world_z(&pose, &cap.b_m);
    za.min(zb) - cap.radius_m
}

/// Clearance above `workspace.floor_z_m` for non-base link capsules (m) so WASM jog clamps
/// every capsule checked by `armd`'s hard floor (`src/chain.rs:755`) before any daemon
/// `WORKSPACE_VIOLATION`, without shifting the end-point stop plane (`floor_z_m + jog_floor_margin_m`).
const CAPSULE_FLOOR_CLEARANCE_M: f64 = 0.002;

/// Lowest world-Z across end origin and `check_points_end_m` for `f` (m).
pub(crate) fn min_pose_z(m: &JogModel, f: &ChainFrames) -> f64 {
    let mut z_min = if m.floor_check_points.is_empty() {
        f.end.p[2]
    } else {
        f64::INFINITY
    };
    for pt in m.floor_check_points.iter().take(MAX_FLOOR_CHECK_POINTS) {
        let z = point_world_z(&f.end, pt);
        if z < z_min {
            z_min = z;
        }
    }
    z_min
}

/// Lowest world-Z across all non-base `workspace.link_capsules` for `f` (m), or `None` if none.
pub(crate) fn min_capsule_pose_z(m: &JogModel, f: &ChainFrames) -> Option<f64> {
    let mut z_min = f64::INFINITY;
    for cap in m.floor_capsules.iter().take(MAX_LINK_CAPSULES) {
        let z = capsule_min_z(cap, f);
        if z < z_min {
            z_min = z;
        }
    }
    z_min.is_finite().then_some(z_min)
}

impl FloorLimits {
    /// Compute per-element lower bounds `min(bound, z_ref[i])` at `f_ref`.
    /// End origin and `check_points_end_m` use `jog_floor_z_m = floor_z_m + jog_floor_margin_m`;
    /// every non-base link capsule checked by `armd`'s hard floor uses
    /// `min(jog_floor_z_m, hard_floor_z_m + 2 mm)` so the client clamps before any daemon refusal.
    /// Returns `None` when the model has no workspace floor.
    pub fn compute(m: &JogModel, f_ref: &ChainFrames) -> Option<Self> {
        let floor_z = m.jog_floor_z_m?;
        let capsule_floor = m
            .hard_floor_z_m
            .map_or(floor_z, |hf| (hf + CAPSULE_FLOOR_CLEARANCE_M).min(floor_z));
        let pt_count = m.floor_check_points.len().min(MAX_FLOOR_CHECK_POINTS);
        let mut limits = [floor_z; MAX_FLOOR_ITEMS];
        let mut z_refs = [0.0f64; MAX_FLOOR_ITEMS];
        let mut z_ref_min = f64::INFINITY;
        for (i, pt) in m.floor_check_points.iter().enumerate().take(pt_count) {
            let z = point_world_z(&f_ref.end, pt);
            if z < z_ref_min {
                z_ref_min = z;
            }
            z_refs[i] = z;
            limits[i] = floor_z.min(z);
        }
        let base_idx = if pt_count == 0 {
            let z = f_ref.end.p[2];
            z_ref_min = z;
            z_refs[0] = z;
            limits[0] = floor_z.min(z);
            1
        } else {
            pt_count
        };
        let cap_count = m.floor_capsules.len().min(MAX_LINK_CAPSULES);
        for (ci, cap) in m.floor_capsules.iter().enumerate().take(cap_count) {
            let z = capsule_min_z(cap, f_ref);
            z_refs[base_idx + ci] = z;
            limits[base_idx + ci] = capsule_floor.min(z);
        }
        Some(Self { floor_z, z_ref_min, limits, z_refs, pt_count, cap_count })
    }

    /// Maximum downward intrusion below `limits[i]` across all check points and non-base capsules (m, >= 0).
    pub fn intrusion(&self, m: &JogModel, f: &ChainFrames) -> f64 {
        let mut worst = 0.0f64;
        let base_idx = if self.pt_count == 0 {
            let d = self.limits[0] - f.end.p[2];
            if d > worst {
                worst = d;
            }
            1
        } else {
            for (i, pt) in m.floor_check_points.iter().enumerate().take(self.pt_count) {
                let d = self.limits[i] - point_world_z(&f.end, pt);
                if d > worst {
                    worst = d;
                }
            }
            self.pt_count
        };
        for (ci, cap) in m.floor_capsules.iter().enumerate().take(self.cap_count) {
            let d = self.limits[base_idx + ci] - capsule_min_z(cap, f);
            if d > worst {
                worst = d;
            }
        }
        worst
    }

    /// True iff every checked element (end origin / check points and all non-base capsules)
    /// moved strictly lower than its `q_ref` height by more than `FLOOR_EPS_M`.
    pub fn all_elements_lower(&self, m: &JogModel, f: &ChainFrames) -> bool {
        let base_idx = if self.pt_count == 0 {
            if f.end.p[2] >= self.z_refs[0] - FLOOR_EPS_M {
                return false;
            }
            1
        } else {
            for (i, pt) in m.floor_check_points.iter().enumerate().take(self.pt_count) {
                if point_world_z(&f.end, pt) >= self.z_refs[i] - FLOOR_EPS_M {
                    return false;
                }
            }
            self.pt_count
        };
        for (ci, cap) in m.floor_capsules.iter().enumerate().take(self.cap_count) {
            if capsule_min_z(cap, f) >= self.z_refs[base_idx + ci] - FLOOR_EPS_M {
                return false;
            }
        }
        true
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

    /// Check candidate joint pose `q_cand` against `self.limits`; if any element drops below its
    /// bound by more than `FLOOR_EPS_M`, bisect along `[q_ref, q_cand]` for
    /// [`FLOOR_BISECT_ITERS`] iterations to land on the plane.
    /// Returns `(q_clamped, t_factor, clamped)`.
    pub fn bisect_to_floor(
        &self,
        m: &JogModel,
        q_ref: &[f64; JOG_MAX_DOF],
        q_cand: &[f64; JOG_MAX_DOF],
    ) -> ([f64; JOG_MAX_DOF], f64, bool) {
        if self.intrusion(m, &m.frames(q_cand)) <= FLOOR_EPS_M {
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
            if self.intrusion(m, &m.frames(&q_mid)) <= FLOOR_EPS_M {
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
