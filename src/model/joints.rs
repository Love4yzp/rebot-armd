use serde::{Deserialize, Serialize};
use super::*;

/// Maximum total joint count supported inline across motion planning, trajectories,
/// power budgeting, and stationary settle tracking: an 8-joint URDF chain plus 1 gripper.
pub const MAX_MOTION_DOF: usize = crate::chain::MAX_CHAIN_JOINTS + 1;

/// Up to [`ArmJoints::CAP`] joint indices without a heap allocation (the arm joints of a
/// profile, [`ArmConfig::arm_joints`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArmJoints {
    idx: [usize; Self::CAP],
    len: usize,
}

impl ArmJoints {
    pub const CAP: usize = 16;

    pub fn collect_from(it: impl IntoIterator<Item = usize>) -> Self {
        let mut s = Self { idx: [0; Self::CAP], len: 0 };
        for i in it {
            assert!(s.len < Self::CAP, "more than {} arm joints", Self::CAP);
            s.idx[s.len] = i;
            s.len += 1;
        }
        s
    }
}

impl std::ops::Deref for ArmJoints {
    type Target = [usize];
    fn deref(&self) -> &[usize] { &self.idx[..self.len] }
}

/// Limits for a single joint
#[derive(Debug, Serialize, Deserialize, PartialEq)]
pub struct JointLimit {
    pub name: String,
    pub min_position: f32,
    pub max_position: f32,
    pub max_velocity: f32,
    pub max_acceleration: f32,
    /// Optional tighter lower position bound enforced during autonomous planning only.
    /// Absent defaults to `min_position`; hard limits remain authoritative for safety,
    /// RT tracking, gravity compensation, servo/policy streaming, and recovery motions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub planning_min_position: Option<f32>,
    /// Optional tighter upper position bound enforced during autonomous planning only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub planning_max_position: Option<f32>,
}

crate::fieldwise_clone!(JointLimit {
    name,
    min_position,
    max_position,
    max_velocity,
    max_acceleration,
    planning_min_position,
    planning_max_position
});

impl JointLimit {
    pub fn new(
        name: impl Into<String>,
        min_position: f32,
        max_position: f32,
        max_velocity: f32,
        max_acceleration: f32,
    ) -> Self {
        Self {
            name: name.into(),
            min_position,
            max_position,
            max_velocity,
            max_acceleration,
            planning_min_position: None,
            planning_max_position: None,
        }
    }

    pub fn with_planning_min(mut self, planning_min_position: f32) -> Self {
        self.planning_min_position = Some(planning_min_position);
        self
    }

    pub fn with_planning_max(mut self, planning_max_position: f32) -> Self {
        self.planning_max_position = Some(planning_max_position);
        self
    }

    /// Effective planning position range derived purely from intersecting the hard range
    /// `[min_position, max_position]` with optional `[planning_min_position, planning_max_position]`.
    /// Returns `None` if runtime driver narrowing made the intersection empty or non-finite.
    pub fn effective_planning_range(&self) -> Option<(f32, f32)> {
        let lo = self
            .planning_min_position
            .map_or(self.min_position, |p| p.max(self.min_position));
        let hi = self
            .planning_max_position
            .map_or(self.max_position, |p| p.min(self.max_position));
        (lo.is_finite() && hi.is_finite() && lo < hi).then_some((lo, hi))
    }

    /// True when at least one optional planning-only position bound is configured.
    pub fn has_custom_planning_limits(&self) -> bool {
        self.planning_min_position.is_some() || self.planning_max_position.is_some()
    }
}

/// Zero-allocation joint selection mask for planning-limit enforcement (`bit i == 1` => joint `i` checked).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PlanningScope {
    pub mask: u16,
}

impl PlanningScope {
    pub const fn from_mask(mask: u16) -> Self {
        Self { mask }
    }

    /// Arm joints only (uses `ArmConfig::arm_joints()`, supporting profiles with no gripper
    /// or a non-trailing gripper).
    pub fn arm_only(cfg: &ArmConfig) -> Self {
        let mut mask = 0u16;
        for &i in cfg.arm_joints().iter() {
            if i < 16 {
                mask |= 1u16 << i;
            }
        }
        Self { mask }
    }

    /// First `count` joints (0..count), used for IK arrays indexed `0..arm_dof`.
    pub fn first_n(count: usize) -> Self {
        let n = count.min(16);
        let mask = if n == 16 { u16::MAX } else { (1u16 << n) - 1 };
        Self { mask }
    }

    /// All configured joints (`0..cfg.dof`).
    pub fn all_joints(dof: usize) -> Self {
        Self::first_n(dof)
    }

    /// Saved-pose / sequence-pose scope: all joints when gripper is targeted, arm joints only otherwise.
    pub fn for_pose(cfg: &ArmConfig, include_gripper: bool) -> Self {
        if include_gripper {
            Self::all_joints(cfg.dof)
        } else {
            Self::arm_only(cfg)
        }
    }

    /// Arm joints plus gripper if and only if the target moves the gripper from `start`.
    pub fn from_target_delta(cfg: &ArmConfig, start: &[f32], target: &[f32]) -> Self {
        let mut scope = Self::arm_only(cfg);
        if let Some(g) = cfg.gripper_index() {
            if g < 16
                && g < start.len()
                && g < target.len()
                && (target[g] - start[g]).abs() > 1e-6
            {
                scope.mask |= 1u16 << g;
            }
        }
        scope
    }

    #[inline]
    pub const fn contains(self, joint_idx: usize) -> bool {
        joint_idx < 16 && (self.mask & (1u16 << joint_idx)) != 0
    }
}

/// Dynamic state of a single joint
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct JointState {
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
    pub temperature: f32,
}

impl Default for JointState {
    fn default() -> Self {
        Self {
            position: 0.0,
            velocity: 0.0,
            torque: 0.0,
            temperature: 25.0,
        }
    }
}

/// Hardware-specific evidence required before automatic torque release.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RestingPosePolicy {
    /// Optional resting joint target (rad, length `dof`) used by `park` / `NormalUnload` instead of `home_positions`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub positions: Option<Vec<f32>>,
    pub position_tolerances: Vec<f32>,
    pub max_total_deviation: f32,
    /// |velocity| limit (rad/s) for every joint without an entry in `joint_max_velocities`.
    pub max_velocity: f32,
    /// Per-joint |velocity| limits (rad/s), joint 1 first; joints past the end use
    /// `max_velocity`.
    #[serde(default)]
    pub joint_max_velocities: Vec<f32>,
    pub support_torque_limits: Vec<(usize, f32)>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub support_load_limits: Vec<(usize, f32)>,
    pub feedback_max_age_ms: u64,
}

impl RestingPosePolicy {
    /// The velocity and support-torque limits were tuned on readings decoded with the old
    /// single range (VMAX 30, TMAX 18). In real units (J1-J3 VMAX 10, TMAX 28) the same
    /// physical limits are 0.015 / 3 rad/s on J1-J3 and 1.5 / 4.5 N·m × 28 / 18 on J2 / J3.
    pub fn rebot_dm() -> Self {
        Self {
            positions: None,
            // J2/J3 carry the arm (support_torque_limits); J1 and the wrist J4-J6 may rest
            // looser (B601-DM 2026-12-02: J4 settled 0.105 rad off rest with torque off).
            position_tolerances: vec![0.15, 0.08, 0.08, 0.15, 0.15, 0.15],
            max_total_deviation: 0.22,
            max_velocity: 0.015,
            joint_max_velocities: vec![0.005, 0.005, 0.005, 0.015, 0.015, 0.015, 0.015],
            support_torque_limits: vec![(1, 2.333), (2, 7.0)],
            support_load_limits: Vec::new(),
            feedback_max_age_ms: 100,
        }
    }

    /// |velocity| limit for joint `i` (0-based).
    pub fn max_velocity_of(&self, i: usize) -> f32 {
        self.joint_max_velocities.get(i).copied().unwrap_or(self.max_velocity)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FollowingErrorPolicy {
    pub max_error_rad: f32,
    pub persistence_ms: u64,
}
impl Default for FollowingErrorPolicy {
    fn default() -> Self { Self { max_error_rad: 0.5, persistence_ms: 500 } }
}
