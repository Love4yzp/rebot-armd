use serde::{Deserialize, Serialize};

/// Why armd is shaping or refusing the requested motion (`observation.motion_limit`).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum MotionLimitReason {
    /// The servo speed cap (`servo_max_velocity`) bounds the commanded velocity.
    Speed,
    /// The servo lead cap (`servo_max_lead_rad`) holds the command back.
    Lead,
    /// A servo target at or beyond a joint limit.
    JointLimit,
    /// A servo frame rejected by the Cartesian workspace check.
    Workspace,
    /// The stream ended in a hold: a joint could not follow (no Fault).
    Blocked,
    /// Torque guard: a joint's |torque| stayed at or above its threshold; motion stopped and
    /// the joint is held (no Fault). Targets pushing further in are clamped.
    Torque,
    /// Power governor (`src/power.rs`): the estimated supply current is above the soft
    /// fraction (motion slowed) or a power hold is in force (`observation.power.hold`).
    Power,
    /// Gripper torque cap (`gripper_policy.max_close_torque_nm`): the jaw stopped closing and
    /// holds its measured position. Targets closing further are held.
    GripperForce,
}

impl MotionLimitReason {
    /// Higher wins when several limits apply at once.
    pub fn priority(self) -> u8 {
        match self {
            Self::Speed => 0,
            Self::Lead => 1,
            Self::Workspace => 2,
            Self::JointLimit => 3,
            Self::Blocked | Self::GripperForce => 4,
            Self::Power => 5,
            Self::Torque => 6,
        }
    }
}

/// `observation.motion_limit`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MotionLimit {
    pub reason: MotionLimitReason,
    /// 0-based joint index; null when the limit is not tied to one joint (workspace).
    pub joint: Option<usize>,
    /// Observation clock (`timestamp`, in ms) when this limit started.
    pub since_ms: u64,
}
