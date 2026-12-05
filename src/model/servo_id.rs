//! Profile-owned servo identification qualification block (`ArmConfig::servo_identification`).

use serde::{Deserialize, Serialize};

/// Hard safety ceiling on step/ramp excitation amplitude (rad).
pub const PROFILE_MAX_AMPLITUDE_RAD: f64 = 0.05;
/// Hard safety ceiling on identification speed scale.
pub const PROFILE_MAX_SPEED_SCALE: f64 = 0.3;

/// Optional profile block `servo_identification` on [`super::ArmConfig`].
///
/// Declares the qualified arm joint indices, maximum excitation amplitude, and maximum speed scale
/// for `/api/v1/action/identify_servo`. Required on real hardware followers (`SERVO_ID_NOT_QUALIFIED`
/// when absent); mock/simulation followers may fall back to built-in defaults when absent.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ServoIdentificationProfile {
    /// Qualified 0-based arm joint indices (gripper excluded).
    pub axes: Vec<usize>,
    /// Maximum allowed step/ramp excitation amplitude in radians `(0, 0.05]`.
    pub max_amplitude_rad: f64,
    /// Maximum allowed speed scale `(0, 0.3]`.
    pub max_speed_scale: f64,
}

impl ServoIdentificationProfile {
    /// Qualified defaults for B601-DM: J1, J2, J3, J4, J6 (J5 excluded due to cable harness incident),
    /// 0.02 rad max amplitude, 0.1 max speed scale.
    pub fn b601_dm() -> Self {
        Self {
            axes: vec![0, 1, 2, 3, 5],
            max_amplitude_rad: 0.02,
            max_speed_scale: 0.1,
        }
    }

    /// Qualified defaults for SO-ARM101: J1..J5, 0.05 rad max amplitude, 0.3 max speed scale.
    pub fn so_arm101() -> Self {
        Self {
            axes: vec![0, 1, 2, 3, 4],
            max_amplitude_rad: 0.05,
            max_speed_scale: 0.3,
        }
    }

    /// Validate axes, uniqueness, bounds, and safety ceilings against `arm_dof` and `gripper_idx`.
    pub fn validate(&self, arm_dof: usize, gripper_idx: Option<usize>) -> Result<(), String> {
        if self.axes.is_empty() {
            return Err("servo_identification.axes must not be empty".into());
        }
        let mut seen = Vec::with_capacity(self.axes.len());
        for &ax in &self.axes {
            if Some(ax) == gripper_idx || ax >= arm_dof {
                return Err(format!(
                    "servo_identification.axes contains invalid/gripper joint index {ax} (arm_dof={arm_dof})"
                ));
            }
            if seen.contains(&ax) {
                return Err(format!("servo_identification.axes contains duplicate index {ax}"));
            }
            seen.push(ax);
        }
        if !self.max_amplitude_rad.is_finite()
            || self.max_amplitude_rad <= 0.0
            || self.max_amplitude_rad > PROFILE_MAX_AMPLITUDE_RAD
        {
            return Err(format!(
                "servo_identification.max_amplitude_rad must be in (0, {PROFILE_MAX_AMPLITUDE_RAD}] (got {})",
                self.max_amplitude_rad
            ));
        }
        if !self.max_speed_scale.is_finite()
            || self.max_speed_scale <= 0.0
            || self.max_speed_scale > PROFILE_MAX_SPEED_SCALE
        {
            return Err(format!(
                "servo_identification.max_speed_scale must be in (0, {PROFILE_MAX_SPEED_SCALE}] (got {})",
                self.max_speed_scale
            ));
        }
        Ok(())
    }
}
