//! Motion command validation and joint limit checks for [`SafetyManager`].

use super::*;

impl SafetyManager {
    /// Validate an incoming motion command against single controller authority (epoch_id),
    /// current safety state, and soft limits.
    pub fn validate_motion_command(
        &self,
        cmd_epoch_id: Option<u64>,
        target_positions: &[f32],
        limits: &[JointLimit],
    ) -> Result<(), SafetyError> {
        // 1. Safety state check
        match &*self.state_arc {
            SafetyState::EStop => return Err(SafetyError::EStopActive),
            SafetyState::Fault(reason) => return Err(SafetyError::FaultActive(reason.clone())),
            SafetyState::Booting | SafetyState::Idle => {
                return Err(SafetyError::NotArmed((*self.state_arc).clone()));
            }
            SafetyState::Armed | SafetyState::Moving => {}
        }

        // 2. Epoch generation ID validation (single authority & epoch latch)
        if let Some(cmd_epoch) = cmd_epoch_id {
            if cmd_epoch != self.epoch_id {
                return Err(SafetyError::EpochMismatch {
                    expected: self.epoch_id,
                    received: cmd_epoch,
                });
            }
        }

        // 3. Dimensionality check
        if target_positions.len() != limits.len() {
            return Err(SafetyError::DimensionMismatch {
                expected: limits.len(),
                received: target_positions.len(),
            });
        }

        // 4. Soft limit check and finite check
        Self::check_positions_within_limits(target_positions, limits)
    }

    fn check_positions_within_limits(positions: &[f32], limits: &[JointLimit]) -> Result<(), SafetyError> {
        for (&p, limit) in positions.iter().zip(limits.iter()) {
            if !p.is_finite() { return Err(SafetyError::InvalidValue); }
            if p < limit.min_position || p > limit.max_position {
                return Err(SafetyError::SoftLimitExceeded {
                    joint: limit.name.clone(), value: p, min: limit.min_position, max: limit.max_position,
                });
            }
        }
        Ok(())
    }

    /// Zero-allocation variant of [`Self::validate_motion_command`] for RT servo target intake.
    /// Returns `Err((protocol_code, offending_joint_index))`.
    pub fn validate_motion_command_rt(
        &self,
        cmd_epoch_id: Option<u64>,
        target_positions: &[f32],
        limits: &[JointLimit],
    ) -> Result<(), (&'static str, Option<usize>)> {
        match &*self.state_arc {
            SafetyState::EStop => return Err(("ESTOP_ACTIVE", None)),
            SafetyState::Fault(_) => return Err(("FAULT_ACTIVE", None)),
            SafetyState::Booting | SafetyState::Idle => return Err(("NOT_ARMED", None)),
            SafetyState::Armed | SafetyState::Moving => {}
        }
        if let Some(cmd_epoch) = cmd_epoch_id {
            if cmd_epoch != self.epoch_id {
                return Err(("EPOCH_MISMATCH", None));
            }
        }
        if target_positions.len() != limits.len() {
            return Err(("SAFETY_ERROR", None));
        }
        for (idx, (&target, limit)) in target_positions.iter().zip(limits.iter()).enumerate() {
            if !target.is_finite() {
                return Err(("SAFETY_ERROR", None));
            }
            if target < limit.min_position || target > limit.max_position {
                return Err(("SOFT_LIMIT_EXCEEDED", Some(idx)));
            }
        }
        Ok(())
    }

    /// Check motion limits across positions, velocities, and torques with NaN/Inf protection
    pub fn check_motion_limits(
        &self,
        positions: &[f32],
        velocities: &[f32],
        torques: &[f32],
        limits: &[JointLimit],
    ) -> Result<(), SafetyError> {
        Self::check_positions_within_limits(positions, limits)?;
        for (&v, limit) in velocities.iter().zip(limits.iter()) {
            if !v.is_finite() { return Err(SafetyError::InvalidValue); }
            if v.abs() > limit.max_velocity {
                return Err(SafetyError::SoftLimitExceeded {
                    joint: limit.name.clone(), value: v, min: -limit.max_velocity, max: limit.max_velocity,
                });
            }
        }
        for &tau in torques {
            if !tau.is_finite() { return Err(SafetyError::InvalidValue); }
        }
        Ok(())
    }
}
