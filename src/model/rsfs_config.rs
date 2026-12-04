//! RobStride and FashionStar transport profile configuration helpers on [`ArmConfig`].

use super::*;

impl ArmConfig {
    pub(super) fn has_robstride_config(&self) -> bool {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.robstride.is_some()
        }
        #[cfg(target_arch = "wasm32")]
        {
            false
        }
    }

    pub(super) fn has_fashionstar_config(&self) -> bool {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.fashionstar.is_some()
        }
        #[cfg(target_arch = "wasm32")]
        {
            false
        }
    }

    /// Validate optional `robstride` and `fashionstar` profile sections when present.
    pub(super) fn validate_rsfs_profile_sections(&self) -> Result<(), String> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            if let Some(rs) = &self.robstride {
                if rs.joints.len() != self.dof {
                    return Err(format!(
                        "robstride.joints length {} does not match DOF {}",
                        rs.joints.len(),
                        self.dof
                    ));
                }
                rs.validate().map_err(|e| format!("robstride: {e}"))?;
            }
            if let Some(fs) = &self.fashionstar {
                if fs.joints.len() != self.dof {
                    return Err(format!(
                        "fashionstar.joints length {} does not match DOF {}",
                        fs.joints.len(),
                        self.dof
                    ));
                }
                fs.validate().map_err(|e| format!("fashionstar: {e}"))?;
            }
        }
        Ok(())
    }

    /// Validate that a `rebot-rs`, `fashionstar`, or `star-arm102` profile supplies all required
    /// transport fields before opening hardware or admitting the executor.
    pub fn validate_rsfs_transport_profile(&self, follower: &str) -> Result<(), String> {
        #[cfg(not(target_arch = "wasm32"))]
        match follower {
            "rebot-rs" => {
                let Some(rs) = self.robstride.as_ref() else {
                    return Err(
                        "rebot-rs requires robstride transport configuration in profile (host_id, joints[].motor_id, model/limits). Nothing was opened or sent to the arm."
                            .into(),
                    );
                };
                if rs.joints.len() != self.dof {
                    return Err(format!(
                        "rebot-rs robstride.joints length {} does not match profile dof {}. Nothing was opened or sent to the arm.",
                        rs.joints.len(),
                        self.dof
                    ));
                }
                rs.validate().map_err(|e| {
                    format!("rebot-rs invalid robstride configuration: {e}. Nothing was opened or sent to the arm.")
                })?;
            }
            "fashionstar" | "star-arm102" => {
                let Some(fs) = self.fashionstar.as_ref() else {
                    return Err(format!(
                        "{follower} requires fashionstar transport configuration in profile (port, baud_rate, joints[].servo_id, interval_ms, power_limit, half_duplex). Nothing was opened or sent to the arm."
                    ));
                };
                if fs.joints.len() != self.dof {
                    return Err(format!(
                        "{follower} fashionstar.joints length {} does not match profile dof {}. Nothing was opened or sent to the arm.",
                        fs.joints.len(),
                        self.dof
                    ));
                }
                fs.validate().map_err(|e| {
                    format!("{follower} invalid fashionstar configuration: {e}. Nothing was opened or sent to the arm.")
                })?;
            }
            _ => {}
        }
        #[cfg(target_arch = "wasm32")]
        let _ = follower;
        Ok(())
    }

    /// Per-joint `(interval_ms, power_limit)` for FashionStar: sourced from `fashionstar.joints[i]`
    /// when configured, falling back to protocol defaults only when no `fashionstar` section exists.
    pub(super) fn fashionstar_joint_output_params(&self, joint: usize) -> (u16, u16) {
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(j) = self.fashionstar.as_ref().and_then(|fs| fs.joints.get(joint)) {
            return (j.interval_ms, j.power_limit);
        }
        #[cfg(target_arch = "wasm32")]
        let _ = joint;
        (
            crate::motor_mode::FASHIONSTAR_DEFAULT_INTERVAL_MS,
            crate::motor_mode::FASHIONSTAR_DEFAULT_POWER,
        )
    }

    /// Per-joint RobStride MIT impedance limits: sourced from `robstride.joints[i]` when present.
    pub(super) fn robstride_joint_impedance_limits(&self, joint: usize) -> ImpedanceLimits {
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(j) = self.robstride.as_ref().and_then(|rs| rs.joints.get(joint)) {
            if let Some(lim) = j.limits.or_else(|| j.model.documented_limits()) {
                return ImpedanceLimits {
                    p_max: lim.p_max,
                    v_max: lim.v_max,
                    t_max: lim.t_max,
                    kp_max: lim.kp_max,
                    kd_max: lim.kd_max,
                    effort_limit_nm: None,
                };
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = joint;
        ImpedanceLimits::robstride_default()
    }

    /// Per-joint RobStride wire range `(p_max, v_max, t_max)` for control-mode validation.
    pub(super) fn robstride_wire_range(&self, joint: usize) -> (f32, f32, f32) {
        let lim = self.robstride_joint_impedance_limits(joint);
        (lim.p_max, lim.v_max, lim.t_max)
    }
}
