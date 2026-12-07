use super::{ArmConfig, JointLimit};

impl ArmConfig {
    /// Joint limits for servo stepping: `max_velocity` capped at `servo_max_velocity`
    /// per joint, except the 7-DOF gripper (index 6).
    pub fn servo_limits(&self) -> Vec<JointLimit> {
        let mut limits = Vec::with_capacity(self.limits.len());
        self.servo_limits_into(&mut limits);
        limits
    }

    /// [`Self::servo_limits`] into `limits`, reusing its memory.
    pub fn servo_limits_into(&self, limits: &mut Vec<JointLimit>) {
        limits.truncate(self.limits.len());
        let have = limits.len();
        for (d, s) in limits.iter_mut().zip(&self.limits) {
            d.clone_from(s);
        }
        limits.extend(self.limits[have..].iter().cloned());
        if let Some(caps) = &self.servo_max_velocity {
            for (index, limit) in limits.iter_mut().take(caps.len()).enumerate() {
                limit.max_velocity = self.servo_velocity_cap(index, limit.max_velocity);
            }
        }
    }

    pub(crate) fn servo_velocity_cap(&self, index: usize, max_velocity: f32) -> f32 {
        let cap = self
            .servo_max_velocity
            .as_ref()
            .and_then(|caps| caps.get(index))
            .copied()
            .flatten();
        match cap {
            Some(cap) if Some(index) != self.gripper_index() => max_velocity.min(cap),
            _ => max_velocity,
        }
    }
}
