//! Driver installation.

use super::*;

impl ArmSupervisor {
    pub async fn try_set_driver(&self, mut driver: Box<dyn ArmDriver>) -> Result<(), ArmError> {
        // Acquire the legacy shell lock and verify authoritative writer/disarm state BEFORE
        // performing ANY I/O on the incoming driver (DRV-F1 B1/B3).
        let mut inner = self.inner.write().await;
        self.check_legacy_under_guard(&inner)?;
        #[cfg(not(target_arch = "wasm32"))]
        if inner.driver.is_some() && !crate::rt_core::executor::core_is_confirmed_disarmed(&inner) {
            return Err(ArmError::Rejected {
                status: 409,
                code: "DRIVER_ENERGIZED".into(),
                message: "Cannot replace an energized or unconfirmed hardware driver".into(),
            });
        }
        driver.set_estop_state(self.estop_state.clone());
        driver.set_estop_gate(inner.estop_gate());
        driver.set_gripper_index(inner.config.gripper_index());
        let mut drv: Box<dyn ArmDriver> = Box::new(crate::joint_zero::ZeroOffsetDriver::new(driver, &inner.joint_zero_offsets));
        drv.set_stopped_disable_gate(inner.stopped_disable_gate());
        drv.set_rest_envelope(inner.rest_pose_envelope());
        let caps = drv.capabilities();
        if caps.load_feedback {
            inner.loads = vec![f32::NAN; inner.config.dof];
        }
        if let Ok(states) = drv.read_joint_states() {
            let loads = drv.joint_loads_snapshot();
            if !states.is_empty() && drv.is_feedback_valid() && SupervisorInner::states_valid(&states, caps, inner.config.dof, loads.as_deref()) {
                inner.sync_driver_feedback(&states, loads.as_deref());
                for (i, s) in states.iter().enumerate().take(inner.config.dof) {
                    if s.position.is_finite() {
                        inner.commanded_positions[i] = s.position;
                        inner.target_positions[i] = s.position;
                    }
                }
            }
        }
        inner.driver_caps = caps;
        inner.apply_driver_limits(drv.as_ref());
        inner.install_driver(drv);
        inner.bump_motion_config_revision();
        inner.refresh_schema_cache();
        let motion_cfg = Arc::new(crate::rt_core::requests::motion::MotionConfigSnapshot::from_supervisor(&inner));
        drop(inner);
        self.hub.set_legacy_motion_config_if_newer(motion_cfg);
        Ok(())
    }

    pub async fn set_driver(&self, driver: Box<dyn ArmDriver>) {
        let _ = self.try_set_driver(driver).await;
    }
}
