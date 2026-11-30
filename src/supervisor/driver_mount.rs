//! Driver installation and startup feedback initialization.

use super::*;

impl ArmSupervisor {
    pub async fn try_set_driver(&self, driver: Box<dyn ArmDriver>) -> Result<(), ArmError> {
        self.install_driver_with_feedback(driver, true).await
    }

    /// Install a startup driver without polling the transport before writer custody.
    #[doc(hidden)]
    pub async fn try_mount_startup_driver(
        &self,
        driver: Box<dyn ArmDriver>,
    ) -> Result<(), ArmError> {
        self.install_driver_with_feedback(driver, false).await
    }

    async fn install_driver_with_feedback(
        &self,
        mut driver: Box<dyn ArmDriver>,
        poll: bool,
    ) -> Result<(), ArmError> {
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
        let mut drv: Box<dyn ArmDriver> = Box::new(crate::joint_zero::ZeroOffsetDriver::new(
            driver,
            &inner.joint_zero_offsets,
        ));
        drv.set_stopped_disable_gate(inner.stopped_disable_gate());
        drv.set_rest_envelope(inner.rest_pose_envelope());
        let caps = drv.capabilities();
        if caps.load_feedback {
            inner.loads = vec![f32::NAN; inner.config.dof];
        }
        if poll {
            if let Some(feedback) = InitialFeedback::read(drv.as_mut()) {
                feedback.sync_into(&mut inner, caps);
            }
        }
        inner.driver_caps = caps;
        inner.apply_driver_limits(drv.as_ref());
        inner.install_driver(drv);
        self.startup_feedback_pending.store(!poll, Ordering::Relaxed);
        inner.bump_motion_config_revision();
        inner.refresh_schema_cache();
        let motion_cfg = Arc::new(
            crate::rt_core::requests::motion::MotionConfigSnapshot::from_supervisor(&inner),
        );
        drop(inner);
        self.hub.set_legacy_motion_config_if_newer(motion_cfg);
        Ok(())
    }

    pub async fn set_driver(&self, driver: Box<dyn ArmDriver>) {
        let _ = self.try_set_driver(driver).await;
    }

    /// Run deferred commissioning and initial feedback on the legacy startup writer.
    #[doc(hidden)]
    pub async fn legacy_finish_startup_driver_mount(&self) -> Result<(), ArmError> {
        let mut inner = self.inner.write().await;
        self.check_legacy_under_guard(&inner)?;
        let feedback = inner
            .driver
            .as_mut()
            .and_then(|driver| {
                driver.with_mut(|driver| {
                    driver.legacy_startup_pre_owner_io();
                    InitialFeedback::read(driver)
                })
            })
            .ok_or_else(|| ArmError::Internal("Legacy startup driver is unavailable".into()))?;
        if let Some(feedback) = feedback {
            let caps = inner.driver_caps;
            feedback.sync_into(&mut inner, caps);
        }
        self.startup_feedback_pending.store(false, Ordering::Relaxed);
        Ok(())
    }
}

impl SupervisorInner {
    /// Copy commissioning feedback into the initial observation without issuing more bus queries.
    /// Called only for new mounts that skipped feedback at installation.
    pub(crate) fn seed_startup_feedback_from_cache(&mut self) {
        let feedback = self.driver.as_ref().and_then(|slot| slot.with_ref(|driver| {
            let mut states = Vec::with_capacity(self.config.dof);
            driver.read_cached_joint_states_into(&mut states)?;
            (!states.is_empty() && driver.is_feedback_valid()).then(|| InitialFeedback {
                states,
                loads: driver.joint_loads_snapshot(),
            })
        })).flatten();
        if let Some(feedback) = feedback {
            feedback.sync_into(self, self.driver_caps);
        }
    }
}

struct InitialFeedback {
    states: Vec<crate::model::JointState>,
    loads: Option<Vec<f32>>,
}

impl InitialFeedback {
    fn read(driver: &mut dyn ArmDriver) -> Option<Self> {
        let states = driver.read_joint_states().ok()?;
        let loads = driver.joint_loads_snapshot();
        (!states.is_empty() && driver.is_feedback_valid()).then_some(Self { states, loads })
    }

    fn sync_into(self, inner: &mut SupervisorInner, caps: DriverCapabilities) {
        if !SupervisorInner::states_valid(
            &self.states,
            caps,
            inner.config.dof,
            self.loads.as_deref(),
        ) {
            return;
        }
        inner.sync_driver_feedback(&self.states, self.loads.as_deref());
        for (index, state) in self.states.iter().enumerate().take(inner.config.dof) {
            if state.position.is_finite() {
                inner.commanded_positions[index] = state.position;
                inner.target_positions[index] = state.position;
            }
        }
    }
}
