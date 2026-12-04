//! Owner-side bounded, read-only motor commissioning identity scan (0 RT heap allocations).

use std::time::{Duration, Instant};

use crate::driver::{MotorScanKind, MotorScanSnapshot, MotorScanVendor};
use crate::motor_mode::VendorBinding;
use crate::rt_core::requests::config::MotorScanRefusal;
use crate::SupervisorInner;

const MOVING_VELOCITY_THRESHOLD_RAD_S: f32 = 0.05;
const LEGACY_SCAN_BUDGET: Duration = Duration::from_millis(300);
const RT_SCAN_BUDGET: Duration = Duration::from_millis(250);

impl SupervisorInner {
    /// Runs a safety-fenced, bounded, read-only motor identity scan on the active owner
    /// (`OWNER_LEGACY` or `OWNER_EXECUTOR`) without performing any heap allocations or frees.
    pub(crate) fn scan_motor_identities(
        &mut self,
        _now: Instant,
    ) -> Result<MotorScanSnapshot, MotorScanRefusal> {
        // 1. Torque / arming / transition / settling checks BEFORE any driver I/O.
        if self.is_torqued
            || self.disable_pending
            || self.torque_transition.is_some()
            || self.handover_settling_since.is_some()
        {
            return Err(MotorScanRefusal::Armed);
        }
        if let Some(ref drv_slot) = self.driver {
            match drv_slot.try_with_ref(|drv| {
                drv.is_enabled() || drv.has_any_joint_enabled() || drv.torque_transition_pending()
            }) {
                Ok(true) => return Err(MotorScanRefusal::Armed),
                Ok(false) => {}
                Err(_) => return Err(MotorScanRefusal::DriverContended),
            }
        }

        // 2. Motion checks BEFORE any driver I/O.
        let moving_action = self.last_action.as_ref().is_some_and(|a| a.is_running());
        let moving_vel = self
            .measured_velocities
            .iter()
            .any(|v| v.is_finite() && v.abs() > MOVING_VELOCITY_THRESHOLD_RAD_S);
        if self.active_trajectory.is_some()
            || self.servo_target.is_some()
            || self.gravity_comp.is_some()
            || moving_action
            || self.macro_run.is_some()
            || moving_vel
        {
            return Err(MotorScanRefusal::MotionBusy);
        }

        // 3. Calibration / commissioning busy checks BEFORE any driver I/O.
        #[cfg(not(target_arch = "wasm32"))]
        let comm_busy = self.commissioning.is_occupied();
        #[cfg(target_arch = "wasm32")]
        let comm_busy = false;
        if self.calibration_busy || self.motor_zero_busy || comm_busy {
            return Err(MotorScanRefusal::ConfigBusy);
        }

        // 4. FashionStar binding or attached driver dispatch.
        let is_fashionstar = self.config.infer_vendor_binding() == Some(VendorBinding::FashionStar)
            || self
                .follower
                .as_deref()
                .and_then(VendorBinding::from_follower_name)
                == Some(VendorBinding::FashionStar);

        let Some(ref mut drv_slot) = self.driver else {
            if is_fashionstar {
                return Err(MotorScanRefusal::UnsupportedFashionStar);
            }
            let dof = self.config.dof.min(crate::rt_core::mailbox::MAX_DOF);
            let mut snapshot = MotorScanSnapshot::new(
                MotorScanVendor::Mock,
                MotorScanKind::Mock,
                dof,
                false,
                false,
                Some("No hardware motor driver attached (mock mode)."),
            );
            for (i, slot) in snapshot.joints[..dof].iter_mut().enumerate() {
                slot.motor_id = None;
                slot.responded = true;
                slot.model_name = Some("mock");
                slot.position_rad = self
                    .measured_positions
                    .get(i)
                    .copied()
                    .filter(|p| p.is_finite());
                slot.feedback_age_ms = Some(0);
                slot.temperature_c = None;
                slot.voltage_v = None;
                slot.error = None;
            }
            return Ok(snapshot);
        };

        let budget = if self.rt_executor_owned {
            RT_SCAN_BUDGET
        } else {
            LEGACY_SCAN_BUDGET
        };
        let mut driver_is_fashionstar = is_fashionstar;
        let scan_res = drv_slot.try_with_mut(|drv| {
            if drv.is_enabled() || drv.has_any_joint_enabled() || drv.torque_transition_pending() {
                return Err("MOTOR_SCAN_ARMED");
            }
            #[cfg(not(target_arch = "wasm32"))]
            if drv
                .shadow_ext()
                .is_some_and(|s| s.shadow_vendor_kind() == crate::torque::VendorKind::FashionStar)
            {
                driver_is_fashionstar = true;
                return Err("UNSUPPORTED");
            }
            let deadline = drv.clock_now() + budget;
            drv.commissioning_mut().scan_motor_identities(deadline)
        });

        match scan_res {
            Ok(Ok(snapshot)) => Ok(snapshot),
            Ok(Err("MOTOR_SCAN_ARMED")) => Err(MotorScanRefusal::Armed),
            Ok(Err("UNSUPPORTED")) => Err(if driver_is_fashionstar {
                MotorScanRefusal::UnsupportedFashionStar
            } else {
                MotorScanRefusal::UnsupportedDriver
            }),
            Ok(Err(code)) => Err(MotorScanRefusal::DriverError(code)),
            Err(_) => Err(MotorScanRefusal::DriverContended),
        }
    }
}
