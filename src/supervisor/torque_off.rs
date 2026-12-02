//! Torque-off while stopped (E-stop or Fault) decision logic (Rule A′).
//!
//! Single authoritative check shared by both owners (legacy and RT executor) and
//! every torque-disable entry point (WS `/api/v1/torque`, `/api/v1/arm`,
//! SDK-facing commands, RT `TransitionOp::TorqueOff` / `ImmediateOp::TorqueOff`,
//! and the cockpit):
//! - Hardware (`driver.is_some()`) requires a calibrated `resting_pose` profile policy.
//! - Allowed only when arm-joint feedback (excluding the gripper) is fresh (`<= feedback_max_age`,
//!   capped at 100 ms) and satisfies the canonical `resting_pose` envelope (per-joint
//!   `position_tolerances`, aggregate `max_total_deviation`, per-joint `max_velocity`,
//!   `support_torque_limits` / `support_load_limits`, capability fail-closed, and K=3 causal
//!   driver gate).
//! - Refused otherwise with `TORQUE_OFF_WOULD_DROP`. There is NO override.
//! - Zero heap allocations on the decision itself (on CAN/non-load-limit profiles) so the RT
//!   control thread can call it directly on both allowed and refused paths.

use std::time::Duration;

use super::SupervisorInner;
use crate::driver::{DriverCapabilities, RestEnvelopeViolation, RestPoseEnvelope};
use crate::model::JointState;
use crate::safety::SafetyError;

/// Maximum feedback age accepted for proving the arm is at the rest pose while stopped.
pub const STOPPED_TORQUE_OFF_FEEDBACK_MAX_AGE: Duration =
    crate::driver::STOPPED_DISABLE_FEEDBACK_MAX_AGE;

/// Zero-allocation refusal reason from [`SupervisorInner::may_disable_torque_while_stopped`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StoppedTorqueOffRefusal {
    /// Hardware profile has no calibrated `resting_pose` policy configured.
    NoRestingPoseConfigured,
    /// Arm-joint feedback is missing, numerically invalid, or older than 100 ms (counts as not at rest).
    StaleOrMissingFeedback,
    /// First arm joint (excluding the gripper) outside its `resting_pose.position_tolerances` limit.
    JointOutsideRest {
        joint_index: usize,
        position: f32,
        rest: f32,
        tolerance: f32,
    },
    /// Sum of arm-joint deviations exceeded `resting_pose.max_total_deviation`.
    TotalDeviationExceeded {
        total: f32,
        max_total: f32,
    },
    /// An arm joint exceeded its `resting_pose` stationary velocity limit.
    JointMoving {
        joint_index: usize,
        velocity: f32,
        max_velocity: f32,
    },
    /// An arm joint exceeded its `resting_pose.support_torque_limits` ceiling.
    SupportTorqueExceeded {
        joint_index: usize,
        torque: f32,
        max_torque: f32,
    },
    /// An arm joint exceeded its `resting_pose.support_load_limits` ceiling.
    SupportLoadExceeded {
        joint_index: usize,
        load: f32,
        max_load: f32,
    },
    /// Driver lacks a telemetry capability required by `resting_pose` (fail closed).
    MissingFeedbackCapability(&'static str),
}

impl StoppedTorqueOffRefusal {
    pub const fn from_envelope_violation(v: RestEnvelopeViolation) -> Self {
        match v {
            RestEnvelopeViolation::NoRestingPoseConfigured => Self::NoRestingPoseConfigured,
            RestEnvelopeViolation::InvalidOrMissingFeedback => Self::StaleOrMissingFeedback,
            RestEnvelopeViolation::MissingVelocityFeedback => {
                Self::MissingFeedbackCapability("velocity_feedback")
            }
            RestEnvelopeViolation::MissingTorqueFeedback => {
                Self::MissingFeedbackCapability("torque_feedback")
            }
            RestEnvelopeViolation::MissingLoadFeedback => {
                Self::MissingFeedbackCapability("load_feedback")
            }
            RestEnvelopeViolation::JointOutsideTolerance {
                joint,
                position,
                rest,
                tolerance,
            } => Self::JointOutsideRest {
                joint_index: joint,
                position,
                rest,
                tolerance,
            },
            RestEnvelopeViolation::TotalDeviationExceeded { total, max_total } => {
                Self::TotalDeviationExceeded { total, max_total }
            }
            RestEnvelopeViolation::JointMoving {
                joint,
                velocity,
                max_velocity,
            } => Self::JointMoving {
                joint_index: joint,
                velocity,
                max_velocity,
            },
            RestEnvelopeViolation::SupportTorqueExceeded {
                joint,
                torque,
                max_torque,
            } => Self::SupportTorqueExceeded {
                joint_index: joint,
                torque,
                max_torque,
            },
            RestEnvelopeViolation::SupportLoadExceeded {
                joint,
                load,
                max_load,
            } => Self::SupportLoadExceeded {
                joint_index: joint,
                load,
                max_load,
            },
        }
    }

    /// Machine-readable refusal sub-reason for localized client formatting.
    pub const fn reason_code(self) -> &'static str {
        match self {
            Self::NoRestingPoseConfigured => "no_resting_pose",
            Self::StaleOrMissingFeedback => "stale_feedback",
            Self::JointOutsideRest { .. } => "outside_rest_pose",
            Self::TotalDeviationExceeded { .. } => "total_deviation_exceeded",
            Self::JointMoving { .. } => "joint_moving",
            Self::SupportTorqueExceeded { .. } => "support_torque_exceeded",
            Self::SupportLoadExceeded { .. } => "support_load_exceeded",
            Self::MissingFeedbackCapability(_) => "missing_feedback_capability",
        }
    }

    /// Zero-allocation conversion into [`crate::safety::ClearFaultError::TorqueOffWouldDrop`]
    /// for RT executor clear paths whose hardware reset transmits torque-off.
    pub const fn into_clear_fault_error(self) -> crate::safety::ClearFaultError {
        let reason = self.reason_code();
        match self {
            Self::NoRestingPoseConfigured
            | Self::StaleOrMissingFeedback
            | Self::TotalDeviationExceeded { .. }
            | Self::MissingFeedbackCapability(_) => {
                crate::safety::ClearFaultError::TorqueOffWouldDrop {
                    joint_index: None,
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                }
            }
            Self::JointOutsideRest {
                joint_index,
                position,
                rest,
                tolerance,
            } => crate::safety::ClearFaultError::TorqueOffWouldDrop {
                joint_index: Some(joint_index),
                position: Some(position),
                rest: Some(rest),
                tolerance: Some(tolerance),
                reason,
            },
            Self::JointMoving { joint_index, .. }
            | Self::SupportTorqueExceeded { joint_index, .. }
            | Self::SupportLoadExceeded { joint_index, .. } => {
                crate::safety::ClearFaultError::TorqueOffWouldDrop {
                    joint_index: Some(joint_index),
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                }
            }
        }
    }

    /// Convert into the protocol-facing [`SafetyError::TorqueOffWouldDrop`] naming the first
    /// offending joint or envelope violation and warning that the arm would drop.
    pub fn into_safety_error(self, joint_names: &[String]) -> SafetyError {
        let reason = Some(self.reason_code().to_string());
        let name_of = |idx: usize| {
            joint_names
                .get(idx)
                .cloned()
                .unwrap_or_else(|| format!("J{}", idx + 1))
        };
        match self {
            Self::NoRestingPoseConfigured => SafetyError::TorqueOffWouldDrop {
                joint: None,
                position: None,
                rest: None,
                tolerance: None,
                reason,
                message: "Torque stays on: profile has no calibrated resting_pose configured; the arm would drop. Clear the fault and park, or cut power.".into(),
            },
            Self::StaleOrMissingFeedback => SafetyError::TorqueOffWouldDrop {
                joint: None,
                position: None,
                rest: None,
                tolerance: None,
                reason,
                message: "Torque stays on: feedback is missing or older than 100 ms, so the rest pose cannot be verified; the arm would drop. Wait for fresh feedback, clear the fault and park, or cut power.".into(),
            },
            Self::JointOutsideRest {
                joint_index,
                position,
                rest,
                tolerance,
            } => {
                let joint = name_of(joint_index);
                let deviation = (position - rest).abs();
                let message = format!(
                    "Torque stays on: {joint} is {deviation:.3} rad from the resting pose (limit {tolerance:.3} rad; at {position:.3} rad, rest {rest:.3} rad); the arm would drop. Clear the fault and park, or cut power."
                );
                SafetyError::TorqueOffWouldDrop {
                    joint: Some(joint),
                    position: Some(position),
                    rest: Some(rest),
                    tolerance: Some(tolerance),
                    reason,
                    message,
                }
            }
            Self::TotalDeviationExceeded { total, max_total } => SafetyError::TorqueOffWouldDrop {
                joint: None,
                position: None,
                rest: None,
                tolerance: None,
                reason,
                message: format!(
                    "Torque stays on: total arm deviation {total:.3} rad exceeds resting_pose max_total_deviation {max_total:.3} rad; the arm would drop. Clear the fault and park, or cut power."
                ),
            },
            Self::JointMoving {
                joint_index,
                velocity,
                max_velocity,
            } => {
                let joint = name_of(joint_index);
                SafetyError::TorqueOffWouldDrop {
                    joint: Some(joint.clone()),
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                    message: format!(
                        "Torque stays on: {joint} velocity {velocity:.4} rad/s exceeds resting_pose limit {max_velocity:.4} rad/s; the arm would drop. Wait until stationary, clear the fault and park, or cut power."
                    ),
                }
            }
            Self::SupportTorqueExceeded {
                joint_index,
                torque,
                max_torque,
            } => {
                let joint = name_of(joint_index);
                SafetyError::TorqueOffWouldDrop {
                    joint: Some(joint.clone()),
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                    message: format!(
                        "Torque stays on: {joint} support torque {torque:.3} N·m exceeds resting_pose limit {max_torque:.3} N·m; the arm would drop. Clear the fault and park, or cut power."
                    ),
                }
            }
            Self::SupportLoadExceeded {
                joint_index,
                load,
                max_load,
            } => {
                let joint = name_of(joint_index);
                SafetyError::TorqueOffWouldDrop {
                    joint: Some(joint.clone()),
                    position: None,
                    rest: None,
                    tolerance: None,
                    reason,
                    message: format!(
                        "Torque stays on: {joint} support load {load:.3} exceeds resting_pose limit {max_load:.3}; the arm would drop. Clear the fault and park, or cut power."
                    ),
                }
            }
            Self::MissingFeedbackCapability(cap) => SafetyError::TorqueOffWouldDrop {
                joint: None,
                position: None,
                rest: None,
                tolerance: None,
                reason,
                message: format!(
                    "Torque stays on: driver lacks required resting_pose telemetry capability ({cap}); the arm would drop. Clear the fault and park, or cut power."
                ),
            },
        }
    }
}

impl SupervisorInner {
    /// Last zero-allocation refusal recorded by the stopped torque-off decision (cleared on
    /// an allowed stopped disable), available for off-thread reply formatters.
    pub fn last_stopped_torque_off_refusal(&self) -> Option<StoppedTorqueOffRefusal> {
        self.last_stopped_torque_off_refusal
    }

    /// Rest-pose gate check against an already-locked hardware driver enforcing the canonical
    /// `resting_pose` envelope (`RestPoseEnvelope`) and K=3 driver confirmation.
    pub(crate) fn check_stopped_torque_off_with_driver(
        config: &crate::model::ArmConfig,
        drv: &dyn crate::driver::ArmDriver,
    ) -> Result<(), StoppedTorqueOffRefusal> {
        Self::check_stopped_torque_off_with_driver_scratch(config, drv, None)
    }

    fn check_stopped_torque_off_with_driver_scratch(
        config: &crate::model::ArmConfig,
        drv: &dyn crate::driver::ArmDriver,
        scratch: Option<&mut Vec<JointState>>,
    ) -> Result<(), StoppedTorqueOffRefusal> {
        let env = RestPoseEnvelope::from_config(config);
        let caps = drv.capabilities();
        env.check_capabilities(caps)
            .map_err(StoppedTorqueOffRefusal::from_envelope_violation)?;
        let arm_joints = env.arm_joint_indices();
        let n = arm_joints.len();
        let mut arm_states = [JointState::default(); crate::rt_core::mailbox::MAX_DOF];
        let fresh = match scratch {
            Some(buf) => drv.fresh_joint_states_with_scratch(
                arm_joints,
                env.feedback_max_age,
                buf,
                &mut arm_states[..n],
            ),
            None => drv.fresh_joint_states_into(arm_joints, env.feedback_max_age, &mut arm_states[..n]),
        };
        let status = drv.rest_pose_gate_status();
        if !fresh {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        let mut arm_loads_buf = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let arm_loads: Option<&[f32]> = if env.has_support_load_limits {
            let mut all_loads = Vec::new();
            if !drv.joint_loads_into(&mut all_loads) {
                return Err(StoppedTorqueOffRefusal::MissingFeedbackCapability("load_feedback"));
            }
            for (k, &j) in arm_joints.iter().enumerate() {
                let Some(&ld) = all_loads.get(j) else {
                    return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
                };
                arm_loads_buf[k] = ld;
            }
            Some(&arm_loads_buf[..n])
        } else {
            None
        };
        env.check_arm_sample(&arm_states[..n], caps, arm_loads)
            .map_err(StoppedTorqueOffRefusal::from_envelope_violation)?;
        if status != crate::driver::RestPoseGateStatus::Confirmed {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        Ok(())
    }

    /// Non-blocking stopped torque-off evaluation for `armd-control` (M4): zero-lock direct
    /// borrow in `DriverSlot::Exclusive`, non-blocking `try_lock` in `DriverSlot::Legacy`
    /// returning `Err(())` on mutex contention (`DriverTryError::WouldBlock`) instead of blocking.
    pub(crate) fn may_disable_torque_while_stopped_nonblocking(
        &mut self,
    ) -> Result<Result<(), StoppedTorqueOffRefusal>, ()> {
        if let Some(d) = self.driver.as_ref() {
            let mut states_buf = std::mem::take(&mut self.scratch.states);
            let res = d.try_with_ref(|drv| {
                Self::check_stopped_torque_off_with_driver_scratch(
                    &self.config,
                    drv,
                    Some(&mut states_buf),
                )
            });
            self.scratch.states = states_buf;
            return match res {
                Ok(r) => Ok(r),
                Err(crate::supervisor_lock::DriverTryError::WouldBlock) => Err(()),
                Err(crate::supervisor_lock::DriverTryError::Poisoned) => {
                    Ok(Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback))
                }
            };
        }
        Ok(self.may_disable_torque_while_stopped_driverless())
    }

    pub fn may_disable_torque_while_stopped(&self) -> Result<(), StoppedTorqueOffRefusal> {
        if let Some(d) = self.driver.as_ref() {
            if self.rt_executor_owned {
                return match d.try_with_ref(|drv| Self::check_stopped_torque_off_with_driver(&self.config, drv)) {
                    Ok(res) => res,
                    Err(_) => Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback),
                };
            }
            return match d.with_ref(|drv| Self::check_stopped_torque_off_with_driver(&self.config, drv)) {
                Some(res) => res,
                None => Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback),
            };
        }
        self.may_disable_torque_while_stopped_driverless()
    }

    fn may_disable_torque_while_stopped_driverless(&self) -> Result<(), StoppedTorqueOffRefusal> {
        if self.config.resting_pose.is_some() {
            let env = RestPoseEnvelope::from_config(&self.config);
            let arm_joints = env.arm_joint_indices();
            let n = arm_joints.len();
            if !self.feedback_numeric_valid
                || self.measured_positions.len() < self.config.dof
                || !self
                    .last_can_feedback_instant
                    .is_none_or(|t| t.elapsed() <= env.feedback_max_age)
            {
                return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
            }
            let mut arm_states = [JointState::default(); crate::rt_core::mailbox::MAX_DOF];
            let mut arm_loads = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
            for (k, &j) in arm_joints.iter().enumerate() {
                arm_states[k] = JointState {
                    position: self.measured_positions[j],
                    velocity: self.measured_velocities.get(j).copied().unwrap_or(0.0),
                    // Driverless synthetic mode has no motor torque/load sensors (matches resting_thermal.rs).
                    torque: 0.0,
                    temperature: self.temperatures.get(j).copied().unwrap_or(25.0),
                };
                arm_loads[k] = 0.0;
            }
            let synthetic_caps = DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: true,
            };
            return env
                .check_arm_sample(&arm_states[..n], synthetic_caps, Some(&arm_loads[..n]))
                .map_err(StoppedTorqueOffRefusal::from_envelope_violation);
        }
        let tol = self.config.rest_pose_tolerance_rad;
        if !tol.is_finite() || tol <= 0.0 {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        let rest = self.config.resting_positions();
        let gripper = self.config.gripper_index();
        let mut arm_joints = [0usize; crate::rt_core::mailbox::MAX_DOF];
        let mut arm_len = 0usize;
        for j in 0..self.config.dof {
            if gripper == Some(j) {
                continue;
            }
            if arm_len < arm_joints.len() {
                arm_joints[arm_len] = j;
                arm_len += 1;
            }
        }
        if arm_len == 0 || rest.len() < self.config.dof {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        if !self.feedback_numeric_valid
            || self.measured_positions.len() < self.config.dof
            || !self
                .last_can_feedback_instant
                .is_none_or(|t| t.elapsed() <= STOPPED_TORQUE_OFF_FEEDBACK_MAX_AGE)
        {
            return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
        }
        for &i in &arm_joints[..arm_len] {
            let pos = self.measured_positions[i];
            let rest_pos = rest[i];
            if !pos.is_finite() || !rest_pos.is_finite() {
                return Err(StoppedTorqueOffRefusal::StaleOrMissingFeedback);
            }
            if (pos - rest_pos).abs() > tol {
                return Err(StoppedTorqueOffRefusal::JointOutsideRest {
                    joint_index: i,
                    position: pos,
                    rest: rest_pos,
                    tolerance: tol,
                });
            }
        }
        Ok(())
    }

    /// Zero-allocation rest-pose gate shared by WS `mit_timeout` and `motor_zero` commissioning:
    /// - `mit_timeout` (`is_zero == false`) enforces the driver's canonical `RestPoseEnvelope`
    ///   K=3 gate (`rest_pose_gate_status`).
    /// - `motor_zero` (`is_zero == true`) uses the scalar `rest_pose_tolerance_rad` (default
    ///   `0.05` rad) K=3 gate (`scalar_rest_pose_gate_status`) ONLY, never requiring the canonical
    ///   `resting_pose` envelope (Addendum 1 / decision item 2 / R1-M3).
    pub(crate) fn verify_commissioning_rest_pose_evidence(
        &self,
        drv: &dyn crate::driver::ArmDriver,
        is_zero: bool,
        can_gather: bool,
    ) -> Result<(), (u16, &'static str, &'static str)> {
        let gate_status = if is_zero {
            drv.scalar_rest_pose_gate_status()
        } else {
            drv.rest_pose_gate_status()
        };
        let rest_ok = if can_gather {
            gate_status != crate::driver::RestPoseGateStatus::RefusedNonRest
        } else {
            gate_status == crate::driver::RestPoseGateStatus::Confirmed
        };
        if !rest_ok {
            return Err(if is_zero {
                (
                    409,
                    "ARM_NOT_AT_RESTING_POSE",
                    "hardware motor zero requires fresh confirmed rest-pose evidence",
                )
            } else {
                (
                    409,
                    "ARM_NOT_AT_RESTING_POSE",
                    "TIMEOUT commissioning requires fresh confirmed rest-pose evidence",
                )
            });
        }
        if is_zero && self.config.resting_pose.is_some() {
            let tol = self.config.rest_pose_tolerance_rad;
            let rest = self.config.resting_positions();
            let gripper = self.config.gripper_index();
            let mut arm_joints = [0usize; crate::rt_core::mailbox::MAX_DOF];
            let mut arm_len = 0usize;
            for j in 0..self.config.dof {
                if gripper == Some(j) {
                    continue;
                }
                if arm_len < arm_joints.len() {
                    arm_joints[arm_len] = j;
                    arm_len += 1;
                }
            }
            let mut arm_pos = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
            if !tol.is_finite()
                || tol <= 0.0
                || arm_len == 0
                || rest.len() < self.config.dof
            {
                return Err((
                    409,
                    "ARM_NOT_AT_RESTING_POSE",
                    "hardware motor zero requires valid rest-pose tolerance configuration",
                ));
            }
            let fresh = drv.fresh_joint_positions_into(
                &arm_joints[..arm_len],
                STOPPED_TORQUE_OFF_FEEDBACK_MAX_AGE,
                &mut arm_pos[..arm_len],
            );
            if fresh {
                for (&j, &pos) in arm_joints[..arm_len].iter().zip(arm_pos[..arm_len].iter()) {
                    let r = rest[j];
                    if !pos.is_finite() || !r.is_finite() || (pos - r).abs() > tol {
                        return Err((
                            409,
                            "ARM_NOT_AT_RESTING_POSE",
                            "hardware motor zero requires arm within rest_pose_tolerance_rad of resting pose",
                        ));
                    }
                }
            } else if !can_gather {
                return Err((
                    409,
                    "ARM_NOT_AT_RESTING_POSE",
                    "hardware motor zero requires fresh confirmed rest-pose evidence",
                ));
            }
        }
        Ok(())
    }

    /// Evaluates [`Self::may_disable_torque_while_stopped`] once and records any refusal in
    /// `last_stopped_torque_off_refusal` (zero heap allocations).
    pub(crate) fn eval_stopped_torque_off(&mut self) -> Result<(), StoppedTorqueOffRefusal> {
        match self.may_disable_torque_while_stopped() {
            Ok(()) => {
                self.last_stopped_torque_off_refusal = None;
                Ok(())
            }
            Err(r) => {
                self.last_stopped_torque_off_refusal = Some(r);
                Err(r)
            }
        }
    }

    /// Non-blocking [`Self::eval_stopped_torque_off`] using `driver.try_lock()`: never stalls on a
    /// contended driver mutex; preserves prior `last_stopped_torque_off_refusal` on `Err(())`.
    pub(crate) fn eval_stopped_torque_off_nonblocking(
        &mut self,
    ) -> Result<Result<(), StoppedTorqueOffRefusal>, ()> {
        match self.may_disable_torque_while_stopped_nonblocking()? {
            Ok(()) => {
                self.last_stopped_torque_off_refusal = None;
                Ok(Ok(()))
            }
            Err(r) => {
                self.last_stopped_torque_off_refusal = Some(r);
                Ok(Err(r))
            }
        }
    }
}
