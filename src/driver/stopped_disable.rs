/// Maximum feedback age accepted at the transmit choke point for proving the arm is at
/// the rest pose before transmitting `DisableRequested` while stopped.
pub const STOPPED_DISABLE_FEEDBACK_MAX_AGE: Duration = Duration::from_millis(100);

/// Single bounded total lifetime of a `DisableRequested` request while stopped, checked
/// at send time in the transmit choke point from the request's `started_at`.
pub const STOPPED_DISABLE_REQUEST_LIFETIME: Duration = Duration::from_secs(1);

/// Exhaustive reasons that authorize a protective torque disable bypassing the stopped
/// rest-pose rule and 1 s request lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisableProtectiveReason {
    /// Over-temperature protection (`StopPolicy::ThermalTrip`).
    Thermal,
    /// Actual process exit / panic / forced teardown disable.
    ProcessExit,
    /// Feetech GOAL/present proof failed during or immediately after Enable.
    FeetechEnableVerification,
}

/// Intent of a hardware torque-disable operation, enforced at the driver transmit choke point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisableKind {
    /// User, program, operational TorqueOff, MIT recovery, or fault-clear disable: unconditionally
    /// gated at send time in EVERY safety state (operational and stopped alike) by the K=3
    /// rest-pose gate from fresh (`<= 100 ms`) feedback plus the single 1 s request lifetime from
    /// `started_at`.
    DisableRequested {
        /// Request start time on the driver's clock (`ArmDriver::clock_now`).
        started_at: Instant,
    },
    /// Protective disable exempt from the rest-pose gate and 1 s request lifetime:
    /// used only for the reasons in `DisableProtectiveReason`.
    DisableProtective {
        reason: DisableProtectiveReason,
    },
}

/// Zero-allocation violation returned by [`RestPoseEnvelope`] checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RestEnvelopeViolation {
    NoRestingPoseConfigured,
    InvalidOrMissingFeedback,
    MissingVelocityFeedback,
    MissingTorqueFeedback,
    MissingLoadFeedback,
    JointOutsideTolerance {
        joint: usize,
        position: f32,
        rest: f32,
        tolerance: f32,
    },
    TotalDeviationExceeded {
        total: f32,
        max_total: f32,
    },
    JointMoving {
        joint: usize,
        velocity: f32,
        max_velocity: f32,
    },
    SupportTorqueExceeded {
        joint: usize,
        torque: f32,
        max_torque: f32,
    },
    SupportLoadExceeded {
        joint: usize,
        load: f32,
        max_load: f32,
    },
}

/// Advisory sample from the same driver cache and coordinate frame as the rest envelope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RestPoseSample {
    pub(crate) envelope: RestPoseEnvelope,
    pub(crate) capabilities: DriverCapabilities,
    /// Compact arm-joint order, with no entry when the current state lacks a fresh pose witness.
    pub(crate) states: [Option<JointState>; crate::rt_core::mailbox::MAX_DOF],
}

/// Canonical zero-allocation rest-pose envelope derived from `ArmConfig::resting_pose`
/// (per-joint `position_tolerances`, aggregate `max_total_deviation`, per-joint `max_velocity`,
/// `support_torque_limits`, `support_load_limits`, and capability fail-closed checks).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RestPoseEnvelope {
    pub has_resting_pose: bool,
    pub policy_valid: bool,
    pub arm_joints: [usize; crate::rt_core::mailbox::MAX_DOF],
    pub arm_joints_len: usize,
    pub rest_positions: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub position_tolerances: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub max_total_deviation: f32,
    pub max_velocities: [f32; crate::rt_core::mailbox::MAX_DOF],
    /// Per-joint support torque ceiling (N·m); `f32::INFINITY` means no limit on that joint.
    pub support_torque_limits: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub has_support_torque_limits: bool,
    /// Per-joint support load ceiling (normalized fraction); `f32::INFINITY` means no limit.
    pub support_load_limits: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub has_support_load_limits: bool,
    pub feedback_max_age: Duration,
}

impl RestPoseEnvelope {
    pub fn from_config(config: &crate::model::ArmConfig) -> Self {
        let mut arm_joints = [0usize; crate::rt_core::mailbox::MAX_DOF];
        let mut arm_joints_len = 0usize;
        let gripper = config.gripper_index();
        for j in 0..config.dof {
            if gripper == Some(j) {
                continue;
            }
            if arm_joints_len < arm_joints.len() {
                arm_joints[arm_joints_len] = j;
                arm_joints_len += 1;
            }
        }
        let mut rest_positions = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let rest = config.resting_positions();
        for (i, &v) in rest.iter().enumerate().take(rest_positions.len()) {
            rest_positions[i] = v;
        }
        let Some(rp) = config.resting_pose.as_ref() else {
            return Self {
                has_resting_pose: false,
                policy_valid: false,
                arm_joints,
                arm_joints_len,
                rest_positions,
                position_tolerances: [0.0; crate::rt_core::mailbox::MAX_DOF],
                max_total_deviation: 0.0,
                max_velocities: [0.0; crate::rt_core::mailbox::MAX_DOF],
                support_torque_limits: [f32::INFINITY; crate::rt_core::mailbox::MAX_DOF],
                has_support_torque_limits: false,
                support_load_limits: [f32::INFINITY; crate::rt_core::mailbox::MAX_DOF],
                has_support_load_limits: false,
                feedback_max_age: STOPPED_DISABLE_FEEDBACK_MAX_AGE,
            };
        };
        let mut policy_valid = arm_joints_len > 0
            && rest.len() >= config.dof
            && rp.max_total_deviation.is_finite()
            && rp.max_total_deviation > 0.0;
        let mut position_tolerances = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let mut max_velocities = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        for &j in &arm_joints[..arm_joints_len] {
            if j >= crate::rt_core::mailbox::MAX_DOF || !rest_positions[j].is_finite() {
                policy_valid = false;
                continue;
            }
            let tol = rp.position_tolerances.get(j).copied().unwrap_or(f32::NAN);
            if !tol.is_finite() || tol <= 0.0 {
                policy_valid = false;
            } else {
                position_tolerances[j] = tol;
            }
            let vmax = rp.max_velocity_of(j);
            if !vmax.is_finite() || vmax <= 0.0 {
                policy_valid = false;
            } else {
                max_velocities[j] = vmax;
            }
        }
        let mut support_torque_limits = [f32::INFINITY; crate::rt_core::mailbox::MAX_DOF];
        let mut has_support_torque_limits = false;
        for &(j, lim) in &rp.support_torque_limits {
            has_support_torque_limits = true;
            if j >= crate::rt_core::mailbox::MAX_DOF || !lim.is_finite() || lim < 0.0 {
                policy_valid = false;
            } else {
                support_torque_limits[j] = support_torque_limits[j].min(lim);
            }
        }
        let mut support_load_limits = [f32::INFINITY; crate::rt_core::mailbox::MAX_DOF];
        let mut has_support_load_limits = false;
        for &(j, lim) in &rp.support_load_limits {
            has_support_load_limits = true;
            if j >= crate::rt_core::mailbox::MAX_DOF || !lim.is_finite() || lim < 0.0 {
                policy_valid = false;
            } else {
                support_load_limits[j] = support_load_limits[j].min(lim);
            }
        }
        let feedback_max_age = if rp.feedback_max_age_ms == 0 {
            STOPPED_DISABLE_FEEDBACK_MAX_AGE
        } else {
            Duration::from_millis(rp.feedback_max_age_ms).min(STOPPED_DISABLE_FEEDBACK_MAX_AGE)
        };
        Self {
            has_resting_pose: true,
            policy_valid,
            arm_joints,
            arm_joints_len,
            rest_positions,
            position_tolerances,
            max_total_deviation: rp.max_total_deviation,
            max_velocities,
            support_torque_limits,
            has_support_torque_limits,
            support_load_limits,
            has_support_load_limits,
            feedback_max_age,
        }
    }

    #[inline]
    pub fn arm_joint_indices(&self) -> &[usize] {
        &self.arm_joints[..self.arm_joints_len]
    }

    #[inline]
    pub fn arm_mask(&self) -> u32 {
        let mut mask = 0u32;
        for &j in self.arm_joint_indices() {
            if j < 32 {
                mask |= 1u32 << j;
            }
        }
        mask
    }

    #[inline]
    pub fn is_arm_joint(&self, joint: usize) -> bool {
        self.arm_joints[..self.arm_joints_len].contains(&joint)
    }

    /// Returns a copy with `rest_positions[i]` shifted into motor coordinates (`rest + offset`).
    pub fn with_motor_offsets(&self, offsets: &[f32]) -> Self {
        let mut out = *self;
        for (i, slot) in out.rest_positions.iter_mut().enumerate() {
            let o = offsets.get(i).copied().unwrap_or(0.0);
            if o != 0.0 {
                *slot += o;
            }
        }
        out
    }

    #[inline]
    pub fn check_capabilities(&self, caps: DriverCapabilities) -> Result<(), RestEnvelopeViolation> {
        if !self.has_resting_pose {
            return Err(RestEnvelopeViolation::NoRestingPoseConfigured);
        }
        if !self.policy_valid || self.arm_joints_len == 0 {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        if !caps.velocity_feedback {
            return Err(RestEnvelopeViolation::MissingVelocityFeedback);
        }
        if self.has_support_torque_limits && !caps.torque_feedback {
            return Err(RestEnvelopeViolation::MissingTorqueFeedback);
        }
        if self.has_support_load_limits && !caps.load_feedback {
            return Err(RestEnvelopeViolation::MissingLoadFeedback);
        }
        Ok(())
    }

    /// Evaluates one arm joint against per-joint tolerance, velocity limit, support torque limit,
    /// and support load limit, returning its absolute position deviation on success.
    #[inline]
    pub fn check_joint(
        &self,
        joint: usize,
        state: &JointState,
        caps: DriverCapabilities,
        load: Option<f32>,
    ) -> Result<f32, RestEnvelopeViolation> {
        self.check_capabilities(caps)?;
        if joint >= crate::rt_core::mailbox::MAX_DOF {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        let rest = self.rest_positions[joint];
        let tol = self.position_tolerances[joint];
        if !state.position.is_finite() || !rest.is_finite() || !tol.is_finite() || tol <= 0.0 {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        let dev = (state.position - rest).abs();
        if !dev.is_finite() || dev > tol {
            return Err(RestEnvelopeViolation::JointOutsideTolerance {
                joint,
                position: state.position,
                rest,
                tolerance: tol,
            });
        }
        let vmax = self.max_velocities[joint];
        if !state.velocity.is_finite() || !vmax.is_finite() || vmax <= 0.0 {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        if state.velocity.abs() > vmax {
            return Err(RestEnvelopeViolation::JointMoving {
                joint,
                velocity: state.velocity,
                max_velocity: vmax,
            });
        }
        let tlim = self.support_torque_limits[joint];
        if tlim.is_finite() {
            if !state.torque.is_finite() {
                return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
            }
            if state.torque.abs() > tlim {
                return Err(RestEnvelopeViolation::SupportTorqueExceeded {
                    joint,
                    torque: state.torque,
                    max_torque: tlim,
                });
            }
        }
        let llim = self.support_load_limits[joint];
        if llim.is_finite() {
            let Some(ld) = load else {
                return Err(RestEnvelopeViolation::MissingLoadFeedback);
            };
            if !ld.is_finite() {
                return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
            }
            if ld.abs() > llim {
                return Err(RestEnvelopeViolation::SupportLoadExceeded {
                    joint,
                    load: ld,
                    max_load: llim,
                });
            }
        }
        Ok(dev)
    }

    /// Evaluates a whole-arm sample (`arm_states[k]` matches `arm_joint_indices()[k]`), checking
    /// capabilities, per-joint position/velocity/torque/load, and aggregate `max_total_deviation`.
    pub fn check_arm_sample(
        &self,
        arm_states: &[JointState],
        caps: DriverCapabilities,
        arm_loads: Option<&[f32]>,
    ) -> Result<(), RestEnvelopeViolation> {
        self.check_capabilities(caps)?;
        if arm_states.len() < self.arm_joints_len {
            return Err(RestEnvelopeViolation::InvalidOrMissingFeedback);
        }
        let mut total_dev = 0.0f32;
        for (pos_idx, &joint) in self.arm_joint_indices().iter().enumerate() {
            let load = arm_loads.and_then(|l| l.get(pos_idx).copied());
            let dev = self.check_joint(joint, &arm_states[pos_idx], caps, load)?;
            total_dev += dev;
        }
        if !total_dev.is_finite() || total_dev > self.max_total_deviation {
            return Err(RestEnvelopeViolation::TotalDeviationExceeded {
                total: total_dev,
                max_total: self.max_total_deviation,
            });
        }
        Ok(())
    }
}

/// Driver-side stopped-disable policy injected by the supervisor so every driver transmit
/// choke point enforces Rule A′ at send time without locks or heap allocations.
#[derive(Clone, Debug)]
pub struct StoppedDisableGate {
    /// Atomic safety-stopped signal (`SafetyState::is_stopped() || has_latched_fault()`).
    pub safety_stopped: Arc<AtomicBool>,
    /// Whether the active profile has a calibrated `resting_pose` configured.
    pub has_resting_pose: bool,
    /// Arm joint indices checked by Rule A′ (excluding the gripper), inline up to `MAX_DOF`.
    pub arm_joints: [usize; crate::rt_core::mailbox::MAX_DOF],
    pub arm_joints_len: usize,
    /// Rest pose positions indexed by joint index (shifted into motor coordinates by
    /// `ZeroOffsetDriver` for hardware drivers whose internal cache is in raw motor space).
    pub rest_positions: [f32; crate::rt_core::mailbox::MAX_DOF],
    /// Per-joint tolerance around `rest_positions` (rad).
    pub rest_pose_tolerance_rad: f32,
}

impl StoppedDisableGate {
    #[inline]
    pub fn is_safety_stopped(&self) -> bool {
        self.safety_stopped.load(Ordering::SeqCst)
    }

    #[inline]
    pub fn arm_joint_indices(&self) -> &[usize] {
        &self.arm_joints[..self.arm_joints_len]
    }

    /// Returns a copy with `rest_positions[i]` shifted into motor coordinates (`rest + offset`)
    /// so inner drivers comparing raw cached motor positions match calibrated joint-space rest.
    pub fn with_motor_offsets(&self, offsets: &[f32]) -> Self {
        let mut out = self.clone();
        for (i, slot) in out.rest_positions.iter_mut().enumerate() {
            let o = offsets.get(i).copied().unwrap_or(0.0);
            if o != 0.0 {
                *slot += o;
            }
        }
        out
    }

    #[inline]
    pub fn is_arm_joint(&self, joint: usize) -> bool {
        self.arm_joints[..self.arm_joints_len].contains(&joint)
    }

    #[inline]
    pub fn joint_at_rest(&self, joint: usize, position: f32) -> bool {
        if !self.has_resting_pose
            || !self.rest_pose_tolerance_rad.is_finite()
            || self.rest_pose_tolerance_rad <= 0.0
            || joint >= self.rest_positions.len()
        {
            return false;
        }
        let rest = self.rest_positions[joint];
        position.is_finite() && rest.is_finite() && (position - rest).abs() <= self.rest_pose_tolerance_rad
    }

    /// True when `position` satisfies the rest-pose predicate for motor `joint`:
    /// - Arm joints (`is_arm_joint(joint)`, J1–J6): finite position within
    ///   `rest_pose_tolerance_rad` of `rest_positions[joint]`.
    /// - Non-arm motors (e.g., J7 gripper): excluded from the rest-pose disable gate
    ///   (`evaluate_rest_pose_gate` checks `arm_joint_indices()` only); this helper still treats
    ///   any finite jaw position as rest when queried directly.
    #[inline]
    pub fn motor_at_rest(&self, joint: usize, position: f32) -> bool {
        if self.is_arm_joint(joint) {
            self.joint_at_rest(joint, position)
        } else {
            self.has_resting_pose && position.is_finite()
        }
    }

    /// Evaluates Rule A′ pose check against fresh arm-joint positions matching `arm_joint_indices()`.
    #[inline]
    pub fn check_positions(&self, positions: &[f32]) -> bool {
        if !self.has_resting_pose
            || !self.rest_pose_tolerance_rad.is_finite()
            || self.rest_pose_tolerance_rad <= 0.0
            || self.arm_joints_len == 0
            || positions.len() < self.arm_joints_len
        {
            return false;
        }
        for (&joint_idx, &pos) in self
            .arm_joints[..self.arm_joints_len]
            .iter()
            .zip(positions.iter())
        {
            if joint_idx >= self.rest_positions.len() {
                return false;
            }
            let rest = self.rest_positions[joint_idx];
            if !pos.is_finite()
                || !rest.is_finite()
                || (pos - rest).abs() > self.rest_pose_tolerance_rad
            {
                return false;
            }
        }
        true
    }
}
