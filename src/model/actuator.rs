use serde::{Deserialize, Serialize};

/// Gravity compensation ("hand-guiding") parameters. J1-J6 run in MIT mode with kp = 0,
/// damping `damping_kd` and the URDF gravity torque times `scale` as feed-forward; the
/// gripper stays position-controlled. Values are software defaults for the B601-DM and
/// have not been verified on hardware. Arrays have one entry per arm joint (J1-J6).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GravityCompPolicy {
    /// Time over which the model feed-forward is faded in (and the hold stiffness out), s.
    pub ramp_in_s: f32,
    /// Default multiplier on the model gravity torque.
    pub scale: f32,
    /// Allowed range for a per-session `scale` override.
    pub scale_range: [f32; 2],
    /// Joint damping while floating (N·m·s/rad).
    pub damping_kd: Vec<f32>,
    /// Upper bound for a per-session damping override (N·m·s/rad).
    pub damping_kd_max: f32,
    /// Per-joint clamp on the feed-forward torque (N·m).
    pub torque_limits_nm: Vec<f32>,
    /// A joint faster than this (rad/s) ...
    pub max_speed_rad_s: f32,
    /// Optional per-joint overspeed limits (rad/s) for J1..J6; empty uses `max_speed_rad_s` for all.
    /// The light wrist joints move faster than 1.5 rad/s under normal hand guiding.
    #[serde(default)]
    pub joint_max_speed_rad_s: Vec<f32>,
    /// Optional per-joint limits (rad/s) for J1..J6 that apply instead of the limits above
    /// while a joint moves against the model gravity torque (lifted by hand) or carries less
    /// than [`GRAVITY_DIRECTION_MIN_NM`] of it. Empty: the limits above apply in every
    /// direction. A joint moving with gravity (falling) always uses the limits above.
    #[serde(default)]
    pub lift_max_speed_rad_s: Vec<f32>,
    /// ... for this many consecutive ticks ends the mode with GRAVITY_COMP_OVERSPEED.
    pub overspeed_ticks: u32,
    /// MIT stiffness used while entering (faded out) and while exiting (N·m/rad).
    pub hold_kp: Vec<f32>,
    /// MIT damping used with `hold_kp` (N·m·s/rad).
    pub hold_kd: Vec<f32>,
    /// MIT stiff hold at the captured pose before switching back to POS_VEL (ms).
    pub exit_hold_ms: u64,
    /// Entry requires every arm joint slower than this (rad/s).
    pub entry_max_velocity: f32,
    /// Feedback older than this ends the mode (ms).
    pub feedback_max_age_ms: u64,
    /// The mode ends when a joint comes this close to its soft limit (rad).
    pub joint_limit_margin_rad: f32,
    /// During the ramp-in the arm should stay where it was: a joint moving further than
    /// this from the entry pose ends the mode with GRAVITY_COMP_SAG (rad).
    pub ramp_max_deviation_rad: f32,
}

/// A joint whose model gravity torque is below this (N·m) has no falling direction.
pub const GRAVITY_DIRECTION_MIN_NM: f32 = 0.3;

impl GravityCompPolicy {
    /// Overspeed limit for arm joint `i` (0-based, J1..J6).
    pub fn speed_limit(&self, i: usize) -> f32 {
        self.joint_max_speed_rad_s.get(i).copied().unwrap_or(self.max_speed_rad_s)
    }

    /// Overspeed limit for arm joint `i` moving at `velocity` (signed, rad/s) with the model
    /// gravity torque `gravity_nm` (the torque that holds the joint; `None` when unknown).
    pub fn directional_speed_limit(&self, i: usize, velocity: f32, gravity_nm: Option<f32>) -> f32 {
        let (Some(&lift), Some(g)) = (self.lift_max_speed_rad_s.get(i), gravity_nm) else {
            return self.speed_limit(i);
        };
        // Falling: the holding torque opposes the motion.
        let falling = g.abs() >= GRAVITY_DIRECTION_MIN_NM && velocity * g < 0.0;
        if falling { self.speed_limit(i) } else { lift.max(self.speed_limit(i)) }
    }
}

impl GravityCompPolicy {
    /// B601-DM defaults. The torque limits sit above the model torque over the usual
    /// workspace (URDF maxima on a joint grid: J2 16.3, J3 7.8, J4 2.2, J5 0.8 N·m), so
    /// J2 is not fully supported when the arm is stretched out horizontally.
    pub fn rebot_dm() -> Self {
        Self {
            ramp_in_s: 1.0,
            scale: 1.0,
            scale_range: [0.5, 1.2],
            damping_kd: vec![0.4, 0.6, 0.5, 0.35, 0.15, 0.1],
            damping_kd_max: 2.0,
            torque_limits_nm: vec![2.0, 12.0, 8.5, 3.0, 1.5, 0.5],
            max_speed_rad_s: 1.5,
            // measured 2026-11-09: a hand flick of the wrist reached 2.5 rad/s on J4
            joint_max_speed_rad_s: vec![1.5, 1.5, 1.5, 3.0, 3.0, 3.0],
            // measured 2026-11-12: lifting the arm by hand reached 1.59 and 2.16 rad/s on J3
            lift_max_speed_rad_s: vec![3.0, 3.0, 3.0, 3.0, 3.0, 3.0],
            overspeed_ticks: 3,
            hold_kp: vec![30.0, 30.0, 30.0, 15.0, 10.0, 8.0],
            hold_kd: vec![1.0, 1.0, 1.0, 0.5, 0.3, 0.2],
            exit_hold_ms: 100,
            entry_max_velocity: 0.05,
            feedback_max_age_ms: 100,
            joint_limit_margin_rad: 0.05,
            ramp_max_deviation_rad: 0.15,
        }
    }

    pub(super) fn validate(&self) -> Result<(), String> {
        let six = |v: &Vec<f32>| v.len() == 6 && v.iter().all(|x| x.is_finite() && *x >= 0.0);
        let pos = |x: f32| x.is_finite() && x > 0.0;
        let [lo, hi] = self.scale_range;
        if !pos(self.ramp_in_s) || self.ramp_in_s > 10.0
            || !(lo.is_finite() && hi.is_finite() && lo > 0.0 && lo <= hi && hi <= 2.0)
            || !(lo..=hi).contains(&self.scale)
            || !six(&self.damping_kd) || !pos(self.damping_kd_max) || self.damping_kd_max > 5.0
            || self.damping_kd.iter().any(|k| *k > self.damping_kd_max)
            || !six(&self.torque_limits_nm) || self.torque_limits_nm.iter().any(|t| *t > 18.0)
            || !pos(self.max_speed_rad_s) || self.overspeed_ticks == 0
            || !(self.joint_max_speed_rad_s.is_empty() || (six(&self.joint_max_speed_rad_s) && self.joint_max_speed_rad_s.iter().all(|v| pos(*v))))
            || !(self.lift_max_speed_rad_s.is_empty() || (six(&self.lift_max_speed_rad_s) && self.lift_max_speed_rad_s.iter().all(|v| pos(*v))))
            || !six(&self.hold_kp) || self.hold_kp.iter().any(|k| *k > 500.0)
            || !six(&self.hold_kd) || self.hold_kd.iter().any(|k| *k > 5.0)
            || self.exit_hold_ms > 2000 || !pos(self.entry_max_velocity) || self.feedback_max_age_ms == 0
            || !self.joint_limit_margin_rad.is_finite() || self.joint_limit_margin_rad < 0.0
            || !pos(self.ramp_max_deviation_rad) {
            return Err("Invalid gravity_comp policy (6 values per array, kp <= 500, kd <= 5, torque <= 18 N·m, scale inside scale_range)".into());
        }
        Ok(())
    }
}

/// Damiao MIT / feedback mapping range of one motor: registers PMAX (21), VMAX (22)
/// and TMAX (23). Feedback is decoded and MIT frames are encoded with these, so they
/// must equal what the motor reports.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct DamiaoRange {
    /// rad
    pub p_max: f32,
    /// rad/s
    pub v_max: f32,
    /// N·m
    pub t_max: f32,
}

impl DamiaoRange {
    /// B601-DM J1-J3, read from the motors 2026-11-09.
    pub const REBOT_DM_J1_J3: Self = Self { p_max: 12.5, v_max: 10.0, t_max: 28.0 };
    /// B601-DM J4-J7 (J7 = gripper), read from the motors 2026-11-09.
    pub const REBOT_DM_J4_J7: Self = Self { p_max: 12.5, v_max: 30.0, t_max: 10.0 };

    #[cfg(not(target_arch = "wasm32"))]
    pub fn limits(&self) -> crate::protocol::damiao::DamiaoLimits {
        crate::protocol::damiao::DamiaoLimits::symmetric(self.p_max, self.v_max, self.t_max)
    }
}

/// How the Damiao driver commands the gripper joint (`ArmConfig::damiao_gripper`).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum DamiaoGripperMode {
    /// Position-force (CTRL_MODE 4): every frame carries `current_ceiling_raw`.
    PosForce,
    /// Legacy POS_VEL (CTRL_MODE 2): no motor current cap.
    PosVel,
}

/// Damiao gripper drive: base mode, motor current ceiling and closing speed.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DamiaoGripperDrive {
    pub mode: DamiaoGripperMode,
    /// Current ceiling of every position-force frame, in 1/10000 of the motor's maximum phase
    /// current (1..=10000). Its torque equivalent is a property of the motor and the gripper
    /// and must be commissioned on the arm (docs/gripper_pos_force.md).
    pub current_ceiling_raw: u16,
    /// Speed limit of closing frames (rad/s).
    pub close_speed_rad_s: f32,
    /// The ceiling's torque equivalent was measured (commissioning); false: uncalibrated
    /// (estimate or default, not externally commissioned).
    #[serde(default)]
    pub calibrated: bool,
    /// Measured torque equivalent of the ceiling (N·m), from commissioning.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ceiling_torque_nm: Option<f32>,
    /// `external` (independent force / torque reference) or `feedback_equivalent` (the motor's
    /// own torque feedback only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torque_reference: Option<String>,
    /// Maximum time (ms) J7 position-force feedback may remain stale (> 100 ms) before latching
    /// recoverable `J7_FEEDBACK_STALE` (default 250 ms; allowed range 200..=450 ms, i.e.
    /// >= 2 x 100 ms freshness bound and strictly < 500 ms `BUS_LOSS_TIMEOUT`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feedback_stale_fault_ms: Option<u64>,
}

impl DamiaoGripperDrive {
    /// Default bounded staleness limit before latching recoverable `J7_FEEDBACK_STALE` (ms).
    pub const DEFAULT_FEEDBACK_STALE_FAULT_MS: u64 = 250;
    /// Minimum configurable staleness fault limit (2 x 100 ms `POS_FORCE_FEEDBACK_MAX_AGE`).
    pub const MIN_FEEDBACK_STALE_FAULT_MS: u64 = 200;
    /// Maximum configurable staleness fault limit (strictly below 500 ms `BUS_LOSS_TIMEOUT`).
    pub const MAX_FEEDBACK_STALE_FAULT_MS: u64 = 450;

    /// Feedback-equivalent torque ratio (N·m per raw current unit) measured from office B601-DM J7
    /// stall plateaus on 2026-11-23 (raw 220 -> 0.42 N·m, raw 300 -> 0.55–0.57 N·m).
    pub const FEEDBACK_EQUIVALENT_NM_PER_RAW: f32 = 0.0019;

    /// B601-DM J7 default: position-force with raw 460 (4.6 % of maximum phase current),
    /// `calibrated: false`. On 2026-11-23 (office B601-DM, build 1.6.0-dev8j7 / 027e46c),
    /// stalled feedback-torque plateaus measured 0.42 N·m at raw 220 and 0.55-0.57 N·m at raw 300
    /// (~0.0019 N·m/raw, no external reference), making raw 460 a feedback-equivalent ~0.87 N·m
    /// estimate above the 0.79 N·m free-motion peak near full open, not an external calibration.
    pub fn rebot_dm() -> Self {
        Self { mode: DamiaoGripperMode::PosForce, current_ceiling_raw: 460, close_speed_rad_s: 0.30,
            calibrated: false, ceiling_torque_nm: None, torque_reference: None,
            feedback_stale_fault_ms: None }
    }

    /// Resolved bounded staleness limit (ms) for J7 position-force feedback.
    pub fn resolved_feedback_stale_fault_ms(&self) -> u64 {
        self.feedback_stale_fault_ms.unwrap_or(Self::DEFAULT_FEEDBACK_STALE_FAULT_MS)
    }

    /// Legacy profile: J7 in POS_VEL, no motor current cap.
    pub fn legacy_pos_vel() -> Self {
        Self { mode: DamiaoGripperMode::PosVel, ..Self::rebot_dm() }
    }

    /// Wire speed quantization from `f64` (0.01 rad/s units, floored in f64 so wire speed never
    /// exceeds `speed_rad_s`; non-finite -> 0). Single authority shared by protocol encoding,
    /// config validation, driver checks and gripper motion planning.
    pub fn quantize_vel_raw_f64(speed_rad_s: f64) -> u16 {
        if !speed_rad_s.is_finite() { return 0; }
        (speed_rad_s.abs() * 100.0).floor().clamp(0.0, f64::from(u16::MAX)) as u16
    }

    /// Wire speed quantization from `f32` (delegates to [`Self::quantize_vel_raw_f64`]).
    pub fn quantize_vel_raw(speed_rad_s: f32) -> u16 {
        Self::quantize_vel_raw_f64(f64::from(speed_rad_s))
    }

    /// Smallest `f32` that encodes back to `raw` (preventing double-flooring when the planned
    /// trajectory velocity is re-encoded by `pos_force_vel_raw`).
    pub fn wire_speed_f32(raw: u16) -> f32 {
        if raw == 0 { return 0.0; }
        let v = (f64::from(raw) / 100.0) as f32;
        if Self::quantize_vel_raw(v) < raw { v.next_up() } else { v }
    }

    /// Largest `f32` not exceeding `raw * 0.01` rad/s: used for trajectory stepping so
    /// `bounded_servo_step` never advances the target faster than the wire speed `raw * 0.01`.
    pub fn step_speed_f32(raw: u16) -> f32 {
        if raw == 0 { return 0.0; }
        let exact = f64::from(raw) / 100.0;
        let v = exact as f32;
        if f64::from(v) > exact { v.next_down() } else { v }
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(1..=10_000).contains(&self.current_ceiling_raw) {
            return Err("damiao_gripper.current_ceiling_raw must be 1..=10000".into());
        }
        if !(self.close_speed_rad_s.is_finite() && self.close_speed_rad_s > 0.0) {
            return Err("damiao_gripper.close_speed_rad_s must be positive".into());
        }
        if self.mode == DamiaoGripperMode::PosForce && Self::quantize_vel_raw(self.close_speed_rad_s) == 0 {
            return Err("damiao_gripper.close_speed_rad_s encodes to 0 on the wire (must quantize to >= 0.01 rad/s)".into());
        }
        if self.calibrated && !self.ceiling_torque_nm.is_some_and(|t| t.is_finite() && t > 0.0) {
            return Err("damiao_gripper: calibrated needs a positive ceiling_torque_nm".into());
        }
        if let Some(r) = &self.torque_reference {
            if r != "external" && r != "feedback_equivalent" {
                return Err("damiao_gripper.torque_reference must be external or feedback_equivalent".into());
            }
        }
        if let Some(ms) = self.feedback_stale_fault_ms {
            if !(Self::MIN_FEEDBACK_STALE_FAULT_MS..=Self::MAX_FEEDBACK_STALE_FAULT_MS).contains(&ms) {
                return Err(format!(
                    "damiao_gripper.feedback_stale_fault_ms must be {}..={} ms, got {ms}",
                    Self::MIN_FEEDBACK_STALE_FAULT_MS,
                    Self::MAX_FEEDBACK_STALE_FAULT_MS
                ));
            }
        }
        Ok(())
    }
}
