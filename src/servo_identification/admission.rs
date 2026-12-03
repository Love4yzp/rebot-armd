//! Request validation, hardware qualification, safety prerequisites, and envelope preflight for
//! `/api/v1/action/identify_servo`.

use std::time::{Duration, Instant};

use serde_json::{json, Value};

use crate::model::{ArmConfig, JointLimit};
use crate::motion::MotionError;
use crate::rt_core::requests::actions::{self as req, ActionSnapshot};
use crate::supervisor::{ArmError, ArmSupervisor};

use super::preview::ProposalIdentity;
use super::types::{
    IdentifyServoRequest, DAMIAO_DEFAULT_SPEED_SCALE, DEFAULT_SETTLE_S, DEFAULT_STEP_AMPLITUDE_RAD,
    DEFAULT_STEP_REPEATS, MAX_SETTLE_S, MAX_SPEED_SCALE, MAX_STEP_AMPLITUDE_RAD, MAX_STEP_REPEATS,
    MIN_SETTLE_S, MIN_SPEED_SCALE, MIN_STEP_AMPLITUDE_RAD, OFF_AXIS_MOTION_LIMIT_RAD,
};

const DEFAULT_MAX_FEEDBACK_AGE_MS: u64 = 250;
const DEFAULT_STATIONARY_VEL_RAD_S: f32 = 0.05;
const RAMP_SPEED_FACTOR: f64 = 0.30;

fn invalid(msg: impl Into<String>) -> ArmError {
    ArmError::detailed(400, "INVALID_COMMAND", msg.into(), Value::Null)
}

fn conflict(code: &'static str, msg: impl Into<String>) -> ArmError {
    ArmError::detailed(409, code, msg.into(), Value::Null)
}

/// Validated, preflighted execution plan for one `identify_servo` run.
#[derive(Debug, Clone)]
pub struct IdentifyPlan {
    pub joints: Vec<usize>,
    pub step_amplitude_rad: f64,
    pub ramp_amplitude_rad: f64,
    pub step_repeats: u32,
    pub speed_scale: f64,
    pub settle_s: f64,
    pub baseline: Vec<f32>,
    pub step_limits: Vec<JointLimit>,
    pub ramp_limits: Vec<JointLimit>,
    pub max_feedback_age: Duration,
    pub max_tracking_error_rad: f32,
    pub off_axis_tol_rad: f32,
    pub expected_duration_s: f64,
    pub deadline_s: f64,
    pub config: ArmConfig,
    pub identity: ProposalIdentity,
    pub is_damiao: bool,
    pub inspected: bool,
    pub tag: Option<String>,
}

fn is_damiao_config(config: &ArmConfig) -> bool {
    config.damiao_ranges.is_some()
}

/// Whether this follower structurally supports the gravity-residual collision guard (6-DOF arm
/// with a gravity model). Does NOT skip when `driver_present` or `has_torque_feedback` is false.
fn follower_supports_collision_guard(config: &ArmConfig) -> bool {
    config.gravity_model.is_some() && config.arm_dof() == 6 && matches!(config.dof, 6 | 7)
}

/// Estimate nominal per-count encoder quantum (rad) from profile driver metadata.
fn profile_encoder_quantum_rad(config: &ArmConfig) -> f32 {
    if config.feetech.is_some() {
        return std::f32::consts::TAU / 4096.0;
    }
    if let Some(ranges) = &config.damiao_ranges {
        let max_p = ranges
            .iter()
            .map(|r| r.p_max.abs())
            .fold(0.0f32, f32::max);
        if max_p > 0.0 && max_p.is_finite() {
            return (2.0 * max_p) / 65536.0;
        }
    }
    0.0
}

fn scale_limits(base: &[JointLimit], factor: f64, gripper_idx: Option<usize>) -> Vec<JointLimit> {
    base.iter()
        .enumerate()
        .map(|(i, l)| {
            let mut lim = l.clone();
            if Some(i) != gripper_idx {
                lim.max_velocity = (lim.max_velocity * factor as f32).max(0.02);
            }
            lim
        })
        .collect()
}

fn within_rest_pose(config: &ArmConfig, measured: &[f32]) -> Result<(), String> {
    let arm_joints = config.arm_joint_indices();
    let rest = config.resting_positions();
    if rest.len() < config.dof || measured.len() < config.dof {
        return Err("profile resting pose or measured joint length mismatch".into());
    }
    let mut total_dev = 0.0f32;
    for (k, &j) in arm_joints.iter().enumerate() {
        let tol = config
            .resting_pose
            .as_ref()
            .and_then(|rp| rp.position_tolerances.get(k).copied())
            .unwrap_or(config.rest_pose_tolerance_rad);
        let dev = (measured[j] - rest[j]).abs();
        if !dev.is_finite() || dev > tol {
            return Err(format!(
                "joint {} ({}) is {:.4} rad from resting pose (tolerance {:.4} rad)",
                j + 1,
                config.joint_names.get(j).map_or("?", String::as_str),
                dev,
                tol
            ));
        }
        total_dev += dev;
    }
    if let Some(rp) = config.resting_pose.as_ref() {
        if total_dev > rp.max_total_deviation {
            return Err(format!(
                "total resting-pose deviation {:.4} rad exceeds {:.4} rad",
                total_dev, rp.max_total_deviation
            ));
        }
    }
    Ok(())
}

/// Profile-owned `ui.presets.inspect` pose only; never consults user-saved `PoseStore` entries.
fn profile_inspect_positions(config: &ArmConfig) -> Option<Vec<f32>> {
    let arr = config
        .ui
        .as_ref()?
        .get("presets")?
        .get("inspect")?
        .as_array()?;
    let mut out = Vec::with_capacity(arr.len());
    for v in arr {
        let f = v.as_f64()?;
        if !f.is_finite() {
            return None;
        }
        out.push(f as f32);
    }
    Some(out)
}

fn within_profile_inspect_pose(config: &ArmConfig, measured: &[f32]) -> Result<(), String> {
    let arm_joints = config.arm_joint_indices();
    let Some(preset) = profile_inspect_positions(config) else {
        return Err("profile defines no ui.presets.inspect pose".into());
    };
    if arm_joints.iter().any(|&j| j >= preset.len() || j >= measured.len()) {
        return Err("profile ui.presets.inspect pose DOF mismatch".into());
    }
    let tol = config.rest_pose_tolerance_rad;
    for &j in &arm_joints {
        let dev = (measured[j] - preset[j]).abs();
        if !dev.is_finite() || dev > tol {
            return Err(format!(
                "joint {} is {:.4} rad from profile inspect preset (tolerance {:.4} rad)",
                j + 1,
                dev,
                tol
            ));
        }
    }
    Ok(())
}

/// Parse request, verify safety/qualification prerequisites, and preflight both directions + return
/// against joint limits, workspace, and keep-outs before admitting the macro.
pub fn prepare_from_snapshot(
    sup: &ArmSupervisor,
    snap: &ActionSnapshot,
    body: &Value,
) -> Result<IdentifyPlan, ArmError> {
    let req: IdentifyServoRequest = if body.is_null() {
        IdentifyServoRequest::default()
    } else {
        serde_json::from_value(body.clone())
            .map_err(|e| invalid(format!("invalid identify_servo request: {e}")))?
    };

    // 0. Post-safety-abort operator inspection latch.
    if let Some(reason) = sup.servo_id_proposals().safety_abort_latched() {
        if !req.inspected {
            return Err(conflict(
                "SERVO_ID_INSPECT_REQUIRED",
                format!(
                    "previous servo identification ended in a safety abort ({reason}); inspect hardware and resend with inspected: true"
                ),
            ));
        }
    }

    let config = &snap.env.config;
    let arm_joints = config.arm_joint_indices();
    if arm_joints.is_empty() {
        return Err(MotionError::Unsupported("profile has no arm joints".into()).into());
    }

    let is_damiao = is_damiao_config(config);
    let real_follower = snap.env.driver_present;

    // 1. Profile qualification block `servo_identification` (required on real followers).
    let (qualified_axes, profile_max_amp, profile_max_speed) = match &config.servo_identification {
        Some(prof) => (
            prof.axes.clone(),
            prof.max_amplitude_rad,
            prof.max_speed_scale,
        ),
        None if real_follower => {
            return Err(conflict(
                "SERVO_ID_NOT_QUALIFIED",
                "profile has no servo_identification qualification block for real hardware",
            ));
        }
        None => (
            arm_joints.clone(),
            MAX_STEP_AMPLITUDE_RAD,
            if is_damiao {
                DAMIAO_DEFAULT_SPEED_SCALE
            } else {
                MAX_SPEED_SCALE
            },
        ),
    };

    // 2. Operator confirmation on real followers.
    if real_follower && !req.operator_present {
        return Err(conflict(
            "OPERATOR_CONFIRMATION_REQUIRED",
            "real-hardware servo identification requires operator_present: true",
        ));
    }

    let joints = match req.joints {
        Some(list) => {
            if list.is_empty() {
                return Err(invalid("joints must not be empty"));
            }
            let mut dedup = Vec::with_capacity(list.len());
            for j in list {
                if !arm_joints.contains(&j) {
                    return Err(invalid(format!(
                        "joint index {j} is not an arm joint (gripper is excluded; valid arm indices: {arm_joints:?})"
                    )));
                }
                if !qualified_axes.contains(&j) {
                    return Err(conflict(
                        "SERVO_ID_NOT_QUALIFIED",
                        format!(
                            "joint {} ({}) is not in profile servo_identification.axes ({qualified_axes:?})",
                            j + 1,
                            config.joint_names.get(j).map_or("?", String::as_str),
                        ),
                    ));
                }
                if !dedup.contains(&j) {
                    dedup.push(j);
                }
            }
            dedup
        }
        None => qualified_axes,
    };

    let step_amp = req
        .step_amplitude_rad
        .unwrap_or_else(|| DEFAULT_STEP_AMPLITUDE_RAD.min(profile_max_amp));
    if !step_amp.is_finite()
        || !(MIN_STEP_AMPLITUDE_RAD..=MAX_STEP_AMPLITUDE_RAD).contains(&step_amp)
    {
        return Err(invalid(format!(
            "step_amplitude_rad must be in [{MIN_STEP_AMPLITUDE_RAD}, {MAX_STEP_AMPLITUDE_RAD}] (got {step_amp})"
        )));
    }
    let ramp_amp = req.ramp_amplitude_rad.unwrap_or(step_amp);
    if !ramp_amp.is_finite()
        || !(MIN_STEP_AMPLITUDE_RAD..=MAX_STEP_AMPLITUDE_RAD).contains(&ramp_amp)
    {
        return Err(invalid(format!(
            "ramp_amplitude_rad must be in [{MIN_STEP_AMPLITUDE_RAD}, {MAX_STEP_AMPLITUDE_RAD}] (got {ramp_amp})"
        )));
    }
    if step_amp > profile_max_amp || ramp_amp > profile_max_amp {
        return Err(conflict(
            "SERVO_ID_NOT_QUALIFIED",
            format!(
                "requested amplitude ({step_amp:.4} / {ramp_amp:.4} rad) exceeds profile servo_identification.max_amplitude_rad ({profile_max_amp:.4} rad)"
            ),
        ));
    }

    let step_repeats = req.step_repeats.unwrap_or(DEFAULT_STEP_REPEATS);
    if step_repeats == 0 || step_repeats > MAX_STEP_REPEATS {
        return Err(invalid(format!(
            "step_repeats must be in 1..={MAX_STEP_REPEATS} (got {step_repeats})"
        )));
    }

    let default_speed = if is_damiao {
        DAMIAO_DEFAULT_SPEED_SCALE.min(profile_max_speed)
    } else {
        profile_max_speed
    };
    let speed_scale = req.speed_scale.unwrap_or(default_speed);
    if !speed_scale.is_finite() || !(MIN_SPEED_SCALE..=MAX_SPEED_SCALE).contains(&speed_scale) {
        return Err(invalid(format!(
            "speed_scale must be in [{MIN_SPEED_SCALE}, {MAX_SPEED_SCALE}] (got {speed_scale})"
        )));
    }
    if speed_scale > profile_max_speed {
        return Err(conflict(
            "SERVO_ID_NOT_QUALIFIED",
            format!(
                "requested speed_scale ({speed_scale:.3}) exceeds profile servo_identification.max_speed_scale ({profile_max_speed:.3})"
            ),
        ));
    }

    let settle_s = req.settle_s.unwrap_or(DEFAULT_SETTLE_S);
    if !settle_s.is_finite() || !(MIN_SETTLE_S..=MAX_SETTLE_S).contains(&settle_s) {
        return Err(invalid(format!(
            "settle_s must be in [{MIN_SETTLE_S}, {MAX_SETTLE_S}] (got {settle_s})"
        )));
    }

    // 3. Tracking error bound = profile following-error limit (no 0.05 floor); amplitude must stay strictly below it.
    let max_tracking_error_rad = config.following_error.max_error_rad;
    if !max_tracking_error_rad.is_finite() || max_tracking_error_rad <= 0.0 {
        return Err(conflict(
            "SERVO_ID_NOT_QUALIFIED",
            "profile following_error.max_error_rad must be positive",
        ));
    }
    if step_amp >= f64::from(max_tracking_error_rad)
        || ramp_amp >= f64::from(max_tracking_error_rad)
    {
        return Err(conflict(
            "AMPLITUDE_EXCEEDS_TRACKING_LIMIT",
            format!(
                "requested amplitude ({step_amp:.4} / {ramp_amp:.4} rad) must be strictly below profile following_error.max_error_rad ({max_tracking_error_rad:.4} rad)"
            ),
        ));
    }

    // 4. Empty gripper check: both software held_object and physical jaw opening >= open threshold.
    if snap.owner.held.is_some() {
        return Err(conflict(
            "GRIPPER_NOT_EMPTY",
            "servo identification requires an empty gripper",
        ));
    }
    if let (Some(g_idx), Some(policy)) = (config.gripper_index(), config.gripper_policy.as_ref()) {
        let meas = snap.measured_positions.get(g_idx).copied().unwrap_or(f32::NAN);
        let span = (policy.open_rad - policy.closed_rad).abs();
        if span > 1e-4 {
            let dir = if policy.open_rad >= policy.closed_rad {
                1.0f32
            } else {
                -1.0f32
            };
            let opening = (meas - policy.closed_rad) * dir;
            let open_threshold = (span - policy.holding_gap_rad).max(0.5 * span);
            if !opening.is_finite() || opening < open_threshold {
                return Err(conflict(
                    "GRIPPER_NOT_EMPTY",
                    format!(
                        "servo identification requires gripper jaws open (measured opening {opening:.3} rad < threshold {open_threshold:.3} rad)"
                    ),
                ));
            }
        }
    }

    // 5. Active torque and safety checks.
    if !snap.owner.is_torqued {
        return Err(conflict(
            "TORQUE_OFF",
            "servo identification requires torque enabled",
        ));
    }
    if snap.owner.collision_hold {
        return Err(conflict(
            "COLLISION_HOLD",
            "collision hold active; clear before starting servo identification",
        ));
    }

    // 6. Collision guard must be enabled on any follower that supports it.
    if follower_supports_collision_guard(config) {
        let collision_enabled = sup
            .published_config_hub()
            .latest()
            .map(|c| c.collision_enabled)
            .or_else(|| {
                sup.hub()
                    .latest()
                    .and_then(|s| s.obs.collision.as_ref().map(|c| c.enabled))
            })
            .unwrap_or_else(|| config.collision.is_some_and(|c| c.enabled));
        if !collision_enabled {
            return Err(conflict(
                "COLLISION_GUARD_REQUIRED",
                "servo identification requires an enabled collision guard on followers that support it",
            ));
        }
    }

    // 7. Fresh stationary feedback check.
    if !snap.owner.feedback_valid {
        return Err(conflict(
            "FEEDBACK_STALE",
            "servo identification requires fresh valid feedback",
        ));
    }
    let max_fb_age_ms = config
        .resting_pose
        .as_ref()
        .map_or(DEFAULT_MAX_FEEDBACK_AGE_MS, |rp| {
            rp.feedback_max_age_ms.max(100)
        });
    let max_feedback_age = Duration::from_millis(max_fb_age_ms);
    let now = Instant::now();
    for &j in &arm_joints {
        let Some(rx) = snap.feedback_instants.get(j).copied().flatten() else {
            return Err(conflict(
                "FEEDBACK_STALE",
                format!("joint {} has no feedback timestamp", j + 1),
            ));
        };
        if now.saturating_duration_since(rx) > max_feedback_age {
            return Err(conflict(
                "FEEDBACK_STALE",
                format!(
                    "joint {} feedback age exceeds {} ms",
                    j + 1,
                    max_feedback_age.as_millis()
                ),
            ));
        }
        let vel = snap.measured_velocities.get(j).copied().unwrap_or(0.0);
        let max_v = config
            .resting_pose
            .as_ref()
            .map_or(DEFAULT_STATIONARY_VEL_RAD_S, |rp| rp.max_velocity_of(j));
        if !vel.is_finite() || vel.abs() > max_v {
            return Err(conflict(
                "ARM_NOT_STATIONARY",
                format!(
                    "joint {} velocity {:.4} rad/s exceeds stationary bound {:.4} rad/s",
                    j + 1,
                    vel,
                    max_v
                ),
            ));
        }
    }

    // 8. Start-pose check: profile-owned qualified rest or profile inspect preset only.
    match req.allow_pose_name.as_deref() {
        Some("rest") => within_rest_pose(config, &snap.measured_positions)
            .map_err(|m| conflict("START_POSE_OUT_OF_TOLERANCE", m))?,
        Some("inspect") => within_profile_inspect_pose(config, &snap.measured_positions)
            .map_err(|m| conflict("START_POSE_OUT_OF_TOLERANCE", m))?,
        Some(other) => {
            return Err(invalid(format!(
                "allow_pose_name must be 'rest' or 'inspect' (got '{other}')"
            )));
        }
        None => {
            if let Err(rest_err) = within_rest_pose(config, &snap.measured_positions) {
                if within_profile_inspect_pose(config, &snap.measured_positions).is_err() {
                    return Err(conflict(
                        "START_POSE_OUT_OF_TOLERANCE",
                        format!(
                            "arm is not within profile rest or inspect pose tolerance: {rest_err}"
                        ),
                    ));
                }
            }
        }
    }

    // 9. Preflight both directions (+amp, -amp) and return against limits, workspace, and keep-outs.
    let baseline = snap.commanded_positions.clone();
    let step_limits = snap.env.planning_limits(Some(speed_scale));
    let ramp_limits = scale_limits(&step_limits, RAMP_SPEED_FACTOR, config.gripper_index());
    let max_amp = step_amp.max(ramp_amp) as f32;

    for &j in &joints {
        let lim = &config.limits[j];
        for sign in [1.0f32, -1.0f32] {
            let mut tgt = baseline.clone();
            tgt[j] += sign * max_amp;
            if tgt[j] < lim.min_position || tgt[j] > lim.max_position {
                return Err(conflict(
                    "JOINT_LIMIT_VIOLATION",
                    format!(
                        "joint {} ({}) excitation target {:.4} rad exceeds limits [{:.4}, {:.4}]",
                        j + 1,
                        lim.name,
                        tgt[j],
                        lim.min_position,
                        lim.max_position
                    ),
                ));
            }
            req::build_prepared_quintic_off_lock(snap, &tgt, &step_limits, None)?;
        }
    }

    let per_joint_s = f64::from(step_repeats) * 4.0 * (settle_s + 0.8) + 3.0 * (settle_s + 1.2);
    let expected_duration_s = (joints.len() as f64 * per_joint_s).max(5.0);
    let deadline_s = (expected_duration_s * 2.5 + 30.0).clamp(60.0, 600.0);

    let off_axis_tol_rad =
        (OFF_AXIS_MOTION_LIMIT_RAD as f32).max(2.0 * profile_encoder_quantum_rad(config));

    let identity = ProposalIdentity {
        boot_id: snap.owner.boot.0,
        profile_id: config.profile_id.clone(),
        follower: snap
            .env
            .follower
            .clone()
            .unwrap_or_else(|| "mock".to_string()),
        calibration_revision: snap.env.calibration_revision,
        profile_revision: snap.env.workspace_revision,
    };

    let tag = match req.tag {
        Some(t) => crate::motion::tag(&json!({ "tag": t })).map_err(ArmError::from)?,
        None => None,
    };

    Ok(IdentifyPlan {
        joints,
        step_amplitude_rad: step_amp,
        ramp_amplitude_rad: ramp_amp,
        step_repeats,
        speed_scale,
        settle_s,
        baseline,
        step_limits,
        ramp_limits,
        max_feedback_age,
        max_tracking_error_rad,
        off_axis_tol_rad,
        expected_duration_s,
        deadline_s,
        config: config.clone(),
        identity,
        is_damiao,
        inspected: req.inspected,
        tag,
    })
}
