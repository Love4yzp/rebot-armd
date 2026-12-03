//! Executor-owned WS macro action `/api/v1/action/identify_servo`.
//!
//! Reuses the gripper calibration route's operator authorization, lease requirement, fault fence,
//! macro admission barrier, deadline, and connection-scoped result. Executes one joint at a time
//! through `MacroCtx::install_joint_child`, captures full-rate per-axis samples via the bounded
//! `RtRecorder` session, fits off-thread, validates the proposed `jog_lag` block, and publishes
//! the report on `ActionStatus::measurement`.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::{json, Value};

use crate::macro_action::{fail, MacroCtx, Stop, POLL};
use crate::model::{ArmConfig, JointLimit};
use crate::motion::MotionError;
use crate::rt_core::executor::{OwnerError, RtExecutorHandle};
use crate::rt_core::recorder::{
    RecorderStartError, RecorderStopError, RecorderStopFence, RECORDER_DISPATCH_DRAIN_BOUND,
};
use crate::rt_core::reply_router::{AckCommitGuard, ExternalDestinationPolicy, WsWireAckTracker};
use crate::rt_core::requests::actions::{
    self as req, ActionSnapshot, BeginMacroSpec, FinishState, HeldUpdate, MacroKind,
};
use crate::rt_core::session::SessionId;
use crate::supervisor::{ArmError, ArmSupervisor};

use super::capture::audit_capture;
use super::fit::{fit_joint, JointFitInput};
use super::preview::{build_report_and_preview, ProposalIdentity};
use super::types::{
    IdentifyServoRequest, JointIdStatus, SegmentKind, ServoIdentificationReport, TrialSegment,
    CODE_FEEDBACK_CAPTURE_INCOMPLETE, DAMIAO_DEFAULT_SPEED_SCALE, DEFAULT_SETTLE_S,
    DEFAULT_STEP_AMPLITUDE_RAD, DEFAULT_STEP_REPEATS, MAX_SPEED_SCALE, MAX_STEP_AMPLITUDE_RAD,
    MAX_STEP_REPEATS, MIN_SETTLE_S, MIN_SPEED_SCALE, MIN_STEP_AMPLITUDE_RAD,
    OFF_AXIS_MOTION_LIMIT_RAD, PROPOSAL_TTL_S,
};

const SERVO_ID_TIMEOUT: &str = "SERVO_ID_TIMEOUT";
const DEFAULT_MAX_FEEDBACK_AGE_MS: u64 = 250;
const DEFAULT_STATIONARY_VEL_RAD_S: f32 = 0.05;
const RAMP_SPEED_FACTOR: f64 = 0.30;

static NEXT_RECORDER_OP_ID: AtomicU64 = AtomicU64::new(0x5349_0000_0000_0001);

fn next_op_id() -> u64 {
    NEXT_RECORDER_OP_ID.fetch_add(1, Ordering::Relaxed)
}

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
    pub tag: Option<String>,
}

fn is_damiao_config(config: &ArmConfig) -> bool {
    config.damiao_ranges.is_some()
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

fn within_inspect_pose(snap: &ActionSnapshot, measured: &[f32]) -> Result<(), String> {
    let config = &snap.env.config;
    let arm_joints = config.arm_joint_indices();
    let Some(pose) = snap
        .env
        .poses
        .poses
        .iter()
        .find(|p| p.name.eq_ignore_ascii_case("inspect") && p.stale.is_none())
    else {
        return Err("no non-stale saved 'inspect' pose in profile".into());
    };
    if pose.positions.len() < config.dof || measured.len() < config.dof {
        return Err("saved 'inspect' pose DOF mismatch".into());
    }
    let tol = config.rest_pose_tolerance_rad;
    for &j in &arm_joints {
        let dev = (measured[j] - pose.positions[j]).abs();
        if !dev.is_finite() || dev > tol {
            return Err(format!(
                "joint {} is {:.4} rad from 'inspect' pose (tolerance {:.4} rad)",
                j + 1,
                dev,
                tol
            ));
        }
    }
    Ok(())
}

/// Parse request, verify safety prerequisites, and preflight both directions + return against
/// joint limits, workspace, and keep-outs before admitting the macro.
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

    let config = &snap.env.config;
    let arm_joints = config.arm_joint_indices();
    if arm_joints.is_empty() {
        return Err(MotionError::Unsupported("profile has no arm joints".into()).into());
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
                if !dedup.contains(&j) {
                    dedup.push(j);
                }
            }
            dedup
        }
        None => arm_joints.clone(),
    };

    let step_amp = req.step_amplitude_rad.unwrap_or(DEFAULT_STEP_AMPLITUDE_RAD);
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
    let step_repeats = req.step_repeats.unwrap_or(DEFAULT_STEP_REPEATS);
    if step_repeats == 0 || step_repeats > MAX_STEP_REPEATS {
        return Err(invalid(format!(
            "step_repeats must be in 1..={MAX_STEP_REPEATS} (got {step_repeats})"
        )));
    }

    let is_damiao = is_damiao_config(config);
    let default_speed = if is_damiao {
        DAMIAO_DEFAULT_SPEED_SCALE
    } else {
        MAX_SPEED_SCALE
    };
    let speed_scale = req.speed_scale.unwrap_or(default_speed);
    if !speed_scale.is_finite() || !(MIN_SPEED_SCALE..=MAX_SPEED_SCALE).contains(&speed_scale) {
        return Err(invalid(format!(
            "speed_scale must be in [{MIN_SPEED_SCALE}, {MAX_SPEED_SCALE}] (got {speed_scale})"
        )));
    }

    let settle_s = req.settle_s.unwrap_or(DEFAULT_SETTLE_S);
    if !settle_s.is_finite() || !(MIN_SETTLE_S..=super::types::MAX_SETTLE_S).contains(&settle_s) {
        return Err(invalid(format!(
            "settle_s must be in [{MIN_SETTLE_S}, {}] (got {settle_s})",
            super::types::MAX_SETTLE_S
        )));
    }

    // 1. Empty gripper check.
    if snap.owner.held.is_some() {
        return Err(conflict(
            "GRIPPER_NOT_EMPTY",
            "servo identification requires an empty gripper",
        ));
    }

    // 2. Active torque and safety checks.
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

    // 3. Damiao hardware requires an enabled collision guard.
    if is_damiao && snap.env.driver_present && snap.env.has_torque_feedback {
        let collision_enabled = sup
            .hub()
            .latest()
            .and_then(|s| s.obs.collision.as_ref().map(|c| c.enabled))
            .unwrap_or(false);
        if !collision_enabled {
            return Err(conflict(
                "COLLISION_GUARD_REQUIRED",
                "Damiao servo identification requires an enabled collision guard",
            ));
        }
    }

    // 4. Fresh stationary feedback check.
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

    // 5. Start-pose check: qualified rest or inspect pose within tolerance.
    match req.allow_pose_name.as_deref() {
        Some("rest") => within_rest_pose(config, &snap.measured_positions)
            .map_err(|m| conflict("START_POSE_OUT_OF_TOLERANCE", m))?,
        Some("inspect") => within_inspect_pose(snap, &snap.measured_positions)
            .map_err(|m| conflict("START_POSE_OUT_OF_TOLERANCE", m))?,
        Some(other) => {
            return Err(invalid(format!(
                "allow_pose_name must be 'rest' or 'inspect' (got '{other}')"
            )));
        }
        None => {
            if let Err(rest_err) = within_rest_pose(config, &snap.measured_positions) {
                if within_inspect_pose(snap, &snap.measured_positions).is_err() {
                    return Err(conflict(
                        "START_POSE_OUT_OF_TOLERANCE",
                        format!("arm is not within qualified rest or inspect pose tolerance: {rest_err}"),
                    ));
                }
            }
        }
    }

    // 6. Preflight both directions (+amp, -amp) and return against limits, workspace, and keep-outs.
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

    let max_tracking_error_rad = config.following_error.max_error_rad.max(0.05);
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
        off_axis_tol_rad: OFF_AXIS_MOTION_LIMIT_RAD as f32,
        expected_duration_s,
        deadline_s,
        config: config.clone(),
        identity,
        is_damiao,
        tag,
    })
}

/// Start executor-owned `/api/v1/action/identify_servo` using the connection's command ACK barrier.
pub async fn begin_identify_executor_ws(
    sup: &Arc<ArmSupervisor>,
    snap: ActionSnapshot,
    body: &Value,
    wire_tracker: Arc<WsWireAckTracker>,
) -> Result<((u64, f64), AckCommitGuard), ArmError> {
    let plan = prepare_from_snapshot(sup, &snap, body)?;
    let handle = sup.executor_handle().ok_or(OwnerError::Stopped)?;
    let deadline = Instant::now() + Duration::from_secs_f64(plan.deadline_s);

    let mut spec = BeginMacroSpec::new(MacroKind::ServoIdentify, snap.stamp.boot);
    spec.admission_request_id = snap.stamp.admission.request_id;
    spec.check_workspace_revision = true;
    spec.calibration_revision = Some(snap.env.calibration_revision);
    spec.macro_deadline = Some(deadline);
    spec.timeout_code = crate::safety::BoundedText::new(SERVO_ID_TIMEOUT);
    if let Some(ref tag) = plan.tag {
        spec.tag = crate::model::HolderLabel::new(tag);
        spec.tag_present = true;
    }

    let (id, _, ack_guard) = crate::macro_action::begin_macro_executor_with_barrier(
        sup,
        &snap.stamp,
        spec,
        snap.stamp.deadline,
        ExternalDestinationPolicy::ConnectionOnly,
        true,
        Some(wire_tracker),
    )
    .await?;

    let expected = plan.expected_duration_s;
    let ctx = Arc::new(MacroCtx {
        sup: Arc::clone(sup),
        id,
        stamp: snap.stamp.admission,
        deadline,
        phase_timeout_s: 30.0,
        timeout_code: SERVO_ID_TIMEOUT,
        timeout_message: "servo identification did not finish within its time bound".into(),
    });
    spawn_worker(ctx, handle, plan);
    Ok(((id, expected), ack_guard))
}

fn spawn_worker(ctx: Arc<MacroCtx>, handle: RtExecutorHandle, plan: IdentifyPlan) {
    tokio::spawn(async move {
        let worker = tokio::spawn(run_identify(Arc::clone(&ctx), handle, plan));
        match worker.await {
            Ok(()) => {}
            Err(err) if err.is_cancelled() => {
                ctx.finish(
                    FinishState::Cancelled,
                    None,
                    None,
                    None,
                    None,
                    HeldUpdate::Unchanged,
                )
                .await;
            }
            Err(err) => {
                ctx.finish(
                    FinishState::Failed,
                    Some("INTERNAL"),
                    Some(format!("servo identification worker failed: {err}")),
                    None,
                    None,
                    HeldUpdate::Unchanged,
                )
                .await;
            }
        }
    });
}

fn check_live_safety(
    sup: &ArmSupervisor,
    active_joint: usize,
    arm_joints: &[usize],
    baseline: &[f32],
    max_fb_age: Duration,
    max_track_err: f32,
    off_axis_tol: f32,
) -> Result<(), Stop> {
    let Some(snap) = sup.hub().latest() else {
        return Err(fail("FEEDBACK_STALE", "no published snapshot available"));
    };
    let owner = &snap.rt.owner;
    if snap.obs.safety_state.is_stopped() || !owner.is_torqued {
        return Err(fail("SAFETY_STOPPED", "arm stopped or disarmed during identification"));
    }
    if owner.collision_hold {
        return Err(fail("COLLISION_HOLD", "collision guard tripped during identification"));
    }
    if !owner.feedback_valid {
        return Err(fail("FEEDBACK_STALE", "feedback became invalid during identification"));
    }
    let now = Instant::now();
    for &j in arm_joints {
        let Some(rx) = snap.rt.feedback_instants.get(j).copied().flatten() else {
            return Err(fail(
                "FEEDBACK_STALE",
                format!("joint {} lost feedback timestamp", j + 1),
            ));
        };
        if now.saturating_duration_since(rx) > max_fb_age {
            return Err(fail(
                "FEEDBACK_STALE",
                format!(
                    "joint {} feedback stale (> {} ms)",
                    j + 1,
                    max_fb_age.as_millis()
                ),
            ));
        }
        let meas = snap.rt.positions.get(j).copied().unwrap_or(0.0);
        let cmd = snap.rt.commanded_positions.get(j).copied().unwrap_or(0.0);
        if !meas.is_finite() || !cmd.is_finite() {
            return Err(fail("FEEDBACK_STALE", "non-finite joint state"));
        }
        if j == active_joint {
            if (cmd - meas).abs() > max_track_err {
                return Err(fail(
                    "TRACKING_ERROR",
                    format!(
                        "joint {} tracking error {:.4} rad exceeded limit {:.4} rad",
                        j + 1,
                        (cmd - meas).abs(),
                        max_track_err
                    ),
                ));
            }
        } else if (meas - baseline[j]).abs() > off_axis_tol {
            return Err(fail(
                "OFF_AXIS_MOTION",
                format!(
                    "inactive joint {} moved {:.4} rad (limit {:.4} rad) while exciting joint {}",
                    j + 1,
                    (meas - baseline[j]).abs(),
                    off_axis_tol,
                    active_joint + 1
                ),
            ));
        }
    }
    Ok(())
}

async fn monitor_safety_loop(
    ctx: &MacroCtx,
    active_joint: usize,
    arm_joints: &[usize],
    baseline: &[f32],
    max_fb_age: Duration,
    max_track_err: f32,
    off_axis_tol: f32,
    assembly: &crate::rt_core::recorder::RecorderAssembly,
) -> Stop {
    loop {
        tokio::time::sleep(POLL).await;
        let _ = assembly.try_drain_bounded(RECORDER_DISPATCH_DRAIN_BOUND);
        if !ctx.alive().await {
            return Stop::Cancelled;
        }
        if Instant::now() > ctx.deadline {
            return fail(ctx.timeout_code, ctx.timeout_message.clone());
        }
        if let Err(stop) = check_live_safety(
            &ctx.sup,
            active_joint,
            arm_joints,
            baseline,
            max_fb_age,
            max_track_err,
            off_axis_tol,
        ) {
            return stop;
        }
    }
}

async fn settle_monitored(
    ctx: &MacroCtx,
    duration_s: f64,
    active_joint: usize,
    arm_joints: &[usize],
    baseline: &[f32],
    max_fb_age: Duration,
    max_track_err: f32,
    off_axis_tol: f32,
    assembly: &crate::rt_core::recorder::RecorderAssembly,
) -> Result<(), Stop> {
    let until = Instant::now() + Duration::from_secs_f64(duration_s.max(0.0));
    while Instant::now() < until {
        let _ = assembly.try_drain_bounded(RECORDER_DISPATCH_DRAIN_BOUND);
        if !ctx.alive().await {
            return Err(Stop::Cancelled);
        }
        if Instant::now() > ctx.deadline {
            return Err(fail(ctx.timeout_code, ctx.timeout_message.clone()));
        }
        check_live_safety(
            &ctx.sup,
            active_joint,
            arm_joints,
            baseline,
            max_fb_age,
            max_track_err,
            off_axis_tol,
        )?;
        tokio::time::sleep(POLL).await;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
async fn run_monitored_joint_child(
    ctx: &MacroCtx,
    phase: &str,
    target: Vec<f32>,
    limits: Vec<JointLimit>,
    workspace_rev: u64,
    calibration_rev: u64,
    active_joint: usize,
    arm_joints: &[usize],
    baseline: &[f32],
    max_fb_age: Duration,
    max_track_err: f32,
    off_axis_tol: f32,
    assembly: &crate::rt_core::recorder::RecorderAssembly,
) -> Result<(), Stop> {
    tokio::select! {
        res = ctx.install_joint_child(
            phase,
            target,
            limits,
            true,
            Some(workspace_rev),
            Some(calibration_rev),
        ) => {
            res.map(|_| ()).map_err(|(stop, _)| stop)
        }
        stop = monitor_safety_loop(
            ctx,
            active_joint,
            arm_joints,
            baseline,
            max_fb_age,
            max_track_err,
            off_axis_tol,
            assembly,
        ) => {
            Err(stop)
        }
    }
}

fn current_release_seq(sup: &ArmSupervisor) -> u64 {
    sup.hub()
        .latest()
        .map_or(0, |s| s.rt.owner.control_release_seq)
}

async fn stop_recorder_and_collect(
    handle: &RtExecutorHandle,
    op_id: u64,
    session_id: SessionId,
    reason: &'static str,
    require_alive_action_id: u64,
) -> (Vec<crate::rt_core::recorder::RecorderSample>, u64) {
    let assembly = handle.recorder_assembly();
    let shared = handle.recorder_shared();
    let fence: Option<RecorderStopFence> = match handle
        .stop_recorder_session(op_id, session_id, false, reason, require_alive_action_id)
        .await
    {
        Ok(Ok(f)) => Some(f),
        Ok(Err(RecorderStopError::ParentNotAlive { fence })) => Some(fence),
        Ok(Err(_)) | Err(_) => shared.load_closed_fence_for(op_id, session_id),
    };
    let Some(fence) = fence else {
        return (Vec::new(), 0);
    };
    match tokio::task::spawn_blocking(move || assembly.collect_session(fence)).await {
        Ok(collected) => (collected.samples, collected.dropped),
        Err(_) => (Vec::new(), fence.dropped.max(1)),
    }
}

async fn run_identify(ctx: Arc<MacroCtx>, handle: RtExecutorHandle, plan: IdentifyPlan) {
    let arm_joints = plan.config.arm_joint_indices();
    let hz = plan.config.control_frequency_hz.max(1);
    let tick_period_s = 1.0 / f64::from(hz);
    let max_frames = ((plan.deadline_s + 10.0) * f64::from(hz)).ceil() as usize + 64;
    let op_id = next_op_id();
    let assembly = handle.recorder_assembly();

    let session_id = match handle.start_recorder_session(op_id, max_frames, ctx.id).await {
        Ok(Ok(ack)) => ack.session_id,
        Ok(Err(err)) => {
            let (code, msg) = match err {
                RecorderStartError::SlotBusy => {
                    ("RECORDER_BUSY", "recorder slot busy; stop active recording first")
                }
                RecorderStartError::FaultFenced => {
                    ("INTERNAL_FAULT", "fault fence active; recorder start refused")
                }
                RecorderStartError::ParentNotAlive => {
                    ctx.finish(
                        FinishState::Cancelled,
                        None,
                        None,
                        None,
                        None,
                        HeldUpdate::Unchanged,
                    )
                    .await;
                    return;
                }
                RecorderStartError::StreamUnattached => {
                    ("INTERNAL", "RT recorder stream is not attached")
                }
            };
            ctx.finish(
                FinishState::Failed,
                Some(code),
                Some(msg.to_string()),
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
            return;
        }
        Err(err) => {
            ctx.finish(
                FinishState::Failed,
                Some("INTERNAL"),
                Some(format!("failed to start capture session: {err:?}")),
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
            return;
        }
    };

    let mut segments: Vec<TrialSegment> = Vec::new();
    let total_joints = plan.joints.len().max(1);
    let mut exec_outcome: Result<(), Stop> = Ok(());

    'outer: for (idx, &joint) in plan.joints.iter().enumerate() {
        let base_progress = idx as f32 / total_joints as f32;
        if let Err(stop) = ctx
            .phase(&format!("joint:{}", joint + 1), base_progress)
            .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }

        let baseline_q = f64::from(plan.baseline[joint]);

        // Signed step trials (+amp, return, -amp, return) x step_repeats.
        for rep in 0..plan.step_repeats {
            for (kind, sign) in [(SegmentKind::StepPos, 1.0f64), (SegmentKind::StepNeg, -1.0f64)] {
                let mut target = plan.baseline.clone();
                let target_q = baseline_q + sign * plan.step_amplitude_rad;
                target[joint] = target_q as f32;

                let phase_name = format!(
                    "j{}_step_{}_{}",
                    joint + 1,
                    if sign > 0.0 { "pos" } else { "neg" },
                    rep + 1
                );
                let start_seq = current_release_seq(&ctx.sup);
                if let Err(stop) = run_monitored_joint_child(
                    &ctx,
                    &phase_name,
                    target,
                    plan.step_limits.clone(),
                    plan.identity.profile_revision,
                    plan.identity.calibration_revision,
                    joint,
                    &arm_joints,
                    &plan.baseline,
                    plan.max_feedback_age,
                    plan.max_tracking_error_rad,
                    plan.off_axis_tol_rad,
                    &assembly,
                )
                .await
                {
                    exec_outcome = Err(stop);
                    break 'outer;
                }
                if let Err(stop) = settle_monitored(
                    &ctx,
                    plan.settle_s,
                    joint,
                    &arm_joints,
                    &plan.baseline,
                    plan.max_feedback_age,
                    plan.max_tracking_error_rad,
                    plan.off_axis_tol_rad,
                    &assembly,
                )
                .await
                {
                    exec_outcome = Err(stop);
                    break 'outer;
                }
                let end_seq = current_release_seq(&ctx.sup);
                segments.push(TrialSegment {
                    joint,
                    kind,
                    repeat: rep,
                    baseline_rad: baseline_q,
                    target_rad: target_q,
                    start_release_seq: start_seq,
                    end_release_seq: end_seq,
                });

                // Healthy-path return to baseline between trials.
                let ret_start = current_release_seq(&ctx.sup);
                let ret_phase = format!("j{}_ret_{}", joint + 1, rep + 1);
                if let Err(stop) = run_monitored_joint_child(
                    &ctx,
                    &ret_phase,
                    plan.baseline.clone(),
                    plan.step_limits.clone(),
                    plan.identity.profile_revision,
                    plan.identity.calibration_revision,
                    joint,
                    &arm_joints,
                    &plan.baseline,
                    plan.max_feedback_age,
                    plan.max_tracking_error_rad,
                    plan.off_axis_tol_rad,
                    &assembly,
                )
                .await
                {
                    exec_outcome = Err(stop);
                    break 'outer;
                }
                if let Err(stop) = settle_monitored(
                    &ctx,
                    (plan.settle_s * 0.5).max(MIN_SETTLE_S),
                    joint,
                    &arm_joints,
                    &plan.baseline,
                    plan.max_feedback_age,
                    plan.max_tracking_error_rad,
                    plan.off_axis_tol_rad,
                    &assembly,
                )
                .await
                {
                    exec_outcome = Err(stop);
                    break 'outer;
                }
                let ret_end = current_release_seq(&ctx.sup);
                segments.push(TrialSegment {
                    joint,
                    kind: SegmentKind::Return,
                    repeat: rep,
                    baseline_rad: target_q,
                    target_rad: baseline_q,
                    start_release_seq: ret_start,
                    end_release_seq: ret_end,
                });
            }
        }

        // Short bidirectional ramp (+ramp_amp -> -ramp_amp -> baseline) within the same envelope.
        let mut ramp_pos_target = plan.baseline.clone();
        ramp_pos_target[joint] = (baseline_q + plan.ramp_amplitude_rad) as f32;
        let rp_start = current_release_seq(&ctx.sup);
        if let Err(stop) = run_monitored_joint_child(
            &ctx,
            &format!("j{}_ramp_pos", joint + 1),
            ramp_pos_target,
            plan.ramp_limits.clone(),
            plan.identity.profile_revision,
            plan.identity.calibration_revision,
            joint,
            &arm_joints,
            &plan.baseline,
            plan.max_feedback_age,
            plan.max_tracking_error_rad,
            plan.off_axis_tol_rad,
            &assembly,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }
        if let Err(stop) = settle_monitored(
            &ctx,
            MIN_SETTLE_S,
            joint,
            &arm_joints,
            &plan.baseline,
            plan.max_feedback_age,
            plan.max_tracking_error_rad,
            plan.off_axis_tol_rad,
            &assembly,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }
        let rp_end = current_release_seq(&ctx.sup);
        segments.push(TrialSegment {
            joint,
            kind: SegmentKind::RampPos,
            repeat: 0,
            baseline_rad: baseline_q,
            target_rad: baseline_q + plan.ramp_amplitude_rad,
            start_release_seq: rp_start,
            end_release_seq: rp_end,
        });

        let mut ramp_neg_target = plan.baseline.clone();
        ramp_neg_target[joint] = (baseline_q - plan.ramp_amplitude_rad) as f32;
        let rn_start = current_release_seq(&ctx.sup);
        if let Err(stop) = run_monitored_joint_child(
            &ctx,
            &format!("j{}_ramp_neg", joint + 1),
            ramp_neg_target,
            plan.ramp_limits.clone(),
            plan.identity.profile_revision,
            plan.identity.calibration_revision,
            joint,
            &arm_joints,
            &plan.baseline,
            plan.max_feedback_age,
            plan.max_tracking_error_rad,
            plan.off_axis_tol_rad,
            &assembly,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }
        if let Err(stop) = settle_monitored(
            &ctx,
            MIN_SETTLE_S,
            joint,
            &arm_joints,
            &plan.baseline,
            plan.max_feedback_age,
            plan.max_tracking_error_rad,
            plan.off_axis_tol_rad,
            &assembly,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }
        let rn_end = current_release_seq(&ctx.sup);
        segments.push(TrialSegment {
            joint,
            kind: SegmentKind::RampNeg,
            repeat: 0,
            baseline_rad: baseline_q + plan.ramp_amplitude_rad,
            target_rad: baseline_q - plan.ramp_amplitude_rad,
            start_release_seq: rn_start,
            end_release_seq: rn_end,
        });

        // Return to baseline on healthy path after bidirectional ramp.
        let rret_start = current_release_seq(&ctx.sup);
        if let Err(stop) = run_monitored_joint_child(
            &ctx,
            &format!("j{}_ramp_ret", joint + 1),
            plan.baseline.clone(),
            plan.step_limits.clone(),
            plan.identity.profile_revision,
            plan.identity.calibration_revision,
            joint,
            &arm_joints,
            &plan.baseline,
            plan.max_feedback_age,
            plan.max_tracking_error_rad,
            plan.off_axis_tol_rad,
            &assembly,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }
        if let Err(stop) = settle_monitored(
            &ctx,
            MIN_SETTLE_S,
            joint,
            &arm_joints,
            &plan.baseline,
            plan.max_feedback_age,
            plan.max_tracking_error_rad,
            plan.off_axis_tol_rad,
            &assembly,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }
        let rret_end = current_release_seq(&ctx.sup);
        segments.push(TrialSegment {
            joint,
            kind: SegmentKind::Return,
            repeat: plan.step_repeats,
            baseline_rad: baseline_q - plan.ramp_amplitude_rad,
            target_rad: baseline_q,
            start_release_seq: rret_start,
            end_release_seq: rret_end,
        });
    }

    let complete = exec_outcome.is_ok();
    let abort_reason = match &exec_outcome {
        Ok(()) => None,
        Err(Stop::Cancelled) => Some("CANCELLED".to_string()),
        Err(Stop::Fail(code, msg)) => Some(format!("{code}: {msg}")),
    };

    let (samples, dropped) = stop_recorder_and_collect(
        &handle,
        op_id,
        session_id,
        if complete {
            "identify_done"
        } else {
            "identify_abort"
        },
        0,
    )
    .await;

    // Fit and build preview strictly off-thread.
    let plan_for_fit = plan.clone();
    let abort_for_fit = abort_reason.clone();
    let report: ServoIdentificationReport = tokio::task::spawn_blocking(move || {
        let audit = audit_capture(&samples, dropped, &plan_for_fit.joints, tick_period_s);
        let fe_budget = f64::from(
            plan_for_fit
                .config
                .servo_max_lead_rad
                .min(plan_for_fit.config.following_error.max_error_rad),
        );
        let mut joint_results = Vec::with_capacity(plan_for_fit.joints.len());
        for &j in &plan_for_fit.joints {
            let j_name = plan_for_fit
                .config
                .joint_names
                .get(j)
                .map_or("joint", String::as_str);
            let axis_stats = audit.axis(j);
            let jr = fit_joint(&JointFitInput {
                joint_index: j,
                joint_name: j_name,
                tick_period_s,
                following_error_budget_rad: fe_budget,
                is_damiao: plan_for_fit.is_damiao,
                capture_complete: audit.capture_complete,
                axis_stats,
                samples: &samples,
                segments: &segments,
            });
            joint_results.push(jr);
        }
        build_report_and_preview(
            &plan_for_fit.config,
            &plan_for_fit.identity,
            tick_period_s,
            &audit,
            joint_results,
            complete,
            abort_for_fit,
        )
    })
    .await
    .unwrap_or_else(|e| ServoIdentificationReport {
        complete: false,
        abort_reason: Some(format!("INTERNAL: fit worker panicked: {e}")),
        capture_complete: false,
        dropped_samples: dropped,
        coalesced_axes: Vec::new(),
        tick_period_s,
        joints: Vec::new(),
        lag_validation_error: None,
        proposal: None,
    });

    if let Some(ref proposal) = report.proposal {
        ctx.sup
            .servo_id_proposals()
            .insert(proposal.clone(), Duration::from_secs(PROPOSAL_TTL_S));
    }

    if let Ok(val) = serde_json::to_value(&report) {
        ctx.sup.record_action_measurement(ctx.id, val).await;
    }

    match exec_outcome {
        Ok(()) if report.proposal.is_some() => {
            ctx.finish(
                FinishState::Done,
                None,
                None,
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
        }
        Ok(()) => {
            let primary_code = if !report.capture_complete {
                CODE_FEEDBACK_CAPTURE_INCOMPLETE.to_string()
            } else if let Some(code) = report
                .joints
                .iter()
                .filter(|j| j.status != JointIdStatus::Identified)
                .flat_map(|j| j.quality_codes.iter())
                .next()
            {
                code.clone()
            } else if report.lag_validation_error.is_some() {
                "LAG_VALIDATION_FAILED".to_string()
            } else {
                "SERVO_ID_REFUSED".to_string()
            };
            let msg = report.lag_validation_error.clone().unwrap_or_else(|| {
                format!("servo identification refused ({primary_code}); inspect diagnostics")
            });
            ctx.finish(
                FinishState::Failed,
                Some(&primary_code),
                Some(msg),
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
        }
        Err(Stop::Cancelled) => {
            ctx.finish(
                FinishState::Cancelled,
                None,
                None,
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
        }
        Err(Stop::Fail(code, msg)) => {
            ctx.finish(
                FinishState::Failed,
                Some(&code),
                Some(msg),
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
        }
    }
}
