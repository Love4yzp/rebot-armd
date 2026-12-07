//! Executor-owned WS macro action `/api/v1/action/identify_servo`.
//!
//! Runs one arm joint at a time through `MacroCtx::install_joint_child`, captures full-rate
//! raw samples via `RtRecorder` (tagged with `RAW_SAMPLE_OP_ID_BIT`), enforces live safety
//! supervision (aborting motion immediately via `ctx.finish` before waiting stationary and
//! stopping the recorder, never fitting on abort), fits off-thread on clean completion, and
//! publishes the report on `ActionStatus::measurement`.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::Value;

use crate::macro_action::{fail, MacroCtx, Stop};
use crate::model::{ArmConfig, JointLimit};
use crate::rt_core::executor::{OwnerError, RtExecutorHandle};
use crate::rt_core::recorder::{
    RecorderAssembly, RecorderStartError, RecorderStopError, RecorderStopFence,
    RAW_SAMPLE_OP_ID_BIT, RECORDER_DISPATCH_DRAIN_BOUND,
};
use crate::rt_core::reply_router::{AckCommitGuard, ExternalDestinationPolicy, WsWireAckTracker};
use crate::rt_core::requests::actions::{ActionSnapshot, BeginMacroSpec, FinishState, HeldUpdate, MacroKind};
use crate::rt_core::session::SessionId;
use crate::supervisor::{ArmError, ArmSupervisor};

use super::admission::{prepare_from_snapshot, IdentifyPlan};
use super::capture::audit_capture_with_max_rx_age;
use super::fit::{fit_joint, JointFitInput};
use super::preview::build_report_and_preview;
use super::types::{
    JointIdStatus, SegmentKind, ServoIdentificationReport, TrialSegment,
    CODE_FEEDBACK_CAPTURE_INCOMPLETE, MIN_SETTLE_S, PROPOSAL_TTL_S,
};

const SERVO_ID_TIMEOUT: &str = "SERVO_ID_TIMEOUT";
const SAFETY_POLL: Duration = Duration::from_millis(4);
const ABORT_STATIONARY_TIMEOUT: Duration = Duration::from_secs(2);
const DEFAULT_STATIONARY_VEL_RAD_S: f32 = 0.05;

static NEXT_RECORDER_OP_ID: AtomicU64 = AtomicU64::new(0x5349_0000_0000_0001);

fn next_raw_op_id() -> u64 {
    NEXT_RECORDER_OP_ID.fetch_add(1, Ordering::Relaxed) | RAW_SAMPLE_OP_ID_BIT
}

fn is_safety_abort(stop: &Stop) -> bool {
    matches!(
        stop,
        Stop::Fail(code, _)
            if matches!(
                code.as_str(),
                "TRACKING_ERROR"
                    | "OFF_AXIS_MOTION"
                    | "FEEDBACK_STALE"
                    | "SAFETY_STOPPED"
                    | "COLLISION_HOLD"
                    | "INTERNAL_FAULT"
                    | "HARDWARE_FAULT"
                    | "SERVO_ID_TIMEOUT"
            )
    )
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

    // Clear any latched safety-abort inspection requirement only after a valid run is admitted.
    if plan.inspected {
        sup.servo_id_proposals().clear_safety_abort();
    }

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

fn current_measured_positions(sup: &ArmSupervisor, fallback: &[f32]) -> Vec<f32> {
    sup.hub()
        .latest()
        .map(|s| s.rt.positions.clone())
        .filter(|p| p.len() >= fallback.len())
        .unwrap_or_else(|| fallback.to_vec())
}

fn current_release_seq(sup: &ArmSupervisor) -> u64 {
    sup.hub()
        .latest()
        .map_or(0, |s| s.rt.owner.control_release_seq)
}

fn check_live_safety(
    sup: &ArmSupervisor,
    active_joint: usize,
    arm_joints: &[usize],
    trial_measured_start: &[f32],
    max_fb_age: Duration,
    max_track_err: f32,
    off_axis_tol: f32,
) -> Result<(), Stop> {
    let Some(snap) = sup.hub().latest() else {
        return Err(fail("FEEDBACK_STALE", "no published snapshot available"));
    };
    let owner = &snap.rt.owner;
    if snap.obs.safety_state.is_stopped() || !owner.is_torqued {
        return Err(fail(
            "SAFETY_STOPPED",
            "arm stopped or disarmed during identification",
        ));
    }
    if owner.collision_hold {
        return Err(fail(
            "COLLISION_HOLD",
            "collision guard tripped during identification",
        ));
    }
    if !owner.feedback_valid {
        return Err(fail(
            "FEEDBACK_STALE",
            "feedback became invalid during identification",
        ));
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
        } else {
            // Compare each idle axis's measured position against its measured position at trial start.
            let ref_meas = trial_measured_start.get(j).copied().unwrap_or(meas);
            if (meas - ref_meas).abs() > off_axis_tol {
                return Err(fail(
                    "OFF_AXIS_MOTION",
                    format!(
                        "inactive joint {} moved {:.4} rad from trial start (limit {:.4} rad) while exciting joint {}",
                        j + 1,
                        (meas - ref_meas).abs(),
                        off_axis_tol,
                        active_joint + 1
                    ),
                ));
            }
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
async fn monitor_safety_loop(
    ctx: &MacroCtx,
    active_joint: usize,
    arm_joints: &[usize],
    trial_measured_start: &[f32],
    max_fb_age: Duration,
    max_track_err: f32,
    off_axis_tol: f32,
    assembly: &RecorderAssembly,
) -> Stop {
    loop {
        tokio::time::sleep(SAFETY_POLL).await;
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
            trial_measured_start,
            max_fb_age,
            max_track_err,
            off_axis_tol,
        ) {
            return stop;
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn settle_monitored(
    ctx: &MacroCtx,
    duration_s: f64,
    active_joint: usize,
    arm_joints: &[usize],
    trial_measured_start: &[f32],
    max_fb_age: Duration,
    max_track_err: f32,
    off_axis_tol: f32,
    assembly: &RecorderAssembly,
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
            trial_measured_start,
            max_fb_age,
            max_track_err,
            off_axis_tol,
        )?;
        tokio::time::sleep(SAFETY_POLL).await;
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
    trial_measured_start: &[f32],
    max_fb_age: Duration,
    max_track_err: f32,
    off_axis_tol: f32,
    assembly: &RecorderAssembly,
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
            trial_measured_start,
            max_fb_age,
            max_track_err,
            off_axis_tol,
            assembly,
        ) => {
            Err(stop)
        }
    }
}

async fn wait_until_stationary(
    sup: &ArmSupervisor,
    arm_joints: &[usize],
    config: &ArmConfig,
    timeout: Duration,
) {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if let Some(snap) = sup.hub().latest() {
            let no_motion = !snap.rt.owner.motion_active;
            let all_still = arm_joints.iter().all(|&j| {
                let vel = snap.rt.velocities.get(j).copied().unwrap_or(0.0);
                let bound = config
                    .resting_pose
                    .as_ref()
                    .map_or(DEFAULT_STATIONARY_VEL_RAD_S, |rp| rp.max_velocity_of(j));
                vel.is_finite() && vel.abs() <= bound
            });
            if no_motion && all_still {
                return;
            }
        }
        tokio::time::sleep(SAFETY_POLL).await;
    }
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

async fn run_segment_with_settle(
    ctx: &MacroCtx,
    plan: &IdentifyPlan,
    arm_joints: &[usize],
    assembly: &RecorderAssembly,
    joint: usize,
    kind: SegmentKind,
    repeat: u32,
    phase: &str,
    target: Vec<f32>,
    limits: Vec<JointLimit>,
    settle_s: f64,
    baseline_rad: f64,
    target_rad: f64,
    trial_measured_start: &[f32],
    segments: &mut Vec<TrialSegment>,
) -> Result<(), Stop> {
    let start_seq = current_release_seq(&ctx.sup);
    run_monitored_joint_child(
        ctx,
        phase,
        target,
        limits,
        plan.identity.profile_revision,
        plan.identity.calibration_revision,
        joint,
        arm_joints,
        trial_measured_start,
        plan.max_feedback_age,
        plan.max_tracking_error_rad,
        plan.off_axis_tol_rad,
        assembly,
    )
    .await?;
    settle_monitored(
        ctx,
        settle_s,
        joint,
        arm_joints,
        trial_measured_start,
        plan.max_feedback_age,
        plan.max_tracking_error_rad,
        plan.off_axis_tol_rad,
        assembly,
    )
    .await?;
    let end_seq = current_release_seq(&ctx.sup);
    segments.push(TrialSegment {
        joint,
        kind,
        repeat,
        baseline_rad,
        target_rad,
        start_release_seq: start_seq,
        end_release_seq: end_seq,
    });
    Ok(())
}

async fn run_identify(ctx: Arc<MacroCtx>, handle: RtExecutorHandle, plan: IdentifyPlan) {
    let arm_joints = plan.config.arm_joint_indices();
    let hz = plan.config.control_frequency_hz.max(1);
    let tick_period_s = 1.0 / f64::from(hz);
    let max_frames = ((plan.deadline_s + 10.0) * f64::from(hz)).ceil() as usize + 64;
    let op_id = next_raw_op_id();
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
        let trial_measured_start = current_measured_positions(&ctx.sup, &plan.baseline);

        // Signed step trials (+amp, return, -amp, return) x step_repeats.
        for rep in 0..plan.step_repeats {
            for (kind, sign) in [
                (SegmentKind::StepPos, 1.0f64),
                (SegmentKind::StepNeg, -1.0f64),
            ] {
                let mut target = plan.baseline.clone();
                let target_q = baseline_q + sign * plan.step_amplitude_rad;
                target[joint] = target_q as f32;

                let phase_name = format!(
                    "j{}_step_{}_{}",
                    joint + 1,
                    if sign > 0.0 { "pos" } else { "neg" },
                    rep + 1
                );
                if let Err(stop) = run_segment_with_settle(
                    &ctx,
                    &plan,
                    &arm_joints,
                    &assembly,
                    joint,
                    kind,
                    rep,
                    &phase_name,
                    target,
                    plan.step_limits.clone(),
                    plan.settle_s,
                    baseline_q,
                    target_q,
                    &trial_measured_start,
                    &mut segments,
                )
                .await
                {
                    exec_outcome = Err(stop);
                    break 'outer;
                }

                // Healthy-path return to baseline between trials.
                let ret_phase = format!("j{}_ret_{}", joint + 1, rep + 1);
                if let Err(stop) = run_segment_with_settle(
                    &ctx,
                    &plan,
                    &arm_joints,
                    &assembly,
                    joint,
                    SegmentKind::Return,
                    rep,
                    &ret_phase,
                    plan.baseline.clone(),
                    plan.step_limits.clone(),
                    (plan.settle_s * 0.5).max(MIN_SETTLE_S),
                    target_q,
                    baseline_q,
                    &trial_measured_start,
                    &mut segments,
                )
                .await
                {
                    exec_outcome = Err(stop);
                    break 'outer;
                }
            }
        }

        // Short bidirectional ramp (+ramp_amp -> -ramp_amp -> baseline) within the same envelope.
        let mut ramp_pos_target = plan.baseline.clone();
        ramp_pos_target[joint] = (baseline_q + plan.ramp_amplitude_rad) as f32;
        if let Err(stop) = run_segment_with_settle(
            &ctx,
            &plan,
            &arm_joints,
            &assembly,
            joint,
            SegmentKind::RampPos,
            0,
            &format!("j{}_ramp_pos", joint + 1),
            ramp_pos_target,
            plan.ramp_limits.clone(),
            MIN_SETTLE_S,
            baseline_q,
            baseline_q + plan.ramp_amplitude_rad,
            &trial_measured_start,
            &mut segments,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }

        let mut ramp_neg_target = plan.baseline.clone();
        ramp_neg_target[joint] = (baseline_q - plan.ramp_amplitude_rad) as f32;
        if let Err(stop) = run_segment_with_settle(
            &ctx,
            &plan,
            &arm_joints,
            &assembly,
            joint,
            SegmentKind::RampNeg,
            0,
            &format!("j{}_ramp_neg", joint + 1),
            ramp_neg_target,
            plan.ramp_limits.clone(),
            MIN_SETTLE_S,
            baseline_q + plan.ramp_amplitude_rad,
            baseline_q - plan.ramp_amplitude_rad,
            &trial_measured_start,
            &mut segments,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }

        if let Err(stop) = run_segment_with_settle(
            &ctx,
            &plan,
            &arm_joints,
            &assembly,
            joint,
            SegmentKind::Return,
            plan.step_repeats,
            &format!("j{}_ramp_ret", joint + 1),
            plan.baseline.clone(),
            plan.step_limits.clone(),
            MIN_SETTLE_S,
            baseline_q - plan.ramp_amplitude_rad,
            baseline_q,
            &trial_measured_start,
            &mut segments,
        )
        .await
        {
            exec_outcome = Err(stop);
            break 'outer;
        }
    }

    // Finding 1: On abort or cancellation, stop/hold the running child IMMEDIATELY (same owner
    // transition as stop via `ctx.finish` -> `quiesce_macro_children_rt`), wait until stationary,
    // then stop/discard the recorder. Do NOT run any fit or generate any proposal.
    if let Err(stop) = exec_outcome {
        let abort_reason = match &stop {
            Stop::Cancelled => "CANCELLED".to_string(),
            Stop::Fail(code, msg) => format!("{code}: {msg}"),
        };
        if is_safety_abort(&stop) {
            ctx.sup
                .servo_id_proposals()
                .latch_safety_abort(abort_reason.clone());
        }
        let diag_report = ServoIdentificationReport {
            complete: false,
            abort_reason: Some(abort_reason),
            capture_complete: false,
            sequence_unverified: false,
            dropped_samples: 0,
            coalesced_axes: Vec::new(),
            tick_period_s,
            joints: Vec::new(),
            lag_validation_error: None,
            proposal: None,
        };
        if let Ok(val) = serde_json::to_value(&diag_report) {
            ctx.sup.record_action_measurement(ctx.id, val).await;
        }
        match stop {
            Stop::Cancelled => {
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
            Stop::Fail(code, msg) => {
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
        wait_until_stationary(&ctx.sup, &arm_joints, &plan.config, ABORT_STATIONARY_TIMEOUT).await;
        let _ = stop_recorder_and_collect(&handle, op_id, session_id, "identify_abort", 0).await;
        return;
    }

    // Healthy completion: stop recorder, collect raw samples, audit + fit off-thread.
    let (samples, dropped) =
        stop_recorder_and_collect(&handle, op_id, session_id, "identify_done", 0).await;

    let plan_for_fit = plan.clone();
    let report: ServoIdentificationReport = tokio::task::spawn_blocking(move || {
        let audit = audit_capture_with_max_rx_age(
            &samples,
            dropped,
            &plan_for_fit.joints,
            tick_period_s,
            plan_for_fit.max_feedback_age.as_secs_f64(),
        );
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
            true,
            None,
        )
    })
    .await
    .unwrap_or_else(|e| ServoIdentificationReport {
        complete: false,
        abort_reason: Some(format!("INTERNAL: fit worker panicked: {e}")),
        capture_complete: false,
        sequence_unverified: true,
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

    if report.proposal.is_some() {
        ctx.finish(
            FinishState::Done,
            None,
            None,
            None,
            None,
            HeldUpdate::Unchanged,
        )
        .await;
    } else {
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
}
