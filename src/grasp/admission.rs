use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::Value;

use crate::api::rest::ApiError;
use crate::supervisor::{ArmError, ArmSupervisor, SupervisorInner};

use super::{expected_duration, plan, preflight, prepare, run, DetectionSource, PlannedGrasp};

/// Build the A7 [`BeginMacroSpec`] for a planned `grasp` macro (shared by Legacy and RT Executor).
/// For `strategy: "adaptive"`, builds P's [`crate::grasp_select::SelectedGraspMacro`] directly
/// from the authoritative [`crate::grasp_select::AdaptiveRoute`].
pub fn begin_macro_spec(
    planned: &PlannedGrasp,
    prepared_boot: crate::rt_core::broker::BootId,
    dof: usize,
    gripper_idx: Option<usize>,
    deadline: Instant,
) -> Result<crate::rt_core::requests::actions::BeginMacroSpec, ArmError> {
    if let Some(pa) = &planned.adaptive {
        let m = pa
            .route
            .into_selected_macro(
                prepared_boot,
                &pa.start_positions,
                deadline,
                planned.request.tag.as_deref(),
                planned.request.task.as_deref(),
                pa.revisions,
                0,
            )
            .map_err(|code| ArmError::Detailed {
                status: 400,
                code: code.into(),
                message: format!("[begin] failed to construct adaptive BeginMacroSpec: {code}"),
                details: Box::new(serde_json::json!({
                    "failing_phase": "begin",
                    "outcome": "infeasible",
                })),
            })?;
        return Ok(m.begin);
    }
    use crate::rt_core::requests::actions::{BeginMacroSpec, MacroKind};
    let mut start = vec![0.0f32; dof];
    let arm_dof = planned.input.arm.arm_dof().min(dof).min(6);
    for (i, dst) in start.iter_mut().take(arm_dof).enumerate() {
        *dst = planned.input.q0[i] as f32;
    }
    if let Some(g) = gripper_idx.filter(|&g| g < dof) {
        start[g] = planned.input.j7;
    }
    let mut spec = BeginMacroSpec::new(MacroKind::Grasp, prepared_boot);
    if let Ok(s) = spec.with_start(&start) {
        spec = s;
    }
    spec.check_workspace_revision = true;
    spec.macro_deadline = Some(deadline);
    spec.timeout_code = crate::safety::BoundedText::new("GRASP_TIMEOUT");
    if let Some(tag) = planned.request.tag.as_deref() {
        spec.tag = crate::model::HolderLabel::new(tag);
    }
    if let Some(task) = planned.request.task.as_deref() {
        spec.task = crate::model::HolderLabel::new(task);
    }
    Ok(spec)
}

/// Attach selection telemetry to a post-selection refusal error and emit its single INFO log.
fn finish_refusal(planned: &mut PlannedGrasp, err: ArmError) -> ArmError {
    match planned.selection_telemetry.take() {
        Some(st) => st.attach_to_error(err),
        None => err,
    }
}

/// Begin a planned grasp under a short write lock through the single owner-side
/// [`crate::rt_core::requests::actions::install_begin_macro`] function and spawn its orchestrator.
/// Returns (action id, expected duration).
pub fn begin_with_stamp(
    inner: &mut SupervisorInner,
    stamp: crate::supervisor::AdmissionStamp,
    supervisor: &Arc<ArmSupervisor>,
    source: Arc<dyn DetectionSource>,
    mut planned: PlannedGrasp,
) -> Result<(u64, f64), ArmError> {
    use crate::rt_core::requests::actions::{
        ActionStamp, OwnerCheckCtx, DEFAULT_ACTION_DEADLINE,
    };
    let deadline = Instant::now() + Duration::from_secs_f64(planned.request.setup.timeout_s);
    let spec = match begin_macro_spec(
        &planned,
        inner.boot_id,
        inner.config.dof,
        inner.config.gripper_index(),
        deadline,
    ) {
        Ok(s) => s,
        Err(e) => return Err(finish_refusal(&mut planned, e)),
    };
    let adaptive_rev = planned.adaptive.as_ref().map(|pa| pa.revisions);
    let action_stamp = ActionStamp {
        arm: inner.core.id(),
        boot: inner.boot_id,
        admission: stamp,
        config_revision: adaptive_rev.map_or(planned.input.workspace_revision, |r| r.workspace_revision),
        calibration_revision: adaptive_rev.map(|r| r.calibration_revision),
        poses_revision: None,
        sequences_revision: None,
        grasp_setup_revision: adaptive_rev.map(|r| r.grasp_setup_revision),
        gripper_calib_revision: adaptive_rev.map(|r| r.gripper_calib_revision),
        power_budget_revision: adaptive_rev.map(|r| r.power_budget_revision),
        parent_generation: 0,
        deadline: Instant::now() + DEFAULT_ACTION_DEADLINE,
    };
    let vision_guard = if planned.mode.as_ref().is_some_and(Result::is_err) {
        crate::vision_detector::vision_action_in_flight()
    } else {
        match crate::vision_detector::try_begin_vision_action() {
            Ok(g) => g,
            Err(e) => return Err(finish_refusal(&mut planned, e)),
        }
    };
    let owner_ctx = OwnerCheckCtx::for_legacy(inner);
    let initial_meas = planned
        .selection_telemetry
        .as_mut()
        .and_then(crate::grasp::SelectionTelemetry::take_prebuilt_measurement);
    let id = match crate::rt_core::requests::actions::install_begin_macro_with_measurement(
        inner,
        &action_stamp,
        &owner_ctx,
        &spec,
        planned.request.tag.clone(),
        planned.request.task.clone(),
        initial_meas,
    )
    .map_err(|r| r.into_arm_error(inner))
    {
        Ok(id) => id,
        Err(e) => return Err(finish_refusal(&mut planned, e)),
    };
    let duration = if planned.adaptive.is_some() || planned.tool_tilt_deg > 0.0 {
        expected_duration(&planned)
    } else {
        expected_duration(&planned)
            + inner.approach_estimate_s("grasp_final", planned.request.approach)
    };
    spawn_with_deadline_guarded(supervisor.clone(), source, id, planned, stamp, deadline, vision_guard);
    Ok((id, duration))
}

/// Begin a planned grasp under the write lock: the action record (with its `task`) and the
/// orchestrator. Returns (action id, expected duration).
pub fn begin(admitted: crate::supervisor::Admitted<'_>, supervisor: &Arc<ArmSupervisor>, source: Arc<dyn DetectionSource>, mut planned: PlannedGrasp) -> Result<(u64, f64), ArmError> {
    let deadline = Instant::now() + Duration::from_secs_f64(planned.request.setup.timeout_s);
    let (inner, proof) = match admitted.consume() {
        Ok(pair) => pair,
        Err(e) => return Err(finish_refusal(&mut planned, e.into())),
    };
    let vision_guard = if planned.mode.as_ref().is_some_and(Result::is_err) {
        crate::vision_detector::vision_action_in_flight()
    } else {
        match crate::vision_detector::try_begin_vision_action() {
            Ok(g) => g,
            Err(e) => return Err(finish_refusal(&mut planned, e)),
        }
    };
    if planned.adaptive.is_some() {
        inner.j7_admitted_stamp = None;
    }
    let stamp = proof.stamp();
    let spec = match begin_macro_spec(
        &planned,
        inner.boot_id,
        inner.config.dof,
        inner.config.gripper_index(),
        deadline,
    ) {
        Ok(s) => s,
        Err(e) => return Err(finish_refusal(&mut planned, e)),
    };
    let duration = if planned.adaptive.is_some() || planned.tool_tilt_deg > 0.0 {
        expected_duration(&planned)
    } else {
        expected_duration(&planned) + inner.approach_estimate_s("grasp_final", planned.request.approach)
    };
    let ws_rev = planned
        .adaptive
        .as_ref()
        .map_or(planned.input.workspace_revision, |pa| pa.revisions.workspace_revision);
    let initial_meas = planned
        .selection_telemetry
        .as_mut()
        .and_then(crate::grasp::SelectionTelemetry::take_prebuilt_measurement);
    let id = match crate::rt_core::requests::actions::install_begin_macro_with_proof_and_measurement(
        inner,
        &proof,
        &spec,
        Some(ws_rev),
        planned.request.tag.clone(),
        planned.request.task.clone(),
        initial_meas,
    ) {
        Ok(id) => id,
        Err(e) => return Err(finish_refusal(&mut planned, e)),
    };
    spawn_with_deadline_guarded(supervisor.clone(), source, id, planned, stamp, deadline, vision_guard);
    Ok((id, duration))
}

/// Start a grasp (tests, in-process agents): caller passes the `AdmissionStamp` captured at
/// admission (never re-sampled internally). Prepares, plans, runs task preflight, validates
/// `stamp` under the owner lock through [`begin_with_stamp`], and spawns the orchestrator.
/// Returns (action id, expected duration).
pub async fn start(supervisor: &Arc<ArmSupervisor>, stamp: crate::supervisor::AdmissionStamp, source: Arc<dyn DetectionSource>, body: &Value) -> Result<(u64, f64), ApiError> {
    let mut pending = {
        let inner = supervisor.inner().read().await;
        prepare(&inner, body, stamp.estop_epoch)?
    };
    pending.log_ctx.admission_request_id = Some(stamp.request_id);
    pending.log_ctx.connection_id = Some(stamp.connection_id);
    let mut planned = tokio::task::spawn_blocking(move || plan(pending)).await
        .map_err(|e| ArmError::Internal(format!("planner task failed: {e}")))??;
    preflight(source.as_ref(), &mut planned).await?;
    let res = {
        let mut inner = supervisor.inner().write().await;
        begin_with_stamp(&mut inner, stamp, supervisor, source, planned)
    };
    Ok(res?)
}

/// Production broker-to-worker handoff for `grasp` on `OWNER_EXECUTOR` (A7 / P-F1):
/// submits `BeginMacro` carrying the caller's original `AdmissionStamp` and exact absolute
/// `deadline`, then spawns the orchestrator with the accepted parent `ActionId`, original
/// `stamp`, and exact `deadline` (0 `SupervisorLock`).
pub async fn begin_executor(
    supervisor: &Arc<ArmSupervisor>,
    stamp: crate::supervisor::AdmissionStamp,
    source: Arc<dyn DetectionSource>,
    planned: PlannedGrasp,
) -> Result<(u64, f64), ArmError> {
    let ((id, duration), guard) = begin_executor_inner(
        supervisor,
        stamp,
        source,
        planned,
        crate::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOrGlobal,
        false,
        None,
    )
    .await?;
    let _ = guard.confirm_enqueued();
    Ok((id, duration))
}

/// WebSocket-bound `grasp` executor handoff returning the RAII [`AckCommitGuard`] so the WS
/// worker confirms wire-ACK enqueue strictly after `ordinary_tx` accepts `command_ack`.
pub(crate) async fn begin_executor_ws(
    supervisor: &Arc<ArmSupervisor>,
    stamp: crate::supervisor::AdmissionStamp,
    source: Arc<dyn DetectionSource>,
    planned: PlannedGrasp,
    wire_tracker: Arc<crate::rt_core::reply_router::WsWireAckTracker>,
) -> Result<((u64, f64), crate::rt_core::reply_router::AckCommitGuard), ArmError> {
    begin_executor_inner(
        supervisor,
        stamp,
        source,
        planned,
        crate::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOnly,
        true,
        Some(wire_tracker),
    )
    .await
}

async fn begin_executor_inner(
    supervisor: &Arc<ArmSupervisor>,
    stamp: crate::supervisor::AdmissionStamp,
    source: Arc<dyn DetectionSource>,
    mut planned: PlannedGrasp,
    policy: crate::rt_core::reply_router::ExternalDestinationPolicy,
    require_ack_commit: bool,
    wire_tracker: Option<Arc<crate::rt_core::reply_router::WsWireAckTracker>>,
) -> Result<((u64, f64), crate::rt_core::reply_router::AckCommitGuard), ArmError> {
    use crate::rt_core::requests::actions::{ActionStamp, DEFAULT_ACTION_DEADLINE};
    let handle = match supervisor.executor_handle() {
        Some(h) => h,
        None => {
            return Err(finish_refusal(
                &mut planned,
                ArmError::Rejected {
                    status: 503,
                    code: "EXECUTOR_UNAVAILABLE".into(),
                    message: "RT executor is not active".into(),
                },
            ));
        }
    };
    let boot = handle.boot();
    let arm = supervisor
        .hub()
        .latest()
        .map_or(crate::rt_core::ids::ArmId::LOCAL, |s| s.rt.owner.arm);
    let now = Instant::now();
    let deadline = now + Duration::from_secs_f64(planned.request.setup.timeout_s);
    let (dof, gripper_idx) = supervisor
        .hub()
        .prep_env()
        .map_or((planned.input.limits.len(), planned.input.limits.len().checked_sub(1)), |e| {
            (e.config.dof, e.config.gripper_index())
        });
    let mut spec = match begin_macro_spec(&planned, boot, dof, gripper_idx, deadline) {
        Ok(s) => s,
        Err(e) => return Err(finish_refusal(&mut planned, e)),
    };
    spec.admission_request_id = stamp.request_id;
    let adaptive_rev = planned.adaptive.as_ref().map(|pa| pa.revisions);
    let action_stamp = ActionStamp {
        arm,
        boot,
        admission: stamp,
        config_revision: adaptive_rev.map_or(planned.input.workspace_revision, |r| r.workspace_revision),
        calibration_revision: adaptive_rev.map(|r| r.calibration_revision),
        poses_revision: None,
        sequences_revision: None,
        grasp_setup_revision: adaptive_rev.map(|r| r.grasp_setup_revision),
        gripper_calib_revision: adaptive_rev.map(|r| r.gripper_calib_revision),
        power_budget_revision: adaptive_rev.map(|r| r.power_budget_revision),
        parent_generation: 0,
        deadline: now + DEFAULT_ACTION_DEADLINE,
    };
    let vision_guard = if planned.mode.as_ref().is_some_and(Result::is_err) {
        crate::vision_detector::vision_action_in_flight()
    } else {
        match crate::vision_detector::begin_vision_action(source.as_ref()).await {
            Ok(g) => g,
            Err(e) => return Err(finish_refusal(&mut planned, e)),
        }
    };
    let pending_meas = planned
        .selection_telemetry
        .as_mut()
        .and_then(crate::grasp::SelectionTelemetry::take_prebuilt_measurement)
        .map(|val| supervisor.hub().stage_request_measurement(spec.admission_request_id, val));
    let (id, _req_id, ack_guard) = match crate::macro_action::begin_macro_executor_with_barrier(
        supervisor,
        &action_stamp,
        spec,
        action_stamp.deadline,
        policy,
        require_ack_commit,
        wire_tracker,
    )
    .await
    {
        Ok(res) => res,
        Err(e) => {
            drop(pending_meas);
            return Err(finish_refusal(&mut planned, e));
        }
    };
    #[cfg(any(test, feature = "testing"))]
    maybe_pause_after_executor_admit(spec.admission_request_id).await;
    if let Some(pm) = pending_meas {
        pm.commit(id);
    }
    if let Some(mut st) = planned.selection_telemetry.take() {
        st.log_once(Some(id));
    }
    let duration = if planned.adaptive.is_some() || planned.tool_tilt_deg > 0.0 {
        expected_duration(&planned)
    } else {
        let approach_extra = supervisor
            .hub()
            .prep_env()
            .and_then(|env| env.approach_plan("grasp_final", planned.request.approach).ok())
            .map_or(0.0, |p| {
                (1.875 * f64::from(p.policy.delta_rad()) / f64::from(p.policy.speed_rad_s))
                    .max(crate::backlash::MIN_SEGMENT_S)
                    + 0.5
            });
        expected_duration(&planned) + approach_extra
    };
    spawn_with_deadline_guarded(supervisor.clone(), source, id, planned, stamp, deadline, vision_guard);
    Ok(((id, duration), ack_guard))
}

/// Spawn the orchestrator for an action begun with `SupervisorInner::begin_macro(stamp, "grasp", ..)`.
pub fn spawn(supervisor: Arc<ArmSupervisor>, source: Arc<dyn DetectionSource>, id: u64, planned: PlannedGrasp, stamp: crate::supervisor::AdmissionStamp) {
    let deadline = Instant::now() + Duration::from_secs_f64(planned.request.setup.timeout_s);
    spawn_with_deadline(supervisor, source, id, planned, stamp, deadline);
}

/// Spawn the `grasp` orchestrator with an explicit pre-committed `deadline` (broker handoff).
pub fn spawn_with_deadline(
    supervisor: Arc<ArmSupervisor>,
    source: Arc<dyn DetectionSource>,
    id: u64,
    planned: PlannedGrasp,
    stamp: crate::supervisor::AdmissionStamp,
    deadline: Instant,
) {
    let vision_guard = crate::vision_detector::vision_action_in_flight();
    spawn_with_deadline_guarded(supervisor, source, id, planned, stamp, deadline, vision_guard);
}

fn spawn_with_deadline_guarded(
    supervisor: Arc<ArmSupervisor>,
    source: Arc<dyn DetectionSource>,
    id: u64,
    mut planned: PlannedGrasp,
    stamp: crate::supervisor::AdmissionStamp,
    deadline: Instant,
    vision_guard: crate::vision_detector::VisionActionGuard,
) {
    tokio::spawn(async move {
        let _vision_guard = vision_guard;
        if let Some(mut st) = planned.selection_telemetry.take() {
            st.log_once(Some(id));
            if let Some(val) = st.take_prebuilt_measurement() {
                supervisor.record_action_measurement(id, val).await;
            }
        }
        run(supervisor, source, id, planned, stamp, deadline).await;
    });
}

#[cfg(any(test, feature = "testing"))]
static EXECUTOR_ADMIT_PAUSE: std::sync::Mutex<
    Option<(u64, Arc<tokio::sync::Notify>, Arc<tokio::sync::Notify>)>,
> = std::sync::Mutex::new(None);

/// Test hook: pause `begin_executor_inner` right after RT `BeginMacro` ACK and before committing
/// the staged measurement sidecar, to deterministically exercise early Stop/E-stop terminal capture.
#[cfg(any(test, feature = "testing"))]
pub fn set_executor_admit_pause(
    admission_request_id: u64,
    entered: Arc<tokio::sync::Notify>,
    resume: Arc<tokio::sync::Notify>,
) {
    *EXECUTOR_ADMIT_PAUSE.lock().unwrap_or_else(|e| e.into_inner()) =
        Some((admission_request_id, entered, resume));
}

#[cfg(any(test, feature = "testing"))]
async fn maybe_pause_after_executor_admit(admission_request_id: u64) {
    let hook = {
        let mut g = EXECUTOR_ADMIT_PAUSE.lock().unwrap_or_else(|e| e.into_inner());
        if g.as_ref().is_some_and(|(id, _, _)| *id == admission_request_id) {
            g.take().map(|(_, entered, resume)| (entered, resume))
        } else {
            None
        }
    };
    if let Some((entered, resume)) = hook {
        entered.notify_one();
        resume.notified().await;
    }
}
