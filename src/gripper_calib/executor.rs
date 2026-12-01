//! Owner-side stroke state for the executor calibration macro.

use std::future::Future;

use crate::gripper_baseline::MoveRecord;
use crate::supervisor::SupervisorInner;

/// One completed calibration stroke, sampled on the tick that ended the move.
#[derive(Debug, Clone)]
pub struct CalibrationStroke {
    pub child_seq: u32,
    pub record: MoveRecord,
    pub planned_speed_rad_s: f64,
    pub end_measured_rad: f32,
}

impl PartialEq for CalibrationStroke {
    fn eq(&self, other: &Self) -> bool {
        self.child_seq == other.child_seq
            && self.planned_speed_rad_s == other.planned_speed_rad_s
            && self.end_measured_rad == other.end_measured_rad
            && self.record.direction == other.record.direction
            && self.record.start_rad == other.record.start_rad
            && self.record.end_rad == other.record.end_rad
            && self.record.calibration == other.record.calibration
            && self.record.samples.as_slice() == other.record.samples.as_slice()
    }
}

/// At most one stroke can await pickup before the next child is installed.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct CalibrationRun {
    pub(crate) stroke: Option<CalibrationStroke>,
    taken: u32,
    pub(crate) revisions: (u64, u64),
    candidate: Option<Box<CalibrationCandidate>>,
    pub(crate) finish: Option<(crate::rt_core::requests::actions::ActionStamp, bool)>,
}

pub(crate) const MOVE_SAMPLES_SPARE_LIMIT: usize = crate::supervisor::GRIPPER_BASELINE_PENDING_MAX + 2;

impl SupervisorInner {
    /// The spare pool has one reserved slot for a sample returned after a maintenance refill.
    /// Only the active gripper motion can produce a completed record. Its next sample must
    /// borrow from this same pool, so two excess samples cannot accumulate.
    pub(crate) fn recycle_or_retire_move_samples(&mut self, mut samples: MoveSamples) {
        samples.reset();
        debug_assert!(self.move_samples_spares.len() <= MOVE_SAMPLES_SPARE_LIMIT);
        debug_assert!(self.move_samples_spares.capacity() > MOVE_SAMPLES_SPARE_LIMIT);
        self.move_samples_spares.push(samples);
    }

    pub(crate) fn refill_move_samples_spares(&mut self, fresh: &mut Vec<MoveSamples>) {
        if self.move_samples_spares.len() > MOVE_SAMPLES_SPARE_LIMIT {
            if fresh.len() < fresh.capacity() {
                fresh.push(self.move_samples_spares.pop().unwrap());
            } else if let Some(incoming) = fresh.last_mut() {
                // A full reply can exchange a sample. The replacement stays in the reserved slot.
                std::mem::swap(incoming, self.move_samples_spares.last_mut().unwrap());
            }
            return;
        }
        while self.move_samples_spares.len() < MOVE_SAMPLES_SPARE_LIMIT {
            let Some(samples) = fresh.pop() else { break; };
            self.move_samples_spares.push(samples);
        }
    }

    pub(crate) fn record_executor_calibration_stroke(
        &mut self,
        action: Option<u64>,
        record: MoveRecord,
        planned_speed_rad_s: f64,
        end_measured_rad: f32,
    ) {
        if let Some(run) = self.macro_run.as_mut().filter(|run| Some(run.id) == action) {
            if let Some(calibration) = run.calibration.as_mut().filter(|cal| cal.stroke.is_none()) {
                calibration.stroke = Some(CalibrationStroke {
                    child_seq: run.child.seq,
                    record,
                    planned_speed_rad_s,
                    end_measured_rad,
                });
                return;
            }
        }
        self.recycle_or_retire_move_samples(record.samples);
    }
}

/// Payload prepared by the worker. After installation it carries the displaced data
/// into the macro retirement queue.
#[derive(Debug, Clone)]
pub struct CalibrationCandidate {
    pub(crate) baseline: Option<crate::gripper_baseline::FreeTorqueBaseline>,
    pub(crate) expected_generation: u64,
    pub(crate) pending: Vec<MoveRecord>,
}

impl CalibrationCandidate {
    pub fn new(
        baseline: crate::gripper_baseline::FreeTorqueBaseline,
        expected_generation: u64,
    ) -> Self {
        Self {
            baseline: Some(baseline),
            expected_generation,
            pending: Vec::with_capacity(crate::supervisor::GRIPPER_BASELINE_PENDING_MAX),
        }
    }
}

impl PartialEq for CalibrationCandidate {
    fn eq(&self, other: &Self) -> bool {
        self.baseline == other.baseline && self.expected_generation == other.expected_generation
    }
}

impl SupervisorInner {
    pub(crate) fn take_executor_calibration_stroke(
        &mut self,
        action: u64,
        child_seq: u32,
    ) -> Option<CalibrationStroke> {
        let run = self.macro_run.as_mut().filter(|run| {
            run.id == action
                && !run.finishing
                && !run.stop_requested
                && run.child.seq == child_seq
                && matches!(run.sub, crate::macro_action::SubState::Done(_))
        })?;
        let calibration = run.calibration.as_mut()?;
        if !calibration
            .stroke
            .as_ref()
            .is_some_and(|stroke| stroke.child_seq == child_seq)
        {
            return None;
        }
        calibration.taken += 1;
        calibration.stroke.take()
    }

    pub(crate) fn stage_executor_calibration(
        &mut self,
        action: u64,
        candidate: Box<CalibrationCandidate>,
    ) -> Option<Box<CalibrationCandidate>> {
        let calibration = self
            .macro_run
            .as_mut()
            .filter(|run| run.id == action && !run.finishing && !run.stop_requested)
            .and_then(|run| run.calibration.as_mut());
        match calibration {
            Some(cal)
                if cal.candidate.is_none()
                    && cal.taken == super::CALIBRATION_STROKE_COUNT
                    && cal.stroke.is_none()
                    && self.gripper_baseline_generation == candidate.expected_generation =>
            {
                cal.candidate = Some(candidate);
                None
            }
            _ => Some(candidate),
        }
    }

    pub(crate) fn validate_executor_calibration_finish(
        &self,
        run: &crate::macro_action::MacroRun,
    ) -> Result<(), &'static str> {
        let Some(cal) = run.calibration.as_ref() else {
            return Ok(());
        };
        let candidate = cal.candidate.as_ref().ok_or("CALIBRATION_INCOMPLETE")?;
        if cal.revisions != (self.calibration_revision, self.gripper_calib_revision) {
            return Err("CALIBRATION_CHANGED");
        }
        if cal.taken != super::CALIBRATION_STROKE_COUNT
            || run.children != cal.taken
            || cal.stroke.is_some()
            || !matches!(run.sub, crate::macro_action::SubState::Done(_))
        {
            return Err("CALIBRATION_INCOMPLETE");
        }
        if self.gripper_baseline_generation != candidate.expected_generation {
            return Err("CALIBRATION_CHANGED");
        }
        Ok(())
    }

    pub(crate) fn commit_executor_calibration(&mut self, action: u64) -> Result<(), &'static str> {
        let Some(run) = self.macro_run.as_ref().filter(|run| run.id == action) else {
            return Ok(());
        };
        let Some(cal) = run.calibration.as_ref() else {
            return Ok(());
        };
        let (stamp, check_workspace) = cal.finish.ok_or("CALIBRATION_INCOMPLETE")?;
        crate::rt_core::requests::actions::recheck_calibration_finish(
            self,
            &stamp,
            check_workspace,
        )?;
        self.validate_executor_calibration_finish(run)?;
        let candidate = self
            .macro_run
            .as_mut()
            .unwrap()
            .calibration
            .as_mut()
            .unwrap()
            .candidate
            .as_mut()
            .unwrap();
        std::mem::swap(&mut self.gripper_baseline, &mut candidate.baseline);
        std::mem::swap(&mut self.gripper_baseline_pending, &mut candidate.pending);
        self.gripper_baseline_generation += 1;
        self.gripper_baseline_dirty = true;
        self.gripper_last_contact = None;
        Ok(())
    }
}

use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::gripper_baseline::{FreeTorqueBaseline, MoveSamples};
use crate::macro_action::{arm_fail, fail, ChildSpec, MacroCtx, Stop};
use crate::motion::{GripperCommand, MotionError};
use crate::rt_core::executor::{MaintenanceOp, MaintenanceResult, OwnerError, RtExecutorHandle};
use crate::rt_core::reply_router::{AckCommitGuard, ExternalDestinationPolicy, WsWireAckTracker};
use crate::rt_core::requests::actions::{
    self as req, ActionSnapshot, BeginMacroSpec, FinishState, HeldUpdate, MacroKind, StagedLearn,
};
use crate::supervisor::ArmSupervisor;
use crate::ArmError;

const CALIBRATION_TIMEOUT: &str = "CALIBRATION_TIMEOUT";

/// Starts the owner-routed calibration using the connection's command ACK barrier.
/// A successful terminal certifies the in-memory baseline. The persister writes it
/// asynchronously and retries failed writes. Shutdown before the write keeps the previous file.
pub async fn begin_calibration_executor_ws(
    sup: &Arc<ArmSupervisor>,
    snap: ActionSnapshot,
    tag: Option<String>,
    wire_tracker: Arc<WsWireAckTracker>,
) -> Result<((u64, f64), AckCommitGuard), ArmError> {
    begin_calibration_executor(sup, snap, tag, wire_tracker, async {}).await
}

#[cfg(feature = "testing")]
#[doc(hidden)]
pub async fn begin_calibration_executor_with_finish_gate(
    sup: &Arc<ArmSupervisor>,
    snap: ActionSnapshot,
    tag: Option<String>,
    wire_tracker: Arc<WsWireAckTracker>,
    before_finish: impl Future<Output = ()> + Send + 'static,
) -> Result<((u64, f64), AckCommitGuard), ArmError> {
    begin_calibration_executor(sup, snap, tag, wire_tracker, before_finish).await
}

async fn begin_calibration_executor(
    sup: &Arc<ArmSupervisor>,
    snap: ActionSnapshot,
    tag: Option<String>,
    wire_tracker: Arc<WsWireAckTracker>,
    before_finish: impl Future<Output = ()> + Send + 'static,
) -> Result<((u64, f64), AckCommitGuard), ArmError> {
    let config = &snap.env.config;
    let (Some(jaw), Some(policy)) = (config.gripper_index(), config.gripper_policy.as_ref()) else {
        return Err(MotionError::Unsupported(
            "Gripper calibration needs a profile with a gripper joint and policy".into(),
        )
        .into());
    };
    if !snap.env.has_torque_feedback {
        return Err(
            MotionError::Unsupported("Gripper calibration needs torque feedback".into()).into(),
        );
    }
    let handle = sup.executor_handle().ok_or(OwnerError::Stopped)?;
    let MaintenanceResult::BaselineGeneration(generation) = handle
        .call_maintenance_async(MaintenanceOp::BaselineGeneration)
        .await?
    else {
        return Err(OwnerError::Protocol.into());
    };
    let mut close_speed = policy.close_speed();
    let max_velocity = f64::from(config.limits[jaw].max_velocity);
    if max_velocity.is_finite() && max_velocity > 0.0 {
        close_speed = close_speed.min(max_velocity);
    }
    if let Some(cap) = snap.env.gripper_close_speed_limit {
        close_speed = close_speed.min(f64::from(cap));
    }
    let strokes = super::strokes(close_speed);
    let span = f64::from((policy.open_rad - policy.closed_rad).abs());
    let expected = strokes
        .iter()
        .map(|stroke| span * 0.95 / stroke.speed + 1.5)
        .sum();
    let baseline = FreeTorqueBaseline::new(
        policy.closed_rad,
        policy.open_rad,
        Some(config.active_tool.id.clone()),
        Some(config.active_tool.config_digest.clone()),
        snap.env.follower.clone(),
    );
    let plan = ExecutorCalibration {
        strokes,
        baseline,
        generation,
        closed_rad: policy.closed_rad,
        open_rad: policy.open_rad,
        limit_nm: policy
            .max_close_torque_nm
            .map_or(super::CALIBRATION_MAX_TORQUE_NM, |cap| {
                super::CALIBRATION_MAX_TORQUE_FRACTION * cap
            }),
        revisions: (
            snap.env.calibration_revision,
            snap.env.gripper_calib_revision,
        ),
    };
    let deadline = Instant::now() + Duration::from_secs(400);
    let mut spec = BeginMacroSpec::new(MacroKind::GripperCalibrate, snap.stamp.boot);
    spec.admission_request_id = snap.stamp.admission.request_id;
    spec.gripper_calib_revision = Some(plan.revisions.1);
    spec.calibration_revision = Some(plan.revisions.0);
    spec.macro_deadline = Some(deadline);
    spec.timeout_code = crate::safety::BoundedText::new(CALIBRATION_TIMEOUT);
    if let Some(tag) = tag {
        spec.tag = crate::model::HolderLabel::new(&tag);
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
    let ctx = Arc::new(MacroCtx {
        sup: Arc::clone(sup),
        id,
        stamp: snap.stamp.admission,
        deadline,
        phase_timeout_s: 40.0,
        timeout_code: CALIBRATION_TIMEOUT,
        timeout_message: "the gripper calibration did not finish within its time bound".into(),
    });
    spawn_worker(ctx, handle, plan, before_finish);
    Ok(((id, expected), ack_guard))
}

struct ExecutorCalibration {
    strokes: Vec<super::Stroke>,
    baseline: FreeTorqueBaseline,
    generation: u64,
    closed_rad: f32,
    open_rad: f32,
    limit_nm: f32,
    revisions: (u64, u64),
}

fn spawn_worker(
    ctx: Arc<MacroCtx>,
    handle: RtExecutorHandle,
    plan: ExecutorCalibration,
    before_finish: impl Future<Output = ()> + Send + 'static,
) {
    tokio::spawn(async move {
        let worker = tokio::spawn(run_strokes(Arc::clone(&ctx), handle, plan));
        let result = match worker.await {
            Ok(result) => result,
            Err(err) if err.is_cancelled() => Err(Stop::Cancelled),
            Err(err) => Err(fail(
                "INTERNAL",
                format!("calibration worker failed: {err}"),
            )),
        };
        let (state, code, message) = match result {
            Ok(()) => {
                before_finish.await;
                match ctx
                    .finish_fenced(
                        FinishState::Done,
                        None,
                        None,
                        None,
                        None,
                        HeldUpdate::Unchanged,
                        None,
                    )
                    .await
                {
                    Ok(()) => return,
                    Err(code) => (
                        FinishState::Failed,
                        Some(code.to_owned()),
                        Some("calibration commit was refused".into()),
                    ),
                }
            }
            Err(Stop::Cancelled) => (FinishState::Cancelled, None, None),
            Err(Stop::Fail(code, msg)) => (FinishState::Failed, Some(code), Some(msg)),
        };
        ctx.finish(
            state,
            code.as_deref(),
            message,
            None,
            None,
            HeldUpdate::Unchanged,
        )
        .await;
    });
}

async fn run_strokes(
    ctx: Arc<MacroCtx>,
    handle: RtExecutorHandle,
    mut plan: ExecutorCalibration,
) -> Result<(), Stop> {
    let count = plan.strokes.len();
    for (index, &stroke) in plan.strokes.iter().enumerate() {
        let n = index + 1;
        ctx.phase(&format!("stroke:{n}/{count}"), index as f32 / count as f32)
            .await?;
        let ticket = install_stroke(&ctx, stroke, plan.revisions).await?;
        match ctx.wait_child(ticket).await {
            Err(Stop::Fail(code, msg)) if code == "GRIPPER_TIMEOUT" => {
                return Err(fail(
                    "CALIBRATION_OBSTRUCTED",
                    format!("stroke {n}: {msg}; check that nothing is in or against the jaws"),
                ));
            }
            result => {
                result?;
            }
        }
        let response = handle
            .call_maintenance_async(MaintenanceOp::TakeCalibrationStroke {
                action: ctx.id,
                child_seq: ticket.child_seq,
                fresh_samples: vec![MoveSamples::default()],
            })
            .await
            .map_err(|e| arm_fail(e.into()))?;
        let MaintenanceResult::CalibrationStrokeTaken(response) = response else {
            return Err(fail("INTERNAL", "unexpected calibration stroke reply"));
        };
        let record =
            response.map_err(|code| fail(code, "calibration stroke pickup was refused"))?;
        let Some(record) = record else {
            return Err(fail("CALIBRATION_OBSTRUCTED", format!(
                "stroke {n}: no unloaded motion samples; check that nothing is in or against the jaws"
            )));
        };
        let target = plan.closed_rad + stroke.fraction as f32 * (plan.open_rad - plan.closed_rad);
        super::check_calibration_stroke(
            &mut plan.baseline,
            n,
            target,
            record.end_measured_rad,
            Some(&record.record),
            record.planned_speed_rad_s,
            plan.limit_nm,
        )?;
    }
    plan.baseline.ts = Some(
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs()),
    );
    let candidate = Box::new(CalibrationCandidate::new(plan.baseline, plan.generation));
    match handle
        .call_maintenance_async(MaintenanceOp::StageCalibrationBaseline {
            action: ctx.id,
            candidate,
        })
        .await
        .map_err(|e| arm_fail(e.into()))?
    {
        MaintenanceResult::CalibrationBaselineStaged(result) => {
            result.map_err(|code| fail(code, "calibration baseline staging was refused"))
        }
        _ => Err(fail("INTERNAL", "unexpected calibration baseline reply")),
    }
}

async fn install_stroke(
    ctx: &MacroCtx,
    stroke: super::Stroke,
    revisions: (u64, u64),
) -> Result<crate::macro_action::ChildTicket, Stop> {
    use crate::rt_core::broker::ActionId;
    let deadline = ctx
        .deadline
        .min(Instant::now() + req::DEFAULT_ACTION_DEADLINE);
    let snap = ctx.snapshot(deadline).await?;
    if (
        snap.env.calibration_revision,
        snap.env.gripper_calib_revision,
    ) != revisions
    {
        return Err(fail(
            "CALIBRATION_CHANGED",
            "gripper calibration configuration changed",
        ));
    }
    let state = snap.owner.macro_state;
    let child_seq = (state.active_id == ctx.id && state.alive)
        .then(|| state.child_seq.checked_add(1))
        .flatten()
        .ok_or(Stop::Cancelled)?;
    let ticket = crate::macro_action::ChildTicket {
        parent: ActionId(ctx.id),
        child_seq,
    };
    let spec = ChildSpec {
        ticket,
        timeout_s: ctx.phase_timeout_s,
        timeout_code: CALIBRATION_TIMEOUT,
        contact: None,
    };
    let slot = req::prepare_child_gripper_slot(
        &snap.commanded_positions,
        GripperCommand::Move,
        Some(stroke.fraction),
        false,
        stroke.speed,
        None,
        None,
        false,
        spec,
        StagedLearn::Calibration,
    )
    .map_err(|code| fail(code, "failed to prepare calibration stroke"))?;
    let mut stamp = snap.stamp.for_child(ActionId(ctx.id), deadline);
    stamp.grasp_setup_revision = None;
    stamp.power_budget_revision = None;
    ctx.submit_child_slot_executor(&stamp, slot, false, Some(revisions.0))
        .await?;
    Ok(ticket)
}

#[cfg(test)]
#[path = "../../tests/t6/calibration_commit.rs"]
mod calibration_commit;
