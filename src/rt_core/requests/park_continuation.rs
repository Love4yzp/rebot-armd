//! Owner-side lifecycle for a Park that needs rearm or MIT handback before planning.

use super::motion::{
    fail_park_continuation, install_park_continuation_at, PlanAuthority, PreparedMotionSlot,
};
use crate::rt_core::broker::{CommandKind, Descriptor, ParkContinuationWork};
use crate::rt_core::ops::CommitCtx;
use crate::supervisor::{
    ParkContinuation, ParkContinuationBinding, ParkContinuationPhase, SupervisorInner,
};

const MAX_DOF: usize = crate::model::MAX_MOTION_DOF;

#[derive(Debug)]
pub(crate) enum FeedbackWatermark {
    Sequence([u64; MAX_DOF]),
    ReceiveTime(std::time::Instant),
}

impl SupervisorInner {
    pub(crate) fn park_wait_for_feedback(&mut self) {
        let Some(cont) = self.park_continuation.as_mut() else {
            return;
        };
        let Some(binding) = cont.broker.as_mut() else {
            cont.phase = ParkContinuationPhase::ReadyForPlan;
            return;
        };
        cont.phase = ParkContinuationPhase::WaitingFeedback;
        binding.rearm_release = Some(self.control_release_seq);
        self.scratch.park_feedback_watermark = None;
        if let Some(driver) = self.driver.as_ref() {
            driver.try_with_ref_recover(|driver| {
                let seqs = &mut self.scratch.fb.seqs;
                driver.feedback_seqs_into(seqs);
                self.scratch.park_feedback_watermark = if seqs.is_empty() {
                    // Sim's receive thread can already have a packet the owner
                    // has not copied. Compare against completion, not the cache.
                    Some(FeedbackWatermark::ReceiveTime(driver.clock_now()))
                } else if seqs.len() == self.config.dof && seqs.len() <= MAX_DOF {
                    let mut watermark = [0; MAX_DOF];
                    watermark[..seqs.len()].copy_from_slice(seqs);
                    Some(FeedbackWatermark::Sequence(watermark))
                } else {
                    None
                };
            });
        } else {
            self.scratch.park_feedback_watermark = Some(FeedbackWatermark::ReceiveTime(std::time::Instant::now()));
        }
    }
}

pub(crate) fn qualify_feedback(
    continuation: &mut Option<ParkContinuation>,
    release: u64,
    next_publish_seq: u64,
    dof: usize,
    seqs: &[u64],
    received: &[Option<std::time::Instant>],
    watermark: Option<&FeedbackWatermark>,
) {
    let Some(cont) = continuation.as_mut().filter(|c| c.phase == ParkContinuationPhase::WaitingFeedback) else {
        return;
    };
    let (Some(binding), Some(watermark)) = (cont.broker.as_mut(), watermark) else {
        return;
    };
    if binding.rearm_release.is_none_or(|completed| release <= completed) {
        return;
    }
    // Use the native counters or receive instants paired with the copied states.
    let all_new = match watermark {
        FeedbackWatermark::Sequence(axes) => seqs.len() == dof
            && axes.get(..dof).is_some_and(|axes| {
                seqs.iter().zip(axes).all(|(sample, completed)| sample > completed)
            }),
        FeedbackWatermark::ReceiveTime(completed) => received.len() == dof
            && received.iter().all(|sample| sample.is_some_and(|at| at > *completed)),
    };
    if all_new {
        binding.ready_snapshot_seq = Some(next_publish_seq);
        cont.phase = ParkContinuationPhase::ReadyForPlan;
    }
}

fn check_parent(
    core: &SupervisorInner,
    continuation: ParkContinuation,
    binding: ParkContinuationBinding,
    ctx: &CommitCtx,
) -> Result<(), &'static str> {
    if core.estop_state.requested_count() != binding.estop_generation || core.estop_pending() {
        return Err("ESTOP_ACTIVE");
    }
    if core.internal_fault_lane.is_fenced() {
        return Err("INTERNAL_FAULT");
    }
    if ctx.now > continuation.deadline {
        return Err("DEADLINE_EXPIRED");
    }
    core.check_motion_stamp(&binding.stamp, ctx)?;
    if core.motion_config_revision != continuation.motion_config_revision {
        return Err("PLAN_STALE");
    }
    Ok(())
}

fn running(core: &SupervisorInner, id: u64) -> bool {
    core.last_action
        .as_ref()
        .is_some_and(|a| a.id == id && a.kind == "park" && a.is_running())
}

pub(crate) fn expire(core: &mut SupervisorInner, ctx: &CommitCtx) {
    if let Some((cont, binding)) = core.park_continuation.and_then(|c| Some((c, c.broker?))) {
        if !running(core, cont.action_id) {
            core.park_continuation = None;
            return;
        }
        if let Err(code) = check_parent(core, cont, binding, ctx) {
            fail_park_continuation(
                core,
                cont.action_id,
                code,
                "Park continuation lost authority",
            );
        }
    }
}

pub(crate) fn commit(
    core: &mut SupervisorInner,
    d: &Descriptor,
    slot: Option<&PreparedMotionSlot>,
    ctx: &CommitCtx,
) -> Result<(), &'static str> {
    let CommandKind::ContinueParkForParent { action, work } = d.kind else {
        return Err("CONTINUATION_MISMATCH");
    };
    let (cont, binding) = core
        .park_continuation
        .and_then(|c| Some((c, c.broker?)))
        .filter(|(c, b)| c.action_id == action.0 && b.stamp == d.stamp && running(core, action.0))
        .ok_or("CONTINUATION_MISMATCH")?;
    let result = check_parent(core, cont, binding, ctx).and_then(|()| {
        let measured_snapshot_seq = match work {
            ParkContinuationWork::Install {
                measured_snapshot_seq,
                ..
            } => measured_snapshot_seq,
            ParkContinuationWork::Abort { code } => return Err(code),
        };
        if cont.phase != ParkContinuationPhase::ReadyForPlan
            || !binding.ready_snapshot_seq.is_some_and(|ready| {
                (ready..=core.core.published_seq()).contains(&measured_snapshot_seq)
            })
        {
            return Err("PLAN_STALE");
        }
        let slot = slot.ok_or("PLAN_RETIRED")?;
        if slot.continuation_action != Some(action.0)
            || slot.authority != plan_authority(cont, binding)
        {
            return Err("CONTINUATION_MISMATCH");
        }
        install_park_continuation_at(
            core,
            action.0,
            slot,
            None,
            Some(cont.epoch),
            true,
            d.stamp.boot,
            ctx.now,
        )
        .map(|_| ())
        .map_err(|e| e.code())
    });
    if let Err(code) = result {
        fail_park_continuation(core, action.0, code, "Park continuation could not install");
    }
    result
}

pub(crate) fn plan_authority(
    cont: ParkContinuation,
    binding: ParkContinuationBinding,
) -> PlanAuthority {
    PlanAuthority {
        boot: binding.stamp.boot,
        epoch: cont.epoch,
        lease_generation: binding.stamp.authority.lease_generation,
        stop_generation: binding.stamp.authority.stop_generation,
        deadline: cont.deadline,
    }
}
