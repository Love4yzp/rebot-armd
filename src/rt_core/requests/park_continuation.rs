//! Owner-side lifecycle for a Park that needs rearm or MIT handback before planning.

use super::motion::{
    fail_park_continuation, install_park_continuation_at, PlanAuthority, PreparedMotionSlot,
};
use crate::rt_core::broker::{CommandKind, Descriptor, ParkContinuationWork};
use crate::rt_core::ops::CommitCtx;
use crate::supervisor::{
    ParkContinuation, ParkContinuationBinding, ParkContinuationPhase, SupervisorInner,
};

pub(crate) fn mark_ready_sample(core: &mut SupervisorInner) {
    if !core.park_continuation.is_some_and(|c| {
        c.phase == ParkContinuationPhase::ReadyForPlan
            && c.broker.is_some_and(|b| b.ready_snapshot_seq.is_none())
    }) {
        return;
    }
    let feedback_valid = core.commit_feedback_valid();
    let release = core.control_release_seq;
    let seq = core.core.next_publish_seq();
    if let Some(binding) = core
        .park_continuation
        .as_mut()
        .filter(|c| c.phase == ParkContinuationPhase::ReadyForPlan)
        .and_then(|c| c.broker.as_mut())
    {
        // Handback can finish in a sub-release wake without a measured
        // feedback poll. Allow the next full Step 2 to collect feedback.
        let rearm_release = *binding.rearm_release.get_or_insert(release);
        if feedback_valid && release > rearm_release {
            binding.ready_snapshot_seq.get_or_insert(seq);
        }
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
