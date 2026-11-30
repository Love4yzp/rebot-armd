//! Plans the original Park once the executor publishes post-rearm feedback.

use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};
use std::time::{Duration, Instant};

use crate::rt_core::broker::{
    ActionId, ClientId, ParkContinuationSubmission, ParkContinuationSubmitError, RequestId,
};
use crate::rt_core::ops::PlanSlot;
use crate::rt_core::requests::{motion, park_continuation};
use crate::supervisor::{ArmSupervisor, ParkContinuationPhase};

const POLL_INTERVAL: Duration = Duration::from_millis(2);

pub(super) async fn run(
    supervisor: Arc<ArmSupervisor>,
    closing: Arc<AtomicBool>,
    client: ClientId,
    request: RequestId,
    action: ActionId,
    deadline: Instant,
) {
    let Some(executor) = supervisor.executor_handle() else {
        return;
    };
    let hub = supervisor.hub();
    let (snapshot, continuation, binding) = loop {
        if closing.load(Ordering::Acquire) || Instant::now() > deadline {
            return;
        }
        if let Some(snapshot) = hub.latest() {
            if let Some(continuation) = snapshot
                .rt
                .owner
                .park_continuation
                .filter(|c| c.action_id == action.0)
            {
                let Some(binding) = continuation
                    .broker
                    .filter(|b| b.stamp.request == request && b.stamp.client == client)
                else {
                    return;
                };
                if continuation.phase == ParkContinuationPhase::ReadyForPlan
                    && snapshot.rt.owner.feedback_valid
                    && binding
                        .ready_snapshot_seq
                        .is_some_and(|ready| ready <= snapshot.meta.seq)
                {
                    break (snapshot, continuation, binding);
                }
            } else if snapshot
                .obs
                .action
                .as_ref()
                .is_some_and(|a| a.id >= action.0)
            {
                return;
            }
        }
        tokio::time::sleep(POLL_INTERVAL).await;
    };
    let authority = park_continuation::plan_authority(continuation, binding);
    let measured_snapshot_seq = snapshot.meta.seq;
    let plan = if let Some(config) = hub.motion_config().filter(|c| {
        c.workspace_revision == continuation.workspace_revision
            && c.motion_config_revision == continuation.motion_config_revision
    }) {
        if let Some(snapshot) = motion::MotionPlanSnapshot::from_published(&snapshot, config) {
            match tokio::task::spawn_blocking(move || {
                motion::prepare_motion(
                    &snapshot.with_authority(authority),
                    &motion::MotionRequest::park(),
                )
            })
            .await
            {
                Ok(result) => result.map_err(crate::rt_core::ops::static_code),
                Err(_) => Err("UNLOAD_FAILED"),
            }
        } else {
            Err("PLAN_STALE")
        }
    } else {
        Err("PLAN_STALE")
    };

    let mut failure = plan.as_ref().err().copied();
    let write = |slot: &mut PlanSlot| {
        motion::stage_park_continuation(
            slot,
            action.0,
            &plan.as_ref().expect("install has a plan").slot,
        );
    };
    while !closing.load(Ordering::Acquire) && Instant::now() <= deadline {
        let work = match failure {
            Some(code) => ParkContinuationSubmission::Abort(code),
            None => ParkContinuationSubmission::Install {
                measured_snapshot_seq,
                write: &write,
            },
        };
        match executor.submit_park_continuation(binding.stamp, action, work) {
            Ok(()) | Err(ParkContinuationSubmitError::Mismatch) => return,
            Err(ParkContinuationSubmitError::PlansFull) => failure = Some("MOTION_BUSY"),
            Err(ParkContinuationSubmitError::CommandsFull) => {
                tokio::time::sleep(POLL_INTERVAL).await
            }
        }
    }
}
