use std::time::Instant;

use armd::rt_core::broker::{plan_slots, ClientId, CommandKind, Descriptor, RequestId, Stamp};
use armd::rt_core::ops::{CommitCtx, CommitRefusal, Committed, CoreOps, PlanSlot, Primitive};
use armd::rt_core::requests::actions::{ActionCommand, ActionStamp, StagedAction};
use armd::SupervisorInner;

/// Commit through the production RT slot entry point, with no tick between prepare and commit.
pub fn commit_joint_action(
    owner: &mut SupervisorInner,
    stamp: ActionStamp,
    slot: PlanSlot,
) -> Result<Committed, CommitRefusal> {
    let Primitive::Action(StagedAction::Joint { kind, .. }) = slot.primitive else {
        panic!("expected a joint action slot");
    };
    let (mut writer, reader) = plan_slots(1, PlanSlot::default);
    let plan = writer.stage(|dst| *dst = slot).unwrap();
    let command = ActionCommand::InstallPrepared {
        kind,
        plan,
        prepared_boot: stamp.boot,
        admission_request_id: stamp.admission.request_id,
        check_workspace_revision: true,
        poses_revision: stamp.poses_revision,
        calibration_revision: stamp.calibration_revision,
        gripper_calib_revision: stamp.gripper_calib_revision,
        power_budget_revision: stamp.power_budget_revision,
    };
    let descriptor = Descriptor {
        stamp: Stamp {
            arm: stamp.arm,
            boot: stamp.boot,
            client: ClientId(stamp.admission.connection_id),
            client_seq: 1,
            request: RequestId(stamp.admission.request_id),
            authority: stamp.broker_authority(),
            deadline: stamp.deadline,
        },
        kind: CommandKind::Action(command),
    };
    let ctx = CommitCtx {
        arm: owner.core.id(),
        boot: owner.boot_id(),
        now: Instant::now(),
        stop_generation: owner.current_stop_gen(),
    };
    CoreOps::commit_action(owner, &descriptor, command, reader.pin(plan), &ctx)
}
