use std::time::Instant;

use armd::rt_core::broker::{plan_slots, ClientId, CommandKind, Descriptor, RequestId, Stamp};
use armd::rt_core::ops::{CommitCtx, CommitRefusal, Committed, CoreOps, PlanSlot, Primitive};
use armd::rt_core::requests::actions::{ActionCommand, ActionStamp, StagedAction};
use armd::SupervisorInner;

/// Commit through the production RT slot entry point, with no tick between prepare and commit.
#[allow(dead_code)]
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
        camera_epoch: None,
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


#[allow(dead_code)]
pub fn certified_joint_child(
    snap: &armd::rt_core::requests::actions::ActionSnapshot,
    target: &[f32],
    max_velocity: &[f32],
    duration_s: f64,
    power_scale: Option<f64>,
    child: armd::rt_core::ops::ChildSpec,
) -> PlanSlot {
    use armd::chain::WorkspaceEvaluator;
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::rt_core::requests::actions::PreparedActionKind;
    use armd::trajectory::MultiJointQuinticTrajectory;

    let dof = snap.commanded_positions.len();
    let inline = |q: &[f32]| {
        let mut result = [0.0; MAX_DOF];
        result[..dof].copy_from_slice(q);
        result
    };
    let target = inline(target);
    let v0 = [0.0; MAX_DOF];
    let mut slot = PlanSlot::default();
    slot.set(Primitive::Action(StagedAction::Joint {
        child: Some(child), kind: PreparedActionKind::MoveToPose, dof: dof as u8,
        start: inline(&snap.commanded_positions), v0, target, requested_target: target,
        duration_s, max_velocity: inline(max_velocity), power_scale,
        settle: true, approach_then: None, checked_joints: None,
    }));
    if let Some(ws) = &snap.env.workspace_policy {
        let cfg = &snap.env.config;
        let eval = WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
        let traj = MultiJointQuinticTrajectory::new(&snap.commanded_positions, &v0[..dof], &target[..dof], &v0[..dof], duration_s).unwrap();
        let cert = eval.certify_quintic_from_measured(
            Some(&snap.measured_positions), &traj, snap.env.workspace_revision, snap.stamp.admission.estop_epoch, "plan",
        ).unwrap();
        slot.return_cert = Some(cert.with_identity(snap.stamp.admission.stop_gen, child.ticket.parent.0, child.ticket.child_seq));
        slot.measured_start = Some(inline(&snap.measured_positions));
    }
    slot
}
