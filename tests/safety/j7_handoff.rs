#[path = "../common/mod.rs"]
mod common;

use std::time::{Duration, Instant};

use armd::chain::WorkspaceEvaluator;
use armd::kinematics::r_to_rpy;
use armd::macro_action::{ActionId, ChildSpec, ChildTicket, SubState};
use armd::model::ArmConfig;
use armd::motion::{plan_cartesian, prepare_cartesian_path, JointPath, PlanInput, Speed};
use armd::rt_core::broker::{plan_slots, ClientId, CommandKind, Descriptor, RequestId, Stamp};
use armd::rt_core::ops::{CommitCtx, CoreOps, PlanSlot, Primitive, MAX_WAYPOINTS};
use armd::rt_core::requests::actions::{
    install_macro_child, prepare_child_cartesian_slot, prepare_child_cartesian_slot_with_options,
    ActionSnapshot, MacroChildPayload, OwnerCheckCtx, ResolvedCartesianLegs, StagedAction,
};
use armd::{ArmError, SupervisorInner};

#[derive(Clone, Copy, Debug)]
enum Owner {
    Legacy,
    Executor,
}

fn fixture(workspace: bool) -> (SupervisorInner, ActionId, PlanInput, JointPath) {
    let config = ArmConfig::rebot_dm();
    let mut inner = common::sim_at(
        ArmConfig {
            workspace: if workspace {
                config.workspace.clone()
            } else {
                None
            },
            collision: None,
            ..config
        },
        &common::INSPECT,
    );
    let input = inner.plan_input().unwrap();
    let mut goal = input.arm.fk(&input.q0);
    goal.p[2] += 0.004;
    let path = plan_cartesian(
        &input,
        goal,
        Speed {
            linear: 0.05,
            angular: 0.5,
        },
    )
    .unwrap();
    let stamp = inner.current_admission_stamp();
    let parent =
        SupervisorInner::begin_macro(inner.check_admission(stamp).unwrap(), "grasp", &input, None)
            .unwrap();
    (inner, ActionId(parent), input, path)
}

fn child_spec(parent: ActionId, child_seq: u32) -> ChildSpec {
    ChildSpec {
        ticket: ChildTicket { parent, child_seq },
        timeout_s: 10.0,
        timeout_code: "GRASP_TIMEOUT",
        contact: None,
    }
}

fn pin(slot: PlanSlot) -> MacroChildPayload {
    let (mut writer, reader) = plan_slots(1, PlanSlot::default);
    let handle = writer.stage(|dst| *dst = slot).unwrap();
    MacroChildPayload::Slot(reader.pin(handle).unwrap())
}

fn staged(
    owner: Owner,
    start: &[f32],
    input: PlanInput,
    path: JointPath,
    spec: ChildSpec,
    lock_j7_hold: bool,
) -> MacroChildPayload {
    match owner {
        Owner::Legacy => MacroChildPayload::LegacyCartesian {
            spec,
            start: start.to_vec(),
            input,
            resolved: ResolvedCartesianLegs {
                expected_duration_s: path.duration + 0.5,
                path,
                approach_leg: None,
                outcome: None,
            },
            lock_j7_hold,
        },
        Owner::Executor => pin(prepare_child_cartesian_slot_with_options(
            start,
            &path,
            None,
            None,
            lock_j7_hold,
            spec,
        )
        .unwrap()),
    }
}

#[derive(Debug)]
enum Change {
    Gripper,
    Arm,
    NonfiniteLiveGripper,
    NonfiniteStagedGripper,
    AdaptiveHold,
    CommandsGripper,
    StaleTicket,
    Revision,
}

fn exercise(owner: Owner, change: Change) {
    let (mut inner, parent, input, mut path) = fixture(false);
    inner.rt_executor_owned = matches!(owner, Owner::Executor);
    let deadline = Instant::now() + Duration::from_secs(10);
    let snap = ActionSnapshot::from_inner(&inner, inner.current_admission_stamp(), deadline);
    let stamp = snap.stamp.for_child(parent, deadline);
    let mut start = snap.commanded_positions;
    let g = inner.config.gripper_index().unwrap();
    if matches!(change, Change::CommandsGripper) {
        path.q.last_mut().unwrap()[g] -= 0.001;
    }
    if matches!(change, Change::NonfiniteStagedGripper) {
        start[g] = f32::NAN;
    }
    let seq = if matches!(change, Change::StaleTicket) {
        0
    } else {
        1
    };
    let spec = child_spec(parent, seq);
    let endpoint = path.last();
    let payload = staged(
        owner,
        &start,
        input,
        path,
        spec,
        matches!(change, Change::AdaptiveHold),
    );
    let live_j7 = -0.5;
    inner.commanded_positions[g] = live_j7;
    match change {
        Change::Arm => inner.commanded_positions[0] += 0.002,
        Change::NonfiniteLiveGripper => inner.commanded_positions[g] = f32::NAN,
        Change::Revision => inner.workspace_revision += 1,
        _ => {}
    }
    let target_before = inner.target_positions.clone();
    let ctx = OwnerCheckCtx {
        require_rt_feedback: inner.rt_executor_owned,
        ..OwnerCheckCtx::for_legacy(&inner)
    };
    let result = install_macro_child(&mut inner, &stamp, &ctx, true, payload);
    if !matches!(change, Change::Gripper) {
        assert!(
            matches!(
                result,
                Err(ArmError::Motion(armd::motion::MotionError::PlanStale(_)))
            ),
            "{owner:?}, {change:?}: {result:?}"
        );
        assert!(inner.active_trajectory.is_none());
        assert_eq!(inner.macro_children(parent.0), Some(0));
        assert_eq!(inner.target_positions, target_before);
        return;
    }
    let installed = result.unwrap_or_else(|e| panic!("{owner:?} refused J7-only handoff: {e:?}"));
    assert_eq!(installed.ticket, spec.ticket);
    assert_child_output(&mut inner, spec.ticket, &endpoint, live_j7);
}

fn assert_child_output(
    inner: &mut SupervisorInner,
    ticket: ChildTicket,
    endpoint: &[f32],
    live_j7: f32,
) {
    let g = inner.config.gripper_index().unwrap();
    assert_eq!(inner.target_positions[g], live_j7);
    assert_ne!(
        endpoint[..g],
        inner.commanded_positions[..g],
        "the arm must move"
    );
    for _ in 0..500 {
        let out = inner.tick(0.02);
        assert_eq!(out.commanded_positions[g], live_j7, "J7 output");
        if matches!(inner.macro_child_state(ticket), Some(SubState::Done(_))) {
            assert_eq!(out.commanded_positions[..g], endpoint[..g]);
            return;
        }
    }
    panic!(
        "child did not complete: {:?}",
        inner.macro_child_state(ticket)
    );
}

#[test]
fn legacy_cartesian_child_keeps_live_j7() {
    exercise(Owner::Legacy, Change::Gripper);
}

#[test]
fn executor_cartesian_child_keeps_live_j7() {
    exercise(Owner::Executor, Change::Gripper);
}

#[test]
fn both_owners_refuse_stale_cartesian_children_before_install() {
    for owner in [Owner::Legacy, Owner::Executor] {
        for change in [
            Change::Arm,
            Change::NonfiniteLiveGripper,
            Change::NonfiniteStagedGripper,
            Change::AdaptiveHold,
            Change::CommandsGripper,
            Change::StaleTicket,
            Change::Revision,
        ] {
            exercise(owner, change);
        }
    }
}

fn certificate(
    inner: &SupervisorInner,
    input: &PlanInput,
    path: &JointPath,
    spec: ChildSpec,
) -> armd::chain::ReturnCertificate {
    let ws = input.ws.as_ref().expect("active workspace");
    WorkspaceEvaluator::new_with_tcp(&input.arm, ws, &input.cam, input.tcp_offset)
        .certify_timed_cartesian_path_from_measured(
            Some(&inner.measured_positions),
            path,
            inner.workspace_revision,
            input.epoch,
            "plan",
        )
        .unwrap()
        .with_identity(
            inner.current_stop_gen(),
            spec.ticket.parent.0,
            spec.ticket.child_seq,
        )
}

fn certified_slot(
    inner: &SupervisorInner,
    start: &[f32],
    path: &JointPath,
    spec: ChildSpec,
    cert: armd::chain::ReturnCertificate,
) -> PlanSlot {
    let mut slot = prepare_child_cartesian_slot(start, path, None, spec).unwrap();
    let Primitive::Action(StagedAction::Cartesian {
        measured_start,
        has_measured_start,
        ..
    }) = &mut slot.primitive
    else {
        unreachable!("expected a staged Cartesian child")
    };
    measured_start[..path.dof].copy_from_slice(&inner.measured_positions);
    *has_measured_start = true;
    slot.return_cert = Some(cert);
    slot
}

fn assert_stale(
    inner: &SupervisorInner,
    parent: ActionId,
    result: Result<armd::rt_core::requests::actions::InstalledMacroChild, ArmError>,
    case: impl std::fmt::Debug,
) {
    assert!(
        matches!(
            result,
            Err(ArmError::Motion(armd::motion::MotionError::PlanStale(_)))
        ),
        "{case:?}: expected PLAN_STALE, got {result:?}"
    );
    assert!(inner.active_trajectory.is_none());
    assert_eq!(inner.macro_children(parent.0), Some(0));
}

#[test]
fn cartesian_children_refuse_interior_j7_changes() {
    for owner in [Owner::Legacy, Owner::Executor] {
        let (mut inner, parent, input, mut path) = fixture(true);
        inner.rt_executor_owned = matches!(owner, Owner::Executor);
        let g = inner.config.gripper_index().unwrap();
        let spec = child_spec(parent, 1);
        // Ensure an interior sample even when the planner needs only one interval.
        path.q.insert(1, path.q[0]);
        path.s.insert(1, path.s[1] / 2.0);
        let cert = certificate(&inner, &input, &path, spec);
        path.q[1][g] -= 0.001;
        let start = &inner.commanded_positions;
        let payload = match owner {
            Owner::Legacy => staged(owner, start, input, path, spec, false),
            Owner::Executor => pin(certified_slot(&inner, start, &path, spec, cert)),
        };
        let ctx = OwnerCheckCtx {
            require_rt_feedback: inner.rt_executor_owned,
            ..OwnerCheckCtx::for_legacy(&inner)
        };
        let deadline = ctx.now + Duration::from_secs(10);
        let stamp = ActionSnapshot::from_inner(&inner, inner.current_admission_stamp(), deadline)
            .stamp
            .for_child(parent, deadline);
        let result = install_macro_child(&mut inner, &stamp, &ctx, true, payload);
        assert_stale(&inner, parent, result, owner);
    }
}

#[test]
fn cartesian_child_certificate_binds_arm_samples_and_timing() {
    for changed_axis in [Some(6), Some(0), None] {
        let (mut inner, parent, input, mut path) = fixture(true);
        inner.rt_executor_owned = true;
        let g = inner.config.gripper_index().unwrap();
        let spec = child_spec(parent, 1);
        let cert = certificate(&inner, &input, &path, spec);
        let mut start = inner.commanded_positions.clone();
        match changed_axis {
            Some(axis) if axis == g => {
                start[g] -= 0.1;
                for sample in &mut path.q {
                    sample[g] = start[g];
                }
            }
            Some(axis) => path.q.last_mut().unwrap()[axis] -= 0.001,
            None => path.duration += 0.01,
        }
        let slot = certified_slot(&inner, &start, &path, spec, cert);
        let deadline = Instant::now() + Duration::from_secs(10);
        let snap = ActionSnapshot::from_inner(&inner, inner.current_admission_stamp(), deadline);
        let stamp = snap.stamp.for_child(parent, deadline);
        let ctx = OwnerCheckCtx {
            require_rt_feedback: true,
            ..OwnerCheckCtx::for_legacy(&inner)
        };
        let live_j7 = inner.commanded_positions[g];
        let result = install_macro_child(&mut inner, &stamp, &ctx, true, pin(slot));
        if changed_axis == Some(g) {
            assert_eq!(result.unwrap().ticket, spec.ticket);
            assert_child_output(&mut inner, spec.ticket, &path.last(), live_j7);
        } else {
            assert_stale(&inner, parent, result, changed_axis);
        }
    }
}

#[test]
fn direct_prepared_cartesian_children_keep_live_j7() {
    for pinned in [false, true] {
        let (mut inner, parent, _, path) = fixture(false);
        let owner = OwnerCheckCtx::for_legacy(&inner);
        let ctx = CommitCtx {
            arm: owner.arm,
            boot: owner.boot,
            now: owner.now,
            stop_generation: owner.stop_generation,
        };
        inner.register_live_connection(1).unwrap();
        let snap = inner.planning_snapshot(&ctx);
        let spec = child_spec(parent, 1);
        let slot = prepare_cartesian_path(&snap, &path, Some(spec)).unwrap();
        let primitive = slot.primitive;
        let (mut writer, reader) = plan_slots(1, PlanSlot::default);
        let handle = writer.stage(|dst| dst.copy_from(&slot).unwrap()).unwrap();
        let d = Descriptor {
            stamp: Stamp {
                arm: ctx.arm,
                boot: ctx.boot,
                request: RequestId(99),
                client: ClientId(1),
                client_seq: 1,
                authority: snap.authority,
                deadline: ctx.now + Duration::from_secs(10),
            },
            kind: CommandKind::Install { plan: handle },
        };
        let live_j7 = -0.5;
        inner.commanded_positions[6] = live_j7;
        if pinned {
            inner
                .commit_prepared_slot(&d, reader.pin(handle).unwrap(), &ctx)
                .unwrap();
        } else {
            inner
                .commit_prepared(&d, &primitive, &slot.path, &ctx)
                .unwrap();
        }
        assert_child_output(&mut inner, spec.ticket, &path.last(), live_j7);
    }
}

#[test]
fn direct_waypoint_cartesian_child_keeps_live_j7() {
    let (mut inner, parent, input, _) = fixture(false);
    let spec = child_spec(parent, 1);
    let mut start = [0.0; armd::rt_core::mailbox::MAX_DOF];
    start[..7].copy_from_slice(&inner.commanded_positions);
    let mut goal = input.arm.fk(&input.q0);
    goal.p[2] += 0.004;
    let rpy = r_to_rpy(&goal.r);
    let mut waypoints = [[0.0; 6]; MAX_WAYPOINTS];
    for (out, v) in waypoints[0].iter_mut().zip(goal.p.into_iter().chain(rpy)) {
        *out = v as f32;
    }
    let primitive = Primitive::CartesianPath {
        child: Some(spec),
        dof: 7,
        start,
        n: 1,
        waypoints,
        speed_mps: 0.05,
    };
    let live_j7 = -0.5;
    inner.commanded_positions[6] = live_j7;
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).unwrap();
    assert_eq!(
        SupervisorInner::commit_macro_child(admitted, &primitive, Instant::now()),
        Ok(parent)
    );
    let endpoint = inner.target_positions.clone();
    assert_child_output(&mut inner, spec.ticket, &endpoint, live_j7);
}

#[test]
fn both_owners_follow_j7_when_the_gripper_reference_ends_mid_path() {
    for owner in [Owner::Legacy, Owner::Executor] {
        let (mut inner, parent, input, path) = fixture(false);
        inner.rt_executor_owned = matches!(owner, Owner::Executor);
        let spec = child_spec(parent, 1);
        let endpoint = path.last();
        let g = inner.config.gripper_index().unwrap();
        let payload = staged(owner, &inner.commanded_positions, input, path, spec, false);
        let ctx = OwnerCheckCtx {
            require_rt_feedback: inner.rt_executor_owned,
            ..OwnerCheckCtx::for_legacy(&inner)
        };
        let deadline = ctx.now + Duration::from_secs(10);
        let stamp = ActionSnapshot::from_inner(&inner, inner.current_admission_stamp(), deadline)
            .stamp
            .for_child(parent, deadline);
        inner.commanded_positions[g] = -0.5;
        install_macro_child(&mut inner, &stamp, &ctx, true, payload).unwrap();

        assert_eq!(inner.tick(0.02).commanded_positions[g], -0.5);
        assert_eq!(
            inner.macro_child_state(spec.ticket),
            Some(SubState::Running)
        );
        assert_ne!(inner.commanded_positions[..g], endpoint[..g]);

        // The prior gripper reference ended. Let the real tick replace its leading command
        // with measured feedback before stepping the already-running Cartesian reference.
        inner.measured_positions[g] = -0.8;
        inner.gripper_ref_prev = true;
        inner.gripper_ref_done = true;
        inner.gripper_ref_holding = false;
        assert_eq!(inner.tick(0.02).commanded_positions[g], -0.8, "{owner:?}");
        assert_child_output(&mut inner, spec.ticket, &endpoint, -0.8);
    }
}

#[test]
fn both_owners_refuse_composite_cartesian_child_with_j7_only_drift() {
    use armd::rt_core::requests::actions::{PreparedApproachLeg, StagedQuinticLeg};
    use armd::trajectory::MultiJointQuinticTrajectory;

    for owner in [Owner::Legacy, Owner::Executor] {
        let (mut inner, parent, input, path) = fixture(false);
        inner.rt_executor_owned = matches!(owner, Owner::Executor);
        let spec = child_spec(parent, 1);
        let mut target = path.last();
        target[0] += 0.001;
        let seg =
            MultiJointQuinticTrajectory::new(path.last_slice(), &target, &[0.0; 7], &[0.0; 7], 0.5)
                .unwrap();
        let mut target_arr = [0.0; armd::rt_core::mailbox::MAX_DOF];
        target_arr[..path.dof].copy_from_slice(&target);
        let leg = StagedQuinticLeg {
            target: target_arr,
            duration_s: 0.5,
            power_scale: None,
        };
        let start = &inner.commanded_positions;
        let payload = match owner {
            Owner::Legacy => MacroChildPayload::LegacyCartesian {
                spec,
                start: start.clone(),
                input,
                resolved: ResolvedCartesianLegs {
                    expected_duration_s: path.duration + 1.0,
                    path,
                    approach_leg: Some(PreparedApproachLeg {
                        seg,
                        target: target.to_vec(),
                        power_scale: None,
                        staged: leg,
                    }),
                    outcome: None,
                },
                lock_j7_hold: false,
            },
            Owner::Executor => pin(prepare_child_cartesian_slot_with_options(
                start,
                &path,
                None,
                Some(leg),
                false,
                spec,
            )
            .unwrap()),
        };
        let ctx = OwnerCheckCtx {
            require_rt_feedback: inner.rt_executor_owned,
            ..OwnerCheckCtx::for_legacy(&inner)
        };
        let deadline = ctx.now + Duration::from_secs(10);
        let stamp = ActionSnapshot::from_inner(&inner, inner.current_admission_stamp(), deadline)
            .stamp
            .for_child(parent, deadline);
        let g = inner.config.gripper_index().unwrap();
        inner.commanded_positions[g] = -0.5;
        let target_before = inner.target_positions.clone();
        let result = install_macro_child(&mut inner, &stamp, &ctx, true, payload);
        assert_stale(&inner, parent, result, owner);
        assert_eq!(inner.target_positions, target_before);
    }
}

#[test]
fn executor_certified_cartesian_child_preserves_live_j7() {
    let (mut inner, parent, input, path) = fixture(true);
    inner.rt_executor_owned = true;
    let g = inner.config.gripper_index().unwrap();
    let spec = child_spec(parent, 1);
    let cert = certificate(&inner, &input, &path, spec);
    let payload = pin(certified_slot(
        &inner,
        &inner.commanded_positions,
        &path,
        spec,
        cert,
    ));
    let ctx = OwnerCheckCtx {
        require_rt_feedback: true,
        ..OwnerCheckCtx::for_legacy(&inner)
    };
    let deadline = ctx.now + Duration::from_secs(10);
    let stamp = ActionSnapshot::from_inner(&inner, inner.current_admission_stamp(), deadline)
        .stamp
        .for_child(parent, deadline);

    inner.commanded_positions[g] = -0.5;
    let result = install_macro_child(&mut inner, &stamp, &ctx, true, payload).unwrap();
    assert_eq!(result.ticket, spec.ticket);
    assert_child_output(&mut inner, spec.ticket, &path.last(), -0.5);
}
