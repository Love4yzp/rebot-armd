use super::{counted, ArmConfig, ClientId, Duration, SupervisorInner};

fn assert_cartesian_child_out_of_limit_jaw_is_allocation_free(action_slot: bool) {
    use armd::macro_action::{ActionId, ChildSpec, ChildTicket};
    use armd::motion::{plan_cartesian, prepare_cartesian_path, Speed};
    use armd::rt_core::broker::{plan_slots, BootId, CommandKind, Descriptor, RequestId, Stamp};
    use armd::rt_core::ids::ArmId;
    use armd::rt_core::ops::{CommitCtx, CommitRefusal, CoreOps, PlanSlot};
    use armd::rt_core::requests::actions::{
        commit_action, prepare_child_cartesian_slot, ActionCommand,
    };

    let mut inner = SupervisorInner::new(ArmConfig {
        workspace: None,
        collision: None,
        ..ArmConfig::rebot_dm()
    });
    inner.lease_enabled = false;
    inner.set_boot_id(BootId(1));
    inner.register_live_connection(1).unwrap();
    let stamp = inner.current_admission_stamp();
    SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
    let start = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];
    inner.measured_positions.copy_from_slice(&start);
    inner.commanded_positions.copy_from_slice(&start);
    inner.target_positions.copy_from_slice(&start);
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
    let mut stamp = inner.current_admission_stamp();
    stamp.connection_id = 1;
    let parent =
        SupervisorInner::begin_macro(inner.check_admission(stamp).unwrap(), "grasp", &input, None)
            .unwrap();
    inner.rt_executor_owned = true;
    let g = inner.config.gripper_index().unwrap();
    let ctx = CommitCtx {
        arm: ArmId::LOCAL,
        boot: BootId(1),
        now: std::time::Instant::now(),
        stop_generation: 0,
    };
    let spec = ChildSpec {
        ticket: ChildTicket {
            parent: ActionId(parent),
            child_seq: 1,
        },
        timeout_s: 10.0,
        timeout_code: "GRASP_TIMEOUT",
        contact: None,
    };
    let snap = inner.planning_snapshot(&ctx);
    let slot = if action_slot {
        prepare_child_cartesian_slot(&snap.commanded, &path, None, spec).unwrap()
    } else {
        prepare_cartesian_path(&snap, &path, Some(spec)).unwrap()
    };
    let (mut writer, reader) = plan_slots(1, PlanSlot::default);
    let handle = writer.stage(|dst| *dst = slot).unwrap();
    let cmd = ActionCommand::InstallChild {
        plan: handle,
        prepared_boot: ctx.boot,
        check_workspace_revision: true,
        calibration_revision: None,
        grasp_setup_revision: None,
        gripper_calib_revision: None,
        power_budget_revision: None,
    };
    let desc = Descriptor {
        stamp: Stamp {
            arm: ctx.arm,
            boot: ctx.boot,
            request: RequestId(99),
            client: ClientId(1),
            client_seq: 1,
            authority: snap.authority,
            deadline: ctx.now + Duration::from_secs(10),
        },
        kind: if action_slot {
            CommandKind::Action(cmd)
        } else {
            CommandKind::Install { plan: handle }
        },
    };
    let commit = |inner: &mut SupervisorInner| {
        let slot = reader.pin(handle).unwrap();
        if action_slot {
            commit_action(inner, &desc, cmd, Some(slot), &ctx)
        } else {
            inner
                .commit_prepared_slot(&desc, slot, &ctx)
                .map_err(CommitRefusal::code)
        }
    };
    // Torque-cap/stall handling can copy the raw measured jaw into commanded and target.
    inner.measured_positions[g] = inner.config.limits[g].min_position - 0.5;
    inner.commanded_positions[g] = inner.measured_positions[g];
    inner.target_positions[g] = inner.measured_positions[g];
    let (result, allocs, frees) = counted(|| commit(&mut inner));
    assert_eq!(result.unwrap_err().code, "REJECTED");
    assert_eq!(
        (allocs, frees),
        (0, 0),
        "invalid live J7 endpoint must not allocate"
    );
    assert!(inner.active_trajectory.is_none());
    assert_eq!(inner.macro_children(parent), Some(0));
    assert_eq!(inner.target_positions[g], inner.measured_positions[g]);
    // Repair the live jaw and reuse the same descriptor to prove refusal did not consume it.
    inner.measured_positions[g] = -0.5;
    inner.commanded_positions[g] = -0.5;
    inner.target_positions[g] = -0.5;
    commit(&mut inner).unwrap();
    assert_eq!(inner.macro_children(parent), Some(1));
}

#[test]
fn executor_cartesian_child_out_of_limit_live_j7_refuses_without_allocating() {
    assert_cartesian_child_out_of_limit_jaw_is_allocation_free(true);
}

#[test]
fn pinned_cartesian_child_out_of_limit_live_j7_refuses_without_allocating() {
    assert_cartesian_child_out_of_limit_jaw_is_allocation_free(false);
}
