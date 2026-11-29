use super::*;
use crate::macro_action::{MacroRun, SubDone, SubState};
use crate::rt_core::broker::{ActionId, BootId};
use crate::rt_core::requests::actions::{
    install_finish_macro, ActionStamp, FinishMacroSpec, OwnerCheckCtx,
};

fn staged_owner() -> (SupervisorInner, ActionStamp, FreeTorqueBaseline) {
    let mut owner = SupervisorInner::new(crate::ArmConfig::rebot_dm());
    owner.lease_enabled = false;
    owner.rt_executor_owned = true;
    owner.boot_id = BootId(77);
    owner.gripper_baseline_generation = 4;
    let mut previous = FreeTorqueBaseline::new(0.0, -5.7, None, None, None);
    previous.open_moves = 9;
    owner.gripper_baseline = Some(previous.clone());

    let id = owner.begin_action_rt("gripper_calibrate");
    let now = Instant::now();
    let admission = owner.current_admission_stamp();
    let mut run = MacroRun::new(id, owner.safety.epoch_id(), admission);
    run.sub = SubState::Done(SubDone {
        settled: Some(true),
        holding: None,
        gripper_gap_rad: None,
        at: now,
    });
    run.children = super::super::CALIBRATION_STROKE_COUNT;
    run.calibration = Some(CalibrationRun {
        taken: super::super::CALIBRATION_STROKE_COUNT,
        revisions: (owner.calibration_revision, owner.gripper_calib_revision),
        ..CalibrationRun::default()
    });
    owner.macro_run = Some(run);
    let mut replacement = previous.clone();
    replacement.open_moves = 14;
    assert!(owner
        .stage_executor_calibration(id, Box::new(CalibrationCandidate::new(replacement, 4)))
        .is_none());
    let ctx = OwnerCheckCtx::for_legacy(&owner);
    let stamp = ActionStamp {
        arm: ctx.arm,
        boot: ctx.boot,
        admission,
        config_revision: 0,
        calibration_revision: None,
        poses_revision: None,
        sequences_revision: None,
        grasp_setup_revision: None,
        gripper_calib_revision: None,
        power_budget_revision: None,
        deadline: now + Duration::from_secs(1),
        parent_generation: id,
    };
    (owner, stamp, previous)
}

fn finish(
    owner: &mut SupervisorInner,
    stamp: &ActionStamp,
    spec: FinishMacroSpec,
) -> Result<(), &'static str> {
    let ctx = OwnerCheckCtx::for_legacy(owner);
    install_finish_macro(owner, stamp, &ctx, &spec, None)
        .map(|_| ())
        .map_err(|err| err.code)
}

fn done(stamp: &ActionStamp) -> FinishMacroSpec {
    FinishMacroSpec::done(ActionId(stamp.parent_generation), stamp.boot)
}

#[test]
fn calibration_finish_commits_baseline_and_terminal_before_a_later_stop() {
    let (mut owner, stamp, previous) = staged_owner();
    assert_eq!(owner.gripper_baseline.as_ref(), Some(&previous));
    finish(&mut owner, &stamp, done(&stamp)).unwrap();

    owner.request_macro_stop();
    owner.request_and_consume_estop_for_test();
    assert_eq!(owner.last_action.as_ref().unwrap().state.as_str(), "done");
    assert_eq!(owner.gripper_baseline_generation, 5);
    assert_eq!(owner.gripper_baseline.as_ref().unwrap().open_moves, 14);
    assert!(owner.gripper_baseline_dirty);
}

#[test]
fn calibration_finish_refuses_after_generation_change() {
    let (mut owner, stamp, previous) = staged_owner();
    owner.gripper_baseline_generation += 1;
    assert_eq!(
        finish(&mut owner, &stamp, done(&stamp)),
        Err("CALIBRATION_CHANGED")
    );
    assert_eq!(owner.gripper_baseline.as_ref(), Some(&previous));
    assert!(owner.last_action.as_ref().unwrap().is_running());
}

#[test]
fn calibration_terminal_does_not_replace_baseline_after_stop_or_worker_cancel() {
    for worker_cancel in [false, true] {
        let (mut owner, stamp, previous) = staged_owner();
        if worker_cancel {
            let cancel = FinishMacroSpec::cancelled(
                ActionId(stamp.parent_generation),
                stamp.boot,
                None,
                None,
            );
            finish(&mut owner, &stamp, cancel).unwrap();
        } else {
            owner.request_macro_stop();
        }
        assert!(finish(&mut owner, &stamp, done(&stamp)).is_err());
        assert_eq!(
            owner.last_action.as_ref().unwrap().state.as_str(),
            "cancelled"
        );
        assert_eq!(owner.gripper_baseline_generation, 4);
        assert_eq!(owner.gripper_baseline.as_ref(), Some(&previous));
    }
}

#[test]
fn calibration_terminal_refuses_latched_estop_and_lost_lease() {
    for estop in [false, true] {
        let (mut owner, mut stamp, previous) = staged_owner();
        if estop {
            owner.request_and_consume_estop_for_test();
        } else {
            owner.lease_enabled = true;
            stamp.admission.lease_gen = 1;
            owner.macro_run.as_mut().unwrap().stamp.lease_gen = 1;
        }
        assert!(finish(&mut owner, &stamp, done(&stamp)).is_err());
        assert_ne!(owner.last_action.as_ref().unwrap().state.as_str(), "done");
        assert_eq!(owner.gripper_baseline_generation, 4);
        assert_eq!(owner.gripper_baseline.as_ref(), Some(&previous));
    }
}

#[test]
fn duplicate_calibration_pickup_cannot_take_the_next_stroke() {
    use crate::gripper_baseline::Direction;

    let (mut owner, stamp, _) = staged_owner();
    let action = stamp.parent_generation;
    let install_record = |owner: &mut SupervisorInner, child_seq, speed, position| {
        owner.macro_run.as_mut().unwrap().child.seq = child_seq;
        owner.record_executor_calibration_stroke(
            Some(action),
            MoveRecord {
                direction: Direction::Open,
                start_rad: 0.0,
                end_rad: position,
                samples: MoveSamples::default(),
                calibration: true,
            },
            speed,
            position,
        );
    };
    owner.macro_run.as_mut().unwrap().calibration = Some(CalibrationRun::default());
    install_record(&mut owner, 1, 0.3, -5.4);
    assert!(owner
        .take_executor_calibration_stroke(action + 1, 1)
        .is_none());
    let first = owner.take_executor_calibration_stroke(action, 1).unwrap();
    assert_eq!(first.planned_speed_rad_s, 0.3);
    assert_eq!(first.end_measured_rad, -5.4);

    install_record(&mut owner, 2, 1.0, -0.3);
    assert!(owner.take_executor_calibration_stroke(action, 1).is_none());
    let second = owner.take_executor_calibration_stroke(action, 2).unwrap();
    assert_eq!(second.child_seq, 2);
    assert_eq!(second.planned_speed_rad_s, 1.0);
    assert_eq!(second.end_measured_rad, -0.3);
    assert!(owner.gripper_baseline_pending.is_empty());
}

#[test]
fn stop_between_deferred_finish_admission_and_hold_acceptance_discards_candidate() {
    let (mut owner, stamp, previous) = staged_owner();
    // Seed the state after admission requested a deferred terminal but before the hold was
    // accepted. Exercise the same terminal callback used after acceptance.
    let run = owner.macro_run.as_mut().unwrap();
    run.finishing = true;
    run.hold_pending_bus_accept = true;
    run.calibration.as_mut().unwrap().finish = Some((stamp, false));
    owner.request_macro_stop();
    owner.finish_macro_inner(stamp.parent_generation, "done", None, None, None, None);
    assert_eq!(
        owner.last_action.as_ref().unwrap().state.as_str(),
        "cancelled"
    );
    assert_eq!(owner.gripper_baseline_generation, 4);
    assert_eq!(owner.gripper_baseline.as_ref(), Some(&previous));
}
