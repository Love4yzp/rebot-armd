use super::{
    base_cfg, prepare_motion, KeepoutBox, MotionPlanSnapshot, MotionRequest, OffsetFollowDriver,
    SafetyState, SupervisorInner,
};
use armd::rt_core::requests::motion::{install_jog, install_park};

#[test]
fn s4_clear_jog_and_park_near_virtual_wall_fit_shared_sweep_cap() {
    let mut cfg = base_cfg();
    cfg.joint_tracking.as_mut().unwrap().enabled = true;
    let rest = cfg
        .resting_pose
        .as_ref()
        .unwrap()
        .positions
        .as_ref()
        .unwrap_or(&cfg.home_positions)
        .clone();
    let seed = armd::kinematics::q6(&rest);
    let mut clear = cfg.arm_model.fk(&seed);
    let [x, y, z] = clear.p;
    // Rest-relative wall and clear joint move from the S4 acceptance fixture.
    cfg.workspace
        .as_mut()
        .unwrap()
        .keepout_boxes
        .push(KeepoutBox {
            name: "s4_virtual_wall".into(),
            min_m: [(x - 0.25) as f32, (y + 0.145) as f32, (z - 0.20) as f32],
            max_m: [(x + 0.25) as f32, (y + 0.350) as f32, (z + 0.25) as f32],
        });
    clear.p[1] += 0.010;
    clear.p[2] += 0.020;
    let (lo, hi) = armd::motion::hard_ik_search_bounds(&cfg.limits, 6);
    let solved = cfg.arm_model.solve_dls(&clear, &seed, &lo, &hi, 1.0);
    assert!(solved.ok, "S4 clear joint target: {solved:?}");
    let mut jog = rest.clone();
    for (angle, solved_angle) in jog.iter_mut().zip(solved.q) {
        *angle = solved_angle as f32;
    }

    let mut inner =
        SupervisorInner::new(cfg).with_driver(Box::new(OffsetFollowDriver::following(&rest, 0.0)));
    inner.rt_executor_owned = true;
    inner.lease_enabled = false;
    inner.commanded_positions.clone_from(&rest);
    inner.measured_positions.clone_from(&rest);
    inner.target_positions.clone_from(&rest);
    let stamp = inner.current_admission_stamp();
    inner
        .check_admission(stamp)
        .and_then(SupervisorInner::enable_torque)
        .unwrap();
    inner.prewarm_rt_buffers();
    assert_eq!(inner.rt_workspace_caps().parity_sweep_fks, 16);

    for (park, request, target) in [
        (
            false,
            MotionRequest::jog(jog.clone(), None, Some(0.2)),
            &jog,
        ),
        (true, MotionRequest::park(), &rest),
    ] {
        let plan = prepare_motion(&MotionPlanSnapshot::from_supervisor(&inner), &request).unwrap();
        let stamp = inner.current_admission_stamp();
        inner.begin_release_cert_budget();
        let install = if park { install_park } else { install_jog };
        install(&mut inner, stamp, &plan.slot, plan.heap_traj, None, false).unwrap();
        inner.end_release_cert_budget();
        assert!(inner.active_trajectory.is_some());
        if park {
            // Park ramps out any residual lead before it issues the nominal path.
            let mut last_issued = inner.commanded_positions.clone();
            last_issued[0] += 0.001;
            inner
                .tracking
                .record_issued(last_issued, vec![0.0; rest.len()]);
        }
        let mut workspace_fks = 0;
        for _ in 0..500 {
            inner.begin_release_cert_budget();
            let obs = inner.tick(0.02);
            inner.end_release_cert_budget();
            assert!(
                !matches!(obs.safety_state, SafetyState::Fault(_)),
                "{:?}",
                obs.fault
            );
            assert!(
                inner.workspace_violation.is_none(),
                "{:?}",
                inner.workspace_violation
            );
            workspace_fks += inner.release_fk_evals_used();
            assert!(inner.tracking.last_tick_sweep_evals <= 16);
            if inner.active_trajectory.is_none() {
                break;
            }
        }
        assert!(
            inner.active_trajectory.is_none(),
            "{:?} did not finish",
            request.kind
        );
        assert!(
            workspace_fks > 0,
            "{:?} must exercise the RT evaluator",
            request.kind
        );
        for (&actual, &expected) in inner.commanded_positions.iter().zip(target) {
            assert!(
                (actual - expected).abs() < 0.002,
                "{:?}: {actual} != {expected}",
                request.kind
            );
        }
    }
}
