//! Task F-ws R2 regression suite (Codex R1 findings 1B / 4M / 2m).

include!("part_1.rs");
include!("part_2.rs");

use armd::rt_core::requests::motion::{
    install_jog, prepare_motion, MotionPlanSnapshot, MotionRequest,
};
use armd::SupervisorInner;

fn floor_retreat(
    rt_owner: bool,
    end_points: usize,
) -> (SupervisorInner, JitterFeedbackDriver, f32) {
    let start = INSPECT;
    let z = |q: &[f32]| ArmModel::REBOT_DEV_ARM.fk_f32(q).unwrap().p[2];
    let mut probe = start;
    probe[1] += 0.02;
    let down_sign = if z(&probe) < z(&start) { 1.0 } else { -1.0 };
    let mut goal = start;
    goal[1] -= down_sign * 0.25;
    let mut cfg = ArmConfig::rebot_dm();
    cfg.collision = None;
    cfg.power_budget = None;
    cfg.torque_guard = None;
    cfg.zero_reference = None;
    let policy = cfg.workspace.as_mut().unwrap();
    policy.keepout_boxes.clear();
    policy.link_capsules.clear();
    policy.self_collision_enabled = false;
    policy.self_collision_pairs.clear();
    policy.check_points_end_m = vec![[0.0; 3]; end_points];
    policy.floor_z_m = (z(&start) + 0.005) as f32;
    assert!(z(&goal) > f64::from(policy.floor_z_m) + 0.02);

    let mut tracking = JointTrackingConfig::rebot_dm();
    tracking.enabled = true;
    for joint in &mut tracking.joints {
        joint.strategy = TrackingStrategy::Position;
    }
    tracking.joints[1].strategy = TrackingStrategy::PositionLead;
    tracking.joints[1].lag_s = 0.68;
    tracking.joints[1].max_lead_rad = 0.03;
    cfg.joint_tracking = Some(tracking);

    let driver = JitterFeedbackDriver::new(&start, cfg.arm_dof(), 0.0);
    *driver.enabled.lock().unwrap() = EnableState::Enabled;
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(driver.clone()));
    inner.rt_executor_owned = rt_owner;
    inner.lease_enabled = false;
    inner.commanded_positions = start.to_vec();
    inner.measured_positions = start.to_vec();
    inner.target_positions = start.to_vec();
    let stamp = inner.current_admission_stamp();
    inner
        .check_admission(stamp)
        .and_then(SupervisorInner::enable_torque)
        .unwrap();
    inner.prewarm_rt_buffers();
    inner
        .tracking
        .record_issued(start.to_vec(), vec![0.0; start.len()]);

    let request = MotionRequest::jog(goal.to_vec(), Some(0.4), None);
    let plan = prepare_motion(&MotionPlanSnapshot::from_supervisor(&inner), &request).unwrap();
    let stamp = inner.current_admission_stamp();
    if rt_owner {
        inner.begin_release_cert_budget();
    }
    install_jog(&mut inner, stamp, &plan.slot, plan.heap_traj, None, false).unwrap();
    if rt_owner {
        inner.end_release_cert_budget();
    }
    (inner, driver, goal[1])
}

#[test]
fn floor_retreat_tracking_completes_at_the_small_workspace_cap() {
    // The third case adds identical points to cross the RT size cutoff while exercising
    // the historical legacy budget on identical geometry.
    for (rt_owner, points) in [(false, 1), (true, 1), (false, 2)] {
        let (mut inner, driver, goal) = floor_retreat(rt_owner, points);
        let caps = inner.rt_workspace_caps();
        assert_eq!((caps.total_slots, caps.arm_dof), (8 + 7 * points, 6));
        assert_eq!(caps.parity_sweep_fks, if points == 1 { 64 } else { 16 });
        let mut max_bisections = 0;
        for _ in 0..100 {
            if rt_owner {
                inner.begin_release_cert_budget();
            }
            let obs = inner.tick(0.02);
            if rt_owner {
                inner.end_release_cert_budget();
            }
            assert!(obs.fault.is_none(), "{rt_owner}: {:?}", obs.fault);
            max_bisections = max_bisections.max(inner.tracking.last_tick_sweep_evals);
            if obs
                .action
                .as_ref()
                .is_some_and(|action| action.state == "done")
            {
                break;
            }
        }
        assert_eq!(max_bisections, 64);
        assert_eq!(inner.last_action.as_ref().unwrap().state.as_str(), "done");
        assert!((driver.q.lock().unwrap()[1] - goal).abs() < 0.002);
    }
}
