//! Offline replay of the B601-DM folded-home Cartesian move recorded on 2026-11-26.
mod common;

use std::time::Instant;

use armd::motion::MotionError;
use armd::rt_core::requests::actions::{
    prepare_move_to, ActionSnapshot, PreparedMoveAction, DEFAULT_ACTION_DEADLINE,
};
use armd::{ArmConfig, ArmError};
use serde_json::json;

const PROFILE: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/kits/recamera-b601dm/profile/rebot-b601dm.json"
);

fn replay(
    snapshot: &ActionSnapshot,
    target: [f64; 3],
    dump_waypoints: bool,
) -> Result<f32, ArmError> {
    let body = json!({
        "position": target,
        "yaw": "outward",
        "speed": {"linear": 0.05}
    });
    let prepared = match prepare_move_to(snapshot, &body) {
        Ok(PreparedMoveAction::Cartesian(prepared)) => prepared,
        Ok(PreparedMoveAction::Joint(_)) => panic!("expected a linear Cartesian path"),
        Err(err) => {
            println!("target={target:?} admitted=false waypoints=0 max_j2=none max_j3=none first_positive_j3=none error={err}");
            return Err(err);
        }
    };
    assert!(prepared.resolved.approach_leg.is_none());
    let path = &prepared.resolved.path;
    assert_eq!(path.q.len(), path.s.len());
    assert!(path.q.iter().flatten().all(|joint| joint.is_finite()));
    let max_j2 = path.q.iter().map(|q| q[1]).reduce(f32::max).unwrap();
    let max_j3 = path.q.iter().map(|q| q[2]).reduce(f32::max).unwrap();
    let first_positive = path
        .q
        .iter()
        .zip(&path.s)
        .enumerate()
        .find(|(_, (q, _))| q[2] > 0.0);
    println!(
        "target={target:?} admitted=true waypoints={} max_j2={max_j2:.9} max_j3={max_j3:.9} first_positive_j3={first_positive:?}",
        path.q.len()
    );
    if dump_waypoints {
        for (index, (q, s)) in path.q.iter().zip(&path.s).enumerate() {
            println!("waypoint={index} s={s:.9} q_rad={q:?}");
        }
    }
    Ok(max_j3)
}

#[test]
fn folded_home_outward_replay() {
    let mut config = ArmConfig::from_profile_file(PROFILE).unwrap();
    config.validate().unwrap();
    let home: [f32; 7] = config.home_positions.as_slice().try_into().unwrap();
    println!("profile={PROFILE} home_rad={home:?}");
    let owner = common::sim_at(config, &home);
    let snapshot = ActionSnapshot::from_inner(
        &owner,
        owner.current_admission_stamp(),
        Instant::now() + DEFAULT_ACTION_DEADLINE,
    );

    let refusal = replay(&snapshot, [0.26, -0.08, 0.17], true).unwrap_err();
    let ArmError::Motion(MotionError::PlanningLimitExceeded {
        joint,
        value,
        max,
        s: Some(s),
        ..
    }) = refusal
    else {
        panic!("expected a sampled planning-limit refusal, got {refusal:?}");
    };
    assert_eq!(joint, "joint_3");
    assert!((max - 0.04).abs() < 1e-7, "J3 planning max {max}");
    assert!((0.0427..0.0429).contains(&value), "rejected J3 {value}");
    assert!((0.470..0.472).contains(&s), "rejection at s={s}");

    let mut admitted = 0;
    let mut positive = 0;
    let mut above_threshold = 0;
    for (x, z) in [(0.24, 0.15), (0.26, 0.17), (0.28, 0.20), (0.30, 0.22)] {
        for y in [-0.10, -0.05, 0.0, 0.05, 0.10] {
            if let Ok(max_j3) = replay(&snapshot, [x, y, z], false) {
                admitted += 1;
                positive += usize::from(max_j3 > 0.0);
                above_threshold += usize::from(max_j3 > 0.03);
            }
        }
    }
    println!("sweep targets=20 admitted={admitted} max_j3_gt_0={positive} max_j3_gt_0.03={above_threshold}");
    assert_eq!((admitted, positive, above_threshold), (10, 0, 0));
}
