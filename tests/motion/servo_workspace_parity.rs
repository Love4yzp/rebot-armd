#[path = "../common/mod.rs"]
mod common;

use armd::{ArmConfig, SafetyError};

#[test]
fn public_servo_helper_refuses_when_legacy_bisections_are_exhausted() {
    let start = common::INSPECT;
    let mut target = start;
    target[0] += 0.05;
    let mut cfg = ArmConfig::rebot_dm();
    cfg.workspace.as_mut().unwrap().floor_z_m = 5.0;
    let mut owner = common::sim_at(cfg, &start);

    let error = owner.servo_step_workspace(&target, "servo_step").unwrap_err();
    let SafetyError::WorkspaceViolation { detail, .. } = error else {
        panic!("expected a workspace refusal, got {error:?}");
    };
    assert_eq!(detail.constraint_id.as_deref(), Some("sweep_budget"));
    assert_eq!(detail.violation_phase.as_deref(), Some("servo_step"));
    assert_eq!(owner.commanded_positions, start);
}
