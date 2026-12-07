use super::*;

fn remaining(core: &mut SupervisorInner, fallback: bool) -> usize {
    let mut budget = core.take_sweep_budget(fallback);
    while budget.charge(false) {}
    budget.charged()
}

fn charge(core: &mut SupervisorInner, fallback: bool, count: usize) {
    let mut budget = core.take_sweep_budget(fallback);
    for _ in 0..count {
        assert!(budget.charge(false));
    }
    core.record_sweep_bisections(&budget, fallback);
}

#[test]
fn workspace_growth_preserves_shared_charges_and_tightens_braking_reserve() {
    let mut core = SupervisorInner::new(ArmConfig::rebot_dm());
    assert_eq!(remaining(&mut core, false), 16);
    assert_eq!(remaining(&mut core, true), 16);
    let mut policy = core.config.workspace.take().unwrap();
    policy.keepout_boxes.clear();
    policy.link_capsules.clear();
    policy.check_points_end_m.resize(15, [0.0; 3]);
    core.config.camera_mount.offset_m = None;
    core.begin_release_cert_budget();
    assert_eq!(remaining(&mut core, false), 16);
    charge(&mut core, false, 4);
    core.config.workspace = Some(policy);
    assert_eq!(core.rt_workspace_caps().parity_sweep_fks, 16);
    assert_eq!(remaining(&mut core, false), 12);
    charge(&mut core, false, 12);
    assert_eq!(remaining(&mut core, true), 7);
    charge(&mut core, true, 2);
    assert_eq!(remaining(&mut core, true), 5);
    let policy = core.config.workspace.as_mut().unwrap();
    policy.check_points_end_m.push([0.0; 3]);
    assert_eq!(core.rt_workspace_caps().fallback_sweep_fks, 6);
    assert_eq!(remaining(&mut core, true), 4);
    core.config.workspace.as_mut().unwrap().check_points_end_m.pop();
    assert_eq!(remaining(&mut core, true), 4);
    let mut policy = core.config.workspace.take().unwrap();
    assert_eq!(remaining(&mut core, false), 0);
    core.end_release_cert_budget();
    core.begin_release_cert_budget();
    assert_eq!(remaining(&mut core, false), 16);
    charge(&mut core, false, 16);
    assert_eq!(remaining(&mut core, true), 7);
    charge(&mut core, true, 4);
    policy.check_points_end_m.push([0.0; 3]);
    core.config.workspace = Some(policy);
    assert_eq!(remaining(&mut core, false), 0);
    assert_eq!(remaining(&mut core, true), 2);
}
