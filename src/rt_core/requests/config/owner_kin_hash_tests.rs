use super::*;
use crate::driver::{ArmDriver, ArmDriverError, JointTarget};
use crate::jog::content_hash::kin_content_hash;
use crate::model::JointState;
use crate::rt_core::mailbox::MAX_DOF;
use crate::supervisor_lock::DriverSlot;

const RANGE: (f32, f32) = (-1.5, 1.5);
const MAX_VELOCITY: f32 = 0.25;

struct RangeDriver;

impl ArmDriver for RangeDriver {
    fn position_limits(&self, joint: usize) -> Option<(f32, f32)> {
        (joint == 0).then_some(RANGE)
    }

    fn max_command_velocity(&self, joint: usize) -> Option<f32> {
        (joint == 0).then_some(MAX_VELOCITY)
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        panic!("limit recovery must use the driver's reported bounds")
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        panic!("configuration activation must not send a motion command")
    }

    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
        panic!("configuration activation must not change torque")
    }
}

fn core_with_range_driver() -> SupervisorInner {
    let mut core = SupervisorInner::new(ArmConfig::rebot_dm());
    core.driver = Some(DriverSlot::exclusive(Box::new(
        crate::joint_zero::ZeroOffsetDriver::new(Box::new(RangeDriver), &core.joint_zero_offsets),
    )));
    core.rt_executor_owned = true;
    core.update_jog_served_period(false);
    core.recompute_active_kin_hash();
    core
}

fn recover_driver_limits(core: &mut SupervisorInner) {
    assert!(core.config.limits[0].max_position > RANGE.1);
    assert!(core.config.limits[0].max_velocity > MAX_VELOCITY);
    core.driver_config_error = Some("previously unavailable motor bounds".into());
    core.clear_fault_executor_bounded(Instant::now() + Duration::from_secs(1))
        .expect("Clear should apply the newly available driver limits");
    assert!(core.driver_config_error.is_none());
    assert_first_joint_limits(core, RANGE.1);
}

fn assert_first_joint_limits(core: &SupervisorInner, max: f32) {
    let limit = &core.config.limits[0];
    assert_eq!(
        [limit.min_position, limit.max_position, limit.max_velocity],
        [RANGE.0, max, MAX_VELOCITY]
    );
}

fn assert_hash_changed(core: &SupervisorInner, previous: u64) -> u64 {
    let active = core.core.hub().kin_model().active_kin_hash();
    assert_ne!(active, 0);
    assert_ne!(active, previous);
    assert_eq!(active, core.active_kin_hash);
    core.assert_active_kin_hash();
    active
}

#[test]
fn clear_between_candidate_prepare_and_activation_preserves_effective_limits() {
    let mut core = core_with_range_driver();
    let published = PublishedConfig::from_inner(&core);
    let before = core.core.hub().kin_model().active_kin_hash();
    let profile_boxes = published.profile_keepout();
    let runtime_boxes = vec![KeepoutBox {
        name: "tray".into(),
        min_m: [0.3, 0.2, 0.0],
        max_m: [0.4, 0.3, 0.1],
    }];
    let effective_boxes = profile_boxes
        .iter()
        .chain(&runtime_boxes)
        .cloned()
        .collect::<Vec<_>>();
    let mut workspace = published.config.workspace.clone().unwrap();
    workspace.keepout_boxes.clone_from(&effective_boxes);
    let ws_eval_bufs = prepare_eval_bufs_off_thread(
        &published.config.arm_model,
        &workspace,
        &published.config.camera_mount,
        published.config.tcp_offset,
    );
    let mut prepared_keepout = published.keepout.clone();
    prepared_keepout.profile = Some(profile_boxes.clone());
    prepared_keepout.runtime_boxes = runtime_boxes.clone();
    prepared_keepout.runtime = true;
    let candidate = ConfigCandidate::Keepout {
        profile_boxes,
        runtime_boxes,
        effective_boxes: effective_boxes.clone(),
        ws_eval_bufs,
    };
    let mut prepared_cfg = published.config.clone();
    prepared_cfg.workspace = Some(workspace);
    let prepared_hash = kin_content_hash(
        &prepared_cfg,
        &prepared_keepout,
        &published.joint_zero_offsets,
        0.02_f64.to_bits(),
        core.core.hub().kin_model().boot(),
    );
    assert_ne!(prepared_hash, 0);
    assert_ne!(prepared_hash, before);

    recover_driver_limits(&mut core);
    let after_clear = assert_hash_changed(&core, before);
    let mut retired = ConfigRetiredPayloads::default();
    swap_config_candidate_in_place(&mut core, candidate, &mut retired);

    let after_swap = assert_hash_changed(&core, after_clear);
    assert_ne!(
        after_swap, prepared_hash,
        "the stale candidate limits must not be hashed"
    );
    assert_first_joint_limits(&core, RANGE.1);
    assert_eq!(
        core.config.workspace.as_ref().unwrap().keepout_boxes,
        effective_boxes
    );
    let activated = ConfigActivated::from_core(
        &core,
        core.keepout.revision,
        Durability::Volatile,
        Instant::now(),
    );
    assert_eq!(
        [
            activated.limit_min[0],
            activated.limit_max[0],
            activated.limit_vel[0]
        ],
        [RANGE.0, RANGE.1, MAX_VELOCITY]
    );
}

#[test]
fn software_joint_zero_rehashes_after_driver_limit_reapply() {
    let mut core = core_with_range_driver();
    recover_driver_limits(&mut core);
    let before = core.core.hub().kin_model().active_kin_hash();
    let mut offsets = [0.0; MAX_DOF];
    offsets[0] = 0.25;
    let new_model = ArmModel::rebot_dev_arm([0.125, 0.0, 0.0, 0.0, 0.0, 0.0]);
    let candidate = ConfigCandidate::SoftwareJointZero {
        new_offsets: offsets,
        dof: core.config.dof,
        is_hardware_motor_zero: false,
        zeroed_mask: 0,
        raw_after: [0.0; MAX_DOF],
        calibration: None,
        #[cfg(feature = "policy-runtime")]
        calibration_digest: String::new(),
        next_arm_model: Some(new_model),
        next_pose_list: None,
        next_gripper_stale: None,
        expected_gripper_calib_revision: None,
        expected_txn_id: None,
        operator_grant: crate::auth::OperatorGrant::unenforced(),
        effective_floor: None,
        ws_eval_bufs: None,
        reset_gripper_baseline: false,
        replacement_baseline: None,
        replacement_baseline_pending: None,
    };
    let mut retired = ConfigRetiredPayloads::default();
    swap_config_candidate_in_place(&mut core, candidate, &mut retired);

    assert_hash_changed(&core, before);
    assert_first_joint_limits(&core, 1.25);
    assert_eq!(core.joint_zero_offsets, offsets[..core.config.dof]);
    assert_eq!(core.commanded_positions[0], -0.25);
    assert_eq!(core.config.arm_model.joint_map()[0].offset_rad, 0.125);
    let activated = ConfigActivated::from_core(
        &core,
        core.calibration_revision,
        Durability::Volatile,
        Instant::now(),
    );
    assert_eq!(
        [
            activated.limit_min[0],
            activated.limit_max[0],
            activated.limit_vel[0]
        ],
        [RANGE.0, 1.25, MAX_VELOCITY]
    );
}
