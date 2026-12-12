use super::*;
use armd::driver::rt_contract::ReleaseSchedule;
use armd::model::ArmConfig;
use armd::motion::{
    ActiveTrajectory, GripperCommand, GripperMotion, GripperRequest, JointPath, PathTrajectory, Reference,
};
use armd::recording::RecordFrame;
use armd::replay::{plan_frames, ReplayInput, ReplayRequest};
use armd::supervisor_lock::DriverSlot;
use armd::trajectory::MultiJointQuinticTrajectory;
use armd::{SupervisorInner, TorqueIntent};

struct Owner {
    core: SupervisorInner,
    bus: Bus,
    index: u64,
}

impl Owner {
    fn new() -> Self {
        Self::with_config(ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap())
    }

    fn with_config(config: ArmConfig) -> Self {
        let bus = Bus::new(true);
        let mut driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect());
        enable(&mut driver, &bus, false);
        let mut core = SupervisorInner::new(config).with_driver(Box::new(driver));
        let driver = core.driver.take().unwrap().into_driver_recover_for_safe_hold();
        core.driver = Some(DriverSlot::exclusive(driver));
        core.rt_executor_owned = true;
        core.safety.set_off_thread_reclaim(true);
        core.lease_enabled = false;
        core.is_torqued = true;
        core.torque_intent = TorqueIntent::On;
        core.safety.set_torque(true).unwrap();
        core.commanded_positions.fill(0.0);
        core.target_positions.fill(0.0);
        Self { core, bus, index: 0 }
    }

    fn install(&mut self, reference: Reference) {
        self.core.active_trajectory = Some(ActiveTrajectory::new(None, reference));
        self.core.safety.mark_motion_started().unwrap();
    }

    fn tick(&mut self) -> u16 {
        let before = self.bus.observed().2;
        let start = self.bus.clock.now();
        self.bus.wire.lock().unwrap().scheduled_trace_len = Some(0);
        let schedule =
            ReleaseSchedule { index: self.index, scheduled_at: start, cutoff: start + Duration::from_millis(18) };
        no_alloc(|| self.core.testing_tick_feetech_release(schedule, &mut || self.bus.clock.now()));
        let now = self.bus.clock.now();
        self.bus.clock.inner.advance((start + RELEASE_PERIOD).duration_since(now));
        self.index += 1;
        self.bus.observed().2 - before
    }

    fn elapsed(&self) -> f64 {
        match &self.core.active_trajectory.as_ref().unwrap().reference {
            Reference::Quintic(q) => q.elapsed,
            Reference::Path(p) => p.elapsed,
            Reference::Gripper(g) => g.elapsed,
            Reference::Replay(r) => r.t_s(),
        }
    }

    fn release_trace(&mut self) -> (u16, u64, [u16; AXES]) {
        let before = self.bus.wire.lock().unwrap().goals_by_axis;
        let written = self.tick();
        let isolated = self.core.driver.as_ref().unwrap()
            .with_ref(|d| d.rt_ext().unwrap().isolated_axis_mask()).unwrap();
        let after = self.bus.wire.lock().unwrap().goals_by_axis;
        (written, isolated, std::array::from_fn(|i| after[i] - before[i]))
    }

    fn assert_goal(&self, axis: usize, radians: f32) {
        let wire = self.bus.wire.lock().unwrap();
        let offset = usize::from(REG_GOAL_POSITION);
        let raw = u16::from_le_bytes(wire.regs[axis][offset..offset + 2].try_into().unwrap());
        assert_eq!(raw, FeetechJointCalib::default().rad_to_steps(radians));
    }
}

fn quintic(duration: f64) -> MultiJointQuinticTrajectory {
    let mut target = [0.0; AXES];
    target[0] = 0.15;
    MultiJointQuinticTrajectory::new(&[0.0; AXES], &[0.0; AXES], &target, &[0.0; AXES], duration).unwrap()
}

#[test]
fn owner_quintic_25_accepts_advance_one_second_and_odd_ticks_do_not_step() {
    let mut owner = Owner::new();
    let plan = quintic(2.0);
    owner.install(Reference::Quintic(plan.clone()));
    for accepted in 1..=25 {
        assert_eq!(owner.tick(), AXES as u16, "accept {accepted}");
        let expected_time = f64::from(accepted) * 0.04;
        assert!((owner.elapsed() - expected_time).abs() < 1e-12);
        let q = plan.sample(expected_time).positions[0];
        assert!((owner.core.commanded_positions[0] - q).abs() < 1e-6);
        owner.assert_goal(0, q);
        assert_eq!(owner.tick(), 0);
        assert!((owner.elapsed() - expected_time).abs() < 1e-12);
    }
}

#[test]
fn owner_path_short_goal_and_quarantine_keep_exact_next_step() {
    let mut owner = Owner::new();
    let mut target = [0.0; 7];
    target[0] = 0.5;
    let path = JointPath {
        dof: AXES,
        arm_dof: AXES - 1,
        q: vec![[0.0; 7], target],
        s: vec![0.0, 1.0],
        duration: 0.6,
        power_scale: 1.0,
    };
    owner.install(Reference::Path(PathTrajectory::new(path.clone())));
    assert_eq!(owner.tick(), AXES as u16);
    assert_eq!(owner.tick(), 0);
    owner.bus.wire.lock().unwrap().short_register = Some(REG_GOAL_POSITION);
    for _ in 0..4 {
        assert_eq!(owner.tick(), 0);
        assert!((owner.elapsed() - 0.04).abs() < 1e-12);
        owner.assert_goal(0, path.position_at_time(0.04)[0]);
    }
    assert_eq!(owner.tick(), AXES as u16);
    assert!((owner.elapsed() - 0.08).abs() < 1e-12);
    owner.assert_goal(0, path.position_at_time(0.08)[0]);
}

#[test]
fn owner_full_syscall_without_echo_proof_does_not_commit() {
    let mut owner = Owner::new();
    let plan = quintic(1.0);
    owner.install(Reference::Quintic(plan.clone()));
    assert_eq!(owner.tick(), AXES as u16);
    assert_eq!(owner.tick(), 0);
    owner.bus.wire.lock().unwrap().omit_goal_echo = true;
    assert_eq!(owner.tick(), AXES as u16);
    assert!((owner.elapsed() - 0.04).abs() < 1e-12);
    assert_eq!(owner.core.commanded_positions[0], plan.sample(0.04).positions[0]);
    owner.assert_goal(0, plan.sample(0.08).positions[0]);
}

#[test]
fn owner_gripper_denied_release_discards_elapsed_and_goal() {
    let mut owner = Owner::new();
    let mut policy = owner.core.config.gripper_policy.clone().unwrap();
    policy.open_rad = 0.25;
    policy.closed_rad = 0.0;
    let motion = GripperMotion::new(
        GripperRequest {
            command: GripperCommand::Open,
            fraction: None,
            grasp: false,
            speed: 0.2,
            timeout_s: None,
            tag: None,
        },
        policy,
        owner.core.config.limits[AXES - 1].clone(),
        0.0,
        AXES - 1,
    );
    owner.install(Reference::Gripper(Box::new(motion)));
    assert_eq!(owner.tick(), AXES as u16);
    let q = owner.core.commanded_positions[AXES - 1];
    assert!(q > 0.0);
    owner.assert_goal(AXES - 1, q);
    assert_eq!(owner.tick(), 0);
    owner.bus.wire.lock().unwrap().delay_next_torque = Some(Duration::from_millis(11));
    assert_eq!(owner.tick(), 0);
    assert!((owner.elapsed() - 0.04).abs() < 1e-12);
    assert_eq!(owner.core.commanded_positions[AXES - 1], q);
    owner.assert_goal(AXES - 1, q);
    assert_eq!(owner.tick(), 0);
    assert_eq!(owner.tick(), AXES as u16);
    assert!((owner.elapsed() - 0.08).abs() < 1e-12);
    assert!(owner.core.commanded_positions[AXES - 1] > q);
    owner.assert_goal(AXES - 1, owner.core.commanded_positions[AXES - 1]);
}

#[test]
fn owner_denied_final_quintic_does_not_retire_until_accepted() {
    let mut owner = Owner::new();
    let plan = MultiJointQuinticTrajectory::new(&[0.0; AXES], &[0.0; AXES], &[0.0; AXES], &[0.0; AXES], 0.08).unwrap();
    owner.install(Reference::Quintic(plan));
    assert_eq!(owner.tick(), AXES as u16);
    assert_eq!(owner.tick(), 0);
    owner.bus.wire.lock().unwrap().delay_next_torque = Some(Duration::from_millis(11));
    assert_eq!(owner.tick(), 0);
    assert!((owner.elapsed() - 0.04).abs() < 1e-12);
    assert_eq!(owner.tick(), 0);
    assert_eq!(owner.tick(), AXES as u16);
    assert!(owner.core.active_trajectory.is_none());
}

#[test]
fn owner_attributable_off_retires_motion_before_any_goal() {
    let mut owner = Owner::new();
    owner.install(Reference::Quintic(quintic(2.0)));
    assert_eq!(owner.tick(), AXES as u16);
    assert_eq!(owner.tick(), 0);
    owner.bus.wire.lock().unwrap().regs[2][TORQUE] = 0;
    assert_eq!(owner.tick(), 0);
    assert!(owner.core.active_trajectory.is_none());
    assert_eq!(owner.tick(), 0);
    assert_eq!(owner.bus.wire.lock().unwrap().regs[2][TORQUE], 0);
}

#[test]
fn owner_odd_ancillary_latch_retires_motion_without_a_goal() {
    let mut owner = Owner::new();
    owner.install(Reference::Quintic(quintic(2.0)));
    assert_eq!(owner.tick(), AXES as u16);
    owner.bus.wire.lock().unwrap().position_error[0] = THERMAL;
    assert_eq!(owner.tick(), 0);
    assert!(owner.core.active_trajectory.is_none());
    owner.bus.wire.lock().unwrap().position_error[0] = 0;
    owner.tick();
    let driver = owner.core.driver.as_ref().unwrap().as_exclusive_ref().unwrap();
    assert_eq!(driver.rt_ext().unwrap().position_inhibit_mask(), 1);
}

#[test]
fn owner_unknown_retires_motion_at_authority_age_and_recovery_stays_stationary() {
    let mut owner = Owner::new();
    owner.install(Reference::Quintic(quintic(2.0)));
    assert_eq!(owner.tick(), AXES as u16);
    for regs in &mut owner.bus.wire.lock().unwrap().regs {
        regs[TORQUE] = 2;
    }
    for _ in 1..11 {
        assert_eq!(owner.tick(), 0);
        assert!((owner.elapsed() - 0.04).abs() < 1e-12);
    }
    assert_eq!(owner.tick(), 0);
    assert!(owner.core.active_trajectory.is_none());
    for regs in &mut owner.bus.wire.lock().unwrap().regs {
        regs[TORQUE] = 1;
    }
    owner.tick();
    owner.tick();
    let driver = owner.core.driver.as_ref().unwrap().as_exclusive_ref().unwrap();
    assert_eq!(driver.enable_state(), armd::driver::EnableState::Enabled);
    assert_eq!(driver.rt_ext().unwrap().position_inhibit_mask(), 0);
    assert!(owner.core.active_trajectory.is_none());
}

#[test]
fn owner_replay_does_not_cross_approach_phase_until_accepted() {
    let mut owner = Owner::new();
    let config = &owner.core.config;
    let q0 = vec![0.0; AXES];
    let mut q1 = q0.clone();
    q1[0] = 0.1;
    let frames = [
        RecordFrame { timestamp: 0.0, observation_state: q0.clone(), action: q0.clone() },
        RecordFrame { timestamp: 2.0, observation_state: q1.clone(), action: q1 },
    ];
    let mut plan = plan_frames(
        ReplayInput {
            request: ReplayRequest {
                episode: "served-grid".into(),
                speed: 1.0,
                gripper: false,
                tag: None,
                allow_stale: false,
            },
            path: "served-grid.parquet".into(),
            profile_id: config.profile_id.clone(),
            dof: AXES,
            arm_dof: config.arm_dof(),
            gripper_idx: config.gripper_index(),
            joint_names: config.joint_names.clone(),
            limits: config.limits.clone(),
            speed_limits: config.limits.clone(),
            ws: None,
            arm: config.arm_model.clone(),
            start: q0,
            control_hz: config.control_frequency_hz,
            epoch: owner.core.safety.epoch_id(),
            workspace_revision: owner.core.workspace_revision,
            power: None,
            static_restricted: false,
            store: owner.core.episodes.clone(),
            zero_offsets: owner.core.joint_zero_offsets.clone(),
            tcp_offset: config.tcp_offset,
            active_tool: config.active_tool.clone(),
        },
        &frames,
    )
    .unwrap();
    let zero = [0.0; AXES];
    plan.approach = MultiJointQuinticTrajectory::new(&zero, &zero, &zero, &zero, 0.04).unwrap();
    plan.prepared_approach = None;
    let stamp = owner.core.current_admission_stamp();
    let admitted = owner.core.check_admission(stamp).unwrap();
    SupervisorInner::install_replay(admitted, plan).unwrap();
    owner.bus.wire.lock().unwrap().delay_next_torque = Some(Duration::from_millis(11));
    assert_eq!(owner.tick(), 0);
    let phase = |owner: &Owner| match &owner.core.active_trajectory.as_ref().unwrap().reference {
        Reference::Replay(replay) => replay.phase_name(),
        _ => panic!("expected replay"),
    };
    assert_eq!(phase(&owner), "approach");
    assert_eq!(owner.tick(), 0);
    assert_eq!(owner.tick(), AXES as u16);
    assert_eq!(phase(&owner), "replay");
    assert_eq!(owner.elapsed(), 0.0);
    assert_eq!(owner.tick(), 0);
    assert_eq!(owner.tick(), AXES as u16);
    assert!((owner.elapsed() - 0.04).abs() < 1e-12);
    owner.assert_goal(0, 0.002);
    assert_eq!(owner.tick(), 0);
    owner.bus.wire.lock().unwrap().short_register = Some(REG_GOAL_POSITION);
    for _ in 0..4 {
        assert_eq!(owner.tick(), 0);
        assert!((owner.elapsed() - 0.04).abs() < 1e-12);
        owner.assert_goal(0, 0.002);
    }
    assert_eq!(owner.tick(), AXES as u16);
    assert!((owner.elapsed() - 0.08).abs() < 1e-12);
    owner.assert_goal(0, 0.004);
}

#[test]
fn owner_stream_does_not_send_accumulated_step_after_denial() {
    let mut owner = Owner::new();
    let mut targets = vec![0.0; AXES];
    targets[0] = 0.2;
    owner.core.servo_target = Some(targets);
    owner.core.last_motion_frame = Instant::now();
    owner.core.safety.mark_motion_started().unwrap();
    assert_eq!(owner.tick(), AXES as u16);
    let accepted = owner.core.commanded_positions[0];
    assert!(accepted > 0.0);
    assert_eq!(owner.tick(), 0);
    owner.bus.wire.lock().unwrap().delay_next_torque = Some(Duration::from_millis(11));
    assert_eq!(owner.tick(), 0);
    assert!(owner.core.servo_target.is_some());
    assert_eq!(owner.core.commanded_positions[0], accepted);
    let velocity = owner.core.commanded_velocities[0];
    let limits = &owner.core.config.limits[0];
    let (q1, v1, _) = SupervisorInner::bounded_servo_step(accepted, 0.2, velocity, 0.02, limits).unwrap();
    let (q2, _, _) = SupervisorInner::bounded_servo_step(q1, 0.2, v1, 0.02, limits).unwrap();
    assert_eq!(owner.tick(), 0);
    assert_eq!(owner.tick(), AXES as u16);
    assert!(owner.core.servo_target.is_some());
    assert!((owner.core.commanded_positions[0] - q2).abs() < 1e-6);
    owner.assert_goal(0, q2);
}

#[test]
fn owner_settled_hold_rejects_expired_ancillary_with_fresh_pose() {
    let mut owner = Owner::new();
    for _ in 0..16 {
        owner.tick();
    }
    assert!(owner.core.is_fully_settled_hold());
    assert!(owner.core.check_table_capture_stillness().is_ok());
    for _ in 0..8 {
        owner.tick();
        owner.index += 1; // Omit the ancillary release but keep the physical 20 ms grid.
        owner.bus.clock.inner.advance(RELEASE_PERIOD);
    }
    assert!(owner.core.hardware_feedback_fresh(Duration::from_millis(100)));
    assert!(!owner.core.is_fully_settled_hold());
    assert!(owner.core.check_table_capture_stillness().is_err());
}

#[test]
fn owner_suspended_motion_reports_partial_hold_for_isolated_axis() {
    use armd::driver::JointHoldStatus;
    let mut owner = Owner::new();
    owner.install(Reference::Quintic(quintic(2.0)));
    assert_eq!(owner.release_trace(), (AXES as u16, 0, [1; AXES]));
    let silent = 1 << 2;
    owner.bus.wire.lock().unwrap().silent_mask = silent;
    for (i, mask) in [0, 0, 0, silent as u64, silent as u64].into_iter().enumerate() {
        assert_eq!(owner.release_trace(), (0, mask, [0; AXES]), "release {}", i + 1);
    }
    assert_eq!(owner.release_trace(), ((AXES - 1) as u16, silent as u64, [1, 1, 0, 1, 1, 1]));
    assert!((owner.elapsed() - 0.04).abs() < 1e-12);
    for (j, status) in owner.core.joint_hold_status().iter().enumerate() {
        let expected = if j == 2 { JointHoldStatus::UnheldNoFreshFeedback } else { JointHoldStatus::Held };
        assert_eq!(*status, expected, "joint {j}");
    }
}

#[test]
fn owner_tracking_stall_holds_measured_stop() {
    let mut owner = Owner::new();
    let mut target = [0.0; 7];
    target[0] = 0.6;
    owner.core.commanded_positions[0] = target[0];
    owner.install(Reference::Path(PathTrajectory::new(JointPath {
        dof: AXES,
        arm_dof: AXES - 1,
        q: vec![target, target],
        s: vec![0.0, 1.0],
        duration: 2.0,
        power_scale: 1.0,
    })));
    assert_eq!(owner.tick(), AXES as u16);
    owner.assert_goal(0, target[0]);
    // The obstructed joint stays at zero after accepting the original goal.
    let present = usize::from(REG_PRESENT_POSITION_L);
    owner.bus.wire.lock().unwrap().regs[0][present..present + 2]
        .copy_from_slice(&FeetechJointCalib::default().rad_to_steps(0.0).to_le_bytes());
    let Reference::Path(path) = &mut owner.core.active_trajectory.as_mut().unwrap().reference else {
        unreachable!();
    };
    path.stalled_for = armd::motion::STALL_TIMEOUT_S - 0.04;
    owner.tick();
    owner.tick();
    assert!(owner.core.active_trajectory.is_none());
    for _ in 0..3 {
        assert_eq!(owner.core.commanded_positions[0], 0.0);
        owner.assert_goal(0, 0.0);
        owner.tick();
    }
}

#[test]
fn owner_joint_tracking_refuses_accepted_step_schedule() {
    let mut config = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    config.joint_tracking = Some(armd::tracking::JointTrackingConfig {
        enabled: true,
        joints: vec![Default::default(); AXES - 1],
    });
    let mut owner = Owner::with_config(config);
    owner.install(Reference::Quintic(quintic(2.0)));
    assert_eq!(owner.tick(), AXES as u16);
    assert_eq!(owner.elapsed(), 0.02);
    assert_eq!(owner.tick(), AXES as u16);
    assert_eq!(owner.elapsed(), 0.04);
}
