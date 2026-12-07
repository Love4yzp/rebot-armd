fn jog_rig() -> Rig {
    let mut r = rig();
    r.fx.core.rt_executor_owned = true;
    r.fx.core.recompute_active_kin_hash();
    let h = r.fx.core.active_kin_hash;
    r.fx.core.core.hub().kin_model().set_hash_for_test(h);
    r
}

#[test]
fn a_frame_of_another_jog_model_is_refused_and_a_model_commit_releases_the_target() {
    let mut r = jog_rig();
    let q0 = r.fx.core.commanded_positions[0];
    let stream = servo_stream(r.gen);
    let a = r.fx.core.active_kin_hash;
    let a_frame = TargetFrame { kin_hash: a, ..r.raw_frame(stream, r.authority(), 0.002) };

    r.fx.core.config.servo_max_lead_rad += 0.015625;
    r.fx.core.bump_motion_config_revision();
    let b = r.fx.core.active_kin_hash;
    assert_ne!(a, b);
    assert_eq!(r.consume(&a_frame), Err("MODEL_STALE"));
    assert!(r.target0().is_none());
    r.fx.core.core.hub().kin_model().set_hash_for_test(b);
    let b_frame = TargetFrame { kin_hash: b, ..a_frame };
    assert_eq!(r.consume(&b_frame), Ok(()));
    assert!(close(r.target0(), q0 + 0.002));

    r.fx.core.config.servo_max_lead_rad -= 0.015625;
    r.fx.core.bump_motion_config_revision();
    assert_eq!(r.fx.core.active_kin_hash, a);
    r.fx.step();
    assert!(r.target0().is_none(), "B's retained target survived the return to A");
    assert_eq!(r.consume(&b_frame), Err("MODEL_STALE"));
    r.fx.core.core.hub().kin_model().set_hash_for_test(a);
    assert_eq!(r.consume(&a_frame), Ok(()));
}

#[test]
fn a_retained_jog_target_is_released_at_the_first_release_under_new_content_and_never_reaches_output() {
    let assert_first_release_fences = |r: &mut Rig, a: u64, cmd_before: &[f32]| {
        r.fx.core.config.servo_max_lead_rad += 0.015625;
        r.fx.core.bump_motion_config_revision();
        assert_ne!(r.fx.core.active_kin_hash, a);

        let rep = r.fx.step();
        assert!(rep.target.is_none());
        assert!(r.fx.core.servo_target.is_none());
        assert_eq!(r.fx.core.servo_target_kin_hash, 0);
        assert!(r.fx.core.gripper_stream_target.is_none());
        assert_eq!(r.fx.core.gripper_stream_kin_hash, 0);
        assert!(r.fx.core.j7_admitted_stamp.is_none());
        assert_eq!(r.fx.core.target_positions.as_slice(), cmd_before);
        assert_eq!(r.fx.core.target_positions, r.fx.core.commanded_positions);
        assert_eq!(r.fx.core.commanded_positions.as_slice(), cmd_before);
        assert_eq!(r.fx.core.measured_positions.as_slice(), cmd_before);

        assert!(r.fx.step().target.is_none());
        assert_eq!(r.fx.core.commanded_positions.as_slice(), cmd_before);
        assert_eq!(r.fx.core.measured_positions.as_slice(), cmd_before);
        assert_eq!(r.fx.core.target_positions.as_slice(), cmd_before);
    };

    let mut r = jog_rig();
    let g = r.fx.core.config.gripper_index().expect("B601-DM has a gripper");
    let cmd_before = r.fx.core.commanded_positions.clone();
    let a = r.fx.core.active_kin_hash;
    let stream = servo_stream(r.gen);
    let mut a_frame = TargetFrame { kin_hash: a, ..r.raw_frame(stream, r.authority(), 0.02) };
    let j0_limit = &r.fx.core.config.limits[0];
    assert!(a_frame.q[0] > j0_limit.min_position && a_frame.q[0] < j0_limit.max_position);
    let g_limit = &r.fx.core.config.limits[g];
    let g_target = cmd_before[g] - 0.05;
    assert!(g_target > g_limit.min_position && g_target < g_limit.max_position);
    a_frame.q[g] = g_target;

    assert_eq!(r.consume(&a_frame), Ok(()));
    assert!(r.fx.core.servo_target.is_some());
    assert_eq!(r.fx.core.servo_target_kin_hash, a);
    assert_eq!(r.fx.core.gripper_stream_target, Some(g_target));
    assert_eq!(r.fx.core.gripper_stream_kin_hash, a);
    assert!(r.fx.core.j7_admitted_stamp.is_some());
    assert_ne!(r.fx.core.target_positions[0], cmd_before[0]);
    assert_ne!(r.fx.core.target_positions[g], cmd_before[g]);
    assert_eq!(r.fx.core.commanded_positions, cmd_before);
    assert_first_release_fences(&mut r, a, &cmd_before);

    // Gripper-only retained case: arm target already released while tagged jaw stays retained under A.
    let mut r = jog_rig();
    let g = r.fx.core.config.gripper_index().expect("B601-DM has a gripper");
    let gp = r.fx.core.config.gripper_policy.as_mut().unwrap();
    gp.max_close_torque_nm = Some(0.5);
    let dir = (gp.closed_rad - gp.open_rad).signum();
    let g_limit = &r.fx.core.config.limits[g];
    let jaw = (g_limit.min_position + g_limit.max_position) * 0.5;
    let g_target = jaw + dir * 0.05;
    assert!(g_target > g_limit.min_position && g_target < g_limit.max_position);
    r.fx.core.measured_positions[g] = jaw;
    r.fx.core.commanded_positions[g] = jaw;
    r.fx.core.target_positions[g] = jaw;
    let cmd_before = r.fx.core.commanded_positions.clone();

    let a = r.fx.core.active_kin_hash;
    let stream = servo_stream(r.gen);
    let mut a_frame = TargetFrame { kin_hash: a, ..r.raw_frame(stream, r.authority(), 0.0) };
    a_frame.q[g] = g_target;
    assert_eq!(r.consume(&a_frame), Ok(()));
    r.fx.core.release_servo_arm_target();
    r.fx.core.gripper_stalled = true;
    r.fx.core.gripper_force_capped = true;
    r.fx.core.gripper_stall_sign = dir;
    r.fx.core.gripper_cap_ramp = Some(crate::motion::CapRamp::from_trip(0.7, 0.1));

    assert!(r.fx.core.servo_target.is_none());
    assert_eq!(r.fx.core.servo_target_kin_hash, 0);
    assert_eq!(r.fx.core.gripper_stream_target, Some(g_target));
    assert_eq!(r.fx.core.gripper_stream_kin_hash, a);
    assert!(r.fx.core.j7_admitted_stamp.is_some());
    assert_ne!(r.fx.core.target_positions[g], cmd_before[g]);
    assert_eq!(r.fx.core.commanded_positions, cmd_before);
    assert_first_release_fences(&mut r, a, &cmd_before);
}

#[test]
fn equal_hash_needs_rt_owner_and_releasing_clears_the_tag() {
    let mut r = jog_rig();
    let stream = servo_stream(r.gen);
    let a = r.fx.core.active_kin_hash;
    let tagged = TargetFrame { kin_hash: a, ..r.raw_frame(stream, r.authority(), 0.002) };
    assert_eq!(r.consume(&tagged), Ok(()));
    assert_eq!(r.fx.core.servo_target_kin_hash, a);
    r.fx.core.release_servo_target();
    assert_eq!(r.fx.core.servo_target_kin_hash, 0);
    assert_eq!(r.fx.core.gripper_stream_kin_hash, 0);
    assert!(r.fx.core.gripper_stream_target.is_none());

    let plain = TargetFrame { kin_hash: 0, ..tagged };
    assert_eq!(r.consume(&plain), Ok(()));
    assert_eq!(r.fx.core.gripper_stream_kin_hash, 0);
    r.fx.core.config.servo_max_lead_rad += 0.015625;
    r.fx.core.bump_motion_config_revision();
    r.fx.core.fence_stale_model_target();
    assert!(r.target0().is_some(), "the released target's tag fenced a new plain target");

    let current_hash = r.fx.core.active_kin_hash;
    r.fx.core.core.hub().kin_model().set_hash_for_test(current_hash);
    let current = TargetFrame { kin_hash: current_hash, ..tagged };
    assert_eq!(r.consume(&current), Ok(()));
    r.fx.core.rt_executor_owned = false;
    assert_eq!(r.consume(&current), Err("MODEL_STALE"));
    r.fx.core.fence_stale_model_target();
    assert!(r.target0().is_none(), "legacy owner kept a tagged target of equal content");
}

#[test]
fn a_served_period_change_fences_the_retained_and_queued_targets_before_intake() {
    let mut r = jog_rig();
    r.fx.core.update_jog_served_period(true);
    let old = r.fx.core.active_kin_hash;
    r.fx.core.core.hub().kin_model().set_hash_for_test(old);
    let stream = servo_stream(r.gen);
    let tagged = TargetFrame { kin_hash: old, ..r.raw_frame(stream, r.authority(), 0.002) };
    assert_eq!(r.consume(&tagged), Ok(()));

    let positions = r.pose(0.003);
    let msg = ServoMessage {
        sequence_id: Some(1),
        positions: &positions,
        authority: r.authority(),
        received_at: r.fx.now(),
        calibration_busy: false,
        kin_hash: old,
        jog_armed: 0,
        jog_seq: 0,
    };
    assert!(r.port.submit_servo(&mut r.stream, &msg).is_none());
    // The mock driver has no Feetech schedule, so Step 2 selects the 20 ms period.
    let (refusal, _) = r.step_reply();
    assert_eq!(refusal.unwrap().code, "MODEL_STALE");
    assert_ne!(r.fx.core.active_kin_hash, old);
    assert!(r.target0().is_none());
}

#[test]
fn a_model_fence_drops_a_force_capped_gripper_close_before_intake_and_output() {
    let mut r = jog_rig();
    let core = &mut r.fx.core;
    let g_idx = core.config.gripper_index().expect("B601-DM has a gripper");
    core.config.gripper_policy.as_mut().unwrap().max_close_torque_nm = Some(0.5);
    let old = core.active_kin_hash;
    let stream = servo_stream(r.gen);
    let mut tagged = TargetFrame { kin_hash: old, ..r.raw_frame(stream, r.authority(), 0.0) };
    let jaw = r.fx.core.commanded_positions[g_idx];
    tagged.q[g_idx] = jaw - 0.2;
    assert_eq!(r.consume(&tagged), Ok(()));
    assert!(r.fx.core.gripper_stream_target.is_some());
    assert_ne!(r.fx.core.target_positions[g_idx], jaw);

    r.fx.core.config.servo_max_lead_rad += 0.015625;
    r.fx.core.bump_motion_config_revision();
    let msg = ServoMessage {
        sequence_id: Some(1),
        positions: tagged.positions(),
        authority: r.authority(),
        received_at: r.fx.now(),
        calibration_busy: false,
        kin_hash: old,
        jog_armed: 0,
        jog_seq: 0,
    };
    assert!(r.port.submit_servo(&mut r.stream, &msg).is_none());
    let (refusal, _) = r.step_reply();
    assert_eq!(refusal.unwrap().code, "MODEL_STALE");
    for _ in 0..5 {
        r.fx.step();
    }
    assert!(r.target0().is_none());
    assert!(r.fx.core.gripper_stream_target.is_none());
    assert_eq!(r.fx.core.target_positions[g_idx], jaw);
    assert_eq!(r.fx.core.commanded_positions[g_idx], jaw);
    assert!(!r.fx.core.gripper_stalled && r.fx.core.gripper_motion_hold.is_none());
}

#[test]
fn static_load_hold_halts_tagged_jaw_and_stop_preserves_measured_hold() {
    for stopping in [false, true] {
        let mut r = jog_rig();
        let g = r.fx.core.config.gripper_index().unwrap();
        let gp = r.fx.core.config.gripper_policy.as_mut().unwrap();
        gp.max_close_torque_nm = Some(0.5);
        let dir = (gp.closed_rad - gp.open_rad).signum();
        let limit = &r.fx.core.config.limits[g];
        let jaw = (limit.min_position + limit.max_position) * 0.5;
        r.fx.core.measured_positions[g] = jaw;
        r.fx.core.commanded_positions[g] = jaw;
        r.fx.core.target_positions[g] = jaw;
        let hash = r.fx.core.active_kin_hash;
        let stream = servo_stream(r.gen);
        let mut tagged = TargetFrame { kin_hash: hash, ..r.raw_frame(stream, r.authority(), 0.0) };
        tagged.q[g] = jaw + dir * 0.2;
        assert_eq!(r.consume(&tagged), Ok(()));

        let core = &mut r.fx.core;
        core.gripper_stalled = true;
        core.gripper_force_capped = true;
        core.gripper_stall_sign = dir;
        let stamp = core.j7_admitted_stamp;
        let want = if stopping {
            let measured = jaw + dir * 0.01;
            core.measured_positions[g] = measured;
            core.stop_motion();
            assert!(core.j7_admitted_stamp.is_none());
            measured
        } else {
            core.enter_servo_static_load_hold_rt();
            assert_eq!(core.j7_admitted_stamp, stamp, "generic release must preserve J7 admission");
            jaw
        };
        assert!(core.servo_target.is_none());
        assert!(core.gripper_stream_target.is_none());
        assert_eq!(core.target_positions[g], want);
        core.tick_gripper_stall(0.02);
        assert_eq!(core.commanded_positions[g], want);
    }
}
