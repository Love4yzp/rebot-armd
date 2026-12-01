use super::*;
use armd::driver::rt_contract::ReleaseSchedule;

fn rig() -> (FeetechArmDriver<Bus>, Bus) {
    let bus = Bus::new(true);
    let mut driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect());
    enable(&mut driver, &bus, false);
    (driver, bus)
}

fn schedule(driver: &mut FeetechArmDriver<Bus>, bus: &Bus, index: u64) -> Instant {
    schedule_with_limits(driver, bus, index, Duration::from_millis(18), 3)
}

fn schedule_with_limits(
    driver: &mut FeetechArmDriver<Bus>,
    bus: &Bus,
    index: u64,
    duration: Duration,
    tx_remaining: u16,
) -> Instant {
    let start = bus.clock.now();
    let cutoff = start + duration;
    let ext = driver.rt_ext_mut().unwrap();
    ext.begin_release(ReleaseIo {
        release_seq: index + 100,
        tx_cutoff: start + Duration::from_millis(18),
        tx_remaining,
        rx_remaining: 64,
    });
    ext.set_release_schedule(Some(ReleaseSchedule {
        index,
        scheduled_at: start,
        cutoff,
    }));
    bus.wire.lock().unwrap().scheduled_trace_len = Some(0);
    start
}

fn close(driver: &mut FeetechArmDriver<Bus>, bus: &Bus, start: Instant) {
    let ext = driver.rt_ext_mut().unwrap();
    ext.service_post_output().unwrap();
    assert!(ext.end_release().tx <= 3);
    let now = bus.clock.now();
    assert!(now <= start + RELEASE_PERIOD);
    bus.clock
        .inner
        .advance((start + RELEASE_PERIOD).duration_since(now));
}

fn motion(driver: &mut FeetechArmDriver<Bus>) -> TxBatchOutcome {
    driver.write_joint_targets_bounded(&targets()).unwrap()
}

fn targets() -> [JointTarget; AXES] {
    std::array::from_fn(|_| JointTarget::position(0.01))
}

#[test]
fn scheduled_motion_and_hold_use_three_exchanges_on_even_grid_only() {
    for (hold_output, masked) in [(false, false), (true, false), (false, true)] {
        let (mut driver, bus) = rig();
        let mut prior_goals = bus.observed().2;
        let hold_mask = 0b01_1011;
        let goal_count = if masked { 4 } else { AXES as u16 };
        for index in 0..48 {
            let start = schedule(&mut driver, &bus, index);
            let served = index % 2 == 0;
            no_alloc(|| {
                if masked {
                    let report = driver
                        .write_measured_hold_masked(hold_mask, &targets())
                        .unwrap();
                    assert_eq!(report.sent_any, served, "{index}: {report:?}");
                    for (axis, status) in report.joint_status[..AXES].iter().enumerate() {
                        assert_eq!(
                            *status == armd::driver::JointHoldStatus::Held,
                            served && hold_mask & (1 << axis) != 0
                        );
                    }
                } else if hold_output {
                    let result = hold(&mut driver, &targets());
                    assert_eq!(
                        matches!(result, StopOutput::Sent { .. }),
                        served,
                        "{index}: {result:?}"
                    );
                } else {
                    let result = motion(&mut driver);
                    assert_eq!(
                        result == TxBatchOutcome::Complete,
                        served,
                        "{index}: {result:?}"
                    );
                }
                close(&mut driver, &bus, start);
            });
            let wire = bus.wire.lock().unwrap();
            let trace = &wire.scheduled_trace[..wire.scheduled_trace_len.unwrap()];
            if served {
                prior_goals += goal_count;
                assert_eq!(
                    trace,
                    &[
                        (INST_SYNC_READ, REG_TORQUE_ENABLE, 1, 14),
                        (INST_SYNC_READ, REG_PRESENT_POSITION, 2, 14),
                        (
                            INST_SYNC_WRITE,
                            REG_GOAL_POSITION,
                            2,
                            usize::from(goal_count) * 3 + 8
                        ),
                    ]
                );
            } else {
                assert!(
                    trace.iter().all(|&(op, register, width, _)| {
                        op == INST_SYNC_READ && register == REG_PRESENT_POSITION && width == 8
                    }),
                    "{index}: {trace:?}"
                );
            }
            assert_eq!(wire.goals, prior_goals);
            assert_eq!(driver.enable_state(), armd::driver::EnableState::Enabled);
        }
    }
}

#[test]
fn scheduled_authority_split_inside_frames_and_probe_cap() {
    for (chunk, accepted) in [(4, true), (3, false)] {
        let (mut driver, bus) = rig();
        bus.wire.lock().unwrap().read_chunk = Some(chunk);
        let start = schedule(&mut driver, &bus, 0);
        let before = bus.observed().2;
        let outcome = motion(&mut driver);
        assert_eq!(
            outcome == TxBatchOutcome::Complete,
            accepted,
            "{chunk}: {outcome:?}"
        );
        assert_eq!(
            bus.observed().2 - before,
            if accepted { AXES as u16 } else { 0 }
        );
        close(&mut driver, &bus, start);
    }
}

#[test]
fn scheduled_off_latches_and_blocks_all_motion_without_reenergizing() {
    let (mut driver, bus) = rig();
    let start = schedule(&mut driver, &bus, 0);
    bus.wire.lock().unwrap().regs[2][TORQUE] = 0;
    let before = bus.observed().2;
    assert!(matches!(
        motion(&mut driver),
        TxBatchOutcome::Deferred { .. }
    ));
    assert_eq!(driver.rt_ext().unwrap().position_inhibit_mask(), 1 << 2);
    assert_eq!(bus.observed().2, before);
    assert_eq!(bus.wire.lock().unwrap().regs[2][TORQUE], 0);
    close(&mut driver, &bus, start);
    let start = schedule(&mut driver, &bus, 1);
    assert!(matches!(
        motion(&mut driver),
        TxBatchOutcome::Deferred { .. }
    ));
    assert_eq!(bus.observed().2, before);
    assert_eq!(driver.rt_ext().unwrap().position_inhibit_mask(), 1 << 2);
    close(&mut driver, &bus, start);
}

#[test]
fn scheduled_clean_silence_isolates_without_latching_and_hold_recovers_peers() {
    let (mut driver, bus) = rig();
    let silent = 1 << 2;
    bus.wire.lock().unwrap().silent_mask = silent;
    let target = targets();
    let before = bus.observed().2;
    for index in 0..=4 {
        let start = schedule(&mut driver, &bus, index);
        let output = hold(&mut driver, &target);
        assert_eq!(
            driver.rt_ext().unwrap().isolated_axis_mask(),
            if index >= 2 { u64::from(silent) } else { 0 },
            "{index}: {output:?}",
        );
        assert_eq!(driver.rt_ext().unwrap().position_inhibit_mask(), 0);
        assert_eq!(
            bus.observed().2 - before,
            if index == 4 { AXES as u16 - 1 } else { 0 }
        );
        close(&mut driver, &bus, start);
    }
    let speed = usize::from(REG_PRESENT_POSITION) + 2;
    bus.wire.lock().unwrap().regs[0][speed] = 16;
    for index in 5..50 {
        let start = schedule(&mut driver, &bus, index);
        hold(&mut driver, &target);
        close(&mut driver, &bus, start);
        if index == 5 {
            let mut cached = Vec::with_capacity(AXES);
            driver.read_cached_joint_states_into(&mut cached).unwrap();
            assert_eq!(cached[0].velocity, raw_speed_to_rad_s(16));
            assert_eq!(cached[2].velocity, 0.0);
        }
    }
    bus.wire.lock().unwrap().silent_mask = 0;
    let start = schedule(&mut driver, &bus, 50);
    assert!(matches!(motion(&mut driver), TxBatchOutcome::Deferred { .. }));
    assert_eq!(driver.rt_ext().unwrap().isolated_axis_mask(), u64::from(silent));
    assert_eq!(bus.wire.lock().unwrap().scheduled_trace[0].3, 13);
    close(&mut driver, &bus, start);
    bus.wire.lock().unwrap().silent_mask = 1 << 4;
    for index in 51..55 {
        let start = schedule(&mut driver, &bus, index);
        hold(&mut driver, &target);
        close(&mut driver, &bus, start);
    }
    let isolated = u64::from(silent | (1 << 4));
    assert_eq!(driver.rt_ext().unwrap().isolated_axis_mask(), isolated);
    bus.wire.lock().unwrap().silent_mask = 0b11_1111;
    for index in 55..57 {
        let start = schedule(&mut driver, &bus, index);
        let goals = bus.observed().2;
        assert!(matches!(hold(&mut driver, &target), StopOutput::Deferred { .. }));
        assert_eq!(bus.observed().2, goals);
        assert_eq!(driver.rt_ext().unwrap().isolated_axis_mask(), isolated);
        close(&mut driver, &bus, start);
    }
    bus.clock.inner.advance(RELEASE_PERIOD * 43);
    bus.wire.lock().unwrap().silent_mask = 0;
    for index in 100..=102 {
        let start = schedule(&mut driver, &bus, index);
        let before = bus.observed().2;
        hold(&mut driver, &target);
        assert_eq!(
            driver.rt_ext().unwrap().isolated_axis_mask(),
            if index == 102 { 0 } else { isolated }
        );
        assert_eq!(
            bus.observed().2 - before,
            if index == 102 { AXES as u16 } else { 0 }
        );
        close(&mut driver, &bus, start);
    }
}

#[test]
fn scheduled_goal_overrun_counts_without_proving_motion() {
    let (mut driver, bus) = rig();
    let start = schedule(&mut driver, &bus, 0);
    bus.wire.lock().unwrap().delay_goal_return = Some(Duration::from_millis(3));
    let before = bus.observed().2;
    assert!(matches!(
        motion(&mut driver),
        TxBatchOutcome::Deferred { .. }
    ));
    assert_eq!(bus.observed().2 - before, AXES as u16);
    let metric = driver.rt_ext().unwrap().rt_admission_metrics().unwrap();
    assert_eq!(metric.goal_write_overruns, 1);
    close(&mut driver, &bus, start);
}

#[test]
fn disarmed_recovery_serializes_reads_and_reaches_fresh_off_and_rest() {
    let bus = Bus::new(true);
    let mut driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect());
    // Start after the torque reply-shape reuse guard has elapsed.
    bus.clock.inner.advance(Duration::from_millis(150));
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints: std::array::from_fn(|axis| axis),
        arm_joints_len: AXES,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    driver.set_rest_envelope(matching_rest_envelope(
        std::array::from_fn(|axis| axis),
        AXES,
        [0.0; armd::rt_core::mailbox::MAX_DOF],
        0.05,
    ));
    assert!(!driver.is_hardware_disarmed_confirmed());
    assert_ne!(driver.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

    let duration = Duration::from_millis(18);
    let recovery_started_at = bus.clock.now();
    let mut counts = [0; 3];
    let mut shared_slot = false;
    // Three full two-group rounds must fit within the configured feedback age.
    for index in 0..4 {
        let start = schedule_with_limits(&mut driver, &bus, index, duration, 3);
        let trace = finish_recovery_slot(&mut driver, &bus, start + duration, 3);
        let used = trace.iter().flatten().count();
        shared_slot |= used == 3;
        for (register, width) in trace.into_iter().flatten() {
            match (register, width) {
                (REG_TORQUE_ENABLE, 3..=9) => counts[0] += 1,
                (REG_PRESENT_POSITION_L, 2) => counts[1] += 1,
                (REG_PRESENT_POSITION_L, 8) => counts[2] += 1,
                other => panic!("unexpected recovery read {other:?}"),
            }
        }
        if index < 3 {
            bus.clock.inner.advance(start + RELEASE_PERIOD - bus.clock.now());
        }
    }
    assert!(shared_slot);
    assert!(counts[0] >= 4);
    assert_eq!(counts[1..], [0, 8]);
    assert!(bus.clock.now() - recovery_started_at < Duration::from_millis(100));
    assert!(driver.is_hardware_disarmed_confirmed());
    assert_eq!(driver.enable_state(), armd::driver::EnableState::Disabled);
    assert!(!driver.has_any_joint_enabled() && !driver.has_known_partial_enable());
    assert!(driver.is_feedback_valid());
    assert!(driver.feedback_all_within(AXES, Duration::from_millis(100)));
    assert_eq!(driver.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    assert_eq!(bus.observed().2, 0);
}

#[test]
fn disarmed_recovery_defers_the_second_read_on_budget_or_cutoff() {
    for (duration, tx_budget, torque_delay) in [
        (Duration::from_millis(18), 1, None),
        (Duration::from_millis(5), 3, Some(Duration::from_millis(10))),
    ] {
        let bus = Bus::new(true);
        let mut driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect());
        // Start after the torque reply-shape reuse guard has elapsed.
        bus.clock.inner.advance(Duration::from_millis(150));
        let start = schedule_with_limits(&mut driver, &bus, 0, duration, tx_budget);
        bus.wire.lock().unwrap().delay_next_torque = torque_delay;
        let trace = finish_recovery_slot(&mut driver, &bus, start + duration, tx_budget);
        assert!(matches!(trace, [Some((REG_TORQUE_ENABLE, 3..=9)), None, None]));
        assert!(!driver.is_hardware_disarmed_confirmed());
    }
}

fn finish_recovery_slot(
    driver: &mut FeetechArmDriver<Bus>,
    bus: &Bus,
    cutoff: Instant,
    tx_budget: u16,
) -> [Option<(u8, u8)>; 3] {
    bus.wire.lock().unwrap().recovery_cutoff = Some(cutoff);
    let ext = driver.rt_ext_mut().unwrap();
    let used = no_alloc(|| {
        ext.service_post_output().unwrap();
        ext.end_release()
    });
    assert!(bus.clock.now() <= cutoff);
    assert!(used.tx <= tx_budget && used.rx <= 64, "{used:?}");
    let mut wire = bus.wire.lock().unwrap();
    wire.recovery_cutoff = None;
    let len = wire.scheduled_trace_len.unwrap();
    let mut trace = [None; 3];
    assert_eq!(usize::from(used.tx), len);
    assert!(len <= trace.len());
    for (read, &(op, register, width, _)) in trace.iter_mut().zip(&wire.scheduled_trace[..len]) {
        assert_eq!(op, INST_SYNC_READ);
        *read = Some((register, width));
    }
    trace
}
