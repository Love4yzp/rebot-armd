use super::*;
use armd::driver::rt_contract::ReleaseSchedule;

fn rig() -> (FeetechArmDriver<Bus>, Bus) {
    let bus = Bus::new(true);
    let mut driver = driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect());
    enable(&mut driver, &bus, false);
    (driver, bus)
}

fn schedule(driver: &mut FeetechArmDriver<Bus>, bus: &Bus, index: u64) -> Instant {
    let start = bus.clock.now();
    let cutoff = start + Duration::from_millis(18);
    let ext = driver.rt_ext_mut().unwrap();
    ext.begin_release(ReleaseIo {
        release_seq: index + 100,
        tx_cutoff: cutoff,
        tx_remaining: 3,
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
