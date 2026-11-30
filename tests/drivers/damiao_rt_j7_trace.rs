use super::*;
use armd::driver::rt_contract::ReleaseIo;
use std::fmt::Write;

#[test]
fn scripted_j7_frame_trace_matches_pre_t1() {
    let (mut driver, bus, clock) = rig(true);
    driver.set_torque(true).unwrap();
    driver.read_joint_states().unwrap();
    let mut target = targets(-0.5);
    target[J7].velocity = Some(0.30);
    let mut trace = String::new();

    for (seq, phase) in [(1, "target"), (2, "freeze"), (3, "stop")] {
        if phase == "freeze" {
            bus.with(|s| {
                s.motors[J7].mute_feedback = true;
                s.rx.clear();
                s.pending.clear();
            });
            clock.advance(Duration::from_millis(110));
        } else {
            clock.advance(Duration::from_millis(5));
            if phase == "stop" {
                bus.with(|s| s.motors[J7].mute_feedback = false);
            }
        }
        driver.read_joint_states().unwrap();
        if phase != "freeze" {
            bus.with(|s| s.push_all_feedback());
            driver.read_joint_states().unwrap();
        }
        assert_eq!(driver.pos_force_feedback_fresh(), phase != "freeze");
        bus.clear_log();

        let cutoff = clock.now() + Duration::from_millis(10);
        driver.rt_ext_mut().unwrap().begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 16,
        });
        if phase == "stop" {
            driver
                .rt_ext_mut()
                .unwrap()
                .write_stop_hold(&target)
                .unwrap();
        } else {
            driver.write_joint_targets_bounded(&target).unwrap();
        }
        driver.rt_ext_mut().unwrap().end_release();

        let frames = bus.tx_log();
        let j7 = j7_commands(&frames);
        assert_eq!(j7.len(), 1, "{phase}");
        assert_eq!(j7[0].id, 0x307, "{phase}");
        assert_eq!(
            u16::from_le_bytes([j7[0].data[4], j7[0].data[5]]) == 0,
            phase != "target",
            "{phase}"
        );
        writeln!(trace, "{phase}").unwrap();
        for frame in frames {
            writeln!(
                trace,
                "{:08x} {} {} {:02x} {:02x?}",
                frame.id,
                u8::from(frame.is_extended),
                u8::from(frame.is_rtr),
                frame.dlc,
                frame.data
            )
            .unwrap();
        }
    }

    // Captured from the same seven-motor script at dfdc85a8.
    assert_eq!(trace, include_str!("damiao_rt_j7_trace.pre-t1.txt"));
}

#[test]
fn damiao_owner_j7_emitter_accounts_and_respects_tx_allowance() {
    for (allowance, expired, expected) in [(1, false, 1), (0, false, 0), (1, true, 0)] {
        let (mut driver, bus, clock) = rig(true);
        driver.set_torque(true).unwrap();
        bus.with(|s| s.push_all_feedback());
        driver.read_joint_states().unwrap();
        assert!(driver.pos_force_feedback_fresh());
        bus.clear_log();

        use armd::driver::PosForceIntent;
        let stamp = driver.current_j7_intent_stamp();
        let now = clock.now();
        let cutoff = if expired { now } else { now + Duration::from_millis(10) };
        driver.rt_ext_mut().unwrap().begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: allowance,
        });
        driver.emit_pos_force_j7(
            PosForceIntent::target(-0.5, Some(0.30), None, stamp), stamp,
        ).unwrap();
        let used = driver.rt_ext_mut().unwrap().end_release();
        assert_eq!(j7_commands(&bus.tx_log()).len(), expected);
        assert_eq!(used.tx, expected as u16);
    }
}

#[test]
fn damiao_stop_marks_supervisor_owned_j7_external() {
    use armd::driver::rt_contract::StopOutput;

    let arm_mask = (1 << J7) - 1;
    for (allowance, sent_mask, unsent_mask) in [(16, arm_mask, 0), (0, 0, arm_mask)] {
        let (mut driver, bus, clock) = rig(true);
        driver.set_torque(true).unwrap();
        driver.set_external_pos_force_emitter(true);
        bus.with(|s| s.push_all_feedback());
        driver.read_joint_states().unwrap();
        assert!(driver.pos_force_feedback_fresh());
        bus.clear_log();

        let rt = driver.rt_ext_mut().unwrap();
        rt.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: clock.now() + Duration::from_millis(10),
            rx_remaining: 64,
            tx_remaining: allowance,
        });
        assert_eq!(
            rt.write_stop_hold(&targets(-0.5)).unwrap(),
            StopOutput::External {
                external_mask: 1 << J7,
                sent_mask,
                unsent_mask,
                stalled_axis: None,
            }
        );
        rt.end_release();
        let frames = bus.tx_log();
        assert!(j7_commands(&frames).is_empty());
        assert_eq!(frames.len(), sent_mask.count_ones() as usize);
    }
}

#[test]
fn damiao_j7_measured_hold_tracks_only_j7_post_tx_status() {
    use armd::driver::BoundedTxExt;

    let (mut driver, bus, clock) = rig(true);
    driver.set_torque(true).unwrap();
    bus.with(|state| state.push_all_feedback());
    driver.read_joint_states().unwrap();
    bus.clear_log();
    driver.rt_ext_mut().unwrap().begin_startup_hold_tracking();

    let mask = 1 << J7;
    let report = driver.write_measured_hold_masked(mask, &targets(-1.0)).unwrap();
    assert!(report.sent_any);
    assert_eq!(j7_commands(&bus.tx_log()).len(), 1);
    assert_eq!(driver.rt_ext().unwrap().startup_hold_on_mask(), 0);

    clock.advance(Duration::from_millis(1));
    bus.with(|state| state.push_all_feedback());
    driver.read_joint_states().unwrap();
    assert_eq!(driver.rt_ext().unwrap().startup_hold_on_mask(), mask);

    bus.clear_log();
    driver.reset_standalone_tx_pass();
    let report = driver.write_measured_hold_masked(1, &targets(-1.0)).unwrap();
    assert!(report.sent_any);
    assert!(j7_commands(&bus.tx_log()).is_empty());
}
