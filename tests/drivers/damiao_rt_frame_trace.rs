use super::*;
use armd::driver::rt_contract::ReleaseIo;

use std::fmt::Write;

fn trace_with_startup_probe(startup: bool) -> String {
    let (bus, clock) = ForwardingTestBus::new();
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2]);
    let mut frames = String::new();
    if startup {
        let mut out = [armd::driver::rt_contract::AxisProbe::Unknown; 2];
        let report = driver.rt_ext_mut().unwrap().startup_probe(
            Instant::now() + Duration::from_millis(50), &mut out,
        );
        assert!(report.complete);
        assert!(driver.is_hardware_disarmed_confirmed());
        append_frames(&mut frames, "startup", bus.take_tx());
    }
    assert!(driver.probe_hardware_disarmed_until(clock.now() + Duration::from_millis(200)));
    append_frames(&mut frames, "probe", bus.take_tx());

    let mut progress = driver.begin_torque_budgeted(true, 64).unwrap();
    for _ in 0..40 {
        if matches!(progress, TorqueProgress::Done(_)) {
            break;
        }
        clock.advance(Duration::from_millis(5));
        progress = driver
            .poll_torque_budgeted(clock.now() + Duration::from_millis(50), 64)
            .unwrap();
    }
    assert!(matches!(progress, TorqueProgress::Done(_)), "{progress:?}");
    append_frames(&mut frames, "enable", bus.take_tx());

    let targets = [JointTarget::position(0.25), JointTarget::position(-0.5)];
    for (seq, cap, label) in [(1, 1, "target"), (2, 1, "stop"), (3, 16, "stop_retry")] {
        clock.advance(Duration::from_millis(5));
        let deadline = clock.now() + Duration::from_millis(10);
        driver.rt_ext_mut().unwrap().begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: deadline,
            rx_remaining: 64,
            tx_remaining: cap,
        });
        if seq == 1 {
            assert_eq!(
                driver.write_joint_targets_bounded(&targets).unwrap(),
                TxBatchOutcome::Deferred { pending: 1 }
            );
        } else {
            driver
                .rt_ext_mut()
                .unwrap()
                .write_stop_hold(&targets)
                .unwrap();
        }
        driver.rt_ext_mut().unwrap().end_release();
        append_frames(&mut frames, label, bus.take_tx());
    }
    let deadline = clock.now();
    driver.rt_ext_mut().unwrap().begin_release(ReleaseIo {
        release_seq: 4,
        tx_cutoff: deadline,
        rx_remaining: 0,
        tx_remaining: 0,
    });
    driver
        .begin_disable_torque_budgeted(
            armd::driver::DisableKind::DisableProtective {
                reason: armd::driver::DisableProtectiveReason::ProcessExit,
            },
            0,
        )
        .unwrap();
    let used = driver.rt_ext_mut().unwrap().end_release();
    assert_eq!(used.tx, 0);
    append_frames(&mut frames, "protective", bus.take_tx());
    frames
}

fn trace() -> String {
    trace_with_startup_probe(false)
}

fn append_frames(trace: &mut String, phase: &str, frames: Vec<CanFrame>) {
    writeln!(trace, "{phase}").unwrap();
    for frame in frames {
        write!(
            trace,
            "{:08x} {} {} {:02x} ",
            frame.id,
            u8::from(frame.is_extended),
            u8::from(frame.is_rtr),
            frame.dlc
        )
        .unwrap();
        for byte in frame.data {
            write!(trace, "{byte:02x}").unwrap();
        }
        trace.push('\n');
    }
}

#[test]
fn scripted_frame_trace_matches_pre_t1() {
    // Captured by running this script through the pre-T1 driver at dfdc85a8.
    assert_eq!(trace(), include_str!("damiao_rt_frame_trace.pre-t1.txt"));
}


#[test]
fn startup_survey_prepends_one_status_query_per_axis_to_the_reference_trace() {
    let expected = concat!(
        "startup\n",
        "000007ff 0 0 08 0100cc0000000000\n",
        "000007ff 0 0 08 0200cc0000000000\n",
        include_str!("damiao_rt_frame_trace.pre-t1.txt"),
    );
    assert_eq!(trace_with_startup_probe(true), expected);
}
