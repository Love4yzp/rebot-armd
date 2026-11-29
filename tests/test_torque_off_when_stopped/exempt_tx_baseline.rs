use super::*;
use armd::rt_core::budget::ReleaseBudget;

/// Wire trace of the seven-axis disable pass at dfdc85a8.
fn assert_disable_passes(bus: &FakeBus, passes: usize) {
    let frames: Vec<_> = bus
        .tx_log()
        .into_iter()
        .filter(|frame| frame.data == [0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfd])
        .map(|frame| (frame.id, frame.is_extended, frame.is_rtr, frame.dlc))
        .collect();
    assert_eq!(
        frames,
        [
            (1, false, false, 8),
            (2, false, false, 8),
            (3, false, false, 8),
            (4, false, false, 8),
            (5, false, false, 8),
            (6, false, false, 8),
            (7, false, false, 8),
        ]
        .repeat(passes)
    );
}

#[test]
fn thermal_trip_with_expired_step2_cutoff_matches_pre_t1() {
    use armd::driver::{DisableKind, DisableProtectiveReason, DAMIAO_DISABLE_REPEATS};

    let (mut inner, bus, clock) = make_driver_rig();
    enable_torque_admitted(&mut inner).unwrap();
    inner.rt_executor_owned = true;

    // Earlier protective dispatches must not suppress the thermal disable pass.
    inner
        .driver
        .as_mut()
        .unwrap()
        .try_with_mut(|driver| {
            for _ in 0..=DAMIAO_DISABLE_REPEATS {
                driver
                    .begin_disable_torque_budgeted(
                        DisableKind::DisableProtective {
                            reason: DisableProtectiveReason::ProcessExit,
                        },
                        0,
                    )
                    .unwrap();
            }
        })
        .unwrap();
    bus.clear_log();
    clock.advance(Duration::from_millis(5));
    bus.with(|s| {
        s.motors[0].temperature_c = 90;
        s.push_all_feedback();
    });

    let now = clock.now();
    let margin = armd::driver::DAMIAO_TX_RELEASE_PUBLISH_MARGIN;
    let mut budget = ReleaseBudget::new(1, now + margin - RELEASE, now + margin, 64, 16);
    let poll = inner.poll_hardware_with_budget(&mut budget, &mut || now);

    assert!(poll.budget_exhausted);
    assert!(poll.rx_frames > 0);
    assert_eq!(inner.safety.fault_code(), Some(FaultCode::ThermalTrip));
    assert_disable_passes(&bus, 1);
}

#[test]
fn requested_disable_during_tx_deferral_matches_pre_t1() {
    let (mut inner, bus, clock) = make_driver_rig();
    enable_torque_admitted(&mut inner).unwrap();
    bus.with(|s| s.tx_step = Duration::from_millis(2));

    for step in 0..3 {
        if step > 0 {
            clock.advance(Duration::from_millis(10));
        }
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
        inner.safety.trigger_fault_coded(
            FaultCode::DriverWriteFailed,
            FaultReason::Other("TX deferral re-latch".into()),
        );
    }
    assert!(inner.is_torqued);
    bus.clear_log();
    bus.with(|s| s.push_all_feedback());
    assert!(matches!(
        inner.disable_torque().unwrap(),
        SafetyState::Fault(_)
    ));
    for _ in 0..5 {
        if !inner.disable_pending {
            break;
        }
        clock.advance(RELEASE);
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
        inner.safety.trigger_fault_coded(
            FaultCode::DriverWriteFailed,
            FaultReason::Other("TX deferral re-latch".into()),
        );
    }
    assert!(!inner.disable_pending);
    assert!(!inner.is_torqued);
    assert_disable_passes(&bus, 3);
}
