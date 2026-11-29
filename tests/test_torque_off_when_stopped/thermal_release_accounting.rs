use super::*;
use armd::driver::rt_contract::ExemptTxClass;
use armd::rt_core::budget::ReleaseBudget;

#[test]
fn thermal_trip_charges_protective_frames_to_the_owner_release() {
    let (mut inner, bus, clock) = make_driver_rig();
    enable_torque_admitted(&mut inner).unwrap();
    inner.rt_executor_owned = true;
    bus.clear_log();
    clock.advance(Duration::from_millis(5));
    bus.with(|s| {
        s.motors[0].temperature_c = 90;
        s.push_all_feedback();
    });

    let now = clock.now();
    let mut budget = ReleaseBudget::new(1, now, now + RELEASE, 64, 16);
    inner.poll_hardware_with_budget(&mut budget, &mut || now);

    assert_eq!(inner.safety.fault_code(), Some(FaultCode::ThermalTrip));
    let disables = bus
        .tx_log()
        .iter()
        .filter(|frame| frame.data == damiao::CMD_DISABLE)
        .count();
    assert_eq!(disables, 7);
    let used = inner
        .driver
        .as_mut()
        .unwrap()
        .try_with_mut(|driver| driver.rt_ext_mut().unwrap().end_release())
        .unwrap();
    assert_eq!(
        used.exempt_tx[ExemptTxClass::ProtectiveDisable as usize],
        disables as u16
    );
}

#[test]
fn thermal_trip_charges_protective_frames_when_step2_cutoff_is_expired() {
    let (mut inner, bus, clock) = make_driver_rig();
    enable_torque_admitted(&mut inner).unwrap();
    inner.rt_executor_owned = true;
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
    let disables = bus
        .tx_log()
        .iter()
        .filter(|frame| frame.data == damiao::CMD_DISABLE)
        .count();
    assert_eq!(disables, 7);
    let used = inner
        .driver
        .as_mut()
        .unwrap()
        .try_with_mut(|driver| driver.rt_ext_mut().unwrap().end_release())
        .unwrap();
    assert_eq!(used.exempt_tx[ExemptTxClass::ProtectiveDisable as usize], 7);
}

#[test]
fn expired_step2_thermal_disable_cannot_reuse_spent_protective_allowance() {
    use armd::driver::{DisableKind, DisableProtectiveReason};

    let (mut inner, bus, clock) = make_driver_rig();
    enable_torque_admitted(&mut inner).unwrap();
    inner.rt_executor_owned = true;
    bus.clear_log();

    let limit = inner.driver.as_mut().unwrap().try_with_mut(|driver| {
        let rt = driver.rt_ext_mut().unwrap();
        assert!(rt.begin_release_accounting());
        let limit = rt.rt_io_bounds().exempt_tx[ExemptTxClass::ProtectiveDisable as usize].max_attempts;
        assert_eq!(limit % 7, 0);
        for _ in 0..limit / 7 {
            driver.begin_disable_torque_budgeted(DisableKind::DisableProtective {
                reason: DisableProtectiveReason::ProcessExit,
            }, 0).unwrap();
        }
        limit
    }).unwrap();
    assert_eq!(bus.tx_log().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(), usize::from(limit));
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
    assert!(!bus.tx_log().iter().any(|f| f.data == damiao::CMD_DISABLE));

    let used = inner.driver.as_mut().unwrap().try_with_mut(|driver| {
        driver.rt_ext_mut().unwrap().end_release()
    }).unwrap();
    assert_eq!(used.exempt_tx[ExemptTxClass::ProtectiveDisable as usize], limit);
}
