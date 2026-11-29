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
