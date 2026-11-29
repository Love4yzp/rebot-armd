use super::*;
use armd::driver::rt_contract::{ExemptTxClass, ReleaseIo};
use armd::driver::{JointMode, JointTarget, ModeSwitchExt, TxBatchOutcome};
use armd::motor_mode::ModeTxResult;

#[test]
fn damiao_rt_continuity_uses_its_own_allowance_across_the_cutoff() {
    continuity_release(false);
}

#[test]
fn damiao_rt_continuity_and_ordinary_tx_share_the_legacy_pass_ledger() {
    continuity_release(true);
}

fn continuity_release(mixed: bool) {
    let clock = MockClock::new();
    let (bus, mut driver, _) = make_bus_and_driver(Some(clock.clone()), 16, true);
    bus.with(|s| {
        for motor in s.motors.iter_mut().take(6) {
            motor.set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_MIT);
        }
    });
    driver.set_torque(true).unwrap();
    let target = JointTarget {
        position: 0.0,
        velocity: Some(0.0),
        kp: Some(10.0),
        kd: Some(1.0),
        torque: Some(0.0),
    };
    let targets: [JointTarget; 7] = std::array::from_fn(|_| target.clone());
    let mut modes = [JointMode::Mit; 7];
    modes[6] = JointMode::Position;
    driver.set_joint_modes(&modes, &targets).unwrap();
    driver.set_mit_deadline_fence(Some(Duration::from_millis(41)), Duration::from_millis(300));
    driver.set_external_pos_force_emitter(true);
    bus.with(|s| s.push_all_feedback());
    driver.read_joint_states().unwrap();
    driver.rt_ext_mut().unwrap().begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: clock.now() + Duration::from_millis(10),
        rx_remaining: 64,
        tx_remaining: 16,
    });
    assert_eq!(
        driver.write_joint_targets_bounded(&targets).unwrap(),
        TxBatchOutcome::Complete
    );
    driver.rt_ext_mut().unwrap().end_release();

    clock.advance(Duration::from_millis(20));
    bus.with(|s| s.push_all_feedback());
    driver.read_joint_states().unwrap();
    bus.clear_log();
    bus.with(|s| {
        s.tx_step = Duration::from_millis(1);
        s.fail_tx_once_after = Some(2);
    });
    let cutoff = clock.now() + Duration::from_micros(if mixed { 20_000 } else { 2_500 });
    driver.rt_ext_mut().unwrap().begin_release(ReleaseIo {
        release_seq: 2,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: if mixed { 8 } else { 0 },
    });
    driver.service_release_watchdog_fallback(0x3f, None);
    assert!(driver.mit_fence_trip().is_none());
    assert_eq!(driver.release_budget_consumed().1, 7);
    if mixed {
        driver.sync_release_budget_limits(64, 1);
        assert!(matches!(
            driver.mode_switch_try_send_status_refresh(6, cutoff, &mut || Ok(())),
            ModeTxResult::Sent { .. }
        ));
        assert!(matches!(
            driver.mode_switch_try_send_status_refresh(6, cutoff, &mut || Ok(())),
            ModeTxResult::Backpressure
        ));
        assert_eq!(driver.release_budget_consumed().1, 8);
    }
    let used = driver.rt_ext_mut().unwrap().end_release();
    let class = ExemptTxClass::WatchdogContinuity as usize;
    let bound = driver.rt_ext().unwrap().rt_io_bounds().exempt_tx[class];
    assert!(bound.may_cross_cutoff);
    assert!(bound.max_attempts >= 7);
    assert_eq!(used.tx, u16::from(mixed));
    assert_eq!(used.exempt_tx[class], 7, "one refused attempt counts");
    bus.with(|s| {
        assert_eq!(s.tx_log.len(), 7 + usize::from(mixed));
        assert_eq!(
            s.tx_log[..7].iter().map(|f| f.id).collect::<Vec<_>>(),
            [1, 2, 3, 3, 4, 5, 6]
        );
        assert_eq!(s.tx_times.iter().flatten().any(|&at| at >= cutoff), !mixed);
    });
}
