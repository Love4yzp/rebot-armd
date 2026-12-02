use super::*;

fn assert_goal_failure(
    driver: &mut FeetechArmDriver<QualificationBus>,
    first_release: u64,
    servo_id: u8,
    register: &'static str,
) {
    let mut failure = None;
    for seq in first_release..first_release + 32 {
        match release(driver, seq, false) {
            Err(error) => failure = Some(error),
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
                if driver.transport().torque.iter().any(|&value| value != 0) =>
            {
                panic!("Enable confirmed without verified GOAL_POSITION");
            }
            Ok(_) => {}
        }
        if failure.is_some() && driver.transport().torque == [0; 6] {
            break;
        }
    }
    assert!(
        matches!(failure, Some(ArmDriverError::FeetechGoalMismatch(FeetechGoalMismatchInfo {
            servo_id: actual_id,
            register: actual_register,
            observed: None,
            expected: 2114,
        })) if actual_id == servo_id && actual_register == register),
        "{failure:?}"
    );
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_goal_readback_disables_all_after_missing_reply_retries() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    driver.line.transport_mut().drop_read = Some((4, feetech::REG_GOAL_POSITION));
    enable_until_write_or_refusal(&mut driver).unwrap();
    assert_eq!(driver.transport().torque, [1; 6]);

    let first_release = driver.control_release_id + 1;
    assert_goal_failure(&mut driver, first_release, 4, "goal");
    let reads = &driver.transport().reads;
    assert_eq!(
        reads
            .iter()
            .filter(|read| (read.0, read.1, read.3) == (feetech::REG_GOAL_POSITION, 2, 0b00_1111))
            .count(),
        3,
        "{reads:?}"
    );
}

#[test]
fn feetech_goal_readback_disables_all_on_enable_expiry() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    enable_until_write_or_refusal(&mut driver).unwrap();
    assert_eq!(driver.transport().torque, [1; 6]);
    let first_release = driver.control_release_id + 1;
    driver
        .line
        .transport_mut()
        .clock
        .advance(QUALIFICATION_ENABLE_WINDOW);

    assert_goal_failure(&mut driver, first_release, 1, "Enable proof expired");
}

#[test]
fn feetech_goal_readback_disables_for_present_drift_after_enable() {
    assert_delayed_present_drift_disables(None);
    assert_delayed_present_drift_disables(Some(4));
}

fn assert_delayed_present_drift_disables(position_alarm: Option<u8>) {
    let mut driver = qualified([2048; 6], [0; 6]);
    probe(&mut driver);
    let confirmed = (1..=38)
        .find(|&seq| {
            matches!(
                release(&mut driver, seq, seq == 1).unwrap(),
                TorqueProgress::Done(TorqueOutcome::Confirmed)
            )
        })
        .expect("Enable did not confirm");
    assert_eq!(driver.transport().goal, [2048; 6]);
    assert_eq!(driver.transport().torque, [1; 6]);
    driver.line.transport_mut().present[3] = 1664;
    driver.line.transport_mut().position_alarm = position_alarm;
    let started = driver.clock_now();
    let reads_before_drift = driver.transport().reads.len();
    // One 13.6 ms ancillary read fits; authority plus pose in one slot does not.
    driver.line.transport_mut().reply_latency = Some(Duration::from_micros(13_600));

    let mut error = None;
    for seq in confirmed + 1..=confirmed + 20 {
        if let Err(err) = release_with_budget(&mut driver, seq, false, Duration::from_millis(18)) {
            error = Some(err);
        }
        if error.is_some() && driver.transport().torque == [0; 6] {
            break;
        }
    }

    assert!(
        matches!(
            error,
            Some(ArmDriverError::FeetechGoalMismatch(
                FeetechGoalMismatchInfo {
                    servo_id: 4,
                    register: "present position",
                    expected: 2048,
                    observed: Some(1664),
                }
            ))
        ),
        "{error:?}; monitor reads: {:?}",
        &driver.transport().reads[reads_before_drift..]
    );
    assert!(driver.clock_now() - started < Duration::from_millis(500));
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_goal_readback_protects_with_ordinary_release_io_closed() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    enable_until_write_or_refusal(&mut driver).unwrap();
    assert_eq!(driver.transport().torque, [1; 6]);
    let now = driver.clock_now();
    let seq = driver.control_release_id + 1;
    let cutoff = now + Duration::from_millis(18);
    driver.begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 3,
    });
    driver.set_release_schedule(Some(ReleaseSchedule {
        index: seq,
        scheduled_at: now,
        cutoff,
    }));
    driver.rt_abort_enable();
    // The executor withdraws its ordinary I/O allowance once E-stop is latched.
    driver.set_tx_release_deadline(Some(now));
    driver.tighten_release_allowance(0, 0);
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_goal_readback_checks_present_with_correct_goal() {
    let mut driver = qualified([2114; 6], [0; 6]);
    probe(&mut driver);
    enable_until_write_or_refusal(&mut driver).unwrap();
    driver.line.transport_mut().present[2] = 2074;
    driver.line.transport_mut().present[3] = 2073;
    assert_eq!(driver.transport().goal, [2114; 6]);

    let first = driver.control_release_id + 1;
    let error = (first..first + 32).find_map(|seq| release(&mut driver, seq, false).err());
    assert!(
        matches!(
            error,
            Some(ArmDriverError::FeetechGoalMismatch(
                FeetechGoalMismatchInfo {
                    servo_id: 4,
                    register: "present position",
                    expected: 2114,
                    observed: Some(2073),
                }
            ))
        ),
        "{error:?}"
    );
    assert_protective_disable_all(driver.transport());
}

#[test]
fn feetech_goal_readback_protects_if_new_goal_is_unproven_during_initial_monitor() {
    let mut driver = qualified([2048; 6], [0; 6]);
    probe(&mut driver);
    let confirmed = (1..=38)
        .find(|&seq| {
            matches!(
                release(&mut driver, seq, seq == 1).unwrap(),
                TorqueProgress::Done(TorqueOutcome::Confirmed)
            )
        })
        .expect("Enable did not confirm");

    driver.rt_record_goal_write(
        TxClass::Motion,
        &[(4, 2114)],
        1 << 3,
        driver.clock_now(),
        false,
    );
    let error = release(&mut driver, confirmed + 1, false).unwrap_err();
    assert!(
        matches!(
            error,
            ArmDriverError::FeetechGoalMismatch(FeetechGoalMismatchInfo {
                servo_id: 4,
                register: "commanded goal",
                expected: 2114,
                observed: None,
            })
        ),
        "{error:?}"
    );
    assert_protective_disable_all(driver.transport());
}
