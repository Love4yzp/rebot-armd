use super::*;
use feetech_bench::codec::WRITE;

pub fn broadcast(line: &mut Line, report: &mut Report<impl Write>) -> Result<Value> {
    let tx = codec::torque_off(&IDS);
    let sample = line.exchange(&tx, &[], Duration::from_millis(20), false)?;
    let silent = codec::strip_echo(&sample.rx, &tx).is_empty();
    report.exchange(
        "broadcast_torque_off",
        &tx,
        &sample,
        json!({"window_ms": 20}),
    )?;
    for id in IDS {
        read_register(
            line,
            report,
            "broadcast_readback",
            id,
            TORQUE,
            1,
            READ_WINDOW,
            false,
        )?;
    }
    Ok(
        json!({"command": "b3-broadcast-off", "status": if silent {"ok"} else {"failed"},
        "silent": silent, "window_ms": 20}),
    )
}

pub fn goal(line: &mut Line, report: &mut Report<impl Write>, id: u8) -> Result<Value> {
    let position = read_register(
        line,
        report,
        "present_position",
        id,
        0x38,
        2,
        READ_WINDOW,
        false,
    )?;
    read_register(
        line,
        report,
        "goal_torque_precheck",
        id,
        TORQUE,
        1,
        READ_WINDOW,
        false,
    )?;

    let tx = codec::packet(id, WRITE, &[0x2a, position[0], position[1]]);
    let sample = line.exchange(&tx, &[], Duration::from_millis(3), false)?;
    let first_check = sample.write_return + Duration::from_millis(5);
    // Defer JSON output until the first torque check has been dispatched.
    let mut goal_sample = Some(sample);
    for delay_ms in [5, 20, 100] {
        let deadline = first_check + Duration::from_millis(delay_ms - 5);
        serial::cancelled()?;
        std::thread::sleep(deadline.saturating_duration_since(Instant::now()));
        let check = codec::packet(id, READ, &[TORQUE, 1]);
        let checked = line.exchange(&check, &[], Duration::from_millis(10), false)?;
        if let Some(sample) = goal_sample.take() {
            report.exchange(
                "write_goal_at_present",
                &tx,
                &sample,
                json!({"id": id, "position": position}),
            )?;
        }
        let rx = codec::strip_echo(&checked.rx, &check);
        let safe = expected(rx, &[id], 1) && codec::statuses(rx)[0].payload == [0];
        report.exchange(
            "goal_torque_check",
            &check,
            &checked,
            json!({"id": id, "target_delay_ms": delay_ms}),
        )?;
        if !safe {
            return Err(format!(
                "id {id} torque was not confirmed off at the {delay_ms} ms goal check"
            )
            .into());
        }
    }
    Ok(
        json!({"command": "b4-goal-at-torque0", "status": "ok", "id": id,
        "position_bytes": position, "checks_ms": [5, 20, 100]}),
    )
}
