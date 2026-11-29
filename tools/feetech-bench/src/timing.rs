use super::*;
use feetech_bench::codec::{BROADCAST, WRITE};

pub fn fifo(line: &mut Line, report: &mut Report<impl Write>, bursts: bool) -> Result<Value> {
    let short = codec::packet(BROADCAST, WRITE, &[TORQUE, 0]);
    // Match the byte count of the six-axis position-only Hold SYNC_WRITE
    // (8 + 3*6), using torque-off frames instead of writing goal registers.
    let burst = [codec::torque_off(&IDS[..1]), codec::torque_off(&IDS[1..5])].concat();
    let window = Duration::from_millis(20);
    let mut echo_count = 0;
    let mut busy_count = 0;
    let mut missing_outq_zero = 0;
    let mut max_outq_zero_ns = None;
    for rep in 0..200 {
        for (label, tx) in [
            ("short", short.as_slice()),
            ("production_size", burst.as_slice()),
        ] {
            if label == "production_size" && !bursts {
                continue;
            }
            for seed in [&[][..], burst.as_slice()] {
                let sample = line.exchange(tx, seed, window, false)?;
                echo_count += u64::from(sample.echo_bytes != 0);
                busy_count += u64::from(sample.initial_outq != 0);
                if let Some(zero) = sample.outq_zero {
                    let ns = zero.duration_since(sample.write_return).as_nanos() as u64;
                    max_outq_zero_ns = Some(max_outq_zero_ns.unwrap_or(0).max(ns));
                } else {
                    missing_outq_zero += 1;
                }
                report.exchange(
                    "fifo",
                    tx,
                    &sample,
                    json!({"rep":rep, "size": label, "seed_tx": seed}),
                )?;
            }
        }
    }
    Ok(
        json!({"command": "fifo", "status": if missing_outq_zero == 0 {"ok"} else {"failed"}, "short_bytes": short.len(),
        "production_burst_bytes": bursts.then_some(burst.len()), "busy_samples": busy_count,
        "exact_echo_samples": echo_count, "missing_outq_zero": missing_outq_zero,
        "max_write_return_to_outq_zero_ns": max_outq_zero_ns}),
    )
}

const LOCK: u8 = 0x37;
const RETURN_DELAY: u8 = 0x07;
const EEPROM_WINDOW: Duration = Duration::from_millis(100);

fn write_reg(
    line: &mut Line,
    report: &mut Report<impl Write>,
    label: &str,
    id: u8,
    register: u8,
    value: u8,
    cleanup: bool,
) -> Result<bool> {
    let tx = codec::packet(id, WRITE, &[register, value]);
    let sample = line.exchange(&tx, &[], EEPROM_WINDOW, cleanup)?;
    let ack = expected(codec::strip_echo(&sample.rx, &tx), &[id], 0);
    report.exchange(
        label,
        &tx,
        &sample,
        json!({"id": id, "register": register, "value": value, "ack_ok": ack}),
    )?;
    Ok(ack)
}

pub fn eeprom(line: &mut Line, report: &mut Report<impl Write>, id: u8) -> Result<Value> {
    let original = read_register(
        line,
        report,
        "return_delay_before",
        id,
        RETURN_DELAY,
        1,
        READ_WINDOW,
        false,
    )?[0];
    let lock = read_register(line, report, "lock_before", id, LOCK, 1, READ_WINDOW, false)?[0];
    if lock != 1 {
        return Err(format!("id {id} EEPROM must initially be locked (0x37 = 1)").into());
    }

    let exercise: Result<[bool; 3]> = (|| {
        let unlock = write_reg(line, report, "eeprom_unlock", id, LOCK, 0, false)?;
        let unlocked = read_register(
            line,
            report,
            "unlock_readback",
            id,
            LOCK,
            1,
            READ_WINDOW,
            false,
        )?;
        if unlocked != [0] {
            return Err("EEPROM unlock could not be verified".into());
        }
        // Writing the original value exercises programming without changing configuration.
        let write = write_reg(
            line,
            report,
            "eeprom_write",
            id,
            RETURN_DELAY,
            original,
            false,
        )?;
        let relock = write_reg(line, report, "eeprom_relock", id, LOCK, 1, false)?;
        Ok([unlock, write, relock])
    })();
    if exercise.is_err() || serial::cancelled().is_err() {
        if let Err(error) = line.torque_off() {
            eprintln!("broadcast torque-off before EEPROM recovery failed: {error}");
        }
    }

    // Recover even if an ACK was lost or a signal arrived after an unlock was sent.
    let delay = read_register(
        line,
        report,
        "return_delay_after",
        id,
        RETURN_DELAY,
        1,
        READ_WINDOW,
        true,
    );
    let restore = if matches!(&delay, Ok(value) if value.as_slice() == [original]) {
        Ok(())
    } else {
        restore_delay(line, report, id, original)
    };
    let lock = read_register(line, report, "lock_after", id, LOCK, 1, READ_WINDOW, true);
    if restore.is_err() || !matches!(&lock, Ok(value) if value.as_slice() == [1]) {
        write_reg(line, report, "recovery_relock", id, LOCK, 1, true)?;
        if read_register(
            line,
            report,
            "recovery_lock_readback",
            id,
            LOCK,
            1,
            READ_WINDOW,
            true,
        )? != [1]
        {
            return Err("EEPROM relock could not be verified".into());
        }
    }
    restore?;
    let ack = exercise?;
    Ok(
        json!({"command": "eeprom-ack", "status": if ack == [true; 3] {"ok"} else {"failed"},
        "id": id, "return_delay": original, "unlock_ack": ack[0], "write_ack": ack[1],
        "relock_ack": ack[2], "restored": true}),
    )
}

fn restore_delay(
    line: &mut Line,
    report: &mut Report<impl Write>,
    id: u8,
    original: u8,
) -> Result<()> {
    write_reg(line, report, "recovery_unlock", id, LOCK, 0, true)?;
    if read_register(
        line,
        report,
        "recovery_unlock_readback",
        id,
        LOCK,
        1,
        READ_WINDOW,
        true,
    )? != [0]
    {
        return Err("EEPROM recovery unlock could not be verified".into());
    }
    write_reg(
        line,
        report,
        "restore_return_delay",
        id,
        RETURN_DELAY,
        original,
        true,
    )?;
    if read_register(
        line,
        report,
        "restore_return_delay_readback",
        id,
        RETURN_DELAY,
        1,
        READ_WINDOW,
        true,
    )? != [original]
    {
        return Err("original return delay could not be verified".into());
    }
    Ok(())
}
