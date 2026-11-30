use clap::{Parser, Subcommand};
use feetech_bench::codec::{self, PING, READ, TORQUE};
use serde_json::{json, Value};
use serial::{Exchange, Line};
use std::error::Error;
use std::io::{self, Write};
use std::time::{Duration, Instant};

mod reads;
mod serial;
mod sync;
mod timing;
mod torque;

const IDS: [u8; 6] = [1, 2, 3, 4, 5, 6];
const READ_WINDOW: Duration = Duration::from_millis(35);
type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Parser)]
#[command(about = "SO-ARM101 Feetech bench on /dev/ttySC0 at 1 Mbaud, with armd stopped")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Measure READ and SYNC_READ reply lengths at 0x28
    B2Lengths {
        #[arg(long, default_value = "1..6", value_parser = reads::parse_ids)]
        ids: String,
        #[arg(long, default_value = "0x28", value_parser = ["0x28", "40"])]
        addr: String,
        #[arg(long, value_delimiter = ',', default_value = "1,3,4,5,6,7,9,10", value_parser = clap::value_parser!(u8).range(1..=16))]
        lens: Vec<u8>,
        #[arg(long, default_value_t = 200, value_parser = clap::value_parser!(u32).range(1..))]
        reps: u32,
    },
    /// Record every read() chunk of SYNC_READ replies
    SyncRead {
        #[arg(long, default_value = "1..6", value_parser = reads::parse_ids)]
        ids: String,
        #[arg(long, value_parser = sync::parse_u8)]
        addr: u8,
        #[arg(long, value_parser = clap::value_parser!(u8).range(1..=32))]
        len: u8,
        #[arg(long, default_value_t = 500, value_parser = clap::value_parser!(u32).range(1..))]
        reps: u32,
    },
    /// Measure host PING/READ latency and kernel output queue drain
    B1Latency {
        #[arg(long, default_value_t = 30, value_parser = clap::value_parser!(u32).range(1..))]
        minutes: u32,
    },
    /// Measure broadcast torque-off silence and verify all six torque registers
    B3BroadcastOff,
    /// Write goal equal to present position and monitor torque
    B4GoalAtTorque0 {
        #[arg(long, value_parser = clap::value_parser!(u8).range(1..=6))]
        id: u8,
    },
    /// Measure kernel output queue drain for short and production-size writes
    Fifo {
        #[arg(long)]
        bursts: bool,
    },
    /// Time EEPROM unlock, same-value return-delay write, and relock
    EepromAck {
        #[arg(long, value_parser = clap::value_parser!(u8).range(1..=6))]
        id: u8,
        #[arg(long)]
        i_know: bool,
    },
}

struct Report<W: Write> {
    output: W,
    origin: Instant,
    exchanges: u64,
}

impl<W: Write> Report<W> {
    fn emit(&mut self, mut data: Value) -> Result<()> {
        data["monotonic_ns"] = json!(self.origin.elapsed().as_nanos() as u64);
        serde_json::to_writer(&mut self.output, &data)?;
        self.output.write_all(b"\n")?;
        Ok(())
    }

    fn exchange(
        &mut self,
        label: &str,
        tx: &[u8],
        sample: &Exchange,
        details: Value,
    ) -> Result<()> {
        self.exchanges += 1;
        let echoed = sample.echo_bytes;
        let rx = &sample.rx[echoed..];
        let stamp = |time: Instant| time.duration_since(self.origin).as_nanos() as u64;
        let delta = |time: Instant| time.duration_since(sample.write_return).as_nanos() as u64;
        let first = sample.received.get(echoed).copied();
        let last = first.and_then(|_| sample.received.last().copied());
        let frames: Vec<_> = codec::statuses(rx)
            .into_iter()
            .map(|frame| {
                let start = sample.received[echoed + frame.offset];
                let end = sample.received[echoed + frame.offset + frame.byte_count - 1];
                json!({
                    "id": frame.id, "error": frame.error, "payload": frame.payload,
                    "checksum_ok": frame.checksum_ok, "byte_count": frame.byte_count,
                    "write_return_to_first_rx_ns": delta(start),
                    "write_return_to_last_rx_ns": delta(end),
                })
            })
            .collect();
        self.emit(json!({
            "type": "exchange", "label": label, "details": details, "tx": tx,
            "write_start_ns": stamp(sample.write_start), "write_return_ns": stamp(sample.write_return),
            "initial_outq": sample.initial_outq, "outq_zero_ns": sample.outq_zero.map(stamp),
            "write_return_to_outq_zero_ns": sample.outq_zero.map(delta),
            "first_rx_ns": first.map(stamp), "last_rx_ns": last.map(stamp),
            "write_return_to_first_rx_ns": first.map(delta), "write_return_to_last_rx_ns": last.map(delta),
            "rx": sample.rx, "reply_byte_count": rx.len(), "frames": frames, "echo_bytes": echoed,
            "torque_trip_id": sample.torque_trip,
            "raw_first_rx_ns": sample.received.first().copied().map(stamp),
            "raw_last_rx_ns": sample.received.last().copied().map(stamp),
            "echo_last_rx_ns": echoed.checked_sub(1).map(|i| stamp(sample.received[i])),
        }))?;
        if let Some(id) = sample.torque_trip {
            return Err(format!("id {id} reported nonzero torque at {label}").into());
        }
        Ok(())
    }
}

fn expected(rx: &[u8], ids: &[u8], len: usize) -> bool {
    let frames = codec::statuses(rx);
    frames.len() == ids.len()
        && rx.len() == ids.len() * (len + 6)
        && ids.iter().all(|id| {
            frames
                .iter()
                .filter(|frame| {
                    frame.id == *id
                        && frame.checksum_ok
                        && frame.error == 0
                        && frame.payload.len() == len
                })
                .count()
                == 1
        })
}

fn read_register(
    line: &mut Line,
    report: &mut Report<impl Write>,
    label: &str,
    id: u8,
    addr: u8,
    len: u8,
    window: Duration,
    cleanup: bool,
) -> Result<Vec<u8>> {
    let tx = codec::packet(id, READ, &[addr, len]);
    let sample = line.exchange(&tx, &[], window, cleanup)?;
    let rx = codec::strip_echo(&sample.rx, &tx);
    let data =
        expected(rx, &[id], usize::from(len)).then(|| codec::statuses(rx)[0].payload.to_vec());
    report.exchange(
        label,
        &tx,
        &sample,
        json!({"id": id, "addr": addr, "len": len}),
    )?;
    data.ok_or_else(|| format!("invalid {label} reply from id {id}, address {addr:#04x}").into())
}

fn execute(command: Command, line: &mut Line, report: &mut Report<impl Write>) -> Result<Value> {
    for id in IDS {
        read_register(
            line,
            report,
            "torque_preflight",
            id,
            TORQUE,
            1,
            READ_WINDOW,
            false,
        )?;
    }
    match command {
        Command::B2Lengths {
            ids, lens, reps, ..
        } => reads::lengths(line, report, &reads::ids(&ids)?, &lens, reps),
        Command::SyncRead {
            ids,
            addr,
            len,
            reps,
        } => sync::sync_read(line, report, &reads::ids(&ids)?, addr, len, reps),
        Command::B1Latency { minutes } => reads::latency(line, report, minutes),
        Command::B3BroadcastOff => torque::broadcast(line, report),
        Command::B4GoalAtTorque0 { id } => torque::goal(line, report, id),
        Command::Fifo { bursts } => timing::fifo(line, report, bursts),
        Command::EepromAck { id, .. } => timing::eeprom(line, report, id),
    }
}

fn main() -> std::process::ExitCode {
    let cli = Cli::parse();
    let origin = Instant::now();
    let mut report = Report {
        output: io::stdout().lock(),
        origin,
        exchanges: 0,
    };
    let result = (|| {
        if matches!(cli.command, Command::EepromAck { i_know: false, .. }) {
            return report_summary(
                &mut report,
                json!({"command":"eeprom-ack", "status":"skipped", "reason":"requires --i-know"}),
            );
        }
        serial::install_handlers()?;
        let mut line =
            Line::open().map_err(|error| format!("cannot acquire /dev/ttySC0: {error}"))?;
        let result = execute(cli.command, &mut line, &mut report).and_then(|summary| {
            serial::cancelled()?;
            if report_summary(&mut report, summary)? {
                line.finish();
                Ok(true)
            } else {
                Ok(false)
            }
        });
        result
    })();
    match result {
        Ok(true) => std::process::ExitCode::SUCCESS,
        Ok(false) => std::process::ExitCode::FAILURE,
        Err(error) => {
            let exchanges = report.exchanges;
            let _ = report.emit(json!({"type": "summary", "status": "error", "error": error.to_string(), "exchanges": exchanges}));
            eprintln!("{error}");
            std::process::ExitCode::FAILURE
        }
    }
}

fn report_summary(report: &mut Report<impl Write>, mut summary: Value) -> Result<bool> {
    summary["type"] = json!("summary");
    summary["exchanges"] = json!(report.exchanges);
    let ok = summary["status"] != "failed";
    report.emit(summary)?;
    report.output.flush()?;
    Ok(ok)
}
