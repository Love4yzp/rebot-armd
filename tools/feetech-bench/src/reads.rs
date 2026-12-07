use super::*;
use feetech_bench::codec::{BROADCAST, SYNC_READ};

pub fn parse_ids(value: &str) -> std::result::Result<String, String> {
    ids(value)
        .map(|_| value.to_owned())
        .map_err(|e| e.to_string())
}

pub fn ids(value: &str) -> Result<Vec<u8>> {
    let list = if let Some((first, last)) = value.split_once("..") {
        (first.parse::<u8>()?..=last.parse::<u8>()?).collect()
    } else {
        value
            .split(',')
            .map(str::parse)
            .collect::<std::result::Result<Vec<u8>, _>>()?
    };
    let mut seen = [false; 7];
    if list.is_empty()
        || list
            .iter()
            .any(|&id| !IDS.contains(&id) || std::mem::replace(&mut seen[usize::from(id)], true))
    {
        return Err("IDs must be distinct and in 1..6 (inclusive)".into());
    }
    Ok(list)
}

fn snapshot(line: &mut Line, report: &mut Report<impl Write>, label: &str) -> Result<Vec<u8>> {
    let mut values = Vec::new();
    for id in IDS {
        // Single-byte reads avoid assuming the unqualified 16-byte read works.
        for addr in TORQUE..=0x37 {
            values.extend(read_register(
                line,
                report,
                label,
                id,
                addr,
                1,
                READ_WINDOW,
                false,
            )?);
        }
    }
    Ok(values)
}

pub fn lengths(
    line: &mut Line,
    report: &mut Report<impl Write>,
    ids: &[u8],
    lens: &[u8],
    reps: u32,
) -> Result<Value> {
    let before = snapshot(line, report, "snapshot_before")?;
    let mut counts = Vec::new();
    for &len in lens {
        let mut invalid_read = 0u64;
        let mut invalid_sync_read = 0u64;
        let mut params = vec![TORQUE, len];
        params.extend_from_slice(ids);
        let sync = codec::packet(BROADCAST, SYNC_READ, &params);
        for rep in 0..reps {
            for &id in ids {
                let tx = codec::packet(id, READ, &[TORQUE, len]);
                let sample = line.exchange(&tx, &[], READ_WINDOW, false)?;
                invalid_read += u64::from(!expected(
                    codec::strip_echo(&sample.rx, &tx),
                    &[id],
                    usize::from(len),
                ));
                report.exchange(
                    "read_length",
                    &tx,
                    &sample,
                    json!({"id": id, "len": len, "rep": rep}),
                )?;
            }
            let sample = line.exchange(&sync, &[], READ_WINDOW, false)?;
            invalid_sync_read += u64::from(!expected(
                codec::strip_echo(&sample.rx, &sync),
                ids,
                usize::from(len),
            ));
            report.exchange(
                "sync_read_length",
                &sync,
                &sample,
                json!({"ids": ids, "len": len, "rep": rep}),
            )?;
        }
        counts.push(json!({"len": len, "invalid_read": invalid_read, "invalid_sync_read": invalid_sync_read}));
    }
    let after = snapshot(line, report, "snapshot_after")?;
    let changes: Vec<_> = before.iter().zip(after).enumerate().filter_map(|(i, (&a,b))| {
        (a != b).then(|| json!({"id": IDS[i / 16], "addr": TORQUE + (i % 16) as u8, "before": a, "after": b}))
    }).collect();
    let ok = changes.is_empty()
        && counts
            .iter()
            .all(|n| n["invalid_read"] == 0 && n["invalid_sync_read"] == 0);
    Ok(
        json!({"command": "b2-lengths", "status": if ok {"ok"} else {"failed"},
        "reps": reps, "lengths": counts, "register_changes": changes}),
    )
}

#[derive(Default)]
struct Histogram {
    bins: [u64; 8],
    max_ns: Option<u64>,
    missing: u64,
}

impl Histogram {
    const BOUNDS_US: [u64; 7] = [100, 250, 500, 1_000, 2_000, 10_000, 30_000];

    fn add(&mut self, value: Option<Duration>) {
        let Some(value) = value else {
            self.missing += 1;
            return;
        };
        let ns = value.as_nanos() as u64;
        let bin = Self::BOUNDS_US.partition_point(|bound| ns > bound * 1000);
        self.bins[bin] += 1;
        self.max_ns = Some(self.max_ns.unwrap_or_default().max(ns));
    }

    fn json(&self) -> Value {
        json!({"bins": self.bins, "max_ns": self.max_ns, "missing": self.missing})
    }
}

pub fn latency(line: &mut Line, report: &mut Report<impl Write>, minutes: u32) -> Result<Value> {
    let start = Instant::now();
    let duration = Duration::from_secs(u64::from(minutes) * 60);
    let mut histograms: [[Histogram; 3]; 2] = Default::default();
    let mut invalid = [0u64; 2];
    'run: loop {
        for id in IDS {
            for (index, (label, tx, len)) in [
                ("ping", codec::packet(id, PING, &[]), 0),
                ("read", codec::packet(id, READ, &[TORQUE, 1]), 1),
            ]
            .into_iter()
            .enumerate()
            {
                if start.elapsed() >= duration {
                    break 'run;
                }
                let sample = line.exchange(&tx, &[], Duration::from_millis(100), false)?;
                let rx = codec::strip_echo(&sample.rx, &tx);
                let first = sample.received.get(sample.rx.len() - rx.len()).copied();
                let last = first.and_then(|_| sample.received.last().copied());
                for (histogram, time) in
                    histograms[index]
                        .iter_mut()
                        .zip([sample.outq_zero, first, last])
                {
                    histogram.add(time.map(|t| t.duration_since(sample.write_return)));
                }
                invalid[index] += u64::from(!expected(rx, &[id], len));
                report.exchange(label, &tx, &sample, json!({"id": id}))?;
            }
        }
    }
    Ok(
        json!({"command":"b1-latency", "status":"ok", "minutes": minutes,
        "receive_window_ms": 100, "invalid_ping": invalid[0], "invalid_read": invalid[1],
        "histogram_upper_bounds_us": Histogram::BOUNDS_US,
        "metrics": ["outq_zero", "first_rx", "last_rx"],
        "ping": histograms[0].each_ref().map(Histogram::json),
        "read": histograms[1].each_ref().map(Histogram::json)}),
    )
}
