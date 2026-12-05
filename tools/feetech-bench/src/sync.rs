use super::*;
use feetech_bench::codec::{BROADCAST, SYNC_READ};
use std::collections::BTreeMap;

pub fn parse_u8(value: &str) -> std::result::Result<u8, String> {
    match value.strip_prefix("0x") {
        Some(hex) => u8::from_str_radix(hex, 16),
        None => value.parse(),
    }
    .map_err(|e| e.to_string())
}

/// Per requested ID: what the reply contained.
#[derive(Debug, PartialEq, Eq)]
pub struct IdResult {
    pub id: u8,
    pub frames: usize,
    pub checksum_ok: bool,
    pub error: u8,
    pub payload_len: usize,
    pub valid: bool,
}

pub fn classify(rx: &[u8], ids: &[u8], len: usize) -> Vec<IdResult> {
    let frames = codec::statuses(rx);
    ids.iter()
        .map(|&id| {
            let own: Vec<_> = frames.iter().filter(|f| f.id == id).collect();
            let first = own.first();
            let checksum_ok = first.is_some_and(|f| f.checksum_ok);
            let error = first.map_or(0, |f| f.error);
            let payload_len = first.map_or(0, |f| f.payload.len());
            IdResult {
                id,
                frames: own.len(),
                checksum_ok,
                error,
                payload_len,
                valid: own.len() == 1 && checksum_ok && error == 0 && payload_len == len,
            }
        })
        .collect()
}

fn count(map: &mut BTreeMap<usize, u64>, key: usize) {
    *map.entry(key).or_default() += 1;
}

fn json_map(map: &BTreeMap<usize, u64>) -> Value {
    Value::Object(map.iter().map(|(k, v)| (k.to_string(), json!(v))).collect())
}

pub fn sync_read(
    line: &mut Line,
    report: &mut Report<impl Write>,
    ids: &[u8],
    addr: u8,
    len: u8,
    reps: u32,
) -> Result<Value> {
    let mut params = vec![addr, len];
    params.extend_from_slice(ids);
    let tx = codec::packet(BROADCAST, SYNC_READ, &params);
    let mut chunks_total = BTreeMap::new();
    let mut chunks_reply = BTreeMap::new();
    let mut bytes_per_chunk = BTreeMap::new();
    let (mut invalid, mut missing_ids, mut short_exchanges) = (0u64, 0u64, 0u64);
    let mut max_span_ns = 0u64;
    let mut max_first_rx_ns = 0u64;
    for rep in 0..reps {
        let sample = line.exchange(&tx, &[], READ_WINDOW, false)?;
        let rx = codec::strip_echo(&sample.rx, &tx);
        let results = classify(rx, ids, usize::from(len));
        let bad = results.iter().filter(|r| !r.valid).count() as u64;
        invalid += u64::from(bad > 0);
        missing_ids += results.iter().filter(|r| r.frames == 0).count() as u64;
        short_exchanges += u64::from(rx.len() != ids.len() * (usize::from(len) + 6));
        // A chunk carries reply bytes when it ends after the echo.
        let mut seen = 0;
        let mut reply_chunks = Vec::new();
        for &(time, n) in &sample.chunks {
            seen += n;
            count(&mut bytes_per_chunk, n);
            if seen > sample.echo_bytes {
                reply_chunks.push(time);
            }
        }
        count(&mut chunks_total, sample.chunks.len());
        count(&mut chunks_reply, reply_chunks.len());
        if let (Some(first), Some(last)) = (reply_chunks.first(), reply_chunks.last()) {
            max_span_ns = max_span_ns.max(last.duration_since(*first).as_nanos() as u64);
            max_first_rx_ns =
                max_first_rx_ns.max(first.duration_since(sample.write_return).as_nanos() as u64);
        }
        let chunk_list: Vec<_> = sample
            .chunks
            .iter()
            .map(|&(time, n)| {
                json!({"bytes": n,
                    "write_return_to_read_ns": time.saturating_duration_since(sample.write_return).as_nanos() as u64})
            })
            .collect();
        let per_id: Vec<_> = results
            .iter()
            .map(|r| {
                json!({"id": r.id, "frames": r.frames, "checksum_ok": r.checksum_ok,
                    "error": r.error, "payload_len": r.payload_len, "valid": r.valid})
            })
            .collect();
        report.exchange(
            "sync_read",
            &tx,
            &sample,
            json!({"ids": ids, "addr": addr, "len": len, "rep": rep,
                "read_chunks": chunk_list, "per_id": per_id}),
        )?;
    }
    Ok(
        json!({"command": "sync-read", "status": if invalid == 0 {"ok"} else {"failed"},
        "ids": ids, "addr": addr, "len": len, "reps": reps,
        "expected_reply_bytes": ids.len() * (usize::from(len) + 6),
        "exchanges_invalid": invalid, "ids_missing": missing_ids,
        "exchanges_wrong_byte_count": short_exchanges,
        "read_chunks_per_exchange": json_map(&chunks_total),
        "reply_chunks_per_exchange": json_map(&chunks_reply),
        "bytes_per_chunk": json_map(&bytes_per_chunk),
        "max_first_to_last_reply_rx_ns": max_span_ns,
        "max_write_return_to_first_reply_rx_ns": max_first_rx_ns}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reply(id: u8, error: u8, payload: &[u8]) -> Vec<u8> {
        // Status packets share the framing and checksum of instruction packets.
        codec::packet(id, error, payload)
    }

    #[test]
    fn classifies_each_id() {
        let mut rx = reply(1, 0, &[7]);
        rx.extend(reply(2, 0, &[9]));
        let bad = reply(3, 0, &[1]);
        rx.extend(&bad[..bad.len() - 1]);
        rx.push(bad[bad.len() - 1] ^ 0xff);
        let out = classify(&rx, &[1, 2, 3, 4], 1);
        assert!(out[0].valid && out[1].valid);
        assert!(!out[2].valid && !out[2].checksum_ok);
        assert_eq!((out[3].frames, out[3].valid), (0, false));
    }

    #[test]
    fn flags_error_byte_and_wrong_length() {
        let mut rx = reply(1, 0x20, &[7]);
        rx.extend(reply(2, 0, &[1, 2]));
        let out = classify(&rx, &[1, 2], 1);
        assert_eq!((out[0].error, out[0].valid), (0x20, false));
        assert_eq!((out[1].payload_len, out[1].valid), (2, false));
    }

    #[test]
    fn parses_hex_and_decimal() {
        assert_eq!(parse_u8("0x38"), Ok(0x38));
        assert_eq!(parse_u8("40"), Ok(40));
        assert!(parse_u8("0x1ff").is_err());
    }
}
