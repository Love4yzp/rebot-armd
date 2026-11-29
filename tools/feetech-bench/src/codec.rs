//! Wire framing and checksum adapted from armd's Feetech codec.

pub const PING: u8 = 0x01;
pub const READ: u8 = 0x02;
pub const WRITE: u8 = 0x03;
pub const SYNC_READ: u8 = 0x82;
pub const SYNC_WRITE: u8 = 0x83;
pub const BROADCAST: u8 = 0xfe;
pub const TORQUE: u8 = 0x28;

fn checksum(id: u8, length: u8, instruction_or_error: u8, params: &[u8]) -> u8 {
    let mut sum = u32::from(id) + u32::from(length) + u32::from(instruction_or_error);
    for &byte in params {
        sum += u32::from(byte);
    }
    !(sum as u8)
}

pub fn packet(id: u8, instruction: u8, params: &[u8]) -> Vec<u8> {
    let length = u8::try_from(params.len() + 2).expect("Feetech packet length");
    let mut bytes = vec![0xff, 0xff, id, length, instruction];
    bytes.extend_from_slice(params);
    bytes.push(checksum(id, length, instruction, params));
    bytes
}

pub fn torque_off(ids: &[u8]) -> Vec<u8> {
    let mut params = vec![TORQUE, 1];
    for &id in ids {
        params.extend_from_slice(&[id, 0]);
    }
    packet(BROADCAST, SYNC_WRITE, &params)
}

#[derive(Debug, PartialEq, Eq)]
pub struct Status<'a> {
    pub id: u8,
    pub error: u8,
    pub payload: &'a [u8],
    pub checksum_ok: bool,
    pub offset: usize,
    pub byte_count: usize,
}

pub fn statuses(bytes: &[u8]) -> Vec<Status<'_>> {
    let mut frames = Vec::new();
    let mut cursor = 0;
    while let Some(header) = bytes[cursor..].windows(2).position(|w| w == [0xff, 0xff]) {
        cursor += header;
        let rest = &bytes[cursor..];
        if rest.len() < 6 {
            break;
        }
        let length = usize::from(rest[3]);
        if rest[2] >= BROADCAST || !(2..=64).contains(&length) || rest.len() < 4 + length {
            cursor += 1;
            continue;
        }
        let payload = &rest[5..length + 3];
        let checksum_ok = checksum(rest[2], rest[3], rest[4], payload) == rest[length + 3];
        frames.push(Status {
            id: rest[2],
            error: rest[4],
            payload,
            checksum_ok,
            offset: cursor,
            byte_count: length + 4,
        });
        cursor += if checksum_ok { length + 4 } else { 1 };
    }
    frames
}

pub fn strip_echo<'a>(rx: &'a [u8], tx: &[u8]) -> &'a [u8] {
    if tx.is_empty() {
        rx
    } else {
        rx.strip_prefix(tx).unwrap_or(rx)
    }
}
