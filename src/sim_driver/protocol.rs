use std::hash::{BuildHasher, RandomState};
use std::io::{self, ErrorKind};
use std::net::UdpSocket;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

pub(crate) const PROTOCOL_VERSION: u32 = 2;
pub(crate) const UPDATE_PEER: &str = "update rebot-sim to protocol v2";
const CONNECT_TIMEOUT: Duration = Duration::from_secs(1);
const HELLO_RETRY: Duration = Duration::from_millis(100);
const HELLO_TIMEOUT: &str = "Simulator did not answer the protocol v2 hello. Update rebot-sim to protocol v2 and check that it is running.";

/// Only a response to this socket’s hello can establish its writer. UDP can lose or reorder
/// datagrams, so this startup exchange supplies no evidence of an applied command.
pub(super) fn connect_state(socket: &UdpSocket, dof: usize) -> io::Result<SimState> {
    let nonce = RandomState::new().hash_one(0_u8).max(1);
    let timestamp_ns = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .ok()
        .and_then(|elapsed| u64::try_from(elapsed.as_nanos()).ok())
        .filter(|&ns| ns != 0)
        .ok_or_else(|| io::Error::new(ErrorKind::InvalidData, "invalid simulator hello clock"))?;
    let hello = serde_json::to_vec(&serde_json::json!({
        "v": PROTOCOL_VERSION,
        "type": "hello",
        "seq": nonce,
        "hello_timestamp_ns": timestamp_ns,
        "targets": null,
    })).expect("serialisable");
    let deadline = Instant::now() + CONNECT_TIMEOUT;
    let mut next_hello = Instant::now();
    let mut buf = [0u8; 4096];
    loop {
        let now = Instant::now();
        if now >= deadline {
            return Err(io::Error::new(ErrorKind::TimedOut, HELLO_TIMEOUT));
        }
        if now >= next_hello {
            match socket.send(&hello) {
                Ok(_) => {}
                Err(err) if peer_unreachable(&err) || err.kind() == ErrorKind::Interrupted => {}
                Err(err) => return Err(err),
            }
            next_hello = now + HELLO_RETRY;
        }
        let remaining = deadline
            .min(next_hello)
            .saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            continue;
        }
        socket.set_read_timeout(Some(remaining))?;
        match socket.recv(&mut buf) {
            Ok(n) if Instant::now() < deadline => match decode_state(&buf[..n], dof) {
                Ok(state) if state.hello_nonce == Some(nonce) && state.writer_id != 0 => {
                    return Ok(state);
                }
                Ok(_) | Err(StateError::Invalid) => {}
                Err(StateError::V1) => {
                    return Err(io::Error::new(ErrorKind::InvalidData, UPDATE_PEER));
                }
            },
            Ok(_) => {}
            // Connected UDP may report an ICMP port-unreachable for an absent peer.
            Err(err)
                if peer_unreachable(&err)
                    || matches!(
                        err.kind(),
                        ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                    ) => {}
            Err(err) => return Err(err),
        }
    }
}

fn peer_unreachable(err: &io::Error) -> bool {
    matches!(
        err.kind(),
        ErrorKind::ConnectionRefused | ErrorKind::ConnectionReset
    )
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SimMode {
    PosVel,
    Mit,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum SimTarget {
    PosVel {
        q: f32,
        vlim: f32,
    },
    Mit {
        q: f32,
        dq: f32,
        kp: f32,
        kd: f32,
        tau: f32,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimCommand {
    pub v: u32,
    #[serde(rename = "type")]
    pub kind: String,
    pub seq: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub session: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub writer_id: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub enable: Option<bool>,
    pub targets: Option<Vec<SimTarget>>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimState {
    pub v: u32,
    #[serde(rename = "type")]
    pub kind: String,
    pub session: u64,
    pub writer_id: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hello_nonce: Option<u64>,
    pub seq: u64,
    pub applied_seq: u64,
    pub enable_seq: u64,
    pub modes: Vec<SimMode>,
    pub mode_seq: Vec<u64>,
    pub enabled: bool,
    pub q: Vec<f32>,
    pub dq: Vec<f32>,
    pub tau: Vec<f32>,
    pub temp: Vec<f32>,
    #[serde(default)]
    pub loads: Option<Vec<f32>>,
    #[serde(default)]
    pub t: f64,
}

/// Parse and validate one state datagram for `dof` joints.
pub fn parse_state(bytes: &[u8], dof: usize) -> Option<SimState> {
    decode_state(bytes, dof).ok()
}

#[derive(Debug, thiserror::Error)]
pub(super) enum StateError {
    #[error("{UPDATE_PEER}")]
    V1,
    #[error("invalid simulator state datagram")]
    Invalid,
}

pub(super) fn decode_state(bytes: &[u8], dof: usize) -> Result<SimState, StateError> {
    let state = match serde_json::from_slice::<SimState>(bytes) {
        Ok(state) => state,
        Err(_) => {
            #[derive(Deserialize)]
            struct Header<'a> {
                v: u32,
                #[serde(rename = "type")]
                kind: &'a str,
            }
            return Err(match serde_json::from_slice::<Header<'_>>(bytes) {
                Ok(Header {
                    v: 1,
                    kind: "state",
                }) => StateError::V1,
                _ => StateError::Invalid,
            });
        }
    };
    if state.v == 1 && state.kind == "state" {
        return Err(StateError::V1);
    }
    let arrays = [&state.q, &state.dq, &state.tau, &state.temp];
    let basic_valid = state.v == PROTOCOL_VERSION
        && state.kind == "state"
        && state.session != 0
        && (state.writer_id != 0 || state.applied_seq == 0)
        && state.enable_seq <= state.applied_seq
        && state.modes.len() == dof
        && state.mode_seq.len() == dof
        && state.mode_seq.iter().all(|seq| *seq <= state.applied_seq)
        && arrays
            .iter()
            .all(|a| a.len() == dof && a.iter().all(|v| v.is_finite()));
    if !basic_valid {
        return Err(StateError::Invalid);
    }
    if let Some(ref loads) = state.loads {
        if loads.len() != dof || !loads.iter().all(|v| v.is_finite()) {
            return Err(StateError::Invalid);
        }
    }
    Ok(state)
}

#[derive(Clone, Copy)]
pub(super) struct StateStamp {
    pub session: u64,
    pub writer_id: u64,
    pub seq: u64,
    pub applied_seq: u64,
    pub enable_seq: u64,
    pub enabled: bool,
}

impl From<&SimState> for StateStamp {
    fn from(state: &SimState) -> Self {
        Self {
            session: state.session,
            writer_id: state.writer_id,
            seq: state.seq,
            applied_seq: state.applied_seq,
            enable_seq: state.enable_seq,
            enabled: state.enabled,
        }
    }
}
