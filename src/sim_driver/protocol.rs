use serde::{Deserialize, Serialize};

pub(crate) const PROTOCOL_VERSION: u32 = 2;
pub(crate) const UPDATE_PEER: &str = "update rebot-sim to protocol v2";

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
    pub enable: Option<bool>,
    pub targets: Option<Vec<SimTarget>>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimState {
    pub v: u32,
    #[serde(rename = "type")]
    pub kind: String,
    pub session: u64,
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
    pub seq: u64,
    pub applied_seq: u64,
    pub enable_seq: u64,
    pub enabled: bool,
}

impl From<&SimState> for StateStamp {
    fn from(state: &SimState) -> Self {
        Self {
            session: state.session,
            seq: state.seq,
            applied_seq: state.applied_seq,
            enable_seq: state.enable_seq,
            enabled: state.enabled,
        }
    }
}
