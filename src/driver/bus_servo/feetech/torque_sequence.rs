//! Attribute torque readbacks by the rotating SYNC_READ payload length.

use std::time::{Duration, Instant};

use crate::driver::rt_contract::{TorqueEvidence, TorqueReg};

pub(super) const LENGTHS: [u8; 7] = [3, 4, 5, 6, 7, 9, 10];
const REUSE: Duration = Duration::from_millis(150);
const AXES: usize = u64::BITS as usize;

#[derive(Clone, Copy)]
enum Reply {
    Missing,
    Matched {
        state: TorqueReg,
        received_at: Instant,
    },
    Rejected,
}

struct Read {
    len: u8,
    seq: u64,
    axes: u64,
    replies: [Reply; AXES],
}

pub(in crate::driver::bus_servo) struct TorqueSequence {
    opened_at: Option<Instant>,
    last_attempts: [Option<Instant>; LENGTHS.len()],
    next: usize,
    seq: u64,
    active: Option<Read>,
    last_read_seq: u64,
    evidence: [TorqueEvidence; AXES],
    last_len: [u8; AXES],
    last_received_at: [Option<Instant>; AXES],
}

impl TorqueSequence {
    pub(in crate::driver::bus_servo) fn new() -> Self {
        Self {
            opened_at: None,
            last_attempts: [None; LENGTHS.len()],
            next: 0,
            seq: 0,
            active: None,
            last_read_seq: 0,
            evidence: [TorqueEvidence::UNKNOWN; AXES],
            last_len: [0; AXES],
            last_received_at: [None; AXES],
        }
    }

    pub(in crate::driver::bus_servo) fn reset(&mut self, opened_at: Instant) {
        *self = Self {
            opened_at: Some(opened_at),
            seq: self.seq,
            ..Self::new()
        };
    }

    pub(in crate::driver::bus_servo) fn next_len(&self, now: Instant) -> Option<u8> {
        let opened_at = self.opened_at?;
        if self.active.is_some()
            || now.saturating_duration_since(opened_at) < REUSE
            || self.last_attempts[self.next]
                .is_some_and(|last| now.saturating_duration_since(last) < REUSE)
        {
            return None;
        }
        Some(LENGTHS[self.next])
    }

    /// Call for an attempted or ambiguous TX, even when submission failed.
    pub(in crate::driver::bus_servo) fn attempt(&mut self, now: Instant, mask: u64) -> Option<u8> {
        if mask == 0 {
            return None;
        }
        let len = self.next_len(now)?;
        self.last_attempts[self.next] = Some(now);
        self.next = (self.next + 1) % LENGTHS.len();
        self.seq = self.seq.saturating_add(1);
        self.active = Some(Read {
            len,
            seq: self.seq,
            axes: mask,
            replies: [Reply::Missing; AXES],
        });
        Some(len)
    }

    /// The line passes only checksum-valid, attributed status replies.
    pub(in crate::driver::bus_servo) fn record(
        &mut self,
        axis: usize,
        params: &[u8],
        received_at: Instant,
    ) {
        let Some(read) = self.active.as_mut() else {
            return;
        };
        if axis >= AXES
            || read.axes & (1 << axis) == 0
            || params.len() != usize::from(read.len)
            || read.seq <= self.evidence[axis].last_torque_tx_seq
        {
            return;
        }
        let state = match params[0] {
            0 => TorqueReg::Off,
            1 => TorqueReg::On,
            _ => TorqueReg::Unknown,
        };
        let evidence = &mut self.evidence[axis];
        // A contradictory sample immediately withdraws the previous proof.
        // New positive evidence is committed only after the exchange drains.
        if state != evidence.state {
            evidence.reads = 0;
        }
        read.replies[axis] = match read.replies[axis] {
            Reply::Missing if state != TorqueReg::Unknown => Reply::Matched { state, received_at },
            _ => Reply::Rejected,
        };
    }

    pub(super) fn next_grouped_len(&mut self, now: Instant) -> Option<u8> {
        // Length 10 has a two-axis ceiling. The six-axis transition grid uses
        // the other shapes, each of which accommodates one complete group.
        if self.next == LENGTHS.len() - 1 && self.active.is_none() {
            self.next = 0;
        }
        self.next_len(now)
    }

    pub(in crate::driver::bus_servo) fn finish(&mut self) {
        self.finish_read(false);
    }

    pub(super) fn finish_grouped(&mut self) {
        self.finish_read(true);
    }

    fn finish_read(&mut self, grouped: bool) {
        let Some(read) = self.active.take() else {
            return;
        };
        for axis in axes(read.axes) {
            let evidence = &mut self.evidence[axis];
            if read.seq <= evidence.last_torque_tx_seq {
                continue;
            }
            if let Reply::Matched { state, received_at } = read.replies[axis] {
                let consecutive = evidence.reads != 0
                    && (grouped || evidence.request_seq == self.last_read_seq)
                    && evidence.state == state
                    && self.last_len[axis] != read.len;
                evidence.state = state;
                evidence.request_seq = read.seq;
                evidence.at = if consecutive {
                    self.last_received_at[axis].map(|last| last.min(received_at))
                } else {
                    Some(received_at)
                };
                self.last_received_at[axis] = Some(received_at);
                evidence.reads = if consecutive { 2 } else { 1 };
                self.last_len[axis] = read.len;
            } else {
                evidence.reads = 0;
            }
        }
        self.last_read_seq = read.seq;
    }

    pub(in crate::driver::bus_servo) fn abort(&mut self) {
        if let Some(read) = self.active.take() {
            self.last_read_seq = read.seq;
            for axis in axes(read.axes) {
                self.evidence[axis].reads = 0;
            }
        }
    }

    /// Record an attempted torque-affecting TX, including implicit-enabling goal writes.
    pub(in crate::driver::bus_servo) fn invalidate(&mut self, mask: u64) {
        self.seq = self.seq.saturating_add(1);
        for axis in axes(mask) {
            self.evidence[axis].last_torque_tx_seq = self.seq;
            self.evidence[axis].reads = 0;
        }
    }

    pub(super) fn latest_at(&self, axis: usize) -> Option<Instant> {
        self.last_received_at[axis]
    }

    pub(in crate::driver::bus_servo) fn evidence(&self, axis: usize) -> TorqueEvidence {
        self.evidence
            .get(axis)
            .copied()
            .unwrap_or(TorqueEvidence::UNKNOWN)
    }
}

fn axes(mut mask: u64) -> impl Iterator<Item = usize> {
    std::iter::from_fn(move || {
        if mask == 0 {
            return None;
        }
        let axis = mask.trailing_zeros() as usize;
        mask &= mask - 1;
        Some(axis)
    })
}

#[cfg(test)]
#[path = "torque_sequence_tests.rs"]
mod tests;
