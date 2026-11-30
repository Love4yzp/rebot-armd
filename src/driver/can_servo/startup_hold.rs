//! Post-transmit evidence for startup SAFE-HOLD, independent of torque requests.

use std::time::{Duration, Instant};

use crate::driver::DAMIAO_FEEDBACK_VALID_WINDOW;
use crate::transport::CanTransport;

use super::{DamiaoArmDriver, DamiaoControlMode};

// A reply cannot complete this soon after a classic CAN hold frame starts.
const HOLD_REPLY_MIN_LATENCY: Duration = Duration::from_micros(50);
const HOLD_REPLY_MAX_CLOCK_DRIFT_NS: u128 = 500;

#[derive(Clone, Copy)]
pub(super) struct HoldTx {
    seq: u64,
    at: Instant,
    rx_offset_ns: Option<i128>,
    on_at: Option<Instant>,
    adverse: bool,
}

impl<C: CanTransport> DamiaoArmDriver<C> {
    pub(super) fn adopt_startup_hold_modes(&mut self) {
        for (axis, mode) in self.startup_probe.readback_modes
            [..self.motor_ids.len().min(super::MAX_MODE_JOINTS)]
            .iter()
            .copied()
            .enumerate()
        {
            let Some((mode, _)) = mode else {
                continue;
            };
            // A configured J7 emitter is the only supported path for PosForce.
            let configured_pos_force = self.pos_force.as_ref().is_some_and(|pf| pf.joint == axis);
            if (mode == DamiaoControlMode::PosForce) != configured_pos_force {
                continue;
            }
            self.joint_modes[axis] = Some(mode);
            self.verified_modes[axis] = Some(mode);
            if configured_pos_force {
                self.pos_force_verified = true;
            }
        }
    }

    pub(super) fn mark_startup_hold_tx(
        &mut self,
        axis: usize,
        seq: u64,
        at: Instant,
        rx_offset_ns: Option<i128>,
    ) {
        if let Some(slot) = self.startup_hold.get_mut(axis) {
            *slot = Some(HoldTx {
                seq,
                at,
                rx_offset_ns,
                on_at: None,
                adverse: false,
            });
        }
    }

    pub(super) fn observe_startup_hold_reply(
        &mut self,
        axis: usize,
        seq: u64,
        at: Instant,
        decode_offset_ns: Option<i128>,
        status: u8,
    ) {
        let Some(tx) = self.startup_hold.get_mut(axis).and_then(Option::as_mut) else {
            return;
        };
        // The decoder must already have crossed the RX boundary. Equality applies
        // when the last RX action before TX was the empty read that fenced the queue.
        let boundary = self.rt_feedback_boundary_seq[axis];
        if seq <= tx.seq
            || boundary == 0
            || boundary < tx.seq
            || at.saturating_duration_since(tx.at) < HOLD_REPLY_MIN_LATENCY
        {
            return;
        }
        let same_clock = match (tx.rx_offset_ns, decode_offset_ns) {
            (Some(tx_off), Some(rx_off)) => {
                tx_off.abs_diff(rx_off) <= HOLD_REPLY_MAX_CLOCK_DRIFT_NS
            }
            (None, None) => true,
            _ => false,
        };
        if !same_clock {
            return;
        }
        if status == 1 {
            tx.on_at = Some(at);
        } else {
            tx.adverse = true;
        }
    }

    pub(super) fn startup_hold_live_on_mask(&self) -> u64 {
        let mut mask = 0;
        for (axis, tx) in self.startup_hold.iter().enumerate() {
            if tx.is_some_and(|tx| {
                !tx.adverse
                    && tx
                        .on_at
                        .is_some_and(|at| self.since(at) <= DAMIAO_FEEDBACK_VALID_WINDOW)
            }) {
                mask |= 1 << axis;
            }
        }
        mask
    }
}
