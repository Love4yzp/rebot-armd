//! Post-transmit evidence for startup SAFE-HOLD, independent of torque requests.

use std::time::{Duration, Instant};

use crate::driver::{ArmDriver, Deadline, DAMIAO_FEEDBACK_VALID_WINDOW};
use crate::protocol::damiao;
use crate::transport::CanTransport;

use super::{ContinuityBypass, DamiaoArmDriver, DamiaoControlMode, TxKind, TxRefusal};

// A reply cannot complete this soon after a classic CAN hold frame starts.
const HOLD_REPLY_MIN_LATENCY: Duration = Duration::from_micros(50);
const HOLD_REPLY_MAX_CLOCK_DRIFT_NS: u128 = 500;

#[derive(Clone, Copy)]
pub(super) struct HoldFence {
    pub(super) at: Instant,
    pub(super) offset_ns: Option<i128>,
}

impl HoldFence {
    fn accepts(self, at: Instant, offset_ns: Option<i128>) -> bool {
        let clock_matches = match (self.offset_ns, offset_ns) {
            (Some(tx), Some(rx)) => tx.abs_diff(rx) <= HOLD_REPLY_MAX_CLOCK_DRIFT_NS,
            (None, None) => true,
            _ => false,
        };
        clock_matches && at.saturating_duration_since(self.at) >= HOLD_REPLY_MIN_LATENCY
    }
}

#[derive(Clone, Copy)]
enum HoldReply {
    Pending,
    On(Instant),
    Adverse,
}

#[derive(Clone, Copy)]
pub(super) struct HoldTx {
    seq: u64,
    fence: HoldFence,
    reply: HoldReply,
}

impl HoldTx {
    pub(super) fn new(seq: u64, fence: HoldFence) -> Self {
        Self { seq, fence, reply: HoldReply::Pending }
    }

    pub(super) fn on_at(&self) -> Option<Instant> {
        match self.reply {
            HoldReply::On(at) => Some(at),
            _ => None,
        }
    }

    pub(super) fn observe(&mut self, seq: u64, at: Instant, offset_ns: Option<i128>, status: u8) {
        if seq > self.seq
            && self.fence.accepts(at, offset_ns)
            && !matches!(self.reply, HoldReply::Adverse)
        {
            self.reply = if status == 1 { HoldReply::On(at) } else { HoldReply::Adverse };
        }
    }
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

    /// Seed a witness only for a stale survey axis with no outstanding request.
    /// Polling a dropped axis updates telemetry without admitting hold output.
    pub(super) fn poll_startup_hold_axes(
        &mut self,
        unheld: u64,
        waiting_for_position: u64,
        cutoff: Instant,
    ) -> u64 {
        let flush_pending = !self.can.flush_is_noop();
        if !self.startup_hold_tracking
            || !self.poll_tx_allowed()
            || self.torque_transition_pending()
            || (flush_pending && !self.can.supports_bounded_flush())
        {
            return 0;
        }
        let mut seeded = 0;
        let mut attempted = false;
        for axis in 0..self.motor_ids.len().min(super::MAX_MODE_JOINTS) {
            let bit = 1 << axis;
            if unheld & bit == 0 {
                continue;
            }
            let seed = !flush_pending && waiting_for_position & bit != 0
                && !self.awaiting_rx_boundary
                && self.rx_empty_seq == self.rx_seq
                && !self.startup_status_pending(axis);
            let motor = self.motor_ids[axis];
            let sent = self.send(
                TxKind::DisableProbe,
                None,
                Some(Deadline { at: cutoff }),
                false,
                ContinuityBypass::None,
                None,
                &mut None,
                |_| Some(damiao::build_refresh_frame(motor)),
            );
            match sent {
                Ok((_, seq, at, offset)) => {
                    attempted = true;
                    if seed {
                        self.mark_startup_hold_tx(axis, seq, at, offset);
                        seeded |= bit;
                    } else {
                        self.startup_hold[axis] = None;
                    }
                }
                Err(TxRefusal::Transport(err)) if !err.is_tx_backpressure() => {
                    attempted = true;
                    // Delivery is ambiguous. This attempt cannot seed a witness.
                    self.startup_hold[axis] = None;
                }
                Err(_) => {}
            }
        }
        if flush_pending && attempted && (self.now() >= cutoff || self.can.flush().is_err()) {
            return 0;
        }
        seeded
    }

    pub(super) fn mark_startup_hold_tx(
        &mut self,
        axis: usize,
        seq: u64,
        at: Instant,
        rx_offset_ns: Option<i128>,
    ) {
        if let Some(slot) = self.startup_hold.get_mut(axis) {
            let fence = HoldFence { at, offset_ns: rx_offset_ns };
            *slot = Some(HoldTx::new(seq, fence));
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
        if boundary != 0 && boundary >= tx.seq {
            tx.observe(seq, at, decode_offset_ns, status);
        }
    }

    pub(super) fn startup_hold_live_on_mask(&self) -> u64 {
        let mut mask = 0;
        for (axis, tx) in self.startup_hold.iter().enumerate() {
            if tx.and_then(|tx| tx.on_at())
                .is_some_and(|at| self.since(at) <= DAMIAO_FEEDBACK_VALID_WINDOW)
            {
                mask |= 1 << axis;
            }
        }
        mask
    }
}
