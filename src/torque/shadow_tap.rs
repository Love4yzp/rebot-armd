//! Post-call executor shadow tap and fixed-size per-release ordered record buffer.
//!
//! Rules (TQ-PR2 redesign):
//! 1. Non-Damiao drivers (Feetech / FashionStar / RobStride) do NOT stage shadow data inside
//!    their I/O or live decision paths. The executor records each driver's already-returned live
//!    result and pure getters AFTER the call returns into a fixed-size per-release buffer.
//! 2. Every record carries `(timestamp, order_rank, source_seq)`; the buffer sorts by
//!    `(timestamp, order_rank, source_seq)` before feeding the reducer so a quarantine/timeout at
//!    the same timestamp as a reply always sorts AFTER the reply.

use std::time::Instant;

use crate::driver::{ArmDriver, ArmDriverError, TorqueProgress};
use crate::model::JointState;
use crate::torque::shadow::{EvidenceProvenance, RxStampKind, ShadowDriverObs, ShadowInputKind};
use crate::torque::{ChannelMask, MotorWriteOutcome, WriteKind, MAX_CHANNELS};
use crate::transport::TransportError;

/// Fixed-size per-release record buffer capacity (zero RT heap allocation).
pub const RELEASE_TAP_BUF_CAP: usize = 64;

/// Ordering tie-break rank at equal timestamps: replies / writes / normal events sort first.
pub const ORDER_RANK_NORMAL: u8 = 0;

/// Ordering tie-break rank at equal timestamps: quarantines / serial timeouts sort AFTER replies.
pub const ORDER_RANK_TIMEOUT_OR_QUARANTINE: u8 = 1;

/// One timestamped, sequence-ordered record staged AFTER a driver call returns.
#[derive(Debug, Clone, Copy)]
pub struct OrderedTapRecord {
    pub timestamp: Instant,
    pub order_rank: u8,
    pub source_seq: u64,
    pub kind: ShadowInputKind,
}

/// Fixed-size per-release record buffer owned by `ShadowRuntimeInner` (preallocated once at
/// shadow enable; zero RT heap allocations).
pub struct ReleaseTapBuffer {
    buf: [Option<OrderedTapRecord>; RELEASE_TAP_BUF_CAP],
    len: usize,
    dropped: u64,
    next_source_seq: u64,
    last_axis_feedback_at: [Option<Instant>; MAX_CHANNELS],
    feedback_scratch: Vec<Option<Instant>>,
    seen_quarantine_seq: u64,
}

impl ReleaseTapBuffer {
    pub fn new() -> Self {
        Self {
            buf: [None; RELEASE_TAP_BUF_CAP],
            len: 0,
            dropped: 0,
            next_source_seq: 1,
            last_axis_feedback_at: [None; MAX_CHANNELS],
            feedback_scratch: Vec::with_capacity(MAX_CHANNELS),
            seen_quarantine_seq: 0,
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn has_pending_or_dropped(&self) -> bool {
        self.len > 0 || self.dropped > 0
    }

    #[inline]
    pub fn reset_driver_cursors(&mut self) {
        self.last_axis_feedback_at = [None; MAX_CHANNELS];
        self.seen_quarantine_seq = 0;
        self.len = 0;
        self.dropped = 0;
        self.buf = [None; RELEASE_TAP_BUF_CAP];
    }

    #[inline]
    pub fn next_seq(&mut self) -> u64 {
        let s = self.next_source_seq;
        self.next_source_seq = s.wrapping_add(1).max(1);
        s
    }

    #[inline]
    pub fn push(
        &mut self,
        timestamp: Instant,
        order_rank: u8,
        source_seq: u64,
        kind: ShadowInputKind,
    ) {
        if self.len < RELEASE_TAP_BUF_CAP {
            self.buf[self.len] = Some(OrderedTapRecord {
                timestamp,
                order_rank,
                source_seq,
                kind,
            });
            self.len += 1;
        } else {
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    #[inline]
    pub fn record_dropped(&mut self, count: u64) {
        self.dropped = self.dropped.saturating_add(count);
    }

    /// Sort staged records in-place by `(timestamp, order_rank, source_seq)` (zero alloc) and
    /// drain them in order. Returns any overflow drop count to feed the existing loss cutoff.
    pub fn sort_and_drain(
        &mut self,
        mut emit: impl FnMut(Instant, ShadowInputKind),
    ) -> u64 {
        let n = self.len;
        // Insertion sort on <= 64 items: O(n) when already ordered, 0 allocations, stable.
        for i in 1..n {
            let key = self.buf[i].expect("populated tap slot");
            let key_ord = (key.timestamp, key.order_rank, key.source_seq);
            let mut j = i;
            while j > 0 {
                let prev = self.buf[j - 1].expect("populated tap slot");
                if (prev.timestamp, prev.order_rank, prev.source_seq) <= key_ord {
                    break;
                }
                self.buf[j] = Some(prev);
                j -= 1;
            }
            self.buf[j] = Some(key);
        }
        for slot in self.buf.iter_mut().take(n) {
            if let Some(rec) = slot.take() {
                emit(rec.timestamp, rec.kind);
            }
        }
        self.len = 0;
        std::mem::replace(&mut self.dropped, 0)
    }

    /// Pull any newly recorded serial line quarantines from pure read-only driver getter.
    pub fn pull_driver_quarantines(&mut self, drv: &dyn ArmDriver) {
        let mut q_buf = [(None, 0u64); 32];
        let (copied, new_seen, dropped) = drv
            .shadow()
            .copy_line_quarantines_since(self.seen_quarantine_seq, &mut q_buf);
        self.seen_quarantine_seq = new_seen;
        if dropped > 0 {
            self.record_dropped(dropped);
        }
        for &(at_opt, q_seq) in q_buf.iter().take(copied) {
            if let Some(at) = at_opt {
                self.push(
                    at,
                    ORDER_RANK_TIMEOUT_OR_QUARANTINE,
                    q_seq,
                    ShadowInputKind::DriverObs(ShadowDriverObs::SerialTimeout {
                        device: 0,
                        now: at,
                    }),
                );
            }
        }
    }

    /// Post-call tap for driver feedback reads: inspects already-returned `states` + pure
    /// `feedback_instants_into` getter + pure `copy_line_quarantines_since` getter.
    pub fn tap_read_post_call(
        &mut self,
        drv: &dyn ArmDriver,
        states: &[JointState],
        dof: usize,
    ) {
        drv.feedback_instants_into(&mut self.feedback_scratch);
        let count = dof
            .min(MAX_CHANNELS)
            .min(states.len())
            .min(self.feedback_scratch.len());
        for axis in 0..count {
            let Some(rx_at) = self.feedback_scratch[axis] else {
                continue;
            };
            if self.last_axis_feedback_at[axis] == Some(rx_at) {
                continue;
            }
            self.last_axis_feedback_at[axis] = Some(rx_at);
            let s = &states[axis];
            if !s.position.is_finite() {
                continue;
            }
            let seq = self.next_seq();
            self.push(
                rx_at,
                ORDER_RANK_NORMAL,
                seq,
                ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                    channel: axis as u8,
                    sample_id: seq,
                    stamp: RxStampKind::Valid {
                        rx_at,
                        drift_ns: 0,
                        live_post_settle: false,
                    },
                    decode_now: rx_at,
                    position_rad: s.position,
                    velocity_rad_s: s.velocity.is_finite().then_some(s.velocity),
                    temperature_c: s.temperature.is_finite().then_some(s.temperature),
                    reported_enabled: None,
                    correlated_after_write_done: None,
                    poll_issued: None,
                    provenance: EvidenceProvenance::HardwareCausal,
                }),
            );
        }
        self.pull_driver_quarantines(drv);
    }

    /// Post-call tap for bounded motion / hold writes using the already-returned outcome and masks.
    pub fn tap_write_post_call(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        target_mask_u64: u64,
        sent_mask_u64: u64,
        unsent_outcome: MotorWriteOutcome,
        now: Instant,
    ) {
        let mut target_mask = ChannelMask::EMPTY;
        let mut outcomes = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
        for axis in 0..MAX_CHANNELS {
            let bit = 1u64 << axis;
            if (target_mask_u64 & bit) == 0 && (sent_mask_u64 & bit) == 0 {
                continue;
            }
            target_mask.insert(axis as u8);
            outcomes[axis] = if (sent_mask_u64 & bit) != 0 {
                MotorWriteOutcome::Sent
            } else {
                unsent_outcome
            };
        }
        if !target_mask.is_empty() {
            let seq = self.next_seq();
            self.push(
                now,
                ORDER_RANK_NORMAL,
                seq,
                ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                    device: 0,
                    kind,
                    write_done: now,
                    now,
                    target_mask,
                    outcomes,
                    ambiguous_gap: false,
                }),
            );
        }
        self.pull_driver_quarantines(drv);
    }

    /// Post-call tap for enable / disable start and poll calls (`begin_torque_budgeted`,
    /// `poll_torque_budgeted`, `begin_disable_torque_budgeted`, `begin_client_park_disable_with_kind`).
    pub fn tap_torque_progress_post_call(
        &mut self,
        drv: &dyn ArmDriver,
        kind: WriteKind,
        prev_dispatched_mask: u64,
        res: &Result<TorqueProgress, ArmDriverError>,
        dof: usize,
    ) {
        let count = dof.min(MAX_CHANNELS);
        let full_mask = if count >= 64 { u64::MAX } else { (1u64 << count) - 1 };
        let now = drv.clock_now();
        let (sent_mask, unsent_outcome) = match kind {
            WriteKind::Enable => match res {
                Ok(TorqueProgress::Done(_)) => (full_mask, MotorWriteOutcome::Sent),
                Ok(TorqueProgress::Pending { .. }) => (0, MotorWriteOutcome::Deferred),
                Err(err) => (0, map_driver_err_to_outcome(err)),
            },
            WriteKind::DisableRequested | WriteKind::DisableProtective => {
                let new_sent = (drv.disable_dispatched_mask() & !prev_dispatched_mask) & full_mask;
                let unsent = match res {
                    Ok(TorqueProgress::Done(_)) => MotorWriteOutcome::Sent,
                    Ok(TorqueProgress::Pending { .. }) => MotorWriteOutcome::Deferred,
                    Err(err) => map_driver_err_to_outcome(err),
                };
                let sent = if matches!(res, Ok(TorqueProgress::Done(_))) && new_sent == 0 {
                    full_mask
                } else {
                    new_sent
                };
                (sent, unsent)
            }
            _ => (0, MotorWriteOutcome::Deferred),
        };
        self.tap_write_post_call(drv, kind, full_mask, sent_mask, unsent_outcome, now);
    }
}

impl Default for ReleaseTapBuffer {
    fn default() -> Self {
        Self::new()
    }
}

/// Map a live `ArmDriverError` returned by a driver call to a shadow `MotorWriteOutcome`.
#[inline]
pub fn map_driver_err_to_outcome(err: &ArmDriverError) -> MotorWriteOutcome {
    match err {
        ArmDriverError::EstopInhibited
        | ArmDriverError::LeaseFenced
        | ArmDriverError::DisableRequestExpired
        | ArmDriverError::TorqueOffWouldDrop => MotorWriteOutcome::RejectedStale,
        ArmDriverError::Transport(TransportError::WouldBlock | TransportError::NoBufferSpace) => {
            MotorWriteOutcome::Deferred
        }
        _ => MotorWriteOutcome::Failed,
    }
}

impl crate::torque::shadow::ShadowRuntime {
    /// Sort and commit the fixed-size per-release tap buffer into `pending_inputs` in exact
    /// `(timestamp, order_rank, source_seq)` order, forwarding any overflow to loss cutoff.
    pub fn commit_release_tap_buffer(&mut self) {
        if !self.is_enabled() {
            return;
        }
        let has_any = self
            .inner
            .as_ref()
            .is_some_and(|i| i.tap_buf.has_pending_or_dropped());
        if !has_any {
            return;
        }
        let mut staged = [None; RELEASE_TAP_BUF_CAP];
        let mut count = 0usize;
        let dropped = self.inner.as_mut().map_or(0, |inner| {
            inner.tap_buf.sort_and_drain(|ts, kind| {
                staged[count] = Some((ts, kind));
                count += 1;
            })
        });
        for slot in staged.iter_mut().take(count) {
            if let Some((ts, kind)) = slot.take() {
                self.enqueue_at(ts, kind);
            }
        }
        if dropped > 0 {
            self.record_external_staging_loss(dropped);
        }
    }

    /// Post-call executor tap after a driver feedback read (`read_joint_states_budgeted`).
    /// For Damiao (which keeps PR1 staging), delegates to `drain_from_driver`; for
    /// Feetech/FashionStar/RobStride, records the already-returned states and pure getters.
    #[inline]
    pub fn tap_driver_read_post_call(
        &mut self,
        drv: &mut dyn ArmDriver,
        states: &[JointState],
        dof: usize,
    ) {
        if !self.is_enabled() {
            return;
        }
        if !drv.shadow().uses_post_call_executor_tap() {
            self.drain_from_driver(drv);
            return;
        }
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.tap_read_post_call(drv, states, dof);
        }
    }

    /// Post-call executor tap after a bounded motion/hold write returns.
    #[inline]
    pub fn tap_driver_write_post_call(
        &mut self,
        drv: &mut dyn ArmDriver,
        kind: WriteKind,
        target_mask_u64: u64,
        sent_mask_u64: u64,
        unsent_outcome: MotorWriteOutcome,
        now: Instant,
    ) {
        if !self.is_enabled() {
            return;
        }
        if !drv.shadow().uses_post_call_executor_tap() {
            self.drain_from_driver(drv);
            return;
        }
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.tap_write_post_call(
                drv,
                kind,
                target_mask_u64,
                sent_mask_u64,
                unsent_outcome,
                now,
            );
        }
    }

    /// Post-call executor tap after an enable/disable start or poll call returns.
    #[inline]
    pub fn tap_driver_torque_progress_post_call(
        &mut self,
        drv: &mut dyn ArmDriver,
        kind: WriteKind,
        prev_dispatched_mask: u64,
        res: &Result<TorqueProgress, ArmDriverError>,
        dof: usize,
    ) {
        if !self.is_enabled() {
            return;
        }
        if !drv.shadow().uses_post_call_executor_tap() {
            self.drain_from_driver(drv);
            return;
        }
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.tap_torque_progress_post_call(
                drv,
                kind,
                prev_dispatched_mask,
                res,
                dof,
            );
        }
    }

    /// Post-call executor tap for pure read-only serial quarantines (e.g. after `end_release`).
    #[inline]
    pub fn tap_driver_quarantines_post_call(&mut self, drv: &dyn ArmDriver) {
        if !self.is_enabled() || !drv.shadow().uses_post_call_executor_tap() {
            return;
        }
        if let Some(ref mut inner) = self.inner {
            inner.tap_buf.pull_driver_quarantines(drv);
        }
    }
}
