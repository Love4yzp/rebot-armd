//! Bounded preallocated driver shadow staging ring and lock-free RT retirement (Gap 6 + Item 3).
//!
//! Zero heap allocations, zero frees, and zero locks on `armd-control`:
//! - On RT teardown (`ShadowDriverStaging::drop`), records undrained length and already-dropped
//!   count into the uniquely-owned `Box<DriverStagingBuf>` before atomic Treiber-stack retirement.
//! - Live owner-specific `(undrained, dropped)` mirrors in `ShadowOverflowAtomics` let
//!   `ShadowRuntime::drop` carry owner-specific loss metadata into `RetiredTailMeta` before
//!   publication, so off-thread reclaim can never miss a staging loss regardless of drop/reclaim
//!   interleaving.

use std::sync::atomic::{AtomicPtr, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Instant;

use super::shadow::{ShadowDriverObs, ShadowInput, ShadowOverflowAtomics, DRIVER_SHADOW_STAGING_CAP};
use super::{ChannelMask, MotorWriteOutcome, WriteKind};

/// Find the earliest `ShadowInput.seq` in `pending` that sorts strictly AFTER `max_kept_key`
/// (or the earliest pending input if `max_kept_key` is `None`), clamped with `fallback_seq`.
/// Ensures a short staging drain or tap overflow marks all later queued inputs unverifiable
/// BEFORE they can be compared.
#[inline]
pub(super) fn earliest_seq_after_key(
    pending: &[Option<ShadowInput>],
    head: usize,
    len: usize,
    max_kept_key: Option<(Instant, u8, u64)>,
    fallback_seq: u64,
) -> u64 {
    let cap = pending.len();
    if cap == 0 || len == 0 {
        return fallback_seq;
    }
    for i in 0..len {
        let idx = (head + i) % cap;
        if let Some(item) = pending[idx] {
            let item_key = (item.edge_instant, item.order_rank, item.order_seq);
            if max_kept_key.is_none_or(|k| item_key > k) {
                return item.seq.min(fallback_seq);
            }
        }
    }
    fallback_seq
}

/// Atomically subtract up to `max` from `atom`, returning the exact amount claimed (lock-free).
#[inline]
pub(super) fn claim_up_to(atom: &AtomicU64, max: u64) -> u64 {
    if max == 0 {
        return 0;
    }
    let mut cur = atom.load(Ordering::Acquire);
    loop {
        let take = cur.min(max);
        if take == 0 {
            return 0;
        }
        match atom.compare_exchange_weak(cur, cur - take, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => return take,
            Err(next) => cur = next,
        }
    }
}

/// Heap-backed driver staging buffer with intrusive Treiber stack link so if an `ArmDriver` is
/// dropped on `armd-control` (executor exit/unwind), its staging allocation is retired lock-free
/// and freed off-thread (0 allocs, 0 frees, 0 locks on RT teardown), carrying owner-specific
/// undrained/dropped loss metadata.
struct DriverStagingBuf {
    buf: Box<[Option<ShadowDriverObs>]>,
    undrained_at_exit: u64,
    dropped_at_exit: u64,
    owner_overflow: Option<Arc<ShadowOverflowAtomics>>,
    next_retired: *mut DriverStagingBuf,
}

// SAFETY: uniquely owned inside `ShadowDriverStaging` until retired via atomic Treiber stack.
unsafe impl Send for DriverStagingBuf {}
unsafe impl Sync for DriverStagingBuf {}

static RETIRED_DRIVER_STAGING_HEAD: AtomicPtr<DriverStagingBuf> =
    AtomicPtr::new(std::ptr::null_mut());

#[inline]
fn retire_driver_staging_buf(boxed: Box<DriverStagingBuf>) {
    let raw = Box::into_raw(boxed);
    loop {
        let head = RETIRED_DRIVER_STAGING_HEAD.load(Ordering::Acquire);
        // SAFETY: `raw` is uniquely owned before atomic publication.
        unsafe {
            (*raw).next_retired = head;
        }
        if RETIRED_DRIVER_STAGING_HEAD
            .compare_exchange_weak(head, raw, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            break;
        }
    }
}

/// Reclaim retired `DriverStagingBuf` boxes off-thread, attributing any unclaimed undrained or
/// already-dropped records to their owning `ShadowOverflowAtomics` without replaying them.
pub(super) fn reclaim_retired_driver_staging() {
    let mut cur = RETIRED_DRIVER_STAGING_HEAD.swap(std::ptr::null_mut(), Ordering::AcqRel);
    while !cur.is_null() {
        // SAFETY: exclusively reclaimed from the Treiber stack; created by `Box::into_raw`.
        let node = unsafe { Box::from_raw(cur) };
        cur = node.next_retired;
        if node.undrained_at_exit > 0 || node.dropped_at_exit > 0 {
            if let Some(ref ov) = node.owner_overflow {
                let claimed_u = claim_up_to(&ov.staging_live_undrained, node.undrained_at_exit);
                let claimed_d = claim_up_to(&ov.staging_live_dropped, node.dropped_at_exit);
                if claimed_u > 0 || claimed_d > 0 {
                    ov.record_driver_staging_exit_loss(None, claimed_u, claimed_d);
                }
            }
        }
        drop(node);
    }
}

/// Bounded preallocated staging ring embedded in each driver struct (0 RT allocs, 0 locks, 0 RT frees).
pub struct ShadowDriverStaging {
    enabled: bool,
    len: usize,
    dropped: u64,
    sample_seq: u64,
    /// Deduplicates identical pre-transport refusal spins within a single driver guard call.
    last_refusal: Option<(WriteKind, ChannelMask, MotorWriteOutcome)>,
    /// Preallocated fixed-capacity heap slice when enabled (`None` when disabled -> 0 bytes allocated).
    buf: Option<Box<DriverStagingBuf>>,
}

impl Drop for ShadowDriverStaging {
    fn drop(&mut self) {
        let undrained = self.len as u64;
        let dropped = self.dropped;
        if let Some(mut boxed) = self.buf.take() {
            // Pure field writes on uniquely owned box before atomic publication (0 alloc, 0 lock).
            boxed.undrained_at_exit = undrained;
            boxed.dropped_at_exit = dropped;
            if crate::rt_core::executor::on_rt_control_thread() || undrained > 0 || dropped > 0 {
                retire_driver_staging_buf(boxed);
            }
        }
    }
}

impl Default for ShadowDriverStaging {
    fn default() -> Self {
        Self::new(true)
    }
}

impl ShadowDriverStaging {
    pub fn new(enabled: bool) -> Self {
        let buf = if enabled {
            Some(Box::new(DriverStagingBuf {
                buf: vec![None; DRIVER_SHADOW_STAGING_CAP].into_boxed_slice(),
                undrained_at_exit: 0,
                dropped_at_exit: 0,
                owner_overflow: None,
                next_retired: std::ptr::null_mut(),
            }))
        } else {
            None
        };
        Self {
            enabled,
            len: 0,
            dropped: 0,
            sample_seq: 0,
            last_refusal: None,
            buf,
        }
    }

    /// Allocated staging slot count (`0` when disabled).
    #[inline]
    pub fn allocated_capacity(&self) -> usize {
        self.buf.as_ref().map_or(0, |b| b.buf.len())
    }

    /// Attach or detach the owning `ShadowOverflowAtomics` off-RT so retirement and live mirrors
    /// attribute staging loss to the exact owner hub.
    pub fn attach_overflow(&mut self, overflow: Option<Arc<ShadowOverflowAtomics>>) {
        let Some(ref mut inner) = self.buf else {
            return;
        };
        if let Some(ref prev) = inner.owner_overflow {
            let _ = claim_up_to(&prev.staging_live_undrained, self.len as u64);
            let _ = claim_up_to(&prev.staging_live_dropped, self.dropped);
        }
        if let Some(ref next) = overflow {
            if self.len > 0 {
                next.staging_live_undrained
                    .fetch_add(self.len as u64, Ordering::Release);
            }
            if self.dropped > 0 {
                next.staging_live_dropped
                    .fetch_add(self.dropped, Ordering::Release);
            }
        }
        inner.owner_overflow = overflow;
    }

    /// Enable or disable staging (called off-RT at driver install). Preallocates fixed buffer once.
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        self.last_refusal = None;
        if enabled {
            if self
                .buf
                .as_ref()
                .is_none_or(|b| b.buf.len() != DRIVER_SHADOW_STAGING_CAP)
            {
                self.buf = Some(Box::new(DriverStagingBuf {
                    buf: vec![None; DRIVER_SHADOW_STAGING_CAP].into_boxed_slice(),
                    undrained_at_exit: 0,
                    dropped_at_exit: 0,
                    owner_overflow: None,
                    next_retired: std::ptr::null_mut(),
                }));
            }
        } else {
            if let Some(ref inner) = self.buf {
                if let Some(ref ov) = inner.owner_overflow {
                    let _ = claim_up_to(&ov.staging_live_undrained, self.len as u64);
                    let _ = claim_up_to(&ov.staging_live_dropped, self.dropped);
                }
            }
            self.len = 0;
            self.dropped = 0;
        }
    }

    #[inline]
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    #[inline]
    pub fn next_sample_id(&mut self) -> u64 {
        self.sample_seq = self.sample_seq.wrapping_add(1).max(1);
        self.sample_seq
    }

    #[inline]
    pub fn push(&mut self, obs: ShadowDriverObs) {
        if !self.enabled {
            return;
        }
        if matches!(obs, ShadowDriverObs::WriteResult { .. }) {
            self.last_refusal = None;
        }
        let Some(ref mut inner) = self.buf else {
            self.dropped = self.dropped.saturating_add(1);
            return;
        };
        if self.len < inner.buf.len() {
            inner.buf[self.len] = Some(obs);
            self.len += 1;
            if let Some(ref ov) = inner.owner_overflow {
                ov.staging_live_undrained.fetch_add(1, Ordering::Release);
            }
        } else {
            self.dropped = self.dropped.saturating_add(1);
            if let Some(ref ov) = inner.owner_overflow {
                ov.staging_live_dropped.fetch_add(1, Ordering::Release);
            }
        }
    }

    /// Push a pre-transport write refusal, deduplicating repeated identical refusals within one
    /// driver guard call (e.g. tight blocking retry/poll loops) while always recording the first
    /// occurrence and any change in `(kind, mask, outcome)`.
    #[inline]
    pub fn push_dedup_refusal(
        &mut self,
        kind: WriteKind,
        mask: ChannelMask,
        outcome: MotorWriteOutcome,
        obs: ShadowDriverObs,
    ) {
        if !self.enabled {
            return;
        }
        let key = (kind, mask, outcome);
        if self.last_refusal == Some(key) {
            return;
        }
        self.last_refusal = Some(key);
        let Some(ref mut inner) = self.buf else {
            self.dropped = self.dropped.saturating_add(1);
            return;
        };
        if self.len < inner.buf.len() {
            inner.buf[self.len] = Some(obs);
            self.len += 1;
            if let Some(ref ov) = inner.owner_overflow {
                ov.staging_live_undrained.fetch_add(1, Ordering::Release);
            }
        } else {
            self.dropped = self.dropped.saturating_add(1);
            if let Some(ref ov) = inner.owner_overflow {
                ov.staging_live_dropped.fetch_add(1, Ordering::Release);
            }
        }
    }

    /// Copy staged observations out into `out`, returning `(copied, dropped_count)`.
    /// Resets the staging buffer cleanly with zero heap allocation.
    #[inline]
    pub fn drain_into(&mut self, out: &mut [Option<ShadowDriverObs>]) -> (usize, u64) {
        let Some(ref mut inner) = self.buf else {
            let dropped = self.dropped;
            self.len = 0;
            self.dropped = 0;
            self.last_refusal = None;
            return (0, dropped);
        };
        let prev_len = self.len;
        let prev_dropped = self.dropped;
        let count = prev_len.min(out.len()).min(inner.buf.len());
        let overflow_from_small_out = prev_len.saturating_sub(count) as u64;
        for (dst, src) in out.iter_mut().zip(inner.buf.iter_mut()).take(count) {
            *dst = src.take();
        }
        for slot in inner.buf.iter_mut().take(prev_len).skip(count) {
            *slot = None;
        }
        if let Some(ref ov) = inner.owner_overflow {
            let _ = claim_up_to(&ov.staging_live_undrained, prev_len as u64);
            let _ = claim_up_to(&ov.staging_live_dropped, prev_dropped);
            if overflow_from_small_out > 0 {
                ov.record_short_staging_drain(overflow_from_small_out);
            }
        }
        let dropped = prev_dropped.saturating_add(overflow_from_small_out);
        self.len = 0;
        self.dropped = 0;
        self.last_refusal = None;
        (count, dropped)
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}
