//! Monotonic per-arm `jog_gen` gesture fence (single RT writer + lock-free off-RT abort intents).
//!
//! `jog_gen` and its paired `lease` word are written exclusively by `&mut SupervisorInner` via
//! [`JogFence::publish_rt`] as full-width `u64` values (never packed, never CAS'd, never
//! truncated). Off-RT paths (WS reader/worker) cannot advance `jog_gen` directly; they publish
//! an abort intent via [`JogFence::request_abort`] using only atomic loads and one `fetch_max`,
//! which the RT owner observes and applies on the next [`SupervisorInner::jog_gen_now`] read.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

/// Off-RT abort intent class (one lock-free slot per class, indexed by `#[repr(usize)]`).
#[repr(usize)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OffRtAbortClass {
    BacklogFull = 0,
    IngressRefused = 1,
    SubmitRefused = 2,
}

impl OffRtAbortClass {
    pub const ALL: [Self; 3] = [
        Self::BacklogFull,
        Self::IngressRefused,
        Self::SubmitRefused,
    ];

    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::BacklogFull => "BACKLOG_FULL",
            Self::IngressRefused => "INGRESS_REFUSED",
            Self::SubmitRefused => "SUBMIT_REFUSED",
        }
    }
}

/// Shared lock-free, zero-allocation `jog_gen` publication and off-RT abort intent table.
#[derive(Debug, Clone)]
pub struct JogFence {
    gen: Arc<AtomicU64>,
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    lease: Arc<AtomicU64>,
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    abort_req: Arc<[AtomicU64; 3]>,
}

impl Default for JogFence {
    fn default() -> Self {
        Self::new()
    }
}

impl JogFence {
    pub fn new() -> Self {
        Self {
            gen: Arc::new(AtomicU64::new(1)),
            lease: Arc::new(AtomicU64::new(0)),
            abort_req: Arc::new([
                AtomicU64::new(0),
                AtomicU64::new(0),
                AtomicU64::new(0),
            ]),
        }
    }

    #[inline]
    pub fn current(&self) -> u64 {
        self.gen.load(Ordering::Acquire)
    }

    /// Read-only shared handle to the published `jog_gen` atomic (e.g. for `TargetWriter`).
    #[inline]
    pub fn gen_atomic(&self) -> Arc<AtomicU64> {
        Arc::clone(&self.gen)
    }

    /// Publishes the RT owner's new `(gen, lease)` pair (`lease` stored before `gen`, SeqCst).
    /// MUST only be called by `&mut SupervisorInner`.
    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    pub(crate) fn publish_rt(&self, gen: u64, lease: u64) {
        self.lease.store(lease, Ordering::SeqCst);
        self.gen.store(gen, Ordering::SeqCst);
    }

    /// Publishes a lock-free off-RT abort intent for `armed` iff the published `gen` equals `armed`
    /// and the paired `lease` equals `frame_lease` (two atomic loads + one `fetch_max`; zero
    /// `Snapshot`, zero mutex, zero retry loop).
    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    pub fn request_abort(
        &self,
        frame_lease: u64,
        armed: u64,
        class: OffRtAbortClass,
    ) -> bool {
        if armed == 0 {
            return false;
        }
        if self.gen.load(Ordering::SeqCst) != armed {
            return false;
        }
        if self.lease.load(Ordering::SeqCst) != frame_lease {
            return false;
        }
        self.abort_req[class as usize].fetch_max(armed, Ordering::Release);
        true
    }

    /// Returns the first off-RT abort class whose recorded generation matches `gen`.
    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    pub(crate) fn matching_abort_class_rt(&self, gen: u64) -> Option<OffRtAbortClass> {
        OffRtAbortClass::ALL
            .into_iter()
            .find(|&class| self.abort_req[class as usize].load(Ordering::Acquire) == gen)
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;

    #[test]
    fn publish_rt_and_request_abort_support_full_u64_without_aliasing() {
        let fence = JogFence::new();
        assert_eq!(fence.current(), 1);
        assert_eq!(fence.matching_abort_class_rt(1), None);

        let high_gen = (1u64 << 32) + 1;
        let high_lease = (1u64 << 26) + 1;
        fence.publish_rt(high_gen, high_lease);
        assert_eq!(fence.current(), high_gen);
        assert_eq!(fence.gen_atomic().load(Ordering::Acquire), high_gen);

        // Aliased 26-bit lease `1` and unleased `0` must be strict no-ops.
        assert!(!fence.request_abort(1, high_gen, OffRtAbortClass::BacklogFull));
        assert!(!fence.request_abort(0, high_gen, OffRtAbortClass::BacklogFull));
        // Aliased 32-bit gen `1` and `0` must be strict no-ops.
        assert!(!fence.request_abort(high_lease, 1, OffRtAbortClass::IngressRefused));
        assert!(!fence.request_abort(high_lease, 0, OffRtAbortClass::IngressRefused));
        assert_eq!(fence.matching_abort_class_rt(high_gen), None);

        // Matching full-u64 lease and gen records the abort intent.
        assert!(fence.request_abort(high_lease, high_gen, OffRtAbortClass::IngressRefused));
        assert_eq!(
            fence.matching_abort_class_rt(high_gen),
            Some(OffRtAbortClass::IngressRefused)
        );
        assert_eq!(fence.matching_abort_class_rt(1), None);

        // Earlier class priority (`BacklogFull` before `IngressRefused`) holds when both match.
        assert!(fence.request_abort(high_lease, high_gen, OffRtAbortClass::BacklogFull));
        assert_eq!(
            fence.matching_abort_class_rt(high_gen),
            Some(OffRtAbortClass::BacklogFull)
        );

        // Once RT advances past `high_gen`, the stale intent no longer matches and old armed is rejected.
        fence.publish_rt(high_gen + 1, high_lease);
        assert_eq!(fence.matching_abort_class_rt(high_gen + 1), None);
        assert!(!fence.request_abort(high_lease, high_gen, OffRtAbortClass::BacklogFull));
    }

    #[test]
    fn request_abort_respects_lease_zero_mode() {
        let fence = JogFence::new();
        fence.publish_rt(7, 0);

        // Mismatched non-zero lease is rejected when lease == 0.
        assert!(!fence.request_abort(1, 7, OffRtAbortClass::SubmitRefused));
        assert_eq!(fence.matching_abort_class_rt(7), None);

        // Matching lease 0 succeeds when lease == 0.
        assert!(fence.request_abort(0, 7, OffRtAbortClass::SubmitRefused));
        assert_eq!(
            fence.matching_abort_class_rt(7),
            Some(OffRtAbortClass::SubmitRefused)
        );
        assert_eq!(OffRtAbortClass::SubmitRefused.as_str(), "SUBMIT_REFUSED");
        assert_eq!(OffRtAbortClass::BacklogFull.as_str(), "BACKLOG_FULL");
        assert_eq!(OffRtAbortClass::IngressRefused.as_str(), "INGRESS_REFUSED");
    }
}
