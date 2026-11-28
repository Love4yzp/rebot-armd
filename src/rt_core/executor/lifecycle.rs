//! Executor lifecycle control, publish gate, and shared runtime state.

use super::*;

/// Lifecycle request precedence (monotonic atomic escalation on `LifecycleControl::req_kind`):
/// `ProcessExitDisable (4) > Handback (3) > CommitShutdown (2) > OrdinaryStop (1) > None (0)`.
pub(crate) const LC_REQ_NONE: u8 = 0;
pub(crate) const LC_REQ_ORDINARY_STOP: u8 = 1;
pub(crate) const LC_REQ_COMMIT_SHUTDOWN: u8 = 2;
pub(crate) const LC_REQ_HANDBACK: u8 = 3;
pub(crate) const LC_REQ_PROCESS_EXIT: u8 = 4;

/// Authoritative owner writer state published lock-freely by `armd-control`.
pub(crate) const LC_OWNER_RUNNING: u8 = 0;
pub(crate) const LC_OWNER_SAFE_HOLD: u8 = 1;
pub(crate) const LC_OWNER_HANDED_BACK: u8 = 2;
pub(crate) const LC_OWNER_DISARMED_EXITED: u8 = 3;
pub(crate) const LC_OWNER_PROCESS_EXIT_DONE: u8 = 4;

pub(super) const COMMIT_IDLE: u8 = 0;
pub(super) const COMMIT_PENDING: u8 = 1;
pub(super) const COMMIT_ACCEPTED: u8 = 2;
pub(super) const COMMIT_REFUSED: u8 = 3;
pub(super) const COMMIT_TIMED_OUT: u8 = 4;

pub(super) const HB_IDLE: u8 = 0;
pub(super) const HB_PENDING: u8 = 1;
pub(super) const HB_HANDED_BACK: u8 = 2;
pub(super) const HB_TIMED_OUT: u8 = 3;
pub(super) const HB_SAFE_HOLD: u8 = 4;

/// Outcome of an energized handback request from RT executor back to Legacy owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum HandbackFailure {
    /// Handback stalled/timed out while energized; `armd-control` retained exclusive ownership in SAFE-HOLD.
    TimedOutSafeHold,
    /// Executor already exited without handing back (e.g. disarmed exit or process exit).
    ExecutorExited,
}

/// Single lock-free atomic lifecycle arbiter shared between callers (`RtExecutorShared`,
/// `ArmSupervisor`) and `armd-control`.
///
/// `armd-control` performs ONLY lock-free atomic loads/stores/CAS and preallocated SPSC pushes —
/// zero mutex acquisitions, zero heap allocations, and zero frees.
pub(crate) struct LifecycleControl {
    pub(super) epoch: Instant,
    pub(super) next_token: AtomicU64,
    pub(super) req_kind: AtomicU8,
    pub(super) owner_state: AtomicU8,
    pub(super) commit_token: AtomicU64,
    pub(super) commit_deadline_ns: AtomicU64,
    pub(super) commit_state: AtomicU8,
    pub(super) teardown_deadline_ns: AtomicU64,
    pub(super) handback_token: AtomicU64,
    pub(super) handback_deadline_ns: AtomicU64,
    pub(super) handback_state: AtomicU8,
    /// True ONLY when the caller prepared a live periodic legacy receiver before requesting
    /// handback; bare `handback_to_legacy()` passes `false` so `armd-control` refuses energized
    /// or unknown-state transfers atomically at the owner-side commit point (DRV-F1 B4).
    pub(super) handback_has_live_receiver: AtomicBool,
    /// Single-slot lock-free ownership handoff pointer stored BEFORE `CAS(HB_PENDING -> HB_HANDED_BACK)`
    /// so `HB_HANDED_BACK` guarantees immediate payload availability without post-deadline spins (B1).
    pub(super) handback_slot: std::sync::atomic::AtomicPtr<SupervisorInner>,
    pub(crate) safe_hold: Arc<super::safe_hold::SafeHoldControl>,
}

impl Drop for LifecycleControl {
    fn drop(&mut self) {
        let raw = self
            .handback_slot
            .swap(std::ptr::null_mut(), Ordering::AcqRel);
        if !raw.is_null() {
            // SAFETY: `raw` came from `Box::into_raw` and was never claimed.
            unsafe {
                drop(Box::from_raw(raw));
            }
        }
    }
}

impl LifecycleControl {
    pub(crate) fn new(safe_hold: Arc<super::safe_hold::SafeHoldControl>) -> Self {
        Self {
            epoch: Instant::now(),
            next_token: AtomicU64::new(1),
            req_kind: AtomicU8::new(LC_REQ_NONE),
            owner_state: AtomicU8::new(LC_OWNER_RUNNING),
            commit_token: AtomicU64::new(0),
            commit_deadline_ns: AtomicU64::new(0),
            commit_state: AtomicU8::new(COMMIT_IDLE),
            teardown_deadline_ns: AtomicU64::new(0),
            handback_token: AtomicU64::new(0),
            handback_deadline_ns: AtomicU64::new(0),
            handback_state: AtomicU8::new(HB_IDLE),
            handback_has_live_receiver: AtomicBool::new(false),
            handback_slot: std::sync::atomic::AtomicPtr::new(std::ptr::null_mut()),
            safe_hold,
        }
    }

    #[inline]
    pub(super) fn to_rel_ns(&self, t: Instant) -> u64 {
        t.saturating_duration_since(self.epoch)
            .as_nanos()
            .min(u128::from(u64::MAX)) as u64
    }

    #[inline]
    pub(super) fn now_rel_ns(&self) -> u64 {
        self.to_rel_ns(Instant::now())
    }

    /// Monotonically raises `req_kind` so a lower-precedence request (e.g. `Drop` ordinary stop)
    /// can never downgrade `Handback` or `ProcessExitDisable`.
    #[inline]
    pub(crate) fn raise_request(&self, kind: u8) -> u8 {
        self.req_kind.fetch_max(kind, Ordering::AcqRel).max(kind)
    }

    #[inline]
    pub(crate) fn current_request(&self) -> u8 {
        self.req_kind.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn set_owner_state(&self, state: u8) {
        self.owner_state.store(state, Ordering::Release);
    }

    #[inline]
    pub(crate) fn owner_state(&self) -> u8 {
        self.owner_state.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn set_teardown_deadline(&self, deadline: Instant) {
        self.teardown_deadline_ns
            .store(self.to_rel_ns(deadline).max(1), Ordering::Release);
    }

    #[inline]
    pub(crate) fn teardown_deadline(&self) -> Option<Instant> {
        let rel = self.teardown_deadline_ns.load(Ordering::Acquire);
        (rel != 0).then(|| self.epoch + Duration::from_nanos(rel))
    }

    #[inline]
    pub(crate) fn commit_deadline(&self) -> Option<Instant> {
        let rel = self.commit_deadline_ns.load(Ordering::Acquire);
        (rel != 0).then(|| self.epoch + Duration::from_nanos(rel))
    }

    /// Arms a unique token-bound `CommitShutdown` window with one absolute `deadline`.
    pub(crate) fn begin_commit_shutdown(&self, deadline: Instant) -> u64 {
        let token = self.next_token.fetch_add(1, Ordering::AcqRel);
        self.commit_deadline_ns
            .store(self.to_rel_ns(deadline), Ordering::Release);
        self.commit_token.store(token, Ordering::Release);
        self.commit_state.store(COMMIT_PENDING, Ordering::Release);
        token
    }

    /// Owner-side lock-free arbitration of a token-bound `CommitShutdown` request.
    /// Rejects stale tokens and expired deadlines BEFORE mutating `core.commit_shutdown()`.
    pub(crate) fn arbitrate_commit_shutdown(
        &self,
        token: u64,
        ready_and_commit: impl FnOnce() -> bool,
    ) -> bool {
        if self.commit_token.load(Ordering::Acquire) != token {
            return false;
        }
        let dl_ns = self.commit_deadline_ns.load(Ordering::Acquire);
        if self.now_rel_ns() >= dl_ns {
            let _ = self.commit_state.compare_exchange(
                COMMIT_PENDING,
                COMMIT_TIMED_OUT,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return false;
        }
        if !ready_and_commit() {
            let _ = self.commit_state.compare_exchange(
                COMMIT_PENDING,
                COMMIT_REFUSED,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return false;
        }
        // Final atomic arbitration: accept only if caller did not time out concurrently and
        // live clock has not crossed `deadline`.
        if self.now_rel_ns() >= dl_ns {
            let _ = self.commit_state.compare_exchange(
                COMMIT_PENDING,
                COMMIT_TIMED_OUT,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return false;
        }
        let won = self
            .commit_state
            .compare_exchange(
                COMMIT_PENDING,
                COMMIT_ACCEPTED,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok();
        if won {
            self.raise_request(LC_REQ_COMMIT_SHUTDOWN);
        }
        won
    }

    /// Caller-side expiry check for `CommitShutdown`: transitions `Pending -> TimedOut` if the
    /// owner has not yet accepted, and returns the authoritative commit state (`COMMIT_ACCEPTED`
    /// wins even if the reply ring lagged behind).
    pub(crate) fn finish_commit_timeout_check(&self, token: u64) -> u8 {
        if self.commit_token.load(Ordering::Acquire) != token {
            return COMMIT_TIMED_OUT;
        }
        match self.commit_state.compare_exchange(
            COMMIT_PENDING,
            COMMIT_TIMED_OUT,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => COMMIT_TIMED_OUT,
            Err(actual) => actual,
        }
    }

    pub(crate) fn commit_accepted(&self) -> bool {
        self.commit_state.load(Ordering::Acquire) == COMMIT_ACCEPTED
    }

    /// Arms a token-bound handback obligation BEFORE signaling `control_stop`.
    pub(crate) fn begin_handback(&self, deadline: Instant, has_live_receiver: bool) -> u64 {
        let token = self.next_token.fetch_add(1, Ordering::AcqRel);
        self.handback_has_live_receiver
            .store(has_live_receiver, Ordering::Release);
        self.handback_deadline_ns
            .store(self.to_rel_ns(deadline), Ordering::Release);
        self.handback_token.store(token, Ordering::Release);
        self.handback_state.store(HB_PENDING, Ordering::Release);
        self.raise_request(LC_REQ_HANDBACK);
        token
    }

    #[inline]
    pub(crate) fn handback_has_live_receiver(&self) -> bool {
        self.handback_has_live_receiver.load(Ordering::Acquire)
    }

    /// Owner-side lock-free handback commit at a release boundary (0 allocs, 0 frees, 0 locks).
    /// Stores `Box::into_raw(core)` into `handback_slot` BEFORE publishing `HB_HANDED_BACK` so
    /// the receiver is guaranteed to claim the payload immediately on `HB_HANDED_BACK` (B1).
    /// Rejects handback if `ProcessExit` was raised (B3) or deadline expired; on rejection,
    /// atomically reclaims `core` without losing or dropping ownership.
    pub(crate) fn try_commit_handback(
        &self,
        core: Box<SupervisorInner>,
    ) -> Result<(), Box<SupervisorInner>> {
        if self.current_request() >= LC_REQ_PROCESS_EXIT {
            let _ = self.handback_state.compare_exchange(
                HB_PENDING,
                HB_SAFE_HOLD,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return Err(core);
        }
        let dl_ns = self.handback_deadline_ns.load(Ordering::Acquire);
        if self.handback_state.load(Ordering::Acquire) != HB_PENDING || self.now_rel_ns() >= dl_ns {
            let _ = self.handback_state.compare_exchange(
                HB_PENDING,
                HB_TIMED_OUT,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return Err(core);
        }
        // Publish raw pointer BEFORE CAS(Pending -> HandedBack). Only `armd-control` writes to
        // `handback_slot` and the caller reads it ONLY after observing `HB_HANDED_BACK`.
        let raw = Box::into_raw(core);
        let prev = self.handback_slot.swap(raw, Ordering::Release);
        debug_assert!(prev.is_null(), "handback_slot must be empty before commit");
        if self
            .handback_state
            .compare_exchange(
                HB_PENDING,
                HB_HANDED_BACK,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok()
        {
            self.set_owner_state(LC_OWNER_HANDED_BACK);
            Ok(())
        } else {
            let reclaimed = self
                .handback_slot
                .swap(std::ptr::null_mut(), Ordering::AcqRel);
            // SAFETY: CAS failed so receiver never claims `handback_slot`.
            Err(unsafe { Box::from_raw(reclaimed) })
        }
    }

    /// Marks handback explicitly aborted into SAFE-HOLD on `armd-control` (e.g. unverified hold or
    /// prep panic) so the caller stops waiting immediately without waiting for `deadline` (B2/B6).
    pub(crate) fn abort_handback_to_safe_hold(&self) {
        let _ = self.handback_state.compare_exchange(
            HB_PENDING,
            HB_SAFE_HOLD,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
    }

    /// Claims the handed-back `Box<SupervisorInner>` immediately after `HB_HANDED_BACK` (B1).
    pub(crate) fn take_handed_back_core(&self) -> Option<Box<SupervisorInner>> {
        let raw = self
            .handback_slot
            .swap(std::ptr::null_mut(), Ordering::AcqRel);
        if raw.is_null() {
            None
        } else {
            // SAFETY: `raw` was stored by `try_commit_handback` before `HB_HANDED_BACK`.
            Some(unsafe { Box::from_raw(raw) })
        }
    }

    /// Caller-side expiry arbitration for handback: returns `HB_HANDED_BACK` if owner already
    /// committed the transfer, or `HB_TIMED_OUT` / `HB_SAFE_HOLD` otherwise.
    pub(crate) fn finish_handback_timeout_check(&self, token: u64) -> u8 {
        if self.handback_token.load(Ordering::Acquire) != token {
            return HB_TIMED_OUT;
        }
        match self.handback_state.compare_exchange(
            HB_PENDING,
            HB_TIMED_OUT,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => HB_TIMED_OUT,
            Err(actual) => actual,
        }
    }

    pub(crate) fn handback_state(&self) -> u8 {
        self.handback_state.load(Ordering::Acquire)
    }
}

