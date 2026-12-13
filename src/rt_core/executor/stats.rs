//! RT executor statistics, atomic allocation counters, and seqlock snapshots.

use super::*;

/// Cumulative per-operation heap counters recorded on `armd-control` outside the droppable
/// diagnostic ring (zero unless `alloc_timing` is enabled with [`crate::diagnostics::alloc::TimedAlloc`]).
#[derive(Debug, Default)]
pub struct AtomicAllocCounters {
    pub alloc: AtomicU64,
    pub alloc_zeroed: AtomicU64,
    pub realloc: AtomicU64,
    pub dealloc: AtomicU64,
}

impl AtomicAllocCounters {
    #[inline]
    pub fn record(&self, delta: crate::diagnostics::alloc::AllocCounts) {
        if delta.alloc > 0 {
            self.alloc.fetch_add(delta.alloc, Ordering::AcqRel);
        }
        if delta.alloc_zeroed > 0 {
            self.alloc_zeroed.fetch_add(delta.alloc_zeroed, Ordering::AcqRel);
        }
        if delta.realloc > 0 {
            self.realloc.fetch_add(delta.realloc, Ordering::AcqRel);
        }
        if delta.dealloc > 0 {
            self.dealloc.fetch_add(delta.dealloc, Ordering::AcqRel);
        }
    }

    pub fn snapshot(&self) -> crate::diagnostics::alloc::AllocCounts {
        crate::diagnostics::alloc::AllocCounts {
            alloc: self.alloc.load(Ordering::Acquire),
            alloc_zeroed: self.alloc_zeroed.load(Ordering::Acquire),
            realloc: self.realloc.load(Ordering::Acquire),
            dealloc: self.dealloc.load(Ordering::Acquire),
        }
    }
}

/// Coherent snapshot of control-thread-written monotonic qualification counters and any
/// operator-requested baseline marker, read lock-free via [`ExecutorStats::snapshot_monotonic`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MonotonicStatsSnapshot {
    pub coherent: bool,
    pub loop_active: bool,
    pub releases_started: u64,
    pub releases_total: u64,
    pub in_flight_release_us: u64,
    pub release_us_max_ever: u64,
    pub releases_over_10ms: u64,
    pub releases_over_15ms: u64,
    pub releases_over_20ms: u64,
    pub wake_late_max_ever: u64,
    pub skipped_releases: u64,
    pub diag_dropped: u64,
    pub wake_lateness_over_1ms: u64,
    pub wake_lateness_over_5ms: u64,
    pub wake_lateness_over_10ms: u64,
    pub since_marker: Option<crate::diagnostics::tick::TickSinceMarker>,
}

pub(super) const MAX_MONOTONIC_SEQLOCK_RETRIES: usize = 64;

/// Counters the executor / periodic control thread updates with plain atomic stores.
#[derive(Debug, Default)]
pub struct ExecutorStats {
    /// Steps started.
    pub steps: AtomicU64,
    /// Whole releases completed (Release-incremented strictly AFTER `release_allocs` is updated).
    pub completed_releases: AtomicU64,
    /// Monotonic releases started since process start (control-thread incremented at wake).
    pub releases_started: AtomicU64,
    /// Monotonic completed releases since process start (control-thread written only).
    pub releases_total: AtomicU64,
    /// Monotonic start timestamp (`mono_now_ns().max(1)`) of an in-flight release, or `0` when idle.
    pub(super) in_flight_start_mono_ns: AtomicU64,
    /// Monotonic all-time maximum full `release_us` since process start, µs (control-thread written only).
    pub release_us_max_ever: AtomicU64,
    /// Monotonic releases since process start with full duration `>= 10 ms` / `>= 15 ms` / `>= 20 ms`.
    pub releases_over_10ms: AtomicU64,
    pub releases_over_15ms: AtomicU64,
    pub releases_over_20ms: AtomicU64,
    /// Monotonic all-time maximum wakeup lateness since process start, µs (control-thread written only).
    pub wake_late_max_ever: AtomicU64,
    /// Steps whose elapsed time exceeded [`LATE_LOG_AFTER`].
    pub late: AtomicU64,
    /// Elapsed time of the latest late step, microseconds.
    pub last_late_us: AtomicU64,
    /// Releases skipped because a step ended after them.
    pub skipped_releases: AtomicU64,
    /// Diagnostic `TickSample` values dropped because the off-thread ring was full.
    pub diag_dropped: AtomicU64,
    /// Cumulative releases whose raw wakeup lateness exceeded 1 ms / 5 ms / 10 ms.
    pub wake_lateness_over_1ms: AtomicU64,
    pub wake_lateness_over_5ms: AtomicU64,
    pub wake_lateness_over_10ms: AtomicU64,
    /// True while the owning periodic control loop is actively running (`control_thread_main` or
    /// `run_periodic_with_clock`); cleared via RAII guard on exit.
    pub(super) loop_active: AtomicBool,
    /// Monotonic marker request generation written ONLY by `POST /api/v1/diagnostics/tick/mark`.
    pub(super) marker_requested_gen: AtomicU64,
    /// Control-thread seqlock protecting coherent publication of all monotonic counters,
    /// `marker_ack_gen`, baseline counter snapshots, and `since_*` peaks.
    pub(super) stats_seq: AtomicU64,
    /// Control-thread acknowledged marker generation.
    pub(super) marker_ack_gen: AtomicU64,
    pub(super) base_releases_total: AtomicU64,
    pub(super) base_releases_over_10ms: AtomicU64,
    pub(super) base_releases_over_15ms: AtomicU64,
    pub(super) base_releases_over_20ms: AtomicU64,
    pub(super) base_skipped_releases: AtomicU64,
    pub(super) base_diag_dropped: AtomicU64,
    pub(super) base_wake_over_1ms: AtomicU64,
    pub(super) base_wake_over_5ms: AtomicU64,
    pub(super) base_wake_over_10ms: AtomicU64,
    pub(super) since_release_us_max: AtomicU64,
    pub(super) since_wake_late_max: AtomicU64,
    /// Monotonic count of deferred safety log events dropped due to queue overflow (never reset).
    pub safety_log_dropped: AtomicU64,
    /// Sub-release transition wakes started by `armd-control`.
    pub wakes: AtomicU64,
    /// Sub-release transition wakes completed (Release-incremented strictly AFTER `wake_allocs` is updated).
    pub completed_wakes: AtomicU64,
    /// Allocator calls observed across full sub-release wake bodies (when `alloc_timing` is enabled).
    pub wake_alloc_calls: AtomicU64,
    /// Cumulative per-op heap counts across whole releases (entry through diagnostic enqueue,
    /// publication, maintenance, reply handling, and local destruction; disjoint from wakes).
    pub release_allocs: AtomicAllocCounters,
    /// Cumulative per-op heap counts across all sub-release wakes (entry through wake service,
    /// publication, reply/ack handling, and local destruction; disjoint from releases).
    pub wake_allocs: AtomicAllocCounters,
    /// Cumulative lock acquisition attempts rejected on THIS executor's `armd-control` thread
    /// across all RT-guarded lock boundaries (isolated per executor instance).
    pub rt_lock_attempts: AtomicU64,
    /// True once `ARMD_ALLOC_TIMING=1` (`alloc_timing`) has been enabled on the control thread.
    pub alloc_timing_enabled: AtomicBool,
    /// Release sequence (`TickSample::release_seq`) of the most recent fault latch on `armd-control`.
    pub last_fault_latch_release_seq: AtomicU64,
    /// Release sequence (`TickSample::release_seq`) of the most recent E-stop applied on `armd-control`.
    pub last_estop_release_seq: AtomicU64,
    /// Release sequence (`TickSample::release_seq`) of the most recent `ClearFault` serviced on `armd-control`.
    pub last_clear_release_seq: AtomicU64,
    /// Release sequence (`TickSample::release_seq`) of the most recent injected test allocation on `armd-control`.
    pub last_inject_alloc_release_seq: AtomicU64,
    /// Optional one-shot test delay (ns) injected strictly AFTER sample staging / diag enqueue
    /// and strictly BEFORE final timestamp, sample amendment, and completion publication (0 in production).
    #[doc(hidden)]
    pub post_stats_delay_once_ns: AtomicU64,
    /// Optional one-shot test delay (ns) injected strictly AFTER sample amendment and tail-allocation
    /// accounting and strictly BEFORE the `stats_seq` completion seal (0 in production).
    #[doc(hidden)]
    pub pre_seal_delay_once_ns: AtomicU64,
    /// Optional one-shot test delay (ns) injected strictly AFTER completion publication and right
    /// BEFORE wait-entry (`sleep_until_ns`) / loop-exit check to test post-commit preemption
    /// accounting on both continuation and shutdown (0 in production).
    #[doc(hidden)]
    pub before_sleep_delay_once_ns: AtomicU64,
    /// Optional one-shot test delay (ns) injected inside Linux `sleep_until_ns` strictly AFTER the
    /// `mono_now_ns() >= at_ns` entry check and BEFORE the kernel sleep syscall (0 in production).
    #[doc(hidden)]
    pub check_to_sleep_delay_once_ns: AtomicU64,
    /// 4-byte aligned futex word mirrored from `stop` (`0` running, `1` stop requested) so Linux
    /// `FUTEX_WAIT_BITSET` atomically detects stop-before-sleep (`EAGAIN`) and wakes immediately
    /// on shutdown without spinning.
    pub(super) stop_word: AtomicU32,
    /// Monotonic `CLOCK_MONOTONIC` timestamp (`mono_now_ns().max(1)`) recorded once when
    /// [`Self::signal_stop`] is called (`0` if stop was flipped via a raw `&AtomicBool`).
    pub(super) stop_requested_mono_ns: AtomicU64,
    /// Cumulative count of off-thread `diag_amend_rx` amendments whose target sample had already
    /// been evicted from `LockFreeTickStats` (merged into `stats_writer_drops` as explicit coverage loss).
    pub amend_missed: AtomicU64,
    /// Optional lock-free tick ring attached in legacy mode (`attach_legacy_loop_stats`) so
    /// `run_periodic_with_clock` publishes each legacy sample once at release completion.
    pub(super) legacy_tick_ring: std::sync::OnceLock<Arc<crate::diagnostics::tick::LockFreeTickStats>>,
}

pub(super) struct LoopActiveGuard<'a>(&'a ExecutorStats);

impl Drop for LoopActiveGuard<'_> {
    fn drop(&mut self) {
        self.0.finalize_loop_exit(0);
    }
}

impl ExecutorStats {
    /// Records the monotonic shutdown request timestamp, sets `stop` and `stop_word`,
    /// and wakes any thread parked in Linux `FUTEX_WAIT_BITSET`.
    pub fn signal_stop(&self, stop: &AtomicBool) {
        let now = mono_now_ns().max(1);
        let _ = self.stop_requested_mono_ns.compare_exchange(
            0,
            now,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
        stop.store(true, Ordering::Release);
        self.stop_word.store(1, Ordering::Release);
        #[cfg(target_os = "linux")]
        unsafe {
            const FUTEX_WAKE: libc::c_int = 1;
            const FUTEX_PRIVATE_FLAG: libc::c_int = 128;
            libc::syscall(
                libc::SYS_futex,
                &self.stop_word as *const AtomicU32,
                FUTEX_WAKE | FUTEX_PRIVATE_FLAG,
                i32::MAX,
                std::ptr::null::<libc::timespec>(),
                std::ptr::null::<u32>(),
                0u32,
            );
        }
    }

    /// Attaches the supervisor's [`LockFreeTickStats`] ring for legacy single-completion publication.
    pub(crate) fn attach_legacy_tick_ring(&self, ring: Arc<crate::diagnostics::tick::LockFreeTickStats>) {
        let _ = self.legacy_tick_ring.set(ring);
    }

    #[inline]
    pub(crate) fn has_legacy_tick_ring(&self) -> bool {
        self.legacy_tick_ring.get().is_some()
    }

    /// Returns `true` while the owning control loop is actively running.
    #[inline]
    pub fn is_loop_active(&self) -> bool {
        self.loop_active.load(Ordering::Acquire)
    }

    /// Marks the owning control loop active inside the `stats_seq` seqlock.
    #[inline]
    pub fn mark_loop_active(&self) {
        let s0 = self.stats_seq.load(Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(1), Ordering::Relaxed);
        std::sync::atomic::fence(Ordering::Release);
        self.loop_active.store(true, Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(2), Ordering::Release);
    }

    pub(super) fn enter_loop(&self) -> LoopActiveGuard<'_> {
        self.mark_loop_active();
        LoopActiveGuard(self)
    }

    /// Atomically publishes loop shutdown inside the `stats_seq` seqlock: adds any final
    /// `exit_skips` to `skipped_releases`, clears `in_flight_start_mono_ns = 0`, and sets
    /// `loop_active = false`. Idempotent when already inactive with `exit_skips == 0`.
    #[inline]
    pub fn finalize_loop_exit(&self, exit_skips: u64) {
        if exit_skips == 0
            && !self.loop_active.load(Ordering::Relaxed)
            && self.in_flight_start_mono_ns.load(Ordering::Relaxed) == 0
        {
            return;
        }
        let s0 = self.stats_seq.load(Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(1), Ordering::Relaxed);
        std::sync::atomic::fence(Ordering::Release);
        if exit_skips > 0 {
            let skips = self.skipped_releases.load(Ordering::Relaxed).saturating_add(exit_skips);
            self.skipped_releases.store(skips, Ordering::Relaxed);
        }
        self.in_flight_start_mono_ns.store(0, Ordering::Relaxed);
        self.loop_active.store(false, Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(2), Ordering::Release);
    }

    /// Records scheduled deadlines crossed at a release-wait boundary after the prior release
    /// sealed (separate `skipped_releases` event under `stats_seq`; never rewrites sealed
    /// release durations or prior marker baselines).
    #[inline]
    pub fn record_boundary_skips(&self, skipped_delta: u64) {
        if skipped_delta == 0 {
            return;
        }
        let s0 = self.stats_seq.load(Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(1), Ordering::Relaxed);
        std::sync::atomic::fence(Ordering::Release);
        let skips = self.skipped_releases.load(Ordering::Relaxed).saturating_add(skipped_delta);
        self.skipped_releases.store(skips, Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(2), Ordering::Release);
    }

    /// Requests a coherent control-thread baseline marker (`POST /api/v1/diagnostics/tick/mark`).
    /// Writes ONLY `marker_requested_gen`; never touches any control-thread counter/peak atomic.
    pub fn request_marker(&self) -> u64 {
        self.marker_requested_gen.fetch_add(1, Ordering::AcqRel).wrapping_add(1)
    }

    /// Marks the start of one control release right after wake lateness sampling (zero allocation).
    #[inline]
    pub fn mark_release_started(&self) {
        let start_mono = mono_now_ns().max(1);
        let s0 = self.stats_seq.load(Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(1), Ordering::Relaxed);
        std::sync::atomic::fence(Ordering::Release);
        let started = self.releases_started.load(Ordering::Relaxed).saturating_add(1);
        self.releases_started.store(started, Ordering::Relaxed);
        self.in_flight_start_mono_ns.store(start_mono, Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(2), Ordering::Release);
    }

    /// Classifies raw wakeup lateness (`actual_release_start - scheduled_release`, ns), updates
    /// the cumulative `> 1 / 5 / 10 ms` counters and `wake_late_max_ever` atomically (zero
    /// allocation), and returns the saturating microsecond value for `TickSample::wake_lateness_us`.
    #[inline]
    pub fn record_wake_lateness_ns(&self, lateness_ns: u64) -> u32 {
        let (us, over_1ms, over_5ms, over_10ms) =
            crate::diagnostics::tick::classify_wake_lateness_ns(lateness_ns);
        let s0 = self.stats_seq.load(Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(1), Ordering::Relaxed);
        std::sync::atomic::fence(Ordering::Release);
        if over_1ms {
            self.wake_lateness_over_1ms.fetch_add(1, Ordering::Relaxed);
        }
        if over_5ms {
            self.wake_lateness_over_5ms.fetch_add(1, Ordering::Relaxed);
        }
        if over_10ms {
            self.wake_lateness_over_10ms.fetch_add(1, Ordering::Relaxed);
        }
        self.wake_late_max_ever.fetch_max(u64::from(us), Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(2), Ordering::Release);
        us
    }

    /// Commits one completed (or panicked) release's full monotonic qualification outcome STRICTLY
    /// LAST inside a single control-thread seqlock transaction (zero allocation, zero mutex):
    /// - atomically clears `in_flight_start_mono_ns = 0` BEFORE taking the final release end timestamp;
    /// - samples `end_ns = now_ns()` strictly AFTER all release work (sample push/amend, dispatcher
    ///   wake, B2 tail allocation accounting, and clearing `in_flight_start_mono_ns`);
    /// - computes `overrun_skipped = releases.advance_overrun(end_ns)` from that same `end_ns`;
    /// - updates `wake_lateness_over_{1,5,10}ms`, `wake_late_max_ever`, `release_us_max_ever`,
    ///   `releases_over_{10,15,20}ms`, `skipped_releases`, `diag_dropped`, active `since_marker`
    ///   peaks, any pending marker acknowledgement, and `releases_total` as the final payload store
    ///   before publishing `stats_seq` with `Ordering::Release`.
    #[inline]
    pub fn commit_release_outcome_with_clock(
        &self,
        actual_ns: u64,
        wake_lateness_ns: u64,
        wake_skipped: u64,
        diag_dropped_delta: u64,
        releases: &mut Releases,
        now_ns: impl FnOnce() -> u64,
    ) -> (u64, u64) {
        let s0 = self.stats_seq.load(Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(1), Ordering::Relaxed);
        std::sync::atomic::fence(Ordering::Release);

        self.in_flight_start_mono_ns.store(0, Ordering::Relaxed);
        let end_ns = now_ns();
        let release_ns = end_ns.saturating_sub(actual_ns);
        let overrun_skipped = releases.advance_overrun(end_ns);
        let skipped_delta = wake_skipped.saturating_add(overrun_skipped);
        let (wake_us, w1, w5, w10) = crate::diagnostics::tick::classify_wake_lateness_ns(wake_lateness_ns);
        let (rel_us, r10, r15, r20) = crate::diagnostics::tick::classify_release_duration_ns(release_ns);

        let prev_rel_max = self.release_us_max_ever.load(Ordering::Relaxed);
        if u64::from(rel_us) > prev_rel_max {
            self.release_us_max_ever.store(u64::from(rel_us), Ordering::Relaxed);
        }
        let rel_10 = self.releases_over_10ms.load(Ordering::Relaxed).saturating_add(u64::from(r10));
        self.releases_over_10ms.store(rel_10, Ordering::Relaxed);
        let rel_15 = self.releases_over_15ms.load(Ordering::Relaxed).saturating_add(u64::from(r15));
        self.releases_over_15ms.store(rel_15, Ordering::Relaxed);
        let rel_20 = self.releases_over_20ms.load(Ordering::Relaxed).saturating_add(u64::from(r20));
        self.releases_over_20ms.store(rel_20, Ordering::Relaxed);

        let prev_wake_max = self.wake_late_max_ever.load(Ordering::Relaxed);
        if u64::from(wake_us) > prev_wake_max {
            self.wake_late_max_ever.store(u64::from(wake_us), Ordering::Relaxed);
        }
        let wake_1 = self.wake_lateness_over_1ms.load(Ordering::Relaxed).saturating_add(u64::from(w1));
        self.wake_lateness_over_1ms.store(wake_1, Ordering::Relaxed);
        let wake_5 = self.wake_lateness_over_5ms.load(Ordering::Relaxed).saturating_add(u64::from(w5));
        self.wake_lateness_over_5ms.store(wake_5, Ordering::Relaxed);
        let wake_10 = self.wake_lateness_over_10ms.load(Ordering::Relaxed).saturating_add(u64::from(w10));
        self.wake_lateness_over_10ms.store(wake_10, Ordering::Relaxed);

        let skips = self.skipped_releases.load(Ordering::Relaxed).saturating_add(skipped_delta);
        self.skipped_releases.store(skips, Ordering::Relaxed);
        let diag_drops = self.diag_dropped.load(Ordering::Relaxed).saturating_add(diag_dropped_delta);
        self.diag_dropped.store(diag_drops, Ordering::Relaxed);

        let rel_total = self.releases_total.load(Ordering::Relaxed).saturating_add(1);

        let ack = self.marker_ack_gen.load(Ordering::Relaxed);
        if ack > 0 {
            let sr = self.since_release_us_max.load(Ordering::Relaxed);
            if u64::from(rel_us) > sr {
                self.since_release_us_max.store(u64::from(rel_us), Ordering::Relaxed);
            }
            let sw = self.since_wake_late_max.load(Ordering::Relaxed);
            if u64::from(wake_us) > sw {
                self.since_wake_late_max.store(u64::from(wake_us), Ordering::Relaxed);
            }
        }

        let req = self.marker_requested_gen.load(Ordering::Acquire);
        if req != ack {
            self.base_releases_total.store(rel_total, Ordering::Relaxed);
            self.base_releases_over_10ms.store(rel_10, Ordering::Relaxed);
            self.base_releases_over_15ms.store(rel_15, Ordering::Relaxed);
            self.base_releases_over_20ms.store(rel_20, Ordering::Relaxed);
            self.base_skipped_releases.store(skips, Ordering::Relaxed);
            self.base_diag_dropped.store(diag_drops, Ordering::Relaxed);
            self.base_wake_over_1ms.store(wake_1, Ordering::Relaxed);
            self.base_wake_over_5ms.store(wake_5, Ordering::Relaxed);
            self.base_wake_over_10ms.store(wake_10, Ordering::Relaxed);
            self.since_release_us_max.store(0, Ordering::Relaxed);
            self.since_wake_late_max.store(0, Ordering::Relaxed);
            self.marker_ack_gen.store(req, Ordering::Relaxed);
        }

        self.releases_total.store(rel_total, Ordering::Relaxed);
        self.stats_seq.store(s0.wrapping_add(2), Ordering::Release);
        (end_ns, release_ns)
    }

    /// Reads one atomically coherent snapshot of all monotonic counters and `since_marker`
    /// with bounded seqlock retries (never spins infinitely).
    pub fn snapshot_monotonic(&self) -> MonotonicStatsSnapshot {
        for _ in 0..MAX_MONOTONIC_SEQLOCK_RETRIES {
            let s1 = self.stats_seq.load(Ordering::Acquire);
            if s1 & 1 != 0 {
                std::hint::spin_loop();
                continue;
            }
            let loop_active = self.loop_active.load(Ordering::Relaxed);
            let releases_started = self.releases_started.load(Ordering::Relaxed);
            let releases_total = self.releases_total.load(Ordering::Relaxed);
            let in_flight_start = self.in_flight_start_mono_ns.load(Ordering::Relaxed);
            let release_us_max_ever = self.release_us_max_ever.load(Ordering::Relaxed);
            let releases_over_10ms = self.releases_over_10ms.load(Ordering::Relaxed);
            let releases_over_15ms = self.releases_over_15ms.load(Ordering::Relaxed);
            let releases_over_20ms = self.releases_over_20ms.load(Ordering::Relaxed);
            let wake_late_max_ever = self.wake_late_max_ever.load(Ordering::Relaxed);
            let skipped_releases = self.skipped_releases.load(Ordering::Relaxed);
            let diag_dropped = self.diag_dropped.load(Ordering::Relaxed);
            let wake_lateness_over_1ms = self.wake_lateness_over_1ms.load(Ordering::Relaxed);
            let wake_lateness_over_5ms = self.wake_lateness_over_5ms.load(Ordering::Relaxed);
            let wake_lateness_over_10ms = self.wake_lateness_over_10ms.load(Ordering::Relaxed);
            let ack = self.marker_ack_gen.load(Ordering::Relaxed);
            let b_rel = self.base_releases_total.load(Ordering::Relaxed);
            let b_r10 = self.base_releases_over_10ms.load(Ordering::Relaxed);
            let b_r15 = self.base_releases_over_15ms.load(Ordering::Relaxed);
            let b_r20 = self.base_releases_over_20ms.load(Ordering::Relaxed);
            let b_skip = self.base_skipped_releases.load(Ordering::Relaxed);
            let b_diag = self.base_diag_dropped.load(Ordering::Relaxed);
            let b_w1 = self.base_wake_over_1ms.load(Ordering::Relaxed);
            let b_w5 = self.base_wake_over_5ms.load(Ordering::Relaxed);
            let b_w10 = self.base_wake_over_10ms.load(Ordering::Relaxed);
            let s_rel_max = self.since_release_us_max.load(Ordering::Relaxed);
            let s_wake_max = self.since_wake_late_max.load(Ordering::Relaxed);
            // Sample wall clock STRICTLY BEFORE `fence(Acquire)` + `s2 == s1` check so a
            // reader preempted between reading `in_flight_start` and calling `mono_now_ns()`
            // rejects the snapshot if the release sealed or the loop exited meanwhile.
            let now_mono = if loop_active && in_flight_start != 0 && releases_started > releases_total {
                mono_now_ns()
            } else {
                0
            };
            std::sync::atomic::fence(Ordering::Acquire);
            let s2 = self.stats_seq.load(Ordering::Relaxed);
            if s1 == s2 {
                let in_flight_release_us = if now_mono != 0 {
                    now_mono.saturating_sub(in_flight_start) / 1_000
                } else {
                    0
                };
                let req = self.marker_requested_gen.load(Ordering::Acquire);
                let since_marker = if req == 0 {
                    None
                } else if ack == req {
                    Some(crate::diagnostics::tick::TickSinceMarker {
                        marker_id: req,
                        status: "active",
                        releases_total_delta: Some(releases_total.saturating_sub(b_rel)),
                        releases_over_10ms_delta: Some(releases_over_10ms.saturating_sub(b_r10)),
                        releases_over_15ms_delta: Some(releases_over_15ms.saturating_sub(b_r15)),
                        releases_over_20ms_delta: Some(releases_over_20ms.saturating_sub(b_r20)),
                        skipped_releases_delta: Some(skipped_releases.saturating_sub(b_skip)),
                        diag_dropped_delta: Some(diag_dropped.saturating_sub(b_diag)),
                        wake_lateness_over_1ms_delta: Some(wake_lateness_over_1ms.saturating_sub(b_w1)),
                        wake_lateness_over_5ms_delta: Some(wake_lateness_over_5ms.saturating_sub(b_w5)),
                        wake_lateness_over_10ms_delta: Some(wake_lateness_over_10ms.saturating_sub(b_w10)),
                        release_us_max: Some(s_rel_max),
                        wake_late_max: Some(s_wake_max),
                    })
                } else {
                    Some(crate::diagnostics::tick::TickSinceMarker {
                        marker_id: req,
                        status: if loop_active { "pending" } else { "inactive" },
                        releases_total_delta: None,
                        releases_over_10ms_delta: None,
                        releases_over_15ms_delta: None,
                        releases_over_20ms_delta: None,
                        skipped_releases_delta: None,
                        diag_dropped_delta: None,
                        wake_lateness_over_1ms_delta: None,
                        wake_lateness_over_5ms_delta: None,
                        wake_lateness_over_10ms_delta: None,
                        release_us_max: None,
                        wake_late_max: None,
                    })
                };
                return MonotonicStatsSnapshot {
                    coherent: true,
                    loop_active,
                    releases_started,
                    releases_total,
                    in_flight_release_us,
                    release_us_max_ever,
                    releases_over_10ms,
                    releases_over_15ms,
                    releases_over_20ms,
                    wake_late_max_ever,
                    skipped_releases,
                    diag_dropped,
                    wake_lateness_over_1ms,
                    wake_lateness_over_5ms,
                    wake_lateness_over_10ms,
                    since_marker,
                };
            }
            std::hint::spin_loop();
        }
        MonotonicStatsSnapshot {
            coherent: false,
            loop_active: self.loop_active.load(Ordering::Relaxed),
            releases_started: self.releases_started.load(Ordering::Relaxed),
            releases_total: self.releases_total.load(Ordering::Relaxed),
            in_flight_release_us: 0,
            release_us_max_ever: self.release_us_max_ever.load(Ordering::Relaxed),
            releases_over_10ms: self.releases_over_10ms.load(Ordering::Relaxed),
            releases_over_15ms: self.releases_over_15ms.load(Ordering::Relaxed),
            releases_over_20ms: self.releases_over_20ms.load(Ordering::Relaxed),
            wake_late_max_ever: self.wake_late_max_ever.load(Ordering::Relaxed),
            skipped_releases: self.skipped_releases.load(Ordering::Relaxed),
            diag_dropped: self.diag_dropped.load(Ordering::Relaxed),
            wake_lateness_over_1ms: self.wake_lateness_over_1ms.load(Ordering::Relaxed),
            wake_lateness_over_5ms: self.wake_lateness_over_5ms.load(Ordering::Relaxed),
            wake_lateness_over_10ms: self.wake_lateness_over_10ms.load(Ordering::Relaxed),
            since_marker: None,
        }
    }

    #[doc(hidden)]
    #[cfg(any(test, feature = "testing"))]
    pub fn set_odd_stats_seq_for_test(&self, odd: bool) {
        let cur = self.stats_seq.load(Ordering::Relaxed);
        let target = if odd { cur | 1 } else { cur & !1 };
        self.stats_seq.store(target, Ordering::Release);
    }

    /// Combined cumulative heap counts across both whole releases and sub-release wakes
    /// (independent of the droppable diagnostic ring).
    pub fn total_allocs(&self) -> crate::diagnostics::alloc::AllocCounts {
        self.release_allocs.snapshot().saturating_add(self.wake_allocs.snapshot())
    }

    /// A normal-priority thread that logs late steps, at most once per second.
    pub fn spawn_monitor(self: &Arc<Self>, stop: Arc<AtomicBool>) -> std::io::Result<JoinHandle<()>> {
        self.start_monitor_with(
            super::prespawn::ParkedWorker::spawn("armd-rt-monitor", false)?,
            move || stop.load(Ordering::Acquire),
        )
    }

    pub(super) fn start_monitor_with(
        self: &Arc<Self>,
        worker: super::prespawn::ParkedWorker,
        mut done: impl FnMut() -> bool + Send + 'static,
    ) -> std::io::Result<JoinHandle<()>> {
        let stats = self.clone();
        worker.start(move || {
            let mut last_log = Instant::now();
            let mut seen = stats.late.load(Ordering::Acquire);
            while !done() {
                thread::park_timeout(crate::rt_core::writer_monitor::POLL_INTERVAL);
                if last_log.elapsed() < Duration::from_secs(1) {
                    continue;
                }
                last_log = Instant::now();
                let late = stats.late.load(Ordering::Acquire);
                if late != seen {
                    let ms = stats.last_late_us.load(Ordering::Relaxed) as f64 / 1000.0;
                    tracing::warn!(
                        "Control tick late: {ms:.0} ms since previous tick ({} late ticks in the last second)",
                        late - seen
                    );
                    seen = late;
                }
            }
        })
    }
}
