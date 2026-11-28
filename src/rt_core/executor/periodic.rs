//! Monotonic clock helpers, absolute-deadline release tracker, and periodic runner.

use super::*;

/// Monotonic nanoseconds of `CLOCK_MONOTONIC` (the clock of `Instant` on Linux).
#[cfg(target_os = "linux")]
pub(super) fn mono_now_ns() -> u64 {
    // SAFETY: `ts` is a valid out-pointer.
    let mut ts: libc::timespec = unsafe { std::mem::zeroed() };
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

/// Sleeps until the absolute `CLOCK_MONOTONIC` time `at_ns`, or wakes early on `stats.signal_stop()`.
///
/// Returns `false` if the thread did NOT enter a clean pre-deadline sleep (either `mono_now_ns() >= at_ns`
/// on entry, or shutdown was requested after `at_ns` / at the check-to-sleep boundary), so callers
/// account any crossed deadlines. Returns `true` if the thread genuinely slept until `at_ns` or was
/// woken cleanly before `at_ns`.
#[cfg(target_os = "linux")]
pub(super) fn sleep_until_ns(at_ns: u64, stop: &AtomicBool, stats: &ExecutorStats) -> bool {
    if mono_now_ns() >= at_ns {
        return false;
    }
    if stats.check_to_sleep_delay_once_ns.load(Ordering::Relaxed) != 0 {
        let delay_ns = stats.check_to_sleep_delay_once_ns.swap(0, Ordering::AcqRel);
        if delay_ns > 0 {
            thread::sleep(Duration::from_nanos(delay_ns));
        }
    }
    if stop.load(Ordering::Acquire) {
        let stop_req = stats.stop_requested_mono_ns.load(Ordering::Acquire);
        return stop_req != 0 && stop_req < at_ns;
    }
    // SAFETY: timespec is plain old data; all-zero is valid.
    let mut ts: libc::timespec = unsafe { std::mem::zeroed() };
    ts.tv_sec = (at_ns / 1_000_000_000) as _;
    ts.tv_nsec = (at_ns % 1_000_000_000) as _;
    const FUTEX_WAIT_BITSET: libc::c_int = 9;
    const FUTEX_PRIVATE_FLAG: libc::c_int = 128;
    const FUTEX_BITSET_MATCH_ANY: u32 = 0xffff_ffff;
    loop {
        // Atomically verify `stop_word == 0` and wait on an absolute `CLOCK_MONOTONIC` hrtimer.
        // SAFETY: `stop_word` is a 4-byte aligned `AtomicU32`; `ts` is a valid `timespec`.
        let rc = unsafe {
            libc::syscall(
                libc::SYS_futex,
                &stats.stop_word as *const AtomicU32,
                FUTEX_WAIT_BITSET | FUTEX_PRIVATE_FLAG,
                0u32,
                &ts as *const libc::timespec,
                std::ptr::null::<u32>(),
                FUTEX_BITSET_MATCH_ANY,
            )
        };
        if rc == 0 {
            if stop.load(Ordering::Acquire) || stats.stop_word.load(Ordering::Acquire) != 0 {
                // Woken by `FUTEX_WAKE` while genuinely parked.
                let stop_req = stats.stop_requested_mono_ns.load(Ordering::Acquire);
                return !(stop_req != 0 && stop_req >= at_ns);
            }
            // Spurious futex wakeup while still running: keep sleeping until `at_ns`.
            if mono_now_ns() >= at_ns {
                return true;
            }
            continue;
        }
        let err = std::io::Error::last_os_error().raw_os_error().unwrap_or(0);
        if err == libc::EINTR {
            if stop.load(Ordering::Acquire) {
                let stop_req = stats.stop_requested_mono_ns.load(Ordering::Acquire);
                return stop_req != 0 && stop_req < at_ns;
            }
            continue;
        }
        if err == libc::EAGAIN {
            // `stop_word != 0` was already set before entering the kernel sleep (never slept).
            let stop_req = stats.stop_requested_mono_ns.load(Ordering::Acquire);
            return stop_req != 0 && stop_req < at_ns;
        }
        if err == libc::ETIMEDOUT {
            if stop.load(Ordering::Acquire) {
                let stop_req = stats.stop_requested_mono_ns.load(Ordering::Acquire);
                if stop_req != 0 {
                    return stop_req < at_ns;
                }
            }
            return true;
        }
        return false;
    }
}

#[cfg(not(target_os = "linux"))]
pub(super) fn mono_now_ns() -> u64 {
    static START: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_nanos() as u64
}

#[cfg(not(target_os = "linux"))]
pub(super) fn sleep_until_ns(at_ns: u64, stop: &AtomicBool, stats: &ExecutorStats) -> bool {
    let now = mono_now_ns();
    if now >= at_ns {
        return false;
    }
    if stats.check_to_sleep_delay_once_ns.load(Ordering::Relaxed) != 0 {
        let delay_ns = stats.check_to_sleep_delay_once_ns.swap(0, Ordering::AcqRel);
        if delay_ns > 0 {
            thread::sleep(Duration::from_nanos(delay_ns));
        }
    }
    if stop.load(Ordering::Acquire) {
        let stop_req = stats.stop_requested_mono_ns.load(Ordering::Acquire);
        return stop_req != 0 && stop_req < at_ns;
    }
    let rem = at_ns.saturating_sub(mono_now_ns());
    if rem == 0 {
        return false;
    }
    thread::sleep(Duration::from_nanos(rem));
    true
}

pub(super) enum WaitOutcome {
    Wake { scheduled_ns: u64 },
    Stop { stopped_cleanly: bool },
}

/// Shared wait-entry transition for both `control_thread_main` and `run_periodic_with_clock`.
/// Ensures deadlines crossed after completion publication are accounted consistently whether
/// the loop continues or stops, without spinning on an expired first deadline or fabricating
/// skips on a clean stop during genuine sleep.
#[inline]
#[allow(clippy::too_many_arguments)]
pub(super) fn wait_for_next_release(
    stop: &AtomicBool,
    releases: &mut Releases,
    stats: &ExecutorStats,
    ran_any_release: bool,
    now_ns: &impl Fn() -> u64,
    stop_bound_ns: &impl Fn() -> u64,
    sleep_until: &impl Fn(u64) -> bool,
    sleep_dur: &impl Fn(Duration),
) -> WaitOutcome {
    loop {
        if ran_any_release && stats.before_sleep_delay_once_ns.load(Ordering::Relaxed) != 0 {
            let delay_ns = stats.before_sleep_delay_once_ns.swap(0, Ordering::AcqRel);
            if delay_ns > 0 {
                sleep_dur(Duration::from_nanos(delay_ns));
            }
        }
        if stop.load(Ordering::Acquire) {
            return WaitOutcome::Stop {
                stopped_cleanly: !ran_any_release,
            };
        }
        let scheduled_ns = releases.next_ns();
        let actually_slept = sleep_until(scheduled_ns);
        if !actually_slept {
            if !ran_any_release {
                if stop.load(Ordering::Acquire) {
                    return WaitOutcome::Stop { stopped_cleanly: true };
                }
                return WaitOutcome::Wake { scheduled_ns };
            }
            let stopping = stop.load(Ordering::Acquire);
            let sb = if stopping { stop_bound_ns() } else { 0 };
            let crossed = releases.advance_overrun(if sb != 0 { sb } else { now_ns() });
            if crossed > 0 {
                stats.record_boundary_skips(crossed);
            }
            if stopping {
                return WaitOutcome::Stop { stopped_cleanly: true };
            }
            continue;
        }
        if stop.load(Ordering::Acquire) {
            return WaitOutcome::Stop { stopped_cleanly: true };
        }
        return WaitOutcome::Wake { scheduled_ns };
    }
}

/// The release schedule: the next absolute release and the skip rule.
#[derive(Debug, Clone, Copy)]
pub struct Releases {
    pub(super) period_ns: u64,
    pub(super) next_ns: u64,
}

impl Releases {
    /// Inclusive count of grid points `first_missed_ns + k * period_ns` that are `<= now_ns`.
    #[inline]
    pub(super) fn missed_since(first_missed_ns: u64, now_ns: u64, period_ns: u64) -> u64 {
        if now_ns >= first_missed_ns {
            (now_ns - first_missed_ns) / period_ns + 1
        } else {
            0
        }
    }

    /// First release one period from now.
    pub fn start(period: Duration) -> Self {
        Self::start_at(mono_now_ns(), period)
    }

    /// First release one period from an explicit starting monotonic timestamp (nanoseconds).
    pub fn start_at(now_ns: u64, period: Duration) -> Self {
        let period_ns = (period.as_nanos() as u64).max(1);
        Self { period_ns, next_ns: now_ns + period_ns }
    }

    /// Advances past a release at `now_ns`, preserving the original absolute release grid phase:
    /// the next release is the earliest grid point strictly after `now_ns` (`next_ns + k * period_ns`),
    /// and missed grid points are counted in the returned skip count.
    pub fn advance(&mut self, now_ns: u64) -> u64 {
        self.next_ns = self.next_ns.saturating_add(self.period_ns);
        let skipped = Self::missed_since(self.next_ns, now_ns, self.period_ns);
        self.next_ns = self.next_ns.saturating_add(skipped.saturating_mul(self.period_ns));
        skipped
    }

    /// Accounts all scheduled deadlines at or before `end_ns` crossed during an overrunning
    /// release and advances `next_ns` to the earliest grid point strictly after `end_ns`.
    /// Because every crossed deadline is committed at release completion (whether the loop
    /// continues or exits), overrun skips are never lost on shutdown or catch-up and never
    /// misattributed to a newly acknowledged baseline marker.
    pub fn advance_overrun(&mut self, end_ns: u64) -> u64 {
        let skipped = Self::missed_since(self.next_ns, end_ns, self.period_ns);
        self.next_ns = self.next_ns.saturating_add(skipped.saturating_mul(self.period_ns));
        skipped
    }

    /// Accounts all remaining scheduled deadlines at or before `end_ns` when a release aborts
    /// mid-body (e.g. panic unwind / panic-exit).
    pub fn missed_at_exit(&self, end_ns: u64) -> u64 {
        Self::missed_since(self.next_ns, end_ns, self.period_ns)
    }

    pub fn next_ns(&self) -> u64 { self.next_ns }
}

thread_local! {
    /// Active `(actual_ns, wake_lateness_ns, wake_skipped, next_ns, period_ns)` of an in-flight
    /// `run_periodic_with_deadline_and_clock` release on this thread so explicit panic-exit wrappers
    /// (`src/main.rs` before `process::exit`) and unwind guards commit the release outcome and
    /// final overrun exactly once.
    static ACTIVE_PERIODIC_RELEASE: std::cell::Cell<Option<(u64, u64, u64, u64, u64)>> =
        const { std::cell::Cell::new(None) };
}

/// Accounts release duration and any final overrun skips for the calling thread's in-flight
/// `run_periodic` release immediately before a panic-exit handler calls `attempt_legacy_panic_disable`
/// / `process::exit`. Consumes the thread-local state once so unwind paths cannot double-count.
pub fn account_periodic_overrun_on_panic_exit(stats: &ExecutorStats) {
    if let Some((actual_ns, wake_lateness_ns, wake_skipped, next_ns, period_ns)) =
        ACTIVE_PERIODIC_RELEASE.try_with(|c| c.take()).ok().flatten()
    {
        let mut exit_releases = Releases { period_ns, next_ns };
        stats.commit_release_outcome_with_clock(
            actual_ns,
            wake_lateness_ns,
            wake_skipped,
            0,
            &mut exit_releases,
            mono_now_ns,
        );
    }
}

/// Runs `step(dt)` at every release until `stop` is set. `dt` is the real time since the
/// previous step's start (seconds). Allocation free.
pub fn run_periodic(period: Duration, stop: &AtomicBool, stats: &ExecutorStats, mut step: impl FnMut(f64)) {
    run_periodic_with_deadline_and_clock(period, stop, stats, None, |dt, _| step(dt));
}

/// [`run_periodic`] with an optional deterministic [`ExecutorClock`] for tests.
pub fn run_periodic_with_clock(
    period: Duration,
    stop: &AtomicBool,
    stats: &ExecutorStats,
    clock: Option<&dyn ExecutorClock>,
    mut step: impl FnMut(f64),
) {
    run_periodic_with_deadline_and_clock(period, stop, stats, clock, |dt, _| step(dt));
}

/// Runs `step(dt, release_deadline)` at every scheduled grid release until `stop` is set.
/// `dt` is the real time since the previous step's start (seconds), and `release_deadline` is
/// the absolute scheduled grid instant of the next release (`releases.next_ns()` mapped onto
/// `Instant`, matching `control_thread_main`). Allocation free.
pub fn run_periodic_with_deadline(
    period: Duration,
    stop: &AtomicBool,
    stats: &ExecutorStats,
    step: impl FnMut(f64, Instant),
) {
    run_periodic_with_deadline_and_clock(period, stop, stats, None, step);
}

/// [`run_periodic_with_deadline`] with an optional deterministic [`ExecutorClock`] for tests.
pub fn run_periodic_with_deadline_and_clock(
    period: Duration,
    stop: &AtomicBool,
    stats: &ExecutorStats,
    clock: Option<&dyn ExecutorClock>,
    mut step: impl FnMut(f64, Instant),
) {
    struct LoopActiveGuard<'a>(&'a ExecutorStats);
    impl Drop for LoopActiveGuard<'_> {
        fn drop(&mut self) {
            self.0.finalize_loop_exit(0);
        }
    }
    stats.mark_loop_active();
    let _loop_active = LoopActiveGuard(stats);

    let now_inst = || clock.map_or_else(Instant::now, ExecutorClock::now);
    let now_ns = || clock.map_or_else(mono_now_ns, ExecutorClock::now_ns);
    let sleep_until = |target_ns: u64| -> bool {
        if let Some(c) = clock {
            c.sleep_until_ns(target_ns, stop)
        } else {
            sleep_until_ns(target_ns, stop, stats)
        }
    };
    let stop_bound_ns = || -> u64 {
        if clock.is_none() {
            stats.stop_requested_mono_ns.load(Ordering::Acquire)
        } else {
            0
        }
    };
    let sleep_dur = |d: Duration| {
        if let Some(c) = clock {
            c.sleep(d, stop);
        } else {
            thread::sleep(d);
        }
    };
    let mut releases = Releases::start_at(now_ns(), period);
    let mut last = now_inst();
    let mut ran_any_release = false;
    let stopped_cleanly = loop {
        let scheduled_ns = match wait_for_next_release(
            stop,
            &mut releases,
            stats,
            ran_any_release,
            &now_ns,
            &stop_bound_ns,
            &sleep_until,
            &sleep_dur,
        ) {
            WaitOutcome::Wake { scheduled_ns } => scheduled_ns,
            WaitOutcome::Stop { stopped_cleanly } => break stopped_cleanly,
        };
        ran_any_release = true;
        let actual_ns = now_ns();
        let woke = now_inst();
        let wake_lateness_ns = actual_ns.saturating_sub(scheduled_ns);
        stats.mark_release_started();
        let wake_skipped = releases.advance(actual_ns);
        let remaining_ns = releases.next_ns().saturating_sub(actual_ns);
        let release_deadline = woke + Duration::from_nanos(remaining_ns);
        let elapsed = woke.saturating_duration_since(last);
        last = woke;
        if elapsed > LATE_LOG_AFTER {
            stats.last_late_us.store(elapsed.as_micros() as u64, Ordering::Relaxed);
            stats.late.fetch_add(1, Ordering::Release);
        }
        stats.steps.fetch_add(1, Ordering::Relaxed);
        let stashed_sample = {
            let _lateness_guard = crate::diagnostics::tick::WakeLatenessGuard::enter_periodic(
                wake_lateness_ns,
                stats.has_legacy_tick_ring(),
            );
            let _ = ACTIVE_PERIODIC_RELEASE.try_with(|c| {
                c.set(Some((
                    actual_ns,
                    wake_lateness_ns,
                    wake_skipped,
                    releases.next_ns,
                    releases.period_ns,
                )))
            });
            struct PeriodicUnwindGridGuard<'a> {
                stats: &'a ExecutorStats,
                clock: Option<&'a dyn ExecutorClock>,
            }
            impl Drop for PeriodicUnwindGridGuard<'_> {
                fn drop(&mut self) {
                    if let Some((actual_ns, wake_lateness_ns, wake_skipped, next_ns, period_ns)) =
                        ACTIVE_PERIODIC_RELEASE.try_with(|c| c.take()).ok().flatten()
                    {
                        if std::thread::panicking() {
                            let stashed = crate::diagnostics::tick::take_periodic_sample_with_post_end();
                            if let (Some((sample, post_end)), Some(ring)) =
                                (stashed, self.stats.legacy_tick_ring.get())
                            {
                                let _ = ring.record_staged_with_publish(&sample, || {
                                    let t = self.clock.map_or_else(mono_now_ns, ExecutorClock::now_ns);
                                    let rel = crate::diagnostics::tick::ns_to_us_u32(
                                        t.saturating_sub(actual_ns),
                                    );
                                    let pub_us = crate::diagnostics::tick::us(
                                        Instant::now().saturating_duration_since(post_end),
                                    );
                                    (rel, pub_us)
                                });
                            }
                            let mut exit_releases = Releases { period_ns, next_ns };
                            self.stats.commit_release_outcome_with_clock(
                                actual_ns,
                                wake_lateness_ns,
                                wake_skipped,
                                0,
                                &mut exit_releases,
                                || self.clock.map_or_else(mono_now_ns, ExecutorClock::now_ns),
                            );
                        }
                    }
                }
            }
            let _unwind_grid = PeriodicUnwindGridGuard { stats, clock };
            step(elapsed.as_secs_f64(), release_deadline);
            let step_end_ns = now_ns();
            let post_cpu_start_ns = crate::diagnostics::tick::thread_cpu_ns();
            let _ = ACTIVE_PERIODIC_RELEASE.try_with(|c| c.take());
            let sample = crate::diagnostics::tick::take_periodic_sample_with_post_end()
                .map(|(s, post_end)| (s, post_end, step_end_ns, post_cpu_start_ns));
            drop(_unwind_grid);
            sample
            // `_lateness_guard` drops here, strictly BEFORE final timing & ring publication.
        };

        // Optional test tail-stall hook (strictly BEFORE sample publication and completion seal).
        let post_stats_delay_ns = stats.post_stats_delay_once_ns.swap(0, Ordering::AcqRel);
        if post_stats_delay_ns > 0 {
            sleep_dur(Duration::from_nanos(post_stats_delay_ns));
        }

        // Publish rolling sample FIRST (before completion seal). `record_staged_with_publish`
        // stages all payload fields into the unpublished slot, stamps `release_us` and
        // `phases_us.publish`, and publishes `slot.seq` + `meta_seq`.
        let mut stamped_us: u32 = 0;
        let mut stamped_pub_us: u32 = 0;
        let mut stashed_marks: Option<(Instant, u64, u64)> = None;
        let t1_pre_ring_ns = now_ns();
        let recorded_seq = match (stashed_sample, stats.legacy_tick_ring.get()) {
            (Some((sample, post_end, step_end_ns, post_cpu_start_ns)), Some(ring)) => {
                stashed_marks = Some((post_end, step_end_ns, post_cpu_start_ns));
                ring.record_staged_with_publish(&sample, || {
                    let t = now_ns();
                    stamped_us = crate::diagnostics::tick::ns_to_us_u32(t.saturating_sub(actual_ns));
                    let wall_pub = crate::diagnostics::tick::us(
                        Instant::now().saturating_duration_since(post_end),
                    );
                    let clock_pub =
                        crate::diagnostics::tick::ns_to_us_u32(t.saturating_sub(step_end_ns));
                    stamped_pub_us = wall_pub.max(clock_pub);
                    (stamped_us, stamped_pub_us)
                })
            }
            _ => None,
        };
        let t2_post_ring_ns = now_ns();

        // If OS preemption crossed `record_staged_with_publish`, amend the slot monotonically
        // BEFORE the completion seal.
        if let (Some(seq), Some((post_end, step_end_ns, _)), Some(ring)) =
            (recorded_seq, stashed_marks, stats.legacy_tick_ring.get())
        {
            let probe_release_us =
                crate::diagnostics::tick::ns_to_us_u32(t2_post_ring_ns.saturating_sub(actual_ns));
            let probe_pub_us = crate::diagnostics::tick::us(
                Instant::now().saturating_duration_since(post_end),
            )
            .max(crate::diagnostics::tick::ns_to_us_u32(
                t2_post_ring_ns.saturating_sub(step_end_ns),
            ));
            if probe_release_us > stamped_us || probe_pub_us > stamped_pub_us {
                ring.amend_slot_release_and_publish_us(seq, probe_release_us, probe_pub_us);
            }
        }

        // Optional test preemption hook strictly AFTER sample amendment and BEFORE the
        // completion seal (exercises preemption after sample publication / amendment).
        let pre_seal_delay_ns = stats.pre_seal_delay_once_ns.swap(0, Ordering::AcqRel);
        if pre_seal_delay_ns > 0 {
            sleep_dur(Duration::from_nanos(pre_seal_delay_ns));
        }

        // Overrun-only (> 15 ms) post-step breakdown (allocation-free): record per-phase monotonic
        // marks + thread CPU time before the completion seal so readers waking on `releases_total`
        // observe it immediately, then update `seal_us` after the seal if overrun.
        let t3_pre_seal_ns = now_ns();
        let pre_seal_release_ns = t3_pre_seal_ns.saturating_sub(actual_ns);
        if let (Some(seq), Some((post_end, step_end_ns, post_cpu_start_ns)), Some(ring)) =
            (recorded_seq, stashed_marks, stats.legacy_tick_ring.get())
        {
            if pre_seal_release_ns >= crate::diagnostics::tick::RELEASE_15MS_NS {
                let phases = PostOverrunPhasesUs {
                    step_to_ring_us: crate::diagnostics::tick::ns_to_us_u32(
                        t1_pre_ring_ns.saturating_sub(step_end_ns),
                    ),
                    ring_publish_us: crate::diagnostics::tick::ns_to_us_u32(
                        t2_post_ring_ns.saturating_sub(t1_pre_ring_ns),
                    ),
                    ring_to_seal_us: crate::diagnostics::tick::ns_to_us_u32(
                        t3_pre_seal_ns.saturating_sub(t2_post_ring_ns),
                    ),
                    seal_us: 0,
                    ..Default::default()
                };
                let cpu_us = crate::diagnostics::tick::ns_to_us_u32(
                    crate::diagnostics::tick::thread_cpu_ns().saturating_sub(post_cpu_start_ns),
                );
                let pre_rel_us = crate::diagnostics::tick::ns_to_us_u32(pre_seal_release_ns);
                let pre_pub_us = crate::diagnostics::tick::us(
                    Instant::now().saturating_duration_since(post_end),
                )
                .max(crate::diagnostics::tick::ns_to_us_u32(
                    t3_pre_seal_ns.saturating_sub(step_end_ns),
                ));
                ring.amend_slot_post_overrun(seq, pre_rel_us, pre_pub_us, phases, cpu_us);
            }
        }

        // PUBLISH COMPLETION STRICTLY LAST: atomically clears `in_flight_start_mono_ns = 0`,
        // samples the final release end timestamp strictly AFTER all release work and clearing
        // the in-flight marker, computes overrun skips from that timestamp, and publishes all
        // breach, peak, skip, marker, and `releases_total` counters under one `stats_seq` Release.
        let (_seal_end_ns, release_ns) = stats.commit_release_outcome_with_clock(
            actual_ns,
            wake_lateness_ns,
            wake_skipped,
            0,
            &mut releases,
            now_ns,
        );
        if release_ns >= crate::diagnostics::tick::RELEASE_15MS_NS {
            if let (Some(seq), Some((post_end, step_end_ns, post_cpu_start_ns)), Some(ring)) =
                (recorded_seq, stashed_marks, stats.legacy_tick_ring.get())
            {
                let t4_post_seal_ns = now_ns();
                let phases = PostOverrunPhasesUs {
                    step_to_ring_us: crate::diagnostics::tick::ns_to_us_u32(
                        t1_pre_ring_ns.saturating_sub(step_end_ns),
                    ),
                    ring_publish_us: crate::diagnostics::tick::ns_to_us_u32(
                        t2_post_ring_ns.saturating_sub(t1_pre_ring_ns),
                    ),
                    ring_to_seal_us: crate::diagnostics::tick::ns_to_us_u32(
                        t3_pre_seal_ns.saturating_sub(t2_post_ring_ns),
                    ),
                    seal_us: crate::diagnostics::tick::ns_to_us_u32(
                        t4_post_seal_ns.saturating_sub(t3_pre_seal_ns),
                    ),
                    ..Default::default()
                };
                let cpu_us = crate::diagnostics::tick::ns_to_us_u32(
                    crate::diagnostics::tick::thread_cpu_ns().saturating_sub(post_cpu_start_ns),
                );
                let final_rel_us = crate::diagnostics::tick::ns_to_us_u32(
                    t4_post_seal_ns.saturating_sub(actual_ns),
                );
                let final_pub_us = crate::diagnostics::tick::us(
                    Instant::now().saturating_duration_since(post_end),
                )
                .max(crate::diagnostics::tick::ns_to_us_u32(
                    t4_post_seal_ns.saturating_sub(step_end_ns),
                ));
                ring.amend_slot_post_overrun(seq, final_rel_us, final_pub_us, phases, cpu_us);
            }
        }
    };

    // Loop-exit final accounting pass (normal shutdown): if the loop exited after a release
    // without entering a genuine sleep, account any scheduled deadlines crossed before shutdown.
    let exit_skips = if ran_any_release && !stopped_cleanly {
        let sb = stop_bound_ns();
        releases.advance_overrun(if sb != 0 { sb } else { now_ns() })
    } else {
        0
    };
    stats.finalize_loop_exit(exit_skips);
}

