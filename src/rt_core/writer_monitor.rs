//! Supervisor-side liveness detection. The writer tracks its work and the
//! startup caller records the activation commit.
//! Tolerances are provisional until measured under load on SG2002.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::driver::rt_contract::RtIoBounds;
use crate::panic_coord::InternalFaultLane;
use crate::rt_core::urgent::EstopState;

pub(crate) const POLL_INTERVAL: Duration = Duration::from_millis(50);
const RELEASE_FLOOR: Duration = Duration::from_millis(250);

#[derive(Clone, Copy, Debug)]
#[repr(u64)]
pub(crate) enum Phase {
    Probe = 1,
    Restore,
    DisarmProof,
    Staging,
    ActivationWait,
    Release,
    SafeHold,
    ProtectiveDisable,
    ActivationCommit,
    SilentDelay,
    SilentWait,
}

// The phase and timestamp are one CAS operand. A sampled phase cannot trip a
// newer phase. TRIPPING reserves the sample before setting the safety latches.
// Writer progress clears the live alarm while retaining TRIPPED.
const HUNG: u64 = 1;
const TRIPPED: u64 = 2;
const TRIPPING: u64 = 4;
const HOLD_INVALID: u64 = 8;
const PHASE_SHIFT: u32 = 4;
const PHASE_MASK: u64 = 0xf;
// The 56-bit microsecond timestamp spans over 2,200 years.
const TIME_SHIFT: u32 = PHASE_SHIFT + 4;

pub(crate) struct WriterProgress {
    origin: Instant,
    state: AtomicU64,
    period_ns: AtomicU64,
    release_bound_ns: AtomicU64,
    activation_deadline_ns: AtomicU64,
    pub(crate) finished: AtomicBool,
}

impl WriterProgress {
    pub(crate) fn new() -> Self {
        Self {
            origin: Instant::now(),
            state: AtomicU64::new(0),
            period_ns: AtomicU64::new(0),
            release_bound_ns: AtomicU64::new(0),
            activation_deadline_ns: AtomicU64::new(0),
            finished: AtomicBool::new(false),
        }
    }

    pub(crate) fn configure(&self, period: Duration) {
        self.period_ns.store(ns(period).max(1), Ordering::Release);
    }

    pub(crate) fn reserve_activation(&self) -> Option<ActivationReservation<'_>> {
        let old = self.state.load(Ordering::Acquire);
        let phase = (old >> PHASE_SHIFT) & PHASE_MASK;
        if phase != Phase::ActivationWait as u64 || old & TRIPPED != 0 {
            return None;
        }
        let sample = self.activation_sample_after(old, Phase::ActivationCommit);
        self.state
            .compare_exchange(old, sample, Ordering::AcqRel, Ordering::Acquire)
            .ok()
            .map(|_| ActivationReservation {
                progress: self,
                sample,
            })
    }

    fn activation_sample_after(&self, sample: u64, phase: Phase) -> u64 {
        let entered = micros(self.origin.elapsed()).max((sample >> TIME_SHIFT) + 1);
        (entered << TIME_SHIFT) | ((phase as u64) << PHASE_SHIFT)
    }

    #[cfg(test)]
    pub(crate) fn poll_at_for_test(
        &self,
        now: Instant,
        estop: &EstopState,
        fence: &InternalFaultLane,
    ) -> bool {
        self.trip_sample(
            self.state.load(Ordering::Acquire),
            now.saturating_duration_since(self.origin),
            estop,
            fence,
        )
    }

    #[cfg(test)]
    pub(crate) fn sample_poll_for_test<'a>(
        &'a self,
        now: Instant,
        estop: &'a EstopState,
        fence: &'a InternalFaultLane,
    ) -> impl FnOnce() -> bool + 'a {
        let sample = self.state.load(Ordering::Acquire);
        move || self.trip_sample(sample, now.saturating_duration_since(self.origin), estop, fence)
    }

    pub(crate) fn set_driver_bounds(&self, bounds: Option<RtIoBounds>) {
        let bound = bounds.map_or(RELEASE_FLOOR, |bounds| {
            let attempts = u32::from(bounds.max_tx_per_release)
                + bounds
                    .exempt_tx
                    .iter()
                    .map(|class| u32::from(class.max_attempts))
                    .sum::<u32>();
            (super::ops::RX_TIME_BUDGET + bounds.worst_unit_time.saturating_mul(attempts))
                .max(RELEASE_FLOOR)
        });
        self.release_bound_ns.store(ns(bound), Ordering::Release);
    }

    pub(crate) fn enter(&self, phase: Phase) -> u64 {
        if self.period_ns.load(Ordering::Relaxed) != 0 {
            self.enter_at(phase, self.origin.elapsed())
        } else {
            0
        }
    }

    pub(crate) fn enter_activation_wait(&self, deadline: Instant) {
        self.activation_deadline_ns.store(
            ns(deadline.saturating_duration_since(self.origin)),
            Ordering::Relaxed,
        );
        self.enter(Phase::ActivationWait);
    }

    fn enter_at(&self, phase: Phase, elapsed: Duration) -> u64 {
        let mut entry = 0;
        let _ = self
            .state
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |old| {
                let entered = micros(elapsed).max((old >> TIME_SHIFT) + 1);
                entry = (entered << TIME_SHIFT)
                    | ((phase as u64) << PHASE_SHIFT)
                    | (old & (TRIPPED | HOLD_INVALID));
                Some(entry)
            });
        entry
    }

    /// Stop watching before a handback can transfer driver custody. A sample
    /// already claimed by the monitor wins and requires the writer to retain custody.
    pub(crate) fn pause_for_handback(&self) -> bool {
        self.state
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |state| {
                (state & TRIPPED == 0).then_some(0)
            })
            .is_ok()
    }

    pub(crate) fn hung(&self) -> bool {
        self.state.load(Ordering::Acquire) & HUNG != 0
    }

    pub(crate) fn tripped(&self) -> bool {
        self.state.load(Ordering::Acquire) & TRIPPED != 0
    }

    pub(crate) fn hold_unconfirmed(&self) -> bool {
        self.state.load(Ordering::Acquire) & (HOLD_INVALID | HUNG) != 0
    }

    pub(crate) fn confirm_hold(&self, release_entry: u64) {
        if release_entry & HOLD_INVALID != 0 {
            // A hang in this release may have followed the evidence. Clear the
            // invalidation only when the entire release ran without a new trip.
            let _ = self.state.compare_exchange(
                release_entry,
                release_entry & !HOLD_INVALID,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
        }
    }

    fn scheduling_grace(&self) -> Duration {
        Duration::from_nanos(self.period_ns.load(Ordering::Acquire)) * 2 + POLL_INTERVAL
    }

    fn threshold(&self, phase: u64) -> Duration {
        let work = match phase {
            x if x == Phase::Release as u64 || x == Phase::SafeHold as u64 => {
                Duration::from_nanos(self.release_bound_ns.load(Ordering::Acquire))
                    .max(RELEASE_FLOOR)
            }
            // Routing commit holds the activation gate and performs no driver I/O.
            x if x == Phase::ActivationCommit as u64 => Duration::ZERO,
            x if x == Phase::SilentDelay as u64 => super::executor::start_state::SURVEY_INTERVAL,
            x if x == Phase::SilentWait as u64 => super::executor::start_state::SURVEY_BUDGET,
            x if x == Phase::Restore as u64 => super::executor::STARTUP_RESTORE_BUDGET,
            x if x == Phase::DisarmProof as u64 => crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW,
            x if x == Phase::ProtectiveDisable as u64 => crate::supervisor::PANIC_DISABLE_TIMEOUT,
            // Startup preflight and private staging use the protective-disable
            // allowance as their aggregate upper bound.
            _ => crate::supervisor::PANIC_DISABLE_TIMEOUT,
        };
        work + self.scheduling_grace()
    }

    fn sample_expired(&self, phase: u64, entered: Duration, elapsed: Duration) -> bool {
        if phase == Phase::ActivationWait as u64 {
            elapsed >= Duration::from_nanos(self.activation_deadline_ns.load(Ordering::Relaxed))
                + self.scheduling_grace()
        } else {
            elapsed.saturating_sub(entered) >= self.threshold(phase)
        }
    }

    fn claim_hang(&self, sample: u64) -> Option<u64> {
        let claimed = sample | TRIPPED | TRIPPING | HOLD_INVALID;
        self.state
            .compare_exchange(sample, claimed, Ordering::AcqRel, Ordering::Acquire)
            .ok()
            .map(|_| claimed)
    }

    fn publish_hang(&self, claimed: u64) {
        // The writer may already have advanced or exited while the monitor
        // latched safety. Keep that progress and publish only a current alarm.
        let _ = self.state.compare_exchange(
            claimed,
            (claimed & !TRIPPING) | HUNG,
            Ordering::AcqRel,
            Ordering::Acquire,
        );
    }

    fn trip_sample(
        &self,
        sample: u64,
        elapsed: Duration,
        estop: &EstopState,
        fence: &InternalFaultLane,
    ) -> bool {
        let phase = (sample >> PHASE_SHIFT) & PHASE_MASK;
        let entered = Duration::from_micros(sample >> TIME_SHIFT);
        if phase == 0
            || sample & (HUNG | TRIPPING) != 0
            || !self.sample_expired(phase, entered, elapsed)
        {
            return false;
        }
        let Some(claimed) = self.claim_hang(sample) else {
            return false;
        };
        estop.request_watchdog_estop();
        fence.latch_control_safe_hold_fence();
        self.publish_hang(claimed);
        tracing::error!(phase, "armd control writer stopped making progress");
        true
    }

    pub(crate) fn poll(&self, estop: &EstopState, fence: &InternalFaultLane) -> bool {
        self.trip_sample(
            self.state.load(Ordering::Acquire),
            self.origin.elapsed(),
            estop,
            fence,
        )
    }

    #[cfg(test)]
    pub(crate) fn trip_current_phase_for_test(&self, estop: &EstopState, fence: &InternalFaultLane) -> bool {
        let sample = self.state.load(Ordering::Acquire);
        let phase = (sample >> PHASE_SHIFT) & PHASE_MASK;
        let entered = Duration::from_micros(sample >> TIME_SHIFT);
        self.trip_sample(sample, entered + self.threshold(phase), estop, fence)
    }
}

fn micros(duration: Duration) -> u64 {
    duration.as_micros() as u64
}

fn ns(duration: Duration) -> u64 {
    duration.as_nanos().try_into().unwrap_or(u64::MAX)
}

/// Makes startup progress visible while routing still reports Transferring.
pub(crate) struct StartupWatch {
    status: Arc<super::safe_hold::SafeHoldControl>,
    progress: Arc<WriterProgress>,
}

impl StartupWatch {
    pub(crate) fn new(status: Arc<super::safe_hold::SafeHoldControl>, progress: Arc<WriterProgress>) -> Self {
        status.starting_writer.store(Some(progress.clone()));
        Self { status, progress }
    }
}

impl Drop for StartupWatch {
    fn drop(&mut self) {
        self.status
            .starting_writer
            .compare_and_swap(Arc::as_ptr(&self.progress), None);
    }
}

/// Starts a bounded routing commit after the caller holds its locks. The
/// monitor can claim a stalled commit after two periods and one poll interval.
/// Refusal or unwind restores the original absolute activation cutoff.
pub(crate) struct ActivationReservation<'a> {
    progress: &'a WriterProgress,
    sample: u64,
}

impl ActivationReservation<'_> {
    pub(crate) fn try_commit(
        &self,
        now: impl Fn() -> Instant,
        startup_valid: impl Fn(Instant) -> bool,
    ) -> bool {
        let entered = Duration::from_micros(self.sample >> TIME_SHIFT);
        let in_time = || {
            let now = now();
            startup_valid(now)
                && !self.progress.sample_expired(
                    Phase::ActivationCommit as u64,
                    entered,
                    now.saturating_duration_since(self.progress.origin),
                )
        };
        if !in_time() {
            return false;
        }
        let staging = self.progress.activation_sample_after(self.sample, Phase::Staging);
        if !self.replace(self.sample, staging) {
            return false;
        }
        // A descheduled caller can cross a deadline between the first check and
        // the CAS. Refuse before changing routing, without erasing any new claim.
        if !in_time() || self.progress.state.load(Ordering::Acquire) != staging {
            self.restore_wait(staging);
            return false;
        }
        true
    }

    fn replace(&self, old: u64, new: u64) -> bool {
        self.progress.state.compare_exchange(old, new, Ordering::AcqRel, Ordering::Acquire).is_ok()
    }

    fn restore_wait(&self, from: u64) {
        let waiting = self.progress.activation_sample_after(from, Phase::ActivationWait);
        self.replace(from, waiting);
    }
}

impl Drop for ActivationReservation<'_> {
    fn drop(&mut self) {
        self.restore_wait(self.sample);
    }
}

pub(crate) struct WriterExit<'a>(pub(crate) &'a WriterProgress);

impl Drop for WriterExit<'_> {
    fn drop(&mut self) {
        self.0
            .state
            .fetch_and(TRIPPED | HOLD_INVALID, Ordering::AcqRel);
        self.0.finished.store(true, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn activation_reservation_keeps_newer_writer_progress() {
        for activated in [false, true] {
            let progress = WriterProgress::new();
            progress.configure(Duration::from_millis(20));
            progress.enter_activation_wait(progress.origin + Duration::from_secs(3));
            let reservation = progress.reserve_activation().unwrap();
            progress.enter(Phase::Release);
            let writer_sample = progress.state.load(Ordering::Acquire);
            if activated {
                let _ = reservation.try_commit(Instant::now, |_| true);
            } else {
                drop(reservation);
            }
            assert_eq!(progress.state.load(Ordering::Acquire), writer_sample);
        }
    }

    #[test]
    fn activation_wait_uses_the_absolute_startup_deadline() {
        let progress = WriterProgress::new();
        let estop = EstopState::new();
        let fence = InternalFaultLane::default();
        let deadline = Duration::from_millis(3500);
        progress.configure(Duration::from_millis(20));
        progress.enter_activation_wait(progress.origin + deadline);
        let sample = progress.state.load(Ordering::Acquire);
        let elapsed = Duration::from_micros(sample >> TIME_SHIFT);
        assert!(deadline - elapsed > progress.threshold(Phase::Staging as u64));
        let cutoff = deadline + Duration::from_millis(40) + POLL_INTERVAL;
        assert!(!progress.trip_sample(sample, cutoff - Duration::from_nanos(1), &estop, &fence));
        assert!(!estop.is_latched());
        assert!(!fence.is_fenced());
        assert!(progress.trip_sample(sample, cutoff, &estop, &fence));
        assert!(progress.hung());
    }

    #[test]
    fn stalled_activation_commit_trips_and_cannot_erase_the_claim() {
        let progress = WriterProgress::new();
        let estop = EstopState::new();
        let fence = InternalFaultLane::default();
        progress.configure(Duration::from_millis(20));
        progress.enter_activation_wait(progress.origin + Duration::from_secs(3));
        let reservation = progress.reserve_activation().unwrap();
        let sample = reservation.sample;
        let cutoff = Duration::from_micros(sample >> TIME_SHIFT)
            + Duration::from_millis(40)
            + POLL_INTERVAL;
        assert!(!progress.trip_sample(sample, cutoff - Duration::from_nanos(1), &estop, &fence));
        assert!(progress.trip_sample(sample, cutoff, &estop, &fence));
        let _ = reservation.try_commit(Instant::now, |_| true);
        assert!(progress.hung());
        assert!(estop.is_latched());
        assert!(fence.is_fenced());
    }

    #[test]
    fn progress_timestamp_preserves_uptime_past_the_old_wrap() {
        let progress = WriterProgress::new();
        let elapsed = Duration::from_secs(900 * 24 * 60 * 60);
        let sample = progress.enter_at(Phase::Release, elapsed);
        assert_eq!(Duration::from_micros(sample >> TIME_SHIFT), elapsed);
    }

    #[test]
    fn claimed_hang_blocks_handback_without_republishing_after_writer_progress() {
        let progress = WriterProgress::new();
        let entered = Duration::from_secs(1);
        progress.enter_at(Phase::Release, entered);
        let sample = progress.state.load(Ordering::Acquire);
        let claimed = progress.claim_hang(sample).unwrap();
        assert!(!progress.pause_for_handback());
        assert!(progress.tripped());
        assert!(!progress.hung());

        progress.enter_at(Phase::SafeHold, entered + Duration::from_millis(400));
        progress.publish_hang(claimed);
        assert!(!progress.hung());
        assert!(progress.tripped());
    }

    #[test]
    fn hold_evidence_requires_a_complete_release_after_the_last_trip() {
        let control = crate::rt_core::safe_hold::SafeHoldControl::new();
        let progress = &control.progress;
        let estop = EstopState::new();
        let fence = InternalFaultLane::default();
        let work_bound = progress.threshold(Phase::SafeHold as u64);
        let start = Duration::from_secs(1);

        assert!(!control.holding_unconfirmed());
        let first = progress.enter_at(Phase::SafeHold, start);
        assert!(progress.trip_sample(first, start + work_bound, &estop, &fence));
        assert!(control.holding_unconfirmed());

        let next = start + work_bound;
        let cutoff_only = progress.enter_at(Phase::SafeHold, next);
        assert!(!control.writer_hung());
        assert!(control.holding_unconfirmed());
        progress.confirm_hold(first);
        assert!(control.holding_unconfirmed());

        // The next hang wins even if its alarm has yet to be published.
        let claimed = progress.claim_hang(cutoff_only).unwrap();
        progress.confirm_hold(cutoff_only);
        assert!(control.holding_unconfirmed());
        progress.publish_hang(claimed);
        assert!(control.writer_hung());

        let clean = progress.enter_at(Phase::SafeHold, next + work_bound);
        assert!(control.holding_unconfirmed());
        progress.confirm_hold(clean);
        assert!(!control.holding_unconfirmed());
        assert!(progress.tripped());
    }

    #[test]
    fn writer_phase_threshold_and_stale_sample_are_checked_before_fencing() {
        for phase in [
            Phase::Release,
            Phase::SafeHold,
            Phase::Restore,
            Phase::DisarmProof,
        ] {
            let progress = WriterProgress::new();
            let estop = EstopState::new();
            let fence = InternalFaultLane::default();
            let start = Duration::from_secs(1);
            progress.configure(Duration::from_millis(20));
            progress.enter_at(phase, start);
            let first = progress.state.load(Ordering::Acquire);
            let threshold = progress.threshold(phase as u64);
            assert!(!progress.trip_sample(
                first,
                start + threshold - Duration::from_nanos(1),
                &estop,
                &fence
            ));
            assert!(!estop.is_latched());
            assert!(!fence.is_fenced());

            let next = start + threshold;
            progress.enter_at(phase, next);
            assert!(!progress.trip_sample(first, next, &estop, &fence));
            assert!(!progress.hung());
            let current = progress.state.load(Ordering::Acquire);
            assert!(progress.trip_sample(current, next + threshold, &estop, &fence));
            assert!(progress.hung());
            assert!(estop.is_latched());
            assert!(fence.is_fenced());

            progress.enter_at(Phase::SafeHold, next + threshold);
            assert!(!progress.hung());
            assert!(progress.tripped());
            assert!(estop.is_latched());
            assert!(fence.is_fenced());
        }
    }
}
