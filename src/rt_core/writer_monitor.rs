//! Supervisor-side liveness detection. Only the writer advances progress.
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
    Release,
    SafeHold,
    ProtectiveDisable,
}

// The phase and timestamp are one CAS operand. A sampled phase cannot trip a
// newer phase, and writer progress clears the live alarm while retaining TRIPPED.
const HUNG: u64 = 1;
const TRIPPED: u64 = 2;
const TIME_SHIFT: u32 = 5;

pub(crate) struct WriterProgress {
    origin: Instant,
    state: AtomicU64,
    period_ns: AtomicU64,
    release_bound_ns: AtomicU64,
    pub(crate) finished: AtomicBool,
}

impl WriterProgress {
    pub(crate) fn new() -> Self {
        Self {
            origin: Instant::now(),
            state: AtomicU64::new(0),
            period_ns: AtomicU64::new(0),
            release_bound_ns: AtomicU64::new(0),
            finished: AtomicBool::new(false),
        }
    }

    pub(crate) fn configure(&self, period: Duration) {
        self.period_ns.store(ns(period).max(1), Ordering::Release);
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

    pub(crate) fn enter(&self, phase: Phase) {
        if self.period_ns.load(Ordering::Relaxed) != 0 {
            self.enter_at(phase, self.origin.elapsed());
        }
    }

    fn enter_at(&self, phase: Phase, elapsed: Duration) {
        let _ = self
            .state
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |old| {
                let entered = ns(elapsed).max((old >> TIME_SHIFT) + 1);
                Some((entered << TIME_SHIFT) | ((phase as u64) << 2) | (old & TRIPPED))
            });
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

    fn threshold(&self, phase: u64) -> Duration {
        let work = match phase {
            x if x == Phase::Release as u64 || x == Phase::SafeHold as u64 => {
                Duration::from_nanos(self.release_bound_ns.load(Ordering::Acquire))
                    .max(RELEASE_FLOOR)
            }
            x if x == Phase::Restore as u64 => super::executor::STARTUP_RESTORE_BUDGET,
            x if x == Phase::DisarmProof as u64 => crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW,
            x if x == Phase::ProtectiveDisable as u64 => crate::supervisor::PANIC_DISABLE_TIMEOUT,
            // Startup preflight and private staging use the protective-disable
            // allowance as their aggregate upper bound.
            _ => crate::supervisor::PANIC_DISABLE_TIMEOUT,
        };
        work + Duration::from_nanos(self.period_ns.load(Ordering::Acquire)) * 2 + POLL_INTERVAL
    }

    fn trip_sample(
        &self,
        sample: u64,
        elapsed: Duration,
        estop: &EstopState,
        fence: &InternalFaultLane,
    ) -> bool {
        let phase = (sample >> 2) & 7;
        let entered = Duration::from_nanos(sample >> TIME_SHIFT);
        if phase == 0
            || sample & HUNG != 0
            || elapsed.saturating_sub(entered) < self.threshold(phase)
        {
            return false;
        }
        if self
            .state
            .compare_exchange(
                sample,
                sample | HUNG | TRIPPED,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_err()
        {
            return false;
        }
        estop.request_and_latch();
        fence.latch_control_safe_hold_fence();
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
}

fn ns(duration: Duration) -> u64 {
    duration.as_nanos().try_into().unwrap_or(u64::MAX)
}

/// Makes startup progress visible while routing still reports Transferring.
pub(crate) struct StartupWatch<'a>(&'a arc_swap::ArcSwapOption<WriterProgress>);

impl<'a> StartupWatch<'a> {
    pub(crate) fn new(
        slot: &'a arc_swap::ArcSwapOption<WriterProgress>,
        progress: Arc<WriterProgress>,
    ) -> Self {
        slot.store(Some(progress));
        Self(slot)
    }
}

impl Drop for StartupWatch<'_> {
    fn drop(&mut self) {
        self.0.store(None);
    }
}

pub(crate) struct WriterExit<'a>(pub(crate) &'a WriterProgress);

impl Drop for WriterExit<'_> {
    fn drop(&mut self) {
        self.0.state.fetch_and(TRIPPED, Ordering::AcqRel);
        self.0.finished.store(true, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
