//! Per-axis plausibility filter for the Feetech present-temperature byte.
//!
//! The scheduled ancillary read (8 bytes at 0x38) carries the temperature in byte 7. A single
//! checksum-valid but wrong byte (2026-12-02 SO-ARM101 S4 soak: J3 read 150 °C at 33 °C) must not
//! trip thermal protection. The published value is the minimum of the last
//! [`CONFIRM_SAMPLES`] accepted samples taken within [`CONFIRM_WINDOW`], so thermal trip needs
//! that many distinct hot samples. Until a window confirms, the previously published value is
//! held. When no sample has been accepted for [`INVALID_FAULT_AFTER`] while samples keep
//! arriving, NaN is published: the supervisor then latches `INVALID_TELEMETRY` while torqued and
//! never accrues thermal cooldown.
//!
//! Cadence (control release 20 ms, ancillary lane on odd releases, two groups of three servos):
//! each axis is sampled every 80 ms nominal, 240 ms after two omitted visits. Three samples span
//! at most 2 x 240 ms = 480 ms < [`CONFIRM_WINDOW`].

use std::time::{Duration, Instant};

/// Highest plausible STS3215 temperature reading.
pub(super) const MAX_PLAUSIBLE_C: f32 = 100.0;
/// A sample farther than this from the last accepted one (within [`STEP_WINDOW`]) is suspect.
pub(super) const MAX_STEP_C: f32 = 10.0;
pub(super) const STEP_WINDOW: Duration = Duration::from_secs(1);
/// Accepted samples needed before a new value is published.
pub(super) const CONFIRM_SAMPLES: usize = 3;
/// All confirming samples must lie within this span.
pub(super) const CONFIRM_WINDOW: Duration = Duration::from_secs(1);
/// Without an accepted sample for this long, the published temperature becomes NaN.
pub(super) const INVALID_FAULT_AFTER: Duration = Duration::from_secs(5);

/// Classification of one temperature byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::driver::bus_servo) enum TemperatureSample {
    Accepted,
    /// Outside `0..=MAX_PLAUSIBLE_C`.
    Implausible,
    /// More than [`MAX_STEP_C`] from the last accepted sample within [`STEP_WINDOW`].
    Suspect,
}

#[derive(Debug, Clone, Copy)]
pub(in crate::driver::bus_servo) struct TemperatureFilter {
    window: [(f32, Instant); CONFIRM_SAMPLES],
    len: usize,
    last_accepted: Option<(f32, Instant)>,
    first_seen: Option<Instant>,
    published: f32,
}

impl Default for TemperatureFilter {
    fn default() -> Self {
        let now = Instant::now();
        Self {
            window: [(0.0, now); CONFIRM_SAMPLES],
            len: 0,
            last_accepted: None,
            first_seen: None,
            published: 0.0,
        }
    }
}

impl TemperatureFilter {
    /// Feeds one raw temperature byte sampled at `at` and returns the value to publish.
    pub(in crate::driver::bus_servo) fn sample(&mut self, raw: u8, at: Instant) -> (f32, TemperatureSample) {
        let celsius = f32::from(raw);
        self.first_seen.get_or_insert(at);
        let verdict = if !(0.0..=MAX_PLAUSIBLE_C).contains(&celsius) {
            TemperatureSample::Implausible
        } else if self.last_accepted.is_some_and(|(prev, prev_at)| {
            at.saturating_duration_since(prev_at) <= STEP_WINDOW && (celsius - prev).abs() > MAX_STEP_C
        }) {
            TemperatureSample::Suspect
        } else {
            TemperatureSample::Accepted
        };
        if verdict == TemperatureSample::Accepted {
            self.last_accepted = Some((celsius, at));
            self.push(celsius, at);
            if self.len == CONFIRM_SAMPLES {
                self.published = self.window.iter().map(|&(c, _)| c).fold(f32::INFINITY, f32::min);
            }
        } else {
            // A rejected sample breaks the streak: a trip needs consecutive accepted samples.
            self.len = 0;
        }
        let since = self.last_accepted.map_or(self.first_seen, |(_, t)| Some(t));
        if since.is_some_and(|t| at.saturating_duration_since(t) >= INVALID_FAULT_AFTER) {
            self.published = f32::NAN;
        }
        (self.published, verdict)
    }

    fn push(&mut self, celsius: f32, at: Instant) {
        // Drop samples older than the window, then keep the newest CONFIRM_SAMPLES.
        let mut kept = 0;
        for i in 0..self.len {
            let entry = self.window[i];
            if at.saturating_duration_since(entry.1) <= CONFIRM_WINDOW && entry.1 < at {
                self.window[kept] = entry;
                kept += 1;
            }
        }
        if kept == CONFIRM_SAMPLES {
            self.window.copy_within(1.., 0);
            kept -= 1;
        }
        self.window[kept] = (celsius, at);
        self.len = kept + 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const STEP: Duration = Duration::from_millis(80);

    #[test]
    fn single_implausible_byte_does_not_publish() {
        let t0 = Instant::now();
        let mut f = TemperatureFilter::default();
        for i in 0..3 { f.sample(33, t0 + STEP * i); }
        assert_eq!(f.sample(0x96, t0 + STEP * 3), (33.0, TemperatureSample::Implausible));
        assert_eq!(f.sample(34, t0 + STEP * 4).0, 33.0);
    }

    #[test]
    fn hot_needs_three_distinct_samples() {
        let t0 = Instant::now();
        let mut f = TemperatureFilter::default();
        for i in 0..3 { f.sample(68, t0 + STEP * i); }
        assert_eq!(f.sample(72, t0 + STEP * 3).0, 68.0);
        assert_eq!(f.sample(72, t0 + STEP * 4).0, 68.0);
        assert_eq!(f.sample(72, t0 + STEP * 5).0, 72.0);
        // A duplicate timestamp is not a distinct sample.
        let mut g = TemperatureFilter::default();
        for _ in 0..3 { g.sample(72, t0); }
        assert_eq!(g.sample(72, t0).0, 0.0);
    }

    #[test]
    fn suspect_jump_and_gap_restart_streak() {
        let t0 = Instant::now();
        let mut f = TemperatureFilter::default();
        for i in 0..3 { f.sample(40, t0 + STEP * i); }
        assert_eq!(f.sample(60, t0 + STEP * 3).1, TemperatureSample::Suspect);
        // After the step window the jump is accepted, but needs a fresh confirmation.
        let late = t0 + STEP * 2 + STEP_WINDOW + STEP;
        assert_eq!(f.sample(60, late), (40.0, TemperatureSample::Accepted));
        assert_eq!(f.sample(60, late + STEP).0, 40.0);
        assert_eq!(f.sample(60, late + STEP * 2).0, 60.0);
        // Samples farther apart than the window never confirm together.
        let mut g = TemperatureFilter::default();
        for i in 0..3 { g.sample(30, t0 + CONFIRM_WINDOW * i); }
        assert_eq!(g.sample(30, t0 + CONFIRM_WINDOW * 3).0, 0.0);
    }

    #[test]
    fn persistent_invalid_publishes_nan() {
        let t0 = Instant::now();
        let mut f = TemperatureFilter::default();
        for i in 0..3 { f.sample(33, t0 + STEP * i); }
        let last = t0 + STEP * 2;
        assert!(f.sample(0xFF, last + INVALID_FAULT_AFTER - STEP).0.is_finite());
        assert!(f.sample(0xFF, last + INVALID_FAULT_AFTER).0.is_nan());
        let mut g = TemperatureFilter::default();
        assert!(g.sample(0xFF, t0).0.is_finite());
        assert!(g.sample(0xFF, t0 + INVALID_FAULT_AFTER).0.is_nan());
    }
}
