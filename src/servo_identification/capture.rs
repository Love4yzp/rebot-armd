//! Capture audit and per-axis feedback freshness / coalescing / sequence checks for servo identification.

use crate::rt_core::mailbox::MAX_DOF;
use crate::rt_core::recorder::RecorderSample;

use super::fit::resolve_command_times;
use super::types::TrialSegment;

/// Default maximum per-axis RX age allowed during capture completeness audit (matches
/// `admission::DEFAULT_MAX_FEEDBACK_AGE_MS`).
pub const DEFAULT_CAPTURE_MAX_RX_AGE_S: f64 = 0.25;

/// Per-axis capture integrity and feedback refresh interval statistics.
#[derive(Debug, Clone, PartialEq)]
pub struct AxisCaptureStats {
    pub joint: usize,
    pub fresh_samples: usize,
    pub coalesced_events: usize,
    pub non_monotonic_events: usize,
    pub stale_rx_events: usize,
    pub period_p50_s: Option<f64>,
    pub period_p95_s: Option<f64>,
    pub feedback_hold_ticks: u32,
}

/// Whole-run capture integrity audit over recorded [`RecorderSample`]s.
#[derive(Debug, Clone, PartialEq)]
pub struct CaptureAudit {
    pub capture_complete: bool,
    /// True when any sample came from a driver that does not declare genuine per-frame sequences.
    pub sequence_unverified: bool,
    pub dropped_samples: u64,
    pub release_gaps: usize,
    pub coalesced_axes: Vec<usize>,
    pub stale_axes: Vec<usize>,
    pub per_axis: Vec<AxisCaptureStats>,
}

impl CaptureAudit {
    pub fn axis(&self, joint: usize) -> Option<&AxisCaptureStats> {
        self.per_axis.iter().find(|a| a.joint == joint)
    }
}

fn percentile_sorted(sorted: &[f64], p: f64) -> Option<f64> {
    if sorted.is_empty() {
        return None;
    }
    let clamped = p.clamp(0.0, 1.0);
    let idx = ((sorted.len() - 1) as f64 * clamped).round() as usize;
    sorted.get(idx).copied()
}

/// Audit a captured stream of control-release samples for drops, release-sequence gaps,
/// unverified per-frame sequence counters, per-axis coalesced feedback (`seq` jump > 1),
/// per-axis RX staleness beyond [`DEFAULT_CAPTURE_MAX_RX_AGE_S`], and actual reply-receive
/// feedback refresh intervals.
pub fn audit_capture(
    samples: &[RecorderSample],
    dropped_samples: u64,
    axes: &[usize],
    tick_period_s: f64,
) -> CaptureAudit {
    audit_capture_with_max_rx_age(
        samples,
        dropped_samples,
        axes,
        tick_period_s,
        DEFAULT_CAPTURE_MAX_RX_AGE_S,
    )
}

/// Same as [`audit_capture`], enforcing an explicit per-axis RX age budget (`max_rx_age_s`).
/// Repeated `(feedback_seq, feedback_rx_s)` pairs are allowed while RX age stays within budget.
pub fn audit_capture_with_max_rx_age(
    samples: &[RecorderSample],
    dropped_samples: u64,
    axes: &[usize],
    tick_period_s: f64,
    max_rx_age_s: f64,
) -> CaptureAudit {
    let sequence_unverified = samples.is_empty() || samples.iter().any(|s| !s.sequence_verified);
    let cmd_times = resolve_command_times(samples, tick_period_s);
    let budget_valid = max_rx_age_s.is_finite() && max_rx_age_s > 0.0;

    let mut release_gaps = 0usize;
    for pair in samples.windows(2) {
        let a = pair[0].release_seq;
        let b = pair[1].release_seq;
        if a > 0 && b != a.saturating_add(1) {
            release_gaps += 1;
        }
    }

    let mut per_axis = Vec::with_capacity(axes.len());
    let mut coalesced_axes = Vec::new();
    let mut stale_axes = Vec::new();
    let mut any_non_monotonic = false;

    for &joint in axes {
        if joint >= MAX_DOF {
            continue;
        }
        let mut prev_seq: Option<u64> = None;
        let mut prev_rx_s: Option<f64> = None;
        let mut prev_rel: Option<u64> = None;
        let mut fresh_samples = 0usize;
        let mut coalesced_events = 0usize;
        let mut non_monotonic_events = 0usize;
        let mut stale_rx_events = 0usize;
        let mut rx_intervals: Vec<f64> = Vec::new();
        let mut rel_intervals: Vec<f64> = Vec::new();

        for (k, s) in samples.iter().enumerate() {
            let seq = s.feedback_seq[joint];
            let rx_s = s.feedback_rx_s[joint];
            let cmd_t = cmd_times[k];
            if !budget_valid || !rx_s.is_finite() || (cmd_t - rx_s) > max_rx_age_s + 1e-6 {
                stale_rx_events += 1;
            }
            match prev_seq {
                None => {
                    prev_seq = Some(seq);
                    prev_rx_s = rx_s.is_finite().then_some(rx_s);
                    prev_rel = Some(s.release_seq);
                    if seq > 0 {
                        fresh_samples += 1;
                    }
                }
                Some(prev) => {
                    if seq < prev {
                        non_monotonic_events += 1;
                    } else if seq > prev {
                        let delta = seq - prev;
                        if delta > 1 {
                            coalesced_events += 1;
                        } else {
                            fresh_samples += 1;
                            if let (Some(prx), true) = (prev_rx_s, rx_s.is_finite()) {
                                let dt = rx_s - prx;
                                if dt.is_finite() && dt > 0.0 {
                                    rx_intervals.push(dt);
                                }
                            }
                            if let Some(prel) = prev_rel {
                                if s.release_seq > prel {
                                    rel_intervals.push((s.release_seq - prel) as f64);
                                }
                            }
                        }
                        prev_seq = Some(seq);
                        prev_rx_s = rx_s.is_finite().then_some(rx_s);
                        prev_rel = Some(s.release_seq);
                    }
                }
            }
        }

        rx_intervals.sort_by(|a, b| a.total_cmp(b));
        rel_intervals.sort_by(|a, b| a.total_cmp(b));

        let median_rel_ticks = percentile_sorted(&rel_intervals, 0.5);
        let period_p50_s = percentile_sorted(&rx_intervals, 0.5)
            .or_else(|| median_rel_ticks.map(|t| t * tick_period_s));
        let period_p95_s = percentile_sorted(&rx_intervals, 0.95)
            .or_else(|| percentile_sorted(&rel_intervals, 0.95).map(|t| t * tick_period_s))
            .or(period_p50_s);

        let feedback_hold_ticks = if let Some(med_ticks) = median_rel_ticks {
            (med_ticks.round() as u32).max(1)
        } else if let Some(p50) = period_p50_s {
            if tick_period_s > 0.0 {
                ((p50 / tick_period_s).round() as u32).max(1)
            } else {
                1
            }
        } else {
            1
        };

        if coalesced_events > 0 {
            coalesced_axes.push(joint);
        }
        if stale_rx_events > 0 {
            stale_axes.push(joint);
        }
        if non_monotonic_events > 0 {
            any_non_monotonic = true;
        }
        per_axis.push(AxisCaptureStats {
            joint,
            fresh_samples,
            coalesced_events,
            non_monotonic_events,
            stale_rx_events,
            period_p50_s,
            period_p95_s,
            feedback_hold_ticks,
        });
    }

    let capture_complete = !sequence_unverified
        && dropped_samples == 0
        && release_gaps == 0
        && coalesced_axes.is_empty()
        && stale_axes.is_empty()
        && !any_non_monotonic
        && !samples.is_empty();

    CaptureAudit {
        capture_complete,
        sequence_unverified,
        dropped_samples,
        release_gaps,
        coalesced_axes,
        stale_axes,
        per_axis,
    }
}

/// Returns the contiguous slice of `samples` whose `release_seq` falls within `seg`'s bounds.
pub fn slice_segment_samples<'a>(
    samples: &'a [RecorderSample],
    seg: &TrialSegment,
) -> &'a [RecorderSample] {
    let start = samples.partition_point(|s| s.release_seq < seg.start_release_seq);
    let end = samples.partition_point(|s| s.release_seq <= seg.end_release_seq);
    if start >= end || end > samples.len() {
        &[]
    } else {
        &samples[start..end]
    }
}
