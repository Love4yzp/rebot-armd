//! Fixed-size RT recorder timing telemetry and off-RT Parquet row representation.
//!
//! All RT-path types (`RecorderSampleTelemetry`, `RawFrameTelemetry`) are `Copy` and
//! strictly bounded to [`MAX_DOF`] (8 axes) with zero heap allocations.

use std::time::Instant;

use crate::rt_core::mailbox::MAX_DOF;

/// Fixed-size, zero-alloc per-release timing telemetry carried inline inside RT recorder samples.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecorderSampleTelemetry {
    /// Per-axis host receive time (seconds on the `SupervisorInner::start_time` monotonic clock).
    /// Entry `j` is valid iff bit `j` of [`Self::fb_rx_valid_mask`] is set.
    pub fb_rx_t: [f64; MAX_DOF],
    /// Bitmask (`bit j` = axis `j`) of valid [`Self::fb_rx_t`] entries (`0` => Parquet row null).
    pub fb_rx_valid_mask: u8,
    /// Per-axis native driver per-frame feedback sequence counter.
    /// Entry `j` is valid iff bit `j` of [`Self::fb_seq_valid_mask`] is set.
    pub fb_seq: [u64; MAX_DOF],
    /// Bitmask (`bit j` = axis `j`) of valid [`Self::fb_seq`] entries (`0` => Parquet row null).
    pub fb_seq_valid_mask: u8,
}

impl Default for RecorderSampleTelemetry {
    fn default() -> Self {
        Self {
            fb_rx_t: [0.0; MAX_DOF],
            fb_rx_valid_mask: 0,
            fb_seq: [0; MAX_DOF],
            fb_seq_valid_mask: 0,
        }
    }
}

impl RecorderSampleTelemetry {
    /// Builds fixed-size telemetry from already-cached driver host RX instants and native driver
    /// sequences (zero alloc, zero locks). Writes zero masks (`null` in Parquet) when absent.
    pub fn from_feedback(
        has_driver: bool,
        dof: usize,
        start_time: Instant,
        rx_instants: &[Option<Instant>],
        driver_seqs: Option<&[u64]>,
    ) -> Self {
        let mut out = Self::default();
        if !has_driver {
            return out;
        }
        let n = dof.min(MAX_DOF);
        for (j, inst) in rx_instants.iter().copied().enumerate().take(n) {
            if let Some(inst) = inst {
                let t = match inst.checked_duration_since(start_time) {
                    Some(d) => d.as_secs_f64(),
                    None => -start_time.saturating_duration_since(inst).as_secs_f64(),
                };
                if t.is_finite() {
                    out.fb_rx_t[j] = t;
                    out.fb_rx_valid_mask |= 1u8 << j;
                }
            }
        }
        if let Some(seqs) = driver_seqs {
            for (j, &s) in seqs.iter().enumerate().take(n) {
                if s > 0 {
                    out.fb_seq[j] = s;
                    out.fb_seq_valid_mask |= 1u8 << j;
                }
            }
        }
        out
    }
}

/// Fixed-size `Copy` telemetry entry stored by direct legacy `EpisodeRecorder` so ticks never
/// allocate per-axis `Vec`s; converted to [`FrameTelemetry`] strictly off-tick before Parquet I/O.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RawFrameTelemetry {
    pub release_seq: u64,
    pub dof: u8,
    pub has_telemetry: bool,
    pub sample: RecorderSampleTelemetry,
}

impl RawFrameTelemetry {
    pub fn into_frame_telemetry(self) -> FrameTelemetry {
        if self.has_telemetry {
            FrameTelemetry::from_rt_sample(self.release_seq, usize::from(self.dof), &self.sample)
        } else {
            FrameTelemetry::default()
        }
    }
}

/// Off-RT per-row timing telemetry stored alongside a [`super::RecordFrame`] when writing or
/// reading Parquet recordings. All fields are optional/nullable.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FrameTelemetry {
    /// Executed control release sequence of the row (`release_seq` u64).
    pub release_seq: Option<u64>,
    /// Per-axis host receive time on the same monotonic clock as `timestamp` (`fb_rx_t` list<f64>).
    pub fb_rx_t: Option<Vec<Option<f64>>>,
    /// Per-axis native driver feedback frame sequence (`fb_seq` list<u64>).
    pub fb_seq: Option<Vec<Option<u64>>>,
}

impl FrameTelemetry {
    /// Materializes off-RT Parquet telemetry from a fixed-size RT sample.
    pub fn from_rt_sample(release_seq: u64, dof: usize, rt: &RecorderSampleTelemetry) -> Self {
        let n = dof.min(MAX_DOF);
        let fb_rx_t = (rt.fb_rx_valid_mask != 0 && n > 0).then(|| {
            (0..n)
                .map(|j| ((rt.fb_rx_valid_mask & (1u8 << j)) != 0).then_some(rt.fb_rx_t[j]))
                .collect()
        });
        let fb_seq = (rt.fb_seq_valid_mask != 0 && n > 0).then(|| {
            (0..n)
                .map(|j| ((rt.fb_seq_valid_mask & (1u8 << j)) != 0).then_some(rt.fb_seq[j]))
                .collect()
        });
        Self {
            release_seq: Some(release_seq),
            fb_rx_t,
            fb_seq,
        }
    }

    /// True if any optional telemetry column carries a non-null value on this row.
    pub fn has_any(&self) -> bool {
        self.release_seq.is_some() || self.fb_rx_t.is_some() || self.fb_seq.is_some()
    }
}
