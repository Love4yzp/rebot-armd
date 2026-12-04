//! Fixed-size RT recorder timing telemetry and off-RT Parquet row representation.
//!
//! All RT-path types (`OutputDisposition`, `RecorderSampleTelemetry`) are `Copy` and
//! strictly bounded to [`MAX_DOF`] (8 axes) with zero heap allocations.

use crate::rt_core::mailbox::MAX_DOF;

/// Per-release bus output disposition encoded into the Parquet `out_disposition` (`u8`) column.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OutputDisposition {
    /// Target output was submitted to the bus (or accepted in driverless mock mode) on this release.
    Submitted = 0,
    /// Output was deferred to a later release (e.g., bounded TX backlog or expired release cutoff).
    Deferred = 1,
    /// Output was rejected or failed (E-stop/lease fence, action deadline, TX expiry, or driver error).
    Rejected = 2,
    /// No target output was attempted or submitted on this release (e.g., disarmed or odd Feetech slot).
    #[default]
    None = 3,
}

impl OutputDisposition {
    #[inline]
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    #[inline]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Submitted),
            1 => Some(Self::Deferred),
            2 => Some(Self::Rejected),
            3 => Some(Self::None),
            _ => None,
        }
    }
}

/// Fixed-size, zero-alloc per-release timing telemetry carried inline inside RT recorder samples.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecorderSampleTelemetry {
    /// Per-axis host receive time (seconds on the `SupervisorInner::start_time` monotonic clock).
    /// Entry `j` is valid iff bit `j` of [`Self::fb_rx_valid_mask`] is set.
    pub fb_rx_t: [f64; MAX_DOF],
    /// Bitmask (`bit j` = axis `j`) of valid [`Self::fb_rx_t`] entries (`0` => Parquet row null).
    pub fb_rx_valid_mask: u8,
    /// Per-axis driver per-frame feedback sequence counter.
    /// Entry `j` is valid iff bit `j` of [`Self::fb_seq_valid_mask`] is set.
    pub fb_seq: [u64; MAX_DOF],
    /// Bitmask (`bit j` = axis `j`) of valid [`Self::fb_seq`] entries (`0` => Parquet row null).
    pub fb_seq_valid_mask: u8,
    /// Bitmask (`bit j` = axis `j`) of axes whose target was submitted to the bus on this release.
    /// Valid iff [`Self::out_submitted_mask_valid`] is `true` (`false` => Parquet row `null`).
    pub out_submitted_mask: u32,
    /// True iff [`Self::out_submitted_mask`] was established unambiguously at the capture boundary.
    pub out_submitted_mask_valid: bool,
    /// Output disposition of this release (`0` submitted, `1` deferred, `2` rejected, `3` none).
    pub out_disposition: OutputDisposition,
}

impl Default for RecorderSampleTelemetry {
    fn default() -> Self {
        Self {
            fb_rx_t: [0.0; MAX_DOF],
            fb_rx_valid_mask: 0,
            fb_seq: [0; MAX_DOF],
            fb_seq_valid_mask: 0,
            out_submitted_mask: 0,
            out_submitted_mask_valid: false,
            out_disposition: OutputDisposition::None,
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
    /// Per-axis driver feedback frame sequence (`fb_seq` list<u64>).
    pub fb_seq: Option<Vec<Option<u64>>>,
    /// Bitmask of axes whose target was submitted on this release (`out_submitted_mask` u32).
    pub out_submitted_mask: Option<u32>,
    /// Release output disposition (`out_disposition` u8: 0 submitted, 1 deferred, 2 rejected, 3 none).
    pub out_disposition: Option<u8>,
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
            out_submitted_mask: rt.out_submitted_mask_valid.then_some(rt.out_submitted_mask),
            out_disposition: Some(rt.out_disposition.as_u8()),
        }
    }

    /// True if any optional telemetry column carries a non-null value on this row.
    pub fn has_any(&self) -> bool {
        self.release_seq.is_some()
            || self.fb_rx_t.is_some()
            || self.fb_seq.is_some()
            || self.out_submitted_mask.is_some()
            || self.out_disposition.is_some()
    }
}
