//! Extracted `SupervisorInner::tick_control_inner` body stages (armd 1.6.2).
//!
//! Private to `crate::supervisor`; `tick_phase` marks, RX/TX cutoff installation and
//! cleanup, scratch handoffs, and fences remain in `tick_control_inner`.

mod gripper;
mod output;
mod reconcile;
pub(super) mod reference;

#[derive(Debug, Clone, Copy, Default)]
pub(super) struct OutputAccept {
    pub(super) feetech_release_index: Option<u64>,
    pub(super) allow_output_accepted: bool,
    pub(super) driverless_accepted: bool,
    pub(super) gravity_exiting_or_failed: bool,
    pub(super) gravity_driverless_ok: bool,
    pub(super) gravity_handback_ran: bool,
    /// `Some(mask)` when a mid-tick urgent stop or disconnect fence replaced a non-`None`
    /// `TickOutput` with `TickOutput::None` (`mask` preserves any axes submitted pre-fence).
    pub(super) fenced_output_mask: Option<Option<u32>>,
    /// True when `output_tx_cap_expired` deferred motion targets past cutoff while `tick_output`
    /// remained `TickOutput::None`.
    pub(super) deferred_past_cutoff: bool,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct RefStep {
    pub(super) reference_stepped: bool,
    pub(super) time_scale: f64,
}
