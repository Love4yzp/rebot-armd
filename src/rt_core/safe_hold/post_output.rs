use super::*;
use crate::rt_core::budget::ReleaseBudget;

impl SafeHoldBuffers {
    pub(super) fn service_post_output(
        &self,
        release: &mut SafeHoldDriverRelease<'_>,
        ctrl: &SafeHoldControl,
        ledger: &ReleaseBudget,
        owner_cap: Instant,
        stopped_this_release: bool,
        now_fn: &mut dyn FnMut() -> Instant,
    ) {
        let Some(adapter) = &mut release.adapter_release else {
            return;
        };
        let drv = &mut *release.driver;
        let cutoff = translate_driver_cutoff_conservative(drv, owner_cap, now_fn)
            .ok()
            .map(|(_, _, cutoff)| cutoff.min(ledger.deadline()));
        let stop_pending = ctrl.endpoint.stops.pending() || self
            .stop_requests
            .as_ref()
            .is_some_and(StopRequests::pending)
            || self
                .estop_state
                .as_ref()
                .zip(self.estop_applied.as_ref())
                .is_some_and(|(requested, applied)| {
                    requested.requested_count() != applied.load(Ordering::SeqCst)
                });
        // The ProcessExit request remains set during permanent hold after the
        // bounded disable attempt has already finished.
        let blocked = stopped_this_release
            || stop_pending
            || (ctrl.process_exit_requested() && !ctrl.is_exited());
        if let Err(err) = service_post_output(
            drv,
            adapter,
            (ledger.rx_remaining(), ledger.tx_remaining()),
            cutoff.filter(|_| !blocked),
        ) {
            ctrl.holding_unconfirmed.store(true, Ordering::Release);
            tracing::error!(error = %err, "SAFE-HOLD driver post-output service failed");
        }
    }
}
