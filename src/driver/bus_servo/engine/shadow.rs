use std::time::Instant;

use super::FeetechArmDriver;
use crate::driver::{PendingDisableShadowBatch, ShadowExt};
use crate::transport::Transport;

impl<T: Transport> ShadowExt for FeetechArmDriver<T> {
    fn shadow_vendor_kind(&self) -> crate::torque::VendorKind {
        crate::torque::VendorKind::Feetech
    }

    fn set_shadow_enabled(&mut self, enabled: bool) {
        self.shadow_staging.set_enabled(enabled);
    }

    fn drain_shadow_observations(
        &mut self,
        out: &mut [Option<crate::torque::shadow::ShadowDriverObs>],
    ) -> (usize, u64) {
        if self.pending_disable_shadow.is_some() {
            let now = self.clock_now();
            PendingDisableShadowBatch::flush_into(
                &mut self.pending_disable_shadow,
                &mut self.shadow_staging,
                now,
            );
        }
        self.shadow_staging.drain_into(out)
    }

    fn uses_post_call_executor_tap(&self) -> bool {
        true
    }

    fn copy_line_quarantines_since(
        &self,
        seen_seq: u64,
        out: &mut [(Option<Instant>, u64)],
    ) -> (usize, u64, u64) {
        self.line.copy_quarantines_since(seen_seq, out)
    }
}

#[cfg(any(test, feature = "testing"))]
impl<T: Transport> FeetechArmDriver<T> {
    /// Test helper: trigger one RT line quarantine at `clock_now()` via the live `Line` state.
    #[doc(hidden)]
    pub fn testing_enter_line_quarantine(&mut self) {
        let now = self.clock_now();
        self.line
            .quarantine(now, crate::protocol::feetech::testing_line::QuarantineReason::ExchangeFailed);
    }
}
