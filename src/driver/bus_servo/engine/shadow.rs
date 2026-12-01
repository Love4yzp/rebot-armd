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
}
