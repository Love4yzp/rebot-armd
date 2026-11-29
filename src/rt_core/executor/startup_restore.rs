//! Run Damiao commissioning before the chosen writer begins its periodic releases.

use std::time::Duration;

use crate::{
    driver::StartupTimeoutRestoreReport, rt_core::safe_hold::SafeHoldControl, SupervisorInner,
};

// Six joints, each with register exchanges and up to four rest-evidence
// attempts, plus the final all-axis probe and startup staging.
pub(super) const STARTUP_RESTORE_BUDGET: Duration = Duration::from_secs(3);

pub(super) fn pending(status: &SafeHoldControl) -> bool {
    status.startup_timeout_requested() && status.startup_timeout_restore.get().is_none()
}

pub(crate) fn run(core: &mut SupervisorInner, status: &SafeHoldControl) {
    if !pending(status) {
        return;
    }
    let report = if crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane) {
        StartupTimeoutRestoreReport {
            skipped_reason: Some("SAFE-HOLD mutation fence is active".into()),
            ..Default::default()
        }
    } else {
        core.startup_restore_motor_timeout()
    };
    let _ = status.startup_timeout_restore.set(report);
}
