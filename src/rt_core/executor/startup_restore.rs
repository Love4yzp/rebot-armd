//! Run Damiao commissioning before the chosen writer begins its periodic releases.

use std::time::{Duration, Instant};

use crate::{
    driver::StartupTimeoutRestoreReport, rt_core::safe_hold::SafeHoldControl, SupervisorInner,
};

// Six joints, each with register exchanges and up to four rest-evidence
// attempts, plus the final all-axis probe and startup staging.
pub const STARTUP_RESTORE_BUDGET: Duration = Duration::from_secs(3);

pub(super) fn pending(status: &SafeHoldControl) -> bool {
    status.startup_timeout_requested() && status.startup_timeout_restore.get().is_none()
}

pub(crate) fn run(
    core: &mut SupervisorInner,
    status: &SafeHoldControl,
    deadline: Instant,
    expired: &dyn Fn() -> bool,
) {
    run_monitored(core, status, deadline, expired, None);
}

pub(crate) fn run_monitored(
    core: &mut SupervisorInner,
    status: &SafeHoldControl,
    deadline: Instant,
    expired: &dyn Fn() -> bool,
    progress: Option<&crate::rt_core::writer_monitor::WriterProgress>,
) {
    if !pending(status) {
        return;
    }
    let report = if crate::rt_core::safe_hold::mutations_fenced(&core.internal_fault_lane) {
        StartupTimeoutRestoreReport {
            skipped_reason: Some("SAFE-HOLD mutation fence is active".into()),
            ..Default::default()
        }
    } else {
        core.startup_restore_motor_timeout_until(Some(deadline), expired, progress)
    };
    let _ = status.startup_timeout_restore.set(report);
}
