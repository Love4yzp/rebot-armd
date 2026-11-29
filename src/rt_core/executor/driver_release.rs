//! Writer release dispatch shared by the executor and detached SAFE-HOLD.

use std::time::Instant;

use crate::driver::rt_contract::ReleaseIo;
use crate::driver::ArmDriver;
use crate::supervisor::{translate_driver_cutoff_conservative, DriverTxCapOutcome};
use crate::SupervisorInner;

use crate::rt_core::budget::ReleaseBudget;
use crate::rt_core::ops::ReleaseEngine;

/// Establish the legacy marker for pending drivers and in-memory fixtures
/// that instrument the old hooks.
pub(crate) fn begin_legacy_release_if_needed(drv: &mut dyn ArmDriver, seq: u64) {
    if !has_metered_adapter(drv) {
        drv.begin_control_release(seq);
    }
}

fn has_metered_adapter(drv: &dyn ArmDriver) -> bool {
    drv.rt_ext().is_some_and(|rt| {
        !cfg!(any(test, feature = "testing")) || rt.rt_io_bounds().max_tx_per_release != 0
    })
}

/// Start an adapter with the intersection of the owner ledger and driver bounds.
/// Pending drivers and fixture probes retain the legacy deadline hook.
pub(crate) fn begin_driver_release(
    drv: &mut dyn ArmDriver,
    mut io: ReleaseIo,
    adapter_release_entered: &mut bool,
) -> bool {
    if let Some(rt) = drv.rt_ext_mut() {
        let bounds = rt.rt_io_bounds();
        io.rx_remaining = io.rx_remaining.min(bounds.max_rx_per_release);
        io.tx_remaining = io.tx_remaining.min(bounds.max_tx_per_release);
        *adapter_release_entered = true;
        rt.begin_release(io);
        if !cfg!(any(test, feature = "testing")) || bounds.max_tx_per_release != 0 {
            return true;
        }
    }
    drv.set_tx_release_deadline(Some(io.tx_cutoff));
    false
}

pub(crate) fn begin_step2_adapter_release(
    core: &mut SupervisorInner,
    budget: &ReleaseBudget,
    now_fn: &mut dyn FnMut() -> Instant,
) -> Option<DriverTxCapOutcome> {
    let owner_cap = budget
        .deadline()
        .checked_sub(core.tx_release_publish_margin());
    let release_seq = core.control_release_seq;
    let drv = core.driver.as_mut()?.as_exclusive_mut()?;
    drv.rt_ext()?;
    let Some((_, _, tx_cutoff)) = owner_cap
        .and_then(|cap| translate_driver_cutoff_conservative(drv, cap, now_fn).ok())
    else {
        // Feedback still runs in the publication margin. Preserve the legacy
        // release marker without opening a managed TX window.
        if has_metered_adapter(drv) {
            drv.begin_control_release(release_seq);
        }
        return Some(DriverTxCapOutcome::Expired);
    };
    begin_driver_release(
        drv,
        ReleaseIo {
            release_seq,
            tx_cutoff,
            rx_remaining: budget.rx_remaining(),
            tx_remaining: budget.tx_remaining(),
        },
        &mut core.core.adapter_release_entered,
    );
    Some(DriverTxCapOutcome::Installed)
}

pub(crate) fn end_driver_release(drv: &mut dyn ArmDriver) {
    if let Some(rt) = drv.rt_ext_mut() {
        let _ = rt.end_release();
    }
    // Preserve the legacy cleanup for pending drivers and fixture probes.
    if !has_metered_adapter(drv) {
        drv.set_tx_release_deadline(None);
    }
}

pub(super) fn end_executor_release(core: &mut SupervisorInner, engine: &mut ReleaseEngine) {
    let entered = std::mem::take(&mut core.core.adapter_release_entered);
    debug_assert!(entered);
    let Some(drv) = core.driver.as_mut().and_then(|slot| slot.as_exclusive_mut()) else {
        return;
    };
    // The metering callback cannot prevent the matching end callback.
    let before = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        drv.tx().release_budget_consumed()
    }));
    let used = drv.rt_ext_mut().map(|rt| rt.end_release());
    let before = before.unwrap_or_else(|panic| std::panic::resume_unwind(panic));
    if let Some(used) = used {
        let after = drv.tx().release_budget_consumed();
        let tail = (
            after.0.saturating_sub(before.0),
            after.1.saturating_sub(before.1),
        );
        let totals = (after.0.max(used.rx), after.1.max(used.tx));
        engine.charge_adapter_release_usage(totals, tail);
    }
}

#[cfg(test)]
mod tests;
