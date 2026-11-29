//! Writer release dispatch shared by the executor and detached SAFE-HOLD.

use std::any::Any;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

use crate::driver::rt_contract::ReleaseIo;
use crate::driver::{ArmDriver, ArmDriverError};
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
    adapter_release: &mut Option<ReleaseIo>,
) -> bool {
    if let Some(rt) = drv.rt_ext_mut() {
        let bounds = rt.rt_io_bounds();
        io.rx_remaining = io.rx_remaining.min(bounds.max_rx_per_release);
        io.tx_remaining = io.tx_remaining.min(bounds.max_tx_per_release);
        *adapter_release = Some(io);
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
    let Some((_, _, tx_cutoff)) =
        owner_cap.and_then(|cap| translate_driver_cutoff_conservative(drv, cap, now_fn).ok())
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
        &mut core.core.adapter_release,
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

pub(crate) fn service_post_output(
    drv: &mut dyn ArmDriver,
    grant: ReleaseIo,
    remaining: (u16, u16),
    cutoff: Option<Instant>,
) -> Result<(), ArmDriverError> {
    // Zero-bound test adapters have no I/O grant. Preserve their legacy
    // deadline callback trace while still invoking their release hook.
    if has_metered_adapter(drv) || grant.rx_remaining != 0 {
        let now = drv.clock_now();
        let cutoff = cutoff.map(|cutoff| cutoff.min(grant.tx_cutoff));
        let (remaining, cutoff) = match cutoff {
            Some(cutoff) if cutoff > now => (remaining, cutoff),
            _ => ((0, 0), now.min(grant.tx_cutoff)),
        };
        drv.set_tx_release_deadline(Some(cutoff));
        drv.sync_release_budget_limits(
            remaining.0.min(grant.rx_remaining),
            remaining.1.min(grant.tx_remaining),
        );
    }
    drv.rt_ext_mut()
        .expect("adapter release started")
        .service_post_output()
}

pub(super) fn end_executor_release(
    core: &mut SupervisorInner,
    engine: &mut ReleaseEngine,
    clean: bool,
    control_stop: &AtomicBool,
    now_fn: &mut dyn FnMut() -> Instant,
) -> Result<Result<(), ArmDriverError>, Box<dyn Any + Send>> {
    let grant = core
        .core
        .adapter_release
        .take()
        .expect("adapter release entered");
    let mut before = None;
    let hook = catch_unwind(AssertUnwindSafe(|| {
        let ledger = engine.last_release_budget();
        let owner_cap = ledger.and_then(|ledger| {
            ledger
                .deadline()
                .checked_sub(core.tx_release_publish_margin())
        });
        let Some(drv) = core
            .driver
            .as_mut()
            .and_then(|slot| slot.as_exclusive_mut())
        else {
            return Ok(());
        };
        before = Some(drv.release_budget_consumed());
        if !clean {
            return Ok(());
        }
        let cutoff = owner_cap.and_then(|cap| {
            translate_driver_cutoff_conservative(drv, cap, now_fn)
                .ok()
                .map(|(_, _, translated)| translated)
        });
        let blocked = control_stop.load(Ordering::Acquire)
            || engine.has_pending_urgent(core)
            || core.estop_state.is_latched()
            || core.sessions.is_safe_hold_requested()
            || core.internal_fault_lane.is_fenced();
        let Some(drv) = core
            .driver
            .as_mut()
            .and_then(|slot| slot.as_exclusive_mut())
        else {
            return Ok(());
        };
        let remaining = ledger.map_or((0, 0), |l| (l.rx_remaining(), l.tx_remaining()));
        service_post_output(drv, grant, remaining, cutoff.filter(|_| !blocked))
    }));

    let Some(drv) = core
        .driver
        .as_mut()
        .and_then(|slot| slot.as_exclusive_mut())
    else {
        return hook;
    };
    // Cleanup and metering must still run after a hook panic.
    let end = catch_unwind(AssertUnwindSafe(|| {
        drv.rt_ext_mut().map(|rt| rt.end_release())
    }));
    let accounting = catch_unwind(AssertUnwindSafe(|| {
        let Some(before) = before else {
            return;
        };
        let after = drv.release_budget_consumed();
        let (rx, tx) = end
            .as_ref()
            .ok()
            .and_then(|used| *used)
            .map_or((0, 0), |used| (used.rx, used.tx));
        let totals = (after.0.max(rx), after.1.max(tx));
        let tail = (
            totals.0.saturating_sub(before.0),
            totals.1.saturating_sub(before.1),
        );
        engine.charge_adapter_release_usage(totals, tail);
    }));
    let hook_result = hook?;
    end?;
    accounting?;
    Ok(hook_result)
}

#[cfg(test)]
mod tests;
