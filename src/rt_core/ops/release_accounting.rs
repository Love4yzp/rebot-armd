use super::{ReleaseBudget, ReleaseEngine};

impl ReleaseEngine {
    /// Snapshot of the current or most recent release's ledger.
    pub fn last_release_budget(&self) -> Option<ReleaseBudget> {
        self.release_budget
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub(in crate::rt_core) fn charge_adapter_release_usage(
        &mut self,
        totals: (u16, u16),
        tail: (u16, u16),
    ) {
        if let Some(ledger) = &mut self.release_budget {
            // Phase meters may include attempts exempt from the adapter total.
            // Charge the measured tail delta even when those attempts mask it.
            ledger.charge_rx(tail.0.max(totals.0.saturating_sub(ledger.rx_used())), false);
            ledger.charge_tx(tail.1.max(totals.1.saturating_sub(ledger.tx_used())));
        }
    }
}
