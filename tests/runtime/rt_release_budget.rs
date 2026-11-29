//! Primitive 4 (`ReleaseBudget`) verification suite.
//!
//! Covers:
//! 1. Single mutable `ReleaseBudget` ledger charging discarded RX frames and budgeted TX attempts
//!    where the transport consumes them, capping combined Step 2 + transition + ModeSwitch +
//!    Window-2 wake + output bus I/O to one ledger.
//! 2. Exhaustion on RX, TX, or monotonic deadline returns pending with zero extra bus I/O and
//!    resumes cleanly at the next eligible release.
//! 3. Sub-budgets (`SubBudget`, `ModeSwitch::step_with_gate_and_stop_proof_ledger`) may only
//!    tighten limits and draw directly from the parent ledger.
//! 4. Dual-owner parity (`OWNER_LEGACY` vs `OWNER_EXECUTOR`) under tight budget limits.

include!("rt_release_budget_part_1.rs");
include!("rt_release_budget_part_2.rs");

#[path = "damiao_rt_continuity.rs"]
mod damiao_rt_continuity;
