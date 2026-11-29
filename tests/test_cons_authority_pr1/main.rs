//! PR 1 executor consolidation negative & dual-owner parity tests:
//!
//! 1. Primitive 1 (`AuthorityProof`):
//!    - Stale proof negative tests: pre-existing fault / already-stopped state is NOT proof;
//!      bare `safety.latch(...)` without an owner stop effect is NOT proof; pending E-stop /
//!      pending stop request fences output without counting as proof; lease loss revokes
//!      authority without counting as proof; ownership generation change invalidates prior
//!      baselines.
//!    - Positive proof tests: applied general stop, applied E-stop, and applied qualifying fault
//!      stop (`ThermalTrip`, `BusLossFallback`) after admission return event-specific
//!      `AuthorityProof` tied to the same owner generation.
//!    - Explicit recovery helper (`new_estop_since`): tolerates baseline pre-existing applied
//!      latch while aborting on a new pending or applied E-stop.
//!    - Dual-owner parity (`OWNER_LEGACY` vs `OWNER_EXECUTOR`) for applied-stop vs lease-loss
//!      and pre-existing stopped state.
//!
//! 2. Primitive 2 (`OperatorGrant` / `OperatorRequirement`):
//!    - Revocation between queueing and admission on direct `gravity_comp_command` and
//!      `ModeSwitch` sessions on BOTH owners.
//!    - Fail-closed `OperatorRequirement::NotRequired` refusal on protected `gravity_comp` and
//!      `ModeSwitch` when `operator_auth_enforced == true` on BOTH owners.
//!    - Revocation between staging and activation (`Reserve -> logout -> VerifyAuthority/Activate`
//!      for both volatile pre-persist and durable post-persist paths) on BOTH owners.
//!    - Live mid-session operator grant revocation during `ModeSwitch` on BOTH owners.
//!
//! 3. Primitive 3 (Session admission & terminal credit accounting):
//!    - Missing destination fails closed with `NO_DESTINATION` (both via `start_mode_switch_session`
//!      and direct `ConfigRequest::StartModeSwitch(..., None)` on `OWNER_EXECUTOR`); explicit
//!      internal path (`ClientId(0)` / `admit_internal`) succeeds on BOTH owners.
//!    - Full credit saturation (`RepliesFull` / `REPLIES_FULL`) with exact global & per-connection
//!      credit counts.
//!    - Rejection & RAII rollback on lease/epoch/operator/deadline/busy failures and dropped guard,
//!      plus single-use `stage_for_admission()` enforcement.
//!    - Disconnect credit recovery & closed-client admission refusal (`ConnectionClosed`).
//!    - Session slot reuse AND router connection-slot reuse (stale ticket from closed client A
//!      cannot corrupt client B's credit on the reused slot) with exact credit counts.

include!("part_1.rs");
include!("part_2.rs");
