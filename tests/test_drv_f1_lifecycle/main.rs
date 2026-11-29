//! DRV-F1 end-to-end lifecycle, handback, single-deadline, and tiered panic-recovery suite.
//!
//! Covers BOTH Legacy and RT Executor owners against the governing DRV-F1 safety rules:
//! 1. Never disable torque on teardown away from rest.
//! 2. `DisableProtective` is ONLY for `Thermal` and `ProcessExit`.
//! 3. Bus loss alone latches fault + holding unconfirmed (NO `DisableProtective`).
//! 4. Energized handback preserves fresh measured hold + single writer; stalled handback keeps
//!    sole driver ownership in SAFE-HOLD and NEVER publishes `OWNER_LEGACY`.
//! 5. Single end-to-end deadline, atomic startup activation barrier, token-bound `CommitShutdown`.
//! 6. Non-control panic fences commands (`INTERNAL_FAULT`), stops, holds, parks to rest ->
//!    rest-gated disable -> non-recoverable fault naming panicking thread; blocked park holds.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
