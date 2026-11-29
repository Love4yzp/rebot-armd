//! Stage 3 PR C / A8: owner-side configuration commits, published configuration readers,
//! calibration/motor-zero/gravity-comp routing, and zero-alloc + lock-proof verification
//! across BOTH `RtOwner::Legacy` and `RtOwner::Executor`.
//!
//! Installs [`TimedAlloc`] as this binary's global allocator and enables `cfg.alloc_timing = true`
//! on every executor fixture so `handle.stats().total_allocs() == AllocCounts::ZERO` proves
//! zero heap allocations and zero heap frees on `armd-control` across:
//! - `ReserveConfig`, `PersistedConfig`, `ActivateConfig`, `ReleaseConfig` (all 7 config domains
//!   + `Calibration`),
//! - revision conflicts, authority revocations, rename failures, dir-sync failures, post-rename
//!   activation failures (`Reconciling`), and dropped `ReservationGuard` cleanup,
//! - `SampleTableCapture`, `SetCalibrationBusy`, `CalibrationRevert`, `InvalidateAfterZero`,
//!   and mock `GravityComp` enter/exit.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
include!("part_5.rs");
