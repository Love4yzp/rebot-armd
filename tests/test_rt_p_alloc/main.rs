//! Stage 3 PR P B2 zero-allocation proof (`TimedAlloc`):
//! Proves strictly ZERO heap operations (`alloc`, `alloc_zeroed`, `realloc`, `dealloc`) on
//! `armd-control` across EVERY new PR P request family:
//! - A6 `InstallPrepared` (`Cartesian`, `Joint`, `Gripper`, `Replay`) commit, tick, completion,
//!   and retirement;
//! - A7 `BeginMacro` -> `InstallChild` (`Cartesian`, `Joint`, `Gripper`) -> `FinishMacro(Done, HeldUpdate::Set)`;
//! - Refused prepared actions / children / delayed finishes;
//! - Forced `FinishMacro(Failed)` during active gripper motion (measured-position hold + deferred
//!   bus acceptance `MacroFinish`);
//! - Owner-enforced `MacroRun::deadline` expiry.

include!("part_1.rs");
include!("part_2.rs");
