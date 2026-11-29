//! Stage 3 PR B2: whole-release and sub-release-wake allocation counter proof.
//!
//! Installs [`TimedAlloc`] as this binary's global allocator and runs every measured RT executor
//! fixture with `cfg.alloc_timing = true`, proving:
//! 1. Per-operation (`alloc`, `alloc_zeroed`, `realloc`, `dealloc`) counting is exact and
//!    independent of mid-release `alloc::take()` resets and the droppable `diag_tx` ring.
//! 2. Positive controls in the release tail (after `diag_tx.push` + `hub.wake()`) and in
//!    sub-release wakes detect exact counts for `alloc`, `alloc_zeroed`, `realloc`, and
//!    scope-exit local destruction (`dealloc`), with disjoint release/wake windows.
//! 3. With consumers stalled (observation hub `reader_guard`, broker poll paused, persist worker
//!    paused, saturated diagnostic/E-stop/persistence rings), normal commits, refused commits,
//!    pre-frame transition refusals, authorized urgent stops, terminal retirement, and saturated
//!    observation/E-stop/persistence/diagnostics queues perform strictly zero heap operations on
//!    `armd-control`, keep advancing publication, and reclaim payloads off-thread.
//! 4. Known allocations in in-flight B3/A8-owned files are captured as `#[ignore]` tests with
//!    exact `file:line` attribution and unblock conditions (affected families remain gated).

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
