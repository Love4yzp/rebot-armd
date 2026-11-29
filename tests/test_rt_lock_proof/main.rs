//! Stage 3 §3 PR B1: proof of zero `SupervisorLock` attempts on the RT control thread.
//!
//! Covers:
//! 1. `ControlThreadGuard` independence from `ReleaseGuard` (nesting, panic unwind, and
//!    real `armd-control` thread marking from entry to exit outside `ReleaseGuard`).
//! 2. All 7 `SupervisorLock` acquisition forms (`read`, `try_read`, `write`, `try_write`,
//!    `blocking_write`, `write_owned`, `write_tick`) counted and rejected on a marked thread
//!    BEFORE asserting and BEFORE touching the underlying `tokio::sync::RwLock`, both when
//!    contended (another thread holds the writer) and uncontended, plus callsite timing.
//! 3. All 4 async forms (`read`, `write`, `write_owned`, `write_tick`) constructed off-thread
//!    and polled on a marked thread — both on first poll and on subsequent polls after an
//!    off-thread `Poll::Pending`.
//! 4. Production executor fixtures (`--follower mock` owner and `DamiaoArmDriver<FakeBus>`
//!    CAN bus owner) holding the detached legacy writer on another OS thread throughout:
//!    requiring >= 3 publication advances, matching applied urgent stop generation,
//!    inhibited dynamic output (including mid-batch and post-stop CAN bus trace), and
//!    strictly ZERO `SupervisorLock` attempts before releasing the writer.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
