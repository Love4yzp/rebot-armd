//! Stage 3 PR P integration tests (spec sections A6 + A7):
//! - A6 prepared actions (`move_to` linear & joint, `move_relative`, `move_to_pose`, `gripper`,
//!   `replay`) prepared off-thread from published snapshots and installed via single owner-side
//!   install functions on both RT Executor and Legacy owners.
//! - Authority, domain revision, deadline, start-drift, config-inhibit, and disconnect fences
//!   (`ClosedBitset` exact 1..65536 + fail-closed overflow >= 65536).
//! - Caller-owned `ActionDelivery` bounded backpressure and cross-family FIFO ordering.
//! - A7 macro lifecycle (`BeginMacro` -> `InstallChild` -> `FinishMacro`): independent parent
//!   terminal reservation, strict monotonic `child_seq`, `> PLAN_SLOTS` reclamation, stop
//!   between children, Step-1 Stop + Step-3 replacement, refused replacement leaving parent+child
//!   intact, delayed/duplicate `FinishMacro`, `FinishMacro(Done)` refused during active motion /
//!   settle, forced `FinishMacro(Failed)` quiescence, owner-enforced `MacroRun::deadline` under
//!   `VirtualClock`, contact guard (done + fail modes), live dual-owner `MacroCtx` on
//!   `OWNER_EXECUTOR` with zero `SupervisorLock`, and `grasp_select` Phase A refusal + Phase B
//!   `SelectedGraspMacro` hook.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
include!("part_5.rs");
