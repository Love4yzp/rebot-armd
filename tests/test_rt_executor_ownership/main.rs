//! Stage 3 step 1 ownership transfer verification:
//! - Strictly one bus writer (`armd-control`) and safe one-way Legacy -> Executor handoff
//! - No Tokio runtime entry during a release (with thread-local guard + negative panic tests)
//! - Exact per-release order via `ReleaseEngine` & single budgeted RX pass
//! - Absolute monotonic release grid, `skipped_releases` accounting, real elapsed `dt` across wakes
//! - Lock-serialized per-waiter pinned E-stop acknowledgement (> 64 epochs & handoff race)
//! - Bounded `clear_fault_budgeted` semantics
//! - Legacy vs Executor parity across mock, `SimArmDriver` UDP loopback (`127.0.0.1:0`), and
//!   `DamiaoArmDriver<FakeBus>` (publication, watchdog park, torque confirmation/failure, shutdown)
//! - Two-phase off-thread persistence (all outcomes + B1 race + Persistence #5 + saturation)
//! - Off-thread diagnostics & payload reclamation under paused dispatcher
//! - CLI startup gate smoke test (`ARMD_RT_OWNER=executor`)

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
