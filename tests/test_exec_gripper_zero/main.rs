//! Adapter 3 dual-owner proof suite: mechanical gripper zero check (`/api/v1/action/gripper_zero_check`).
//!
//! Verifies identical WS + REST behavior across BOTH `RtOwner::Legacy` and `RtOwner::Executor`
//! (with `TimedAlloc` proving 0 heap allocations and 0 heap frees on `armd-control`):
//! 1. `store_offset=false` pass/fail threshold, `stop_rad`/`offset_rad`/`pass`, `gripper_zero.state`.
//! 2. `store_offset=true` PR C disk persistence, policy shift, `gripper_calib_revision` bump,
//!    `durability_confirmed`, `GET /api/v1/gripper/calibration` parity, and `prep_env` refresh.
//! 3. `store_offset=true` sanity refusal (`|offset_rad| > 0.5`): `done` + `pass=false`, no write.
//! 4. Conditional operator auth parity on BOTH WS and REST (`store_offset=true` vs `false`,
//!    auth enforced vs disabled) plus mid-motion operator lock revocation.
//! 5. Refusal parity (`NOT_ARMED`, `OBJECT_HELD`, `UNSUPPORTED`, `INVALID_COMMAND`, `LEASE_LOST`,
//!    `EPOCH_MISMATCH`).
//! 6. Motion safety parity: torque cap, seek speed limit, and `GRIPPER_TIMEOUT` (not preempted by
//!    PR0B session `child_deadline`).
//! 7. Executor Stop / E-Stop / Lease-Loss cancellation (holds measured jaw, clears session slot).
//! 8. Executor PR C boundaries: pre-rename revocation, dir-fsync `EIO` -> `PERSIST_FAILED` +
//!    `durability_confirmed=false` + `durability_warning` + background reconciliation retry, and
//!    worker crash after reservation.
//! 9. Stream saturation (`fail_zero_check_stream_push_once`), 20x repeated failure zero-leak proof
//!    (`zero_check_context_count() == 0`), and `PlanSlot` size check.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
