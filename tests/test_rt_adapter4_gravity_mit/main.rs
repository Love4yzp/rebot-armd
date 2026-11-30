//! Adapter 4: Hardware gravity compensation (drag teach) AND MIT tracking runtime on the RT
//! executor (`OWNER_EXECUTOR`) with dual-owner parity (`OWNER_LEGACY` vs `OWNER_EXECUTOR`).
//!
//! Uses `FakeBus` with Damiao `RID_TIMEOUT = 2000` (100 ms watchdog on J1–J6, 0 on J7),
//! `poll_feeds_watchdog = false`, SG2002-like `tx_step`, and `TimedAlloc` as global allocator
//! so every executor test proves:
//! - zero heap allocations/deallocations (`total_allocs() == AllocCounts::ZERO`) on `armd-control`,
//! - zero `SupervisorLock` attempts from `armd-control` (`control_thread_attempts() == 0`),
//! - max committed control-frame gap `<= 40 ms` across all arm joints J1–J6,
//! - zero Damiao `0xD` watchdog expiries,
//! - zero wrong-mode control frames,
//! - zero `CMD_DISABLE` frames during mode switches, E-stop, or SAFE-HOLD,
//! - at most 1 J7 `0x307` frame per release,
//! - identical WS/REST replies, auth checks, error codes, and Rule A′ rest-pose enforcement
//!   between `OWNER_LEGACY` and `OWNER_EXECUTOR`.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
include!("part_5.rs");
include!("part_6.rs");
include!("part_7.rs");
include!("part_8.rs");

mod startup;
mod arm_alloc;
