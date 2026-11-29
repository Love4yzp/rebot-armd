//! C-F1 part 2 integration & zero-allocation test suite:
//! hardware commissioning on the RT executor (`DamiaoArmDriver<FakeBus>` + `ZeroOffsetDriver`
//! + `RtExecutor` + `TimedAlloc`).
//!
//! Covers:
//! 1. MIT TIMEOUT dry_run & RAM write (`0x55` RID 9 LE, zero `0xAA` flash writes, separate `0x33` readback).
//! 2. Causal per-request verification (B1): stale queued replies, wrong `reply_id`, ack mismatch,
//!    `ignore_reg_writes`, and `real_flush` cutoff/flush failure (`SentFlushFailed` -> `Uncertain`, no retry).
//! 3. Strict fresh rest-pose evidence for irreversible writes even with `force: true` (B4).
//! 4. Authority revocation mid-batch (Stop, Lease loss, Disconnect) with 0 subsequent TX (B2).
//! 5. MIT qualification fresh readback gate, mismatch refusal, atomic commit & revision bump (M4).
//! 6. Hardware `motor_zero` full sequence: disable-all + confirm (M1), 100 ms spacing, pre-HW MIT
//!    invalidation consistency (B3), raw post-command verify (M2), dependent invalidation, partial
//!    batch -> `Reconciling` + pending marker + startup hardware recovery guidance (B3).
//! 7. Driver-backed software zero & `joint_zero/restore` on executor (updating `ZeroOffsetDriver` + limits).
//! 8. Post-HW dir-sync failure stays `Reconciling` without config-only retry (B3).
//! 9. Damiao `0xD` command-timeout expiry on `FakeBus` + Executor latches fault, fences motion &
//!    rearm, does not auto-clear, keeps 45 ms `MIT_DEADLINE` intact (M5).
//! 10. Paired Legacy vs Executor WS parity + independent direct Rust legacy guards + real-follower gate (m1, m2).

include!("part_1.rs");
include!("part_2.rs");
