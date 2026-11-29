//! PR0C `ModeSwitch` service & dual-owner parity test suite (spec item 6):
//!
//! 1. FakeBus Damiao `TIMEOUT = 2000` (100 ms on J1–J6, 0 on J7) SG2002 timing emulation:
//!    - 6-axis energized switch `PositionVelocity -> Impedance -> PositionVelocity`
//!    - Verified max control-frame gap `<= 40 ms` on every arm axis, 0 `0xD` watchdog expiries
//!    - Every wire control frame matches the axis's last confirmed mode (0 unverified frames)
//!    - Zero heap allocations (`alloc == alloc_zeroed == realloc == dealloc == 0`) on RT step
//! 2. Watchdog-budget-first under tight TX budget, ACK-just-after-RX predictive abort boundary,
//!    and `require_post_write_readback` admission gating (50 Hz refusal vs 100 Hz success).
//! 3. Causal confirmation rejections: mandatory `Impedance` wire-range check, partial-switch
//!    causal rollback (`RolledBack`), failed flush after `REG_WRITE` (`Ambiguous`), duplicate
//!    write ACK (`Ambiguous`), J7 wrong reply CAN ID, and energized `ConfirmOnly` contradiction.
//! 4. PR0B session lifecycle: saturated off-RT `rt_core/stream` (authoritative poll + P-F1
//!    terminal intact), stale cancel/clear targeting replaced session, and external revocation
//!    with write in flight immediately invalidating driver verified mode.
//! 5. Dual-owner parity (`OWNER_LEGACY` vs `OWNER_EXECUTOR` identical results):
//!    - `dual_owner_j7_gripper_mode_confirmation_pos_vel_and_pos_force`
//!    - `dual_owner_energized_mode_switch_and_rollback_parity`
//!    - `dual_owner_mode_switch_authority_and_ambiguity_safe_hold_parity`

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
