//! Comprehensive dual-owner (`OWNER_LEGACY` and `OWNER_EXECUTOR`) Phase B adaptive grasp test suite.
//!
//! Covers every requirement of `grasp-phase-b-spec.md` except the real-arm hardware test:
//! 1. Oblique geometry end-to-end (legacy `IK_UNREACHABLE` -> adaptive oblique succeeds -> `place`
//!    consumes `HeldObject`); asserts `yaw_outward` is never applied and J7 moves ONLY in gripper
//!    children (0 J7 drift during arm children).
//! 2. Swept-joint `pregrasp` fallback (`PregraspMode::SweptJoint`) with `lock_j7_hold: true`
//!    preserving exact IK branch and locking J7 on both owners.
//! 3. Mid-transition keep-out, thin keep-out piercing carried-object face (all 8 corners outside)
//!    during `separation` and `lift`, and dry-run/live refusal parity with checked-only hints.
//! 4. Contact vs empty (`NOT_HOLDING` -> closed-jaw withdrawal, NEVER opening jaws at contact),
//!    early contact outside `contact_window_m` (`COLLISION` -> open-jaw withdrawal), and post-lift
//!    drop (`DROPPED` -> NO automatic regrip retry) on both owners.
//! 5. Lease-free `OWNER_EXECUTOR` dry-run parity (0 `SupervisorLock`) + legacy dry-run untouched +
//!    budget exhaustion / lift torque / tight parent deadline parity.
//! 6. Stale/cached frames (`TARGET_LOST`), `model_generation` change (`DETECTION_UNAVAILABLE`),
//!    shifted / rotated / ambiguous duplicate targets (`TARGET_DISPLACED`), stale start pose
//!    (`PLAN_STALE`), and concurrent revision mutations (workspace, grasp_setup, calibration,
//!    including final-poll-to-`FinishMacro(Done, HeldUpdate::Set)` race).
//! 7. Boundary Stop / E-Stop / Fault / LeaseLoss / Timeout (`GRASP_TIMEOUT`) matrix on BOTH owners:
//!    asserts EXACTLY ONE terminal and ZERO motion TX after effective TX cutoff.
#![allow(clippy::too_many_arguments)]

include!("grasp_phase_b_part_1.rs");
include!("grasp_phase_b_part_2.rs");
include!("grasp_phase_b_part_3.rs");
