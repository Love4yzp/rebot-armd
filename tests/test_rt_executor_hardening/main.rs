//! Targeted regression tests for RT Stage 3 Step 1 R3 Class-A hardening:
//! 1. Legacy Damiao mode-restore retry E-stop gate (`transmit_with_retry_guarded`)
//!    + preservation of legacy gravity-comp exit `set_joint_modes` after E-stop.
//! 2. Final E-stop recheck before `can.flush()` on Damiao target batches (normal + MIT fenced).
//! 3. Bounded multi-slot off-thread fault reclamation (`SafetyManager::RETIRED_STATE_CAPACITY`)
//!    with no overwrite on consecutive faults and fail-closed refusal when full.
//! 4. PositionLead enable completion on a sub-release wake with 0 alloc/free across enable/disable cycles.
//! 5. SimArmDriver single transport writer (owner-routed keepalive, 0 `armd-sim-rx` sends after handoff)
//!    and strictly non-blocking RT reads when `armd-sim-rx` holds the shared state mutex.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
