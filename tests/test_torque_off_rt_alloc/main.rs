//! Zero-allocation proof for stopped torque-off on `armd-control` (RT invariant #5):
//! verifies 0 heap allocations and 0 frees across:
//! 1. Stopped `TorqueOff` refused (`TORQUE_OFF_WOULD_DROP` — raised & stale)
//! 2. Stopped `TorqueOff` allowed and confirmed (`Outcome::Completed`)
//! 3. Stopped `TorqueOff` allowed with TX failure (`disable_step_failed`)
//! 4. Stopped `TorqueOff` allowed with confirmation timeout (`FEEDBACK_UNCONFIRMED`)

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
