//! Phase 1 joint-tracking tests (position lead, default off).
//!
//! Covers the four Phase 1 acceptance tests from the joint-tracking spec:
//! 1. `tracking_off_wire_equivalence`
//! 2. `lead_first_order_tracking`
//! 3. `lead_limits_and_withdrawal`
//! 4. `tracking_safety_references`

include!("joint_tracking_part_1.rs");
include!("joint_tracking_part_2.rs");
include!("joint_tracking_part_3.rs");
include!("joint_tracking_part_4.rs");
