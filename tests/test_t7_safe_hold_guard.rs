use armd::{panic_coord::InternalFaultLane, rt_core::safe_hold::mutations_fenced};

#[test]
fn safe_hold_closes_shared_mutation_fence() {
    let lane = InternalFaultLane::new();
    assert!(!mutations_fenced(&lane));
    lane.latch_control_safe_hold_fence();
    assert!(mutations_fenced(&lane));
}
