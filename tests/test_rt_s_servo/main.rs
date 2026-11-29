//! Stage 3 PR S (C1) integration, FakeBus TX, J7 PosForce, zero-alloc, and lock-proof test suite:
//! - Authorize committed lease generation with `authorize_servo_stream` (including after E-stop clear)
//! - Revoke at the owner on release, preemption, expiry, and disconnect BEFORE target consumption
//! - Dispatch `close_servo(old_generation)` off-thread and reject late submissions from that generation
//! - Route WS `servo`, `cartesian_joint_stream`, implicit `positions` shorthand, and `/api/v1/motion/servo`
//!   through `TargetPort::submit_servo`, preserving ingress time, sequence rules, and reply correlation
//! - Keep REST `/api/v1/motion/servo` lease restriction and legacy direct path
//! - Buffered target across disconnect -> preemption -> fresh target from replacement owner: zero old-gen output
//! - J7 PosForce servo frames set J7 intent stamped from admission and go through `check_pos_force_gripper_fresh`
//! - `armd-control`: zero allocation (`TimedAlloc`) and zero `SupervisorLock` attempts.

include!("part_1.rs");
include!("part_2.rs");
