//! Stage 3 PR Y (C2) end-to-end integration, FakeBus CAN TX, J7 PosForce, Shadow zero-mailbox,
//! embedding `InferenceTicket`, lease-loss reclamation, zero-alloc (`TimedAlloc`), and zero-lock
//! (`control_thread_attempts() == 0`) test suite for RT-executor-owned policy live inference.

#![cfg(feature = "policy-runtime")]

include!("part_1.rs");
include!("part_2.rs");
