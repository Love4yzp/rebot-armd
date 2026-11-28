//! Extracted `SupervisorInner::tick_control_inner` body stages (armd 1.6.2).
//!
//! Private to `crate::supervisor`; `tick_phase` marks, RX/TX cutoff installation and
//! cleanup, scratch handoffs, and fences remain in `tick_control_inner`.

mod gripper;
