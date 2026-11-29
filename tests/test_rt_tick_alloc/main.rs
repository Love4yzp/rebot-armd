//! The steady-state control tick neither allocates nor frees on the control thread: a
//! counting allocator records every allocation and deallocation of the calling thread
//! (armd, std and crate internals) during whole ticks of the supervisor (feedback, control,
//! output, observation build and publication, recording sample).
//!
//! Scenarios: torqued idle hold, a joint quintic move, a servo stream (a new target every
//! tick), a gripper close, and a recording; driverless (mock follower) and with an
//! allocation-free driver double. "Steady state" excludes the tick that starts or ends a
//! motion (a transition may allocate once; the design's step 3 removes that too): each
//! scenario warms up, then counts ticks in the middle of the motion.

include!("part_1.rs");
include!("part_2.rs");
