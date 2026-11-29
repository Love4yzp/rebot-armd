//! W1-SAFE Commit 2 tests (tests-first): canonical `resting_pose` rest-pose envelope
//! across stopped torque-off, Damiao + RobStride driver gates (including K=3 whole-arm
//! causal window and multi-tick continuation), WS `mit_timeout` write vs `0.05` scalar
//! `motor_zero`, capability fail-closed, and `ZeroOffsetDriver` offset re-projection.

include!("w1safe_rest_envelope_part_1.rs");
include!("w1safe_rest_envelope_part_2.rs");
