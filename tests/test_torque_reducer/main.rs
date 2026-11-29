//! Comprehensive verification suite for the pure `armd::torque` reducer core:
//! - Unit tests for every CiA 402 state, transition, role, boundary, and refusal code
//! - Regression tests for every review Blocker (B1–B13), Major (M1–M16), and Minor (m1–m2)
//! - Synthetic underactuated hand group next to the arm group
//! - Exhaustive short-race permutations (3rd sample vs stop, partial dispatch, thermal, expiry, enable interruption)
//! - Seeded random event-sequence model test: 10,000 sequences × up to 128 events with an
//!   independent capability-tracking oracle and invariants checked after every event
//! - Automatic trace shrinker preserving exact violation kind (event-span deletion, channel/motor
//!   reduction, timestamp boundary shrinking)
//! - Event-indexed JSON regression fixture replay (`tests/fixtures/torque_reducer/*.json`)
//! - Zero-allocation proof on `step()`, `is_disable_authorized()`, and `check_invariants()` using `TimedAlloc`

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
