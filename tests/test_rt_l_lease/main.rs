//! Stage 3 PR L1 integration & zero-allocation test suite:
//! - Lease lifecycle (`acquire_lease`, `force: true` preemption, `release_lease`, disconnect)
//! - Connection-bound `heartbeat` omission rule, `epoch_sync`, expiry non-resurrection, Stop safety
//! - Per-session lock-free `OperatorGrant` live revocation/expiry and `MAX_OPERATOR_SESSIONS = 64`
//! - `MAX_LIVE_CONNECTIONS = 64` fail-closed cap, slot reclamation, unknown handle refusal
//! - Priority connection lifecycle disconnect under 100% full broker command ring + fencing
//! - Coherent `StateHub` readers (`observation`, `schema`, REST `heartbeat`, WS `?obs_hz=`) with
//!   zero `SupervisorLock` reads while legacy write guard is held, and `503` when executor exits
//! - Zero-alloc / zero-free RT proof under `TimedAlloc` with a live `tracing` subscriber enabled.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
