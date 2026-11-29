//! Integration tests for P0-2:
//! - Boundary 1 (upload) & Boundary 2 (disk reload / resolve / activate / bundle)
//!   MJCF + STL/OBJ security, format, reference-closure, and budget validation
//! - Two-phase `tx_id` sim activation state machine (`prepare -> commit -> abort -> reconcile`),
//!   `DEGRADED_SPLIT` automatic convergence / rollback, and `/api/v1/sandbox/recover-split`.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
include!("part_5.rs");
