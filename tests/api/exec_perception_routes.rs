//! Dual-owner (Legacy vs RT Executor) parity and regression tests for Adapter 1:
//! - Vision / detector / camera REST proxies (`OwnerAgnostic`)
//! - `POST /api/v1/vision/detector` (`ExecutorRequest`) + mutual exclusion with `depth_measure`
//! - Sandbox routes (`OwnerAgnostic` / `ExecutorRequest`) + `read_services` robot identity + policy-use exclusion
//! - Calibration sessions (`OwnerAgnostic`) + calibration hover reads (`ExecutorRequest`) + handoff seeding
//! - Single-view measure (`POST /api/v1/grasp/measure` REST + WS) via `read_services`
//! - Multiview REST + REST home/jog/unload & migrated action stubs (`LEASE_REQUIRED` / `LEASE_ACTIVE`)
//! - Grasp `ActionStatus` diagnostics via `rt_core::stream` patch + overflow / lossless / terminal freeze

include!("exec_perception_routes_part_1.rs");
include!("exec_perception_routes_part_2.rs");
