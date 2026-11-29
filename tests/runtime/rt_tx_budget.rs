//! Virtual-bus tests for bounded per-tick CAN TX and per-frame TX instrumentation
//! (armd 1.6 stage 3 §4):
//! - Queue-full injection (`WouldBlock` and `ENOBUFS` / `NoBufferSpace`), zero retry sleeps
//! - Mid-batch E-stop and authorized stop dropping pending motion frames
//! - Inclusive 45 ms expiry on both carried-over queue frames and the MIT deadline fence
//! - Budget exhaustion (`max_frames` and absolute `max_duration` cutoff) carrying fresh frames,
//!   coalescing opposite consecutive targets, and dropping stale ones
//! - Shared tick budget across RX recovery / 0xCC refresh and target writes (early backpressure
//!   closes the entire pass)
//! - MIT partial-batch trip, oversized-batch preflight, and fail-closed flush handling
//! - Per-frame wall/CPU timing exposed through `GET /api/v1/diagnostics/tick`
//! - Fail-closed legacy supervisor bridge on a backpressured final release batch

include!("rt_tx_budget_part_1.rs");
include!("rt_tx_budget_part_2.rs");
include!("rt_tx_budget_part_3.rs");
include!("rt_tx_budget_part_4.rs");
include!("rt_tx_budget_part_5.rs");
