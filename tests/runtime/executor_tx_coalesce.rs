//! SG2002 timing simulation and TX coalescing / optional-work deferral / bounded RX recovery tests.
//!
//! Models SG2002 B601-DM timing on a deterministic virtual bus:
//! - TX: 0.5 ms per CAN frame
//! - Separate SPI/IRQ interference model (`mcp251xfd` FIFO 80 preempting `armd-control` FIFO 79)
//! - RX drain: 1.0–1.5 ms per non-empty RX drain pass
//! - Damiao hardware watchdog `TIMEOUT = 2000` (100 ms at 50 µs/count on J1–J6; J7 `TIMEOUT = 0`;
//!   `0xCC` status polls do NOT refresh the watchdog)

include!("executor_tx_coalesce_part_1.rs");
include!("executor_tx_coalesce_part_2.rs");
