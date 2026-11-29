//! Watchdog hold continuity and off-lock `mit_timeout` integration tests (B601-DM SG2002 timing).
//!
//! Emulates Damiao's hardware `TIMEOUT` watchdog (`RID_TIMEOUT = 2000` -> 100 ms at 50 µs/count on
//! J1–J6; J7 `PosForce` keeps `TIMEOUT = 0` by design; `0xCC` status polls do NOT refresh the
//! watchdog; expiry disables the motor and latches state `0xD` CAN Communication Loss) under
//! SG2002-like SPI-CAN timing (`tx_step` ~0.45–0.5 ms/frame, 1–3 ms per-motor reply delay, 50 Hz
//! 20 ms releases).

include!("timeout_continuity_part_1.rs");
include!("timeout_continuity_part_2.rs");
