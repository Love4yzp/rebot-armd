//! Joint tracking Phase 2 (MIT impedance tracking on Damiao motors), disabled by default.
//!
//! Commissioning and qualification gate: the TIMEOUT commissioning writes RAM only (0x55) and
//! confirms the value with a separate read; the qualification record is bound to the profile,
//! joint zero and motor identity; every arm rechecks it against a fresh readback and refuses
//! MIT (the arm does not arm) when anything does not match.

include!("mit_tracking_part_1.rs");
include!("mit_tracking_part_2.rs");
