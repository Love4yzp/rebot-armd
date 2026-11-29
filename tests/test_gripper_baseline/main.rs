//! Grasp contact relative to the learned free-motion torque of the jaw (`armd::gripper_baseline`).
//!
//! Office B601-DM 2026-11-23 (1.5.0-rc8, new finger, no lubricant, at home): unloaded |τ7|
//! median per 0.5 rad bin while |v| > 0.3 rad/s, opening: -6.0: 0.49, -5.5: 0.46, -5.0: 0.47,
//! -4.5: 0.46, -4.0: 0.46, -3.5: 0.41, -3.0: 0.42, -2.5: 0.42, -2.0: 0.32, -1.5: 0.27, -1.0: 0.21,
//! -0.5: 0.12 N·m; closing a few hundredths higher; p90 up to 0.68 N·m. With the fixed
//! contact_torque_nm 0.6 the closes crept at the contact speed and timed out (8.5 s at -4.155
//! rad, and a banana grasp at -4.065 rad). The rig scales that shape so free motion needs
//! 0.55-0.7 N·m near open, with tick-to-tick noise and a run-to-run offset.
include!("part_1.rs");
include!("part_2.rs");
include!("routed_calibration.rs");
