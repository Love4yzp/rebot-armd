//! Tap-to-grasp action (`/api/v1/action/grasp`) against a simulated camera.
//!
//! The simulated camera projects a box-shaped object at a fixed table position through the
//! current measured FK pose, its own camera mount and pinhole intrinsics. The controller
//! assumes different (rough) intrinsics and mount, as on the real arm.
include!("grasp_part_1.rs");
include!("grasp_part_2.rs");
include!("grasp_part_3.rs");
include!("grasp_part_camera_orientation.rs");

mod dm_tilt_fallback;
mod label_flip;
mod route_telemetry;
