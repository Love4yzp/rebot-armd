//! J7 gripper in Damiao position-force mode (CTRL_MODE 4) with a motor current ceiling:
//! frame bytes, the enable handshake (RAM mode write with torque off, register reply, readback),
//! refusal and fallback paths, recovery holds, J1-J6 frames unchanged, and a plant whose actuator
//! current saturates against a jaw stop. Fake CAN bus with a virtual clock.

include!("mit_gripper_posforce_part_1.rs");
include!("mit_gripper_posforce_part_2.rs");
include!("mit_gripper_posforce_part_3.rs");
include!("mit_gripper_posforce_part_4.rs");
include!("mit_gripper_posforce_part_5.rs");

#[path = "damiao_rt_j7_trace.rs"]
mod damiao_rt_j7_trace;
