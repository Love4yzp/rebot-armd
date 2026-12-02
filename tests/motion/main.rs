// Keep each former target's helper modules and their libtest cases in scope.
#![allow(clippy::duplicate_mod)]

mod actions;
mod gripper_action;
mod gripper_calib;
mod gripper_force;
mod macro_children;
mod move_path_joint;
mod move_relative_jog;
mod place;
mod planned_speed_cap;
mod planning_limits;
mod servo_guard;
mod servo_smoothness;
mod servo_workspace_parity;
mod speed_cap;
mod yaw_outward;
