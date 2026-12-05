// Keep each former target's helper modules and their libtest cases in scope.
#![allow(clippy::duplicate_mod)]

mod anti_fall_safety;
mod damiao_constructor_scan;
mod damiao_mode_switch;
mod damiao_range_check;
mod damiao_ranges;
mod damiao_rx_boundary;
mod damiao_set_zero;
mod damiao_smoothness;
mod driver_capabilities;
mod driver_ext_matrix;
mod mit_driver;
mod mit_driver_deadlines;
mod mit_gripper_posforce;
mod mit_plant;
mod mit_tracking;
mod motor_error_carryover;
mod motor_modes;
mod motor_zero;
mod rs_profile;
mod rsfs_kits;
mod s4_damiao_forwarding;
mod stage1a_so_arm101;
mod stage2_feetech;
mod stage3_so_arm101;

mod rt_contract_conformance;

#[cfg(all(feature = "testing", not(target_arch = "wasm32")))]
mod sim_rt_contract;
