// Keep each former target's helper modules and their libtest cases in scope.
#![allow(clippy::duplicate_mod)]

mod api_and_mock;
mod bench_only_mode;
mod capabilities;
mod commissioning_scan;
mod diagnostics;
mod exec_perception_routes;
mod kinematics_model;
mod lease_preemption;
mod owner_auto;
mod protocol_vectors;
mod rsfs_safety_r2;
mod sf_launcher_argv;
mod tool_info_cli;
mod upgrade_compat;
mod ws_boot;
