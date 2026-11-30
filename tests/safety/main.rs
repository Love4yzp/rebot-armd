// Keep each former target's helper modules and their libtest cases in scope.
#![allow(clippy::duplicate_mod)]

mod collision_guard;
mod enable_freshen;
mod estop_clear_park;
mod fault_codes;
mod j7_handoff;
mod msr_refusal_recovery;
mod park_gripper;
mod power_budget;
mod power_overload_pr1;
mod power_overload_pr2;
mod power_overload_pr3;
mod power_overload_pr4;
mod rest_disable_multitick;
mod s4_legacy_clear_fault_ages;
mod safety_and_trajectory;
mod safety_describe;
mod supervisor_safety_contract;
mod timeout_continuity;
mod tool_safety_and_admission;
mod torque_guard;
mod torque_shadow;
mod w1safe_enable_refusal;
mod w1safe_rest_envelope;
mod w1safe_startup_restore;
mod watchdog_park;
mod workspace;
mod workspace_certificate;
mod workspace_return;
mod workspace_rt_fix_r1;
