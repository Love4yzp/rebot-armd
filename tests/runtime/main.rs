// Keep each former target's helper modules and their libtest cases in scope.
#![allow(clippy::duplicate_mod)]

mod damiao_writer_expired;
mod damiao_writer_trace;
mod executor_subrelease_budget;
mod executor_tx_coalesce;
mod fail_executor_startup;
mod obs_rate;
mod observation_snapshot;
mod rt_broker;
mod rt_estop_tx;
mod rt_prepared;
mod rt_release_budget;
mod rt_torque_transition;
mod rt_tx_budget;
mod rt_tx_realhw;
mod tick_load;
