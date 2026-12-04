//! Feetech STS/SMS servo protocol and driver helpers.

mod authority;
pub(crate) mod codec;
mod commissioning;
mod correlator;
mod disable_key;
pub(super) mod line;
mod line_rx;
mod line_shapes;
pub(super) mod line_types;
mod qualification;
pub(super) mod rt;
mod rt_dispatch;
pub(super) mod temperature;
#[allow(dead_code)] // A2a stays dormant until A2b wires authority and trajectory.
mod schedule;
pub(crate) mod shutdown_diag;
mod torque_sequence;
pub(crate) mod table;
