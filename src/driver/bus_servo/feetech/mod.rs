//! Feetech STS/SMS servo protocol and driver helpers.

pub(crate) mod codec;
mod commissioning;
mod correlator;
pub(super) mod line;
mod line_rx;
mod line_shapes;
mod line_types;
pub(super) mod rt;
mod rt_dispatch;
mod torque_sequence;
pub(crate) mod table;
