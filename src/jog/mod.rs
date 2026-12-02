//! Cartesian jog of the cockpit's WASM path (design `wasm-jog-spec` §1, §2): the model
//! snapshot, its parity self-test and the alloc-free step. Pure: compiled for armd and for
//! `wasm32-unknown-unknown` (exports in `src/wasm_api/jog.rs`). No driver, supervisor or API code.

pub mod selftest;
pub mod snapshot;
pub mod step;

pub use selftest::{self_test, SelfTestFailure};
pub use snapshot::{served_period_s, JogModel, KinSnapshot, KIN_ABI};
pub use step::{JogInput, JogOutput, JogState};
