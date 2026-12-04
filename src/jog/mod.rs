//! Cartesian jog of the cockpit's WASM path (design `wasm-jog-spec` §1, §2): the model
//! snapshot, its parity self-test and the alloc-free step. Pure: compiled for armd and for
//! `wasm32-unknown-unknown` (exports in `src/wasm_api/jog.rs`). No driver, supervisor or API code.

#[cfg(not(target_arch = "wasm32"))]
pub mod content_hash;
pub mod floor;
pub mod lag;
pub mod selftest;
pub mod snapshot;
pub mod step;

pub use lag::{JogLagPolicy, ResolvedJogLag};
pub use selftest::{self_test, LiveState, SelfTestFailure};
pub use snapshot::{
    served_period_s, JogCartConfig, JogLimitMode, JogModel, JogProfileConfig, JogViewConfig,
    KinSnapshot, KIN_ABI,
};
pub use step::{JogInput, JogOutput, JogState};

/// `ui.wasm_jog` of the observation schema.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct WasmJogCapability {
    pub available: bool,
    pub kin_abi: u32,
    pub build_id: String,
    /// Current `model_rev`; None before the first model.
    pub model_rev: Option<String>,
    /// Why the capability is unavailable (`no_artifact`, `no_model`, `not_rt_executor`,
    /// `self_test:<check>`).
    pub reason: Option<String>,
}
