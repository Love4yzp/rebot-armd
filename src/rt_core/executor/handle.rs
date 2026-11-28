//! Public `RtExecutorHandle` facade for off-RT callers.

use super::*;

/// Cloneable handle to the running synchronous RT executor.
#[derive(Clone)]
pub struct RtExecutorHandle {
    pub(super) shared: Arc<RtExecutorShared>,
}

impl RtExecutorHandle {
}
