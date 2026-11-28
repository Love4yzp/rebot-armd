//! Off-thread RT broker command dispatcher and zero-check context store.

use super::*;

/// Bounded off-RT staging table for executor `gripper_zero_check(store_offset=true)` persistence
/// contexts. `armd-control` only carries a `Copy` `u64` ID (strictly monotonic, never reused);
/// heap contexts live exclusively off-RT and are reclaimed on persist, discard, refusal, or exit.
pub(super) const ZERO_CHECK_CTX_CAPACITY: usize = 16;

pub(super) enum ZeroCheckStageError {
    Full,
    Closed,
}

pub(super) struct ZeroCheckContextStore {
    pub(super) next_id: u64,
    pub(super) closed: bool,
    pub(super) entries: HashMap<u64, Box<crate::supervisor::ZeroCheckPersistContext>>,
}

impl ZeroCheckContextStore {
    pub(super) fn new() -> Self {
        Self {
            next_id: 1,
            closed: false,
            entries: HashMap::with_capacity(ZERO_CHECK_CTX_CAPACITY),
        }
    }

    pub(super) fn stage(
        &mut self,
        ctx: Box<crate::supervisor::ZeroCheckPersistContext>,
    ) -> Result<u64, ZeroCheckStageError> {
        if self.closed {
            return Err(ZeroCheckStageError::Closed);
        }
        if self.entries.len() >= ZERO_CHECK_CTX_CAPACITY {
            return Err(ZeroCheckStageError::Full);
        }
        let id = self.next_id;
        self.next_id = self.next_id.wrapping_add(1).max(1);
        self.entries.insert(id, ctx);
        Ok(id)
    }

    pub(super) fn take(&mut self, id: u64) -> Option<Box<crate::supervisor::ZeroCheckPersistContext>> {
        if id == 0 {
            return None;
        }
        self.entries.remove(&id)
    }

    pub(super) fn remove(&mut self, id: u64) {
        if id != 0 {
            self.entries.remove(&id);
        }
    }

    pub(super) fn close_and_clear(&mut self) {
        self.closed = true;
        self.entries.clear();
    }

    pub(super) fn len(&self) -> usize {
        self.entries.len()
    }
}

/// Truncates an off-RT diagnostic string to at most `max_bytes` on a UTF-8 char boundary so
/// `armd-control` never allocates or reallocates when mirroring it into preallocated 256-byte
/// `ObservationSpares` (full untruncated diagnostics stay in `TerminalCaptureChannel`).
pub(super) fn truncate_rt_diagnostic(mut s: String, max_bytes: usize) -> String {
    if s.len() > max_bytes {
        let mut end = max_bytes;
        while end > 0 && !s.is_char_boundary(end) {
            end -= 1;
        }
        s.truncate(end);
    }
    s
}

/// Off-thread broker dispatcher coordinating `Broker<PlanSlot>` submissions, connection-liveness
/// linearization against [`ConnLifecycleClient`], and reply/terminal reclamation (even after
/// caller disconnect or cancellation). Never touched by `armd-control`.
///
/// Strict acyclic lock order:
/// `SerialDrainGate` (0) -> `BrokerDispatcher::state` (1) -> `ConnLifecycleClient::inner` (2) -> `broker` (3) -> `reply_router` (4).
/// `BrokerDispatcher::state` serializes every `submit_*` and `disconnect_*` mutation against
/// `ConnLifecycleClient`, preventing TOCTOU admission races with connection teardown.
pub(crate) struct BrokerDispatcher {
    pub(super) drain_gate: super::reply_router::SerialDrainGate,
    pub(super) broker: Arc<Mutex<Broker<PlanSlot>>>,
    pub(super) conn_lifecycle: Arc<super::requests::lease::ConnLifecycleClient>,
    pub(super) reply_router: Arc<Mutex<ActionReplyRouter>>,
    pub(super) hub: Arc<StateHub>,
    pub(super) terminal_capture_drain: Option<(
        Arc<crate::supervisor::terminal_capture::TerminalCaptureChannel>,
        Arc<crate::supervisor::TerminalBroadcaster>,
        Arc<crate::model::ArmObservation>,
    )>,
    pub(super) session_terminal_rx: Mutex<super::stream::StreamConsumer<super::session::SessionTerminalRecord>>,
    pub(super) zero_check_contexts: Arc<Mutex<ZeroCheckContextStore>>,
    pub(super) broker_discarded: AtomicBool,
    pub(super) state: Mutex<BrokerDispatcherState>,
}

pub(super) struct ManagedEntry {
    pub(super) client: super::broker::ClientId,
    pub(super) waiter: ManagedWaiter,
}

pub(super) enum ManagedWaiter {
    OneShot(Option<tokio::sync::oneshot::Sender<Result<super::broker::Reply, OwnerError>>>),
    Action {
        ack: Option<tokio::sync::oneshot::Sender<Result<super::broker::Reply, OwnerError>>>,
        terminal: Option<tokio::sync::oneshot::Sender<Result<super::broker::Reply, OwnerError>>>,
        acked: bool,
    },
}

pub(super) struct BrokerDispatcherState {
    pub(super) managed: HashMap<super::broker::RequestId, ManagedEntry>,
    /// Off-RT `persist_ctx_id` bindings for submitted external `GripperZeroCheck` requests.
    /// Transferred to RT/PR C on `Reply::Ack { action: Some(_) }` or reclaimed immediately on
    /// `Reply::Refused` (even if the submitting WS future was dropped after broker admission).
    pub(super) pending_zero_check_ctx: HashMap<super::broker::RequestId, u64>,
    /// True after a client with in-flight managed requests disconnects so `drain_replies`
    /// continues polling `broker` until every abandoned reservation/plan slot is reclaimed.
    pub(super) draining_disconnected: bool,
    pub(super) exited: Arc<AtomicBool>,
}

/// Submission error returned by [`BrokerDispatcher`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BrokerDispatchError {
    Admit(super::broker::AdmitError),
    Stopped,
}

impl BrokerDispatcher {
}
