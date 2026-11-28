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

    pub(super) fn new(
        broker: Arc<Mutex<Broker<PlanSlot>>>,
        conn_lifecycle: Arc<super::requests::lease::ConnLifecycleClient>,
        reply_router: Arc<Mutex<ActionReplyRouter>>,
        hub: Arc<StateHub>,
        terminal_capture_drain: Option<(
            Arc<crate::supervisor::terminal_capture::TerminalCaptureChannel>,
            Arc<crate::supervisor::TerminalBroadcaster>,
            Arc<crate::model::ArmObservation>,
        )>,
        session_terminal_rx: super::stream::StreamConsumer<super::session::SessionTerminalRecord>,
        zero_check_contexts: Arc<Mutex<ZeroCheckContextStore>>,
        exited: Arc<AtomicBool>,
    ) -> Self {
        Self {
            drain_gate: super::reply_router::SerialDrainGate::new(),
            broker,
            conn_lifecycle,
            reply_router,
            hub,
            terminal_capture_drain,
            session_terminal_rx: Mutex::new(session_terminal_rx),
            zero_check_contexts,
            broker_discarded: AtomicBool::new(false),
            state: Mutex::new(BrokerDispatcherState {
                managed: HashMap::with_capacity(super::broker::REPLY_CAPACITY),
                pending_zero_check_ctx: HashMap::with_capacity(ZERO_CHECK_CTX_CAPACITY),
                draining_disconnected: false,
                exited,
            }),
        }
    }

    pub(super) fn submit_one_shot(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        what: super::broker::Submit<'_, PlanSlot>,
    ) -> Result<tokio::sync::oneshot::Receiver<Result<super::broker::Reply, OwnerError>>, BrokerDispatchError>
    {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.exited.load(Ordering::Acquire) {
            return Err(BrokerDispatchError::Stopped);
        }
        if client.0 == 0 || !self.conn_lifecycle.is_slot_open(client.0) {
            return Err(BrokerDispatchError::Admit(
                super::broker::AdmitError::Disconnected,
            ));
        }
        let req = self
            .broker
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .submit(client, client_seq, authority, deadline, what)
            .map_err(BrokerDispatchError::Admit)?;
        let (tx, rx) = tokio::sync::oneshot::channel();
        st.managed.insert(
            req,
            ManagedEntry {
                client,
                waiter: ManagedWaiter::OneShot(Some(tx)),
            },
        );
        Ok(rx)
    }

    pub(super) fn submit_action(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        what: super::broker::Submit<'_, PlanSlot>,
    ) -> Result<
        (
            tokio::sync::oneshot::Receiver<Result<super::broker::Reply, OwnerError>>,
            tokio::sync::oneshot::Receiver<Result<super::broker::Reply, OwnerError>>,
        ),
        BrokerDispatchError,
    > {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.exited.load(Ordering::Acquire) {
            return Err(BrokerDispatchError::Stopped);
        }
        if client.0 == 0 || !self.conn_lifecycle.is_slot_open(client.0) {
            return Err(BrokerDispatchError::Admit(
                super::broker::AdmitError::Disconnected,
            ));
        }
        let req = self
            .broker
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .submit(client, client_seq, authority, deadline, what)
            .map_err(BrokerDispatchError::Admit)?;
        let (ack_tx, ack_rx) = tokio::sync::oneshot::channel();
        let (term_tx, term_rx) = tokio::sync::oneshot::channel();
        st.managed.insert(
            req,
            ManagedEntry {
                client,
                waiter: ManagedWaiter::Action {
                    ack: Some(ack_tx),
                    terminal: Some(term_tx),
                    acked: false,
                },
            },
        );
        Ok((ack_rx, term_rx))
    }

    /// Atomically verifies connection liveness, resolves the bound destination, reserves bounded
    /// reply capacity, submits an external action (`BeginMacro` or `InstallPrepared`), and binds
    /// `RequestId -> ReplyTarget` with an RAII [`AckCommitGuard`].
    #[allow(clippy::too_many_arguments)]
    pub(super) fn submit_external_action<'a>(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        sub: super::requests::actions::ActionSubmit<'a, PlanSlot>,
        policy: ExternalDestinationPolicy,
        require_ack_commit: bool,
        wire_tracker: Option<Arc<WsWireAckTracker>>,
    ) -> Result<
        (
            super::broker::RequestId,
            tokio::sync::oneshot::Receiver<Result<super::broker::Reply, OwnerError>>,
            AckCommitGuard,
        ),
        ExternalSubmitError,
    > {
        self.submit_external_action_with_zero_check_ctx(
            client,
            client_seq,
            authority,
            deadline,
            sub,
            policy,
            require_ack_commit,
            wire_tracker,
            0,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn submit_external_action_with_zero_check_ctx<'a>(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        sub: super::requests::actions::ActionSubmit<'a, PlanSlot>,
        policy: ExternalDestinationPolicy,
        require_ack_commit: bool,
        wire_tracker: Option<Arc<WsWireAckTracker>>,
        zero_check_ctx_id: u64,
    ) -> Result<
        (
            super::broker::RequestId,
            tokio::sync::oneshot::Receiver<Result<super::broker::Reply, OwnerError>>,
            AckCommitGuard,
        ),
        ExternalSubmitError,
    > {
        if !sub.starts_action() {
            return Err(ExternalSubmitError::NotAnExternalAction);
        }
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.exited.load(Ordering::Acquire) {
            return Err(ExternalSubmitError::Stopped);
        }
        if (client.0 == 0 && policy == ExternalDestinationPolicy::ConnectionOnly)
            || (client.0 != 0 && !self.conn_lifecycle.is_slot_open(client.0))
        {
            return Err(ExternalSubmitError::Admit(
                super::broker::AdmitError::Disconnected,
            ));
        }
        let mut broker = self.broker.lock().unwrap_or_else(|e| e.into_inner());
        broker.reclaim_plans();
        let mut router = self.reply_router.lock().unwrap_or_else(|e| e.into_inner());
        let target = router.check_external_admission(client, policy)?;
        let req_id = broker
            .submit(
                client,
                client_seq,
                authority,
                deadline,
                super::broker::Submit::Action(sub),
            )
            .map_err(ExternalSubmitError::Admit)?;
        if zero_check_ctx_id != 0 {
            st.pending_zero_check_ctx.insert(req_id, zero_check_ctx_id);
        }
        let (ack_tx, ack_rx) = tokio::sync::oneshot::channel();
        router.commit_external_route(
            req_id,
            client,
            target,
            ack_tx,
            require_ack_commit,
            wire_tracker.clone(),
        );
        let guard = AckCommitGuard::new(
            Arc::clone(&self.reply_router),
            req_id,
            wire_tracker,
            require_ack_commit,
        );
        Ok((req_id, ack_rx, guard))
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn submit_external_motion<'a>(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        sub: super::broker::Submit<'a, PlanSlot>,
        policy: ExternalDestinationPolicy,
        require_ack_commit: bool,
        wire_tracker: Option<Arc<WsWireAckTracker>>,
    ) -> Result<
        (
            super::broker::RequestId,
            tokio::sync::oneshot::Receiver<Result<super::broker::Reply, OwnerError>>,
            AckCommitGuard,
        ),
        ExternalSubmitError,
    > {
        if !matches!(
            sub,
            super::broker::Submit::Install(_)
                | super::broker::Submit::InstallHome(_)
                | super::broker::Submit::InstallPark(_)
        ) {
            return Err(ExternalSubmitError::NotAnExternalAction);
        }
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.exited.load(Ordering::Acquire) {
            return Err(ExternalSubmitError::Stopped);
        }
        if (client.0 == 0 && policy == ExternalDestinationPolicy::ConnectionOnly)
            || (client.0 != 0 && !self.conn_lifecycle.is_slot_open(client.0))
        {
            return Err(ExternalSubmitError::Admit(
                super::broker::AdmitError::Disconnected,
            ));
        }
        let mut broker = self.broker.lock().unwrap_or_else(|e| e.into_inner());
        broker.reclaim_plans();
        let mut router = self.reply_router.lock().unwrap_or_else(|e| e.into_inner());
        let target = router.check_external_admission(client, policy)?;
        let req_id = broker
            .submit(client, client_seq, authority, deadline, sub)
            .map_err(ExternalSubmitError::Admit)?;
        let (ack_tx, ack_rx) = tokio::sync::oneshot::channel();
        router.commit_external_route(
            req_id,
            client,
            target,
            ack_tx,
            require_ack_commit,
            wire_tracker.clone(),
        );
        let guard = AckCommitGuard::new(
            Arc::clone(&self.reply_router),
            req_id,
            wire_tracker,
            require_ack_commit,
        );
        Ok((req_id, ack_rx, guard))
    }

    /// Submits an internal non-action macro RPC (`InstallChild` or `FinishMacro`) under the
    /// unified lock order and registers its private ACK waiter in `internal_waiters`.
    /// Rejects `starts_action()` commands (`BeginMacro`, `InstallPrepared`) fail-closed.
    pub(super) fn submit_internal_action<'a>(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        sub: super::requests::actions::ActionSubmit<'a, PlanSlot>,
    ) -> Result<
        (
            super::broker::RequestId,
            tokio::sync::oneshot::Receiver<super::broker::Reply>,
        ),
        super::broker::AdmitError,
    > {
        if sub.starts_action() {
            return Err(super::broker::AdmitError::RepliesFull);
        }
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.exited.load(Ordering::Acquire) {
            return Err(super::broker::AdmitError::Disconnected);
        }
        if client.0 != 0 && !self.conn_lifecycle.is_slot_open(client.0) {
            return Err(super::broker::AdmitError::Disconnected);
        }
        let mut broker = self.broker.lock().unwrap_or_else(|e| e.into_inner());
        broker.reclaim_plans();
        let req_id = broker.submit(
            client,
            client_seq,
            authority,
            deadline,
            super::broker::Submit::Action(sub),
        )?;
        let (tx, rx) = tokio::sync::oneshot::channel();
        self.reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .register_internal_waiter(req_id, client, tx);
        Ok((req_id, rx))
    }

    pub(super) fn cancel_internal_waiter(&self, req_id: super::broker::RequestId) {
        self.reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .cancel_internal_waiter(req_id);
    }

    pub(super) fn register_connection_reply_sink(
        &self,
        client: super::broker::ClientId,
        sink: Arc<ConnectionReplySink>,
        per_conn_cap: Option<usize>,
    ) -> Result<super::reply_router::ConnectionSlotToken, super::broker::AdmitError> {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.exited.load(Ordering::Acquire) {
            return Err(super::broker::AdmitError::Disconnected);
        }
        if client.0 == 0 || !self.conn_lifecycle.is_slot_open(client.0) {
            return Err(super::broker::AdmitError::Disconnected);
        }
        self.reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .register_connection(client, sink, per_conn_cap)
    }

    pub(super) fn seed_connection_reply_sinks(
        &self,
        sinks: impl IntoIterator<Item = (u64, Arc<ConnectionReplySink>)>,
    ) {
        let _st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let mut router = self.reply_router.lock().unwrap_or_else(|e| e.into_inner());
        for (conn_id, sink) in sinks {
            if conn_id != 0 && self.conn_lifecycle.is_slot_open(conn_id) {
                let _ = router.register_connection(ClientId(conn_id), sink, None);
            }
        }
    }

    pub(super) async fn open_connection_with_reply_sink(
        self: &Arc<Self>,
        conn_id: u64,
        sink: Arc<ConnectionReplySink>,
    ) -> Result<Result<(), &'static str>, super::requests::lease::ConnLifecycleError> {
        struct OpenRollbackGuard {
            dispatcher: Arc<BrokerDispatcher>,
            conn_id: u64,
            token: Option<super::reply_router::ConnectionSlotToken>,
            committed: bool,
        }
        impl Drop for OpenRollbackGuard {
            fn drop(&mut self) {
                if !self.committed {
                    if let Some(tok) = self.token.take() {
                        let _st = self
                            .dispatcher
                            .state
                            .lock()
                            .unwrap_or_else(|e| e.into_inner());
                        self.dispatcher
                            .reply_router
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .rollback_unopened_connection(tok);
                    }
                    if let Some(conn) =
                        super::requests::lease::ConnectionHandle::from_ws_id(self.conn_id)
                    {
                        self.dispatcher.enqueue_disconnect_detached(conn);
                    }
                }
            }
        }

        let (rx, token) = {
            let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            if st.exited.load(Ordering::Acquire) {
                return Err(super::requests::lease::ConnLifecycleError::Stopped);
            }
            let (tx, rx) = tokio::sync::oneshot::channel();
            // Lock order: state (1) -> conn_lifecycle (2) -> reply_router (4).
            self.conn_lifecycle.enqueue_open_oneshot(conn_id, tx)?;
            let tok = match self
                .reply_router
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .register_connection(ClientId(conn_id), sink, None)
            {
                Ok(t) => t,
                Err(_) => {
                    if let Some(conn) =
                        super::requests::lease::ConnectionHandle::from_ws_id(conn_id)
                    {
                        self.conn_lifecycle.enqueue_disconnect_detached(conn);
                    }
                    return Err(super::requests::lease::ConnLifecycleError::TooManyConnections);
                }
            };
            (rx, tok)
        };
        let mut rollback = OpenRollbackGuard {
            dispatcher: Arc::clone(self),
            conn_id,
            token: Some(token),
            committed: false,
        };
        let res = match rx.await {
            Ok(Ok(super::requests::lease::LifecycleReply::Opened { result, .. })) => Ok(result),
            Ok(Err(e)) => Err(e),
            _ => Err(super::requests::lease::ConnLifecycleError::Stopped),
        };
        if matches!(res, Ok(Ok(()))) {
            rollback.committed = true;
        }
        res
    }

    #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
    pub(super) fn submit_policy_command(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        cmd: super::requests::policy::PolicyCommand,
        on_admitted: impl FnOnce(super::broker::RequestId),
    ) -> Result<
        (
            tokio::sync::oneshot::Receiver<Result<super::broker::Reply, OwnerError>>,
            Option<tokio::sync::oneshot::Receiver<Result<super::broker::Reply, OwnerError>>>,
        ),
        BrokerDispatchError,
    > {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.exited.load(Ordering::Acquire) {
            return Err(BrokerDispatchError::Stopped);
        }
        if client.0 == 0 || !self.conn_lifecycle.is_slot_open(client.0) {
            return Err(BrokerDispatchError::Admit(
                super::broker::AdmitError::Disconnected,
            ));
        }
        let starts_action = cmd.starts_action();
        let req = self
            .broker
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .submit_with_pre_push(
                client,
                client_seq,
                authority,
                deadline,
                super::broker::Submit::Policy(cmd),
                on_admitted,
            )
            .map_err(BrokerDispatchError::Admit)?;
        let (ack_tx, ack_rx) = tokio::sync::oneshot::channel();
        if starts_action {
            let (term_tx, term_rx) = tokio::sync::oneshot::channel();
            st.managed.insert(
                req,
                ManagedEntry {
                    client,
                    waiter: ManagedWaiter::Action {
                        ack: Some(ack_tx),
                        terminal: Some(term_tx),
                        acked: false,
                    },
                },
            );
            Ok((ack_rx, Some(term_rx)))
        } else {
            st.managed.insert(
                req,
                ManagedEntry {
                    client,
                    waiter: ManagedWaiter::OneShot(Some(ack_tx)),
                },
            );
            Ok((ack_rx, None))
        }
    }
}
