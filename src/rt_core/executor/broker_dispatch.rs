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
                | super::broker::Submit::InstallManagedPark(_)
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

    pub(super) fn submit_park_continuation(
        &self,
        stamp: super::broker::Stamp,
        action: super::broker::ActionId,
        work: super::broker::ParkContinuationSubmission<'_, PlanSlot>,
    ) -> Result<(), super::broker::ParkContinuationSubmitError> {
        let state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if state.exited.load(Ordering::Acquire) || !self.conn_lifecycle.is_slot_open(stamp.client.0) {
            return Err(super::broker::ParkContinuationSubmitError::Mismatch);
        }
        let mut broker = self.broker.lock().unwrap_or_else(|e| e.into_inner());
        broker.reclaim_plans();
        broker.submit_park_continuation(stamp, action, work)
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

    /// Linearizes connection teardown off-thread: prevents any subsequent `BrokerDispatcher`
    /// submission for `connection.id()`, marks the broker client and reply router slot closed
    /// (retiring its managed/external waiters immediately while continuing broker reclamation),
    /// and pushes a guaranteed-non-full priority `LifecycleCmd::Disconnect` onto the lifecycle
    /// channel. Always runs broker + router cleanup even if lifecycle enqueue returns an error.
    pub(super) async fn disconnect_connection(
        &self,
        connection: super::requests::lease::ConnectionHandle,
    ) -> Result<super::requests::lease::LeaseOutcome, super::requests::lease::ConnLifecycleError>
    {
        let rx = {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            let (tx, rx) = tokio::sync::oneshot::channel();
            // Strict acyclic lock order: `state` (1) -> `conn_lifecycle` (2) -> `broker` (3) -> `reply_router` (4).
            let enq = self.conn_lifecycle.enqueue_disconnect_oneshot(connection, tx);
            Self::disconnect_broker_client_locked(
                &mut st,
                &self.broker,
                &self.reply_router,
                connection.id(),
            );
            enq?;
            rx
        };
        match rx.await {
            Ok(Ok(super::requests::lease::LifecycleReply::Disconnected { outcome, .. })) => {
                Ok(outcome)
            }
            Ok(Err(e)) => Err(e),
            _ => Err(super::requests::lease::ConnLifecycleError::Stopped),
        }
    }

    pub(super) fn disconnect_connection_sync(
        &self,
        connection: super::requests::lease::ConnectionHandle,
    ) -> Result<super::requests::lease::LeaseOutcome, super::requests::lease::ConnLifecycleError>
    {
        if self.drain_gate.is_owned_by_current_thread() {
            // Calling a synchronous lifecycle wait from inside a sink callback on the drain
            // thread would deadlock waiting for itself to drain the lifecycle reply. Enqueue
            // the disconnect detached + retire router/broker state immediately and fail fast.
            self.enqueue_disconnect_detached(connection);
            return Err(super::requests::lease::ConnLifecycleError::ReentrantCallback);
        }
        let rx = {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            let (tx, rx) = mpsc::sync_channel(1);
            let enq = self.conn_lifecycle.enqueue_disconnect_sync(connection, tx);
            Self::disconnect_broker_client_locked(
                &mut st,
                &self.broker,
                &self.reply_router,
                connection.id(),
            );
            enq?;
            rx
        };
        match rx.recv() {
            Ok(Ok(super::requests::lease::LifecycleReply::Disconnected { outcome, .. })) => {
                Ok(outcome)
            }
            Ok(Err(e)) => Err(e),
            _ => Err(super::requests::lease::ConnLifecycleError::Stopped),
        }
    }

    pub(super) fn enqueue_disconnect_detached(
        &self,
        connection: super::requests::lease::ConnectionHandle,
    ) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        self.conn_lifecycle.enqueue_disconnect_detached(connection);
        Self::disconnect_broker_client_locked(
            &mut st,
            &self.broker,
            &self.reply_router,
            connection.id(),
        );
    }

    pub(super) fn disconnect_client_only(&self, client: super::broker::ClientId) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(handle) = super::requests::lease::ConnectionHandle::from_ws_id(client.0) {
            self.conn_lifecycle.enqueue_disconnect_detached(handle);
        }
        Self::disconnect_broker_client_locked(&mut st, &self.broker, &self.reply_router, client.0);
    }

    pub(super) fn disconnect_broker_client_locked(
        st: &mut BrokerDispatcherState,
        broker: &Mutex<Broker<PlanSlot>>,
        reply_router: &Mutex<ActionReplyRouter>,
        conn_id: u64,
    ) {
        if conn_id == 0 {
            return;
        }
        let client = super::broker::ClientId(conn_id);
        let before = st.managed.len();
        st.managed.retain(|_, entry| entry.client != client);
        let mut guard = broker.lock().unwrap_or_else(|e| e.into_inner());
        guard.disconnect(client);
        reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .close_connection(client);
        if st.managed.len() < before || guard.outstanding() > 0 {
            st.draining_disconnected = true;
        }
    }

    pub(super) fn poll_all_locked(
        st: &mut BrokerDispatcherState,
        broker: &Mutex<Broker<PlanSlot>>,
        reply_router: &Mutex<ActionReplyRouter>,
        zero_check_contexts: &Mutex<ZeroCheckContextStore>,
        force_poll: bool,
    ) -> usize {
        use super::broker::DeliveryDecision;
        let mut guard = broker.lock().unwrap_or_else(|e| e.into_inner());
        let mut router = reply_router.lock().unwrap_or_else(|e| e.into_inner());
        let has_consumers = force_poll
            || !st.managed.is_empty()
            || !st.pending_zero_check_ctx.is_empty()
            || st.draining_disconnected
            || router.has_external_consumers();
        if !has_consumers {
            return 0;
        }
        let mut discard_ctx_ids: Vec<u64> = Vec::new();
        let n = guard.try_poll(|client, reply| {
            let req = reply.request();
            match reply {
                super::broker::Reply::Ack { action: Some(_), .. } => {
                    // Ownership transferred to RT session / PR C.
                    st.pending_zero_check_ctx.remove(&req);
                }
                super::broker::Reply::Refused { .. }
                | super::broker::Reply::Ack { action: None, .. } => {
                    if let Some(ctx_id) = st.pending_zero_check_ctx.remove(&req) {
                        discard_ctx_ids.push(ctx_id);
                    }
                }
                _ => {}
            }
            if let Some(entry) = st.managed.get_mut(&req) {
                let delivered = match &mut entry.waiter {
                    ManagedWaiter::OneShot(slot) => {
                        let ok = slot.take().is_some_and(|tx| tx.send(Ok(reply)).is_ok());
                        st.managed.remove(&req);
                        ok
                    }
                    ManagedWaiter::Action {
                        ack,
                        terminal,
                        acked,
                    } => match reply {
                        super::broker::Reply::Ack {
                            action: Some(_), ..
                        } => {
                            *acked = true;
                            ack.take().is_some_and(|tx| tx.send(Ok(reply)).is_ok())
                        }
                        super::broker::Reply::Ack { action: None, .. }
                        | super::broker::Reply::Refused { .. }
                        | super::broker::Reply::Lease { .. } => {
                            let ok = ack.take().is_some_and(|tx| tx.send(Ok(reply)).is_ok());
                            st.managed.remove(&req);
                            ok
                        }
                        super::broker::Reply::Terminal { .. } => {
                            let ok =
                                terminal.take().is_some_and(|tx| tx.send(Ok(reply)).is_ok());
                            st.managed.remove(&req);
                            ok
                        }
                    },
                };
                if delivered {
                    DeliveryDecision::Delivered
                } else {
                    DeliveryDecision::Abandoned
                }
            } else {
                router.route_broker_reply(client, reply)
            }
        });
        guard.reclaim_plans();
        drop(router);
        drop(guard);
        if !discard_ctx_ids.is_empty() {
            let mut zc = zero_check_contexts.lock().unwrap_or_else(|e| e.into_inner());
            for id in discard_ctx_ids {
                zc.remove(id);
            }
        }
        if st.managed.is_empty() && st.pending_zero_check_ctx.is_empty() {
            let guard2 = broker.lock().unwrap_or_else(|e| e.into_inner());
            if guard2.outstanding() == 0 {
                st.draining_disconnected = false;
            }
        }
        n
    }

    /// Executes one full serialized delivery pass (called ONLY while holding `self.drain_gate`).
    pub(super) fn deliver_ready_under_gate(&self, force_poll: bool) -> usize {
        use super::broker::DeliveryDecision;
        use super::reply_router::{InFlightDelivery, ReplyTarget};
        use crate::supervisor::MAX_LIVE_CONNECTIONS;

        // Unwind-safe reconciliation guard: if a user sink callback panics while an
        // `InFlightDelivery` is popped, Drop reconciles it as `Abandoned` so credits never leak.
        struct InFlightGuard<'a> {
            router: &'a Mutex<ActionReplyRouter>,
            item: Option<InFlightDelivery>,
        }
        impl Drop for InFlightGuard<'_> {
            fn drop(&mut self) {
                if let Some(item) = self.item.take() {
                    self.router
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .reconcile_in_flight(item, DeliveryDecision::Abandoned);
                }
            }
        }

        let mut total = 0usize;
        let mut backpressured_slots = [false; MAX_LIVE_CONNECTIONS];
        let mut global_backpressured = false;

        loop {
            let polled = {
                let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                Self::poll_all_locked(
                    &mut st,
                    &self.broker,
                    &self.reply_router,
                    &self.zero_check_contexts,
                    force_poll,
                )
            };
            let session_polled = {
                let mut srx = self.session_terminal_rx.lock().unwrap_or_else(|e| e.into_inner());
                let mut router = self.reply_router.lock().unwrap_or_else(|e| e.into_inner());
                srx.drain_up_to(super::session::SESSION_TERMINAL_RING_CAPACITY, |sample| {
                    let _ = router.route_session_terminal_record(sample.payload);
                })
            };
            total += polled + session_polled;

            let mut delivered_any = false;
            loop {
                let next = self
                    .reply_router
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .pop_next_delivery(&mut backpressured_slots, global_backpressured);
                let Some(item) = next else {
                    break;
                };
                let mut guard = InFlightGuard {
                    router: &self.reply_router,
                    item: Some(item),
                };
                let decision = {
                    let it = guard.item.as_ref().expect("set above");
                    if it
                        .closed
                        .as_ref()
                        .is_some_and(|c| c.load(Ordering::Acquire))
                    {
                        DeliveryDecision::Abandoned
                    } else {
                        it.sink.deliver(it.client, it.reply)
                    }
                };
                let item = guard.item.take().expect("set above");
                match (decision, item.target) {
                    (
                        DeliveryDecision::Backpressured,
                        ReplyTarget::Connection { slot_idx, .. },
                    ) => {
                        backpressured_slots[slot_idx] = true;
                    }
                    (DeliveryDecision::Backpressured, ReplyTarget::GlobalSink { .. }) => {
                        global_backpressured = true;
                    }
                    (DeliveryDecision::Delivered | DeliveryDecision::Abandoned, _) => {
                        delivered_any = true;
                    }
                }
                self.reply_router
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .reconcile_in_flight(item, decision);
            }

            if !delivered_any {
                break;
            }
        }
        total
    }

    pub(super) fn run_deferred_and_release_gate(&self) {
        while let Some((rt_joined, allow_callbacks)) =
            self.drain_gate.try_release_or_take_deferred()
        {
            self.finalize_stopped_under_gate(rt_joined, allow_callbacks);
        }
    }

    /// Unwind-safe RAII owner of `SerialDrainGate`: runs any deferred shutdown finalization on
    /// normal exit and guarantees gate release even if a sink callback panics/unwinds.
    pub(super) fn enter_drain_guard(&self) -> Option<SerialDrainGuard<'_>> {
        if matches!(
            self.drain_gate.enter(),
            super::reply_router::DrainEnter::Entered
        ) {
            Some(SerialDrainGuard {
                dispatcher: self,
                released: false,
            })
        } else {
            None
        }
    }

    pub(super) fn pump_replies(&self, force_poll: bool) -> usize {
        let Some(guard) = self.enter_drain_guard() else {
            return 0;
        };
        let n = self.deliver_ready_under_gate(force_poll);
        guard.finish();
        n
    }

    pub(super) fn drain_replies(&self) {
        let Some(guard) = self.enter_drain_guard() else {
            return;
        };
        let _ = self.deliver_ready_under_gate(false);
        let (exited, orphaned_zc_ctx): (bool, Vec<u64>) = {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            if st.exited.load(Ordering::Acquire) {
                let _ = Self::poll_all_locked(
                    &mut st,
                    &self.broker,
                    &self.reply_router,
                    &self.zero_check_contexts,
                    false,
                );
                Self::fail_remaining(&mut st.managed, OwnerError::Stopped);
                let orphaned = st.pending_zero_check_ctx.drain().map(|(_, id)| id).collect();
                st.draining_disconnected = false;
                (true, orphaned)
            } else {
                (false, Vec::new())
            }
        };
        if !orphaned_zc_ctx.is_empty() {
            let mut zc = self
                .zero_check_contexts
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            for id in orphaned_zc_ctx {
                zc.remove(id);
            }
        }
        if exited {
            let _ = self.deliver_ready_under_gate(false);
            self.reply_router
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .fail_pending_waiters_on_stop();
        }
        guard.finish();
    }

    /// Drains ONLY unrouted raw-broker replies (never steals replies bound to a per-connection
    /// slot or global sink) under the single serial drain gate.
    pub(super) fn poll_unrouted_external<F>(&self, mut deliver: F) -> usize
    where
        F: FnMut(ClientId, super::broker::Reply) -> super::broker::DeliveryDecision,
    {
        use super::broker::DeliveryDecision;
        struct UnroutedGuard<'a> {
            router: &'a Mutex<ActionReplyRouter>,
            item: Option<(ClientId, super::broker::Reply)>,
        }
        impl Drop for UnroutedGuard<'_> {
            fn drop(&mut self) {
                if let Some((client, reply)) = self.item.take() {
                    self.router
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .finish_unrouted_in_flight(client, reply, DeliveryDecision::Abandoned);
                }
            }
        }

        let Some(gate_guard) = self.enter_drain_guard() else {
            return 0;
        };
        let _ = self.deliver_ready_under_gate(true);
        let mut delivered = 0usize;
        loop {
            let next = self
                .reply_router
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .pop_unrouted();
            let Some((client, reply)) = next else {
                break;
            };
            let mut uguard = UnroutedGuard {
                router: &self.reply_router,
                item: Some((client, reply)),
            };
            let decision = deliver(client, reply);
            let (c, r) = uguard.item.take().expect("set above");
            self.reply_router
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .finish_unrouted_in_flight(c, r, decision);
            match decision {
                DeliveryDecision::Delivered | DeliveryDecision::Abandoned => {
                    delivered += 1;
                }
                DeliveryDecision::Backpressured => {
                    break;
                }
            }
        }
        if delivered > 0 {
            let _ = self.deliver_ready_under_gate(true);
        }
        gate_guard.finish();
        delivered
    }

    pub(super) fn wait_sequence_commit_until(&self, deadline: Instant) -> bool {
        match self.terminal_capture_drain.as_ref() {
            Some((ch, _, _)) => ch.wait_for_sequence_commit_idle_until(deadline),
            None => true,
        }
    }

    pub(super) fn finalize_stopped_under_gate(&self, rt_joined: bool, allow_callbacks: bool) {
        // 1. On normal shutdown (`allow_callbacks == true`), drain any in-flight records from the
        //    authoritative `TerminalCaptureChannel` against the final snapshot BEFORE the final
        //    broker delivery pass so WS owner reply sinks observe every captured terminal instead
        //    of returning `Backpressured` and having finalization discard the reply.
        //    On emergency shutdown (`allow_callbacks == false`), NEVER drain or invoke sink
        //    callbacks so a slow or stalled sink cannot defeat the emergency deadline.
        if allow_callbacks {
            if let Some((ch, terminals, template_obs)) = self.terminal_capture_drain.as_ref() {
                let final_snap = self.hub.latest();
                let _ = ch.drain_into(
                    terminals,
                    &self.hub,
                    final_snap.as_deref(),
                    &[],
                    template_obs,
                    false,
                );
            }
            let _ = self.deliver_ready_under_gate(true);
        }
        // 2. Finalize all remaining off-RT state and recover reservations (lock-only).
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        Self::fail_remaining(&mut st.managed, OwnerError::Stopped);
        st.draining_disconnected = false;
        let mut broker = self.broker.lock().unwrap_or_else(|e| e.into_inner());
        let mut router = self.reply_router.lock().unwrap_or_else(|e| e.into_inner());
        router.finalize_stopped(false);
        if rt_joined && !self.broker_discarded.swap(true, Ordering::AcqRel) {
            broker.discard_stopped_after_rt_exit();
        } else {
            broker.reclaim_plans();
        }
    }

    pub(super) fn finish_stopped_inner(&self, emergency_bound: Option<Duration>, rt_joined: bool) {
        // Step 1 (lock-only, NEVER waits on SerialDrainGate): wake all waiting callers immediately.
        let orphaned_zc_ctx: Vec<u64> = {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            Self::fail_remaining(&mut st.managed, OwnerError::Stopped);
            let orphaned = st.pending_zero_check_ctx.drain().map(|(_, id)| id).collect();
            st.draining_disconnected = false;
            self.reply_router
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .fail_pending_waiters_on_stop();
            orphaned
        };
        if !orphaned_zc_ctx.is_empty() {
            let mut zc = self
                .zero_check_contexts
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            for id in orphaned_zc_ctx {
                zc.remove(id);
            }
        }
        // Step 2: acquire SerialDrainGate (bounded for emergency teardown; deferred on same-thread
        // re-entry or emergency timeout so teardown never deadlocks or hangs behind a slow sink).
        match self
            .drain_gate
            .enter_for_shutdown(emergency_bound, rt_joined)
        {
            super::reply_router::DrainEnter::Entered => {
                let guard = SerialDrainGuard {
                    dispatcher: self,
                    released: false,
                };
                self.finalize_stopped_under_gate(rt_joined, emergency_bound.is_none());
                guard.finish();
            }
            super::reply_router::DrainEnter::SameThreadReentrant => {
                // Deferred finalization is recorded atomically under `drain_gate` and will run
                // before the outer active drain releases the gate.
            }
            super::reply_router::DrainEnter::TimedOut => {
                // Emergency bound elapsed while another thread is blocked inside a sink callback:
                // clear all non-in-flight state without invoking callbacks; deferred finalization
                // runs when that callback eventually unwinds.
                let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
                Self::fail_remaining(&mut st.managed, OwnerError::Stopped);
                st.draining_disconnected = false;
                self.reply_router
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .finalize_stopped(true);
            }
        }
    }

    pub(super) fn fail_remaining(
        managed: &mut HashMap<super::broker::RequestId, ManagedEntry>,
        err: OwnerError,
    ) {
        for (_, entry) in managed.drain() {
            match entry.waiter {
                ManagedWaiter::OneShot(Some(tx)) => {
                    let _ = tx.send(Err(err.clone()));
                }
                ManagedWaiter::OneShot(None) => {}
                ManagedWaiter::Action { ack, terminal, .. } => {
                    if let Some(tx) = ack {
                        let _ = tx.send(Err(err.clone()));
                    }
                    if let Some(tx) = terminal {
                        let _ = tx.send(Err(err.clone()));
                    }
                }
            }
        }
    }
}
