//! Public `RtExecutorHandle` facade for off-RT callers.

use super::*;

/// Cloneable handle to the running synchronous RT executor.
#[derive(Clone)]
pub struct RtExecutorHandle {
    pub(super) shared: Arc<RtExecutorShared>,
}

impl RtExecutorHandle {

    pub fn boot(&self) -> BootId { self.shared.boot }

    /// Test-fixture-only raw broker accessor for isolated RT-alloc / broker-ring unit fixtures.
    /// Production code must never call this directly; use `submit_external_action`,
    /// `submit_internal_action`, or the typed `submit_*_async` methods instead.
    #[doc(hidden)]
    pub fn broker(&self) -> &Arc<Mutex<Broker<PlanSlot>>> { &self.shared.broker }

    /// Stages a heap `ZeroCheckPersistContext` off-RT for executor `gripper_zero_check(store_offset=true)`
    /// and returns its strictly monotonic non-zero handle (`Copy`, passed onto `armd-control`).
    pub fn stage_zero_check_context(
        &self,
        ctx: Box<crate::supervisor::ZeroCheckPersistContext>,
    ) -> Result<u64, ArmError> {
        self.shared
            .zero_check_contexts
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .stage(ctx)
            .map_err(|err| match err {
                ZeroCheckStageError::Closed => ArmError::Rejected {
                    status: 503,
                    code: "PERSIST_FAILED".into(),
                    message: "Gripper zero-check persistence worker is unavailable".into(),
                },
                ZeroCheckStageError::Full => ArmError::Rejected {
                    status: 503,
                    code: "MOTION_BUSY".into(),
                    message: "Gripper zero-check persistence staging table is full".into(),
                },
            })
    }

    /// Removes an uncommitted or discarded `ZeroCheckPersistContext` off-RT.
    pub fn remove_zero_check_context(&self, ctx_id: u64) {
        self.shared
            .zero_check_contexts
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .remove(ctx_id);
    }

    /// Number of currently staged off-RT `ZeroCheckPersistContext` entries (test/diagnostic check).
    pub fn zero_check_context_count(&self) -> usize {
        self.shared
            .zero_check_contexts
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .len()
    }

    /// Atomically verifies connection liveness, reserves bounded per-connection + global reply
    /// capacity, submits an external action (`BeginMacro` or `InstallPrepared`), and binds its
    /// terminal destination + RAII [`AckCommitGuard`] before releasing the broker lock.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_external_action<'a>(
        &self,
        client: ClientId,
        seq: u64,
        auth: super::broker::Authority,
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
        self.shared.broker_dispatcher.submit_external_action(
            client,
            seq,
            auth,
            deadline,
            sub,
            policy,
            require_ack_commit,
            wire_tracker,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_external_action_with_zero_check_ctx<'a>(
        &self,
        client: ClientId,
        seq: u64,
        auth: super::broker::Authority,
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
        self.shared
            .broker_dispatcher
            .submit_external_action_with_zero_check_ctx(
                client,
                seq,
                auth,
                deadline,
                sub,
                policy,
                require_ack_commit,
                wire_tracker,
                zero_check_ctx_id,
            )
    }

    /// Atomically verifies connection liveness, reserves bounded per-connection + global reply
    /// capacity, submits an external family-M motion (`Install`, `InstallHome`, `InstallPark`),
    /// and binds its terminal destination + RAII [`AckCommitGuard`] before releasing the broker lock.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_external_motion<'a>(
        &self,
        client: ClientId,
        seq: u64,
        auth: super::broker::Authority,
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
        self.shared.broker_dispatcher.submit_external_motion(
            client,
            seq,
            auth,
            deadline,
            sub,
            policy,
            require_ack_commit,
            wire_tracker,
        )
    }

    /// Submits an internal non-action macro RPC (`InstallChild` or `FinishMacro`) and atomically
    /// registers its private ACK waiter in the separate `internal_waiters` table under the
    /// unified dispatcher lock order. Rejects `starts_action()` commands (`BeginMacro`,
    /// `InstallPrepared`) fail-closed.
    pub fn submit_internal_action<'a>(
        &self,
        client: ClientId,
        seq: u64,
        auth: super::broker::Authority,
        deadline: Instant,
        sub: super::requests::actions::ActionSubmit<'a, PlanSlot>,
    ) -> Result<
        (
            super::broker::RequestId,
            tokio::sync::oneshot::Receiver<super::broker::Reply>,
        ),
        super::broker::AdmitError,
    > {
        self.shared
            .broker_dispatcher
            .submit_internal_action(client, seq, auth, deadline, sub)
    }

    /// Removes a previously registered internal waiter (e.g. on timeout/cancellation).
    pub fn cancel_internal_waiter(&self, req_id: super::broker::RequestId) {
        self.shared.broker_dispatcher.cancel_internal_waiter(req_id);
    }

    /// Registers a per-connection reply sink for an already-open connection slot.
    pub fn register_connection_reply_sink(
        &self,
        client: ClientId,
        sink: Arc<ConnectionReplySink>,
        per_conn_cap: Option<usize>,
    ) -> Result<ConnectionSlotToken, super::broker::AdmitError> {
        self.shared
            .broker_dispatcher
            .register_connection_reply_sink(client, sink, per_conn_cap)
    }

    /// Seeds per-connection reply sinks for connections that were already live prior to executor
    /// handover (called under `OWNER_TRANSFERRING` before publishing `OWNER_EXECUTOR`).
    pub(crate) fn seed_connection_reply_sinks(
        &self,
        sinks: impl IntoIterator<Item = (u64, Arc<ConnectionReplySink>)>,
    ) {
        self.shared
            .broker_dispatcher
            .seed_connection_reply_sinks(sinks);
    }

    /// Opens a live connection slot on RT and atomically binds its per-connection reply sink in
    /// the router (rolling back both router slot and RT registration on rejection or cancellation).
    pub async fn open_connection_with_reply_sink_async(
        &self,
        conn_id: u64,
        sink: Arc<ConnectionReplySink>,
    ) -> Result<Result<(), &'static str>, super::requests::lease::ConnLifecycleError> {
        self.shared
            .broker_dispatcher
            .open_connection_with_reply_sink(conn_id, sink)
            .await
    }

    /// Returns `true` when `client` currently has an open per-connection reply slot registered.
    pub fn has_connection_reply_sink(&self, client: ClientId) -> bool {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .has_connection_slot(client)
    }

    /// Configures the per-connection bounded reply capacity (for saturation testing).
    pub fn set_per_connection_reply_cap(&self, cap: usize) {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .set_per_connection_cap(cap);
    }

    /// Snapshot of reply router reservations, routes, and invariant counters.
    pub fn reply_router_stats(&self) -> ReplyRouterStats {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .stats()
    }

    /// Attaches a fallback global [`ExternalReplySink`] for non-WS callers/tests.
    /// WS sockets always bind via per-connection slots (`ConnectionOnly`) and never fall back
    /// to this global sink.
    pub fn attach_external_reply_sink(&self, sink: Arc<dyn ExternalReplySink>) {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .attach_global_sink(sink);
        self.pump_broker_replies();
    }

    /// Detaches the fallback global external reply sink and retires old-generation credits.
    pub fn detach_external_reply_sink(&self) {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .detach_global_sink();
    }

    /// Returns `true` when a fallback global external reply sink is currently attached.
    pub fn has_external_reply_sink(&self) -> bool {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .has_global_sink()
    }

    /// Pumps ready replies from the broker through the single serial off-RT drain gate into
    /// matching managed waiters, internal ACK waiters, per-connection slots, or the attached
    /// global sink, and reclaims retired plan slots.
    pub fn pump_broker_replies(&self) -> usize {
        self.shared.broker_dispatcher.pump_replies(true)
    }

    /// Drains ONLY unrouted raw-broker replies (never steals replies bound to a per-connection
    /// slot or attached global sink) under the single serial off-RT drain gate.
    pub fn poll_external_replies<F>(&self, deliver: F) -> usize
    where
        F: FnMut(ClientId, super::broker::Reply) -> super::broker::DeliveryDecision,
    {
        self.shared
            .broker_dispatcher
            .poll_unrouted_external(deliver)
    }

    /// Number of buffered external replies currently waiting in the router queues.
    pub fn pending_external_replies(&self) -> usize {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .pending_external_count()
    }

    /// Reserves 1 bounded P-F1 terminal credit for a routed session and returns a dispatcher-side
    /// RAII [`super::reply_router::SessionTerminalReservationGuard`].
    pub fn reserve_session_terminal(
        &self,
        client: ClientId,
        action_id: super::broker::ActionId,
        policy: ExternalDestinationPolicy,
    ) -> Result<super::reply_router::SessionTerminalReservationGuard, ExternalSubmitError> {
        if self.shared.exited.load(Ordering::Acquire) {
            return Err(ExternalSubmitError::Stopped);
        }
        let ticket = self
            .shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .reserve_session_terminal_direct(client, action_id, policy)?;
        Ok(super::reply_router::SessionTerminalReservationGuard::new(
            Arc::clone(&self.shared.reply_router),
            ticket,
        ))
    }

    /// Reserves 1 bounded P-F1 terminal credit for a direct/no-wire-ACK session.
    pub fn reserve_session_terminal_direct(
        &self,
        client: ClientId,
        action_id: super::broker::ActionId,
        policy: ExternalDestinationPolicy,
    ) -> Result<super::reply_router::SessionTerminalTicket, ExternalSubmitError> {
        if self.shared.exited.load(Ordering::Acquire) {
            return Err(ExternalSubmitError::Stopped);
        }
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .reserve_session_terminal_direct(client, action_id, policy)
    }

    /// Releases an unused P-F1 session terminal reservation on admission rollback.
    pub fn release_session_terminal(
        &self,
        ticket: &super::reply_router::SessionTerminalTicket,
    ) -> bool {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .release_session_terminal(ticket)
    }

    /// Emits a session terminal through P-F1 router (at-most-once; duplicates suppressed).
    pub fn emit_session_terminal(
        &self,
        ticket: &super::reply_router::SessionTerminalTicket,
        outcome: super::broker::Outcome,
        children: u32,
    ) -> super::reply_router::SessionTerminalEmit {
        let res = self
            .shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .emit_session_terminal(ticket, outcome, children);
        if res == super::reply_router::SessionTerminalEmit::Enqueued {
            self.pump_broker_replies();
        }
        res
    }

    /// Current total reserved credits held in the P-F1 router (tests / diagnostics).
    pub fn router_global_reserved(&self) -> usize {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .global_reserved()
    }

    /// Current reserved credits held for `client`'s live connection slot (tests / diagnostics).
    pub fn router_connection_reserved(&self, client: ClientId) -> Option<usize> {
        self.shared
            .reply_router
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .connection_reserved(client)
    }

    pub fn disconnect_client(&self, client: ClientId) {
        self.shared
            .broker_dispatcher
            .disconnect_client_only(client);
    }
    pub fn target_writer(&self) -> &TargetWriterHandle { &self.shared.target_writer }

    /// Dispatches `TargetPort::close_servo(lease_generation)` off-thread (idempotent; fences late
    /// submissions from `lease_generation` and frees its stream slot in `TargetWriter`).
    pub fn close_servo(&self, lease_generation: u64) {
        self.shared.servo_dispatcher.close_servo(lease_generation);
    }

    /// Non-blocking `try_lock` variant of [`Self::close_servo`] for disconnect teardown.
    pub fn try_close_servo(&self, lease_generation: u64) -> bool {
        self.shared.servo_dispatcher.try_close_servo(lease_generation)
    }

    /// True when `lease_generation` (non-zero) has been closed via `close_servo`.
    pub fn is_servo_closed(&self, lease_generation: u64) -> bool {
        self.shared.servo_dispatcher.is_servo_closed(lease_generation)
    }

    /// Highest closed servo lease generation on this executor's `TargetPort`.
    pub fn closed_servo_generation(&self) -> u64 {
        self.shared.servo_dispatcher.closed_servo_generation()
    }

    /// Total servo target frames coalesced before RT consumption.
    pub fn servo_coalesced(&self) -> u64 {
        self.shared.servo_dispatcher.coalesced()
    }

    /// Total servo target frames accepted into the triple-buffer mailbox by `TargetPort::submit_servo`.
    pub fn servo_submitted_count(&self) -> u64 {
        self.shared.servo_dispatcher.submitted_count()
    }

    /// Total RT owner-side lease/stream refusals observed for `servo_stream(lease_generation)`.
    pub fn servo_lease_refused_count(&self, lease_generation: u64) -> u64 {
        self.shared.servo_dispatcher.lease_refused_count(lease_generation)
    }

    /// Unregisters streaming outcome delivery state for a closing WS connection.
    pub fn unregister_servo_connection(&self, conn_id: u64) {
        self.shared.servo_dispatcher.unregister_connection(conn_id);
    }

    /// Non-blocking `try_lock` variant of [`Self::unregister_servo_connection`] for disconnect teardown.
    pub fn try_unregister_servo_connection(&self, conn_id: u64) -> bool {
        self.shared.servo_dispatcher.try_unregister_connection(conn_id)
    }

    /// Routes one WS streaming servo frame (`servo`, `cartesian_joint_stream`, or implicit
    /// `positions`) through [`TargetPort::submit_servo`] off-thread.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn submit_servo_stream(
        &self,
        conn_id: u64,
        conn_name: &str,
        reply_sink: &ServoStreamReplySink,
        stream: &mut crate::supervisor::targets::ServoStream,
        msg: &crate::supervisor::targets::ServoMessage<'_>,
    ) -> Result<Option<serde_json::Value>, ()> {
        self.shared.servo_dispatcher.submit_servo_stream(
            &self.shared.hub,
            conn_id,
            conn_name,
            reply_sink,
            stream,
            msg,
        )
    }

    /// Routes one WS `/api/v1/motion/servo` command through [`TargetPort::submit_servo`] and
    /// returns a drop-safe waiter correlated to the submitted frame's `(stream, seq)`.
    pub(crate) fn submit_servo_command(
        &self,
        stream: &mut crate::supervisor::targets::ServoStream,
        msg: &crate::supervisor::targets::ServoMessage<'_>,
    ) -> Result<ServoCommandWaiter, ServoCommandSubmitError> {
        self.shared
            .servo_dispatcher
            .submit_servo_command(&self.shared.hub, stream, msg)
    }

    /// Submits one live policy target frame synchronously through `TargetPort::submit_policy`
    /// (called off-thread under `HubCommitGuard`, never called in Shadow mode).
    #[cfg(feature = "policy-runtime")]
    pub fn submit_policy(
        &self,
        target: &crate::supervisor::targets::PolicyTarget<'_>,
    ) -> super::mailbox::Submitted {
        self.submit_policy_with_validity(target, super::mailbox::PolicyValidityBounds::default())
    }

    /// Submits one live policy target frame together with its atomic absolute validity bounds
    /// (`vision_window_expires_at`, `handshake_expires_at`) synchronously under `HubCommitGuard`.
    #[cfg(feature = "policy-runtime")]
    pub fn submit_policy_with_validity(
        &self,
        target: &crate::supervisor::targets::PolicyTarget<'_>,
        validity: super::mailbox::PolicyValidityBounds,
    ) -> super::mailbox::Submitted {
        self.shared
            .servo_dispatcher
            .submit_policy(&self.shared.hub, target, validity)
    }

    /// Runs `gate` synchronously inside the target-dispatcher lock (after draining outcomes and
    /// checking stream closure) so `commit_gate(now)` slot selection and triple-buffer publication
    /// execute atomically without intervening mutex waits.
    #[cfg(feature = "policy-runtime")]
    pub(crate) fn submit_policy_gated<R, F>(&self, action_id: u64, gate: F) -> R
    where
        F: FnOnce(
            bool,
            bool,
            &mut dyn FnMut(
                &crate::supervisor::targets::PolicyTarget<'_>,
                super::mailbox::PolicyValidityBounds,
            ) -> super::mailbox::Submitted,
        ) -> R,
    {
        self.shared
            .servo_dispatcher
            .submit_policy_gated(&self.shared.hub, action_id, gate)
    }

    /// Closes policy stream `action_id` off-thread (idempotent; frees stream slot in `TargetWriter`).
    #[cfg(feature = "policy-runtime")]
    pub fn close_policy(&self, action_id: u64) {
        self.shared.servo_dispatcher.close_policy(action_id);
    }

    /// True once `action_id` has been closed via `close_policy` or the RT close watermark.
    #[cfg(feature = "policy-runtime")]
    pub fn is_policy_closed(&self, action_id: u64) -> bool {
        self.shared.servo_dispatcher.is_policy_closed(action_id)
    }

    /// Highest closed policy action ID on this executor's `TargetPort`.
    #[cfg(feature = "policy-runtime")]
    pub fn closed_policy_action_id(&self) -> u64 {
        self.shared.servo_dispatcher.closed_policy_action_id()
    }

    /// Total policy target frames accepted into the triple-buffer mailbox (must stay 0 in Shadow mode).
    #[cfg(feature = "policy-runtime")]
    pub fn policy_submitted_count(&self) -> u64 {
        self.shared.servo_dispatcher.policy_submitted_count()
    }

    /// Total policy target submissions refused `Submitted::Busy` (previous target unconsumed).
    #[cfg(feature = "policy-runtime")]
    pub fn policy_busy_count(&self) -> u64 {
        self.shared.servo_dispatcher.policy_busy_count()
    }

    /// Lock-free monotonic RT policy-refusal generation counter (bumped immediately on Step 4
    /// whenever RT refuses a policy target frame, before Step 7 outcome delivery).
    #[cfg(feature = "policy-runtime")]
    pub fn policy_refusal_gen(&self) -> u64 {
        self.shared.servo_dispatcher.policy_refusal_gen()
    }

    /// Drains RT target outcomes belonging to policy run `action_id`.
    #[cfg(feature = "policy-runtime")]
    pub fn drain_policy_outcomes(&self, action_id: u64) -> Vec<super::mailbox::TargetOutcome> {
        self.shared
            .servo_dispatcher
            .drain_policy_outcomes(&self.shared.hub, action_id)
    }

    /// Submits one `Copy` policy lifecycle command (`ReserveLoad`, `BeginPolicy`, `EndPolicy`),
    /// invoking `on_admitted` strictly BEFORE ring publication on admitted descriptors.
    #[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
    pub async fn submit_policy_command_async(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        cmd: super::requests::policy::PolicyCommand,
        on_admitted: impl FnOnce(super::broker::RequestId),
    ) -> Result<super::broker::Reply, BrokerDispatchError> {
        let (ack_rx, _term_rx) = self.shared.broker_dispatcher.submit_policy_command(
            client,
            client_seq,
            authority,
            deadline,
            cmd,
            on_admitted,
        )?;
        match ack_rx.await {
            Ok(Ok(reply)) => Ok(reply),
            _ => Err(BrokerDispatchError::Stopped),
        }
    }

    pub fn stop_requests(&self) -> &StopRequests { &self.shared.stop_requests }
    pub fn stats(&self) -> &Arc<ExecutorStats> { &self.shared.stats }
    pub fn executor_thread_id(&self) -> ThreadId { self.shared.executor_thread_id }
    pub fn is_exited(&self) -> bool { self.shared.exited.load(Ordering::Acquire) }
    pub fn is_in_safe_hold(&self) -> bool {
        self.shared.lifecycle.owner_state() == LC_OWNER_SAFE_HOLD
            || self.shared.lifecycle.safe_hold.is_active()
    }
    pub fn baseline_identity(&self) -> &BaselineIdentity { &self.shared.baseline_identity }
    #[doc(hidden)]
    pub fn persist_worker_exited(&self) -> bool { self.shared.persist_worker_exited.load(Ordering::Acquire) }

    pub fn call_maintenance(&self, op: MaintenanceOp) -> Result<MaintenanceResult, OwnerError> {
        self.shared.maint_client.call_sync(op)
    }

    pub async fn call_maintenance_async(&self, op: MaintenanceOp) -> Result<MaintenanceResult, OwnerError> {
        self.shared.maint_client.call_async(op).await
    }

    pub(crate) fn urgent_stop_client(&self) -> Arc<UrgentStopClient> {
        Arc::clone(&self.shared.urgent_stop_client)
    }

    pub fn urgent_stop(&self, stop: UrgentStop) -> Result<UrgentStopOutcome, UrgentStopError> {
        self.shared.urgent_stop_client.submit_sync(stop)
    }

    pub async fn urgent_stop_async(&self, stop: UrgentStop) -> Result<UrgentStopOutcome, UrgentStopError> {
        self.shared.urgent_stop_client.submit_async(stop).await
    }

    pub fn enqueue_urgent_stop(
        &self,
        stop: UrgentStop,
    ) -> Result<tokio::sync::oneshot::Receiver<Result<UrgentStopOutcome, UrgentStopError>>, UrgentStopError> {
        self.shared.urgent_stop_client.enqueue_async(stop)
    }

    pub fn drain_urgent_stop_replies(&self) {
        self.shared.urgent_stop_client.drain_replies();
    }

    pub fn urgent_stop_in_flight(&self) -> usize {
        self.shared.urgent_stop_client.in_flight()
    }

    pub fn open_connection_sync(
        &self,
        conn_id: u64,
    ) -> Result<Result<(), &'static str>, super::requests::lease::ConnLifecycleError> {
        if self.shared.broker_dispatcher.drain_gate.is_owned_by_current_thread() {
            return Err(super::requests::lease::ConnLifecycleError::ReentrantCallback);
        }
        self.shared.conn_lifecycle_client.open_sync(conn_id)
    }

    pub async fn open_connection_async(
        &self,
        conn_id: u64,
    ) -> Result<Result<(), &'static str>, super::requests::lease::ConnLifecycleError> {
        self.shared.conn_lifecycle_client.open_async(conn_id).await
    }

    pub fn disconnect_connection_sync(
        &self,
        connection: super::requests::lease::ConnectionHandle,
    ) -> Result<super::requests::lease::LeaseOutcome, super::requests::lease::ConnLifecycleError>
    {
        self.shared
            .broker_dispatcher
            .disconnect_connection_sync(connection)
    }

    pub async fn disconnect_connection_async(
        &self,
        connection: super::requests::lease::ConnectionHandle,
    ) -> Result<super::requests::lease::LeaseOutcome, super::requests::lease::ConnLifecycleError>
    {
        self.shared
            .broker_dispatcher
            .disconnect_connection(connection)
            .await
    }

    /// Non-blocking fire-and-forget disconnect used strictly as a Drop safety net when an async
    /// WS handler task is aborted externally before reaching its normal async teardown.
    pub fn enqueue_disconnect_detached(
        &self,
        connection: super::requests::lease::ConnectionHandle,
    ) {
        self.shared
            .broker_dispatcher
            .enqueue_disconnect_detached(connection);
    }

    pub async fn submit_lease_async(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        req: super::requests::lease::LeaseRequest,
    ) -> Result<super::broker::Reply, BrokerDispatchError> {
        let rx = self.shared.broker_dispatcher.submit_one_shot(
            client,
            client_seq,
            authority,
            deadline,
            super::broker::Submit::Lease(req),
        )?;
        match rx.await {
            Ok(Ok(reply)) => Ok(reply),
            _ => Err(BrokerDispatchError::Stopped),
        }
    }

    pub async fn submit_immediate_async(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        op: super::broker::ImmediateOp,
    ) -> Result<super::broker::Reply, BrokerDispatchError> {
        let rx = self.shared.broker_dispatcher.submit_one_shot(
            client,
            client_seq,
            authority,
            deadline,
            super::broker::Submit::Immediate(op),
        )?;
        match rx.await {
            Ok(Ok(reply)) => Ok(reply),
            _ => Err(BrokerDispatchError::Stopped),
        }
    }

    /// Submits a `TransitionOp` (`TorqueOn` or `TorqueOff`) via `BrokerDispatcher::submit_action`
    /// and awaits BOTH its Step 3 `Ack`/`Refused` AND (when accepted) its post-confirmation
    /// `Reply::Terminal`. Never reports success on early `Ack` before hardware confirmation.
    pub async fn submit_transition_async(
        &self,
        client: super::broker::ClientId,
        client_seq: u64,
        authority: super::broker::Authority,
        deadline: Instant,
        op: super::broker::TransitionOp,
    ) -> Result<super::broker::Reply, BrokerDispatchError> {
        let (ack_rx, term_rx) = self.shared.broker_dispatcher.submit_action(
            client,
            client_seq,
            authority,
            deadline,
            super::broker::Submit::Transition(op),
        )?;
        let ack_reply = match ack_rx.await {
            Ok(Ok(reply)) => reply,
            _ => return Err(BrokerDispatchError::Stopped),
        };
        match ack_reply {
            super::broker::Reply::Ack { .. } => match term_rx.await {
                Ok(Ok(term_reply)) => Ok(term_reply),
                _ => Err(BrokerDispatchError::Stopped),
            },
            other => Ok(other),
        }
    }

    /// Routes WS `/api/v1/safety/clear_fault` through the single RT owner via
    /// [`MaintenanceOp::LeaseClearFault`] with live lock-free [`crate::auth::OperatorGrant`]
    /// governed by the WS dispatch table's [`super::requests::lease::OwnerAuthPolicy`].
    #[allow(clippy::too_many_arguments)]
    pub async fn lease_clear_fault_async(
        &self,
        connection: super::requests::lease::ConnectionHandle,
        lease_generation: u64,
        supplied_epoch: Option<u64>,
        request_id_valid: bool,
        body_error: Option<&'static str>,
        mit_recovery: bool,
        mit_recovery_started_at: Option<Instant>,
        auth_policy: super::requests::lease::OwnerAuthPolicy,
        operator: crate::auth::OperatorGrant,
    ) -> Result<super::requests::lease::LeaseClearFaultOutcome, OwnerError> {
        match self
            .call_maintenance_async(MaintenanceOp::LeaseClearFault {
                connection,
                lease_generation,
                supplied_epoch,
                request_id_valid,
                body_error,
                mit_recovery,
                mit_recovery_started_at,
                auth_policy,
                operator,
            })
            .await?
        {
            MaintenanceResult::LeaseFaultCleared(out) => Ok(out),
            _ => Err(OwnerError::Protocol),
        }
    }

    /// Evaluates live owner authority, pending E-stop, operator auth policy, and body/request_id
    /// precedence on the RT owner for malformed or policy-gated WS `/api/v1/torque` & `/api/v1/arm`
    /// commands (zero heap allocations on `armd-control`).
    #[allow(clippy::too_many_arguments)]
    pub async fn lease_torque_preflight_async(
        &self,
        connection: super::requests::lease::ConnectionHandle,
        lease_generation: u64,
        supplied_epoch: Option<u64>,
        request_id_valid: bool,
        body_error: Option<&'static str>,
        auth_policy: super::requests::lease::OwnerAuthPolicy,
        operator: crate::auth::OperatorGrant,
    ) -> Result<Result<u64, super::requests::lease::TorquePreflightError>, OwnerError> {
        match self
            .call_maintenance_async(MaintenanceOp::LeaseTorquePreflight {
                connection,
                lease_generation,
                supplied_epoch,
                request_id_valid,
                body_error,
                auth_policy,
                operator,
            })
            .await?
        {
            MaintenanceResult::LeaseTorquePreflight(res) => Ok(res),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub fn drain_broker_replies(&self) {
        self.shared.broker_dispatcher.drain_replies();
    }

    pub fn drain_conn_lifecycle_replies(&self) {
        self.shared.conn_lifecycle_client.drain_replies();
    }

    pub fn live_connection_slots(&self) -> usize {
        self.shared.conn_lifecycle_client.live_slot_count()
    }

    pub fn request_shutdown(&self) -> Result<bool, OwnerError> {
        let deadline = Instant::now()
            + crate::supervisor::PANIC_DISABLE_TIMEOUT
            + Duration::from_millis(100);
        match self.call_maintenance(MaintenanceOp::RequestShutdown { deadline })? {
            MaintenanceResult::ShutdownRequested(confirmed) => Ok(confirmed),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub async fn request_shutdown_async(&self) -> Result<bool, OwnerError> {
        let deadline = Instant::now()
            + crate::supervisor::PANIC_DISABLE_TIMEOUT
            + Duration::from_millis(100);
        match self
            .call_maintenance_async(MaintenanceOp::RequestShutdown { deadline })
            .await?
        {
            MaintenanceResult::ShutdownRequested(confirmed) => Ok(confirmed),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub fn shutdown_ready(&self) -> Result<bool, OwnerError> {
        match self.call_maintenance(MaintenanceOp::ShutdownReady)? {
            MaintenanceResult::ShutdownReady(v) => Ok(v),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub async fn shutdown_ready_async(&self) -> Result<bool, OwnerError> {
        match self.call_maintenance_async(MaintenanceOp::ShutdownReady).await? {
            MaintenanceResult::ShutdownReady(v) => Ok(v),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub fn planning_snapshot(&self) -> Result<PlanningSnapshot, OwnerError> {
        match self.call_maintenance(MaintenanceOp::PlanningSnapshot)? {
            MaintenanceResult::PlanningSnapshot(s) => Ok(s),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub fn observation(&self) -> Result<ArmObservation, OwnerError> {
        match self.call_maintenance(MaintenanceOp::Observation)? {
            MaintenanceResult::Observation(o) => Ok(*o),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub async fn observation_async(&self) -> Result<ArmObservation, OwnerError> {
        match self.call_maintenance_async(MaintenanceOp::Observation).await? {
            MaintenanceResult::Observation(o) => Ok(*o),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub fn clear_fault(&self) -> Result<Result<SafetyState, SafetyError>, OwnerError> {
        self.clear_fault_for_epoch(None)
    }

    pub fn clear_fault_for_epoch(
        &self,
        expected_epoch: Option<u64>,
    ) -> Result<Result<SafetyState, SafetyError>, OwnerError> {
        match self.call_maintenance(MaintenanceOp::ClearFault { expected_epoch })? {
            MaintenanceResult::FaultCleared(r) => Ok(r.map_err(SafetyError::from)),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub async fn clear_fault_async(&self) -> Result<Result<SafetyState, SafetyError>, OwnerError> {
        self.clear_fault_for_epoch_async(None).await
    }

    pub async fn clear_fault_for_epoch_async(
        &self,
        expected_epoch: Option<u64>,
    ) -> Result<Result<SafetyState, SafetyError>, OwnerError> {
        match self
            .call_maintenance_async(MaintenanceOp::ClearFault { expected_epoch })
            .await?
        {
            MaintenanceResult::FaultCleared(r) => Ok(r.map_err(SafetyError::from)),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub fn set_joint_zero_offsets(&self, offsets: Vec<f32>) -> Result<Result<(), String>, OwnerError> {
        match self.call_maintenance(MaintenanceOp::SetJointZeroOffsets { offsets })? {
            MaintenanceResult::JointZeroOffsetsSet(r) => Ok(r.map_err(String::from)),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub async fn set_joint_zero_offsets_async(&self, offsets: Vec<f32>) -> Result<Result<(), String>, OwnerError> {
        match self
            .call_maintenance_async(MaintenanceOp::SetJointZeroOffsets { offsets })
            .await?
        {
            MaintenanceResult::JointZeroOffsetsSet(r) => Ok(r.map_err(String::from)),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub fn set_motor_zero(&self, joint: usize) -> Result<Result<(), String>, OwnerError> {
        match self.call_maintenance(MaintenanceOp::SetMotorZero { joint })? {
            MaintenanceResult::MotorZeroSet(r) => Ok(r.map_err(String::from)),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub async fn set_motor_zero_async(&self, joint: usize) -> Result<Result<(), String>, OwnerError> {
        match self.call_maintenance_async(MaintenanceOp::SetMotorZero { joint }).await? {
            MaintenanceResult::MotorZeroSet(r) => Ok(r.map_err(String::from)),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub fn call_config(
        &self,
        req: super::requests::config::ConfigRequest,
    ) -> Result<super::requests::config::ConfigReply, OwnerError> {
        let ex = super::requests::config::ConfigExchange::new(req);
        match self.call_maintenance(MaintenanceOp::Config(ex))? {
            MaintenanceResult::Config(mut ex) => ex.reply.take().ok_or(OwnerError::Protocol),
            _ => Err(OwnerError::Protocol),
        }
    }

    pub async fn call_config_async(
        &self,
        req: super::requests::config::ConfigRequest,
    ) -> Result<super::requests::config::ConfigReply, OwnerError> {
        let ex = super::requests::config::ConfigExchange::new(req);
        match self.call_maintenance_async(MaintenanceOp::Config(ex)).await? {
            MaintenanceResult::Config(mut ex) => ex.reply.take().ok_or(OwnerError::Protocol),
            _ => Err(OwnerError::Protocol),
        }
    }

    /// Like [`Self::call_config_async`], but if the maintenance queue is full before enqueue,
    /// returns the untouched `ConfigRequest` (preserving linear `Reservation` tokens for retry).
    pub async fn call_config_try_async(
        &self,
        req: super::requests::config::ConfigRequest,
    ) -> Result<super::requests::config::ConfigReply, (super::requests::config::ConfigRequest, OwnerError)> {
        let ex = super::requests::config::ConfigExchange::new(req);
        match self.shared.maint_client.call_try_async(MaintenanceOp::Config(ex)).await {
            Ok(MaintenanceResult::Config(mut ex)) => ex
                .reply
                .take()
                .ok_or((
                    super::requests::config::ConfigRequest::SampleTableCapture,
                    OwnerError::Protocol,
                )),
            Ok(_) => Err((
                super::requests::config::ConfigRequest::SampleTableCapture,
                OwnerError::Protocol,
            )),
            Err((MaintenanceOp::Config(mut ex), err)) => Err((
                ex.req
                    .take()
                    .unwrap_or(super::requests::config::ConfigRequest::SampleTableCapture),
                err,
            )),
            Err((_, err)) => Err((
                super::requests::config::ConfigRequest::SampleTableCapture,
                err,
            )),
        }
    }
}
