//! Servo and policy latest-target mailbox dispatcher and writer handles.

use super::*;

/// Outcome of a correlated WS `/api/v1/motion/servo` command routed through [`TargetPort::submit_servo`].
pub(crate) enum ServoCommandOutcome {
    Applied {
        result: Result<(), super::mailbox::Refusal>,
        post: Option<Arc<Snapshot>>,
    },
    /// Overwritten in the triple buffer before consumption by a newer target frame.
    Coalesced,
    /// Displaced/closed generation was overwritten before consumption.
    Closed,
    /// Executor stopped before consuming the frame.
    Stopped,
}

/// Immediate refusal from [`RtExecutorHandle::submit_servo_command`].
pub(crate) enum ServoCommandSubmitError {
    Immediate(serde_json::Value),
    Unavailable,
}

/// Drop-safe waiter for one correlated `/api/v1/motion/servo` submission.
pub(crate) struct ServoCommandWaiter {
    pub(super) dispatcher: Arc<ServoTargetDispatcher>,
    pub(super) key: (super::mailbox::StreamId, u64),
    pub(super) rx: tokio::sync::oneshot::Receiver<ServoCommandOutcome>,
    pub(super) completed: bool,
}

impl ServoCommandWaiter {
    pub(crate) async fn wait(mut self) -> ServoCommandOutcome {
        let out = match (&mut self.rx).await {
            Ok(outcome) => outcome,
            Err(_) => ServoCommandOutcome::Stopped,
        };
        self.completed = true;
        out
    }
}

impl Drop for ServoCommandWaiter {
    fn drop(&mut self) {
        if !self.completed {
            self.dispatcher.cancel_command_waiter(self.key);
        }
    }
}

pub(super) type ServoStreamReplySink = Arc<dyn Fn(serde_json::Value) + Send + Sync>;

#[derive(Debug, Clone, Copy)]
pub(super) struct PendingServoSeq {
    pub(super) seq: u64,
    pub(super) jog_armed: u64,
    pub(super) jog_seq: u32,
}

pub(super) struct ServoStreamOwner {
    pub(super) conn_id: u64,
    pub(super) conn_name: String,
    pub(super) lease_generation: u64,
    pub(super) reply_sink: ServoStreamReplySink,
    pub(super) pending_seqs: VecDeque<PendingServoSeq>,
}

pub(super) const UNCLAIMED_TARGET_OUTCOMES_CAP: usize = 64;
pub(super) const STREAM_PENDING_SEQS_CAP: usize = 64;

pub(super) struct ServoTargetDispatcherInner {
    pub(super) port: crate::supervisor::targets::TargetPort,
    pub(super) last_inflight_key: Option<(super::mailbox::StreamId, u64)>,
    pub(super) command_waiters: std::collections::HashMap<
        (super::mailbox::StreamId, u64),
        tokio::sync::oneshot::Sender<ServoCommandOutcome>,
    >,
    pub(super) stream_owners: std::collections::HashMap<super::mailbox::StreamId, ServoStreamOwner>,
    pub(super) unclaimed_outcomes: VecDeque<super::mailbox::TargetOutcome>,
    #[cfg(feature = "policy-runtime")]
    pub(super) policy_outcomes: VecDeque<(u64, super::mailbox::TargetOutcome)>,
    #[cfg(feature = "policy-runtime")]
    pub(super) tracked_policy_streams: VecDeque<u64>,
    pub(super) submitted_count: u64,
    #[cfg(feature = "policy-runtime")]
    pub(super) policy_submitted_count: u64,
    #[cfg(feature = "policy-runtime")]
    pub(super) policy_busy_count: u64,
    pub(super) lease_refused_by_gen: std::collections::HashMap<u64, u64>,
    pub(super) closed: bool,
}

pub(super) type DrainedServoDeliveries = (
    Vec<(tokio::sync::oneshot::Sender<ServoCommandOutcome>, ServoCommandOutcome)>,
    Vec<(ServoStreamReplySink, String, u64, super::mailbox::Refusal, u64, u32)>,
);

impl ServoTargetDispatcherInner {
    pub(super) fn abort_pending_jog_locked(&self, hub: &StateHub) {
        let fence = hub.jog_fence();
        for owner in self.stream_owners.values() {
            for p in &owner.pending_seqs {
                if p.jog_armed != 0 {
                    let _ = fence.abort_for_lease(
                        owner.lease_generation,
                        p.jog_armed,
                        crate::rt_core::jog_fence::JogCauseCode::TargetClosed,
                    );
                }
            }
        }
    }

    pub(super) fn prune_closed_stream_owners_locked(&mut self) {
        let closed = self.port.closed_servo_generation();
        if closed == 0 {
            return;
        }
        let fence = self.port.writer().jog_fence().clone();
        for owner in self.stream_owners.values() {
            if owner.lease_generation != 0 && owner.lease_generation <= closed {
                for p in &owner.pending_seqs {
                    if p.jog_armed != 0 {
                        let _ = fence.abort_for_lease(
                            owner.lease_generation,
                            p.jog_armed,
                            crate::rt_core::jog_fence::JogCauseCode::TargetClosed,
                        );
                    }
                }
            }
        }
        self.stream_owners.retain(|_, owner| {
            !(owner.lease_generation != 0
                && owner.lease_generation <= closed
                && owner.pending_seqs.is_empty())
        });
    }

    pub(super) fn pop_outcomes_locked(
        &mut self,
        hub: &StateHub,
        resolved_cmds: &mut Vec<(tokio::sync::oneshot::Sender<ServoCommandOutcome>, ServoCommandOutcome)>,
        stream_refusals: &mut Vec<(ServoStreamReplySink, String, u64, super::mailbox::Refusal, u64, u32)>,
    ) {
        let mut popped = Vec::new();
        self.port.outcomes(|o| popped.push(o));
        let closed_gen = self.port.closed_servo_generation();
        for o in popped {
            #[cfg(feature = "policy-runtime")]
            if (o.stream.0 & crate::supervisor::targets::SERVO_STREAM_BIT) == 0
                && o.stream.0 != 0
                && self.tracked_policy_streams.contains(&o.stream.0)
            {
                if self.policy_outcomes.len() >= UNCLAIMED_TARGET_OUTCOMES_CAP {
                    self.policy_outcomes.pop_front();
                }
                self.policy_outcomes.push_back((o.stream.0, o));
                continue;
            }
            if (o.stream.0 & crate::supervisor::targets::SERVO_STREAM_BIT) != 0 {
                if let Err(ref r) = o.result {
                    if matches!(r.code, "LEASE_LOST" | "NO_LEASE" | "STREAM_NOT_AUTHORIZED") {
                        let gen = o.stream.0 & !crate::supervisor::targets::SERVO_STREAM_BIT;
                        *self.lease_refused_by_gen.entry(gen).or_insert(0) += 1;
                    }
                }
            }
            if let Some(tx) = self.command_waiters.remove(&(o.stream, o.seq)) {
                resolved_cmds.push((
                    tx,
                    ServoCommandOutcome::Applied {
                        result: o.result,
                        post: hub.latest(),
                    },
                ));
                continue;
            }
            let mut claimed_by_stream = false;
            let mut drop_closed_owner = false;
            if let Some(owner) = self.stream_owners.get_mut(&o.stream) {
                if owner.pending_seqs.iter().any(|p| p.seq == o.seq) {
                    claimed_by_stream = true;
                    let mut matched = PendingServoSeq { seq: o.seq, jog_armed: 0, jog_seq: 0 };
                    while let Some(front) = owner.pending_seqs.pop_front() {
                        if front.seq == o.seq {
                            matched = front;
                            break;
                        }
                    }
                    if let Err(refusal) = o.result {
                        stream_refusals.push((
                            Arc::clone(&owner.reply_sink),
                            owner.conn_name.clone(),
                            owner.lease_generation,
                            refusal,
                            matched.jog_armed,
                            matched.jog_seq,
                        ));
                    }
                    if owner.lease_generation != 0
                        && owner.lease_generation <= closed_gen
                        && owner.pending_seqs.is_empty()
                    {
                        drop_closed_owner = true;
                    }
                }
            }
            if drop_closed_owner {
                self.stream_owners.remove(&o.stream);
            }
            if !claimed_by_stream {
                if self.unclaimed_outcomes.len() >= UNCLAIMED_TARGET_OUTCOMES_CAP {
                    self.unclaimed_outcomes.pop_front();
                }
                self.unclaimed_outcomes.push_back(o);
            }
        }
    }

    pub(super) fn note_coalesced_locked(
        &mut self,
        prev_key: Option<(super::mailbox::StreamId, u64)>,
        resolved_cmds: &mut Vec<(tokio::sync::oneshot::Sender<ServoCommandOutcome>, ServoCommandOutcome)>,
    ) {
        let Some(old_key) = prev_key else {
            return;
        };
        if let Some(tx) = self.command_waiters.remove(&old_key) {
            let old_gen = old_key.0 .0 & !crate::supervisor::targets::SERVO_STREAM_BIT;
            let is_servo = (old_key.0 .0 & crate::supervisor::targets::SERVO_STREAM_BIT) != 0;
            let outcome = if is_servo && self.port.is_servo_closed(old_gen) {
                ServoCommandOutcome::Closed
            } else {
                ServoCommandOutcome::Coalesced
            };
            resolved_cmds.push((tx, outcome));
        }
        // Retire the overwritten streaming seq from its owner too so a closed stream whose
        // buffered frame was coalesced by a replacement generation cannot pin its owner forever.
        let closed_gen = self.port.closed_servo_generation();
        let mut drop_closed_owner = false;
        if let Some(owner) = self.stream_owners.get_mut(&old_key.0) {
            while let Some(front) = owner.pending_seqs.front() {
                if front.seq <= old_key.1 {
                    owner.pending_seqs.pop_front();
                } else {
                    break;
                }
            }
            if owner.lease_generation != 0
                && owner.lease_generation <= closed_gen
                && owner.pending_seqs.is_empty()
            {
                drop_closed_owner = true;
            }
        }
        if drop_closed_owner {
            self.stream_owners.remove(&old_key.0);
        }
    }
}

/// Off-thread coordinator owning [`TargetPort`], `close_servo` dispatch, streaming outcome
/// delivery, and `/api/v1/motion/servo` command reply correlation (never touched by `armd-control`).
pub(crate) struct ServoTargetDispatcher {
    pub(super) inner: super::rt_gate::RtGuardedMutex<ServoTargetDispatcherInner>,
    pub(super) exited: Arc<AtomicBool>,
    pub(super) atomic_fenced_lease_gen: Arc<AtomicU64>,
    #[cfg(feature = "policy-runtime")]
    pub(super) atomic_closed_policy_action_id: Arc<AtomicU64>,
    #[cfg(feature = "policy-runtime")]
    pub(super) policy_refusal_gen: Arc<AtomicU64>,
}

impl ServoTargetDispatcher {

    pub(super) fn new(
        writer: TargetWriter,
        arm: ArmId,
        boot: BootId,
        exited: Arc<AtomicBool>,
        atomic_fenced_lease_gen: Arc<AtomicU64>,
        #[cfg(feature = "policy-runtime")]
        atomic_closed_policy_action_id: Arc<AtomicU64>,
    ) -> Self {
        #[cfg(feature = "policy-runtime")]
        let policy_refusal_gen = writer.policy_refusal_gen_arc();
        Self {
            inner: super::rt_gate::RtGuardedMutex::new("ServoTargetDispatcher::inner", ServoTargetDispatcherInner {
                port: crate::supervisor::targets::TargetPort::new(writer, arm, boot),
                last_inflight_key: None,
                command_waiters: std::collections::HashMap::new(),
                stream_owners: std::collections::HashMap::new(),
                unclaimed_outcomes: VecDeque::with_capacity(UNCLAIMED_TARGET_OUTCOMES_CAP),
                #[cfg(feature = "policy-runtime")]
                policy_outcomes: VecDeque::with_capacity(UNCLAIMED_TARGET_OUTCOMES_CAP),
                #[cfg(feature = "policy-runtime")]
                tracked_policy_streams: VecDeque::with_capacity(64),
                submitted_count: 0,
                #[cfg(feature = "policy-runtime")]
                policy_submitted_count: 0,
                #[cfg(feature = "policy-runtime")]
                policy_busy_count: 0,
                lease_refused_by_gen: std::collections::HashMap::new(),
                closed: false,
            }),
            exited,
            atomic_fenced_lease_gen,
            #[cfg(feature = "policy-runtime")]
            atomic_closed_policy_action_id,
            #[cfg(feature = "policy-runtime")]
            policy_refusal_gen,
        }
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn policy_refusal_gen(&self) -> u64 {
        self.policy_refusal_gen.load(Ordering::Acquire)
    }

    pub(super) fn sync_authoritative_fence_locked(&self, g: &mut ServoTargetDispatcherInner) {
        let fenced_gen = self.atomic_fenced_lease_gen.load(Ordering::Acquire);
        if fenced_gen > g.port.closed_servo_generation() {
            g.port.close_servo(fenced_gen);
            g.prune_closed_stream_owners_locked();
        }
        #[cfg(feature = "policy-runtime")]
        {
            let closed_policy = self.atomic_closed_policy_action_id.load(Ordering::Acquire);
            if closed_policy > g.port.closed_policy_action_id() {
                g.port.close_policy(closed_policy);
            }
        }
    }

    pub(super) fn deliver_drained(hub: &StateHub, (resolved_cmds, stream_refusals): DrainedServoDeliveries) {
        for (tx, outcome) in resolved_cmds {
            let _ = tx.send(outcome);
        }
        if stream_refusals.is_empty() {
            return;
        }
        let snap = hub.latest();
        for (sink, conn_name, lease_gen, refusal, jog_armed, jog_seq) in stream_refusals {
            let ctx = crate::supervisor::targets::ReplyCtx {
                epoch_id: snap.as_ref().map_or(0, |s| s.obs.epoch_id),
                safety_state: snap
                    .as_ref()
                    .map_or_else(|| serde_json::json!("Idle"), |s| serde_json::json!(s.obs.safety_state)),
                lease_generation: lease_gen,
            };
            if let Some(mut reply) = crate::supervisor::targets::servo_outcome_reply(&refusal, &ctx) {
                if reply.get("type").and_then(serde_json::Value::as_str) == Some("lease_lost")
                    && lease_gen != 0
                    && reply.get("reason").is_none()
                {
                    if let Some(ref s) = snap {
                        reply["reason"] =
                            serde_json::json!(s.owner.lease_loss_reason(&conn_name, lease_gen));
                    }
                }
                if jog_armed != 0 {
                    reply["jog"] = serde_json::json!({ "armed": jog_armed, "seq": jog_seq });
                }
                (sink)(reply);
            }
        }
    }

    pub(crate) fn drain_outcomes(&self, hub: &StateHub) {
        let mut resolved_cmds = Vec::new();
        let mut stream_refusals = Vec::new();
        {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            self.sync_authoritative_fence_locked(&mut g);
            g.pop_outcomes_locked(hub, &mut resolved_cmds, &mut stream_refusals);
            if self.exited.load(Ordering::Acquire) {
                g.pop_outcomes_locked(hub, &mut resolved_cmds, &mut stream_refusals);
                g.abort_pending_jog_locked(hub);
                g.stream_owners.clear();
                for (_, tx) in g.command_waiters.drain() {
                    resolved_cmds.push((tx, ServoCommandOutcome::Stopped));
                }
            }
        }
        Self::deliver_drained(hub, (resolved_cmds, stream_refusals));
    }

    pub(crate) fn close_servo(&self, lease_generation: u64) {
        if lease_generation == 0 {
            return;
        }
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.port.close_servo(lease_generation);
        g.prune_closed_stream_owners_locked();
    }

    /// Non-blocking variant of [`Self::close_servo`] for disconnect teardown: attempts `try_lock`
    /// and returns `false` without blocking if the dispatcher mutex is contended (the caller's
    /// lock-free `atomic_fenced_lease_gen` update already fences the generation at every boundary
    /// and `armd-dispatch` drains the close asynchronously).
    pub(crate) fn try_close_servo(&self, lease_generation: u64) -> bool {
        if lease_generation == 0 {
            return true;
        }
        match self.inner.try_lock() {
            Ok(mut g) => {
                g.port.close_servo(lease_generation);
                g.prune_closed_stream_owners_locked();
                true
            }
            Err(std::sync::TryLockError::Poisoned(p)) => {
                let mut g = p.into_inner();
                g.port.close_servo(lease_generation);
                g.prune_closed_stream_owners_locked();
                true
            }
            Err(std::sync::TryLockError::WouldBlock) => false,
        }
    }

    pub(crate) fn sync_fenced_generation(&self, fenced_gen: u64) {
        if fenced_gen == 0 {
            return;
        }
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if fenced_gen > g.port.closed_servo_generation() {
            g.port.close_servo(fenced_gen);
            g.prune_closed_stream_owners_locked();
        }
    }

    pub(crate) fn is_servo_closed(&self, lease_generation: u64) -> bool {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        self.sync_authoritative_fence_locked(&mut g);
        g.port.is_servo_closed(lease_generation)
    }

    pub(crate) fn closed_servo_generation(&self) -> u64 {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        self.sync_authoritative_fence_locked(&mut g);
        g.port.closed_servo_generation()
    }

    pub(crate) fn coalesced(&self) -> u64 {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .port
            .coalesced()
    }

    pub(crate) fn submitted_count(&self) -> u64 {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .submitted_count
    }

    pub(crate) fn lease_refused_count(&self, lease_generation: u64) -> u64 {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .lease_refused_by_gen
            .get(&lease_generation)
            .copied()
            .unwrap_or(0)
    }

    pub(crate) fn unregister_connection(&self, conn_id: u64) {
        if conn_id == 0 {
            return;
        }
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.stream_owners.retain(|_, owner| owner.conn_id != conn_id);
    }

    /// Non-blocking variant of [`Self::unregister_connection`] for disconnect teardown (returns
    /// immediately if the dispatcher mutex is contended; `prune_closed_stream_owners_locked`
    /// reaps closed generations once the mutex is free).
    pub(crate) fn try_unregister_connection(&self, conn_id: u64) -> bool {
        if conn_id == 0 {
            return true;
        }
        match self.inner.try_lock() {
            Ok(mut g) => {
                g.stream_owners.retain(|_, owner| owner.conn_id != conn_id);
                true
            }
            Err(std::sync::TryLockError::Poisoned(p)) => {
                let mut g = p.into_inner();
                g.stream_owners.retain(|_, owner| owner.conn_id != conn_id);
                true
            }
            Err(std::sync::TryLockError::WouldBlock) => false,
        }
    }

    pub(super) fn cancel_command_waiter(&self, key: (super::mailbox::StreamId, u64)) {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .command_waiters
            .remove(&key);
    }

    pub(crate) fn finish_stopped(&self, hub: &StateHub) {
        let mut resolved_cmds = Vec::new();
        let mut stream_refusals = Vec::new();
        {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            g.closed = true;
            g.pop_outcomes_locked(hub, &mut resolved_cmds, &mut stream_refusals);
            g.abort_pending_jog_locked(hub);
            for (_, tx) in g.command_waiters.drain() {
                resolved_cmds.push((tx, ServoCommandOutcome::Stopped));
            }
            g.stream_owners.clear();
        }
        Self::deliver_drained(hub, (resolved_cmds, stream_refusals));
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn submit_servo_stream(
        &self,
        hub: &StateHub,
        conn_id: u64,
        conn_name: &str,
        reply_sink: &ServoStreamReplySink,
        stream: &mut crate::supervisor::targets::ServoStream,
        msg: &crate::supervisor::targets::ServoMessage<'_>,
    ) -> Result<Option<serde_json::Value>, ()> {
        let mut resolved_cmds = Vec::new();
        let mut stream_refusals = Vec::new();
        let res = {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            self.sync_authoritative_fence_locked(&mut g);
            g.pop_outcomes_locked(hub, &mut resolved_cmds, &mut stream_refusals);
            if g.closed || self.exited.load(Ordering::Acquire) {
                if msg.jog_armed != 0 {
                    let _ = hub.jog_fence().abort_for_lease(
                        msg.authority.lease_generation,
                        msg.jog_armed,
                        crate::rt_core::jog_fence::JogCauseCode::TargetClosed,
                    );
                }
                Err(())
            } else {
                let coalesced_before = g.port.coalesced();
                let prev_key = g.last_inflight_key;
                let seq_before = g.port.last_seq();
                let immediate = g.port.submit_servo(stream, msg);
                if immediate.is_none() && g.port.last_seq() > seq_before {
                    g.submitted_count = g.submitted_count.saturating_add(1);
                    let assigned_seq = g.port.last_seq();
                    let sid = crate::supervisor::targets::servo_stream(msg.authority.lease_generation);
                    g.last_inflight_key = Some((sid, assigned_seq));
                    if g.port.coalesced() > coalesced_before {
                        g.note_coalesced_locked(prev_key, &mut resolved_cmds);
                    }
                    let owner = g.stream_owners.entry(sid).or_insert_with(|| ServoStreamOwner {
                        conn_id,
                        conn_name: conn_name.to_owned(),
                        lease_generation: msg.authority.lease_generation,
                        reply_sink: Arc::clone(reply_sink),
                        pending_seqs: VecDeque::with_capacity(STREAM_PENDING_SEQS_CAP),
                    });
                    owner.conn_id = conn_id;
                    if owner.conn_name != conn_name {
                        owner.conn_name.clear();
                        owner.conn_name.push_str(conn_name);
                    }
                    owner.lease_generation = msg.authority.lease_generation;
                    owner.reply_sink = Arc::clone(reply_sink);
                    if owner.pending_seqs.len() >= STREAM_PENDING_SEQS_CAP {
                        owner.pending_seqs.pop_front();
                    }
                    owner.pending_seqs.push_back(PendingServoSeq {
                        seq: assigned_seq,
                        jog_armed: msg.jog_armed,
                        jog_seq: msg.jog_seq,
                    });
                }
                Ok(immediate)
            }
        };
        Self::deliver_drained(hub, (resolved_cmds, stream_refusals));
        res
    }

    pub(crate) fn submit_servo_command(
        self: &Arc<Self>,
        hub: &StateHub,
        stream: &mut crate::supervisor::targets::ServoStream,
        msg: &crate::supervisor::targets::ServoMessage<'_>,
    ) -> Result<ServoCommandWaiter, ServoCommandSubmitError> {
        let mut resolved_cmds = Vec::new();
        let mut stream_refusals = Vec::new();
        let res = {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            self.sync_authoritative_fence_locked(&mut g);
            g.pop_outcomes_locked(hub, &mut resolved_cmds, &mut stream_refusals);
            if g.closed || self.exited.load(Ordering::Acquire) {
                Err(ServoCommandSubmitError::Unavailable)
            } else {
                let coalesced_before = g.port.coalesced();
                let prev_key = g.last_inflight_key;
                let seq_before = g.port.last_seq();
                match g.port.submit_servo(stream, msg) {
                    Some(reply) => Err(ServoCommandSubmitError::Immediate(reply)),
                    None if g.port.last_seq() > seq_before => {
                        g.submitted_count = g.submitted_count.saturating_add(1);
                        let assigned_seq = g.port.last_seq();
                        let sid = crate::supervisor::targets::servo_stream(msg.authority.lease_generation);
                        g.last_inflight_key = Some((sid, assigned_seq));
                        if g.port.coalesced() > coalesced_before {
                            g.note_coalesced_locked(prev_key, &mut resolved_cmds);
                        }
                        let (tx, rx) = tokio::sync::oneshot::channel();
                        g.command_waiters.insert((sid, assigned_seq), tx);
                        Ok(ServoCommandWaiter {
                            dispatcher: Arc::clone(self),
                            key: (sid, assigned_seq),
                            rx,
                            completed: false,
                        })
                    }
                    None => Err(ServoCommandSubmitError::Unavailable),
                }
            }
        };
        Self::deliver_drained(hub, (resolved_cmds, stream_refusals));
        res
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn submit_policy(
        &self,
        hub: &StateHub,
        target: &crate::supervisor::targets::PolicyTarget<'_>,
        validity: super::mailbox::PolicyValidityBounds,
    ) -> super::mailbox::Submitted {
        let mut resolved_cmds = Vec::new();
        let mut stream_refusals = Vec::new();
        let sub = {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            self.sync_authoritative_fence_locked(&mut g);
            g.pop_outcomes_locked(hub, &mut resolved_cmds, &mut stream_refusals);
            if g.closed || self.exited.load(Ordering::Acquire) {
                super::mailbox::Submitted::OutOfOrder
            } else {
                let coalesced_before = g.port.coalesced();
                let prev_key = g.last_inflight_key;
                let sub = g.port.submit_policy_with_validity(target, validity);
                match sub {
                    super::mailbox::Submitted::Accepted
                    | super::mailbox::Submitted::Coalesced { .. } => {
                        g.policy_submitted_count = g.policy_submitted_count.saturating_add(1);
                        if target.action_id != 0
                            && !g.tracked_policy_streams.contains(&target.action_id)
                        {
                            if g.tracked_policy_streams.len() >= 64 {
                                g.tracked_policy_streams.pop_front();
                            }
                            g.tracked_policy_streams.push_back(target.action_id);
                        }
                        let assigned_seq = g.port.last_seq();
                        let sid = crate::supervisor::targets::policy_stream(target.action_id);
                        g.last_inflight_key = Some((sid, assigned_seq));
                        if matches!(sub, super::mailbox::Submitted::Coalesced { .. })
                            || g.port.coalesced() > coalesced_before
                        {
                            g.note_coalesced_locked(prev_key, &mut resolved_cmds);
                        }
                    }
                    super::mailbox::Submitted::Busy => {
                        g.policy_busy_count = g.policy_busy_count.saturating_add(1);
                    }
                    _ => {}
                }
                sub
            }
        };
        Self::deliver_drained(hub, (resolved_cmds, stream_refusals));
        sub
    }

    /// Runs a synchronous final policy commit gate and optional mailbox publication under a
    /// single acquisition of the dispatcher mutex (after draining outcomes and verifying stream
    /// liveness), so no mutex stall can occur between slot selection (`gate_now`) and triple-buffer
    /// publication.
    #[cfg(feature = "policy-runtime")]
    pub(crate) fn submit_policy_gated<R, F>(
        &self,
        hub: &StateHub,
        action_id: u64,
        gate: F,
    ) -> R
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
        let mut resolved_cmds = Vec::new();
        let mut stream_refusals = Vec::new();
        let res = {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            self.sync_authoritative_fence_locked(&mut g);
            g.pop_outcomes_locked(hub, &mut resolved_cmds, &mut stream_refusals);
            let mut has_pending_refusal = false;
            g.policy_outcomes.retain(|(aid, o)| {
                if *aid == action_id {
                    if o.result.is_err() {
                        has_pending_refusal = true;
                    }
                    false
                } else {
                    true
                }
            });
            let is_closed = g.closed
                || self.exited.load(Ordering::Acquire)
                || g.port.is_policy_closed(action_id);
            let mut submit_fn =
                |target: &crate::supervisor::targets::PolicyTarget<'_>,
                 validity: super::mailbox::PolicyValidityBounds|
                 -> super::mailbox::Submitted {
                    if is_closed {
                        return super::mailbox::Submitted::OutOfOrder;
                    }
                    let coalesced_before = g.port.coalesced();
                    let prev_key = g.last_inflight_key;
                    let sub = g.port.submit_policy_with_validity(target, validity);
                    match sub {
                        super::mailbox::Submitted::Accepted
                        | super::mailbox::Submitted::Coalesced { .. } => {
                            g.policy_submitted_count = g.policy_submitted_count.saturating_add(1);
                            if target.action_id != 0
                                && !g.tracked_policy_streams.contains(&target.action_id)
                            {
                                if g.tracked_policy_streams.len() >= 64 {
                                    g.tracked_policy_streams.pop_front();
                                }
                                g.tracked_policy_streams.push_back(target.action_id);
                            }
                            let assigned_seq = g.port.last_seq();
                            let sid = crate::supervisor::targets::policy_stream(target.action_id);
                            g.last_inflight_key = Some((sid, assigned_seq));
                            if matches!(sub, super::mailbox::Submitted::Coalesced { .. })
                                || g.port.coalesced() > coalesced_before
                            {
                                g.note_coalesced_locked(prev_key, &mut resolved_cmds);
                            }
                        }
                        super::mailbox::Submitted::Busy => {
                            g.policy_busy_count = g.policy_busy_count.saturating_add(1);
                        }
                        _ => {}
                    }
                    sub
                };
            gate(is_closed, has_pending_refusal, &mut submit_fn)
        };
        Self::deliver_drained(hub, (resolved_cmds, stream_refusals));
        res
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn close_policy(&self, action_id: u64) {
        if action_id == 0 {
            return;
        }
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.port.close_policy(action_id);
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn is_policy_closed(&self, action_id: u64) -> bool {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        self.sync_authoritative_fence_locked(&mut g);
        g.port.is_policy_closed(action_id)
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn closed_policy_action_id(&self) -> u64 {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        self.sync_authoritative_fence_locked(&mut g);
        g.port.closed_policy_action_id()
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn policy_submitted_count(&self) -> u64 {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .policy_submitted_count
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn policy_busy_count(&self) -> u64 {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .policy_busy_count
    }

    #[cfg(feature = "policy-runtime")]
    pub(crate) fn drain_policy_outcomes(
        &self,
        hub: &StateHub,
        action_id: u64,
    ) -> Vec<super::mailbox::TargetOutcome> {
        let mut resolved_cmds = Vec::new();
        let mut stream_refusals = Vec::new();
        let mut matching = Vec::new();
        {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            self.sync_authoritative_fence_locked(&mut g);
            g.pop_outcomes_locked(hub, &mut resolved_cmds, &mut stream_refusals);
            let closed_id = g.port.closed_policy_action_id();
            let mut remaining = VecDeque::with_capacity(g.policy_outcomes.len());
            while let Some((id, outcome)) = g.policy_outcomes.pop_front() {
                if id == action_id {
                    matching.push(outcome);
                } else if id > closed_id {
                    remaining.push_back((id, outcome));
                }
            }
            g.policy_outcomes = remaining;
        }
        Self::deliver_drained(hub, (resolved_cmds, stream_refusals));
        matching
    }
}

/// Low-level mutex view onto the executor's [`TargetWriter`] (preserving compatibility for raw
/// mailbox tests without stealing outcomes owned by [`ServoTargetDispatcher`]).
pub struct TargetWriterHandle {
    pub(super) dispatcher: Arc<ServoTargetDispatcher>,
    pub(super) hub: Arc<StateHub>,
}

/// Guard returned by [`TargetWriterHandle::lock`].
pub struct TargetWriterGuard<'a> {
    pub(super) inner: std::sync::MutexGuard<'a, ServoTargetDispatcherInner>,
    pub(super) hub: &'a StateHub,
}

impl TargetWriterHandle {
    pub fn lock(&self) -> std::sync::LockResult<TargetWriterGuard<'_>> {
        match self.dispatcher.inner.lock() {
            Ok(inner) => Ok(TargetWriterGuard { inner, hub: &self.hub }),
            Err(poisoned) => Err(std::sync::PoisonError::new(TargetWriterGuard {
                inner: poisoned.into_inner(),
                hub: &self.hub,
            })),
        }
    }
}

impl TargetWriterGuard<'_> {
    pub fn submit(&mut self, frame: super::mailbox::TargetFrame) -> super::mailbox::Submitted {
        let coalesced_before = self.inner.port.coalesced();
        let prev_key = self.inner.last_inflight_key;
        let sub = self.inner.port.writer_mut().submit(frame);
        if matches!(
            sub,
            super::mailbox::Submitted::Accepted | super::mailbox::Submitted::Coalesced { .. }
        ) {
            self.inner.last_inflight_key = Some((frame.stream, frame.seq));
            if self.inner.port.coalesced() > coalesced_before {
                let mut resolved = Vec::new();
                self.inner.note_coalesced_locked(prev_key, &mut resolved);
                for (tx, outcome) in resolved {
                    let _ = tx.send(outcome);
                }
            }
        }
        sub
    }

    pub fn outcomes(&mut self, mut each: impl FnMut(super::mailbox::TargetOutcome)) -> usize {
        let mut resolved_cmds = Vec::new();
        let mut stream_refusals = Vec::new();
        self.inner
            .pop_outcomes_locked(self.hub, &mut resolved_cmds, &mut stream_refusals);
        let mut n = 0;
        while let Some(o) = self.inner.unclaimed_outcomes.pop_front() {
            each(o);
            n += 1;
        }
        for (tx, outcome) in resolved_cmds {
            let _ = tx.send(outcome);
        }
        if !stream_refusals.is_empty() {
            ServoTargetDispatcher::deliver_drained(self.hub, (Vec::new(), stream_refusals));
        }
        n
    }

    pub fn close_stream(&mut self, stream: super::mailbox::StreamId) {
        self.inner.port.writer_mut().close_stream(stream);
    }

    pub fn coalesced(&self) -> u64 {
        self.inner.port.coalesced()
    }
}
