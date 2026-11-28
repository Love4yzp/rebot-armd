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

pub(super) struct ServoStreamOwner {
    pub(super) conn_id: u64,
    pub(super) conn_name: String,
    pub(super) lease_generation: u64,
    pub(super) reply_sink: ServoStreamReplySink,
    pub(super) pending_seqs: VecDeque<u64>,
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
    Vec<(ServoStreamReplySink, String, u64, super::mailbox::Refusal)>,
);

impl ServoTargetDispatcherInner {
    pub(super) fn prune_closed_stream_owners_locked(&mut self) {
        let closed = self.port.closed_servo_generation();
        if closed == 0 {
            return;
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
        stream_refusals: &mut Vec<(ServoStreamReplySink, String, u64, super::mailbox::Refusal)>,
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
                if owner.pending_seqs.iter().any(|&s| s == o.seq) {
                    claimed_by_stream = true;
                    while let Some(&front) = owner.pending_seqs.front() {
                        owner.pending_seqs.pop_front();
                        if front == o.seq {
                            break;
                        }
                    }
                    if let Err(refusal) = o.result {
                        stream_refusals.push((
                            Arc::clone(&owner.reply_sink),
                            owner.conn_name.clone(),
                            owner.lease_generation,
                            refusal,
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
            while let Some(&front) = owner.pending_seqs.front() {
                if front <= old_key.1 {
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
}
