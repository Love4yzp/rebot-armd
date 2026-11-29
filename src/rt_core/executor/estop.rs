//! Bounded off-thread E-stop acknowledgement registry.

use super::*;

/// One contiguous E-stop application ack captured immutably at `consume_pending_estop()`.
#[derive(Debug, Clone)]
pub struct EstopAck {
    pub first_gen: u64,
    pub last_gen: u64,
    pub state: Arc<SafetyState>,
    pub epoch: u64,
}

pub(super) type EstopResult = Result<(SafetyState, u64), ArmError>;

pub(crate) enum EstopWait {
    Resolved(EstopResult),
    Pending(tokio::sync::oneshot::Receiver<EstopResult>),
}

/// Bounded capacity of the off-thread E-stop waiter registry and recent-ACK replay window
/// (keeps off-reader registration bounded with zero heap growth past capacity; the reader
/// path itself is lock-free and never touches [`EstopRegistry`]).
pub(crate) const ESTOP_REGISTRY_CAPACITY: usize = 256;

/// Off-thread lock-serialized E-stop waiter registry (never touched by `armd-control` or by
/// the WS reader task).
///
/// The reader only executes lock-free atomics (`e_stop_latched` + `requested_estop_count`),
/// and the spawned off-reader waiter calls [`Self::register_or_resolve`]. Waiters are kept
/// sorted by ascending `req` (O(1) fast path when in-order, bounded insert when out-of-order),
/// and a bounded `recent_acks` window preserves exact pinned `(SafetyState, epoch)` results
/// when an ACK is drained before the off-reader task registers (even across `clear_fault`).
pub(crate) struct EstopRegistry {
    pub(super) waiters: VecDeque<(u64, tokio::sync::oneshot::Sender<EstopResult>)>,
    pub(super) recent_acks: VecDeque<EstopAck>,
    pub(super) evicted_ack_gen: u64,
    pub(super) max_overflow_gen: u64,
    pub(super) ack_rx: Option<Consumer<EstopAck>>,
    pub(super) overflow_gen: Option<Arc<AtomicU64>>,
    pub(super) exited: Option<Arc<AtomicBool>>,
}

impl Default for EstopRegistry {
    fn default() -> Self {
        Self {
            waiters: VecDeque::with_capacity(ESTOP_REGISTRY_CAPACITY),
            recent_acks: VecDeque::with_capacity(ESTOP_REGISTRY_CAPACITY),
            evicted_ack_gen: 0,
            max_overflow_gen: 0,
            ack_rx: None,
            overflow_gen: None,
            exited: None,
        }
    }
}

impl EstopRegistry {
    pub(super) fn check_resolved(&self, req: u64) -> Option<EstopResult> {
        for ack in self.recent_acks.iter().rev() {
            if req >= ack.first_gen && req <= ack.last_gen {
                return Some(Ok(((*ack.state).clone(), ack.epoch)));
            }
        }
        if req <= self.max_overflow_gen || req <= self.evicted_ack_gen {
            return Some(Err(ArmError::Rejected {
                status: 503,
                code: "ESTOP_ACK_OVERFLOW".into(),
                message: "E-stop acknowledgement ring overflowed; epoch cannot be pinned".into(),
            }));
        }
        None
    }

    pub(crate) fn handoff_to_safe_hold(&mut self, req: u64) -> Option<EstopResult> {
        self.pop_acks_and_overflow();
        self.waiters.retain(|(generation, _)| *generation != req);
        self.check_resolved(req)
    }

    pub(crate) fn register_or_resolve(&mut self, req: u64) -> EstopWait {
        self.pop_acks_and_overflow();
        if let Some(res) = self.check_resolved(req) {
            return EstopWait::Resolved(res);
        }
        if self.exited.as_ref().is_some_and(|e| e.load(Ordering::Acquire)) {
            self.pop_acks_and_overflow();
            if let Some(res) = self.check_resolved(req) {
                return EstopWait::Resolved(res);
            }
            return EstopWait::Resolved(Err(ArmError::Rejected {
                status: 503,
                code: "EXECUTOR_STOPPED".into(),
                message: "RT executor stopped before acknowledging E-stop".into(),
            }));
        }
        if self.waiters.len() >= ESTOP_REGISTRY_CAPACITY {
            // Off-reader pruning of abandoned waiters before rejecting.
            self.waiters.retain(|(_, s)| !s.is_closed());
        }
        if self.waiters.len() >= ESTOP_REGISTRY_CAPACITY {
            return EstopWait::Resolved(Err(ArmError::Rejected {
                status: 503,
                code: "ESTOP_QUEUE_FULL".into(),
                message: "E-stop waiter registry is full; physical E-stop is latched".into(),
            }));
        }
        let (tx, rx) = tokio::sync::oneshot::channel();
        if self.waiters.back().is_none_or(|&(last, _)| req >= last) {
            self.waiters.push_back((req, tx));
        } else {
            let pos = self.waiters.partition_point(|&(g, _)| g <= req);
            self.waiters.insert(pos, (req, tx));
        }
        EstopWait::Pending(rx)
    }

    #[cfg(test)]
    pub(crate) fn register(&mut self, req: u64) -> tokio::sync::oneshot::Receiver<EstopResult> {
        match self.register_or_resolve(req) {
            EstopWait::Pending(rx) => rx,
            EstopWait::Resolved(res) => {
                let (tx, rx) = tokio::sync::oneshot::channel();
                let _ = tx.send(res);
                rx
            }
        }
    }

    pub(crate) fn record_ack(&mut self, ack: EstopAck) {
        if self.recent_acks.len() >= ESTOP_REGISTRY_CAPACITY {
            if let Some(evicted) = self.recent_acks.pop_front() {
                self.evicted_ack_gen = self.evicted_ack_gen.max(evicted.last_gen);
            }
        }
        self.recent_acks.push_back(ack.clone());
        // Fast path (monotonic FIFO): pop every front waiter covered by this ACK in O(1) each.
        while self
            .waiters
            .front()
            .is_some_and(|&(g, _)| g >= ack.first_gen && g <= ack.last_gen)
        {
            if let Some((_, tx)) = self.waiters.pop_front() {
                let _ = tx.send(Ok(((*ack.state).clone(), ack.epoch)));
            }
        }
        // Bounded fallback (<= ESTOP_REGISTRY_CAPACITY, zero heap allocation) if an earlier
        // waiter generation precedes `ack.first_gen`.
        if self.waiters.front().is_some_and(|&(g, _)| g < ack.first_gen) {
            let mut i = 0;
            while i < self.waiters.len() {
                let g = self.waiters[i].0;
                if g > ack.last_gen {
                    break;
                }
                if g >= ack.first_gen {
                    if let Some((_, tx)) = self.waiters.remove(i) {
                        let _ = tx.send(Ok(((*ack.state).clone(), ack.epoch)));
                    }
                } else {
                    i += 1;
                }
            }
        }
    }

    pub(crate) fn record_overflow(&mut self, max_dropped: u64) {
        if max_dropped == 0 {
            return;
        }
        self.max_overflow_gen = self.max_overflow_gen.max(max_dropped);
        while self.waiters.front().is_some_and(|&(g, _)| g <= max_dropped) {
            if let Some((_, tx)) = self.waiters.pop_front() {
                let _ = tx.send(Err(ArmError::Rejected {
                    status: 503,
                    code: "ESTOP_ACK_OVERFLOW".into(),
                    message: "E-stop acknowledgement ring overflowed; epoch cannot be pinned".into(),
                }));
            }
        }
    }

    pub(crate) fn cancel_waiter(&mut self, req: u64, status: u16, code: &'static str, message: &'static str) {
        let mut i = 0;
        while i < self.waiters.len() {
            let g = self.waiters[i].0;
            if g > req {
                break;
            }
            if g == req {
                if let Some((_, tx)) = self.waiters.remove(i) {
                    let _ = tx.send(Err(ArmError::Rejected {
                        status,
                        code: code.into(),
                        message: message.into(),
                    }));
                }
            } else {
                i += 1;
            }
        }
    }

    pub(crate) fn attach_executor(
        &mut self,
        ack_rx: Consumer<EstopAck>,
        overflow_gen: Arc<AtomicU64>,
        exited: Arc<AtomicBool>,
    ) {
        self.ack_rx = Some(ack_rx);
        self.overflow_gen = Some(overflow_gen);
        self.exited = Some(exited);
        self.drain();
    }

    pub(super) fn pop_acks_and_overflow(&mut self) {
        loop {
            let next = self.ack_rx.as_mut().and_then(|rx| rx.pop().ok());
            match next {
                Some(ack) => self.record_ack(ack),
                None => break,
            }
        }
        if let Some(ov) = self.overflow_gen.as_ref() {
            let max_dropped = ov.load(Ordering::Acquire);
            self.record_overflow(max_dropped);
        }
    }

    pub(super) fn drain_with_hook(&mut self, mut between_pop_and_exit_check: impl FnMut()) {
        self.pop_acks_and_overflow();
        between_pop_and_exit_check();
        if self.exited.as_ref().is_some_and(|e| e.load(Ordering::Acquire)) {
            // Drain once more after observing `exited` so final acks / overflow recorded before
            // thread exit are never lost to `EXECUTOR_STOPPED`.
            self.pop_acks_and_overflow();
            while let Some((_, tx)) = self.waiters.pop_front() {
                let _ = tx.send(Err(ArmError::Rejected {
                    status: 503,
                    code: "EXECUTOR_STOPPED".into(),
                    message: "RT executor stopped before acknowledging E-stop".into(),
                }));
            }
        }
    }

    pub(crate) fn drain(&mut self) {
        self.drain_with_hook(|| {});
    }
}
