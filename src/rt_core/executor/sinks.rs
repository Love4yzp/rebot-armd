//! Off-thread diagnostic sinks, amendments, and reclaim payloads.

use super::*;

/// Dedicated bounded lock-free SPSC off-thread reclamation & deferred-log ring drained
/// continuously by `OffThreadSinks::drain_all()` (separate from `persist_rep_tx` so unsolicited
/// reclamation never breaks `armd-persist`'s 1-to-1 command/reply protocol).
#[allow(dead_code, clippy::large_enum_variant)] // inline in preallocated SPSC ring: boxing would allocate on armd-control
pub(super) enum OffloadReclaim {
    MaintReply(MaintReply),
    PersistReply(PersistReply),
    PersistJob(PendingZeroCheckPersist, Option<Box<dyn Any + Send>>),
    ZeroCheckCtx(Box<crate::supervisor::ZeroCheckPersistContext>),
    DiscardZeroCheckCtx(u64),
    GravityCompRun(crate::gravity_comp::GravityCompRun),
    GravityCompPolicy(crate::model::GravityCompPolicy),
    Probe(Box<dyn Any + Send>),
    SafetyState(Arc<SafetyState>),
    RetiredStop(RetiredStopPayloads),
    ActiveTrajectory(crate::motion::ActiveTrajectory),
    MacroRun(crate::macro_action::MacroRun),
    #[cfg(feature = "policy-runtime")]
    PolicyRun(crate::policy_runtime::PolicyRun),
    Buf(String),
    LogLegacyJ6(crate::joint_zero::ZeroConvention),
    LogLatePublished {
        action_id: u64,
        outcome: &'static str,
    },
    Observation(ArmObservation),
}

/// Preallocated SPSC tail amendment pushed by `armd-control` after `diag_tx.push` when tail work,
/// preemption, or a `>= 15 ms` overrun adds updated `release_us` or overrun-only post-step marks.
#[derive(Debug, Clone, Copy)]
pub(crate) struct DiagAmend {
    pub release_seq: u64,
    pub release_us: u32,
    pub post_overrun: Option<(PostOverrunPhasesUs, u32)>,
}

/// Off-thread consumer sinks drained by `armd-dispatch`, `tick_stats()`, and `shutdown_and_join()`.
pub(crate) struct OffThreadSinks {
    /// Pair of preallocated SPSC diagnostic consumers (`diag_rx`, `diag_amend_rx`) under one
    /// mutex so `drain_diag` is the sole off-thread writer to `LockFreeTickStats`.
    pub(super) diag_rx: Mutex<DiagReceiver>,
    pub(super) estop_reg: Arc<Mutex<EstopRegistry>>,
    pub(super) reclaim_state_rx: Mutex<Consumer<Arc<SafetyState>>>,
    pub(super) reclaim_stop_rx: Mutex<Consumer<RetiredStopPayloads>>,
    pub(super) reclaim_traj_rx: Mutex<Consumer<crate::motion::ActiveTrajectory>>,
    pub(super) reclaim_macro_rx: Mutex<Consumer<crate::macro_action::MacroRun>>,
    #[cfg(feature = "policy-runtime")]
    pub(super) reclaim_policy_rx: Mutex<Consumer<crate::policy_runtime::PolicyRun>>,
    pub(super) reclaim_return_tx: Mutex<Producer<Arc<SafetyState>>>,
    /// `(consumer, last_reported_dropped, shutdown_reported_total)` guarded by one mutex so
    /// best-effort warning deltas never race and never reset `stats.safety_log_dropped`.
    pub(super) safety_log_rx: Mutex<(Consumer<SafetyLogEvent>, u64, u64)>,
    /// Final pending `"Stopped hold output failed"` aggregate handed off ONLY during control-thread
    /// teardown when `safety_log_tx` remained full (never touched on RT ticks).
    pub(super) shutdown_hold_error: Arc<Mutex<Option<SafetyLogEvent>>>,
    pub(super) stats: Arc<ExecutorStats>,
    pub(super) persist_rep_rx: Arc<Mutex<Consumer<PersistReply>>>,
    pub(super) persist_worker_exited: Arc<AtomicBool>,
    pub(super) maint_client: Arc<MaintClient>,
    pub(super) urgent_stop_client: Arc<UrgentStopClient>,
    pub(super) conn_lifecycle_client: Arc<super::requests::lease::ConnLifecycleClient>,
    pub(super) broker_dispatcher: Arc<BrokerDispatcher>,
    pub(super) eviction_rx: Mutex<Consumer<(super::requests::lease::ConnectionHandle, u64)>>,
    pub(super) servo_close_rx: Mutex<Consumer<u64>>,
    pub(super) atomic_fenced_lease_gen: Arc<AtomicU64>,
    pub(super) servo_dispatcher: Arc<ServoTargetDispatcher>,
    pub(super) hub: Arc<StateHub>,
    pub(super) offload_reclaim_rx: Mutex<Consumer<OffloadReclaim>>,
    pub(super) recorder_assembly: Arc<super::recorder::RecorderAssembly>,
    pub(super) recorder_shared: Arc<super::recorder::RtRecorderShared>,
    pub(super) zero_check_contexts: Arc<Mutex<ZeroCheckContextStore>>,
}

impl OffThreadSinks {
    /// Authoritative monotonic count of dropped deferred safety log events (never reset).
    pub(crate) fn safety_log_dropped(&self) -> u64 {
        self.stats.safety_log_dropped.load(Ordering::Relaxed)
    }

    pub(crate) fn drain_diag(&self, tick_stats: &crate::diagnostics::tick::LockFreeTickStats) {
        self.diag_rx.lock().unwrap_or_else(|e| e.into_inner())
            .drain(tick_stats, &self.stats.amend_missed);
    }

    /// Stage 1 of off-RT sink draining: diagnostics, reclaims, safety logs, maintenance, and
    /// urgent stop replies — runs BEFORE `TerminalCaptureChannel::drain_into`.
    pub(crate) fn drain_pre_broker(
        &self,
        tick_stats: &crate::diagnostics::tick::LockFreeTickStats,
    ) {
        self.drain_diag(tick_stats);
        self.estop_reg.lock().unwrap_or_else(|e| e.into_inner()).drain();
        let _ = self
            .recorder_assembly
            .try_drain_bounded(super::recorder::RECORDER_DISPATCH_DRAIN_BOUND);
        {
            let mut rx = self.reclaim_state_rx.lock().unwrap_or_else(|e| e.into_inner());
            let mut ret_tx = self.reclaim_return_tx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(mut arc) = rx.pop() {
                if !ret_tx.is_abandoned() && !ret_tx.is_full() {
                    if let Some(slot) = Arc::get_mut(&mut arc) {
                        crate::safety::SafetyManager::reset_recycled_fault_arc(slot);
                        let _ = ret_tx.push(arc);
                        continue;
                    }
                }
                drop(arc);
            }
        }
        {
            let mut rx = self.reclaim_stop_rx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(retired) = rx.pop() {
                drop(retired);
            }
        }
        {
            let mut rx = self.reclaim_traj_rx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(traj) = rx.pop() {
                drop(traj);
            }
        }
        {
            let mut rx = self.reclaim_macro_rx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(_run) = rx.pop() {}
        }
        #[cfg(feature = "policy-runtime")]
        {
            let mut rx = self.reclaim_policy_rx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(run) = rx.pop() {
                drop(run);
            }
        }
        {
            let mut deferred_events = Vec::new();
            let mut drop_report = None;
            {
                let mut log_g = self.safety_log_rx.lock().unwrap_or_else(|e| e.into_inner());
                let total = self.stats.safety_log_dropped.load(Ordering::Relaxed);
                let delta = total.saturating_sub(log_g.1);
                if delta > 0 {
                    log_g.1 = total;
                    drop_report = Some((delta, total));
                }
                while let Ok(ev) = log_g.0.pop() {
                    deferred_events.push(ev);
                }
                if let Ok(mut sh) = self.shutdown_hold_error.try_lock() {
                    if let Some(ev) = sh.take() {
                        deferred_events.push(ev);
                    }
                }
            }
            // Emit logs strictly AFTER releasing `safety_log_rx` mutex (DRV-F1 B11).
            if let Some((delta, total)) = drop_report {
                crate::safety::emit_safety_log_dropped(delta, total);
            }
            for ev in deferred_events {
                ev.emit();
            }
        }
        self.maint_client.drain_replies();
        self.urgent_stop_client.drain_replies();
    }

    /// Stage 2 of off-RT sink draining: runs strictly AFTER `TerminalCaptureChannel::drain_into`
    /// populates `TerminalBroadcaster` (respecting the `publish_seq` barrier), preserving Step 7
    /// causal ordering (`broker_dispatcher` BEFORE `conn_lifecycle_client`).
    pub(crate) fn drain_post_terminal(&self, drain_broker: bool) {
        // Preserve owner Step 7 causal ordering off-thread: broker terminals (e.g. an aborted
        // TorqueOn fenced by Disconnect) resolve strictly BEFORE lifecycle waiters (Disconnect).
        if drain_broker {
            self.broker_dispatcher.drain_replies();
        }
        self.conn_lifecycle_client.drain_replies();
        {
            let mut ev_rx = self.eviction_rx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok((ev_conn, ev_gen)) = ev_rx.pop() {
                crate::api::ws::notify_evicted_connection(ev_conn.as_str(), ev_gen);
            }
        }
        // Drain RT servo target outcomes BEFORE applying `close_servo(old_gen)` so an already-
        // consumed frame from a displaced lease resolves with its exact RT refusal before closing.
        self.servo_dispatcher.drain_outcomes(&self.hub);
        {
            let mut close_rx = self.servo_close_rx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(old_gen) = close_rx.pop() {
                self.servo_dispatcher.close_servo(old_gen);
            }
        }
        let fenced_gen = self.atomic_fenced_lease_gen.load(Ordering::Acquire);
        if fenced_gen > 0 {
            self.servo_dispatcher.sync_fenced_generation(fenced_gen);
        }
        if self.persist_worker_exited.load(Ordering::Acquire) {
            let mut rx = self.persist_rep_rx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(rep) = rx.pop() {
                drop(rep);
            }
        }
        {
            let mut rx = self.offload_reclaim_rx.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(item) = rx.pop() {
                match item {
                    OffloadReclaim::LogLegacyJ6(zc) => {
                        if let Some(msg) = zc.message() {
                            tracing::warn!("Joint zero check: {msg}");
                        }
                    }
                    OffloadReclaim::LogLatePublished { action_id, outcome } => {
                        tracing::warn!(
                            "Ignoring late gripper calibration Published ({outcome}) for action {action_id} after publication deadline; terminal record unchanged"
                        );
                    }
                    OffloadReclaim::DiscardZeroCheckCtx(ctx_id) => {
                        self.zero_check_contexts
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .remove(ctx_id);
                    }
                    other => drop(other),
                }
            }
        }
    }

    /// Final off-thread drain at executor/dispatcher shutdown: emits any remaining events and a
    /// shutdown summary carrying the authoritative monotonic safety drop count.
    pub(crate) fn flush_and_report_shutdown(
        &self,
        tick_stats: &crate::diagnostics::tick::LockFreeTickStats,
    ) {
        self.flush_and_report_shutdown_inner(tick_stats, true);
    }

    pub(crate) fn flush_and_report_shutdown_without_broker(
        &self,
        tick_stats: &crate::diagnostics::tick::LockFreeTickStats,
    ) {
        self.flush_and_report_shutdown_inner(tick_stats, false);
    }

    pub(super) fn flush_and_report_shutdown_inner(
        &self,
        tick_stats: &crate::diagnostics::tick::LockFreeTickStats,
        drain_broker: bool,
    ) {
        self.drain_pre_broker(tick_stats);
        self.drain_post_terminal(drain_broker);
        let _ = self
            .recorder_assembly
            .drain_bounded(super::recorder::RECORDER_STREAM_CAPACITY);
        let mut log_g = self.safety_log_rx.lock().unwrap_or_else(|e| e.into_inner());
        let total = self.stats.safety_log_dropped.load(Ordering::Relaxed);
        if total > 0 && total != log_g.2 {
            log_g.2 = total;
            crate::safety::emit_safety_log_shutdown_summary(total);
        }
    }
}

/// Scratch belongs to the two consumers and is only accessed under their shared mutex.
pub(super) struct DiagReceiver {
    diag_rx: Consumer<TickSample>,
    amend_rx: Consumer<DiagAmend>,
    samples: Vec<TickSample>,
    amends: Vec<DiagAmend>,
}

impl DiagReceiver {
    pub(super) fn new(diag_rx: Consumer<TickSample>, amend_rx: Consumer<DiagAmend>) -> Self {
        Self { diag_rx, amend_rx, samples: Vec::new(), amends: Vec::new() }
    }

    fn drain(&mut self, tick_stats: &crate::diagnostics::tick::LockFreeTickStats, missed: &AtomicU64) {
        let Self { diag_rx, amend_rx, samples, amends } = self;
        samples.clear();
        amends.clear();
        let mut max_popped_seq: u64 = 0;
        while let Ok(sample) = diag_rx.pop() {
            max_popped_seq = max_popped_seq.max(sample.release_seq);
            samples.push(sample);
        }
        let mut max_amend_seq: u64 = 0;
        while let Ok(amend) = amend_rx.pop() {
            max_amend_seq = max_amend_seq.max(amend.release_seq);
            amends.push(amend);
        }
        // Control thread pushes `sample(seq)` to `diag_tx` strictly before pushing `DiagAmend`
        // to `diag_amend_tx` (and skips `diag_amend_tx` whenever `diag_tx` was full). Catch up
        // `diag_rx` if a release pushed both between the two pops so its amendment merges in place.
        while max_popped_seq < max_amend_seq {
            match diag_rx.pop() {
                Ok(sample) => {
                    max_popped_seq = max_popped_seq.max(sample.release_seq);
                    samples.push(sample);
                }
                Err(_) => break,
            }
        }
        // Keep only late amendments for the second pass, in their original order.
        amends.retain(|amend| {
            let Some(sample) = samples.iter_mut().find(|s| s.release_seq == amend.release_seq) else {
                return true;
            };
            sample.release_us = sample.release_us.max(amend.release_us);
            if let Some((phases, cpu_us)) = amend.post_overrun {
                sample.post_phases_us = Some(phases);
                sample.post_cpu_us = Some(cpu_us);
            }
            false
        });
        for sample in samples.iter() {
            let _ = tick_stats.record(sample);
        }
        for amend in amends.iter() {
            if !tick_stats.amend_by_release_seq(amend.release_seq, amend.release_us, amend.post_overrun) {
                missed.fetch_add(1, Ordering::Relaxed);
            }
        }
        // Concurrent pushes can grow a batch beyond the ring. Never truncate it,
        // but do not retain that excess capacity between drains.
        if samples.capacity() > DIAG_RING_CAPACITY { *samples = Vec::new(); }
        if amends.capacity() > DIAG_RING_CAPACITY { *amends = Vec::new(); }
    }
}

#[cfg(test)]
mod tests;
