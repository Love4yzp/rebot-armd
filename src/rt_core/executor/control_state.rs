//! Control-thread owned state, deferred safety log forwarding, and maintenance/E-stop drains.

use super::*;

/// Copy-only off-RT watchdog park preparation result pushed by `armd-persist` and installed on
/// `armd-control` with zero heap allocations and zero frees.
#[derive(Clone, Copy)]
pub(super) struct WatchdogParkPlan {
    pub(super) generation: u64,
    pub(super) attempt: u8,
    pub(super) plan: Result<super::requests::motion::PreparedMotionSlot, crate::safety::BoundedText<160>>,
}

/// Single production forwarding path from `core.safety`'s inline log ring into the bounded
/// downstream SPSC `safety_log_tx` ring (zero RT heap allocations, zero frees).
///
/// Converges BOTH freshly popped and retained `"Stopped hold output failed"` occurrences into a
/// single pending aggregate and enforces ONE active-sink delivery gate timestamped on the exact
/// driver clock right at acceptance (zero double delivery within 1 s, lossless across ring full).
#[doc(hidden)]
pub fn forward_deferred_safety_logs(
    core: &mut SupervisorInner,
    safety_log_tx: &mut Producer<SafetyLogEvent>,
    stats: &ExecutorStats,
    now: Instant,
) -> bool {
    let mut drained = false;
    while let Some(ev) = core.safety.pop_log_event() {
        match ev {
            SafetyLogEvent::StoppedHoldOutputFailed {
                partial,
                suppressed,
                message,
                logged_at,
            } => {
                core.hold_tx_error_suppressed = core
                    .hold_tx_error_suppressed
                    .saturating_add(1)
                    .saturating_add(suppressed);
                core.last_hold_tx_error_log = core.last_hold_tx_error_delivered;
                core.pending_hold_tx_error_retry = Some((partial, message, logged_at));
            }
            other => {
                if safety_log_tx.push(other).is_err() {
                    core.safety_log_ring_dropped = core.safety_log_ring_dropped.saturating_add(1);
                    stats.safety_log_dropped.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        drained = true;
    }
    if core.hold_tx_error_suppressed > 0 {
        if let Some((partial, message, logged_at)) = core.pending_hold_tx_error_retry {
            let check_at = core.driver_clock_now_or(now);
            let stamp = check_at.max(logged_at);
            let window_ready = core
                .last_hold_tx_error_delivered
                .is_none_or(|d| stamp.saturating_duration_since(d) >= Duration::from_secs(1));
            if window_ready {
                let out_ev = SafetyLogEvent::StoppedHoldOutputFailed {
                    partial,
                    suppressed: core.hold_tx_error_suppressed - 1,
                    message,
                    logged_at,
                };
                if safety_log_tx.push(out_ev).is_ok() {
                    let delivered_at = core.driver_clock_now_or(stamp).max(stamp);
                    core.hold_tx_error_suppressed = 0;
                    core.pending_hold_tx_error_retry = None;
                    core.last_hold_tx_error_log = Some(delivered_at);
                    core.last_hold_tx_error_delivered = Some(delivered_at);
                    drained = true;
                }
            }
        }
    }
    drained
}

pub(super) struct ControlState {
    pub(super) shutdown_committed: bool,
    pub(super) control_stop: Arc<AtomicBool>,
    pub(super) lifecycle: Arc<LifecycleControl>,
    pub(super) stop_requests: StopRequests,
    pub(super) estop_ack_tx: Producer<EstopAck>,
    pub(super) estop_overflow_gen: Arc<AtomicU64>,
    pub(super) reclaim_state_tx: Producer<Arc<SafetyState>>,
    pub(super) reclaim_stop_tx: Producer<RetiredStopPayloads>,
    pub(super) reclaim_traj_tx: Producer<crate::motion::ActiveTrajectory>,
    pub(super) reclaim_macro_tx: Producer<crate::macro_action::MacroRun>,
    #[cfg(feature = "policy-runtime")]
    pub(super) reclaim_policy_tx: Producer<crate::policy_runtime::PolicyRun>,
    pub(super) reclaim_return_rx: Consumer<Arc<SafetyState>>,
    pub(super) safety_log_tx: Producer<SafetyLogEvent>,
    pub(super) shutdown_hold_error: Arc<Mutex<Option<SafetyLogEvent>>>,
    pub(super) stats: Arc<ExecutorStats>,
    pub(super) maint_req_rx: Consumer<MaintRequest>,
    pub(super) maint_rep_tx: Producer<MaintReply>,
    /// Reply for a maintenance op serviced before Step 3 commit / Step 6 publish, held until
    /// strictly after Step 6 publication (or flushed immediately when `CommitShutdown` stops).
    pub(super) pending_maint_reply: Option<MaintReply>,
    pub(super) persist_job_tx: Producer<PendingZeroCheckPersist>,
    pub(super) persist_cmd_rx: Consumer<PersistCmd>,
    pub(super) persist_rep_tx: Producer<PersistReply>,
    /// Precomputed off-RT watchdog park plans (Copy-only, 0 alloc / 0 free on `armd-control`).
    pub(super) watchdog_plan_rx: Consumer<WatchdogParkPlan>,
    pub(super) last_woken_watchdog_park: Option<(u64, u8)>,
    /// Retained persistence reply if `persist_rep_tx` was temporarily full (flushed before popping).
    pub(super) pending_persist_reply: Option<PersistReply>,
    /// Retained rejected persistence job if `persist_job_tx` and `offload_reclaim_tx` were both saturated.
    pub(super) retained_persist_job: Option<(PendingZeroCheckPersist, Option<Box<dyn Any + Send>>)>,
    /// Dedicated bounded lock-free SPSC off-thread reclamation & deferred-log ring.
    pub(super) offload_reclaim_tx: Producer<OffloadReclaim>,
    pub(super) persist_wake: Thread,
    pub(super) persist_granted: Option<(u64, ConfigDomain)>,
    /// Action whose live policy activated on `armd-control` while `.pending` awaits publication
    /// onto the official path (`PersistCmd::Published`), paired with its owner-side publication
    /// deadline (`ctx.now + CONFIG_PROPOSAL_BUDGET`).
    pub(super) persist_awaiting_publish: Option<(u64, Instant)>,
    /// True from reservation / `.pending` staging until `armd-persist` begins the official
    /// rename (`<official>.pending` -> `<official>`) or the pre-activation hold is released.
    /// Tracked independently of `core.zero_check_persisting` so pre-activation failures and
    /// handback never leave a `Reconciling` hold for an untouched official file.
    pub(super) persist_official_untouched: Arc<AtomicBool>,
    /// Last action ID whose post-activation publication deadline expired on `armd-control`, so a
    /// late `PersistCmd::Published` does not mirror text into `TerminalCaptureChannel`.
    pub(super) publish_timed_out_action: Arc<AtomicU64>,
    pub(super) next_persist_req: u64,
    pub(super) disconnect_code_buf: Option<String>,
    pub(super) disconnect_msg_buf: Option<String>,
    /// Preallocated message buffer for release-tail persistence queue saturation (recycled if returned).
    pub(super) sat_msg_buf: Option<String>,
    pub(super) hooks: PersistTestHooks,
}

/// True when `armd-control` itself permanently or currently holds another strong reference to
/// `ack.state` inside `core.safety`, proving that dropping `ack` on `armd-control` cannot be
/// the final `Arc` drop (single-thread guaranteed, zero race with `armd-dispatch`).
#[inline]
pub(super) fn is_owner_retained_state(ack: &EstopAck, core: &SupervisorInner) -> bool {
    !matches!(*ack.state, SafetyState::Fault(_))
        || std::ptr::eq(Arc::as_ptr(&ack.state), core.safety.state() as *const SafetyState)
}

/// RAII allocation-counting window for one whole release or one sub-release wake.
///
/// Declared FIRST in its lexical scope so Rust drops it LAST — strictly after all locals
/// (including `TickSample`, `ReleaseGuard`, reply/ack drains, and tail probes) are destroyed —
/// and updates `ExecutorStats`'s cumulative counters outside the droppable diagnostic ring before
/// Release-incrementing `completed_releases` / `completed_wakes`.
pub(super) struct WholeReleaseAllocGuard<'a> {
    pub(super) stats: &'a ExecutorStats,
    pub(super) start: crate::diagnostics::alloc::AllocCounts,
    pub(super) is_wake: bool,
}

impl<'a> WholeReleaseAllocGuard<'a> {
    #[inline]
    pub(super) fn enter(stats: &'a ExecutorStats, is_wake: bool) -> Self {
        Self {
            stats,
            start: crate::diagnostics::alloc::snapshot_counts(),
            is_wake,
        }
    }
}

impl Drop for WholeReleaseAllocGuard<'_> {
    #[inline]
    fn drop(&mut self) {
        let delta = crate::diagnostics::alloc::snapshot_counts().delta_since(self.start);
        if self.is_wake {
            if delta.total() > 0 {
                self.stats.wake_allocs.record(delta);
                self.stats.wake_alloc_calls.fetch_add(delta.total(), Ordering::AcqRel);
            }
            self.stats.completed_wakes.fetch_add(1, Ordering::Release);
        } else {
            if delta.total() > 0 {
                self.stats.release_allocs.record(delta);
            }
            // Note: `completed_releases` is Release-incremented at the single release-completion
            // point after Window 2, diagnostic enqueue, tail probe, and overrun accounting.
        }
    }
}

impl ControlState {
}
