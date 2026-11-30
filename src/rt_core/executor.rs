//! Synchronous RT executor owning one arm's [`ArmCore`] (`SupervisorInner`) and bus endpoint
//! (armd 1.6 RT stage 3, step 1).
//!
//! The executor runs on its own OS thread (`armd-control`) without a Tokio runtime handle:
//! it sleeps until absolute `CLOCK_MONOTONIC` releases (`clock_nanosleep` with `TIMER_ABSTIME`
//! on Linux), skips missed releases while preserving real elapsed `dt`, and executes each
//! release in exact order through [`super::ops::ReleaseEngine`]. Diagnostics, two-phase
//! gripper-calibration persistence, E-stop waiter resolution, and payload reclamation run off
//! the executor thread.

use std::any::Any;
use std::cell::Cell;
use std::collections::{HashMap, VecDeque};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle, Thread, ThreadId};
use std::time::{Duration, Instant};

use rtrb::{Consumer, Producer, RingBuffer};

#[allow(unused_imports)]
use super::{
    broker, budget, config_iface, ids, mailbox, ops, publish, recorder, reply_router,
    requests, rt_gate, safe_hold, sched, session, stream, urgent,
};
use super::broker::{BootId, Broker, Capacities, ClientId};
use super::config_iface::{ConfigAuthority, ConfigDomain, ConfigProposal, Reservation};
use super::ids::ArmId;
use super::mailbox::TargetWriter;
use super::ops::{
    CoreOps, PlanSlot, PlanningSnapshot, ReleaseEngine, SubReleaseBudget, SubReleaseWakeKind,
    MAX_SERVICE_WAKES, SUB_RELEASE_SHADOW_MARGIN,
};
use super::publish::{Snapshot, StateHub};
use super::sched::{MemoryLock, RtReadiness, RtSchedConfig};
use super::urgent::{
    urgent_stop_channel, RetiredStopPayloads, StopRequests, UrgentStop, UrgentStopClient,
    UrgentStopError, UrgentStopOutcome, URGENT_STOP_CAPACITY,
};
use crate::diagnostics::tick::{
    LockPhases, PostOverrunPhasesUs, ReleasePhasesUs, ThreadUsage, TickSample, UsageMark,
    RELEASE_FLAG_CLEAR_OK, RELEASE_FLAG_CLEAR_REFUSED, RELEASE_FLAG_ESTOP_APPLIED,
    RELEASE_FLAG_INJECT_ALLOC, RELEASE_FLAG_SAFETY_LATCH, RELEASE_FLAG_THERMAL_TRIP,
    RELEASE_FLAG_WATCHDOG_LATCH,
};
use crate::model::{ArmObservation, GripperPolicy, JawOpening};
use crate::safety::{
    ClearFaultError, FaultKind, SafetyError, SafetyLogEvent, SafetyState, FAULT_ARC_POOL_CAPACITY,
    FORMATTED_FAULT_ARC_POOL_CAPACITY, JOINT_LIMIT_ARC_POOL_CAPACITY, SAFETY_LOG_CAPACITY,
};
use crate::supervisor::{ArmError, PendingZeroCheckPersist, SupervisorInner};

/// Elapsed time above which a tick counts as late in the log (as in 1.5).
pub const LATE_LOG_AFTER: Duration = Duration::from_millis(80);

/// Capacity of the off-thread diagnostics ring (`TickSample`).
pub const DIAG_RING_CAPACITY: usize = 256;
/// Capacity of the pre-reserved 1-to-1 maintenance request/reply rings.
pub const MAINT_QUEUE_CAPACITY: usize = 16;
/// Capacity of the E-stop acknowledgement ring (`armd-control` -> `EstopRegistry`).
pub const ESTOP_ACK_CAPACITY: usize = 64;
/// Bounded capacity of the off-thread fault-state `Arc<SafetyState>` reclamation ring.
pub const RECLAIM_STATE_CAPACITY: usize = 64;
/// Bounded capacity of the off-thread retired `ActiveTrajectory` reclamation ring.
pub const RECLAIM_TRAJ_CAPACITY: usize = 8;
/// Capacity of the persistence reply ring (`armd-control` -> `armd-persist` / `OffThreadSinks`).
/// Strictly carries 1-to-1 `PersistCmd` replies (never unsolicited job reclamation).
pub const PERSIST_REP_CAPACITY: usize = 8;
/// Lock-free SPSC capacity for off-thread reclamation (runtime rejected persistence jobs,
/// deferred `legacy_j6` warnings, and clean-exit overflow payloads when consumer rings stay full).
/// Sized strictly >= `17 maint + 6 persist + 12 runtime jobs/logs + 64 pending_estop_acks + 64 retired states + 64 retired stops + 8 retired trajectories + 4 retired zero-check contexts`.
const OFFLOAD_RECLAIM_CAPACITY: usize = MAINT_QUEUE_CAPACITY
    + 1
    + 6
    + 12
    + ESTOP_ACK_CAPACITY
    + RECLAIM_STATE_CAPACITY
    + URGENT_STOP_CAPACITY
    + RECLAIM_TRAJ_CAPACITY
    + 4
    + 2;

mod owner;
pub(crate) mod driver_release;
pub use owner::{check_adapter_tx_grant, executor_admission, AdapterStatus, AdmissionRefusal, ADAPTER_STATUS};
#[cfg(unix)]
pub use owner::StartupDeviceLock;
pub use owner::{
    check_executor_profile_eligibility, is_executor_qualified_follower, resolve_startup_owner,
    validate_startup_owner, OwnerSource, RequestedRtOwner, ResolvedStartupOwner, RtOwner, StartupOwnerSource,
};

mod stats;
pub use stats::{AtomicAllocCounters, ExecutorStats, MonotonicStatsSnapshot};
mod maintenance;
pub use maintenance::{BaselineIdentity, BaselineTakeReply, MaintenanceOp, MaintenanceResult, OwnerError};
pub(crate) use maintenance::MaintClient;
use maintenance::{MaintReply, MaintRequest};
#[cfg(test)]
use maintenance::{MaintClientInner, MaintWaiter};
mod estop;
pub use estop::EstopAck;
pub(crate) use estop::{EstopRegistry, EstopWait};
// Kept reachable at the pre-split path `crate::rt_core::executor::ESTOP_REGISTRY_CAPACITY`.
#[allow(unused_imports)]
pub(crate) use estop::ESTOP_REGISTRY_CAPACITY;
mod hooks;
pub use hooks::{ExecutorClock, ParkedAlloc, PersistTestHooks, TailAllocProbe};
mod sinks;
pub(crate) use sinks::{DiagAmend, OffThreadSinks};
use sinks::OffloadReclaim;
mod broker_dispatch;
mod lifecycle;
mod servo_dispatch;
mod handle;
mod startup;
pub(crate) mod start_state;
pub(crate) mod startup_restore;
pub use startup_restore::STARTUP_RESTORE_BUDGET;
mod teardown;
mod control_state;
mod control_persist;
mod persist_worker;
mod periodic;
pub use broker_dispatch::BrokerDispatchError;
pub(crate) use broker_dispatch::BrokerDispatcher;
use broker_dispatch::{truncate_rt_diagnostic, ZeroCheckContextStore, ZeroCheckStageError};
pub(crate) use lifecycle::{
    HandbackFailure, LifecycleControl, LC_OWNER_DISARMED_EXITED, LC_OWNER_HANDED_BACK,
    LC_OWNER_PROCESS_EXIT_DONE, LC_OWNER_SAFE_HOLD, LC_REQ_COMMIT_SHUTDOWN, LC_REQ_HANDBACK,
    LC_REQ_ORDINARY_STOP, LC_REQ_PROCESS_EXIT,
};
// Kept reachable at the pre-split path `crate::rt_core::executor::LC_REQ_NONE`.
#[allow(unused_imports)]
pub(crate) use lifecycle::LC_REQ_NONE;
use lifecycle::{
    join_or_detach_until, ControlExitState, PublishGate, RtExecutorShared, SerialDrainGuard,
    COMMIT_ACCEPTED, COMMIT_REFUSED, COMMIT_TIMED_OUT, DEFAULT_HANDBACK_PUBLISH_GATE_TIMEOUT,
    HB_HANDED_BACK, HB_SAFE_HOLD, HB_TIMED_OUT, RT_STATE_RUNNING,
};
pub(crate) use servo_dispatch::{
    ServoCommandOutcome, ServoCommandSubmitError, ServoCommandWaiter, ServoTargetDispatcher,
};
pub use servo_dispatch::{TargetWriterGuard, TargetWriterHandle};
use servo_dispatch::ServoStreamReplySink;
pub use handle::RtExecutorHandle;
pub(crate) use startup::{spawn_executor, SpawnExecutorError, StartupReadyPayload};
pub(crate) use startup::StartupGate;
#[cfg(feature = "testing")]
#[doc(hidden)]
pub use startup::StartupRaceHooks;
use startup::{push_offload_no_rt_free, StartupAbortGuard};
pub(crate) use teardown::{core_is_confirmed_disarmed, core_is_confirmed_disarmed_or_probe_until};
use teardown::{
    finalize_process_exit_or_retain_safe_hold, mark_control_exited, run_bounded_teardown_disable,
    run_executor_safe_hold, stop_and_join_persist_bounded, TeardownDisable,
};
pub use control_state::forward_deferred_safety_logs;
use control_state::{ControlState, WatchdogParkPlan, WholeReleaseAllocGuard};
use persist_worker::{spawn_persist_worker, PersistCmd, PersistPublishOutcome, PersistReply};
pub use periodic::{
    account_periodic_overrun_on_panic_exit, run_periodic, run_periodic_with_clock,
    run_periodic_with_deadline, run_periodic_with_deadline_and_clock, Releases,
};
use periodic::{mono_now_ns, sleep_until_ns, wait_for_next_release, WaitOutcome};
thread_local! {
    static IN_RT_RELEASE: Cell<bool> = const { Cell::new(false) };
    static ON_RT_CONTROL_THREAD: Cell<bool> = const { Cell::new(false) };
}

/// True while the current thread is inside an RT release or sub-release wake.
pub fn in_rt_release() -> bool {
    IN_RT_RELEASE.with(Cell::get)
}

/// True while the current thread is marked as the RT executor control thread
/// (`armd-control`), from thread entry to exit and independent of [`ReleaseGuard`].
pub fn on_rt_control_thread() -> bool {
    ON_RT_CONTROL_THREAD.with(Cell::get)
}

/// Panics if invoked while inside an RT release (asserted on Tokio / legacy lock entry paths).
pub fn assert_not_in_rt_release(site: &'static str) {
    assert!(
        !in_rt_release(),
        "forbidden Tokio or legacy supervisor lock entry during RT release at {site}"
    );
}

/// Panics if invoked on the RT executor control thread (asserted on legacy supervisor lock
/// entry and async poll paths, independent of [`ReleaseGuard`]).
pub fn assert_not_on_rt_control_thread(site: &'static str) {
    assert!(
        !on_rt_control_thread(),
        "forbidden legacy supervisor lock entry on RT control thread at {site}"
    );
}

/// RAII thread-local guard active during every RT executor release and sub-release wake.
pub struct ReleaseGuard(bool);

impl ReleaseGuard {
    pub fn enter() -> Self {
        Self(IN_RT_RELEASE.with(|flag| flag.replace(true)))
    }
}

impl Drop for ReleaseGuard {
    fn drop(&mut self) {
        IN_RT_RELEASE.with(|flag| flag.set(self.0));
    }
}

/// RAII thread-local guard marking the RT executor control thread (`armd-control`) from
/// thread entry to exit, independent of [`ReleaseGuard`].
///
/// Intentionally `!Send` and `!Sync` so the guard is always dropped on the thread it marked.
pub struct ControlThreadGuard {
    prev: bool,
    _not_send: std::marker::PhantomData<*mut ()>,
}

impl ControlThreadGuard {
    pub fn enter() -> Self {
        Self {
            prev: ON_RT_CONTROL_THREAD.with(|flag| flag.replace(true)),
            _not_send: std::marker::PhantomData,
        }
    }
}

impl Drop for ControlThreadGuard {
    fn drop(&mut self) {
        ON_RT_CONTROL_THREAD.with(|flag| flag.set(self.prev));
    }
}

/// What the executor thread does if a release panics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanicPolicy {
    /// Latch E-stop, flush logs, and terminate the daemon (production `armd` binary).
    AbortProcess,
    /// Latch E-stop, drain pending maintenance/E-stop waiters, and exit the thread cleanly (tests).
    StopExecutor,
}

/// Configuration for starting [`RtExecutor`].
#[derive(Debug, Clone)]
pub struct ExecutorConfig {
    pub period: Duration,
    pub boot: BootId,
    pub capacities: Capacities,
    pub rt_sched: RtSchedConfig,
    pub memory_lock: MemoryLock,
    pub alloc_timing: bool,
    pub panic_policy: PanicPolicy,
    pub apply_rt_sched: bool,
    /// Safety margin reserved before `release_deadline` so Window-2 sub-release wakes
    /// (sleep + poll) complete before `period - sub_release_margin` (`>= 4 ms` on SG2002).
    pub sub_release_margin: Duration,
}

impl ExecutorConfig {
    /// Deterministic test defaults: normal OS scheduling, no process exit on panic.
    pub fn for_tests(period: Duration) -> Self {
        Self {
            period,
            boot: BootId(1),
            capacities: Capacities::default(),
            rt_sched: RtSchedConfig::default(),
            memory_lock: MemoryLock::Skipped("test".into()),
            alloc_timing: false,
            panic_policy: PanicPolicy::StopExecutor,
            apply_rt_sched: false,
            sub_release_margin: SubReleaseBudget::default_margin_for_period(period),
        }
    }

    /// Overrides the Window-2 sub-release safety margin (`period - margin`).
    pub fn with_sub_release_margin(mut self, margin: Duration) -> Self {
        self.sub_release_margin = margin;
        self
    }
}












pub use super::reply_router::{
    AckCommitGuard, ConnectionReplySink, ConnectionSlotToken, ExternalDestinationPolicy,
    ExternalReplySink, ExternalSubmitError, ReplyRouterStats, WsWireAckTracker,
};
use super::reply_router::ActionReplyRouter;















#[allow(clippy::too_many_arguments)]
fn control_thread_main(
    core: Box<SupervisorInner>,
    engine: ReleaseEngine,
    cfg: ExecutorConfig,
    initial_generation: u64,
    stop_requests_init: super::urgent::StopRequests,
    closed_bitset_init: Arc<super::requests::actions::ClosedBitset>,
    startup_gate: StartupGate,
    control_stop: Arc<AtomicBool>,
    exited: Arc<AtomicBool>,
    control_exited_cv: Arc<(Mutex<ControlExitState>, Condvar)>,
    teardown_disable: Arc<TeardownDisable>,
    lifecycle: Arc<LifecycleControl>,
    internal_fault_lane: Arc<crate::panic_coord::InternalFaultLane>,
    stats: Arc<ExecutorStats>,
    control_sched: Arc<Mutex<Option<crate::diagnostics::tick::ControlThreadSched>>>,
    control_period_us: Arc<AtomicU64>,
    diag_tx: Producer<TickSample>,
    diag_amend_tx: Producer<DiagAmend>,
    maint_req_rx: Consumer<MaintRequest>,
    maint_rep_tx: Producer<MaintReply>,
    estop_ack_tx: Producer<EstopAck>,
    estop_overflow_gen: Arc<AtomicU64>,
    reclaim_state_tx: Producer<Arc<SafetyState>>,
    reclaim_stop_tx: Producer<RetiredStopPayloads>,
    reclaim_traj_tx: Producer<crate::motion::ActiveTrajectory>,
    reclaim_macro_tx: Producer<crate::macro_action::MacroRun>,
    #[cfg(feature = "policy-runtime")]
    reclaim_policy_tx: Producer<crate::policy_runtime::PolicyRun>,
    reclaim_return_rx: Consumer<Arc<SafetyState>>,
    safety_log_tx: Producer<SafetyLogEvent>,
    shutdown_hold_error: Arc<Mutex<Option<SafetyLogEvent>>>,
    persist_job_tx: Producer<PendingZeroCheckPersist>,
    persist_cmd_rx: Consumer<PersistCmd>,
    persist_rep_tx: Producer<PersistReply>,
    watchdog_plan_rx: Consumer<WatchdogParkPlan>,
    offload_reclaim_tx: Producer<OffloadReclaim>,
    persist_wake: Thread,
    persist_official_untouched: Arc<AtomicBool>,
    publish_timed_out_action: Arc<AtomicU64>,
    estop_state: Arc<crate::rt_core::urgent::EstopState>,
    hub: Arc<StateHub>,
    hooks: PersistTestHooks,
) {
    // Hold sole ownership of `core` and preallocated `safe_hold_bufs` OUTSIDE an outer
    // `catch_unwind` spanning the entire `armd-control` thread lifecycle (startup setup,
    // activation, main loop, release tail, and post-loop cleanup) so no unexpected unwind can
    // ever drop an energized or unconfirmed driver (Blocker 3).
    let mut core_slot: Option<Box<SupervisorInner>> = Some(core);
    let mut safe_hold_bufs_slot: Option<super::safe_hold::SafeHoldBuffers> = None;
    let mut abort_guard = StartupAbortGuard {
        settled: false,
        gate: startup_gate.clone(),
        estop_state: Arc::clone(&estop_state),
        exited: Arc::clone(&exited),
        hub: Arc::clone(&hub),
    };
    let outer_period = cfg.period;
    let outer_panic_policy = cfg.panic_policy;
    let outer_startup_gate = startup_gate.clone();
    let outer_control_stop = Arc::clone(&control_stop);
    let outer_exited = Arc::clone(&exited);
    let outer_control_exited_cv = Arc::clone(&control_exited_cv);
    let outer_teardown_disable = Arc::clone(&teardown_disable);
    let outer_lifecycle = Arc::clone(&lifecycle);
    let outer_internal_fault_lane = Arc::clone(&internal_fault_lane);
    let outer_estop_state = Arc::clone(&estop_state);
    let outer_hub = Arc::clone(&hub);
    let outer_hooks = hooks.clone();
    let outer_clock_hook = hooks.clock.clone();

    let outer_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        control_thread_main_inner(
            &mut core_slot,
            &mut safe_hold_bufs_slot,
            &mut abort_guard.settled,
            engine,
            cfg,
            initial_generation,
            stop_requests_init,
            closed_bitset_init,
            startup_gate,
            control_stop,
            exited,
            control_exited_cv,
            teardown_disable,
            lifecycle,
            internal_fault_lane,
            stats,
            control_sched,
            control_period_us,
            diag_tx,
            diag_amend_tx,
            maint_req_rx,
            maint_rep_tx,
            estop_ack_tx,
            estop_overflow_gen,
            reclaim_state_tx,
            reclaim_stop_tx,
            reclaim_traj_tx,
            reclaim_macro_tx,
            #[cfg(feature = "policy-runtime")]
            reclaim_policy_tx,
            reclaim_return_rx,
            safety_log_tx,
            shutdown_hold_error,
            persist_job_tx,
            persist_cmd_rx,
            persist_rep_tx,
            watchdog_plan_rx,
            offload_reclaim_tx,
            persist_wake,
            persist_official_untouched,
            publish_timed_out_action,
            estop_state,
            hub,
            hooks,
        );
    }));

    if outer_res.is_err() {
        outer_estop_state.request_and_latch();
        outer_internal_fault_lane.latch_control_safe_hold_fence();
        tracing::error!("RT executor thread hit outer unwind boundary; retaining driver ownership");
        if let Some(core) = core_slot.take() {
            let disarmed = core_is_confirmed_disarmed(&core);
            if !abort_guard.settled {
                if disarmed {
                    let _ = outer_startup_gate.try_settle_failed(SpawnExecutorError::Fatal(
                        "RT executor panicked during startup setup".into(),
                    ));
                } else {
                    let _ = outer_startup_gate.try_settle_failed(
                        SpawnExecutorError::FatalDetachedSafeHold {
                            msg: "RT executor panicked during startup setup (driver held in SAFE-HOLD)"
                                .into(),
                            safe_hold: Arc::clone(&outer_lifecycle.safe_hold),
                            control_stop: Arc::clone(&outer_control_stop),
                        },
                    );
                }
                abort_guard.settled = true;
            }
            if disarmed {
                outer_lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                drop(core);
                mark_control_exited(&outer_exited, &outer_control_exited_cv, &outer_hub);
                if !outer_lifecycle.safe_hold.progress.tripped() && matches!(outer_panic_policy, PanicPolicy::AbortProcess) {
                    crate::diagnostics::logwriter::flush_all(Duration::from_millis(500));
                    std::process::exit(1);
                }
            } else {
                let bufs = safe_hold_bufs_slot.take().or_else(|| {
                    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        let mut b = super::safe_hold::SafeHoldBuffers::from_config(
                            &core.config,
                            outer_period,
                        );
                        b.attach_stop_mirrors(
                            Arc::clone(&outer_estop_state),
                            Arc::clone(&core.estop_applied),
                            core.stop_requests.clone(),
                        );
                        b.mirror_from_core(&core);
                        b
                    }))
                    .ok()
                });
                if let Some(mut safe_hold_bufs) = bufs {
                    let mut fallback_core = Some(core);
                    let hold_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        run_executor_safe_hold(
                            &mut fallback_core,
                            &mut safe_hold_bufs,
                            &outer_lifecycle,
                            &outer_teardown_disable,
                            &outer_hooks,
                            &outer_estop_state,
                            &outer_internal_fault_lane,
                            &outer_exited,
                            &outer_control_exited_cv,
                            &outer_hub,
                            &outer_clock_hook,
                            &outer_control_stop,
                            super::safe_hold::SafeHoldReason::ControlPanic,
                        );
                    }));
                    if hold_res.is_err() {
                        if let Some(c) = fallback_core.take() {
                            std::mem::forget(c);
                        }
                    }
                } else {
                    // Even SAFE-HOLD buffer construction panicked: NEVER drop an energized core.
                    std::mem::forget(core);
                    outer_lifecycle
                        .safe_hold
                        .mark_active(super::safe_hold::SafeHoldReason::ControlPanic);
                    outer_lifecycle.set_owner_state(LC_OWNER_SAFE_HOLD);
                    loop {
                        thread::park();
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn control_thread_main_inner(
    core_slot: &mut Option<Box<SupervisorInner>>,
    safe_hold_bufs_slot: &mut Option<super::safe_hold::SafeHoldBuffers>,
    startup_settled: &mut bool,
    engine: ReleaseEngine,
    cfg: ExecutorConfig,
    initial_generation: u64,
    stop_requests_init: super::urgent::StopRequests,
    closed_bitset_init: Arc<super::requests::actions::ClosedBitset>,
    startup_gate: StartupGate,
    control_stop: Arc<AtomicBool>,
    exited: Arc<AtomicBool>,
    control_exited_cv: Arc<(Mutex<ControlExitState>, Condvar)>,
    teardown_disable: Arc<TeardownDisable>,
    lifecycle: Arc<LifecycleControl>,
    internal_fault_lane: Arc<crate::panic_coord::InternalFaultLane>,
    stats: Arc<ExecutorStats>,
    _control_sched: Arc<Mutex<Option<crate::diagnostics::tick::ControlThreadSched>>>,
    control_period_us: Arc<AtomicU64>,
    mut diag_tx: Producer<TickSample>,
    mut diag_amend_tx: Producer<DiagAmend>,
    maint_req_rx: Consumer<MaintRequest>,
    maint_rep_tx: Producer<MaintReply>,
    estop_ack_tx: Producer<EstopAck>,
    estop_overflow_gen: Arc<AtomicU64>,
    reclaim_state_tx: Producer<Arc<SafetyState>>,
    reclaim_stop_tx: Producer<RetiredStopPayloads>,
    reclaim_traj_tx: Producer<crate::motion::ActiveTrajectory>,
    reclaim_macro_tx: Producer<crate::macro_action::MacroRun>,
    #[cfg(feature = "policy-runtime")]
    reclaim_policy_tx: Producer<crate::policy_runtime::PolicyRun>,
    reclaim_return_rx: Consumer<Arc<SafetyState>>,
    safety_log_tx: Producer<SafetyLogEvent>,
    shutdown_hold_error: Arc<Mutex<Option<SafetyLogEvent>>>,
    persist_job_tx: Producer<PendingZeroCheckPersist>,
    persist_cmd_rx: Consumer<PersistCmd>,
    persist_rep_tx: Producer<PersistReply>,
    watchdog_plan_rx: Consumer<WatchdogParkPlan>,
    mut offload_reclaim_tx: Producer<OffloadReclaim>,
    persist_wake: Thread,
    persist_official_untouched: Arc<AtomicBool>,
    publish_timed_out_action: Arc<AtomicU64>,
    estop_state: Arc<crate::rt_core::urgent::EstopState>,
    hub: Arc<StateHub>,
    hooks: PersistTestHooks,
) {
    if hooks.panic_in_startup_setup {
        panic!("injected panic in executor startup setup");
    }

    // Preallocate SAFE-HOLD working buffers BEFORE any unwind boundary so control-thread panics
    // or energized teardown/startup timeouts transition to SAFE-HOLD with zero heap allocations.
    {
        let core_ref = core_slot.as_ref().expect("core owned at startup");
        let mut safe_hold_bufs =
            super::safe_hold::SafeHoldBuffers::from_config(&core_ref.config, cfg.period);
        safe_hold_bufs.attach_stop_mirrors(
            Arc::clone(&estop_state),
            Arc::clone(&core_ref.estop_applied),
            Some(stop_requests_init.clone()),
        );
        safe_hold_bufs.mirror_from_core(core_ref);
        *safe_hold_bufs_slot = Some(safe_hold_bufs);
    }
    let clock_hook_top = hooks.clock.clone();

    #[allow(clippy::large_enum_variant)]
    enum StartupStepOutcome {
        Ready {
            payload: Box<StartupReadyPayload>,
            back_obs: ArmObservation,
            mid_obs: ArmObservation,
        },
        Recoverable {
            unsupported_reason: Option<&'static str>,
            msg: String,
        },
        NonRecoverable {
            msg: String,
        },
        TimedOut,
        CancelledSilent,
        StartupHold(u64),
    }

    // Complete ALL driver preflight, executor routing, driver RT mode handoff, and private
    // staging INSIDE a single unwind boundary while retaining `core` and `safe_hold_bufs` outside
    // `catch_unwind`. Zero shared `hub`, `control_sched`, or `sched::set_readiness` mutation
    // occurs here — all shared publications commit atomically with `OWNER_EXECUTOR` on the
    // caller AFTER `StartupGate::try_settle_ready` wins (R5 Major 2 / M2).
    use super::writer_monitor::Phase;
    let progress = &lifecycle.safe_hold.progress;
    let init_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let core = core_slot.as_deref_mut().expect("core owned during startup init");
        if let Some(ref gate) = hooks.pause_in_startup_init {
            let (entered, lock, cv) = &**gate;
            entered.store(true, Ordering::Release);
            let mut open = lock.lock().unwrap_or_else(|e| e.into_inner());
            while !*open {
                open = cv.wait(open).unwrap_or_else(|e| e.into_inner());
            }
        }
        assert!(
            core.driver
                .as_ref()
                .is_none_or(crate::supervisor_lock::DriverSlot::is_exclusive),
            "RT executor must exclusively own driver without mutex"
        );
        if let Some(return_core) = hooks.fail_init {
            return if return_core {
                StartupStepOutcome::Recoverable {
                    unsupported_reason: None,
                    msg: "simulated executor init failure (recoverable)".into(),
                }
            } else {
                StartupStepOutcome::NonRecoverable {
                    msg: "simulated executor init failure (core lost)".into(),
                }
            };
        }
        let mut cached_pos = [None; crate::rt_core::mailbox::MAX_DOF];
        if let Some(ref d) = core.driver {
            let dof = core.config.dof.min(crate::rt_core::mailbox::MAX_DOF);
            let owner_grant = core.release_tx_budget_limit();
            let (cap_res, bounds, grant_check) = d
                .with_ref(|drv| {
                    for (i, slot) in cached_pos.iter_mut().take(dof).enumerate() {
                        *slot = drv.position_limits(i);
                    }
                    let adapter = drv.rt_ext();
                    (
                        drv.supports_rt_executor(),
                        adapter.map(|ext| ext.rt_io_bounds()),
                        adapter.map(|ext| owner::check_adapter_tx_grant(ext, owner_grant)),
                    )
                })
                .unwrap_or((Err("driver unavailable"), None, None));
            progress.set_driver_bounds(bounds);
            if progress.tripped() {
                return StartupStepOutcome::TimedOut;
            }
            if let Err(reason) = cap_res {
                return StartupStepOutcome::Recoverable {
                    unsupported_reason: Some(reason),
                    msg: format!("Cannot transfer ownership: {reason}"),
                };
            }
            if let Some(Err(owner::AdmissionRefusal::InsufficientTxGrant { granted, required })) = grant_check {
                return StartupStepOutcome::NonRecoverable {
                    msg: format!(
                        "RT executor configuration grants {granted} TX attempts per release, but the driver requires {required}. Set the per-release TX frame limit to at least {required}."
                    ),
                };
            }
        }
        if startup_gate.is_timed_out() {
            return StartupStepOutcome::TimedOut;
        }
        use start_state::{Commissioning, StartState};
        match start_state::commission(core, &startup_gate, progress, || {
            control_stop.load(Ordering::Acquire) || startup_gate.startup_cancelled()
        }) {
            Commissioning::CancelledSilent => return StartupStepOutcome::CancelledSilent,
            Commissioning::TimedOut => return StartupStepOutcome::TimedOut,
            Commissioning::Classified(survey) => match survey.state {
                StartState::Energized | StartState::Contradictory => {
                    return StartupStepOutcome::StartupHold(survey.hold_mask);
                }
                StartState::Disarmed => startup_gate.restore_timeout(core, progress),
                StartState::Faulted => core.startup_fault_status = Some(startup_gate.startup_status()),
                StartState::UncertainQualified => {}
                StartState::Unclassified | StartState::Silent => unreachable!(),
            },
        }
        if startup_gate.is_timed_out() || progress.tripped() {
            return StartupStepOutcome::TimedOut;
        }
        progress.enter(Phase::Staging);
        core.cached_driver_pos_limits = cached_pos;
        let staged_motion_cfg = Arc::new(
            super::requests::motion::MotionConfigSnapshot::from_supervisor(core),
        );
        core.set_boot_id(cfg.boot);
        core.attach_stop_requests(stop_requests_init);
        core.attach_closed_bitset(closed_bitset_init);
        let staged_prep_env = Arc::new(super::requests::actions::ActionPrepEnv::from_inner(core));
        core.rt_executor_owned = true;
        core.advance_owner_generation();
        core.schema_revision = core.schema_revision.saturating_add(1).max(1);
        let staged_schema = (core.schema_revision, Arc::new(core.schema()));
        core.before_publish_hook = hooks.before_publish.clone();
        core.safety.set_off_thread_reclaim(true);
        core.prewarm_rt_buffers();
        if let Some(drv) = core
            .driver
            .as_mut()
            .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
        {
            drv.set_rt_mode(true);
        }
        let (staged_obs_template, staged_front_obs, back_obs, mid_obs) =
            core.prewarm_rt_observation_spares();
        let pre_lease_gen = core.active_lease_gen_at(Instant::now());
        if pre_lease_gen != 0 && core.core.target_authority().stream.is_none() {
            core.authorize_servo_stream_for_committed_lease(pre_lease_gen);
        }

        let (staged_sched, staged_readiness) = if cfg.apply_rt_sched {
            let s = sched::apply_to_current_thread(&cfg.rt_sched, &cfg.memory_lock);
            if s.realtime {
                tracing::info!(
                    "RT executor running at SCHED_FIFO priority {}{}",
                    s.priority,
                    s.cpu.map(|c| format!(" on CPU {c}")).unwrap_or_default()
                );
            } else {
                tracing::warn!(
                    "RT executor real-time scheduling unavailable ({}); using normal scheduling, MIT tracking (when configured) refused",
                    s.errors.join("; ")
                );
            }
            let r = RtReadiness::from_sched(&s);
            (s, Some(r))
        } else {
            let s = sched::observe_current_thread(&cfg.memory_lock);
            (s, None)
        };
        if cfg.alloc_timing {
            crate::diagnostics::alloc::time_this_thread();
            stats.alloc_timing_enabled.store(true, Ordering::Release);
        }
        StartupStepOutcome::Ready {
            payload: Box::new(StartupReadyPayload {
                tid: thread::current().id(),
                staged_motion_cfg,
                staged_prep_env,
                staged_schema,
                staged_obs_template,
                staged_front_obs,
                staged_sched,
                staged_readiness,
            }),
            back_obs,
            mid_obs,
        }
    }));

    // Timeout-loser & non-recoverable startup cleanup (DRV-F1 / R5 Major 3):
    // NEVER probe-and-disable away from rest. Confirmed disarmed/driverless exits cleanly;
    // energized or unknown enable state retains sole `ExclusiveDriver` ownership in SAFE-HOLD.
    let teardown_timeout_loser =
        |core_slot: &mut Option<Box<SupervisorInner>>,
         safe_hold_bufs_slot: &mut Option<super::safe_hold::SafeHoldBuffers>,
         reason: super::safe_hold::SafeHoldReason| {
            let core_ref = core_slot.as_deref_mut().expect("core owned by timeout loser");
            core_ref.revoke_sessions_on_stop("STARTUP_TIMEOUT");
            if core_is_confirmed_disarmed(core_ref) {
                core_ref.flush_torque_shadow();
                lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                if let Some(mut c) = core_slot.take() {
                    c.shutdown_committed = true;
                    drop(c);
                }
                lifecycle.safe_hold.mark_exited();
                mark_control_exited(&exited, &control_exited_cv, &hub);
            } else {
                let safe_hold_bufs = safe_hold_bufs_slot.as_mut().expect("safe_hold_bufs initialized");
                run_executor_safe_hold(
                    core_slot,
                    safe_hold_bufs,
                    &lifecycle,
                    &teardown_disable,
                    &hooks,
                    &estop_state,
                    &internal_fault_lane,
                    &exited,
                    &control_exited_cv,
                    &hub,
                    &clock_hook_top,
                    &control_stop,
                    reason,
                );
            }
        };

    let (ready_payload, back_obs, mid_obs) = match init_res {
        Ok(StartupStepOutcome::Ready {
            payload,
            back_obs,
            mid_obs,
        }) => (payload, back_obs, mid_obs),
        Ok(StartupStepOutcome::Recoverable {
            unsupported_reason,
            msg,
        }) => {
            let mut taken = core_slot.take().expect("core owned for recoverable return");
            taken.zero_check_stream_tx = None;
            if let Some(rejected_core) = startup_gate.try_settle_failed(
                SpawnExecutorError::Recoverable {
                    core: taken,
                    unsupported_reason,
                    msg,
                },
            ) {
                *core_slot = Some(rejected_core);
                *startup_settled = true;
                teardown_timeout_loser(
                    core_slot,
                    safe_hold_bufs_slot,
                    super::safe_hold::SafeHoldReason::StartupTimeoutLoser,
                );
            } else {
                *startup_settled = true;
                lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                mark_control_exited(&exited, &control_exited_cv, &hub);
            }
            return;
        }
        Ok(StartupStepOutcome::CancelledSilent) => {
            lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
            if let Some(mut core) = core_slot.take() {
                core.shutdown_committed = true;
                drop(core);
            }
            lifecycle.safe_hold.mark_exited();
            startup_gate.startup_status().complete_silent_startup_cancel();
            let _ = startup_gate.try_settle_failed(SpawnExecutorError::Fatal(
                "Startup cancelled while the motor bus was silent".into(),
            ));
            *startup_settled = true;
            mark_control_exited(&exited, &control_exited_cv, &hub);
            return;
        }
        Ok(StartupStepOutcome::StartupHold(mask)) => {
            let reason = super::safe_hold::SafeHoldReason::StartupEnergized;
            let buffers = safe_hold_bufs_slot.as_mut().expect("SAFE-HOLD buffers initialized");
            buffers.restrict_startup_hold(&lifecycle.safe_hold, mask);
            estop_state.latch();
            internal_fault_lane.latch_control_safe_hold_fence();
            lifecycle.safe_hold.mark_active(reason);
            let _ = startup_gate.try_settle_failed(SpawnExecutorError::FatalDetachedSafeHold {
                msg: "Startup torque state requires SAFE-HOLD".into(),
                safe_hold: lifecycle.safe_hold.clone(),
                control_stop: control_stop.clone(),
            });
            *startup_settled = true;
            run_executor_safe_hold(
                core_slot,
                buffers,
                &lifecycle,
                &teardown_disable,
                &hooks,
                &estop_state,
                &internal_fault_lane,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook_top,
                &control_stop,
                reason,
            );
            return;
        }
        Ok(StartupStepOutcome::TimedOut) => {
            if progress.tripped() {
                let _ = startup_gate.try_settle_failed(SpawnExecutorError::FatalDetachedSafeHold {
                    msg: "RT executor startup writer stalled".into(),
                    safe_hold: lifecycle.safe_hold.clone(),
                    control_stop: control_stop.clone(),
                });
            }
            *startup_settled = true;
            teardown_timeout_loser(
                core_slot,
                safe_hold_bufs_slot,
                super::safe_hold::SafeHoldReason::StartupTimeoutLoser,
            );
            return;
        }
        Ok(StartupStepOutcome::NonRecoverable { msg }) => {
            if core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
                let _ = startup_gate.try_settle_failed(SpawnExecutorError::Fatal(msg));
                *startup_settled = true;
                lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                if let Some(mut c) = core_slot.take() {
                    c.shutdown_committed = true;
                    drop(c);
                }
                mark_control_exited(&exited, &control_exited_cv, &hub);
            } else {
                let _ = startup_gate.try_settle_failed(
                    SpawnExecutorError::FatalDetachedSafeHold {
                        msg,
                        safe_hold: Arc::clone(&lifecycle.safe_hold),
                        control_stop: Arc::clone(&control_stop),
                    },
                );
                *startup_settled = true;
                teardown_timeout_loser(
                    core_slot,
                    safe_hold_bufs_slot,
                    super::safe_hold::SafeHoldReason::StartupTimeoutLoser,
                );
            }
            return;
        }
        Err(err) => {
            push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Probe(err));
            estop_state.latch();
            internal_fault_lane.latch_control_safe_hold_fence();
            tracing::error!("RT executor thread panicked during startup initialization");
            if core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
                let _ = startup_gate.try_settle_failed(SpawnExecutorError::Fatal(
                    "RT executor panicked during startup initialization".into(),
                ));
                *startup_settled = true;
                lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
                if let Some(mut c) = core_slot.take() {
                    c.shutdown_committed = true;
                    drop(c);
                }
                mark_control_exited(&exited, &control_exited_cv, &hub);
                if !progress.tripped() && matches!(cfg.panic_policy, PanicPolicy::AbortProcess) {
                    crate::diagnostics::logwriter::flush_all(Duration::from_millis(500));
                    std::process::exit(1);
                }
            } else {
                let _ = startup_gate.try_settle_failed(
                    SpawnExecutorError::FatalDetachedSafeHold {
                        msg: "RT executor panicked during startup initialization (driver held in SAFE-HOLD)".into(),
                        safe_hold: Arc::clone(&lifecycle.safe_hold),
                        control_stop: Arc::clone(&control_stop),
                    },
                );
                *startup_settled = true;
                teardown_timeout_loser(
                    core_slot,
                    safe_hold_bufs_slot,
                    super::safe_hold::SafeHoldReason::ControlPanic,
                );
            }
            return;
        }
    };

    let activated = startup_gate.try_settle_ready(ready_payload).is_ok()
        && startup_gate.wait_activation();
    if !activated || progress.tripped() {
        *startup_settled = true;
        // Caller timed out or failed activation before `OWNER_EXECUTOR` was published:
        // retire warmed observations off-thread (0 RT frees) and keep energized/unknown driver in SAFE-HOLD.
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Observation(back_obs));
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Observation(mid_obs));
        teardown_timeout_loser(
            core_slot,
            safe_hold_bufs_slot,
            super::safe_hold::SafeHoldReason::StartupTimeoutLoser,
        );
        return;
    }
    progress.enter(Phase::Staging);
    *startup_settled = true;

    // Activation succeeded: install private producer observation slots without allocating/freeing
    // on `armd-control` (retiring any already-warmed unused slots off-thread).
    let (unused_back, unused_mid) = core_slot
        .as_deref_mut()
        .expect("core owned after activation")
        .core
        .install_prewarmed_producer_slots(back_obs, mid_obs);
    if let Some(obs) = unused_back {
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Observation(obs));
    }
    if let Some(obs) = unused_mid {
        push_offload_no_rt_free(&mut offload_reclaim_tx, OffloadReclaim::Observation(obs));
    }

    let mut engine = engine;
    let stop_requests = engine.stop_requests().clone();
    let mut state = ControlState {
        shutdown_committed: false,
        control_stop: Arc::clone(&control_stop),
        lifecycle: Arc::clone(&lifecycle),
        stop_requests,
        estop_ack_tx,
        estop_overflow_gen,
        reclaim_state_tx,
        reclaim_stop_tx,
        reclaim_traj_tx,
        reclaim_macro_tx,
        #[cfg(feature = "policy-runtime")]
        reclaim_policy_tx,
        reclaim_return_rx,
        safety_log_tx,
        shutdown_hold_error,
        stats: Arc::clone(&stats),
        maint_req_rx,
        maint_rep_tx,
        pending_maint_reply: None,
        persist_job_tx,
        persist_cmd_rx,
        persist_rep_tx,
        watchdog_plan_rx,
        last_woken_watchdog_park: None,
        pending_persist_reply: None,
        retained_persist_job: None,
        offload_reclaim_tx,
        persist_wake,
        persist_granted: None,
        persist_awaiting_publish: None,
        persist_official_untouched,
        publish_timed_out_action,
        next_persist_req: 0,
        disconnect_code_buf: Some(String::with_capacity(64)),
        disconnect_msg_buf: Some(String::with_capacity(160)),
        sat_msg_buf: Some(String::with_capacity(160)),
        hooks,
    };

    let clock_hook = state.hooks.clock.clone();
    let now_inst = || -> Instant {
        clock_hook.as_ref().map_or_else(Instant::now, |c| c.now())
    };
    let now_ns_fn = || -> u64 {
        clock_hook.as_ref().map_or_else(mono_now_ns, |c| c.now_ns())
    };
    let sleep_until = |target_ns: u64| -> bool {
        if let Some(c) = clock_hook.as_ref() {
            c.sleep_until_ns(target_ns, &control_stop)
        } else {
            sleep_until_ns(target_ns, &control_stop, &stats)
        }
    };
    let stop_bound_ns = || -> u64 {
        if clock_hook.is_none() {
            stats.stop_requested_mono_ns.load(Ordering::Acquire)
        } else {
            0
        }
    };
    let sleep_dur = |d: Duration| {
        if let Some(c) = clock_hook.as_ref() {
            c.sleep(d, &control_stop);
        } else {
            thread::sleep(d);
        }
    };

    struct LoopActiveGuard<'a>(&'a ExecutorStats);
    impl Drop for LoopActiveGuard<'_> {
        fn drop(&mut self) {
            self.0.finalize_loop_exit(0);
        }
    }
    progress.enter(Phase::Release);
    stats.mark_loop_active();
    let _loop_active = LoopActiveGuard(&stats);

    let mut releases = Releases::start_at(now_ns_fn(), cfg.period);
    let mut last_release_start = now_inst();
    let mut publish_gen = initial_generation;
    let mut panicked = false;
    let mut session_uncertain_safe_hold = false;
    let mut post_output_failed = false;
    {
        let core = core_slot.as_deref_mut().expect("core owned during control loop");
        let safe_hold_bufs = safe_hold_bufs_slot
            .as_mut()
            .expect("safe_hold_bufs preallocated before control loop");
        let mut ran_any_release = false;
        let mut stopped_cleanly = true;

        // Compile-time check: only `Copy` state crosses from Window 1 (whole release) into Window 2
        // (sub-release wakes) and the single release-completion point, ensuring zero uncounted destruction.
        const _: () = {
            const fn assert_copy<T: Copy>() {}
            assert_copy::<(TickSample, u64, (super::ops::ReleaseReport, Instant, u64, SubReleaseBudget))>();
        };

        loop {
        let scheduled_ns = match wait_for_next_release(
            &control_stop,
            &mut releases,
            &stats,
            ran_any_release,
            &now_ns_fn,
            &stop_bound_ns,
            &sleep_until,
            &sleep_dur,
        ) {
            WaitOutcome::Wake { scheduled_ns } => scheduled_ns,
            WaitOutcome::Stop { stopped_cleanly: clean } => {
                stopped_cleanly = clean;
                break;
            }
        };
        progress.enter(Phase::Release);
        if progress.tripped() {
            break;
        }
        ran_any_release = true;

        // Sample actual wake time FIRST — right after sleep returns and stop check,
        // strictly before allocation bookkeeping (`WholeReleaseAllocGuard`) and `UsageMark::now()`
        // (matching `run_periodic_with_clock`).
        let actual_ns = now_ns_fn();
        let release_start = now_inst();
        let wake_lateness_ns = actual_ns.saturating_sub(scheduled_ns);
        let wake_lateness_us = crate::diagnostics::tick::ns_to_us_u32(wake_lateness_ns);
        stats.mark_release_started();
        let wake_skipped;
        let step_num;

        // ---- Window 1: Whole release (disjoint from sub-release wakes) ----
        let release_res = {
            // Declared FIRST -> drops LAST, after catch_unwind and ALL release locals drop!
            let _alloc_scope = WholeReleaseAllocGuard::enter(&stats, false);
            let usage_start = UsageMark::now();
            wake_skipped = releases.advance(actual_ns);
            let elapsed = release_start.saturating_duration_since(last_release_start);
            last_release_start = release_start;
            if elapsed > LATE_LOG_AFTER {
                stats.last_late_us.store(elapsed.as_micros() as u64, Ordering::Relaxed);
                stats.late.fetch_add(1, Ordering::Release);
            }
            step_num = stats.steps.fetch_add(1, Ordering::Relaxed) + 1;
            let dt = elapsed.as_secs_f64();
            let next_release_ns = releases.next_ns();
            let remaining_ns = next_release_ns.saturating_sub(now_ns_fn());
            let release_deadline = now_inst() + Duration::from_nanos(remaining_ns);
            publish_gen += 1;

            std::panic::catch_unwind(std::panic::AssertUnwindSafe(
                || -> Option<(
                    TickSample,
                    Instant,
                    u64,
                    u64,
                    u64,
                    (super::ops::ReleaseReport, Instant, u64, SubReleaseBudget),
                )> {
                    let _guard = ReleaseGuard::enter();
                    assert!(
                        tokio::runtime::Handle::try_current().is_err(),
                        "RT executor thread must never enter a Tokio runtime during a release"
                    );
                    if state.hooks.panic_on_release == Some(step_num) {
                        panic!("simulated RT executor panic on release {step_num}");
                    }
                    if let Some(delay) = state
                        .hooks
                        .release_delay_once
                        .as_ref()
                        .and_then(|d| d.lock().ok().and_then(|mut g| g.take()))
                    {
                        sleep_dur(delay);
                    }
                    let _ = crate::diagnostics::alloc::take();
                    let body_start = now_inst();
                    let latch_count_before = core.safety.latch_count();
                    let kinds_before = core.safety.latched_fault_kinds();
                    let estop_applied_before = core.applied_estop_count;
                    let mut release_flags: u32 = 0;
                    let mut maint_req_id: u64 = 0;
                    core.defer_zero_check_persist = true;
                    core.persist_capacity_available = !state.persist_job_tx.is_abandoned()
                        && state.persist_job_tx.slots() > 0
                        && !state.offload_reclaim_tx.is_full()
                        && state.retained_persist_job.is_none();
                    let mut injected_job_probe: Option<Box<dyn Any + Send>> = None;
                    if core.pending_zero_check_persist.is_none()
                        && state.retained_persist_job.is_none()
                    {
                        if let Some((injected, probe)) = state
                            .hooks
                            .inject_pending_persist_job_once
                            .as_ref()
                            .and_then(|slot| slot.lock().ok().and_then(|mut g| g.take()))
                        {
                            if core.zero_check_persisting.is_none()
                                && core
                                    .last_action
                                    .as_ref()
                                    .is_some_and(|a| a.id == injected.action_id && a.is_running())
                            {
                                core.zero_check_persisting = Some(injected.action_id);
                            }
                            core.pending_zero_check_persist = Some(injected);
                            injected_job_probe = probe;
                        }
                    }
                    core.begin_tick_phases(body_start);
                    core.service_internal_fault_lane();

                    let report = engine.step_with_pre_commit_budget(
                        &mut *core,
                        now_inst,
                        dt,
                        release_deadline,
                        publish_gen,
                        |core, ctx, release_budget| {
                            // A watchdog claim fences this writer before the monitor publishes
                            // the admission fence. A shutdown request also skips queued work.
                            // Other internal faults still need maintenance
                            // replies while their existing recovery sequence runs.
                            if progress.tripped() || control_stop.load(Ordering::Acquire) {
                                return true;
                            }
                            // Run persistence reconciliation and at most one bounded maintenance op
                            // strictly AFTER Step 2 fresh feedback intake and strictly BEFORE Step 3
                            // commit, Step 5 output, and Step 6 publication. Hold E-stop acknowledgements
                            // in `core.pending_estop_acks` (keeping their `Arc<SafetyState>` alive) and
                            // deliver them ONLY after Step 6 publishes the corresponding snapshot.
                            state.service_persistence(core, ctx);
                            state.service_watchdog_park_plan(core);
                            if progress.tripped() || control_stop.load(Ordering::Acquire) {
                                return true;
                            }
                            state.service_one_maintenance(
                                core,
                                ctx,
                                release_budget,
                                step_num,
                                &mut release_flags,
                                &mut maint_req_id,
                            );
                            if !progress.tripped() && !control_stop.load(Ordering::Acquire) && !core.internal_fault_lane.is_fenced() {
                                core.service_sessions_release_with_budget(ctx, release_budget, &now_inst);
                            }
                            control_stop.load(Ordering::Acquire)
                                || progress.tripped()
                                || core.sessions.is_safe_hold_requested()
                        },
                    );
                    let session_safe_hold = core.sessions.is_safe_hold_requested();
                    if control_stop.load(Ordering::Acquire) || session_safe_hold {
                        if let Some(crate::supervisor::ZeroCheckStreamEvent::Persist {
                            action_id,
                            persist_ctx_id,
                            ..
                        }) = core.pending_zero_check_stream_persist.take()
                        {
                            if core.zero_check_persisting == Some(action_id) {
                                core.zero_check_persisting = None;
                            }
                            if core
                                .zero_check_persisting_grant
                                .is_some_and(|(gid, _)| gid == action_id)
                            {
                                core.zero_check_persisting_grant = None;
                            }
                            ControlState::fail_zero_check_inline_only(
                                core,
                                action_id,
                                "Persistence aborted on stop",
                            );
                            core.discard_zero_check_ctx_id_rt(persist_ctx_id);
                            ControlState::settle_zero_check_session_on_persist_end(
                                core,
                                action_id,
                                false,
                                "PERSIST_FAILED",
                                now_inst(),
                            );
                        }
                        let (_, captured_any) = core.capture_edge_terminals(core.now_s(), None);
                        let session_terms = core.flush_published_session_terminals();
                        if let Some(p) = injected_job_probe.take() {
                            if state.offload_reclaim_tx.push(OffloadReclaim::Probe(p)).is_ok() {
                                core.core.hub().wake();
                            }
                        }
                        state.flush_pending_maint_reply(core);
                        state.emit_estop_ack_if_advanced(core);
                        state.drain_retired_states(core, now_inst());
                        core.flush_torque_shadow();
                        if captured_any
                            || session_terms > 0
                            || engine.take_urgent_replies_flushed()
                            || engine.take_lifecycle_replies_flushed()
                            || engine.take_servo_closes_flushed()
                        {
                            hub.wake();
                        }
                        return None;
                    }
                    let (phases, _body_end) = core.take_tick_phases();
                    core.defer_zero_check_persist = false;
                    if let Some(p) = core.watchdog_park_pending.filter(|p| !p.waiting_mit_handback) {
                        let key = (p.generation, p.attempt);
                        if state.last_woken_watchdog_park != Some(key) {
                            state.last_woken_watchdog_park = Some(key);
                            state.persist_wake.unpark();
                        }
                    } else {
                        state.last_woken_watchdog_park = None;
                    }
                    if let Some(mut job) = core.pending_zero_check_persist.take() {
                        job.stop_gen = state.stop_requests.current();
                        match state.persist_job_tx.push(job) {
                            Ok(()) => {
                                state.persist_wake.unpark();
                                if let Some(p) = injected_job_probe.take() {
                                    if state.offload_reclaim_tx.push(OffloadReclaim::Probe(p)).is_ok() {
                                        core.core.hub().wake();
                                    }
                                }
                            }
                            Err(rtrb::PushError::Full(job)) => {
                                state.reject_saturated_persist_job(core, job, injected_job_probe.take());
                                let (_, captured_any) = core.capture_edge_terminals(core.now_s(), None);
                                if captured_any {
                                    hub.wake();
                                }
                            }
                        }
                    }
                    if let Some(ev) = core.pending_zero_check_stream_persist.take() {
                        if let crate::supervisor::ZeroCheckStreamEvent::Persist {
                            action_id,
                            persist_ctx_id,
                            ..
                        } = ev
                        {
                            let inject_fail = state
                                .hooks
                                .fail_zero_check_stream_push_once
                                .as_ref()
                                .is_some_and(|f| f.swap(false, Ordering::AcqRel));
                            let pushed = if inject_fail {
                                Err(super::stream::StreamPushError::Full)
                            } else if let Some(tx) = core.zero_check_stream_tx.as_mut() {
                                tx.try_push(ev)
                            } else {
                                Err(super::stream::StreamPushError::Closed)
                            };
                            match pushed {
                                Ok(_) => {
                                    state.persist_wake.unpark();
                                }
                                Err(_) => {
                                    if core.zero_check_persisting == Some(action_id) {
                                        core.zero_check_persisting = None;
                                    }
                                    if core
                                        .zero_check_persisting_grant
                                        .is_some_and(|(gid, _)| gid == action_id)
                                    {
                                        core.zero_check_persisting_grant = None;
                                    }
                                    const SAT_MSG: &str = "Persistence queue saturated";
                                    if state.offload_reclaim_tx.slots() >= 2 {
                                        if let Some(buf) = state.sat_msg_buf.take() {
                                            let (_, old_msg) = core.finish_zero_check_action_in_place(
                                                action_id,
                                                "failed",
                                                "PERSIST_FAILED",
                                                SAT_MSG,
                                                None,
                                                Some(buf),
                                            );
                                            if let Some(m) = old_msg {
                                                if m.capacity() >= SAT_MSG.len() {
                                                    state.sat_msg_buf = Some(m);
                                                } else {
                                                    let _ = state
                                                        .offload_reclaim_tx
                                                        .push(OffloadReclaim::Buf(m));
                                                }
                                            }
                                        } else {
                                            ControlState::fail_zero_check_inline_only(
                                                core,
                                                action_id,
                                                SAT_MSG,
                                            );
                                        }
                                    } else {
                                        ControlState::fail_zero_check_inline_only(
                                            core,
                                            action_id,
                                            SAT_MSG,
                                        );
                                    }
                                    core.discard_zero_check_ctx_id_rt(persist_ctx_id);
                                    ControlState::settle_zero_check_session_on_persist_end(
                                        core,
                                        action_id,
                                        false,
                                        "PERSIST_FAILED",
                                        now_inst(),
                                    );
                                    let (_, captured_any) =
                                        core.capture_edge_terminals(core.now_s(), None);
                                    let session_terms = core.flush_published_session_terminals();
                                    if captured_any || session_terms > 0 {
                                        hub.wake();
                                    }
                                }
                            }
                        }
                    }
                    if let Some(zc) = core.pending_legacy_j6_log.take() {
                        if state.offload_reclaim_tx.push(OffloadReclaim::LogLegacyJ6(zc)).is_ok() {
                            core.core.hub().wake();
                        }
                    }
                    // Publish safety/E-stop release_seq markers BEFORE waking maintenance or E-stop
                    // callers so Acquire loads after `trigger_e_stop_checked` / `clear_fault` always
                    // observe the tagged release sequence without racing `armd-control`.
                    let kinds_after = core.safety.latched_fault_kinds();
                    let newly_set_kinds = kinds_after & !kinds_before;
                    if core.safety.latch_count() != latch_count_before || newly_set_kinds != 0 {
                        release_flags |= RELEASE_FLAG_SAFETY_LATCH;
                        if (newly_set_kinds & FaultKind::ThermalTrip.bit()) != 0 {
                            release_flags |= RELEASE_FLAG_THERMAL_TRIP;
                        }
                        if (newly_set_kinds & FaultKind::WatchdogTimeout.bit()) != 0 {
                            release_flags |= RELEASE_FLAG_WATCHDOG_LATCH;
                        }
                        stats.last_fault_latch_release_seq.store(step_num, Ordering::Release);
                    }
                    if core.applied_estop_count > estop_applied_before {
                        release_flags |= RELEASE_FLAG_ESTOP_APPLIED;
                        stats.last_estop_release_seq.store(step_num, Ordering::Release);
                    }
                    if let Some((armed, slot)) = state.hooks.inject_release_alloc_once.as_deref() {
                        if armed.load(Ordering::Acquire) {
                            let ptr = Box::into_raw(Box::new(0xB3_u64));
                            slot.store(ptr, Ordering::Release);
                            release_flags |= RELEASE_FLAG_INJECT_ALLOC;
                            stats.last_inject_alloc_release_seq.store(step_num, Ordering::Release);
                            armed.store(false, Ordering::Release);
                        }
                    }
                    // Deliver the pre-commit maintenance reply strictly AFTER Step 6 publication, then
                    // drain any E-stop acks / retired states produced during Steps 3-7.
                    let ack_t0 = now_inst();
                    state.flush_pending_maint_reply(core);
                    state.emit_estop_ack_if_advanced(core);
                    state.drain_retired_states(core, now_inst());
                    let phase_ack_flush = crate::diagnostics::tick::us(
                        now_inst().saturating_duration_since(ack_t0),
                    );
                    let control_hz = core.config.control_frequency_hz;
                    let done = now_inst();
                    let alloc_t0 = now_inst();
                    let allocs = crate::diagnostics::alloc::take();
                    let phase_alloc_read = crate::diagnostics::tick::us(
                        now_inst().saturating_duration_since(alloc_t0),
                    );
                    let usage_done = UsageMark::now();
                    let (mid_nvcsw, mid_nivcsw) = match core.take_mid_csw_start() {
                        Some(m) => crate::diagnostics::tick::mid_csw_delta(&m, &usage_done),
                        None => (0, 0),
                    };
                    control_period_us.store((1e6 / f64::from(control_hz.max(1))) as u64, Ordering::Relaxed);

                    let sample = TickSample {
                        tick_us: crate::diagnostics::tick::us(done.saturating_duration_since(release_start)),
                        release_us: 0, // Stamped once at the single release-completion point.
                        wait_us: 0,
                        lock_us: crate::diagnostics::tick::us(done.saturating_duration_since(body_start)),
                        post_us: 0,
                        period_us: if dt.is_finite() && dt >= 0.0 {
                            crate::diagnostics::tick::us(Duration::from_secs_f64(dt.min(4.0e3)))
                        } else {
                            0
                        },
                        wake_lateness_us,
                        reader_hold_us: 0,
                        writer_hold_us: 0,
                        reader_acquire_us: 0,
                        writer_acquire_us: 0,
                        stats_wait_us: 0,
                        phases: LockPhases {
                            pre_us: crate::diagnostics::tick::us(body_start.saturating_duration_since(release_start)),
                            rx_us: phases[0],
                            control_us: phases[1],
                            tx_us: phases[2],
                            finish_us: phases[3],
                            obs_us: phases[4],
                            publish_us: core.take_publish_only_us(),
                        },
                        phases_us: ReleasePhasesUs {
                            alloc_read: phase_alloc_read,
                            ack_flush: phase_ack_flush,
                            terminal: core.take_phase_terminal_us(),
                            ..ReleasePhasesUs::default()
                        },
                        post_phases_us: None,
                        post_cpu_us: None,
                        usage: ThreadUsage {
                            mid_nvcsw,
                            mid_nivcsw,
                            lock_alloc_calls: allocs.calls.min(u64::from(u32::MAX)) as u32,
                            lock_alloc_us: (allocs.total_ns / 1000).min(u64::from(u32::MAX)) as u32,
                            lock_alloc_max_us: (allocs.max_ns / 1000).min(u64::from(u32::MAX)) as u32,
                            ..crate::diagnostics::tick::thread_usage(&usage_start, &usage_start, &usage_done)
                        },
                        waited_for: None,
                        longest_hold: None,
                        torque_step: None,
                        late: !dt.is_finite() || dt > 2.0 / f64::from(control_hz.max(1)),
                        release_seq: step_num,
                        safety_epoch: core.safety.epoch_id(),
                        maint_req_id,
                        release_flags,
                    };
                    let post_t0 = now_inst();
                    let step_return_ns = now_ns_fn();
                    let post_cpu_start_ns = usage_done.cpu_ns();
                    // Wake dispatcher immediately after Window 1 publication/drain work (preserving
                    // pre-Window-2 service latency for observations, acks, and safety logs).
                    let _ = core.flush_published_session_terminals();
                    hub.wake();
                    let release_period_ns = next_release_ns.saturating_sub(scheduled_ns).max(1);
                    let optional_margin = crate::driver::OPTIONAL_WORK_RELEASE_MARGIN
                        .min(Duration::from_nanos(release_period_ns / 2));
                    let shadow_urgent = release_flags != 0
                        || report.stopped
                        || report.transition_ended.is_some()
                        || report.poll.park_state_changed
                        || control_stop.load(Ordering::Acquire);
                    let shadow_t0_ns = now_ns_fn();
                    let _ = core.flush_torque_shadow_if_budget(
                        shadow_urgent,
                        now_inst(),
                        release_deadline,
                        optional_margin,
                    );
                    let shadow_flush_ns = now_ns_fn().saturating_sub(shadow_t0_ns);

                    let wake_budget = SubReleaseBudget::for_release(
                        release_start,
                        release_deadline,
                        Duration::from_nanos(release_period_ns),
                        cfg.sub_release_margin,
                    );
                    drop(_guard);
                    Some((
                        sample,
                        post_t0,
                        step_return_ns,
                        post_cpu_start_ns,
                        shadow_flush_ns,
                        (report, release_deadline, next_release_ns, wake_budget),
                    ))
                },
            ))
        };

        // ---- Window 2: Disjoint sub-release transition/urgent wake (at most MAX_SERVICE_WAKES = 1) ----
        let mut step_sample: Option<TickSample> = None;
        let mut step_post_t0: Option<Instant> = None;
        let mut step_return_ns: Option<u64> = None;
        let mut step_post_cpu_start_ns: Option<u64> = None;
        let mut step_shadow_flush_ns: u64 = 0;
        let mut step_wake_sleep_ns: u64 = 0;
        let mut step_wake_poll_ns: u64 = 0;
        let mut stopped_this_release = false;
        let step_res: Result<(), Box<dyn Any + Send>> = match release_res {
            Err(err) => Err(err),
            Ok(None) => Ok(()),
            Ok(Some((
                sample,
                post_t0,
                ret_ns,
                cpu_ns,
                shadow_ns,
                (mut report, release_deadline, next_release_ns, wake_budget),
            ))) => std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                stopped_this_release = report.stopped;
                step_sample = Some(sample);
                step_post_t0 = Some(post_t0);
                step_return_ns = Some(ret_ns);
                step_post_cpu_start_ns = Some(cpu_ns);
                step_shadow_flush_ns = shadow_ns;
                let wake_deadline_ns = next_release_ns.saturating_sub(
                    release_deadline
                        .saturating_duration_since(wake_budget.wake_deadline)
                        .as_nanos()
                        .min(u128::from(u64::MAX)) as u64,
                );
                let mut wake_err: Option<Box<dyn Any + Send>> = None;
                if MAX_SERVICE_WAKES >= 1 && !control_stop.load(Ordering::Acquire) && !progress.tripped() {
                    if let Some((wake, kind)) = wake_budget.admit_next_wake(
                        now_inst(),
                        engine.has_pending_urgent(&*core),
                        &report.poll,
                    ) {
                        let now = now_inst();
                        let urgent_stop_pending = kind == SubReleaseWakeKind::UrgentStop
                            || engine.has_pending_urgent(&*core);
                        let exec_cutoff = if urgent_stop_pending {
                            wake_budget.urgent_stop_cutoff
                        } else {
                            wake_budget.transition_start_cutoff
                        };
                        let target_wake = if urgent_stop_pending { now } else { wake };
                        if now < exec_cutoff && target_wake <= exec_cutoff {
                            if target_wake > now {
                                let wake_ns = now_ns_fn().saturating_add(
                                    target_wake
                                        .saturating_duration_since(now)
                                        .as_nanos()
                                        .min(u128::from(u64::MAX)) as u64,
                                );
                                let sleep_t0_ns = now_ns_fn();
                                let _ = sleep_until(wake_ns.min(wake_deadline_ns));
                                step_wake_sleep_ns = step_wake_sleep_ns
                                    .saturating_add(now_ns_fn().saturating_sub(sleep_t0_ns));
                            }
                            if !control_stop.load(Ordering::Acquire) && !progress.tripped() {
                                let post_now = now_inst();
                                let urgent_stop_now = urgent_stop_pending
                                    || engine.has_pending_urgent(&*core);
                                if let Some(allow_transition_poll) = wake_budget
                                    .post_sleep_allow_transition_poll(post_now, urgent_stop_now)
                                {
                                    let poll_t0_ns = now_ns_fn();
                                    let wake_res = {
                                        // Declared FIRST -> drops LAST, after ALL wake locals drop!
                                        let _wake_alloc_scope =
                                            WholeReleaseAllocGuard::enter(&stats, true);
                                        std::panic::catch_unwind(std::panic::AssertUnwindSafe(
                                            || -> u64 {
                                                stats.wakes.fetch_add(1, Ordering::Relaxed);
                                                let _wake_guard = ReleaseGuard::enter();
                                                assert!(
                                                    tokio::runtime::Handle::try_current().is_err(),
                                                    "RT executor thread must never enter a Tokio runtime during a sub-release wake"
                                                );
                                                let published =
                                                    engine.service_wake_with_clock_opts(
                                                        &mut *core,
                                                        &now_inst,
                                                        wake_budget.poll_deadline,
                                                        publish_gen + 1,
                                                        allow_transition_poll,
                                                        &mut report,
                                                    );
                                                let urgent_flushed = engine
                                                    .take_urgent_replies_flushed()
                                                    || engine.take_lifecycle_replies_flushed()
                                                    || engine.take_servo_closes_flushed();
                                                if published {
                                                    publish_gen += 1;
                                                }
                                                if published || urgent_flushed {
                                                    hub.wake();
                                                }
                                                if state
                                                    .hooks
                                                    .inject_wake_alloc_once
                                                    .as_ref()
                                                    .is_some_and(|f| f.swap(false, Ordering::AcqRel))
                                                {
                                                    let v: Vec<u8> = vec![0xA5; 64];
                                                    std::hint::black_box(&v);
                                                    drop(v);
                                                }
                                                state.emit_estop_ack_if_advanced(core);
                                                state.drain_retired_states(core, now_inst());
                                                let wake_shadow_urgent = published
                                                    || report.stopped
                                                    || report.transition_ended.is_some()
                                                    || report.poll.park_state_changed
                                                    || control_stop.load(Ordering::Acquire);
                                                let ws_t0_ns = now_ns_fn();
                                                let ws_now = now_inst();
                                                if wake_shadow_urgent
                                                    || wake_budget
                                                        .wake_deadline
                                                        .saturating_duration_since(ws_now)
                                                        >= SUB_RELEASE_SHADOW_MARGIN
                                                {
                                                    let _ = core.flush_torque_shadow_if_budget(
                                                        wake_shadow_urgent,
                                                        ws_now,
                                                        wake_budget.wake_deadline,
                                                        SUB_RELEASE_SHADOW_MARGIN,
                                                    );
                                                }
                                                let ws_ns =
                                                    now_ns_fn().saturating_sub(ws_t0_ns);
                                                let _wake_tail_local = state.run_tail_alloc_probe(
                                                    &state.hooks.inject_wake_tail_once,
                                                );
                                                ws_ns
                                            },
                                        ))
                                    };
                                    step_wake_poll_ns = step_wake_poll_ns
                                        .saturating_add(now_ns_fn().saturating_sub(poll_t0_ns));
                                    match wake_res {
                                        Ok(ws_ns) => {
                                            step_shadow_flush_ns =
                                                step_shadow_flush_ns.saturating_add(ws_ns);
                                        }
                                        Err(err) => {
                                            wake_err = Some(err);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if let Some(err) = wake_err {
                    std::panic::resume_unwind(err);
                }
                stopped_this_release |= report.stopped;
            })),
        };

        // ---- Single release-completion point (full wall time from wake through all release work) ----
        #[cfg(test)]
        let before_tail = engine.last_release_budget();
        let tail_alloc_start = crate::diagnostics::alloc::snapshot_counts();
        let step_res = if core.core.adapter_release.is_some() {
            let end_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                let _guard = ReleaseGuard::enter();
                driver_release::end_executor_release(
                    core, &mut engine, step_res.is_ok(), stopped_this_release || progress.tripped(),
                    &control_stop, &mut || now_inst(),
                )
            }));
            match end_res.and_then(|result| result) {
                Ok(Ok(())) => step_res,
                Ok(Err(err)) => {
                    tracing::error!(error = %err, "RT driver post-output service failed");
                    post_output_failed = true;
                    step_res
                }
                Err(err) => step_res.and(Err(err)),
            }
        } else {
            step_res
        };
        #[cfg(test)]
        if let (Some(probe), Some(before), Some(after)) = (
            &state.hooks.after_release_ledger,
            before_tail,
            engine.last_release_budget(),
        ) {
            probe(before, after);
        }
        if let Some(delay) = state
            .hooks
            .post_publish_delay_once
            .as_ref()
            .and_then(|d| {
                if on_rt_control_thread() || in_rt_release() {
                    crate::rt_core::rt_gate::record_rt_lock_attempt();
                }
                d.lock().ok().and_then(|mut g| g.take())
            })
        {
            sleep_dur(delay);
        }
        let pre_diag_end_ns = now_ns_fn();
        let t1_pre_ring_ns = pre_diag_end_ns;
        let t0_step_return_ns = step_return_ns.unwrap_or(t1_pre_ring_ns);
        let post_cpu_start_ns = step_post_cpu_start_ns.unwrap_or(0);
        let pre_diag_release_ns = pre_diag_end_ns.saturating_sub(actual_ns);
        let stamped_release_us = crate::diagnostics::tick::ns_to_us_u32(pre_diag_release_ns);
        let mut diag_dropped_delta: u64 = 0;
        let pushed_sample = step_sample.is_some() || step_res.is_err();
        if pushed_sample {
            let mut sample = step_sample.unwrap_or(TickSample {
                tick_us: stamped_release_us,
                release_us: 0,
                wake_lateness_us,
                release_seq: step_num,
                safety_epoch: core.safety.epoch_id(),
                ..Default::default()
            });
            sample.release_us = stamped_release_us;
            let wake_tx = crate::diagnostics::tick::take_tx_metrics();
            sample.usage.merge_tx_metrics(wake_tx);
            if let Some(post_t0) = step_post_t0 {
                let post_us = crate::diagnostics::tick::us(
                    now_inst().saturating_duration_since(post_t0),
                );
                sample.post_us = post_us;
                sample.phases_us.post = post_us;
            }
            if diag_tx.push(sample).is_err() {
                diag_dropped_delta = 1;
            }
            let _ = engine.take_urgent_replies_flushed();
            let _ = engine.take_lifecycle_replies_flushed();
            let _ = engine.take_servo_closes_flushed();
            hub.wake();
        }
        let t2_post_ring_ns = now_ns_fn();
        // Positive-control tail probe (strictly AFTER `diag_tx.push` and `hub.wake()`);
        // `_tail_local` drops BEFORE tail allocations are recorded and completion is published.
        {
            let _tail_local = state.run_tail_alloc_probe(&state.hooks.inject_release_tail_once);
        }
        // Optional test tail-stall hook (strictly AFTER `diag_tx.push` + `hub.wake()` + tail probe,
        // BEFORE final timestamp, sample amendment, and completion seal).
        let post_stats_delay_ns = stats.post_stats_delay_once_ns.swap(0, Ordering::AcqRel);
        if post_stats_delay_ns > 0 {
            sleep_dur(Duration::from_nanos(post_stats_delay_ns));
        }

        // Probe duration after diag push, dispatcher wake, B2 tail probe, and any post-push
        // delay. If duration grew past `stamped_release_us`, push one lock-free amendment on the
        // preallocated SPSC `diag_amend_tx` ring and wake the dispatcher BEFORE recording tail
        // allocations and taking the final release end timestamp inside the completion seal.
        let probe_release_us =
            crate::diagnostics::tick::ns_to_us_u32(now_ns_fn().saturating_sub(actual_ns));
        if pushed_sample && diag_dropped_delta == 0 && probe_release_us > stamped_release_us {
            if diag_amend_tx
                .push(DiagAmend {
                    release_seq: step_num,
                    release_us: probe_release_us,
                    post_overrun: None,
                })
                .is_err()
            {
                diag_dropped_delta = diag_dropped_delta.saturating_add(1);
            }
            hub.wake();
        }

        // Record ALL tail allocations (covering `post_publish_delay_once`, `diag_tx.push`,
        // `hub.wake()`, B2 tail probe + local drop, and `diag_amend_tx.push` + `hub.wake()`)
        // strictly BEFORE the final release end timestamp and completion publication.
        let tail_alloc_delta = crate::diagnostics::alloc::snapshot_counts().delta_since(tail_alloc_start);
        if tail_alloc_delta.total() > 0 {
            stats.release_allocs.record(tail_alloc_delta);
        }

        if state
            .hooks
            .panic_in_release_tail_once
            .as_ref()
            .is_some_and(|f| f.swap(false, Ordering::AcqRel))
        {
            panic!("injected panic in executor release tail");
        }

        // Optional test preemption hook strictly AFTER tail allocation accounting and BEFORE
        // the completion seal (exercises preemption after sample amendment / alloc accounting).
        let pre_seal_delay_ns = stats.pre_seal_delay_once_ns.swap(0, Ordering::AcqRel);
        if pre_seal_delay_ns > 0 {
            sleep_dur(Duration::from_nanos(pre_seal_delay_ns));
        }

        // Overrun-only (> 15 ms) post-step breakdown (allocation-free): attach per-phase monotonic
        // marks + thread CPU time before the completion seal so readers waking on `releases_total`
        // observe it immediately, and update `seal_us` after the seal if nonzero or newly > 15 ms.
        let t3_pre_seal_ns = now_ns_fn();
        let pre_seal_release_ns = t3_pre_seal_ns.saturating_sub(actual_ns);
        let step_to_ring_us =
            crate::diagnostics::tick::ns_to_us_u32(t1_pre_ring_ns.saturating_sub(t0_step_return_ns));
        let wake_sleep_us = crate::diagnostics::tick::ns_to_us_u32(step_wake_sleep_ns);
        let wake_poll_us = crate::diagnostics::tick::ns_to_us_u32(step_wake_poll_ns);
        let shadow_flush_us = crate::diagnostics::tick::ns_to_us_u32(step_shadow_flush_ns);
        let ring_publish_us =
            crate::diagnostics::tick::ns_to_us_u32(t2_post_ring_ns.saturating_sub(t1_pre_ring_ns));
        let ring_to_seal_us =
            crate::diagnostics::tick::ns_to_us_u32(t3_pre_seal_ns.saturating_sub(t2_post_ring_ns));
        let mut pre_seal_overrun_cpu: Option<u32> = None;
        if pushed_sample
            && diag_dropped_delta == 0
            && pre_seal_release_ns >= crate::diagnostics::tick::RELEASE_15MS_NS
        {
            let cpu_us = if step_post_cpu_start_ns.is_some() {
                crate::diagnostics::tick::ns_to_us_u32(
                    crate::diagnostics::tick::thread_cpu_ns().saturating_sub(post_cpu_start_ns),
                )
            } else {
                0
            };
            let pre_seal_rel_us = crate::diagnostics::tick::ns_to_us_u32(pre_seal_release_ns);
            let phases = PostOverrunPhasesUs {
                step_to_ring_us,
                wake_sleep_us,
                wake_poll_us,
                shadow_flush_us,
                ring_publish_us,
                ring_to_seal_us,
                seal_us: 0,
            };
            if diag_amend_tx
                .push(DiagAmend {
                    release_seq: step_num,
                    release_us: pre_seal_rel_us,
                    post_overrun: Some((phases, cpu_us)),
                })
                .is_err()
            {
                diag_dropped_delta = diag_dropped_delta.saturating_add(1);
            } else {
                pre_seal_overrun_cpu = Some(cpu_us);
            }
            hub.wake();
        }

        // PUBLISH COMPLETION STRICTLY LAST: single `stats_seq` Release seal atomically clears
        // `in_flight_start_mono_ns = 0`, samples the final release end timestamp STRICTLY AFTER
        // all release work and clearing the in-flight marker, computes overrun skips from that
        // exact timestamp, updates all breach/peak/skip/drop/marker counters, and publishes
        // `releases_total` + `stats_seq` last; `completed_releases` follows with Release ordering
        // for direct B2 alloc readers.
        let (_seal_end_ns, release_ns) = stats.commit_release_outcome_with_clock(
            actual_ns,
            wake_lateness_ns,
            wake_skipped,
            diag_dropped_delta,
            &mut releases,
            now_ns_fn,
        );
        if pushed_sample
            && diag_dropped_delta == 0
            && release_ns >= crate::diagnostics::tick::RELEASE_15MS_NS
        {
            let t4_post_seal_ns = now_ns_fn();
            let seal_us = crate::diagnostics::tick::ns_to_us_u32(
                t4_post_seal_ns.saturating_sub(t3_pre_seal_ns),
            );
            let cpu_us = if step_post_cpu_start_ns.is_some() {
                crate::diagnostics::tick::ns_to_us_u32(
                    crate::diagnostics::tick::thread_cpu_ns().saturating_sub(post_cpu_start_ns),
                )
            } else {
                0
            };
            if pre_seal_overrun_cpu.is_none()
                || seal_us > 0
                || pre_seal_overrun_cpu != Some(cpu_us)
            {
                let final_rel_us = crate::diagnostics::tick::ns_to_us_u32(
                    t4_post_seal_ns.saturating_sub(actual_ns),
                );
                let phases = PostOverrunPhasesUs {
                    step_to_ring_us,
                    wake_sleep_us,
                    wake_poll_us,
                    shadow_flush_us,
                    ring_publish_us,
                    ring_to_seal_us,
                    seal_us,
                };
                let _ = diag_amend_tx.push(DiagAmend {
                    release_seq: step_num,
                    release_us: final_rel_us,
                    post_overrun: Some((phases, cpu_us)),
                });
                hub.wake();
            }
        }
        stats.completed_releases.fetch_add(1, Ordering::Release);
        progress.enter(Phase::Release);

        if let Err(err) = step_res {
            panicked = true;
            let _ = state.offload_reclaim_tx.push(OffloadReclaim::Probe(err));
            estop_state.request_and_latch();
            internal_fault_lane.latch_control_safe_hold_fence();
            tracing::error!("RT executor thread panicked during release; transitioning to SAFE-HOLD / teardown");
            break;
        } else {
            safe_hold_bufs.mirror_from_core(core);
            session_uncertain_safe_hold = core.sessions.take_safe_hold_requested();
            if post_output_failed || session_uncertain_safe_hold || progress.tripped() {
                estop_state.request_and_latch();
                internal_fault_lane.latch_control_safe_hold_fence();
                break;
            }
            #[cfg(feature = "testing")]
            if let Some(hook) = state.hooks.after_release_fixture_setup.as_ref() {
                hook(core, now_inst());
            }
        }
    }

    // Loop-exit final accounting pass (normal shutdown): if the loop exited after a release
    // without entering a genuine sleep, account any scheduled deadlines crossed before shutdown.
    let exit_skips = if !panicked && ran_any_release && !stopped_cleanly {
        let sb = stop_bound_ns();
        releases.advance_overrun(if sb != 0 { sb } else { now_ns_fn() })
    } else {
        0
    };
    stats.finalize_loop_exit(exit_skips);

    // Wrap post-loop drain in `catch_unwind` so even a panic in teardown cleanup transitions an
    // energized driver cleanly into preallocated SAFE-HOLD (B5).
    let drain_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        core.revoke_sessions_on_stop(if panicked {
            "CONTROL_PANIC"
        } else if session_uncertain_safe_hold || post_output_failed {
            "SAFE_HOLD"
        } else {
            "STOPPED"
        });
        core.revoke_recorder_for_teardown(if panicked {
            "CONTROL_PANIC"
        } else if session_uncertain_safe_hold || post_output_failed {
            "SAFE_HOLD"
        } else {
            "SHUTDOWN"
        });
        state.drain_maintenance_stopped();
        state.drain_persistence_stopped(core);
        if !panicked {
            if !core.pending_estop_acks.is_empty()
                || engine.has_applied_urgent_stop_pending()
                || engine.has_pending_lifecycle_replies()
                || core.sessions.has_pending_terminals()
            {
                publish_gen += 1;
                let ts = core.now_timestamp();
                core.publish(ts, publish_gen);
            }
            // Flush session terminals strictly AFTER publishing the revoked service snapshot so
            // router consumers never observe a terminal ahead of `read_services`.
            let _ = core.flush_published_session_terminals();
            engine.drain_urgent_stops_stopped(true);
            engine.drain_conn_lifecycle_stopped(true);
            let _ = engine.flush_servo_closes(&mut *core);
            state.emit_estop_ack_if_advanced(core);
        } else {
            let _ = core.flush_published_session_terminals();
            engine.drain_urgent_stops_stopped(false);
            engine.drain_conn_lifecycle_stopped(false);
            state.retire_unpublished_estop_acks(core);
        }
        state.drain_estop_and_retired_stopped(core, now_inst());
        state.flush_pending_hold_error_for_shutdown(core);
        core.flush_torque_shadow();
    }));
    if let Err(err) = drain_res {
        panicked = true;
        let _ = state.offload_reclaim_tx.push(OffloadReclaim::Probe(err));
        estop_state.request_and_latch();
        internal_fault_lane.latch_control_safe_hold_fence();
    }
    }

    let safe_hold_bufs = safe_hold_bufs_slot
        .as_mut()
        .expect("safe_hold_bufs preallocated before exit");

    // Single authoritative owner writer release point (DRV-F1 / B1 / B2 / M5):
    // 1. Control panic with energized/unknown driver -> preallocated SAFE-HOLD (0 allocs, 0 locks).
    // 2. Deliberate `ProcessExit` (`emergency_disable_and_join`) -> bounded `DisableProtective { ProcessExit }`.
    // 3. Energized/disarmed `Handback` -> refresh live hold snapshot at boundary, `set_rt_mode(false)`,
    //    lock-free SPSC transfer of `Box<SupervisorInner>` (0 allocs, 0 frees); if timed out while
    //    energized -> retain exclusive driver in SAFE-HOLD!
    // 4. Current owner-confirmed disarmed (`driver.is_none() || shutdown_ready()`) -> clean drop.
    // 5. Ordinary stop / `Drop` while energized or unknown -> retain exclusive driver in SAFE-HOLD
    //    (NEVER disable torque away from rest and NEVER destroy an energized driver!).
    let req_kind = lifecycle.current_request();
    let writer_stalled = progress.tripped()
        && req_kind != LC_REQ_PROCESS_EXIT
        && !teardown_disable.requested.load(Ordering::Acquire);
    if session_uncertain_safe_hold || post_output_failed || writer_stalled {
        if !core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
            let reason = if session_uncertain_safe_hold {
                super::safe_hold::SafeHoldReason::SessionUncertainState
            } else {
                super::safe_hold::SafeHoldReason::TeardownWhileEnergized
            };
            run_executor_safe_hold(
                core_slot,
                safe_hold_bufs,
                &lifecycle,
                &teardown_disable,
                &state.hooks,
                &estop_state,
                &internal_fault_lane,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook,
                &control_stop,
                reason,
            );
            return;
        }
        lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
        if let Some(mut c) = core_slot.take() {
            c.shutdown_committed = true;
            drop(c);
        }
        if writer_stalled {
            lifecycle.safe_hold.mark_exited();
        }
        mark_control_exited(&exited, &control_exited_cv, &hub);
        return;
    }
    if panicked {
        if !core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
            run_executor_safe_hold(
                core_slot,
                safe_hold_bufs,
                &lifecycle,
                &teardown_disable,
                &state.hooks,
                &estop_state,
                &internal_fault_lane,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook,
                &control_stop,
                super::safe_hold::SafeHoldReason::ControlPanic,
            );
            return;
        }
        lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
        if let Some(mut c) = core_slot.take() {
            c.shutdown_committed = true;
            drop(c);
        }
        mark_control_exited(&exited, &control_exited_cv, &hub);
        if !progress.tripped() && matches!(cfg.panic_policy, PanicPolicy::AbortProcess) {
            crate::diagnostics::logwriter::flush_all(Duration::from_millis(500));
            std::process::exit(1);
        }
        return;
    }

    if req_kind == LC_REQ_PROCESS_EXIT || teardown_disable.requested.load(Ordering::Acquire) {
        progress.enter(Phase::ProtectiveDisable);
        let explicit_dl = lifecycle
            .safe_hold
            .process_exit_requested()
            .then(|| lifecycle.safe_hold.process_exit_deadline())
            .or_else(|| lifecycle.teardown_deadline());
        // If the arm was never enabled / is already idle & disarmed, actively obtain read-only
        // `0xCC` disarm proof within a bounded share of the ProcessExit deadline so we confirm
        // physical disarm cleanly without sending unnecessary torque-off frames (and if any axis
        // replies enabled or silent, fall through to bounded `DisableProtective { ProcessExit }`).
        let core_ref = core_slot.as_deref_mut().expect("core owned");
        #[cfg(not(target_arch = "wasm32"))]
        let (pre_intent, pre_torqued, pre_stopped, pre_ts) = (
            core_ref.shadow_live_intent(),
            core_ref.is_torqued,
            core_ref.safety.state().is_stopped(),
            core_ref.cached_driver_clock_now(),
        );
        let idle_disarm_proven = if core_ref.eligible_for_readonly_disarm_proof() {
            let now = Instant::now();
            let base_dl = explicit_dl.unwrap_or_else(|| {
                now + state
                    .hooks
                    .panic_disable_timeout
                    .unwrap_or(crate::supervisor::PANIC_DISABLE_TIMEOUT)
            });
            let rem = base_dl.saturating_duration_since(now);
            let probe_dl = now + (rem / 2).min(crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW);
            core_is_confirmed_disarmed_or_probe_until(core_ref, probe_dl)
        } else {
            false
        };
        let outcome = if idle_disarm_proven {
            let outcome = crate::supervisor::PanicDisableOutcome::Confirmed;
            #[cfg(not(target_arch = "wasm32"))]
            core_ref.record_post_panic_disable_shadow_at(
                false,
                &outcome,
                pre_intent,
                pre_torqued,
                pre_stopped,
                pre_ts,
            );
            teardown_disable.set_outcome(outcome.clone());
            outcome
        } else {
            run_bounded_teardown_disable(
                core_ref,
                &teardown_disable,
                &exited,
                &control_exited_cv,
                &hub,
                &state.hooks,
                None,
                "RT executor emergency shutdown",
                "panic during emergency teardown disable",
                None,
                explicit_dl,
            )
        };
        finalize_process_exit_or_retain_safe_hold(
            core_slot,
            &outcome,
            safe_hold_bufs,
            &lifecycle,
            &exited,
            &control_exited_cv,
            &hub,
            &clock_hook,
            &control_stop,
        );
        return;
    }

    if req_kind == LC_REQ_HANDBACK {
        // Quiesce any active motion, verify receiver readiness + fresh hold coverage if energized,
        // restore legacy driver mode — ALL inside `catch_unwind` while keeping `core` in outer
        // ownership (B2/B4/B6).
        let has_live_receiver = lifecycle.handback_has_live_receiver();
        let prep_ok = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let core_ref = core_slot.as_deref_mut().expect("core owned");
            core_ref.revoke_recorder_for_teardown("HANDBACK");
            let disarmed = core_is_confirmed_disarmed(core_ref);
            if !disarmed
                && (!has_live_receiver || !core_ref.quiesce_motion_and_refresh_hold_for_handback())
            {
                return false;
            }
            if let Some(drv) = core_ref
                .driver
                .as_mut()
                .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
            {
                core_ref.torque_shadow.drain_from_driver(drv);
                drv.set_rt_mode(false);
            }
            core_ref.flush_torque_shadow();
            // Re-validate fresh, mode-verified J1–J6 hold coverage strictly AFTER `drain_from_driver`,
            // `set_rt_mode(false)`, and `flush_torque_shadow` immediately before `try_commit_handback`
            // so a mode-switch stall/clock advance cannot commit handback with stale feedback.
            if !core_is_confirmed_disarmed(core_ref)
                && (!has_live_receiver || !core_ref.quiesce_motion_and_refresh_hold_for_handback())
            {
                return false;
            }
            // Track "official file untouched" independently of `zero_check_persisting`: if the
            // official file was never touched (pre-activation staging or before official rename),
            // clear any GripperCalibration hold so Legacy never inherits a stranded hold (0 alloc).
            if state.persist_official_untouched.swap(false, Ordering::AcqRel) {
                core_ref
                    .core
                    .config_mut()
                    .clear_orphaned_staged_hold(ConfigDomain::GripperCalibration);
            }
            if let Some(action_id) = core_ref.zero_check_persisting.take() {
                // `armd-persist` is stopping with this executor; do not hand back a running
                // action or `zero_check_persisting` marker that Legacy cannot settle (0 alloc).
                if let Some(a) = core_ref
                    .last_action
                    .as_mut()
                    .filter(|a| a.id == action_id && a.is_running())
                {
                    a.durability_confirmed = Some(false);
                }
                let _ = core_ref.finish_zero_check_action_in_place(
                    action_id,
                    "failed",
                    "PERSIST_FAILED",
                    "Executor handed back before gripper calibration persistence completed; disk persistence is unconfirmed",
                    None,
                    None,
                );
                ControlState::settle_zero_check_session_on_persist_end(
                    core_ref,
                    action_id,
                    false,
                    "PERSIST_FAILED",
                    Instant::now(),
                );
            }
            core_ref.rt_executor_owned = false;
            core_ref.before_publish_hook = None;
            core_ref.safety.set_off_thread_reclaim(false);
            true
        }));
        let commit_ok = match prep_ok {
            Ok(true) if progress.pause_for_handback() => {
                let taken = core_slot.take().expect("core owned for handback");
                match lifecycle.try_commit_handback(taken) {
                    Ok(()) => true,
                    Err(returned_core) => {
                        *core_slot = Some(returned_core);
                        false
                    }
                }
            }
            Ok(_) => {
                lifecycle.abort_handback_to_safe_hold();
                false
            }
            Err(err) => {
                push_offload_no_rt_free(&mut state.offload_reclaim_tx, OffloadReclaim::Probe(err));
                lifecycle.abort_handback_to_safe_hold();
                false
            }
        };
        if commit_ok {
            // Sole ownership transferred off-control with 0 allocs, 0 frees, 0 locks (B1/B8)!
            mark_control_exited(&exited, &control_exited_cv, &hub);
            return;
        }
        // Handback timed out / aborted / superseded by ProcessExit: restore RT mode inside
        // `catch_unwind` and either execute ProcessExit disable or retain driver in SAFE-HOLD.
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let core_ref = core_slot.as_deref_mut().expect("core retained after handback abort");
            if let Some(drv) = core_ref
                .driver
                .as_mut()
                .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
            {
                drv.set_rt_mode(true);
            }
            core_ref.rt_executor_owned = true;
        }));
        if lifecycle.current_request() >= LC_REQ_PROCESS_EXIT
            || teardown_disable.requested.load(Ordering::Acquire)
        {
            let explicit_dl = lifecycle
                .safe_hold
                .process_exit_requested()
                .then(|| lifecycle.safe_hold.process_exit_deadline());
            let outcome = run_bounded_teardown_disable(
                core_slot.as_deref_mut().expect("core owned"),
                &teardown_disable,
                &exited,
                &control_exited_cv,
                &hub,
                &state.hooks,
                None,
                "RT executor process-exit disable after handback race",
                "panic during process-exit disable after handback race",
                None,
                explicit_dl,
            );
            finalize_process_exit_or_retain_safe_hold(
                core_slot,
                &outcome,
                safe_hold_bufs,
                &lifecycle,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook,
                &control_stop,
            );
        } else if core_is_confirmed_disarmed(core_slot.as_deref().expect("core owned")) {
            lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
            if let Some(mut c) = core_slot.take() {
                c.shutdown_committed = true;
                drop(c);
            }
            mark_control_exited(&exited, &control_exited_cv, &hub);
        } else {
            run_executor_safe_hold(
                core_slot,
                safe_hold_bufs,
                &lifecycle,
                &teardown_disable,
                &state.hooks,
                &estop_state,
                &internal_fault_lane,
                &exited,
                &control_exited_cv,
                &hub,
                &clock_hook,
                &control_stop,
                super::safe_hold::SafeHoldReason::HandbackStalled,
            );
        }
        return;
    }

    let teardown_deadline = lifecycle.teardown_deadline().unwrap_or_else(|| {
        Instant::now() + crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW
    });
    if core_is_confirmed_disarmed_or_probe_until(
        core_slot.as_deref_mut().expect("core owned"),
        teardown_deadline,
    ) {
        lifecycle.set_owner_state(LC_OWNER_DISARMED_EXITED);
        if let Some(mut c) = core_slot.take() {
            c.shutdown_committed = true;
            drop(c);
        }
        mark_control_exited(&exited, &control_exited_cv, &hub);
    } else {
        run_executor_safe_hold(
            core_slot,
            safe_hold_bufs,
            &lifecycle,
            &teardown_disable,
            &state.hooks,
            &estop_state,
            &internal_fault_lane,
            &exited,
            &control_exited_cv,
            &hub,
            &clock_hook,
            &control_stop,
            super::safe_hold::SafeHoldReason::TeardownWhileEnergized,
        );
    }
}


#[cfg(test)]
mod tests;
