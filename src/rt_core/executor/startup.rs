//! Executor startup orchestration, readiness gate, and abort guard.

use super::*;
use crate::rt_core::writer_monitor::WriterProgress;

/// Privately staged executor startup snapshots transferred across [`StartupGate`] and committed
/// atomically with `OWNER_EXECUTOR` outside the gate mutex (R5 Major 2 / M2).
pub(crate) struct StartupReadyPayload {
    pub(crate) tid: ThreadId,
    pub(crate) staged_motion_cfg: Arc<super::requests::motion::MotionConfigSnapshot>,
    pub(crate) staged_prep_env: Arc<super::requests::actions::ActionPrepEnv>,
    pub(crate) staged_schema: (u64, Arc<crate::model::ObservationSchema>),
    pub(crate) staged_obs_template: Box<ArmObservation>,
    pub(crate) staged_front_obs: ArmObservation,
    pub(crate) staged_sched: crate::diagnostics::tick::ControlThreadSched,
    pub(crate) staged_readiness: Option<sched::RtReadiness>,
}

/// Allocated by the spawner before transferring ownership to the control thread.
pub(super) struct StartupBuffers {
    pub(super) seed_mounted_feedback: bool,
    pub(super) ready: Box<std::mem::MaybeUninit<StartupReadyPayload>>,
    pub(super) notices: [String; 3],
}

/// Worker failures carry the original operator-facing cause across custody settlement.
pub(crate) enum StartupFailure {
    Internal(String),
    UnsupportedDriver(&'static str),
}

impl From<String> for StartupFailure {
    fn from(msg: String) -> Self { Self::Internal(msg) }
}

impl From<&str> for StartupFailure {
    fn from(msg: &str) -> Self { Self::Internal(msg.into()) }
}

impl From<StartupFailure> for crate::ArmError {
    fn from(failure: StartupFailure) -> Self {
        match failure {
            StartupFailure::Internal(msg) => Self::Internal(msg),
            StartupFailure::UnsupportedDriver(reason) => Self::Rejected {
                status: 503,
                code: "UNSUPPORTED_RT_DRIVER".into(),
                message: format!("Cannot start RT executor: {reason}. Use a supported driver or correct the follower configuration."),
            },
        }
    }
}

pub(crate) enum SpawnExecutorError {
    /// The writer has not accepted custody. Restore the caller's original core.
    BeforeTransfer { core: Box<SupervisorInner>, msg: String },
    Fatal(StartupFailure),
    FatalDetachedSafeHold {
        msg: StartupFailure,
        safe_hold: Arc<super::safe_hold::SafeHoldControl>,
        control_stop: Arc<AtomicBool>,
    },
}

/// Bind the parked workers to this supervisor and transfer custody to the writer.
pub(crate) fn transfer(
    control_worker: super::prespawn::ParkedWorker,
    persist_worker: super::prespawn::ParkedWorker,
    monitor_worker: super::prespawn::ParkedWorker,
    seed_mounted_feedback: bool,
    core: SupervisorInner,
    cfg: ExecutorConfig,
    initial_generation: u64,
    config_write_mutex: Arc<tokio::sync::Mutex<()>>,
    published_config: Arc<super::requests::config::PublishedConfigHub>,
    estop_reg: Arc<Mutex<EstopRegistry>>,
    tick_stats: Arc<crate::diagnostics::tick::LockFreeTickStats>,
    control_sched: Arc<Mutex<Option<crate::diagnostics::tick::ControlThreadSched>>>,
    control_period_us: Arc<AtomicU64>,
    internal_fault_lane: Arc<crate::panic_coord::InternalFaultLane>,
    startup_status: Arc<super::safe_hold::SafeHoldControl>,
    hooks: PersistTestHooks,
) -> Result<(
    RtExecutorHandle,
    Arc<OffThreadSinks>,
    Box<StartupReadyPayload>,
    StartupGate,
    crate::rt_core::writer_monitor::StartupWatch,
), SpawnExecutorError> {
    let hub = core.core.hub().clone();
    let estop_state = core.estop_state.clone();
    let baseline_identity = BaselineIdentity {
        tool_id: core.config.active_tool.id.clone(),
        tool_config_digest: core.config.active_tool.config_digest.clone(),
        follower: core.follower.clone(),
        path: core.gripper_baseline_path.clone(),
    };
    let initial_stop_gen = core.applied_stop_gen();
    let (mut engine, broker, mut target_writer, stop_requests) =
        ReleaseEngine::new_with_stop_gen(cfg.boot, cfg.capacities, initial_stop_gen);
    target_writer.set_jog_gen(hub.jog_fence().gen_atomic());
    let closed_bitset = broker.closed_bitset();
    // Box `core` once off-control so energized SPSC handback performs zero heap allocations
    // on `armd-control`.
    let mut core = Box::new(core);
    // Defer mutating `core`'s boot ID, `StopRequests`, driver E-stop gate, closed-connection
    // bitset, and `ActionPrepEnv` until inside `armd-control`'s `catch_unwind` startup transaction
    // so that any driver panic during gate/capability setup is caught on `armd-control` and
    // transitions cleanly to `OWNER_FAILED` instead of unwinding past the moved core on the caller.

    let (diag_tx, diag_rx) = RingBuffer::<TickSample>::new(DIAG_RING_CAPACITY);
    let (diag_amend_tx, diag_amend_rx) = RingBuffer::<DiagAmend>::new(DIAG_RING_CAPACITY);
    let (maint_req_tx, maint_req_rx) = RingBuffer::<MaintRequest>::new(MAINT_QUEUE_CAPACITY);
    let (maint_rep_tx, maint_rep_rx) = RingBuffer::<MaintReply>::new(MAINT_QUEUE_CAPACITY);
    let (estop_ack_tx, estop_ack_rx) = RingBuffer::<EstopAck>::new(ESTOP_ACK_CAPACITY);
    let (reclaim_state_tx, reclaim_state_rx) = RingBuffer::<Arc<SafetyState>>::new(RECLAIM_STATE_CAPACITY);
    let (reclaim_stop_tx, reclaim_stop_rx) = RingBuffer::<RetiredStopPayloads>::new(URGENT_STOP_CAPACITY);
    let (reclaim_traj_tx, reclaim_traj_rx) =
        RingBuffer::<crate::motion::ActiveTrajectory>::new(RECLAIM_TRAJ_CAPACITY);
    let (reclaim_macro_tx, reclaim_macro_rx) = RingBuffer::<crate::macro_action::MacroRun>::new(8);
    #[cfg(feature = "policy-runtime")]
    let (reclaim_policy_tx, reclaim_policy_rx) = RingBuffer::<crate::policy_runtime::PolicyRun>::new(8);
    let (reclaim_return_tx, reclaim_return_rx) = RingBuffer::<Arc<SafetyState>>::new(
        FAULT_ARC_POOL_CAPACITY + FORMATTED_FAULT_ARC_POOL_CAPACITY + JOINT_LIMIT_ARC_POOL_CAPACITY,
    );
    let (safety_log_tx, safety_log_rx) = RingBuffer::<SafetyLogEvent>::new(SAFETY_LOG_CAPACITY);
    let (persist_job_tx, persist_job_rx) = RingBuffer::<PendingZeroCheckPersist>::new(4);
    let (persist_cmd_tx, persist_cmd_rx) = RingBuffer::<PersistCmd>::new(2);
    let (persist_rep_tx, persist_rep_rx) = RingBuffer::<PersistReply>::new(PERSIST_REP_CAPACITY);
    let (watchdog_plan_tx, watchdog_plan_rx) = RingBuffer::<WatchdogParkPlan>::new(2);
    let (offload_reclaim_tx, offload_reclaim_rx) =
        RingBuffer::<OffloadReclaim>::new(OFFLOAD_RECLAIM_CAPACITY);

    let estop_overflow_gen = Arc::new(AtomicU64::new(0));
    let control_stop = Arc::new(AtomicBool::new(false));
    let persist_stop = Arc::new(AtomicBool::new(false));
    let persist_official_untouched = Arc::new(AtomicBool::new(false));
    let publish_timed_out_action = Arc::new(AtomicU64::new(0));
    let publish_gate = Arc::new(PublishGate::new());
    let handback_publish_gate_timeout = hooks
        .handback_publish_gate_timeout
        .unwrap_or(DEFAULT_HANDBACK_PUBLISH_GATE_TIMEOUT);
    let exited = Arc::new(AtomicBool::new(false));
    let (urgent_stop_client, urgent_stop_intake) =
        urgent_stop_channel(URGENT_STOP_CAPACITY, exited.clone());
    engine.attach_urgent_stops(urgent_stop_intake);
    let urgent_stop_client = Arc::new(urgent_stop_client);
    let (conn_lifecycle_client, conn_lifecycle_intake) =
        super::requests::lease::conn_lifecycle_channel(exited.clone());
    conn_lifecycle_client.seed_live_connections(core.live_connection_ids());
    engine.attach_conn_lifecycle(conn_lifecycle_intake);
    let (eviction_tx, eviction_rx) =
        RingBuffer::<(super::requests::lease::ConnectionHandle, u64)>::new(32);
    engine.attach_eviction_tx(eviction_tx);
    let (servo_close_tx, servo_close_rx) = RingBuffer::<u64>::new(64);
    engine.attach_servo_close_tx(servo_close_tx);
    let atomic_fenced_lease_gen = core.atomic_fenced_lease_gen.clone();
    #[cfg(feature = "policy-runtime")]
    let atomic_closed_policy_action_id = core.atomic_closed_policy_action_id.clone();
    let servo_dispatcher = Arc::new(ServoTargetDispatcher::new(
        target_writer,
        core.core.id(),
        cfg.boot,
        exited.clone(),
        Arc::clone(&atomic_fenced_lease_gen),
        #[cfg(feature = "policy-runtime")]
        atomic_closed_policy_action_id,
    ));
    let target_writer_handle = TargetWriterHandle {
        dispatcher: Arc::clone(&servo_dispatcher),
        hub: Arc::clone(&hub),
    };
    let conn_lifecycle_client = Arc::new(conn_lifecycle_client);
    let broker = Arc::new(Mutex::new(broker));
    let reply_router = Arc::new(Mutex::new(ActionReplyRouter::new(cfg.capacities.replies)));
    let session_terminal_rx = core.sessions.attach_terminal_channel();
    let (rec_stream_tx, rec_stream_rx) =
        super::stream::channel::<super::recorder::RecorderSample>(
            super::recorder::RECORDER_STREAM_CAPACITY,
        );
    core.rt_recorder.attach_producer(rec_stream_tx);
    let recorder_shared = core.rt_recorder.shared();
    let recorder_assembly = Arc::new(super::recorder::RecorderAssembly::new(rec_stream_rx));
    let (zero_check_stream_tx, zero_check_stream_rx) =
        super::stream::channel::<crate::supervisor::ZeroCheckStreamEvent>(16);
    core.zero_check_stream_tx = Some(zero_check_stream_tx);
    let zero_check_contexts = Arc::new(Mutex::new(ZeroCheckContextStore::new()));
    let broker_dispatcher = Arc::new(BrokerDispatcher::new(
        Arc::clone(&broker),
        Arc::clone(&conn_lifecycle_client),
        Arc::clone(&reply_router),
        Arc::clone(&hub),
        core.terminal_capture_drain_handles(),
        session_terminal_rx,
        Arc::clone(&zero_check_contexts),
        exited.clone(),
    ));
    let control_exited_cv = Arc::new((Mutex::new(ControlExitState), Condvar::new()));
    let persist_worker_exited = Arc::new(AtomicBool::new(false));
    let persist_exited_cv = Arc::new((Mutex::new(false), Condvar::new()));
    let teardown_disable = Arc::new(TeardownDisable::default());
    let safe_hold_ctrl = Arc::new(super::safe_hold::SafeHoldControl::new());
    safe_hold_ctrl.progress.configure(cfg.period);
    let lifecycle = Arc::new(LifecycleControl::new(Arc::clone(&safe_hold_ctrl)));
    let stats = Arc::new(ExecutorStats::default());

    let shutdown_hold_error = Arc::new(Mutex::new(None));
    let persist_rep_rx = Arc::new(Mutex::new(persist_rep_rx));
    let maint_client = Arc::new(MaintClient::new(
        maint_req_tx,
        maint_rep_rx,
        exited.clone(),
        Arc::clone(&hub),
    ));
    let sinks = Arc::new(OffThreadSinks {
        diag_rx: Mutex::new(sinks::DiagReceiver::new(diag_rx, diag_amend_rx)),
        estop_reg: estop_reg.clone(),
        reclaim_state_rx: Mutex::new(reclaim_state_rx),
        reclaim_stop_rx: Mutex::new(reclaim_stop_rx),
        reclaim_traj_rx: Mutex::new(reclaim_traj_rx),
        reclaim_macro_rx: Mutex::new(reclaim_macro_rx),
        #[cfg(feature = "policy-runtime")]
        reclaim_policy_rx: Mutex::new(reclaim_policy_rx),
        reclaim_return_tx: Mutex::new(reclaim_return_tx),
        safety_log_rx: Mutex::new((safety_log_rx, 0, 0)),
        shutdown_hold_error: shutdown_hold_error.clone(),
        stats: stats.clone(),
        persist_rep_rx: persist_rep_rx.clone(),
        persist_worker_exited: persist_worker_exited.clone(),
        maint_client: maint_client.clone(),
        urgent_stop_client: urgent_stop_client.clone(),
        conn_lifecycle_client: conn_lifecycle_client.clone(),
        broker_dispatcher: broker_dispatcher.clone(),
        eviction_rx: Mutex::new(eviction_rx),
        servo_close_rx: Mutex::new(servo_close_rx),
        atomic_fenced_lease_gen,
        servo_dispatcher: Arc::clone(&servo_dispatcher),
        hub: Arc::clone(&hub),
        offload_reclaim_rx: Mutex::new(offload_reclaim_rx),
        recorder_assembly,
        recorder_shared,
        zero_check_contexts: Arc::clone(&zero_check_contexts),
    });

    let startup_bound = hooks
        .panic_disable_timeout
        .unwrap_or(crate::supervisor::PANIC_DISABLE_TIMEOUT);
    let restore_bound = if super::startup_restore::pending(&startup_status) {
        super::startup_restore::STARTUP_RESTORE_BUDGET
    } else {
        Duration::ZERO
    };
    let mapping_bound = if core.follower.as_deref() == Some("rebot-dm") {
        crate::supervisor::PANIC_DISABLE_TIMEOUT
    } else {
        Duration::ZERO
    };
    let startup_deadline =
        Instant::now() + startup_bound + mapping_bound + restore_bound + super::start_state::SURVEY_BUDGET;

    // Bind persistence first so its parked thread handle can be woken on job push.
    let persist_terminal_capture = core.terminal_capture_channel();
    let persist_park_thread = persist_worker.thread().clone();
    let persist_thread = match start_persist_worker(
        persist_worker,
        persist_job_rx,
        zero_check_stream_rx,
        Arc::clone(&zero_check_contexts),
        persist_cmd_tx,
        persist_rep_rx.clone(),
        watchdog_plan_tx,
        config_write_mutex,
        Arc::clone(&published_config),
        persist_stop.clone(),
        persist_official_untouched.clone(),
        Arc::clone(&publish_timed_out_action),
        Arc::clone(&publish_gate),
        exited.clone(),
        persist_worker_exited.clone(),
        persist_exited_cv.clone(),
        hub.clone(),
        persist_terminal_capture,
        hooks.clone(),
    ) {
        Ok(jh) => jh,
        Err(e) => {
            core.zero_check_stream_tx = None;
            return Err(SpawnExecutorError::BeforeTransfer {
                core,
                msg: format!("failed to start prespawned armd-persist: {e}"),
            });
        }
    };

    let startup_watch = crate::rt_core::writer_monitor::StartupWatch::new(
        startup_status.clone(), safe_hold_ctrl.progress.clone(),
    );
    let startup_gate = StartupGate::with_deadline(
        startup_deadline,
        startup_status.clone(),
        safe_hold_ctrl.progress.clone(),
    );
    let (core_tx, core_rx) = mpsc::sync_channel::<Box<SupervisorInner>>(1);
    let estop_state_caller = Arc::clone(&estop_state);
    let control_thread = {
        let cfg_clone = cfg.clone();
        let control_stop = control_stop.clone();
        let exited = exited.clone();
        let control_exited_cv = control_exited_cv.clone();
        let teardown_disable = teardown_disable.clone();
        let lifecycle_ctrl = Arc::clone(&lifecycle);
        let internal_fault_lane_ctrl = Arc::clone(&internal_fault_lane);
        let stats = stats.clone();
        let estop_overflow_gen = estop_overflow_gen.clone();
        let hub_clone = hub.clone();
        let persist_wake = persist_park_thread.clone();
        let persist_official_untouched_ctrl = persist_official_untouched.clone();
        let publish_timed_out_action_ctrl = Arc::clone(&publish_timed_out_action);
        let hooks = hooks.clone();
        let stop_requests_ctrl = stop_requests.clone();
        let closed_bitset_ctrl = Arc::clone(&closed_bitset);
        let startup_gate_ctrl = startup_gate.clone();
        let spawn_res = {
            let startup_buffers = StartupBuffers {
                seed_mounted_feedback,
                ready: Box::new_uninit(),
                notices: [
                    String::with_capacity(64),
                    String::with_capacity(160),
                    String::with_capacity(160),
                ],
            };
            control_worker.start(move || {
                let _control_thread_guard = ControlThreadGuard::enter();
                let _lock_counter_guard =
                    super::rt_gate::bind_executor_lock_counter(Arc::clone(&stats));
                let _panic_scope = crate::panic_coord::ControlPanicScope::enter();
                let monitor_control = lifecycle_ctrl.safe_hold.clone();
                let _writer_exit = crate::rt_core::writer_monitor::WriterExit(&monitor_control.progress);
                let Ok(mut core) = core_rx.recv() else {
                    return;
                };
                monitor_control.progress.enter(crate::rt_core::writer_monitor::Phase::Probe);
                if let Some(slot) = core.driver.as_mut() {
                    slot.bind_current_thread();
                }
                control_thread_main(
                    core,
                    engine,
                    cfg_clone,
                    initial_generation,
                    stop_requests_ctrl,
                    closed_bitset_ctrl,
                    startup_gate_ctrl,
                    startup_buffers,
                    control_stop,
                    exited,
                    control_exited_cv,
                    teardown_disable,
                    lifecycle_ctrl,
                    internal_fault_lane_ctrl,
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
                    persist_official_untouched_ctrl,
                    publish_timed_out_action_ctrl,
                    estop_state,
                    hub_clone,
                    hooks,
                );
            })
        };
        match spawn_res {
            Ok(jh) => jh,
            Err(e) => {
                stop_and_join_persist_bounded(
                    &persist_stop,
                    &persist_park_thread,
                    &persist_exited_cv,
                    persist_thread,
                    startup_deadline,
                );
                core.zero_check_stream_tx = None;
                return Err(SpawnExecutorError::BeforeTransfer {
                    core,
                    msg: format!("failed to start prespawned armd-control: {e}"),
                });
            }
        }
    };
    let monitor_start = {
        let hold = safe_hold_ctrl.clone();
        let estop = estop_state_caller.clone();
        let fence = internal_fault_lane.clone();
        // Startup can detach before installing the dispatcher, and the dispatcher can
        // close before the writer exits. Keep the entire off-thread endpoint bundle alive
        // through WriterExit so the writer cannot drop the last side of any of these rings.
        // A detached SAFE-HOLD retains the bounded ring contents until writer exit.
        let mut writer_endpoints = Some(Arc::clone(&sinks));
        let mut hung_since = None;
        stats.start_monitor_with(monitor_worker, move || {
            if hold.progress.finished.load(Ordering::Acquire) {
                drop(writer_endpoints.take());
                return true;
            }
            if hold.progress.poll(&estop, &fence) {
                hung_since = Some(Instant::now());
            } else if let Some(at) = hung_since.take_if(|_| !hold.writer_hung()) {
                tracing::warn!(hung_for_ms = at.elapsed().as_millis() as u64,
                    "armd control writer resumed after hang detection");
            }
            false
        })
    };
    let monitor_thread = match monitor_start {
        Ok(jh) => jh,
        Err(error) => {
            // The writer is still waiting for custody. Close its mailbox before
            // waiting for either startup worker, then return the original core.
            drop(core_tx);
            stop_and_join_persist_bounded(
                &persist_stop,
                &persist_park_thread,
                &persist_exited_cv,
                persist_thread,
                startup_deadline,
            );
            let _ = join_or_detach_until(control_thread, startup_deadline, "armd-control");
            core.zero_check_stream_tx = None;
            return Err(SpawnExecutorError::BeforeTransfer {
                core,
                msg: format!("failed to start prespawned armd-rt-monitor: {error}; check OS thread limits and retry RT executor startup"),
            });
        }
    };
    if let Err(mpsc::SendError(mut core)) = core_tx.send(core) {
        stop_and_join_persist_bounded(
            &persist_stop,
            &persist_park_thread,
            &persist_exited_cv,
            persist_thread,
            startup_deadline,
        );
        let _ = join_or_detach_until(control_thread, startup_deadline, "armd-control");
        let _ = join_or_detach_until(monitor_thread, startup_deadline, "armd-rt-monitor");
        core.zero_check_stream_tx = None;
        return Err(SpawnExecutorError::BeforeTransfer {
            core,
            msg: "armd-control exited before receiving core ownership".into(),
        });
    }

    let outcome = startup_gate.wait_until();
    let startup_deadline = startup_gate.deadline();
    let ready_payload = match outcome {
        StartupWaitOutcome::Ready(payload) => payload,
        StartupWaitOutcome::Failed(err) => {
            stop_and_join_persist_bounded(
                &persist_stop,
                &persist_park_thread,
                &persist_exited_cv,
                persist_thread,
                startup_deadline,
            );
            if matches!(err, SpawnExecutorError::FatalDetachedSafeHold { ref safe_hold, .. }
                if safe_hold.is_active()) {
                return Err(err);
            }
            let joined = join_or_detach_until(control_thread, startup_deadline, "armd-control");
            if !joined {
                estop_state_caller.request_safe_hold_entry();
                internal_fault_lane.latch_control_safe_hold_fence();
                if let SpawnExecutorError::Fatal(msg) = err {
                    return Err(SpawnExecutorError::FatalDetachedSafeHold {
                        msg,
                        safe_hold: Arc::clone(&lifecycle.safe_hold),
                        control_stop: Arc::clone(&control_stop),
                    });
                }
            }
            return Err(err);
        }
        StartupWaitOutcome::TimedOut => {
            // Driver stalled during preflight or startup init: latch E-stop + command fence,
            // detach `armd-control` (late worker sees `TimedOut` and enters SAFE-HOLD if
            // energized/unknown without probe-and-disable), and clean up persistence under the
            // SAME `startup_deadline` (no fresh +50ms cushion). Return `FatalDetachedSafeHold`
            // so `ArmSupervisor` keeps an authoritative process-exit endpoint for the detached
            // writer.
            estop_state_caller.request_watchdog_estop();
            internal_fault_lane.latch_control_safe_hold_fence();
            exited.store(true, Ordering::Release);
            stop_and_join_persist_bounded(
                &persist_stop,
                &persist_park_thread,
                &persist_exited_cv,
                persist_thread,
                startup_deadline,
            );
            safe_hold_ctrl.mark_startup_worker_overdue();
            drop(control_thread);
            return Err(SpawnExecutorError::FatalDetachedSafeHold {
                msg: "RT executor startup timed out".into(),
                safe_hold: safe_hold_ctrl,
                control_stop,
            });
        }
    };
    let executor_thread_id = ready_payload.tid;

    // Attach executor ack consumer to EstopRegistry atomically before returning handle.
    estop_reg
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .attach_executor(estop_ack_rx, estop_overflow_gen, exited.clone());

    let shared = Arc::new(RtExecutorShared {
        boot: cfg.boot,
        broker,
        reply_router,
        target_writer: target_writer_handle,
        servo_dispatcher,
        stop_requests,
        estop_state: estop_state_caller,
        stats,
        maint_client,
        urgent_stop_client,
        conn_lifecycle_client,
        broker_dispatcher,
        hub,
        tick_stats,
        sinks: sinks.clone(),
        executor_thread_id,
        control_stop,
        persist_stop,
        publish_gate,
        handback_publish_gate_timeout,
        exited,
        control_rt_state: std::sync::atomic::AtomicU8::new(RT_STATE_RUNNING),
        _control_exited_cv: control_exited_cv,
        #[cfg(any(test, feature = "testing"))]
        persist_worker_exited,
        persist_exited_cv,
        shutdown_confirmed: Arc::new(AtomicBool::new(false)),
        teardown_disable,
        teardown_disable_timeout: startup_bound,
        lifecycle,
        internal_fault_lane,
        persist_thread: Mutex::new(Some(persist_thread)),
        control_thread_handle: control_thread.thread().clone(),
        control_thread: Mutex::new(Some(control_thread)),
        monitor_thread: Mutex::new(Some(monitor_thread)),
        persist_park_thread,
        clock: hooks.clock.clone(),
        baseline_identity,
        zero_check_contexts,
    });
    Ok((RtExecutorHandle { shared }, sinks, ready_payload, startup_gate, startup_watch))
}


/// Socket-free startup fixture controls, configured before spawning the writer.
#[cfg(feature = "testing")]
#[doc(hidden)]
pub struct StartupRaceHooks {
    pub clock: crate::transport::MockClock,
    pub on_commit_check: Arc<dyn Fn(bool) + Send + Sync>,
}

pub(super) enum StartupSlot {
    Pending,
    Ready(Box<StartupReadyPayload>),
    Failed(SpawnExecutorError),
    TimedOut,
    Taken,
}

pub(super) enum StartupWaitOutcome {
    Ready(Box<StartupReadyPayload>),
    Failed(SpawnExecutorError),
    TimedOut,
}

pub(super) const ACT_PENDING: u8 = 0;
pub(super) const ACT_ACTIVATED: u8 = 1;
pub(super) const ACT_ABORTED: u8 = 2;

pub(super) struct StartupGateInner {
    deadline: Mutex<Instant>,
    startup_status: Arc<super::safe_hold::SafeHoldControl>,
    progress: Arc<WriterProgress>,
    pub(super) slot: Mutex<StartupSlot>,
    pub(super) cv: Condvar,
    pub(super) activation: AtomicU8,
    pub(super) control_thread: Mutex<Option<Thread>>,
}

/// Single-authority synchronized startup slot carrying BOTH the readiness decision AND any
/// staged startup / rollback payload atomically under one mutex/condvar, enforcing ONE
/// absolute `deadline` under the mutex on every terminal transition (R5 Major 1 & Major 2 / M2).
#[derive(Clone)]
pub(crate) struct StartupGate(Arc<StartupGateInner>);

impl StartupGate {
    pub(super) fn with_deadline(
        deadline: Instant,
        startup_status: Arc<super::safe_hold::SafeHoldControl>,
        progress: Arc<WriterProgress>,
    ) -> Self {
        Self(Arc::new(StartupGateInner {
            deadline: Mutex::new(deadline),
            startup_status,
            progress,
            slot: Mutex::new(StartupSlot::Pending),
            cv: Condvar::new(),
            activation: AtomicU8::new(ACT_PENDING),
            control_thread: Mutex::new(None),
        }))
    }

    pub(super) fn restore_timeout(&self, core: &mut SupervisorInner, progress: &crate::rt_core::writer_monitor::WriterProgress) {
        super::startup_restore::run_monitored(core, &self.0.startup_status, self.deadline(), &|| self.expired() || progress.tripped(), Some(progress));
    }

    fn deadline(&self) -> Instant {
        *self.0.deadline.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn update_pending_deadline(&self, new_deadline: Instant) -> bool {
        let mut slot = self.0.slot.lock().unwrap_or_else(|e| e.into_inner());
        self.expire_if_past_deadline(&mut slot);
        if !matches!(*slot, StartupSlot::Pending) {
            return false;
        }
        *self.0.deadline.lock().unwrap_or_else(|e| e.into_inner()) = new_deadline;
        self.0.cv.notify_all();
        true
    }

    pub(super) fn extend_silent_deadline(&self, next: Instant) -> bool {
        self.update_pending_deadline(next + super::start_state::SURVEY_BUDGET
            + crate::supervisor::PANIC_DISABLE_TIMEOUT)
    }

    pub(super) fn resume_startup(&self) -> bool {
        let restore = if super::startup_restore::pending(&self.0.startup_status) {
            super::startup_restore::STARTUP_RESTORE_BUDGET
        } else {
            Duration::ZERO
        };
        self.update_pending_deadline(Instant::now() + restore + crate::supervisor::PANIC_DISABLE_TIMEOUT)
    }

    pub(super) fn publish_start_state(&self, state: super::start_state::StartState, fault: Option<(usize, u8)>) {
        let fault = fault.filter(|_| state == super::start_state::StartState::Faulted);
        self.0.startup_status.publish_start_state(state, fault);
    }

    pub(super) fn startup_status(&self) -> Arc<super::safe_hold::SafeHoldControl> {
        Arc::clone(&self.0.startup_status)
    }

    pub(super) fn startup_cancelled(&self) -> bool {
        self.0.startup_status.startup_cancelled()
    }

    fn remaining(&self) -> Duration {
        self.remaining_at(Instant::now())
    }

    fn remaining_at(&self, now: Instant) -> Duration {
        let deadline = self.deadline();
        let wall = deadline.saturating_duration_since(now);
        #[cfg(feature = "testing")]
        if let Some(hooks) = self.0.startup_status.startup_race_hooks.get() {
            let simulated = deadline.saturating_duration_since(hooks.clock.now());
            return wall.min(simulated);
        }
        wall
    }

    pub(crate) fn expired(&self) -> bool {
        self.remaining().is_zero()
    }

    pub(crate) fn check_commit_hook(&self, _final_check: bool) {
        #[cfg(feature = "testing")]
        if let Some(hooks) = self.0.startup_status.startup_race_hooks.get() {
            (hooks.on_commit_check)(_final_check);
        }
    }

    #[inline]
    pub(super) fn expire_if_past_deadline(&self, g: &mut StartupSlot) {
        if matches!(*g, StartupSlot::Pending) && self.expired() {
            *g = StartupSlot::TimedOut;
            self.0.cv.notify_all();
        }
    }

    pub(super) fn is_timed_out(&self) -> bool {
        let mut g = self.0.slot.lock().unwrap_or_else(|e| e.into_inner());
        self.expire_if_past_deadline(&mut g);
        matches!(*g, StartupSlot::TimedOut)
    }

    pub(super) fn try_settle_ready(
        &self,
        payload: Box<StartupReadyPayload>,
    ) -> Result<(), Box<StartupReadyPayload>> {
        let mut g = self.0.slot.lock().unwrap_or_else(|e| e.into_inner());
        self.expire_if_past_deadline(&mut g);
        if !matches!(*g, StartupSlot::Pending) {
            return Err(payload);
        }
        *self.0.control_thread.lock().unwrap_or_else(|e| e.into_inner()) = Some(thread::current());
        self.0.progress.enter_activation_wait(self.deadline());
        *g = StartupSlot::Ready(payload);
        self.0.cv.notify_all();
        Ok(())
    }

    /// Attempts to publish `err` as the single startup outcome under the gate deadline.
    /// Writer custody is independent of the result slot, including after a caller timeout.
    pub(super) fn try_settle_failed(&self, err: SpawnExecutorError) {
        let mut g = self.0.slot.lock().unwrap_or_else(|e| e.into_inner());
        self.expire_if_past_deadline(&mut g);
        if matches!(*g, StartupSlot::Pending) {
            *g = StartupSlot::Failed(err);
            self.0.cv.notify_all();
        }
    }

    pub(super) fn probe_deadline(&self) -> Instant {
        self.deadline().min(Instant::now() + crate::supervisor::PANIC_DISABLE_TIMEOUT)
    }

    pub(super) fn wait_until(&self) -> StartupWaitOutcome {
        let mut g = self.0.slot.lock().unwrap_or_else(|e| e.into_inner());
        loop {
            self.expire_if_past_deadline(&mut g);
            if !matches!(*g, StartupSlot::Pending) {
                break;
            }
            let rem = self.remaining();
            if rem.is_zero() {
                *g = StartupSlot::TimedOut;
                return StartupWaitOutcome::TimedOut;
            }
            #[cfg(feature = "testing")]
            let rem = if self.0.startup_status.startup_race_hooks.get().is_some() {
                rem.min(Duration::from_millis(1))
            } else {
                rem
            };
            let (next, _) = self
                .0
                .cv
                .wait_timeout(g, rem)
                .unwrap_or_else(|e| e.into_inner());
            g = next;
            if matches!(*g, StartupSlot::Pending) && self.expired() {
                *g = StartupSlot::TimedOut;
                return StartupWaitOutcome::TimedOut;
            }
        }
        if matches!(*g, StartupSlot::TimedOut) {
            return StartupWaitOutcome::TimedOut;
        }
        match std::mem::replace(&mut *g, StartupSlot::Taken) {
            StartupSlot::Ready(payload) => StartupWaitOutcome::Ready(payload),
            StartupSlot::Failed(err) => StartupWaitOutcome::Failed(err),
            StartupSlot::TimedOut | StartupSlot::Pending | StartupSlot::Taken => {
                StartupWaitOutcome::TimedOut
            }
        }
    }

    /// Holds the activation gate while staging the mutex-protected route.
    /// The reservation CAS is the commit point. On success, publish the
    /// lock-free mode before the worker can leave the gate.
    pub(crate) fn mark_activated(
        &self,
        stage: impl FnOnce() -> bool,
        publish_mode: impl FnOnce(),
    ) -> bool {
        self.mark_activated_with_clock(stage, publish_mode, Instant::now)
    }

    fn mark_activated_with_clock(
        &self,
        stage: impl FnOnce() -> bool,
        publish_mode: impl FnOnce(),
        now: impl Fn() -> Instant,
    ) -> bool {
        let worker = self.0.control_thread.lock().unwrap_or_else(|e| e.into_inner());
        if self.0.activation.load(Ordering::Acquire) != ACT_PENDING || self.expired() {
            return false;
        }
        let Some(activation) = self.0.progress.reserve_activation() else {
            return false;
        };
        if !stage() || !activation.try_commit(now, |now| !self.remaining_at(now).is_zero()) {
            return false;
        }
        publish_mode();
        self.0.activation.store(ACT_ACTIVATED, Ordering::Release);
        if let Some(worker) = worker.as_ref() {
            worker.unpark();
        }
        true
    }

    /// Revokes activation while the worker is still parked.
    pub(crate) fn mark_aborted(&self) {
        let worker = self.0.control_thread.lock().unwrap_or_else(|e| e.into_inner());
        if self.0.activation.load(Ordering::Acquire) == ACT_PENDING {
            self.0.activation.store(ACT_ABORTED, Ordering::Release);
        }
        if let Some(worker) = worker.as_ref() {
            worker.unpark();
        }
    }

    /// `armd-control` waits on the activation barrier up to `self.0.deadline` before entering
    /// Release #1 so readers never observe mixed startup generations.
    pub(super) fn wait_activation(&self) -> bool {
        loop {
            match self.0.activation.load(Ordering::Acquire) {
                ACT_ACTIVATED => return true,
                ACT_ABORTED => return false,
                _ => {}
            }
            let rem = self.remaining();
            if rem.is_zero() {
                self.mark_aborted();
                return self.0.activation.load(Ordering::Acquire) == ACT_ACTIVATED;
            }
            thread::park_timeout(rem.min(Duration::from_millis(1)));
        }
    }
}


/// Lock-free offload helper for `armd-control`: pushes a heap-owning item into `offload_reclaim_tx`
/// and never drops/frees it on `armd-control` if the ring is full (B8).
#[inline]
pub(super) fn push_offload_no_rt_free(tx: &mut Producer<OffloadReclaim>, item: OffloadReclaim) {
    if let Err(rtrb::PushError::Full(rejected)) = tx.push(item) {
        std::mem::forget(rejected);
    }
}

/// RAII fallback guard on `armd-control`: if startup exits or unwinds unexpectedly before
/// settling `StartupGate`, latches shared E-stop BEFORE publishing terminal failure.
/// Once `settled = true`, `Drop` is strictly lock-free and allocation-free (B8).
pub(super) struct StartupAbortGuard {
    pub(super) settled: bool,
    pub(super) gate: StartupGate,
    pub(super) estop_state: Arc<crate::rt_core::urgent::EstopState>,
    pub(super) exited: Arc<AtomicBool>,
    pub(super) hub: Arc<StateHub>,
}

impl Drop for StartupAbortGuard {
    fn drop(&mut self) {
        if self.settled {
            return;
        }
        let still_pending = matches!(
            *self.gate.0.slot.lock().unwrap_or_else(|e| e.into_inner()),
            StartupSlot::Pending
        );
        if still_pending {
            self.estop_state.latch();
            self.gate.try_settle_failed(SpawnExecutorError::Fatal(
                "armd-control exited unexpectedly before signaling readiness".into(),
            ));
            self.exited.store(true, Ordering::Release);
            self.hub.wake();
        }
    }
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::panic_coord::InternalFaultLane;
    use crate::rt_core::safe_hold::SafeHoldControl;
    use crate::rt_core::urgent::EstopState;

    fn waiting_for_activation() -> (StartupGate, Arc<WriterProgress>, Instant) {
        let startup_status = Arc::new(SafeHoldControl::new());
        let progress = Arc::new(WriterProgress::new());
        let startup_window = Duration::from_secs(30);
        // Simulate the old cutoff inside the new staging allowance, without
        // requiring the test thread to activate at a precise wall-clock time.
        progress.configure(startup_window);
        let deadline = Instant::now() + startup_window;
        progress.enter_activation_wait(deadline);
        (
            StartupGate::with_deadline(deadline, startup_status, progress.clone()),
            progress,
            deadline,
        )
    }

    #[test]
    fn activation_rearms_staging_after_the_routing_commit() {
        let (gate, progress, deadline) = waiting_for_activation();
        let estop = EstopState::new();
        let fence = InternalFaultLane::default();

        let after_both_deadlines = deadline + Duration::from_secs(90);
        assert!(gate.mark_activated(|| {
            assert!(!progress.poll_at_for_test(deadline, &estop, &fence));
            assert!(!estop.is_latched());
            assert!(!fence.is_fenced());
            true
        }, || {}));
        assert!(gate.wait_activation());
        assert!(progress.poll_at_for_test(after_both_deadlines, &estop, &fence));
    }

    #[test]
    fn routing_commit_and_watchdog_claim_have_one_winner() {
        for monitor_first in [true, false] {
            let (gate, progress, deadline) = waiting_for_activation();
            let estop = EstopState::new();
            let fence = InternalFaultLane::default();
            let deferred_poll = std::cell::RefCell::new(None);
            let routed = std::cell::Cell::new(false);
            let activated = gate.mark_activated(
                || {
                    let poll = progress.sample_poll_for_test(
                        deadline + Duration::from_secs(90), &estop, &fence,
                    );
                    if monitor_first {
                        assert!(poll());
                    } else {
                        deferred_poll.replace(Some(poll));
                    }
                    true
                },
                || routed.set(true),
            );
            if let Some(poll) = deferred_poll.into_inner() {
                assert!(!poll(), "stale monitor sample cannot claim the committed route");
            }
            let routed = routed.get();
            assert_eq!(routed, !monitor_first);
            assert_eq!(activated, routed);
            assert_eq!(progress.hung(), monitor_first);
            assert_eq!(estop.is_latched(), monitor_first);
            assert_eq!(fence.is_fenced(), monitor_first);
            assert_eq!(gate.0.activation.load(Ordering::Acquire), if routed { ACT_ACTIVATED } else { ACT_PENDING });
        }
    }

    #[test]
    fn routing_commit_refuses_without_a_monitor_poll_when_either_bound_expires() {
        for absolute in [true, false] {
            for crosses_during_cas in [true, false] {
                let (gate, progress, deadline) = waiting_for_activation();
                let before = Instant::now();
                let cutoff = if absolute {
                    deadline
                } else {
                    // The phase bound expires before the absolute startup deadline.
                    progress.configure(Duration::from_secs(1));
                    before + Duration::from_secs(3)
                };
                let clock_reads = std::cell::Cell::new(0);
                let now = || {
                    let n = clock_reads.get();
                    clock_reads.set(n + 1);
                    if crosses_during_cas && n == 0 { before } else { cutoff }
                };
                let mut routed = false;
                assert!(!gate.mark_activated_with_clock(|| true, || routed = true, now));
                assert!(!routed);
                assert!(!progress.hung());
                assert_eq!(gate.0.activation.load(Ordering::Acquire), ACT_PENDING);
            }
        }
    }

    #[test]
    fn activation_refusal_and_unwind_restore_the_wait_deadline() {
        for unwind in [false, true] {
            let (gate, progress, deadline) = waiting_for_activation();
            let estop = EstopState::new();
            let fence = InternalFaultLane::default();
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                gate.mark_activated(|| {
                    assert!(!progress.poll_at_for_test(deadline, &estop, &fence));
                    assert!(!unwind, "injected publication unwind");
                    false
                }, || panic!("routing published after refusal"))
            }));
            if unwind {
                assert!(result.is_err());
            } else {
                assert!(!result.unwrap());
            }
            assert_eq!(gate.0.activation.load(Ordering::Acquire), ACT_PENDING);
            assert!(progress.poll_at_for_test(
                deadline + Duration::from_secs(60) + crate::rt_core::writer_monitor::POLL_INTERVAL,
                &estop, &fence,
            ));
            assert!(progress.hung());
        }
    }

    #[test]
    fn activation_refuses_a_trip_and_preserves_its_alarm() {
        let (gate, progress, deadline) = waiting_for_activation();
        let estop = EstopState::new();
        let fence = InternalFaultLane::default();
        assert!(progress.poll_at_for_test(
            deadline + Duration::from_secs(60) + crate::rt_core::writer_monitor::POLL_INTERVAL,
            &estop,
            &fence,
        ));
        assert!(progress.hung());
        assert!(!gate.mark_activated(|| panic!("routing staged after a watchdog claim"), || panic!("routing published after a watchdog claim")));
        assert!(progress.hung());
        assert!(estop.is_latched());
        assert!(fence.is_fenced());
        assert_eq!(gate.0.activation.load(Ordering::Acquire), ACT_PENDING);
    }
}
