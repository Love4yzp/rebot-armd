//! Off-RT persistence worker thread and `CommonCommitWorker` backend.

use super::*;

/// Post-activation disk publication result reported by `armd-persist` via `PersistCmd::Published`.
pub(super) enum PersistPublishOutcome {
    Published,
    RenameError { message: String },
    DirFsyncUnconfirmed { warning: String },
}

pub(super) enum PersistCmd {
    Reserve {
        action_id: u64,
        base_revision: u64,
        connection_id: u64,
        lease_owner: Option<(crate::model::HolderLabel, u64)>,
        estop_epoch: u64,
        stop_gen: u64,
        deadline: Instant,
        new_policy: GripperPolicy,
        jaw_opening: Option<JawOpening>,
        probe: Option<Box<dyn Any + Send>>,
        code_buf: String,
        msg_buf: String,
    },
    VerifyAuthority {
        action_id: u64,
        reservation: Reservation,
        proposal: ConfigProposal,
        auth: super::requests::config::ConfigAuthContext,
        base_revision: u64,
        code_buf: String,
        msg_buf: String,
    },
    Fail {
        action_id: u64,
        code: String,
        message: String,
        unused_policy: Option<GripperPolicy>,
        unused_jaw: Option<JawOpening>,
    },
    Abort {
        action_id: u64,
        reservation: Reservation,
        code: String,
        message: String,
        unused_policy: Option<GripperPolicy>,
        unused_jaw: Option<JawOpening>,
    },
    Persisted {
        action_id: u64,
        reservation: Reservation,
        code_buf: String,
        msg_buf: String,
    },
    DirSyncFailed {
        action_id: u64,
        reservation: Reservation,
        warning: String,
        unused_policy: Option<GripperPolicy>,
        unused_jaw: Option<JawOpening>,
        msg_buf: String,
    },
    Activate {
        action_id: u64,
        reservation: Reservation,
        proposal: ConfigProposal,
        auth: super::requests::config::ConfigAuthContext,
        base_revision: u64,
        offset_rad: f32,
        new_policy: GripperPolicy,
        new_jaw: Option<JawOpening>,
        operator_revoked: bool,
        code_buf: String,
        msg_buf: String,
    },
    Published {
        action_id: u64,
        outcome: PersistPublishOutcome,
    },
}

// Zero-allocation RT reply enum; boxing `Reserved` would heap-allocate on `armd-control`.
#[allow(clippy::large_enum_variant)]
pub(super) enum PersistReply {
    Reserved {
        reservation: Option<(
            Reservation,
            ConfigProposal,
            super::requests::config::ConfigAuthContext,
        )>,
        policy: Option<GripperPolicy>,
        returned_jaw: Option<JawOpening>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    Verified {
        reservation: Option<Reservation>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    Persisted {
        reservation: Option<Reservation>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    Done {
        _returned_policy: Option<GripperPolicy>,
        _returned_jaw: Option<JawOpening>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_warning: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    Activated {
        activated_revision: u64,
        _returned_policy: Option<GripperPolicy>,
        _returned_jaw: Option<JawOpening>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_warning: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    PublishedAck {
        _returned_msg: Option<String>,
        _returned_warning: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
}

#[allow(clippy::too_many_arguments)]
pub(super) fn spawn_persist_worker(
    mut job_rx: Consumer<PendingZeroCheckPersist>,
    mut zero_check_stream_rx: super::stream::StreamConsumer<crate::supervisor::ZeroCheckStreamEvent>,
    zero_check_contexts: Arc<Mutex<ZeroCheckContextStore>>,
    mut cmd_tx: Producer<PersistCmd>,
    rep_rx: Arc<Mutex<Consumer<PersistReply>>>,
    mut watchdog_plan_tx: Producer<WatchdogParkPlan>,
    config_write_mutex: Arc<tokio::sync::Mutex<()>>,
    published_config: Arc<super::requests::config::PublishedConfigHub>,
    persist_stop: Arc<AtomicBool>,
    persist_official_untouched: Arc<AtomicBool>,
    publish_timed_out_action: Arc<AtomicU64>,
    publish_gate: Arc<PublishGate>,
    control_exited: Arc<AtomicBool>,
    persist_worker_exited: Arc<AtomicBool>,
    persist_exited_cv: Arc<(Mutex<bool>, Condvar)>,
    hub: Arc<StateHub>,
    terminal_capture: Option<Arc<crate::supervisor::terminal_capture::TerminalCaptureChannel>>,
    hooks: PersistTestHooks,
) -> std::io::Result<JoinHandle<()>> {
    fn mirror_persist_cmd_text(
        ch: Option<&crate::supervisor::terminal_capture::TerminalCaptureChannel>,
        cmd: &PersistCmd,
    ) {
        let Some(ch) = ch else {
            return;
        };
        match cmd {
            PersistCmd::Fail { action_id, message, .. }
            | PersistCmd::Abort { action_id, message, .. } => {
                ch.mirror_action_message(*action_id, message);
            }
            PersistCmd::DirSyncFailed {
                action_id, warning, ..
            } => {
                ch.mirror_action_durability_warning(*action_id, warning);
            }
            _ => {}
        }
    }

    struct ExitFlag(
        Arc<AtomicBool>,
        Arc<(Mutex<bool>, Condvar)>,
        Arc<StateHub>,
        Arc<Mutex<ZeroCheckContextStore>>,
    );
    impl Drop for ExitFlag {
        fn drop(&mut self) {
            self.3.lock().unwrap_or_else(|e| e.into_inner()).close_and_clear();
            self.0.store(true, Ordering::Release);
            *self.1 .0.lock().unwrap_or_else(|e| e.into_inner()) = true;
            self.1 .1.notify_all();
            self.2.wake();
        }
    }

    thread::Builder::new().name("armd-persist".into()).spawn(move || {
        let hub_watch = Arc::clone(&hub);
        let hub_for_refresh = Arc::clone(&hub);
        let zero_check_contexts_worker = Arc::clone(&zero_check_contexts);
        let _exit_guard = ExitFlag(
            persist_worker_exited,
            persist_exited_cv,
            hub,
            zero_check_contexts,
        );
        let mut last_sent_watchdog_park: Option<(u64, u8)> = None;
        let push_cmd = |tx: &mut Producer<PersistCmd>, mut cmd: PersistCmd, stop: &AtomicBool, dead: &AtomicBool| -> bool {
            mirror_persist_cmd_text(terminal_capture.as_deref(), &cmd);
            match &mut cmd {
                PersistCmd::Fail { message, .. } | PersistCmd::Abort { message, .. } => {
                    *message = truncate_rt_diagnostic(std::mem::take(message), 256);
                }
                PersistCmd::DirSyncFailed { warning, .. } => {
                    *warning = truncate_rt_diagnostic(std::mem::take(warning), 256);
                }
                _ => {}
            }
            let mut pending = Some(cmd);
            while let Some(c) = pending.take() {
                if stop.load(Ordering::Acquire) || dead.load(Ordering::Acquire) || tx.is_abandoned() {
                    return false;
                }
                match tx.push(c) {
                    Ok(()) => return true,
                    Err(rtrb::PushError::Full(c)) => {
                        pending = Some(c);
                        thread::park_timeout(Duration::from_millis(1));
                    }
                }
            }
            true
        };
        let wait_reply = |rx: &Arc<Mutex<Consumer<PersistReply>>>, stop: &AtomicBool, dead: &AtomicBool| -> Option<PersistReply> {
            loop {
                if let Ok(rep) = rx.lock().unwrap_or_else(|e| e.into_inner()).pop() {
                    return Some(rep);
                }
                if stop.load(Ordering::Acquire) || dead.load(Ordering::Acquire) {
                    return None;
                }
                thread::park_timeout(Duration::from_millis(1));
            }
        };

        while !persist_stop.load(Ordering::Acquire) && !control_exited.load(Ordering::Acquire) {
            if let Some(snap) = hub_watch.latest() {
                let wd_gen = snap.rt.watchdog_park_pending_gen;
                if wd_gen != 0 {
                    let key = (wd_gen, snap.rt.watchdog_park_pending_attempt);
                    if last_sent_watchdog_park != Some(key) {
                        let plan = match hub_watch.motion_config().and_then(|cfg| {
                            super::requests::motion::MotionPlanSnapshot::from_published(&snap, cfg)
                        }) {
                            Some(plan_snap) => match super::requests::motion::prepare_motion(
                                &plan_snap,
                                &super::requests::motion::MotionRequest::park(),
                            ) {
                                Ok(p) => Ok(p.slot),
                                Err(e) => {
                                    let mut msg = crate::safety::BoundedText::<160>::empty();
                                    let _ = core::fmt::write(&mut msg, format_args!("watchdog park could not be planned: {e}"));
                                    Err(msg)
                                }
                            },
                            None => Err(crate::safety::BoundedText::new("watchdog park snapshot or motion config unavailable")),
                        };
                        if watchdog_plan_tx.push(WatchdogParkPlan { generation: key.0, attempt: key.1, plan }).is_ok() {
                            last_sent_watchdog_park = Some(key);
                        }
                    }
                }
            }
            if hooks.pause_persist_worker.as_ref().is_some_and(|p| p.load(Ordering::Acquire)) {
                thread::park_timeout(Duration::from_millis(2));
                continue;
            }
            let mut next_job: Option<PendingZeroCheckPersist> = None;
            while let Some(sample) = zero_check_stream_rx.try_pop() {
                match sample.payload {
                    crate::supervisor::ZeroCheckStreamEvent::Discard { persist_ctx_id } => {
                        zero_check_contexts_worker
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .remove(persist_ctx_id);
                    }
                    crate::supervisor::ZeroCheckStreamEvent::Persist {
                        action_id,
                        offset_rad,
                        base_revision,
                        connection_id,
                        lease_owner,
                        estop_epoch,
                        stop_gen,
                        deadline,
                        persist_ctx_id,
                        worker_ticket: _,
                    } => {
                        let ctx = zero_check_contexts_worker
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .take(persist_ctx_id);
                        if let Some(ctx) = ctx {
                            next_job = Some(PendingZeroCheckPersist {
                                action_id,
                                offset_rad,
                                base_revision,
                                connection_id,
                                lease_owner,
                                estop_epoch,
                                stop_gen,
                                deadline,
                                ctx,
                            });
                            break;
                        }
                        let _ = push_cmd(
                            &mut cmd_tx,
                            PersistCmd::Fail {
                                action_id,
                                code: "PERSIST_FAILED".into(),
                                message: "Gripper zero-check persistence context unavailable".into(),
                                unused_policy: None,
                                unused_jaw: None,
                            },
                            &persist_stop,
                            &control_exited,
                        );
                        let _ = wait_reply(&rep_rx, &persist_stop, &control_exited);
                        if hooks.exit_after_first_job {
                            break;
                        }
                    }
                }
            }
            let job = match next_job {
                Some(j) => j,
                None => match job_rx.pop() {
                    Ok(j) => j,
                    Err(_) => {
                        thread::park_timeout(Duration::from_millis(2));
                        continue;
                    }
                },
            };
            // Stop-aware AND deadline-bounded config write lock acquisition: teardown unparks
            // this thread and sets `persist_stop`, and exceeding `job.deadline` before reservation
            // settles the action + PR0B session cleanly as `DEADLINE_EXPIRED` without touching disk.
            let mut deadline_expired = false;
            let _cw = loop {
                if persist_stop.load(Ordering::Acquire) || control_exited.load(Ordering::Acquire) {
                    return;
                }
                if Instant::now() > job.deadline {
                    deadline_expired = true;
                    break None;
                }
                match config_write_mutex.try_lock() {
                    Ok(guard) => break Some(guard),
                    Err(_) => thread::park_timeout(Duration::from_millis(2)),
                }
            };
            if deadline_expired {
                let _ = push_cmd(
                    &mut cmd_tx,
                    PersistCmd::Fail {
                        action_id: job.action_id,
                        code: "DEADLINE_EXPIRED".into(),
                        message: "Gripper calibration persistence deadline expired before reservation".into(),
                        unused_policy: None,
                        unused_jaw: job.ctx.jaw_opening,
                    },
                    &persist_stop,
                    &control_exited,
                );
                let _ = wait_reply(&rep_rx, &persist_stop, &control_exited);
                if hooks.exit_after_first_job {
                    break;
                }
                continue;
            }
            let _cw = _cw.expect("mutex guard acquired when deadline not expired");
            let auth_ok = job
                .ctx
                .operator_auth
                .as_ref()
                .is_none_or(|(a, tok)| !a.is_enforced() || a.is_operator(tok.as_deref()));
            if !auth_ok {
                let _ = push_cmd(
                    &mut cmd_tx,
                    PersistCmd::Fail {
                        action_id: job.action_id,
                        code: "OPERATOR_REQUIRED".into(),
                        message: "Operator session expired or locked before gripper calibration persisted".into(),
                        unused_policy: None,
                        unused_jaw: job.ctx.jaw_opening,
                    },
                    &persist_stop,
                    &control_exited,
                );
                let _ = wait_reply(&rep_rx, &persist_stop, &control_exited);
                continue;
            }
            // Validate, build candidate GripperPolicy, and serialize JSON completely off `armd-control`.
            let candidate_policy = match SupervisorInner::validate_gripper_calibration_off_thread(
                job.ctx.base_gripper_policy.as_ref(),
                job.ctx.jaw_opening.as_ref(),
                job.ctx.gripper_limit.as_ref(),
                job.ctx.active_tool_is_stock,
                Some(job.offset_rad),
                job.ctx.jaw_opening.as_ref(),
            ) {
                Ok(p) => p,
                Err(e) => {
                    let _ = push_cmd(
                        &mut cmd_tx,
                        PersistCmd::Fail {
                            action_id: job.action_id,
                            code: "INVALID_CALIBRATION".into(),
                            message: e,
                            unused_policy: None,
                            unused_jaw: job.ctx.jaw_opening,
                        },
                        &persist_stop,
                        &control_exited,
                    );
                    let _ = wait_reply(&rep_rx, &persist_stop, &control_exited);
                    if hooks.exit_after_first_job { break; }
                    continue;
                }
            };
            let mut backend = ExecutorPersistBackend {
                cmd_tx: &mut cmd_tx,
                rep_rx: &rep_rx,
                published_config: &published_config,
                hub: &hub_for_refresh,
                terminal_capture: terminal_capture.as_deref(),
                persist_stop: &persist_stop,
                official_file_untouched: &persist_official_untouched,
                publish_timed_out_action: &publish_timed_out_action,
                publish_gate: &publish_gate,
                control_exited: &control_exited,
                hooks: &hooks,
                job,
                candidate_policy: Some(candidate_policy),
                new_policy: None,
                new_jaw: None,
                reservation: None,
                proposal: None,
                auth: None,
                official_path: None,
                activated: false,
                published: false,
            };
            let res = super::requests::config::run_common_commit_sync(&mut backend);
            drop(_cw);
            // FOLLOW-UP: other config domains (and legacy) still rename the candidate over the
            // official path before activation; propose the same `.pending` + rename-after-activate
            // ordering for them so a refused candidate never loads on restart.
            // Unlink `.pending` on any pre-activation failure or handback stop while the official
            // file is untouched; only an injected post-activation worker crash (`activated &&
            // !persist_stop`) leaves `.pending` behind for startup cleanup verification.
            let post_activation_crash = backend.activated
                && matches!(
                    res,
                    Err(super::requests::config::ZeroCheckCommitStop::WorkerDisconnected)
                )
                && !persist_stop.load(Ordering::Acquire);
            if !backend.published && !post_activation_crash {
                backend.discard_pending();
            }
            if matches!(res, Err(super::requests::config::ZeroCheckCommitStop::WorkerDisconnected))
                || hooks.exit_after_first_job
            {
                break;
            }
        }
    })
}

