//! Control-thread persistence queue servicing, zero-check settlement, and command handling.

use super::*;

impl ControlState {

    pub(super) fn push_persist_reply_or_retain(&mut self, reply: PersistReply, core: &SupervisorInner) {
        match self.persist_rep_tx.push(reply) {
            Ok(()) => {
                self.persist_wake.unpark();
                core.core.hub().wake();
            }
            Err(rtrb::PushError::Full(reply)) => {
                debug_assert!(
                    self.pending_persist_reply.is_none(),
                    "persist reply headroom rule violated: pending_persist_reply already occupied"
                );
                self.pending_persist_reply = Some(reply);
            }
        }
    }

    pub(super) fn push_persist_reply_or_offload(&mut self, reply: PersistReply) {
        if let Err(rtrb::PushError::Full(reply)) = self.persist_rep_tx.push(reply) {
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::PersistReply(reply));
        }
    }

    pub(super) fn flush_retained_persist(&mut self, core: &SupervisorInner) {
        let mut woke_persist = false;
        let mut woke_hub = false;
        if let Some(reply) = self.pending_persist_reply.take() {
            match self.persist_rep_tx.push(reply) {
                Ok(()) => {
                    woke_persist = true;
                    woke_hub = true;
                }
                Err(rtrb::PushError::Full(reply)) => {
                    self.pending_persist_reply = Some(reply);
                }
            }
        }
        if let Some((job, probe)) = self.retained_persist_job.take() {
            match self.offload_reclaim_tx.push(OffloadReclaim::PersistJob(job, probe)) {
                Ok(()) => woke_hub = true,
                Err(rtrb::PushError::Full(OffloadReclaim::PersistJob(job, probe))) => {
                    self.retained_persist_job = Some((job, probe));
                }
                Err(_) => unreachable!(),
            }
        }
        if woke_persist {
            self.persist_wake.unpark();
        }
        if woke_hub {
            core.core.hub().wake();
        }
    }

    /// Exit-path persistence drain: returns any queued `PersistCmd` heap payloads off-thread
    /// via `persist_rep_tx` (falling back to lock-free `offload_reclaim_tx` if full) and wakes
    /// `armd-persist` WITHOUT performing any unpublished live state mutations.
    pub(super) fn drain_persistence_stopped(&mut self, core: &SupervisorInner) {
        let mut woke = false;
        if let Some(reply) = self.pending_persist_reply.take() {
            self.push_persist_reply_or_offload(reply);
            woke = true;
        }
        if let Some((job, probe)) = self.retained_persist_job.take() {
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::PersistJob(job, probe));
            woke = true;
        }
        while let Ok(cmd) = self.persist_cmd_rx.pop() {
            let reply = match cmd {
                PersistCmd::Reserve {
                    new_policy,
                    jaw_opening,
                    probe,
                    code_buf,
                    msg_buf,
                    ..
                } => PersistReply::Reserved {
                    reservation: None,
                    policy: Some(new_policy),
                    returned_jaw: jaw_opening,
                    _returned_code: Some(code_buf),
                    _returned_msg: Some(msg_buf),
                    _returned_probe: probe,
                },
                PersistCmd::Fail {
                    code,
                    message,
                    unused_policy,
                    unused_jaw,
                    ..
                }
                | PersistCmd::Abort {
                    code,
                    message,
                    unused_policy,
                    unused_jaw,
                    ..
                } => PersistReply::Done {
                    _returned_policy: unused_policy,
                    _returned_jaw: unused_jaw,
                    _returned_code: Some(code),
                    _returned_msg: Some(message),
                    _returned_warning: None,
                    _returned_probe: self.take_reply_probe(),
                },
                PersistCmd::VerifyAuthority {
                    code_buf,
                    msg_buf,
                    ..
                } => PersistReply::Verified {
                    reservation: None,
                    _returned_code: Some(code_buf),
                    _returned_msg: Some(msg_buf),
                    _returned_probe: self.take_reply_probe(),
                },
                PersistCmd::Persisted {
                    code_buf,
                    msg_buf,
                    ..
                } => PersistReply::Persisted {
                    reservation: None,
                    _returned_code: Some(code_buf),
                    _returned_msg: Some(msg_buf),
                    _returned_probe: self.take_reply_probe(),
                },
                PersistCmd::DirSyncFailed {
                    warning,
                    unused_policy,
                    unused_jaw,
                    msg_buf,
                    ..
                } => PersistReply::Done {
                    _returned_policy: unused_policy,
                    _returned_jaw: unused_jaw,
                    _returned_code: None,
                    _returned_msg: Some(msg_buf),
                    _returned_warning: Some(warning),
                    _returned_probe: self.take_reply_probe(),
                },
                PersistCmd::Activate {
                    new_policy,
                    new_jaw,
                    code_buf,
                    msg_buf,
                    ..
                } => PersistReply::Done {
                    _returned_policy: Some(new_policy),
                    _returned_jaw: new_jaw,
                    _returned_code: Some(code_buf),
                    _returned_msg: Some(msg_buf),
                    _returned_warning: None,
                    _returned_probe: self.take_reply_probe(),
                },
                PersistCmd::Published { outcome, .. } => {
                    let (returned_msg, returned_warning) = match outcome {
                        PersistPublishOutcome::Published => (None, None),
                        PersistPublishOutcome::RenameError { message } => (Some(message), None),
                        PersistPublishOutcome::DirFsyncUnconfirmed { warning } => {
                            (None, Some(warning))
                        }
                    };
                    PersistReply::Done {
                        _returned_policy: None,
                        _returned_jaw: None,
                        _returned_code: None,
                        _returned_msg: returned_msg,
                        _returned_warning: returned_warning,
                        _returned_probe: self.take_reply_probe(),
                    }
                }
            };
            self.push_persist_reply_or_offload(reply);
            woke = true;
        }
        self.persist_granted = None;
        self.persist_awaiting_publish = None;
        if self.disconnect_code_buf.is_some() || self.disconnect_msg_buf.is_some() {
            let code = self.disconnect_code_buf.take();
            let msg = self.disconnect_msg_buf.take();
            self.push_persist_reply_or_offload(PersistReply::Done {
                _returned_policy: None,
                _returned_jaw: None,
                _returned_code: code,
                _returned_msg: msg,
                _returned_warning: None,
                _returned_probe: None,
            });
            woke = true;
        }
        if let Some(buf) = self.sat_msg_buf.take() {
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::Buf(buf));
            woke = true;
        }
        if woke {
            self.persist_wake.unpark();
            core.core.hub().wake();
        }
    }

    pub(super) fn service_persistence(&mut self, core: &mut SupervisorInner, ctx: &super::ops::CommitCtx) {
        self.flush_retained_persist(core);
        // B1 race-free abandonment rule: sample `is_abandoned()` BEFORE draining queued commands!
        // Because `rtrb` preserves queued items after producer drop, nothing can be pushed after
        // `abandoned == true` is observed.
        let abandoned = self.persist_cmd_rx.is_abandoned();
        if let Some(hook) = self.hooks.after_abandoned_check_before_pop.as_ref() {
            hook();
        }
        // Capacity rule: pop `persist_cmd_rx` only while `persist_rep_tx` retains >= 2 free slots
        // (1 for this command's 1-to-1 reply + 1 reserved for post-abandonment disconnect), so no
        // `PersistReply` is ever dropped on `armd-control`. Rejected jobs use `offload_reclaim_tx`.
        while self.pending_persist_reply.is_none() && self.persist_rep_tx.slots() >= 2 {
            let Ok(cmd) = self.persist_cmd_rx.pop() else { break; };
            self.handle_persist_cmd(core, ctx, cmd);
        }
        // Bounded owner-side publication wait: if the worker stalls in official rename or
        // parent-dir fsync past the deadline, fail the action closed with durability unconfirmed
        // and move the GripperCalibration hold to `Reconciling` (0 alloc / 0 lock on RT).
        if let Some((action_id, publish_deadline)) = self.persist_awaiting_publish {
            if ctx.now >= publish_deadline {
                self.persist_awaiting_publish = None;
                self.persist_official_untouched.store(false, Ordering::Release);
                self.publish_timed_out_action.store(action_id, Ordering::Release);
                if core.zero_check_persisting == Some(action_id) {
                    core.zero_check_persisting = None;
                    if core
                        .zero_check_persisting_grant
                        .is_some_and(|(gid, _)| gid == action_id)
                    {
                        core.zero_check_persisting_grant = None;
                    }
                }
                let active_rev = ConfigAuthority::revision(core, ConfigDomain::GripperCalibration);
                core.core
                    .config_mut()
                    .force_reconcile(ConfigDomain::GripperCalibration, active_rev);
                if let Some(a) = core
                    .last_action
                    .as_mut()
                    .filter(|a| a.id == action_id && a.is_running())
                {
                    a.durability_confirmed = Some(false);
                }
                const PUBLISH_TIMEOUT_MSG: &str =
                    "Gripper calibration is active, but persistence is unconfirmed (publication timed out)";
                let _ = core.finish_zero_check_action_in_place(
                    action_id,
                    "failed",
                    "PERSIST_FAILED",
                    PUBLISH_TIMEOUT_MSG,
                    None,
                    None,
                );
                Self::settle_zero_check_session_on_persist_end(
                    core,
                    action_id,
                    false,
                    "PERSIST_FAILED",
                    ctx.now,
                );
            }
        }
        if abandoned
            && self.persist_cmd_rx.is_empty()
            && self.pending_persist_reply.is_none()
            && !self.persist_rep_tx.is_full()
        {
            if let Some((action_id, domain)) = self.persist_granted.take() {
                if domain == ConfigDomain::GripperCalibration
                    && self.persist_official_untouched.swap(false, Ordering::AcqRel)
                {
                    core.core
                        .config_mut()
                        .clear_orphaned_staged_hold(ConfigDomain::GripperCalibration);
                } else {
                    let active_rev = ConfigAuthority::revision(core, domain);
                    core.core.config_mut().force_reconcile(domain, active_rev);
                }
                if core.zero_check_persisting == Some(action_id) {
                    core.zero_check_persisting = None;
                }
                let (old_code, old_msg) = core.finish_zero_check_action_in_place(
                    action_id,
                    "failed",
                    "PERSIST_FAILED",
                    "Persistence worker disconnected after reservation",
                    self.disconnect_code_buf.take(),
                    self.disconnect_msg_buf.take(),
                );
                Self::settle_zero_check_session_on_persist_end(
                    core,
                    action_id,
                    false,
                    "PERSIST_FAILED",
                    ctx.now,
                );
                if old_code.is_some() || old_msg.is_some() {
                    self.push_persist_reply_or_retain(
                        PersistReply::Done {
                            _returned_policy: None,
                            _returned_jaw: None,
                            _returned_code: old_code,
                            _returned_msg: old_msg,
                            _returned_warning: None,
                            _returned_probe: None,
                        },
                        core,
                    );
                }
            } else if let Some((action_id, _)) = self.persist_awaiting_publish.take() {
                // Worker exited or crashed after live activation before reporting publication:
                // fail closed so durability is never claimed falsely. The rename may or may not
                // have run before worker loss, so do not assert which file sits on disk.
                self.persist_official_untouched.store(false, Ordering::Release);
                if core.zero_check_persisting == Some(action_id) {
                    core.zero_check_persisting = None;
                }
                if let Some(a) = core
                    .last_action
                    .as_mut()
                    .filter(|a| a.id == action_id && a.is_running())
                {
                    a.durability_confirmed = Some(false);
                }
                let (old_code, old_msg) = core.finish_zero_check_action_in_place(
                    action_id,
                    "failed",
                    "PERSIST_FAILED",
                    "Persistence worker disconnected after activation before confirming publication; disk persistence is unconfirmed",
                    self.disconnect_code_buf.take(),
                    self.disconnect_msg_buf.take(),
                );
                Self::settle_zero_check_session_on_persist_end(
                    core,
                    action_id,
                    false,
                    "PERSIST_FAILED",
                    ctx.now,
                );
                if old_code.is_some() || old_msg.is_some() {
                    self.push_persist_reply_or_retain(
                        PersistReply::Done {
                            _returned_policy: None,
                            _returned_jaw: None,
                            _returned_code: old_code,
                            _returned_msg: old_msg,
                            _returned_warning: None,
                            _returned_probe: None,
                        },
                        core,
                    );
                }
            } else if let Some(action_id) = core.zero_check_persisting.take() {
                // Worker exited after stream handoff before sending `Reserve` or `Fail`.
                let (old_code, old_msg) = core.finish_zero_check_action_in_place(
                    action_id,
                    "failed",
                    "PERSIST_FAILED",
                    "Persistence worker disconnected before reservation",
                    self.disconnect_code_buf.take(),
                    self.disconnect_msg_buf.take(),
                );
                Self::settle_zero_check_session_on_persist_end(
                    core,
                    action_id,
                    false,
                    "PERSIST_FAILED",
                    ctx.now,
                );
                if old_code.is_some() || old_msg.is_some() {
                    self.push_persist_reply_or_retain(
                        PersistReply::Done {
                            _returned_policy: None,
                            _returned_jaw: None,
                            _returned_code: old_code,
                            _returned_msg: old_msg,
                            _returned_warning: None,
                            _returned_probe: None,
                        },
                        core,
                    );
                }
            }
        }
    }

    pub(super) fn zero_check_static_code(code: Option<&str>) -> &'static str {
        match code {
            Some("OPERATOR_REQUIRED") => "OPERATOR_REQUIRED",
            Some("INVALID_CALIBRATION") => "INVALID_CALIBRATION",
            Some("LEASE_LOST") => "LEASE_LOST",
            Some("EPOCH_MISMATCH") => "EPOCH_MISMATCH",
            Some("STOPPED") => "STOPPED",
            Some("DEADLINE_EXPIRED") => "DEADLINE_EXPIRED",
            Some("POLICY_REVISION_MISMATCH") => "POLICY_REVISION_MISMATCH",
            Some("ESTOP_ACTIVE") => "ESTOP_ACTIVE",
            Some("THERMAL_TRIP") => "THERMAL_TRIP",
            Some("BUS_LOSS") => "BUS_LOSS",
            Some("CANCELLED") => "CANCELLED",
            Some("WRONG_TARGET") => "WRONG_TARGET",
            _ => "PERSIST_FAILED",
        }
    }

    pub(super) fn settle_zero_check_session_on_persist_end(
        core: &mut SupervisorInner,
        action_id: u64,
        ok: bool,
        code: &'static str,
        now: Instant,
    ) {
        if core
            .zero_check_persisting_grant
            .is_some_and(|(gid, _)| gid == action_id)
        {
            core.zero_check_persisting_grant = None;
        }
        let worker_reply = core
            .sessions
            .slot(super::session::SessionSlot::ExclusiveOutput)
            .filter(|s| {
                s.kind == super::session::SessionKind::GripperZeroCheck
                    && s.action_id == Some(super::broker::ActionId(action_id))
            })
            .and_then(|s| match s.state {
                super::session::SessionState::AwaitingWorker(ticket) => {
                    Some(super::session::WorkerReply {
                        slot: super::session::SessionSlot::ExclusiveOutput,
                        ticket,
                        ok,
                        code,
                        value: 0,
                    })
                }
                _ => None,
            });
        let reason = if ok {
            super::session::SessionTerminalReason::Completed
        } else {
            super::session::SessionTerminalReason::Failed(code)
        };
        core.teardown_gripper_zero_check_session_rt(
            action_id,
            None,
            false,
            false,
            worker_reply,
            reason,
            now,
        );
    }

    /// Release-tail handler when `persist_job_tx.push(job)` fails: marks the action failed without
    /// heap allocation (recycling `sat_msg_buf` or updating inline `HolderLabel`s when depleted)
    /// and offloads `(job, probe)` via dedicated `offload_reclaim_tx` (NEVER `persist_rep_tx`,
    /// preserving strict 1-to-1 `PersistCmd`/`PersistReply` protocol framing with `armd-persist`).
    pub(super) fn reject_saturated_persist_job(
        &mut self,
        core: &mut SupervisorInner,
        job: PendingZeroCheckPersist,
        probe: Option<Box<dyn Any + Send>>,
    ) {
        let mut returned_msg: Option<String> = None;
        let can_offload_msg = self.offload_reclaim_tx.slots() >= 2;
        if core.zero_check_persisting == Some(job.action_id) {
            core.zero_check_persisting = None;
            let id = job.action_id;
            const SAT_MSG: &str = "Persistence queue saturated";
            if can_offload_msg {
                if let Some(buf) = self.sat_msg_buf.take() {
                    let (_, old_msg) = core.finish_zero_check_action_in_place(
                        id,
                        "failed",
                        "PERSIST_FAILED",
                        SAT_MSG,
                        None,
                        Some(buf),
                    );
                    if let Some(m) = old_msg {
                        if m.capacity() >= SAT_MSG.len() {
                            self.sat_msg_buf = Some(m);
                        } else {
                            returned_msg = Some(m);
                        }
                    }
                } else {
                    Self::fail_zero_check_inline_only(core, id, SAT_MSG);
                }
            } else {
                Self::fail_zero_check_inline_only(core, id, SAT_MSG);
            }
        }
        if let Some(m) = returned_msg {
            let _ = self.offload_reclaim_tx.push(OffloadReclaim::Buf(m));
        }
        match self.offload_reclaim_tx.push(OffloadReclaim::PersistJob(job, probe)) {
            Ok(()) => core.core.hub().wake(),
            Err(rtrb::PushError::Full(OffloadReclaim::PersistJob(job, probe))) => {
                debug_assert!(self.retained_persist_job.is_none());
                self.retained_persist_job = Some((job, probe));
            }
            Err(_) => unreachable!(),
        }
    }

    /// Marks a running zero-check action failed using only inline `HolderLabel`s (reusing an
    /// existing `String` buffer ONLY if its capacity already fits `msg` — zero heap operations).
    pub(super) fn fail_zero_check_inline_only(core: &mut SupervisorInner, id: u64, msg: &str) {
        let now = core.now_s();
        if let Some(a) = core.last_action.as_mut().filter(|a| a.id == id && a.is_running()) {
            a.state = crate::model::HolderLabel::new("failed");
            a.code = Some(crate::model::HolderLabel::new("PERSIST_FAILED"));
            if let Some(existing) = a.message.as_mut() {
                if existing.capacity() >= msg.len() {
                    existing.clear();
                    existing.push_str(msg);
                }
            }
            a.finished_at = Some(now);
            core.record_terminal_transition_by_id(id);
        }
    }

    /// Executes one optional positive-control heap probe in the release/wake tail, returning any
    /// `ParkedAlloc` bound to the caller's scope so its final `dealloc` runs at local destruction.
    pub(super) fn run_tail_alloc_probe(&self, slot: &Option<Arc<Mutex<Option<TailAllocProbe>>>>) -> Option<ParkedAlloc> {
        let probe = slot.as_ref().and_then(|p| p.lock().ok().and_then(|mut g| g.take()))?;
        match probe {
            TailAllocProbe::AllocOnce { park } => {
                let a = ParkedAlloc::new_alloc(64);
                if let Ok(mut g) = park.lock() {
                    *g = Some(a);
                }
                None
            }
            TailAllocProbe::AllocZeroedOnce { park } => {
                let a = ParkedAlloc::new_alloc_zeroed(64);
                if let Ok(mut g) = park.lock() {
                    *g = Some(a);
                }
                None
            }
            TailAllocProbe::ReallocOnce { existing, park } => {
                if let Some(a) = existing {
                    let resized = a.realloc_to(128);
                    if let Ok(mut g) = park.lock() {
                        *g = Some(resized);
                    }
                }
                None
            }
            TailAllocProbe::FinalFreeLocal { local } => local,
            TailAllocProbe::AllocAndFinalFreeLocal { local, park } => {
                let a = ParkedAlloc::new_alloc(64);
                if let Ok(mut g) = park.lock() {
                    *g = Some(a);
                }
                local
            }
        }
    }

    pub(super) fn take_reply_probe(&self) -> Option<Box<dyn Any + Send>> {
        self.hooks
            .reply_drop_probe
            .as_ref()
            .and_then(|p| p.lock().ok().and_then(|mut g| g.take()))
    }
}
