// ============================================================================
// Unified gripper_zero_check(store_offset=true) commit path (Executor + Sync)
// ============================================================================

/// Zero-allocation live owner authority check shared across Reserve, pre-rename VerifyAuthority,
/// and post-dir-sync Activate for `gripper_zero_check(store_offset=true)`.
///
/// Calls the single authority entry point [`check_config_authority`] (boot, connection, unapplied
/// estop/stop, stop_generation, epoch, lease_holder, deadline) plus gripper-calibration invariants.
#[allow(clippy::too_many_arguments)]
pub(crate) fn check_zero_check_authority(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    proposal: &ConfigProposal,
    auth: &ConfigAuthContext,
    action_id: u64,
    base_revision: u64,
    candidate_policy: Option<&GripperPolicy>,
) -> Result<(), (&'static str, &'static str, &'static str)> {
    if core.zero_check_persisting != Some(action_id)
        || !core
            .last_action
            .as_ref()
            .is_some_and(|a| a.id == action_id && a.is_running())
    {
        return Err((
            "cancelled",
            "CANCELLED",
            "Gripper zero check cancelled before calibration persisted",
        ));
    }
    if core.safety.state().is_stopped() {
        return Err(match core.safety.state() {
            crate::safety::SafetyState::EStop => (
                "failed",
                "ESTOP_ACTIVE",
                "Emergency stop intervened before gripper calibration persisted",
            ),
            crate::safety::SafetyState::Fault(crate::safety::FaultReason::ThermalTrip { .. }) => (
                "failed",
                "THERMAL_TRIP",
                "Thermal trip intervened before gripper calibration persisted",
            ),
            crate::safety::SafetyState::Fault(crate::safety::FaultReason::BusLoss) => (
                "failed",
                "BUS_LOSS",
                "Bus loss intervened before gripper calibration persisted",
            ),
            _ => (
                "cancelled",
                "STOPPED",
                "Safety stop intervened before gripper calibration persisted",
            ),
        });
    }
    if let Some((gid, grant)) = core.zero_check_persisting_grant {
        if gid == action_id
            && core
                .check_operator_requirement(
                    crate::auth::OperatorRequirement::Required(grant),
                    ctx.now,
                )
                .is_err()
        {
            return Err((
                "failed",
                "OPERATOR_REQUIRED",
                "Operator session expired or locked before gripper calibration persisted",
            ));
        }
    }
    if let Err(err) = check_config_authority(core, ctx, proposal, auth, false) {
        return Err(match err {
            ConfigError::LeaseLost | ConfigError::ConnectionClosed => (
                "cancelled",
                "LEASE_LOST",
                "Control lease lost or expired before gripper calibration persisted",
            ),
            ConfigError::EpochMismatch { .. } => (
                "cancelled",
                "EPOCH_MISMATCH",
                "Safety epoch changed before gripper calibration persisted",
            ),
            ConfigError::Stopped => (
                "cancelled",
                "STOPPED",
                "Authorized stop intervened before gripper calibration persisted",
            ),
            ConfigError::DeadlineExpired => (
                "failed",
                "DEADLINE_EXPIRED",
                "Gripper calibration persistence deadline expired",
            ),
            _ => (
                "failed",
                "WRONG_TARGET",
                "Gripper calibration authority check failed",
            ),
        });
    }
    if core.gripper_calib_revision != base_revision {
        return Err((
            "failed",
            "POLICY_REVISION_MISMATCH",
            "Gripper calibration revision changed concurrently",
        ));
    }
    if core.driver_config_error.is_some() {
        return Err((
            "failed",
            "INVALID_CALIBRATION",
            "Driver limit configuration error prevents gripper calibration",
        ));
    }
    if let Some(gp) = candidate_policy {
        if (core.driver.is_some() || core.driver_config_error.is_some())
            && core.validate_gripper_policy_against_driver_bounded(gp).is_err()
        {
            return Err((
                "failed",
                "INVALID_CALIBRATION",
                "Gripper calibration rejected by driver position limits",
            ));
        }
    }
    Ok(())
}

/// Phase 1 (owner-side, zero-alloc on `armd-control`): reserve `ConfigDomain::GripperCalibration`
/// for `gripper_zero_check(store_offset=true)` strictly BEFORE serialization/staging.
#[allow(clippy::too_many_arguments)]
pub(crate) fn zero_check_owner_reserve(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    action_id: u64,
    base_revision: u64,
    connection_id: u64,
    lease_owner: Option<(HolderLabel, u64)>,
    estop_epoch: u64,
    stop_gen: u64,
    deadline: Instant,
    candidate_policy: &GripperPolicy,
    req_seq: u64,
    code_buf: Option<String>,
    msg_buf: Option<String>,
) -> Result<
    (Reservation, ConfigProposal, ConfigAuthContext, Option<String>, Option<String>),
    (Option<String>, Option<String>),
> {
    let lease_gen = lease_owner.map_or(0, |(_, g)| g);
    let proposal = ConfigProposal {
        domain: ConfigDomain::GripperCalibration,
        expected_revision: base_revision,
        candidate: CandidateId(req_seq),
        stamp: Stamp {
            arm: ctx.arm,
            boot: ctx.boot,
            request: RequestId(req_seq),
            client: ClientId(connection_id),
            client_seq: req_seq,
            authority: Authority {
                lease_generation: lease_gen,
                epoch: estop_epoch,
                stop_generation: stop_gen,
                config_revision: core.workspace_revision,
                parent_generation: 0,
            },
            deadline,
        },
    };
    let auth = ConfigAuthContext {
        admission: AdmissionStamp {
            stop_gen,
            estop_epoch,
            lease_gen,
            connection_id,
            request_id: req_seq,
        },
        lease_holder: lease_owner,
    };
    if let Err((state, code, msg)) = check_zero_check_authority(
        core,
        ctx,
        &proposal,
        &auth,
        action_id,
        base_revision,
        Some(candidate_policy),
    ) {
        if core.zero_check_persisting == Some(action_id) {
            core.zero_check_persisting = None;
            if core.zero_check_persisting_grant.is_some_and(|(gid, _)| gid == action_id) {
                core.zero_check_persisting_grant = None;
            }
        }
        let ret = if core
            .last_action
            .as_ref()
            .is_some_and(|a| a.id == action_id && a.is_running())
        {
            core.finish_zero_check_action_in_place(action_id, state, code, msg, code_buf, msg_buf)
        } else {
            (code_buf, msg_buf)
        };
        return Err(ret);
    }
    match crate::supervisor::SupervisorInner::reserve(core, &proposal, ctx) {
        Reserved::Granted(reservation) => Ok((reservation, proposal, auth, code_buf, msg_buf)),
        Reserved::Refused { code, .. } => {
            if core.zero_check_persisting == Some(action_id) {
                core.zero_check_persisting = None;
                if core.zero_check_persisting_grant.is_some_and(|(gid, _)| gid == action_id) {
                    core.zero_check_persisting_grant = None;
                }
            }
            let ret = core.finish_zero_check_action_in_place(
                action_id,
                "failed",
                code,
                "Failed to reserve gripper calibration domain",
                code_buf,
                msg_buf,
            );
            Err(ret)
        }
    }
}

/// Phase 3 (owner-side, zero-alloc on `armd-control`): fresh pre-rename live owner authority
/// recheck strictly BEFORE `rename_only()`. On refusal, releases the reservation (`Cleared`) and
/// finishes the action so no file is renamed onto disk.
#[allow(clippy::too_many_arguments)]
pub(crate) fn zero_check_owner_verify_authority(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    action_id: u64,
    reservation: Reservation,
    proposal: &ConfigProposal,
    auth: &ConfigAuthContext,
    base_revision: u64,
    code_buf: Option<String>,
    msg_buf: Option<String>,
) -> Result<(Reservation, Option<String>, Option<String>), (Option<String>, Option<String>)> {
    let hold_ok = core
        .core
        .config_held(ConfigDomain::GripperCalibration)
        .is_some_and(|h| h.grant == Some(reservation.grant()));
    if !hold_ok {
        let _ = crate::supervisor::SupervisorInner::release(core, reservation);
        if core.zero_check_persisting == Some(action_id) {
            core.zero_check_persisting = None;
            if core.zero_check_persisting_grant.is_some_and(|(gid, _)| gid == action_id) {
                core.zero_check_persisting_grant = None;
            }
        }
        let ret = core.finish_zero_check_action_in_place(
            action_id,
            "failed",
            "PERSIST_FAILED",
            "Gripper calibration reservation lost before rename",
            code_buf,
            msg_buf,
        );
        return Err(ret);
    }
    if let Err((state, code, msg)) =
        check_zero_check_authority(core, ctx, proposal, auth, action_id, base_revision, None)
    {
        let _ = crate::supervisor::SupervisorInner::release(core, reservation);
        if core.zero_check_persisting == Some(action_id) {
            core.zero_check_persisting = None;
            if core.zero_check_persisting_grant.is_some_and(|(gid, _)| gid == action_id) {
                core.zero_check_persisting_grant = None;
            }
        }
        let ret = if core
            .last_action
            .as_ref()
            .is_some_and(|a| a.id == action_id && a.is_running())
        {
            core.finish_zero_check_action_in_place(action_id, state, code, msg, code_buf, msg_buf)
        } else {
            (code_buf, msg_buf)
        };
        return Err(ret);
    }
    Ok((reservation, code_buf, msg_buf))
}

/// Phase 4b (owner-side, zero-alloc on `armd-control`): mark reservation persisted after
/// `rename_only()`. On refusal, releases the hold (`Cleared`) when `official_file_untouched` is
/// `true` (executor `.pending` staging); otherwise unconditionally enters `Reconciling`.
pub(crate) fn zero_check_owner_persisted(
    core: &mut SupervisorInner,
    action_id: u64,
    reservation: Reservation,
    simulated_err: bool,
    official_file_untouched: bool,
    code_buf: Option<String>,
    msg_buf: Option<String>,
) -> Result<(Reservation, Option<String>, Option<String>), (Option<String>, Option<String>)> {
    let res = if simulated_err {
        Err("SIMULATED_PERSISTED_ERR")
    } else {
        crate::supervisor::SupervisorInner::persisted(core, &reservation, Durability::DurableUnconfirmed)
    };
    if res.is_ok() {
        Ok((reservation, code_buf, msg_buf))
    } else {
        if official_file_untouched {
            if !matches!(
                core.core.config_mut().release_staged_unactivated(reservation),
                Released::Cleared
            ) {
                core.core
                    .config_mut()
                    .clear_orphaned_staged_hold(ConfigDomain::GripperCalibration);
            }
        } else {
            let active_rev = crate::supervisor::SupervisorInner::revision(core, ConfigDomain::GripperCalibration);
            core.core
                .config_mut()
                .force_reconcile(ConfigDomain::GripperCalibration, active_rev);
        }
        if core.zero_check_persisting == Some(action_id) {
            core.zero_check_persisting = None;
            if core.zero_check_persisting_grant.is_some_and(|(gid, _)| gid == action_id) {
                core.zero_check_persisting_grant = None;
            }
        }
        let ret = core.finish_zero_check_action_in_place(
            action_id,
            "failed",
            "PERSIST_FAILED",
            if official_file_untouched {
                "Failed to record pre-activation staging state"
            } else {
                "Failed to record post-rename persistence state; reconciling required"
            },
            code_buf,
            msg_buf,
        );
        Err(ret)
    }
}

/// Phase 5-error (owner-side, zero-alloc on `armd-control`): parent-directory fsync failed after
/// `rename_only()`. Keeps the OLD policy active and fails the action with `PERSIST_FAILED` +
/// durability warning. When `official_file_untouched` is `true` (executor `.pending` staging),
/// releases the hold (`Cleared`) so an untouched official file never leaves `HoldState::Reconciling`;
/// otherwise enters `HoldState::Reconciling` (motion stays inhibited) for legacy/sync callers.
pub(crate) fn zero_check_owner_reconcile_dir_sync_failed(
    core: &mut SupervisorInner,
    action_id: u64,
    reservation: Reservation,
    warning: String,
    official_file_untouched: bool,
    msg_buf: Option<String>,
) -> (Option<String>, Option<String>) {
    if official_file_untouched {
        if !matches!(
            core.core.config_mut().release_staged_unactivated(reservation),
            Released::Cleared
        ) {
            core.core
                .config_mut()
                .clear_orphaned_staged_hold(ConfigDomain::GripperCalibration);
        }
    } else if !matches!(
        crate::supervisor::SupervisorInner::release(core, reservation),
        Released::Reconciling
    ) {
        let active_rev = crate::supervisor::SupervisorInner::revision(core, ConfigDomain::GripperCalibration);
        core.core
            .config_mut()
            .force_reconcile(ConfigDomain::GripperCalibration, active_rev);
    }
    if core.zero_check_persisting == Some(action_id) {
        core.zero_check_persisting = None;
        if core.zero_check_persisting_grant.is_some_and(|(gid, _)| gid == action_id) {
            core.zero_check_persisting_grant = None;
        }
    }
    core.fail_zero_check_dir_sync_in_place(action_id, warning, msg_buf)
}

/// Phase 6 (owner-side, zero-alloc on `armd-control`): post-dir-sync live owner authority recheck
/// and atomic in-place activation. When `defer_publish` is `true` (executor `.pending` flow),
/// live policy and `ConfigAuthority::activate` complete here, while the action and session stay
/// running until the worker reports `PersistCmd::Published`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn zero_check_owner_activate(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    action_id: u64,
    reservation: Reservation,
    proposal: &ConfigProposal,
    auth: &ConfigAuthContext,
    base_revision: u64,
    offset_rad: f32,
    new_policy: GripperPolicy,
    new_jaw: Option<JawOpening>,
    operator_revoked: bool,
    defer_publish: bool,
    code_buf: Option<String>,
    msg_buf: Option<String>,
) -> Result<
    (Option<GripperPolicy>, Option<JawOpening>, Option<String>, Option<String>),
    (Option<GripperPolicy>, Option<JawOpening>, Option<String>, Option<String>),
> {
    let auth_res = if operator_revoked {
        Err((
            "failed",
            "OPERATOR_REQUIRED",
            if defer_publish {
                "Operator session revoked before activation"
            } else {
                "Operator session revoked after disk rename; reconciliation required"
            },
        ))
    } else {
        check_zero_check_authority(core, ctx, proposal, auth, action_id, base_revision, None)
    };
    match auth_res {
        Ok(()) => {
            let (old_policy, old_jaw) =
                core.swap_gripper_calibration_in_place(offset_rad, new_policy, new_jaw);
            let _ = core.core.config_mut().confirm_durable(&reservation);
            if !matches!(
                crate::supervisor::SupervisorInner::activate(core, reservation),
                Activated::Active { .. }
            ) {
                let active_rev = crate::supervisor::SupervisorInner::revision(core, ConfigDomain::GripperCalibration);
                core.core
                    .config_mut()
                    .force_reconcile(ConfigDomain::GripperCalibration, active_rev);
            }
            if !defer_publish {
                if core.zero_check_persisting == Some(action_id) {
                    core.zero_check_persisting = None;
                    if core.zero_check_persisting_grant.is_some_and(|(gid, _)| gid == action_id) {
                        core.zero_check_persisting_grant = None;
                    }
                }
                let _ = core.complete_zero_check_action(action_id, Durability::Durable, None);
            }
            Ok((old_policy, old_jaw, code_buf, msg_buf))
        }
        Err((state, code, msg)) => {
            if defer_publish {
                // Candidate is staged only at `.pending`; the official file on disk is intact,
                // so activation refusal releases the hold (`Cleared`) instead of `Reconciling`.
                if !matches!(
                    core.core.config_mut().release_staged_unactivated(reservation),
                    Released::Cleared
                ) {
                    let active_rev = crate::supervisor::SupervisorInner::revision(core, ConfigDomain::GripperCalibration);
                    core.core
                        .config_mut()
                        .force_reconcile(ConfigDomain::GripperCalibration, active_rev);
                }
            } else if !matches!(
                core.core.config_mut().activation_failed(reservation, code),
                Activated::Reconciling { .. }
            ) {
                let active_rev = crate::supervisor::SupervisorInner::revision(core, ConfigDomain::GripperCalibration);
                core.core
                    .config_mut()
                    .force_reconcile(ConfigDomain::GripperCalibration, active_rev);
            }
            if core.zero_check_persisting == Some(action_id) {
                core.zero_check_persisting = None;
                if core.zero_check_persisting_grant.is_some_and(|(gid, _)| gid == action_id) {
                    core.zero_check_persisting_grant = None;
                }
            }
            let (old_code, old_msg) = if core
                .last_action
                .as_ref()
                .is_some_and(|a| a.id == action_id && a.is_running())
            {
                core.finish_zero_check_action_in_place(action_id, state, code, msg, code_buf, msg_buf)
            } else {
                (code_buf, msg_buf)
            };
            Err((Some(new_policy), new_jaw, old_code, old_msg))
        }
    }
}

/// Control outcome returned by [`CommonCommitWorker`] adapters for `gripper_zero_check(store_offset=true)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ZeroCheckCommitStop {
    /// Failed/aborted cleanly or entered `Reconciling`; worker loop may continue to next job.
    Aborted,
    /// Dedicated worker thread disconnected or stopped; worker loop must exit immediately.
    WorkerDisconnected,
}

fn zero_check_op_auth_ok(ctx: &crate::supervisor::ZeroCheckPersistContext) -> bool {
    ctx.operator_auth
        .as_ref()
        .is_none_or(|(a, tok)| !a.is_enforced() || a.is_operator(tok.as_deref()))
}

struct SyncZeroCheckBackend<'a> {
    core: &'a mut SupervisorInner,
    action_id: u64,
    offset_rad: f32,
    base_revision: u64,
    lease_owner: Option<(HolderLabel, u64)>,
    estop_epoch: u64,
    stop_gen: u64,
    deadline: Instant,
    ctx_box: Box<crate::supervisor::ZeroCheckPersistContext>,
    candidate_policy: Option<GripperPolicy>,
    reservation: Option<Reservation>,
    proposal: Option<ConfigProposal>,
    auth: Option<ConfigAuthContext>,
}

impl CommonCommitWorker for SyncZeroCheckBackend<'_> {
    type Ok = ();
    type Err = ZeroCheckCommitStop;
    const RUN_BLOCKING_ON_TOKIO: bool = false;

    async fn reserve(&mut self) -> Result<(), Self::Err> {
        let req_seq = NEXT_CONFIG_REQ_SEQ.fetch_add(1, Ordering::Relaxed);
        let policy = self
            .candidate_policy
            .as_ref()
            .expect("candidate_policy validated before reserve");
        let commit_ctx = CommitCtx {
            arm: self.core.core.id(),
            boot: BootId::process(),
            now: Instant::now(),
            stop_generation: self.stop_gen,
        };
        match zero_check_owner_reserve(
            self.core,
            &commit_ctx,
            self.action_id,
            self.base_revision,
            0,
            self.lease_owner,
            self.estop_epoch,
            self.stop_gen,
            self.deadline,
            policy,
            req_seq,
            Some(String::with_capacity(64)),
            Some(String::with_capacity(160)),
        ) {
            Ok((r, p, a, _, _)) => {
                self.reservation = Some(r);
                self.proposal = Some(p);
                self.auth = Some(a);
                Ok(())
            }
            Err(_) => Err(ZeroCheckCommitStop::Aborted),
        }
    }

    async fn prepare_write_after_reserve(&mut self) -> Result<Option<PendingWrite>, Self::Err> {
        Ok(Some(self.ctx_box.serialize_write(self.offset_rad)))
    }

    async fn verify_authority_before_rename(&mut self) -> Result<(), Self::Err> {
        if !zero_check_op_auth_ok(&self.ctx_box) {
            if let Some(r) = self.reservation.take() {
                let _ = crate::supervisor::SupervisorInner::release(self.core, r);
            }
            if self.core.zero_check_persisting == Some(self.action_id) {
                self.core.zero_check_persisting = None;
            }
            let _ = self.core.fail_zero_check_action_owned(
                self.action_id,
                "OPERATOR_REQUIRED".into(),
                "Operator session expired or locked before gripper calibration persisted".into(),
            );
            return Err(ZeroCheckCommitStop::Aborted);
        }
        let r = self.reservation.take().expect("reservation held");
        let proposal = self.proposal.expect("proposal recorded");
        let auth = self.auth.expect("auth recorded");
        let verify_ctx = CommitCtx {
            arm: self.core.core.id(),
            boot: BootId::process(),
            now: Instant::now(),
            stop_generation: self.core.current_stop_gen(),
        };
        match zero_check_owner_verify_authority(
            self.core,
            &verify_ctx,
            self.action_id,
            r,
            &proposal,
            &auth,
            self.base_revision,
            Some(String::with_capacity(64)),
            Some(String::with_capacity(160)),
        ) {
            Ok((r, _, _)) => {
                self.reservation = Some(r);
                Ok(())
            }
            Err(_) => Err(ZeroCheckCommitStop::Aborted),
        }
    }

    async fn mark_persisted(&mut self) -> Result<(), Self::Err> {
        let r = self.reservation.take().expect("reservation held");
        match zero_check_owner_persisted(
            self.core,
            self.action_id,
            r,
            false,
            false,
            Some(String::with_capacity(64)),
            Some(String::with_capacity(160)),
        ) {
            Ok((r, _, _)) => {
                self.reservation = Some(r);
                Ok(())
            }
            Err(_) => Err(ZeroCheckCommitStop::Aborted),
        }
    }

    async fn reconcile_after_dir_sync_failure(
        &mut self,
        target_path: PathBuf,
        warn: String,
    ) -> Self::Err {
        if let Some(r) = self.reservation.take() {
            let _ = zero_check_owner_reconcile_dir_sync_failed(
                self.core,
                self.action_id,
                r,
                warn.clone(),
                false,
                Some(String::with_capacity(160)),
            );
        }
        let file_name = target_file_label(&target_path);
        let msg = format!(
            "Configuration persistence failed for {file_name}: parent directory fsync failed ({warn})"
        );
        install_latch_config_reconcile_fault(
            self.core,
            ConfigDomain::GripperCalibration,
            BoundedText::new(&msg),
        );
        ZeroCheckCommitStop::Aborted
    }

    async fn activate_and_publish(&mut self, _disk_published: bool) -> Result<Self::Ok, Self::Err> {
        let operator_revoked = !zero_check_op_auth_ok(&self.ctx_box);
        let r = self.reservation.take().expect("reservation held");
        let proposal = self.proposal.expect("proposal recorded");
        let auth = self.auth.expect("auth recorded");
        let policy = self.candidate_policy.take().expect("candidate_policy held");
        let jaw = self.ctx_box.jaw_opening.take();
        let act_ctx = CommitCtx {
            arm: self.core.core.id(),
            boot: BootId::process(),
            now: Instant::now(),
            stop_generation: self.core.current_stop_gen(),
        };
        let _ = zero_check_owner_activate(
            self.core,
            &act_ctx,
            self.action_id,
            r,
            &proposal,
            &auth,
            self.base_revision,
            self.offset_rad,
            policy,
            jaw,
            operator_revoked,
            false,
            Some(String::with_capacity(64)),
            Some(String::with_capacity(160)),
        );
        Ok(())
    }

    async fn release_pre_rename(&mut self) {
        if let Some(r) = self.reservation.take() {
            let _ = crate::supervisor::SupervisorInner::release(self.core, r);
        }
    }

    async fn abort_pre_rename_fs(&mut self, _phase: &'static str, err: String) -> Self::Err {
        if let Some(r) = self.reservation.take() {
            let _ = crate::supervisor::SupervisorInner::release(self.core, r);
        }
        if self.core.zero_check_persisting == Some(self.action_id) {
            self.core.zero_check_persisting = None;
        }
        let _ = self.core.fail_zero_check_action_owned(
            self.action_id,
            "PERSIST_FAILED".into(),
            format!("Failed to persist gripper calibration: {err}"),
        );
        ZeroCheckCommitStop::Aborted
    }

    async fn reconcile_rename_join_error(&mut self, _err: String) -> Self::Err {
        ZeroCheckCommitStop::Aborted
    }

    fn worker_disconnected_err(&mut self) -> Self::Err {
        ZeroCheckCommitStop::WorkerDisconnected
    }
}

/// Synchronous legacy fallback when `defer_zero_check_persist == false` (bare `SupervisorInner`
/// tests): executes through the ONE common commit worker ([`run_common_commit_sync`]).
pub(crate) fn commit_zero_check_sync(
    core: &mut SupervisorInner,
    action_id: u64,
    offset_rad: f32,
    ctx_box: Box<crate::supervisor::ZeroCheckPersistContext>,
) {
    if let Some(a) = core.last_action.as_mut().filter(|a| a.id == action_id) {
        a.state = HolderLabel::new("running");
        a.finished_at = None;
    }
    core.zero_check_persisting = Some(action_id);

    if !zero_check_op_auth_ok(&ctx_box) {
        core.zero_check_persisting = None;
        let _ = core.fail_zero_check_action_owned(
            action_id,
            "OPERATOR_REQUIRED".into(),
            "Operator session expired or locked before gripper calibration persisted".into(),
        );
        return;
    }
    let candidate_policy = match SupervisorInner::validate_gripper_calibration_off_thread(
        ctx_box.base_gripper_policy.as_ref(),
        ctx_box.jaw_opening.as_ref(),
        ctx_box.gripper_limit.as_ref(),
        ctx_box.active_tool_is_stock,
        Some(offset_rad),
        ctx_box.jaw_opening.as_ref(),
    ) {
        Ok(p) => p,
        Err(e) => {
            tracing::warn!("Failed to apply gripper calibration after zero_check: {e}");
            core.zero_check_persisting = None;
            let _ = core.fail_zero_check_action_owned(
                action_id,
                "INVALID_CALIBRATION".into(),
                format!("Gripper calibration rejected: {e}"),
            );
            return;
        }
    };

    let base_revision = core.gripper_calib_revision;
    let lease_owner = core
        .active_lease
        .as_ref()
        .map(|l| (HolderLabel::new(&l.client_id), l.generation));
    let estop_epoch = core.safety.epoch_id();
    let stop_gen = core.current_stop_gen();
    let deadline = Instant::now() + CONFIG_PROPOSAL_BUDGET;
    let mut backend = SyncZeroCheckBackend {
        core,
        action_id,
        offset_rad,
        base_revision,
        lease_owner,
        estop_epoch,
        stop_gen,
        deadline,
        ctx_box,
        candidate_policy: Some(candidate_policy),
        reservation: None,
        proposal: None,
        auth: None,
    };
    let _ = run_common_commit_sync(&mut backend);
}
