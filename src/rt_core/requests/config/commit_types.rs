// ============================================================================
// Off-thread orchestrator (shared by BOTH RtOwner::Legacy and RtOwner::Executor)
// ============================================================================

/// Builds a [`ConfigProposal`] stamped with live boot identity, monotonic deadline,
/// and the caller's ingress [`AdmissionStamp`].
pub fn build_config_proposal(
    sup: &ArmSupervisor,
    domain: ConfigDomain,
    expected_revision: u64,
    admission: AdmissionStamp,
    lease_generation: u64,
    workspace_revision: u64,
) -> ConfigProposal {
    let seq = NEXT_CONFIG_REQ_SEQ.fetch_add(1, Ordering::Relaxed);
    let boot = sup
        .executor_handle()
        .map_or_else(BootId::process, |h| h.boot());
    let now = Instant::now();
    ConfigProposal {
        domain,
        expected_revision,
        candidate: CandidateId(seq),
        stamp: Stamp {
            arm: ArmId::LOCAL,
            boot,
            request: RequestId(seq),
            client: ClientId(admission.connection_id),
            client_seq: seq,
            authority: Authority {
                lease_generation,
                epoch: admission.estop_epoch,
                stop_generation: admission.stop_gen,
                config_revision: workspace_revision,
                parent_generation: 0,
            },
            deadline: now + CONFIG_PROPOSAL_BUDGET,
        },
    }
}

/// Builds a [`ConfigProposal`] stamped with live boot identity, explicit `deadline`,
/// and the caller's ingress [`AdmissionStamp`].
pub fn build_config_proposal_with_deadline(
    sup: &ArmSupervisor,
    domain: ConfigDomain,
    expected_revision: u64,
    admission: AdmissionStamp,
    lease_generation: u64,
    workspace_revision: u64,
    deadline: Instant,
) -> ConfigProposal {
    let seq = NEXT_CONFIG_REQ_SEQ.fetch_add(1, Ordering::Relaxed);
    let boot = sup
        .executor_handle()
        .map_or_else(BootId::process, |h| h.boot());
    ConfigProposal {
        domain,
        expected_revision,
        candidate: CandidateId(seq),
        stamp: Stamp {
            arm: ArmId::LOCAL,
            boot,
            request: RequestId(seq),
            client: ClientId(admission.connection_id),
            client_seq: seq,
            authority: Authority {
                lease_generation,
                epoch: admission.estop_epoch,
                stop_generation: admission.stop_gen,
                config_revision: workspace_revision,
                parent_generation: 0,
            },
            deadline,
        },
    }
}

/// Captures a config-commit [`AdmissionStamp`] reflecting both `stop_gen` and any live
/// executor `StopRequests` generation without acquiring `SupervisorLock`.
pub fn capture_config_admission(
    sup: &ArmSupervisor,
    connection_id: u64,
    lease_gen: u64,
    epoch_override: Option<u64>,
) -> AdmissionStamp {
    let mut stamp = sup.capture_admission_stamp();
    if let Some(h) = sup.executor_handle() {
        stamp.stop_gen = stamp.stop_gen.max(h.stop_requests().current());
    }
    stamp.connection_id = connection_id;
    stamp.lease_gen = lease_gen;
    if let Some(ep) = epoch_override {
        stamp.estop_epoch = ep;
    }
    stamp
}

/// Optional test hooks injected on [`ArmSupervisor`] to deterministically exercise
/// rename failures, dir-sync failures, and mid-transaction revocations on both owners.
#[doc(hidden)]
#[derive(Clone, Default)]
pub struct ConfigCommitTestHooks {
    pub before_reserve: Option<Arc<dyn Fn() + Send + Sync>>,
    pub after_reserve_before_rename: Option<Arc<dyn Fn() + Send + Sync>>,
    pub after_rename_before_activate: Option<Arc<dyn Fn() + Send + Sync>>,
    pub fail_rename_once: Option<Arc<AtomicBool>>,
    /// Optional 0-based file index at which a multi-file batch rename fails once (`usize::MAX` = disabled).
    pub fail_rename_at_index: Option<Arc<AtomicUsize>>,
    pub fail_dir_sync_once: Option<Arc<AtomicBool>>,
    pub fail_persisted_once: Option<Arc<AtomicBool>>,
    /// Optional parent-directory fsync override invoked on both initial commit and reconciliation retries.
    pub dir_sync_override: Option<DirSyncOverride>,
    /// Override delay between post-rename reconciliation retries (defaults to `DEFAULT_RECONCILE_RETRY_INTERVAL`).
    pub reconcile_retry_interval: Option<std::time::Duration>,
    /// Override maximum post-rename reconciliation retry attempts (defaults to `DEFAULT_RECONCILE_MAX_ATTEMPTS`).
    pub reconcile_max_attempts: Option<u32>,
}

/// RAII config reservation guard for legacy zero and calibration transactions
/// (`motor_zero::run`, `motor_zero::restore`, `calibration::apply`, `calibration::restore`).
///
/// Acquires the same single-slot [`ConfigHold`] reservation (`ConfigDomain::Calibration`)
/// shared with all PR C configuration commits (`Poses`, `GripperCalibration`, `Keepout`,
/// `Collision`, `Sequences`, `GraspSetup`, `ToolCommissioning`) after verifying no staged
/// config commit currently holds `config_write_lock`. Holding this reservation across the
/// entire legacy zero + invalidation prevents any staged pose/gripper/calibration write from
/// interleaving or overwriting stale marks, and fails closed with `409 CONFIG_BUSY` if any
/// reservation or reconciliation is already active.
pub(crate) struct LegacyZeroReservationGuard {
    sup: Option<Arc<ArmSupervisor>>,
    reservation: Option<Reservation>,
}

impl LegacyZeroReservationGuard {
    pub(crate) async fn try_acquire(
        sup: &Arc<ArmSupervisor>,
    ) -> Result<Self, crate::calibration::CalibError> {
        if sup.owner_mode() != OWNER_LEGACY {
            return Err(crate::calibration::CalibError::new(
                409,
                "EXECUTOR_UNSUPPORTED",
                "operation is unavailable on the RT executor in this armd version. Check the API documentation for supported operations.",
            ));
        }
        // Fail closed immediately if any staged config commit currently holds `config_write_lock`
        // (including between lock acquisition and `ConfigRequest::Reserve`). Drop the mutex guard
        // right after installing the single-slot `ConfigHold` reservation so concurrent callers
        // reaching `Reserve` fail immediately with `409 CONFIG_BUSY` instead of blocking, and
        // legacy `Txn::write_grasp` can acquire `config_write_lock` without self-deadlocking.
        let cw_lock = sup.config_write_lock();
        let _cw_probe = cw_lock.try_lock().map_err(|_| {
            crate::calibration::CalibError::new(
                409,
                "CONFIG_BUSY",
                "a configuration change or reconciliation is in progress",
            )
        })?;
        let mut inner = sup.inner().write().await;
        if inner.detached {
            return Err(crate::calibration::CalibError::new(
                409,
                "EXECUTOR_UNSUPPORTED",
                "operation is unavailable on the RT executor in this armd version. Check the API documentation for supported operations.",
            ));
        }
        if inner.core.config().held().is_some() {
            return Err(crate::calibration::CalibError::new(
                409,
                "CONFIG_BUSY",
                "a configuration change or reconciliation is in progress",
            ));
        }
        let ctx = CommitCtx {
            arm: inner.core.id(),
            boot: BootId::process(),
            now: Instant::now(),
            stop_generation: inner.current_stop_gen(),
        };
        let seq = NEXT_CONFIG_REQ_SEQ.fetch_add(1, Ordering::Relaxed);
        let proposal = ConfigProposal {
            domain: ConfigDomain::Calibration,
            expected_revision: crate::supervisor::SupervisorInner::revision(&inner, ConfigDomain::Calibration),
            candidate: CandidateId(seq),
            stamp: Stamp {
                arm: ctx.arm,
                boot: ctx.boot,
                request: RequestId(seq),
                client: ClientId(0),
                client_seq: seq,
                authority: inner.authority(&ctx),
                deadline: ctx.now + std::time::Duration::from_secs(600),
            },
        };
        match crate::supervisor::SupervisorInner::reserve(&mut inner, &proposal, &ctx) {
            Reserved::Granted(reservation) => Ok(Self {
                sup: Some(Arc::clone(sup)),
                reservation: Some(reservation),
            }),
            Reserved::Refused { .. } => Err(crate::calibration::CalibError::new(
                409,
                "CONFIG_BUSY",
                "a configuration change or reconciliation is in progress",
            )),
        }
    }

    pub(crate) fn grant(&self) -> GrantId {
        self.reservation
            .as_ref()
            .expect("LegacyZeroReservationGuard holds a reservation until release")
            .grant()
    }

    pub(crate) async fn release(mut self) {
        if let (Some(sup), Some(reservation)) = (self.sup.take(), self.reservation.take()) {
            let mut inner = sup.inner().write().await;
            if !inner.detached {
                let _ = crate::supervisor::SupervisorInner::release(&mut inner, reservation);
            }
        }
    }
}

impl Drop for LegacyZeroReservationGuard {
    fn drop(&mut self) {
        let (Some(sup), Some(reservation)) = (self.sup.take(), self.reservation.take()) else {
            return;
        };
        if let Ok(mut inner) = sup.inner().try_write() {
            if !inner.detached {
                let _ = crate::supervisor::SupervisorInner::release(&mut inner, reservation);
            }
            return;
        }
        match tokio::runtime::Handle::try_current() {
            Ok(h) => {
                h.spawn(async move {
                    let mut inner = sup.inner().write().await;
                    if !inner.detached {
                        let _ = crate::supervisor::SupervisorInner::release(&mut inner, reservation);
                    }
                });
            }
            Err(_) => {
                let mut inner = sup.inner().blocking_write();
                if !inner.detached {
                    let _ = crate::supervisor::SupervisorInner::release(&mut inner, reservation);
                }
            }
        }
    }
}

/// RAII guard for a granted [`Reservation`] held off-thread across disk rename/activation.
///
/// If dropped early (cancelled future, panic, or early return):
/// - before rename (`renamed == false`): releases the hold (`Released::Cleared`);
/// - after rename (`renamed == true`): forces `PersistedConfig` + `ReleaseConfig` so
///   the hold enters `Reconciling` and motion stays inhibited.
pub struct ReservationGuard {
    sup: Arc<ArmSupervisor>,
    reservation: Option<Reservation>,
    renamed: bool,
    hw_mutated: bool,
    pub_phase: Option<Arc<AtomicU8>>,
}

impl ReservationGuard {
    pub fn new(sup: Arc<ArmSupervisor>, reservation: Reservation) -> Self {
        Self {
            sup,
            reservation: Some(reservation),
            renamed: false,
            hw_mutated: false,
            pub_phase: None,
        }
    }

    pub(crate) fn with_phase(
        sup: Arc<ArmSupervisor>,
        reservation: Reservation,
        pub_phase: Arc<AtomicU8>,
    ) -> Self {
        Self {
            sup,
            reservation: Some(reservation),
            renamed: false,
            hw_mutated: false,
            pub_phase: Some(pub_phase),
        }
    }

    pub fn grant(&self) -> Option<GrantId> {
        self.reservation.as_ref().map(Reservation::grant)
    }

    pub fn mark_renamed(&mut self) {
        self.renamed = true;
    }

    pub fn mark_hw_mutated(&mut self) {
        self.hw_mutated = true;
    }

    pub fn take(&mut self) -> Option<Reservation> {
        self.reservation.take()
    }
}

impl Drop for ReservationGuard {
    fn drop(&mut self) {
        let Some(reservation) = self.reservation.take() else {
            return;
        };
        let domain = reservation.domain();
        let sup = Arc::clone(&self.sup);
        let renamed = self.renamed
            || self.hw_mutated
            || self
                .pub_phase
                .as_ref()
                .is_some_and(|p| p.load(Ordering::SeqCst) >= PUB_PHASE_RENAMING);
        match tokio::runtime::Handle::try_current() {
            Ok(h) => {
                h.spawn(async move {
                    if renamed {
                        let res = sup
                            .dispatch_config_request_owned_reliable(ConfigRequest::Persisted(
                                PersistedConfig {
                                    reservation,
                                    durability: Durability::DurableUnconfirmed,
                                },
                            ))
                            .await;
                        match res {
                            Ok(ConfigReply::Persisted(Ok(r))) => {
                                let rel = sup
                                    .dispatch_config_request_owned_reliable(ConfigRequest::Release(
                                        ReleaseConfig { reservation: r },
                                    ))
                                    .await;
                                if !matches!(rel, Ok(ConfigReply::Released(Released::Reconciling))) {
                                    let _ = sup
                                        .dispatch_config_request_reliable(|| {
                                            ConfigRequest::ForceReconcile(domain)
                                        })
                                        .await;
                                }
                            }
                            _ => {
                                let _ = sup
                                    .dispatch_config_request_reliable(|| {
                                        ConfigRequest::ForceReconcile(domain)
                                    })
                                    .await;
                            }
                        }
                    } else {
                        let _ = sup
                            .dispatch_config_request_owned_reliable(ConfigRequest::Release(
                                ReleaseConfig { reservation },
                            ))
                            .await;
                    }
                });
            }
            Err(_) => {
                // Synchronous fallback outside a Tokio runtime (unit tests).
                if sup.owner_mode() == OWNER_EXECUTOR {
                    if let Some(h) = sup.executor_handle() {
                        if renamed {
                            if let Ok(ConfigReply::Persisted(Ok(r))) =
                                h.call_config(ConfigRequest::Persisted(PersistedConfig {
                                    reservation,
                                    durability: Durability::DurableUnconfirmed,
                                }))
                            {
                                let _ = h.call_config(ConfigRequest::Release(ReleaseConfig {
                                    reservation: r,
                                }));
                            } else {
                                let _ = h.call_config(ConfigRequest::ForceReconcile(domain));
                            }
                        } else {
                            let _ = h.call_config(ConfigRequest::Release(ReleaseConfig {
                                reservation,
                            }));
                        }
                    }
                } else if sup.owner_mode() == OWNER_LEGACY {
                    let mut inner = sup.inner().blocking_write();
                    if !inner.detached {
                        let ctx = CommitCtx {
                            arm: inner.core.id(),
                            boot: BootId::process(),
                            now: Instant::now(),
                            stop_generation: inner.current_stop_gen(),
                        };
                        if renamed {
                            let mut ex = ConfigExchange::new(ConfigRequest::Persisted(PersistedConfig {
                                reservation,
                                durability: Durability::DurableUnconfirmed,
                            }));
                            handle_config_exchange(&mut inner, &ctx, &mut ex);
                            if let Some(ConfigReply::Persisted(Ok(r))) = ex.reply.take() {
                                let mut rel = ConfigExchange::new(ConfigRequest::Release(ReleaseConfig {
                                    reservation: r,
                                }));
                                handle_config_exchange(&mut inner, &ctx, &mut rel);
                            } else {
                                let mut frc = ConfigExchange::new(ConfigRequest::ForceReconcile(domain));
                                handle_config_exchange(&mut inner, &ctx, &mut frc);
                            }
                        } else {
                            let mut rel = ConfigExchange::new(ConfigRequest::Release(ReleaseConfig {
                                reservation,
                            }));
                            handle_config_exchange(&mut inner, &ctx, &mut rel);
                        }
                    }
                }
            }
        }
    }
}

/// Single filesystem mutation inside a [`ConfigWriteOp::Batch`].
#[derive(Debug, Clone)]
pub enum FileWriteOp {
    /// Stage and atomically rename `PendingWrite` over its target path.
    Replace(PendingWrite),
    /// Remove the file at `PathBuf` (`NotFound` is treated as a no-op that did not mutate disk).
    Remove(PathBuf),
}

impl FileWriteOp {
    pub fn target_path(&self) -> &Path {
        match self {
            Self::Replace(pw) => &pw.path,
            Self::Remove(p) => p,
        }
    }
}

/// Filesystem operation performed during a unified [`run_config_commit_detailed`] transaction.
///
/// Every persisted write runs its staging, file fsync, rename, and parent-directory fsync
/// strictly AFTER [`ReserveConfig`] and strictly BEFORE [`ActivateConfig`].
pub enum ConfigWriteOp {
    /// Memory-only (volatile) configuration update with no disk file.
    Volatile,
    /// Stage `PendingWrite` off-thread after reservation, then rename + dir-sync before activation.
    StageAndReplace(PendingWrite),
    /// Ordered batch of file replacements/removals (1..=3 files) with an optional durable
    /// pending-commit marker file written before pre-rename verification (or an already-written
    /// marker created before external vision PUT) and removed only after live activation or
    /// bounded reconciliation succeeds.
    Batch {
        ops: Vec<FileWriteOp>,
        pending_marker: Option<(PathBuf, String)>,
        /// Pre-existing durable intent marker created before an external side effect (e.g.
        /// rebot-vision PUT). Removed ONLY after live activation or reconciliation succeeds;
        /// left for the outer transaction to clean up if pre-rename rollback succeeds.
        existing_marker: Option<PathBuf>,
    },
}

impl From<Option<PendingWrite>> for ConfigWriteOp {
    fn from(w: Option<PendingWrite>) -> Self {
        match w {
            Some(pw) => Self::StageAndReplace(pw),
            None => Self::Volatile,
        }
    }
}

/// Inputs to the unified off-thread two-phase config commit orchestrator.
pub struct ConfigCommitPlan {
    pub proposal: ConfigProposal,
    pub auth: ConfigAuthContext,
    pub precheck: ReservePrecheck,
    pub candidate: ConfigCandidate,
    pub write: ConfigWriteOp,
    /// When `Some(rev)`, enforces `core.workspace_revision == rev` at reserve, pre-commit verify, and activate.
    pub expected_workspace_revision: Option<u64>,
    /// When `Some(rev)`, enforces `core.poses.revision == rev` at reserve, pre-commit verify, and activate.
    pub expected_poses_revision: Option<u64>,
}

/// Outcome of [`run_config_commit`] / [`run_config_commit_detailed`].
#[derive(Debug, Clone)]
pub struct ConfigCommitOutcome {
    pub activated: ConfigActivated,
    pub persisted: bool,
    pub durability_confirmed: bool,
    pub durability_warning: Option<String>,
}

impl ConfigCommitOutcome {
    pub fn disposition(&self) -> CommitDisposition {
        CommitDisposition::Applied
    }
}

/// Typed failure outcome from [`run_config_commit_detailed`] preserving whether disk publication
/// happened, whether the owner entered `HoldState::Reconciling`, and whether activation outcome
/// is unknown (transport error / worker panic after publication).
#[derive(Debug)]
pub struct ConfigCommitError {
    pub error: ArmError,
    pub disk_published: bool,
    pub reconciling: bool,
    pub outcome_unknown: bool,
}

impl ConfigCommitError {
    fn pre_publish(error: ArmError) -> Self {
        Self {
            error,
            disk_published: false,
            reconciling: false,
            outcome_unknown: false,
        }
    }

    fn post_publish_reconciling(error: ArmError) -> Self {
        Self {
            error,
            disk_published: true,
            reconciling: true,
            outcome_unknown: false,
        }
    }

    fn post_publish_unknown(error: ArmError) -> Self {
        Self {
            error,
            disk_published: true,
            reconciling: true,
            outcome_unknown: true,
        }
    }

    pub fn disposition(&self) -> CommitDisposition {
        if self.disk_published || self.reconciling || self.outcome_unknown {
            CommitDisposition::Uncertain
        } else {
            CommitDisposition::Unattempted
        }
    }
}
