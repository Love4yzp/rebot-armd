struct ConfigCommitBackend<FAuth, FPub> {
    sup: Arc<ArmSupervisor>,
    hooks: ConfigCommitTestHooks,
    proposal: ConfigProposal,
    auth: ConfigAuthContext,
    precheck: Option<ReservePrecheck>,
    domain_checks: VerifyDomainChecks,
    candidate: Option<ConfigCandidate>,
    write_op: Option<ConfigWriteOp>,
    pending_marker_path: Option<PathBuf>,
    expected_workspace_revision: Option<u64>,
    expected_poses_revision: Option<u64>,
    replay_episode_refs: Vec<(usize, String)>,
    auth_check: Option<FAuth>,
    update_published: Option<FPub>,
    guard: Option<ReservationGuard>,
    pre_held: Option<Reservation>,
    hw_mutated: bool,
    grant: Option<GrantId>,
    domain: ConfigDomain,
    episode_pin_guard: Option<crate::recording::store::EpisodePinGuard>,
    pub_phase: Arc<AtomicU8>,
}

impl<FAuth, FPub> CommonCommitWorker for ConfigCommitBackend<FAuth, FPub>
where
    FAuth: Fn() -> Result<(), (&'static str, ArmError)> + Send + 'static,
    FPub: FnOnce(&mut PublishedConfig, ConfigActivated) + Send + 'static,
{
    type Ok = ConfigCommitOutcome;
    type Err = ConfigCommitError;
    const RUN_BLOCKING_ON_TOKIO: bool = true;

    fn before_reserve(&mut self) {
        if let Some(h) = self.hooks.before_reserve.as_ref() {
            h();
        }
    }

    fn should_fail_rename_once(&self) -> bool {
        self.hooks
            .fail_rename_once
            .as_ref()
            .is_some_and(|f| f.swap(false, Ordering::AcqRel))
    }

    fn fail_rename_at_index(&self) -> Option<usize> {
        self.hooks.fail_rename_at_index.as_ref().and_then(|f| {
            let idx = f.swap(usize::MAX, Ordering::AcqRel);
            (idx != usize::MAX).then_some(idx)
        })
    }

    fn should_fail_dir_sync_once(&self) -> bool {
        self.hooks
            .fail_dir_sync_once
            .as_ref()
            .is_some_and(|f| f.swap(false, Ordering::AcqRel))
    }

    fn dir_sync_override(&self) -> Option<DirSyncOverride> {
        self.hooks.dir_sync_override.clone()
    }

    async fn reserve(&mut self) -> Result<(), Self::Err> {
        if let Some(reservation) = self.pre_held.take() {
            self.grant = Some(reservation.grant());
            self.domain = reservation.domain();
            let mut g = ReservationGuard::with_phase(
                Arc::clone(&self.sup),
                reservation,
                Arc::clone(&self.pub_phase),
            );
            if self.hw_mutated {
                g.mark_hw_mutated();
            }
            self.guard = Some(g);
            if let Err((_, err)) = (self.auth_check.as_ref().expect("auth_check present"))() {
                self.release_pre_rename().await;
                return Err(if self.hw_mutated {
                    ConfigCommitError::post_publish_reconciling(err)
                } else {
                    ConfigCommitError::pre_publish(err)
                });
            }
            return Ok(());
        }
        if let Err((_, err)) = (self.auth_check.as_ref().expect("auth_check present"))() {
            return Err(ConfigCommitError::pre_publish(err));
        }
        let precheck = self.precheck.take().expect("precheck taken once in reserve");
        let reservation = match self
            .sup
            .dispatch_config_request_owned_reliable(ConfigRequest::Reserve(ReserveConfig {
                proposal: self.proposal,
                auth: self.auth,
                precheck,
                expected_workspace_revision: self.expected_workspace_revision,
                expected_poses_revision: self.expected_poses_revision,
            }))
            .await
        {
            Ok(ConfigReply::Reserved(Ok(r))) => r,
            Ok(ConfigReply::Reserved(Err(e))) => {
                return Err(ConfigCommitError::pre_publish(e.to_arm_error()));
            }
            Err(e) => {
                return Err(ConfigCommitError::pre_publish(e.to_arm_error()));
            }
            _ => {
                return Err(ConfigCommitError::pre_publish(ArmError::Internal(
                    "unexpected config reserve reply".into(),
                )));
            }
        };
        self.grant = Some(reservation.grant());
        self.domain = reservation.domain();
        self.guard = Some(ReservationGuard::with_phase(
            Arc::clone(&self.sup),
            reservation,
            Arc::clone(&self.pub_phase),
        ));
        Ok(())
    }

    async fn prepare_write_after_reserve(&mut self) -> Result<Option<PendingWrite>, Self::Err> {
        unreachable!("ConfigCommitBackend uses prepare_write_op_after_reserve")
    }

    async fn prepare_write_op_after_reserve(&mut self) -> Result<ConfigWriteOp, Self::Err> {
        // For `Sequences` saves referencing replay episodes, atomically verify existence and pin
        // them in `EpisodeStore` right under the granted `Sequences` reservation so concurrent
        // episode deletion is refused with 409 IN_USE and an already-deleted episode aborts
        // cleanly with 422 SEQUENCE_REF_MISSING.
        if !self.replay_episode_refs.is_empty() {
            let store = self.sup.episode_store().await;
            match store.pin_episodes_for_sequence(&self.replay_episode_refs) {
                Ok(pg) => self.episode_pin_guard = Some(pg),
                Err((step, ep_id)) => {
                    return Err(ConfigCommitError::pre_publish(ArmError::detailed(
                        422,
                        "SEQUENCE_REF_MISSING",
                        format!("step {step}: no episode '{ep_id}'"),
                        json!({"step": step}),
                    )));
                }
            }
        }
        Ok(self.write_op.take().unwrap_or(ConfigWriteOp::Volatile))
    }

    fn after_reserve_before_rename(&mut self) -> bool {
        if let Some(h) = self.hooks.after_reserve_before_rename.as_ref() {
            h();
        }
        false
    }

    async fn verify_authority_before_rename(&mut self) -> Result<(), Self::Err> {
        if let Err((_, err)) = (self.auth_check.as_ref().expect("auth_check present"))() {
            return Err(ConfigCommitError::pre_publish(err));
        }
        let grant = self.grant.expect("reservation granted before verify");
        match self
            .sup
            .dispatch_config_request_owned_reliable(ConfigRequest::VerifyAuthority {
                domain: self.domain,
                grant,
                proposal: self.proposal,
                auth: self.auth,
                expected_workspace_revision: self.expected_workspace_revision,
                expected_poses_revision: self.expected_poses_revision,
                domain_checks: self.domain_checks,
            })
            .await
        {
            Ok(ConfigReply::AuthorityVerified(Ok(()))) => Ok(()),
            Ok(ConfigReply::AuthorityVerified(Err(e))) => {
                Err(ConfigCommitError::pre_publish(e.to_arm_error()))
            }
            Err(e) => Err(ConfigCommitError::pre_publish(e.to_arm_error())),
            _ => Err(ConfigCommitError::pre_publish(ArmError::Internal(
                "unexpected authority verification reply".into(),
            ))),
        }
    }

    fn on_rename_starting(&mut self) {
        self.pub_phase.store(PUB_PHASE_RENAMING, Ordering::Release);
    }

    fn on_renamed(&mut self) {
        self.pub_phase.store(PUB_PHASE_RENAMED, Ordering::Release);
        if let Some(g) = self.guard.as_mut() {
            g.mark_renamed();
        }
    }

    async fn mark_persisted(&mut self) -> Result<(), Self::Err> {
        let sim_persisted_fail = self
            .hooks
            .fail_persisted_once
            .as_ref()
            .is_some_and(|f| f.swap(false, Ordering::AcqRel));
        let r = self
            .guard
            .as_mut()
            .and_then(|g| g.take())
            .expect("reservation held by guard");
        if sim_persisted_fail {
            if let Some(pg) = self.episode_pin_guard.take() {
                pg.keep_pinned_for_reconcile();
            }
            if let Ok(ConfigReply::Persisted(Ok(pr))) = self
                .sup
                .dispatch_config_request_owned_reliable(ConfigRequest::Persisted(PersistedConfig {
                    reservation: r,
                    durability: Durability::DurableUnconfirmed,
                }))
                .await
            {
                let _ = self
                    .sup
                    .dispatch_config_request_owned_reliable(ConfigRequest::Release(ReleaseConfig {
                        reservation: pr,
                    }))
                    .await;
            }
            return Err(ConfigCommitError::post_publish_reconciling(
                ConfigError::Reconciling("SIMULATED_PERSISTED_ERR").to_arm_error(),
            ));
        }
        let persisted_r = match self
            .sup
            .dispatch_config_request_owned_reliable(ConfigRequest::Persisted(PersistedConfig {
                reservation: r,
                durability: Durability::DurableUnconfirmed,
            }))
            .await
        {
            Ok(ConfigReply::Persisted(Ok(r))) => r,
            Ok(ConfigReply::Persisted(Err(e))) => {
                if let Some(pg) = self.episode_pin_guard.take() {
                    pg.keep_pinned_for_reconcile();
                }
                let domain = self.domain;
                let _ = self
                    .sup
                    .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                    .await;
                return Err(ConfigCommitError::post_publish_reconciling(e.to_arm_error()));
            }
            Err(e) => {
                if let Some(pg) = self.episode_pin_guard.take() {
                    pg.keep_pinned_for_reconcile();
                }
                let domain = self.domain;
                let _ = self
                    .sup
                    .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                    .await;
                return Err(ConfigCommitError::post_publish_reconciling(e.to_arm_error()));
            }
            _ => {
                if let Some(pg) = self.episode_pin_guard.take() {
                    pg.keep_pinned_for_reconcile();
                }
                let domain = self.domain;
                let _ = self
                    .sup
                    .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                    .await;
                return Err(ConfigCommitError::post_publish_reconciling(
                    ArmError::Internal("unexpected config persisted reply".into()),
                ));
            }
        };
        let mut g = ReservationGuard::with_phase(
            Arc::clone(&self.sup),
            persisted_r,
            Arc::clone(&self.pub_phase),
        );
        g.mark_renamed();
        self.guard = Some(g);
        Ok(())
    }

    async fn reconcile_after_partial_rename(
        &mut self,
        failed_path: PathBuf,
        err: String,
    ) -> Self::Err {
        if let Some(pg) = self.episode_pin_guard.take() {
            pg.keep_pinned_for_reconcile();
        }
        if let Some(g) = self.guard.as_mut() {
            g.mark_renamed();
            if let Some(r) = g.take() {
                if let Ok(ConfigReply::Persisted(Ok(pr))) = self
                    .sup
                    .dispatch_config_request_owned_reliable(ConfigRequest::Persisted(
                        PersistedConfig {
                            reservation: r,
                            durability: Durability::DurableUnconfirmed,
                        },
                    ))
                    .await
                {
                    let _ = self
                        .sup
                        .dispatch_config_request_owned_reliable(ConfigRequest::Release(
                            ReleaseConfig { reservation: pr },
                        ))
                        .await;
                } else {
                    let domain = self.domain;
                    let _ = self
                        .sup
                        .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                        .await;
                }
            }
        }
        let file_name = target_file_label(&failed_path);
        let msg = format!(
            "Configuration persistence failed mid-batch at {file_name} ({err}); disk state may be partial, reconciliation required"
        );
        let bounded = BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::new(&msg);
        let domain = self.domain;
        let _ = self
            .sup
            .dispatch_config_request_reliable(|| ConfigRequest::LatchConfigReconcileFault {
                domain,
                message: bounded,
            })
            .await;
        ConfigCommitError::post_publish_reconciling(ArmError::Rejected {
            status: 500,
            code: "PERSIST_FAILED".into(),
            message: msg,
        })
    }

    async fn reconcile_after_dir_sync_failure(
        &mut self,
        target_path: PathBuf,
        warn: String,
    ) -> Self::Err {
        self.reconcile_after_dir_sync_failure_paths(vec![target_path], warn)
            .await
    }

    async fn reconcile_after_dir_sync_failure_paths(
        &mut self,
        target_paths: Vec<PathBuf>,
        warn: String,
    ) -> Self::Err {
        let mut expected_from = self.proposal.expected_revision;
        if let Some(r) = self.guard.as_mut().and_then(|g| g.take()) {
            expected_from = r.from();
            let rel = self
                .sup
                .dispatch_config_request_owned_reliable(ConfigRequest::Release(ReleaseConfig {
                    reservation: r,
                }))
                .await;
            if !matches!(rel, Ok(ConfigReply::Released(Released::Reconciling))) {
                let domain = self.domain;
                let _ = self
                    .sup
                    .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                    .await;
            }
        }
        if self.hw_mutated {
            // B3: Hardware has already mutated; do NOT spawn config-only dir-sync retry.
            // Keep HoldState::Reconciling and .calibration_commit.pending until reconciled offline.
            if let Some(pg) = self.episode_pin_guard.take() {
                pg.keep_pinned_for_reconcile();
            }
            let file_name = target_paths
                .first()
                .map(|p| target_file_label(p))
                .unwrap_or_else(|| "calibration.json".to_string());
            let msg = format!(
                "Hardware commissioning persisted {file_name} but parent dir fsync failed ({warn}); hardware and disk reconciliation required"
            );
            let bounded = BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::new(&msg);
            let domain = self.domain;
            let _ = self
                .sup
                .dispatch_config_request_reliable(|| ConfigRequest::LatchConfigReconcileFault {
                    domain,
                    message: bounded,
                })
                .await;
            return ConfigCommitError::post_publish_reconciling(ArmError::Rejected {
                status: 500,
                code: "PERSIST_FAILED".into(),
                message: msg,
            });
        }
        if let (Some(candidate), Some(auth_check), Some(update_published)) = (
            self.candidate.take(),
            self.auth_check.take(),
            self.update_published.take(),
        ) {
            let interval = self
                .hooks
                .reconcile_retry_interval
                .unwrap_or(DEFAULT_RECONCILE_RETRY_INTERVAL);
            let max_attempts = self
                .hooks
                .reconcile_max_attempts
                .unwrap_or(DEFAULT_RECONCILE_MAX_ATTEMPTS);
            spawn_config_reconcile_retry(
                Arc::clone(&self.sup),
                self.domain,
                target_paths,
                self.pending_marker_path.take(),
                expected_from,
                self.proposal,
                self.auth,
                candidate,
                self.expected_workspace_revision,
                self.expected_poses_revision,
                auth_check,
                update_published,
                self.episode_pin_guard.take(),
                self.hooks.dir_sync_override.clone(),
                interval,
                max_attempts,
                warn.clone(),
            );
        } else if let Some(pg) = self.episode_pin_guard.take() {
            pg.keep_pinned_for_reconcile();
        }
        ConfigCommitError::post_publish_reconciling(ArmError::Rejected {
            status: 500,
            code: "PERSIST_FAILED".into(),
            message: format!("Parent directory fsync failed after rename ({warn}); reconciliation required"),
        })
    }

    fn after_rename_before_activate(&mut self) -> bool {
        if let Some(h) = self.hooks.after_rename_before_activate.as_ref() {
            h();
        }
        false
    }

    async fn activate_and_publish(&mut self, disk_published: bool) -> Result<Self::Ok, Self::Err> {
        let post_rename_revoked = match (self.auth_check.as_ref().expect("auth_check present"))() {
            Ok(()) => None,
            Err((code, err)) => {
                if !disk_published {
                    self.release_pre_rename().await;
                    return Err(ConfigCommitError::pre_publish(err));
                }
                Some(code)
            }
        };
        let reservation = self
            .guard
            .as_mut()
            .and_then(|g| g.take())
            .expect("reservation held by guard");
        let candidate = self.candidate.take().expect("candidate taken once in activate");
        let durability = if disk_published {
            Durability::Durable
        } else {
            Durability::Volatile
        };
        let activated = match self
            .sup
            .dispatch_config_request_owned_reliable(ConfigRequest::Activate(ActivateConfig {
                reservation,
                auth: self.auth,
                revoked_off_thread: post_rename_revoked,
                candidate,
                durability,
                expected_workspace_revision: self.expected_workspace_revision,
                expected_poses_revision: self.expected_poses_revision,
            }))
            .await
        {
            Ok(ConfigReply::Activated(Ok(act))) => act,
            Ok(ConfigReply::Activated(Err(e))) => {
                let is_reconciling = matches!(e, ConfigError::Reconciling(_)) || disk_published;
                if is_reconciling {
                    if let Some(pg) = self.episode_pin_guard.take() {
                        pg.keep_pinned_for_reconcile();
                    }
                }
                if disk_published {
                    if !matches!(e, ConfigError::Reconciling(_)) {
                        let domain = self.domain;
                        let _ = self
                            .sup
                            .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                            .await;
                    }
                    tracing::error!(
                        "Configuration written on disk but not activated: {:?}; reconciling",
                        e
                    );
                }
                return Err(ConfigCommitError {
                    error: e.to_arm_error(),
                    disk_published,
                    reconciling: is_reconciling,
                    outcome_unknown: false,
                });
            }
            Err(e) => {
                if disk_published {
                    if let Some(pg) = self.episode_pin_guard.take() {
                        pg.keep_pinned_for_reconcile();
                    }
                    // Transport failed after disk publication: activation outcome and
                    // PublishedConfigHub sync are unconfirmed, so unconditionally force
                    // Reconciling to keep motion inhibited until reconciled.
                    let domain = self.domain;
                    let _ = self
                        .sup
                        .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                        .await;
                    return Err(ConfigCommitError::post_publish_unknown(e.to_arm_error()));
                }
                return Err(ConfigCommitError::pre_publish(e.to_arm_error()));
            }
            _ => {
                if disk_published {
                    if let Some(pg) = self.episode_pin_guard.take() {
                        pg.keep_pinned_for_reconcile();
                    }
                    let domain = self.domain;
                    let _ = self
                        .sup
                        .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                        .await;
                    return Err(ConfigCommitError::post_publish_unknown(ArmError::Internal(
                        "unexpected config activate reply".into(),
                    )));
                }
                return Err(ConfigCommitError::pre_publish(ArmError::Internal(
                    "unexpected config activate reply".into(),
                )));
            }
        };

        // Publish committed sequence revision BEFORE dropping `episode_pin_guard` so concurrent
        // episode deletes linearize cleanly with the newly active `SequenceFile`.
        if self.domain == ConfigDomain::Sequences {
            self.sup.set_sequences_revision(activated.revision);
        }

        let update_published = self
            .update_published
            .take()
            .expect("update_published called once");
        self.sup.published_config_hub().update(|cfg| {
            cfg.workspace_revision = activated.workspace_revision;
            for i in 0..activated.limit_len.min(cfg.config.limits.len()) {
                cfg.config.limits[i].min_position = activated.limit_min[i];
                cfg.config.limits[i].max_position = activated.limit_max[i];
                cfg.config.limits[i].max_velocity = activated.limit_vel[i];
            }
            update_published(cfg, activated);
        });
        sync_prep_env_from_published(&self.sup, Some(activated.motion_config_revision));
        drop(self.episode_pin_guard.take());

        Ok(ConfigCommitOutcome {
            activated,
            persisted: disk_published,
            durability_confirmed: true,
            durability_warning: None,
        })
    }

    async fn release_pre_rename(&mut self) {
        if self.hw_mutated {
            if let Some(pg) = self.episode_pin_guard.take() {
                pg.keep_pinned_for_reconcile();
            }
            if let Some(g) = self.guard.as_mut() {
                g.mark_renamed();
                if let Some(r) = g.take() {
                    if let Ok(ConfigReply::Persisted(Ok(pr))) = self
                        .sup
                        .dispatch_config_request_owned_reliable(ConfigRequest::Persisted(
                            PersistedConfig {
                                reservation: r,
                                durability: Durability::DurableUnconfirmed,
                            },
                        ))
                        .await
                    {
                        let _ = self
                            .sup
                            .dispatch_config_request_owned_reliable(ConfigRequest::Release(
                                ReleaseConfig { reservation: pr },
                            ))
                            .await;
                    } else {
                        let domain = self.domain;
                        let _ = self
                            .sup
                            .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                            .await;
                    }
                }
            } else {
                let domain = self.domain;
                let _ = self
                    .sup
                    .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                    .await;
            }
            return;
        }
        drop(self.episode_pin_guard.take());
        if let Some(r) = self.guard.as_mut().and_then(|g| g.take()) {
            let _ = self
                .sup
                .dispatch_config_request_owned_reliable(ConfigRequest::Release(ReleaseConfig {
                    reservation: r,
                }))
                .await;
        }
    }

    async fn abort_pre_rename_fs(&mut self, _phase: &'static str, err: String) -> Self::Err {
        self.release_pre_rename().await;
        let arm_err = ArmError::Rejected {
            status: 500,
            code: "PERSIST_FAILED".into(),
            message: format!("Failed to persist configuration: {err}"),
        };
        if self.hw_mutated {
            let domain = self.domain;
            let msg = format!(
                "Hardware commissioning persistence failed ({err}); hardware and disk reconciliation required"
            );
            let bounded = BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::new(&msg);
            let _ = self
                .sup
                .dispatch_config_request_reliable(|| ConfigRequest::LatchConfigReconcileFault {
                    domain,
                    message: bounded,
                })
                .await;
            ConfigCommitError::post_publish_reconciling(arm_err)
        } else {
            ConfigCommitError::pre_publish(arm_err)
        }
    }

    async fn reconcile_rename_join_error(&mut self, err: String) -> Self::Err {
        if let Some(pg) = self.episode_pin_guard.take() {
            pg.keep_pinned_for_reconcile();
        }
        if let Some(g) = self.guard.as_mut() {
            g.mark_renamed();
            if let Some(r) = g.take() {
                if let Ok(ConfigReply::Persisted(Ok(pr))) = self
                    .sup
                    .dispatch_config_request_owned_reliable(ConfigRequest::Persisted(
                        PersistedConfig {
                            reservation: r,
                            durability: Durability::DurableUnconfirmed,
                        },
                    ))
                    .await
                {
                    let _ = self
                        .sup
                        .dispatch_config_request_owned_reliable(ConfigRequest::Release(
                            ReleaseConfig { reservation: pr },
                        ))
                        .await;
                } else {
                    let domain = self.domain;
                    let _ = self
                        .sup
                        .dispatch_config_request_reliable(|| ConfigRequest::ForceReconcile(domain))
                        .await;
                }
            }
        }
        ConfigCommitError::post_publish_reconciling(ArmError::Rejected {
            status: 500,
            code: "PERSIST_FAILED".into(),
            message: format!("Failed to persist configuration: rename task failed: {err}"),
        })
    }

    fn note_marker_cleanup_warning(&mut self, ok: &mut Self::Ok, warn: String) {
        ok.durability_confirmed = false;
        ok.durability_warning = Some(warn);
    }

    async fn reconcile_after_marker_error(&mut self, err: String) -> Self::Err {
        self.reconcile_rename_join_error(format!("pending commit marker error: {err}"))
            .await
    }

    fn preserve_marker_on_abort(&self) -> bool {
        self.hw_mutated
    }

    fn worker_disconnected_err(&mut self) -> Self::Err {
        if self.hw_mutated || self.pub_phase.load(Ordering::Acquire) != PUB_PHASE_PRE_RENAME {
            ConfigCommitError::post_publish_unknown(ArmError::Internal(
                "config commit worker disconnected after rename".into(),
            ))
        } else {
            ConfigCommitError::pre_publish(ArmError::Internal(
                "config commit worker disconnected".into(),
            ))
        }
    }
}

async fn run_config_commit_worker<FAuth, FPub>(
    sup: Arc<ArmSupervisor>,
    plan: ConfigCommitPlan,
    pre_held: Option<Reservation>,
    hw_mutated: bool,
    auth_check: FAuth,
    update_published: FPub,
    pub_phase: Arc<AtomicU8>,
) -> Result<ConfigCommitOutcome, ConfigCommitError>
where
    FAuth: Fn() -> Result<(), (&'static str, ArmError)> + Send + 'static,
    FPub: FnOnce(&mut PublishedConfig, ConfigActivated) + Send + 'static,
{
    let hooks = sup.config_commit_test_hooks();
    let cw_lock = sup.config_write_lock();
    let _cw = cw_lock.lock().await;

    let ConfigCommitPlan {
        proposal,
        auth,
        mut precheck,
        candidate,
        write,
        expected_workspace_revision,
        expected_poses_revision,
    } = plan;

    let domain_checks = match &precheck {
        ReservePrecheck::Calibration {
            expected_txn_id,
            operator_grant,
            require_kinematics_disarmed,
            expected_grasp_setup_revision,
            expected_camera_epoch,
            ..
        } => VerifyDomainChecks {
            expected_camera_epoch: *expected_camera_epoch,
            expected_grasp_setup_revision: *expected_grasp_setup_revision,
            expected_gripper_calib_revision: None,
            require_workspace_unblocked: true,
            require_kinematics_disarmed: *require_kinematics_disarmed,
            require_software_zero_idle: false,
            require_mit_torque_off: false,
            expected_txn_id: *expected_txn_id,
            operator_grant: Some(*operator_grant),
        },
        ReservePrecheck::SoftwareJointZero {
            expected_txn_id,
            operator_grant,
            expected_gripper_calib_revision,
            ..
        } => VerifyDomainChecks {
            expected_grasp_setup_revision: None,
            expected_gripper_calib_revision: *expected_gripper_calib_revision,
            require_workspace_unblocked: false,
            require_kinematics_disarmed: false,
            require_software_zero_idle: true,
            require_mit_torque_off: false,
            expected_txn_id: *expected_txn_id,
            operator_grant: Some(*operator_grant),
            expected_camera_epoch: None,
        },
        ReservePrecheck::MitCommissioning {
            expected_txn_id,
            operator_grant,
            ..
        } => VerifyDomainChecks {
            expected_grasp_setup_revision: None,
            expected_gripper_calib_revision: None,
            require_workspace_unblocked: false,
            require_kinematics_disarmed: false,
            require_software_zero_idle: false,
            require_mit_torque_off: true,
            expected_txn_id: *expected_txn_id,
            operator_grant: Some(*operator_grant),
            expected_camera_epoch: None,
        },
        _ => VerifyDomainChecks::default(),
    };

    // For `Sequences` saves, collect replay-step `(step_idx, episode_id)` references and ensure
    // `reserved_pins` covers BOTH pose and replay episode IDs across the reservation lifetime.
    let mut replay_episode_refs: Vec<(usize, String)> = Vec::new();
    if let ReservePrecheck::Sequences {
        steps: Some(ref steps),
        ref mut reserved_pins,
        ..
    } = precheck
    {
        for (i, step) in steps.iter().enumerate() {
            if let Step::Replay { episode_id, .. } = step {
                replay_episode_refs.push((i, episode_id.clone()));
            }
        }
        if reserved_pins.is_none() {
            let pose_ids = steps
                .iter()
                .filter_map(|s| match s {
                    Step::Pose { pose_id, .. } => Some(pose_id.clone()),
                    _ => None,
                })
                .collect();
            let episode_ids = replay_episode_refs.iter().map(|(_, id)| id.clone()).collect();
            *reserved_pins = Some(crate::sequences::ReservedSequencePins {
                sequence_id: String::new(),
                pose_ids,
                episode_ids,
            });
        }
    }

    let pending_marker_path = match &write {
        ConfigWriteOp::Batch {
            pending_marker,
            existing_marker,
            ..
        } => pending_marker
            .as_ref()
            .map(|(p, _)| p.clone())
            .or_else(|| existing_marker.clone()),
        _ => None,
    };
    let domain = proposal.domain;
    let mut backend = ConfigCommitBackend {
        sup,
        hooks,
        proposal,
        auth,
        precheck: Some(precheck),
        domain_checks,
        candidate: Some(candidate),
        write_op: Some(write),
        pending_marker_path,
        expected_workspace_revision,
        expected_poses_revision,
        replay_episode_refs,
        auth_check: Some(auth_check),
        update_published: Some(update_published),
        guard: None,
        pre_held,
        hw_mutated,
        grant: None,
        domain,
        episode_pin_guard: None,
        pub_phase,
    };
    execute_common_commit(&mut backend).await
}

fn sync_prep_env_from_published(sup: &ArmSupervisor, motion_config_rev: Option<u64>) {
    let Some(pub_cfg) = sup.published_config_hub().latest() else {
        return;
    };
    if let Some(cur) = sup.hub().prep_env() {
        let mut next = (*cur).clone();
        next.config = pub_cfg.config.clone();
        next.workspace_policy = pub_cfg.workspace_policy().map(|(ws, _)| ws.clone());
        next.poses = pub_cfg.poses.list.clone();
        next.sequences = pub_cfg.sequences.clone();
        next.grasp_setup = pub_cfg.grasp_setup();
        next.calibration = pub_cfg.calibration.clone();
        next.camera_calibrated = pub_cfg.camera_calibrated();
        next.joint_zero_offsets = pub_cfg.joint_zero_offsets.clone();
        next.workspace_revision = pub_cfg.workspace_revision;
        next.calibration_revision = pub_cfg.calibration_revision;
        next.poses_revision = pub_cfg.poses.revision;
        next.sequences_revision = pub_cfg.sequences.revision;
        next.grasp_setup_revision = pub_cfg.grasp_setup_revision;
        next.gripper_calib_revision = pub_cfg.gripper_calib_revision;
        sup.hub().update_prep_env(Arc::new(next));
    }
    sup.hub().update_service_identity_from_config(&pub_cfg);
    let apply_mc = |cur_mc: &crate::rt_core::requests::motion::MotionConfigSnapshot| {
        let mut next_mc = cur_mc.clone();
        next_mc.config = pub_cfg.config.clone();
        next_mc.workspace = pub_cfg.workspace_policy().map(|(ws, _)| ws.clone());
        // Mirror `SupervisorInner::power_budget()`: disabled budgets filter to `None` (hash = 0).
        next_mc.power_budget = pub_cfg.config.power_budget.as_ref().filter(|p| p.enabled).cloned();
        next_mc.power_budget_hash =
            crate::rt_core::requests::motion::power_budget_fingerprint(next_mc.power_budget.as_ref());
        next_mc.workspace_revision = pub_cfg.workspace_revision;
        if let Some(rev) = motion_config_rev {
            next_mc.motion_config_revision = rev;
        }
        Arc::new(next_mc)
    };
    if let Some(cur_mc) = sup.hub().motion_config() {
        sup.hub().set_motion_config(apply_mc(&cur_mc));
    }
    if let Some(cur_legacy_mc) = sup.hub().legacy_motion_config() {
        sup.hub().set_legacy_motion_config_if_newer(apply_mc(&cur_legacy_mc));
    }
}

fn target_file_label(path: &std::path::Path) -> String {
    path.file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| path.display().to_string())
}

async fn is_owner_stopped(sup: &ArmSupervisor) -> bool {
    match sup.owner_mode() {
        OWNER_EXECUTOR => sup.executor_handle().is_none_or(|h| h.is_exited()),
        OWNER_LEGACY => sup.inner().read().await.detached,
        _ => true,
    }
}

/// Bounded off-RT post-rename reconciliation retry loop for every PR C config family.
///
/// Re-runs parent-directory fsync and live authority rechecks on a bounded backoff strictly off
/// `armd-control`:
/// - On success: swaps the candidate in-place, calls `ConfigAuthority::finish_reconcile`, updates
///   `PublishedConfigHub`, and lifts the motion inhibit.
/// - On exhaustion or non-recoverable post-rename authority/invariant divergence: latches a clear
///   non-recoverable config fault naming the file so the user sees why motion stays inhibited.
#[allow(clippy::too_many_arguments)]
fn spawn_config_reconcile_retry<FAuth, FPub>(
    sup: Arc<ArmSupervisor>,
    domain: ConfigDomain,
    target_paths: Vec<PathBuf>,
    mut pending_marker_path: Option<PathBuf>,
    expected_from: u64,
    proposal: ConfigProposal,
    auth: ConfigAuthContext,
    candidate: ConfigCandidate,
    expected_workspace_revision: Option<u64>,
    expected_poses_revision: Option<u64>,
    auth_check: FAuth,
    update_published: FPub,
    mut episode_pin_guard: Option<crate::recording::store::EpisodePinGuard>,
    dir_sync_override: Option<DirSyncOverride>,
    interval: std::time::Duration,
    max_attempts: u32,
    initial_warn: String,
) where
    FAuth: Fn() -> Result<(), (&'static str, ArmError)> + Send + 'static,
    FPub: FnOnce(&mut PublishedConfig, ConfigActivated) + Send + 'static,
{
    tokio::spawn(async move {
        let file_name = target_paths
            .first()
            .map(|p| target_file_label(p))
            .unwrap_or_else(|| "state".to_string());
        let mut last_warn = initial_warn;
        let mut candidate_opt = Some(candidate);
        let mut update_pub_opt = Some(update_published);
        let total_attempts = max_attempts.max(1);

        let latch_fault = |sup: Arc<ArmSupervisor>,
                           domain: ConfigDomain,
                           msg: String,
                           ep_guard: Option<crate::recording::store::EpisodePinGuard>| async move {
            tracing::error!("{msg}");
            if let Some(pg) = ep_guard {
                pg.keep_pinned_for_reconcile();
            }
            let bounded = BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::new(&msg);
            let _ = sup
                .dispatch_config_request_reliable(|| ConfigRequest::LatchConfigReconcileFault {
                    domain,
                    message: bounded,
                })
                .await;
        };

        for attempt in 1..=total_attempts {
            tokio::time::sleep(interval).await;
            if is_owner_stopped(&sup).await {
                if let Some(pg) = episode_pin_guard.take() {
                    pg.keep_pinned_for_reconcile();
                }
                return;
            }
            match sup
                .dispatch_config_request_reliable(|| ConfigRequest::InspectHold(domain))
                .await
            {
                Ok(ConfigReply::HoldInspected {
                    state: Some(crate::rt_core::config_iface::HoldState::Reconciling),
                    ..
                }) => {}
                Ok(_) => {
                    // Already reconciled externally.
                    drop(episode_pin_guard.take());
                    return;
                }
                Err(_) => {
                    if let Some(pg) = episode_pin_guard.take() {
                        pg.keep_pinned_for_reconcile();
                    }
                    return;
                }
            }

            let unique_syncs = unique_dir_syncs(
                target_paths
                    .iter()
                    .map(|p| PendingDirSync::for_path(p))
                    .collect(),
            );
            let ov = dir_sync_override.clone();
            let sync_res = tokio::task::spawn_blocking(move || {
                for pds in unique_syncs {
                    let outcome = match ov.as_ref() {
                        Some(f) => pds.sync_with(|dir| f(dir)),
                        None => pds.sync_parent_dir(),
                    };
                    if let PublishOutcome::PublishedDurabilityUnconfirmed(w) = outcome {
                        return Err(w);
                    }
                }
                Ok(())
            })
            .await
            .map_err(|e| e.to_string())
            .and_then(|r| r);

            if let Err(w) = sync_res {
                last_warn = w;
                tracing::warn!(
                    "Config reconciliation retry {attempt}/{total_attempts} for {file_name} failed parent dir fsync: {last_warn}"
                );
                continue;
            }

            // Directory fsync succeeded; serialize with config writes and recheck authority + finish_reconcile.
            let cw_lock = sup.config_write_lock();
            let _cw = cw_lock.lock().await;
            if let Err((code, _)) = (auth_check)() {
                let msg = format!(
                    "Configuration persistence failed for {file_name}: post-rename authority revoked ({code})"
                );
                latch_fault(sup, domain, msg, episode_pin_guard.take()).await;
                return;
            }
            let Some(cand) = candidate_opt.take() else {
                return;
            };
            let cleanup_marker_txn_id = pending_marker_path
                .is_some()
                .then(next_calibration_txn_id);
            match sup
                .dispatch_config_request_owned_reliable(ConfigRequest::FinishReconcile(
                    FinishReconcileConfig {
                        domain,
                        expected_from,
                        proposal,
                        auth,
                        candidate: cand,
                        expected_workspace_revision,
                        expected_poses_revision,
                        cleanup_marker_txn_id,
                    },
                ))
                .await
            {
                Ok(ConfigReply::Activated(Ok(activated))) => {
                    let cleanup_guard = cleanup_marker_txn_id.map(|tid| {
                        sup.published_config_hub().update(|cfg| {
                            cfg.calibration_busy = true;
                            cfg.calibration_txn_id = Some(tid);
                        });
                        crate::calibration::ExecutorTxnGuard::new(Arc::clone(&sup), tid)
                    });
                    if domain == ConfigDomain::Sequences {
                        sup.set_sequences_revision(activated.revision);
                    }
                    if let Some(update_pub) = update_pub_opt.take() {
                        sup.published_config_hub().update(|cfg| {
                            cfg.workspace_revision = activated.workspace_revision;
                            for i in 0..activated.limit_len.min(cfg.config.limits.len()) {
                                cfg.config.limits[i].min_position = activated.limit_min[i];
                                cfg.config.limits[i].max_position = activated.limit_max[i];
                                cfg.config.limits[i].max_velocity = activated.limit_vel[i];
                            }
                            update_pub(cfg, activated);
                        });
                        sync_prep_env_from_published(&sup, Some(activated.motion_config_revision));
                    }
                    if let Some(mp) = pending_marker_path.take() {
                        let rm_res = tokio::task::spawn_blocking(move || {
                            remove_pending_commit_marker(&mp)
                        })
                        .await
                        .map_err(|e| e.to_string())
                        .and_then(|r| r);
                        if let Err(e) = rm_res {
                            tracing::error!(
                                "Config reconciliation activated {file_name} but failed to remove pending commit marker: {e}"
                            );
                        }
                    }
                    if let Some(g) = cleanup_guard {
                        g.release().await;
                    }
                    drop(episode_pin_guard.take());
                    tracing::info!(
                        "Config reconciliation succeeded for {file_name} on retry {attempt}/{total_attempts}; motion inhibit lifted"
                    );
                    return;
                }
                Ok(ConfigReply::Activated(Err(ConfigError::NotHeld))) => {
                    drop(episode_pin_guard.take());
                    return;
                }
                Ok(ConfigReply::Activated(Err(err))) => {
                    let msg = format!(
                        "Configuration persistence failed for {file_name}: post-rename reconciliation rejected ({})",
                        err.to_arm_error()
                    );
                    latch_fault(sup, domain, msg, episode_pin_guard.take()).await;
                    return;
                }
                Err(_) | Ok(_) => {
                    if let Some(pg) = episode_pin_guard.take() {
                        pg.keep_pinned_for_reconcile();
                    }
                    return;
                }
            }
        }

        let msg = format!(
            "Configuration persistence failed for {file_name} after {total_attempts} reconciliation attempts: {last_warn}"
        );
        latch_fault(sup, domain, msg, episode_pin_guard.take()).await;
    });
}
