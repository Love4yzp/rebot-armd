const PUB_PHASE_PRE_RENAME: u8 = 0;
const PUB_PHASE_RENAMING: u8 = 1;
const PUB_PHASE_RENAMED: u8 = 2;

/// Unified, cancellation-safe off-thread two-phase config commit orchestrator for BOTH
/// `RtOwner::Legacy` and `RtOwner::Executor`.
///
/// Runs inside a detached worker task so dropping/cancelling the caller's future mid-`Reserve`,
/// mid-`rename_only`, or mid-`remove_file` NEVER strands a reservation or clears a hold while a
/// blocking rename/unlink publishes to disk: the worker retains the exact filesystem outcome and
/// drives `ReleaseConfig` (`Cleared`) or `PersistedConfig` + `ActivateConfig`/`Reconciling` to
/// completion using queue-backpressure-resilient owner dispatch.
pub async fn run_config_commit_detailed<FAuth, FPub>(
    sup: &Arc<ArmSupervisor>,
    plan: ConfigCommitPlan,
    auth_check: FAuth,
    update_published: FPub,
) -> Result<ConfigCommitOutcome, ConfigCommitError>
where
    FAuth: Fn() -> Result<(), (&'static str, ArmError)> + Send + 'static,
    FPub: FnOnce(&mut PublishedConfig, ConfigActivated) + Send + 'static,
{
    let sup_w = Arc::clone(sup);
    let pub_phase = Arc::new(AtomicU8::new(PUB_PHASE_PRE_RENAME));
    let pub_phase_w = Arc::clone(&pub_phase);
    let (done_tx, done_rx) = tokio::sync::oneshot::channel();
    tokio::spawn(async move {
        let res = run_config_commit_worker(sup_w, plan, None, false, auth_check, update_published, pub_phase_w).await;
        let _ = done_tx.send(res);
    });
    match done_rx.await {
        Ok(res) => res,
        Err(_) => {
            if pub_phase.load(Ordering::Acquire) != PUB_PHASE_PRE_RENAME {
                Err(ConfigCommitError::post_publish_unknown(ArmError::Internal(
                    "configuration commit worker aborted after disk publication began; reconciliation required".into(),
                )))
            } else {
                Err(ConfigCommitError::pre_publish(ArmError::Internal(
                    "configuration commit worker aborted".into(),
                )))
            }
        }
    }
}

/// Runs the unified off-thread two-phase config commit orchestrator on an ALREADY HELD
/// [`Reservation`] (e.g. a single uninterrupted `Calibration` reservation held across hardware
/// commissioning readback/write + staging + both commit boundaries + `PublishedConfigHub` update).
///
/// When `hw_mutated` is `true`, hardware registers/flash have already been mutated:
/// - Any pre-rename, post-rename, or dir-sync failure enters `HoldState::Reconciling` and latches
///   a non-recoverable fault rather than releasing `Cleared` or spawning config-only dir-sync retry.
/// - Any pending commit marker is preserved on failure so restart quarantines until reconciled.
pub async fn run_config_commit_on_held_reservation<FAuth, FPub>(
    sup: &Arc<ArmSupervisor>,
    plan: ConfigCommitPlan,
    reservation: Reservation,
    hw_mutated: bool,
    auth_check: FAuth,
    update_published: FPub,
) -> Result<ConfigCommitOutcome, ConfigCommitError>
where
    FAuth: Fn() -> Result<(), (&'static str, ArmError)> + Send + 'static,
    FPub: FnOnce(&mut PublishedConfig, ConfigActivated) + Send + 'static,
{
    let sup_w = Arc::clone(sup);
    let pub_phase = Arc::new(AtomicU8::new(if hw_mutated {
        PUB_PHASE_RENAMING
    } else {
        PUB_PHASE_PRE_RENAME
    }));
    let pub_phase_w = Arc::clone(&pub_phase);
    let (done_tx, done_rx) = tokio::sync::oneshot::channel();
    tokio::spawn(async move {
        let res = run_config_commit_worker(
            sup_w,
            plan,
            Some(reservation),
            hw_mutated,
            auth_check,
            update_published,
            pub_phase_w,
        )
        .await;
        let _ = done_tx.send(res);
    });
    match done_rx.await {
        Ok(res) => res,
        Err(_) => {
            if hw_mutated || pub_phase.load(Ordering::Acquire) != PUB_PHASE_PRE_RENAME {
                Err(ConfigCommitError::post_publish_unknown(ArmError::Internal(
                    "configuration commit worker aborted after hardware/disk publication began; reconciliation required".into(),
                )))
            } else {
                Err(ConfigCommitError::pre_publish(ArmError::Internal(
                    "configuration commit worker aborted".into(),
                )))
            }
        }
    }
}

/// Convenience wrapper over [`run_config_commit_detailed`] returning `ArmError`.
pub async fn run_config_commit<FAuth, FPub>(
    sup: &Arc<ArmSupervisor>,
    plan: ConfigCommitPlan,
    auth_check: FAuth,
    update_published: FPub,
) -> Result<ConfigCommitOutcome, ArmError>
where
    FAuth: Fn() -> Result<(), (&'static str, ArmError)> + Send + 'static,
    FPub: FnOnce(&mut PublishedConfig, ConfigActivated) + Send + 'static,
{
    run_config_commit_detailed(sup, plan, auth_check, update_published)
        .await
        .map_err(|e| e.error)
}

/// Optional parent-directory fsync override used by deterministic executor tests.
pub(crate) type DirSyncOverride = Arc<dyn Fn(&std::path::Path) -> std::io::Result<()> + Send + Sync>;

/// Owner-transport adapter driving the ONE common commit worker ([`execute_common_commit`])
/// for every PR C config family (`run_config_commit_worker`) AND `gripper_zero_check(store_offset=true)`
/// on BOTH `RtOwner::Legacy` (async + sync) and `RtOwner::Executor` (`armd-persist`).
pub(crate) trait CommonCommitWorker: Send {
    type Ok: Send;
    type Err: Send;

    /// When `true`, blocking filesystem steps (`StagedWrite::stage`, `rename_only`,
    /// `sync_parent_dir`) run on `tokio::task::spawn_blocking`; when `false` (dedicated blocking
    /// thread `armd-persist` or synchronous unit tests), they execute directly inline.
    const RUN_BLOCKING_ON_TOKIO: bool;

    fn before_reserve(&mut self) {}
    fn should_fail_rename_once(&self) -> bool {
        false
    }
    fn fail_rename_at_index(&self) -> Option<usize> {
        None
    }
    fn should_fail_dir_sync_once(&self) -> bool {
        false
    }
    fn dir_sync_override(&self) -> Option<DirSyncOverride> {
        None
    }
    /// Step 1: Reserve domain on the single live owner strictly BEFORE any serialization or staging.
    fn reserve(&mut self) -> impl std::future::Future<Output = Result<(), Self::Err>> + Send;
    /// Step 1b: Serialize / produce `Option<PendingWrite>` (and pin replay episodes for `Sequences`)
    /// strictly AFTER `reserve()` succeeded.
    fn prepare_write_after_reserve(
        &mut self,
    ) -> impl std::future::Future<Output = Result<Option<PendingWrite>, Self::Err>> + Send;
    /// Step 1b (generalized): produce a [`ConfigWriteOp`] (single write, volatile, or multi-file batch).
    /// Defaults to wrapping [`Self::prepare_write_after_reserve`].
    fn prepare_write_op_after_reserve(
        &mut self,
    ) -> impl std::future::Future<Output = Result<ConfigWriteOp, Self::Err>> + Send {
        async { self.prepare_write_after_reserve().await.map(ConfigWriteOp::from) }
    }
    /// Optional pre-rename hook; returning `true` simulates worker disconnect (without Release).
    fn after_reserve_before_rename(&mut self) -> bool {
        false
    }
    /// Step 3: Fresh pre-rename off-thread auth + live owner authority recheck.
    fn verify_authority_before_rename(
        &mut self,
    ) -> impl std::future::Future<Output = Result<(), Self::Err>> + Send;
    /// Called immediately before the blocking rename/remove step starts (marks publication phase).
    fn on_rename_starting(&mut self) {}
    /// Called immediately after at least one file rename/remove succeeded (before `mark_persisted`).
    fn on_renamed(&mut self) {}
    /// Step 4b: Record `Persisted(DurableUnconfirmed)` on the live owner immediately after rename.
    fn mark_persisted(&mut self) -> impl std::future::Future<Output = Result<(), Self::Err>> + Send;
    /// Step 4 error (partial batch): a later rename/remove failed AFTER >=1 earlier file mutated disk.
    /// Must enter `Reconciling` and latch a non-recoverable fault (never retry half-published batch).
    fn reconcile_after_partial_rename(
        &mut self,
        _failed_path: PathBuf,
        err: String,
    ) -> impl std::future::Future<Output = Self::Err> + Send {
        self.reconcile_rename_join_error(err)
    }
    /// Step 5 error: Parent-directory fsync failed after rename -> enter `Reconciling`, NO Activate,
    /// and kick off bounded off-RT reconciliation retry for `target_path`.
    fn reconcile_after_dir_sync_failure(
        &mut self,
        target_path: PathBuf,
        warn: String,
    ) -> impl std::future::Future<Output = Self::Err> + Send;
    /// Step 5 error (multi-path): parent-directory fsync failed across one or more target paths.
    fn reconcile_after_dir_sync_failure_paths(
        &mut self,
        target_paths: Vec<PathBuf>,
        warn: String,
    ) -> impl std::future::Future<Output = Self::Err> + Send {
        let first = target_paths
            .into_iter()
            .next()
            .unwrap_or_else(|| PathBuf::from("state"));
        self.reconcile_after_dir_sync_failure(first, warn)
    }
    /// Optional post-dir-sync hook; returning `true` simulates worker disconnect (without Activate).
    fn after_rename_before_activate(&mut self) -> bool {
        false
    }
    /// Step 6: Fresh post-dir-sync authority recheck + atomic activation + `PublishedConfigHub` update.
    fn activate_and_publish(
        &mut self,
        disk_published: bool,
    ) -> impl std::future::Future<Output = Result<Self::Ok, Self::Err>> + Send;
    /// Pre-rename release (`Cleared`) after a failure in `prepare_write_after_reserve` or `verify_authority_before_rename`.
    fn release_pre_rename(&mut self) -> impl std::future::Future<Output = ()> + Send;
    /// Pre-rename filesystem error (`stage` or `rename_only` failed before publishing): release `Cleared` and build `Err`.
    fn abort_pre_rename_fs(
        &mut self,
        phase: &'static str,
        err: String,
    ) -> impl std::future::Future<Output = Self::Err> + Send;
    /// Blocking rename task panicked/joined with error after starting: enter `Reconciling` and build `Err`.
    fn reconcile_rename_join_error(
        &mut self,
        err: String,
    ) -> impl std::future::Future<Output = Self::Err> + Send;
    /// Called when an activated commit's pending-commit marker could not be removed cleanly.
    fn note_marker_cleanup_warning(&mut self, _ok: &mut Self::Ok, _warn: String) {}
    /// Called when a marker written by this worker could not be removed after pre-rename abort:
    /// must enter `Reconciling` rather than silently releasing `Cleared` while a marker remains.
    fn reconcile_after_marker_error(
        &mut self,
        err: String,
    ) -> impl std::future::Future<Output = Self::Err> + Send {
        self.reconcile_rename_join_error(err)
    }
    /// When true (hardware already mutated), any pending-commit marker is preserved on abort
    /// so restart quarantines until physical hardware and disk are reconciled.
    fn preserve_marker_on_abort(&self) -> bool {
        false
    }
    fn worker_disconnected_err(&mut self) -> Self::Err;
}

enum StagedFileOp {
    Replace(StagedWrite),
    Remove(PathBuf),
}

fn abort_staged_ops(ops: Vec<StagedFileOp>) {
    for op in ops {
        if let StagedFileOp::Replace(staged) = op {
            staged.abort();
        }
    }
}

fn unique_dir_syncs(dir_syncs: Vec<PendingDirSync>) -> Vec<PendingDirSync> {
    let mut seen: Vec<PathBuf> = Vec::with_capacity(dir_syncs.len());
    let mut out: Vec<PendingDirSync> = Vec::with_capacity(dir_syncs.len());
    for ds in dir_syncs {
        let parent = ds
            .target()
            .parent()
            .filter(|d| !d.as_os_str().is_empty())
            .unwrap_or(Path::new("."))
            .to_path_buf();
        if !seen.contains(&parent) {
            seen.push(parent);
            out.push(ds);
        }
    }
    out
}

async fn run_fs_step<T: Send + 'static>(
    use_tokio: bool,
    f: impl FnOnce() -> T + Send + 'static,
) -> Result<T, String> {
    if use_tokio {
        tokio::task::spawn_blocking(f)
            .await
            .map_err(|e| e.to_string())
    } else {
        Ok(f())
    }
}

/// THE ONE common commit worker for EVERY config family and `gripper_zero_check(store_offset=true)`
/// on BOTH `RtOwner::Legacy` and `RtOwner::Executor`.
///
/// Enforces the mandatory ordering in one single place:
/// `reserve -> off-thread serialize + stage + file fsync -> authority recheck ->
///  rename -> parent-directory fsync -> authority recheck -> activate/publish`.
///
/// - Any failure before `rename` aborts staging and releases (`Cleared`); live state is untouched.
/// - Any failure at or after `rename` (including parent-directory fsync failure) skips activation,
///   keeps the old policy active, and enters `Reconciling` with motion inhibited.
pub(crate) async fn execute_common_commit<W: CommonCommitWorker>(
    w: &mut W,
) -> Result<W::Ok, W::Err> {
    w.before_reserve();

    // 1. Reserve domain on the single live owner strictly BEFORE serialization or staging.
    w.reserve().await?;

    // 1b. Produce serialized write(s) (and pin sequence replay episodes) under the granted reservation.
    let write_op = match w.prepare_write_op_after_reserve().await {
        Ok(op) => op,
        Err(err) => {
            w.release_pre_rename().await;
            return Err(err);
        }
    };

    let (file_ops, pending_marker, existing_marker): (
        Vec<FileWriteOp>,
        Option<(PathBuf, String)>,
        Option<PathBuf>,
    ) = match write_op {
        ConfigWriteOp::Volatile => (Vec::new(), None, None),
        ConfigWriteOp::StageAndReplace(pw) => (vec![FileWriteOp::Replace(pw)], None, None),
        ConfigWriteOp::Batch {
            ops,
            pending_marker,
            existing_marker,
        } => (ops, pending_marker, existing_marker),
    };

    // 2. Off-thread stage + file fsync (`StagedWrite::stage`) strictly AFTER reserve.
    let mut staged_ops: Vec<StagedFileOp> = Vec::with_capacity(file_ops.len());
    for op in file_ops {
        match op {
            FileWriteOp::Replace(pw) => {
                let stage_res = run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
                    StagedWrite::stage(pw.path, pw.text)
                })
                .await
                .map_err(|e| format!("stage task failed: {e}"))
                .and_then(|r| r);
                match stage_res {
                    Ok(staged) => staged_ops.push(StagedFileOp::Replace(staged)),
                    Err(e) => {
                        abort_staged_ops(staged_ops);
                        tracing::warn!("State file not staged: {e}");
                        return Err(w.abort_pre_rename_fs("stage", e).await);
                    }
                }
            }
            FileWriteOp::Remove(path) => staged_ops.push(StagedFileOp::Remove(path)),
        }
    }

    // 2b. Write & durably fsync any worker-owned pending-commit marker BEFORE boundary-1
    //     authority verification so no blocking marker I/O runs between recheck and rename.
    let mut worker_marker: Option<PathBuf> = None;
    if !staged_ops.is_empty() {
        if let Some((marker_path, marker_text)) = pending_marker {
            let mp = marker_path.clone();
            let marker_res = run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
                let staged = StagedWrite::stage(mp.clone(), marker_text)
                    .map_err(|e| (false, e))?;
                let ds = staged.rename_only().map_err(|e| (false, e))?;
                match ds.sync_parent_dir() {
                    PublishOutcome::Published => Ok(()),
                    PublishOutcome::PublishedDurabilityUnconfirmed(w) => Err((
                        true,
                        format!("marker {} renamed but dir fsync failed: {w}", mp.display()),
                    )),
                }
            })
            .await
            .map_err(|e| (true, format!("marker task failed: {e}")))
            .and_then(|r| r);
            match marker_res {
                Ok(()) => worker_marker = Some(marker_path),
                Err((false, e)) => {
                    abort_staged_ops(staged_ops);
                    tracing::warn!("Pending commit marker not written: {e}");
                    return Err(w.abort_pre_rename_fs("stage", e).await);
                }
                Err((true, e)) => {
                    abort_staged_ops(staged_ops);
                    let mp_clean = marker_path.clone();
                    let rm_res = run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
                        remove_pending_commit_marker(&mp_clean)
                    })
                    .await
                    .map_err(|re| re.to_string())
                    .and_then(|r| r);
                    if let Err(rm_err) = rm_res {
                        tracing::error!(
                            "Pending commit marker left after failed dir fsync ({e}); cleanup failed ({rm_err})"
                        );
                        return Err(w.reconcile_after_marker_error(format!("{e}; cleanup: {rm_err}")).await);
                    }
                    return Err(w.abort_pre_rename_fs("stage", e).await);
                }
            }
        }
    }

    if w.after_reserve_before_rename() {
        abort_staged_ops(staged_ops);
        return Err(w.worker_disconnected_err());
    }

    // 3. Fresh pre-rename off-thread auth + live owner authority recheck (immediately before
    //    blocking target renames; no blocking marker I/O runs after this check).
    if let Err(err) = w.verify_authority_before_rename().await {
        abort_staged_ops(staged_ops);
        if !w.preserve_marker_on_abort() {
            if let Some(mp) = worker_marker.take() {
                let rm_res = run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
                    remove_pending_commit_marker(&mp)
                })
                .await
                .map_err(|re| re.to_string())
                .and_then(|r| r);
                if let Err(rm_err) = rm_res {
                    tracing::error!(
                        "Pre-rename verification failed and pending marker cleanup failed ({rm_err}); entering Reconciling"
                    );
                    return Err(w.reconcile_after_marker_error(rm_err).await);
                }
            }
        }
        w.release_pre_rename().await;
        return Err(err);
    }

    // 4. Rename/remove off-thread, mark Persisted(DurableUnconfirmed), then parent-directory fsync
    //    strictly BEFORE activation.
    let mut disk_published = false;
    let mut cleanup_marker_on_activate: Option<PathBuf> =
        worker_marker.clone().or(existing_marker);

    if !staged_ops.is_empty() {
        let sim_rename_fail = w.should_fail_rename_once();
        let fail_idx = w.fail_rename_at_index();
        w.on_rename_starting();

        let rename_outcome = run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
            let mut dir_syncs: Vec<PendingDirSync> = Vec::with_capacity(staged_ops.len());
            let mut iter = staged_ops.into_iter().enumerate();
            while let Some((idx, op)) = iter.next() {
                if (sim_rename_fail && idx == 0) || fail_idx == Some(idx) {
                    let failed_path = match op {
                        StagedFileOp::Replace(s) => {
                            let p = s.target_path().to_path_buf();
                            s.abort();
                            p
                        }
                        StagedFileOp::Remove(p) => p,
                    };
                    for (_, rem) in iter {
                        if let StagedFileOp::Replace(s) = rem {
                            s.abort();
                        }
                    }
                    return Err((
                        !dir_syncs.is_empty(),
                        failed_path,
                        format!("simulated rename failure at index {idx}"),
                    ));
                }
                match op {
                    StagedFileOp::Replace(staged) => {
                        let target = staged.target_path().to_path_buf();
                        match staged.rename_only() {
                            Ok(ds) => dir_syncs.push(ds),
                            Err(e) => {
                                for (_, rem) in iter {
                                    if let StagedFileOp::Replace(s) = rem {
                                        s.abort();
                                    }
                                }
                                return Err((!dir_syncs.is_empty(), target, e));
                            }
                        }
                    }
                    StagedFileOp::Remove(path) => match std::fs::remove_file(&path) {
                        Ok(()) => dir_syncs.push(PendingDirSync::for_path(&path)),
                        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                        Err(e) => {
                            for (_, rem) in iter {
                                if let StagedFileOp::Replace(s) = rem {
                                    s.abort();
                                }
                            }
                            return Err((!dir_syncs.is_empty(), path, e.to_string()));
                        }
                    },
                }
            }
            Ok(dir_syncs)
        })
        .await;

        let dir_syncs = match rename_outcome {
            Ok(Ok(ds)) => ds,
            Ok(Err((false, _failed_path, e))) => {
                if !w.preserve_marker_on_abort() {
                    if let Some(mp) = worker_marker.take() {
                        let rm_res = run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
                            remove_pending_commit_marker(&mp)
                        })
                        .await
                        .map_err(|re| re.to_string())
                        .and_then(|r| r);
                        if let Err(rm_err) = rm_res {
                            tracing::error!(
                                "Pre-rename publish failed ({e}) and marker cleanup failed ({rm_err}); entering Reconciling"
                            );
                            return Err(w.reconcile_after_marker_error(format!("{e}; cleanup: {rm_err}")).await);
                        }
                    }
                }
                tracing::warn!("State file not published: {e}");
                return Err(w.abort_pre_rename_fs("rename", e).await);
            }
            Ok(Err((true, failed_path, e))) => {
                w.on_renamed();
                tracing::error!(
                    "Partial batch rename failure at {} ({e}); entering Reconciling and latching fault",
                    failed_path.display()
                );
                return Err(w.reconcile_after_partial_rename(failed_path, e).await);
            }
            Err(e) => {
                w.on_renamed();
                return Err(w.reconcile_rename_join_error(e).await);
            }
        };

        if !dir_syncs.is_empty() {
            w.on_renamed();
            disk_published = true;

            let target_paths: Vec<PathBuf> =
                dir_syncs.iter().map(|ds| ds.target().to_path_buf()).collect();
            let unique_syncs = unique_dir_syncs(dir_syncs);

            // 4b. Mark Persisted(DurableUnconfirmed) immediately after rename.
            w.mark_persisted().await?;

            // 5. Parent-directory fsync strictly AFTER rename and strictly BEFORE activation.
            //    A failure here MUST NOT activate the new policy; it enters Reconciling and keeps
            //    motion inhibited until bounded reconciliation succeeds (or latches a fault).
            let dir_sync_res: Result<(), String> = if w.should_fail_dir_sync_once() {
                Err("simulated parent dir fsync failure".into())
            } else {
                let override_fn = w.dir_sync_override();
                run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
                    for ds in unique_syncs {
                        let outcome = match override_fn.as_ref() {
                            Some(f) => ds.sync_with(|dir| f(dir)),
                            None => ds.sync_parent_dir(),
                        };
                        if let PublishOutcome::PublishedDurabilityUnconfirmed(warn) = outcome {
                            return Err(warn);
                        }
                    }
                    Ok(())
                })
                .await
                .map_err(|e| e.to_string())
                .and_then(|r| r)
            };

            if let Err(warn) = dir_sync_res {
                tracing::error!(
                    "Parent directory fsync failed after rename for {:?} ({warn}); keeping old policy active and entering Reconciling",
                    target_paths
                );
                return Err(w.reconcile_after_dir_sync_failure_paths(target_paths, warn).await);
            }

            if w.after_rename_before_activate() {
                return Err(w.worker_disconnected_err());
            }
        }
    }

    // 6. Fresh post-dir-sync authority recheck + atomic activation + PublishedConfigHub update.
    let mut res = w.activate_and_publish(disk_published).await;
    if let Ok(ref mut ok) = res {
        if let Some(mp) = cleanup_marker_on_activate.take() {
            let rm_res = run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
                remove_pending_commit_marker(&mp)
            })
            .await
            .map_err(|re| re.to_string())
            .and_then(|r| r);
            if let Err(rm_err) = rm_res {
                w.note_marker_cleanup_warning(ok, rm_err);
            }
        }
    } else if !disk_published && !w.preserve_marker_on_abort() {
        if let Some(mp) = worker_marker.take() {
            let rm_res = run_fs_step(W::RUN_BLOCKING_ON_TOKIO, move || {
                remove_pending_commit_marker(&mp)
            })
            .await
            .map_err(|re| re.to_string())
            .and_then(|r| r);
            if let Err(rm_err) = rm_res {
                return Err(w.reconcile_after_marker_error(rm_err).await);
            }
        }
    }
    res
}

/// Synchronously drives [`execute_common_commit`] to completion for dedicated blocking workers
/// (`armd-persist` OS thread on Executor and non-deferred `SupervisorInner` legacy tests).
pub(crate) fn run_common_commit_sync<W: CommonCommitWorker>(w: &mut W) -> Result<W::Ok, W::Err> {
    use std::future::Future;
    use std::task::{Context, Poll, Waker};
    let mut cx = Context::from_waker(Waker::noop());
    let mut fut = std::pin::pin!(execute_common_commit(w));
    match fut.as_mut().poll(&mut cx) {
        Poll::Ready(res) => res,
        Poll::Pending => unreachable!("sync CommonCommitWorker backend returned Poll::Pending"),
    }
}
