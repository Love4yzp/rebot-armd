use super::*;
use crate::model::MOTOR_SETTINGS_RESTORE_WATERMARK_KEY;

/// Bind retirement to the evidence's admission epoch. A partial failure can itself advance
/// the epoch by latching a fault before retirement.
async fn retire_restore(
    guard: crate::calibration::ExecutorTxnGuard,
    snap: &CommissioningSnapshot,
    admitted_epoch: u64,
) -> Option<crate::model::MotorSettingsRestoreWatermark> {
    let mut watermark = guard.release().await?;
    if watermark.driver_generation != snap.driver_generation {
        return None;
    }
    watermark.epoch_id = admitted_epoch;
    Some(watermark)
}

/// Executor-mode WS `/api/v1/calibration/mit_timeout` worker (both `dry_run` readback and RAM write).
#[cfg(not(target_arch = "wasm32"))]
pub(crate) async fn run_mit_timeout_executor_with_guard(
    sup: &std::sync::Arc<crate::supervisor::ArmSupervisor>,
    deps: &crate::calibration::CalibrationDeps,
    cmd: TimeoutCommand,
    auth: crate::calibration::ExecutorCalibAuth,
    existing_guard: Option<crate::calibration::ExecutorTxnGuard>,
) -> Result<Value, CalibError> {
    use crate::rt_core::config_iface::ConfigDomain;
    use crate::rt_core::requests::config::{
        build_config_proposal_with_deadline, pending_commit_marker_path,
        remove_pending_commit_marker, write_pending_commit_marker, ConfigAuthContext, ConfigReply,
        ConfigRequest, ReleaseConfig, ReservationGuard, ReserveConfig, ReservePrecheck,
    };

    let mut joints_arr = [0usize; crate::rt_core::mailbox::MAX_DOF];
    if cmd.joints.len() > crate::rt_core::mailbox::MAX_DOF {
        if let Some(g) = existing_guard {
            g.release().await;
        }
        return Err(invalid("too many joints"));
    }
    for (i, &j) in cmd.joints.iter().enumerate() {
        joints_arr[i] = j;
    }

    if cmd.dry_run {
        if let Some(g) = existing_guard {
            g.release().await;
        }
        let start_req = CommissioningStartRequest {
            kind: CommissioningOpKind::ReadIdentity,
            joints: joints_arr,
            joint_len: cmd.joints.len(),
            timeout_counts: cmd.timeout_counts,
            references: [0.0; crate::rt_core::mailbox::MAX_DOF],
            authority: CommissioningAuthority {
                conn_id: auth.admission.connection_id,
                lease_holder: auth.lease_holder,
                operator_grant: auth.operator_grant,
                expected_epoch: auth.admission.estop_epoch,
                expected_stop_gen: auth.admission.stop_gen,
                grant_id: None,
                txn_id: 0,
            },
            txn_deadline: std::time::Instant::now() + COMMISSIONING_TXN_TIMEOUT,
            prior_disk_mutated: false,
        };
        let snap = run_rt_commissioning_op(sup, start_req, auth.auth_check.as_ref())
            .await
            .map_err(CommissioningRunError::into_calib_error)?;
        if snap.state != CommissioningOpState::Done {
            let status = if snap.error_status != 0 {
                snap.error_status
            } else {
                502
            };
            let code = if snap.error_code.is_empty() {
                "MIT_TIMEOUT_READ"
            } else {
                snap.error_code
            };
            let msg = if snap.error_msg.is_empty() {
                "register readback failed".to_string()
            } else {
                snap.error_msg.as_str().to_string()
            };
            return Err(CalibError::new(status, code, msg));
        }
        let mut rb = Vec::with_capacity(snap.joint_len);
        for i in 0..snap.joint_len {
            let Some(id) = snap.outcomes[i].before else {
                return Err(CalibError::new(
                    502,
                    "MIT_TIMEOUT_READ",
                    "incomplete motor identity readback",
                ));
            };
            rb.push(id.into_motor_identity());
        }
        return Ok(json!({
            "dry_run": true,
            "readback": rb,
            "timeout_unit": timeout_unit_json(),
        }));
    }

    // Non-dry-run RAM TIMEOUT commissioning: hold single Calibration reservation + durable marker
    // before any REG_WRITE(RID_TIMEOUT) frame leaves the host.
    let mut txn_guard = existing_guard.ok_or_else(|| {
        CalibError::new(500, "INTERNAL", "missing calibration transaction guard")
    })?;
    let txn_id = txn_guard.txn_id();
    let cfg_auth = ConfigAuthContext {
        admission: auth.admission,
        lease_holder: auth.lease_holder,
    };
    let pub_cfg = match sup.published_config().await {
        Ok(c) => c,
        Err(e) => {
            txn_guard.release().await;
            return Err(CalibError::from(e));
        }
    };
    let lease_gen = auth.lease_holder.map_or(0, |(_, g)| g);
    let proposal = build_config_proposal_with_deadline(
        sup,
        ConfigDomain::Calibration,
        pub_cfg.calibration_revision,
        auth.admission,
        lease_gen,
        pub_cfg.workspace_revision,
        std::time::Instant::now() + COMMISSIONING_TXN_TIMEOUT,
    );
    let reservation = match sup
        .dispatch_config_request_owned_reliable(ConfigRequest::Reserve(ReserveConfig {
            proposal,
            auth: cfg_auth,
            precheck: ReservePrecheck::MitCommissioning {
                allow_during_calibration_busy: true,
                expected_txn_id: Some(txn_id),
                operator_grant: auth.operator_grant,
                require_driver: true,
            },
            expected_workspace_revision: None,
            expected_poses_revision: None,
        }))
        .await
    {
        Ok(ConfigReply::Reserved(Ok(r))) => r,
        Ok(ConfigReply::Reserved(Err(e))) => {
            txn_guard.release().await;
            return Err(crate::calibration::calib_error_from_config(e));
        }
        Err(e) => {
            txn_guard.release().await;
            return Err(crate::calibration::calib_error_from_config(e));
        }
        _ => {
            txn_guard.release().await;
            return Err(CalibError::new(
                500,
                "INTERNAL",
                "unexpected calibration reserve reply",
            ));
        }
    };
    let grant_id = reservation.grant();
    let mut res_guard = ReservationGuard::new(std::sync::Arc::clone(sup), reservation);

    // Write durable pending marker BEFORE any irreversible RAM TIMEOUT write.
    let marker_path = pending_commit_marker_path(&deps.path);
    let marker_text = json!({
        "reason": "mit_timeout_commissioning",
        "joints": cmd.joints.iter().map(|j| j + 1).collect::<Vec<_>>(),
        "timeout_counts": cmd.timeout_counts,
    })
    .to_string();
    let mp_write = marker_path.clone();
    if let Err(e) = tokio::task::spawn_blocking(move || write_pending_commit_marker(&mp_write, &marker_text))
        .await
        .map_err(|e| e.to_string())
        .and_then(|r| r)
    {
        if let Some(r) = res_guard.take() {
            let _ = sup
                .dispatch_config_request_owned_reliable(ConfigRequest::Release(ReleaseConfig {
                    reservation: r,
                }))
                .await;
        }
        txn_guard.release().await;
        return Err(CalibError::new(
            500,
            "PERSIST_FAILED",
            format!("pending commissioning marker could not be written: {e}; nothing was changed"),
        ));
    }

    // B2: Bind durable pending-marker proof to the active Reserved hold on the RT owner
    // BEFORE dispatching `StartCommissioning(WriteTimeout)`.
    let bind_res = sup
        .dispatch_config_request_reliable(|| ConfigRequest::BindCommissioningMarker { grant_id })
        .await;
    if !matches!(bind_res, Ok(ConfigReply::CommissioningMarkerBound(Ok(())))) {
        let mp_rm = marker_path.clone();
        let rm_ok = tokio::task::spawn_blocking(move || remove_pending_commit_marker(&mp_rm))
            .await
            .map_err(|e| e.to_string())
            .and_then(|r| r)
            .is_ok();
        if rm_ok {
            if let Some(r) = res_guard.take() {
                let _ = sup
                    .dispatch_config_request_owned_reliable(ConfigRequest::Release(ReleaseConfig {
                        reservation: r,
                    }))
                    .await;
            }
        } else {
            res_guard.mark_hw_mutated();
            txn_guard.mark_remote_mutated();
        }
        txn_guard.release().await;
        return Err(CalibError::new(
            409,
            "CONFIG_BUSY",
            "commissioning reservation lost before binding durable pending marker; nothing was changed",
        ));
    }

    let start_req = CommissioningStartRequest {
        kind: CommissioningOpKind::WriteTimeout,
        joints: joints_arr,
        joint_len: cmd.joints.len(),
        timeout_counts: cmd.timeout_counts,
        references: [0.0; crate::rt_core::mailbox::MAX_DOF],
        authority: CommissioningAuthority {
            conn_id: auth.admission.connection_id,
            lease_holder: auth.lease_holder,
            operator_grant: auth.operator_grant,
            expected_epoch: auth.admission.estop_epoch,
            expected_stop_gen: auth.admission.stop_gen,
            grant_id: Some(grant_id),
            txn_id,
        },
        txn_deadline: std::time::Instant::now() + COMMISSIONING_TXN_TIMEOUT,
        prior_disk_mutated: false,
    };

    let snap_res = run_rt_commissioning_op(sup, start_req, auth.auth_check.as_ref()).await;
    let snap = match snap_res {
        Ok(s) => s,
        Err(CommissioningRunError::DefinitivePreTxRefusal(mut err)) => {
            // RT owner definitively refused StartCommissioning before any TX could occur:
            // safe to unlink marker & release reservation.
            let mp_rm = marker_path.clone();
            let rm_ok = tokio::task::spawn_blocking(move || remove_pending_commit_marker(&mp_rm))
                .await
                .map_err(|e| e.to_string())
                .and_then(|r| r)
                .is_ok();
            if rm_ok {
                if let Some(r) = res_guard.take() {
                    let _ = sup
                        .dispatch_config_request_owned_reliable(ConfigRequest::Release(
                            ReleaseConfig { reservation: r },
                        ))
                        .await;
                }
            } else {
                res_guard.mark_hw_mutated();
                txn_guard.mark_remote_mutated();
            }
            if let Some(watermark) = txn_guard.release().await.filter(|wm| wm.epoch_id == auth.admission.estop_epoch) {
                err.extra.insert(MOTOR_SETTINGS_RESTORE_WATERMARK_KEY.into(), json!(watermark));
            }
            return Err(err);
        }
        Err(CommissioningRunError::UnknownPostStartOutcome(err)) => {
            // B3: Outcome after start submission is unknown — NEVER unlink `.calibration_commit.pending`;
            // force Reconciling fail-closed so the restart fence survives process exit.
            res_guard.mark_hw_mutated();
            txn_guard.mark_remote_mutated();
            let _ = sup
                .dispatch_config_request_reliable(|| {
                    ConfigRequest::ForceReconcile(ConfigDomain::Calibration)
                })
                .await;
            txn_guard.release().await;
            return Err(err);
        }
    };

    let mut applied_joints = Vec::new();
    let mut comm_rows = Vec::new();
    let mut uncertain_joints = Vec::new();
    let mut not_attempted_joints = Vec::new();
    for i in 0..snap.joint_len {
        let o = &snap.outcomes[i];
        let j1 = o.joint + 1;
        match o.disposition {
            JointCommissioningDisposition::Applied => {
                applied_joints.push(j1);
                if let (Some(before), Some(readback)) = (o.before, o.readback) {
                    comm_rows.push(TimeoutCommissioning {
                        before: before.into_motor_identity(),
                        written_raw: o.written_raw,
                        ack_raw: o.ack_raw,
                        readback: readback.into_motor_identity(),
                        unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
                        unit_verified: false,
                    });
                }
            }
            JointCommissioningDisposition::Uncertain => uncertain_joints.push(j1),
            JointCommissioningDisposition::Unattempted => not_attempted_joints.push(j1),
        }
    }

    let all_applied = snap.state == CommissioningOpState::Done
        && uncertain_joints.is_empty()
        && not_attempted_joints.is_empty()
        && comm_rows.len() == snap.joint_len;

    if all_applied {
        let mp_rm = marker_path.clone();
        if let Err(rm_err) = tokio::task::spawn_blocking(move || remove_pending_commit_marker(&mp_rm))
            .await
            .map_err(|e| e.to_string())
            .and_then(|r| r)
        {
            res_guard.mark_hw_mutated();
            txn_guard.mark_remote_mutated();
            let _ = sup
                .dispatch_config_request_reliable(|| {
                    ConfigRequest::ForceReconcile(ConfigDomain::Calibration)
                })
                .await;
            txn_guard.release().await;
            return Err(CalibError::new(
                500,
                "PERSIST_FAILED",
                format!("TIMEOUT commissioned but marker cleanup failed ({rm_err}); reconciling required"),
            ));
        }
        if let Some(r) = res_guard.take() {
            let _ = sup
                .dispatch_config_request_owned_reliable(ConfigRequest::Release(ReleaseConfig {
                    reservation: r,
                }))
                .await;
        }
        let watermark = retire_restore(txn_guard, &snap, auth.admission.estop_epoch).await;
        tracing::warn!(
            "MIT TIMEOUT commissioned (RAM, executor) for joints {:?}: {} counts",
            applied_joints,
            cmd.timeout_counts
        );
        let mut reply = json!({
            "dry_run": false,
            "timeout_counts": cmd.timeout_counts,
            "commissioning": comm_rows,
            "timeout_unit": timeout_unit_json(),
        });
        if let Some(watermark) = watermark {
            reply[MOTOR_SETTINGS_RESTORE_WATERMARK_KEY] = json!(watermark);
        }
        return Ok(reply);
    }

    // Failure, partial batch, cancellation, or uncertain TX.
    if snap.hw_mutated {
        // B3: Hardware RAM TIMEOUT may have mutated on >=1 joint. Keep pending marker AND
        // HoldState::Reconciling so motion & rearm stay fenced until reconciled.
        res_guard.mark_hw_mutated();
        txn_guard.mark_remote_mutated();
        let _ = sup
            .dispatch_config_request_reliable(|| {
                ConfigRequest::ForceReconcile(ConfigDomain::Calibration)
            })
            .await;
        if !uncertain_joints.is_empty() || (!applied_joints.is_empty() && !not_attempted_joints.is_empty()) {
            let fault_msg = format!(
                "MIT TIMEOUT commissioning incomplete: applied {applied_joints:?}, uncertain {uncertain_joints:?}, not attempted {not_attempted_joints:?}; power-cycle or re-commission"
            );
            let bounded = crate::safety::BoundedText::<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>::new(&fault_msg);
            let _ = sup
                .dispatch_config_request_reliable(|| ConfigRequest::LatchConfigReconcileFault {
                    domain: ConfigDomain::Calibration,
                    message: bounded,
                })
                .await;
        }
        drop(res_guard);
    } else {
        // Zero irreversible TX left host: clean up pending marker and release hold cleanly.
        let mp_rm = marker_path.clone();
        let rm_ok = tokio::task::spawn_blocking(move || remove_pending_commit_marker(&mp_rm))
            .await
            .map_err(|e| e.to_string())
            .and_then(|r| r)
            .is_ok();
        if rm_ok {
            if let Some(r) = res_guard.take() {
                let _ = sup
                    .dispatch_config_request_owned_reliable(ConfigRequest::Release(ReleaseConfig {
                        reservation: r,
                    }))
                    .await;
            }
        } else {
            res_guard.mark_hw_mutated();
            txn_guard.mark_remote_mutated();
            drop(res_guard);
        }
    }
    let watermark = retire_restore(txn_guard, &snap, auth.admission.estop_epoch).await;

    let base_err = if snap.error_msg.is_empty() {
        "MIT TIMEOUT commissioning failed".to_string()
    } else {
        snap.error_msg.as_str().to_string()
    };
    let status = if snap.error_status != 0 {
        snap.error_status
    } else {
        502
    };
    let code = if snap.error_code.is_empty() {
        "MIT_TIMEOUT_FAILED"
    } else {
        snap.error_code
    };
    let message = if code == "MIT_TIMEOUT_FAILED" || snap.hw_mutated {
        format!(
            "{base_err}; applied {applied_joints:?}, uncertain {uncertain_joints:?} (write sent, not confirmed), not attempted {not_attempted_joints:?}"
        )
    } else {
        base_err
    };
    let mut err = CalibError::new(status, code, message);
    if let Some(watermark) = watermark {
        err.extra.insert(MOTOR_SETTINGS_RESTORE_WATERMARK_KEY.into(), json!(watermark));
    }
    if code == "MIT_TIMEOUT_FAILED" || snap.hw_mutated {
        err.extra.insert("applied".into(), json!(applied_joints));
        err.extra.insert("commissioning".into(), json!(comm_rows));
        err.extra.insert("uncertain".into(), json!(uncertain_joints));
        err.extra
            .insert("not_attempted".into(), json!(not_attempted_joints));
    }
    Err(err)
}
