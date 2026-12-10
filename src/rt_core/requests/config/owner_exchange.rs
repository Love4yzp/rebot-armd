// ============================================================================
// Owner-side handlers (zero-alloc / zero-free on armd-control)
// ============================================================================

/// Executes one [`ConfigExchange`] in-place on the single owner (`SupervisorInner`).
/// Called identically by `armd-control` (`MaintenanceOp::Config`) and Legacy (`SupervisorLock`).
pub fn handle_config_exchange(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    ex: &mut ConfigExchange,
) {
    let Some(req) = ex.req.take() else {
        return;
    };
    let reply = match req {
        ConfigRequest::Reserve(r) => ConfigReply::Reserved(install_reserve_config(core, ctx, r, &mut ex.retired)),
        ConfigRequest::VerifyAuthority {
            domain,
            grant,
            proposal,
            auth,
            expected_workspace_revision,
            expected_poses_revision,
            domain_checks,
        } => ConfigReply::AuthorityVerified(install_verify_authority(
            core,
            ctx,
            domain,
            grant,
            &proposal,
            &auth,
            expected_workspace_revision,
            expected_poses_revision,
            domain_checks,
        )),
        ConfigRequest::Persisted(p) => ConfigReply::Persisted(install_persisted_config(core, p)),
        ConfigRequest::Activate(a) => ConfigReply::Activated(install_activate_config(core, ctx, a, &mut ex.retired)),
        ConfigRequest::FinishReconcile(f) => {
            ConfigReply::Activated(install_finish_reconcile(core, ctx, f, &mut ex.retired))
        }
        ConfigRequest::LatchConfigReconcileFault { domain, message } => {
            install_latch_config_reconcile_fault(core, domain, message);
            ConfigReply::ReconcileFaultLatched
        }
        ConfigRequest::Release(r) => {
            let domain = r.reservation.domain();
            let released = crate::supervisor::SupervisorInner::release(core, r.reservation);
            if domain == ConfigDomain::Sequences && released == Released::Cleared {
                ex.retired.reserved_sequence_pins = core.sequences.reserved_pins.take();
            }
            ConfigReply::Released(released)
        }
        ConfigRequest::ForceReconcile(domain) => {
            let active_rev = crate::supervisor::SupervisorInner::revision(core, domain);
            core.core.config_mut().force_reconcile(domain, active_rev);
            ConfigReply::ReconcilingForced
        }
        ConfigRequest::SampleTableCapture => ConfigReply::TableCaptureSampled(install_sample_table_capture(core)),
        ConfigRequest::GravityComp(op) => {
            ConfigReply::GravityCompDone(install_gravity_comp(core, ctx, op, &mut ex.retired))
        }
        ConfigRequest::StartGravityCompEnter {
            admission,
            lease_holder,
            policy,
            scale,
            damping_kd,
            operator,
            deadline,
            client,
            reservation,
        } => ConfigReply::GravityCompEnterStarted(install_start_gravity_comp_enter(
            core,
            ctx,
            admission,
            lease_holder,
            policy,
            scale,
            damping_kd,
            operator,
            deadline,
            client,
            reservation,
            &mut ex.retired,
        )),
        ConfigRequest::RequestMitHandBack {
            reason,
            admission,
            lease_holder,
            operator,
            deadline,
            client,
            reservation,
        } => ConfigReply::MitHandBackStarted(core.request_mit_hand_back_rt(
            reason,
            admission,
            lease_holder,
            operator,
            deadline,
            client,
            reservation,
            &mut ex.retired.session_terminal_handoff,
            ctx.now,
        )),
        ConfigRequest::RecordMitGateProof(proof) => {
            ConfigReply::MitGateProofRecorded(core.record_mit_gate_proof_rt(proof, ctx.now))
        }
        ConfigRequest::InspectHold(domain) => ConfigReply::HoldInspected {
            config_inhibited: core.core.motion_inhibited_by_config(),
            state: core.core.config_held(domain).map(|h| h.state),
        },
        ConfigRequest::CheckEpisodeDeleteAllowed(episode_id) => {
            ConfigReply::EpisodeDeleteAllowed(!core.is_episode_in_use(episode_id.as_str()))
        }
        ConfigRequest::InstallSequenceRunPins(pins) => {
            if core.running_action_id() == Some(pins.action_id) {
                ex.retired.run_sequence_pins = core.sequences.pins.replace(pins);
            } else {
                ex.retired.run_sequence_pins = Some(pins);
            }
            ConfigReply::SequenceRunPinsUpdated
        }
        ConfigRequest::ClearSequenceRunPins { action_id } => {
            if core.sequences.pins.as_ref().is_some_and(|p| p.action_id == action_id) {
                ex.retired.run_sequence_pins = core.sequences.pins.take();
            }
            ConfigReply::SequenceRunPinsUpdated
        }
        ConfigRequest::BeginCalibrationTxn {
            txn_id,
            auth,
            operator_grant,
            expected_epoch,
            expected_stop_gen,
            kind,
        } => ConfigReply::CalibrationTxnBegan(install_begin_calibration_txn(
            core,
            ctx,
            txn_id,
            &auth,
            operator_grant,
            expected_epoch,
            expected_stop_gen,
            kind,
        )),
        ConfigRequest::EndCalibrationTxn {
            txn_id,
            force_reconcile,
        } => ConfigReply::CalibrationTxnEnded(install_end_calibration_txn(
            core, ctx.now, txn_id, force_reconcile,
        )),
        ConfigRequest::SampleCalibrationState {
            auth,
            operator_grant,
            expected_epoch,
            expected_stop_gen,
            expected_txn_id,
            require_zero_state_checks,
            check_authority,
        } => ConfigReply::CalibrationStateSampled(install_sample_calibration_state(
            core,
            ctx,
            &auth,
            operator_grant,
            expected_epoch,
            expected_stop_gen,
            expected_txn_id,
            require_zero_state_checks,
            check_authority,
        )),
        ConfigRequest::StartCommissioning(req) => {
            ConfigReply::CommissioningStarted(core.start_commissioning_rt(req, ctx.now))
        }
        ConfigRequest::BindCommissioningMarker { grant_id } => ConfigReply::CommissioningMarkerBound(
            core.core.config_mut().bind_commissioning_marker(grant_id),
        ),
        ConfigRequest::PollCommissioning { op_id } => {
            ConfigReply::CommissioningPolled(core.poll_commissioning_rt(op_id))
        }
        ConfigRequest::CancelCommissioning { op_id, reason } => {
            ConfigReply::CommissioningCancelled(core.cancel_commissioning_rt(op_id, reason))
        }
        ConfigRequest::ClearCommissioning {
            op_id,
            clean_complete,
            force_reconcile,
        } => ConfigReply::CommissioningCleared(core.clear_commissioning_rt(
            op_id,
            clean_complete,
            force_reconcile,
        )),
        ConfigRequest::StartModeSwitch(req, terminal) => {
            ConfigReply::ModeSwitchStarted(core.start_mode_switch_rt(
                req,
                terminal,
                &mut ex.retired,
                ctx.now,
            ))
        }
        ConfigRequest::CancelModeSwitch { session_id, reason } => {
            ConfigReply::ModeSwitchCancelled(core.cancel_mode_switch_rt(session_id, reason))
        }
        ConfigRequest::ClearModeSwitch { session_id } => {
            ConfigReply::ModeSwitchCleared(core.clear_mode_switch_rt(session_id))
        }
        ConfigRequest::SetOperatorAuthEnforced(enforced) => {
            core.operator_auth_enforced = enforced;
            ConfigReply::OperatorAuthEnforced(enforced)
        }
        ConfigRequest::MotorIdentityScan => {
            ConfigReply::MotorIdentityScanned(core.scan_motor_identities(ctx.now))
        }
        ConfigRequest::CommitIntermediateCalibration {
            mut reservation,
            auth,
            calibration,
            #[cfg(feature = "policy-runtime")]
            calibration_digest,
            expected_txn_id,
            operator_grant,
        } => {
            let mut cal_slot = calibration;
            #[cfg(feature = "policy-runtime")]
            let mut digest_slot = Some(calibration_digest);
            let res = (|| {
                let domain = reservation.domain();
                if domain != ConfigDomain::Calibration
                    || core
                        .core
                        .config_held(domain)
                        .is_none_or(|h| h.grant != Some(reservation.grant()))
                {
                    return Err(ConfigError::Reconciling("NOT_HELD"));
                }
                if core.calibration_txn_id != Some(expected_txn_id) {
                    return Err(ConfigError::Reconciling("CONFIG_BUSY"));
                }
                if core
                    .check_operator_requirement(
                        crate::auth::OperatorRequirement::Required(operator_grant),
                        ctx.now,
                    )
                    .is_err()
                {
                    return Err(ConfigError::Reconciling("OPERATOR_REQUIRED"));
                }
                let recheck_proposal = ConfigProposal {
                    domain,
                    expected_revision: reservation.from(),
                    candidate: reservation.candidate(),
                    stamp: *reservation.stamp(),
                };
                if check_config_authority(core, ctx, &recheck_proposal, &auth, false).is_err() {
                    return Err(ConfigError::Reconciling("AUTHORITY_REVOKED"));
                }
                let current_rev = crate::supervisor::SupervisorInner::revision(core, domain);
                if current_rev != reservation.from() {
                    return Err(ConfigError::Reconciling("REVISION_MISMATCH"));
                }
                let next_rev = core.calibration_revision + 1;
                if let Err(code) = core.core.config_mut().advance_from(&mut reservation, next_rev) {
                    return Err(ConfigError::Reconciling(code));
                }
                ex.retired.calibration_file =
                    std::mem::replace(&mut core.calibration, cal_slot.take());
                #[cfg(feature = "policy-runtime")]
                if let Some(d) = digest_slot.take() {
                    ex.retired.string_a = Some(std::mem::replace(&mut core.calibration_digest, d));
                }
                core.calibration_revision = next_rev;
                core.recompute_active_kin_hash();
                if !core.rt_executor_owned {
                    core.refresh_schema_cache();
                }
                Ok((reservation, next_rev))
            })();
            if res.is_err() {
                ex.retired.calibration_file = cal_slot;
                #[cfg(feature = "policy-runtime")]
                {
                    ex.retired.string_a = digest_slot;
                }
                let active_rev = crate::supervisor::SupervisorInner::revision(core, ConfigDomain::Calibration);
                core.core
                    .config_mut()
                    .force_reconcile(ConfigDomain::Calibration, active_rev);
            }
            ConfigReply::IntermediateCalibrationCommitted(res)
        }
    };
    #[cfg(test)]
    if core.rt_executor_owned {
        core.assert_active_kin_hash();
    }
    ex.reply = Some(reply);
}

fn run_reserve_precheck(
    core: &SupervisorInner,
    now: Instant,
    precheck: ReservePrecheck,
    retired: &mut ConfigRetiredPayloads,
) -> Result<(), ConfigError> {
    match precheck {
        ReservePrecheck::Keepout => {
            if core.calibration_busy {
                return Err(ConfigError::Busy("a camera calibration apply or restore is running"));
            }
            if core.workspace_policy().is_none() {
                return Err(ConfigError::Unsupported(
                    "Keep-out boxes need a profile with kinematics and a workspace",
                ));
            }
            if let Some(reason) = core.workspace_change_blocker_static() {
                return Err(ConfigError::MotionBusy {
                    subject: "keep-out boxes",
                    reason,
                });
            }
            Ok(())
        }
        ReservePrecheck::Collision { enabling } => {
            if core.calibration_busy {
                return Err(ConfigError::Busy("a camera calibration apply or restore is running"));
            }
            if enabling && !core.collision_available() {
                return Err(ConfigError::Unsupported(
                    "The collision guard needs a profile gravity model and a driver that reports torque",
                ));
            }
            Ok(())
        }
        ReservePrecheck::GripperCalibration { candidate_policy } => {
            let check_res = (|| {
                if core.calibration_busy || core.zero_check_persisting.is_some() {
                    return Err(ConfigError::Busy("another calibration operation is running"));
                }
                if core.config.gripper_policy.is_none() {
                    return Err(ConfigError::Unsupported("Gripper calibration requires a gripper policy"));
                }
                if let Some(ref gp) = candidate_policy {
                    if core.driver.is_some() || core.driver_config_error.is_some() {
                        core.validate_gripper_policy_against_driver_bounded(gp)
                            .map_err(ConfigError::DriverLimitRejected)?;
                    }
                }
                Ok(())
            })();
            retired.gripper_policy = candidate_policy;
            check_res
        }
        ReservePrecheck::PosesSave => {
            if core.calibration_busy {
                return Err(ConfigError::Busy("a camera calibration apply or restore is running"));
            }
            Ok(())
        }
        ReservePrecheck::PosesDelete { deleting_pose_id } => {
            if core.calibration_busy {
                return Err(ConfigError::Busy("a camera calibration apply or restore is running"));
            }
            if !deleting_pose_id.is_empty() && core.is_pose_in_use(deleting_pose_id.as_str()) {
                return Err(ConfigError::PoseInUse);
            }
            Ok(())
        }
        ReservePrecheck::Sequences {
            steps,
            deleting_sequence_id,
            reserved_pins,
        } => {
            let check_res = (|| {
                if core.calibration_busy {
                    return Err(ConfigError::Busy("a camera calibration apply or restore is running"));
                }
                if let Some(ref steps) = steps {
                    for (i, step) in steps.iter().enumerate() {
                        if let Step::Pose { pose_id, .. } = step {
                            if core.poses.by_id(pose_id).is_none() {
                                return Err(ConfigError::SequenceRefMissing { step: i, is_pose: true });
                            }
                        }
                    }
                }
                if let Some(del_id) = deleting_sequence_id {
                    if core.is_sequence_running(del_id.as_str())
                        && core.sequences.get(del_id.as_str()).is_some()
                    {
                        return Err(ConfigError::SequenceRunning);
                    }
                }
                Ok(())
            })();
            retired.steps = steps;
            retired.reserved_sequence_pins = reserved_pins;
            check_res
        }
        ReservePrecheck::GraspSetup {
            new_camera_tilt_deg,
            allow_during_calibration_busy,
        } => {
            if !allow_during_calibration_busy && core.calibration_busy {
                return Err(ConfigError::Busy("a camera calibration apply or restore is running"));
            }
            if new_camera_tilt_deg != core.config.camera_mount.tilt_deg {
                if let Some(reason) = core.workspace_change_blocker_static() {
                    return Err(ConfigError::MotionBusy {
                        subject: "camera_tilt_deg",
                        reason,
                    });
                }
            }
            Ok(())
        }
        ReservePrecheck::ToolCommissioning {
            tool_id,
            tool_config_digest,
        } => {
            if core.calibration_busy {
                return Err(ConfigError::Busy("a camera calibration apply or restore is running"));
            }
            if core.config.active_tool.id != tool_id.as_str()
                || core.config.active_tool.config_digest != tool_config_digest.as_str()
            {
                return Err(ConfigError::PlanStale("active tool changed before commissioning confirm"));
            }
            Ok(())
        }
        ReservePrecheck::Calibration {
            allow_during_calibration_busy,
            expected_txn_id,
            operator_grant,
            require_kinematics_disarmed,
            expected_grasp_setup_revision,
            expected_camera_epoch,
        } => {
            check_camera_epoch(expected_camera_epoch)?;
            if core
                .check_operator_requirement(
                    crate::auth::OperatorRequirement::Required(operator_grant),
                    now,
                )
                .is_err()
            {
                return Err(ConfigError::CalibPrecondition {
                    status: 403,
                    code: "OPERATOR_REQUIRED",
                    message: "Operator session expired or locked during calibration",
                });
            }
            if let Some(tid) = expected_txn_id {
                if core.calibration_txn_id != Some(tid) {
                    return Err(ConfigError::Busy("calibration transaction ownership was lost"));
                }
            } else if !allow_during_calibration_busy && core.calibration_busy {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore, or configuration change is running",
                ));
            }
            if let Some(reason) = core.workspace_change_blocker_for_calibration_static() {
                return Err(ConfigError::MotionBusy {
                    subject: "the camera calibration",
                    reason,
                });
            }
            if !has_grasp_setup_rt(core) {
                return Err(ConfigError::CalibPrecondition {
                    status: 400,
                    code: "UNSUPPORTED",
                    message: "This profile has no grasp setup",
                });
            }
            if require_kinematics_disarmed {
                check_kinematics_disarmed_rt(core)?;
            }
            if let Some(exp_gs) = expected_grasp_setup_revision {
                if core.grasp_setup_revision != exp_gs {
                    return Err(ConfigError::RevisionMismatch {
                        expected: exp_gs,
                        current: core.grasp_setup_revision,
                    });
                }
            }
            Ok(())
        }
        ReservePrecheck::SoftwareJointZero {
            allow_during_calibration_busy,
            expected_txn_id,
            operator_grant,
            expected_gripper_calib_revision,
            is_hardware_motor_zero,
        } => {
            if core
                .check_operator_requirement(
                    crate::auth::OperatorRequirement::Required(operator_grant),
                    now,
                )
                .is_err()
            {
                return Err(ConfigError::CalibPrecondition {
                    status: 403,
                    code: "OPERATOR_REQUIRED",
                    message: "Operator session expired or locked during calibration",
                });
            }
            if let Some(tid) = expected_txn_id {
                if core.calibration_txn_id != Some(tid) {
                    return Err(ConfigError::Busy("calibration transaction ownership was lost"));
                }
            } else if !allow_during_calibration_busy && core.calibration_busy {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore, zero, or configuration change is running",
                ));
            }
            if !is_hardware_motor_zero && core.config.zero_reference.is_none() {
                return Err(ConfigError::CalibPrecondition {
                    status: 400,
                    code: "UNSUPPORTED",
                    message: "the software zero needs a profile zero_reference",
                });
            }
            check_software_zero_idle_rt(core)?;
            if let Some(exp_gc) = expected_gripper_calib_revision {
                if core.gripper_calib_revision != exp_gc {
                    return Err(ConfigError::PlanStale(
                        "gripper calibration changed while preparing software joint zero",
                    ));
                }
            }
            Ok(())
        }
        ReservePrecheck::MitCommissioning {
            allow_during_calibration_busy,
            expected_txn_id,
            operator_grant,
            require_driver,
        } => {
            if core
                .check_operator_requirement(
                    crate::auth::OperatorRequirement::Required(operator_grant),
                    now,
                )
                .is_err()
            {
                return Err(ConfigError::CalibPrecondition {
                    status: 403,
                    code: "OPERATOR_REQUIRED",
                    message: "Operator session expired or locked during calibration",
                });
            }
            if require_driver && core.driver.is_none() {
                return Err(ConfigError::CalibPrecondition {
                    status: 400,
                    code: "UNSUPPORTED",
                    message: "no motor driver",
                });
            }
            if let Some(tid) = expected_txn_id {
                if core.calibration_txn_id != Some(tid) {
                    return Err(ConfigError::Busy("calibration transaction ownership was lost"));
                }
            } else if !allow_during_calibration_busy && core.calibration_busy {
                return Err(ConfigError::Busy("a calibration transaction is running"));
            }
            check_mit_torque_off_rt(core)?;
            Ok(())
        }
    }
}

fn check_mit_torque_off_rt(core: &SupervisorInner) -> Result<(), ConfigError> {
    if core.driver.is_none() {
        return Err(ConfigError::CalibPrecondition {
            status: 400,
            code: "UNSUPPORTED",
            message: "no motor driver",
        });
    }
    if core.estop_pending() || core.safety.state().is_stopped() {
        return Err(ConfigError::CalibPrecondition {
            status: 409,
            code: "MIT_TIMEOUT_ARMED",
            message: "the arm is stopped or faulted; clear the fault first",
        });
    }
    if core.is_torqued
        || core.disable_pending
        || core.torque_transition.is_some()
        || core.handover_settling_since.is_some()
    {
        return Err(ConfigError::CalibPrecondition {
            status: 409,
            code: "MIT_TIMEOUT_ARMED",
            message: "torque must be off (load mechanically supported) for the TIMEOUT commissioning",
        });
    }
    if core.active_trajectory.is_some()
        || core.servo_target.is_some()
        || core.gravity_comp.is_some()
        || core.last_action.as_ref().is_some_and(|a| a.is_running())
        || core.macro_run.is_some()
    {
        return Err(ConfigError::CalibPrecondition {
            status: 409,
            code: "MIT_TIMEOUT_ARMED",
            message: "a motion is running",
        });
    }
    Ok(())
}

fn has_grasp_setup_rt(core: &SupervisorInner) -> bool {
    core.config.has_cartesian_with_gripper()
        && core.config.kinematics.is_some()
        && core.config.gripper_policy.is_some()
        && core.config.grasp.is_some()
}

fn check_kinematics_disarmed_rt(core: &SupervisorInner) -> Result<(), ConfigError> {
    let running = core.last_action.as_ref().is_some_and(|a| a.is_running()) || core.macro_run.is_some();
    if core.is_torqued || running {
        let message = if running {
            "the kinematic correction can change only with torque off and no action running (an action is running); park or disable torque first"
        } else {
            "the kinematic correction can change only with torque off and no action running (torque is on); park or disable torque first"
        };
        return Err(ConfigError::CalibPrecondition {
            status: 409,
            code: "KINEMATICS_ARMED",
            message,
        });
    }
    Ok(())
}

fn check_software_zero_idle_rt(core: &SupervisorInner) -> Result<(), ConfigError> {
    use crate::safety::SafetyState;
    if core.safety.state().is_stopped() {
        let mut message = BoundedText::<256>::empty();
        let _ = core::fmt::write(
            &mut message,
            format_args!("the arm is in {:?}; clear the fault first", core.safety.state()),
        );
        return Err(ConfigError::CalibPreconditionText {
            status: 409,
            code: "MOTOR_ZERO_FAULT",
            message,
        });
    }
    let msg = if core.is_torqued || core.disable_pending {
        Some("motor zero needs torque off and no action running (torque is on); park or disable torque first")
    } else if core.last_action.as_ref().is_some_and(|a| a.is_running()) || core.macro_run.is_some() {
        Some("motor zero needs torque off and no action running (an action is running); park or disable torque first")
    } else if core.gravity_comp.is_some() {
        Some("motor zero needs torque off and no action running (gravity compensation is on); park or disable torque first")
    } else if core.active_trajectory.is_some() || core.servo_target.is_some() {
        Some("motor zero needs torque off and no action running (a motion is running); park or disable torque first")
    } else {
        match core.safety.state() {
            SafetyState::Idle => None,
            SafetyState::Booting => Some("motor zero needs torque off and no action running (the arm is Booting); park or disable torque first"),
            SafetyState::Armed => Some("motor zero needs torque off and no action running (the arm is Armed); park or disable torque first"),
            SafetyState::Moving => Some("motor zero needs torque off and no action running (the arm is Moving); park or disable torque first"),
            SafetyState::EStop | SafetyState::Fault(_) => None,
        }
    };
    if let Some(message) = msg {
        return Err(ConfigError::CalibPrecondition {
            status: 409,
            code: "MOTOR_ZERO_ARMED",
            message,
        });
    }
    Ok(())
}

fn snapshot_calibration_sample_rt(
    core: &SupervisorInner,
    require_readings: bool,
) -> Result<CalibrationStateSample, ConfigError> {
    let dof = core.config.dof;
    let has_driver = core.driver.is_some();
    let feedback_valid = if has_driver {
        core.commit_feedback_valid()
    } else {
        true
    };
    if require_readings {
        if has_driver && !feedback_valid {
            return Err(ConfigError::CalibPrecondition {
                status: 409,
                code: "MOTOR_ZERO_NO_FEEDBACK",
                message: "the motor feedback is not fresh; check the bus and the motor power",
            });
        }
        if core.measured_positions.len() != dof
            || dof > crate::rt_core::mailbox::MAX_DOF
            || !core.measured_positions.iter().all(|v| v.is_finite())
        {
            return Err(ConfigError::CalibPrecondition {
                status: 409,
                code: "MOTOR_ZERO_NO_FEEDBACK",
                message: "no valid joint readings",
            });
        }
    }
    let mut positions = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
    let copy_len = core.measured_positions.len().min(crate::rt_core::mailbox::MAX_DOF);
    positions[..copy_len].copy_from_slice(&core.measured_positions[..copy_len]);
    let mut feedback_instants = [None; crate::rt_core::mailbox::MAX_DOF];
    let fb = core.core.feedback().instants();
    let fb_len = fb.len().min(crate::rt_core::mailbox::MAX_DOF);
    feedback_instants[..fb_len].copy_from_slice(&fb[..fb_len]);
    Ok(CalibrationStateSample {
        positions,
        dof,
        has_driver,
        feedback_valid,
        feedback_instants,
        is_torqued: core.is_torqued,
        safety_state: SafetyStateTag::from_state(core.safety.state()),
        epoch_id: core.safety.epoch_id(),
        calibration_revision: core.calibration_revision,
    })
}

fn check_calib_live_authority_rt(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    auth: &ConfigAuthContext,
    expected_epoch: u64,
    expected_stop_gen: u64,
) -> Result<(), ConfigError> {
    if auth.admission.connection_id != 0 && core.is_connection_closed(auth.admission.connection_id) {
        return Err(ConfigError::ConnectionClosed);
    }
    if core.estop_request_unapplied() || core.safety.epoch_id() != expected_epoch {
        return Err(ConfigError::EpochMismatch {
            current_epoch: core.safety.epoch_id(),
        });
    }
    if core.urgent_stop_unapplied() || ctx.stop_generation != expected_stop_gen {
        return Err(ConfigError::Stopped);
    }
    if let Some((conn, gen)) = auth.lease_holder {
        if gen == 0 || !core.validate_lease_at(conn.as_str(), gen, ctx.now) {
            return Err(ConfigError::LeaseLost);
        }
    } else {
        return Err(ConfigError::LeaseLost);
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn install_begin_calibration_txn(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    txn_id: u64,
    auth: &ConfigAuthContext,
    operator_grant: crate::auth::OperatorGrant,
    expected_epoch: u64,
    expected_stop_gen: u64,
    kind: CalibrationTxnKind,
) -> Result<CalibrationStateSample, ConfigError> {
    check_calib_live_authority_rt(core, ctx, auth, expected_epoch, expected_stop_gen)?;
    if core
        .check_operator_requirement(
            crate::auth::OperatorRequirement::Required(operator_grant),
            ctx.now,
        )
        .is_err()
    {
        return Err(ConfigError::CalibPrecondition {
            status: 403,
            code: "OPERATOR_REQUIRED",
            message: "Operator session expired or locked during calibration",
        });
    }
    match kind {
        CalibrationTxnKind::IngressBusyCheck => {
            if core.calibration_busy {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore or motor zero is running",
                ));
            }
            snapshot_calibration_sample_rt(core, false)
        }
        CalibrationTxnKind::CameraPreflight => {
            if core.calibration_busy {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore or motor zero is running",
                ));
            }
            if core.core.config().held().is_some() {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore, or configuration change is running",
                ));
            }
            if let Some(reason) = core.workspace_change_blocker_for_calibration_static() {
                return Err(ConfigError::MotionBusy {
                    subject: "the camera calibration",
                    reason,
                });
            }
            if !has_grasp_setup_rt(core) {
                return Err(ConfigError::CalibPrecondition {
                    status: 400,
                    code: "UNSUPPORTED",
                    message: "This profile has no grasp setup",
                });
            }
            snapshot_calibration_sample_rt(core, false)
        }
        CalibrationTxnKind::CameraApply {
            require_kinematics_disarmed,
            dry_run,
        } => {
            if core.calibration_busy || core.core.config().held().is_some() {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore, or configuration change is running",
                ));
            }
            if let Some(reason) = core.workspace_change_blocker_for_calibration_static() {
                return Err(ConfigError::MotionBusy {
                    subject: "the camera calibration",
                    reason,
                });
            }
            if !has_grasp_setup_rt(core) {
                return Err(ConfigError::CalibPrecondition {
                    status: 400,
                    code: "UNSUPPORTED",
                    message: "This profile has no grasp setup",
                });
            }
            if require_kinematics_disarmed {
                check_kinematics_disarmed_rt(core)?;
            }
            let sample = snapshot_calibration_sample_rt(core, false)?;
            if !dry_run {
                core.calibration_busy = true;
                core.calibration_txn_id = Some(txn_id);
            }
            Ok(sample)
        }
        CalibrationTxnKind::CameraRestore => {
            if core.calibration_busy || core.core.config().held().is_some() {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore, or configuration change is running",
                ));
            }
            if let Some(reason) = core.workspace_change_blocker_for_calibration_static() {
                return Err(ConfigError::MotionBusy {
                    subject: "the camera calibration",
                    reason,
                });
            }
            if !has_grasp_setup_rt(core) {
                return Err(ConfigError::CalibPrecondition {
                    status: 400,
                    code: "UNSUPPORTED",
                    message: "This profile has no grasp setup",
                });
            }
            let sample = snapshot_calibration_sample_rt(core, false)?;
            core.calibration_busy = true;
            core.calibration_txn_id = Some(txn_id);
            Ok(sample)
        }
        CalibrationTxnKind::SoftwareZero { set_busy }
        | CalibrationTxnKind::MotorZero { set_busy } => {
            if core.calibration_busy || core.core.config().held().is_some() {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore, motor zero, or configuration change is running",
                ));
            }
            check_software_zero_idle_rt(core)?;
            let sample = snapshot_calibration_sample_rt(core, true)?;
            if set_busy {
                core.calibration_busy = true;
                core.motor_zero_busy = true;
                core.calibration_txn_id = Some(txn_id);
            }
            Ok(sample)
        }
        CalibrationTxnKind::JointZeroRestore => {
            if core.calibration_busy || core.core.config().held().is_some() {
                return Err(ConfigError::Busy(
                    "a calibration apply, restore, zero, or configuration change is running",
                ));
            }
            check_software_zero_idle_rt(core)?;
            let sample = snapshot_calibration_sample_rt(core, false)?;
            core.calibration_busy = true;
            core.motor_zero_busy = true;
            core.calibration_txn_id = Some(txn_id);
            Ok(sample)
        }
        CalibrationTxnKind::MitTimeout { dry_run } => {
            if core.driver.is_none() {
                return Err(ConfigError::CalibPrecondition {
                    status: 400,
                    code: "UNSUPPORTED",
                    message: "no motor driver",
                });
            }
            if core.calibration_busy || core.core.config().held().is_some() {
                return Err(ConfigError::Busy("a calibration transaction is running"));
            }
            check_mit_torque_off_rt(core)?;
            let sample = snapshot_calibration_sample_rt(core, false)?;
            if !dry_run {
                core.calibration_busy = true;
                core.calibration_txn_id = Some(txn_id);
            }
            Ok(sample)
        }
        CalibrationTxnKind::MitQualification => {
            if core.driver.is_none() {
                return Err(ConfigError::CalibPrecondition {
                    status: 400,
                    code: "UNSUPPORTED",
                    message: "no motor driver",
                });
            }
            if core.calibration_busy || core.core.config().held().is_some() {
                return Err(ConfigError::Busy("a calibration transaction is running"));
            }
            check_mit_torque_off_rt(core)?;
            let sample = snapshot_calibration_sample_rt(core, false)?;
            core.calibration_busy = true;
            core.calibration_txn_id = Some(txn_id);
            Ok(sample)
        }
    }
}

fn install_end_calibration_txn(
    core: &mut SupervisorInner, now: std::time::Instant, txn_id: u64, force_reconcile: bool,
) -> Option<crate::model::MotorSettingsRestoreWatermark> {
    if core.calibration_txn_id == Some(txn_id) {
        if force_reconcile {
            let active_rev = crate::supervisor::SupervisorInner::revision(core, ConfigDomain::Calibration);
            core.core
                .config_mut()
                .force_reconcile(ConfigDomain::Calibration, active_rev);
        }
        core.calibration_busy = false;
        core.motor_zero_busy = false;
        core.calibration_txn_id = None;
        Some(crate::model::MotorSettingsRestoreWatermark {
            retired_uptime_ms: now.saturating_duration_since(core.start_time).as_millis() as u64,
            epoch_id: core.safety.epoch_id(),
            driver_generation: core.motor_settings_driver_generation,
        })
    } else {
        None
    }
}

#[allow(clippy::too_many_arguments)]
fn install_sample_calibration_state(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    auth: &ConfigAuthContext,
    operator_grant: crate::auth::OperatorGrant,
    expected_epoch: u64,
    expected_stop_gen: u64,
    expected_txn_id: Option<u64>,
    require_zero_state_checks: bool,
    check_authority: bool,
) -> Result<CalibrationStateSample, ConfigError> {
    if let Some(tid) = expected_txn_id {
        if core.calibration_txn_id != Some(tid) {
            return Err(ConfigError::Busy("calibration transaction ownership was lost"));
        }
    }
    if check_authority {
        check_calib_live_authority_rt(core, ctx, auth, expected_epoch, expected_stop_gen)?;
        if core
            .check_operator_requirement(
                crate::auth::OperatorRequirement::Required(operator_grant),
                ctx.now,
            )
            .is_err()
        {
            return Err(ConfigError::CalibPrecondition {
                status: 403,
                code: "OPERATOR_REQUIRED",
                message: "Operator session expired or locked during calibration",
            });
        }
    }
    if require_zero_state_checks {
        check_software_zero_idle_rt(core)?;
    }
    snapshot_calibration_sample_rt(core, require_zero_state_checks)
}

/// The camera epoch a camera calibration apply was admitted in is still the current one (a turn or
/// rebot-vision restart moves it; fix7 3). A lock-free load.
pub(crate) fn check_camera_epoch(expected: Option<u64>) -> Result<(), ConfigError> {
    match expected {
        Some(e) if e != crate::camera_orientation::epoch() => Err(ConfigError::PlanStale("the camera changed during the calibration apply")),
        _ => Ok(()),
    }
}
