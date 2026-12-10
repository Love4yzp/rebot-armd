fn install_reserve_config(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    req: ReserveConfig,
    retired: &mut ConfigRetiredPayloads,
) -> Result<Reservation, ConfigError> {
    let ReserveConfig {
        proposal,
        auth,
        mut precheck,
        expected_workspace_revision,
        expected_poses_revision,
    } = req;
    let seq_reserved_pins = match &mut precheck {
        ReservePrecheck::Sequences { reserved_pins, .. } => reserved_pins.take(),
        _ => None,
    };
    // Always retire any heap payload inside `precheck` even if authority or revision check fails.
    let auth_res = check_config_authority(core, ctx, &proposal, &auth, true);
    if let Err(err) = auth_res {
        retire_precheck_payloads(precheck, retired);
        retired.reserved_sequence_pins = seq_reserved_pins;
        return Err(err);
    }
    let current_rev = crate::supervisor::SupervisorInner::revision(core, proposal.domain);
    if proposal.expected_revision != current_rev {
        retire_precheck_payloads(precheck, retired);
        retired.reserved_sequence_pins = seq_reserved_pins;
        return Err(ConfigError::RevisionMismatch {
            expected: proposal.expected_revision,
            current: current_rev,
        });
    }
    if let Some(exp_ws) = expected_workspace_revision {
        if core.workspace_revision != exp_ws {
            retire_precheck_payloads(precheck, retired);
            retired.reserved_sequence_pins = seq_reserved_pins;
            return Err(ConfigError::PlanStale(
                "workspace changed while preparing configuration candidate",
            ));
        }
    }
    if let Some(exp_poses) = expected_poses_revision {
        if core.poses.revision != exp_poses {
            retire_precheck_payloads(precheck, retired);
            retired.reserved_sequence_pins = seq_reserved_pins;
            return Err(ConfigError::PlanStale(
                "poses changed while preparing calibration candidate",
            ));
        }
    }
    if let Err(err) = run_reserve_precheck(core, ctx.now, precheck, retired) {
        retired.reserved_sequence_pins = seq_reserved_pins;
        return Err(err);
    }
    match crate::supervisor::SupervisorInner::reserve(core, &proposal, ctx) {
        Reserved::Granted(reservation) => {
            core.record_consumed_stamp(auth.admission.request_id);
            if proposal.domain == ConfigDomain::Sequences {
                retired.reserved_sequence_pins =
                    std::mem::replace(&mut core.sequences.reserved_pins, seq_reserved_pins);
            } else {
                retired.reserved_sequence_pins = seq_reserved_pins;
            }
            Ok(reservation)
        }
        Reserved::Refused { code: "REVISION_MISMATCH", current } => {
            retired.reserved_sequence_pins = seq_reserved_pins;
            Err(ConfigError::RevisionMismatch {
                expected: proposal.expected_revision,
                current,
            })
        }
        Reserved::Refused { code: "CONFIG_BUSY", .. } => {
            retired.reserved_sequence_pins = seq_reserved_pins;
            Err(ConfigError::Busy("another configuration change is being activated or reconciled"))
        }
        Reserved::Refused { code: "EPOCH_MISMATCH", .. } => {
            retired.reserved_sequence_pins = seq_reserved_pins;
            Err(ConfigError::EpochMismatch {
                current_epoch: core.safety.epoch_id(),
            })
        }
        Reserved::Refused { code: "LEASE_LOST", .. } => {
            retired.reserved_sequence_pins = seq_reserved_pins;
            Err(ConfigError::LeaseLost)
        }
        Reserved::Refused { code: "STOPPED", .. } => {
            retired.reserved_sequence_pins = seq_reserved_pins;
            Err(ConfigError::Stopped)
        }
        Reserved::Refused { code: "DEADLINE_EXPIRED", .. } => {
            retired.reserved_sequence_pins = seq_reserved_pins;
            Err(ConfigError::DeadlineExpired)
        }
        Reserved::Refused { .. } => {
            retired.reserved_sequence_pins = seq_reserved_pins;
            Err(ConfigError::WrongTarget)
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn install_verify_authority(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    domain: ConfigDomain,
    grant: GrantId,
    proposal: &ConfigProposal,
    auth: &ConfigAuthContext,
    expected_workspace_revision: Option<u64>,
    expected_poses_revision: Option<u64>,
    domain_checks: VerifyDomainChecks,
) -> Result<(), ConfigError> {
    if core
        .core
        .config_held(domain)
        .is_none_or(|h| h.grant != Some(grant))
    {
        return Err(ConfigError::NotHeld);
    }
    if proposal.domain != domain {
        return Err(ConfigError::WrongTarget);
    }
    check_config_authority(core, ctx, proposal, auth, false)?;
    let current_rev = crate::supervisor::SupervisorInner::revision(core, domain);
    if proposal.expected_revision != current_rev {
        return Err(ConfigError::RevisionMismatch {
            expected: proposal.expected_revision,
            current: current_rev,
        });
    }
    if let Some(exp_ws) = expected_workspace_revision {
        if core.workspace_revision != exp_ws {
            return Err(ConfigError::PlanStale(
                "workspace changed before configuration rename",
            ));
        }
    }
    if let Some(exp_poses) = expected_poses_revision {
        if core.poses.revision != exp_poses {
            return Err(ConfigError::PlanStale(
                "poses changed before calibration rename",
            ));
        }
    }
    let verify_op_req = match (domain == ConfigDomain::Calibration, domain_checks.operator_grant) {
        (true, None) => {
            crate::auth::OperatorRequirement::Required(crate::auth::OperatorGrant::DENIED)
        }
        (_, Some(op_grant)) => crate::auth::OperatorRequirement::Required(op_grant),
        (false, None) => crate::auth::OperatorRequirement::NotRequired,
    };
    if core.check_operator_requirement(verify_op_req, ctx.now).is_err() {
        return Err(ConfigError::CalibPrecondition {
            status: 403,
            code: "OPERATOR_REQUIRED",
            message: "Operator session expired or locked during calibration",
        });
    }
    if let Some(tid) = domain_checks.expected_txn_id {
        if core.calibration_txn_id != Some(tid) {
            return Err(ConfigError::Busy("calibration transaction ownership was lost"));
        }
    }
    check_camera_epoch(domain_checks.expected_camera_epoch)?;
    if let Some(exp_gs) = domain_checks.expected_grasp_setup_revision {
        if core.grasp_setup_revision != exp_gs {
            return Err(ConfigError::RevisionMismatch {
                expected: exp_gs,
                current: core.grasp_setup_revision,
            });
        }
    }
    if let Some(exp_gc) = domain_checks.expected_gripper_calib_revision {
        if core.gripper_calib_revision != exp_gc {
            return Err(ConfigError::PlanStale(
                "gripper calibration changed before software joint zero rename",
            ));
        }
    }
    if domain_checks.require_workspace_unblocked {
        if let Some(reason) = core.workspace_change_blocker_for_calibration_static() {
            return Err(ConfigError::MotionBusy {
                subject: "the camera calibration",
                reason,
            });
        }
    }
    if domain_checks.require_kinematics_disarmed {
        check_kinematics_disarmed_rt(core)?;
    }
    if domain_checks.require_software_zero_idle {
        check_software_zero_idle_rt(core)?;
    }
    if domain_checks.require_mit_torque_off {
        check_mit_torque_off_rt(core)?;
    }
    Ok(())
}

fn retire_precheck_payloads(precheck: ReservePrecheck, retired: &mut ConfigRetiredPayloads) {
    match precheck {
        ReservePrecheck::GripperCalibration { candidate_policy } => {
            retired.gripper_policy = candidate_policy;
        }
        ReservePrecheck::Sequences {
            steps,
            reserved_pins,
            ..
        } => {
            retired.steps = steps;
            retired.reserved_sequence_pins = reserved_pins;
        }
        _ => {}
    }
}

fn install_persisted_config(
    core: &mut SupervisorInner,
    req: PersistedConfig,
) -> Result<Reservation, ConfigError> {
    let domain = req.reservation.domain();
    match crate::supervisor::SupervisorInner::persisted(core, &req.reservation, req.durability) {
        Ok(()) => Ok(req.reservation),
        Err(code) => {
            // Persistence #5: disk rename already occurred; unconditionally force Reconciling.
            let active_rev = crate::supervisor::SupervisorInner::revision(core, domain);
            core.core.config_mut().force_reconcile(domain, active_rev);
            Err(ConfigError::Reconciling(code))
        }
    }
}

fn fail_activation(
    core: &mut SupervisorInner,
    reservation: Reservation,
    code: &'static str,
    candidate: ConfigCandidate,
    retired: &mut ConfigRetiredPayloads,
) -> ConfigError {
    retired.unused_candidate = Some(candidate);
    let domain = reservation.domain();
    match core.core.config_mut().activation_failed(reservation, code) {
        Activated::Reconciling { code } => ConfigError::Reconciling(code),
        Activated::Refused { code, reservation } => {
            let rel = crate::supervisor::SupervisorInner::release(core, reservation);
            if domain == ConfigDomain::Sequences && rel == Released::Cleared {
                retired.reserved_sequence_pins = core.sequences.reserved_pins.take();
            }
            match code {
                "LEASE_LOST" => ConfigError::LeaseLost,
                "EPOCH_MISMATCH" => ConfigError::EpochMismatch {
                    current_epoch: core.safety.epoch_id(),
                },
                "STOPPED" => ConfigError::Stopped,
                "CONNECTION_CLOSED" => ConfigError::ConnectionClosed,
                "DEADLINE_EXPIRED" => ConfigError::DeadlineExpired,
                "PLAN_STALE" => ConfigError::PlanStale("workspace or pose state changed before activation"),
                "MOTION_BUSY" => ConfigError::MotionBusy {
                    subject: "configuration",
                    reason: "motion started before activation",
                },
                other => ConfigError::Busy(other),
            }
        }
        Activated::Active { .. } => {
            let active_rev = crate::supervisor::SupervisorInner::revision(core, domain);
            core.core.config_mut().force_reconcile(domain, active_rev);
            ConfigError::Reconciling(code)
        }
    }
}

fn install_activate_config(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    req: ActivateConfig,
    retired: &mut ConfigRetiredPayloads,
) -> Result<ConfigActivated, ConfigError> {
    let ActivateConfig {
        reservation,
        auth,
        revoked_off_thread,
        candidate,
        durability,
        expected_workspace_revision,
        expected_poses_revision,
    } = req;
    let domain = reservation.domain();
    let expected_from = reservation.from();

    if core
        .core
        .config_held(domain)
        .is_none_or(|h| h.grant != Some(reservation.grant()))
    {
        retired.unused_candidate = Some(candidate);
        let _ = crate::supervisor::SupervisorInner::release(core, reservation);
        if durability != Durability::Volatile {
            let active_rev = crate::supervisor::SupervisorInner::revision(core, domain);
            core.core.config_mut().force_reconcile(domain, active_rev);
            return Err(ConfigError::Reconciling("NOT_HELD"));
        }
        return Err(ConfigError::NotHeld);
    }

    if let Some(code) = revoked_off_thread {
        return Err(fail_activation(core, reservation, code, candidate, retired));
    }

    // Re-verify live authority AND original proposal deadline at activation (without re-checking
    // stamp consumption, which was recorded on Reserve).
    let recheck_proposal = ConfigProposal {
        domain,
        expected_revision: expected_from,
        candidate: reservation.candidate(),
        stamp: *reservation.stamp(),
    };
    if let Err(err) = check_config_authority(core, ctx, &recheck_proposal, &auth, false) {
        let code = match err {
            ConfigError::LeaseLost => "LEASE_LOST",
            ConfigError::ConnectionClosed => "CONNECTION_CLOSED",
            ConfigError::EpochMismatch { .. } => "EPOCH_MISMATCH",
            ConfigError::Stopped => "STOPPED",
            ConfigError::DeadlineExpired => "DEADLINE_EXPIRED",
            _ => "AUTHORITY_REVOKED",
        };
        return Err(fail_activation(core, reservation, code, candidate, retired));
    }

    let current_rev = crate::supervisor::SupervisorInner::revision(core, domain);
    if current_rev != expected_from {
        return Err(fail_activation(core, reservation, "REVISION_MISMATCH", candidate, retired));
    }
    if let Some(exp_ws) = expected_workspace_revision {
        if core.workspace_revision != exp_ws {
            return Err(fail_activation(core, reservation, "PLAN_STALE", candidate, retired));
        }
    }
    if let Some(exp_poses) = expected_poses_revision {
        if core.poses.revision != exp_poses {
            return Err(fail_activation(core, reservation, "PLAN_STALE", candidate, retired));
        }
    }

    // Domain-specific post-rename invariant rechecks before swapping live state.
    if let Err(code) = check_candidate_domain_invariants(core, ctx.now, &candidate, false) {
        return Err(fail_activation(core, reservation, code, candidate, retired));
    }

    // Infallible zero-alloc, zero-free in-place swap into SupervisorInner.
    swap_config_candidate_in_place(core, candidate, retired);

    if durability == Durability::Durable {
        let _ = core.core.config_mut().confirm_durable(&reservation);
    }

    match crate::supervisor::SupervisorInner::activate(core, reservation) {
        Activated::Active { revision, durability } => {
            Ok(ConfigActivated::from_core(core, revision, durability, ctx.now))
        }
        Activated::Refused { code, reservation } => {
            let _ = crate::supervisor::SupervisorInner::release(core, reservation);
            Err(ConfigError::Busy(code))
        }
        Activated::Reconciling { code } => Err(ConfigError::Reconciling(code)),
    }
}

fn check_candidate_domain_invariants(
    core: &SupervisorInner,
    now: Instant,
    candidate: &ConfigCandidate,
    for_reconcile: bool,
) -> Result<(), &'static str> {
    match candidate {
        ConfigCandidate::Keepout { .. } => {
            if core.workspace_policy().is_none() {
                Err("UNSUPPORTED")
            } else if core.workspace_change_blocker_static().is_some() {
                Err("MOTION_BUSY")
            } else {
                Ok(())
            }
        }
        ConfigCandidate::Collision { enabled, .. } => {
            if *enabled == Some(true) && !core.collision_available() {
                Err("UNSUPPORTED")
            } else {
                Ok(())
            }
        }
        ConfigCandidate::GripperCalibration { policy, .. } => {
            if core.config.gripper_policy.is_none() {
                Err("UNSUPPORTED")
            } else if (core.driver.is_some() || core.driver_config_error.is_some())
                && core.validate_gripper_policy_against_driver_bounded(policy).is_err()
            {
                Err("INVALID_CALIBRATION")
            } else {
                Ok(())
            }
        }
        ConfigCandidate::GraspSetup { setup, .. } => {
            if setup.camera_tilt_deg as f32 != core.config.camera_mount.tilt_deg
                && core.workspace_change_blocker_static().is_some()
            {
                Err("MOTION_BUSY")
            } else {
                Ok(())
            }
        }
        ConfigCandidate::ToolCommissioning {
            tool_id,
            tool_config_digest,
            ..
        } => {
            if core.config.active_tool.id != tool_id.as_str()
                || core.config.active_tool.config_digest != tool_config_digest.as_str()
            {
                Err("PLAN_STALE")
            } else {
                Ok(())
            }
        }
        ConfigCandidate::Calibration {
            kinematics_changed,
            expected_grasp_setup_revision,
            expected_txn_id,
            operator_grant,
            ..
        } => {
            if core
                .check_operator_requirement(
                    crate::auth::OperatorRequirement::Required(*operator_grant),
                    now,
                )
                .is_err()
            {
                return Err("OPERATOR_REQUIRED");
            }
            if for_reconcile {
                if core.calibration_txn_id.is_some() && core.calibration_txn_id != *expected_txn_id {
                    return Err("CONFIG_BUSY");
                }
            } else if let Some(tid) = expected_txn_id {
                if core.calibration_txn_id != Some(*tid) {
                    return Err("CONFIG_BUSY");
                }
            }
            if !has_grasp_setup_rt(core) {
                return Err("UNSUPPORTED");
            }
            if core.workspace_change_blocker_for_calibration_static().is_some() {
                return Err("MOTION_BUSY");
            }
            if *kinematics_changed && check_kinematics_disarmed_rt(core).is_err() {
                return Err("KINEMATICS_ARMED");
            }
            if let Some(exp_gs) = expected_grasp_setup_revision {
                if core.grasp_setup_revision != *exp_gs {
                    return Err("REVISION_MISMATCH");
                }
            }
            Ok(())
        }
        ConfigCandidate::SoftwareJointZero {
            new_offsets,
            dof,
            is_hardware_motor_zero,
            expected_gripper_calib_revision,
            expected_txn_id,
            operator_grant,
            ..
        } => {
            if core
                .check_operator_requirement(
                    crate::auth::OperatorRequirement::Required(*operator_grant),
                    now,
                )
                .is_err()
            {
                return Err("OPERATOR_REQUIRED");
            }
            if for_reconcile {
                if core.calibration_txn_id.is_some() && core.calibration_txn_id != *expected_txn_id {
                    return Err("CONFIG_BUSY");
                }
            } else if let Some(tid) = expected_txn_id {
                if core.calibration_txn_id != Some(*tid) {
                    return Err("CONFIG_BUSY");
                }
            }
            if (!*is_hardware_motor_zero && core.config.zero_reference.is_none())
                || *dof != core.config.dof
                || *dof > crate::rt_core::mailbox::MAX_DOF
            {
                return Err("UNSUPPORTED");
            }
            if !new_offsets[..*dof].iter().all(|v| v.is_finite()) {
                return Err("INVALID_COMMAND");
            }
            if let Err(err) = check_software_zero_idle_rt(core) {
                return Err(match err {
                    ConfigError::CalibPrecondition { code, .. }
                    | ConfigError::CalibPreconditionText { code, .. } => code,
                    _ => "MOTOR_ZERO_ARMED",
                });
            }
            if let Some(exp_gc) = expected_gripper_calib_revision {
                if core.gripper_calib_revision != *exp_gc {
                    return Err("PLAN_STALE");
                }
            }
            if let Some(ref d) = core.driver {
                let has_pos_limits = d
                    .with_ref(|drv| (0..*dof).any(|i| drv.position_limits(i).is_some()))
                    .unwrap_or(false);
                if has_pos_limits
                    && core
                        .probe_driver_limits_for_offsets_bounded(&new_offsets[..*dof])
                        .is_err()
                {
                    return Err("INVALID_CALIBRATION");
                }
            }
            Ok(())
        }
        ConfigCandidate::MitQualification {
            expected_txn_id,
            operator_grant,
            ..
        } => {
            if core
                .check_operator_requirement(
                    crate::auth::OperatorRequirement::Required(*operator_grant),
                    now,
                )
                .is_err()
            {
                return Err("OPERATOR_REQUIRED");
            }
            if for_reconcile {
                if core.calibration_txn_id.is_some() && core.calibration_txn_id != *expected_txn_id {
                    return Err("CONFIG_BUSY");
                }
            } else if let Some(tid) = expected_txn_id {
                if core.calibration_txn_id != Some(*tid) {
                    return Err("CONFIG_BUSY");
                }
            }
            if let Err(err) = check_mit_torque_off_rt(core) {
                return Err(match err {
                    ConfigError::CalibPrecondition { code, .. }
                    | ConfigError::CalibPreconditionText { code, .. } => code,
                    _ => "MIT_TIMEOUT_ARMED",
                });
            }
            Ok(())
        }
        ConfigCandidate::Poses { .. } | ConfigCandidate::Sequences { .. } => Ok(()),
    }
}

fn swap_config_candidate_in_place(
    core: &mut SupervisorInner,
    candidate: ConfigCandidate,
    retired: &mut ConfigRetiredPayloads,
) {
    match candidate {
        ConfigCandidate::Keepout {
            profile_boxes,
            runtime_boxes,
            effective_boxes,
            ws_eval_bufs,
        } => {
            if let Some(ws) = core.config.workspace.as_mut() {
                retired.keepout_effective = Some(std::mem::replace(&mut ws.keepout_boxes, effective_boxes));
            } else {
                retired.keepout_effective = Some(effective_boxes);
            }
            retired.keepout_profile = core.keepout.profile.replace(profile_boxes);
            retired.keepout_runtime = Some(std::mem::replace(&mut core.keepout.runtime_boxes, runtime_boxes));
            core.keepout.runtime = true;
            core.workspace_revision += 1;
            core.retire_servo_ws_min_depths();
            core.keepout.revision += 1;
            retired.eval_bufs = Some(std::mem::replace(&mut core.ws_eval_bufs, ws_eval_bufs));
            core.tracking.install_ws_depth_spares_from_eval_bufs(&mut core.ws_eval_bufs, retired.eval_bufs.as_mut());
        }
        ConfigCandidate::Collision { enabled, sensitivity } => {
            if let Some(e) = enabled {
                core.collision.enabled = e;
            }
            if !core.collision.enabled {
                core.collision.clear_hold();
            }
            if let Some(s) = sensitivity {
                core.collision.sensitivity = s;
            }
            core.collision.runtime = true;
            core.collision.revision += 1;
        }
        ConfigCandidate::GripperCalibration {
            offset_rad,
            policy,
            jaw_opening,
            clear_stale,
        } => {
            let old_policy = core.config.gripper_policy.replace(policy);
            if core.base_gripper_policy.is_none() {
                core.base_gripper_policy = old_policy;
            } else {
                retired.gripper_policy = old_policy;
            }
            core.gripper_calib_offset = offset_rad;
            if let Some(jo) = jaw_opening {
                retired.jaw_opening = core.gripper_calib_jaw_opening.replace(jo);
            }
            core.gripper_calib_invalid = false;
            if clear_stale {
                retired.gripper_stale = core.gripper_calib_stale.take();
            }
            core.gripper_calib_revision += 1;
        }
        ConfigCandidate::Poses { next_list } => {
            retired.pose_list = Some(std::mem::replace(&mut core.poses.list, next_list));
            core.poses.revision += 1;
        }
        ConfigCandidate::Sequences { next_file } => {
            retired.sequence_file = Some(std::mem::replace(&mut core.sequences.file, next_file));
            retired.reserved_sequence_pins = core.sequences.reserved_pins.take();
            core.sequences.revision += 1;
        }
        ConfigCandidate::GraspSetup { setup, ws_eval_bufs } => {
            let tilt = setup.camera_tilt_deg as f32;
            if core.config.camera_mount.tilt_deg != tilt {
                core.workspace_revision += 1;
                core.retire_servo_ws_min_depths();
            }
            core.config.camera_mount.tilt_deg = tilt;
            retired.grasp_setup = core.config.grasp.replace(setup);
            if let Some(bufs) = ws_eval_bufs {
                retired.eval_bufs = Some(std::mem::replace(&mut core.ws_eval_bufs, bufs));
                core.tracking.install_ws_depth_spares_from_eval_bufs(&mut core.ws_eval_bufs, retired.eval_bufs.as_mut());
            }
            core.grasp_setup_revision += 1;
        }
        ConfigCandidate::ToolCommissioning { confirmed_at, .. } => {
            core.config.active_tool.commissioning_required = false;
            retired.string_a = core.tool_commissioning_confirmed_at.replace(confirmed_at);
            core.tool_commissioning_revision += 1;
        }
        ConfigCandidate::Calibration {
            calibration,
            #[cfg(feature = "policy-runtime")]
            calibration_digest,
            camera_mount,
            arm_model,
            kinematics_changed,
            next_pose_list,
            grasp_setup,
            expected_grasp_setup_revision: _,
            expected_txn_id: _,
            operator_grant: _,
            effective_floor,
            ws_eval_bufs,
        } => {
            let mut ws_changed = kinematics_changed;
            if core.config.camera_mount != camera_mount {
                ws_changed = true;
            }
            core.config.camera_mount = camera_mount;
            retired.arm_model = Some(std::mem::replace(&mut core.config.arm_model, arm_model));
            retired.calibration_file = std::mem::replace(&mut core.calibration, calibration);
            #[cfg(feature = "policy-runtime")]
            {
                retired.string_a = Some(std::mem::replace(
                    &mut core.calibration_digest,
                    calibration_digest,
                ));
            }
            retired.string_b = core.calibration_load_error.take();
            if let Some(next_poses) = next_pose_list {
                retired.pose_list = Some(std::mem::replace(&mut core.poses.list, next_poses));
            }
            if let Some(setup) = grasp_setup {
                let tilt = setup.camera_tilt_deg as f32;
                if core.config.camera_mount.tilt_deg != tilt {
                    ws_changed = true;
                }
                core.config.camera_mount.tilt_deg = tilt;
                retired.grasp_setup = core.config.grasp.replace(setup);
                core.grasp_setup_revision += 1;
            } else if let Some(g) = core.config.grasp.as_mut() {
                g.camera_tilt_deg = f64::from(core.config.camera_mount.tilt_deg);
            }
            if let Some((eff_floor, floor_src)) = effective_floor {
                core.floor_source = floor_src;
                if let Some(ws) = core.config.workspace.as_mut() {
                    if ws.floor_z_m != eff_floor {
                        ws.floor_z_m = eff_floor;
                        ws_changed = true;
                    }
                }
            }
            if let Some(bufs) = ws_eval_bufs {
                retired.eval_bufs = Some(std::mem::replace(&mut core.ws_eval_bufs, bufs));
                core.tracking.install_ws_depth_spares_from_eval_bufs(&mut core.ws_eval_bufs, retired.eval_bufs.as_mut());
            }
            if ws_changed {
                core.workspace_revision += 1;
                core.bump_motion_config_revision();
                core.retire_servo_ws_min_depths();
            }
            core.calibration_revision += 1;
            if !core.rt_executor_owned {
                core.refresh_schema_cache();
            }
        }
        ConfigCandidate::SoftwareJointZero {
            new_offsets,
            dof,
            is_hardware_motor_zero,
            zeroed_mask,
            raw_after,
            calibration,
            #[cfg(feature = "policy-runtime")]
            calibration_digest,
            next_arm_model,
            next_pose_list,
            next_gripper_stale,
            expected_gripper_calib_revision: _,
            expected_txn_id: _,
            operator_grant: _,
            effective_floor,
            ws_eval_bufs,
            reset_gripper_baseline,
            replacement_baseline,
            replacement_baseline_pending,
        } => {
            let mut ws_changed = false;
            let mut j6_changed = false;
            let n = dof.min(core.joint_zero_offsets.len()).min(crate::rt_core::mailbox::MAX_DOF);
            for i in 0..n {
                let old = core.joint_zero_offsets[i];
                let new_v = new_offsets[i];
                let d = old - new_v;
                core.joint_zero_offsets[i] = new_v;
                if is_hardware_motor_zero && (zeroed_mask & (1u64 << i)) != 0 {
                    if i == 5 {
                        j6_changed = true;
                    }
                    let pos_after = if raw_after[i].is_finite() {
                        raw_after[i] - new_v
                    } else {
                        -new_v
                    };
                    if let Some(p) = core.measured_positions.get_mut(i) {
                        *p = pos_after;
                    }
                    if let Some(p) = core.commanded_positions.get_mut(i) {
                        *p = pos_after;
                    }
                    if let Some(p) = core.target_positions.get_mut(i) {
                        *p = pos_after;
                    }
                } else if d != 0.0 {
                    if i == 5 {
                        j6_changed = true;
                    }
                    if let Some(p) = core.measured_positions.get_mut(i) {
                        *p += d;
                    }
                    if let Some(p) = core.commanded_positions.get_mut(i) {
                        *p += d;
                    }
                    if let Some(p) = core.target_positions.get_mut(i) {
                        *p += d;
                    }
                }
            }
            if let Some(ref mut d) = core.driver {
                let has_pos_limits = d
                    .with_mut(|drv| {
                        drv.joint_zero_mut().set_joint_zero_offsets(&core.joint_zero_offsets[..n]);
                        (0..n).any(|i| drv.position_limits(i).is_some())
                    })
                    .unwrap_or(false);
                if has_pos_limits {
                    let _ = core.reapply_driver_limits_bounded();
                }
            }
            retired.tracking = core.tracking.invalidate_retiring();
            if j6_changed {
                core.zero_convention = Default::default();
            }
            core.zero_check_pending = true;
            if reset_gripper_baseline && core.gripper_baseline.is_some() {
                retired.gripper_baseline =
                    std::mem::replace(&mut core.gripper_baseline, replacement_baseline);
                core.gripper_last_contact = None;
                if let Some(fresh_pending) = replacement_baseline_pending {
                    retired.gripper_baseline_pending = Some(std::mem::replace(
                        &mut core.gripper_baseline_pending,
                        fresh_pending,
                    ));
                }
                core.gripper_baseline_generation += 1;
                core.gripper_baseline_dirty = true;
            } else {
                retired.gripper_baseline = replacement_baseline;
                retired.gripper_baseline_pending = replacement_baseline_pending;
            }
            if let Some(arm_model) = next_arm_model {
                retired.arm_model = Some(std::mem::replace(&mut core.config.arm_model, arm_model));
                ws_changed = true;
            }
            retired.calibration_file = std::mem::replace(&mut core.calibration, calibration);
            #[cfg(feature = "policy-runtime")]
            {
                retired.string_a = Some(std::mem::replace(
                    &mut core.calibration_digest,
                    calibration_digest,
                ));
            }
            if let Some((next_poses, bump_rev)) = next_pose_list {
                retired.pose_list = Some(std::mem::replace(&mut core.poses.list, next_poses));
                if bump_rev {
                    core.poses.revision += 1;
                }
            }
            if let Some(stale) = next_gripper_stale {
                retired.gripper_stale = core.gripper_calib_stale.replace(stale);
                core.gripper_calib_revision += 1;
            }
            if let Some((eff_floor, floor_src)) = effective_floor {
                core.floor_source = floor_src;
                if let Some(ws) = core.config.workspace.as_mut() {
                    if ws.floor_z_m != eff_floor {
                        ws.floor_z_m = eff_floor;
                        ws_changed = true;
                    }
                }
            }
            if let Some(bufs) = ws_eval_bufs {
                retired.eval_bufs = Some(std::mem::replace(&mut core.ws_eval_bufs, bufs));
                core.tracking.install_ws_depth_spares_from_eval_bufs(&mut core.ws_eval_bufs, retired.eval_bufs.as_mut());
            }
            if ws_changed {
                core.workspace_revision += 1;
                core.bump_motion_config_revision();
                core.retire_servo_ws_min_depths();
            }
            core.calibration_revision += 1;
            if !core.rt_executor_owned {
                core.refresh_schema_cache();
            }
        }
        ConfigCandidate::MitQualification {
            calibration,
            #[cfg(feature = "policy-runtime")]
            calibration_digest,
            expected_txn_id: _,
            operator_grant: _,
        } => {
            retired.calibration_file = std::mem::replace(&mut core.calibration, calibration);
            #[cfg(feature = "policy-runtime")]
            {
                retired.string_a = Some(std::mem::replace(
                    &mut core.calibration_digest,
                    calibration_digest,
                ));
            }
            retired.string_b = core.calibration_load_error.take();
            core.calibration_revision += 1;
            if !core.rt_executor_owned {
                core.refresh_schema_cache();
            }
        }
    }
    core.recompute_active_kin_hash();
}

fn install_finish_reconcile(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    req: FinishReconcileConfig,
    retired: &mut ConfigRetiredPayloads,
) -> Result<ConfigActivated, ConfigError> {
    let FinishReconcileConfig {
        domain,
        expected_from,
        proposal,
        auth,
        candidate,
        expected_workspace_revision,
        expected_poses_revision,
        cleanup_marker_txn_id,
    } = req;
    let is_reconciling = core
        .core
        .config_held(domain)
        .is_some_and(|h| h.state == crate::rt_core::config_iface::HoldState::Reconciling);
    if !is_reconciling {
        retired.unused_candidate = Some(candidate);
        return Err(ConfigError::NotHeld);
    }
    if let Err(err) = check_config_authority_inner(core, ctx, &proposal, &auth, false, false) {
        retired.unused_candidate = Some(candidate);
        return Err(err);
    }
    let current_rev = crate::supervisor::SupervisorInner::revision(core, domain);
    if current_rev != expected_from {
        retired.unused_candidate = Some(candidate);
        return Err(ConfigError::RevisionMismatch {
            expected: expected_from,
            current: current_rev,
        });
    }
    if let Some(exp_ws) = expected_workspace_revision {
        if core.workspace_revision != exp_ws {
            retired.unused_candidate = Some(candidate);
            return Err(ConfigError::PlanStale(
                "workspace changed before configuration reconciliation completed",
            ));
        }
    }
    if let Some(exp_poses) = expected_poses_revision {
        if core.poses.revision != exp_poses {
            retired.unused_candidate = Some(candidate);
            return Err(ConfigError::PlanStale(
                "poses changed before configuration reconciliation completed",
            ));
        }
    }
    if let Err(code) = check_candidate_domain_invariants(core, ctx.now, &candidate, true) {
        retired.unused_candidate = Some(candidate);
        return Err(match code {
            "MOTION_BUSY" => ConfigError::MotionBusy {
                subject: "configuration",
                reason: "motion started before reconciliation completed",
            },
            "PLAN_STALE" => ConfigError::PlanStale("active configuration changed before reconciliation completed"),
            other => ConfigError::Reconciling(other),
        });
    }

    swap_config_candidate_in_place(core, candidate, retired);
    let cleared = crate::supervisor::SupervisorInner::finish_reconcile(core, domain);
    debug_assert!(cleared);
    if let Some(cleanup_tid) = cleanup_marker_txn_id {
        // Retain calibration transaction exclusion atomically while the retry unlinks its
        // pending commit marker so a new calibration cannot overwrite the shared marker path.
        core.calibration_busy = true;
        core.calibration_txn_id = Some(cleanup_tid);
    }
    Ok(ConfigActivated::from_core(
        core,
        crate::supervisor::SupervisorInner::revision(core, domain),
        Durability::Durable,
        ctx.now,
    ))
}

/// Zero-allocation owner-side fault latch called when bounded post-rename reconciliation
/// exhausts its retries or hits an unrecoverable authority/invariant divergence.
/// Keeps `HoldState::Reconciling` active and latches a non-recoverable fault naming the file.
pub(crate) fn install_latch_config_reconcile_fault(
    core: &mut SupervisorInner,
    domain: ConfigDomain,
    message: BoundedText<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>,
) {
    let is_reconciling = core
        .core
        .config_held(domain)
        .is_some_and(|h| h.state == crate::rt_core::config_iface::HoldState::Reconciling);
    if !is_reconciling {
        return;
    }
    core.config_reconcile_fault = Some(BoundedText::new(message.as_str()));
    let detail = crate::safety::FaultDetail::formatted(crate::safety::FaultCode::Other, |buf| {
        use std::fmt::Write;
        let _ = buf.write_str(message.as_str());
    });
    core.safety.latch(crate::safety::FaultKind::Other, detail);
}

fn install_sample_table_capture(core: &SupervisorInner) -> Result<([f32; 8], usize), ConfigError> {
    if let Err(msg) = core.check_table_capture_stillness_static() {
        return Err(ConfigError::InvalidCommand(msg));
    }
    let len = core.measured_positions.len();
    if len > 8 {
        return Err(ConfigError::Unsupported("table_z_from_tcp supports at most 8 joints"));
    }
    let mut pos = [0.0f32; 8];
    pos[..len].copy_from_slice(&core.measured_positions);
    Ok((pos, len))
}

#[allow(clippy::too_many_arguments)]
fn install_start_gravity_comp_enter(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    admission: AdmissionStamp,
    lease_holder: Option<(HolderLabel, u64)>,
    policy: Option<crate::model::GravityCompPolicy>,
    scale: Option<f32>,
    damping_kd: Option<crate::gravity_comp::GravityCompDampingInput>,
    operator: crate::auth::OperatorRequirement,
    deadline: Instant,
    client: ClientId,
    reservation: Option<crate::rt_core::reply_router::SessionTerminalReservation>,
    retired: &mut ConfigRetiredPayloads,
) -> Result<GravityCompEnterOutcome, ConfigError> {
    // Park handoff Arc off-RT before any fallible step so `armd-control` executes 0 RT frees.
    let ticket = match reservation {
        Some(res) => {
            let (t, h) = res.into_parts();
            retired.session_terminal_handoff = Some(h);
            Some(t)
        }
        None => None,
    };
    if core.is_doc_based_unqualified() {
        retired.gravity_comp_policy = policy;
        return Err(ConfigError::CalibPrecondition {
            status: 409,
            code: crate::supervisor::bench_gate::ADAPTER_UNQUALIFIED_CODE,
            message: crate::supervisor::bench_gate::ADAPTER_UNQUALIFIED_MESSAGE,
        });
    }
    if core.calibration_busy {
        retired.gravity_comp_policy = policy;
        return Err(ConfigError::CalibPrecondition {
            status: 409,
            code: "MOTION_BUSY",
            message: "a calibration apply, restore or motor zero is running",
        });
    }
    if let Some((conn, gen)) = lease_holder {
        if gen == 0 || !core.validate_lease_at(conn.as_str(), gen, ctx.now) {
            retired.gravity_comp_policy = policy;
            return Err(ConfigError::LeaseLost);
        }
    }
    if core
        .check_protected_operator_requirement(operator, ctx.now)
        .is_err()
    {
        retired.gravity_comp_policy = policy;
        return Err(ConfigError::CalibPrecondition {
            status: 403,
            code: "OPERATOR_REQUIRED",
            message: "Operator unlock is required for /api/v1/mode/gravity_comp",
        });
    }
    let admitted = match core.check_admission(admission) {
        Ok(a) => a,
        Err(e) => {
            retired.gravity_comp_policy = policy;
            return Err(match e {
                crate::safety::SafetyError::StampAlreadyConsumed => ConfigError::StampConsumed,
                crate::safety::SafetyError::LeaseLost => ConfigError::LeaseLost,
                crate::safety::SafetyError::Stopped => ConfigError::Stopped,
                crate::safety::SafetyError::EpochMismatch { .. } => ConfigError::EpochMismatch {
                    current_epoch: core.safety.epoch_id(),
                },
                crate::safety::SafetyError::EStopActive => ConfigError::CalibPrecondition {
                    status: 409,
                    code: "ESTOP_ACTIVE",
                    message: "E-stop is latched",
                },
                _ => ConfigError::Stopped,
            });
        }
    };
    match SupervisorInner::start_gravity_comp_enter_mode_switch_with_ticket_rt(
        admitted,
        policy,
        scale,
        damping_kd,
        operator,
        deadline,
        client,
        ticket,
        retired.session_terminal_handoff.as_ref(),
        ctx.now,
    ) {
        Ok(crate::gravity_comp::GravityCompEnterRtStart::AlreadyActive(unused_policy)) => {
            retired.gravity_comp_policy = unused_policy;
            Ok(GravityCompEnterOutcome::Immediate(GravityCompReply {
                active: core.gravity_comp_active(),
                epoch_id: core.safety.epoch_id(),
                is_torqued: core.is_torqued,
                safety_state: SafetyStateTag::from_state(core.safety.state()),
            }))
        }
        Ok(crate::gravity_comp::GravityCompEnterRtStart::ImmediateMock) => {
            Ok(GravityCompEnterOutcome::Immediate(GravityCompReply {
                active: core.gravity_comp_active(),
                epoch_id: core.safety.epoch_id(),
                is_torqued: core.is_torqued,
                safety_state: SafetyStateTag::from_state(core.safety.state()),
            }))
        }
        Ok(crate::gravity_comp::GravityCompEnterRtStart::StartedSession(sid)) => {
            Ok(GravityCompEnterOutcome::Session(sid))
        }
        Err((reason, unused_policy)) => {
            retired.gravity_comp_policy = unused_policy;
            Err(ConfigError::GravityCompRejected {
                code: reason.code,
                message: reason.message,
            })
        }
    }
}

fn install_gravity_comp(
    core: &mut SupervisorInner,
    ctx: &CommitCtx,
    op: GravityCompOp,
    retired: &mut ConfigRetiredPayloads,
) -> Result<GravityCompReply, ConfigError> {
    match op {
        GravityCompOp::Enter {
            admission,
            lease_holder,
            operator,
            policy,
            scale,
            damping_kd,
        } => {
            if core.is_doc_based_unqualified() {
                retired.gravity_comp_policy = policy;
                return Err(ConfigError::CalibPrecondition {
                    status: 409,
                    code: crate::supervisor::bench_gate::ADAPTER_UNQUALIFIED_CODE,
                    message: crate::supervisor::bench_gate::ADAPTER_UNQUALIFIED_MESSAGE,
                });
            }
            if core.rt_executor_owned
                && core
                    .read_driver_for_tick()
                    .is_some_and(|drv| drv.mode_switch().supports_nonblocking_mode_switch())
            {
                retired.gravity_comp_policy = policy;
                return Err(ConfigError::ExecutorCapabilityUnsupported(
                    "hardware gravity_comp entry must use StartGravityCompEnter",
                ));
            }
            if core
                .check_protected_operator_requirement(operator, ctx.now)
                .is_err()
            {
                retired.gravity_comp_policy = policy;
                return Err(ConfigError::CalibPrecondition {
                    status: 403,
                    code: "OPERATOR_REQUIRED",
                    message: "Operator unlock is required for /api/v1/mode/gravity_comp",
                });
            }
            if core.calibration_busy {
                retired.gravity_comp_policy = policy;
                return Err(ConfigError::CalibPrecondition {
                    status: 409,
                    code: "MOTION_BUSY",
                    message: "a calibration apply, restore or motor zero is running",
                });
            }
            if let Some((conn, gen)) = lease_holder {
                if gen == 0 || !core.validate_lease_at(conn.as_str(), gen, ctx.now) {
                    retired.gravity_comp_policy = policy;
                    return Err(ConfigError::LeaseLost);
                }
            }
            let use_legacy_sync_driver = !core.rt_executor_owned && core.driver.is_some();
            let admitted = match core.check_admission(admission) {
                Ok(a) => a,
                Err(e) => {
                    retired.gravity_comp_policy = policy;
                    return Err(match e {
                        crate::safety::SafetyError::StampAlreadyConsumed => ConfigError::StampConsumed,
                        crate::safety::SafetyError::LeaseLost => ConfigError::LeaseLost,
                        crate::safety::SafetyError::Stopped => ConfigError::Stopped,
                        crate::safety::SafetyError::EpochMismatch { .. } => ConfigError::EpochMismatch {
                            current_epoch: core.safety.epoch_id(),
                        },
                        _ => ConfigError::Stopped,
                    });
                }
            };
            // Legacy owner with a synchronous driver (no non-blocking ModeSwitch, e.g. SimDriver):
            // must execute synchronous `set_joint_modes` via `enter_gravity_comp` instead of
            // falling into the driverless no-op RT branch.
            if use_legacy_sync_driver {
                retired.gravity_comp_policy = policy;
                let req = crate::gravity_comp::GravityCompRequest {
                    scale,
                    damping_kd: damping_kd.map(|inp| {
                        let len = usize::from(inp.len);
                        if len == 6 {
                            inp.values.to_vec()
                        } else {
                            vec![0.0; len]
                        }
                    }),
                };
                return match SupervisorInner::enter_gravity_comp(admitted, req) {
                    Ok(()) => Ok(GravityCompReply {
                        active: core.gravity_comp_active(),
                        epoch_id: core.safety.epoch_id(),
                        is_torqued: core.is_torqued,
                        safety_state: SafetyStateTag::from_state(core.safety.state()),
                    }),
                    Err(ArmError::Rejected { code, message, .. }) => {
                        Err(ConfigError::GravityCompRejected {
                            code: BoundedText::new(&code),
                            message: BoundedText::new(&message),
                        })
                    }
                    Err(ArmError::Safety(crate::safety::SafetyError::EpochMismatch {
                        expected, ..
                    })) => Err(ConfigError::EpochMismatch {
                        current_epoch: expected,
                    }),
                    Err(ArmError::Safety(crate::safety::SafetyError::LeaseLost)) => {
                        Err(ConfigError::LeaseLost)
                    }
                    Err(ArmError::Safety(crate::safety::SafetyError::StampAlreadyConsumed)) => {
                        Err(ConfigError::StampConsumed)
                    }
                    Err(other) => Err(ConfigError::GravityCompRejected {
                        code: BoundedText::new("GRAVITY_COMP_ENTER_FAILED"),
                        message: BoundedText::new(&other.to_string()),
                    }),
                };
            }
            match SupervisorInner::enter_gravity_comp_rt(admitted, policy, scale, damping_kd) {
                Ok(unused_policy) => {
                    retired.gravity_comp_policy = unused_policy;
                    Ok(GravityCompReply {
                        active: core.gravity_comp_active(),
                        epoch_id: core.safety.epoch_id(),
                        is_torqued: core.is_torqued,
                        safety_state: SafetyStateTag::from_state(core.safety.state()),
                    })
                }
                Err((reason, unused_policy)) => {
                    retired.gravity_comp_policy = unused_policy;
                    Err(ConfigError::GravityCompRejected {
                        code: reason.code,
                        message: reason.message,
                    })
                }
            }
        }
        GravityCompOp::Exit {
            lease_holder,
            operator,
            expected_epoch,
            code,
            message,
        } => {
            if core.calibration_busy {
                return Err(ConfigError::CalibPrecondition {
                    status: 409,
                    code: "MOTION_BUSY",
                    message: "a calibration apply, restore or motor zero is running",
                });
            }
            if let Some((conn, gen)) = lease_holder {
                if gen == 0 || !core.validate_lease_at(conn.as_str(), gen, ctx.now) {
                    return Err(ConfigError::LeaseLost);
                }
            }
            if let Some(ep) = expected_epoch {
                if ep != core.safety.epoch_id() {
                    return Err(ConfigError::EpochMismatch {
                        current_epoch: core.safety.epoch_id(),
                    });
                }
            }
            if core.check_operator_requirement(operator, ctx.now).is_err() {
                return Err(ConfigError::CalibPrecondition {
                    status: 403,
                    code: "OPERATOR_REQUIRED",
                    message: "Operator unlock is required for /api/v1/mode/gravity_comp",
                });
            }
            // User-initiated drag-teach exit is refused while the measured pose is outside the
            // active workspace so the arm cannot be stranded in position mode outside the limits.
            // Safety exits (Stop, E-stop, lease loss, watchdog, faults, owner handback, shutdown)
            // bypass `GravityCompOp::Exit` and call `exit_gravity_comp_rt` /
            // `exit_gravity_comp_inner` (or E-stop hold) directly, so they are NOT blocked here.
            if core.gravity_comp.as_ref().is_some_and(|r| r.phase.floating()) {
                if let Err(outside) = core.check_user_gravity_comp_exit_workspace_rt() {
                    return Err(ConfigError::GcExitOutsideWorkspace {
                        outside_edge: outside.map(|o| o.edge),
                        outside_part_kind: outside.map_or(0, |o| o.part_kind),
                        outside_depth_bits: outside.map_or(0, |o| o.depth_m.to_bits()),
                        outside_recovery_dir: outside.map(|o| o.recovery_dir),
                    });
                }
            }
            core.exit_gravity_comp_rt(code, message);
            Ok(GravityCompReply {
                active: core.gravity_comp_active(),
                epoch_id: core.safety.epoch_id(),
                is_torqued: core.is_torqued,
                safety_state: SafetyStateTag::from_state(core.safety.state()),
            })
        }
    }
}
