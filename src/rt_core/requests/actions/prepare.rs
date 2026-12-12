use super::*;

/// Off-thread helper: stage a prepared Cartesian macro child into a [`PlanSlot`].
pub fn prepare_child_cartesian_slot(
    start: &[f32],
    path: &JointPath,
    power_scale: Option<f64>,
    child: ChildSpec,
) -> Result<PlanSlot, &'static str> {
    prepare_child_cartesian_slot_with_approach(start, path, power_scale, None, child)
}

/// Off-thread helper: stage a prepared Cartesian macro child with an optional second-leg
/// same-side approach quintic into a [`PlanSlot`].
pub fn prepare_child_cartesian_slot_with_approach(
    start: &[f32],
    path: &JointPath,
    power_scale: Option<f64>,
    approach_then: Option<StagedQuinticLeg>,
    child: ChildSpec,
) -> Result<PlanSlot, &'static str> {
    prepare_child_cartesian_slot_with_options(start, path, power_scale, approach_then, false, child)
}

/// Off-thread helper: stage a prepared Cartesian / swept-joint [`JointPath`] macro child into a
/// [`PlanSlot`], optionally enforcing owner-side J7 hold lock and exact start/quiescence gates.
pub fn prepare_child_cartesian_slot_with_options(
    start: &[f32],
    path: &JointPath,
    power_scale: Option<f64>,
    approach_then: Option<StagedQuinticLeg>,
    lock_j7_hold: bool,
    child: ChildSpec,
) -> Result<PlanSlot, &'static str> {
    if start.len() != path.dof || start.len() > MAX_DOF {
        return Err("INVALID_COMMAND");
    }
    let mut slot = PlanSlot::default();
    for (q, &s) in path.q.iter().zip(&path.s) {
        slot.path.push(&q[..path.dof], s)?;
    }
    let mut start_arr = [0.0f32; MAX_DOF];
    start_arr[..start.len()].copy_from_slice(start);
    slot.primitive = Primitive::Action(StagedAction::Cartesian {
        child: Some(child), kind: PreparedActionKind::MoveToLinear, dof: path.dof as u8,
        start: start_arr, measured_start: [0.0; MAX_DOF], has_measured_start: false,
        duration_s: path.duration, power_scale, approach_then, lock_j7_hold,
    });
    Ok(slot)
}

/// Stage a pre-certified [`PreparedQuintic`] macro child into a [`PlanSlot`] with V1 identity binding.
pub fn prepare_child_joint_slot_certified(
    snap: &ActionSnapshot, prepared: &PreparedQuintic, limits: &[JointLimit], child: ChildSpec,
    checked_joints: Option<crate::model::PlanningScope>,
) -> Result<PlanSlot, &'static str> {
    let dof = prepared.start.len();
    if dof == 0 || dof > MAX_DOF || prepared.target.len() != dof || limits.len() != dof { return Err("INVALID_COMMAND"); }
    let (mut s, mut v0, mut t, mut mv) = ([0.0f32; MAX_DOF], [0.0f32; MAX_DOF], [0.0f32; MAX_DOF], [0.0f32; MAX_DOF]);
    s[..dof].copy_from_slice(&prepared.start);
    let v0_n = prepared.v0.len().min(dof);
    v0[..v0_n].copy_from_slice(&prepared.v0[..v0_n]);
    t[..dof].copy_from_slice(&prepared.target);
    let mut requested_target = t;
    requested_target[..dof].copy_from_slice(&prepared.requested_target);
    for (i, l) in limits.iter().enumerate() { mv[i] = l.max_velocity; }
    let mut slot = PlanSlot::default();
    slot.set(Primitive::Action(StagedAction::Joint {
        child: Some(child), kind: PreparedActionKind::MoveToPose, dof: dof as u8, start: s, v0, target: t, requested_target,
        duration_s: prepared.traj.duration, max_velocity: mv, power_scale: prepared.power_scale,
        settle: true, approach_then: None, checked_joints: checked_joints.map(|c| c.mask),
    }));
    slot.static_restricted = prepared.static_restricted;
    slot.return_cert = prepared.return_cert.map(|c| c.with_identity(snap.stamp.admission.stop_gen, child.ticket.parent.0, child.ticket.child_seq));
    slot.measured_start = (prepared.measured.len() == dof).then(|| { let mut m = [0.0f32; MAX_DOF]; m[..dof].copy_from_slice(&prepared.measured); m });
    Ok(slot)
}

/// Off-thread helper: stage a prepared replay macro child into a [`PlanSlot`].
/// Always carries `plan.prepared_approach` (and its original planned `start`) directly from
/// `plan` so a caller can never substitute a different start pose than the one fitted & swept.
pub fn prepare_child_replay_slot(
    plan: &ReplayPlan,
    tool_digest: u64,
    child: ChildSpec,
) -> Result<PlanSlot, &'static str> {
    let approach = plan.prepared_approach.ok_or("INVALID_COMMAND")?;
    let dof = usize::from(approach.dof);
    if dof == 0 || dof > MAX_DOF {
        return Err("INVALID_COMMAND");
    }
    let episode = EpisodeRef::new(&plan.input.request.episode).ok_or("INVALID_COMMAND")?;
    let mut slot = PlanSlot::default();
    for (i, sample) in plan.samples.iter().enumerate() {
        slot.path.push(sample, i as f64)?;
    }
    slot.replay_approach = Some(approach);
    slot.primitive = Primitive::Action(StagedAction::Replay {
        child: Some(child),
        dof: dof as u8,
        start: approach.start,
        episode,
        speed: plan.input.request.speed as f32,
        gripper: plan.input.request.gripper,
        sample_dt: plan.sample_dt,
        duration_s: plan.duration,
        power_scale: plan.power_scale,
        approach_duration_s: approach.duration_s,
        approach_power_scale: approach.power_scale,
        tool_digest,
    });
    slot.static_restricted = plan.input.static_restricted;
    Ok(slot)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn fit_quintic_power_off_lock(
    traj: crate::trajectory::MultiJointQuinticTrajectory,
    start: &[f32],
    v0: &[f32],
    target: &[f32],
    limits: &[JointLimit],
    budget: Option<&PowerBudget>,
    arm: &crate::chain::ArmModel,
    strict_lowering: bool,
) -> Result<(crate::trajectory::MultiJointQuinticTrajectory, Option<f64>), ArmError> {
    crate::power::power_fit_quintic_with(
        budget,
        arm,
        arm.arm_dof(),
        traj,
        start,
        v0,
        target,
        limits,
        true,
        strict_lowering,
    )
}

pub(super) fn workspace_samples_and_check_off_lock(
    traj: &crate::trajectory::MultiJointQuinticTrajectory, _start: &[f32], measured: Option<&[f32]>,
    ws: &WorkspacePolicy, cam: &crate::model::CameraMount, arm: &crate::chain::ArmModel, tcp_offset: [f64; 3],
) -> Result<Vec<Vec<f32>>, ArmError> {
    let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(arm, ws, cam, tcp_offset);
    eval.certify_quintic_from_measured(measured, traj, 0, 0, "sweep").map_err(|f| {
        if f.return_witness.is_some() { crate::chain::workspace_failure_to_detailed_arm_error(&f, None) } else { SafetyError::from_workspace(f).into() }
    })?;
    Ok(SupervisorInner::trajectory_samples(traj))
}

pub(crate) fn check_quintic_workspace_off_lock(
    traj: &crate::trajectory::MultiJointQuinticTrajectory,
    start: &[f32],
    ws: &WorkspacePolicy,
    cam: &crate::model::CameraMount,
    arm: &crate::chain::ArmModel,
    tcp_offset: [f64; 3],
) -> Result<(), ArmError> {
    workspace_samples_and_check_off_lock(traj, start, None, ws, cam, arm, tcp_offset).map(|_| ())
}

pub(crate) fn check_quintic_workspace_from_measured_off_lock(
    traj: &crate::trajectory::MultiJointQuinticTrajectory,
    start: &[f32],
    measured: Option<&[f32]>,
    ws: &WorkspacePolicy,
    cam: &crate::model::CameraMount,
    arm: &crate::chain::ArmModel,
    tcp_offset: [f64; 3],
) -> Result<(), ArmError> {
    workspace_samples_and_check_off_lock(traj, start, measured, ws, cam, arm, tcp_offset).map(|_| ())
}

pub(crate) fn build_prepared_quintic_off_lock(
    snap: &ActionSnapshot,
    target: &[f32],
    limits: &[JointLimit],
    scope: Option<crate::model::PlanningScope>,
) -> Result<PreparedQuintic, ArmError> {
    let cfg = &snap.env.config;
    for (p, l) in target.iter().zip(&cfg.limits) {
        if !p.is_finite() {
            return Err(SafetyError::InvalidValue.into());
        }
        if *p < l.min_position || *p > l.max_position {
            return Err(SafetyError::SoftLimitExceeded {
                joint: l.name.clone(),
                value: *p,
                min: l.min_position,
                max: l.max_position,
            }
            .into());
        }
    }
    let requested_target = target.to_vec();
    let mut effective_target = requested_target.clone();
    if snap.executor {
        crate::rt_core::requests::motion::filter_hold_targets(snap.torque_hold, snap.power_hold, &mut effective_target);
    }
    let target = effective_target.as_slice();
    if let Some(sc) = scope {
        motion::check_start_planning_limits_f32(&snap.commanded_positions, &cfg.limits, sc, Some(0.0))?;
        motion::check_planning_limits_f32(target, &cfg.limits, sc, None)?;
    }
    let zero_v = vec![0.0f32; cfg.dof];
    let traj = TrajectoryPlanner::plan(
        &snap.commanded_positions,
        &snap.commanded_velocities,
        target,
        &zero_v,
        None,
        limits,
    )?;
    let (traj, power_scale) = fit_quintic_power_off_lock(
        traj,
        &snap.commanded_positions,
        &snap.commanded_velocities,
        target,
        limits,
        snap.env.power_budget.as_ref(),
        &cfg.arm_model,
        snap.owner.static_restricted,
    )?;
    if let Some(sc) = scope {
        motion::check_quintic_planning_limits(&traj, &cfg.limits, sc)?;
    }
    let return_cert = if let Some(ws) = snap.env.workspace_policy.as_ref() {
        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
        Some(eval.certify_quintic_from_measured(Some(&snap.measured_positions), &traj, snap.env.workspace_revision, snap.stamp.admission.estop_epoch, "sweep").map_err(|f| {
            if f.return_witness.is_some() { crate::chain::workspace_failure_to_detailed_arm_error(&f, None) } else { SafetyError::from_workspace(f).into() }
        })?.with_identity(snap.stamp.admission.stop_gen, 0, 0))
    } else { None };
    Ok(PreparedQuintic {
        start: snap.commanded_positions.clone(), measured: snap.measured_positions.clone(), v0: snap.commanded_velocities.clone(),
        target: effective_target, requested_target, limits: limits.to_vec(), workspace_revision: snap.env.workspace_revision, tcp_offset: cfg.tcp_offset,
        power: snap.env.power_budget.clone(), static_restricted: snap.owner.static_restricted, checked_workspace: snap.env.workspace_policy.is_some(),
        return_cert, traj, power_scale,
    })
}

/// **Single off-thread joint motion planner** (shared by `move_to_pose` and `move_to`/`move_relative`
/// `path: "joint"` across BOTH Legacy and RT Executor owners): resolves and validates both legs
/// when same-side backlash approach applies, or falls back cleanly to a validated direct quintic.
#[allow(clippy::type_complexity)]
pub(super) fn prepare_joint_motion_off_lock(
    snap: &ActionSnapshot,
    target: &[f32],
    limits: &[JointLimit],
    approach_use: &str,
    request: backlash::Request,
    scope: Option<crate::model::PlanningScope>,
) -> Result<(PreparedQuintic, Option<PreparedApproachLeg>, Option<backlash::Outcome>, f64), ArmError> {
    let cfg = &snap.env.config;
    let approach_plan = if approach_use.is_empty() {
        Err(None)
    } else {
        snap.env.approach_plan(approach_use, request)
    };
    let direct_fallback = |reason: Option<String>| -> Result<_, ArmError> {
        let pq = build_prepared_quintic_off_lock(snap, target, limits, scope)?;
        let dur = pq.traj.duration;
        Ok((pq, None, reason.map(backlash::Outcome::direct), dur))
    };
    let plan = match approach_plan {
        Ok(p) => p,
        Err(None) => return direct_fallback(None),
        Err(Some(r)) => return direct_fallback(Some(r.to_string())),
    };
    if snap.owner.torque_or_power_hold {
        return direct_fallback(Some("segment: a torque or power hold is in force".into()));
    }
    let delta = plan.policy.delta_rad();
    let (pre, signs) = match backlash::pre_target_scoped(target, &plan.joints, delta, &cfg.limits, scope) {
        Ok(x) => x,
        Err(r) => return direct_fallback(Some(format!("pre_target: {r}"))),
    };
    let mut seg_limits = plan.seg_limits.clone();
    for (seg, lim) in seg_limits.iter_mut().zip(limits) {
        seg.max_velocity = seg.max_velocity.min(lim.max_velocity);
    }
    let (seg, seg_scale, _) = match validate_approach_segment_off_lock(
        &pre,
        target,
        &seg_limits,
        &cfg.limits,
        scope,
        snap.env.workspace_policy.as_ref(),
        &cfg.camera_mount,
        &cfg.arm_model,
        cfg.tcp_offset,
        snap.env.power_budget.as_ref(),
        snap.owner.static_restricted,
        cfg.active_tool.commissioning_required,
        None,
    ) {
        Ok(x) => x,
        Err(r) => return direct_fallback(Some(r)),
    };
    let leg1 = match build_prepared_quintic_off_lock(snap, &pre, limits, scope) {
        Ok(pq) => pq,
        Err(e) => return direct_fallback(Some(format!("pre_target: {}", arm_err_code_str(e)))),
    };
    let dof = target.len();
    let mut target_arr = [0.0f32; MAX_DOF];
    target_arr[..dof].copy_from_slice(target);
    let staged = StagedQuinticLeg {
        target: target_arr,
        duration_s: seg.duration,
        power_scale: seg_scale,
    };
    let total_dur = leg1.traj.duration + seg.duration;
    let outcome = backlash::Outcome::same_side(&signs, plan.arm_dof, Vec::new());
    Ok((
        leg1,
        Some(PreparedApproachLeg {
            seg,
            target: target.to_vec(),
            power_scale: seg_scale,
            staged,
        }),
        Some(outcome),
        total_dur,
    ))
}
