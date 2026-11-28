//! Workspace policy checks, conservative keep-out sweeps, and bounded RT evaluators.

#[allow(unused_imports)]
use super::*;

/// Maximum per-joint drift (rad) between the certified off-thread planning snapshot's
/// `measured_positions` and the live `measured_positions` at install time before returning
/// `PLAN_STALE`.
///
/// Observed encoder noise floors on supported hardware:
/// - B601-DM (Damiao CAN): ~0.3 mrad (~1 encoder count)
/// - SO-ARM101 (Feetech STS3215, 4096 CPR): ~1.5 mrad (~1 encoder count)
///
/// Within `MEASURED_START_DRIFT_TOL_RAD` (20 mrad), install-time certification re-runs the
/// terminal workspace rule against the live measured pose and the plan's endpoint using bounded
/// zero-alloc FK so ordinary stationary encoder jitter is admitted while any inward drift that
/// leaves the endpoint deeper than the live start is refused (`WORKSPACE_VIOLATION`).
pub const MEASURED_START_DRIFT_TOL_RAD: f32 = 0.020;

/// Outcome of install-time measured-start drift and terminal-progress verification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeasuredStartFenceErr {
    /// Live measured feedback drifted more than [`MEASURED_START_DRIFT_TOL_RAD`] (or was
    /// non-finite / wrong DOF) since off-thread preparation; caller must replan.
    PlanStale,
    /// Drift stayed within [`MEASURED_START_DRIFT_TOL_RAD`], but the plan's endpoint no longer
    /// satisfies the terminal workspace rule against the live measured pose (or RT scratch was
    /// undersized); the structured witness is stored in `SupervisorInner::workspace_violation`.
    WorkspaceViolation,
}

/// [`SupervisorInner::keepout_sweep`] with an explicit arm model (planning outside the lock).
pub fn keepout_sweep_with(
    model: &crate::chain::ArmModel,
    ws: &crate::model::WorkspacePolicy,
    cam: &crate::model::CameraMount,
    at: &dyn Fn(f64) -> Vec<f32>,
    travel: &dyn Fn(f64, f64) -> Vec<f64>,
    knots: &[f64],
    budget: usize,
) -> Result<Vec<Vec<f32>>, SafetyError> {
    keepout_sweep_with_tcp_tol(model, ws, cam, [0.0; 3], crate::kinematics::WORKSPACE_EPS, at, travel, knots, budget)
}

#[allow(clippy::too_many_arguments)]
/// The commanded joints `start` with the arm joints replaced by `q` (gripper and extra joints kept).
pub(crate) fn joint_goal_target_from(start: &[f32], q: &[f64; 6], arm_dof: usize, gripper_idx: Option<usize>) -> Vec<f32> {
    let mut target = start.to_vec();
    for (i, t) in target.iter_mut().enumerate().take(arm_dof.min(6)) {
        if Some(i) != gripper_idx { *t = q[i] as f32; }
    }
    target
}

/// Supervisor state a `path: "joint"` quintic is planned from ([`SupervisorInner::joint_goal_snapshot`]).
#[derive(Debug, Clone)]
pub struct JointGoalSnapshot {
    pub start: Vec<f32>,
    pub measured: Vec<f32>,
    pub v0: Vec<f32>,
    pub limits: Vec<crate::model::JointLimit>,
    pub arm_dof: usize,
    pub gripper_index: Option<usize>,
}

/// A joint quintic planned, power-fitted and workspace-checked without the supervisor lock
/// ([`prepare_quintic`]), with the inputs it was made from.
#[derive(Debug, Clone)]
pub struct PreparedQuintic {
    pub(crate) start: Vec<f32>,
    pub(crate) measured: Vec<f32>,
    pub(crate) v0: Vec<f32>,
    pub(crate) target: Vec<f32>,
    pub(crate) limits: Vec<crate::model::JointLimit>,
    pub(crate) workspace_revision: u64,
    pub(crate) tcp_offset: [f64; 3],
    pub(crate) power: Option<crate::power::PowerBudget>,
    pub(crate) static_restricted: bool,
    pub(crate) checked_workspace: bool,
    pub(crate) return_cert: Option<crate::chain::ReturnCertificate>,
    pub(crate) traj: MultiJointQuinticTrajectory,
    pub(crate) power_scale: Option<f64>,
}

/// The work of [`SupervisorInner::start_quintic`] that needs no lock, for the joints `q`:
/// quintic, power fit and continuous workspace certificate, from `input` and `snap`.
pub fn prepare_quintic(input: &PlanInput, snap: &JointGoalSnapshot, q: &[f64; 6]) -> Option<PreparedQuintic> {
    let target = joint_goal_target_from(&snap.start, q, snap.arm_dof, snap.gripper_index);
    let zeros = vec![0.0; target.len()];
    let traj = TrajectoryPlanner::plan(&snap.start, &snap.v0, &target, &zeros, None, &snap.limits).ok()?;
    let (traj, power_scale) = crate::power::power_fit_quintic_with(
        input.power.as_ref(), &input.arm, input.arm.arm_dof(), traj, &snap.start, &snap.v0, &target, &snap.limits, true, input.static_restricted).ok()?;
    let return_cert = if let Some(ws) = input.ws.as_ref() {
        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(&input.arm, ws, &input.cam, input.tcp_offset);
        Some(eval.certify_quintic_from_measured(Some(&snap.measured), &traj, input.workspace_revision, input.epoch, "plan").ok()?)
    } else {
        None
    };
    Some(PreparedQuintic {
        start: snap.start.clone(),
        measured: snap.measured.clone(),
        v0: snap.v0.clone(),
        target,
        limits: snap.limits.clone(),
        workspace_revision: input.workspace_revision,
        tcp_offset: input.tcp_offset,
        power: input.power.clone(),
        static_restricted: input.static_restricted,
        checked_workspace: input.ws.is_some(),
        return_cert,
        traj,
        power_scale,
    })
}

impl SupervisorInner {
    /// Formats a concise signed joint displacement label for half-jog advice (e.g. `J2 -0.05 rad`).
    pub(crate) fn format_joint_advice_label(delta: &[f32]) -> String {
        let mut parts = Vec::new();
        for (i, &d) in delta.iter().enumerate() {
            if d.abs() >= 1e-4 {
                parts.push(format!("J{} {:+.3} rad", i + 1, d));
            }
        }
        if parts.is_empty() { "shorter joint jog".into() } else { parts.join(", ") }
    }

    /// Formats a concise signed Cartesian displacement label for half-jog advice (e.g. `X -25 mm`).
    pub(crate) fn format_cartesian_advice_label(dp: [f64; 3], drpy: Option<[f64; 3]>) -> String {
        let mut parts = Vec::new();
        for (ax, name) in ["X", "Y", "Z"].iter().enumerate() {
            if dp[ax].abs() >= 1e-4 {
                parts.push(format!("{name} {:+.1} mm", dp[ax] * 1000.0));
            }
        }
        if let Some(r) = drpy {
            for (ax, name) in ["Rx", "Ry", "Rz"].iter().enumerate() {
                if r[ax].abs() >= 1e-4 {
                    parts.push(format!("{name} {:+.1} deg", r[ax].to_degrees()));
                }
            }
        }
        if parts.is_empty() { "shorter move".into() } else { parts.join(", ") }
    }

    /// Certifies a Cartesian [`JointPath`] off-thread and returns its [`ReturnCertificate`].
    pub(crate) fn certify_cartesian_path_off_lock(
        input: &PlanInput,
        measured: Option<&[f32]>,
        path: &crate::motion::JointPath,
        phase: &'static str,
    ) -> Result<Option<crate::chain::ReturnCertificate>, (f64, crate::chain::WorkspaceFailure)> {
        let Some(ws) = input.ws.as_ref() else { return Ok(None); };
        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(&input.arm, ws, &input.cam, input.tcp_offset);
        eval.certify_cartesian_path_from_measured(measured, &path.q, path.dof, input.workspace_revision, input.epoch, phase)
            .map(Some)
    }

    /// Builds the single half-displacement Cartesian candidate for an unverified `move_relative`.
    pub(crate) fn half_relative_goal(
        input: &PlanInput,
        spec: &crate::motion::GoalSpec,
    ) -> Option<(crate::kinematics::Pose, [f64; 3], Option<[f64; 3]>)> {
        let inner = match spec {
            crate::motion::GoalSpec::YawOutward(b) => b.as_ref(),
            other => other,
        };
        let crate::motion::GoalSpec::Relative { frame, d, dyaw, dpitch, droll, level, auto_yaw } = *inner else {
            return None;
        };
        let hd = [0.5 * d[0], 0.5 * d[1], 0.5 * d[2]];
        let (hr, hp, hy) = (0.5 * droll, 0.5 * dpitch, 0.5 * dyaw);
        let half_inner = crate::motion::GoalSpec::Relative {
            frame, d: hd, dyaw: hy, dpitch: hp, droll: hr, level, auto_yaw,
        };
        let half_spec = match spec {
            crate::motion::GoalSpec::YawOutward(_) => crate::motion::GoalSpec::YawOutward(Box::new(half_inner)),
            _ => half_inner,
        };
        let (goal, _) = crate::motion::resolve_goal_opts(input, &half_spec);
        let has_rot = hr.abs() >= 1e-6 || hp.abs() >= 1e-6 || hy.abs() >= 1e-6;
        Some((goal, hd, has_rot.then_some([hr, hp, hy])))
    }

    /// Attaches optional signed Cartesian half-displacement advice to a `return_unverified`
    /// `move_relative` (`path: "joint"`) refusal when the single half-step candidate certifies.
    pub(crate) fn attach_relative_joint_advice_off_lock(
        input: &PlanInput,
        spec: &crate::motion::GoalSpec,
        opts: crate::motion::PathOpts,
        seeds: &[[f64; 6]],
        jsnap: &JointGoalSnapshot,
        err: crate::ArmError,
        try_half: impl FnOnce(&[f32]) -> bool,
    ) -> crate::ArmError {
        let crate::ArmError::Detailed { status, code, message, mut details } = err else { return err; };
        if code == "WORKSPACE_VIOLATION" && details.get("return_unverified") == Some(&serde_json::Value::Bool(true)) {
            if let Some((hg, hdp, hdr)) = Self::half_relative_goal(input, spec) {
                if let Ok(hq) = crate::motion::solve_goal_joints(input, &hg, opts, seeds) {
                    let ht = joint_goal_target_from(&jsnap.start, &hq, jsnap.arm_dof, jsnap.gripper_index);
                    if try_half(&ht) {
                        let adv = crate::chain::ReturnAdvice::Cartesian {
                            delta_m: hdp, delta_rpy_rad: hdr, label: Self::format_cartesian_advice_label(hdp, hdr),
                        };
                        if let Ok(v) = serde_json::to_value(&adv) {
                            if let Some(o) = details.as_object_mut() { o.insert("advice".into(), v); }
                        }
                    }
                }
            }
        }
        crate::ArmError::Detailed { status, code, message, details }
    }

    /// Plans and continuously certifies a straight Cartesian move off-thread; on an unverified
    /// `move_relative` (`half_relative = Some(...)`), attempts a single half-displacement candidate
    /// through the same planner and attaches optional [`ReturnAdvice::Cartesian`] if certified.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan_cartesian_certified_off_lock(
        input: &PlanInput,
        measured: Option<&[f32]>,
        goal: crate::kinematics::Pose,
        speed: crate::motion::Speed,
        opts: crate::motion::PathOpts,
        half_relative: Option<(crate::kinematics::Pose, [f64; 3], Option<[f64; 3]>)>,
    ) -> Result<(crate::motion::JointPath, Option<crate::chain::ReturnCertificate>), (crate::ArmError, bool)> {
        match crate::motion::plan_cartesian_opts_from_measured(input, measured, goal, speed, opts) {
            Ok(path) => match Self::certify_cartesian_path_off_lock(input, measured, &path, "plan") {
                Ok(cert) => Ok((path, cert)),
                Err((s_frac, wf)) => Err((crate::chain::workspace_certificate::workspace_failure_to_detailed_arm_error_with_s(&wf, Some(s_frac), None), false)),
            },
            Err(err) => {
                if let crate::motion::MotionError::WorkspaceViolation { ref detail, .. } = err {
                    if let Some(ws) = input.ws.as_ref() {
                        let is_unverified = detail.reason.as_deref().is_some_and(|r| r.starts_with("return path unverified"));
                        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(&input.arm, ws, &input.cam, input.tcp_offset);
                        let start_outside = measured.and_then(|m| {
                            let mut c = eval.alloc_buf();
                            eval.eval_into(m, &mut c, "plan").ok()?;
                            let md = eval.init_min_depths(&c);
                            Some(crate::chain::WorkspaceEvaluator::any_outside(md.as_slice()))
                        }).unwrap_or(false);
                        if start_outside || is_unverified {
                            let mut no_ws = input.clone();
                            no_ws.ws = None;
                            if let Ok(raw_path) = crate::motion::plan_cartesian_opts_from_measured(&no_ws, measured, goal, speed, opts) {
                                if let Err((s_frac, wf)) = Self::certify_cartesian_path_off_lock(input, measured, &raw_path, "plan") {
                                    let advice = if wf.return_witness.is_some_and(|w| w.kind == crate::chain::ReturnWitnessKind::ReturnUnverified) {
                                        half_relative.and_then(|(half_goal, half_dp, half_drpy)| {
                                            let hp = crate::motion::plan_cartesian_opts_from_measured(input, measured, half_goal, speed, opts).ok()?;
                                            Self::certify_cartesian_path_off_lock(input, measured, &hp, "plan").ok()?;
                                            Some(crate::chain::ReturnAdvice::Cartesian {
                                                delta_m: half_dp,
                                                delta_rpy_rad: half_drpy,
                                                label: Self::format_cartesian_advice_label(half_dp, half_drpy),
                                            })
                                        })
                                    } else {
                                        None
                                    };
                                    return Err((crate::chain::workspace_certificate::workspace_failure_to_detailed_arm_error_with_s(&wf, Some(s_frac), advice.as_ref()), false));
                                }
                            }
                        }
                    }
                }
                let is_flip = matches!(err, crate::motion::MotionError::IkBranchFlip { .. });
                Err((crate::ArmError::from(err), is_flip))
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn keepout_sweep_with_tcp_tol(
    model: &crate::chain::ArmModel,
    ws: &crate::model::WorkspacePolicy,
    cam: &crate::model::CameraMount,
    tcp_offset: [f64; 3],
    escape_tol: f64,
    at: &dyn Fn(f64) -> Vec<f32>,
    travel: &dyn Fn(f64, f64) -> Vec<f64>,
    knots: &[f64],
    budget: usize,
) -> Result<Vec<Vec<f32>>, SafetyError> {
    keepout_sweep_with_tcp_measured(model, ws, cam, tcp_offset, escape_tol, None, at, travel, knots, budget)
}

#[allow(clippy::too_many_arguments)]
pub fn keepout_sweep_with_tcp_measured(
    model: &crate::chain::ArmModel,
    ws: &crate::model::WorkspacePolicy,
    cam: &crate::model::CameraMount,
    tcp_offset: [f64; 3],
    escape_tol: f64,
    measured: Option<&[f32]>,
    at: &dyn Fn(f64) -> Vec<f32>,
    travel: &dyn Fn(f64, f64) -> Vec<f64>,
    knots: &[f64],
    budget: usize,
) -> Result<Vec<Vec<f32>>, SafetyError> {
    crate::chain::WorkspaceEvaluator::new_with_tcp(model, ws, cam, tcp_offset)
        .with_escape_tol(escape_tol)
        .sweep_knots_from_measured(measured, at, travel, knots, budget, "sweep")
        .map_err(SafetyError::from_workspace)
}

/// Workspace rule of [`SupervisorInner::check_workspace_path`] with an explicit arm model:
/// reject a sample that worsens or newly intrudes on any `(geometry_id, constraint_id)`
/// relative to `start` (per-constraint monotonic escape + terminal return rule).
pub fn check_path_with<'a>(
    model: &crate::chain::ArmModel,
    ws: &crate::model::WorkspacePolicy,
    cam: &crate::model::CameraMount,
    start: &[f32],
    samples: impl IntoIterator<Item = &'a [f32]>,
) -> Result<(), SafetyError> {
    check_path_with_tcp_measured(model, ws, cam, [0.0; 3], crate::kinematics::WORKSPACE_EPS, None, start, samples)
}

pub fn check_path_with_tcp_tol<'a>(
    model: &crate::chain::ArmModel,
    ws: &crate::model::WorkspacePolicy,
    cam: &crate::model::CameraMount,
    tcp_offset: [f64; 3],
    escape_tol: f64,
    start: &[f32],
    samples: impl IntoIterator<Item = &'a [f32]>,
) -> Result<(), SafetyError> {
    check_path_with_tcp_measured(model, ws, cam, tcp_offset, escape_tol, None, start, samples)
}

#[allow(clippy::too_many_arguments)]
pub fn check_path_with_tcp_measured<'a>(
    model: &crate::chain::ArmModel,
    ws: &crate::model::WorkspacePolicy,
    cam: &crate::model::CameraMount,
    tcp_offset: [f64; 3],
    escape_tol: f64,
    measured: Option<&[f32]>,
    start: &[f32],
    samples: impl IntoIterator<Item = &'a [f32]>,
) -> Result<(), SafetyError> {
    let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(model, ws, cam, tcp_offset)
        .with_escape_tol(escape_tol);
    let (start_depths, mut min_depths, start_outside, mut clr, mut has_samples) =
        if let Some(m) = crate::chain::WorkspaceEvaluator::valid_distinct_measured(measured, start) {
            let mut cm = eval.alloc_buf();
            eval.eval_into(m, &mut cm, "plan").map_err(SafetyError::from_workspace)?;
            let sd = eval.init_min_depths(&cm);
            let mut md = sd.clone();
            let so = crate::chain::WorkspaceEvaluator::any_outside(sd.as_slice());
            let mut rem = MAX_KEEPOUT_EVALS_PER_PLAN;
            let c_start = eval
                .sweep_linear_step_with_start_outside(
                    m, start, &cm, &mut md, &mut rem, MAX_KEEPOUT_EVALS_PER_PLAN, "plan", "sweep", so,
                )
                .map_err(|(_, f)| SafetyError::from_workspace(f))?;
            (sd, md, so, c_start, true)
        } else {
            let mut c0 = eval.alloc_buf();
            eval.eval_into(start, &mut c0, "plan").map_err(SafetyError::from_workspace)?;
            let sd = eval.init_min_depths(&c0);
            let so = crate::chain::WorkspaceEvaluator::any_outside(sd.as_slice());
            let clr = eval.alloc_buf();
            (sd.clone(), sd, so, clr, false)
        };
    for q in samples {
        eval.eval_into(q, &mut clr, "plan").map_err(SafetyError::from_workspace)?;
        eval.check_and_advance_with_start_outside(&clr, &mut min_depths, "plan", start_outside)
            .map_err(SafetyError::from_workspace)?;
        has_samples = true;
    }
    if has_samples {
        eval.check_terminal_progress(start_depths.as_slice(), clr.as_slice(), "plan")
            .map_err(SafetyError::from_workspace)?;
    }
    Ok(())
}

fn describe_workspace_slot_bounded(
    eval: &crate::chain::WorkspaceEvaluator<'_>,
    ws: &crate::model::WorkspacePolicy,
    cam: &crate::model::CameraMount,
    tcp_offset: [f64; 3],
    slot: usize,
    clr: f64,
) -> crate::safety::WorkspaceSupportViolation {
    use crate::kinematics as k;
    use crate::safety::{BoundedText, WorkspaceSupportViolation as W};
    use core::fmt::Write as _;

    let depth = -clr;
    if slot >= eval.self_collision_slot_start {
        let pi = slot - eval.self_collision_slot_start;
        let (id_a, id_b) = ws.self_collision_pairs.get(pi).map_or(("?", "?"), |[a, b]| (a.as_str(), b.as_str()));
        let (mut cid, mut gid, mut limit) = (BoundedText::empty(), BoundedText::empty(), BoundedText::empty());
        let _ = write!(&mut cid, "self_collision:{id_a}:{id_b}");
        let _ = write!(&mut gid, "capsule:{id_a}");
        let _ = write!(&mut limit, "self_collision '{id_a}' vs '{id_b}'");
        let ia = ws.link_capsules.iter().position(|c| c.id == id_a);
        let ib = ws.link_capsules.iter().position(|c| c.id == id_b);
        let point = match (ia, ib) { (Some(a), Some(b)) if a != b => eval.num_end_pts + a, _ => 0 };
        let bound = f64::from(ws.self_collision_min_clearance_m);
        return W::Constraint { limit, point, cid, gid, depth, value: bound + clr, bound };
    }
    if eval.has_reach && slot >= eval.num_geoms * eval.slots_per_geom {
        let reach_idx = slot - eval.num_geoms * eval.slots_per_geom;
        let bound = f64::from(ws.max_reach_m.unwrap_or(0.0));
        let (point, gid) = if reach_idx == 0 {
            (0, BoundedText::new("end_origin"))
        } else {
            let tcp_f32 = tcp_offset.map(|v| v as f32);
            let pt = ws.check_points_end_m.iter()
                .position(|c| (c[0] - tcp_f32[0]).abs() <= 1e-6 && (c[1] - tcp_f32[1]).abs() <= 1e-6 && (c[2] - tcp_f32[2]).abs() <= 1e-6)
                .map_or(0, |i| i + 1);
            (pt, BoundedText::new("tcp_origin"))
        };
        return W::Constraint { limit: BoundedText::new("reach"), point, cid: BoundedText::new("max_reach"), gid, depth, value: bound - clr, bound };
    }
    let (gi, ci) = (slot / eval.slots_per_geom, slot % eval.slots_per_geom);
    let mut gid = BoundedText::empty();
    if gi == 0 {
        gid.push_str("end_origin");
    } else if gi < eval.num_end_pts {
        if cam.offset_m.is_some() && gi + 1 == eval.num_end_pts { gid.push_str("camera_mount"); }
        else { let _ = write!(&mut gid, "end_point:{gi}"); }
    } else {
        let _ = write!(&mut gid, "capsule:{}", ws.link_capsules[gi - eval.num_end_pts].id);
    }
    let (mut limit, mut cid) = (BoundedText::empty(), BoundedText::empty());
    let (value, bound) = if ci == 0 {
        limit.push_str("floor"); cid.push_str("floor_z");
        let b = f64::from(ws.floor_z_m); (b + clr, b)
    } else if ci <= 3 {
        let ax = ci - 1;
        limit.push_str(k::BOX_LIMITS[ax][0]); cid.push_str(k::BOX_CONSTRAINT_IDS[ax][0]);
        let b = f64::from(ws.box_min_m[ax]); (b + clr, b)
    } else if ci <= 6 {
        let ax = ci - 4;
        limit.push_str(k::BOX_LIMITS[ax][1]); cid.push_str(k::BOX_CONSTRAINT_IDS[ax][1]);
        let b = f64::from(ws.box_max_m[ax]); (b - clr, b)
    } else {
        let name = ws.keepout_boxes.get(ci - 7).map_or("?", |b| b.name.as_str());
        let _ = write!(&mut limit, "keepout '{name}'"); let _ = write!(&mut cid, "keepout:{name}");
        (depth, 0.0)
    };
    W::Constraint { limit, point: gi, cid, gid, depth, value, bound }
}

impl SupervisorInner {
    #[allow(clippy::too_many_arguments)]
    pub fn keepout_sweep_with_tcp_measured(
        model: &crate::chain::ArmModel,
        ws: &crate::model::WorkspacePolicy,
        cam: &crate::model::CameraMount,
        tcp_offset: [f64; 3],
        escape_tol: f64,
        measured: Option<&[f32]>,
        at: &dyn Fn(f64) -> Vec<f32>,
        travel: &dyn Fn(f64, f64) -> Vec<f64>,
        knots: &[f64],
        budget: usize,
    ) -> Result<Vec<Vec<f32>>, SafetyError> {
        keepout_sweep_with_tcp_measured(model, ws, cam, tcp_offset, escape_tol, measured, at, travel, knots, budget)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn check_path_with_tcp_measured<'a>(
        model: &crate::chain::ArmModel,
        ws: &crate::model::WorkspacePolicy,
        cam: &crate::model::CameraMount,
        tcp_offset: [f64; 3],
        escape_tol: f64,
        measured: Option<&[f32]>,
        start: &[f32],
        samples: impl IntoIterator<Item = &'a [f32]>,
    ) -> Result<(), SafetyError> {
        check_path_with_tcp_measured(model, ws, cam, tcp_offset, escape_tol, measured, start, samples)
    }

    /// Clears `self.workspace_violation`, recycling its preallocated detail into
    /// `self.workspace_violation_spare` (0 alloc / 0 free on `armd-control`).
    pub fn clear_workspace_violation_rt(&mut self) {
        if let Some(old) = self.workspace_violation.take() {
            if self.workspace_violation_spare.is_none() {
                self.workspace_violation_spare = Some(old);
            }
        }
    }

    /// Clears `self.servo_ws_min_depths`, recycling any heap `SlotBuf` back into
    /// `self.ws_eval_bufs.min_depths_spare` so `armd-control` never frees it.
    /// Retains running minima while still torqued, operational, and outside the workspace at
    /// the same `workspace_revision` so settled/idle stream frames cannot ratchet deeper.
    pub(crate) fn clear_servo_ws_min_depths_rt(&mut self) {
        if let Some((rev, ref buf)) = self.servo_ws_min_depths {
            let arm_motion = self.active_trajectory.as_ref().is_some_and(|t| {
                !matches!(t.reference, crate::motion::Reference::Gripper(_))
            });
            if rev == self.workspace_revision
                && self.is_torqued
                && self.safety.state().is_operational()
                && !arm_motion
                && crate::chain::WorkspaceEvaluator::any_outside(buf.as_slice())
            {
                return;
            }
        }
        self.force_clear_servo_ws_min_depths_rt();
    }

    /// Unconditionally clears and recycles `self.servo_ws_min_depths` (used when installing a
    /// planned motion, disabling/faulting, or resetting workspace configuration).
    pub(crate) fn force_clear_servo_ws_min_depths_rt(&mut self) {
        if let Some((_, old)) = self.servo_ws_min_depths.take() {
            if old.is_heap() {
                if self.ws_eval_bufs.min_depths_spare.is_none() {
                    self.ws_eval_bufs.min_depths_spare = Some(old);
                } else {
                    self.push_retired_stop(crate::rt_core::urgent::RetiredStopPayloads {
                        servo_ws_min_depths: Some((0, old)),
                        ..Default::default()
                    });
                }
            }
        }
    }

    /// Pre-sizes `ws_eval_bufs` (including overflow slot and capsule buffers for workspaces
    /// exceeding 256 slots) off the RT thread so RT checks allocate zero heap memory.
    pub fn prepare_workspace_eval_bufs(&mut self) {
        let mut bufs = std::mem::take(&mut self.ws_eval_bufs);
        if let Some((ws, cam)) = self.workspace_policy() {
            bufs.prepare_for(&self.config.arm_model, ws, cam, self.config.tcp_offset);
        }
        self.tracking.install_ws_depth_spares_from_eval_bufs(&mut bufs, None);
        self.ws_eval_bufs = bufs;
        // Single-buffer workspace spare invariant: at most one heap `SlotBuf` exists across
        // `(self.servo_ws_min_depths, self.ws_eval_bufs.min_depths_spare)`, so
        // `clear_servo_ws_min_depths_rt` always recycles directly into `min_depths_spare` with
        // 0 frees even when retirement queues are full.
        if self.servo_ws_min_depths.as_ref().is_some_and(|(_, b)| b.is_heap()) {
            self.ws_eval_bufs.min_depths_spare = None;
        }
        if self.workspace_violation.is_none() && self.workspace_violation_spare.is_none() {
            self.workspace_violation_spare =
                Some(crate::kinematics::WorkspaceViolationDetail::preallocated_rt());
        }
    }

    /// Joint limits used for planning and servo stepping: `config.limits` with
    /// `max_velocity` capped at `config.planned_max_velocity` for every joint
    /// except the 7-DOF gripper (index 6).
    /// `speed_cap.joint_velocity_scale` then scales the result (same joints).
    pub fn planning_limits(&self) -> Vec<crate::model::JointLimit> {
        let mut limits = self.config.limits.clone();
        let scale = self.config.speed_cap.and_then(|c| c.joint_velocity_scale).unwrap_or(1.0);
        let gripper_idx = self.config.gripper_index();
        for (i, limit) in limits.iter_mut().enumerate() {
            if Some(i) != gripper_idx {
                if let Some(cap) = self.config.planned_max_velocity {
                    limit.max_velocity = limit.max_velocity.min(cap);
                }
                limit.max_velocity *= scale;
            }
        }
        limits
    }

    /// Conservative keep-out check of the joint path `at(t)` over `knots` (ascending).
    ///
    /// Every check point (end_link origin, `check_points_end_m`, camera offset) moves along
    /// an interval `[t0, t1]` at most `L = sum_j travel_j * reach_j`, with `travel` an upper
    /// bound on each joint's travel and `reach_j` the largest distance from joint `j`'s axis to
    /// a check point ([`ArmModel::joint_reach`](crate::chain::ArmModel::joint_reach)). A
    /// point at Euclidean distances `d0`, `d1` from a box at the interval ends cannot enter
    /// it when `d0 + d1 > L`. An interval where that fails for some point and box is split at
    /// its midpoint; one with `L` at most [`WORKSPACE_EPS`](crate::kinematics::WORKSPACE_EPS)
    /// is accepted (the depth rule's tolerance). A sample with a point deeper than the
    /// tolerance in a box is WORKSPACE_VIOLATION; so is needing more than `budget` added
    /// evaluations. Boxes a point is already inside at `at(knots[0])` are left to the
    /// sample rule (a move out of a box is allowed). Returns the evaluated samples in order.
    pub fn keepout_sweep(
        &self,
        ws: &crate::model::WorkspacePolicy,
        cam: &crate::model::CameraMount,
        at: &dyn Fn(f64) -> Vec<f32>,
        travel: &dyn Fn(f64, f64) -> Vec<f64>,
        knots: &[f64],
        budget: usize,
    ) -> Result<Vec<Vec<f32>>, SafetyError> {
        keepout_sweep_with_tcp_tol(&self.config.arm_model, ws, cam, self.config.tcp_offset, crate::kinematics::WORKSPACE_EPS, at, travel, knots, budget)
    }

    pub fn keepout_sweep_with_tol(
        &self,
        ws: &crate::model::WorkspacePolicy,
        cam: &crate::model::CameraMount,
        escape_tol: f64,
        at: &dyn Fn(f64) -> Vec<f32>,
        travel: &dyn Fn(f64, f64) -> Vec<f64>,
        knots: &[f64],
        budget: usize,
    ) -> Result<Vec<Vec<f32>>, SafetyError> {
        keepout_sweep_with_tcp_tol(&self.config.arm_model, ws, cam, self.config.tcp_offset, escape_tol, at, travel, knots, budget)
    }

    /// Workspace policy and camera mount when the Cartesian check applies
    /// (workspace and kinematics configured, 7-DOF arm).
    pub fn workspace_policy(&self) -> Option<(&crate::model::WorkspacePolicy, &crate::model::CameraMount)> {
        match (&self.config.workspace, self.config.kinematics) {
            (Some(ws), Some(_)) if self.config.dof >= self.config.arm_dof() => Some((ws, &self.config.camera_mount)),
            _ => None,
        }
    }

    /// Reject a move whose samples leave the workspace further than `start` already is.
    pub fn check_workspace_path<'a>(
        &self,
        start: &[f32],
        samples: impl IntoIterator<Item = &'a [f32]>,
    ) -> Result<(), SafetyError> {
        let Some((ws, cam)) = self.workspace_policy() else { return Ok(()); };
        self.check_path_against(ws, cam, start, samples)
    }

    /// [`check_workspace_path`](Self::check_workspace_path) with explicit escape jitter tolerance.
    pub fn check_workspace_path_with_tol<'a>(
        &self,
        start: &[f32],
        samples: impl IntoIterator<Item = &'a [f32]>,
        escape_tol: f64,
    ) -> Result<(), SafetyError> {
        let Some((ws, cam)) = self.workspace_policy() else { return Ok(()); };
        check_path_with_tcp_measured(&self.config.arm_model, ws, cam, self.config.tcp_offset, escape_tol, None, start, samples)
    }

    /// [`check_workspace_path`](Self::check_workspace_path) evaluating from `measured` baseline
    /// when it differs from `start`.
    pub fn check_workspace_path_from_measured<'a>(
        &self,
        start: &[f32],
        measured: Option<&[f32]>,
        samples: impl IntoIterator<Item = &'a [f32]>,
    ) -> Result<(), SafetyError> {
        let Some((ws, cam)) = self.workspace_policy() else { return Ok(()); };
        check_path_with_tcp_measured(
            &self.config.arm_model, ws, cam, self.config.tcp_offset, crate::kinematics::WORKSPACE_EPS, measured, start, samples,
        )
    }

    /// [`check_workspace_path`](Self::check_workspace_path) against the keep-out boxes only
    /// (no floor / box / reach): the part of the rule park may not bypass.
    pub fn check_keepout_path<'a>(
        &self,
        start: &[f32],
        samples: impl IntoIterator<Item = &'a [f32]>,
    ) -> Result<(), SafetyError> {
        let Some((ws, cam)) = self.workspace_policy() else { return Ok(()); };
        if ws.keepout_boxes.is_empty() { return Ok(()); }
        let only = ws.keepout_only();
        self.check_path_against(&only, cam, start, samples)
    }

    fn check_path_against<'a>(
        &self,
        ws: &crate::model::WorkspacePolicy,
        cam: &crate::model::CameraMount,
        start: &[f32],
        samples: impl IntoIterator<Item = &'a [f32]>,
    ) -> Result<(), SafetyError> {
        check_path_with_tcp_tol(&self.config.arm_model, ws, cam, self.config.tcp_offset, crate::kinematics::WORKSPACE_EPS, start, samples)
    }

    /// The planner's 21 verification points of a trajectory.
    pub fn trajectory_samples(traj: &MultiJointQuinticTrajectory) -> Vec<Vec<f32>> {
        Self::uniform_samples(traj, 20)
    }

    fn uniform_samples(traj: &MultiJointQuinticTrajectory, n: usize) -> Vec<Vec<f32>> {
        (0..=n).map(|k| traj.sample(traj.duration * k as f64 / n as f64).positions).collect()
    }

    /// Workspace verification points of a joint-space trajectory: the 21 planner samples
    /// verified against the full workspace (floor, outer box, reach, keep-out boxes,
    /// link capsules) via the conservative sweep check
    /// ([`keepout_sweep`](Self::keepout_sweep), at most [`MAX_KEEPOUT_EVALS_PER_PLAN`] added
    /// FK evaluations; a path that needs more, or that violates, is WORKSPACE_VIOLATION).
    pub fn workspace_samples(&self, traj: &MultiJointQuinticTrajectory) -> Result<Vec<Vec<f32>>, SafetyError> {
        self.workspace_samples_with_budget(traj, MAX_KEEPOUT_EVALS_PER_PLAN)
    }

    /// [`workspace_samples`](Self::workspace_samples) with `budget` added FK evaluations.
    pub fn workspace_samples_with_budget(&self, traj: &MultiJointQuinticTrajectory, budget: usize) -> Result<Vec<Vec<f32>>, SafetyError> {
        self.workspace_samples_with_budget_tol(traj, budget, crate::kinematics::WORKSPACE_EPS)
    }

    /// [`workspace_samples`](Self::workspace_samples) with explicit escape jitter tolerance.
    pub fn workspace_samples_with_tol(&self, traj: &MultiJointQuinticTrajectory, escape_tol: f64) -> Result<Vec<Vec<f32>>, SafetyError> {
        self.workspace_samples_with_budget_tol(traj, MAX_KEEPOUT_EVALS_PER_PLAN, escape_tol)
    }

    /// [`workspace_samples`](Self::workspace_samples) evaluating from `measured` baseline via the
    /// continuous return certificate when a workspace policy is active.
    pub fn workspace_samples_from_measured(
        &self,
        traj: &MultiJointQuinticTrajectory,
        measured: Option<&[f32]>,
    ) -> Result<Vec<Vec<f32>>, SafetyError> {
        let Some((ws, cam)) = self.workspace_policy()
            else { return Ok(Self::trajectory_samples(traj)); };
        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(&self.config.arm_model, ws, cam, self.config.tcp_offset);
        eval.certify_quintic_from_measured(measured, traj, self.workspace_revision, self.safety.epoch_id(), "sweep")
            .map_err(SafetyError::from_workspace)?;
        Ok(Self::trajectory_samples(traj))
    }

    fn workspace_samples_with_budget_tol(&self, traj: &MultiJointQuinticTrajectory, budget: usize, escape_tol: f64) -> Result<Vec<Vec<f32>>, SafetyError> {
        let Some((ws, cam)) = self.workspace_policy()
            else { return Ok(Self::trajectory_samples(traj)); };
        let knots: Vec<f64> = (0..=20).map(|k| traj.duration * k as f64 / 20.0).collect();
        let at = |t: f64| traj.sample(t).positions;
        let travel = |t0: f64, t1: f64| traj.travel_bound(t0, t1);
        self.keepout_sweep_with_tol(ws, cam, escape_tol, &at, &travel, &knots, budget)
    }

    /// Keepout-only sweep samples.
    pub fn keepout_samples(&self, traj: &MultiJointQuinticTrajectory) -> Result<Vec<Vec<f32>>, SafetyError> {
        let Some((ws, cam)) = self.workspace_policy().filter(|(ws, _)| !ws.keepout_boxes.is_empty())
            else { return Ok(Self::trajectory_samples(traj)); };
        let only = ws.keepout_only();
        let knots: Vec<f64> = (0..=20).map(|k| traj.duration * k as f64 / 20.0).collect();
        let at = |t: f64| traj.sample(t).positions;
        let travel = |t0: f64, t1: f64| traj.travel_bound(t0, t1);
        self.keepout_sweep(&only, cam, &at, &travel, &knots, MAX_KEEPOUT_EVALS_PER_PLAN)
    }

    /// Evaluate the active workspace policy (including `tcp_offset`, keep-outs, floor,
    /// max reach, and link capsules) at `self.measured_positions`.
    pub(super) fn measured_workspace_violation(&self, phase: &str) -> Option<String> {
        let (ws, cam) = self.workspace_policy()?;
        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp(
            &self.config.arm_model,
            ws,
            cam,
            self.config.tcp_offset,
        );
        let mut buf = eval.alloc_buf();
        match eval.eval_into(&self.measured_positions, &mut buf, phase) {
            Err(f) => Some(format!(
                "measured pose workspace evaluation failed ({}): {}",
                f.limit,
                f.detail.reason.as_deref().unwrap_or("invalid joint positions")
            )),
            Ok(()) => {
                if let Some((slot, &clr)) = buf
                    .as_slice()
                    .iter()
                    .enumerate()
                    .find(|(_, clr)| !clr.is_finite() || **clr < -crate::kinematics::WORKSPACE_EPS)
                {
                    let f = eval.describe_failure_with_context(slot, clr, -clr, 0.0, phase, true);
                    let cid = f.detail.constraint_id.as_deref().unwrap_or(f.limit.as_str());
                    let detail = f.detail.reason.as_deref().unwrap_or(f.limit.as_str());
                    Some(format!("measured pose violates workspace ({cid}, point {}): {detail}", f.point))
                } else {
                    None
                }
            }
        }
    }

    /// Zero-allocation RT quintic sweep returning static error codes on both acceptance and
    /// refusal; preserves the structured refusal witness (`constraint_id`, `geometry_id`,
    /// `violation_phase`, `reason`) in the preallocated `self.workspace_violation` buffer and
    /// fails closed without allocating on oversized/undersized inputs on RT.
    /// Shared per-tick RT certificate budget (F6): resets once per control tick (`sim_time_s`),
    /// so every certificate check within the same tick shares one `MAX_RT_CERT_WORK` cap.
    /// Resets the single per-release RT certification budget (`primary + reserved fallback`) at the
    /// `ControlLoop` release boundary so admission/install, streams, and output share one budget
    /// without per-helper `default_rt()` allocations or `sim_time_s` reset drift.
    #[inline]
    pub fn begin_release_cert_budget(&mut self) {
        self.tracking.release_cert_budget = crate::chain::RtReleaseCertBudget::default_rt();
        self.tracking.release_cert_active = true;
        self.tracking.release_cert_sim_bits = None;
        self.tracking.last_tick_cert_cells = 0;
    }

    /// Closes the active release-scoped RT certification budget after Step 5 output.
    #[inline]
    pub fn end_release_cert_budget(&mut self) {
        self.tracking.release_cert_active = false;
        self.tracking.last_tick_cert_cells = self.tracking.release_cert_budget.total_cells_used();
    }

    #[inline]
    fn ensure_release_cert_budget(&mut self) {
        if self.tracking.release_cert_active {
            return;
        }
        if self.sim_time_s == 0.0 {
            self.tracking.release_cert_budget = crate::chain::RtReleaseCertBudget::default_rt();
            self.tracking.release_cert_sim_bits = None;
            return;
        }
        let key = self.sim_time_s.to_bits();
        if self.tracking.release_cert_sim_bits != Some(key) {
            self.tracking.release_cert_sim_bits = Some(key);
            self.tracking.release_cert_budget = crate::chain::RtReleaseCertBudget::default_rt();
        }
    }

    #[inline]
    pub(crate) fn take_primary_cert_budget(&mut self) -> crate::chain::RtCertBudget {
        self.ensure_release_cert_budget();
        self.tracking.release_cert_budget.primary
    }

    #[inline]
    pub(crate) fn put_primary_cert_budget(&mut self, budget: crate::chain::RtCertBudget) {
        self.tracking.release_cert_budget.primary = budget;
        self.tracking.last_tick_cert_cells = self.tracking.release_cert_budget.total_cells_used();
    }

    #[inline]
    pub(crate) fn take_fallback_cert_budget(&mut self) -> crate::chain::RtCertBudget {
        self.ensure_release_cert_budget();
        self.tracking.release_cert_budget.fallback
    }

    #[inline]
    pub(crate) fn put_fallback_cert_budget(&mut self, budget: crate::chain::RtCertBudget) {
        self.tracking.release_cert_budget.fallback = budget;
        self.tracking.last_tick_cert_cells = self.tracking.release_cert_budget.total_cells_used();
    }

    #[inline]
    pub(crate) fn rt_unverified_failure(
        phase: &'static str,
        start_outside: bool,
    ) -> crate::chain::WorkspaceFailureRt {
        crate::chain::WorkspaceFailureRt {
            kind: crate::chain::WorkspaceFailureKindRt::ReturnCertificate {
                witness: crate::chain::ReturnWitness {
                    kind: crate::chain::ReturnWitnessKind::ReturnUnverified,
                    slot: 0,
                    segment: 0,
                    u_lo: 0.0,
                    u_hi: 1.0,
                    depth_lo_m: None,
                    depth_hi_m: None,
                    allowance_m: None,
                },
                clr: 0.0,
                start_outside,
            },
            phase,
        }
    }

    /// Runs continuous RT certificate (`certify_linear_step_bufs_rt`) as the sole authority when
    /// starting outside the workspace (`start_out == true`), failing closed with `ReturnUnverified`
    /// if `n > MAX_RT_CERT_SLOTS` (F2) so legacy 64-FK sweep can never fault a certificate-proved
    /// return/ramp-out step (G4). Uses legacy `sweep_linear_step_rt` ONLY when starting strictly
    /// inside (`!start_out`), which the outside-start return certificate does not cover.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn rt_step_cert_or_sweep(
        eval: &crate::chain::WorkspaceEvaluator<'_>,
        a: &[f32],
        b: &[f32],
        sweep_budget: &mut usize,
        cert_budget: &mut crate::chain::RtCertBudget,
        phase: &'static str,
        bufs: &mut crate::chain::EvalBufs,
    ) -> Result<(), crate::chain::WorkspaceFailureRt> {
        let n = eval.total_slots;
        if crate::chain::WorkspaceEvaluator::any_outside(&bufs.scratch_cand_min_d[..n]) {
            if n > crate::chain::MAX_RT_CERT_SLOTS {
                return Err(Self::rt_unverified_failure(phase, true));
            }
            return eval.certify_linear_step_bufs_rt(a, b, 0, cert_budget, phase, bufs);
        }
        eval.sweep_linear_step_rt(
            a,
            b,
            &bufs.scratch_c0,
            &mut bufs.scratch_cand_min_d,
            sweep_budget,
            crate::supervisor::MAX_KEEPOUT_EVALS_PER_TICK,
            phase,
            phase,
            &mut bufs.scratch_c1,
            &mut bufs.scratch_cm,
            &mut bufs.sweep_slab,
            &mut bufs.sweep_stack,
            &mut bufs.sweep_free,
            &mut bufs.geom_bounds,
            &mut bufs.world_caps,
        )
    }

    /// G2(c): Enforce the 1.5 s settle deadline in sim/control time (`self.sim_time_s`, not
    /// wall-clock `Instant`) during an active confirmed Park hold, and clear Park hold state once
    /// torque drops, safety leaves operational state, or any new trajectory / servo target begins.
    pub(crate) fn check_park_hold_settle_rt(&mut self) -> Result<(), crate::tracking::TrackingRejectRt> {
        if !self.is_torqued
            || !self.safety.state().is_operational()
            || self.active_trajectory.is_some()
            || self.servo_target.is_some()
        {
            self.tracking.clear_park_hold();
            return Ok(());
        }
        if !self.tracking.park_hold_active || self.tracking.park_hold_settled {
            return Ok(());
        }
        if self.is_fully_settled_armed_hold() && self.tracking_stationary_evidence() {
            self.tracking.park_hold_settled = true;
            return Ok(());
        }
        if self
            .tracking
            .park_hold_since_sim_s
            .is_some_and(|t0| self.sim_time_s - t0 > 1.5)
        {
            self.tracking.clear_park_hold();
            return Err(crate::tracking::TrackingRejectRt::joint_limit_str(
                "Park hold arm did not settle before deadline",
            ));
        }
        Ok(())
    }

    /// F3c: Keep measured-pose workspace check active during a confirmed Park hold; reject (and
    /// latch fault) if live `measured_positions` intrudes deeper into any constraint than at hold
    /// entry by more than `WORKSPACE_EPS`.
    pub(crate) fn check_park_hold_measured_rt(
        &self,
        eval: &crate::chain::WorkspaceEvaluator<'_>,
        bufs: &mut crate::chain::EvalBufs,
        phase: &'static str,
    ) -> Result<(), crate::chain::WorkspaceFailureRt> {
        let n = eval.total_slots;
        eval.eval_into_slice_rt(&self.measured_positions, &mut bufs.scratch_c0, &mut bufs.world_caps, phase)?;
        let have_entry = self.tracking.park_hold_meas_depths_rev == self.workspace_revision
            && self.tracking.park_hold_meas_depths_len == n
            && n <= crate::chain::MAX_RT_CERT_SLOTS;
        for s in 0..n {
            let clr = bufs.scratch_c0[s];
            if !clr.is_finite() {
                return Err(crate::chain::WorkspaceFailureRt {
                    kind: crate::chain::WorkspaceFailureKindRt::Invalid("non-finite measured clearance during Park hold"),
                    phase,
                });
            }
            let d_meas = (-clr).max(0.0);
            let d_entry = if have_entry { self.tracking.park_hold_meas_depths.0[s] } else { 0.0 };
            if d_meas > d_entry + crate::kinematics::WORKSPACE_EPS {
                return Err(crate::chain::WorkspaceFailureRt {
                    kind: crate::chain::WorkspaceFailureKindRt::Constraint {
                        slot: s,
                        clr,
                        depth: d_meas,
                        min_d: d_entry,
                        start_outside: d_entry > crate::kinematics::WORKSPACE_EPS,
                        conservative_bound: false,
                    },
                    phase,
                });
            }
        }
        Ok(())
    }

    /// G2(b)+(c): Enforce Park hold invariants on a tracking candidate (stationary candidate,
    /// fresh feedback, non-deepening measured pose vs entry snapshot, and preserved `ws_min_depths`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn check_park_hold_cand_rt(
        &self,
        prev_q: &[f32],
        q_cand: &[f32],
        arm_indices: &[usize],
        fresh_meas: bool,
        eval: Option<&crate::chain::WorkspaceEvaluator<'_>>,
        bufs: Option<&mut crate::chain::EvalBufs>,
        phase: &'static str,
    ) -> Result<(), crate::tracking::TrackingRejectRt> {
        if arm_indices.iter().any(|&j| q_cand[j].to_bits() != prev_q[j].to_bits()) {
            return Err(crate::tracking::TrackingRejectRt::joint_limit_str(
                "moving tracking candidate refused during Park hold",
            ));
        }
        if !fresh_meas {
            return Err(crate::tracking::TrackingRejectRt::joint_limit_str(
                "Park hold requires fresh feedback",
            ));
        }
        if let (Some(eval), Some(bufs)) = (eval, bufs) {
            self.check_park_hold_measured_rt(eval, bufs, phase)
                .map_err(crate::tracking::TrackingRejectRt::Workspace)?;
            let n = eval.total_slots;
            if let Some((rev, min_d)) = &self.tracking.ws_min_depths {
                if *rev == self.workspace_revision && min_d.as_slice().len() == n {
                    bufs.tracking_staged_ws[..n].copy_from_slice(min_d.as_slice());
                }
            }
        }
        Ok(())
    }

    /// Test hook clearing both `workspace_violation` and `workspace_violation_spare` to verify F7
    /// (zero RT allocations even when both refusal detail buffers are absent).
    #[doc(hidden)]
    pub fn clear_workspace_violation_buffers_for_test(&mut self) {
        self.workspace_violation = None;
        self.workspace_violation_spare = None;
    }

    /// Returns a mutable reference to the refusal detail buffer without allocating on RT when both
    /// `workspace_violation` and `workspace_violation_spare` are absent (F7: fixed buffers only).
    #[inline]
    pub(super) fn ws_detail_mut_for_write(
        rt_owned: bool,
        slot: &mut Option<crate::kinematics::WorkspaceViolationDetail>,
    ) -> Option<&mut crate::kinematics::WorkspaceViolationDetail> {
        if rt_owned {
            slot.as_mut()
        } else {
            Some(slot.get_or_insert_with(crate::kinematics::WorkspaceViolationDetail::preallocated_rt))
        }
    }

    pub(crate) fn check_workspace_quintic_inline_rt(
        &mut self,
        traj: &MultiJointQuinticTrajectory,
        check_measured: bool,
    ) -> Result<(), &'static str> {
        use crate::chain::{WorkspaceEvaluator, WorkspaceFailureKindRt, WorkspaceFailureRt};
        if self.workspace_policy().is_none() {
            return Ok(());
        }
        if traj.polynomials.len() > crate::trajectory::INLINE_POLYS
            || self.config.arm_model.arm_dof() > crate::chain::MAX_CHAIN_JOINTS
        {
            if self.rt_executor_owned {
                let f = WorkspaceFailureRt { kind: WorkspaceFailureKindRt::Invalid("dof exceeds inline sweep capacity"), phase: "sweep" };
                let mut detail_slot = self.workspace_violation.take().or_else(|| self.workspace_violation_spare.take());
                if let Some(detail) = detail_slot.as_mut() {
                    WorkspaceEvaluator::write_failure_detail_without_eval_rt(&f, detail);
                }
                self.workspace_violation = detail_slot;
                return Err("WORKSPACE_VIOLATION");
            }
            let meas = check_measured.then_some(self.measured_positions.as_slice());
            let checked = self.workspace_samples_from_measured(traj, meas).and_then(|samples| {
                self.check_workspace_path_from_measured(&self.commanded_positions, meas, samples.iter().map(Vec::as_slice))
            });
            return checked.map_err(|e| {
                if let SafetyError::WorkspaceViolation { detail, .. } = e { self.workspace_violation = Some(*detail); }
                "WORKSPACE_VIOLATION"
            });
        }
        let mut bufs = std::mem::take(&mut self.ws_eval_bufs);
        let mut detail_slot = self.workspace_violation.take().or_else(|| self.workspace_violation_spare.take());
        let mut budget = self.take_primary_cert_budget();
        let rt_owned = self.rt_executor_owned;
        let result = (|| {
            let Some((ws, cam)) = self.workspace_policy() else { return Ok(()); };
            if !bufs.can_eval_rt(&self.config.arm_model, ws, cam, self.config.tcp_offset, false) {
                if rt_owned {
                    let f = WorkspaceFailureRt { kind: WorkspaceFailureKindRt::Invalid("workspace scratch undersized"), phase: "sweep" };
                    if let Some(d) = Self::ws_detail_mut_for_write(true, &mut detail_slot) {
                        WorkspaceEvaluator::write_failure_detail_without_eval_rt(&f, d);
                    }
                    return Err("WORKSPACE_VIOLATION");
                }
                bufs.prepare_for(&self.config.arm_model, ws, cam, self.config.tcp_offset);
            }
            let eval = WorkspaceEvaluator::new_with_tcp_in(
                &self.config.arm_model, ws, cam, self.config.tcp_offset, &mut bufs,
            )
            .with_escape_tol(crate::kinematics::WORKSPACE_EPS);
            let meas = check_measured.then_some(self.measured_positions.as_slice());
            let checked = match eval.certify_quintic_inline_rt(meas, traj, &mut budget, "sweep", &mut bufs) {
                Ok(()) => Ok(()),
                Err(f) => {
                    if let Some(d) = Self::ws_detail_mut_for_write(rt_owned, &mut detail_slot) {
                        eval.write_failure_detail_rt(&f, d);
                    }
                    Err("WORKSPACE_VIOLATION")
                }
            };
            eval.recycle(&mut bufs);
            checked
        })();
        self.ws_eval_bufs = bufs;
        self.put_primary_cert_budget(budget);
        match (result, detail_slot) {
            (Ok(()), Some(spare)) => {
                if self.workspace_violation_spare.is_none() { self.workspace_violation_spare = Some(spare); }
            }
            (Err(_), Some(detail)) => { self.workspace_violation = Some(detail); }
            _ => {}
        }
        result
    }

    /// Zero-allocation install-time fence checking the 20 mrad ceiling, certifying the live
    /// `measured_positions -> cmd_start` bridge against `cert`'s binding tuple & entry slot history
    /// (returning `PlanStale` if binding or history compatibility cannot be established), and
    /// rechecking terminal progress.
    pub(crate) fn check_measured_start_bridge_rt(
        &mut self,
        cert: Option<&crate::chain::ReturnCertificate>,
        expected_curve: crate::chain::CertCurveKind,
        certified_measured: &[f32],
        cmd_start: &[f32],
        endpoint: &[f32],
        phase: &'static str,
    ) -> Result<(), MeasuredStartFenceErr> {
        let Some(cert) = cert else {
            return self.check_measured_start_terminal_rt(certified_measured, endpoint, phase);
        };
        if self.workspace_policy().is_none() {
            return Ok(());
        }
        let dof = certified_measured.len();
        let arm_dof = self.config.arm_dof().min(dof);
        if self.measured_positions.len() != dof
            || cmd_start.len() != dof
            || endpoint.len() != dof
            || (0..arm_dof).any(|i| {
                !self.measured_positions[i].is_finite()
                    || !certified_measured[i].is_finite()
                    || !cmd_start[i].is_finite()
                    || !endpoint[i].is_finite()
                    || (self.measured_positions[i] - certified_measured[i]).abs() > MEASURED_START_DRIFT_TOL_RAD
            })
        {
            return Err(MeasuredStartFenceErr::PlanStale);
        }
        let mut bufs = std::mem::take(&mut self.ws_eval_bufs);
        let mut detail_slot = self.workspace_violation.take().or_else(|| self.workspace_violation_spare.take());
        let mut budget = self.take_primary_cert_budget();
        let ws_rev = self.workspace_revision;
        let auth_epoch = self.safety.epoch_id();
        let rt_owned = self.rt_executor_owned;
        let result = (|| {
            let Some((ws, cam)) = self.workspace_policy() else { return Ok(()); };
            if !bufs.can_eval_rt(&self.config.arm_model, ws, cam, self.config.tcp_offset, false) {
                if rt_owned {
                    let f = crate::chain::WorkspaceFailureRt {
                        kind: crate::chain::WorkspaceFailureKindRt::Invalid("workspace scratch undersized"),
                        phase,
                    };
                    if let Some(d) = Self::ws_detail_mut_for_write(true, &mut detail_slot) {
                        crate::chain::WorkspaceEvaluator::write_failure_detail_without_eval_rt(&f, d);
                    }
                    return Err(MeasuredStartFenceErr::WorkspaceViolation);
                }
                bufs.prepare_for(&self.config.arm_model, ws, cam, self.config.tcp_offset);
            }
            let eval = crate::chain::WorkspaceEvaluator::new_with_tcp_in(
                &self.config.arm_model, ws, cam, self.config.tcp_offset, &mut bufs,
            );
            let out = match eval.verify_live_bridge_for_certificate_rt(
                cert, expected_curve, &self.measured_positions, cmd_start, endpoint,
                ws_rev, auth_epoch, dof, &mut budget, phase, &mut bufs,
            ) {
                Ok(()) => Ok(()),
                Err(crate::chain::BridgeVerifyErr::PlanStale) => Err(MeasuredStartFenceErr::PlanStale),
                Err(crate::chain::BridgeVerifyErr::WorkspaceViolation(f)) => {
                    if let Some(d) = Self::ws_detail_mut_for_write(rt_owned, &mut detail_slot) {
                        eval.write_failure_detail_rt(&f, d);
                    }
                    Err(MeasuredStartFenceErr::WorkspaceViolation)
                }
            };
            eval.recycle(&mut bufs);
            out
        })();
        self.ws_eval_bufs = bufs;
        self.put_primary_cert_budget(budget);
        match (result, detail_slot) {
            (Ok(()), Some(spare)) | (Err(MeasuredStartFenceErr::PlanStale), Some(spare)) => {
                if self.workspace_violation_spare.is_none() { self.workspace_violation_spare = Some(spare); }
            }
            (Err(MeasuredStartFenceErr::WorkspaceViolation), Some(detail)) => {
                self.workspace_violation = Some(detail);
            }
            _ => {}
        }
        result
    }

    /// Zero-allocation install-time fence for prepared motion/Cartesian plans against live
    /// `measured_positions`:
    /// 1. Rejects `PlanStale` if any arm joint drifted by more than
    ///    [`MEASURED_START_DRIFT_TOL_RAD`] (20 mrad) or is non-finite.
    /// 2. Otherwise re-evaluates the terminal workspace rule against the live measured start and
    ///    the plan's `endpoint` using preallocated `ws_eval_bufs` (2 bounded endpoint FKs, 0 RT
    ///    heap allocs/frees), admitting when it holds and recording the structured witness in
    ///    `self.workspace_violation` on refusal.
    pub(crate) fn check_measured_start_terminal_rt(
        &mut self,
        certified_measured: &[f32],
        endpoint: &[f32],
        phase: &'static str,
    ) -> Result<(), MeasuredStartFenceErr> {
        use crate::chain::{WorkspaceEvaluator, WorkspaceFailureKindRt, WorkspaceFailureRt};
        if self.workspace_policy().is_none() {
            return Ok(());
        }
        let dof = certified_measured.len();
        let arm_dof = self.config.arm_dof().min(dof);
        if self.measured_positions.len() != dof
            || endpoint.len() != dof
            || (0..arm_dof).any(|i| {
                !self.measured_positions[i].is_finite()
                    || !certified_measured[i].is_finite()
                    || !endpoint[i].is_finite()
                    || (self.measured_positions[i] - certified_measured[i]).abs()
                        > MEASURED_START_DRIFT_TOL_RAD
            })
        {
            return Err(MeasuredStartFenceErr::PlanStale);
        }
        let mut bufs = std::mem::take(&mut self.ws_eval_bufs);
        let mut detail_slot = self
            .workspace_violation
            .take()
            .or_else(|| self.workspace_violation_spare.take());
        let rt_owned = self.rt_executor_owned;
        let result = (|| {
            let Some((ws, cam)) = self.workspace_policy() else { return Ok(()); };
            if !bufs.can_eval_rt(&self.config.arm_model, ws, cam, self.config.tcp_offset, false) {
                if rt_owned {
                    let f = WorkspaceFailureRt {
                        kind: WorkspaceFailureKindRt::Invalid("workspace scratch undersized"),
                        phase,
                    };
                    if let Some(d) = Self::ws_detail_mut_for_write(true, &mut detail_slot) {
                        WorkspaceEvaluator::write_failure_detail_without_eval_rt(&f, d);
                    }
                    return Err(MeasuredStartFenceErr::WorkspaceViolation);
                }
                bufs.prepare_for(&self.config.arm_model, ws, cam, self.config.tcp_offset);
            }
            let eval = WorkspaceEvaluator::new_with_tcp_in(
                &self.config.arm_model,
                ws,
                cam,
                self.config.tcp_offset,
                &mut bufs,
            );
            let checked = (|| {
                eval.eval_into_slice_rt(
                    &self.measured_positions,
                    &mut bufs.scratch_c0,
                    &mut bufs.world_caps,
                    phase,
                )?;
                eval.init_min_depths_slice(&bufs.scratch_c0, &mut bufs.scratch_min_d);
                eval.eval_into_slice_rt(endpoint, &mut bufs.scratch_c1, &mut bufs.world_caps, phase)?;
                eval.check_terminal_progress_rt(&bufs.scratch_min_d, &bufs.scratch_c1, phase)
            })();
            let out = match checked {
                Ok(()) => Ok(()),
                Err(f) => {
                    if let Some(d) = Self::ws_detail_mut_for_write(rt_owned, &mut detail_slot) {
                        eval.write_failure_detail_rt(&f, d);
                    }
                    Err(MeasuredStartFenceErr::WorkspaceViolation)
                }
            };
            eval.recycle(&mut bufs);
            out
        })();
        self.ws_eval_bufs = bufs;
        match (result, detail_slot) {
            (Ok(()), Some(spare)) | (Err(MeasuredStartFenceErr::PlanStale), Some(spare)) => {
                if self.workspace_violation_spare.is_none() {
                    self.workspace_violation_spare = Some(spare);
                }
            }
            (Err(MeasuredStartFenceErr::WorkspaceViolation), Some(detail)) => {
                self.workspace_violation = Some(detail);
            }
            _ => {}
        }
        result
    }

    /// Non-latching workspace hold when an operator Park tracking ramp-out target would violate a
    /// hard workspace slot (`floor_z`, keep-out box, or self-collision). Records the structured
    /// witness (`constraint_id`, `geometry_id`, `violation_phase = "park"`, `reason`) in
    /// `workspace_violation` and on the running Park action, fails that Park action with
    /// `WORKSPACE_VIOLATION`, clears Park/motion state without latching a fault, and leaves torque
    /// on in `SafetyState::Armed` so the operator can jog away and Park again.
    pub(super) fn enter_park_workspace_hold_rt(&mut self, f: crate::chain::WorkspaceFailureRt) {
        use crate::chain::{WorkspaceEvaluator, WorkspaceFailureRt};
        let f_park = WorkspaceFailureRt { kind: f.kind, phase: "park" };
        let mut bufs = std::mem::take(&mut self.ws_eval_bufs);
        let mut detail_slot = self
            .workspace_violation
            .take()
            .or_else(|| self.workspace_violation_spare.take());
        if let Some(detail) = Self::ws_detail_mut_for_write(self.rt_executor_owned, &mut detail_slot) {
            if let Some((ws, cam)) = self.workspace_policy() {
                if !self.rt_executor_owned
                    || bufs.can_eval_rt(&self.config.arm_model, ws, cam, self.config.tcp_offset, true)
                {
                    let eval = WorkspaceEvaluator::new_with_tcp_in_mode(
                        &self.config.arm_model,
                        ws,
                        cam,
                        self.config.tcp_offset,
                        &mut bufs,
                        true,
                    );
                    eval.write_failure_detail_rt(&f_park, detail);
                    eval.recycle(&mut bufs);
                } else {
                    WorkspaceEvaluator::write_failure_detail_without_eval_rt(&f_park, detail);
                }
            }
        }
        self.ws_eval_bufs = bufs;
        let park_action_id = self
            .active_trajectory
            .as_ref()
            .and_then(|t| t.action_id)
            .or_else(|| {
                self.last_action
                    .as_ref()
                    .filter(|a| a.is_running() && a.kind == "park")
                    .map(|a| a.id)
            });
        if let Some(id) = park_action_id {
            if let Some(detail) = detail_slot.as_ref() {
                if self.rt_executor_owned {
                    let copy_capped = |dst: &mut String, src: &str| {
                        dst.clear();
                        let cap = dst.capacity();
                        if src.len() <= cap {
                            dst.push_str(src);
                        } else {
                            let mut end = cap;
                            while end > 0 && !src.is_char_boundary(end) { end -= 1; }
                            dst.push_str(&src[..end]);
                        }
                    };
                    let cid_b = detail.constraint_id.as_deref().map(|s| {
                        let mut b = self.take_action_msg_buf(0, s.len().max(160));
                        copy_capped(&mut b, s);
                        b
                    });
                    let gid_b = detail.geometry_id.as_deref().map(|s| {
                        let mut b = self.take_action_msg_buf(0, s.len().max(128));
                        copy_capped(&mut b, s);
                        b
                    });
                    let ph_b = detail.violation_phase.as_deref().map(|s| {
                        let mut b = self.take_action_msg_buf(0, s.len().max(64));
                        copy_capped(&mut b, s);
                        b
                    });
                    let rsn_b = detail.reason.as_deref().map(|s| {
                        let mut b = self.take_action_msg_buf(0, s.len().max(384));
                        copy_capped(&mut b, s);
                        b
                    });
                    let mut old = [None, None, None, None];
                    if let Some(a) = self.last_action.as_mut().filter(|a| a.id == id && a.is_running()) {
                        old[0] = std::mem::replace(&mut a.constraint_id, cid_b);
                        old[1] = std::mem::replace(&mut a.geometry_id, gid_b);
                        old[2] = std::mem::replace(&mut a.violation_phase, ph_b);
                        old[3] = std::mem::replace(&mut a.reason, rsn_b);
                    } else {
                        old = [cid_b, gid_b, ph_b, rsn_b];
                    }
                    for b in old.into_iter().flatten() {
                        self.recycle_action_msg_spare(b);
                    }
                } else if let Some(a) = self.last_action.as_mut().filter(|a| a.id == id && a.is_running()) {
                    a.constraint_id.clone_from(&detail.constraint_id);
                    a.geometry_id.clone_from(&detail.geometry_id);
                    a.violation_phase.clone_from(&detail.violation_phase);
                    a.reason.clone_from(&detail.reason);
                }
            }
            let mut msg = self.take_action_msg_buf(id, 384);
            msg.clear();
            let reason_text = detail_slot
                .as_ref()
                .and_then(|d| d.reason.as_deref())
                .filter(|s| !s.is_empty())
                .unwrap_or("Park stopped by workspace violation");
            if self.rt_executor_owned {
                let cap = msg.capacity();
                if reason_text.len() <= cap {
                    msg.push_str(reason_text);
                } else {
                    let mut end = cap;
                    while end > 0 && !reason_text.is_char_boundary(end) { end -= 1; }
                    msg.push_str(&reason_text[..end]);
                }
            } else {
                let _ = core::fmt::Write::write_str(&mut msg, reason_text);
            }
            self.finish_action(
                id,
                "failed",
                Some("WORKSPACE_VIOLATION"),
                Some(msg),
                None,
                None,
                None,
            );
        }
        self.workspace_violation = detail_slot;
        self.replace_active_trajectory(None);
        self.pending_normal_unload = false;
        self.clear_unload_settle();
        self.unload_planned_duration = None;
        self.park_continuation = None;
        self.park_gripper_contact = false;
        self.park_release = None;
        self.quintic_settle = None;
        self.release_servo_target();
        self.servo_settled_ticks.fill(0);
        self.servo_stream_active = false;
        self.clear_servo_ws_min_depths_rt();
        self.drop_macro_run("failed", Some("WORKSPACE_VIOLATION"));
        self.following_error_since = None;
        self.servo_lead_stall.fill(None);
        self.safety.mark_motion_finished();
        self.note_motion_limit(MotionLimitReason::Workspace, None);
        self.tracking.park_workspace_refusal_origin = true;
        self.tracking.park_workspace_refusal_action_id = park_action_id;
        self.tracking.clear_park_hold();
    }

    /// Non-latching torqued hold when an operator Park that already entered the 1.6.1
    /// workspace-refusal hold cannot brake without hitting workspace geometry.
    /// Preserves the blocking witness & escape minima, stops the ramp, retains the last confirmed
    /// target, reissues it only through existing output gates when hold validation permits, and
    /// otherwise emits no replacement frame while keeping torque on and reporting hold-unconfirmed.
    pub(super) fn park_workspace_hold_on_brake_block_rt(
        &mut self,
        ramp: crate::tracking::FallbackRamp,
        _why: crate::tracking::FallbackStepErr,
        gravity_output_enabled: bool,
    ) -> TickOutput {
        let dof = self.config.dof;
        let arm_indices = self.config.arm_joints();
        let prev_valid = self.scratch.fallback_prev_confirmed_valid
            && self.scratch.fallback_prev_confirmed.len() == dof
            && self.scratch.fallback_prev_confirmed.iter().all(|q| q.is_finite());
        let mut hold_q = [0.0f32; crate::model::MAX_MOTION_DOF];
        if prev_valid && dof <= crate::model::MAX_MOTION_DOF {
            hold_q[..dof].copy_from_slice(&self.scratch.fallback_prev_confirmed[..dof]);
            let gripper_idx = self.config.gripper_index();
            for (i, c) in self.commanded_positions.iter_mut().enumerate().take(dof) {
                if Some(i) != gripper_idx {
                    *c = hold_q[i];
                } else {
                    hold_q[i] = *c;
                }
            }
        }
        crate::rt_core::scratch::copy_into(&mut self.target_positions, &self.commanded_positions);
        self.commanded_velocities.fill(0.0);
        self.commanded_accelerations.fill(0.0);
        self.replace_active_trajectory(None);
        self.pending_normal_unload = false;
        self.clear_unload_settle();
        self.unload_planned_duration = None;
        self.park_continuation = None;
        self.park_gripper_contact = false;
        self.park_release = None;
        self.quintic_settle = None;
        self.safety.mark_motion_finished();
        self.note_motion_limit(MotionLimitReason::Workspace, None);

        // G2(c): Validate limits, Park workspace hold target, AND full-workspace entry snapshot &
        // hold target (non-deepening against existing full-workspace `ws_min_depths`) STRICTLY
        // BEFORE writing any hold frame; validation failure faults with 0 frames written and
        // confirmation never overwrites `self.tracking.ws_min_depths`.
        let limits_ok = prev_valid
            && dof <= crate::model::MAX_MOTION_DOF
            && ramp.limits.len() == dof
            && arm_indices.iter().all(|&j| {
                let lim = &ramp.limits[j];
                hold_q[j].is_finite() && hold_q[j] >= lim.min_position - 1e-5 && hold_q[j] <= lim.max_position + 1e-5
            });
        let mut entry_meas_depths = [0.0f64; crate::chain::MAX_RT_CERT_SLOTS];
        let mut entry_meas_len = 0usize;
        let ws_rev = self.workspace_revision;
        let ws_and_full_ok = if !limits_ok {
            false
        } else {
            let mut bufs = std::mem::take(&mut self.ws_eval_bufs);
            let ok = if let Some((ws, cam)) = self.workspace_policy() {
                let park_ok = if !self.rt_executor_owned
                    || bufs.can_eval_rt(&self.config.arm_model, ws, cam, self.config.tcp_offset, ramp.keepout_only)
                {
                    if !self.rt_executor_owned {
                        bufs.prepare_for(&self.config.arm_model, ws, cam, self.config.tcp_offset);
                    }
                    let eval = crate::chain::WorkspaceEvaluator::new_with_tcp_in_mode(
                        &self.config.arm_model, ws, cam, self.config.tcp_offset, &mut bufs, ramp.keepout_only,
                    );
                    let n = eval.total_slots;
                    let saved_depths = if ramp.keepout_only {
                        &self.tracking.ws_keepout_min_depths
                    } else {
                        &self.tracking.ws_min_depths
                    };
                    let res = eval
                        .eval_into_slice_rt(&hold_q[..dof], &mut bufs.scratch_c0, &mut bufs.world_caps, "park")
                        .and_then(|()| {
                            match saved_depths {
                                Some((rev, md)) if *rev == ws_rev && md.as_slice().len() == n => {
                                    bufs.scratch_cand_min_d[..n].copy_from_slice(md.as_slice());
                                }
                                _ => eval.init_min_depths_slice(&bufs.scratch_c0, &mut bufs.scratch_cand_min_d),
                            }
                            eval.check_and_advance_slice_rt(&bufs.scratch_c0, &mut bufs.scratch_cand_min_d, "park")
                        });
                    eval.recycle(&mut bufs);
                    res.is_ok()
                } else {
                    false
                };
                if !park_ok {
                    false
                } else if !self.rt_executor_owned
                    || bufs.can_eval_rt(&self.config.arm_model, ws, cam, self.config.tcp_offset, false)
                {
                    if !self.rt_executor_owned {
                        bufs.prepare_for(&self.config.arm_model, ws, cam, self.config.tcp_offset);
                    }
                    let eval = crate::chain::WorkspaceEvaluator::new_with_tcp_in(
                        &self.config.arm_model, ws, cam, self.config.tcp_offset, &mut bufs,
                    );
                    let n = eval.total_slots;
                    let full_ok = n <= crate::chain::MAX_RT_CERT_SLOTS
                        && eval
                            .eval_into_slice_rt(&self.measured_positions, &mut bufs.scratch_c0, &mut bufs.world_caps, "park")
                            .is_ok()
                        && bufs.scratch_c0[..n].iter().all(|c| c.is_finite())
                        && eval
                            .eval_into_slice_rt(&hold_q[..dof], &mut bufs.scratch_c1, &mut bufs.world_caps, "park")
                            .is_ok()
                        && bufs.scratch_c1[..n].iter().all(|c| c.is_finite())
                        && match &self.tracking.ws_min_depths {
                            Some((rev, md)) if *rev == ws_rev && md.as_slice().len() == n => {
                                bufs.scratch_cand_min_d[..n].copy_from_slice(md.as_slice());
                                eval.check_and_advance_slice_rt(&bufs.scratch_c1, &mut bufs.scratch_cand_min_d, "park")
                                    .is_ok()
                            }
                            _ => true,
                        };
                    if full_ok {
                        for s in 0..n {
                            entry_meas_depths[s] = (-bufs.scratch_c0[s]).max(0.0);
                        }
                        entry_meas_len = n;
                    }
                    eval.recycle(&mut bufs);
                    full_ok
                } else {
                    false
                }
            } else {
                true
            };
            self.ws_eval_bufs = bufs;
            ok
        };

        let mut hold_confirmed = false;
        let mut out = TickOutput::None;
        if ws_and_full_ok && self.driver.is_some() {
            let mut targets = std::mem::take(&mut self.scratch.targets);
            targets.clear();
            targets.extend((0..dof).map(|i| crate::driver::JointTarget {
                position: hold_q[i],
                velocity: Some(0.0),
                torque: if gravity_output_enabled {
                    self.gravity_torques_ramped.get(i).copied()
                } else {
                    Some(0.0)
                },
                kp: None,
                kd: None,
            }));
            self.scratch.targets = targets;
            let dt = 1.0 / f64::from(self.config.control_frequency_hz.max(1));
            out = self.write_output_scratch_with_limits(dt, &ramp.limits);
            if matches!(out, TickOutput::Deferred { .. }) {
                // Transient deferral: retain ramp & Park refusal origin without clearing baseline.
                self.tracking.fallback_ramp = Some(ramp);
                return out;
            }
            if matches!(out, TickOutput::Complete { .. }) {
                hold_confirmed = true;
            }
        }

        let park_act_id = self.tracking.park_workspace_refusal_action_id;
        self.tracking.recycle_fallback_ramp(ramp);
        self.tracking.fallback_ramp = None;
        self.tracking.park_workspace_refusal_origin = false;

        if hold_confirmed {
            if let Some(v) = self.tracking.last_issued_positions.as_mut() {
                crate::rt_core::scratch::copy_into(v, &hold_q[..dof]);
            }
            if let Some(v) = self.tracking.last_issued_velocities.as_mut() {
                v.fill(0.0);
            }
            if entry_meas_len > 0 {
                self.tracking.park_hold_meas_depths.0[..entry_meas_len]
                    .copy_from_slice(&entry_meas_depths[..entry_meas_len]);
                self.tracking.park_hold_meas_depths_rev = ws_rev;
            }
            self.tracking.holding_fallback_pose = true;
            self.tracking.park_hold_active = true;
            self.tracking.park_hold_since_sim_s = Some(self.sim_time_s);
            self.tracking.park_hold_settled = false;
            self.tracking.park_hold_meas_depths_len = entry_meas_len;
            return out;
        }

        // F3b / G2(c): Unconfirmed hold MUST fault immediately (as 1.6.1), emitting no replacement
        // frame on validation failure, retaining torque, invalidating tracking, clearing Park hold,
        // and reporting hold-unconfirmed.
        self.tracking.clear_park_hold();
        const SUFFIX: &str = "; hold could not be confirmed";
        let rt_owned = self.rt_executor_owned;
        let append_capped = |opt: &mut Option<String>| {
            if let Some(s) = opt.as_mut() {
                if !s.contains("hold could not be confirmed")
                    && (!rt_owned || s.capacity().saturating_sub(s.len()) >= SUFFIX.len())
                {
                    s.push_str(SUFFIX);
                }
            }
        };
        if let Some(d) = self.workspace_violation.as_mut() {
            append_capped(&mut d.reason);
        }
        if let Some(a) = self.last_action.as_mut().filter(|a| {
            a.kind == "park" && park_act_id.is_none_or(|id| a.id == id)
        }) {
            append_capped(&mut a.reason);
            append_capped(&mut a.message);
        }
        self.tracking.invalidate();
        self.tracking.holding_fallback_pose = true;
        self.safety.latch(
            crate::safety::FaultKind::Other,
            crate::safety::FaultDetail::formatted(FaultCode::ServoNoBrake, |buf| {
                let _ = core::fmt::Write::write_str(
                    buf,
                    "Joint tracking fallback cannot brake within the limits: Park hold could not be confirmed",
                );
            }),
        );
        TickOutput::None
    }

    pub(super) fn measured_workspace_violation_bounded(
        &self,
        bufs: &mut crate::chain::EvalBufs,
    ) -> Option<crate::safety::WorkspaceSupportViolation> {
        self.workspace_violation_for_positions_bounded(&self.measured_positions, bufs)
    }

    pub(super) fn workspace_violation_for_positions_bounded(
        &self,
        positions: &[f32],
        bufs: &mut crate::chain::EvalBufs,
    ) -> Option<crate::safety::WorkspaceSupportViolation> {
        use crate::safety::{BoundedText, WorkspaceSupportViolation};
        let (ws, cam) = self.workspace_policy()?;
        if self.config.arm_model.frames_f32(positions).is_none() {
            return Some(WorkspaceSupportViolation::EvalFailed {
                limit: BoundedText::new("invalid"),
                reason: BoundedText::new("non-finite or incomplete joint positions"),
            });
        }
        if ws.self_collision_enabled && !ws.link_capsules.is_empty() && !ws.self_collision_pairs.is_empty()
            && (!ws.self_collision_min_clearance_m.is_finite() || ws.self_collision_min_clearance_m < 0.0)
        {
            return Some(WorkspaceSupportViolation::EvalFailed {
                limit: BoundedText::new("invalid"),
                reason: BoundedText::new("invalid self_collision_min_clearance_m"),
            });
        }
        if let Some(cap) = ws.link_capsules.iter().find(|c| self.config.arm_model.resolve_frame(&c.frame).is_none()) {
            let mut reason = BoundedText::<128>::empty();
            let _ = core::fmt::write(&mut reason, format_args!("unknown frame '{}' for capsule '{}'", cap.frame, cap.id));
            return Some(WorkspaceSupportViolation::EvalFailed {
                limit: BoundedText::new("invalid"),
                reason,
            });
        }
        if self.rt_executor_owned
            && !bufs.can_eval_rt(&self.config.arm_model, ws, cam, self.config.tcp_offset, false)
        {
            return Some(WorkspaceSupportViolation::EvalFailed {
                limit: BoundedText::new("invalid"),
                reason: BoundedText::new("workspace scratch undersized"),
            });
        }
        let eval = crate::chain::WorkspaceEvaluator::new_with_tcp_in(
            &self.config.arm_model, ws, cam, self.config.tcp_offset, bufs,
        );
        let mut buf = eval.alloc_buf_in(bufs);
        let violation = match eval.eval_into_in(positions, &mut buf, &mut bufs.world_caps, "clear_fault") {
            Err(f) => Some(WorkspaceSupportViolation::EvalFailed {
                limit: BoundedText::new(&f.limit),
                reason: BoundedText::new(f.detail.reason.as_deref().unwrap_or("invalid joint positions")),
            }),
            Ok(()) => buf.as_slice().iter().enumerate()
                .find(|(_, clr)| !clr.is_finite() || **clr < -crate::kinematics::WORKSPACE_EPS)
                .map(|(slot, &clr)| describe_workspace_slot_bounded(&eval, ws, cam, self.config.tcp_offset, slot, clr)),
        };
        crate::chain::WorkspaceEvaluator::recycle_buf(buf, bufs);
        eval.recycle(bufs);
        violation
    }
}
