//! Shared grasp admission of both strategies: the jaw predicate (dry run, live planning and
//! fresh-evidence revalidation) and the shared legacy top-down route builder + checker.
//!
//! One function ([`plan_legacy_top_down`]) builds and checks the legacy vertical route (box-centre
//! contact, `grasp_height_m`, `approach_height_m` pregrasp, camera-down / look-down approach,
//! transition, nominal descent, table clearance, and the shared jaw rule without `PAD_OVERLAP`).
//! Legacy admission, the adaptive `-top` candidate, and the nested `legacy` verdict in adaptive
//! replies all come from that single call.

use serde_json::{json, Map, Value};

use super::candidates::{self, Chord, DirClass, Hypothesis, Rejection, MIN_OPENING_RESERVE_M};
use super::feasibility::{self, Work};
use super::geometry as g;
use super::margin::ErrorMargin;
use super::snapshot::{self, FootprintSource, Snapshot, Target};
use super::{score, Candidate};
use crate::api::rest::ApiError;
use crate::grasp::{
    table_violation, tilted_pregrasp, top_down_pose, transition_estimate, TopDown, TABLE_CLEARANCE_M,
};
use crate::kinematics::{self, Mat3, Pose};
use crate::motion::{self, GoalFrame, JointPath, MotionError, PlanInput, Speed};
use crate::supervisor::ArmError;

/// Hypothesis index of the top-down candidate (ids `<snapshot>-top`).
pub const TOP_DOWN_INDEX: usize = 99_999;
/// Floating-point slack of the jaw predicate (an exact-threshold width passes).
const JAW_EPS_M: f64 = 1e-9;
/// Dry-run / live evidence label when `camera_mount.offset_m` is unset (no known lens centre).
pub const UNVERIFIED_NO_LENS_CENTRE: &str = "unverified:no_lens_centre";
/// Operator hint included in dry-run `jaw.hint` ONLY when `camera_mount.offset_m` is unset.
pub const CALIBRATE_MOUNT_HINT: &str =
    "calibrate camera_mount.offset_m to enable live jaw width verification";
/// Dry-run / live evidence label when `gripper_policy.jaw_opening` is not calibrated
/// (`calibrated == false`): achieved opening cannot be verified from measured J7.
pub const UNVERIFIED_GRIPPER_UNCALIBRATED: &str = "unverified:gripper_uncalibrated";
/// Operator hint included in dry-run `jaw.hint` when `camera_mount.offset_m` is set but
/// `gripper_policy.jaw_opening` is uncalibrated.
pub const CALIBRATE_GRIPPER_HINT: &str =
    "calibrate gripper_policy.jaw_opening to verify achieved jaw opening";

/// Advisory result when adaptive whole-route preflight of `-top` fails or runs out of optional
/// search budget. Reported in `selection.top_advisory` only — never added to `rejected` or
/// `best_refusal`, and never disqualifies `-top`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TopAdvisory {
    pub code: String,
    pub phase: String,
}

impl TopAdvisory {
    pub fn to_json(&self) -> Value {
        json!({
            "code": self.code,
            "phase": self.phase,
        })
    }
}

/// Signed object cross-section `[lo_m, hi_m]` along the jaw closing axis relative to the
/// contact centre (`0`), tagged with the evidence source that produced it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JawCut {
    pub lo_m: f64,
    pub hi_m: f64,
    pub evidence: &'static str,
}

impl JawCut {
    pub fn new(lo_m: f64, hi_m: f64, evidence: &'static str) -> Self {
        Self { lo_m, hi_m, evidence }
    }

    pub fn centred(width_m: f64, evidence: &'static str) -> Self {
        Self { lo_m: -width_m / 2.0, hi_m: width_m / 2.0, evidence }
    }

    pub fn from_offset(offset_m: f64, width_m: f64, evidence: &'static str) -> Self {
        Self { lo_m: offset_m - width_m / 2.0, hi_m: offset_m + width_m / 2.0, evidence }
    }

    pub fn width_m(&self) -> f64 {
        self.hi_m - self.lo_m
    }
}

/// Verified jaw clearance returned by [`jaw_check`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JawFit {
    pub lo_m: f64,
    pub hi_m: f64,
    pub width_m: f64,
    pub reserve_pos_m: f64,
    pub reserve_neg_m: f64,
    pub reserve_m: f64,
    pub min_opening_m: f64,
    pub evidence: &'static str,
}

/// The interval jaw predicate: `[lo_m, hi_m]` relative to the contact centre along the closing
/// axis must be finite and ordered (`hi_m > lo_m`), `width = hi_m - lo_m <= cap` when the cap is
/// enabled, and both jaws must clear the error-shifted interval by at least
/// [`MIN_OPENING_RESERVE_M`] (3 mm):
/// `reserve_pos = open_width/2 - hi_m - hard_error >= 3 mm` and
/// `reserve_neg = open_width/2 + lo_m - hard_error >= 3 mm`.
/// A centred cut `[-w/2, +w/2]` reduces identically to the scalar rule.
pub fn jaw_check(
    cut: &JawCut,
    hard_error_m: f64,
    open_width_m: f64,
    max_grasp_width_m: Option<f64>,
) -> Result<JawFit, Rejection> {
    if !cut.lo_m.is_finite() || !cut.hi_m.is_finite() || cut.hi_m <= cut.lo_m {
        return Err(Rejection::new(
            "geometry",
            "NO_WIDTH_EVIDENCE",
            "no finite ordered object interval along the jaw closing axis",
        ));
    }
    let width_m = cut.hi_m - cut.lo_m;
    if let Some(cap) = max_grasp_width_m {
        if !cap.is_finite() || width_m > cap + JAW_EPS_M {
            return Err(Rejection::new(
                "geometry",
                "TOO_WIDE",
                format!("chord {width_m:.3} m exceeds max_grasp_width_m {cap:.3} m"),
            )
            .with(width_m, cap));
        }
    }
    let half_open = open_width_m / 2.0;
    let reserve_pos_m = half_open - cut.hi_m - hard_error_m;
    let reserve_neg_m = half_open + cut.lo_m - hard_error_m;
    let reserve_m = reserve_pos_m.min(reserve_neg_m);
    let min_opening_m = 2.0 * (cut.hi_m.max(-cut.lo_m) + hard_error_m + MIN_OPENING_RESERVE_M);
    if !reserve_m.is_finite() || reserve_m < MIN_OPENING_RESERVE_M - JAW_EPS_M {
        return Err(Rejection::new(
            "geometry",
            "OPENING",
            format!(
                "open jaws clear the error-shifted object by {reserve_m:.4} m per side (interval [{:.4}, {:.4}] m, width {width_m:.4} m, hard error {hard_error_m:.4} m, opening {open_width_m:.4} m)",
                cut.lo_m, cut.hi_m
            ),
        )
        .with(reserve_m, MIN_OPENING_RESERVE_M));
    }
    Ok(JawFit {
        lo_m: cut.lo_m,
        hi_m: cut.hi_m,
        width_m,
        reserve_pos_m,
        reserve_neg_m,
        reserve_m,
        min_opening_m,
        evidence: cut.evidence,
    })
}

/// The structured reason of a refusal: the candidate (None for a refusal before any
/// candidate), the phase, the code, the message, and the failing value with its bound.
#[derive(Debug, Clone, PartialEq)]
pub struct BestRefusal {
    pub candidate_id: Option<String>,
    pub phase: String,
    pub code: String,
    pub message: String,
    pub value: Option<f64>,
    pub bound: Option<f64>,
}

impl BestRefusal {
    pub fn from_rejection(candidate_id: Option<String>, r: &Rejection) -> Self {
        Self {
            candidate_id,
            phase: r.phase.to_string(),
            code: r.code.clone(),
            message: r.message.clone(),
            value: r.value,
            bound: r.bound,
        }
    }

    pub fn to_json(&self) -> Value {
        json!({
            "candidate_id": self.candidate_id,
            "phase": self.phase,
            "code": self.code,
            "message": self.message,
            "value": self.value,
            "bound": self.bound,
        })
    }
}

/// The jaw fit a legacy grasp was admitted with; all fields are private.
#[derive(Debug, Clone, PartialEq)]
pub struct JawAdmission {
    candidate_id: String,
    fit: Option<JawFit>,
    hard_error_m: f64,
    open_width_m: f64,
    max_grasp_width_m: f64,
    /// Whether the top-down candidate's full adaptive preflight was part of the admission
    /// (false for legacy vertical admission).
    full_route_checked: bool,
    /// Set when the planning check was deferred to the live measured width (and why).
    deferred: Option<String>,
    /// Evidence source at admission (`"contour"`, `"obb"`, `"angle"`, `"box"`, or `"deferred"`).
    evidence: &'static str,
    /// Base-frame unit closing axis the admission fit was evaluated along.
    closing_axis: g::V2,
    /// The error budget behind `hard_error_m` (active fallback, reported measured budget).
    error_margin: ErrorMargin,
    /// Whether `camera_mount.offset_m` is set (known lens centre for live verification).
    lens_known: bool,
    /// Whether `gripper_policy.jaw_opening` is calibrated (measured J7 opening can be verified).
    gripper_calibrated: bool,
}

impl JawAdmission {
    pub fn candidate_id(&self) -> &str {
        &self.candidate_id
    }

    pub fn fit(&self) -> Option<JawFit> {
        self.fit
    }

    pub fn width_m(&self) -> Option<f64> {
        self.fit.map(|f| f.width_m)
    }

    pub fn opening_reserve_m(&self) -> Option<f64> {
        self.fit.map(|f| f.reserve_m)
    }

    pub fn hard_error_m(&self) -> f64 {
        self.hard_error_m
    }

    pub fn open_width_m(&self) -> f64 {
        self.open_width_m
    }

    pub fn max_grasp_width_m(&self) -> f64 {
        self.max_grasp_width_m
    }

    pub fn is_deferred(&self) -> bool {
        self.deferred.is_some()
    }

    pub fn evidence(&self) -> &'static str {
        if !self.lens_known {
            UNVERIFIED_NO_LENS_CENTRE
        } else if !self.gripper_calibrated {
            UNVERIFIED_GRIPPER_UNCALIBRATED
        } else {
            self.evidence
        }
    }

    pub fn closing_axis(&self) -> g::V2 {
        self.closing_axis
    }

    /// Whether `axis` aligns with the admission closing axis within `max_deg` degrees
    /// (antiparallel axes are equivalent).
    pub fn axis_within_deg(&self, axis: g::V2, max_deg: f64) -> bool {
        let a = g::unit2(self.closing_axis);
        let b = g::unit2(axis);
        g::dot2(a, b).abs() >= max_deg.to_radians().cos()
    }

    pub fn error_margin(&self) -> &ErrorMargin {
        &self.error_margin
    }

    pub fn to_json(&self) -> Value {
        let mut out = json!({
            "candidate_id": self.candidate_id,
            "evidence": self.evidence(),
            "lo_m": self.fit.map(|f| f.lo_m),
            "hi_m": self.fit.map(|f| f.hi_m),
            "width_m": self.fit.map(|f| f.width_m),
            "opening_reserve_m": self.fit.map(|f| f.reserve_m),
            "reserve_pos_m": self.fit.map(|f| f.reserve_pos_m),
            "reserve_neg_m": self.fit.map(|f| f.reserve_neg_m),
            "min_opening_m": self.fit.map(|f| f.min_opening_m),
            "hard_error_m": self.hard_error_m,
            "open_width_m": self.open_width_m,
            "max_grasp_width_m": self.max_grasp_width_m,
            "bound_m": MIN_OPENING_RESERVE_M,
            "full_route_checked": self.full_route_checked,
            "status": if self.deferred.is_some() { "deferred" } else { "checked" },
            "deferred_reason": self.deferred,
            "error_margin": self.error_margin.to_json(),
        });
        if !self.lens_known {
            out["hint"] = json!(CALIBRATE_MOUNT_HINT);
        } else if !self.gripper_calibrated {
            out["hint"] = json!(CALIBRATE_GRIPPER_HINT);
        }
        out
    }
}

/// The nested `legacy` verdict in adaptive dry-run replies, built directly from the same
/// [`plan_legacy_top_down`] evaluation that drives both legacy admission and adaptive `-top`.
#[derive(Debug, Clone, PartialEq)]
pub struct LegacyVerdict {
    pub reachable: bool,
    pub code: Option<String>,
    pub message: Option<String>,
    pub admission: Option<Map<String, Value>>,
}

impl LegacyVerdict {
    pub fn from_ok(tr: &TopDownRoute) -> Self {
        let mut m = Map::new();
        m.insert("jaw".into(), tr.jaw.to_json());
        m.insert("tool_tilt_deg".into(), json!(tr.tool_tilt_deg));
        Self { reachable: true, code: None, message: None, admission: Some(m) }
    }

    pub fn from_err(e: ArmError) -> Self {
        let admission = match &e {
            ArmError::Detailed { details, .. } => {
                let mut m = Map::new();
                for k in ["best_refusal", "failing_phase", "error_margin"] {
                    if let Some(v) = details.get(k) {
                        m.insert(k.into(), v.clone());
                    }
                }
                (!m.is_empty()).then_some(m)
            }
            _ => None,
        };
        let api = ApiError::from(e);
        Self {
            reachable: false,
            code: api.code.or(Some(api.error)),
            message: Some(api.message),
            admission,
        }
    }

    pub fn to_json(&self) -> Value {
        let mut lv = json!({
            "reachable": self.reachable,
            "code": self.code,
            "message": self.message,
        });
        for (k, x) in self.admission.iter().flatten() {
            lv[k] = x.clone();
        }
        lv
    }
}

/// Verified legacy top-down route produced by [`plan_legacy_top_down`].
#[derive(Debug, Clone)]
pub struct TopDownRoute {
    pub td: TopDown,
    pub tool_tilt_deg: f64,
    pub approach_duration: f64,
    pub transition_duration: f64,
    pub q_acq: [f64; 6],
    pub q_tool: [f64; 6],
    pub q_grasp: [f64; 6],
    /// Actual closing orientation (with J6 aligned to short side when `align_j6` is on, the long
    /// axis is known, and the J6 turn fits inside J6's planning range; else `td.grasp.r`).
    pub grasp_r: Mat3,
    pub closing_axis: g::V2,
    pub jaw: JawAdmission,
}

impl TopDownRoute {
    /// Legacy planning phases verified by [`plan_legacy_top_down`].
    pub fn checked_phases(&self) -> Vec<&'static str> {
        if self.td.camera_down || self.tool_tilt_deg > 0.0 {
            vec!["acquisition", "transition", "insertion"]
        } else {
            vec!["acquisition", "insertion"]
        }
    }
}

/// Outcome of the single shared [`plan_legacy_top_down`] call.
pub struct TopDownOutcome {
    pub route: Result<TopDownRoute, ArmError>,
    /// Result of the legacy approach (acquisition) prefix, reused by adaptive without replanning.
    pub acq: Result<[f64; 6], Rejection>,
    /// Structured rejection of the legacy top-down route (when `route` is `Err`), and whether
    /// it occurred in a path phase (`true`) vs a cheap/geometry/evidence phase (`false`).
    pub rejection: Option<(Rejection, bool)>,
}

/// What the top-down adaptive preflight needs besides the snapshot.
pub(super) struct Ctx<'a> {
    pub policy: &'a crate::model::GripperPolicy,
    pub limit: &'a crate::model::JointLimit,
    pub close_speed_limit: Option<f32>,
    pub has_gravity_model: bool,
}

/// The candidate id of the top-down candidate.
pub fn top_down_id(s: &Snapshot) -> String {
    format!("{}-top", s.id)
}

fn q6_of(q: &[f32; 7]) -> [f64; 6] {
    std::array::from_fn(|i| f64::from(q[i]))
}

fn arm_error_to_rejection(phase: &'static str, e: &ArmError) -> Rejection {
    match e {
        ArmError::Motion(me) => feasibility::motion_rejection(phase, me),
        ArmError::Detailed { code, message, details, .. } => {
            if let Some(br) = details.get("best_refusal") {
                let mut r = Rejection::new(
                    phase,
                    br.get("code").and_then(Value::as_str).unwrap_or(code),
                    br.get("message").and_then(Value::as_str).unwrap_or(message),
                );
                r.value = br.get("value").and_then(Value::as_f64);
                r.bound = br.get("bound").and_then(Value::as_f64);
                return r;
            }
            Rejection::new(phase, code, message)
        }
        other => Rejection::new(phase, "INVALID_COMMAND", format!("{other}")),
    }
}

/// Resolve the actual top-down closing orientation and joint targets after checking whether the
/// requested `align_j6` roll fits inside the roll joint's planning limits (matching `align_turn`).
fn resolve_top_down_alignment(
    s: &Snapshot,
    t: Option<&Target>,
    grasp_r: &Mat3,
    tool_tilt_deg: f64,
    mut q_tool: [f64; 6],
    mut q_grasp: [f64; 6],
) -> (Mat3, g::V2, [f64; 6], [f64; 6]) {
    let mut r = *grasp_r;
    if let Some(t) = t.filter(|t| s.setup.align_j6 && (!t.axis_ambiguous || t.axis_from_multiview)) {
        let arm_dof = s.input.arm.arm_dof();
        if arm_dof >= 6 {
            let roll_idx = arm_dof - 1;
            let sign = s.input.arm.joint_map().get(roll_idx).map_or(1.0, |m| m.sign);
            let lim = &s.input.limits[roll_idx];
            if let Some((lo, hi)) = lim.effective_planning_range() {
                let (lo, hi) = (f64::from(lo) + 0.1, f64::from(hi) - 0.1);
                let room = |turn: f64| {
                    let qt = q_tool[roll_idx] + sign * turn;
                    let qg = q_grasp[roll_idx] + sign * turn;
                    qt >= lo && qt <= hi && qg >= lo && qg <= hi
                };
                let jaw = kinematics::column(&r, 1);
                let long = [t.axis[0], t.axis[1], 0.0];
                let t0 = if tool_tilt_deg > 0.0 {
                    crate::grasp::roll_about_tool_across_long_side(&r, long)
                } else {
                    crate::grasp::roll_across_long_side(jaw, long)
                };
                let pi = std::f64::consts::PI;
                if let Some(turn) = [t0, t0 + pi, t0 - pi]
                    .into_iter()
                    .filter(|turn| room(*turn))
                    .min_by(|a, b| a.abs().total_cmp(&b.abs()))
                {
                    if turn.abs() >= 1e-3 {
                        r = kinematics::mat_mul(&r, &kinematics::axis_r(&[1.0, 0.0, 0.0], turn));
                        q_tool[roll_idx] += sign * turn;
                        q_grasp[roll_idx] += sign * turn;
                    }
                }
            }
        }
    }
    let y = kinematics::column(&r, 1);
    (r, g::unit2([y[0], y[1]]), q_tool, q_grasp)
}

/// The refusal of a legacy grasp as [`ArmError::Detailed`] (422): `[phase] message` with the
/// structured refusal in the details.
fn legacy_refusal(s: &Snapshot, t: Option<&Target>, r: &Rejection, id: Option<String>) -> ArmError {
    let refusal = BestRefusal::from_rejection(id, r);
    let margin = t.map(|t| t.margin.clone()).unwrap_or_else(|| fallback_margin(s));
    let details = json!({
        "failing_phase": r.phase,
        "outcome": "infeasible",
        "best_refusal": refusal.to_json(),
        "error_margin": margin.to_json(),
    });
    ArmError::Detailed {
        status: 422,
        code: r.code.clone(),
        message: format!("[{}] {}", r.phase, r.message),
        details: Box::new(details),
    }
}

// Keep the existing status and workspace detail for non-IK motion failures.
fn path_refusal(s: &Snapshot, e: MotionError, r: &Rejection) -> ArmError {
    if r.code == "IK_UNREACHABLE" || r.code == "IK_BRANCH_FLIP" {
        legacy_refusal(s, None, r, Some(top_down_id(s)))
    } else {
        e.into()
    }
}

fn is_cancelled(s: &Snapshot) -> bool {
    s.budget
        .cancel
        .as_ref()
        .is_some_and(|c| c.load(std::sync::atomic::Ordering::Relaxed))
}

struct TopDownTail {
    q_tool: [f64; 6],
    q_grasp: [f64; 6],
    transition_duration: f64,
}

fn check_tail_table(s: &Snapshot, path: &JointPath) -> Result<(), MotionError> {
    crate::backlash::check_table_clear(
        &s.input.arm,
        &s.envelope,
        s.setup.table_z_m + TABLE_CLEARANCE_M,
        path.q.iter().map(|q| q.as_slice()),
    )
    .map_err(|e| e.into_motion_error())
}

fn top_down_tail(
    s: &Snapshot,
    input: &PlanInput,
    td: &TopDown,
    tilted: bool,
    work: &mut Work,
) -> Result<TopDownTail, (&'static str, MotionError)> {
    let mut cur = input.clone();
    let setup = &s.setup;
    let is_5dof = cur.arm.arm_dof() == 5;
    let mut plan = |input: &PlanInput, phase, goal, linear| -> Result<JointPath, (_, MotionError)> {
        let before = motion::ik_iterations();
        work.path_checks += 1;
        let result = motion::plan_cartesian_ex(
            input,
            goal,
            Speed { linear, angular: motion::DEFAULT_ANGULAR_RPS },
            is_5dof,
        );
        work.ik_iterations += motion::ik_iterations() - before;
        let path = result.map_err(|e| (phase, e))?;
        work.path_samples += path.q.len();
        Ok(path)
    };
    let mut transition_duration = 0.0;
    if td.camera_down || tilted {
        if tilted {
            let from = cur.arm.fk(&cur.q0);
            let to = motion::tcp_to_end(&td.tool, &cur.tcp_offset);
            if let Some(e) = table_violation(&from, &to, &s.envelope, setup.table_z_m) {
                return Err(("transition", e));
            }
        }
        let path = plan(&cur, "transition", td.tool, setup.approach_speed_mps)?;
        check_tail_table(s, &path).map_err(|e| ("transition", e))?;
        cur.q0 = q6_of(&path.last());
        transition_duration = if tilted { path.duration } else { transition_estimate(&td.goal, &td.target, setup) };
    }
    if is_cancelled(s) {
        return Err(("budget", MotionError::InvalidCommand("grasp planning cancelled".into())));
    }
    let path = plan(&cur, "insertion", td.grasp, setup.descend_speed_mps)?;
    if tilted {
        check_tail_table(s, &path).map_err(|e| ("insertion", e))?;
    }
    Ok(TopDownTail { q_tool: cur.q0, q_grasp: q6_of(&path.last()), transition_duration })
}

/// Check the J6 roll and the resulting aligned insertion, since both can move the envelope.
fn check_tilted_alignment(
    s: &Snapshot,
    td: &TopDown,
    target: Option<&Target>,
    tilt_deg: f64,
    tail: &mut TopDownTail,
    work: &mut Work,
) -> Result<(Mat3, g::V2), Rejection> {
    let (r, axis, _, _) =
        resolve_top_down_alignment(s, target, &td.grasp.r, tilt_deg, tail.q_tool, tail.q_grasp);
    if r != td.grasp.r {
        let align = feasibility::phase(
            s, "align", tail.q_tool, s.open_rad, Pose::new(r, td.tool.p), s.setup.approach_speed_mps, work,
        )?;
        tail.q_tool = q6_of(&align.last());
        let insertion = feasibility::phase(
            s, "insertion", tail.q_tool, s.open_rad, Pose::new(r, td.grasp.p), s.setup.descend_speed_mps, work,
        )?;
        tail.q_grasp = q6_of(&insertion.last());
    }
    Ok((r, axis))
}

fn top_down_jaw_fit(
    s: &Snapshot,
    t: &Target,
    td: &TopDown,
    grasp_r: &Mat3,
    closing_axis: g::V2,
    tilted: bool,
) -> Result<JawFit, Rejection> {
    let p_contact = [td.target[0], td.target[1]];
    candidates::cut_interval_near(&t.poly, p_contact, closing_axis, None)
        .ok_or_else(|| {
            Rejection::new(
                "geometry",
                "NO_CROSS_SECTION",
                "the closing line through the top-down target misses the footprint",
            )
        })
        .and_then(|(lo_m, hi_m)| {
            let (lo_m, hi_m) = if tilted {
                let jaw = kinematics::column(grasp_r, 1);
                let p = td.grasp.p;
                let (lo_a, hi_a) = g::jaw_extent_at_height(&t.poly_lo, p, jaw, t.table_z);
                let (lo_b, hi_b) = g::jaw_extent_at_height(&t.poly_hi, p, jaw, t.table_z + t.height[1]);
                (lo_a.min(lo_b), hi_a.max(hi_b))
            } else {
                (lo_m, hi_m)
            };
            let cut = JawCut::new(lo_m, hi_m, t.source.name());
            jaw_check(&cut, t.hard_error_m, s.tool.open_width_m, s.tool.max_grasp_width_cap)
        })
}

/// The single shared builder and checker of the legacy vertical route (box-centre contact,
/// `grasp_height_m`, `approach_height_m` pregrasp, camera-down / look-down approach, transition,
/// nominal descent, table clearance, and shared jaw rule without `PAD_OVERLAP`).
///
/// Cooperative cancellation (`s.budget.cancel`) is checked between stages; there is no wall-time
/// deadline on the builder itself (only the optional chord search carries a wall budget).
///
/// Called by legacy `grasp::plan()`, by adaptive `select_adaptive_route()` for the `-top`
/// candidate, and directly for the nested `legacy` verdict in adaptive dry-run replies.
pub fn plan_legacy_top_down(
    s: &Snapshot,
    target_res: Option<Result<&Target, &str>>,
    work: &mut Work,
) -> TopDownOutcome {
    let cancel_err = |acq: Result<[f64; 6], Rejection>| {
        let r = Rejection::new("budget", "BUDGET_EXHAUSTED", "grasp planning cancelled");
        let e = legacy_refusal(s, None, &r, Some(top_down_id(s)));
        TopDownOutcome { route: Err(e), acq, rejection: Some((r, true)) }
    };
    if is_cancelled(s) {
        let r = Rejection::new("budget", "BUDGET_EXHAUSTED", "grasp planning cancelled");
        return cancel_err(Err(r));
    }
    let setup = &s.setup;
    let is_5dof = s.input.arm.arm_dof() == 5;
    let pose_end = s.input.arm.fk(&s.input.q0);
    // Only resolve the target footprint ahead of `top_down_pose` when multiview evidence is
    // attached; grasps without a ref preserve the exact pre-multiview execution order.
    let mut owned_target: Option<Result<Target, String>> = None;
    let td_res = match s.multiview.as_ref() {
        Some(mv) => {
            let mv_active = match target_res {
                Some(Ok(t)) => t.evidence_from == "multiview",
                Some(Err(_)) => false,
                None => owned_target.insert(snapshot::target(s)).as_ref().is_ok_and(|t| t.evidence_from == "multiview"),
            };
            if mv_active {
                let close_h = (mv.height_m * setup.height_grasp_fraction).clamp(setup.grasp_height_m, setup.max_grasp_height_m);
                crate::grasp::top_down_pose_at_target(&s.input, setup, &s.cam, &s.envelope, [mv.centroid_m[0], mv.centroid_m[1], setup.table_z_m + close_h])
            } else {
                top_down_pose(&s.input, setup, &s.cam, &s.envelope, &s.box_norm)
            }
        }
        None => top_down_pose(&s.input, setup, &s.cam, &s.envelope, &s.box_norm),
    };
    let mut td = match td_res {
        Ok(td) => td,
        Err(e) => {
            let r = arm_error_to_rejection("acquisition", &e);
            return TopDownOutcome { route: Err(e), acq: Err(r.clone()), rejection: Some((r, false)) };
        }
    };
    let TopDown { goal, tool, camera_down, .. } = td;
    // Envelope stays above the table on the approach and (camera-down) the transition.
    if camera_down {
        let tool_end = motion::tcp_to_end(&tool, &s.input.tcp_offset);
        if let Some(e) = table_violation(&goal, &tool_end, &s.envelope, setup.table_z_m) {
            let r = feasibility::motion_rejection("acquisition", &e);
            return TopDownOutcome { route: Err(e.into()), acq: Err(r.clone()), rejection: Some((r, true)) };
        }
    }
    let goal_end = if camera_down { goal } else { motion::tcp_to_end(&goal, &s.input.tcp_offset) };
    if let Some(e) = table_violation(&pose_end, &goal_end, &s.envelope, setup.table_z_m) {
        let r = feasibility::motion_rejection("acquisition", &e);
        return TopDownOutcome { route: Err(e.into()), acq: Err(r.clone()), rejection: Some((r, true)) };
    }
    let mut cur = s.input.clone();
    cur.j7 = s.open_rad;
    cur.goal_frame = if camera_down { GoalFrame::EndLink } else { GoalFrame::Tcp };
    let before = motion::ik_iterations();
    work.path_checks += 1;
    let path = match motion::plan_cartesian_ex(
        &cur,
        goal,
        Speed { linear: setup.approach_speed_mps, angular: motion::DEFAULT_ANGULAR_RPS },
        is_5dof,
    ) {
        Ok(p) => {
            work.ik_iterations += motion::ik_iterations() - before;
            work.path_samples += p.q.len();
            p
        }
        Err(e) => {
            work.ik_iterations += motion::ik_iterations() - before;
            let r = feasibility::motion_rejection("acquisition", &e);
            return TopDownOutcome { route: Err(path_refusal(s, e, &r)), acq: Err(r.clone()), rejection: Some((r, true)) };
        }
    };
    if let Err(r) = feasibility::grasp_table_clear(s, "acquisition", &path) {
        let e = crate::backlash::check_table_clear(
            &s.input.arm,
            &s.envelope,
            setup.table_z_m + TABLE_CLEARANCE_M,
            path.q.iter().map(|q| q.as_slice()),
        )
        .unwrap_err()
        .into_motion_error();
        return TopDownOutcome { route: Err(e.into()), acq: Err(r.clone()), rejection: Some((r, true)) };
    }
    let q_acq = q6_of(&path.last());
    if is_cancelled(s) {
        return cancel_err(Ok(q_acq));
    }
    cur.q0 = q_acq;
    cur.goal_frame = GoalFrame::Tcp;
    // Target footprint and shared jaw rule on the exact box-centre contact along the actual
    // closing axis (checking whether `align_j6` fits in J6 planning limits).
    let lazy_target;
    let t_res: Result<&Target, String> = match target_res {
        Some(Ok(t)) => Ok(t),
        Some(Err(m)) => Err(m.to_string()),
        None => match owned_target.as_ref() {
            Some(Ok(t)) => Ok(t),
            Some(Err(m)) => Err(m.clone()),
            None => match snapshot::target(s) { Ok(t) => { lazy_target = t; Ok(&lazy_target) } Err(m) => Err(m) },
        },
    };
    let mut tool_tilt_deg = 0.0;
    let mut tilted_alignment = None;
    let mut tail = top_down_tail(s, &cur, &td, false, work);
    // The oblique tool needs a verified 3D jaw gate using the calibrated lens centre.
    if cur.arm.arm_dof() == 6 && s.input.cam.offset_m.is_some() && matches!(&tail, Err((
        "transition" | "insertion",
        MotionError::PlanningLimitExceeded { s: Some(sample), .. },
    )) if *sample > 0.0) {
        let max_tilt = setup.max_tool_tilt_deg.min(s.prefs.hard_max_tilt_deg.unwrap_or(f64::INFINITY));
        let mut best = None;
        for tilt in [10.0, 20.0].into_iter().take_while(|tilt| *tilt <= max_tilt) {
            if is_cancelled(s) {
                return cancel_err(Ok(q_acq));
            }
            let mut candidate = td;
            candidate.tool = tilted_pregrasp(td.tool, td.grasp.p, tilt);
            candidate.grasp.r = candidate.tool.r;
            if let Ok(mut planned) = top_down_tail(s, &cur, &candidate, true, work) {
                let alignment = check_tilted_alignment(s, &candidate, t_res.as_ref().ok().copied(), tilt, &mut planned, work);
                let Ok(alignment) = alignment else { continue };
                let jaw_admitted = t_res.as_ref().ok().is_none_or(|t| {
                    t.source == FootprintSource::Box
                        || top_down_jaw_fit(s, t, &candidate, &alignment.0, alignment.1, true).is_ok()
                });
                // If every reachable tilt fails the jaw rule, preserve its refusal.
                if jaw_admitted || best.is_none() {
                    best = Some((candidate, tilt, planned, alignment));
                }
                if jaw_admitted {
                    break;
                }
            }
        }
        if let Some((candidate, tilt, planned, alignment)) = best {
            tilted_alignment = Some(alignment);
            td = candidate;
            tool_tilt_deg = tilt;
            tail = Ok(planned);
        }
    }
    if is_cancelled(s) {
        return cancel_err(Ok(q_acq));
    }
    let TopDownTail { q_tool, q_grasp, transition_duration } = match tail {
        Ok(tail) => tail,
        Err((phase, e)) => {
            let r = feasibility::motion_rejection(phase, &e);
            return TopDownOutcome { route: Err(path_refusal(s, e, &r)), acq: Ok(q_acq), rejection: Some((r, true)) };
        }
    };

    let align = |t| match tilted_alignment {
        Some((r, y)) => (r, y, q_tool, q_grasp),
        None => resolve_top_down_alignment(s, t, &td.grasp.r, 0.0, q_tool, q_grasp),
    };
    let id = top_down_id(s);
    let lens_known = s.input.cam.offset_m.is_some();
    let gripper_calibrated = s.gripper_calibrated;
    let make_deferred = |margin: ErrorMargin, closing_axis: g::V2, why: String| JawAdmission {
        candidate_id: id.clone(),
        fit: None,
        hard_error_m: margin.hard_error_m,
        open_width_m: s.tool.open_width_m,
        max_grasp_width_m: s.tool.max_grasp_width_m,
        full_route_checked: false,
        deferred: Some(why),
        evidence: "deferred",
        closing_axis,
        error_margin: margin,
        lens_known,
        gripper_calibrated,
    };
    let t = match t_res {
        Ok(t) => t,
        Err(m) if !has_footprint_evidence(s) => {
            let (grasp_r, closing_axis, q_tool, q_grasp) =
                align(None);
            let jaw = make_deferred(fallback_margin(s), closing_axis, format!("box-only evidence: {m}"));
            return TopDownOutcome {
                route: Ok(TopDownRoute {
                    td,
                    tool_tilt_deg,
                    approach_duration: path.duration,
                    transition_duration,
                    q_acq,
                    q_tool,
                    q_grasp,
                    grasp_r,
                    closing_axis,
                    jaw,
                }),
                acq: Ok(q_acq),
                rejection: None,
            };
        }
        Err(m) => {
            let r = Rejection::new("evidence", "NO_WIDTH_EVIDENCE", format!("evidence: {m}"));
            let e = legacy_refusal(s, None, &r, None);
            return TopDownOutcome { route: Err(e), acq: Ok(q_acq), rejection: Some((r, false)) };
        }
    };
    let (grasp_r, closing_axis, q_tool, q_grasp) =
        align(Some(t));
    let jaw_res = top_down_jaw_fit(s, t, &td, &grasp_r, closing_axis, tool_tilt_deg > 0.0);
    match (t.source, jaw_res) {
        (_, Ok(fit)) => {
            let jaw = JawAdmission {
                candidate_id: id,
                fit: Some(fit),
                hard_error_m: t.hard_error_m,
                open_width_m: s.tool.open_width_m,
                max_grasp_width_m: s.tool.max_grasp_width_m,
                full_route_checked: false,
                deferred: None,
                evidence: fit.evidence,
                closing_axis,
                error_margin: t.margin.clone(),
                lens_known,
                gripper_calibrated,
            };
            TopDownOutcome {
                route: Ok(TopDownRoute {
                    td,
                    tool_tilt_deg,
                    approach_duration: path.duration,
                    transition_duration,
                    q_acq,
                    q_tool,
                    q_grasp,
                    grasp_r,
                    closing_axis,
                    jaw,
                }),
                acq: Ok(q_acq),
                rejection: None,
            }
        }
        (FootprintSource::Box, Err(_)) => {
            let jaw = make_deferred(
                t.margin.clone(),
                closing_axis,
                "box-only evidence: the width is checked on the measured width at close range".into(),
            );
            TopDownOutcome {
                route: Ok(TopDownRoute {
                    td,
                    tool_tilt_deg,
                    approach_duration: path.duration,
                    transition_duration,
                    q_acq,
                    q_tool,
                    q_grasp,
                    grasp_r,
                    closing_axis,
                    jaw,
                }),
                acq: Ok(q_acq),
                rejection: None,
            }
        }
        (_, Err(rej)) => {
            let e = legacy_refusal(s, Some(t), &rej, Some(id));
            // Cheap geometry jaw refusal (`path_stage = false`) so deeper endpoint/path refusals
            // from other candidates are never masked.
            TopDownOutcome { route: Err(e), acq: Ok(q_acq), rejection: Some((rej, false)) }
        }
    }
}

/// Advisory Phase B whole-route preflight of the verified [`TopDownRoute`] inside the optional
/// chord-search budget (`out_of_budget`): used solely to decide whether a higher-scoring chord
/// may beat `-top` and to populate `selection.top_advisory`.
///
/// Never disqualifies `-top` and never emits entries into `rejected` or `best_refusal`.
#[allow(clippy::too_many_arguments)]
pub(super) fn advisory_preflight_top_down(
    s: &Snapshot,
    t: &Target,
    tr: &TopDownRoute,
    ctx: &Ctx,
    acq_ok: bool,
    work: &mut Work,
    out_of_budget: &dyn Fn() -> bool,
) -> Result<Candidate, TopAdvisory> {
    if out_of_budget() {
        return Err(TopAdvisory {
            code: "BUDGET_EXHAUSTED".into(),
            phase: "advisory".into(),
        });
    }
    let Some(fit) = tr.jaw.fit() else {
        return Err(TopAdvisory {
            code: "NO_WIDTH_EVIDENCE".into(),
            phase: "advisory".into(),
        });
    };
    let contact_xy = [tr.td.target[0], tr.td.target[1]];
    let tangent = g::perp2(tr.closing_axis);
    let (lo, hi) = g::extent_along(&t.poly, t.centroid, tangent);
    let len = (hi - lo).max(1e-6);
    let d = g::cross2(tr.closing_axis, g::sub2(t.centroid, contact_xy)).abs();
    let moment_q = 1.0 - (d / (len / 2.0)).min(1.0);
    let chord = Chord {
        station: 0.5,
        axis_index: 0,
        centre: contact_xy,
        dir: tr.closing_axis,
        width_m: fit.width_m,
        tangent,
        opposition: 1.0,
        moment_q,
        pad_support: 1.0,
    };
    let tool = &s.tool;
    let finger_low = candidates::gripper_lattice(tool, tool.open_width_m)
        .iter()
        .map(|p| kinematics::mat_vec(&tr.grasp_r, p)[2])
        .fold(0.0, f64::min);
    let env_low = candidates::lowest_end(&tr.grasp_r, &s.envelope, &s.input.tcp_offset);
    let gz = tr.td.grasp.p[2];
    let top_lo = t.table_z + t.height[0];
    let pad_overlap_m = (top_lo - gz).clamp(0.0, tool.pad_length_m);
    let insertion_m = kinematics::norm(&kinematics::sub(&tr.td.grasp.p, &tr.td.tool.p));
    let hy = Hypothesis {
        index: TOP_DOWN_INDEX,
        chord: 0,
        class: if tr.tool_tilt_deg > 0.0 { DirClass::Outward } else { DirClass::Vertical },
        tilt_deg: tr.tool_tilt_deg,
        deep: false,
        half_turn: false,
        a: kinematics::column(&tr.grasp_r, 0),
        r: tr.grasp_r,
        g: tr.td.grasp.p,
        insertion_m,
        width_m: fit.width_m,
        pad_overlap_m,
        opening_reserve_m: fit.reserve_m,
        table_clearance_m: gz + finger_low.min(env_low) - t.table_z,
        jaw_elevation_deg: kinematics::column(&tr.grasp_r, 1)[2].clamp(-1.0, 1.0).asin().abs().to_degrees(),
    };
    let (checked, _route) = super::preflight_candidate_from_start(
        s,
        t,
        &hy,
        &chord,
        tr.q_tool,
        acq_ok,
        ctx.policy,
        ctx.limit,
        ctx.close_speed_limit,
        ctx.has_gravity_model,
        work,
        out_of_budget,
    )
    .map_err(|r| {
        if r.phase == "budget" && r.code == "BUDGET_EXHAUSTED" {
            TopAdvisory { code: "BUDGET_EXHAUSTED".into(), phase: "advisory".into() }
        } else {
            TopAdvisory { code: r.code, phase: r.phase.to_string() }
        }
    })?;
    if checked.insufficient_evidence.is_some() {
        return Err(TopAdvisory {
            code: "INSUFFICIENT_EVIDENCE".into(),
            phase: "lift".into(),
        });
    }
    let Some(rob) = score::robustness_budget(s, t, &hy, &checked, work, out_of_budget) else {
        return Err(TopAdvisory {
            code: "BUDGET_EXHAUSTED".into(),
            phase: "advisory".into(),
        });
    };
    let scores = score::score(s, t, &chord, &hy, &checked, &rob);
    let vis = super::visible(s, t, &hy.pregrasp_pose());
    let id = top_down_id(s);
    Ok(Candidate {
        id,
        hy,
        chord,
        checked,
        robustness: rob,
        scores,
        visible_at_pregrasp: vis,
    })
}

/// Whether the request carries footprint evidence beyond the box (contour, oriented box or a
/// confident angle).
fn has_footprint_evidence(s: &Snapshot) -> bool {
    let e = &s.evidence;
    e.contour_norm.is_some()
        || e.obb_corners_norm.is_some()
        || e.angle_conf.is_some_and(|c| c >= s.setup.align_min_angle_conf)
            && e.angle_deg.is_some()
}

/// The margin at the box-centre target when no footprint could be projected (scale and
/// hand-eye terms at the camera-to-target distance plus the contour term; NaN hard error when
/// the box centre ray misses the grasp plane).
fn fallback_margin(s: &Snapshot) -> ErrorMargin {
    let pose_end = s.input.arm.fk(&s.input.q0);
    let Ok(td) = top_down_pose(&s.input, &s.setup, &s.cam, &s.envelope, &s.box_norm) else {
        return super::margin::margin(&s.calib, f64::NAN, f64::NAN, f64::NAN, f64::NAN);
    };
    let o = s.cam.origin(&pose_end);
    let dist = kinematics::norm(&kinematics::sub(&o, &td.target));
    let scale = snapshot::SCALE_ERROR * td.target[0].hypot(td.target[1]);
    let he = snapshot::HAND_EYE_ERROR_DEG.to_radians().tan() * dist;
    let contour = snapshot::CONTOUR_ERROR_PX * dist / s.cam.fx.min(s.cam.fy);
    let cam_tan =
        (o[0] - td.target[0]).hypot(o[1] - td.target[1]) / (o[2] - td.target[2]).abs().max(1e-3);
    super::margin::margin(&s.calib, scale.max(he) + contour, contour, dist, cam_tan)
}

#[cfg(test)]
mod interval_admission_tests {
    use super::*;

    #[test]
    fn interval_jaw_check_asymmetric_cut_and_admission_axis() {
        // [-5, +45] mm at 85 mm opening, 10 mm hard error:
        // reserve_pos = 42.5 - 45 - 10 = -12.5 mm, reserve_neg = 42.5 + (-5) - 10 = +27.5 mm.
        let cut = JawCut::new(-0.005, 0.045, "contour");
        let err = jaw_check(&cut, 0.010, 0.085, Some(0.075)).expect_err("asymmetric cut must fail OPENING");
        assert_eq!(err.code, "OPENING");
        assert!((err.value.unwrap() - (-0.0125)).abs() < 1e-12, "{err:?}");
        assert!((err.bound.unwrap() - MIN_OPENING_RESERVE_M).abs() < 1e-12, "{err:?}");

        let ok_cut = JawCut::new(-0.010, 0.025, "contour");
        let fit = jaw_check(&ok_cut, 0.010, 0.085, None).expect("symmetric/offset fit passes");
        assert!((fit.reserve_pos_m - 0.0075).abs() < 1e-12);
        assert!((fit.reserve_neg_m - 0.0225).abs() < 1e-12);
        assert!((fit.reserve_m - 0.0075).abs() < 1e-12);
        assert!((fit.min_opening_m - 2.0 * (0.025 + 0.010 + 0.003)).abs() < 1e-12);
        let adm = JawAdmission {
            candidate_id: "test-top".into(),
            fit: Some(fit),
            hard_error_m: 0.010,
            open_width_m: 0.085,
            max_grasp_width_m: 0.075,
            full_route_checked: false,
            deferred: None,
            evidence: "contour",
            closing_axis: [0.0, 1.0],
            error_margin: super::super::margin::margin(&super::super::margin::quality(None), 0.010, 0.001, 0.25, 0.5),
            lens_known: true,
            gripper_calibrated: true,
        };
        assert_eq!(adm.to_json()["evidence"], "contour");
        assert!(adm.to_json().get("evidence_age").is_none());
        assert!(adm.to_json().get("hint").is_none());
        assert!(adm.axis_within_deg([0.0, 1.0], 5.0));
        assert!(adm.axis_within_deg([0.0, -1.0], 5.0));
        assert!(!adm.axis_within_deg([1.0, 0.0], 5.0));

        let uncal_gripper = JawAdmission { gripper_calibrated: false, ..adm.clone() };
        assert_eq!(uncal_gripper.evidence(), UNVERIFIED_GRIPPER_UNCALIBRATED);
        let ug = uncal_gripper.to_json();
        assert_eq!(ug["evidence"], UNVERIFIED_GRIPPER_UNCALIBRATED);
        assert_eq!(ug["hint"], CALIBRATE_GRIPPER_HINT);

        let unverified = JawAdmission { lens_known: false, ..adm };
        assert_eq!(unverified.evidence(), UNVERIFIED_NO_LENS_CENTRE);
        let uj = unverified.to_json();
        assert_eq!(uj["evidence"], UNVERIFIED_NO_LENS_CENTRE);
        assert_eq!(uj["hint"], CALIBRATE_MOUNT_HINT);
    }
}
