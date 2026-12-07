//! Bounded adaptive grasp route telemetry and reply serialization.
//!
//! Builds one bounded [`GraspSelectionSummary`] directly from [`Selection`] (plus the chosen
//! [`SelectedRoute`]) so the authoritative selection-time INFO log, dry-run replies, synchronous
//! planning refusal `details.grasp_selection`, and admitted action `measurement.grasp_selection`
//! all emit the exact same schema.

use std::collections::BTreeMap;

use serde::Serialize;
use serde_json::{json, Value};

use super::admission;
use super::feasibility;
use super::{
    AdaptiveSelection, Candidate, SelectedRoute, Selection, Snapshot, MAX_ALTERNATIVES,
    MAX_PER_CLASS, REFINE, RESERVED_RADIAL_OBLIQUE, SHORTLIST,
};
use crate::kinematics::{self, Pose};

/// Maximum number of ranked candidates included in [`GraspSelectionSummary`].
pub const MAX_SUMMARY_CANDIDATES: usize = 3;
/// Maximum number of `phase:code` rejection entries included in [`GraspSelectionSummary`].
pub const MAX_SUMMARY_REJECTION_CODES: usize = 64;

fn round2(v: f64) -> f64 {
    if v.is_finite() {
        (v * 100.0).round() / 100.0
    } else {
        0.0
    }
}

fn round4(v: f64) -> f64 {
    if v.is_finite() {
        (v * 10_000.0).round() / 10_000.0
    } else {
        0.0
    }
}

/// Bounded per-candidate ranking entry for [`GraspSelectionSummary`].
/// Score fields are `None` (`null` in JSON) when a winning TopDown fallback route was not
/// scored by advisory preflight (e.g. deferred jaw or optional-search budget exhaustion).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RankedCandidateSummary {
    pub id: String,
    pub approach_class: &'static str,
    pub tilt_deg: f64,
    pub total: Option<f64>,
    pub contact: Option<f64>,
    pub robustness: Option<f64>,
    pub margins: Option<f64>,
    pub tie_break: Option<f64>,
    pub preference: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub insufficient_evidence: Option<String>,
}

impl RankedCandidateSummary {
    pub fn from_candidate(c: &Candidate) -> Self {
        Self {
            id: c.id.clone(),
            approach_class: c.hy.class.name(),
            tilt_deg: round2(c.hy.tilt_deg),
            total: Some(round4(c.scores.total)),
            contact: Some(round4(c.scores.contact)),
            robustness: Some(round4(c.scores.robustness)),
            margins: Some(round4(c.scores.margins)),
            tie_break: Some(round4(c.scores.tie_break)),
            preference: Some(round4(c.scores.preference)),
            insufficient_evidence: c.checked.insufficient_evidence.clone(),
        }
    }

    pub fn unscored_top_down(id: String, tilt_deg: f64) -> Self {
        Self {
            id,
            approach_class: if tilt_deg > 0.0 { "radial_outward" } else { "vertical" },
            tilt_deg: round2(tilt_deg),
            total: None,
            contact: None,
            robustness: None,
            margins: None,
            tie_break: None,
            preference: None,
            insufficient_evidence: None,
        }
    }
}

/// Correlation metadata attached to a [`GraspSelectionSummary`] INFO log event.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SelectionLogContext {
    /// Client-supplied wire `request_id` (WS JSON integer/string, or explicit caller ID).
    pub request_id: Option<Value>,
    /// Internal monotonic `AdmissionStamp.request_id` when running a live admission path.
    pub admission_request_id: Option<u64>,
    /// WebSocket connection identifier when initiated over WS.
    pub connection_id: Option<u64>,
}

/// One bounded telemetry summary of an adaptive grasp selection, shared across the authoritative
/// selection-time INFO log, dry-run replies, synchronous planning refusal `details.grasp_selection`,
/// and admitted action `measurement.grasp_selection`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct GraspSelectionSummary {
    pub snapshot_id: String,
    pub outcome: &'static str,
    pub selected_route: Option<&'static str>,
    pub selected_candidate_id: Option<String>,
    pub ranked_candidates: Vec<RankedCandidateSummary>,
    pub rejections_by_phase: BTreeMap<String, usize>,
    pub rejections_by_code: BTreeMap<String, usize>,
    pub elapsed_ms: f64,
    pub budget_ms: u64,
}

impl GraspSelectionSummary {
    /// Build directly from an [`AdaptiveSelection`].
    pub fn from_adaptive(sel: &AdaptiveSelection) -> Self {
        Self::from_selection(&sel.selection, sel.route.as_ref())
    }

    /// Build directly from a [`Selection`] and its optional chosen [`SelectedRoute`].
    pub fn from_selection(sel: &Selection, route: Option<&SelectedRoute>) -> Self {
        let (selected_route, selected_candidate_id) = match route {
            Some(SelectedRoute::TopDown(_)) => (
                Some("top_down"),
                Some(format!("{}-top", sel.snapshot_id)),
            ),
            Some(SelectedRoute::Chord(r)) => (Some("chord"), Some(r.candidate_id.clone())),
            None => (None, None),
        };

        let mut ranked_refs: Vec<&Candidate> = sel.ranked.iter().collect();
        if let Some(top) = sel.top_candidate.as_deref() {
            if !ranked_refs.iter().any(|c| c.id == top.id) {
                ranked_refs.push(top);
                let top_won = selected_route == Some("top_down");
                ranked_refs.sort_by(|a, b| {
                    let ia = a.checked.insufficient_evidence.is_some();
                    let ib = b.checked.insufficient_evidence.is_some();
                    ia.cmp(&ib)
                        .then_with(|| {
                            if top_won {
                                let a_top = a.hy.index == admission::TOP_DOWN_INDEX;
                                let b_top = b.hy.index == admission::TOP_DOWN_INDEX;
                                b_top.cmp(&a_top)
                            } else {
                                std::cmp::Ordering::Equal
                            }
                        })
                        .then_with(|| b.scores.total.total_cmp(&a.scores.total))
                        .then_with(|| a.hy.index.cmp(&b.hy.index))
                });
            }
        }
        let mut ranked_candidates: Vec<RankedCandidateSummary> = ranked_refs
            .into_iter()
            .take(MAX_SUMMARY_CANDIDATES)
            .map(RankedCandidateSummary::from_candidate)
            .collect();
        // Guarantee a selected TopDown winner is always present at index 0 even when advisory
        // scoring was skipped (deferred jaw) or cut short by optional-search budget exhaustion.
        if let Some(SelectedRoute::TopDown(tr)) = route {
            let top_id = format!("{}-top", sel.snapshot_id);
            if !ranked_candidates.iter().any(|c| c.id == top_id) {
                ranked_candidates.insert(
                    0,
                    RankedCandidateSummary::unscored_top_down(top_id, tr.tool_tilt_deg),
                );
                ranked_candidates.truncate(MAX_SUMMARY_CANDIDATES);
            }
        }

        let rejections_by_phase: BTreeMap<String, usize> = sel
            .rejections_by_phase
            .iter()
            .map(|(k, &v)| ((*k).to_string(), v))
            .collect();

        let rejections_by_code = if sel.rejections_by_code.len() <= MAX_SUMMARY_REJECTION_CODES {
            sel.rejections_by_code.clone()
        } else {
            let mut entries: Vec<(&String, usize)> =
                sel.rejections_by_code.iter().map(|(k, &v)| (k, v)).collect();
            entries.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(b.0)));
            entries
                .into_iter()
                .take(MAX_SUMMARY_REJECTION_CODES)
                .map(|(k, v)| (k.clone(), v))
                .collect()
        };

        Self {
            snapshot_id: sel.snapshot_id.clone(),
            outcome: sel.outcome.name(),
            selected_route,
            selected_candidate_id,
            ranked_candidates,
            rejections_by_phase,
            rejections_by_code,
            elapsed_ms: round2(sel.elapsed_ms),
            budget_ms: sel.budget_ms,
        }
    }

    pub fn to_json(&self) -> Value {
        serde_json::to_value(self).unwrap_or_else(|_| json!({}))
    }

    /// Emit one structured INFO log per selection with a canonical `grasp_selection` JSON payload
    /// identical to the wire/measurement summary, correlated by wire `request_id`,
    /// `admission_request_id`, `connection_id`, and `action_id` when assigned.
    pub fn log_info_with_json(
        &self,
        summary_json: &Value,
        ctx: &SelectionLogContext,
        action_id: Option<u64>,
        dry_run: bool,
    ) {
        let payload = serde_json::to_string(summary_json).unwrap_or_else(|_| "{}".into());
        let wire_req = ctx.request_id.as_ref().map(|v| match v {
            Value::String(s) => s.clone(),
            other => other.to_string(),
        });
        tracing::info!(
            request_id = wire_req.as_deref(),
            admission_request_id = ctx.admission_request_id,
            connection_id = ctx.connection_id,
            action_id = action_id,
            dry_run = dry_run,
            snapshot_id = %self.snapshot_id,
            outcome = self.outcome,
            selected_route = self.selected_route,
            selected_candidate_id = self.selected_candidate_id.as_deref(),
            elapsed_ms = self.elapsed_ms,
            budget_ms = self.budget_ms,
            grasp_selection = %payload,
            "grasp_selection"
        );
    }

    /// Convenience wrapper that serializes `self` and emits the single structured INFO log.
    pub fn log_info(&self, request_id: Option<u64>, action_id: Option<u64>, dry_run: bool) {
        let summary_json = self.to_json();
        let ctx = SelectionLogContext {
            request_id: request_id.map(Value::from),
            admission_request_id: None,
            connection_id: None,
        };
        self.log_info_with_json(&summary_json, &ctx, action_id, dry_run);
    }
}

fn pose_json(p: &Pose) -> Value {
    json!({"p": p.p, "quat_wxyz": kinematics::r_to_quat(&p.r), "rpy": kinematics::r_to_rpy(&p.r)})
}

fn r6(q: &[f64; 6]) -> Vec<f64> {
    q.iter().map(|v| (v * 1e6).round() / 1e6).collect()
}

fn candidate_json(s: &Snapshot, c: &Candidate, with_plan: bool) -> Value {
    let hy = &c.hy;
    let mut v = json!({
        "id": c.id,
        "approach_class": hy.class.name(),
        "tilt_deg": hy.tilt_deg,
        "jaw_half_turn": hy.half_turn,
        "station": c.chord.station,
        "depth": if hy.deep { "deep" } else { "shallow" },
        "chord": {"centre_m": c.chord.centre, "dir": c.chord.dir, "width_m": hy.width_m, "opposition": c.chord.opposition, "moment_q": c.chord.moment_q, "pad_support": c.chord.pad_support},
        "contact": {"pad_overlap_m": hy.pad_overlap_m, "opening_reserve_m": hy.opening_reserve_m, "jaw_elevation_deg": hy.jaw_elevation_deg},
        "scores": {"contact": c.scores.contact, "robustness": c.scores.robustness, "margins": c.scores.margins, "tie_break": c.scores.tie_break, "preference": c.scores.preference, "total": c.scores.total},
        "robustness": {"worst_opening_reserve_m": c.robustness.worst_opening_reserve_m, "worst_pad_overlap_m": c.robustness.worst_pad_overlap_m,
            "worst_table_clearance_m": c.robustness.worst_table_clearance_m, "perturbed_ik_ok": c.robustness.ik_ok, "perturbed_ik_tried": c.robustness.ik_tried},
        "margins": {"joint_limit": c.checked.margins.joint_limit, "sigma_min_m": c.checked.margins.sigma_min, "jacobian_char_length_m": feasibility::JACOBIAN_CHAR_LENGTH_M,
            "table_clearance_m": c.checked.margins.table_clearance_m, "payload_capacity_kg": c.checked.margins.payload_capacity_kg},
        "duration_s": c.checked.duration_s,
        "joint_travel_rad": c.checked.joint_travel_rad,
        "visible_at_pregrasp": c.visible_at_pregrasp,
        "insufficient_evidence": c.checked.insufficient_evidence,
    });
    if with_plan {
        let p = c.plan(s);
        v["plan"] = json!({
            "frame": "tcp",
            "pregrasp": pose_json(&p.pregrasp),
            "insertion_dir": p.insertion_dir,
            "insertion_m": p.insertion_m,
            "grasp": pose_json(&p.grasp),
            "jaw_opening_m": p.jaw_opening_m,
            "chord_width_m": p.chord_width_m,
            "separation": {"tcp": pose_json(&p.separation), "distance_m": feasibility::SEPARATION_M, "direction": [0.0, 0.0, 1.0]},
            "lift": pose_json(&p.lift),
            "withdrawal": {"to": "pregrasp", "direction": p.insertion_dir.map(|x| -x)},
            "joints": {"pregrasp": r6(&p.q_pregrasp), "grasp": r6(&p.q_grasp), "lift": r6(&p.q_lift)},
        });
    }
    v
}

impl Selection {
    /// Reply fields of the adaptive dry run (merged into the command ack).
    pub fn to_json(&self, s: &Snapshot) -> Value {
        let selected = self.selected().map(|c| {
            let mut v = candidate_json(s, c, true);
            v["checked_phases"] = json!(c.checked.phases);
            v
        });
        // alternatives: the best other candidate per class, then the shortlisted rejections
        let mut alts: Vec<Value> = Vec::new();
        let mut classes = Vec::new();
        for c in self.ranked.iter().skip(usize::from(self.plan.is_some())) {
            if alts.len() >= MAX_ALTERNATIVES / 2 {
                break;
            }
            if classes.contains(&c.hy.class) {
                continue;
            }
            classes.push(c.hy.class);
            let mut v = candidate_json(s, c, false);
            v["status"] = json!("feasible");
            alts.push(v);
        }
        for r in self.rejected.iter().filter(|r| r.shortlisted) {
            if alts.len() >= MAX_ALTERNATIVES {
                break;
            }
            alts.push(json!({"id": r.id, "status": "rejected", "approach_class": r.hy.class.name(), "tilt_deg": r.hy.tilt_deg, "jaw_half_turn": r.hy.half_turn,
                "phase": r.rejection.phase, "code": r.rejection.code, "message": r.rejection.message, "value": r.rejection.value, "bound": r.rejection.bound,
                "geometry": r.rejection.geometry, "s": r.rejection.s}));
        }
        let mut out = json!({
            "strategy": "adaptive",
            "outcome": self.outcome.name(),
            "snapshot_id": self.snapshot_id,
            "selected_candidate": selected,
            "checked_phases": self.selected().map(|c| c.checked.phases.clone()).unwrap_or_default(),
            "margins": self.selected().map(|c| json!({"joint_limit": c.checked.margins.joint_limit, "sigma_min_m": c.checked.margins.sigma_min,
                "table_clearance_m": c.checked.margins.table_clearance_m, "opening_reserve_m": c.robustness.worst_opening_reserve_m,
                "pad_overlap_m": c.robustness.worst_pad_overlap_m, "payload_capacity_kg": c.checked.margins.payload_capacity_kg})),
            "evidence": self.evidence,
            "rejections": self.rejections_by_phase,
            "rejection_codes": self.rejections_by_code,
            "alternatives": alts,
            "best_refusal": self.best_refusal.as_ref().map(admission::BestRefusal::to_json),
            "search": {
                "chords": self.stats.chords, "generated": self.stats.generated, "geometric_survivors": self.stats.geometric_survivors,
                "ik_survivors": self.stats.ik_survivors, "shortlisted": self.stats.shortlisted, "refined": self.stats.refined,
                "fully_checked": self.stats.fully_checked, "ik_iterations": self.stats.work.ik_iterations, "endpoint_solves": self.stats.work.endpoint_solves,
                "path_checks": self.stats.work.path_checks, "path_samples": self.stats.work.path_samples, "lattice_tests": self.stats.lattice_tests,
                "elapsed_ms": self.elapsed_ms, "budget_ms": self.budget_ms,
                "quotas": {"shortlist": SHORTLIST, "reserved_radial_oblique": RESERVED_RADIAL_OBLIQUE, "max_per_class": MAX_PER_CLASS, "refine": REFINE},
            },
        });
        if let Some(adv) = &self.top_advisory {
            out["top_advisory"] = adv.to_json();
        }
        out
    }
}

impl AdaptiveSelection {
    /// One bounded telemetry summary of this selection, shared across the selection-time INFO log,
    /// dry-run replies, synchronous planning refusals, and admitted `measurement.grasp_selection`.
    pub fn summary(&self) -> GraspSelectionSummary {
        GraspSelectionSummary::from_adaptive(self)
    }

    /// Adaptive dry-run reply JSON (parity with Phase A fields plus authoritative route summary,
    /// `grasp_selection`, `failing_phase`, nested `legacy` verdict from the shared top-down check,
    /// optional `top_advisory`, and checked-alternative `hint` only when verified).
    pub fn to_json(&self, s: &Snapshot) -> Value {
        let summary = self.summary();
        self.to_json_with_summary(s, &summary)
    }

    /// Serialize adaptive dry-run reply JSON reusing a prebuilt [`GraspSelectionSummary`] so
    /// logging and reply serialization share one single-source summary instance.
    pub fn to_json_with_summary(&self, s: &Snapshot, summary: &GraspSelectionSummary) -> Value {
        self.to_json_with_summary_json(s, summary.to_json())
    }

    /// Serialize adaptive dry-run reply JSON reusing a pre-serialized `grasp_selection` JSON value.
    pub fn to_json_with_summary_json(&self, s: &Snapshot, summary_json: Value) -> Value {
        let mut v = self.selection.to_json(s);
        match &self.route {
            Some(SelectedRoute::Chord(route)) => {
                v["expected_duration_s"] = json!(route.budget.nominal_total_s);
                v["tool_tilt_deg"] = json!(route.tilt_deg);
                v["pregrasp_mode"] = json!(route.pregrasp_mode.name());
                v["checked_phases"] = json!(route.checked_phases);
                if let Some(sc) = v.get_mut("selected_candidate").and_then(Value::as_object_mut) {
                    sc.insert("checked_phases".into(), json!(route.checked_phases));
                    sc.insert("pregrasp_mode".into(), json!(route.pregrasp_mode.name()));
                    sc.insert(
                        "expected_duration_s".into(),
                        json!(route.budget.nominal_total_s),
                    );
                }
            }
            Some(SelectedRoute::TopDown(tr)) => {
                let phases = tr.checked_phases();
                let exp_dur = crate::grasp::legacy_expected_duration(
                    &s.setup,
                    tr.approach_duration,
                    tr.td.camera_down,
                    tr.transition_duration,
                );
                let jaw_json = tr.jaw.to_json();
                v["tool_tilt_deg"] = json!(tr.tool_tilt_deg);
                v["expected_duration_s"] = json!(exp_dur);
                v["pregrasp_mode"] = json!("legacy");
                v["checked_phases"] = json!(phases);
                v["selected_candidate"] = json!({
                    "id": admission::top_down_id(s),
                    "approach_class": if tr.tool_tilt_deg > 0.0 { "radial_outward" } else { "vertical" },
                    "tilt_deg": tr.tool_tilt_deg,
                    "jaw": jaw_json,
                    "checked_phases": phases,
                    "pregrasp_mode": "legacy",
                    "expected_duration_s": exp_dur,
                });
                let fit = tr.jaw.fit();
                v["margins"] = json!({
                    "opening_reserve_m": fit.map(|f| f.reserve_m),
                    "reserve_pos_m": fit.map(|f| f.reserve_pos_m),
                    "reserve_neg_m": fit.map(|f| f.reserve_neg_m),
                    "min_opening_m": fit.map(|f| f.min_opening_m),
                });
            }
            None => {}
        }
        v["failing_phase"] = json!(self.failing_phase);
        if let Some(ef) = self.selection.evidence.get("evidence_from") {
            v["evidence_from"] = ef.clone();
        }
        if let Some(fr) = self.selection.evidence.get("multiview_fallback_reason") {
            v["multiview_fallback_reason"] = fr.clone();
        }
        if let Some(h) = self.checked_hint.clone() {
            v["hint"] = json!(h);
        }
        v["legacy"] = self.legacy.to_json();
        v["grasp_selection"] = summary_json;
        v
    }
}
