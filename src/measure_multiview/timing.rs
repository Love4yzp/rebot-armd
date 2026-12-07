//! Settle timing, feedback cadence, and per-view / per-run timing instrumentation.

use std::time::{Duration, Instant};

use serde_json::{json, Value};

use crate::macro_action::{fail, MacroCtx, Stop, POLL};

use super::{
    arm_joint_indices_ctx, feedback_advanced, is_still, max_settle_s, recheck, Plan,
    STILL_RANGE_RAD, STILL_SAMPLE, STILL_VEL, STILL_WINDOW,
};

/// Detailed settle timing returned by [`settle`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct SettleTiming {
    pub(super) total_s: f64,
    pub(super) dwell_ms: f64,
    pub(super) stillness_gate_ms: f64,
    pub(super) feedback_cadence_hz: Option<f64>,
    pub(super) feedback_sample_period_ms: Option<f64>,
}

/// Compute observed hardware/RT feedback cadence across all arm joints over `[t_first, t_last]`.
/// Uses the minimum sequence advance across arm joints (the bottleneck joint for `feedback_advanced`).
pub fn feedback_cadence(
    first_seqs: Option<&[u64]>,
    cur_seqs: &[u64],
    t_first: Option<Instant>,
    t_last: Option<Instant>,
) -> (Option<f64>, Option<f64>) {
    let (Some(first), Some(t0), Some(t1)) = (first_seqs, t_first, t_last) else {
        return (None, None);
    };
    if first.is_empty() || first.len() != cur_seqs.len() {
        return (None, None);
    }
    let span_s = t1.saturating_duration_since(t0).as_secs_f64();
    if !(span_s.is_finite() && span_s > 1e-6) {
        return (None, None);
    }
    let min_updates = first
        .iter()
        .zip(cur_seqs.iter())
        .map(|(&f, &c)| c.wrapping_sub(f))
        .min()
        .unwrap_or(0);
    if min_updates == 0 {
        return (None, None);
    }
    let hz = min_updates as f64 / span_s;
    let period_ms = 1000.0 / hz;
    (Some(hz), Some(period_ms))
}

/// Wait until the arm is still (see [`STILL_WINDOW`]): `min_s`, then sliding windows until
/// `min_s` + ([`super::MAX_SETTLE_S`] - [`super::MIN_SETTLE_S`]). Returns the settle phase breakdown. The start view
/// passes 0 (the arm stood at the start pose before the action; the still windows and the
/// bracket check still apply), the view poses the request's `settle_dwell_s` / `settle_min_s` (default [`super::MIN_SETTLE_S`]).
pub(super) async fn settle(ctx: &MacroCtx, plan: &Plan, min_s: f64) -> Result<SettleTiming, Stop> {
    let t0 = Instant::now();
    let until = t0 + Duration::from_secs_f64(min_s);
    let max_s = max_settle_s(min_s);
    while Instant::now() < until {
        ctx.check().await?;
        tokio::time::sleep(POLL).await;
    }
    let dwell_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let t_rule = Instant::now();
    recheck(ctx, plan).await?;
    let arm = arm_joint_indices_ctx(ctx).await;
    let mut win: std::collections::VecDeque<(Vec<f32>, Vec<f32>)> = std::collections::VecDeque::new();
    // the sequence counters of the last sample taken (the first read only sets them): a sample
    // enters the window only when every arm joint has new feedback since the previous one, so the
    // window holds STILL_WINDOW distinct samples, never re-reads of a cached one
    let mut last_seqs: Option<Vec<u64>> = None;
    // per arm joint: the sequence counter at the start of the still rule and the largest feedback
    // age seen (for the failure's diagnostics and cadence measurement)
    let mut first_seqs: Option<Vec<u64>> = None;
    let mut t_first_seqs: Option<Instant> = None;
    let mut cur_seqs: Vec<u64> = Vec::new();
    let mut t_last_seqs: Option<Instant> = None;
    let mut max_age_ms: Vec<f64> = vec![0.0; arm.len()];
    loop {
        ctx.check().await?;
        let (pos, vel, instants, seqs) = if ctx.is_executor() {
            if let Some(s) = ctx.sup.hub().latest() {
                let instants = arm
                    .iter()
                    .map(|&i| s.rt.feedback_instants.get(i).copied().flatten())
                    .collect();
                let seqs = arm
                    .iter()
                    .map(|&i| s.rt.feedback_seqs.get(i).copied().unwrap_or(0))
                    .collect();
                (s.rt.positions.clone(), s.rt.velocities.clone(), instants, seqs)
            } else {
                (Vec::new(), Vec::new(), Vec::new(), Vec::new())
            }
        } else {
            ctx.sup.arm_feedback_snapshot(&arm).await
        };
        let now = Instant::now();
        for (m, t) in max_age_ms.iter_mut().zip(&instants) {
            let age = t.map_or(f64::INFINITY, |t| now.saturating_duration_since(t).as_secs_f64() * 1000.0);
            *m = m.max(age);
        }
        if first_seqs.is_none() && !seqs.is_empty() {
            first_seqs = Some(seqs.clone());
            t_first_seqs = Some(now);
        }
        if !seqs.is_empty() {
            cur_seqs.clone_from(&seqs);
            t_last_seqs = Some(now);
        }
        if last_seqs.as_deref().is_some_and(|prev| feedback_advanced(prev, &seqs)) {
            win.push_back((pos, vel));
            if win.len() > STILL_WINDOW { win.pop_front(); }
        }
        if last_seqs.as_deref().is_none_or(|prev| feedback_advanced(prev, &seqs)) { last_seqs = Some(seqs); }
        if win.len() == STILL_WINDOW && is_still(&win, &arm) {
            let total_s = t0.elapsed().as_secs_f64();
            let stillness_gate_ms = t_rule.elapsed().as_secs_f64() * 1000.0;
            let (feedback_cadence_hz, feedback_sample_period_ms) =
                feedback_cadence(first_seqs.as_deref(), &cur_seqs, t_first_seqs, t_last_seqs);
            return Ok(SettleTiming {
                total_s,
                dwell_ms,
                stillness_gate_ms,
                feedback_cadence_hz,
                feedback_sample_period_ms,
            });
        }
        if t0.elapsed().as_secs_f64() > max_s {
            let span_s = t_rule.elapsed().as_secs_f64();
            let first = first_seqs.clone().unwrap_or_default();
            let joints: Vec<Value> = arm.iter().enumerate().map(|(k, &j)| {
                let n = cur_seqs.get(k).zip(first.get(k)).map_or(0, |(c, f)| c.wrapping_sub(*f));
                json!({"joint": j + 1, "updates": n, "rate_hz": (n as f64 / span_s.max(1e-3) * 10.0).round() / 10.0,
                    "max_age_ms": if max_age_ms[k].is_finite() { json!(max_age_ms[k].round()) } else { Value::Null }})
            }).collect();
            let summary: Vec<String> = joints.iter().map(|v| format!("J{} {} ({} Hz, max age {} ms)", v["joint"], v["updates"], v["rate_hz"], v["max_age_ms"])).collect();
            // the window never filled: too few samples with new feedback on every arm joint to
            // judge rest (a stalled or slow joint), not an arm seen moving
            let code = if win.len() < STILL_WINDOW { "FEEDBACK_SLOW" } else { "NOT_SETTLED" };
            let raw = json!({"code": code, "max_settle_s": max_s, "rule_s": (span_s * 100.0).round() / 100.0, "window_samples": win.len(),
                "window_needed": STILL_WINDOW, "joints": joints});
            ctx.sup.record_action_measurement(ctx.id, json!({"why": code, "settle": raw})).await;
            let msg = if code == "FEEDBACK_SLOW" {
                format!("arm joint feedback too slow to judge rest within {max_s} s: {} of {STILL_WINDOW} samples with new feedback on every arm joint; feedback updates per joint over {span_s:.2} s: {}", win.len(), summary.join(", "))
            } else {
                format!("the arm did not come to rest within {max_s} s (median |velocity| <= {STILL_VEL} rad/s and range <= {STILL_RANGE_RAD} rad over {STILL_WINDOW} samples with new feedback; {} taken); feedback updates per joint over {span_s:.2} s: {}", win.len(), summary.join(", "))
            };
            return Err(fail(code, msg));
        }
        tokio::time::sleep(STILL_SAMPLE).await;
    }
}

/// Wall-clock phases of one view (ms), `views[].timing` and `measurement.timings.views[]`: the
/// view motion (`motion_ms`, decomposed into `ik_plan_ms` including refused fallback plans and
/// `travel_ms`, all 0 for the start view), the settle wait (`settle_ms`, decomposed into
/// `dwell_ms` and `stillness_gate_ms`, plus `feedback_cadence_hz` / `feedback_sample_period_ms`),
/// the accepted frame's exposure age at use (`frame_exposure_age_ms`), the time inside detection
/// triggers (`trigger_ms` / `detection_ms`) and inside frame fetches (`fetch_ms`: gray frame, or
/// the snapshot before the trigger plus the wait for the refreshed one), all tries summed, the
/// capture from the end of the settle wait to the accepted frame (`capture_ms`: triggers, fetches,
/// bracket samples, retry gaps, decode), and capture retries (`retry_count`, `retry_reasons`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ViewTiming {
    pub motion_ms: f64,
    pub ik_plan_ms: f64,
    pub travel_ms: f64,
    pub settle_ms: f64,
    pub dwell_ms: f64,
    pub stillness_gate_ms: f64,
    pub feedback_cadence_hz: Option<f64>,
    pub feedback_sample_period_ms: Option<f64>,
    pub frame_exposure_age_ms: Option<f64>,
    pub trigger_ms: f64,
    pub detection_ms: f64,
    pub fetch_ms: f64,
    pub capture_ms: f64,
    pub retry_count: usize,
    pub retry_reasons: Vec<String>,
}

impl ViewTiming {
    pub fn to_json(&self) -> Value {
        let r1 = |x: f64| (x * 10.0).round() / 10.0;
        let r2 = |x: f64| (x * 100.0).round() / 100.0;
        json!({
            "motion_ms": r1(self.motion_ms),
            "ik_plan_ms": r1(self.ik_plan_ms),
            "travel_ms": r1(self.travel_ms),
            "settle_ms": r1(self.settle_ms),
            "dwell_ms": r1(self.dwell_ms),
            "stillness_gate_ms": r1(self.stillness_gate_ms),
            "feedback_cadence_hz": self.feedback_cadence_hz.map(r1),
            "feedback_sample_period_ms": self.feedback_sample_period_ms.map(r2),
            "frame_exposure_age_ms": self.frame_exposure_age_ms.map(r1),
            "trigger_ms": r1(self.trigger_ms),
            "detection_ms": r1(self.detection_ms),
            "fetch_ms": r1(self.fetch_ms),
            "capture_ms": r1(self.capture_ms),
            "retry_count": self.retry_count,
            "retry_reasons": self.retry_reasons,
        })
    }
}

/// Wall-clock phases of the action (ms), `measurement.timing`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RunTiming {
    /// `GET /api/mode` of the vision provider (and the camera hold, when used).
    pub negotiate_ms: f64,
    /// The start view: settle check, trigger and fetch, until the target is picked.
    pub detect_ms: f64,
    /// From the start capture to the last view capture (motions, settles, captures).
    pub views_ms: f64,
    /// The return to the start joints (0 without `return_to_start`).
    pub return_ms: f64,
    /// The reconstruction (in `spawn_blocking`), and how much of it ran during the return.
    pub compute_ms: f64,
    pub overlap_ms: f64,
    /// From the start of the run until the measurement is complete (after the return and the
    /// reconstruction; the debug bundle is written afterwards).
    pub total_ms: f64,
}

/// Length (ms) of the intersection of two time intervals.
pub fn overlap_ms(a: (Instant, Instant), b: (Instant, Instant)) -> f64 {
    let (lo, hi) = (a.0.max(b.0), a.1.min(b.1));
    if hi > lo { (hi - lo).as_secs_f64() * 1000.0 } else { 0.0 }
}

/// `measurement.timing`: the action phases and the per-view phases summed over the views.
pub fn timing_value(run: &RunTiming, views: &[ViewTiming]) -> Value {
    let r1 = |x: f64| (x * 10.0).round() / 10.0;
    let sum = |f: fn(&ViewTiming) -> f64| r1(views.iter().map(f).sum::<f64>());
    let retry_count: usize = views.iter().map(|v| v.retry_count).sum();
    json!({
        "negotiate_ms": r1(run.negotiate_ms),
        "detect_ms": r1(run.detect_ms),
        "views_ms": r1(run.views_ms),
        "motion_ms": sum(|v| v.motion_ms),
        "ik_plan_ms": sum(|v| v.ik_plan_ms),
        "travel_ms": sum(|v| v.travel_ms),
        "settle_ms": sum(|v| v.settle_ms),
        "dwell_ms": sum(|v| v.dwell_ms),
        "stillness_gate_ms": sum(|v| v.stillness_gate_ms),
        "trigger_ms": sum(|v| v.trigger_ms),
        "detection_ms": sum(|v| v.detection_ms),
        "fetch_ms": sum(|v| v.fetch_ms),
        "capture_ms": sum(|v| v.capture_ms),
        "retry_count": retry_count,
        "return_ms": r1(run.return_ms),
        "compute_ms": r1(run.compute_ms),
        "compute_return_overlap_ms": r1(run.overlap_ms),
        "total_ms": r1(run.total_ms),
    })
}

/// `measurement.timings`: structured action timing summary plus per-view timing breakdown (`views`).
pub fn timings_value(run: &RunTiming, views: &[ViewTiming]) -> Value {
    let mut doc = timing_value(run, views);
    if let Some(o) = doc.as_object_mut() {
        o.insert("views".into(), json!(views.iter().map(ViewTiming::to_json).collect::<Vec<_>>()));
    }
    doc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timing_overlap_and_sums() {
        let t = Instant::now();
        let ms = |x: u64| t + Duration::from_millis(x);
        // compute 0..800 ms, return 300..2300 ms: 500 ms overlap; disjoint and nested intervals
        assert!((overlap_ms((ms(0), ms(800)), (ms(300), ms(2300))) - 500.0).abs() < 1e-6);
        assert_eq!(overlap_ms((ms(0), ms(100)), (ms(200), ms(300))), 0.0);
        assert!((overlap_ms((ms(100), ms(200)), (ms(0), ms(300))) - 100.0).abs() < 1e-6);
        let v = |m: f64, s: f64| ViewTiming {
            motion_ms: m,
            ik_plan_ms: if m > 0.0 { 12.0 } else { 0.0 },
            travel_ms: (m - 12.0).max(0.0),
            settle_ms: s,
            dwell_ms: if s >= 1000.0 { 1000.0 } else { 0.0 },
            stillness_gate_ms: (s - 1000.0).max(200.0),
            feedback_cadence_hz: Some(50.0),
            feedback_sample_period_ms: Some(20.0),
            frame_exposure_age_ms: Some(15.5),
            trigger_ms: 100.0,
            detection_ms: 100.0,
            fetch_ms: 20.0,
            capture_ms: 150.0,
            retry_count: 1,
            retry_reasons: vec!["moved".into()],
        };
        let run = RunTiming { negotiate_ms: 5.0, detect_ms: 2400.0, views_ms: 9000.0, return_ms: 3000.0, compute_ms: 800.0, overlap_ms: 500.0, total_ms: 14800.0 };
        let views = [v(0.0, 2200.0), v(3000.0, 2200.0), v(3500.0, 2200.0)];
        let j = timing_value(&run, &views);
        assert_eq!((j["motion_ms"].as_f64(), j["settle_ms"].as_f64(), j["trigger_ms"].as_f64(), j["fetch_ms"].as_f64()), (Some(6500.0), Some(6600.0), Some(300.0), Some(60.0)), "{j}");
        assert_eq!((j["ik_plan_ms"].as_f64(), j["travel_ms"].as_f64(), j["dwell_ms"].as_f64(), j["stillness_gate_ms"].as_f64()), (Some(24.0), Some(6476.0), Some(3000.0), Some(3600.0)), "{j}");
        assert_eq!((j["detection_ms"].as_f64(), j["retry_count"].as_u64(), j["return_ms"].as_f64(), j["compute_ms"].as_f64()), (Some(300.0), Some(3), Some(3000.0), Some(800.0)), "{j}");
        assert_eq!((j["compute_return_overlap_ms"].as_f64(), j["total_ms"].as_f64(), j["detect_ms"].as_f64()), (Some(500.0), Some(14800.0), Some(2400.0)), "{j}");
        let ts = timings_value(&run, &views);
        assert_eq!(ts["return_ms"], json!(3000.0));
        assert_eq!(ts["compute_ms"], json!(800.0));
        assert_eq!(ts["views"].as_array().unwrap().len(), 3);
        let v1_json = &ts["views"][1];
        for key in [
            "motion_ms", "ik_plan_ms", "travel_ms", "settle_ms", "dwell_ms", "stillness_gate_ms",
            "feedback_cadence_hz", "feedback_sample_period_ms", "frame_exposure_age_ms",
            "trigger_ms", "detection_ms", "fetch_ms", "capture_ms", "retry_count", "retry_reasons",
        ] {
            assert!(v1_json.get(key).is_some(), "missing {key} in {v1_json}");
        }
        assert_eq!(v1_json["retry_count"], json!(1));
        assert_eq!(v1_json["retry_reasons"], json!(["moved"]));
        assert_eq!(v1_json["feedback_cadence_hz"], json!(50.0));
        assert_eq!(v1_json["feedback_sample_period_ms"], json!(20.0));
        assert_eq!(v1_json["frame_exposure_age_ms"], json!(15.5));
        assert_eq!(v(1.0, 2.0).to_json()["settle_ms"], 2.0);
        // feedback_cadence helper: bottleneck joint updates over elapsed span
        let (hz, period) = feedback_cadence(Some(&[10, 20, 30]), &[20, 35, 40], Some(ms(0)), Some(ms(200)));
        assert!((hz.unwrap() - 50.0).abs() < 1e-6 && (period.unwrap() - 20.0).abs() < 1e-6, "{hz:?} {period:?}");
        assert_eq!(feedback_cadence(Some(&[10, 20]), &[10, 25], Some(ms(0)), Some(ms(200))), (None, None));
    }
}
