//! Off-thread per-joint first-order + dead-time + stick-slip servo identification fitter.

use crate::jog::lag::{DAMIAO_J1_J3_TAU_S, DAMIAO_J4_J6_TAU_S};
use crate::rt_core::recorder::RecorderSample;

use super::capture::AxisCaptureStats;
use super::types::{
    JointFitResult, JointIdStatus, SegmentKind, TrialSegment, CODE_FEEDBACK_CAPTURE_INCOMPLETE,
    CODE_INSUFFICIENT_EXCITATION, CODE_NON_REPEATABLE, CODE_POOR_FIT, CODE_UNIDENTIFIABLE_DELAY,
    MAX_FIT_DELAY_TICKS, REPEATABILITY_TAU_MAX_SPREAD,
};

/// Reported Damiao `Gr/KP_APR` hypothesis time constants for reference comparison (s).
const DAMIAO_HYPOTHESIS_J1_J3_TAU_S: f64 = 0.74;
const DAMIAO_HYPOTHESIS_J4_J6_TAU_S: f64 = 0.185;

/// Context for fitting one arm joint off-thread.
#[derive(Debug, Clone)]
pub struct JointFitInput<'a> {
    pub joint_index: usize,
    pub joint_name: &'a str,
    pub tick_period_s: f64,
    pub following_error_budget_rad: f64,
    pub is_damiao: bool,
    pub capture_complete: bool,
    pub axis_stats: Option<&'a AxisCaptureStats>,
    pub samples: &'a [RecorderSample],
    pub segments: &'a [TrialSegment],
}

#[derive(Debug, Clone, Copy)]
struct SegSpan {
    kind: SegmentKind,
    repeat: u32,
    start: usize,
    end: usize,
}

#[derive(Debug, Clone, Copy)]
struct PlantParams {
    tau_s: f64,
    delay_ticks: usize,
    dead_band_rad: f64,
    stick_rad: f64,
}

/// Forward simulation of a first-order lag + pure command delay + asymmetric stick/re-stick plant
/// over `samples[start..end]`, using `u_full` for exact pre-segment command delay lookback.
pub fn simulate_segment_response(
    u_full: &[f64],
    start: usize,
    end: usize,
    q0: f64,
    dt: f64,
    tau_s: f64,
    delay_ticks: usize,
    dead_band_rad: f64,
    stick_rad: f64,
    initially_stuck: bool,
) -> Vec<f64> {
    let len = end.saturating_sub(start);
    let mut out = Vec::with_capacity(len);
    if len == 0 {
        return out;
    }
    let mut q = q0;
    let mut stuck = initially_stuck;
    let has_friction = stick_rad > 0.0 || dead_band_rad > 0.0;
    let alpha = if tau_s > 1e-9 && dt > 0.0 {
        1.0 - (-dt / tau_s).exp()
    } else {
        1.0
    };

    for idx in start..end {
        let u_del = u_full[idx.saturating_sub(delay_ticks)];
        let err = u_del - q;
        let q_next = if !has_friction {
            if tau_s > 1e-9 {
                q + alpha * err
            } else {
                u_del
            }
        } else {
            if stuck {
                if err.abs() > stick_rad {
                    stuck = false;
                }
            } else if err.abs() <= dead_band_rad {
                stuck = true;
            }
            if stuck {
                q
            } else if tau_s > 1e-9 {
                let next = q + alpha * err;
                if (u_del - next).abs() <= dead_band_rad {
                    stuck = true;
                }
                next
            } else {
                stuck = true;
                u_del - err.signum() * dead_band_rad
            }
        };
        q = q_next;
        out.push(q);
    }
    out
}

/// Compute SSE and sample count over `spans` comparing simulated `q_hat` to measured `y_full`
/// strictly at fresh feedback refresh ticks (`fresh[idx] == true`).
fn eval_spans_sse(
    u_full: &[f64],
    y_full: &[f64],
    fresh: &[bool],
    spans: &[SegSpan],
    dt: f64,
    p: PlantParams,
) -> (f64, usize) {
    let mut sse = 0.0;
    let mut count = 0usize;
    let has_friction = p.stick_rad > 0.0 || p.dead_band_rad > 0.0;
    let alpha = if p.tau_s > 1e-9 && dt > 0.0 {
        1.0 - (-dt / p.tau_s).exp()
    } else {
        1.0
    };

    for sp in spans {
        if sp.end <= sp.start + 1 {
            continue;
        }
        let mut q = y_full[sp.start];
        let mut stuck = true;
        for idx in sp.start..sp.end {
            let u_del = u_full[idx.saturating_sub(p.delay_ticks)];
            let err = u_del - q;
            let q_next = if !has_friction {
                if p.tau_s > 1e-9 {
                    q + alpha * err
                } else {
                    u_del
                }
            } else {
                if stuck {
                    if err.abs() > p.stick_rad {
                        stuck = false;
                    }
                } else if err.abs() <= p.dead_band_rad {
                    stuck = true;
                }
                if stuck {
                    q
                } else if p.tau_s > 1e-9 {
                    let next = q + alpha * err;
                    if (u_del - next).abs() <= p.dead_band_rad {
                        stuck = true;
                    }
                    next
                } else {
                    stuck = true;
                    u_del - err.signum() * p.dead_band_rad
                }
            };
            q = q_next;
            if fresh[idx] {
                let r = q - y_full[idx];
                sse += r * r;
                count += 1;
            }
        }
    }
    (sse, count)
}

fn eval_spans_rms(
    u_full: &[f64],
    y_full: &[f64],
    fresh: &[bool],
    spans: &[SegSpan],
    dt: f64,
    p: PlantParams,
) -> f64 {
    let (sse, n) = eval_spans_sse(u_full, y_full, fresh, spans, dt, p);
    if n == 0 {
        f64::INFINITY
    } else {
        (sse / n as f64).sqrt()
    }
}

/// Estimate encoder quantization quantum from non-zero consecutive fresh position steps.
/// Returns `0.0` when feedback appears continuous (unquantized).
pub fn estimate_encoder_quantum(y_full: &[f64], fresh: &[bool]) -> f64 {
    let mut diffs = Vec::new();
    let mut prev: Option<f64> = None;
    for (&y, &is_fresh) in y_full.iter().zip(fresh.iter()) {
        if !is_fresh || !y.is_finite() {
            continue;
        }
        if let Some(p) = prev {
            let d = (y - p).abs();
            if d > 1e-6 {
                diffs.push(d);
            }
        }
        prev = Some(y);
    }
    if diffs.len() < 5 {
        return 0.0;
    }
    diffs.sort_by(|a, b| a.total_cmp(b));
    let q_cand = diffs[0];
    if q_cand < 2e-4 {
        return 0.0;
    }
    let mut good = 0usize;
    let mut estimates = Vec::with_capacity(diffs.len());
    for &d in &diffs {
        let mult = (d / q_cand).round();
        if mult >= 1.0 {
            let frac_err = ((d / q_cand) - mult).abs();
            if frac_err <= 0.08 {
                good += 1;
                estimates.push(d / mult);
            }
        }
    }
    if good * 100 >= diffs.len() * 85 && !estimates.is_empty() {
        estimates.sort_by(|a, b| a.total_cmp(b));
        estimates[estimates.len() / 2]
    } else {
        0.0
    }
}

/// Optimize `tau_s >= 0` for fixed `(delay_ticks, dead_band_rad, stick_rad)` using a log-spaced
/// coarse grid followed by golden-section refinement.
fn optimize_tau(
    u_full: &[f64],
    y_full: &[f64],
    fresh: &[bool],
    spans: &[SegSpan],
    dt: f64,
    delay_ticks: usize,
    dead_band_rad: f64,
    stick_rad: f64,
) -> (f64, f64) {
    const GRID_N: usize = 36;
    let mut grid = [0.0f64; GRID_N + 1];
    grid[0] = 0.0;
    let log_min = (0.005f64).ln();
    let log_max = (2.5f64).ln();
    for (i, slot) in grid[1..].iter_mut().enumerate() {
        let f = i as f64 / (GRID_N - 1) as f64;
        *slot = (log_min + f * (log_max - log_min)).exp();
    }

    let eval = |tau: f64| -> f64 {
        eval_spans_sse(
            u_full,
            y_full,
            fresh,
            spans,
            dt,
            PlantParams {
                tau_s: tau,
                delay_ticks,
                dead_band_rad,
                stick_rad,
            },
        )
        .0
    };

    let mut best_idx = 0usize;
    let mut best_sse = f64::INFINITY;
    for (i, &tau) in grid.iter().enumerate() {
        let s = eval(tau);
        if s < best_sse {
            best_sse = s;
            best_idx = i;
        }
    }

    let mut lo = if best_idx == 0 {
        0.0
    } else {
        grid[best_idx - 1]
    };
    let mut hi = if best_idx + 1 < grid.len() {
        grid[best_idx + 1]
    } else {
        grid[best_idx] * 1.5
    };
    let phi = 0.618_033_988_749_894_9_f64;
    let mut c = hi - phi * (hi - lo);
    let mut d = lo + phi * (hi - lo);
    let mut fc = eval(c);
    let mut fd = eval(d);
    for _ in 0..24 {
        if fc < fd {
            hi = d;
            d = c;
            fd = fc;
            c = hi - phi * (hi - lo);
            fc = eval(c);
        } else {
            lo = c;
            c = d;
            fc = fd;
            d = lo + phi * (hi - lo);
            fd = eval(d);
        }
    }
    let best_tau = 0.5 * (lo + hi);
    let refined_sse = eval(best_tau);
    if refined_sse <= best_sse {
        (best_tau, refined_sse)
    } else {
        (grid[best_idx], best_sse)
    }
}

/// Extract heuristic `(dead_band_seed, stick_seed)` at candidate `delay_ticks` from settled
/// steady-state residuals and break-away transitions.
fn friction_seeds(
    u_full: &[f64],
    y_full: &[f64],
    fresh: &[bool],
    spans: &[SegSpan],
    delay_ticks: usize,
    quant_rad: f64,
    commanded_span: f64,
) -> (f64, f64) {
    let move_thresh = (1.5 * quant_rad).max(1.5e-4);
    let mut db_vals = Vec::new();
    let mut stick_mids = Vec::new();

    for sp in spans {
        if sp.end <= sp.start + 4 {
            continue;
        }
        let y0 = y_full[sp.start];
        // Break-away bracket from rest.
        let mut prev_fresh_idx = sp.start;
        for idx in (sp.start + 1)..sp.end {
            if !fresh[idx] {
                continue;
            }
            if (y_full[idx] - y0).abs() > move_thresh {
                let lo = (u_full[prev_fresh_idx.saturating_sub(delay_ticks)] - y0).abs();
                let hi = (u_full[idx.saturating_sub(delay_ticks)] - y0).abs();
                let mid = 0.5 * (lo + hi);
                if mid.is_finite() && mid > 0.0 && mid < commanded_span {
                    stick_mids.push(mid);
                }
                break;
            }
            prev_fresh_idx = idx;
        }

        // Settled residual at end of step/return segments (only when tail is actually stationary).
        if matches!(sp.kind, SegmentKind::StepPos | SegmentKind::StepNeg | SegmentKind::Return) {
            let mut tail_y = Vec::new();
            for idx in (sp.start..sp.end).rev() {
                if fresh[idx] {
                    tail_y.push(y_full[idx]);
                    if tail_y.len() >= 5 {
                        break;
                    }
                }
            }
            if tail_y.len() >= 4 {
                let ymin = tail_y.iter().copied().fold(f64::INFINITY, f64::min);
                let ymax = tail_y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                if (ymax - ymin) <= quant_rad.max(1e-4) {
                    let res = (u_full[sp.end - 1] - tail_y[0]).abs();
                    if res.is_finite() && res < 0.9 * commanded_span {
                        db_vals.push(res);
                    }
                }
            }
        }
    }

    db_vals.sort_by(|a, b| a.total_cmp(b));
    stick_mids.sort_by(|a, b| a.total_cmp(b));

    let db = db_vals
        .get(db_vals.len() / 2)
        .copied()
        .unwrap_or(0.0)
        .clamp(0.0, 0.9 * commanded_span);
    let stick = stick_mids
        .get(stick_mids.len() / 2)
        .copied()
        .unwrap_or(db)
        .max(db)
        .clamp(0.0, 0.95 * commanded_span);
    (db, stick)
}

/// Deterministic coordinate pattern search for `(tau_s, dead_band_rad, stick_rad)` at fixed `delay_ticks`.
fn refine_stick_slip(
    u_full: &[f64],
    y_full: &[f64],
    fresh: &[bool],
    spans: &[SegSpan],
    dt: f64,
    delay_ticks: usize,
    init: (f64, f64, f64),
    max_thresh: f64,
) -> (PlantParams, f64) {
    let mut tau = init.0.clamp(0.0, 4.0);
    let mut db = init.1.clamp(0.0, max_thresh);
    let mut stick = init.2.clamp(db, max_thresh);

    let eval = |t: f64, b: f64, s: f64| -> f64 {
        eval_spans_sse(
            u_full,
            y_full,
            fresh,
            spans,
            dt,
            PlantParams {
                tau_s: t,
                delay_ticks,
                dead_band_rad: b,
                stick_rad: s,
            },
        )
        .0
    };

    let mut best_sse = eval(tau, db, stick);
    let mut step_tau = (tau * 0.25).max(0.04);
    let mut step_b = (max_thresh * 0.15).max(0.002);
    let mut step_s = (max_thresh * 0.15).max(0.002);

    for _round in 0..11 {
        let mut improved = true;
        let mut inner_iters = 0;
        while improved && inner_iters < 8 {
            improved = false;
            inner_iters += 1;

            // Coordinate 1: tau
            for dir in [-1.0, 1.0] {
                let cand = (tau + dir * step_tau).clamp(0.0, 4.0);
                let s = eval(cand, db, stick);
                if s + 1e-12 < best_sse {
                    tau = cand;
                    best_sse = s;
                    improved = true;
                }
            }
            // Coordinate 2: dead_band (keeping dead_band <= stick)
            for dir in [-1.0, 1.0] {
                let cand_db = (db + dir * step_b).clamp(0.0, stick);
                let s = eval(tau, cand_db, stick);
                if s + 1e-12 < best_sse {
                    db = cand_db;
                    best_sse = s;
                    improved = true;
                }
            }
            // Coordinate 3: stick (keeping stick >= dead_band)
            for dir in [-1.0, 1.0] {
                let cand_st = (stick + dir * step_s).clamp(db, max_thresh);
                let s = eval(tau, db, cand_st);
                if s + 1e-12 < best_sse {
                    stick = cand_st;
                    best_sse = s;
                    improved = true;
                }
            }
            // Joint shift of (db, stick) together so stick >= db never blocks moving both up/down.
            for dir in [-1.0, 1.0] {
                let cand_db = (db + dir * step_b).clamp(0.0, max_thresh);
                let cand_st = (stick + dir * step_b).clamp(cand_db, max_thresh);
                let s = eval(tau, cand_db, cand_st);
                if s + 1e-12 < best_sse {
                    db = cand_db;
                    stick = cand_st;
                    best_sse = s;
                    improved = true;
                }
            }
        }
        step_tau *= 0.5;
        step_b *= 0.5;
        step_s *= 0.5;
    }

    (
        PlantParams {
            tau_s: tau,
            delay_ticks,
            dead_band_rad: db,
            stick_rad: stick,
        },
        best_sse,
    )
}

/// Fit both friction-free and stick-slip models at a given `delay_ticks`, selecting stick-slip only
/// when it meaningfully improves held-out error over friction-free.
fn fit_at_delay(
    u_full: &[f64],
    y_full: &[f64],
    fresh: &[bool],
    train: &[SegSpan],
    held_out: &[SegSpan],
    dt: f64,
    delay_ticks: usize,
    quant_rad: f64,
    commanded_span: f64,
) -> (PlantParams, f64, f64) {
    let (tau_free, _) = optimize_tau(u_full, y_full, fresh, train, dt, delay_ticks, 0.0, 0.0);
    let free_params = PlantParams {
        tau_s: tau_free,
        delay_ticks,
        dead_band_rad: 0.0,
        stick_rad: 0.0,
    };
    let free_ho_rms = eval_spans_rms(u_full, y_full, fresh, held_out, dt, free_params);

    let max_thresh = 0.95 * commanded_span;
    let (db_seed, stick_seed) =
        friction_seeds(u_full, y_full, fresh, train, delay_ticks, quant_rad, commanded_span);
    let seeds = [
        (tau_free.max(0.04), db_seed, stick_seed),
        (0.12, db_seed, stick_seed),
        (tau_free.max(0.04), 0.15 * commanded_span, 0.30 * commanded_span),
        (0.12, 0.20 * commanded_span, 0.40 * commanded_span),
    ];

    let mut best_fric = free_params;
    let mut best_fric_train = f64::INFINITY;
    for &(t0, b0, s0) in &seeds {
        let (cand, sse) =
            refine_stick_slip(u_full, y_full, fresh, train, dt, delay_ticks, (t0, b0, s0), max_thresh);
        if sse < best_fric_train {
            best_fric_train = sse;
            best_fric = cand;
        }
    }
    let fric_ho_rms = eval_spans_rms(u_full, y_full, fresh, held_out, dt, best_fric);

    let min_gain = (0.5 * quant_rad).max(2e-4);
    let keep_friction = (best_fric.dead_band_rad > 1e-4 || best_fric.stick_rad > 1e-4)
        && fric_ho_rms < free_ho_rms * 0.90
        && (free_ho_rms - fric_ho_rms) > min_gain;

    if keep_friction {
        (best_fric, fric_ho_rms, free_ho_rms)
    } else {
        (free_params, free_ho_rms, free_ho_rms)
    }
}

/// Compute highest ramp velocity sustained in both directions within the following-error budget.
fn max_sustained_bidirectional_ramp_vel(
    u_full: &[f64],
    y_full: &[f64],
    fresh: &[bool],
    spans: &[SegSpan],
    dt: f64,
    following_error_budget_rad: f64,
) -> Option<f64> {
    if dt <= 0.0 {
        return None;
    }
    let mut max_pos: f64 = 0.0;
    let mut max_neg: f64 = 0.0;
    let mut saw_pos = false;
    let mut saw_neg = false;

    for sp in spans {
        if !matches!(sp.kind, SegmentKind::RampPos | SegmentKind::RampNeg) {
            continue;
        }
        let mut prev_idx: Option<usize> = None;
        for idx in sp.start..sp.end {
            if !fresh[idx] {
                continue;
            }
            if let Some(pidx) = prev_idx {
                let elapsed = (idx - pidx) as f64 * dt;
                let err = (u_full[idx] - y_full[idx]).abs();
                if elapsed > 0.0 && err <= following_error_budget_rad {
                    let vel = (y_full[idx] - y_full[pidx]) / elapsed;
                    match sp.kind {
                        SegmentKind::RampPos if vel > 0.0 => {
                            saw_pos = true;
                            max_pos = max_pos.max(vel);
                        }
                        SegmentKind::RampNeg if vel < 0.0 => {
                            saw_neg = true;
                            max_neg = max_neg.max(-vel);
                        }
                        _ => {}
                    }
                }
            }
            prev_idx = Some(idx);
        }
    }

    if saw_pos && saw_neg {
        Some(max_pos.min(max_neg))
    } else {
        None
    }
}

/// Fit one arm joint from captured samples and tagged excitation segments (pure CPU, run off-thread).
pub fn fit_joint(input: &JointFitInput<'_>) -> JointFitResult {
    let j = input.joint_index;
    let dt = input.tick_period_s;
    let damiao_reference_tau_s = input.is_damiao.then_some(if j < 3 {
        DAMIAO_J1_J3_TAU_S
    } else {
        DAMIAO_J4_J6_TAU_S
    });
    let damiao_hypothesis_tau_s = input.is_damiao.then_some(if j < 3 {
        DAMIAO_HYPOTHESIS_J1_J3_TAU_S
    } else {
        DAMIAO_HYPOTHESIS_J4_J6_TAU_S
    });

    let feedback_period_p50_s = input.axis_stats.and_then(|s| s.period_p50_s);
    let feedback_period_p95_s = input.axis_stats.and_then(|s| s.period_p95_s);
    let feedback_hold_ticks = input.axis_stats.map(|s| s.feedback_hold_ticks);

    let mut base_result = JointFitResult {
        joint_index: j,
        joint_name: input.joint_name.to_string(),
        status: JointIdStatus::Refused,
        quality_codes: Vec::new(),
        tau_s: None,
        tau_trials_s: Vec::new(),
        tau_spread_ratio: None,
        delay_s: None,
        delay_ticks: None,
        delay_uncertainty_s: None,
        dead_band_rad: None,
        break_away_rad: None,
        encoder_quantum_rad: None,
        feedback_period_p50_s,
        feedback_period_p95_s,
        feedback_hold_ticks,
        effective_latency_s: None,
        held_out_rms_rad: None,
        held_out_rms_gate_rad: None,
        max_observed_motion_rad: 0.0,
        commanded_span_rad: 0.0,
        max_sustained_ramp_vel_rad_s: None,
        hardware_max_vel_status: "unresolved".to_string(),
        damiao_reference_tau_s,
        damiao_hypothesis_tau_s,
    };

    if !input.capture_complete {
        base_result
            .quality_codes
            .push(CODE_FEEDBACK_CAPTURE_INCOMPLETE.to_string());
    }

    if input.samples.len() < 4 || input.segments.is_empty() {
        base_result
            .quality_codes
            .push(CODE_INSUFFICIENT_EXCITATION.to_string());
        return base_result;
    }

    let u_full: Vec<f64> = input.samples.iter().map(|s| f64::from(s.action[j])).collect();
    let y_full: Vec<f64> = input
        .samples
        .iter()
        .map(|s| f64::from(s.observation_state[j]))
        .collect();
    let any_seq_nonzero = input.samples.iter().any(|s| s.feedback_seq[j] > 0);
    let mut fresh = vec![false; input.samples.len()];
    if !any_seq_nonzero {
        fresh.fill(true);
    } else {
        fresh[0] = true;
        for i in 1..input.samples.len() {
            if input.samples[i].feedback_seq[j] > input.samples[i - 1].feedback_seq[j] {
                fresh[i] = true;
            }
        }
    }

    let mut spans = Vec::with_capacity(input.segments.len());
    for seg in input.segments {
        if seg.joint != j {
            continue;
        }
        let start = input
            .samples
            .partition_point(|s| s.release_seq < seg.start_release_seq);
        let end = input
            .samples
            .partition_point(|s| s.release_seq <= seg.end_release_seq);
        if end > start + 1 && end <= input.samples.len() {
            spans.push(SegSpan {
                kind: seg.kind,
                repeat: seg.repeat,
                start,
                end,
            });
        }
    }
    if spans.is_empty() {
        base_result
            .quality_codes
            .push(CODE_INSUFFICIENT_EXCITATION.to_string());
        return base_result;
    }

    let mut max_cmd_span: f64 = 0.0;
    let mut max_obs_motion: f64 = 0.0;
    for sp in &spans {
        let u0 = u_full[sp.start];
        let y0 = y_full[sp.start];
        for idx in sp.start..sp.end {
            max_cmd_span = max_cmd_span.max((u_full[idx] - u0).abs());
            if fresh[idx] {
                max_obs_motion = max_obs_motion.max((y_full[idx] - y0).abs());
            }
        }
    }
    base_result.commanded_span_rad = max_cmd_span;
    base_result.max_observed_motion_rad = max_obs_motion;

    let quant_rad = estimate_encoder_quantum(&y_full, &fresh);
    base_result.encoder_quantum_rad = Some(quant_rad);

    let min_excitation = (2.0 * quant_rad).max(0.003).max(0.08 * max_cmd_span);
    if max_cmd_span < 1e-4 || max_obs_motion < min_excitation {
        base_result
            .quality_codes
            .push(CODE_INSUFFICIENT_EXCITATION.to_string());
        return base_result;
    }

    // Split segments into train and held-out sets so both splits see step dynamics and
    // bidirectional ramp velocity (breaking collinearity between delay and stiction).
    let step_spans: Vec<SegSpan> = spans
        .iter()
        .copied()
        .filter(|s| matches!(s.kind, SegmentKind::StepPos | SegmentKind::StepNeg))
        .collect();
    let max_repeat = step_spans.iter().map(|s| s.repeat).max().unwrap_or(0);
    let mut train_spans = Vec::new();
    let mut held_out_spans = Vec::new();
    if max_repeat >= 1 {
        for &sp in &spans {
            if (matches!(sp.kind, SegmentKind::StepPos | SegmentKind::StepNeg) && sp.repeat >= 1)
                || sp.kind == SegmentKind::RampNeg
            {
                held_out_spans.push(sp);
            } else {
                train_spans.push(sp);
            }
        }
    } else if step_spans.len() >= 2 {
        let mid = step_spans.len() / 2;
        for &sp in &spans {
            if (matches!(sp.kind, SegmentKind::StepNeg) && held_out_spans.len() < mid)
                || sp.kind == SegmentKind::RampNeg
            {
                held_out_spans.push(sp);
            } else {
                train_spans.push(sp);
            }
        }
    } else {
        train_spans.extend_from_slice(&spans);
        held_out_spans.extend_from_slice(&spans);
    }
    if held_out_spans.is_empty() {
        held_out_spans.extend_from_slice(&train_spans);
    }

    // Grid search integer command delay d in 0..=MAX_FIT_DELAY_TICKS.
    let mut delay_fits: Vec<(PlantParams, f64)> = Vec::with_capacity(MAX_FIT_DELAY_TICKS + 1);
    for d in 0..=MAX_FIT_DELAY_TICKS {
        let (params, ho_rms, _) = fit_at_delay(
            &u_full,
            &y_full,
            &fresh,
            &train_spans,
            &held_out_spans,
            dt,
            d,
            quant_rad,
            max_cmd_span,
        );
        delay_fits.push((params, ho_rms));
    }

    let (d_best, (best_params_split, best_ho_rms)) = delay_fits
        .iter()
        .enumerate()
        .min_by(|a, b| a.1 .1.total_cmp(&b.1 .1))
        .map(|(idx, pair)| (idx, *pair))
        .unwrap();
    let zero_ho_rms = delay_fits[0].1;

    // Per-trial delay & tau repeatability over individual step trials.
    let mut tau_trials = Vec::new();
    let mut delay_trials = Vec::new();
    for &sp in &step_spans {
        let single = [sp];
        let mut best_t_d = 0usize;
        let mut best_t_tau = best_params_split.tau_s;
        let mut best_t_sse = f64::INFINITY;
        for d in 0..=MAX_FIT_DELAY_TICKS {
            let (tau_t, sse_t) = optimize_tau(
                &u_full,
                &y_full,
                &fresh,
                &single,
                dt,
                d,
                best_params_split.dead_band_rad,
                best_params_split.stick_rad,
            );
            if sse_t < best_t_sse {
                best_t_sse = sse_t;
                best_t_d = d;
                best_t_tau = tau_t;
            }
        }
        delay_trials.push(best_t_d);
        tau_trials.push(best_t_tau);
    }

    let hold_ticks = feedback_hold_ticks.unwrap_or(1).max(1) as usize;
    let d_spread = if delay_trials.len() >= 2 {
        delay_trials.iter().copied().max().unwrap() - delay_trials.iter().copied().min().unwrap()
    } else {
        0
    };
    let min_delay_gain = (0.25 * quant_rad).max(1.5e-4);
    let delay_helps = d_best > 0
        && best_ho_rms < zero_ho_rms * 0.85
        && (zero_ho_rms - best_ho_rms) > min_delay_gain;
    let delay_repeats = d_spread <= hold_ticks;

    let selected_delay = if delay_helps && delay_repeats {
        d_best
    } else if delay_helps && !delay_repeats {
        base_result
            .quality_codes
            .push(CODE_UNIDENTIFIABLE_DELAY.to_string());
        d_best
    } else {
        0
    };

    // Re-fit final parameters on all segments at `selected_delay` while keeping held-out RMS from split.
    let (final_params, _, _) = fit_at_delay(
        &u_full,
        &y_full,
        &fresh,
        &spans,
        &held_out_spans,
        dt,
        selected_delay,
        quant_rad,
        max_cmd_span,
    );
    let selected_ho_rms = delay_fits[selected_delay].1;

    // Recompute per-trial tau at the selected delay for repeatability check.
    let mut tau_at_selected = Vec::with_capacity(step_spans.len());
    for &sp in &step_spans {
        let (tau_t, _) = optimize_tau(
            &u_full,
            &y_full,
            &fresh,
            &[sp],
            dt,
            selected_delay,
            final_params.dead_band_rad,
            final_params.stick_rad,
        );
        tau_at_selected.push(tau_t);
    }
    let tau_spread_ratio = if tau_at_selected.len() >= 2 {
        let mut sorted = tau_at_selected.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let med = sorted[sorted.len() / 2];
        let spread = sorted[sorted.len() - 1] - sorted[0];
        if med > 1e-4 {
            Some(spread / med)
        } else {
            Some(0.0)
        }
    } else {
        None
    };

    // Delay uncertainty: half-width of delays within 10% + 0.5*quantum of best held-out RMS.
    let unc_thresh = (selected_ho_rms * 1.10).max(selected_ho_rms + 0.5 * quant_rad + 1e-4);
    let mut d_lo = selected_delay;
    let mut d_hi = selected_delay;
    for (d, &(_, rms)) in delay_fits.iter().enumerate() {
        if rms <= unc_thresh {
            d_lo = d_lo.min(d);
            d_hi = d_hi.max(d);
        }
    }
    let half_fb_period = 0.5 * feedback_period_p50_s.unwrap_or(dt * hold_ticks as f64);
    let delay_uncertainty_s = (0.5 * (d_hi - d_lo) as f64 * dt).max(half_fb_period);

    let rms_gate = (2.0 * quant_rad).max(0.10 * max_cmd_span).max(0.002);
    if selected_ho_rms > rms_gate {
        base_result.quality_codes.push(CODE_POOR_FIT.to_string());
    }
    if tau_spread_ratio.is_some_and(|r| r > REPEATABILITY_TAU_MAX_SPREAD) {
        base_result
            .quality_codes
            .push(CODE_NON_REPEATABLE.to_string());
    }

    let delay_s = selected_delay as f64 * dt;
    let effective_latency_s = delay_s + half_fb_period;

    base_result.tau_s = Some(final_params.tau_s);
    base_result.tau_trials_s = tau_at_selected;
    base_result.tau_spread_ratio = tau_spread_ratio;
    base_result.delay_s = Some(delay_s);
    base_result.delay_ticks = Some(selected_delay);
    base_result.delay_uncertainty_s = Some(delay_uncertainty_s);
    base_result.dead_band_rad = Some(final_params.dead_band_rad);
    base_result.break_away_rad = Some(final_params.stick_rad);
    base_result.effective_latency_s = Some(effective_latency_s);
    base_result.held_out_rms_rad = Some(selected_ho_rms);
    base_result.held_out_rms_gate_rad = Some(rms_gate);
    base_result.max_sustained_ramp_vel_rad_s = max_sustained_bidirectional_ramp_vel(
        &u_full,
        &y_full,
        &fresh,
        &spans,
        dt,
        input.following_error_budget_rad,
    );
    base_result.status = if base_result.quality_codes.is_empty() {
        JointIdStatus::Identified
    } else {
        JointIdStatus::Refused
    };
    base_result
}
