//! Off-thread per-joint first-order + dead-time + stick-slip servo identification fitter.

use crate::jog::lag::{DAMIAO_J1_J3_TAU_S, DAMIAO_J4_J6_TAU_S};
use crate::rt_core::recorder::{DriverSubmitStatus, RecorderSample};

use super::capture::AxisCaptureStats;
use super::types::{
    JointFitResult, JointIdStatus, SegmentKind, TrialSegment, CODE_FEEDBACK_CAPTURE_INCOMPLETE,
    CODE_INSUFFICIENT_EXCITATION, CODE_NON_REPEATABLE, CODE_POOR_FIT, CODE_UNIDENTIFIABLE_DELAY,
    MAX_FIT_DELAY_TICKS, RAMP_SUSTAINED_MIN_SAMPLES, REPEATABILITY_TAU_MAX_SPREAD,
};

/// Reported Damiao `Gr/KP_APR` hypothesis time constants for reference comparison (s).
const DAMIAO_HYPOTHESIS_J1_J3_TAU_S: f64 = 0.74;
const DAMIAO_HYPOTHESIS_J4_J6_TAU_S: f64 = 0.185;
/// Matches `MockServoModel`'s f32 boundary epsilon so `0.05_f32` does not falsely break away at `0.05`.
const STICK_BOUNDARY_EPS: f64 = 1e-6;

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

/// Extracted per-axis time series with hardware poll-before-push causal command pairing,
/// deferred/rejected release filtering, and real per-tick timestamps.
struct FitSeries {
    /// Latest accepted command (`Accepted` or `Driverless`) at or before row `k`.
    u_accepted: Vec<f64>,
    /// Measured position `y[k]`.
    y_full: Vec<f64>,
    /// True when row `k` carries a fresh feedback sample.
    fresh: Vec<bool>,
    /// Feedback receive time at row `k` (s; falls back to `t_rel[k]` if absent).
    t_rx: Vec<f64>,
    /// Real per-tick integration step `t_rel[k] - t_rel[k - 1]` (s; fallback `nominal_dt`).
    dt_step: Vec<f64>,
    /// Latest row `c < k` released at or before `t_rx[k]` (`None` if no command preceded `t_rx[k]`).
    causal_cmd_row: Vec<Option<usize>>,
    /// Median real tick period (s).
    eff_dt: f64,
}

fn is_accepted_release(status: DriverSubmitStatus) -> bool {
    matches!(
        status,
        DriverSubmitStatus::Accepted | DriverSubmitStatus::Driverless
    )
}

/// Resolves the monotonic command-time grid for recorded samples, preferring the pre-submit
/// timestamp (`telemetry.cmd_submit_t`), then `command_release_s`, then `timestamp`, else the
/// nominal grid `k * nominal_dt`.
pub(super) fn resolve_command_times(samples: &[RecorderSample], nominal_dt: f64) -> Vec<f64> {
    let mut t_rel = Vec::with_capacity(samples.len());
    for (k, s) in samples.iter().enumerate() {
        let candidate = if s.telemetry.cmd_submit_valid
            && s.telemetry.cmd_submit_t.is_finite()
            && s.telemetry.cmd_submit_t >= 0.0
        {
            s.telemetry.cmd_submit_t
        } else if s.command_release_s.is_finite() && s.command_release_s > 0.0 {
            s.command_release_s
        } else if s.timestamp.is_finite() && (k == 0 || s.timestamp > 0.0) {
            s.timestamp
        } else {
            k as f64 * nominal_dt
        };
        let prev = t_rel.last().copied();
        let t = match prev {
            Some(p) if candidate <= p => p + nominal_dt,
            _ => candidate,
        };
        t_rel.push(t);
    }
    t_rel
}

impl FitSeries {
    fn from_samples(samples: &[RecorderSample], joint: usize, nominal_dt: f64) -> Self {
        let n = samples.len();
        let y_full: Vec<f64> = samples
            .iter()
            .map(|s| f64::from(s.observation_state[joint]))
            .collect();

        // Build accepted-command series: deferred/rejected releases hold the prior accepted command.
        let mut u_accepted = Vec::with_capacity(n);
        let mut last_accepted: Option<f64> = None;
        let fallback_u0 = y_full.first().copied().unwrap_or(0.0);
        for s in samples {
            if is_accepted_release(s.driver_submit_status) {
                last_accepted = Some(f64::from(s.action[joint]));
            }
            u_accepted.push(last_accepted.unwrap_or(fallback_u0));
        }

        let t_rel = resolve_command_times(samples, nominal_dt);

        let mut dt_step = Vec::with_capacity(n);
        let mut positive_dts = Vec::with_capacity(n);
        for k in 0..n {
            let d = if k > 0 {
                let delta = t_rel[k] - t_rel[k - 1];
                if delta.is_finite() && delta > 1e-6 {
                    positive_dts.push(delta);
                    delta
                } else {
                    nominal_dt
                }
            } else {
                nominal_dt
            };
            dt_step.push(d);
        }
        positive_dts.sort_by(|a, b| a.total_cmp(b));
        let eff_dt = positive_dts
            .get(positive_dts.len() / 2)
            .copied()
            .filter(|&d| d.is_finite() && d > 1e-6)
            .unwrap_or(nominal_dt);

        // Feedback receive timestamps and strict causal pairing: row `k`'s observation was read
        // before row `k`'s command was released, so it can only depend on rows `c < k` with
        // `t_rel[c] <= t_rx[k]`.
        let mut t_rx = Vec::with_capacity(n);
        let mut causal_cmd_row = Vec::with_capacity(n);
        for (k, s) in samples.iter().enumerate() {
            let rx_raw = s.feedback_rx_s[joint];
            let has_rx = rx_raw.is_finite();
            let rx = if has_rx { rx_raw } else { t_rel[k] };
            t_rx.push(rx);
            let causal = if k == 0 {
                None
            } else if has_rx {
                let hi = t_rel[..k].partition_point(|&tr| tr <= rx);
                if hi > 0 {
                    Some(hi - 1)
                } else {
                    None
                }
            } else {
                Some(k - 1)
            };
            causal_cmd_row.push(causal);
        }

        let any_seq_nonzero = samples.iter().any(|s| s.feedback_seq[joint] > 0);
        let mut fresh = vec![false; n];
        if !any_seq_nonzero {
            fresh.fill(true);
        } else if n > 0 {
            fresh[0] = true;
            for i in 1..n {
                if samples[i].feedback_seq[joint] > samples[i - 1].feedback_seq[joint] {
                    fresh[i] = true;
                }
            }
        }

        Self {
            u_accepted,
            y_full,
            fresh,
            t_rx,
            dt_step,
            causal_cmd_row,
            eff_dt,
        }
    }
}

fn step_plant(q: f64, stuck: &mut bool, u_del: f64, dt: f64, p: PlantParams) -> f64 {
    let has_friction = p.stick_rad > 0.0 || p.dead_band_rad > 0.0;
    let err = u_del - q;
    let alpha = if p.tau_s > 1e-9 && dt > 0.0 {
        1.0 - (-dt / p.tau_s).exp()
    } else {
        1.0
    };
    if !has_friction {
        if p.tau_s > 1e-9 {
            q + alpha * err
        } else {
            u_del
        }
    } else {
        if *stuck {
            if err.abs() > p.stick_rad + STICK_BOUNDARY_EPS {
                *stuck = false;
            }
        } else if err.abs() <= p.dead_band_rad {
            *stuck = true;
        }
        if *stuck {
            q
        } else if p.tau_s > 1e-9 {
            let next = q + alpha * err;
            if (u_del - next).abs() <= p.dead_band_rad {
                *stuck = true;
            }
            next
        } else {
            *stuck = true;
            u_del - err.signum() * p.dead_band_rad
        }
    }
}

/// Forward simulation of a first-order lag + pure command delay + asymmetric stick/re-stick plant
/// over `samples[start..end]` using hardware poll-before-push ordering (`y[idx]` sees `u[idx - 1 - delay]`).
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
    let p = PlantParams {
        tau_s,
        delay_ticks,
        dead_band_rad,
        stick_rad,
    };
    let mut q = q0;
    let mut stuck = initially_stuck;
    out.push(q);
    for idx in (start + 1)..end {
        let u_del = u_full[(idx - 1).saturating_sub(delay_ticks)];
        q = step_plant(q, &mut stuck, u_del, dt, p);
        out.push(q);
    }
    out
}

/// Compute SSE and sample count over `spans` comparing simulated `q_hat` to measured `y_full`
/// strictly at fresh feedback refresh ticks (`fresh[idx] == true`) with causal command pairing
/// and real per-tick timestamps.
fn eval_spans_sse(series: &FitSeries, spans: &[SegSpan], p: PlantParams) -> (f64, usize) {
    let mut sse = 0.0;
    let mut count = 0usize;
    let mut q_hist: Vec<f64> = Vec::new();

    for sp in spans {
        if sp.end <= sp.start + 1 {
            continue;
        }
        q_hist.clear();
        q_hist.reserve(sp.end - sp.start);
        let mut q = series.y_full[sp.start];
        let mut stuck = true;
        q_hist.push(q);

        for idx in (sp.start + 1)..sp.end {
            let cmd_row = (idx - 1).saturating_sub(p.delay_ticks);
            let u_del = series.u_accepted[cmd_row];
            q = step_plant(q, &mut stuck, u_del, series.dt_step[idx], p);
            q_hist.push(q);

            if series.fresh[idx] {
                let obs_q = match series.causal_cmd_row[idx] {
                    Some(c) if c + 1 >= sp.start => {
                        let rel = (c + 1 - sp.start).min(q_hist.len() - 1);
                        q_hist[rel]
                    }
                    _ => q_hist[0],
                };
                let r = obs_q - series.y_full[idx];
                sse += r * r;
                count += 1;
            }
        }
    }
    (sse, count)
}

fn eval_spans_rms(series: &FitSeries, spans: &[SegSpan], p: PlantParams) -> f64 {
    let (sse, n) = eval_spans_sse(series, spans, p);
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
    series: &FitSeries,
    spans: &[SegSpan],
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
            series,
            spans,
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
/// steady-state residuals and break-away transitions using causal command pairing.
fn friction_seeds(
    series: &FitSeries,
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
        let y0 = series.y_full[sp.start];
        let mut prev_fresh_idx = sp.start;
        for idx in (sp.start + 1)..sp.end {
            if !series.fresh[idx] {
                continue;
            }
            if (series.y_full[idx] - y0).abs() > move_thresh {
                let c_lo = series.causal_cmd_row[prev_fresh_idx].unwrap_or(0);
                let c_hi = series.causal_cmd_row[idx].unwrap_or(0);
                let lo = (series.u_accepted[c_lo.saturating_sub(delay_ticks)] - y0).abs();
                let hi = (series.u_accepted[c_hi.saturating_sub(delay_ticks)] - y0).abs();
                let mid = 0.5 * (lo + hi);
                if mid.is_finite() && mid > 0.0 && mid < commanded_span {
                    stick_mids.push(mid);
                }
                break;
            }
            prev_fresh_idx = idx;
        }

        if matches!(
            sp.kind,
            SegmentKind::StepPos | SegmentKind::StepNeg | SegmentKind::Return
        ) {
            let mut tail_y = Vec::new();
            let mut last_fresh_idx = None;
            for idx in (sp.start..sp.end).rev() {
                if series.fresh[idx] {
                    if last_fresh_idx.is_none() {
                        last_fresh_idx = Some(idx);
                    }
                    tail_y.push(series.y_full[idx]);
                    if tail_y.len() >= 5 {
                        break;
                    }
                }
            }
            if tail_y.len() >= 4 {
                let ymin = tail_y.iter().copied().fold(f64::INFINITY, f64::min);
                let ymax = tail_y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                if (ymax - ymin) <= quant_rad.max(1e-4) {
                    let c_tail = last_fresh_idx
                        .and_then(|i| series.causal_cmd_row[i])
                        .unwrap_or(sp.end - 1);
                    let res = (series.u_accepted[c_tail] - tail_y[0]).abs();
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
    series: &FitSeries,
    spans: &[SegSpan],
    delay_ticks: usize,
    init: (f64, f64, f64),
    max_thresh: f64,
) -> (PlantParams, f64) {
    let mut tau = init.0.clamp(0.0, 4.0);
    let mut db = init.1.clamp(0.0, max_thresh);
    let mut stick = init.2.clamp(db, max_thresh);

    let eval = |t: f64, b: f64, s: f64| -> f64 {
        eval_spans_sse(
            series,
            spans,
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

            for dir in [-1.0, 1.0] {
                let cand = (tau + dir * step_tau).clamp(0.0, 4.0);
                let s = eval(cand, db, stick);
                if s + 1e-12 < best_sse {
                    tau = cand;
                    best_sse = s;
                    improved = true;
                }
            }
            for dir in [-1.0, 1.0] {
                let cand_db = (db + dir * step_b).clamp(0.0, stick);
                let s = eval(tau, cand_db, stick);
                if s + 1e-12 < best_sse {
                    db = cand_db;
                    best_sse = s;
                    improved = true;
                }
            }
            for dir in [-1.0, 1.0] {
                let cand_st = (stick + dir * step_s).clamp(db, max_thresh);
                let s = eval(tau, db, cand_st);
                if s + 1e-12 < best_sse {
                    stick = cand_st;
                    best_sse = s;
                    improved = true;
                }
            }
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
    series: &FitSeries,
    train: &[SegSpan],
    held_out: &[SegSpan],
    delay_ticks: usize,
    quant_rad: f64,
    commanded_span: f64,
) -> (PlantParams, f64, f64) {
    let (tau_free, _) = optimize_tau(series, train, delay_ticks, 0.0, 0.0);
    let free_params = PlantParams {
        tau_s: tau_free,
        delay_ticks,
        dead_band_rad: 0.0,
        stick_rad: 0.0,
    };
    let free_ho_rms = eval_spans_rms(series, held_out, free_params);

    let max_thresh = 0.95 * commanded_span;
    let (db_seed, stick_seed) =
        friction_seeds(series, train, delay_ticks, quant_rad, commanded_span);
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
            refine_stick_slip(series, train, delay_ticks, (t0, b0, s0), max_thresh);
        if sse < best_fric_train {
            best_fric_train = sse;
            best_fric = cand;
        }
    }
    let fric_ho_rms = eval_spans_rms(series, held_out, best_fric);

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

/// Compute highest ramp velocity sustained over a window of `>= RAMP_SUSTAINED_MIN_SAMPLES`
/// consecutive fresh samples in both directions within the following-error budget, using actual
/// feedback receive timestamps.
fn max_sustained_bidirectional_ramp_vel(
    series: &FitSeries,
    spans: &[SegSpan],
    following_error_budget_rad: f64,
) -> Option<f64> {
    let win = RAMP_SUSTAINED_MIN_SAMPLES;
    let mut max_pos: f64 = 0.0;
    let mut max_neg: f64 = 0.0;
    let mut saw_pos = false;
    let mut saw_neg = false;

    for sp in spans {
        if !matches!(sp.kind, SegmentKind::RampPos | SegmentKind::RampNeg) {
            continue;
        }
        let fresh_idx: Vec<usize> = (sp.start..sp.end)
            .filter(|&i| series.fresh[i] && series.t_rx[i].is_finite())
            .collect();
        if fresh_idx.len() < win {
            continue;
        }
        for w in fresh_idx.windows(win) {
            let all_within_budget = w.iter().all(|&i| {
                let u_ref = series
                    .causal_cmd_row[i]
                    .map_or(series.u_accepted[i], |c| series.u_accepted[c]);
                (u_ref - series.y_full[i]).abs() <= following_error_budget_rad
            });
            if !all_within_budget {
                continue;
            }
            let first = w[0];
            let last = w[win - 1];
            let elapsed = series.t_rx[last] - series.t_rx[first];
            if !elapsed.is_finite() || elapsed <= 0.0 {
                continue;
            }
            let vel = (series.y_full[last] - series.y_full[first]) / elapsed;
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

    if saw_pos && saw_neg {
        Some(max_pos.min(max_neg))
    } else {
        None
    }
}

/// Fit one arm joint from captured samples and tagged excitation segments (pure CPU, run off-thread).
pub fn fit_joint(input: &JointFitInput<'_>) -> JointFitResult {
    let j = input.joint_index;
    let nominal_dt = input.tick_period_s;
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

    let series = FitSeries::from_samples(input.samples, j, nominal_dt);
    let eff_dt = series.eff_dt;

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
        let u0 = series.u_accepted[sp.start];
        let y0 = series.y_full[sp.start];
        for idx in sp.start..sp.end {
            max_cmd_span = max_cmd_span.max((series.u_accepted[idx] - u0).abs());
            if series.fresh[idx] {
                max_obs_motion = max_obs_motion.max((series.y_full[idx] - y0).abs());
            }
        }
    }
    base_result.commanded_span_rad = max_cmd_span;
    base_result.max_observed_motion_rad = max_obs_motion;

    let quant_rad = estimate_encoder_quantum(&series.y_full, &series.fresh);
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
            &series,
            &train_spans,
            &held_out_spans,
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

    // Per-trial delay estimation over individual step trials to compare against pooled `d_best`.
    let mut delay_trials = Vec::with_capacity(step_spans.len());
    for &sp in &step_spans {
        let single = [sp];
        let mut best_t_d = 0usize;
        let mut best_t_sse = f64::INFINITY;
        for d in 0..=MAX_FIT_DELAY_TICKS {
            let (_, sse_t) = optimize_tau(
                &series,
                &single,
                d,
                best_params_split.dead_band_rad,
                best_params_split.stick_rad,
            );
            if sse_t < best_t_sse {
                best_t_sse = sse_t;
                best_t_d = d;
            }
        }
        delay_trials.push(best_t_d);
    }

    let hold_ticks = feedback_hold_ticks.unwrap_or(1).max(1) as usize;
    let fb_period_s = feedback_period_p50_s
        .unwrap_or(eff_dt * hold_ticks as f64)
        .max(eff_dt);
    let half_fb_period = 0.5 * fb_period_s;

    // Delay uncertainty: half-width of delays within 10% (min +5e-5 rad floor) of best held-out RMS.
    // Note: `best_ho_rms` already includes quantization variance (`q^2/12`), so we do not add `0.5*q` on top.
    let unc_thresh = (best_ho_rms * 1.10).max(best_ho_rms + 5e-5);
    let mut d_lo = d_best;
    let mut d_hi = d_best;
    for (d, &(_, rms)) in delay_fits.iter().enumerate() {
        if rms <= unc_thresh {
            d_lo = d_lo.min(d);
            d_hi = d_hi.max(d);
        }
    }
    let delay_uncertainty_s = (0.5 * (d_hi - d_lo) as f64 * eff_dt).max(half_fb_period);

    // Delay identifiability gate (Finding 6): never silently fall back to delay=0 and mark
    // Identified when delay is unresolved. Refuse with UNIDENTIFIABLE_DELAY if:
    //   1. d_best > 0 and held-out gain over d = 0 is below gate, OR
    //   2. delay uncertainty exceeds one feedback period, OR
    //   3. any per-trial delay disagrees with the pooled delay `d_best` by > 1 feedback period.
    let min_delay_gain = (0.25 * quant_rad).max(1.5e-4);
    let delay_gain_ok = d_best == 0
        || (best_ho_rms < zero_ho_rms * 0.85 && (zero_ho_rms - best_ho_rms) > min_delay_gain);
    let delay_unc_ok = delay_uncertainty_s <= fb_period_s + 1e-9;
    let delay_trials_agree = delay_trials
        .iter()
        .all(|&d_t| d_t.abs_diff(d_best) <= hold_ticks);

    let selected_delay = d_best;
    if !delay_gain_ok || !delay_unc_ok || !delay_trials_agree {
        base_result
            .quality_codes
            .push(CODE_UNIDENTIFIABLE_DELAY.to_string());
    }

    // Re-fit final pooled parameters on all segments at `selected_delay` while keeping held-out RMS.
    let (final_params, _, _) = fit_at_delay(
        &series,
        &spans,
        &held_out_spans,
        selected_delay,
        quant_rad,
        max_cmd_span,
    );
    let selected_ho_rms = delay_fits[selected_delay].1;

    // Repeatability compares each trial's fitted tau directly against the pooled fit `final_params.tau_s`.
    let mut tau_at_selected = Vec::with_capacity(step_spans.len());
    for &sp in &step_spans {
        let (tau_t, _) = optimize_tau(
            &series,
            &[sp],
            selected_delay,
            final_params.dead_band_rad,
            final_params.stick_rad,
        );
        tau_at_selected.push(tau_t);
    }
    let tau_spread_ratio = if !tau_at_selected.is_empty() {
        let pooled_tau = final_params.tau_s;
        let max_dev = tau_at_selected
            .iter()
            .map(|&t| (t - pooled_tau).abs())
            .fold(0.0f64, f64::max);
        if pooled_tau > 1e-4 {
            Some(max_dev / pooled_tau)
        } else {
            Some(if max_dev > 1e-3 { 1.0 } else { 0.0 })
        }
    } else {
        None
    };

    let rms_gate = (2.0 * quant_rad).max(0.10 * max_cmd_span).max(0.002);
    if selected_ho_rms > rms_gate {
        base_result.quality_codes.push(CODE_POOR_FIT.to_string());
    }
    if tau_spread_ratio.is_some_and(|r| r > REPEATABILITY_TAU_MAX_SPREAD) {
        base_result
            .quality_codes
            .push(CODE_NON_REPEATABLE.to_string());
    }

    let delay_s = selected_delay as f64 * eff_dt;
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
        &series,
        &spans,
        input.following_error_budget_rad,
    );
    base_result.status = if base_result.quality_codes.is_empty() {
        JointIdStatus::Identified
    } else {
        JointIdStatus::Refused
    };
    base_result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recording::RecorderSampleTelemetry;
    use crate::rt_core::mailbox::MAX_DOF;

    fn make_sample(
        release_seq: u64,
        cmd_submit_t: f64,
        submit_return_t: f64,
        rx_t: f64,
        fb_seq: u64,
        action_q: f32,
        meas_q: f32,
    ) -> RecorderSample {
        let mut obs = [0.0f32; MAX_DOF];
        let mut act = [0.0f32; MAX_DOF];
        obs[0] = meas_q;
        act[0] = action_q;
        let mut feedback_rx_s = [f64::NAN; MAX_DOF];
        let mut feedback_seq = [0u64; MAX_DOF];
        feedback_rx_s[0] = rx_t;
        feedback_seq[0] = fb_seq;
        let mut telemetry = RecorderSampleTelemetry::default();
        telemetry.cmd_submit_t = cmd_submit_t;
        telemetry.cmd_submit_valid = true;
        RecorderSample {
            session_id: 1,
            release_seq,
            timestamp: submit_return_t,
            dof: 1,
            observation_state: obs,
            action: act,
            telemetry,
            feedback_rx_s,
            feedback_seq,
            command_release_s: submit_return_t,
            action_id: 1,
            child_seq: 1,
            phase_hash: 0,
            driver_submit_status: DriverSubmitStatus::Accepted,
            sequence_verified: true,
            capture_raw: true,
        }
    }

    #[test]
    fn causal_pairing_uses_pre_submit_time_when_rx_arrives_before_submit_return() {
        // Row 1 submits at 20 ms and returns at 25 ms; Row 2 polls an RX reply stamped at 22 ms.
        // The fitter must pair Row 2's 22 ms RX with Row 1 (the prior command submitted at 20 ms),
        // not Row 0 (which would happen if post-submit return time 25 ms were used).
        let samples = vec![
            make_sample(1, 0.000, 0.005, 0.000, 1, 0.00, 0.00),
            make_sample(2, 0.020, 0.025, 0.019, 2, 0.02, 0.00),
            make_sample(3, 0.040, 0.045, 0.022, 3, 0.04, 0.02),
        ];
        let series = FitSeries::from_samples(&samples, 0, 0.020);
        assert_eq!(
            series.causal_cmd_row[2],
            Some(1),
            "RX at 22 ms after submit at 20 ms (return 25 ms) must select prior command row 1"
        );
    }
}
