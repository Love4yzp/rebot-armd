//! One Cartesian jog step (design `wasm-jog-spec` §1.2). Pure and alloc-free: every buffer is
//! a fixed-size stack array, so the same code runs in armd and in the cockpit's WASM module.

use super::snapshot::{JogLimitMode, JogModel, JOG_MAX_DOF};
use crate::kinematics::{self as k, Mat3, Vec3, PAR};

/// Step status (`io[54]`).
pub mod status {
    /// Target produced.
    pub const OK: u32 = 0;
    /// Target produced; σ_min of the weighted task Jacobian is below σ0 (damped).
    pub const SINGULAR: u32 = 1;
    /// The residual check failed (§1.2 item 8); the target is the committed pose.
    pub const REFUSED: u32 = 2;
    /// The solver step was non-finite or moved a joint more than [`super::BRANCH_RAD`].
    pub const BRANCH: u32 = 3;
    /// Non-finite or out-of-range input, unknown frame, or no seed.
    pub const INVALID_INPUT: u32 = 4;
    /// Stale or unknown handle (ABI only).
    pub const INVALID_HANDLE: u32 = 5;
}

/// Limited bits (`io[55]`): bits 0..8 name the joints that bound the step; the flags below say why.
pub mod limited {
    pub const LINEAR_CAP: u32 = 1 << 8;
    pub const ANGULAR_CAP: u32 = 1 << 9;
    pub const VELOCITY: u32 = 1 << 10;
    /// Per-joint lag-model speed cap (`v_lag_j`) bound the step (replaces 1.6.4 `LAG_TAPER`).
    pub const LAG_CAP: u32 = 1 << 11;
    pub const ECHO_HOLD: u32 = 1 << 12;
    pub const POSITION_LIMIT: u32 = 1 << 13;
    /// Unfiltered measured-lag hard hold at `servo_max_lead_rad` bound the step.
    pub const LAG_HOLD: u32 = 1 << 14;
    /// Workspace table floor + `jog_floor_margin_m` clamped or stopped the step.
    pub const FLOOR: u32 = 1 << 15;
}

/// Jog frames of the twist (`io[30]`).
pub const FRAME_BASE: u8 = 0;
pub const FRAME_TOOL: u8 = 1;
pub const FRAME_CAMERA: u8 = 2;

/// Step mode (`io[34]`): Cartesian twist IK or direct per-joint angular rates.
pub const MODE_CARTESIAN: u8 = 0;
pub const MODE_JOINT_RATE: u8 = 1;

/// Largest joint step of one solve before it counts as a branch jump (rad).
pub const BRANCH_RAD: f64 = 0.3;
/// Largest distance of a joint target from the last echoed target while moving away (rad);
/// below armd's 0.35 rad jump limit (reference.rs:391).
pub const ECHO_HOLD_RAD: f64 = 0.30;
/// Solver iterations per step.
pub const MAX_ITERS: usize = 2;
/// Break-away time budget for the dead-band minimum jog rate floor (s): when `jog_lag.dead_band_rad`
/// has any axis > 0, non-zero input is raised so the dominant moving joint reaches at least
/// `dead_band_rad[j] / DEAD_BAND_BREAK_S`, capped at the existing cap at the current speed.
pub const DEAD_BAND_BREAK_S: f64 = 0.25;
/// Distance to a joint position limit inside which approach speed tapers linearly down to
/// [`LIMIT_TAPER_MIN`] of the nominal step (rad; 1.6.5 A4).
pub const LIMIT_TAPER_RAD: f64 = 0.10;
/// Minimum speed-taper factor inside [`LIMIT_TAPER_RAD`].
pub const LIMIT_TAPER_MIN: f64 = 0.10;
/// Sub-nanoradian joint step noise ignored by directional joint-limit bounds (rad).
const DQ_LIMIT_EPS: f64 = 1e-9;

const TRANS_MIN_M: f64 = 0.05e-3;
const COS_MIN: f64 = 0.95;
const LATERAL_MIN_M: f64 = 0.5e-3;
const ROT_MIN_RAD: f64 = 0.2 * std::f64::consts::PI / 180.0;
const REL_TOL: f64 = 0.20;
const ROT_ONLY_DRIFT_M: f64 = 0.3e-3;
const JACOBI_SWEEPS: usize = 8;

/// Inputs of one step (the IO block of §1.3).
#[derive(Debug, Clone, Copy)]
pub struct JogInput {
    pub q_meas: [f64; JOG_MAX_DOF],
    pub echo: [f64; JOG_MAX_DOF],
    /// In `MODE_CARTESIAN`: `[vx, vy, vz, wx, wy, wz]` in [`Self::frame`] (m/s, rad/s) before `speed_scale`.
    /// In `MODE_JOINT_RATE`: per-joint angular rates `[dq0..dq5]` (rad/s) before `speed_scale`.
    pub twist: [f64; 6],
    pub frame: u8,
    pub mode: u8,
    pub dt_s: f64,
    pub speed_scale: f64,
}

/// Outputs of one step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JogOutput {
    pub q_target: [f64; JOG_MAX_DOF],
    /// TCP xyz (m) and rpy (rad) of `q_target`.
    pub tcp: [f64; 6],
    pub status: u32,
    pub limited: u32,
    /// Applied uniform scale of the solved joint step.
    pub scale: f64,
    /// Largest |q_target - q_meas| of the arm joints (rad).
    pub lag: f64,
    /// Translation residual of the residual check (m).
    pub residual: f64,
}

/// Committed (`q_ref`) and pending (`q_cand`) joint targets.
#[derive(Debug, Clone, Copy, Default)]
pub struct JogState {
    q_ref: [f64; JOG_MAX_DOF],
    q_cand: [f64; JOG_MAX_DOF],
    seeded: bool,
}

/// Goal orientation handling:
/// - 5-DOF arms (`chain.rs` `solve_dls_ex`): yaw constrained at `perp <= 0.045`, free at `>= 0.14`,
///   smoothstep between; off within 0.03 m of the base axis.
/// - 6-DOF arms in `FRAME_BASE` without commanded base-Z yaw (`w_b_z == 0`): free tool yaw about
///   base Z (`free_yaw = 1`, `z_weight = 0`) so base strafe moves J1 without J5/J6 counter-rotation,
///   matching legacy Expert base jog; `FRAME_CAMERA` / `FRAME_TOOL` and explicit base-Z yaw stay
///   fully constrained.
#[derive(Debug, Clone, Copy)]
struct YawRule {
    free_yaw: f64,
    z_weight: f64,
}

impl YawRule {
    fn new(arm_dof: usize, frame: u8, w_b_z: f64, goal_r: &Mat3, goal_p: &Vec3) -> Self {
        if arm_dof == 6 {
            return if frame == FRAME_BASE && w_b_z == 0.0 {
                Self { free_yaw: 1.0, z_weight: 0.0 }
            } else {
                Self { free_yaw: 0.0, z_weight: 1.0 }
            };
        }
        let r_xy = (goal_p[0] * goal_p[0] + goal_p[1] * goal_p[1]).sqrt();
        if arm_dof != 5 || r_xy < 0.03 {
            return Self { free_yaw: 0.0, z_weight: 1.0 };
        }
        let x_z = k::column(goal_r, 0)[2];
        let perp = (1.0 - x_z * x_z).max(0.0).sqrt();
        let fy = if perp <= 0.045 {
            0.0
        } else if perp >= 0.14 {
            1.0
        } else {
            let t = (perp - 0.045) / (0.14 - 0.045);
            t * t * (3.0 - 2.0 * t)
        };
        Self { free_yaw: fy, z_weight: 1.0 - fy }
    }

    fn align(&self, goal_r: &Mat3, r_curr: &Mat3) -> Mat3 {
        if self.free_yaw <= 0.0 {
            return *goal_r;
        }
        let m = k::mat_mul(goal_r, &k::transpose(r_curr));
        let dpsi = (m[0][1] - m[1][0]).atan2(m[0][0] + m[1][1]) * self.free_yaw;
        k::mat_mul(&k::axis_r(&[0.0, 0.0, 1.0], dpsi), goal_r)
    }

    fn weigh(&self, v: &Vec3) -> Vec3 { [v[0], v[1], v[2] * self.z_weight] }
}

/// Smallest eigenvalue of the symmetric `n`×`n` matrix `a` (cyclic Jacobi, fixed sweeps).
pub fn min_eigenvalue(mut a: [[f64; 6]; 6], n: usize) -> f64 {
    for _ in 0..JACOBI_SWEEPS {
        for p in 0..n {
            for q in (p + 1)..n {
                let apq = a[p][q];
                if apq.abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * apq);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for r in 0..n {
                    let arp = a[r][p];
                    let arq = a[r][q];
                    a[r][p] = c * arp - s * arq;
                    a[r][q] = s * arp + c * arq;
                }
                for r in 0..n {
                    let apr = a[p][r];
                    let aqr = a[q][r];
                    a[p][r] = c * apr - s * aqr;
                    a[q][r] = s * apr + c * aqr;
                }
            }
        }
    }
    (0..n).map(|i| a[i][i]).fold(f64::INFINITY, f64::min)
}

/// Weighted task Jacobian columns `[v; w·ωx; w·ωy; w·zw·ωz]` at the TCP for armd angles `q`.
fn task_jacobian(m: &JogModel, q: &[f64; JOG_MAX_DOF], w: f64, zw: f64) -> ([[f64; 6]; JOG_MAX_DOF], k::Pose) {
    let f = m.frames(q);
    let tcp = m.tcp_of(&f.end);
    let mut jac = [[0.0f64; 6]; JOG_MAX_DOF];
    for j in 0..m.arm_dof {
        let a = f.axes[j];
        let v = k::cross(&a, &k::sub(&tcp.p, &f.origins[j]));
        jac[j] = [v[0], v[1], v[2], w * a[0], w * a[1], w * zw * a[2]];
    }
    (jac, tcp)
}

/// σ_min of the weighted task Jacobian: square root of the smallest eigenvalue of `J_tᵀ J_t`.
pub fn sigma_min(jac: &[[f64; 6]; JOG_MAX_DOF], n: usize) -> f64 {
    let mut g = [[0.0f64; 6]; 6];
    for a in 0..n {
        for b in a..n {
            let s: f64 = (0..6).map(|r| jac[a][r] * jac[b][r]).sum();
            g[a][b] = s;
            g[b][a] = s;
        }
    }
    min_eigenvalue(g, n).max(0.0).sqrt()
}

/// σ_min over `rows` active task rows and `n` joints; for redundant tasks (`rows < n`, e.g.
/// 5-DOF free-yaw task on a 6-DOF arm) uses `J_rows J_rowsᵀ` so the null space does not report a
/// spurious zero singular value.
fn task_sigma_min(jac: &[[f64; 6]; JOG_MAX_DOF], rows: usize, n: usize) -> f64 {
    if rows < n {
        let mut g = [[0.0f64; 6]; 6];
        for r in 0..rows {
            for c in r..rows {
                let s: f64 = jac[..n].iter().map(|col| col[r] * col[c]).sum();
                g[r][c] = s;
                g[c][r] = s;
            }
        }
        min_eigenvalue(g, rows).max(0.0).sqrt()
    } else {
        sigma_min(jac, n)
    }
}

fn scale3(v: &Vec3, s: f64) -> Vec3 { [v[0] * s, v[1] * s, v[2] * s] }

fn all_finite(v: &[f64]) -> bool { v.iter().all(|x| x.is_finite()) }

/// Solve one damped least-squares step `dq = Jᵀ (J Jᵀ + λ² I)⁻¹ e`, returning `(dq, sigma_min)`.
fn dls_solve(
    jac: &[[f64; 6]; JOG_MAX_DOF],
    task_rows: usize,
    n: usize,
    sigma0: f64,
    e: &[f64; 6],
) -> Option<([f64; JOG_MAX_DOF], f64)> {
    let smin = task_sigma_min(jac, task_rows, n);
    let lam = if smin < sigma0 {
        PAR.lam_min + (PAR.lam_max - PAR.lam_min) * (1.0 - smin / sigma0)
    } else {
        PAR.lam_min
    };
    let mut a = [0.0f64; 36];
    for r in 0..6 {
        for c in r..6 {
            let s: f64 = jac[..n].iter().map(|col| col[r] * col[c]).sum();
            a[r * 6 + c] = s;
            a[c * 6 + r] = s;
        }
    }
    for r in 0..6 {
        a[r * 6 + r] += lam * lam;
    }
    let y = k::chol6(&a, e)?;
    let mut dq = [0.0f64; JOG_MAX_DOF];
    for j in 0..n {
        dq[j] = (0..6).map(|r| jac[j][r] * y[r]).sum();
    }
    Some((dq, smin))
}

fn solve_cartesian_ik(
    m: &JogModel,
    q_ref: &[f64; JOG_MAX_DOF],
    p_g: &Vec3,
    r_g: &Mat3,
    yaw: &YawRule,
    task_rows: usize,
) -> Option<([f64; JOG_MAX_DOF], bool)> {
    let n = m.arm_dof;
    let wr = m.tuning.rot_weight;
    let mut q = *q_ref;
    let mut singular = false;
    for it in 0..MAX_ITERS {
        let (jac, tcp) = task_jacobian(m, &q, wr, yaw.z_weight);
        let r_eff = yaw.align(r_g, &tcp.r);
        let dp = k::sub(p_g, &tcp.p);
        let dr = k::log_v(&k::mul_t(&r_eff, &tcp.r));
        let e = [dp[0], dp[1], dp[2], wr * dr[0], wr * dr[1], wr * yaw.z_weight * dr[2]];
        if it > 0 && k::norm(&dp) <= PAR.tol_pos / 10.0 && k::norm(&yaw.weigh(&dr)) <= PAR.tol_rot / 10.0 {
            break;
        }
        let (dq_it, smin) = dls_solve(&jac, task_rows, n, m.tuning.sigma0, &e)?;
        if it == 0 && smin < m.tuning.sigma0 {
            singular = true;
        }
        for j in 0..n {
            q[j] += dq_it[j];
        }
    }
    Some((q, singular))
}

/// Scale a non-zero base-frame translation twist up to the dead-band floor so the dominant
/// moving joint's rate reaches at least `dead_band_rad[j] / DEAD_BAND_BREAK_S`, never above
/// `v_cap` (the Cartesian linear cap at the current speed). Exact zero at neutral; no-op when
/// all resolved `dead_band_rad` entries are zero.
fn apply_translation_dead_band_floor(
    m: &JogModel,
    q_ref: &[f64; JOG_MAX_DOF],
    tcp_ref: &k::Pose,
    frame: u8,
    v_b: Vec3,
    w_b_z: f64,
    v_cap: f64,
) -> Vec3 {
    let nv = k::norm(&v_b);
    if !m.has_dead_band() || nv == 0.0 || nv >= v_cap || v_cap <= 0.0 {
        return v_b;
    }
    let n = m.arm_dof;
    let yaw = YawRule::new(n, frame, w_b_z, &tcp_ref.r, &tcp_ref.p);
    let task_rows = if yaw.z_weight == 0.0 { 5 } else { 6 };
    let (jac, _) = task_jacobian(m, q_ref, m.tuning.rot_weight, yaw.z_weight);
    let e_v = [v_b[0], v_b[1], v_b[2], 0.0, 0.0, 0.0];
    let Some((qdot, _)) = dls_solve(&jac, task_rows, n, m.tuning.sigma0, &e_v) else {
        return v_b;
    };
    let mut dom = 0usize;
    let mut max_rate = 0.0f64;
    for (j, &qdot_j) in qdot.iter().enumerate().take(n) {
        let r = qdot_j.abs();
        if r.is_finite() && r > max_rate {
            max_rate = r;
            dom = j;
        }
    }
    let floor_rate = m.dead_band[dom] / DEAD_BAND_BREAK_S;
    if max_rate <= 1e-12 || floor_rate <= max_rate {
        return v_b;
    }
    let k_scale = (floor_rate / max_rate).min(v_cap / nv);
    if k_scale > 1.0 && k_scale.is_finite() {
        scale3(&v_b, k_scale)
    } else {
        v_b
    }
}

/// Apply the per-joint dead-band floor to non-zero `MODE_JOINT_RATE` look rates (J4/J5),
/// never above `w_cap` (the look cap at the current speed). Exact zero at neutral.
fn apply_joint_rate_dead_band_floor(m: &JogModel, mut rate: [f64; 2], w_cap: f64) -> [f64; 2] {
    if !m.has_dead_band() || w_cap <= 0.0 {
        return rate;
    }
    for (k_ax, j) in [3usize, 4usize].into_iter().enumerate() {
        let r = rate[k_ax];
        if r != 0.0 && m.dead_band[j] > 0.0 {
            let floor = (m.dead_band[j] / DEAD_BAND_BREAK_S).min(w_cap);
            if r.abs() < floor {
                rate[k_ax] = r.signum() * floor;
            }
        }
    }
    let n_rate = (rate[0] * rate[0] + rate[1] * rate[1]).sqrt();
    if n_rate > w_cap && n_rate.is_finite() {
        let k_c = w_cap / n_rate;
        rate[0] *= k_c;
        rate[1] *= k_c;
    }
    rate
}

/// Clear `POSITION_LIMIT` (and orphan joint bits) when floor bisection stops strictly short of
/// the candidate step that had reached a joint limit.
fn clear_position_limit_if_short(bound_lim: &mut u32, t_f: f64) {
    const OTHER_JOINT_FLAGS: u32 =
        limited::VELOCITY | limited::LAG_CAP | limited::ECHO_HOLD | limited::LAG_HOLD;
    if t_f < 1.0 - 1e-12 && (*bound_lim & limited::POSITION_LIMIT) != 0 {
        *bound_lim &= !limited::POSITION_LIMIT;
        if (*bound_lim & OTHER_JOINT_FLAGS) == 0 {
            *bound_lim &= !0xFF;
        }
    }
}

/// Uniformly scale a proposed joint increment `dq` against per-joint velocity, `LAG_CAP`,
/// joint-limit approach taper, unfiltered `LAG_HOLD`, `ECHO_HOLD`, and directional `POSITION_LIMIT`.
fn clamp_joint_step(
    m: &JogModel,
    q_ref: &[f64; JOG_MAX_DOF],
    dq: &[f64; JOG_MAX_DOF],
    inp: &JogInput,
    dt: f64,
) -> ([f64; JOG_MAX_DOF], f64, u32) {
    let n = m.arm_dof;
    let mut scale = 1.0f64;
    let mut scale_lim = 0u32;
    const BOUND_TIE_EPS: f64 = 1e-12;
    let apply_bound = |s: f64, j: usize, flag: u32, scale: &mut f64, scale_lim: &mut u32| {
        let s_clamped = s.max(0.0);
        if s_clamped >= 1.0 {
            return;
        }
        if s_clamped + BOUND_TIE_EPS < *scale {
            *scale = s_clamped;
            *scale_lim = flag | (1 << j);
        } else if (s_clamped - *scale).abs() <= BOUND_TIE_EPS {
            *scale = (*scale).min(s_clamped);
            *scale_lim |= flag | (1 << j);
        }
    };
    for j in 0..n {
        if dq[j] == 0.0 {
            continue;
        }
        let vel_max = m.vmax[j] * dt;
        let lag = q_ref[j] - inp.q_meas[j];
        let toward_meas = lag != 0.0 && lag.signum() != dq[j].signum();
        // Lag-model cap restricts motion extending lag away from q_meas; when reversing back
        // toward q_meas, allow up to `servo_max_velocity` to unwind the opposite-sign lag
        // without overshooting past `q_meas` by more than one `v_lag_eff * dt` increment.
        // `speed_scale` scales the twist / joint rates only; `LAG_CAP` is the servo's
        // physical limit (not a user speed preference) while staying within `LAG_HOLD`.
        let lag_max = if m.v_lag[j].is_finite() {
            let v_lag_eff = m.v_lag[j];
            if toward_meas {
                lag.abs() + v_lag_eff * dt
            } else {
                v_lag_eff * dt
            }
        } else {
            f64::INFINITY
        };
        let step_max = vel_max.min(lag_max);
        if dq[j].abs() > step_max {
            let flag = if (lag_max - vel_max).abs() <= BOUND_TIE_EPS * vel_max.max(1.0) {
                limited::LAG_CAP | limited::VELOCITY
            } else if lag_max < vel_max {
                limited::LAG_CAP
            } else {
                limited::VELOCITY
            };
            apply_bound(step_max / dq[j].abs(), j, flag, &mut scale, &mut scale_lim);
        }
    }
    // Speed taper inside LIMIT_TAPER_RAD (0.10 rad) when moving toward a joint limit.
    let JogLimitMode::Stop = m.limit_mode;
    let mut limit_taper = 1.0f64;
    for j in 0..n {
        if dq[j].abs() <= DQ_LIMIT_EPS {
            continue;
        }
        let room = if dq[j] > 0.0 {
            (m.hi[j] - q_ref[j]).max(0.0)
        } else {
            (q_ref[j] - m.lo[j]).max(0.0)
        };
        if room < LIMIT_TAPER_RAD {
            let t = (room / LIMIT_TAPER_RAD).max(LIMIT_TAPER_MIN);
            if t < limit_taper {
                limit_taper = t;
            }
        }
    }
    if limit_taper < 1.0 {
        scale *= limit_taper;
        scale_lim = 0;
    }
    // Directional bounds: unfiltered measured-lag hard hold at L (preserving recovery toward
    // q_meas from outside the envelope while bounding crossover on the far side), echo hold,
    // and directional joint-limit stop (`scale <= room_j / |dq_j|`).
    let hold_rad = super::lag::LAG_HOLD_FRAC * m.lead;
    for j in 0..n {
        if dq[j] == 0.0 {
            continue;
        }
        let lag = q_ref[j] - inp.q_meas[j];
        let room = if lag == 0.0 || lag.signum() == dq[j].signum() {
            hold_rad - lag.abs()
        } else {
            lag.abs() + hold_rad
        };
        if room <= 0.0 || room < dq[j].abs() * scale {
            apply_bound(room / dq[j].abs(), j, limited::LAG_HOLD, &mut scale, &mut scale_lim);
        }
    }
    for j in 0..n {
        if dq[j] == 0.0 {
            continue;
        }
        let gap = q_ref[j] - inp.echo[j];
        if gap == 0.0 || gap.signum() == dq[j].signum() {
            let room = ECHO_HOLD_RAD - gap.abs();
            if room <= 0.0 || room < dq[j].abs() * scale {
                apply_bound(room / dq[j].abs(), j, limited::ECHO_HOLD, &mut scale, &mut scale_lim);
            }
        }
    }
    for j in 0..n {
        if dq[j].abs() <= DQ_LIMIT_EPS {
            continue;
        }
        let room = if dq[j] > 0.0 {
            (m.hi[j] - q_ref[j]).max(0.0)
        } else {
            (q_ref[j] - m.lo[j]).max(0.0)
        };
        if room <= 0.0 || room <= dq[j].abs() * scale + BOUND_TIE_EPS * dq[j].abs() {
            apply_bound(room / dq[j].abs(), j, limited::POSITION_LIMIT, &mut scale, &mut scale_lim);
        }
    }
    let mut q_c = *q_ref;
    for j in 0..n {
        let lo = m.lo[j].min(q_ref[j]);
        let hi = m.hi[j].max(q_ref[j]);
        // Pure floating-point / sub-DQ_LIMIT_EPS rounding safeguard; POSITION_LIMIT is set above.
        q_c[j] = (q_ref[j] + scale * dq[j]).clamp(lo, hi);
    }
    (q_c, scale, scale_lim)
}

#[derive(Clone, Copy)]
struct CartCandidate {
    q_c: [f64; JOG_MAX_DOF],
    scale: f64,
    bound_lim: u32,
    singular: bool,
    dp_i: Vec3,
    dr_i: Vec3,
    yaw: YawRule,
}

#[allow(clippy::too_many_arguments)]
fn solve_cartesian_candidate(
    m: &JogModel,
    q_ref: &[f64; JOG_MAX_DOF],
    tcp_ref: &k::Pose,
    inp: &JogInput,
    dt: f64,
    v_b: Vec3,
    w_b: Vec3,
    z_lift: f64,
) -> Option<CartCandidate> {
    let n = m.arm_dof;
    let dp_i = scale3(&v_b, dt);
    let dr_i = scale3(&w_b, dt);
    let p_g = [
        tcp_ref.p[0] + dp_i[0],
        tcp_ref.p[1] + dp_i[1],
        tcp_ref.p[2] + dp_i[2] + z_lift,
    ];
    let r_g = k::mat_mul(&k::exp_r(&dr_i), &tcp_ref.r);
    let yaw = YawRule::new(n, inp.frame, w_b[2], &r_g, &p_g);
    let task_rows = if yaw.z_weight == 0.0 { 5 } else { 6 };
    let (q, singular) = solve_cartesian_ik(m, q_ref, &p_g, &r_g, &yaw, task_rows)?;
    let mut dq = [0.0f64; JOG_MAX_DOF];
    for j in 0..n {
        dq[j] = q[j] - q_ref[j];
        if !dq[j].is_finite() || dq[j].abs() > BRANCH_RAD {
            return None;
        }
    }
    let (q_c, scale, bound_lim) = clamp_joint_step(m, q_ref, &dq, inp, dt);
    if !all_finite(&q_c[..n]) {
        return None;
    }
    Some(CartCandidate { q_c, scale, bound_lim, singular, dp_i, dr_i, yaw })
}

fn check_cartesian_residual(m: &JogModel, tcp_ref: &k::Pose, c: &CartCandidate) -> (bool, f64) {
    let n = m.arm_dof;
    let f_c = m.frames(&c.q_c);
    let tcp_c = m.tcp_of(&f_c.end);
    let dp_a = k::sub(&tcp_c.p, &tcp_ref.p);
    let dr_a = k::log_v(&k::mul_t(&tcp_c.r, &tcp_ref.r));
    let n_dp = k::norm(&c.dp_i);
    let residual;
    let mut ok = true;
    if n_dp >= TRANS_MIN_M {
        let sp = c.scale * n_dp;
        if sp < TRANS_MIN_M {
            residual = k::norm(&k::sub(&dp_a, &scale3(&c.dp_i, c.scale)));
            ok &= residual <= LATERAL_MIN_M;
        } else {
            let u = scale3(&c.dp_i, 1.0 / n_dp);
            let along = k::dot(&dp_a, &u);
            let n_a = k::norm(&dp_a);
            let cos = if n_a > 0.0 { along / n_a } else { 0.0 };
            residual = k::norm(&k::sub(&dp_a, &scale3(&u, along)));
            ok &= cos >= COS_MIN && residual <= LATERAL_MIN_M.max(REL_TOL * sp);
        }
    } else {
        residual = k::norm(&dp_a);
        ok &= residual <= ROT_ONLY_DRIFT_M;
    }
    let rot_err = k::norm(&c.yaw.weigh(&k::sub(&scale3(&c.dr_i, c.scale), &dr_a)));
    let rot_tol = ROT_MIN_RAD.max(REL_TOL * c.scale * k::norm(&c.yaw.weigh(&c.dr_i)));
    ok &= rot_err <= rot_tol && all_finite(&c.q_c[..n]);
    (ok, residual)
}

#[allow(clippy::too_many_arguments)]
fn try_floor_candidate(
    fl: &super::floor::FloorLimits,
    m: &JogModel,
    q_ref: &[f64; JOG_MAX_DOF],
    tcp_ref: &k::Pose,
    inp: &JogInput,
    dt: f64,
    v_try: Vec3,
    w_try: Vec3,
) -> Option<CartCandidate> {
    let mut cand = solve_cartesian_candidate(m, q_ref, tcp_ref, inp, dt, v_try, w_try, 0.0)?;
    let intr = fl.intrusion(m, &m.frames(&cand.q_c));
    if intr > super::floor::FLOOR_EPS_M {
        let pure_lat = v_try[0] * v_try[0] + v_try[1] * v_try[1] > 0.0
            && v_try[2] >= 0.0
            && k::norm(&w_try) == 0.0;
        if pure_lat && intr <= super::floor::MAX_LATERAL_BOW_COMP_M && cand.scale > 1e-6 {
            let lift = (intr / cand.scale.max(0.25)).min(super::floor::MAX_LATERAL_BOW_COMP_M);
            let c2 = solve_cartesian_candidate(m, q_ref, tcp_ref, inp, dt, v_try, w_try, lift)?;
            if fl.intrusion(m, &m.frames(&c2.q_c)) > super::floor::FLOOR_EPS_M {
                return None;
            }
            cand = c2;
        } else {
            return None;
        }
    }
    if check_cartesian_residual(m, tcp_ref, &cand).0 {
        Some(cand)
    } else {
        None
    }
}

impl JogState {
    /// Committed target.
    pub fn q_ref(&self) -> &[f64; JOG_MAX_DOF] { &self.q_ref }
    /// Pending target of the last step.
    pub fn q_cand(&self) -> &[f64; JOG_MAX_DOF] { &self.q_cand }
    pub fn seeded(&self) -> bool { self.seeded }

    /// Seed both targets with `q`. A non-finite or out-of-range joint (`dof` joints, beyond
    /// the widened limits by more than 0.5 rad) is not stored: the state stays as it was and is
    /// left unseeded. Entries past `dof` are stored as 0.
    pub fn reseed(&mut self, m: &JogModel, q: &[f64; JOG_MAX_DOF]) -> bool {
        let ok = (0..m.dof).all(|i| q[i].is_finite() && q[i] >= m.lo[i] - 0.5 && q[i] <= m.hi[i] + 0.5);
        if !ok {
            self.q_cand = self.q_ref;
            self.seeded = false;
            return false;
        }
        let mut s = [0.0; JOG_MAX_DOF];
        s[..m.dof].copy_from_slice(&q[..m.dof]);
        self.q_ref = s;
        self.q_cand = s;
        self.seeded = true;
        true
    }

    /// `q_ref = q_cand`.
    pub fn commit(&mut self) {
        self.q_ref = self.q_cand;
    }

    /// Drop the pending target (`q_cand = q_ref`) and require a reseed.
    pub fn fence(&mut self) {
        self.q_cand = self.q_ref;
        self.seeded = false;
    }

    fn output(&self, m: &JogModel, q: &[f64; JOG_MAX_DOF], status: u32, limited: u32, scale: f64, residual: f64, q_meas: &[f64; JOG_MAX_DOF]) -> JogOutput {
        let tcp = m.tcp_pose(q);
        let rpy = k::r_to_rpy(&tcp.r);
        let n = m.arm_dof;
        let lag = (0..n).map(|i| (q[i] - q_meas[i]).abs()).fold(0.0, f64::max);
        JogOutput {
            q_target: *q,
            tcp: [tcp.p[0], tcp.p[1], tcp.p[2], rpy[0], rpy[1], rpy[2]],
            status,
            limited,
            scale,
            lag: if lag.is_finite() { lag } else { 0.0 },
            residual,
        }
    }

    fn reject(&mut self, m: &JogModel, status: u32, limited: u32, inp: &JogInput) -> JogOutput {
        self.q_cand = self.q_ref;
        let q = self.q_ref;
        if !self.seeded {
            return JogOutput { q_target: q, tcp: [0.0; 6], status, limited, scale: 0.0, lag: 0.0, residual: 0.0 };
        }
        self.output(m, &q, status, limited, 0.0, 0.0, &inp.q_meas)
    }

    /// One step from `q_ref`; leaves the result in `q_cand` (not committed).
    pub fn step(&mut self, m: &JogModel, inp: &JogInput) -> JogOutput {
        let n = m.arm_dof;
        if !self.seeded {
            return self.reject(m, status::INVALID_INPUT, 0, inp);
        }
        if !all_finite(&inp.q_meas[..n]) || !all_finite(&inp.echo[..n]) || !all_finite(&inp.twist)
            || !(inp.dt_s.is_finite() && inp.dt_s > 0.0) || !(inp.speed_scale.is_finite() && (0.0..=1.0).contains(&inp.speed_scale))
        {
            return self.reject(m, status::INVALID_INPUT, 0, inp);
        }
        let mut lim = 0u32;
        // 1. no catch-up after a long tick
        let dt = inp.dt_s.min(1.5 * m.period);
        let s_in = inp.speed_scale;
        let q_ref = self.q_ref;
        if inp.mode == MODE_JOINT_RATE {
            let wmax = match inp.frame {
                FRAME_BASE => m.caps.look_wmax_base_rps,
                FRAME_CAMERA => m.caps.view_wmax_rps,
                _ => return self.reject(m, status::INVALID_INPUT, 0, inp),
            };
            // Wrist look axes only (J4 = twist[3], J5 = twist[4]); J1-J3 and J6 must be zero.
            if n < 5
                || inp.twist[0] != 0.0
                || inp.twist[1] != 0.0
                || inp.twist[2] != 0.0
                || inp.twist[5] != 0.0
            {
                return self.reject(m, status::INVALID_INPUT, 0, inp);
            }
            let mut w = [inp.twist[3], inp.twist[4]];
            let nw = (w[0] * w[0] + w[1] * w[1]).sqrt();
            if !nw.is_finite() {
                return self.reject(m, status::INVALID_INPUT, 0, inp);
            }
            if nw > wmax {
                let k_w = wmax / nw;
                w[0] *= k_w;
                w[1] *= k_w;
                if nw > wmax * (1.0 + 1e-12) {
                    lim |= limited::ANGULAR_CAP;
                }
            }
            let rate = apply_joint_rate_dead_band_floor(m, [w[0] * s_in, w[1] * s_in], wmax * s_in);
            let mut dq = [0.0f64; JOG_MAX_DOF];
            dq[3] = rate[0] * dt;
            dq[4] = rate[1] * dt;
            if !dq[3].is_finite() || !dq[4].is_finite() {
                return self.reject(m, status::INVALID_INPUT, 0, inp);
            }
            if dq[3] == 0.0 && dq[4] == 0.0 {
                self.q_cand = q_ref;
                return self.output(m, &q_ref, status::OK, lim, 1.0, 0.0, &inp.q_meas);
            }
            let (mut q_c, mut scale, mut bound_lim) = clamp_joint_step(m, &q_ref, &dq, inp, dt);
            if !all_finite(&q_c[..n]) {
                return self.reject(m, status::BRANCH, lim | bound_lim, inp);
            }
            if let Some(fl) = super::floor::FloorLimits::compute(m, &m.frames(&q_ref)) {
                let (q_f, t_f, clamped) = fl.bisect_to_floor(m, &q_ref, &q_c);
                if clamped {
                    q_c = q_f;
                    scale *= t_f;
                    clear_position_limit_if_short(&mut bound_lim, t_f);
                    lim |= limited::FLOOR;
                }
            }
            self.q_cand = q_c;
            return self.output(m, &q_c, status::OK, lim | bound_lim, scale, 0.0, &inp.q_meas);
        }
        if inp.mode != MODE_CARTESIAN {
            return self.reject(m, status::INVALID_INPUT, 0, inp);
        }
        // 2. twist: speed_scale, caps, frame
        let mut v = scale3(&[inp.twist[0], inp.twist[1], inp.twist[2]], s_in);
        let mut w = scale3(&[inp.twist[3], inp.twist[4], inp.twist[5]], s_in);
        let (nv, nw) = (k::norm(&v), k::norm(&w));
        if nv > m.caps.linear_mps {
            v = scale3(&v, m.caps.linear_mps / nv);
            lim |= limited::LINEAR_CAP;
        }
        if nw > m.caps.angular_rps {
            w = scale3(&w, m.caps.angular_rps / nw);
            lim |= limited::ANGULAR_CAP;
        }
        let f_ref = m.frames(&q_ref);
        let tcp_ref = m.tcp_of(&f_ref.end);
        let rot = match inp.frame {
            FRAME_BASE => k::IDENTITY,
            FRAME_TOOL => tcp_ref.r,
            FRAME_CAMERA => k::mat_mul(&tcp_ref.r, &m.r_end_cam),
            _ => return self.reject(m, status::INVALID_INPUT, 0, inp),
        };
        let floor_limits = super::floor::FloorLimits::compute(m, &f_ref);
        let mut v_b = k::mat_vec(&rot, &v);
        let mut w_b = k::mat_vec(&rot, &w);
        if n == 5 {
            // yaw is coupled on 5-DOF arms: the user rotates in pitch and roll only
            w_b[2] = 0.0;
        }
        if k::norm(&v_b) == 0.0 && k::norm(&w_b) == 0.0 {
            self.q_cand = q_ref;
            return self.output(m, &q_ref, status::OK, lim, 1.0, 0.0, &inp.q_meas);
        }
        if let Some(fl) = &floor_limits {
            if fl.clamp_downward_velocity(&mut v_b, dt, false) {
                lim |= limited::FLOOR;
                if k::norm(&v_b) == 0.0 && k::norm(&w_b) == 0.0 {
                    self.q_cand = q_ref;
                    return self.output(m, &q_ref, status::OK, lim, 0.0, 0.0, &inp.q_meas);
                }
            }
        }
        let mut v_b = apply_translation_dead_band_floor(
            m,
            &q_ref,
            &tcp_ref,
            inp.frame,
            v_b,
            w_b[2],
            m.caps.linear_mps * s_in,
        );
        if let Some(fl) = &floor_limits {
            if fl.clamp_downward_velocity(&mut v_b, dt, true) {
                lim |= limited::FLOOR;
            }
        }
        // 3.-7. goal, damped least squares IK, branch check, and uniform velocity / lag / echo / limit bounds
        let Some(mut cand) = solve_cartesian_candidate(m, &q_ref, &tcp_ref, inp, dt, v_b, w_b, 0.0) else {
            return self.reject(m, status::BRANCH, lim, inp);
        };
        if let Some(fl) = &floor_limits {
            let intr = fl.intrusion(m, &m.frames(&cand.q_c));
            if intr > super::floor::FLOOR_EPS_M {
                let has_xy = v_b[0] * v_b[0] + v_b[1] * v_b[1] > 0.0;
                let has_rot = k::norm(&w_b) > 0.0;
                let pure_lat = has_xy && v_b[2] >= 0.0 && !has_rot;
                let mut resolved = false;

                // Pure horizontal translation with tiny FK/scaling bowing: lift goal slightly.
                if pure_lat && intr <= super::floor::MAX_LATERAL_BOW_COMP_M && cand.scale > 1e-6 {
                    let lift = (intr / cand.scale.max(0.25)).min(super::floor::MAX_LATERAL_BOW_COMP_M);
                    if let Some(c2) = solve_cartesian_candidate(m, &q_ref, &tcp_ref, inp, dt, v_b, w_b, lift) {
                        if fl.intrusion(m, &m.frames(&c2.q_c)) <= super::floor::FLOOR_EPS_M
                            && check_cartesian_residual(m, &tcp_ref, &c2).0
                        {
                            cand = c2;
                            resolved = true;
                        }
                    }
                }

                // Fallback ladder: (a) downward Z removed, (b) XY only, (c) upward component only.
                if !resolved && v_b[2] < 0.0 {
                    let v_a = [v_b[0], v_b[1], 0.0];
                    if has_xy || has_rot {
                        if let Some(ca) = try_floor_candidate(fl, m, &q_ref, &tcp_ref, inp, dt, v_a, w_b) {
                            cand = ca;
                            lim |= limited::FLOOR;
                            resolved = true;
                        }
                    }
                }
                if !resolved && has_xy && (v_b[2] != 0.0 || has_rot) {
                    let v_xy = [v_b[0], v_b[1], 0.0];
                    if let Some(cb) = try_floor_candidate(fl, m, &q_ref, &tcp_ref, inp, dt, v_xy, [0.0; 3]) {
                        cand = cb;
                        lim |= limited::FLOOR;
                        resolved = true;
                    }
                }
                if !resolved && v_b[2] > 0.0 {
                    let is_pure_up = !has_xy && !has_rot;
                    let up_cand = if is_pure_up {
                        Some(cand)
                    } else {
                        solve_cartesian_candidate(m, &q_ref, &tcp_ref, inp, dt, [0.0, 0.0, v_b[2]], [0.0; 3], 0.0)
                    };
                    if let Some(cc) = up_cand {
                        let f_cc = m.frames(&cc.q_c);
                        let ok_floor = fl.intrusion(m, &f_cc) <= super::floor::FLOOR_EPS_M
                            || !fl.all_elements_lower(m, &f_cc);
                        if ok_floor && check_cartesian_residual(m, &tcp_ref, &cc).0 {
                            cand = cc;
                            if !is_pure_up {
                                lim |= limited::FLOOR;
                            }
                            resolved = true;
                        }
                    }
                }
                if !resolved {
                    let (q_f, t_f, clamped) = fl.bisect_to_floor(m, &q_ref, &cand.q_c);
                    if clamped {
                        cand.q_c = q_f;
                        cand.scale *= t_f;
                        clear_position_limit_if_short(&mut cand.bound_lim, t_f);
                        lim |= limited::FLOOR;
                    }
                }
            }
        }
        lim |= cand.bound_lim;
        // 8. residual after all scaling
        let (ok, residual) = check_cartesian_residual(m, &tcp_ref, &cand);
        if !ok {
            return self.reject(m, status::REFUSED, lim, inp);
        }
        self.q_cand = cand.q_c;
        let st = if cand.singular { status::SINGULAR } else { status::OK };
        self.output(m, &cand.q_c, st, lim, cand.scale, residual, &inp.q_meas)
    }
}

#[cfg(test)]
#[path = "step_tests.rs"]
mod tests;

#[cfg(all(test, not(target_arch = "wasm32")))]
#[path = "limit_tests.rs"]
mod limit_tests;
