//! One Cartesian jog step (design `wasm-jog-spec` §1.2). Pure and alloc-free: every buffer is
//! a fixed-size stack array, so the same code runs in armd and in the cockpit's WASM module.

use super::snapshot::{JogModel, JOG_MAX_DOF};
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
    pub const LAG_TAPER: u32 = 1 << 11;
    pub const ECHO_HOLD: u32 = 1 << 12;
    pub const POSITION_LIMIT: u32 = 1 << 13;
}

/// Jog frames of the twist (`io[30]`).
pub const FRAME_BASE: u8 = 0;
pub const FRAME_TOOL: u8 = 1;
pub const FRAME_CAMERA: u8 = 2;

/// Largest joint step of one solve before it counts as a branch jump (rad).
pub const BRANCH_RAD: f64 = 0.3;
/// Largest distance of a joint target from the last echoed target while moving away (rad);
/// below armd's 0.35 rad jump limit (reference.rs:391).
pub const ECHO_HOLD_RAD: f64 = 0.30;
/// Lag taper: full speed below this fraction of `servo_max_lead_rad`, zero above [`TAPER_END`].
pub const TAPER_START: f64 = 0.60;
pub const TAPER_END: f64 = 0.90;
/// First-order low-pass time constant for the per-joint lag fed into the lag taper (s).
pub const TAPER_LAG_TAU_S: f64 = 0.10;
/// Maximum upward recovery rate of the lag taper scale (1/s; +0.05 per 20 ms, +0.10 per 40 ms).
pub const TAPER_RISE_RATE_PER_S: f64 = 2.5;
/// Solver iterations per step.
pub const MAX_ITERS: usize = 2;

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
    /// `[vx, vy, vz, wx, wy, wz]` in [`Self::frame`] (m/s, rad/s) before `speed_scale`.
    pub twist: [f64; 6],
    pub frame: u8,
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

/// Committed (`q_ref`) and pending (`q_cand`) joint targets, plus lag-taper smoothing state.
#[derive(Debug, Clone, Copy)]
pub struct JogState {
    q_ref: [f64; JOG_MAX_DOF],
    q_cand: [f64; JOG_MAX_DOF],
    seeded: bool,
    lag_lpf: [f64; JOG_MAX_DOF],
    lag_lpf_cand: [f64; JOG_MAX_DOF],
    lag_lpf_valid: bool,
    lag_lpf_cand_valid: bool,
    taper_scale: f64,
    taper_scale_cand: f64,
    taper_joints: u32,
    taper_joints_cand: u32,
}

impl Default for JogState {
    fn default() -> Self {
        Self {
            q_ref: [0.0; JOG_MAX_DOF],
            q_cand: [0.0; JOG_MAX_DOF],
            seeded: false,
            lag_lpf: [0.0; JOG_MAX_DOF],
            lag_lpf_cand: [0.0; JOG_MAX_DOF],
            lag_lpf_valid: false,
            lag_lpf_cand_valid: false,
            taper_scale: 1.0,
            taper_scale_cand: 1.0,
            taper_joints: 0,
            taper_joints_cand: 0,
        }
    }
}

/// Goal orientation handling of 5-DOF arms (chain.rs `solve_dls_ex`): yaw constrained at
/// `perp <= 0.045`, free at `>= 0.14`, smoothstep between; off within 0.03 m of the base axis.
#[derive(Debug, Clone, Copy)]
struct YawRule {
    free_yaw: f64,
    z_weight: f64,
}

impl YawRule {
    fn new(arm_dof: usize, goal_r: &Mat3, goal_p: &Vec3) -> Self {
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

fn scale3(v: &Vec3, s: f64) -> Vec3 { [v[0] * s, v[1] * s, v[2] * s] }

fn all_finite(v: &[f64]) -> bool { v.iter().all(|x| x.is_finite()) }

impl JogState {
    /// Committed target.
    pub fn q_ref(&self) -> &[f64; JOG_MAX_DOF] { &self.q_ref }
    /// Pending target of the last step.
    pub fn q_cand(&self) -> &[f64; JOG_MAX_DOF] { &self.q_cand }
    pub fn seeded(&self) -> bool { self.seeded }

    fn reset_taper(&mut self) {
        self.lag_lpf = [0.0; JOG_MAX_DOF];
        self.lag_lpf_cand = [0.0; JOG_MAX_DOF];
        self.lag_lpf_valid = false;
        self.lag_lpf_cand_valid = false;
        self.taper_scale = 1.0;
        self.taper_scale_cand = 1.0;
        self.taper_joints = 0;
        self.taper_joints_cand = 0;
    }

    /// Seed both targets with `q`. A non-finite or out-of-range joint (`dof` joints, beyond
    /// the widened limits by more than 0.5 rad) is not stored: the state stays as it was and is
    /// left unseeded. Entries past `dof` are stored as 0.
    pub fn reseed(&mut self, m: &JogModel, q: &[f64; JOG_MAX_DOF]) -> bool {
        let ok = (0..m.dof).all(|i| q[i].is_finite() && q[i] >= m.lo[i] - 0.5 && q[i] <= m.hi[i] + 0.5);
        if !ok {
            self.q_cand = self.q_ref;
            self.seeded = false;
            self.reset_taper();
            return false;
        }
        let mut s = [0.0; JOG_MAX_DOF];
        s[..m.dof].copy_from_slice(&q[..m.dof]);
        self.q_ref = s;
        self.q_cand = s;
        self.seeded = true;
        self.reset_taper();
        true
    }

    /// `q_ref = q_cand` (and commit pending lag-taper filter/hysteresis state).
    pub fn commit(&mut self) {
        self.q_ref = self.q_cand;
        self.lag_lpf = self.lag_lpf_cand;
        self.lag_lpf_valid = self.lag_lpf_cand_valid;
        self.taper_scale = self.taper_scale_cand;
        self.taper_joints = self.taper_joints_cand;
    }

    /// Drop the pending target (`q_cand = q_ref`) and require a reseed.
    pub fn fence(&mut self) {
        self.q_cand = self.q_ref;
        self.seeded = false;
        self.reset_taper();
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
        self.lag_lpf_cand = self.lag_lpf;
        self.lag_lpf_cand_valid = self.lag_lpf_valid;
        self.taper_scale_cand = self.taper_scale;
        self.taper_joints_cand = self.taper_joints;
        let q = self.q_ref;
        if !self.seeded {
            return JogOutput { q_target: q, tcp: [0.0; 6], status, limited, scale: 0.0, lag: 0.0, residual: 0.0 };
        }
        self.output(m, &q, status, limited, 0.0, 0.0, &inp.q_meas)
    }

    /// First-order low-pass filter on per-joint lag plus asymmetric taper hysteresis:
    /// scale falls immediately (fail-safe) and rises at most `TAPER_RISE_RATE_PER_S * dt`.
    fn smooth_lag_taper(
        &self,
        n: usize,
        q_ref: &[f64; JOG_MAX_DOF],
        q_meas: &[f64; JOG_MAX_DOF],
        dq: &[f64; JOG_MAX_DOF],
        lead: f64,
        dt: f64,
    ) -> ([f64; JOG_MAX_DOF], f64, u32) {
        let alpha = dt / (TAPER_LAG_TAU_S + dt);
        let mut lag_f = [0.0f64; JOG_MAX_DOF];
        for j in 0..n {
            let raw = q_ref[j] - q_meas[j];
            lag_f[j] = if self.lag_lpf_valid {
                self.lag_lpf[j] + alpha * (raw - self.lag_lpf[j])
            } else {
                raw
            };
        }
        let mut raw_taper = 1.0f64;
        let mut joints = 0u32;
        for j in 0..n {
            if dq[j] == 0.0 {
                continue;
            }
            let lag = lag_f[j];
            if lag == 0.0 || lag.signum() == dq[j].signum() {
                let frac = lag.abs() / lead;
                let f = ((TAPER_END - frac) / (TAPER_END - TAPER_START)).clamp(0.0, 1.0);
                if f < 1.0 {
                    joints |= 1 << j;
                    if f < raw_taper {
                        raw_taper = f;
                    }
                }
            }
        }
        let max_rise = TAPER_RISE_RATE_PER_S * dt;
        let taper_scale = if raw_taper < self.taper_scale {
            raw_taper
        } else {
            raw_taper.min(self.taper_scale + max_rise)
        };
        let active_joints = if taper_scale < 1.0 {
            if joints != 0 { joints } else { self.taper_joints }
        } else {
            0
        };
        (lag_f, taper_scale, active_joints)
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
        // 2. twist: speed_scale, caps, frame
        let s_in = inp.speed_scale;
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
        let q_ref = self.q_ref;
        let f_ref = m.frames(&q_ref);
        let tcp_ref = m.tcp_of(&f_ref.end);
        let rot = match inp.frame {
            FRAME_BASE => k::IDENTITY,
            FRAME_TOOL => tcp_ref.r,
            FRAME_CAMERA => k::mat_mul(&tcp_ref.r, &m.r_end_cam),
            _ => return self.reject(m, status::INVALID_INPUT, 0, inp),
        };
        let v_b = k::mat_vec(&rot, &v);
        let mut w_b = k::mat_vec(&rot, &w);
        if n == 5 {
            // yaw is coupled on 5-DOF arms: the user rotates in pitch and roll only
            w_b[2] = 0.0;
        }
        if k::norm(&v_b) == 0.0 && k::norm(&w_b) == 0.0 {
            let zero_dq = [0.0f64; JOG_MAX_DOF];
            let (lag_f, taper_scale, taper_joints) = self.smooth_lag_taper(n, &q_ref, &inp.q_meas, &zero_dq, m.lead, dt);
            self.q_cand = q_ref;
            self.lag_lpf_cand = lag_f;
            self.lag_lpf_cand_valid = true;
            self.taper_scale_cand = taper_scale;
            self.taper_joints_cand = taper_joints;
            return self.output(m, &q_ref, status::OK, lim, 1.0, 0.0, &inp.q_meas);
        }
        // 3. goal
        let dp_i = scale3(&v_b, dt);
        let dr_i = scale3(&w_b, dt);
        let p_g = k::add(&tcp_ref.p, &dp_i);
        let r_g = k::mat_mul(&k::exp_r(&dr_i), &tcp_ref.r);
        let yaw = YawRule::new(n, &r_g, &p_g);
        let wr = m.tuning.rot_weight;
        // 4.-5. damped least squares, ≤ MAX_ITERS iterations
        let mut q = q_ref;
        let mut singular = false;
        for it in 0..MAX_ITERS {
            let (jac, tcp) = task_jacobian(m, &q, wr, yaw.z_weight);
            let r_eff = yaw.align(&r_g, &tcp.r);
            let dp = k::sub(&p_g, &tcp.p);
            let dr = k::log_v(&k::mul_t(&r_eff, &tcp.r));
            let e = [dp[0], dp[1], dp[2], wr * dr[0], wr * dr[1], wr * yaw.z_weight * dr[2]];
            if it > 0 && k::norm(&dp) <= PAR.tol_pos / 10.0 && k::norm(&yaw.weigh(&dr)) <= PAR.tol_rot / 10.0 {
                break;
            }
            let smin = sigma_min(&jac, n);
            let sigma0 = m.tuning.sigma0;
            if it == 0 && smin < sigma0 {
                singular = true;
            }
            let lam = if smin < sigma0 { PAR.lam_min + (PAR.lam_max - PAR.lam_min) * (1.0 - smin / sigma0) } else { PAR.lam_min };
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
            let Some(y) = k::chol6(&a, &e) else {
                return self.reject(m, status::BRANCH, lim, inp);
            };
            for j in 0..n {
                let dq: f64 = (0..6).map(|r| jac[j][r] * y[r]).sum();
                q[j] += dq;
            }
        }
        // 6. branch check on the raw solve, then the uniform velocity scale
        let mut dq = [0.0f64; JOG_MAX_DOF];
        for j in 0..n {
            dq[j] = q[j] - q_ref[j];
            if !dq[j].is_finite() || dq[j].abs() > BRANCH_RAD {
                return self.reject(m, status::BRANCH, lim, inp);
            }
        }
        let mut scale = 1.0f64;
        let bound = |s: f64, j: usize, flag: u32, scale: &mut f64, lim: &mut u32| {
            if s < *scale {
                *scale = s.max(0.0);
            }
            if s < 1.0 {
                *lim |= flag | (1 << j);
            }
        };
        for j in 0..n {
            let step_max = m.vmax[j] * dt;
            if dq[j].abs() > step_max {
                bound(step_max / dq[j].abs(), j, limited::VELOCITY, &mut scale, &mut lim);
            }
        }
        // 7. directional bounds: smoothed lag taper against q_meas, hold against the echo
        let (lag_f, taper_scale, taper_joints) = self.smooth_lag_taper(n, &q_ref, &inp.q_meas, &dq, m.lead, dt);
        if taper_scale < 1.0 {
            if taper_scale < scale {
                scale = taper_scale;
            }
            lim |= limited::LAG_TAPER | taper_joints;
        }
        for j in 0..n {
            if dq[j] == 0.0 {
                continue;
            }
            let gap = q_ref[j] - inp.echo[j];
            if gap == 0.0 || gap.signum() == dq[j].signum() {
                let room = ECHO_HOLD_RAD - gap.abs();
                if room < dq[j].abs() * scale {
                    bound(room / dq[j].abs(), j, limited::ECHO_HOLD, &mut scale, &mut lim);
                }
            }
        }
        let mut q_c = q_ref;
        for j in 0..n {
            let lo = m.lo[j].min(q_ref[j]);
            let hi = m.hi[j].max(q_ref[j]);
            let v = q_ref[j] + scale * dq[j];
            q_c[j] = v.clamp(lo, hi);
            if q_c[j] != v {
                lim |= limited::POSITION_LIMIT | (1 << j);
            }
        }
        // 8. residual after all scaling
        let f_c = m.frames(&q_c);
        let tcp_c = m.tcp_of(&f_c.end);
        let dp_a = k::sub(&tcp_c.p, &tcp_ref.p);
        let dr_a = k::log_v(&k::mul_t(&tcp_c.r, &tcp_ref.r));
        let n_dp = k::norm(&dp_i);
        let residual;
        let mut ok = true;
        if n_dp >= TRANS_MIN_M {
            let sp = scale * n_dp;
            if sp < TRANS_MIN_M {
                residual = k::norm(&k::sub(&dp_a, &scale3(&dp_i, scale)));
                ok &= residual <= LATERAL_MIN_M;
            } else {
                let u = scale3(&dp_i, 1.0 / n_dp);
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
        let rot_err = k::norm(&yaw.weigh(&k::sub(&scale3(&dr_i, scale), &dr_a)));
        let rot_tol = ROT_MIN_RAD.max(REL_TOL * scale * k::norm(&yaw.weigh(&dr_i)));
        ok &= rot_err <= rot_tol && all_finite(&q_c[..n]);
        if !ok {
            return self.reject(m, status::REFUSED, lim, inp);
        }
        self.q_cand = q_c;
        self.lag_lpf_cand = lag_f;
        self.lag_lpf_cand_valid = true;
        self.taper_scale_cand = taper_scale;
        self.taper_joints_cand = taper_joints;
        let st = if singular { status::SINGULAR } else { status::OK };
        self.output(m, &q_c, st, lim, scale, residual, &inp.q_meas)
    }
}

#[cfg(test)]
#[path = "step_tests.rs"]
mod tests;
