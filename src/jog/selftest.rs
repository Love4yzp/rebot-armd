//! Parity self-test of a [`KinSnapshot`] against the live owner configuration (design
//! `wasm-jog-spec` §2 "Self-test"): the snapshot is serialized, a [`JogModel`] is rebuilt from
//! the JSON, and both are compared. armd publishes `wasm_jog` only when every check passes.

use super::snapshot::{JogCaps, JogModel, KinModelSpec, KinSnapshot};
use crate::chain::MAX_CHAIN_JOINTS;
use crate::kinematics::{self as k};
use crate::model::ArmConfig;

/// Probe poses per check.
pub const PROBE_POSES: usize = 32;
const POS_TOL_M: f64 = 1e-9;
const ROT_TOL_RAD: f64 = 1e-9;
const VALUE_TOL: f64 = 1e-12;

/// The first failing check of the self-test table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SelfTestFailure {
    /// Row of the table: `rebuild`, `tcp_position`, `tcp_rotation`, `camera_rotation`,
    /// `r_end_cam`, `joint_mapping`, `correction`, `tcp_offset`, `position_limits`,
    /// `servo_velocity_limits`, `servo_max_lead_rad`, `served_period`.
    pub check: &'static str,
    pub detail: String,
}

fn fail(check: &'static str, detail: impl Into<String>) -> Result<(), SelfTestFailure> {
    Err(SelfTestFailure { check, detail: detail.into() })
}

/// Deterministic xorshift64* in [0, 1).
fn uniform(state: &mut u64) -> f64 {
    *state ^= *state >> 12;
    *state ^= *state << 25;
    *state ^= *state >> 27;
    (state.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11) as f64 / (1u64 << 53) as f64
}

/// Probe poses inside the effective limits: home, the limit midpoints, then seeded random poses.
pub fn probe_poses(cfg: &ArmConfig) -> Vec<[f64; MAX_CHAIN_JOINTS]> {
    let n = cfg.dof.min(MAX_CHAIN_JOINTS);
    let lim = |i: usize| cfg.limits.get(i).map_or((0.0, 0.0), |l| (f64::from(l.min_position), f64::from(l.max_position)));
    let mut out = Vec::with_capacity(PROBE_POSES);
    let mut home = [0.0; MAX_CHAIN_JOINTS];
    for i in 0..n {
        let (lo, hi) = lim(i);
        home[i] = cfg.home_positions.get(i).map_or(0.0, |v| f64::from(*v)).clamp(lo, hi);
    }
    out.push(home);
    let mut mid = [0.0; MAX_CHAIN_JOINTS];
    for i in 0..n {
        let (lo, hi) = lim(i);
        mid[i] = 0.5 * (lo + hi);
    }
    out.push(mid);
    let mut seed = 0x9e37_79b9_7f4a_7c15u64;
    while out.len() < PROBE_POSES {
        let mut q = [0.0; MAX_CHAIN_JOINTS];
        for i in 0..n {
            let (lo, hi) = lim(i);
            q[i] = lo + (hi - lo) * uniform(&mut seed);
        }
        out.push(q);
    }
    out
}

/// Owner state outside `ArmConfig` that the snapshot must match.
#[derive(Debug, Clone, Copy)]
pub struct LiveState<'a> {
    /// Period the live reference path serves targets at (`KinModelHub::live_served_period`; NaN when not seen yet).
    pub served_period_s: f64,
    /// Joint zero offsets in effect.
    pub joint_zero_offsets: &'a [f32],
}

/// Run every check of the table on `snap` against the live `cfg` and owner state.
pub fn self_test(cfg: &ArmConfig, snap: &KinSnapshot, live: &LiveState<'_>) -> Result<(), SelfTestFailure> {
    let live_state = live;
    let driver_served_period_s = live_state.served_period_s;
    let json = serde_json::to_string(snap).map_err(|e| SelfTestFailure { check: "rebuild", detail: e.to_string() })?;
    let (back, model) = JogModel::from_json(&json).map_err(|e| SelfTestFailure { check: "rebuild", detail: e })?;
    let live = &cfg.arm_model;
    // joint mapping and structure
    let lm = live.joint_map();
    let sm = model.arm_model().joint_map();
    if lm.len() != sm.len() || back.arm_dof != cfg.arm_dof() || back.dof != cfg.dof || back.gripper_index != cfg.gripper_index()
        || back.joint_names != cfg.joint_names || back.arm_joints != cfg.arm_joint_indices()
    {
        return fail("joint_mapping", "joint count, order, names, arm_dof or gripper index differ");
    }
    for (i, (a, b)) in lm.iter().zip(&sm).enumerate() {
        if a.sign != b.sign || (a.offset_rad - b.offset_rad).abs() > VALUE_TOL {
            return fail("joint_mapping", format!("joint {i}: live {a:?}, snapshot {b:?}"));
        }
    }
    if let crate::chain::ArmModel::Chain(c) = live {
        let names: Vec<&str> = match &back.model {
            KinModelSpec::Chain { geometry } => geometry.joints.iter().map(|j| j.name.as_str()).collect(),
            KinModelSpec::Builtin { .. } => return fail("joint_mapping", "live model is a URDF chain, snapshot is built-in"),
        };
        if names != c.joint_names.iter().map(String::as_str).collect::<Vec<_>>() {
            return fail("joint_mapping", "URDF joint names differ");
        }
    }
    // kinematic correction and TCP offset values
    match (live.correction(), model.arm_model().correction()) {
        (None, None) => {}
        (Some(a), Some(b)) => {
            let fa = serde_json::to_value(a).unwrap_or_default();
            let fb = serde_json::to_value(b).unwrap_or_default();
            if !values_close(&fa, &fb) {
                return fail("correction", "kinematic correction values differ");
            }
        }
        _ => return fail("correction", "kinematic correction present on one side only"),
    }
    if (0..3).any(|i| (cfg.tcp_offset[i] - back.tcp_offset[i]).abs() > VALUE_TOL) {
        return fail("tcp_offset", format!("live {:?}, snapshot {:?}", cfg.tcp_offset, back.tcp_offset));
    }
    let rec = live.r_end_cam(&cfg.camera_mount, f64::from(cfg.camera_mount.tilt_deg));
    // FK parity at the probe poses
    for (pi, q) in probe_poses(cfg).iter().enumerate() {
        let end = live.fk(q);
        let tcp_live = cfg.end_to_tcp(&end);
        let tcp_snap = model.tcp_pose(q);
        let dp = k::norm(&k::sub(&tcp_live.p, &tcp_snap.p));
        if dp.is_nan() || dp > POS_TOL_M {
            return fail("tcp_position", format!("probe {pi}: {dp:e} m"));
        }
        let dr = k::angle_between(&tcp_live.r, &tcp_snap.r);
        if dr.is_nan() || dr > ROT_TOL_RAD {
            return fail("tcp_rotation", format!("probe {pi}: {dr:e} rad"));
        }
        let dc = k::angle_between(&k::cam_rotation(&end, &rec), &model.cam_rotation(q));
        if dc.is_nan() || dc > ROT_TOL_RAD {
            return fail("camera_rotation", format!("probe {pi}: {dc:e} rad"));
        }
    }
    // camera mount elements (after the camera-rotation probes, which catch a rotated mount)
    if (0..3).any(|r| (0..3).any(|c| (rec[r][c] - model.r_end_cam()[r][c]).abs() > VALUE_TOL)) {
        return fail("r_end_cam", "R_end_cam elements differ");
    }
    // joint zero, bitwise
    let jz_live = live_state.joint_zero_offsets;
    let jz_snap = &back.joint_zero_offsets;
    if jz_live.len() != jz_snap.len() || jz_live.iter().zip(jz_snap).any(|(a, b)| a.to_bits() != b.to_bits()) {
        return fail("joint_zero", format!("live {jz_live:?}, snapshot {jz_snap:?}"));
    }
    // effective limits, bitwise
    let servo = cfg.servo_limits();
    for i in 0..cfg.dof {
        let l = &cfg.limits[i];
        let [a, b] = back.position_limits[i];
        if a.to_bits() != l.min_position.to_bits() || b.to_bits() != l.max_position.to_bits() {
            return fail("position_limits", format!("joint {i}"));
        }
        if back.servo_max_velocity[i].to_bits() != servo[i].max_velocity.to_bits() {
            return fail("servo_velocity_limits", format!("joint {i}"));
        }
    }
    if back.servo_max_lead_rad.to_bits() != cfg.servo_max_lead_rad.to_bits() {
        return fail("servo_max_lead_rad", "differs");
    }
    if back.served_period_s.to_bits() != driver_served_period_s.to_bits() {
        return fail("served_period", format!("snapshot {} s, driver {driver_served_period_s} s", back.served_period_s));
    }
    let caps = JogCaps::from_config(cfg);
    if back.caps.linear_mps.to_bits() != caps.linear_mps.to_bits()
        || back.caps.angular_rps.to_bits() != caps.angular_rps.to_bits()
        || back.caps.view_wmax_rps.to_bits() != caps.view_wmax_rps.to_bits()
        || back.caps.look_wmax_base_rps.to_bits() != caps.look_wmax_base_rps.to_bits()
    {
        return fail("caps", format!("live {caps:?}, snapshot {:?}", back.caps));
    }
    let want_lag = super::lag::ResolvedJogLag::from_config(cfg, driver_served_period_s)
        .map_err(|e| SelfTestFailure { check: "jog_lag", detail: e })?;
    // Accepted: 1e-12 absolute floor below |y| = 1 tolerates JSON decimal round-trip ULP drift.
    let f64_close = |x: f64, y: f64| {
        x.is_finite() && y.is_finite() && (x - y).abs() <= 1e-12 * y.abs().max(1.0)
    };
    let opt_close = |a: Option<f64>, b: Option<f64>| match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => x > 0.0 && f64_close(x, y),
        _ => false,
    };
    let lag_match = f64_close(back.jog_lag.feedback_age_s, want_lag.feedback_age_s)
        && f64_close(back.jog_lag.period_s, want_lag.period_s)
        && back.jog_lag.tau_s.len() == want_lag.tau_s.len()
        && back.jog_lag.dead_band_rad.len() == want_lag.dead_band_rad.len()
        && back.jog_lag.max_velocity.len() == want_lag.max_velocity.len()
        && back.jog_lag.tau_s.iter().zip(&want_lag.tau_s).all(|(a, b)| f64_close(*a, *b))
        && back.jog_lag.dead_band_rad.iter().zip(&want_lag.dead_band_rad).all(|(a, b)| f64_close(*a, *b))
        && back.jog_lag.max_velocity.iter().zip(&want_lag.max_velocity).all(|(a, b)| opt_close(*a, *b));
    if !lag_match {
        return fail("jog_lag", format!("live {want_lag:?}, snapshot {:?}", back.jog_lag));
    }
    let want_margin = super::snapshot::resolve_jog_floor_margin_m(cfg)
        .map_err(|e| SelfTestFailure { check: "floor", detail: e })?;
    if !f64_close(back.jog_floor_margin_m, want_margin) {
        return fail("floor", format!("jog_floor_margin_m live {want_margin}, snapshot {}", back.jog_floor_margin_m));
    }
    let ws_match = match (&cfg.workspace, &back.workspace) {
        (None, None) => true,
        (Some(a), Some(b)) => {
            a.floor_z_m.to_bits() == b.floor_z_m.to_bits()
                && a.check_points_end_m.len() == b.check_points_end_m.len()
                && a.check_points_end_m
                    .iter()
                    .zip(&b.check_points_end_m)
                    .all(|(p, q)| (0..3).all(|i| p[i].to_bits() == q[i].to_bits()))
                && a.link_capsules.len() == b.link_capsules.len()
                && a.link_capsules.iter().zip(&b.link_capsules).all(|(x, y)| {
                    x.id == y.id
                        && x.frame == y.frame
                        && x.radius_m.to_bits() == y.radius_m.to_bits()
                        && (0..3).all(|i| {
                            x.a_m[i].to_bits() == y.a_m[i].to_bits()
                                && x.b_m[i].to_bits() == y.b_m[i].to_bits()
                        })
                })
        }
        _ => false,
    };
    if !ws_match {
        return fail("floor", "workspace floor_z_m or check_points_end_m differ");
    }
    let want_limit_mode = super::snapshot::resolve_jog_limit_mode(cfg);
    if back.jog_limit_mode != want_limit_mode {
        return fail(
            "jog_limit_mode",
            format!("live {want_limit_mode:?}, snapshot {:?}", back.jog_limit_mode),
        );
    }
    Ok(())
}

fn values_close(a: &serde_json::Value, b: &serde_json::Value) -> bool {
    use serde_json::Value;
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => match (x.as_f64(), y.as_f64()) {
            (Some(x), Some(y)) => (x - y).abs() <= VALUE_TOL,
            _ => x == y,
        },
        (Value::Array(x), Value::Array(y)) => x.len() == y.len() && x.iter().zip(y).all(|(a, b)| values_close(a, b)),
        (Value::Object(x), Value::Object(y)) => x.len() == y.len() && x.iter().all(|(k, v)| y.get(k).is_some_and(|w| values_close(v, w))),
        _ => a == b,
    }
}
