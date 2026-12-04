//! Kinematic model snapshot of the WASM Cartesian jog (design `wasm-jog-spec` §2).
//!
//! The owner builds a [`KinSnapshot`] from the committed configuration (driver-intersected
//! limits, kinematic correction, active TCP offset, camera mount) and serves it as JSON; the
//! cockpit's WASM module and armd's self-test rebuild a [`JogModel`] from that JSON. `ArmConfig`
//! is not the transport: it skips `arm_model` and `active_tool` when serialized.

use std::sync::Arc;

use serde::{Deserialize, Serialize};

use super::lag::ResolvedJogLag;
use crate::chain::{ArmModel, ChainFrames, ChainGeometry, JointMap, KinematicChain, MAX_CHAIN_JOINTS};
use crate::kinematics::{self as k, Correction, Mat3, Pose};
use crate::model::{ArmConfig, KeepoutBox, WorkspacePolicy};

/// ABI version of the jog exports (`armd_jog_abi`).
pub const KIN_ABI: u32 = 3;
/// Version of the [`KinSnapshot`] JSON layout.
pub const SNAPSHOT_SCHEMA: u32 = 3;
/// Joint mapping convention stated in the snapshot.
pub const JOINT_MAP_CONVENTION: &str = "model = sign * q + offset_rad";
/// Most joints a jog model carries (= the target frame's `MAX_DOF`).
pub const JOG_MAX_DOF: usize = crate::rt_core::ids::MAX_DOF;

/// Default Cartesian caps when the profile `speed_cap` sets none (the cockpit's jog setting).
pub const DEFAULT_LINEAR_CAP_MPS: f64 = 0.30;
pub const DEFAULT_ANGULAR_CAP_RPS: f64 = 1.0;
/// Default view-frame look wrist rate for J4/J5 at 100% speed (rad/s, matches legacy `CFG.view.wmax`).
pub const DEFAULT_VIEW_LOOK_WMAX_RPS: f64 = 0.8;
/// Default base-frame look wrist rate for J4/J5 at 100% speed (rad/s, matches legacy `CFG.cart.wmax`).
pub const DEFAULT_BASE_LOOK_WMAX_RPS: f64 = 1.5;
/// Upper bound on profile `jog.view.wmax` and `jog.cart.wmax` (rad/s); keeps direct wrist steps well inside `ECHO_HOLD_RAD`.
pub const MAX_VIEW_LOOK_WMAX_RPS: f64 = 3.0;
pub const MAX_BASE_LOOK_WMAX_RPS: f64 = MAX_VIEW_LOOK_WMAX_RPS;
/// Damping threshold on the smallest singular value of the weighted task Jacobian (§1.2 item 5).
/// Placeholder until measured per profile in sim (open question 1).
pub const DEFAULT_SIGMA0: f64 = 0.02;
/// Default jog-only clearance above `workspace.floor_z_m` for non-Feetech arms (DM, m).
pub const DEFAULT_JOG_FLOOR_MARGIN_M: f64 = 0.005;
/// Default jog-only clearance above `workspace.floor_z_m` for Feetech arms (SO, m).
pub const FEETECH_JOG_FLOOR_MARGIN_M: f64 = 0.010;
/// Upper bound on profile `jog_floor_margin_m` (m).
pub const MAX_JOG_FLOOR_MARGIN_M: f64 = 0.25;

/// Joint-limit mode for the WASM jog step (1.6.5 A4; "stop" only for now).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JogLimitMode {
    /// Uniform directional scaling (`scale <= room_j / |dq_j|`) with speed taper inside 0.10 rad;
    /// step ends on the limit with `POSITION_LIMIT | joint`.
    #[default]
    Stop,
}

/// Resolve `jog.limit_mode` (defaults to [`JogLimitMode::Stop`]).
pub fn resolve_jog_limit_mode(cfg: &ArmConfig) -> JogLimitMode {
    cfg.jog.as_ref().and_then(|j| j.limit_mode).unwrap_or_default()
}

/// Allocation-free resolution of `jog_floor_margin_m` for RT hashing (`kin_content_hash`).
pub(crate) fn resolve_jog_floor_margin_inline(cfg: &ArmConfig) -> Result<f64, ()> {
    match cfg.jog.as_ref().and_then(|j| j.floor_margin_m) {
        Some(m) if m.is_finite() && (0.0..=MAX_JOG_FLOOR_MARGIN_M).contains(&m) => Ok(m),
        Some(_) => Err(()),
        None => {
            #[cfg(not(target_arch = "wasm32"))]
            if cfg.feetech.is_some() {
                return Ok(FEETECH_JOG_FLOOR_MARGIN_M);
            }
            Ok(DEFAULT_JOG_FLOOR_MARGIN_M)
        }
    }
}

/// Resolve and validate `jog_floor_margin_m` (m).
pub fn resolve_jog_floor_margin_m(cfg: &ArmConfig) -> Result<f64, String> {
    resolve_jog_floor_margin_inline(cfg).map_err(|()| {
        format!(
            "jog.floor_margin_m must be finite in [0, {MAX_JOG_FLOOR_MARGIN_M:.2}] m (got {:?})",
            cfg.jog.as_ref().and_then(|j| j.floor_margin_m)
        )
    })
}

fn default_view_wmax() -> f64 { DEFAULT_VIEW_LOOK_WMAX_RPS }
fn default_cart_wmax() -> f64 { DEFAULT_BASE_LOOK_WMAX_RPS }

/// Optional `jog.view` sub-block of an arm profile.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct JogViewConfig {
    /// Max J4/J5 angular rate for view-frame look stick and taps at 100% speed (rad/s).
    #[serde(default = "default_view_wmax")]
    pub wmax: f64,
}

impl Default for JogViewConfig {
    fn default() -> Self { Self { wmax: DEFAULT_VIEW_LOOK_WMAX_RPS } }
}

/// Optional `jog.cart` sub-block of an arm profile.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct JogCartConfig {
    /// Max J4/J5 angular rate for base-frame look stick at 100% speed (rad/s).
    #[serde(default = "default_cart_wmax")]
    pub wmax: f64,
}

impl Default for JogCartConfig {
    fn default() -> Self { Self { wmax: DEFAULT_BASE_LOOK_WMAX_RPS } }
}

/// Optional `jog` profile block on [`ArmConfig`].
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Default)]
#[serde(deny_unknown_fields)]
pub struct JogProfileConfig {
    #[serde(default)]
    pub view: JogViewConfig,
    #[serde(default)]
    pub cart: JogCartConfig,
    /// Jog-only clearance above `workspace.floor_z_m` (m, >= 0); None = 0.010 on Feetech arms, 0.005 otherwise.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub floor_margin_m: Option<f64>,
    /// Joint-limit behaviour in the WASM jog step ("stop" only for now; None defaults to "stop").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limit_mode: Option<JogLimitMode>,
}

impl JogProfileConfig {
    pub fn validate(&self) -> Result<(), String> {
        if !self.view.wmax.is_finite() || self.view.wmax <= 0.0 || self.view.wmax > MAX_VIEW_LOOK_WMAX_RPS {
            return Err(format!(
                "jog.view.wmax must be finite in (0, {MAX_VIEW_LOOK_WMAX_RPS:.1}] rad/s (got {})",
                self.view.wmax
            ));
        }
        if !self.cart.wmax.is_finite() || self.cart.wmax <= 0.0 || self.cart.wmax > MAX_BASE_LOOK_WMAX_RPS {
            return Err(format!(
                "jog.cart.wmax must be finite in (0, {MAX_BASE_LOOK_WMAX_RPS:.1}] rad/s (got {})",
                self.cart.wmax
            ));
        }
        Ok(())
    }
}

/// The arm model: the built-in B601-DM code (motor -> model offsets and kinematic correction)
/// or a URDF chain's FK geometry.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum KinModelSpec {
    Builtin { model_offsets_rad: [f64; 6], correction: Option<Correction> },
    Chain { geometry: ChainGeometry },
}

/// Cartesian and look speed caps of the jog (before `speed_scale`).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct JogCaps {
    pub linear_mps: f64,
    pub angular_rps: f64,
    /// View-frame J4/J5 look rate at 100% speed (rad/s, from profile `jog.view.wmax`).
    pub view_wmax_rps: f64,
    /// Base-frame J4/J5 look rate at 100% speed (rad/s, from profile `jog.cart.wmax`).
    pub look_wmax_base_rps: f64,
}

impl JogCaps {
    /// Effective caps of the WASM jog:
    /// Cartesian: `min(default, profile speed_cap if set) * jog_speed_scale_max`
    /// (when `jog_speed_scale_max` is omitted, Feetech arms default to 0.3 and others to 1.0).
    /// View look: `jog.view.wmax` (default 0.8 rad/s).
    /// Base look: `jog.cart.wmax` (default 1.5 rad/s).
    pub fn from_config(cfg: &ArmConfig) -> Self {
        let min_cap = |default: f64, prof: Option<f32>| match prof.map(f64::from) {
            Some(v) if v.is_finite() => default.min(v),
            Some(v) => v,
            None => default,
        };
        let cap = cfg.speed_cap.as_ref();
        let scale = cfg.jog_speed_scale_max.unwrap_or_else(|| default_jog_speed_scale_max(cfg));
        let view_wmax_rps = cfg.jog.map_or(DEFAULT_VIEW_LOOK_WMAX_RPS, |j| j.view.wmax);
        let look_wmax_base_rps = cfg.jog.map_or(DEFAULT_BASE_LOOK_WMAX_RPS, |j| j.cart.wmax);
        Self {
            linear_mps: min_cap(DEFAULT_LINEAR_CAP_MPS, cap.and_then(|c| c.linear_mps)) * scale,
            angular_rps: min_cap(DEFAULT_ANGULAR_CAP_RPS, cap.and_then(|c| c.angular_rps)) * scale,
            view_wmax_rps,
            look_wmax_base_rps,
        }
    }
}

fn default_jog_speed_scale_max(cfg: &ArmConfig) -> f64 {
    #[cfg(not(target_arch = "wasm32"))]
    if cfg.feetech.is_some() {
        return 0.3;
    }
    #[cfg(target_arch = "wasm32")]
    let _ = cfg;
    1.0
}

/// Solver tuning carried with the model.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct JogTuning {
    /// Rotation weight of the task error (m/rad), as the Cartesian actions (`kinematics::PAR.w`).
    pub rot_weight: f64,
    /// σ0 of the damping rule (§1.2 item 5).
    pub sigma0: f64,
}

/// The committed kinematic model of one arm (§2 "Contents").
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct KinSnapshot {
    pub schema: u32,
    pub kin_abi: u32,
    pub joint_map_convention: String,
    pub model: KinModelSpec,
    /// armd -> model mapping of each arm joint.
    pub model_joint_map: Vec<JointMap>,
    pub dof: usize,
    pub arm_dof: usize,
    pub gripper_index: Option<usize>,
    /// armd indices of the arm joints (model joint order).
    pub arm_joints: Vec<usize>,
    pub joint_names: Vec<String>,
    /// Active tool TCP offset in the end frame (m).
    pub tcp_offset: [f64; 3],
    pub permanent_tool_check_points_end_m: Vec<[f32; 3]>,
    pub transient_payload_check_points_end_m: Vec<[f32; 3]>,
    /// Resolved R_end_cam.
    pub r_end_cam: Mat3,
    pub workspace: Option<WorkspacePolicy>,
    pub keepout: Vec<KeepoutBox>,
    /// Effective (driver-intersected) position limits `[min, max]` per joint (rad).
    pub position_limits: Vec<[f32; 2]>,
    /// Effective servo-streaming speed cap per joint (rad/s).
    pub servo_max_velocity: Vec<f32>,
    pub servo_max_lead_rad: f32,
    /// Period at which the driver serves targets (s).
    pub served_period_s: f64,
    /// Joint zero offsets in effect (calibration.json `joint_zero`, rad per joint): every
    /// measured and commanded position is relative to them, so a zero change is a model change.
    pub joint_zero_offsets: Vec<f32>,
    pub caps: JogCaps,
    pub tuning: JogTuning,
    /// Resolved per-arm-joint servo lag model and derived speed caps (1.6.5 A2).
    pub jog_lag: ResolvedJogLag,
    /// Jog-only clearance above `workspace.floor_z_m` (m, >= 0; 1.6.5 A3).
    pub jog_floor_margin_m: f64,
    /// Joint-limit behaviour in the WASM jog step (1.6.5 A4; "stop" only for now).
    #[serde(default)]
    pub jog_limit_mode: JogLimitMode,
}

/// Period at which the profile expects servo targets to be served: the Feetech release grid
/// (40 ms, `accepted_step::SERVED_INTERVAL`) for a Feetech bus at 50 Hz, else the control
/// period. The self-test compares it with the period the live reference path reports
/// (`KinModelHub::live_served_period`, selected before mailbox intake).
pub fn served_period_s(cfg: &ArmConfig) -> f64 {
    #[cfg(not(target_arch = "wasm32"))]
    if cfg.feetech.is_some() && cfg.control_frequency_hz == 50 {
        return 0.040;
    }
    1.0 / f64::from(cfg.control_frequency_hz.max(1))
}

impl KinSnapshot {
    /// Snapshot of the committed `cfg` with the effective keep-out boxes.
    pub fn from_config(cfg: &ArmConfig, keepout: Vec<KeepoutBox>, served_period_s: f64, joint_zero_offsets: Vec<f32>) -> Result<Self, String> {
        let model = match &cfg.arm_model {
            ArmModel::RebotDevArm(off, corr) => KinModelSpec::Builtin {
                model_offsets_rad: *off,
                correction: corr.as_deref().map(|p| p.joints),
            },
            ArmModel::Chain(c) => KinModelSpec::Chain { geometry: c.geometry() },
        };
        if !joint_zero_offsets.iter().all(|v| v.is_finite()) || !served_period_s.is_finite() {
            return Err("joint zero offsets and the served period must be finite".into());
        }
        if let Some(scale) = cfg.jog_speed_scale_max {
            if !scale.is_finite() || scale <= 0.0 || scale > 1.0 {
                return Err("jog_speed_scale_max must be finite in (0, 1]".into());
            }
        }
        if let Some(j) = &cfg.jog {
            j.validate()?;
        }
        let caps = JogCaps::from_config(cfg);
        if !(caps.linear_mps > 0.0 && caps.angular_rps > 0.0 && caps.view_wmax_rps > 0.0 && caps.look_wmax_base_rps > 0.0)
            || !caps.linear_mps.is_finite()
            || !caps.angular_rps.is_finite()
            || !caps.view_wmax_rps.is_finite()
            || !caps.look_wmax_base_rps.is_finite()
        {
            return Err("jog caps must be positive and finite".into());
        }
        let servo = cfg.servo_limits();
        let jog_lag = ResolvedJogLag::from_config(cfg, served_period_s)?;
        let jog_floor_margin_m = resolve_jog_floor_margin_m(cfg)?;
        let jog_limit_mode = resolve_jog_limit_mode(cfg);
        Ok(Self {
            schema: SNAPSHOT_SCHEMA,
            kin_abi: KIN_ABI,
            joint_map_convention: JOINT_MAP_CONVENTION.into(),
            model,
            model_joint_map: cfg.arm_model.joint_map(),
            dof: cfg.dof,
            arm_dof: cfg.arm_dof(),
            gripper_index: cfg.gripper_index(),
            arm_joints: cfg.arm_joint_indices(),
            joint_names: cfg.joint_names.clone(),
            tcp_offset: cfg.tcp_offset,
            permanent_tool_check_points_end_m: cfg.permanent_tool_check_points_end_m.clone(),
            transient_payload_check_points_end_m: cfg.transient_payload_check_points_end_m.clone(),
            r_end_cam: cfg.arm_model.r_end_cam(&cfg.camera_mount, f64::from(cfg.camera_mount.tilt_deg)),
            workspace: cfg.workspace.clone(),
            keepout,
            position_limits: cfg.limits.iter().map(|l| [l.min_position, l.max_position]).collect(),
            servo_max_velocity: servo.iter().map(|l| l.max_velocity).collect(),
            servo_max_lead_rad: cfg.servo_max_lead_rad,
            served_period_s,
            joint_zero_offsets,
            caps,
            tuning: JogTuning { rot_weight: k::PAR.w, sigma0: DEFAULT_SIGMA0 },
            jog_lag,
            jog_floor_margin_m,
            jog_limit_mode,
        })
    }
}

/// Pre-resolved non-base link capsule for alloc-free floor checks in `JogState::step`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct FloorCapsule {
    pub frame: crate::chain::FrameRef,
    pub a_m: [f64; 3],
    pub b_m: [f64; 3],
    pub radius_m: f64,
}

/// The jog's view of one arm, rebuilt from a [`KinSnapshot`]. Every method is alloc-free.
#[derive(Debug, Clone)]
pub struct JogModel {
    pub(crate) model: ArmModel,
    pub(crate) dof: usize,
    pub(crate) arm_dof: usize,
    pub(crate) tcp_offset: [f64; 3],
    pub(crate) r_end_cam: Mat3,
    pub(crate) lo: [f64; JOG_MAX_DOF],
    pub(crate) hi: [f64; JOG_MAX_DOF],
    pub(crate) vmax: [f64; JOG_MAX_DOF],
    /// Per-arm-joint lag-model speed cap (rad/s); `f64::INFINITY` when uncapped.
    pub(crate) v_lag: [f64; JOG_MAX_DOF],
    /// Per-arm-joint resolved servo dead band (rad); `0.0` when absent.
    pub(crate) dead_band: [f64; JOG_MAX_DOF],
    pub(crate) lead: f64,
    pub(crate) period: f64,
    pub(crate) caps: JogCaps,
    pub(crate) tuning: JogTuning,
    /// Effective jog floor plane (`workspace.floor_z_m + jog_floor_margin_m`), `None` without a workspace.
    pub(crate) jog_floor_z_m: Option<f64>,
    /// Underlying workspace hard floor (`workspace.floor_z_m`), `None` without a workspace.
    pub(crate) hard_floor_z_m: Option<f64>,
    /// End-frame check points checked against `jog_floor_z_m` (always starts with `[0, 0, 0]`).
    pub(crate) floor_check_points: Vec<[f64; 3]>,
    /// Pre-resolved non-base link capsules checked against `jog_floor_z_m` (matches armd's floor rule).
    pub(crate) floor_capsules: Vec<FloorCapsule>,
    /// Joint-limit behaviour mode ("stop").
    pub(crate) limit_mode: JogLimitMode,
}

fn finite(v: f64, what: &str) -> Result<f64, String> {
    if v.is_finite() { Ok(v) } else { Err(format!("{what} is not finite")) }
}

impl JogModel {
    /// Rebuild the model; Err names the first inconsistent field.
    pub fn from_snapshot(s: &KinSnapshot) -> Result<Self, String> {
        if s.schema != SNAPSHOT_SCHEMA || s.kin_abi != KIN_ABI {
            return Err(format!("snapshot schema {} / kin_abi {} unsupported (want {SNAPSHOT_SCHEMA} / {KIN_ABI})", s.schema, s.kin_abi));
        }
        if s.joint_map_convention != JOINT_MAP_CONVENTION {
            return Err(format!("joint_map_convention '{}' unsupported", s.joint_map_convention));
        }
        let model = match &s.model {
            KinModelSpec::Builtin { model_offsets_rad, correction } => {
                if !model_offsets_rad.iter().all(|v| v.is_finite()) {
                    return Err("model_offsets_rad is not finite".into());
                }
                ArmModel::rebot_dev_arm(*model_offsets_rad).with_correction(correction.as_ref())?
            }
            KinModelSpec::Chain { geometry } => ArmModel::Chain(Arc::new(KinematicChain::from_geometry(geometry)?)),
        };
        let arm_dof = model.arm_dof();
        if !(arm_dof == 5 || arm_dof == 6) || s.arm_dof != arm_dof {
            return Err(format!("arm_dof {} (model {arm_dof}): the jog supports 5 or 6 arm joints", s.arm_dof));
        }
        if s.dof < arm_dof || s.dof > JOG_MAX_DOF || s.dof > MAX_CHAIN_JOINTS {
            return Err(format!("dof {} outside {arm_dof}..={JOG_MAX_DOF}", s.dof));
        }
        if s.arm_joints != (0..arm_dof).collect::<Vec<_>>() {
            return Err(format!("arm_joints {:?}: the jog needs the arm joints first, in model order", s.arm_joints));
        }
        if s.model_joint_map != model.joint_map() {
            return Err("model_joint_map does not match the model".into());
        }
        if s.joint_names.len() != s.dof || s.position_limits.len() != s.dof || s.servo_max_velocity.len() != s.dof
            || !(s.joint_zero_offsets.is_empty() || s.joint_zero_offsets.len() == s.dof)
            || !s.joint_zero_offsets.iter().all(|v| v.is_finite())
        {
            return Err("joint_names / position_limits / servo_max_velocity / joint_zero_offsets need one finite entry per joint".into());
        }
        if s.gripper_index.is_some_and(|g| g < arm_dof || g >= s.dof) {
            return Err("gripper_index must follow the arm joints".into());
        }
        let (mut lo, mut hi, mut vmax) = ([0.0; JOG_MAX_DOF], [0.0; JOG_MAX_DOF], [0.0; JOG_MAX_DOF]);
        for i in 0..s.dof {
            let [a, b] = s.position_limits[i];
            lo[i] = finite(f64::from(a), "position limit")?;
            hi[i] = finite(f64::from(b), "position limit")?;
            vmax[i] = finite(f64::from(s.servo_max_velocity[i]), "servo_max_velocity")?;
            if lo[i] >= hi[i] || vmax[i] <= 0.0 {
                return Err(format!("joint {i}: empty position range or non-positive speed cap"));
            }
        }
        let lead = finite(f64::from(s.servo_max_lead_rad), "servo_max_lead_rad")?;
        let period = finite(s.served_period_s, "served_period_s")?;
        if lead <= 0.0 || period <= 0.0 {
            return Err("servo_max_lead_rad and served_period_s must be positive".into());
        }
        if !s.tcp_offset.iter().chain(s.r_end_cam.iter().flatten()).all(|v| v.is_finite()) {
            return Err("tcp_offset / r_end_cam is not finite".into());
        }
        let c = s.caps;
        let t = s.tuning;
        if !(c.linear_mps > 0.0 && c.angular_rps > 0.0 && c.view_wmax_rps > 0.0 && c.look_wmax_base_rps > 0.0 && t.rot_weight > 0.0 && t.sigma0 > 0.0)
            || ![c.linear_mps, c.angular_rps, c.view_wmax_rps, c.look_wmax_base_rps, t.rot_weight, t.sigma0].iter().all(|v| v.is_finite())
        {
            return Err("caps and tuning must be positive and finite".into());
        }
        if c.view_wmax_rps > MAX_VIEW_LOOK_WMAX_RPS {
            return Err(format!(
                "caps.view_wmax_rps must be <= {MAX_VIEW_LOOK_WMAX_RPS:.1} rad/s (got {})",
                c.view_wmax_rps
            ));
        }
        if c.look_wmax_base_rps > MAX_BASE_LOOK_WMAX_RPS {
            return Err(format!(
                "caps.look_wmax_base_rps must be <= {MAX_BASE_LOOK_WMAX_RPS:.1} rad/s (got {})",
                c.look_wmax_base_rps
            ));
        }
        let v_lag = s.jog_lag.validate_and_extract(arm_dof, lead)?;
        let mut dead_band = [0.0; JOG_MAX_DOF];
        dead_band[..arm_dof].copy_from_slice(&s.jog_lag.dead_band_rad[..arm_dof]);
        if !s.jog_floor_margin_m.is_finite() || !(0.0..=MAX_JOG_FLOOR_MARGIN_M).contains(&s.jog_floor_margin_m) {
            return Err(format!(
                "jog_floor_margin_m must be finite in [0, {MAX_JOG_FLOOR_MARGIN_M:.2}] m (got {})",
                s.jog_floor_margin_m
            ));
        }
        let (jog_floor_z_m, hard_floor_z_m, floor_check_points, floor_capsules) = match &s.workspace {
            Some(ws) => {
                let floor_z = finite(f64::from(ws.floor_z_m), "workspace.floor_z_m")?;
                let mut pts: Vec<[f64; 3]> = Vec::with_capacity(1 + ws.check_points_end_m.len());
                pts.push([0.0, 0.0, 0.0]);
                let mut push_unique = |raw: [f64; 3], what: &str| -> Result<(), String> {
                    if !raw.iter().all(|v| v.is_finite()) {
                        return Err(format!("{what} is not finite"));
                    }
                    let dup = pts.iter().any(|p| {
                        (p[0] - raw[0]).abs() <= 1e-9
                            && (p[1] - raw[1]).abs() <= 1e-9
                            && (p[2] - raw[2]).abs() <= 1e-9
                    });
                    if !dup {
                        if pts.len() >= super::floor::MAX_FLOOR_CHECK_POINTS {
                            return Err(format!(
                                "floor check points exceed limit {}",
                                super::floor::MAX_FLOOR_CHECK_POINTS
                            ));
                        }
                        pts.push(raw);
                    }
                    Ok(())
                };
                for p in &ws.check_points_end_m {
                    push_unique(p.map(f64::from), "workspace.check_points_end_m")?;
                }
                if s.tcp_offset != [0.0; 3] {
                    push_unique(s.tcp_offset, "tcp_offset")?;
                }
                for p in &s.permanent_tool_check_points_end_m {
                    push_unique(p.map(f64::from), "permanent_tool_check_points_end_m")?;
                }
                for p in &s.transient_payload_check_points_end_m {
                    push_unique(p.map(f64::from), "transient_payload_check_points_end_m")?;
                }
                let mut caps_out = Vec::with_capacity(ws.link_capsules.len());
                for cap in &ws.link_capsules {
                    let a_m = cap.a_m.map(f64::from);
                    let b_m = cap.b_m.map(f64::from);
                    let radius_m = finite(f64::from(cap.radius_m), "workspace.link_capsules.radius_m")?;
                    if !a_m.iter().chain(&b_m).all(|v| v.is_finite()) || radius_m < 0.0 {
                        return Err("workspace.link_capsules must have finite endpoints and non-negative radius".into());
                    }
                    if let Some(frame) = model.resolve_frame(&cap.frame) {
                        if !matches!(frame, crate::chain::FrameRef::BaseRel(_, _)) {
                            if caps_out.len() >= crate::model::MAX_LINK_CAPSULES {
                                return Err(format!("workspace.link_capsules exceeds limit {}", crate::model::MAX_LINK_CAPSULES));
                            }
                            caps_out.push(FloorCapsule { frame, a_m, b_m, radius_m });
                        }
                    }
                }
                (Some(floor_z + s.jog_floor_margin_m), Some(floor_z), pts, caps_out)
            }
            None => (None, None, Vec::new(), Vec::new()),
        };
        Ok(Self { model, dof: s.dof, arm_dof, tcp_offset: s.tcp_offset, r_end_cam: s.r_end_cam, lo, hi, vmax, v_lag, dead_band, lead, period, caps: c, tuning: t, jog_floor_z_m, hard_floor_z_m, floor_check_points, floor_capsules, limit_mode: s.jog_limit_mode })
    }

    /// Parse JSON and rebuild.
    pub fn from_json(text: &str) -> Result<(KinSnapshot, Self), String> {
        let s: KinSnapshot = serde_json::from_str(text).map_err(|e| format!("snapshot: {e}"))?;
        let m = Self::from_snapshot(&s)?;
        Ok((s, m))
    }

    pub fn arm_model(&self) -> &ArmModel { &self.model }
    pub fn dof(&self) -> usize { self.dof }
    pub fn arm_dof(&self) -> usize { self.arm_dof }
    pub fn served_period_s(&self) -> f64 { self.period }
    pub fn lag_max_velocity(&self) -> &[f64; JOG_MAX_DOF] { &self.v_lag }
    pub fn dead_band_rad(&self) -> &[f64; JOG_MAX_DOF] { &self.dead_band }
    pub(crate) fn has_dead_band(&self) -> bool { self.dead_band[..self.arm_dof].iter().any(|&b| b > 0.0) }
    pub fn r_end_cam(&self) -> &Mat3 { &self.r_end_cam }
    pub fn jog_floor_z_m(&self) -> Option<f64> { self.jog_floor_z_m }
    pub fn jog_limit_mode(&self) -> JogLimitMode { self.limit_mode }
    pub fn floor_check_points(&self) -> &[[f64; 3]] { &self.floor_check_points }
    /// Lowest world-Z across end origin and `check_points_end_m` at `q` (m).
    pub fn min_floor_z(&self, q: &[f64]) -> f64 {
        let f = self.frames(q);
        super::floor::min_pose_z(self, &f)
    }

    /// Lowest world-Z across all non-base `workspace.link_capsules` at `q` (m), or `None` if none.
    pub fn min_capsule_z(&self, q: &[f64]) -> Option<f64> {
        let f = self.frames(q);
        super::floor::min_capsule_pose_z(self, &f)
    }

    /// World frames of the end link for armd angles `q` (at least `arm_dof` entries).
    pub fn frames(&self, q: &[f64]) -> ChainFrames {
        match &self.model {
            ArmModel::RebotDevArm(off, c) => {
                let mq: [f64; 6] = std::array::from_fn(|i| q[i] + off[i]);
                let f = k::frames_prepared(&mq, c.as_deref());
                let mut axes = [[0.0; 3]; MAX_CHAIN_JOINTS];
                let mut origins = [[0.0; 3]; MAX_CHAIN_JOINTS];
                let mut seg_r = [k::IDENTITY; MAX_CHAIN_JOINTS];
                axes[..6].copy_from_slice(&f.axes);
                origins[..6].copy_from_slice(&f.origins);
                seg_r[..6].copy_from_slice(&f.seg_r);
                ChainFrames { n: 6, end: f.end, axes, origins, seg_r }
            }
            ArmModel::Chain(c) => c.frames(q),
        }
    }

    /// TCP pose of an end pose.
    pub fn tcp_of(&self, end: &Pose) -> Pose {
        Pose::new(end.r, k::add(&end.p, &k::mat_vec(&end.r, &self.tcp_offset)))
    }

    /// TCP pose for armd angles `q`.
    pub fn tcp_pose(&self, q: &[f64]) -> Pose { self.tcp_of(&self.frames(q).end) }

    /// Camera rotation in the base frame for armd angles `q`.
    pub fn cam_rotation(&self, q: &[f64]) -> Mat3 { k::cam_rotation(&self.frames(q).end, &self.r_end_cam) }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;

    #[test]
    fn jog_caps_default_scale_by_follower_hardware() {
        let mut so_omitted = ArmConfig::from_profile_file(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/profiles/so_arm101.json"
        ))
        .unwrap();
        so_omitted.jog_speed_scale_max = None;
        let caps = JogCaps::from_config(&so_omitted);
        assert!((caps.linear_mps - 0.09).abs() < 1e-12, "got {}", caps.linear_mps);
        assert!((caps.angular_rps - 0.3).abs() < 1e-12, "got {}", caps.angular_rps);

        let b601_dm = ArmConfig::from_profile_file(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/kits/recamera-b601dm/profile/rebot-b601dm.json"
        ))
        .unwrap();
        let caps = JogCaps::from_config(&b601_dm);
        assert!((caps.linear_mps - 0.3).abs() < 1e-12, "got {}", caps.linear_mps);
        assert!((caps.angular_rps - 1.0).abs() < 1e-12, "got {}", caps.angular_rps);

        let mut so_explicit = so_omitted;
        so_explicit.jog_speed_scale_max = Some(1.0);
        let caps = JogCaps::from_config(&so_explicit);
        assert!((caps.linear_mps - 0.3).abs() < 1e-12, "got {}", caps.linear_mps);
        assert!((caps.angular_rps - 1.0).abs() < 1e-12, "got {}", caps.angular_rps);
    }
}
