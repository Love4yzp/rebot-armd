//! Lag-model per-joint speed cap for the WASM Cartesian jog (1.6.5 A2).
//!
//! Computes `v_lag_j = (0.9 * L - 0.01 - b_j) / (tau_j + feedback_age + T_served)` from the
//! profile's optional `jog_lag` block (or actuator-family defaults), where `L = servo_max_lead_rad`.
//! Stack-only resolution (`resolve_inline`) allows `kin_content_hash` to stay allocation-free on RT.

use serde::{Deserialize, Serialize};

use super::snapshot::JOG_MAX_DOF;
use crate::model::ArmConfig;

/// Hard-hold fraction of `servo_max_lead_rad` (`H = 0.90 * L`).
pub const LAG_HOLD_FRAC: f64 = 0.90;
/// Headroom margin subtracted from `H` when deriving the continuous lag-model speed cap (rad).
pub const LAG_MARGIN_RAD: f64 = 0.01;
/// Default browser/WS scheduling + observation age added to the served period (s).
pub const DEFAULT_FEEDBACK_SCHEDULING_AGE_S: f64 = 0.03;
/// Default Damiao POS_VEL time constants (s): J1–J3 (`0.70 s`), J4–J6 (`0.185 s`).
pub const DAMIAO_J1_J3_TAU_S: f64 = 0.70;
pub const DAMIAO_J4_J6_TAU_S: f64 = 0.185;
/// Default Feetech STS3215 time constant (s), dead band (rad), 40 ms served/feedback period (s),
/// and 40 ms command/bus transport delay (s; matches `so_phone_trace7` 40–80 ms lag fit).
pub const FEETECH_TAU_S: f64 = 0.12;
pub const FEETECH_DEAD_BAND_RAD: f64 = 0.03;
pub const FEETECH_SERVED_PERIOD_S: f64 = 0.04;
pub const FEETECH_BUS_DELAY_S: f64 = 0.04;

/// Optional profile block `jog_lag` on [`ArmConfig`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct JogLagPolicy {
    /// Per-arm-joint servo response time constant `tau` (s); `>= 0` (`0` = no lag cap on that joint
    /// when `dead_band_rad` is also `0`).
    pub tau_s: Vec<f64>,
    /// Optional per-arm-joint dead-band allowance `b` (rad, `>= 0`); omitted defaults to `0.0`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dead_band_rad: Option<Vec<f64>>,
    /// Optional feedback + scheduling age override (s, `>= 0`); omitted defaults to `period_s + 0.03`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feedback_age_s: Option<f64>,
}

impl JogLagPolicy {
    /// Validate units, finiteness, arm-axis count, ranges, and positive headroom against `L`.
    pub fn validate(&self, arm_dof: usize, servo_max_lead_rad: f32) -> Result<(), String> {
        let lead = f64::from(servo_max_lead_rad);
        if !lead.is_finite() || lead <= 0.0 {
            return Err(format!("jog_lag: servo_max_lead_rad must be positive and finite (got {lead})"));
        }
        if self.tau_s.len() != arm_dof {
            return Err(format!(
                "jog_lag.tau_s length {} must match arm_dof {arm_dof}",
                self.tau_s.len()
            ));
        }
        if let Some(db) = &self.dead_band_rad {
            if db.len() != arm_dof {
                return Err(format!(
                    "jog_lag.dead_band_rad length {} must match arm_dof {arm_dof}",
                    db.len()
                ));
            }
        }
        if let Some(age) = self.feedback_age_s {
            if !age.is_finite() || age < 0.0 {
                return Err(format!(
                    "jog_lag.feedback_age_s must be finite and >= 0 (got {age})"
                ));
            }
        }
        let budget_base = LAG_HOLD_FRAC * lead - LAG_MARGIN_RAD;
        for j in 0..arm_dof {
            let tau = self.tau_s[j];
            if !tau.is_finite() || tau < 0.0 {
                return Err(format!("jog_lag.tau_s[{j}] must be finite and >= 0 (got {tau})"));
            }
            let db = self.dead_band_rad.as_ref().map_or(0.0, |v| v[j]);
            if !db.is_finite() || db < 0.0 {
                return Err(format!(
                    "jog_lag.dead_band_rad[{j}] must be finite and >= 0 (got {db})"
                ));
            }
            if (tau > 0.0 || db > 0.0) && (budget_base - db <= 0.0) {
                return Err(format!(
                    "jog_lag joint {j}: non-positive lag headroom (0.9*{lead} - {LAG_MARGIN_RAD} - {db} <= 0)"
                ));
            }
        }
        Ok(())
    }
}

/// Resolved per-arm-joint lag-model parameters and derived velocity caps published in [`super::snapshot::KinSnapshot`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ResolvedJogLag {
    pub tau_s: Vec<f64>,
    pub dead_band_rad: Vec<f64>,
    pub feedback_age_s: f64,
    pub period_s: f64,
    /// Per-arm-joint lag-model speed cap (rad/s); `None` when uncapped (`tau_s == 0 && dead_band_rad == 0`).
    pub max_velocity: Vec<Option<f64>>,
}

/// Zero-allocation stack-resident resolved lag model for RT hashing (`kin_content_hash`).
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
#[derive(Debug, Clone, Copy)]
pub(crate) struct InlineJogLag {
    pub arm_dof: usize,
    pub tau_s: [f64; JOG_MAX_DOF],
    pub dead_band_rad: [f64; JOG_MAX_DOF],
    pub feedback_age_s: f64,
    pub period_s: f64,
    /// `f64::INFINITY` marks an uncapped joint.
    pub v_lag: [f64; JOG_MAX_DOF],
}

#[inline]
fn is_feetech(cfg: &ArmConfig) -> bool {
    #[cfg(not(target_arch = "wasm32"))]
    {
        cfg.feetech.is_some()
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = cfg;
        false
    }
}

/// Derive one joint's lag-model speed cap `v_lag` (rad/s), or `None` when both `tau` and `dead_band` are 0.
pub fn derive_joint_lag_cap(
    tau_s: f64,
    dead_band_rad: f64,
    feedback_age_s: f64,
    period_s: f64,
    servo_max_lead_rad: f64,
) -> Result<Option<f64>, String> {
    if !tau_s.is_finite()
        || tau_s < 0.0
        || !dead_band_rad.is_finite()
        || dead_band_rad < 0.0
        || !feedback_age_s.is_finite()
        || feedback_age_s < 0.0
        || !period_s.is_finite()
        || period_s <= 0.0
        || !servo_max_lead_rad.is_finite()
        || servo_max_lead_rad <= 0.0
    {
        return Err("non-finite or out-of-range jog_lag input".into());
    }
    if tau_s == 0.0 && dead_band_rad == 0.0 {
        return Ok(None);
    }
    let num = LAG_HOLD_FRAC * servo_max_lead_rad - LAG_MARGIN_RAD - dead_band_rad;
    let den = tau_s + feedback_age_s + period_s;
    if !num.is_finite() || !den.is_finite() || num <= 0.0 || den <= 0.0 {
        return Err(format!(
            "jog_lag headroom/denominator must be positive (num={num}, den={den})"
        ));
    }
    let v = num / den;
    if !v.is_finite() || v <= 0.0 {
        return Err(format!("derived jog_lag velocity is invalid ({v})"));
    }
    Ok(Some(v))
}

/// Resolve lag-model parameters into stack arrays without heap allocation (safe on RT).
pub(crate) fn resolve_inline(cfg: &ArmConfig, served_period_s: f64) -> InlineJogLag {
    let arm_dof = cfg.arm_dof().min(JOG_MAX_DOF);
    let feetech = is_feetech(cfg);
    let damiao = cfg.damiao_ranges.is_some();
    let period_s = if feetech {
        served_period_s.max(FEETECH_SERVED_PERIOD_S)
    } else {
        served_period_s
    };
    let default_feedback_age_s = if feetech {
        period_s + FEETECH_BUS_DELAY_S + DEFAULT_FEEDBACK_SCHEDULING_AGE_S
    } else {
        period_s + DEFAULT_FEEDBACK_SCHEDULING_AGE_S
    };
    let mut tau_s = [0.0; JOG_MAX_DOF];
    let mut dead_band_rad = [0.0; JOG_MAX_DOF];
    let feedback_age_s;

    if let Some(pol) = &cfg.jog_lag {
        feedback_age_s = pol.feedback_age_s.unwrap_or(default_feedback_age_s);
        for j in 0..arm_dof {
            tau_s[j] = pol.tau_s.get(j).copied().unwrap_or(0.0);
            dead_band_rad[j] = pol
                .dead_band_rad
                .as_ref()
                .and_then(|v| v.get(j).copied())
                .unwrap_or(0.0);
        }
    } else if damiao {
        feedback_age_s = default_feedback_age_s;
        for (j, slot) in tau_s.iter_mut().enumerate().take(arm_dof) {
            *slot = if j < 3 { DAMIAO_J1_J3_TAU_S } else { DAMIAO_J4_J6_TAU_S };
        }
    } else if feetech {
        feedback_age_s = default_feedback_age_s;
        for j in 0..arm_dof {
            tau_s[j] = FEETECH_TAU_S;
            dead_band_rad[j] = FEETECH_DEAD_BAND_RAD;
        }
    } else {
        feedback_age_s = default_feedback_age_s;
    }

    let lead = f64::from(cfg.servo_max_lead_rad);
    let mut v_lag = [f64::INFINITY; JOG_MAX_DOF];
    for j in 0..arm_dof {
        if let Ok(Some(v)) = derive_joint_lag_cap(tau_s[j], dead_band_rad[j], feedback_age_s, period_s, lead) {
            v_lag[j] = v;
        }
    }
    InlineJogLag {
        arm_dof,
        tau_s,
        dead_band_rad,
        feedback_age_s,
        period_s,
        v_lag,
    }
}

impl ResolvedJogLag {
    /// Build and validate the resolved lag-model block from `cfg` and `served_period_s`.
    pub fn from_config(cfg: &ArmConfig, served_period_s: f64) -> Result<Self, String> {
        if !served_period_s.is_finite() || served_period_s <= 0.0 {
            return Err(format!("served_period_s must be positive and finite (got {served_period_s})"));
        }
        let arm_dof = cfg.arm_dof();
        if let Some(pol) = &cfg.jog_lag {
            pol.validate(arm_dof, cfg.servo_max_lead_rad)?;
        }
        let inline = resolve_inline(cfg, served_period_s);
        let lead = f64::from(cfg.servo_max_lead_rad);
        let mut max_velocity = Vec::with_capacity(arm_dof);
        for j in 0..arm_dof {
            max_velocity.push(derive_joint_lag_cap(
                inline.tau_s[j],
                inline.dead_band_rad[j],
                inline.feedback_age_s,
                inline.period_s,
                lead,
            )?);
        }
        Ok(Self {
            tau_s: inline.tau_s[..arm_dof].to_vec(),
            dead_band_rad: inline.dead_band_rad[..arm_dof].to_vec(),
            feedback_age_s: inline.feedback_age_s,
            period_s: inline.period_s,
            max_velocity,
        })
    }

    /// Validate a deserialized snapshot's lag block and return per-joint caps (`INFINITY` = uncapped).
    pub fn validate_and_extract(
        &self,
        arm_dof: usize,
        servo_max_lead_rad: f64,
    ) -> Result<[f64; JOG_MAX_DOF], String> {
        if self.tau_s.len() != arm_dof
            || self.dead_band_rad.len() != arm_dof
            || self.max_velocity.len() != arm_dof
        {
            return Err(format!(
                "jog_lag arrays must have length arm_dof={arm_dof} (tau={}, db={}, max_v={})",
                self.tau_s.len(),
                self.dead_band_rad.len(),
                self.max_velocity.len()
            ));
        }
        if !self.feedback_age_s.is_finite()
            || self.feedback_age_s < 0.0
            || !self.period_s.is_finite()
            || self.period_s <= 0.0
        {
            return Err("jog_lag feedback_age_s / period_s invalid".into());
        }
        let mut out = [f64::INFINITY; JOG_MAX_DOF];
        for j in 0..arm_dof {
            let expected = derive_joint_lag_cap(
                self.tau_s[j],
                self.dead_band_rad[j],
                self.feedback_age_s,
                self.period_s,
                servo_max_lead_rad,
            )?;
            match (expected, self.max_velocity[j]) {
                (None, None) => {}
                (Some(exp), Some(got)) if got.is_finite() && (got - exp).abs() <= 1e-12 * exp.max(1.0) => {
                    out[j] = got;
                }
                (exp, got) => {
                    return Err(format!(
                        "jog_lag.max_velocity[{j}] mismatch: got {got:?}, expected {exp:?}"
                    ));
                }
            }
        }
        Ok(out)
    }
}
