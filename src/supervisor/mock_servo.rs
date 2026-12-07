//! Simulated actuator dynamics for the mock follower (`ARMD_MOCK_SERVO_MODEL`).
//!
//! Off by default (`None`). Only consulted when `SupervisorInner::driver.is_none()`; installing
//! a real driver clears it so non-mock followers are unaffected. All runtime state lives in
//! fixed-size inline arrays so stepping performs zero heap allocations on the control tick.

use serde::Deserialize;

use crate::model::MAX_MOTION_DOF;

/// Environment variable selecting a mock servo preset or JSON parameter override.
pub const MOCK_SERVO_ENV: &str = "ARMD_MOCK_SERVO_MODEL";

/// Maximum pure command delay supported in ticks (32 ticks = 640 ms at 50 Hz).
pub const MAX_DELAY_TICKS: usize = 32;

/// Feetech STS3215 12-bit magnetic encoder resolution (2π / 4096 rad).
pub const STS3215_QUANT_RAD: f64 = std::f64::consts::TAU / 4096.0;

/// Tolerance for f32->f64 widening at the exact `stick_rad` break-away boundary
/// (e.g., `0.05_f32 as f64 == 0.05000000074505806` must not spuriously break away from `0.05`).
const STICK_F32_BOUNDARY_EPS: f64 = 1e-6;

/// Per-joint simulated servo dynamics parameters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MockServoJointParams {
    /// First-order lag time constant (s); `<= 0.0` tracks immediately.
    pub tau_s: f64,
    /// Pure actuation/transport command delay in control ticks (`0..=MAX_DELAY_TICKS`).
    pub delay_ticks: usize,
    /// Coulomb / PID dead band (rad): while moving, re-sticks when `|error| <= dead_band_rad`.
    pub dead_band_rad: f64,
    /// Break-away stiction threshold (rad): while stuck, no motion until `|error| > stick_rad`.
    pub stick_rad: f64,
    /// Feedback refresh period in control ticks (`>= 1`; `1` = 20 ms, `2` = 40 ms at 50 Hz).
    pub feedback_hold_ticks: u32,
    /// Encoder quantization quantum (rad); `<= 0.0` disables quantization.
    pub quant_rad: f64,
}

impl Default for MockServoJointParams {
    fn default() -> Self {
        Self {
            tau_s: 0.0,
            delay_ticks: 0,
            dead_band_rad: 0.0,
            stick_rad: 0.0,
            feedback_hold_ticks: 1,
            quant_rad: 0.0,
        }
    }
}

impl MockServoJointParams {
    fn validate(&self, joint: usize) -> Result<(), String> {
        if !self.tau_s.is_finite() || self.tau_s < 0.0 {
            return Err(format!("joint {joint}: tau_s must be finite and >= 0 (got {})", self.tau_s));
        }
        if self.delay_ticks > MAX_DELAY_TICKS {
            return Err(format!(
                "joint {joint}: delay_ticks {} exceeds max {MAX_DELAY_TICKS}",
                self.delay_ticks
            ));
        }
        if !self.dead_band_rad.is_finite() || self.dead_band_rad < 0.0 {
            return Err(format!(
                "joint {joint}: dead_band_rad must be finite and >= 0 (got {})",
                self.dead_band_rad
            ));
        }
        if !self.stick_rad.is_finite() || self.stick_rad < 0.0 {
            return Err(format!(
                "joint {joint}: stick_rad must be finite and >= 0 (got {})",
                self.stick_rad
            ));
        }
        if self.stick_rad < self.dead_band_rad {
            return Err(format!(
                "joint {joint}: stick_rad ({}) must be >= dead_band_rad ({})",
                self.stick_rad, self.dead_band_rad
            ));
        }
        if self.feedback_hold_ticks == 0 {
            return Err(format!("joint {joint}: feedback_hold_ticks must be >= 1"));
        }
        if !self.quant_rad.is_finite() || self.quant_rad < 0.0 {
            return Err(format!(
                "joint {joint}: quant_rad must be finite and >= 0 (got {})",
                self.quant_rad
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
struct JointState {
    q_true: f64,
    v_true: f64,
    q_reported: f64,
    v_reported: f64,
    stuck: bool,
    cmd_ring: [f64; MAX_DELAY_TICKS + 1],
    ring_head: usize,
    hold_counter: u32,
}

impl Default for JointState {
    fn default() -> Self {
        Self {
            q_true: 0.0,
            v_true: 0.0,
            q_reported: 0.0,
            v_reported: 0.0,
            stuck: true,
            cmd_ring: [0.0; MAX_DELAY_TICKS + 1],
            ring_head: 0,
            hold_counter: 0,
        }
    }
}

/// Fixed-size inline mock servo plant stepped once per control tick when `driver.is_none()`.
#[derive(Debug, Clone)]
pub struct MockServoModel {
    arm_dof: usize,
    params: [MockServoJointParams; MAX_MOTION_DOF],
    state: [JointState; MAX_MOTION_DOF],
    last_refreshed_mask: u32,
    next_step_dt_s: Option<f64>,
}

#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum ScalarOrVec<T> {
    Scalar(T),
    Vec(Vec<T>),
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct MockServoJson {
    preset: Option<String>,
    tau_s: Option<ScalarOrVec<f64>>,
    delay_ticks: Option<ScalarOrVec<usize>>,
    dead_band_rad: Option<ScalarOrVec<f64>>,
    stick_rad: Option<ScalarOrVec<f64>>,
    feedback_hold_ticks: Option<ScalarOrVec<u32>>,
    quant_rad: Option<ScalarOrVec<f64>>,
}

fn apply_field<T: Copy>(
    field: &str,
    val: Option<ScalarOrVec<T>>,
    arm_dof: usize,
    params: &mut [MockServoJointParams; MAX_MOTION_DOF],
    mut set: impl FnMut(&mut MockServoJointParams, T),
) -> Result<(), String> {
    let Some(v) = val else { return Ok(()) };
    match v {
        ScalarOrVec::Scalar(s) => {
            for p in &mut params[..arm_dof] {
                set(p, s);
            }
            Ok(())
        }
        ScalarOrVec::Vec(vs) => {
            if vs.is_empty() || vs.len() > arm_dof {
                return Err(format!(
                    "{field}: array length {} must be in 1..={arm_dof}",
                    vs.len()
                ));
            }
            for (j, x) in vs.into_iter().enumerate() {
                set(&mut params[j], x);
            }
            Ok(())
        }
    }
}

fn preset_params(name: &str, arm_dof: usize) -> Result<[MockServoJointParams; MAX_MOTION_DOF], String> {
    let mut params = [MockServoJointParams::default(); MAX_MOTION_DOF];
    match name {
        "damiao_posvel" | "damiao_b601" => {
            // B601-DM POS_VEL first-order lag: J1-J3 tau ~ 0.70 s, J4-J6 tau ~ 0.185 s, 20 ms feedback.
            for (j, p) in params.iter_mut().enumerate().take(arm_dof) {
                p.tau_s = if j < 3 { 0.70 } else { 0.185 };
                p.delay_ticks = 0;
                p.dead_band_rad = 0.0;
                p.stick_rad = 0.0;
                p.feedback_hold_ticks = 1;
                p.quant_rad = 0.0;
            }
            Ok(params)
        }
        "feetech_sts3215" => {
            // SO-ARM101 Feetech STS3215: 0.03 rad dead band, 0.05 rad break-away stick-slip,
            // ~0.1 s delay (4 ticks = 80 ms transport + 20 ms avg of 40 ms feedback hold),
            // 0.12 s moving lag, 40 ms (2 ticks at 50 Hz) feedback refresh, 12-bit quantization.
            for p in params.iter_mut().take(arm_dof) {
                p.tau_s = 0.12;
                p.delay_ticks = 4;
                p.dead_band_rad = 0.03;
                p.stick_rad = 0.05;
                p.feedback_hold_ticks = 2;
                p.quant_rad = STS3215_QUANT_RAD;
            }
            Ok(params)
        }
        other => Err(format!(
            "unknown mock servo preset '{other}' (expected 'damiao_posvel', 'feetech_sts3215', or JSON)"
        )),
    }
}

#[inline]
fn quantize(q: f64, quantum: f64) -> f64 {
    if quantum > 0.0 {
        (q / quantum).round() * quantum
    } else {
        q
    }
}

impl MockServoModel {
    /// Parse `ARMD_MOCK_SERVO_MODEL` from the process environment (boxed so callers like
    /// `SupervisorInner::new_inner` keep the inline delay rings off their own stack frame).
    #[inline(never)]
    pub fn from_env(arm_dof: usize, initial_positions: &[f32]) -> Result<Option<Box<Self>>, String> {
        match std::env::var(MOCK_SERVO_ENV) {
            Ok(raw) => Self::parse(&raw, arm_dof, initial_positions).map(|m| m.map(Box::new)),
            Err(std::env::VarError::NotPresent) => Ok(None),
            Err(std::env::VarError::NotUnicode(_)) => {
                Err(format!("{MOCK_SERVO_ENV} must be valid UTF-8"))
            }
        }
    }

    /// Parse a preset name (`damiao_posvel`, `feetech_sts3215`, `off`/`none`/empty) or JSON object.
    pub fn parse(spec: &str, arm_dof: usize, initial_positions: &[f32]) -> Result<Option<Self>, String> {
        let trimmed = spec.trim();
        if trimmed.is_empty()
            || trimmed.eq_ignore_ascii_case("off")
            || trimmed.eq_ignore_ascii_case("none")
        {
            return Ok(None);
        }
        let n = arm_dof.min(MAX_MOTION_DOF);
        let params = if trimmed.starts_with('{') {
            let parsed: MockServoJson = serde_json::from_str(trimmed)
                .map_err(|e| format!("invalid {MOCK_SERVO_ENV} JSON: {e}"))?;
            let mut p = match parsed.preset.as_deref() {
                Some(name) => preset_params(name.trim(), n)?,
                None => [MockServoJointParams::default(); MAX_MOTION_DOF],
            };
            let had_stick = parsed.stick_rad.is_some();
            apply_field("tau_s", parsed.tau_s, n, &mut p, |x, v| x.tau_s = v)?;
            apply_field("delay_ticks", parsed.delay_ticks, n, &mut p, |x, v| x.delay_ticks = v)?;
            apply_field("dead_band_rad", parsed.dead_band_rad, n, &mut p, |x, v| x.dead_band_rad = v)?;
            apply_field("stick_rad", parsed.stick_rad, n, &mut p, |x, v| x.stick_rad = v)?;
            apply_field("feedback_hold_ticks", parsed.feedback_hold_ticks, n, &mut p, |x, v| {
                x.feedback_hold_ticks = v;
            })?;
            apply_field("quant_rad", parsed.quant_rad, n, &mut p, |x, v| x.quant_rad = v)?;
            // If dead_band_rad was raised without explicitly setting stick_rad, keep stick_rad >= dead_band_rad.
            if !had_stick {
                for j in &mut p[..n] {
                    if j.stick_rad < j.dead_band_rad {
                        j.stick_rad = j.dead_band_rad;
                    }
                }
            }
            p
        } else {
            preset_params(trimmed, n)?
        };
        for (j, p) in params.iter().enumerate().take(n) {
            p.validate(j)?;
        }
        Ok(Some(Self::from_params(n, params, initial_positions)))
    }

    /// Construct directly from validated per-joint parameters.
    pub fn from_params(
        arm_dof: usize,
        params: [MockServoJointParams; MAX_MOTION_DOF],
        initial_positions: &[f32],
    ) -> Self {
        let n = arm_dof.min(MAX_MOTION_DOF);
        let mut model = Self {
            arm_dof: n,
            params,
            state: [JointState::default(); MAX_MOTION_DOF],
            last_refreshed_mask: u32::MAX,
            next_step_dt_s: None,
        };
        model.reset(initial_positions);
        model
    }

    /// Per-joint parameters slice for the active arm joints (`0..arm_dof`).
    pub fn params(&self) -> &[MockServoJointParams] {
        &self.params[..self.arm_dof]
    }

    /// Bitmask of joints whose reported feedback refreshed on the most recent [`Self::step`].
    #[inline]
    pub fn last_refreshed_mask(&self) -> u32 {
        self.last_refreshed_mask
    }

    /// Record the step `dt` for the next Step-2 poll-before-push mock plant advance.
    #[inline]
    pub fn set_next_step_dt(&mut self, dt: f64) {
        if dt.is_finite() && dt > 0.0 {
            self.next_step_dt_s = Some(dt);
        }
    }

    /// Step `dt` for the current Step-2 mock plant advance (falls back to `default_dt`).
    #[inline]
    pub fn next_step_dt(&self, default_dt: f64) -> f64 {
        self.next_step_dt_s.unwrap_or(default_dt)
    }

    /// Reset internal plant and delay buffers to `positions` with zero velocity (0 alloc).
    pub fn reset(&mut self, positions: &[f32]) {
        self.last_refreshed_mask = u32::MAX;
        for j in 0..self.arm_dof {
            let q0 = positions.get(j).copied().filter(|x| x.is_finite()).unwrap_or(0.0) as f64;
            let st = &mut self.state[j];
            st.q_true = q0;
            st.v_true = 0.0;
            st.q_reported = quantize(q0, self.params[j].quant_rad);
            st.v_reported = 0.0;
            st.stuck = true;
            st.cmd_ring.fill(q0);
            st.ring_head = 0;
            st.hold_counter = 0;
        }
    }

    /// Advance the simulated servos by one control tick `dt` and write arm joints (`0..arm_dof`)
    /// into `measured_positions` / `measured_velocities`. Non-arm joints (e.g. gripper) are
    /// mirrored from `commanded_*` so mock gripper stall/object simulation stays intact.
    ///
    /// Performs zero heap allocations.
    pub fn step(
        &mut self,
        commanded_positions: &[f32],
        commanded_velocities: &[f32],
        dt: f64,
        is_torqued: bool,
        measured_positions: &mut [f32],
        measured_velocities: &mut [f32],
    ) {
        let dof = measured_positions.len().min(commanded_positions.len());
        let arm_n = self.arm_dof.min(dof);
        let dt_ok = dt.is_finite() && dt > 0.0;
        let mut refreshed_mask: u32 = 0;

        for j in 0..arm_n {
            let p = self.params[j];
            let st = &mut self.state[j];
            let ring_len = MAX_DELAY_TICKS + 1;

            if !is_torqued || !dt_ok {
                // Disarmed: hold current physical angle, flush delay buffer so re-enable has no stale command.
                st.v_true = 0.0;
                st.v_reported = 0.0;
                st.stuck = true;
                st.cmd_ring.fill(st.q_true);
                st.ring_head = 0;
                st.hold_counter = 0;
                measured_positions[j] = st.q_reported as f32;
                if j < measured_velocities.len() {
                    measured_velocities[j] = 0.0;
                }
                if j < 32 {
                    refreshed_mask |= 1u32 << j;
                }
                continue;
            }

            let u_now = commanded_positions[j] as f64;
            st.ring_head = (st.ring_head + 1) % ring_len;
            st.cmd_ring[st.ring_head] = u_now;
            let del_idx = (st.ring_head + ring_len - p.delay_ticks) % ring_len;
            let u_del = st.cmd_ring[del_idx];

            let err = u_del - st.q_true;
            let has_friction = p.stick_rad > 0.0 || p.dead_band_rad > 0.0;
            let q_next = if !has_friction {
                if p.tau_s > 0.0 {
                    let alpha = 1.0 - (-dt / p.tau_s).exp();
                    st.q_true + alpha * err
                } else {
                    u_del
                }
            } else {
                if st.stuck {
                    let break_thresh = if p.stick_rad > 0.0 {
                        p.stick_rad + STICK_F32_BOUNDARY_EPS
                    } else {
                        0.0
                    };
                    if err.abs() > break_thresh {
                        st.stuck = false;
                    }
                } else if err.abs() <= p.dead_band_rad {
                    st.stuck = true;
                }

                if st.stuck {
                    st.q_true
                } else if p.tau_s > 0.0 {
                    let alpha = 1.0 - (-dt / p.tau_s).exp();
                    let next = st.q_true + alpha * err;
                    if (u_del - next).abs() <= p.dead_band_rad {
                        st.stuck = true;
                    }
                    next
                } else {
                    st.stuck = true;
                    u_del - err.signum() * p.dead_band_rad
                }
            };

            st.v_true = (q_next - st.q_true) / dt;
            st.q_true = q_next;

            st.hold_counter = st.hold_counter.wrapping_add(1);
            if p.feedback_hold_ticks <= 1 || st.hold_counter >= p.feedback_hold_ticks {
                let sample_dt = dt * f64::from(st.hold_counter.max(1));
                let q_q = quantize(st.q_true, p.quant_rad);
                st.v_reported = if p.quant_rad > 0.0 || p.feedback_hold_ticks > 1 {
                    (q_q - st.q_reported) / sample_dt
                } else {
                    st.v_true
                };
                st.q_reported = q_q;
                st.hold_counter = 0;
                if j < 32 {
                    refreshed_mask |= 1u32 << j;
                }
            }

            measured_positions[j] = st.q_reported as f32;
            if j < measured_velocities.len() {
                measured_velocities[j] = st.v_reported as f32;
            }
        }

        // Non-arm joints (e.g. gripper) keep mirroring commanded positions/velocities.
        for j in arm_n..dof {
            measured_positions[j] = commanded_positions[j];
            if j < measured_velocities.len() && j < commanded_velocities.len() {
                measured_velocities[j] = commanded_velocities[j];
            }
            if j < 32 {
                refreshed_mask |= 1u32 << j;
            }
        }
        self.last_refreshed_mask = refreshed_mask;
    }
}

impl super::SupervisorInner {
    /// Install, replace, or clear the mock follower servo model (no-op if a hardware driver is attached).
    pub fn set_mock_servo_spec(&mut self, spec: Option<&str>) -> Result<(), String> {
        if self.driver.is_some() {
            self.mock_servo = None;
            return Ok(());
        }
        self.mock_servo = match spec {
            None => None,
            Some(s) => MockServoModel::parse(s, self.config.arm_dof(), &self.measured_positions)?
                .map(Box::new),
        };
        Ok(())
    }
}
