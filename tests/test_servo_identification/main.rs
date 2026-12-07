//! Phase-1 + Fix-round tests for automatic per-joint servo identification:
//! - `fit_tests`: Damiao preset, noisy Damiao (delay 2–3 ticks + quantum + Gaussian noise),
//!   low-threshold synthetic, Feetech 0.02 & 0.05 rad exact refusal, capture audit,
//!   deferred/rejected releases, unverified sequences, partial preview, and sustained ramp velocity.
//! - `ws_tests`: E2E through real `RtRecorder` + hardware poll-before-push tick ordering +
//!   raw-sample gating, WS auth & preview, off-axis abort with <= 1 tick commanded freeze +
//!   inspect latch, stop/lease-loss diagnostics-only abort, and full admission refusal suite.

mod fit_tests;
mod ws_tests;

use armd::rt_core::mailbox::MAX_DOF;
use armd::rt_core::recorder::{DriverSubmitStatus, RecorderSample};
use armd::servo_identification::{SegmentKind, TrialSegment};
use armd::supervisor::mock_servo::MockServoModel;
use armd::{ArmConfig, MultiJointQuinticTrajectory};

/// Returns resting positions with the gripper opened to `open_rad` (if the profile has a gripper).
pub fn open_gripper_baseline(config: &ArmConfig) -> Vec<f32> {
    let mut pos = config.resting_positions().to_vec();
    if let (Some(g_idx), Some(policy)) = (config.gripper_index(), config.gripper_policy.as_ref()) {
        if g_idx < pos.len() {
            pos[g_idx] = policy.open_rad;
        }
    }
    pos
}

/// Deterministic PRNG (xorshift64*) + Box-Muller Gaussian sample for reproducible noisy fixtures.
pub struct DeterministicRng(u64);

impl DeterministicRng {
    pub fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn next_uniform(&mut self) -> f64 {
        let v = (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64);
        v.clamp(1e-12, 1.0 - 1e-12)
    }

    pub fn next_gaussian(&mut self) -> f64 {
        let u1 = self.next_uniform();
        let u2 = self.next_uniform();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
}

/// Deterministic 50 Hz closed-loop simulator using hardware poll-before-push ordering:
/// on tick `k`, `model.step(&prev_cmd, ...)` produces `y[k]` at `feedback_rx_s[k] < command_release_s[k]`,
/// and THEN tick `k`'s new command `u[k]` is pushed to the servo delay buffer.
#[allow(clippy::too_many_arguments)]
pub fn run_deterministic_mock_capture(
    config: &ArmConfig,
    spec: &str,
    joints: &[usize],
    step_amp: f64,
    ramp_amp: f64,
    step_repeats: u32,
    speed_scale: f64,
    settle_s: f64,
    noise_sigma_rad: f64,
    extra_quant_rad: f64,
    seed: u64,
) -> (Vec<RecorderSample>, Vec<TrialSegment>) {
    let dof = config.dof;
    let arm_dof = config.arm_dof();
    let dt = 1.0 / f64::from(config.control_frequency_hz.max(1));
    let baseline = open_gripper_baseline(config);

    let mut model = MockServoModel::parse(spec, arm_dof, &baseline)
        .expect("parse mock spec")
        .expect("mock spec active");
    let mut cmd = baseline.clone();
    let mut cmd_v = vec![0.0f32; dof];
    let mut prev_cmd = baseline.clone();
    let mut prev_cmd_v = vec![0.0f32; dof];
    let mut meas = baseline.clone();
    let mut meas_v = vec![0.0f32; dof];
    model.step(&prev_cmd, &prev_cmd_v, dt, false, &mut meas, &mut meas_v);

    let mut samples = Vec::new();
    let mut segments = Vec::new();
    let mut release_seq: u64 = 0;
    let mut fb_seq = [1u64; MAX_DOF];
    let mut fb_rx_s = [0.0f64; MAX_DOF];
    let mut rng = DeterministicRng::new(seed);

    let mut step_tick = |next_cmd: &[f32],
                         next_cmd_v: &[f32],
                         prev_cmd: &mut Vec<f32>,
                         prev_cmd_v: &mut Vec<f32>,
                         model: &mut MockServoModel,
                         meas: &mut [f32],
                         meas_v: &mut [f32],
                         samples: &mut Vec<RecorderSample>| {
        release_seq += 1;
        let t_rel = release_seq as f64 * dt;
        let t_rx = t_rel - 0.0005;
        // Hardware poll-before-push: poll response to previous tick's command BEFORE pushing new command.
        model.step(prev_cmd, prev_cmd_v, dt, true, meas, meas_v);
        let mask = model.last_refreshed_mask();
        let mut obs = [0.0f32; MAX_DOF];
        let mut act = [0.0f32; MAX_DOF];
        for j in 0..dof.min(MAX_DOF) {
            if j >= 32 || (mask & (1u32 << j)) != 0 {
                fb_seq[j] += 1;
                fb_rx_s[j] = t_rx;
                let mut y = f64::from(meas[j]);
                if noise_sigma_rad > 0.0 && j < arm_dof {
                    y += noise_sigma_rad * rng.next_gaussian();
                }
                if extra_quant_rad > 0.0 && j < arm_dof {
                    y = (y / extra_quant_rad).round() * extra_quant_rad;
                }
                obs[j] = y as f32;
            } else if let Some(last) = samples.last() {
                obs[j] = last.observation_state[j];
            } else {
                obs[j] = meas[j];
            }
            act[j] = next_cmd[j];
        }
        prev_cmd.copy_from_slice(next_cmd);
        prev_cmd_v.copy_from_slice(next_cmd_v);
        samples.push(RecorderSample {
            session_id: 1,
            release_seq,
            timestamp: t_rel,
            dof: dof as u8,
            observation_state: obs,
            action: act,
            telemetry: armd::recording::RecorderSampleTelemetry::default(),
            feedback_rx_s: fb_rx_s,
            feedback_seq: fb_seq,
            command_release_s: t_rel,
            action_id: 1,
            child_seq: 1,
            phase_hash: 0,
            driver_submit_status: DriverSubmitStatus::Driverless,
            sequence_verified: true,
            capture_raw: true,
        });
    };

    for _ in 0..10 {
        step_tick(
            &cmd,
            &cmd_v,
            &mut prev_cmd,
            &mut prev_cmd_v,
            &mut model,
            &mut meas,
            &mut meas_v,
            &mut samples,
        );
    }

    let step_limits: Vec<_> = config
        .limits
        .iter()
        .enumerate()
        .map(|(i, l)| {
            let mut lim = l.clone();
            if Some(i) != config.gripper_index() {
                if let Some(cap) = config.planned_max_velocity {
                    lim.max_velocity = lim.max_velocity.min(cap);
                }
                lim.max_velocity *= speed_scale as f32;
            }
            lim
        })
        .collect();
    let ramp_limits: Vec<_> = step_limits
        .iter()
        .enumerate()
        .map(|(i, l)| {
            let mut lim = l.clone();
            if Some(i) != config.gripper_index() {
                lim.max_velocity = (lim.max_velocity * 0.30).max(0.02);
            }
            lim
        })
        .collect();

    #[allow(clippy::too_many_arguments)]
    let run_move = |cmd: &mut Vec<f32>,
                    cmd_v: &mut Vec<f32>,
                    prev_cmd: &mut Vec<f32>,
                    prev_cmd_v: &mut Vec<f32>,
                    target: &[f32],
                    limits: &[armd::JointLimit],
                    hold_s: f64,
                    model: &mut MockServoModel,
                    meas: &mut Vec<f32>,
                    meas_v: &mut Vec<f32>,
                    samples: &mut Vec<RecorderSample>,
                    step_tick: &mut dyn FnMut(
                        &[f32],
                        &[f32],
                        &mut Vec<f32>,
                        &mut Vec<f32>,
                        &mut MockServoModel,
                        &mut [f32],
                        &mut [f32],
                        &mut Vec<RecorderSample>,
                    )| {
        let zeros = vec![0.0f32; cmd.len()];
        let dur = cmd
            .iter()
            .zip(target.iter())
            .zip(limits.iter())
            .map(|((&c, &t), l)| {
                let d = f64::from((t - c).abs());
                let v = f64::from(l.max_velocity).max(0.02);
                let a = f64::from(l.max_acceleration).max(0.1);
                let tv = 1.875 * d / v;
                let ta = (5.7735 * d / a).sqrt();
                tv.max(ta)
            })
            .fold(0.08f64, f64::max);
        let traj = MultiJointQuinticTrajectory::new(cmd, &zeros, target, &zeros, dur)
            .expect("quintic traj");
        let n_move = (traj.duration / dt).ceil().max(1.0) as usize;
        for step in 1..=n_move {
            let pt = traj.sample((step as f64 * dt).min(traj.duration));
            *cmd = pt.positions;
            *cmd_v = pt.velocities;
            step_tick(cmd, cmd_v, prev_cmd, prev_cmd_v, model, meas, meas_v, samples);
        }
        *cmd = target.to_vec();
        cmd_v.fill(0.0);
        let n_hold = (hold_s / dt).ceil().max(1.0) as usize;
        for _ in 0..n_hold {
            step_tick(cmd, cmd_v, prev_cmd, prev_cmd_v, model, meas, meas_v, samples);
        }
    };

    for &j in joints {
        let base_q = f64::from(baseline[j]);
        for rep in 0..step_repeats {
            for (kind, sign) in [(SegmentKind::StepPos, 1.0), (SegmentKind::StepNeg, -1.0)] {
                let mut tgt = baseline.clone();
                let target_q = base_q + sign * step_amp;
                tgt[j] = target_q as f32;

                let start_seq = samples.last().unwrap().release_seq;
                run_move(
                    &mut cmd,
                    &mut cmd_v,
                    &mut prev_cmd,
                    &mut prev_cmd_v,
                    &tgt,
                    &step_limits,
                    settle_s,
                    &mut model,
                    &mut meas,
                    &mut meas_v,
                    &mut samples,
                    &mut step_tick,
                );
                let end_seq = samples.last().unwrap().release_seq;
                segments.push(TrialSegment {
                    joint: j,
                    kind,
                    repeat: rep,
                    baseline_rad: base_q,
                    target_rad: target_q,
                    start_release_seq: start_seq,
                    end_release_seq: end_seq,
                });

                let ret_start = samples.last().unwrap().release_seq;
                run_move(
                    &mut cmd,
                    &mut cmd_v,
                    &mut prev_cmd,
                    &mut prev_cmd_v,
                    &baseline,
                    &step_limits,
                    settle_s,
                    &mut model,
                    &mut meas,
                    &mut meas_v,
                    &mut samples,
                    &mut step_tick,
                );
                let ret_end = samples.last().unwrap().release_seq;
                segments.push(TrialSegment {
                    joint: j,
                    kind: SegmentKind::Return,
                    repeat: rep,
                    baseline_rad: target_q,
                    target_rad: base_q,
                    start_release_seq: ret_start,
                    end_release_seq: ret_end,
                });
            }
        }

        let mut rp = baseline.clone();
        rp[j] = (base_q + ramp_amp) as f32;
        let rp_start = samples.last().unwrap().release_seq;
        run_move(
            &mut cmd,
            &mut cmd_v,
            &mut prev_cmd,
            &mut prev_cmd_v,
            &rp,
            &ramp_limits,
            0.3,
            &mut model,
            &mut meas,
            &mut meas_v,
            &mut samples,
            &mut step_tick,
        );
        let rp_end = samples.last().unwrap().release_seq;
        segments.push(TrialSegment {
            joint: j,
            kind: SegmentKind::RampPos,
            repeat: 0,
            baseline_rad: base_q,
            target_rad: base_q + ramp_amp,
            start_release_seq: rp_start,
            end_release_seq: rp_end,
        });

        let mut rn = baseline.clone();
        rn[j] = (base_q - ramp_amp) as f32;
        let rn_start = samples.last().unwrap().release_seq;
        run_move(
            &mut cmd,
            &mut cmd_v,
            &mut prev_cmd,
            &mut prev_cmd_v,
            &rn,
            &ramp_limits,
            0.3,
            &mut model,
            &mut meas,
            &mut meas_v,
            &mut samples,
            &mut step_tick,
        );
        let rn_end = samples.last().unwrap().release_seq;
        segments.push(TrialSegment {
            joint: j,
            kind: SegmentKind::RampNeg,
            repeat: 0,
            baseline_rad: base_q + ramp_amp,
            target_rad: base_q - ramp_amp,
            start_release_seq: rn_start,
            end_release_seq: rn_end,
        });

        let rret_start = samples.last().unwrap().release_seq;
        run_move(
            &mut cmd,
            &mut cmd_v,
            &mut prev_cmd,
            &mut prev_cmd_v,
            &baseline,
            &step_limits,
            settle_s,
            &mut model,
            &mut meas,
            &mut meas_v,
            &mut samples,
            &mut step_tick,
        );
        let rret_end = samples.last().unwrap().release_seq;
        segments.push(TrialSegment {
            joint: j,
            kind: SegmentKind::Return,
            repeat: step_repeats,
            baseline_rad: base_q - ramp_amp,
            target_rad: base_q,
            start_release_seq: rret_start,
            end_release_seq: rret_end,
        });
    }

    (samples, segments)
}
