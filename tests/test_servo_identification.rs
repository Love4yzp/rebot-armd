//! Phase-1 mock acceptance tests for automatic per-joint servo identification:
//! - `damiao_posvel` preset recovery (all 6 joints: tau within 20%, delay within 1 tick, thresholds within 2 counts)
//! - low-threshold synthetic fixture recovery (tau, delay=4 ticks, dead_band, stick, feedback_hold=2, quant)
//! - `feetech_sts3215` preset refusal at the real envelope (`INSUFFICIENT_EXCITATION`)
//! - dropped samples & coalesced feedback (`FEEDBACK_CAPTURE_INCOMPLETE`)
//! - WS end-to-end executor flow: operator auth, start-pose check, Damiao preview, Feetech refusal, stop, and lease loss.

use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::rt_core::mailbox::MAX_DOF;
use armd::rt_core::recorder::{DriverSubmitStatus, RecorderSample};
use armd::servo_identification::{
    audit_capture, build_report_and_preview, fit_joint, JointFitInput, JointIdStatus,
    ProposalIdentity, SegmentKind, TrialSegment, CODE_FEEDBACK_CAPTURE_INCOMPLETE,
    CODE_INSUFFICIENT_EXCITATION, CODE_NON_REPEATABLE, PATH as IDENTIFY_SERVO_PATH,
};
use armd::supervisor::mock_servo::{MockServoModel, STS3215_QUANT_RAD};
use armd::{ArmConfig, ArmSupervisor, MultiJointQuinticTrajectory, OperatorAuth};
use serde_json::{json, Value};

/// Deterministic 50 Hz closed-loop simulator feeding quintic step/ramp commands into `MockServoModel`
/// and recording per-tick `RecorderSample`s with exact mock refresh events.
fn run_deterministic_mock_capture(
    config: &ArmConfig,
    spec: &str,
    joints: &[usize],
    step_amp: f64,
    ramp_amp: f64,
    step_repeats: u32,
    speed_scale: f64,
    settle_s: f64,
) -> (Vec<RecorderSample>, Vec<TrialSegment>) {
    let dof = config.dof;
    let arm_dof = config.arm_dof();
    let dt = 1.0 / f64::from(config.control_frequency_hz.max(1));
    let baseline = config.resting_positions().to_vec();

    let mut model = MockServoModel::parse(spec, arm_dof, &baseline)
        .expect("parse mock spec")
        .expect("mock spec active");
    let mut cmd = baseline.clone();
    let mut cmd_v = vec![0.0f32; dof];
    let mut meas = baseline.clone();
    let mut meas_v = vec![0.0f32; dof];
    // Initialize reported positions to quantized baseline.
    model.step(&cmd, &cmd_v, dt, false, &mut meas, &mut meas_v);

    let mut samples = Vec::new();
    let mut segments = Vec::new();
    let mut release_seq: u64 = 0;
    let mut fb_seq = [1u64; MAX_DOF];
    let mut fb_rx_s = [0.0f64; MAX_DOF];

    let mut step_tick = |cmd: &[f32],
                         cmd_v: &[f32],
                         model: &mut MockServoModel,
                         meas: &mut [f32],
                         meas_v: &mut [f32],
                         samples: &mut Vec<RecorderSample>| {
        release_seq += 1;
        let t = release_seq as f64 * dt;
        model.step(cmd, cmd_v, dt, true, meas, meas_v);
        let mask = model.last_refreshed_mask();
        for j in 0..dof.min(MAX_DOF) {
            if j >= 32 || (mask & (1u32 << j)) != 0 {
                fb_seq[j] += 1;
                fb_rx_s[j] = t;
            }
        }
        let mut obs = [0.0f32; MAX_DOF];
        let mut act = [0.0f32; MAX_DOF];
        obs[..dof].copy_from_slice(&meas[..dof]);
        act[..dof].copy_from_slice(&cmd[..dof]);
        samples.push(RecorderSample {
            session_id: 1,
            release_seq,
            timestamp: t,
            dof: dof as u8,
            observation_state: obs,
            action: act,
            feedback_rx_s: fb_rx_s,
            feedback_seq: fb_seq,
            command_release_s: t,
            action_id: 1,
            child_seq: 1,
            phase_hash: 0,
            driver_submit_status: DriverSubmitStatus::Driverless,
        });
    };

    // Warmup stationary ticks so delay buffer history starts clean.
    for _ in 0..10 {
        step_tick(&cmd, &cmd_v, &mut model, &mut meas, &mut meas_v, &mut samples);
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

    let run_move = |cmd: &mut Vec<f32>,
                    cmd_v: &mut Vec<f32>,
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
            step_tick(cmd, cmd_v, model, meas, meas_v, samples);
        }
        *cmd = target.to_vec();
        cmd_v.fill(0.0);
        let n_hold = (hold_s / dt).ceil().max(1.0) as usize;
        for _ in 0..n_hold {
            step_tick(cmd, cmd_v, model, meas, meas_v, samples);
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

        // Bidirectional ramp +A -> -A -> baseline.
        let mut rp = baseline.clone();
        rp[j] = (base_q + ramp_amp) as f32;
        let rp_start = samples.last().unwrap().release_seq;
        run_move(
            &mut cmd,
            &mut cmd_v,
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

#[test]
fn fit_damiao_posvel_preset_recovers_all_6_joints_and_reparse_export() {
    let config = ArmConfig::rebot_dm();
    let joints: Vec<usize> = (0..6).collect();
    let dt = 1.0 / f64::from(config.control_frequency_hz);
    let (samples, segments) = run_deterministic_mock_capture(
        &config,
        "damiao_posvel",
        &joints,
        0.02,
        0.02,
        2,
        0.1,
        1.8,
    );

    let audit = audit_capture(&samples, 0, &joints, dt);
    assert!(audit.capture_complete, "audit failed: {audit:?}");

    let fe_budget = f64::from(config.servo_max_lead_rad);
    let mut results = Vec::new();
    for &j in &joints {
        let r = fit_joint(&JointFitInput {
            joint_index: j,
            joint_name: &config.joint_names[j],
            tick_period_s: dt,
            following_error_budget_rad: fe_budget,
            is_damiao: true,
            capture_complete: audit.capture_complete,
            axis_stats: audit.axis(j),
            samples: &samples,
            segments: &segments,
        });
        let true_tau = if j < 3 { 0.70 } else { 0.185 };
        let fitted_tau = r.tau_s.expect("tau fitted");
        let tau_rel_err = (fitted_tau - true_tau).abs() / true_tau;
        eprintln!(
            "DAMIAO J{}: true_tau={true_tau:.4} fit_tau={fitted_tau:.4} (err={:.2}%) delay={} db={:.5} stick={:.5} hold={} rms={:.6}",
            j + 1,
            tau_rel_err * 100.0,
            r.delay_ticks.unwrap(),
            r.dead_band_rad.unwrap(),
            r.break_away_rad.unwrap(),
            r.feedback_hold_ticks.unwrap(),
            r.held_out_rms_rad.unwrap(),
        );
        assert_eq!(r.status, JointIdStatus::Identified, "joint {} failed: {:?}", j + 1, r);
        assert!(r.quality_codes.is_empty(), "unexpected quality codes: {:?}", r.quality_codes);
        assert!(tau_rel_err <= 0.20, "J{} tau err {:.2}% > 20%", j + 1, tau_rel_err * 100.0);
        assert!(r.delay_ticks.unwrap() <= 1, "J{} delay_ticks={}", j + 1, r.delay_ticks.unwrap());
        assert!(r.dead_band_rad.unwrap() <= 2.0 * STS3215_QUANT_RAD);
        assert!(r.break_away_rad.unwrap() <= 2.0 * STS3215_QUANT_RAD);
        assert_eq!(r.feedback_hold_ticks, Some(1));
        assert_eq!(r.hardware_max_vel_status, "unresolved");
        results.push(r);
    }

    let report = build_report_and_preview(
        &config,
        &ProposalIdentity {
            boot_id: 42,
            profile_id: config.profile_id.clone(),
            follower: "mock".into(),
            calibration_revision: 1,
            profile_revision: 2,
        },
        dt,
        &audit,
        results,
        true,
        None,
    );
    let proposal = report.proposal.expect("proposal must be generated");
    assert!(!proposal.partial_axes);
    assert_eq!(proposal.jog_lag.tau_s.len(), 6);
    assert_eq!(proposal.derived_caps.max_velocity.len(), 6);
    let export_json = serde_json::to_string(&proposal.mock_servo_model).unwrap();
    let reparsed = MockServoModel::parse(&export_json, 6, &[0.0; 6])
        .expect("reparse mock export")
        .expect("non-empty export");
    assert_eq!(reparsed.params().len(), 6);
}

#[test]
fn fit_low_threshold_synthetic_fixture_recovers_tau_delay_thresholds_and_hold() {
    let config = ArmConfig::rebot_dm();
    let joints = vec![0usize, 1usize];
    let dt = 1.0 / f64::from(config.control_frequency_hz);
    let true_tau = 0.12;
    let true_delay = 4usize;
    let true_db = 0.008;
    let true_stick = 0.016;
    let true_hold = 2u32;
    let spec = format!(
        r#"{{"tau_s":{true_tau},"delay_ticks":{true_delay},"dead_band_rad":{true_db},"stick_rad":{true_stick},"feedback_hold_ticks":{true_hold},"quant_rad":{STS3215_QUANT_RAD}}}"#
    );

    let (samples, segments) = run_deterministic_mock_capture(
        &config,
        &spec,
        &joints,
        0.05,
        0.05,
        2,
        0.3,
        1.0,
    );

    let audit = audit_capture(&samples, 0, &joints, dt);
    assert!(audit.capture_complete, "audit failed: {audit:?}");

    let fe_budget = f64::from(config.servo_max_lead_rad);
    let mut results = Vec::new();
    for &j in &joints {
        let r = fit_joint(&JointFitInput {
            joint_index: j,
            joint_name: &config.joint_names[j],
            tick_period_s: dt,
            following_error_budget_rad: fe_budget,
            is_damiao: false,
            capture_complete: audit.capture_complete,
            axis_stats: audit.axis(j),
            samples: &samples,
            segments: &segments,
        });
        let fit_tau = r.tau_s.expect("tau");
        let fit_delay = r.delay_ticks.expect("delay");
        let fit_db = r.dead_band_rad.expect("dead_band");
        let fit_stick = r.break_away_rad.expect("stick");
        let fit_hold = r.feedback_hold_ticks.expect("hold");
        let fit_quant = r.encoder_quantum_rad.expect("quant");
        let tau_rel_err = (fit_tau - true_tau).abs() / true_tau;
        eprintln!(
            "SYNTH J{}: tau={fit_tau:.4} (true {true_tau}, err={:.2}%) delay={fit_delay} (true {true_delay}) db={fit_db:.5} (true {true_db}) stick={fit_stick:.5} (true {true_stick}) hold={fit_hold} (true {true_hold}) quant={fit_quant:.6} rms={:.6}",
            j + 1,
            tau_rel_err * 100.0,
            r.held_out_rms_rad.unwrap(),
        );
        assert_eq!(r.status, JointIdStatus::Identified, "synth joint {} failed: {:?}", j + 1, r);
        assert!(r.quality_codes.is_empty(), "quality codes: {:?}", r.quality_codes);
        assert!(tau_rel_err <= 0.20, "tau err {:.2}% > 20%", tau_rel_err * 100.0);
        assert!(
            fit_delay.abs_diff(true_delay) <= 1,
            "delay {fit_delay} not within 1 tick of {true_delay}"
        );
        assert!(
            (fit_db - true_db).abs() <= 2.0 * STS3215_QUANT_RAD,
            "dead_band {fit_db} not within 2 counts of {true_db}"
        );
        assert!(
            (fit_stick - true_stick).abs() <= 2.0 * STS3215_QUANT_RAD,
            "stick {fit_stick} not within 2 counts of {true_stick}"
        );
        assert!(
            fit_hold.abs_diff(true_hold) <= 1,
            "hold {fit_hold} not within 1 tick of {true_hold}"
        );
        results.push(r);
    }

    let report = build_report_and_preview(
        &config,
        &ProposalIdentity {
            boot_id: 7,
            profile_id: Some("synthetic_low_thresh".into()),
            follower: "mock".into(),
            calibration_revision: 3,
            profile_revision: 4,
        },
        dt,
        &audit,
        results,
        true,
        None,
    );
    let proposal = report.proposal.expect("proposal generated");
    assert!(proposal.partial_axes);
    let export_json = serde_json::to_string(&proposal.mock_servo_model).unwrap();
    let reparsed = MockServoModel::parse(&export_json, 6, &[0.0; 6])
        .expect("reparse synthetic export")
        .expect("non-empty export");
    assert_eq!(reparsed.params().len(), 6);
}

#[test]
fn feetech_sts3215_preset_refused_at_real_envelope_with_insufficient_excitation() {
    let config = ArmConfig::rebot_dm();
    let joints = vec![0usize];
    let dt = 1.0 / f64::from(config.control_frequency_hz);

    for amp in [0.02, 0.05] {
        let (samples, segments) = run_deterministic_mock_capture(
            &config,
            "feetech_sts3215",
            &joints,
            amp,
            amp,
            2,
            0.3,
            0.6,
        );
        let audit = audit_capture(&samples, 0, &joints, dt);
        assert!(audit.capture_complete);
        let r = fit_joint(&JointFitInput {
            joint_index: 0,
            joint_name: &config.joint_names[0],
            tick_period_s: dt,
            following_error_budget_rad: f64::from(config.servo_max_lead_rad),
            is_damiao: false,
            capture_complete: audit.capture_complete,
            axis_stats: audit.axis(0),
            samples: &samples,
            segments: &segments,
        });
        eprintln!(
            "FEETECH amp={amp:.2}: status={:?} max_motion={:.6} codes={:?}",
            r.status, r.max_observed_motion_rad, r.quality_codes
        );
        assert_eq!(r.status, JointIdStatus::Refused);
        if amp <= 0.025 {
            assert_eq!(r.max_observed_motion_rad, 0.0);
            assert!(
                r.quality_codes.iter().any(|c| c == CODE_INSUFFICIENT_EXCITATION),
                "expected INSUFFICIENT_EXCITATION at amp={amp}, got {:?}",
                r.quality_codes
            );
        } else {
            // At 0.05 rad f32 rounds slightly above 0.050000000745 rad on +step, producing
            // either INSUFFICIENT_EXCITATION or NON_REPEATABLE — still strictly refused.
            assert!(
                r.quality_codes
                    .iter()
                    .any(|c| c == CODE_INSUFFICIENT_EXCITATION || c == CODE_NON_REPEATABLE),
                "expected refusal quality code at amp={amp}, got {:?}",
                r.quality_codes
            );
        }
        let report = build_report_and_preview(
            &config,
            &ProposalIdentity {
                boot_id: 1,
                profile_id: Some("so_arm101".into()),
                follower: "mock".into(),
                calibration_revision: 1,
                profile_revision: 1,
            },
            dt,
            &audit,
            vec![r],
            true,
            None,
        );
        assert!(report.proposal.is_none(), "refused run must not emit proposal");
    }
}

#[test]
fn capture_audit_detects_dropped_samples_coalesced_feedback_and_non_repeatable_trials() {
    let config = ArmConfig::rebot_dm();
    let joints = vec![0usize];
    let dt = 1.0 / f64::from(config.control_frequency_hz);
    let (mut samples, segments) =
        run_deterministic_mock_capture(&config, "damiao_posvel", &joints, 0.02, 0.02, 2, 0.1, 1.5);

    // 1. Dropped samples -> FEEDBACK_CAPTURE_INCOMPLETE and no proposal.
    let audit_drop = audit_capture(&samples, 3, &joints, dt);
    assert!(!audit_drop.capture_complete);
    let r_drop = fit_joint(&JointFitInput {
        joint_index: 0,
        joint_name: "J1",
        tick_period_s: dt,
        following_error_budget_rad: 0.25,
        is_damiao: true,
        capture_complete: audit_drop.capture_complete,
        axis_stats: audit_drop.axis(0),
        samples: &samples,
        segments: &segments,
    });
    assert_eq!(r_drop.status, JointIdStatus::Refused);
    assert!(r_drop
        .quality_codes
        .iter()
        .any(|c| c == CODE_FEEDBACK_CAPTURE_INCOMPLETE));
    let rep_drop = build_report_and_preview(
        &config,
        &ProposalIdentity {
            boot_id: 1,
            profile_id: None,
            follower: "mock".into(),
            calibration_revision: 1,
            profile_revision: 1,
        },
        dt,
        &audit_drop,
        vec![r_drop],
        true,
        None,
    );
    assert!(rep_drop.proposal.is_none());

    // 2. Coalesced feedback (feedback_seq jumps by 2) -> FEEDBACK_CAPTURE_INCOMPLETE.
    let mut coalesced = samples.clone();
    let mid = coalesced.len() / 2;
    for s in &mut coalesced[mid..] {
        s.feedback_seq[0] += 1;
    }
    let audit_coal = audit_capture(&coalesced, 0, &joints, dt);
    assert!(!audit_coal.capture_complete);
    assert_eq!(audit_coal.coalesced_axes, vec![0]);

    // 3. Non-repeatable trials: replace repeat-1 response with a 3x faster plant -> NON_REPEATABLE.
    let (fast_samples, fast_segs) = run_deterministic_mock_capture(
        &config,
        r#"{"tau_s":0.15}"#,
        &joints,
        0.02,
        0.02,
        2,
        0.1,
        1.5,
    );
    // Splice repeat-1 step observations from fast plant into slow plant samples.
    for (seg, fseg) in segments.iter().zip(fast_segs.iter()) {
        if matches!(seg.kind, SegmentKind::StepPos | SegmentKind::StepNeg) && seg.repeat == 1 {
            let s0 = samples.partition_point(|s| s.release_seq < seg.start_release_seq);
            let s1 = samples.partition_point(|s| s.release_seq <= seg.end_release_seq);
            let f0 = fast_samples.partition_point(|s| s.release_seq < fseg.start_release_seq);
            let f1 = fast_samples.partition_point(|s| s.release_seq <= fseg.end_release_seq);
            let n = (s1 - s0).min(f1 - f0);
            for k in 0..n {
                samples[s0 + k].observation_state[0] = fast_samples[f0 + k].observation_state[0];
            }
        }
    }
    let audit_nr = audit_capture(&samples, 0, &joints, dt);
    let r_nr = fit_joint(&JointFitInput {
        joint_index: 0,
        joint_name: "J1",
        tick_period_s: dt,
        following_error_budget_rad: 0.25,
        is_damiao: true,
        capture_complete: audit_nr.capture_complete,
        axis_stats: audit_nr.axis(0),
        samples: &samples,
        segments: &segments,
    });
    assert_eq!(r_nr.status, JointIdStatus::Refused);
    assert!(
        r_nr.quality_codes.iter().any(|c| c == CODE_NON_REPEATABLE),
        "expected NON_REPEATABLE, got {:?}",
        r_nr.quality_codes
    );
}

async fn next_ws_json(
    rx: &mut (impl futures_util::Stream<
        Item = Result<tokio_tungstenite::tungstenite::Message, tokio_tungstenite::tungstenite::Error>,
    > + Unpin),
) -> Value {
    use futures_util::StreamExt;
    use tokio_tungstenite::tungstenite::Message;
    loop {
        if let Some(Ok(Message::Text(raw))) = rx.next().await {
            return serde_json::from_str(&raw).unwrap();
        }
    }
}

async fn start_mock_executor_ws(
    spec: &str,
    auth: OperatorAuth,
) -> (
    Arc<ArmSupervisor>,
    armd::rt_core::executor::RtExecutorHandle,
    std::net::SocketAddr,
    tokio::task::JoinHandle<()>,
) {
    let config = ArmConfig::rebot_dm();
    let sup = Arc::new(ArmSupervisor::new(config));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_timeout = Duration::from_secs(60);
        inner.set_mock_servo_spec(Some(spec)).unwrap();
        inner.tick(0.02);
    }
    let exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(20),
        ))
        .await
        .expect("start mock executor");

    let router = armd::api::create_router(sup.clone(), auth);
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    assert!(addr.port() >= 19000, "ephemeral test port must be >= 19000 (got {})", addr.port());
    let server = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    // Wait for first live published observation.
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        if sup.hub().latest().is_some() {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    (sup, exec, addr, server)
}

async fn arm_torque_ws<S>(ws: &mut S, sup: &ArmSupervisor, request_id: u64, generation: u64)
where
    S: futures_util::Sink<
            tokio_tungstenite::tungstenite::Message,
            Error = tokio_tungstenite::tungstenite::Error,
        > + futures_util::Stream<
            Item = Result<
                tokio_tungstenite::tungstenite::Message,
                tokio_tungstenite::tungstenite::Error,
            >,
        > + Unpin,
{
    use futures_util::SinkExt;
    use tokio_tungstenite::tungstenite::Message;
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": request_id,
            "path": "/api/v1/torque", "body": {"enable": true},
            "epoch_id": ep, "generation": generation
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(ws).await;
            if f["request_id"] == request_id {
                assert_eq!(f["type"], "command_ack", "arm torque failed: {f}");
                break;
            }
        }
    })
    .await
    .unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        if sup.get_observation().await.is_torqued {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_identify_servo_auth_damiao_preview_and_feetech_refusal() {
    use futures_util::{SinkExt, StreamExt};
    use tokio_tungstenite::{connect_async, tungstenite::Message};

    // 1. Operator authorization check + Damiao WS end-to-end preview.
    let auth = OperatorAuth::enforced("123456", 1800);
    let (token, _) = auth.unlock("123456").unwrap();
    let (sup, exec, addr, server) = start_mock_executor_ws("damiao_posvel", auth).await;

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        json!({ "type": "acquire_lease", "seq": 1, "client_id": "servo-id-test" })
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let generation = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    // Without operator token -> 403 OPERATOR_REQUIRED.
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 1,
            "path": IDENTIFY_SERVO_PATH, "body": {"joints": [3], "step_repeats": 1, "settle_s": 0.3},
            "epoch_id": ep, "generation": generation
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let rej = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["request_id"] == 1 {
                break f;
            }
        }
    })
    .await
    .unwrap();
    assert_eq!(rej["type"], "command_reject", "{rej}");
    assert_eq!(rej["code"], "OPERATOR_REQUIRED", "{rej}");

    // Authenticate with operator token via WS `auth` frame on the same connection.
    ws.send(Message::Text(
        json!({ "type": "auth", "token": token }).to_string().into(),
    ))
    .await
    .unwrap();
    tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["type"] == "auth_ack" {
                assert_eq!(f["role"], "operator", "{f}");
                break;
            }
        }
    })
    .await
    .unwrap();
    arm_torque_ws(&mut ws, &sup, 2, generation).await;

    // Speed scale > 0.3 rejected.
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 3,
            "path": IDENTIFY_SERVO_PATH, "body": {"joints": [3], "speed_scale": 0.5},
            "epoch_id": ep, "generation": generation
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let rej_speed = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["request_id"] == 3 {
                break f;
            }
        }
    })
    .await
    .unwrap();
    assert_eq!(rej_speed["type"], "command_reject", "{rej_speed}");
    assert_eq!(rej_speed["code"], "INVALID_COMMAND", "{rej_speed}");

    // Valid Damiao J4 run (tau = 0.185 s) over WS -> finishes done with validated proposal!
    let (mut writer, mut reader) = ws.split();
    let (tx, mut rx) = tokio::sync::mpsc::unbounded_channel();
    let drain = tokio::spawn(async move {
        while let Some(Ok(Message::Text(raw))) = reader.next().await {
            let f: Value = serde_json::from_str(&raw).unwrap();
            if f["request_id"].is_u64() || f["type"] == "action_terminal" {
                let _ = tx.send(f);
            }
        }
    });
    let ep = sup.get_observation().await.epoch_id;
    writer
        .send(Message::Text(
            json!({
                "type": "command", "request_id": 4,
                "path": IDENTIFY_SERVO_PATH,
                "body": {"joints": [3], "step_repeats": 2, "settle_s": 0.4},
                "epoch_id": ep, "generation": generation
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
    let action_id = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = rx.recv().await.unwrap();
            if f["request_id"] == 4 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    // Poll observation until action completes (with lease renewal).
    let finished = tokio::time::timeout(Duration::from_secs(30), async {
        let mut seq = 10u64;
        loop {
            seq += 1;
            let _ = writer
                .send(Message::Text(
                    json!({ "type": "heartbeat", "seq": seq, "generation": generation })
                        .to_string()
                        .into(),
                ))
                .await;
            let obs = sup.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == action_id && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
    })
    .await
    .unwrap();

    assert_eq!(finished.state.as_str(), "done", "Damiao WS run failed: {finished:?}");
    let meas = finished.measurement.expect("measurement report attached");
    assert_eq!(meas["complete"], true);
    assert_eq!(meas["capture_complete"], true);
    assert!(meas["proposal"].is_object(), "proposal missing: {meas}");
    let fitted_tau = meas["joints"][0]["tau_s"].as_f64().unwrap();
    let rel_err = (fitted_tau - 0.185).abs() / 0.185;
    assert!(rel_err <= 0.20, "WS Damiao J4 tau={fitted_tau} err={:.2}%", rel_err * 100.0);
    let prop_id = meas["proposal"]["binding"]["proposal_id"].as_str().unwrap();
    assert!(sup.servo_id_proposals().get_valid(prop_id).is_some());

    drain.abort();
    server.abort();
    exec.stop_and_join();

    // 2. Feetech preset over WS at 0.05 rad -> refused with INSUFFICIENT_EXCITATION.
    let (sup_f, exec_f, addr_f, server_f) =
        start_mock_executor_ws("feetech_sts3215", OperatorAuth::disabled()).await;
    let (mut ws_f, _) = connect_async(format!("ws://{addr_f}/api/v1/ws")).await.unwrap();
    ws_f.send(Message::Text(
        json!({ "type": "acquire_lease", "seq": 1, "client_id": "feetech-test" })
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen_f = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws_f).await;
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    arm_torque_ws(&mut ws_f, &sup_f, 1, gen_f).await;
    let ep_f = sup_f.get_observation().await.epoch_id;
    ws_f.send(Message::Text(
        json!({
            "type": "command", "request_id": 2,
            "path": IDENTIFY_SERVO_PATH,
            "body": {"joints": [0], "step_amplitude_rad": 0.02, "step_repeats": 1, "settle_s": 0.2},
            "epoch_id": ep_f, "generation": gen_f
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let action_id_f = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws_f).await;
            if f["request_id"] == 2 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    let finished_f = tokio::time::timeout(Duration::from_secs(30), async {
        let mut seq = 10u64;
        loop {
            seq += 1;
            let _ = ws_f
                .send(Message::Text(
                    json!({ "type": "heartbeat", "seq": seq, "generation": gen_f })
                        .to_string()
                        .into(),
                ))
                .await;
            let obs = sup_f.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == action_id_f && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
    })
    .await
    .unwrap();
    assert_eq!(finished_f.state.as_str(), "failed", "{finished_f:?}");
    assert_eq!(
        finished_f.code.as_ref().map(|c| c.as_str()),
        Some(CODE_INSUFFICIENT_EXCITATION),
        "{finished_f:?}"
    );
    let meas_f = finished_f.measurement.expect("diagnostics attached on refusal");
    assert!(meas_f["proposal"].is_null());

    server_f.abort();
    exec_f.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_identify_servo_stop_and_lease_loss_abort_diagnostics_only() {
    use futures_util::SinkExt;
    use tokio_tungstenite::{connect_async, tungstenite::Message};

    // 1. Explicit stop mid-run aborts cleanly with diagnostics only (no proposal).
    let (sup, exec, addr, server) =
        start_mock_executor_ws("damiao_posvel", OperatorAuth::disabled()).await;
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        json!({ "type": "acquire_lease", "seq": 1, "client_id": "stop-test" })
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    arm_torque_ws(&mut ws, &sup, 1, gen).await;
    let ep = sup.get_observation().await.epoch_id;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 2,
            "path": IDENTIFY_SERVO_PATH,
            "body": {"joints": [0, 1], "step_repeats": 2, "settle_s": 1.0},
            "epoch_id": ep, "generation": gen
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let aid = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws).await;
            if f["request_id"] == 2 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    tokio::time::sleep(Duration::from_millis(250)).await;
    ws.send(Message::Text(
        json!({
            "type": "command", "request_id": 3,
            "path": "/api/v1/motion/stop", "body": {},
            "epoch_id": ep, "generation": gen
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    let stopped = tokio::time::timeout(Duration::from_secs(10), async {
        loop {
            let obs = sup.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == aid && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    })
    .await
    .unwrap();
    assert_ne!(stopped.state.as_str(), "done", "stopped run must not report done: {stopped:?}");
    assert!(sup.servo_id_proposals().latest_valid().is_none());

    server.abort();
    exec.stop_and_join();

    // 2. Lease loss (disconnect / release) mid-run aborts cleanly without proposal.
    let (sup2, exec2, addr2, server2) =
        start_mock_executor_ws("damiao_posvel", OperatorAuth::disabled()).await;
    let (mut ws2, _) = connect_async(format!("ws://{addr2}/api/v1/ws")).await.unwrap();
    ws2.send(Message::Text(
        json!({ "type": "acquire_lease", "seq": 1, "client_id": "lease-loss-test" })
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen2 = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws2).await;
            if f["type"] == "lease_granted" {
                break f["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();
    arm_torque_ws(&mut ws2, &sup2, 1, gen2).await;
    let ep2 = sup2.get_observation().await.epoch_id;
    ws2.send(Message::Text(
        json!({
            "type": "command", "request_id": 2,
            "path": IDENTIFY_SERVO_PATH,
            "body": {"joints": [0, 1], "step_repeats": 2, "settle_s": 1.0},
            "epoch_id": ep2, "generation": gen2
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let aid2 = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let f = next_ws_json(&mut ws2).await;
            if f["request_id"] == 2 {
                assert_eq!(f["type"], "command_ack", "{f}");
                break f["action_id"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    tokio::time::sleep(Duration::from_millis(250)).await;
    // Release lease & drop WS connection.
    let _ = ws2
        .send(Message::Text(
            json!({ "type": "release_lease", "seq": 2, "generation": gen2 })
                .to_string()
                .into(),
        ))
        .await;
    drop(ws2);

    let aborted = tokio::time::timeout(Duration::from_secs(10), async {
        loop {
            let obs = sup2.get_observation().await;
            if let Some(a) = obs.action.filter(|a| a.id == aid2 && a.state != "running") {
                break a;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    })
    .await
    .unwrap();
    assert_ne!(aborted.state.as_str(), "done", "lease-lost run must not report done: {aborted:?}");
    assert!(sup2.servo_id_proposals().latest_valid().is_none());

    server2.abort();
    exec2.stop_and_join();
}

#[tokio::test]
async fn prepare_refuses_out_of_tolerance_start_pose_held_gripper_and_gripper_joint() {
    use armd::rt_core::requests::actions::ActionSnapshot;
    use armd::servo_identification::prepare_from_snapshot;

    let config = ArmConfig::rebot_dm();
    let sup = Arc::new(ArmSupervisor::new(config.clone()));
    let snap_base = {
        let mut inner = sup.inner().write().await;
        inner.is_torqued = true;
        inner.torque_intent = armd::TorqueIntent::On;
        inner.tick(0.02);
        let stamp = inner.current_admission_stamp();
        ActionSnapshot::from_inner(&inner, stamp, Instant::now() + Duration::from_secs(10))
    };

    // 1. Out-of-tolerance start pose -> START_POSE_OUT_OF_TOLERANCE.
    let mut bad_pose = snap_base.clone();
    bad_pose.measured_positions[1] += 0.5;
    let err = prepare_from_snapshot(&sup, &bad_pose, &json!({})).unwrap_err();
    assert!(
        format!("{err:?}").contains("START_POSE_OUT_OF_TOLERANCE"),
        "expected START_POSE_OUT_OF_TOLERANCE, got {err:?}"
    );

    // 2. Non-empty gripper (held object) -> GRIPPER_NOT_EMPTY.
    let mut held_snap = snap_base.clone();
    held_snap.owner.held = Some(armd::rt_core::publish::PublishedHeld {
        label: armd::model::HolderLabel::new("cube"),
        spill_safe: false,
    });
    let err = prepare_from_snapshot(&sup, &held_snap, &json!({})).unwrap_err();
    assert!(
        format!("{err:?}").contains("GRIPPER_NOT_EMPTY"),
        "expected GRIPPER_NOT_EMPTY, got {err:?}"
    );

    // 3. Requesting gripper joint index (6 on 7-DOF B601-DM) -> INVALID_COMMAND.
    let err = prepare_from_snapshot(&sup, &snap_base, &json!({"joints": [6]})).unwrap_err();
    assert!(
        format!("{err:?}").contains("INVALID_COMMAND"),
        "expected INVALID_COMMAND for gripper joint, got {err:?}"
    );

    // 4. Real Damiao hardware without collision guard enabled -> COLLISION_GUARD_REQUIRED.
    let mut hw_snap = snap_base.clone();
    let mut env = (*hw_snap.env).clone();
    env.driver_present = true;
    env.has_torque_feedback = true;
    hw_snap.env = Arc::new(env);
    let err = prepare_from_snapshot(&sup, &hw_snap, &json!({})).unwrap_err();
    assert!(
        format!("{err:?}").contains("COLLISION_GUARD_REQUIRED"),
        "expected COLLISION_GUARD_REQUIRED, got {err:?}"
    );
}

