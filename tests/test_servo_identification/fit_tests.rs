//! Off-thread fitting, capture audit, delay identifiability, and preview tests.

use armd::jog::lag::JogLagPolicy;
use armd::rt_core::recorder::DriverSubmitStatus;
use armd::servo_identification::{
    audit_capture, audit_capture_with_max_rx_age, build_report_and_preview, fit_joint,
    JointFitInput, JointIdStatus, ProposalIdentity, SegmentKind, CODE_FEEDBACK_CAPTURE_INCOMPLETE,
    CODE_INSUFFICIENT_EXCITATION, CODE_NON_REPEATABLE, CODE_POOR_FIT, CODE_UNIDENTIFIABLE_DELAY,
};
use armd::supervisor::mock_servo::{MockServoModel, STS3215_QUANT_RAD};
use armd::ArmConfig;

use crate::run_deterministic_mock_capture;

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
        0.0,
        0.0,
        1,
    );

    let audit = audit_capture(&samples, 0, &joints, dt);
    assert!(audit.capture_complete, "audit failed: {audit:?}");
    assert!(!audit.sequence_unverified);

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
            "DAMIAO J{}: true_tau={true_tau:.4} fit_tau={fitted_tau:.4} (err={:.2}%) delay={} db={:.5} stick={:.5} hold={} rms={:.6} ramp_v={:?}",
            j + 1,
            tau_rel_err * 100.0,
            r.delay_ticks.unwrap(),
            r.dead_band_rad.unwrap(),
            r.break_away_rad.unwrap(),
            r.feedback_hold_ticks.unwrap(),
            r.held_out_rms_rad.unwrap(),
            r.max_sustained_ramp_vel_rad_s,
        );
        assert_eq!(r.status, JointIdStatus::Identified, "joint {} failed: {:?}", j + 1, r);
        assert!(r.quality_codes.is_empty(), "unexpected quality codes: {:?}", r.quality_codes);
        assert!(tau_rel_err <= 0.20, "J{} tau err {:.2}% > 20%", j + 1, tau_rel_err * 100.0);
        assert_eq!(r.delay_ticks.unwrap(), 0, "J{} delay_ticks={}", j + 1, r.delay_ticks.unwrap());
        assert!(r.dead_band_rad.unwrap() <= 2.0 * STS3215_QUANT_RAD);
        assert!(r.break_away_rad.unwrap() <= 2.0 * STS3215_QUANT_RAD);
        assert_eq!(r.feedback_hold_ticks, Some(1));
        assert_eq!(r.hardware_max_vel_status, "unresolved");
        assert!(r.max_sustained_ramp_vel_rad_s.is_some_and(|v| v > 0.0));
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
    assert!(proposal.refused_axes.is_empty());
    assert_eq!(proposal.jog_lag.tau_s.len(), 6);
    assert_eq!(proposal.derived_caps.max_velocity.len(), 6);
    let export_json = serde_json::to_string(&proposal.mock_servo_model).unwrap();
    let reparsed = MockServoModel::parse(&export_json, 6, &[0.0; 6])
        .expect("reparse mock export")
        .expect("non-empty export");
    assert_eq!(reparsed.params().len(), 6);
}

#[test]
fn fit_noisy_damiao_fixture_delay_2_to_3_ticks_never_falsely_identifies_delay_zero() {
    let config = ArmConfig::rebot_dm();
    let dt = 1.0 / f64::from(config.control_frequency_hz);
    let dm_quant = (2.0 * 12.5) / 65536.0; // ~0.000381 rad (16-bit Damiao encoder quantum)

    // Test matrix: tau in {0.70, 0.185} s, delay in {2, 3} ticks, moderate & heavy Gaussian noise.
    let cases = [
        ("dm_slow_d2_mod", 0usize, 0.70, 2usize, 0.00015, dm_quant, 101u64),
        ("dm_slow_d3_mod", 0usize, 0.70, 3usize, 0.00015, dm_quant, 202u64),
        ("dm_fast_d2_mod", 3usize, 0.185, 2usize, 0.00015, dm_quant, 303u64),
        ("dm_fast_d3_mod", 3usize, 0.185, 3usize, 0.00015, dm_quant, 404u64),
        ("dm_slow_d2_high", 0usize, 0.70, 2usize, 0.00120, dm_quant, 505u64),
        ("dm_fast_d3_high", 3usize, 0.185, 3usize, 0.00120, dm_quant, 606u64),
    ];

    let mut mod_identified = 0usize;
    let mut high_noise_refused_unid = 0usize;

    for (label, joint, true_tau, true_delay, sigma, quant, seed) in cases {
        let spec = format!(r#"{{"tau_s":{true_tau},"delay_ticks":{true_delay}}}"#);
        let (samples, segments) = run_deterministic_mock_capture(
            &config,
            &spec,
            &[joint],
            0.02,
            0.02,
            2,
            0.1,
            1.8,
            sigma,
            quant,
            seed,
        );
        let audit = audit_capture(&samples, 0, &[joint], dt);
        assert!(audit.capture_complete, "{label}: audit failed: {audit:?}");
        let r = fit_joint(&JointFitInput {
            joint_index: joint,
            joint_name: &config.joint_names[joint],
            tick_period_s: dt,
            following_error_budget_rad: f64::from(config.servo_max_lead_rad),
            is_damiao: true,
            capture_complete: audit.capture_complete,
            axis_stats: audit.axis(joint),
            samples: &samples,
            segments: &segments,
        });
        let fit_tau = r.tau_s.unwrap_or(f64::NAN);
        let fit_delay = r.delay_ticks.unwrap_or(0);
        let tau_err_pct = ((fit_tau - true_tau).abs() / true_tau) * 100.0;
        eprintln!(
            "NOISY_DM {label}: true=(tau={true_tau:.3}, d={true_delay}, sigma={sigma:.5}, q={quant:.5}) -> status={:?} fit=(tau={fit_tau:.4} [{tau_err_pct:.1}%], d={fit_delay}, unc={:.4}s) rms={:.6} codes={:?}",
            r.status,
            r.delay_uncertainty_s.unwrap_or(f64::NAN),
            r.held_out_rms_rad.unwrap_or(f64::NAN),
            r.quality_codes,
        );

        // Hard invariant from Finding 6: NEVER mark Identified with delay == 0 when truth >= 2!
        if r.status == JointIdStatus::Identified {
            assert!(
                fit_delay > 0 && fit_delay.abs_diff(true_delay) <= 1,
                "{label}: identified with wrong delay {fit_delay} (true {true_delay})"
            );
            assert!(
                (fit_tau - true_tau).abs() / true_tau <= 0.20,
                "{label}: identified tau {fit_tau:.4} outside 20% of {true_tau:.4}"
            );
            if label.ends_with("mod") {
                mod_identified += 1;
            }
        } else {
            assert_eq!(r.status, JointIdStatus::Refused, "{label}: expected Refused");
            assert!(
                r.quality_codes.iter().any(|c| c == CODE_UNIDENTIFIABLE_DELAY),
                "{label}: refused without UNIDENTIFIABLE_DELAY: {:?}",
                r.quality_codes
            );
            if label.ends_with("high") {
                high_noise_refused_unid += 1;
            }
            // Refused axis must produce no proposal.
            let rep = build_report_and_preview(
                &config,
                &ProposalIdentity {
                    boot_id: 1,
                    profile_id: config.profile_id.clone(),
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
            assert!(rep.proposal.is_none(), "{label}: refused axis must not yield proposal");
        }
    }

    assert!(
        mod_identified >= 2,
        "moderate-noise Damiao fixtures (both tau=0.70s and 0.185s) should identify cleanly (got {mod_identified})"
    );
    assert_eq!(
        high_noise_refused_unid, 2,
        "high-noise Damiao fixtures must refuse with UNIDENTIFIABLE_DELAY"
    );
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
        0.0,
        0.0,
        7,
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
fn feetech_sts3215_preset_refused_at_0_02_and_0_05_with_exact_insufficient_excitation() {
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
            0.0,
            0.0,
            11,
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
        assert_eq!(
            r.max_observed_motion_rad, 0.0,
            "at amp={amp} (<= stick_rad 0.05), Feetech must not break away"
        );
        assert_eq!(
            r.quality_codes,
            vec![CODE_INSUFFICIENT_EXCITATION.to_string()],
            "expected exact INSUFFICIENT_EXCITATION at amp={amp}"
        );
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
fn capture_audit_sequence_unverified_deferred_releases_partial_preview_and_sustained_ramp() {
    let mut config = ArmConfig::rebot_dm();
    config.jog_lag = Some(Box::new(JogLagPolicy {
        tau_s: vec![0.74, 0.74, 0.74, 0.185, 0.185, 0.185],
        dead_band_rad: Some(vec![0.001; 6]),
        feedback_age_s: Some(0.25),
    }));
    let joints = vec![0usize];
    let dt = 1.0 / f64::from(config.control_frequency_hz);
    let (mut samples, segments) = run_deterministic_mock_capture(
        &config,
        "damiao_posvel",
        &joints,
        0.02,
        0.02,
        2,
        0.1,
        1.5,
        0.0,
        0.0,
        21,
    );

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
    assert!(r_drop.quality_codes.iter().any(|c| c == CODE_FEEDBACK_CAPTURE_INCOMPLETE));

    // 2. Unverified driver sequence -> sequence_unverified = true, capture_complete = false, no proposal.
    let mut unverified = samples.clone();
    for s in &mut unverified {
        s.sequence_verified = false;
    }
    let audit_unv = audit_capture(&unverified, 0, &joints, dt);
    assert!(audit_unv.sequence_unverified);
    assert!(!audit_unv.capture_complete);
    let r_unv = fit_joint(&JointFitInput {
        joint_index: 0,
        joint_name: "J1",
        tick_period_s: dt,
        following_error_budget_rad: 0.25,
        is_damiao: true,
        capture_complete: audit_unv.capture_complete,
        axis_stats: audit_unv.axis(0),
        samples: &unverified,
        segments: &segments,
    });
    assert_eq!(r_unv.status, JointIdStatus::Refused);
    assert!(r_unv.quality_codes.iter().any(|c| c == CODE_FEEDBACK_CAPTURE_INCOMPLETE));
    let rep_unv = build_report_and_preview(
        &config,
        &ProposalIdentity {
            boot_id: 1,
            profile_id: None,
            follower: "mock".into(),
            calibration_revision: 1,
            profile_revision: 1,
        },
        dt,
        &audit_unv,
        vec![r_unv],
        true,
        None,
    );
    assert!(rep_unv.sequence_unverified);
    assert!(rep_unv.proposal.is_none());

    // 3. Coalesced feedback (feedback_seq jumps by 2) -> FEEDBACK_CAPTURE_INCOMPLETE.
    let mut coalesced = samples.clone();
    let mid = coalesced.len() / 2;
    for s in &mut coalesced[mid..] {
        s.feedback_seq[0] += 1;
    }
    let audit_coal = audit_capture(&coalesced, 0, &joints, dt);
    assert!(!audit_coal.capture_complete);
    assert_eq!(audit_coal.coalesced_axes, vec![0]);

    // 4. Deferred/Rejected releases with wild bogus action spikes are skipped by the fitter (Finding 5).
    let mut with_deferred = samples.clone();
    for (idx, s) in with_deferred.iter_mut().enumerate() {
        if idx % 17 == 5 {
            s.driver_submit_status = if idx % 2 == 0 {
                DriverSubmitStatus::Deferred
            } else {
                DriverSubmitStatus::Rejected
            };
            s.action[0] = 99.0; // Must be ignored because the release was not accepted!
        }
    }
    let audit_def = audit_capture(&with_deferred, 0, &joints, dt);
    let r_def = fit_joint(&JointFitInput {
        joint_index: 0,
        joint_name: "J1",
        tick_period_s: dt,
        following_error_budget_rad: 0.25,
        is_damiao: true,
        capture_complete: audit_def.capture_complete,
        axis_stats: audit_def.axis(0),
        samples: &with_deferred,
        segments: &segments,
    });
    assert_eq!(r_def.status, JointIdStatus::Identified, "deferred spikes must be ignored: {r_def:?}");
    let tau_def = r_def.tau_s.unwrap();
    assert!((tau_def - 0.70).abs() / 0.70 <= 0.20, "deferred-filtered tau={tau_def}");

    // 5. Partial / mixed-outcome preview: J1 identified, J2 refused (POOR_FIT), J3..J6 untested ->
    //    emits proposal for J1 only, keeps existing values for J2..J6, and never lowers feedback_age_s (0.25).
    let mut r_j2_refused = r_def.clone();
    r_j2_refused.joint_index = 1;
    r_j2_refused.joint_name = "J2".into();
    r_j2_refused.status = JointIdStatus::Refused;
    r_j2_refused.quality_codes = vec![CODE_POOR_FIT.to_string()];
    r_j2_refused.tau_s = Some(0.111); // Must NOT overwrite existing 0.74!
    let rep_partial = build_report_and_preview(
        &config,
        &ProposalIdentity {
            boot_id: 9,
            profile_id: config.profile_id.clone(),
            follower: "mock".into(),
            calibration_revision: 1,
            profile_revision: 1,
        },
        dt,
        &audit_def,
        vec![r_def, r_j2_refused],
        true,
        None,
    );
    let prop = rep_partial.proposal.expect("mixed-outcome run must yield proposal for identified axes");
    assert!(prop.partial_axes);
    assert_eq!(prop.refused_axes, vec![1]);
    assert!((prop.jog_lag.tau_s[0] - 0.70).abs() < 0.08, "J1 updated: {}", prop.jog_lag.tau_s[0]);
    assert!((prop.jog_lag.tau_s[1] - 0.74).abs() < 1e-6, "refused J2 must keep existing 0.74");
    assert!((prop.jog_lag.tau_s[3] - 0.185).abs() < 1e-6, "untested J4 must keep existing 0.185");
    assert!(
        prop.jog_lag.feedback_age_s.unwrap() >= 0.25,
        "partial run must never lower feedback_age_s below existing 0.25 (got {:?})",
        prop.jog_lag.feedback_age_s
    );

    // 6. Non-repeatable trials compared against pooled fit -> NON_REPEATABLE.
    let (fast_samples, fast_segs) = run_deterministic_mock_capture(
        &config,
        r#"{"tau_s":0.15}"#,
        &joints,
        0.02,
        0.02,
        2,
        0.1,
        1.5,
        0.0,
        0.0,
        22,
    );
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

    // 7. Short ramp (< 5 fresh samples) returns None for sustained ramp velocity (Finding 10).
    let mut short_segs = segments.clone();
    for seg in &mut short_segs {
        if matches!(seg.kind, SegmentKind::RampPos | SegmentKind::RampNeg) {
            seg.end_release_seq = seg.start_release_seq + 3;
        }
    }
    let r_short = fit_joint(&JointFitInput {
        joint_index: 0,
        joint_name: "J1",
        tick_period_s: dt,
        following_error_budget_rad: 0.25,
        is_damiao: true,
        capture_complete: true,
        axis_stats: audit_def.axis(0),
        samples: &with_deferred,
        segments: &short_segs,
    });
    assert!(
        r_short.max_sustained_ramp_vel_rad_s.is_none(),
        "ramp with < 5 samples must not report sustained velocity: {:?}",
        r_short.max_sustained_ramp_vel_rad_s
    );
}

#[test]
fn capture_audit_accepts_legal_hold_and_refuses_expired_hold_with_continuous_release_seq() {
    let config = ArmConfig::rebot_dm();
    let joints = vec![0usize];
    let dt = 1.0 / f64::from(config.control_frequency_hz);
    let (base_samples, segments) = run_deterministic_mock_capture(
        &config,
        "damiao_posvel",
        &joints,
        0.02,
        0.02,
        2,
        0.1,
        1.5,
        0.0,
        0.0,
        31,
    );

    let with_hold = |hold_start: usize, hold_ticks: usize| {
        let mut out = base_samples.clone();
        let held_rx = out[hold_start].feedback_rx_s[0];
        let held_seq = out[hold_start].feedback_seq[0];
        let mut cur_seq = held_seq;
        for (idx, s) in out.iter_mut().enumerate().skip(hold_start) {
            if idx < hold_start + hold_ticks {
                s.feedback_rx_s[0] = held_rx;
                s.feedback_seq[0] = held_seq;
            } else {
                cur_seq += 1;
                s.feedback_seq[0] = cur_seq;
            }
        }
        out
    };

    // Legal 3-tick hold (~40.5 ms <= 250 ms budget) with continuous release_seq: passes audit.
    let legal = with_hold(20, 3);
    let audit_legal = audit_capture(&legal, 0, &joints, dt);
    assert!(audit_legal.capture_complete, "legal hold rejected: {audit_legal:?}");
    let r_legal = fit_joint(&JointFitInput {
        joint_index: 0,
        joint_name: "J1",
        tick_period_s: dt,
        following_error_budget_rad: 0.25,
        is_damiao: true,
        capture_complete: audit_legal.capture_complete,
        axis_stats: audit_legal.axis(0),
        samples: &legal,
        segments: &segments,
    });
    assert!(
        !r_legal.quality_codes.iter().any(|c| c == CODE_FEEDBACK_CAPTURE_INCOMPLETE),
        "legal hold must not emit FEEDBACK_CAPTURE_INCOMPLETE: {:?}",
        r_legal.quality_codes
    );

    // Expired 20-tick hold (~380.5 ms > 250 ms budget) with continuous release_seq and no seq jump > 1:
    // must fail completeness and refuse fit with FEEDBACK_CAPTURE_INCOMPLETE.
    let expired = with_hold(20, 20);
    let audit_exp = audit_capture(&expired, 0, &joints, dt);
    assert!(
        !audit_exp.capture_complete,
        "expired stale RX hold must fail capture audit: {audit_exp:?}"
    );
    assert_eq!(audit_exp.stale_axes, vec![0]);
    assert!(audit_exp.axis(0).unwrap().stale_rx_events > 0);
    // Explicit tighter budget (50 ms) rejects a 4-tick (~60.5 ms) hold while 100 ms accepts it.
    let four_tick = with_hold(20, 4);
    assert!(audit_capture_with_max_rx_age(&four_tick, 0, &joints, dt, 0.10).capture_complete);
    assert!(!audit_capture_with_max_rx_age(&four_tick, 0, &joints, dt, 0.05).capture_complete);
    let r_exp = fit_joint(&JointFitInput {
        joint_index: 0,
        joint_name: "J1",
        tick_period_s: dt,
        following_error_budget_rad: 0.25,
        is_damiao: true,
        capture_complete: audit_exp.capture_complete,
        axis_stats: audit_exp.axis(0),
        samples: &expired,
        segments: &segments,
    });
    assert_eq!(r_exp.status, JointIdStatus::Refused);
    assert!(
        r_exp.quality_codes.iter().any(|c| c == CODE_FEEDBACK_CAPTURE_INCOMPLETE),
        "expired hold must emit FEEDBACK_CAPTURE_INCOMPLETE: {:?}",
        r_exp.quality_codes
    );
}
