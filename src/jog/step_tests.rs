//! Unit tests for the 1.6.5 A2 per-joint lag-model speed cap (`LAG_CAP`) and unfiltered
//! measured-lag hard hold (`LAG_HOLD`), including family defaults, profile `jog_lag` validation,
//! Cartesian direction preservation, and deterministic closed-loop lag stability.

use super::{
    limited, status, JogInput, JogState, YawRule, DEAD_BAND_BREAK_S, FRAME_BASE, FRAME_CAMERA,
    MODE_CARTESIAN, MODE_JOINT_RATE,
};
use crate::jog::lag::{
    derive_joint_lag_cap, JogLagPolicy, ResolvedJogLag, DAMIAO_J1_J3_TAU_S, DAMIAO_J4_J6_TAU_S,
    FEETECH_DEAD_BAND_RAD, FEETECH_SERVED_PERIOD_S, FEETECH_TAU_S, LAG_HOLD_FRAC, LAG_MARGIN_RAD,
};
use crate::jog::snapshot::{served_period_s, JogModel, KinSnapshot, JOG_MAX_DOF};
use crate::kinematics as k;
use crate::model::ArmConfig;

const B601_INSPECT: [f64; JOG_MAX_DOF] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0, 0.0];

fn so_cfg() -> ArmConfig {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
    ArmConfig::from_profile_file(p).expect("so_arm101 profile")
}

fn make_model(cfg: &ArmConfig) -> JogModel {
    let snap = KinSnapshot::from_config(cfg, Vec::new(), served_period_s(cfg), Vec::new()).unwrap();
    JogModel::from_snapshot(&snap).unwrap()
}

fn dominant_joint(m: &JogModel, q0: &[f64; JOG_MAX_DOF], twist: [f64; 6]) -> (usize, f64) {
    let mut probe = JogState::default();
    assert!(probe.reseed(m, q0));
    let out = probe.step(
        m,
        &JogInput {
            q_meas: *q0,
            echo: *q0,
            twist,
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out.status, status::OK);
    let (j, dq) = (0..m.arm_dof)
        .map(|i| (i, out.q_target[i] - q0[i]))
        .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
        .unwrap();
    assert!(dq.abs() > 1e-6);
    (j, dq.signum())
}

#[test]
fn lag_cap_math_and_family_defaults() {
    // Direct formula check: v_j = (L - b_j - eps) / (tau_j + feedback_age + T_served).
    let v_dm_big = derive_joint_lag_cap(0.70, 0.0, 0.05, 0.02, 0.20).unwrap().unwrap();
    assert!((v_dm_big - 0.195 / 0.77).abs() < 1e-12, "got {v_dm_big}");
    let v_dm_wrist = derive_joint_lag_cap(0.185, 0.0, 0.05, 0.02, 0.20).unwrap().unwrap();
    assert!((v_dm_wrist - 0.195 / 0.255).abs() < 1e-12, "got {v_dm_wrist}");
    let v_so = derive_joint_lag_cap(0.12, 0.03, 0.11, 0.04, 0.20).unwrap().unwrap();
    assert!((v_so - 0.165 / 0.27).abs() < 1e-12, "got {v_so}");
    // Zero tau and zero dead band disables the lag cap.
    assert_eq!(derive_joint_lag_cap(0.0, 0.0, 0.05, 0.02, 0.20).unwrap(), None);

    // Damiao family default (B601-DM).
    let dm_cfg = ArmConfig::rebot_dm();
    let dm_lag = ResolvedJogLag::from_config(&dm_cfg, 0.02).unwrap();
    assert_eq!(dm_lag.tau_s, vec![DAMIAO_J1_J3_TAU_S, DAMIAO_J1_J3_TAU_S, DAMIAO_J1_J3_TAU_S, DAMIAO_J4_J6_TAU_S, DAMIAO_J4_J6_TAU_S, DAMIAO_J4_J6_TAU_S]);
    assert_eq!(dm_lag.dead_band_rad, vec![0.0; 6]);
    assert!((dm_lag.feedback_age_s - 0.05).abs() < 1e-12);
    assert!((dm_lag.period_s - 0.02).abs() < 1e-12);
    let dm_lead = f64::from(dm_cfg.servo_max_lead_rad);
    assert!((dm_lag.max_velocity[0].unwrap() - (dm_lead - LAG_MARGIN_RAD) / 0.77).abs() < 1e-12);
    assert!((dm_lag.max_velocity[3].unwrap() - (dm_lead - LAG_MARGIN_RAD) / 0.255).abs() < 1e-12);

    // Feetech family default (SO-ARM101): includes 40 ms served/feedback period even if live period is 20 ms (mock).
    let so = so_cfg();
    let so_lead = f64::from(so.servo_max_lead_rad);
    for live_period in [0.02, 0.04] {
        let so_lag = ResolvedJogLag::from_config(&so, live_period).unwrap();
        assert_eq!(so_lag.tau_s, vec![FEETECH_TAU_S; 5]);
        assert_eq!(so_lag.dead_band_rad, vec![FEETECH_DEAD_BAND_RAD; 5]);
        assert!((so_lag.period_s - FEETECH_SERVED_PERIOD_S).abs() < 1e-12);
        assert!((so_lag.feedback_age_s - 0.11).abs() < 1e-12);
        assert!((so_lag.max_velocity[0].unwrap() - (so_lead - LAG_MARGIN_RAD - 0.03) / 0.27).abs() < 1e-12);
    }

    // Generic / mock profile (neither damiao_ranges nor feetech): uncapped by lag.
    let mut generic = ArmConfig::rebot_dm();
    generic.damiao_ranges = None;
    let g_lag = ResolvedJogLag::from_config(&generic, 0.02).unwrap();
    assert_eq!(g_lag.tau_s, vec![0.0; 6]);
    assert_eq!(g_lag.max_velocity, vec![None; 6]);
}

#[test]
fn jog_lag_profile_override_validation_fails_closed() {
    let mut cfg = ArmConfig::rebot_dm();
    // Valid override.
    cfg.jog_lag = Some(Box::new(JogLagPolicy {
        tau_s: vec![0.5, 0.5, 0.5, 0.15, 0.15, 0.0],
        dead_band_rad: Some(vec![0.01, 0.01, 0.01, 0.0, 0.0, 0.0]),
        feedback_age_s: Some(0.06),
    }));
    cfg.validate().unwrap();
    let lag = ResolvedJogLag::from_config(&cfg, 0.02).unwrap();
    let cfg_lead = f64::from(cfg.servo_max_lead_rad);
    assert!((lag.max_velocity[0].unwrap() - (cfg_lead - LAG_MARGIN_RAD - 0.01) / (0.5 + 0.06 + 0.02)).abs() < 1e-12);
    assert_eq!(lag.max_velocity[5], None);

    // Invalid overrides must be rejected by both ArmConfig::validate and KinSnapshot::from_config.
    let bad_policies = [
        // Wrong tau length
        JogLagPolicy { tau_s: vec![0.5; 5], dead_band_rad: None, feedback_age_s: None },
        // Wrong dead_band length
        JogLagPolicy { tau_s: vec![0.5; 6], dead_band_rad: Some(vec![0.0; 3]), feedback_age_s: None },
        // Negative tau
        JogLagPolicy { tau_s: vec![-0.1, 0.5, 0.5, 0.1, 0.1, 0.1], dead_band_rad: None, feedback_age_s: None },
        // Non-finite tau
        JogLagPolicy { tau_s: vec![f64::NAN, 0.5, 0.5, 0.1, 0.1, 0.1], dead_band_rad: None, feedback_age_s: None },
        // Dead band consumes entire headroom (0.20 - 0.005 = 0.195)
        JogLagPolicy { tau_s: vec![0.5; 6], dead_band_rad: Some(vec![0.196; 6]), feedback_age_s: None },
        // Negative dead band
        JogLagPolicy { tau_s: vec![0.5; 6], dead_band_rad: Some(vec![-0.01; 6]), feedback_age_s: None },
        // Negative feedback_age_s
        JogLagPolicy { tau_s: vec![0.5; 6], dead_band_rad: None, feedback_age_s: Some(-0.01) },
        // Overflowing denominator (tau + feedback_age overflows to +inf)
        JogLagPolicy { tau_s: vec![1e308; 6], dead_band_rad: None, feedback_age_s: Some(1e308) },
    ];
    for bad in bad_policies {
        let mut c = ArmConfig::rebot_dm();
        c.jog_lag = Some(Box::new(bad.clone()));
        assert!(c.validate().is_err(), "validate should reject {bad:?}");
        assert!(
            KinSnapshot::from_config(&c, Vec::new(), 0.02, Vec::new()).is_err(),
            "from_config should reject {bad:?}"
        );
    }

    // Family default with tiny lead (0.004 - 0.005 <= 0) must fail both ArmConfig::validate and snapshot.
    let mut small_lead = ArmConfig::rebot_dm();
    small_lead.servo_max_lead_rad = 0.004;
    assert!(small_lead.validate().is_err(), "validate must reject family default with non-positive headroom");
    assert!(KinSnapshot::from_config(&small_lead, Vec::new(), 0.02, Vec::new()).is_err());

    // Tampered snapshot max_velocity (including near-zero negative cap) must be rejected on rebuild.
    let mut snap = KinSnapshot::from_config(&ArmConfig::rebot_dm(), Vec::new(), 0.02, Vec::new()).unwrap();
    snap.jog_lag.max_velocity[0] = Some(1.0);
    assert!(JogModel::from_snapshot(&snap).is_err());

    let mut tiny_snap = KinSnapshot::from_config(&ArmConfig::rebot_dm(), Vec::new(), 0.02, Vec::new()).unwrap();
    tiny_snap.jog_lag.tau_s[0] = 1e14;
    tiny_snap.jog_lag.max_velocity[0] = Some(-1e-15);
    assert!(JogModel::from_snapshot(&tiny_snap).is_err(), "negative near-zero cap must be rejected");
    tiny_snap.jog_lag.max_velocity[0] = Some(0.0);
    assert!(JogModel::from_snapshot(&tiny_snap).is_err(), "zero cap must be rejected");
}

#[test]
fn damiao_mixed_control_modes_only_apply_pos_vel_default_to_pos_vel_axes() {
    use crate::motor_mode::{ImpedanceLimits, JointControlModeConfig, PositionVelocityLimits};

    let mut cfg = ArmConfig::rebot_dm();
    let pv = JointControlModeConfig::position_velocity(PositionVelocityLimits::damiao_default());
    let mit = JointControlModeConfig::impedance(ImpedanceLimits::damiao_default());
    cfg.control_mode = Some(vec![
        Some(pv.clone()),
        Some(pv.clone()),
        Some(pv),
        Some(mit), // J4 is MIT/Impedance -> not Damiao POS_VEL
        None,      // omitted -> inherits Damiao POS_VEL default
        None,
        None,      // gripper
    ]);
    let lag = ResolvedJogLag::from_config(&cfg, 0.02).unwrap();
    assert!((lag.tau_s[0] - DAMIAO_J1_J3_TAU_S).abs() < 1e-12);
    assert!(lag.max_velocity[0].is_some());
    assert_eq!(lag.tau_s[3], 0.0, "MIT axis must not receive POS_VEL default tau");
    assert_eq!(lag.max_velocity[3], None, "MIT axis must be uncapped by default");
    assert!((lag.tau_s[4] - DAMIAO_J4_J6_TAU_S).abs() < 1e-12);
    assert!(lag.max_velocity[4].is_some());
}

#[test]
fn lag_cap_scales_step_uniformly_preserving_direction_and_setting_bit11() {
    let cfg = ArmConfig::rebot_dm();
    let m = make_model(&cfg);
    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));
    let p0 = m.tcp_pose(&B601_INSPECT).p;
    // Fast lateral twist (0.18 m/s = 60% of 0.30 m/s): J1 would ask ~0.72 rad/s, well above v_lag = 0.2208 rad/s.
    let dt = 0.02;
    let out = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: B601_INSPECT,
            twist: [0.0, 0.18, 0.0, 0.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: dt,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out.status, status::OK);
    assert_ne!(out.limited & limited::LAG_CAP, 0, "LAG_CAP bit 11 must be set: {:#b}", out.limited);
    assert_eq!(out.limited & limited::LAG_HOLD, 0, "LAG_HOLD bit 14 must be clear at zero lag");
    assert_eq!(out.limited & limited::VELOCITY, 0, "VELOCITY bit 10 should not fire when LAG_CAP is tighter");
    assert!(out.scale > 0.0 && out.scale < 1.0);
    // Every arm joint respects its lag-model speed cap.
    for j in 0..m.arm_dof {
        let rate = (out.q_target[j] - B601_INSPECT[j]).abs() / dt;
        assert!(rate <= m.v_lag[j] + 1e-9, "joint {j}: rate {rate} > v_lag {}", m.v_lag[j]);
    }
    // Direction preserved: TCP moved strictly along +Y.
    let dp = k::sub(&m.tcp_pose(&out.q_target).p, &p0);
    assert!(dp[1] > 5e-4, "expected +Y progress, got {dp:?}");
    assert!(dp[0].abs() < 2e-4 && dp[2].abs() < 2e-4, "direction deviated: {dp:?}");
}

#[test]
fn unfiltered_hard_hold_engages_at_09_lead_and_allows_immediate_reversal() {
    let m = make_model(&ArmConfig::rebot_dm());
    let hold_rad = LAG_HOLD_FRAC * m.lead; // 0.18 rad
    let twist = [0.0, 0.10, 0.0, 0.0, 0.0, 0.0];
    let (j, dir) = dominant_joint(&m, &B601_INSPECT, twist);
    let dt = 0.02;

    // 1) Lag just below 0.9 * L (0.178 rad): step is clipped to land right on 0.9 * L with LAG_HOLD set.
    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));
    let mut meas_near = B601_INSPECT;
    meas_near[j] -= dir * (hold_rad - 0.001);
    let out_near = st.step(
        &m,
        &JogInput { q_meas: meas_near, echo: B601_INSPECT, twist, frame: FRAME_BASE, mode: MODE_CARTESIAN, dt_s: dt, speed_scale: 1.0 },
    );
    assert_eq!(out_near.status, status::OK);
    assert_ne!(out_near.limited & limited::LAG_HOLD, 0, "LAG_HOLD must engage near 0.9*L");
    assert!(
        ((out_near.q_target[j] - meas_near[j]).abs() - hold_rad).abs() < 1e-9,
        "clipped step must land on 0.9*L: got {}",
        (out_near.q_target[j] - meas_near[j]).abs()
    );

    // 2) Lag at/above 0.9 * L (0.185 rad): immediate zero-scale hold (unfiltered, first frame).
    let mut meas_over = B601_INSPECT;
    meas_over[j] -= dir * (hold_rad + 0.005);
    let out_hold = st.step(
        &m,
        &JogInput { q_meas: meas_over, echo: B601_INSPECT, twist, frame: FRAME_BASE, mode: MODE_CARTESIAN, dt_s: dt, speed_scale: 1.0 },
    );
    assert_eq!(out_hold.status, status::OK);
    assert_ne!(out_hold.limited & limited::LAG_HOLD, 0);
    assert_ne!(out_hold.limited & (1 << j), 0);
    assert!(out_hold.scale < 1e-12, "hard hold must yield scale=0, got {}", out_hold.scale);
    assert_eq!(out_hold.q_target, B601_INSPECT);

    // 3) Reversing direction back toward q_meas is never held (even with lag > 0.9 * L),
    // and unwinds opposite-sign lag up to servo_max_velocity without overshooting q_meas.
    let rev_twist = [0.0, -0.18, 0.0, 0.0, 0.0, 0.0];
    let out_rev = st.step(
        &m,
        &JogInput { q_meas: meas_over, echo: B601_INSPECT, twist: rev_twist, frame: FRAME_BASE, mode: MODE_CARTESIAN, dt_s: dt, speed_scale: 1.0 },
    );
    assert_eq!(out_rev.status, status::OK);
    assert_eq!(out_rev.limited & limited::LAG_HOLD, 0, "motion back toward q_meas must not be held");
    assert_eq!(out_rev.limited & limited::LAG_CAP, 0, "unwinding opposite-sign lag should not hit LAG_CAP");
    assert_ne!(out_rev.limited & limited::VELOCITY, 0, "reversal unwind should reach servo_max_velocity");
    assert!(out_rev.scale > 0.5, "expected servo_max_velocity reversal unwind, got {}", out_rev.scale);
    assert!((out_rev.q_target[j] - B601_INSPECT[j]) * dir < 0.0);

    // 3b) Crossing q_meas on reversal lands at most one `v_lag * dt` past q_meas (zero overshoot).
    let mut meas_close = B601_INSPECT;
    meas_close[j] -= dir * 0.002;
    let out_cross = st.step(
        &m,
        &JogInput { q_meas: meas_close, echo: B601_INSPECT, twist: [0.0, -0.18, 0.0, 0.0, 0.0, 0.0], frame: FRAME_BASE, mode: MODE_CARTESIAN, dt_s: dt, speed_scale: 1.0 },
    );
    assert_eq!(out_cross.status, status::OK);
    let past_meas = (meas_close[j] - out_cross.q_target[j]) * dir;
    assert!(past_meas > 0.0, "expected reversal step to cross q_meas, got past_meas={past_meas}");
    assert!(past_meas <= m.v_lag[j] * dt + 1e-9, "overshot q_meas by {past_meas} > {}", m.v_lag[j] * dt);

    // 3c) Uncapped reversal crossing q_meas must still obey LAG_HOLD on the far side (±0.9 * L).
    let mut tight_cfg = ArmConfig::rebot_dm();
    tight_cfg.servo_max_lead_rad = 0.02; // hold_rad = 0.018
    tight_cfg.jog_lag = Some(Box::new(JogLagPolicy { tau_s: vec![0.0; 6], dead_band_rad: None, feedback_age_s: None }));
    for lim in &mut tight_cfg.limits {
        lim.max_velocity = 5.0;
    }
    tight_cfg.servo_max_velocity = None;
    let m_tight = make_model(&tight_cfg);
    let tight_hold = LAG_HOLD_FRAC * m_tight.lead; // 0.018
    let mut st_t = JogState::default();
    assert!(st_t.reseed(&m_tight, &B601_INSPECT));
    let mut meas_t = B601_INSPECT;
    meas_t[j] -= dir * 0.001; // q_ref - q_meas = +0.001 * dir
    // Large opposite twist wants dq >> 0.025 rad in one 40 ms step (crossing q_meas past -0.018).
    let out_t = st_t.step(
        &m_tight,
        &JogInput { q_meas: meas_t, echo: B601_INSPECT, twist: [0.0, -0.30, 0.0, 0.0, 0.0, 0.0], frame: FRAME_BASE, mode: MODE_CARTESIAN, dt_s: 0.04, speed_scale: 1.0 },
    );
    assert_eq!(out_t.status, status::OK);
    assert_ne!(out_t.limited & limited::LAG_HOLD, 0, "crossover past -0.9*L must set LAG_HOLD");
    let far_lag = (meas_t[j] - out_t.q_target[j]) * dir;
    assert!(far_lag > 0.0, "target must cross q_meas onto far side, got {far_lag}");
    assert!(
        (far_lag - tight_hold).abs() < 1e-9,
        "crossover must land on far -0.9*L bound ({tight_hold}), got {far_lag}"
    );

    // 4) Once lag drops back below 0.9 * L (e.g. 0.14 rad), recovery is immediate (no hysteresis/LPF lag).
    let mut meas_ok = B601_INSPECT;
    meas_ok[j] -= dir * 0.14;
    let out_ok = st.step(
        &m,
        &JogInput { q_meas: meas_ok, echo: B601_INSPECT, twist: [0.0, 0.03, 0.0, 0.0, 0.0, 0.0], frame: FRAME_BASE, mode: MODE_CARTESIAN, dt_s: dt, speed_scale: 1.0 },
    );
    assert_eq!(out_ok.limited & limited::LAG_HOLD, 0);
    assert!((out_ok.scale - 1.0).abs() < 1e-12, "recovery must be immediate without hysteresis");
}

#[test]
fn limited_bits_report_only_winning_tightest_scaling_bound() {
    // Configure a 6-DOF model where a lateral +Y step needs J1 and J5:
    // Give J1 a looser LAG_CAP (ratio ~0.8) and J5 a much tighter VELOCITY cap (ratio ~0.2).
    // Only VELOCITY (and J5) must be flagged — LAG_CAP must NOT shadow the tighter VELOCITY bound.
    let mut cfg = ArmConfig::rebot_dm();
    cfg.jog_lag = Some(Box::new(JogLagPolicy {
        tau_s: vec![0.25, 0.0, 0.0, 0.0, 0.0, 0.0], // J1 v_lag ~ 0.53 rad/s
        dead_band_rad: None,
        feedback_age_s: Some(0.05),
    }));
    let mut vmax = vec![Some(1.0f32); 7];
    vmax[4] = Some(0.05); // J5 tight velocity cap
    cfg.servo_max_velocity = Some(vmax);
    let m = make_model(&cfg);
    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));
    let out = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: B601_INSPECT,
            twist: [0.0, 0.18, 0.0, 0.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out.status, status::OK);
    assert_ne!(out.limited & limited::VELOCITY, 0, "tighter VELOCITY bound must be flagged: {:#b}", out.limited);
    assert_eq!(out.limited & limited::LAG_CAP, 0, "looser LAG_CAP must NOT be flagged when VELOCITY wins: {:#b}", out.limited);
    assert_ne!(out.limited & (1 << 4), 0, "winning joint J5 must be flagged");
    assert_eq!(out.limited & 1, 0, "looser joint J1 must NOT be flagged");
}

#[test]
fn closed_loop_first_order_lag_stays_smooth_without_hard_hold() {
    let m = make_model(&ArmConfig::rebot_dm());
    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));
    let mut q_meas = B601_INSPECT;
    let dt = 0.02;
    let taus = [0.70, 0.70, 0.70, 0.185, 0.185, 0.185];
    let hold_rad = LAG_HOLD_FRAC * m.lead;
    let mut speeds = Vec::new();
    let mut hard_holds = 0usize;
    let mut lag_caps = 0usize;
    let mut max_lag = 0.0f64;

    for tick in 0..125 {
        let prev = *st.q_ref();
        let out = st.step(
            &m,
            &JogInput {
                q_meas,
                echo: prev,
                twist: [0.0, 0.18, 0.0, 0.0, 0.0, 0.0], // 60% lateral
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            },
        );
        assert_eq!(out.status, status::OK);
        st.commit();
        if out.limited & limited::LAG_CAP != 0 {
            lag_caps += 1;
        }
        if out.limited & limited::LAG_HOLD != 0 {
            hard_holds += 1;
        }
        if tick >= 25 {
            speeds.push((out.q_target[0] - prev[0]).abs() / dt);
        }
        for j in 0..6 {
            let alpha = 1.0 - (-dt / taus[j]).exp();
            q_meas[j] += alpha * (out.q_target[j] - q_meas[j]);
            max_lag = max_lag.max((out.q_target[j] - q_meas[j]).abs());
        }
    }
    let mean = speeds.iter().sum::<f64>() / speeds.len() as f64;
    let std = (speeds.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / speeds.len() as f64).sqrt();
    let cv = std / mean;
    assert_eq!(hard_holds, 0, "lag cap should prevent LAG_HOLD in steady motion");
    assert!(lag_caps > 100, "expected LAG_CAP active throughout 60% lateral hold");
    assert!(max_lag < hold_rad - LAG_MARGIN_RAD * 0.5, "max_lag {max_lag} too close to {hold_rad}");
    assert!(cv < 0.02, "commanded J1 CV should be near zero under lag cap, got {cv}");
}

#[test]
fn lag_cap_is_unscaled_by_speed_scale_and_small_twist_is_unclamped() {
    let m = make_model(&ArmConfig::rebot_dm());
    let dt = 0.02;
    let twist = [0.30, 0.0, 0.0, 0.0, 0.0, 0.0];
    for speed_scale in [0.3, 0.6, 1.0] {
        let mut st = JogState::default();
        assert!(st.reseed(&m, &B601_INSPECT));
        let out = st.step(
            &m,
            &JogInput {
                q_meas: B601_INSPECT,
                echo: B601_INSPECT,
                twist,
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale,
            },
        );
        assert_eq!(out.status, status::OK);
        assert_ne!(out.limited & limited::LAG_CAP, 0, "speed={speed_scale}: {out:?}");
        assert_eq!(out.limited & limited::LAG_HOLD, 0);
        let max_step = (0..3)
            .map(|j| (out.q_target[j] - B601_INSPECT[j]).abs())
            .fold(0.0, f64::max);
        assert!(
            (max_step - m.v_lag[0] * dt).abs() < 1e-11,
            "speed={speed_scale}: got {max_step}, want {}",
            m.v_lag[0] * dt
        );
    }

    // A twist small enough at 30 % is not LAG_CAP-bound.
    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));
    let out_small = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: B601_INSPECT,
            twist: [0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_eq!(out_small.status, status::OK);
    assert_eq!(out_small.limited & limited::LAG_CAP, 0, "small twist at 30%: {out_small:?}");
    assert!((out_small.scale - 1.0).abs() < 1e-12, "expected unscaled step, got {}", out_small.scale);
}

#[test]
fn base_frame_6dof_frees_yaw_while_camera_frame_holds_orientation_and_base_yaw_rotates() {
    let m = make_model(&ArmConfig::rebot_dm());
    let dt = 0.02;

    // 1) FRAME_BASE strafe right (-Y) and left (+Y): free tool yaw -> status::OK (not SINGULAR),
    //    J1 drives the strafe without J5/J6 counter-rotation, pitch/roll stay held.
    let p0 = m.tcp_pose(&B601_INSPECT).p;
    let r0 = m.tcp_pose(&B601_INSPECT).r;
    let run_base_strafe = |vy: f64| {
        let mut st = JogState::default();
        assert!(st.reseed(&m, &B601_INSPECT));
        let mut q = B601_INSPECT;
        for _ in 0..25 {
            let out = st.step(
                &m,
                &JogInput {
                    q_meas: q,
                    echo: q,
                    twist: [0.0, vy, 0.0, 0.0, 0.0, 0.0],
                    frame: FRAME_BASE,
                    mode: MODE_CARTESIAN,
                    dt_s: dt,
                    speed_scale: 1.0,
                },
            );
            assert_eq!(out.status, status::OK, "base free-yaw step must not be SINGULAR: {out:?}");
            st.commit();
            q = out.q_target;
        }
        q
    };
    let q_base = run_base_strafe(-0.18);
    let dp_base = k::sub(&m.tcp_pose(&q_base).p, &p0);
    let dq_base: [f64; 6] = std::array::from_fn(|i| q_base[i] - B601_INSPECT[i]);
    assert!(dp_base[1] < -0.025, "expected strong -Y travel in base frame, got {dp_base:?}");
    assert!(dq_base[0] < -0.08, "expected J1 to drive base strafe right, got {dq_base:?}");
    assert!(dq_base[4].abs() < 0.05, "J5 must stay near zero on base strafe right: {dq_base:?}");
    assert!(dq_base[5].abs() < 0.08, "J6 must stay near zero on base strafe right: {dq_base:?}");
    let rpy0 = k::r_to_rpy(&r0);
    let rpy_base = k::r_to_rpy(&m.tcp_pose(&q_base).r);
    assert!((rpy_base[0] - rpy0[0]).abs() < 0.02, "roll drifted: {rpy0:?} -> {rpy_base:?}");
    assert!((rpy_base[1] - rpy0[1]).abs() < 0.02, "pitch drifted: {rpy0:?} -> {rpy_base:?}");
    assert!(rpy_base[2] < -0.05, "tool yaw should turn with J1: {rpy0:?} -> {rpy_base:?}");

    let q_left = run_base_strafe(0.18);
    let dp_left = k::sub(&m.tcp_pose(&q_left).p, &p0);
    let dq_left: [f64; 6] = std::array::from_fn(|i| q_left[i] - B601_INSPECT[i]);
    assert!(dp_left[1] > 0.025, "expected strong +Y travel in base frame, got {dp_left:?}");
    assert!(dq_left[0] > 0.08, "expected J1 to drive base strafe left, got {dq_left:?}");
    assert!(dq_left[4].abs() < 0.05, "J5 must stay near zero on base strafe left: {dq_left:?}");
    assert!(dq_left[5].abs() < 0.08, "J6 must stay near zero on base strafe left: {dq_left:?}");
    let rpy_left = k::r_to_rpy(&m.tcp_pose(&q_left).r);
    assert!((rpy_left[0] - rpy0[0]).abs() < 0.02, "roll drifted left: {rpy0:?} -> {rpy_left:?}");
    assert!((rpy_left[1] - rpy0[1]).abs() < 0.02, "pitch drifted left: {rpy0:?} -> {rpy_left:?}");
    assert!(rpy_left[2] > 0.05, "tool yaw should turn with J1+: {rpy0:?} -> {rpy_left:?}");

    // Near base-axis consistency: 6-DOF FRAME_BASE keeps free_yaw = 1 even within r_xy < 0.03 m.
    let near_axis = YawRule::new(6, FRAME_BASE, 0.0, &r0, &[0.01, 0.0, 0.35]);
    assert_eq!(near_axis.free_yaw, 1.0);
    assert_eq!(near_axis.z_weight, 0.0);
    let near_axis_5 = YawRule::new(5, FRAME_BASE, 0.0, &r0, &[0.01, 0.0, 0.35]);
    assert_eq!(near_axis_5.free_yaw, 0.0);
    assert_eq!(near_axis_5.z_weight, 1.0);

    // 2) FRAME_CAMERA strafe right (+x_cam -> base -Y): full 6-DOF orientation still held.
    let mut st_cam = JogState::default();
    assert!(st_cam.reseed(&m, &B601_INSPECT));
    let mut q_cam = B601_INSPECT;
    for _ in 0..25 {
        let out = st_cam.step(
            &m,
            &JogInput {
                q_meas: q_cam,
                echo: q_cam,
                twist: [0.18, 0.0, 0.0, 0.0, 0.0, 0.0],
                frame: FRAME_CAMERA,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            },
        );
        assert_eq!(out.status, status::OK, "camera strafe step: {out:?}");
        st_cam.commit();
        q_cam = out.q_target;
    }
    let dp_cam = k::sub(&m.tcp_pose(&q_cam).p, &p0);
    assert!(
        k::angle_between(&r0, &m.tcp_pose(&q_cam).r) < 0.01,
        "camera frame must hold full 6-DOF orientation"
    );
    assert!(
        dp_base[1].abs() > 1.5 * dp_cam[1].abs(),
        "base free-yaw strafe ({:.4} m) should outpace fixed-yaw camera strafe ({:.4} m)",
        dp_base[1].abs(),
        dp_cam[1].abs()
    );

    // 3) FRAME_BASE explicit yaw command (w_z != 0, Expert base R): yaw still rotates as commanded.
    let mut st_yaw = JogState::default();
    assert!(st_yaw.reseed(&m, &B601_INSPECT));
    let mut q_yaw = B601_INSPECT;
    for _ in 0..15 {
        let out = st_yaw.step(
            &m,
            &JogInput {
                q_meas: q_yaw,
                echo: q_yaw,
                twist: [0.0, 0.0, 0.0, 0.0, 0.0, -0.5],
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            },
        );
        assert_eq!(out.status, status::OK, "base R yaw step: {out:?}");
        st_yaw.commit();
        q_yaw = out.q_target;
    }
    let rpy_yaw = k::r_to_rpy(&m.tcp_pose(&q_yaw).r);
    assert!(rpy_yaw[2] < -0.05, "base R command must rotate yaw: {rpy0:?} -> {rpy_yaw:?}");
}

#[test]
fn joint_rate_mode_moves_only_j4_j5_and_obeys_all_bounds() {
    let m = make_model(&ArmConfig::rebot_dm());
    let dt = 0.02;
    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));

    // 1) Look up (-0.8 rad/s on J4 at 60% -> -0.48 rad/s): only J4 moves, unscaled by LAG_CAP.
    let out_j4 = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: B601_INSPECT,
            twist: [0.0, 0.0, 0.0, -0.8, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.6,
        },
    );
    assert_eq!(out_j4.status, status::OK);
    assert_eq!(out_j4.residual, 0.0);
    assert_eq!(out_j4.limited & limited::LAG_CAP, 0);
    for j in [0, 1, 2, 4, 5] {
        assert_eq!(out_j4.q_target[j], B601_INSPECT[j], "joint {j} must be unchanged");
    }
    let want_dq4 = -(0.8 * 0.6 * dt).min(m.vmax[3].min(m.v_lag[3]) * dt);
    assert!((out_j4.q_target[3] - B601_INSPECT[3] - want_dq4).abs() < 1e-12);

    // 2) Look right (+0.8 rad/s on J5 at 60% -> +0.48 rad/s): only J5 moves.
    let out_j5 = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: B601_INSPECT,
            twist: [0.0, 0.0, 0.0, 0.0, 0.8, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.6,
        },
    );
    assert_eq!(out_j5.status, status::OK);
    for j in [0, 1, 2, 3, 5] {
        assert_eq!(out_j5.q_target[j], B601_INSPECT[j], "joint {j} must be unchanged");
    }
    let want_dq5 = (0.8 * 0.6 * dt).min(m.vmax[4].min(m.v_lag[4]) * dt);
    assert!((out_j5.q_target[4] - B601_INSPECT[4] - want_dq5).abs() < 1e-12);

    // 3) LAG_HOLD and ECHO_HOLD still stop joint-rate steps cleanly.
    let mut meas_hold = B601_INSPECT;
    meas_hold[3] += m.lead + 0.01; // q_ref[3] - q_meas[3] < -L while dq4 < 0
    let out_hold = st.step(
        &m,
        &JogInput {
            q_meas: meas_hold,
            echo: B601_INSPECT,
            twist: [0.0, 0.0, 0.0, -0.5, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_hold.status, status::OK);
    assert_ne!(out_hold.limited & limited::LAG_HOLD, 0);
    assert!(out_hold.scale < 1e-12);

    let mut echo_hold = B601_INSPECT;
    echo_hold[4] -= 0.30; // q_ref[4] - echo[4] == +0.30 while dq5 > 0
    let out_echo = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: echo_hold,
            twist: [0.0, 0.0, 0.0, 0.0, 0.5, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_echo.status, status::OK);
    assert_ne!(out_echo.limited & limited::ECHO_HOLD, 0);
    assert!(out_echo.scale < 1e-12);

    // 4) Joint limit clamps cleanly with POSITION_LIMIT (does not refuse in joint-rate mode).
    let mut at_lim = B601_INSPECT;
    at_lim[4] = m.hi[4];
    assert!(st.reseed(&m, &at_lim));
    let out_lim = st.step(
        &m,
        &JogInput {
            q_meas: at_lim,
            echo: at_lim,
            twist: [0.0, 0.0, 0.0, 0.0, 0.5, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_lim.status, status::OK);
    assert_ne!(out_lim.limited & limited::POSITION_LIMIT, 0);
    assert_ne!(out_lim.limited & (1 << 4), 0);
    assert_eq!(out_lim.q_target[4], m.hi[4]);

    // 5) Off-axis rates (J1-J3, J6), unknown mode, and direct rate > view_wmax_rps enforcement.
    assert!(st.reseed(&m, &B601_INSPECT));
    for bad_twist in [
        [0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, -0.2, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.2, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.2],
        [0.1, 0.0, 0.0, -0.4, 0.0, 0.0],
    ] {
        let out_off = st.step(
            &m,
            &JogInput {
                q_meas: B601_INSPECT,
                echo: B601_INSPECT,
                twist: bad_twist,
                frame: FRAME_BASE,
                mode: MODE_JOINT_RATE,
                dt_s: dt,
                speed_scale: 1.0,
            },
        );
        assert_eq!(out_off.status, status::INVALID_INPUT, "off-axis {bad_twist:?} must fail");
        assert_eq!(st.q_cand(), st.q_ref(), "rejected off-axis must leave q_cand unchanged");
    }

    let out_bad_mode = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: B601_INSPECT,
            twist: [0.0; 6],
            frame: FRAME_BASE,
            mode: 2,
            dt_s: dt,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_bad_mode.status, status::INVALID_INPUT);
    assert_eq!(st.q_cand(), st.q_ref());

    // Direct caller exceeding view_wmax_rps (FRAME_CAMERA) or look_wmax_base_rps (FRAME_BASE)
    // is capped to the respective frame's cap * speed_scale (ANGULAR_CAP) even when well below
    // v_lag and vmax; invalid frames in MODE_JOINT_RATE fail closed.
    let mut cfg_w = so_cfg();
    cfg_w.jog = Some(crate::jog::JogProfileConfig {
        view: crate::jog::JogViewConfig { wmax: 0.4 },
        cart: crate::jog::JogCartConfig { wmax: 1.2 },
        ..Default::default()
    });
    let m_so = make_model(&cfg_w);
    let q_so = [0.0, -0.4, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0];
    let mut st_so = JogState::default();
    assert!(st_so.reseed(&m_so, &q_so));
    let out_cap_view = st_so.step(
        &m_so,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: [0.0, 0.0, 0.0, 3.0, 0.0, 0.0],
            frame: FRAME_CAMERA,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.5,
        },
    );
    assert_eq!(out_cap_view.status, status::OK);
    assert_ne!(out_cap_view.limited & limited::ANGULAR_CAP, 0);
    assert_eq!(out_cap_view.limited & limited::LAG_CAP, 0);
    let want_view_cap = 0.4 * 0.5 * dt;
    assert!(
        (out_cap_view.q_target[3] - q_so[3] - want_view_cap).abs() < 1e-12,
        "expected view_wmax_rps cap {want_view_cap}, got {}",
        out_cap_view.q_target[3] - q_so[3]
    );
    // Same model in FRAME_BASE: 1.0 rad/s is above view_wmax_rps (0.4) but below look_wmax_base_rps (1.2) -> uncapped.
    let out_base_uncapped = st_so.step(
        &m_so,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.5,
        },
    );
    assert_eq!(out_base_uncapped.status, status::OK);
    assert_eq!(out_base_uncapped.limited & limited::ANGULAR_CAP, 0);
    assert_eq!(out_base_uncapped.limited & limited::LAG_CAP, 0);
    let want_base_uncapped = 1.0 * 0.5 * dt;
    assert!(
        (out_base_uncapped.q_target[3] - q_so[3] - want_base_uncapped).abs() < 1e-12,
        "expected uncapped base look {want_base_uncapped}, got {}",
        out_base_uncapped.q_target[3] - q_so[3]
    );
    // Above look_wmax_base_rps (1.2) in FRAME_BASE -> capped to 1.2 * speed_scale with ANGULAR_CAP.
    let out_cap_base = st_so.step(
        &m_so,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: [0.0, 0.0, 0.0, 3.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.5,
        },
    );
    assert_eq!(out_cap_base.status, status::OK);
    assert_ne!(out_cap_base.limited & limited::ANGULAR_CAP, 0);
    assert_eq!(out_cap_base.limited & limited::LAG_CAP, 0);
    let want_base_cap = 1.2 * 0.5 * dt;
    assert!(
        (out_cap_base.q_target[3] - q_so[3] - want_base_cap).abs() < 1e-12,
        "expected look_wmax_base_rps cap {want_base_cap}, got {}",
        out_cap_base.q_target[3] - q_so[3]
    );
    for bad_frame in [super::FRAME_TOOL, 9u8] {
        let out_bad_frame = st_so.step(
            &m_so,
            &JogInput {
                q_meas: q_so,
                echo: q_so,
                twist: [0.0, 0.0, 0.0, 0.4, 0.0, 0.0],
                frame: bad_frame,
                mode: MODE_JOINT_RATE,
                dt_s: dt,
                speed_scale: 1.0,
            },
        );
        assert_eq!(out_bad_frame.status, status::INVALID_INPUT, "bad frame {bad_frame} must fail");
        assert_eq!(st_so.q_cand(), st_so.q_ref());
    }
    let out_so_bad = st_so.step(
        &m_so,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: [0.0, 0.0, 0.0, 0.0, 0.0, 0.2],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_so_bad.status, status::INVALID_INPUT);
    assert_eq!(st_so.q_cand(), st_so.q_ref());
}

#[test]
fn dead_band_floor_raises_so_translation_and_obeys_caps_and_bounds() {
    let m = make_model(&so_cfg());
    assert_eq!(&m.dead_band_rad()[..5], &[FEETECH_DEAD_BAND_RAD; 5]);
    let q_so = [0.0, -0.45, 0.45, 0.95, 0.0, 0.0, 0.0, 0.0];
    let dt = 0.04;
    let floor_rate = FEETECH_DEAD_BAND_RAD / DEAD_BAND_BREAK_S; // 0.12 rad/s
    let mut st = JogState::default();
    assert!(st.reseed(&m, &q_so));

    // 1) Half-stick +X at 30% (~0.29 * 0.09 m/s * 0.3 = 7.83 mm/s, J2 ~0.066 rad/s < 0.12):
    //    raised so dominant moving joint reaches >= floor_rate while preserving +X direction.
    let p0 = m.tcp_pose(&q_so).p;
    let half_twist = [0.29 * m.caps.linear_mps, 0.0, 0.0, 0.0, 0.0, 0.0];
    let out_half = st.step(
        &m,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: half_twist,
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_eq!(out_half.status, status::OK);
    assert_eq!(out_half.limited & limited::LINEAR_CAP, 0);
    let max_rate = (0..m.arm_dof)
        .map(|j| (out_half.q_target[j] - q_so[j]).abs() / dt)
        .fold(0.0, f64::max);
    assert!(
        (max_rate - floor_rate).abs() < 0.005,
        "dominant joint rate {max_rate:.4} should match floor {floor_rate:.4}"
    );
    let dp_half = k::sub(&m.tcp_pose(&out_half.q_target).p, &p0);
    assert!(dp_half[0] > 0.00045, "expected boosted +X step, got {dp_half:?}");
    assert!(dp_half[1].abs() < 1e-4 && dp_half[2].abs() < 1e-4, "direction deviated: {dp_half:?}");

    // 2) Exact zero at neutral and at speed_scale = 0.
    for (twist, speed_scale) in [([0.0; 6], 0.3), (half_twist, 0.0)] {
        let out_zero = st.step(
            &m,
            &JogInput {
                q_meas: q_so,
                echo: q_so,
                twist,
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale,
            },
        );
        assert_eq!(out_zero.status, status::OK);
        assert_eq!(out_zero.q_target, q_so, "neutral/zero speed must stay exact zero");
    }

    // 3) Never exceeds existing Cartesian cap at current speed (10%: cap = 0.009 m/s).
    let out_low_speed = st.step(
        &m,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: [0.005, 0.0, 0.0, 0.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: dt,
            speed_scale: 0.1,
        },
    );
    assert_eq!(out_low_speed.status, status::OK);
    assert_eq!(out_low_speed.limited & limited::LINEAR_CAP, 0);
    let tcp_speed_low = k::norm(&k::sub(&m.tcp_pose(&out_low_speed.q_target).p, &p0)) / dt;
    let cap_10 = m.caps.linear_mps * 0.1;
    assert!(
        tcp_speed_low <= cap_10 + 1e-4 && tcp_speed_low >= cap_10 - 5e-4,
        "10% floor must cap at current-speed Cartesian cap {cap_10:.5}, got {tcp_speed_low:.5}"
    );

    // 4) Full stick at 30% (already above floor) is unaffected.
    let mut cfg_no_db = so_cfg();
    cfg_no_db.jog_lag = Some(Box::new(JogLagPolicy {
        tau_s: vec![FEETECH_TAU_S; 5],
        dead_band_rad: Some(vec![0.0; 5]),
        feedback_age_s: Some(0.11),
    }));
    let m_no_db = make_model(&cfg_no_db);
    let full_inp = JogInput {
        q_meas: q_so,
        echo: q_so,
        twist: [m.caps.linear_mps, 0.0, 0.0, 0.0, 0.0, 0.0],
        frame: FRAME_BASE,
        mode: MODE_CARTESIAN,
        dt_s: dt,
        speed_scale: 0.3,
    };
    let out_full_db = st.step(&m, &full_inp);
    let mut st_no_db = JogState::default();
    assert!(st_no_db.reseed(&m_no_db, &q_so));
    let out_full_no_db = st_no_db.step(&m_no_db, &full_inp);
    assert_eq!(out_full_db.q_target, out_full_no_db.q_target, "full stick must be unchanged by dead-band floor");

    // 5) Floor never violates LAG_CAP, LAG_HOLD, ECHO_HOLD, or POSITION_LIMIT.
    let mut cfg_tight_lag = so_cfg();
    cfg_tight_lag.jog_lag = Some(Box::new(JogLagPolicy {
        tau_s: vec![2.5; 5], // v_lag = (0.20 - 0.03 - 0.005) / (2.5 + 0.11 + 0.04) = 0.0623 rad/s < 0.12
        dead_band_rad: Some(vec![FEETECH_DEAD_BAND_RAD; 5]),
        feedback_age_s: Some(0.11),
    }));
    let m_tight = make_model(&cfg_tight_lag);
    let mut st_tight = JogState::default();
    assert!(st_tight.reseed(&m_tight, &q_so));
    let out_lag_cap = st_tight.step(
        &m_tight,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: half_twist,
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_eq!(out_lag_cap.status, status::OK);
    assert_ne!(out_lag_cap.limited & limited::LAG_CAP, 0);
    for j in 0..m_tight.arm_dof {
        let r = (out_lag_cap.q_target[j] - q_so[j]).abs() / dt;
        assert!(r <= m_tight.v_lag[j] + 1e-9, "joint {j}: {r} > v_lag {}", m_tight.v_lag[j]);
    }

    let mut meas_hold = q_so;
    meas_hold[1] -= LAG_HOLD_FRAC * m.lead + 0.01;
    let out_hold = st.step(
        &m,
        &JogInput {
            q_meas: meas_hold,
            echo: q_so,
            twist: half_twist,
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_eq!(out_hold.status, status::OK);
    assert_ne!(out_hold.limited & limited::LAG_HOLD, 0);
    assert!(out_hold.scale < 1e-12);

    let mut echo_hold = q_so;
    echo_hold[1] -= super::ECHO_HOLD_RAD;
    let out_echo = st.step(
        &m,
        &JogInput {
            q_meas: q_so,
            echo: echo_hold,
            twist: half_twist,
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_eq!(out_echo.status, status::OK);
    assert_ne!(out_echo.limited & limited::ECHO_HOLD, 0);
    assert!(out_echo.scale < 1e-12);
}

#[test]
fn dead_band_floor_mode_joint_rate_per_joint_and_capped() {
    let m = make_model(&so_cfg());
    let q_so = [0.0, -0.45, 0.45, 0.95, 0.0, 0.0, 0.0, 0.0];
    let dt = 0.04;
    let floor_rate = FEETECH_DEAD_BAND_RAD / DEAD_BAND_BREAK_S; // 0.12 rad/s
    let mut st = JogState::default();
    assert!(st.reseed(&m, &q_so));

    // Small single-axis J4 look at 30% (0.1 * 0.3 = 0.03 rad/s < 0.12) in both frames -> raised to 0.12 rad/s, J5 exact 0.
    for frame in [FRAME_BASE, FRAME_CAMERA] {
        let out = st.step(
            &m,
            &JogInput {
                q_meas: q_so,
                echo: q_so,
                twist: [0.0, 0.0, 0.0, 0.1, 0.0, 0.0],
                frame,
                mode: MODE_JOINT_RATE,
                dt_s: dt,
                speed_scale: 0.3,
            },
        );
        assert_eq!(out.status, status::OK);
        assert_eq!(out.limited, 0);
        assert!(((out.q_target[3] - q_so[3]) / dt - floor_rate).abs() < 1e-12);
        assert_eq!(out.q_target[4], q_so[4]);
    }

    // Diagonal look: J4 small (+0.03 rad/s -> floor 0.12), J5 above floor (-0.15 rad/s -> unchanged), norm 0.192 <= 0.24.
    let out_diag = st.step(
        &m,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: [0.0, 0.0, 0.0, 0.1, -0.5, 0.0],
            frame: FRAME_CAMERA,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_eq!(out_diag.status, status::OK);
    assert!(((out_diag.q_target[3] - q_so[3]) / dt - floor_rate).abs() < 1e-12);
    assert!(((out_diag.q_target[4] - q_so[4]) / dt - (-0.15)).abs() < 1e-12);

    // Current-speed cap (FRAME_CAMERA at 10%: w_cap = 0.8 * 0.1 = 0.08 < 0.12): never exceeds w_cap.
    let out_cap_1 = st.step(
        &m,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: [0.0, 0.0, 0.0, 0.0, -0.1, 0.0],
            frame: FRAME_CAMERA,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.1,
        },
    );
    assert_eq!(out_cap_1.status, status::OK);
    assert_eq!(out_cap_1.limited & limited::ANGULAR_CAP, 0);
    assert!(((out_cap_1.q_target[4] - q_so[4]) / dt - (-0.08)).abs() < 1e-12);

    let out_cap_diag = st.step(
        &m,
        &JogInput {
            q_meas: q_so,
            echo: q_so,
            twist: [0.0, 0.0, 0.0, 0.1, -0.1, 0.0],
            frame: FRAME_CAMERA,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.1,
        },
    );
    assert_eq!(out_cap_diag.status, status::OK);
    let r3 = (out_cap_diag.q_target[3] - q_so[3]) / dt;
    let r4 = (out_cap_diag.q_target[4] - q_so[4]) / dt;
    assert!(((r3 * r3 + r4 * r4).sqrt() - 0.08).abs() < 1e-12);

    // Exact zero at neutral and at speed_scale = 0.
    for (twist, speed_scale) in [([0.0; 6], 0.3), ([0.0, 0.0, 0.0, 0.1, -0.1, 0.0], 0.0)] {
        let out_z = st.step(
            &m,
            &JogInput {
                q_meas: q_so,
                echo: q_so,
                twist,
                frame: FRAME_CAMERA,
                mode: MODE_JOINT_RATE,
                dt_s: dt,
                speed_scale,
            },
        );
        assert_eq!(out_z.status, status::OK);
        assert_eq!(out_z.q_target, q_so);
    }

    // LAG_HOLD and POSITION_LIMIT still bound MODE_JOINT_RATE with floor active.
    let mut meas_hold = q_so;
    meas_hold[3] -= LAG_HOLD_FRAC * m.lead + 0.01;
    let out_hold = st.step(
        &m,
        &JogInput {
            q_meas: meas_hold,
            echo: q_so,
            twist: [0.0, 0.0, 0.0, 0.1, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_ne!(out_hold.limited & limited::LAG_HOLD, 0);
    assert!(out_hold.scale < 1e-12);
}

#[test]
fn dm_zero_dead_band_is_unaffected_by_dead_band_floor() {
    let m = make_model(&ArmConfig::rebot_dm());
    assert_eq!(&m.dead_band_rad()[..6], &[0.0; 6]);
    let dt = 0.02;
    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));
    let p0 = m.tcp_pose(&B601_INSPECT).p;

    // Tiny Cartesian translation (0.01 * 0.3 = 0.003 m/s -> dominant joint rate << 0.12 rad/s): must NOT be boosted.
    let out_cart = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: B601_INSPECT,
            twist: [0.01, 0.0, 0.0, 0.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_eq!(out_cart.status, status::OK);
    let dp = k::sub(&m.tcp_pose(&out_cart.q_target).p, &p0);
    let want_dx = 0.01 * 0.3 * dt;
    assert!((dp[0] - want_dx).abs() < 1e-6, "DM translation must stay unboosted: got {}, want {want_dx}", dp[0]);

    // Tiny MODE_JOINT_RATE (0.05 * 0.3 = 0.015 rad/s): must NOT be boosted.
    let out_jr = st.step(
        &m,
        &JogInput {
            q_meas: B601_INSPECT,
            echo: B601_INSPECT,
            twist: [0.0, 0.0, 0.0, 0.05, -0.04, 0.0],
            frame: FRAME_CAMERA,
            mode: MODE_JOINT_RATE,
            dt_s: dt,
            speed_scale: 0.3,
        },
    );
    assert_eq!(out_jr.status, status::OK);
    assert!(((out_jr.q_target[3] - B601_INSPECT[3]) - 0.05 * 0.3 * dt).abs() < 1e-12);
    assert!(((out_jr.q_target[4] - B601_INSPECT[4]) - (-0.04 * 0.3 * dt)).abs() < 1e-12);
}
