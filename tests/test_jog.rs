//! WASM jog core (`src/jog`): step behaviour on both profiles, snapshot self-test rejection per
//! table row, and the native parity vectors the CI replays in WASM (`scripts/jog_wasm_parity.mjs`).
//! Set `ARMD_JOG_VECTORS_OUT=<file>` to write the vectors.

use armd::jog::selftest::probe_poses;
use armd::jog::snapshot::{served_period_s, JogModel, KinModelSpec, KinSnapshot};
use armd::jog::step::{status, FRAME_BASE, FRAME_CAMERA, FRAME_TOOL, MODE_CARTESIAN, MODE_JOINT_RATE};
use armd::jog::{self_test, JogInput, JogState, LiveState};
use armd::kinematics::{self as k, JointCorrection};
use armd::model::ArmConfig;
use serde_json::{json, Value};

const B601_INSPECT: [f64; 8] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0, 0.0];

fn b601() -> ArmConfig { ArmConfig::rebot_dm() }

fn so101() -> ArmConfig {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
    ArmConfig::from_profile_file(p).expect("so_arm101 profile")
}

/// B601-DM with a kinematic correction, a non-stock TCP offset and narrowed limits.
fn b601_modified() -> ArmConfig {
    let mut c = b601();
    let mut corr = [JointCorrection::default(); 6];
    corr[1].offset_rad = 0.01;
    corr[2].scale = 0.01;
    corr[3].origin_m = [0.002, -0.001, 0.0];
    c.arm_model = c.arm_model.with_correction(Some(&corr)).unwrap();
    c.tcp_offset = [0.0, 0.0, 0.04];
    c.limits[0].min_position = -1.2;
    c.limits[0].max_position = 1.3;
    c
}

fn so101_modified() -> ArmConfig {
    let mut c = so101();
    c.tcp_offset = [0.01, 0.0, 0.03];
    c.limits[1].max_position -= 0.1;
    c
}

fn snapshot(cfg: &ArmConfig) -> KinSnapshot { KinSnapshot::from_config(cfg, Vec::new(), served_period_s(cfg), Vec::new()).unwrap() }

/// Live owner state of an RT-executor-owned arm without a joint zero.
fn live(cfg: &ArmConfig) -> LiveState<'static> { LiveState { served_period_s: served_period_s(cfg), joint_zero_offsets: &[] } }

fn model(cfg: &ArmConfig) -> JogModel { JogModel::from_snapshot(&snapshot(cfg)).unwrap() }

fn start_pose(cfg: &ArmConfig) -> [f64; 8] {
    if cfg.arm_dof() == 6 {
        return B601_INSPECT;
    }
    // SO-ARM101: shoulder lifted, elbow bent, wrist level
    let mut q = [0.0; 8];
    q[..5].copy_from_slice(&[0.2, -0.4, 0.6, 0.4, 0.1]);
    q
}

fn input(q: &[f64; 8], twist: [f64; 6], frame: u8) -> JogInput {
    JogInput { q_meas: *q, echo: *q, twist, frame, mode: MODE_CARTESIAN, dt_s: 0.02, speed_scale: 1.0 }
}

#[test]
fn jog_caps_honour_speed_cap_and_jog_speed_scale_max() {
    use armd::model::SpeedCap;

    // SO-ARM101 profile: jog_speed_scale_max = 0.3 -> 0.09 m/s, 0.3 rad/s.
    let so_snap = snapshot(&so101());
    assert!((so_snap.caps.linear_mps - 0.09).abs() < 1e-12, "{:?}", so_snap.caps);
    assert!((so_snap.caps.angular_rps - 0.3).abs() < 1e-12, "{:?}", so_snap.caps);

    // B601-DM built-in and kit profile: unchanged defaults 0.30 m/s, 1.0 rad/s, view.wmax 0.8 rad/s, cart.wmax 1.5 rad/s.
    let dm_builtin = snapshot(&b601());
    assert!((dm_builtin.caps.linear_mps - 0.30).abs() < 1e-12, "{:?}", dm_builtin.caps);
    assert!((dm_builtin.caps.angular_rps - 1.0).abs() < 1e-12, "{:?}", dm_builtin.caps);
    assert!((dm_builtin.caps.view_wmax_rps - 0.8).abs() < 1e-12, "{:?}", dm_builtin.caps);
    assert!((dm_builtin.caps.look_wmax_base_rps - 1.5).abs() < 1e-12, "{:?}", dm_builtin.caps);
    let dm_file = ArmConfig::from_profile_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/profile/rebot-b601dm.json"
    ))
    .unwrap();
    let dm_file_snap = snapshot(&dm_file);
    assert!((dm_file_snap.caps.linear_mps - 0.30).abs() < 1e-12, "{:?}", dm_file_snap.caps);
    assert!((dm_file_snap.caps.angular_rps - 1.0).abs() < 1e-12, "{:?}", dm_file_snap.caps);
    assert!((dm_file_snap.caps.view_wmax_rps - 0.8).abs() < 1e-12, "{:?}", dm_file_snap.caps);
    assert!((dm_file_snap.caps.look_wmax_base_rps - 1.5).abs() < 1e-12, "{:?}", dm_file_snap.caps);
    assert!((so_snap.caps.look_wmax_base_rps - 1.5).abs() < 1e-12, "{:?}", so_snap.caps);
    // Custom jog.view.wmax and jog.cart.wmax override defaults up to 3.0 rad/s; out-of-range values fail closed.
    for ok_w in [0.65, 3.0] {
        let mut custom_w = b601();
        custom_w.jog = Some(armd::jog::JogProfileConfig {
            view: armd::jog::JogViewConfig { wmax: ok_w },
            cart: armd::jog::JogCartConfig { wmax: ok_w },
            ..Default::default()
        });
        custom_w.validate().unwrap();
        let s = snapshot(&custom_w);
        assert!((s.caps.view_wmax_rps - ok_w).abs() < 1e-12);
        assert!((s.caps.look_wmax_base_rps - ok_w).abs() < 1e-12);
    }
    for bad in [0.0, -0.5, 3.01, 12.0, f64::NAN, f64::INFINITY] {
        let mut c = b601();
        c.jog = Some(armd::jog::JogProfileConfig {
            view: armd::jog::JogViewConfig { wmax: bad },
            ..Default::default()
        });
        let err = c.validate().expect_err(&format!("validate view.wmax={bad:?}"));
        assert!(err.contains("jog.view.wmax") && err.contains("3.0"), "unexpected error: {err}");
        let snap_err = KinSnapshot::from_config(&c, Vec::new(), served_period_s(&c), Vec::new())
            .expect_err(&format!("from_config view.wmax={bad:?}"));
        assert!(snap_err.contains("jog.view.wmax") && snap_err.contains("3.0"), "unexpected error: {snap_err}");

        let mut cb = b601();
        cb.jog = Some(armd::jog::JogProfileConfig {
            cart: armd::jog::JogCartConfig { wmax: bad },
            ..Default::default()
        });
        let err_b = cb.validate().expect_err(&format!("validate cart.wmax={bad:?}"));
        assert!(err_b.contains("jog.cart.wmax") && err_b.contains("3.0"), "unexpected error: {err_b}");
        let snap_err_b = KinSnapshot::from_config(&cb, Vec::new(), served_period_s(&cb), Vec::new())
            .expect_err(&format!("from_config cart.wmax={bad:?}"));
        assert!(snap_err_b.contains("jog.cart.wmax") && snap_err_b.contains("3.0"), "unexpected error: {snap_err_b}");
    }
    let mut bad_snap = snapshot(&b601());
    bad_snap.caps.view_wmax_rps = 3.01;
    let model_err = JogModel::from_snapshot(&bad_snap).expect_err("from_snapshot must reject view_wmax_rps > 3.0");
    assert!(model_err.contains("view_wmax_rps") && model_err.contains("3.0"), "unexpected error: {model_err}");
    let mut bad_base_snap = snapshot(&b601());
    bad_base_snap.caps.look_wmax_base_rps = 3.01;
    let model_err_b = JogModel::from_snapshot(&bad_base_snap).expect_err("from_snapshot must reject look_wmax_base_rps > 3.0");
    assert!(model_err_b.contains("look_wmax_base_rps") && model_err_b.contains("3.0"), "unexpected error: {model_err_b}");
    bad_base_snap.caps.look_wmax_base_rps = 0.0;
    assert!(JogModel::from_snapshot(&bad_base_snap).is_err(), "from_snapshot must reject look_wmax_base_rps <= 0");

    // speed_cap below default combines with jog_speed_scale_max via min(default, speed_cap) * scale.
    let mut cfg = b601();
    cfg.speed_cap = Some(SpeedCap { linear_mps: Some(0.20), angular_rps: Some(0.60), joint_velocity_scale: None });
    let s1 = snapshot(&cfg);
    assert!((s1.caps.linear_mps - f64::from(0.20f32)).abs() < 1e-12, "{:?}", s1.caps);
    assert!((s1.caps.angular_rps - f64::from(0.60f32)).abs() < 1e-12, "{:?}", s1.caps);
    cfg.jog_speed_scale_max = Some(0.5);
    let s2 = snapshot(&cfg);
    assert!((s2.caps.linear_mps - f64::from(0.20f32) * 0.5).abs() < 1e-12, "{:?}", s2.caps);
    assert!((s2.caps.angular_rps - f64::from(0.60f32) * 0.5).abs() < 1e-12, "{:?}", s2.caps);

    // speed_cap above default does not raise jog caps above the defaults.
    let mut high = b601();
    high.speed_cap = Some(SpeedCap { linear_mps: Some(0.50), angular_rps: Some(2.0), joint_velocity_scale: None });
    high.jog_speed_scale_max = Some(0.5);
    let s3 = snapshot(&high);
    assert!((s3.caps.linear_mps - 0.15).abs() < 1e-12, "{:?}", s3.caps);
    assert!((s3.caps.angular_rps - 0.50).abs() < 1e-12, "{:?}", s3.caps);

    // Invalid jog_speed_scale_max or non-finite/non-positive speed_cap fails closed in from_config.
    for bad in [0.0, -0.2, 1.5, f64::NAN, f64::INFINITY] {
        let mut c = b601();
        c.jog_speed_scale_max = Some(bad);
        assert!(KinSnapshot::from_config(&c, Vec::new(), served_period_s(&c), Vec::new()).is_err(), "scale={bad:?}");
    }
    for bad in [0.0f32, -0.1, f32::NAN, f32::INFINITY] {
        let mut c = b601();
        c.speed_cap = Some(SpeedCap { linear_mps: Some(bad), ..Default::default() });
        assert!(KinSnapshot::from_config(&c, Vec::new(), served_period_s(&c), Vec::new()).is_err(), "linear={bad:?}");
    }
}

#[test]
fn self_test_passes_on_both_profiles_with_modifications() {
    for cfg in [b601(), so101(), b601_modified(), so101_modified()] {
        let s = snapshot(&cfg);
        self_test(&cfg, &s, &live(&cfg)).unwrap_or_else(|e| panic!("{e:?}"));
    }
}

#[test]
fn self_test_rejects_each_altered_row() {
    type Alter = fn(&mut KinSnapshot);
    // 0: both models, 1: built-in only, 2: URDF chain only (a built-in geometry change is a
    // joint-map or correction change, caught by those rows first)
    let rows: &[(&str, Alter, u8)] = &[
        ("tcp_position", |s| if let KinModelSpec::Chain { geometry } = &mut s.model { geometry.joints[1].pre_p[0] += 1e-6 }, 2),
        ("tcp_rotation", |s| if let KinModelSpec::Chain { geometry } = &mut s.model {
            // about the TCP offset direction (so101_modified: [0.01, 0, 0.03]): the TCP stays put
            geometry.tip_rot = k::mat_mul(&geometry.tip_rot, &k::axis_r(&k::unit(&[0.01, 0.0, 0.03]), 1e-6));
        }, 2),
        ("correction", |s| if let KinModelSpec::Builtin { correction: Some(c), .. } = &mut s.model { c[2].scale += 1e-6 }, 1),
        // a rotated mount: only the camera-rotation probes see it before the element check
        ("camera_rotation", |s| s.r_end_cam = k::mat_mul(&s.r_end_cam, &k::axis_r(&[1.0, 0.0, 0.0], 1e-6)), 0),
        // below the rotation tolerance, above the element tolerance
        ("r_end_cam", |s| s.r_end_cam[0][1] += 1e-11, 0),
        ("joint_zero", |s| s.joint_zero_offsets = vec![0.01; s.dof], 0),
        ("joint_mapping", |s| s.joint_names.swap(0, 1), 0),
        ("joint_mapping", |s| s.gripper_index = None, 0),
        ("correction", |s| if let KinModelSpec::Builtin { correction, .. } = &mut s.model { *correction = None; }, 1),
        ("tcp_offset", |s| s.tcp_offset[2] += 1e-9, 0),
        ("position_limits", |s| s.position_limits[2][1] = f32::from_bits(s.position_limits[2][1].to_bits() - 1), 0),
        ("servo_velocity_limits", |s| s.servo_max_velocity[0] *= 0.5, 0),
        ("servo_max_lead_rad", |s| {
            s.servo_max_lead_rad *= 1.5;
            let lead = f64::from(s.servo_max_lead_rad);
            for j in 0..s.arm_dof {
                s.jog_lag.max_velocity[j] = armd::jog::lag::derive_joint_lag_cap(
                    s.jog_lag.tau_s[j], s.jog_lag.dead_band_rad[j],
                    s.jog_lag.feedback_age_s, s.jog_lag.period_s, lead,
                ).unwrap();
            }
        }, 0),
        ("served_period", |s| s.served_period_s = 0.025, 0),
        ("caps", |s| s.caps.linear_mps *= 0.5, 0),
        ("caps", |s| s.caps.view_wmax_rps *= 0.5, 0),
        ("caps", |s| s.caps.look_wmax_base_rps *= 0.5, 0),
        ("jog_lag", |s| {
            s.jog_lag.tau_s[0] = 0.5;
            s.jog_lag.max_velocity[0] = armd::jog::lag::derive_joint_lag_cap(
                s.jog_lag.tau_s[0], s.jog_lag.dead_band_rad[0],
                s.jog_lag.feedback_age_s, s.jog_lag.period_s, f64::from(s.servo_max_lead_rad),
            ).unwrap();
        }, 0),
        ("servo_velocity_limits", |s| s.servo_max_velocity[1] = f32::from_bits(s.servo_max_velocity[1].to_bits() + 1), 0),
        ("floor", |s| s.jog_floor_margin_m += 0.002, 0),
        ("floor", |s| s.workspace.as_mut().unwrap().floor_z_m += 0.01, 0),
        ("floor", |s| s.workspace.as_mut().unwrap().check_points_end_m[0][2] -= 0.005, 0),
    ];
    for cfg in [b601_modified(), so101_modified()] {
        let is_builtin = cfg.arm_model.chain().is_none();
        for (check, alter, only) in rows {
            if (*only == 1 && !is_builtin) || (*only == 2 && is_builtin) {
                continue;
            }
            let mut s = snapshot(&cfg);
            alter(&mut s);
            let err = self_test(&cfg, &s, &live(&cfg)).expect_err(check);
            assert_eq!(err.check, *check, "{err:?}");
        }
        // a structurally broken snapshot fails at the rebuild
        let mut s = snapshot(&cfg);
        s.arm_joints.reverse();
        assert_eq!(self_test(&cfg, &s, &live(&cfg)).unwrap_err().check, "rebuild");
    }
}

#[test]
fn self_test_compares_with_the_live_reference_period() {
    // SO-ARM101 (Feetech): the snapshot expects the 40 ms grid; a reference path that serves
    // at servo_dt (no release schedule) fails the row, as does one not seen yet (NaN)
    let cfg = so101();
    let s = snapshot(&cfg);
    assert_eq!(s.served_period_s, 0.040);
    for live_period in [0.020, f64::NAN] {
        let l = LiveState { served_period_s: live_period, joint_zero_offsets: &[] };
        assert_eq!(self_test(&cfg, &s, &l).unwrap_err().check, "served_period");
    }
    self_test(&cfg, &s, &LiveState { served_period_s: 0.040, joint_zero_offsets: &[] }).unwrap();
}

#[test]
fn non_finite_seed_is_not_stored_and_outputs_stay_finite() {
    let cfg = b601();
    let m = model(&cfg);
    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));
    let mut bad = B601_INSPECT;
    bad[2] = f64::NAN;
    assert!(!st.reseed(&m, &bad));
    assert!(!st.seeded());
    let out = st.step(&m, &input(&B601_INSPECT, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE));
    assert_eq!(out.status, status::INVALID_INPUT);
    assert!(out.q_target.iter().chain(out.tcp.iter()).all(|v| v.is_finite()), "{out:?}");
    assert_eq!(out.q_target, B601_INSPECT, "the previous committed target is kept");
    let mut far = B601_INSPECT;
    far[0] = 50.0;
    assert!(!st.reseed(&m, &far));
}

#[test]
fn translation_moves_along_the_twist_on_both_profiles() {
    for cfg in [b601(), so101()] {
        let m = model(&cfg);
        let mut st = JogState::default();
        let q0 = start_pose(&cfg);
        st.reseed(&m, &q0);
        let p0 = m.tcp_pose(&q0).p;
        let r0 = m.tcp_pose(&q0).r;
        let mut q = q0;
        for _ in 0..25 {
            let out = st.step(&m, &input(&q, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE));
            assert!(out.status == status::OK || out.status == status::SINGULAR, "status {} arm_dof {}", out.status, cfg.arm_dof());
            st.commit();
            q = out.q_target;
        }
        let p1 = m.tcp_pose(&q).p;
        let d = k::sub(&p1, &p0);
        // 25 steps × 0.02 s × 0.05 m/s = 25 mm along x
        assert!((d[0] - 0.025).abs() < 0.0025, "dx {} arm_dof {}", d[0], cfg.arm_dof());
        assert!(d[1].abs() < 1e-3 && d[2].abs() < 1e-3, "lateral {d:?}");
        if cfg.arm_dof() == 6 {
            assert!(k::angle_between(&r0, &m.tcp_pose(&q).r) < 0.2f64.to_radians() * 2.0);
        }
    }
}

#[test]
fn rotation_only_keeps_the_tcp_in_place() {
    for (cfg, frame) in [(b601(), FRAME_TOOL), (b601(), FRAME_CAMERA), (so101(), FRAME_TOOL)] {
        let m = model(&cfg);
        let mut st = JogState::default();
        let q0 = start_pose(&cfg);
        st.reseed(&m, &q0);
        let p0 = m.tcp_pose(&q0).p;
        let mut q = q0;
        let mut moved = 0;
        for _ in 0..10 {
            let out = st.step(&m, &input(&q, [0.0, 0.0, 0.0, 0.0, 0.3, 0.0], frame));
            if out.status == status::OK || out.status == status::SINGULAR {
                moved += 1;
                st.commit();
                q = out.q_target;
            }
        }
        assert!(moved > 0, "no rotation step accepted (arm_dof {})", cfg.arm_dof());
        assert!(k::norm(&k::sub(&m.tcp_pose(&q).p, &p0)) < 3e-3);
    }
}

#[test]
fn zero_twist_keeps_q_ref_and_degenerate_input_is_finite() {
    let cfg = b601();
    let m = model(&cfg);
    let mut st = JogState::default();
    // unseeded
    let out = st.step(&m, &input(&B601_INSPECT, [0.1; 6], FRAME_BASE));
    assert_eq!(out.status, status::INVALID_INPUT);
    st.reseed(&m, &B601_INSPECT);
    let out = st.step(&m, &input(&B601_INSPECT, [0.0; 6], FRAME_BASE));
    assert_eq!(out.status, status::OK);
    assert_eq!(out.q_target, B601_INSPECT);
    for bad in [
        JogInput { twist: [f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0], ..input(&B601_INSPECT, [0.0; 6], 0) },
        JogInput { dt_s: 0.0, ..input(&B601_INSPECT, [0.1, 0.0, 0.0, 0.0, 0.0, 0.0], 0) },
        JogInput { speed_scale: 2.0, ..input(&B601_INSPECT, [0.1, 0.0, 0.0, 0.0, 0.0, 0.0], 0) },
        JogInput { frame: 9, ..input(&B601_INSPECT, [0.1, 0.0, 0.0, 0.0, 0.0, 0.0], 0) },
        JogInput { q_meas: [f64::INFINITY; 8], ..input(&B601_INSPECT, [0.1, 0.0, 0.0, 0.0, 0.0, 0.0], 0) },
    ] {
        let out = st.step(&m, &bad);
        assert_eq!(out.status, status::INVALID_INPUT);
        assert_eq!(out.q_target, B601_INSPECT);
        assert!(out.tcp.iter().all(|v| v.is_finite()));
    }
    // a singular, stretched pose with a huge twist: finite output, never NaN
    let mut q = [0.0; 8];
    st.reseed(&m, &q);
    let out = st.step(&m, &input(&q, [1e3, -1e3, 1e3, 1e3, 1e3, -1e3], FRAME_TOOL));
    assert!(out.q_target.iter().chain(out.tcp.iter()).all(|v| v.is_finite()));
    q = out.q_target;
    assert!(q.iter().all(|v| v.is_finite()));
}

#[test]
fn velocity_cap_lag_cap_and_hard_hold_limit_the_step() {
    let cfg = b601();
    let m = model(&cfg);
    let mut st = JogState::default();
    st.reseed(&m, &B601_INSPECT);
    // lag at 102 % of the lead in the direction of motion: unfiltered hard hold (LAG_HOLD) stops the step
    let lead = f64::from(cfg.servo_max_lead_rad);
    let out = st.step(&m, &input(&B601_INSPECT, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE));
    let dq0: Vec<f64> = (0..6).map(|i| out.q_target[i] - B601_INSPECT[i]).collect();
    let j = (0..6).max_by(|a, b| dq0[*a].abs().total_cmp(&dq0[*b].abs())).unwrap();
    // lag at 95 % of the lead in the direction of motion: below L, must NOT trigger LAG_HOLD
    let mut meas_95 = B601_INSPECT;
    meas_95[j] -= dq0[j].signum() * 0.95 * lead;
    let out_95 = st.step(&m, &JogInput { q_meas: meas_95, ..input(&B601_INSPECT, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE) });
    assert_eq!(out_95.limited & armd::jog::step::limited::LAG_HOLD, 0, "0.95*L must not trigger LAG_HOLD: {out_95:?}");
    assert!(out_95.scale > 0.5, "0.95*L must advance freely, got scale {}", out_95.scale);
    let mut meas = B601_INSPECT;
    meas[j] -= dq0[j].signum() * 1.02 * lead;
    let out = st.step(&m, &JogInput { q_meas: meas, ..input(&B601_INSPECT, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE) });
    assert_ne!(out.limited & armd::jog::step::limited::LAG_HOLD, 0);
    assert!(out.scale < 1e-9, "scale {}", out.scale);
    // fast lateral twist: lag-model speed cap (LAG_CAP) binds before servo_max_velocity
    let out = st.step(&m, &input(&B601_INSPECT, [0.0, 0.18, 0.0, 0.0, 0.0, 0.0], FRAME_BASE));
    assert_ne!(out.limited & armd::jog::step::limited::LAG_CAP, 0);
    assert_eq!(out.limited & armd::jog::step::limited::LAG_HOLD, 0);
    // echo 0.30 rad behind in the direction of motion: held
    let mut echo = B601_INSPECT;
    echo[j] -= dq0[j].signum() * 0.30;
    let out = st.step(&m, &JogInput { echo, ..input(&B601_INSPECT, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE) });
    assert_ne!(out.limited & armd::jog::step::limited::ECHO_HOLD, 0);
    assert!(out.scale < 1e-9);
    // fast twist: capped by the linear cap and the joint speed caps
    let out = st.step(&m, &input(&B601_INSPECT, [5.0, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE));
    assert_ne!(out.limited & armd::jog::step::limited::LINEAR_CAP, 0);
    for i in 0..6 {
        assert!((out.q_target[i] - B601_INSPECT[i]).abs() <= m.served_period_s() * 1.5 * 10.0);
    }
}

#[test]
fn joint_limit_stop_preserves_direction_and_sets_position_limit() {
    use armd::jog::step::limited;

    // 1) FRAME_CAMERA (full 6-DOF orientation hold): J1 pinned at upper limit -> sideways move
    //    (-x_cam = base +Y) scales uniformly to 0, passes residual, and reports POSITION_LIMIT | J1.
    let mut cfg = b601();
    cfg.limits[0].min_position = -0.001;
    cfg.limits[0].max_position = 0.0;
    let m = model(&cfg);
    let mut st = JogState::default();
    st.reseed(&m, &B601_INSPECT);
    let out = st.step(&m, &input(&B601_INSPECT, [-0.1, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_CAMERA));
    assert_eq!(out.status, status::OK, "{out:?}");
    assert_eq!(out.scale, 0.0);
    assert_eq!(out.limited, limited::POSITION_LIMIT | (1 << 0));
    assert_eq!(out.q_target, B601_INSPECT);

    // Moving away from the pinned upper limit (+x_cam = base -Y) works immediately.
    let out_away = st.step(&m, &input(&B601_INSPECT, [0.1, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_CAMERA));
    assert_eq!(out_away.status, status::OK, "{out_away:?}");
    assert_eq!(out_away.limited & limited::POSITION_LIMIT, 0);
    assert!(out_away.q_target[0] < 0.0);

    // 2) FRAME_BASE (6-DOF free yaw): J1 and J5 both pinned -> sideways move (+Y) stops cleanly
    //    with POSITION_LIMIT | J1 rather than status::REFUSED.
    cfg.limits[4].min_position = 0.0;
    cfg.limits[4].max_position = 0.001;
    let m_base = model(&cfg);
    st.reseed(&m_base, &B601_INSPECT);
    let out = st.step(&m_base, &input(&B601_INSPECT, [0.0, 0.1, 0.0, 0.0, 0.0, 0.0], FRAME_BASE));
    assert_eq!(out.status, status::OK, "{out:?}");
    assert_eq!(out.scale, 0.0);
    assert_ne!(out.limited & limited::POSITION_LIMIT, 0);
    assert_ne!(out.limited & (1 << 0), 0);
    assert_eq!(out.q_target, B601_INSPECT);
}

#[test]
fn so_arm101_extended_pose_pitch_refuses_on_rot_only_drift_while_regular_poses_pass() {
    // Exercise the rot-only drift guard at ±0.5 / ±1.0 rad/s without the SO profile's
    // jog_speed_scale_max (0.3) or lag-model cap scaling those inputs down.
    let mut uncapped = so101();
    uncapped.jog_speed_scale_max = Some(1.0);
    uncapped.jog_lag = Some(Box::new(armd::jog::JogLagPolicy { tau_s: vec![0.0; 5], dead_band_rad: None, feedback_age_s: None }));
    let m = model(&uncapped);
    let q_ext = [0.0, 0.809, -0.937, 0.921, 0.0, 0.0, 0.0, 0.0];
    let reach = k::norm(&m.tcp_pose(&q_ext).p);
    assert!(reach > 0.40, "expected reach > 0.40 m, got {reach}");

    let mut st = JogState::default();
    for dt_s in [0.04, 0.02] {
        for wy in [-0.5, 0.5, -1.0, 1.0] {
            assert!(st.reseed(&m, &q_ext));
            let inp = JogInput {
                dt_s,
                ..input(&q_ext, [0.0, 0.0, 0.0, 0.0, wy, 0.0], FRAME_BASE)
            };
            let out = st.step(&m, &inp);
            assert_eq!(out.status, status::REFUSED, "dt={dt_s} wy={wy}: {out:?}");
            assert_eq!(st.q_cand(), st.q_ref());
        }
        for wy in [-0.1, 0.1] {
            assert!(st.reseed(&m, &q_ext));
            let inp = JogInput {
                dt_s,
                ..input(&q_ext, [0.0, 0.0, 0.0, 0.0, wy, 0.0], FRAME_BASE)
            };
            let out = st.step(&m, &inp);
            assert_eq!(out.status, status::SINGULAR, "dt={dt_s} wy={wy}: {out:?}");
            assert!(out.residual <= 0.3e-3, "dt={dt_s} wy={wy}: residual={}", out.residual);
        }
    }

    // With the stock SO profile (0.3 rad/s cap + Feetech LAG_CAP), 40 ms steps at full angular cap
    // stay within the 0.3 mm rot-only drift guard (either scaled by LAG_CAP with residual <= 0.3 mm
    // or refused without advancing q_cand).
    let m_capped = model(&so101());
    for wy in [-0.3, 0.3] {
        assert!(st.reseed(&m_capped, &q_ext));
        let inp = JogInput {
            dt_s: 0.04,
            ..input(&q_ext, [0.0, 0.0, 0.0, 0.0, wy, 0.0], FRAME_BASE)
        };
        let out = st.step(&m_capped, &inp);
        if out.status == status::REFUSED {
            assert_eq!(st.q_cand(), st.q_ref());
        } else {
            assert!(out.limited & armd::jog::step::limited::LAG_CAP != 0, "capped dt=0.04 wy={wy}: {out:?}");
            assert!(out.residual <= 0.3e-3, "capped dt=0.04 wy={wy}: residual={}", out.residual);
        }
    }

    let home = [0.0, -0.2, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0];
    let inspect = [0.0, -0.45, 0.45, 0.95, 0.0, 0.0, 0.0, 0.0];
    for (name, q) in [("home", home), ("inspect", inspect)] {
        for dt_s in [0.02, 0.04] {
            for wy in [-0.1, 0.1, -0.3, 0.3] {
                assert!(st.reseed(&m_capped, &q));
                let inp = JogInput {
                    dt_s,
                    ..input(&q, [0.0, 0.0, 0.0, 0.0, wy, 0.0], FRAME_BASE)
                };
                let out = st.step(&m_capped, &inp);
                assert_eq!(out.status, status::OK, "{name} dt={dt_s} wy={wy}: {out:?}");
                assert!(out.residual < 1e-4, "{name} dt={dt_s} wy={wy}: residual={}", out.residual);
            }
        }
    }
}

fn lcg(seed: &mut u64) -> f64 {
    *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    ((*seed >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
}

/// Native vectors: per profile the snapshot JSON, FK probes and step sequences with every output.
fn parity_vectors() -> Value {
    let mut profiles = Vec::new();
    // the last profile lifts the caps and lowers σ0 so the stretched seed makes solver steps
    // above BRANCH_RAD (a BRANCH vector); the floor profiles place a calibrated table just below
    // the start pose so native/WASM parity covers FLOOR clamping, lateral sliding, and upward escape.
    let mut b601_floor = b601();
    b601_floor.workspace.as_mut().unwrap().floor_z_m = 0.095;
    let mut so101_floor = so101();
    so101_floor.workspace.as_mut().unwrap().floor_z_m = 0.090;
    for (name, cfg, fast) in [("b601_dm", b601_modified(), false), ("so_arm101", so101_modified(), false),
        ("b601_dm_stock", b601(), false), ("so_arm101_stock", so101(), false),
        ("b601_dm_floor", b601_floor, false), ("so_arm101_floor", so101_floor, false),
        ("b601_dm_branch", b601(), true)] {
        let mut snap = snapshot(&cfg);
        if fast {
            snap.caps.linear_mps = 3.0;
            snap.tuning.sigma0 = 1e-9;
        }
        let snap_json = serde_json::to_string(&snap).unwrap();
        let (_, m) = JogModel::from_json(&snap_json).unwrap();
        let fk: Vec<Value> = probe_poses(&cfg).iter().map(|q| {
            let t = m.tcp_pose(q);
            json!({"q": q, "p": t.p, "r": t.r})
        }).collect();
        let mut seqs = Vec::new();
        let mut seed = 0x5eed_u64 ^ (cfg.arm_dof() as u64);
        let mut starts = vec![start_pose(&cfg)];
        starts.extend(probe_poses(&cfg).into_iter().skip(2).take(3));
        // near the stretched singular pose: large solver steps, refused as BRANCH
        let mut stretched = [0.0; 8];
        stretched[1] = 1e-3;
        starts.push(stretched);
        // near J5 upper limit: exercises A4 speed taper inside 0.10 rad, stop on limit, and escape
        let mut near_j5 = start_pose(&cfg);
        near_j5[4] = f64::from(cfg.limits[4].max_position) - 0.012;
        starts.push(near_j5);
        for (start_idx, q0) in starts.into_iter().enumerate() {
            let is_near_j5 = !fast && start_idx == 5;
            let mut st = JogState::default();
            st.reseed(&m, &q0);
            let mut q = q0;
            let mut steps = Vec::new();
            for i in 0..40 {
                let lin = if fast { 3.0 } else { 0.08 };
                let mut twist: [f64; 6] = std::array::from_fn(|a| if a < 3 { lin * lcg(&mut seed) } else { 0.6 * lcg(&mut seed) });
                let mut frame = (i % 3) as u8;
                let mut mode = MODE_CARTESIAN;
                let mut meas = q;
                meas[0] += 0.002 * lcg(&mut seed);
                // Deterministically exercise LAG_CAP, reversal unwind (toward q_meas), LAG_HOLD
                // (both moving away at >= L and crossing q_meas), and MODE_JOINT_RATE (J4/J5 look)
                // in the parity vectors.
                if is_near_j5 {
                    // Deterministically exercise A4 joint-limit taper, hard stop (POSITION_LIMIT | J5),
                    // and immediate escape in MODE_JOINT_RATE.
                    mode = MODE_JOINT_RATE;
                    frame = FRAME_BASE;
                    twist = if i < 32 {
                        [0.0, 0.0, 0.0, 0.0, 0.8, 0.0]
                    } else {
                        [0.0, 0.0, 0.0, 0.0, -0.8, 0.0]
                    };
                } else if !fast && i == 10 {
                    frame = FRAME_BASE;
                    twist = [0.0, 0.25, 0.0, 0.0, 0.0, 0.0];
                } else if !fast && i == 11 {
                    frame = FRAME_BASE;
                    twist = [0.0, -0.25, 0.0, 0.0, 0.0, 0.0];
                    meas[0] = q[0] - 0.15; // opposite-sign lag unwind
                } else if !fast && (12..16).contains(&i) {
                    frame = FRAME_BASE;
                    twist = [0.0, 0.20, 0.0, 0.0, 0.0, 0.0];
                    meas[0] = q[0] - 0.205; // >= L moving away -> LAG_HOLD
                    meas[1] = q[1] - 0.205;
                } else if !fast && (16..22).contains(&i) {
                    mode = MODE_JOINT_RATE;
                    match i {
                        // View-frame look (FRAME_CAMERA): capped at view_wmax_rps (0.8 rad/s).
                        16 => {
                            frame = FRAME_CAMERA;
                            twist = [0.0, 0.0, 0.0, -0.8, 0.0, 0.0];
                        }
                        17 => {
                            frame = FRAME_CAMERA;
                            twist = [0.0, 0.0, 0.0, 0.0, 1.4, 0.0]; // > view_wmax_rps -> ANGULAR_CAP
                        }
                        // Base-frame look (FRAME_BASE): capped at look_wmax_base_rps (1.5 rad/s).
                        18 => {
                            frame = FRAME_BASE;
                            twist = [0.0, 0.0, 0.0, 0.0, 1.4, 0.0]; // > view_wmax_rps, <= look_wmax_base_rps -> uncapped
                        }
                        19 => {
                            frame = FRAME_BASE;
                            twist = [0.0, 0.0, 0.0, -2.0, 0.0, 0.0]; // > look_wmax_base_rps -> ANGULAR_CAP
                        }
                        20 => {
                            frame = FRAME_CAMERA;
                            twist = [0.0, 0.0, 0.0, 0.6, -0.6, 0.0];
                        }
                        _ => {
                            frame = FRAME_BASE;
                            twist = [0.0; 6];
                        }
                    }
                } else if !fast && (22..26).contains(&i) {
                    // Deterministically exercise the dead-band floor on SO (dead_band_rad = 0.03)
                    // and zero-dead-band pass-through on DM, for both Cartesian translation and
                    // MODE_JOINT_RATE (including cap-clamped low speed_scale and neutral zero).
                    match i {
                        22 => {
                            frame = FRAME_BASE;
                            twist = [0.025, 0.0, 0.0, 0.0, 0.0, 0.0];
                        }
                        23 => {
                            frame = FRAME_BASE;
                            twist = [0.005, 0.0, 0.0, 0.0, 0.0, 0.0];
                        }
                        24 => {
                            mode = MODE_JOINT_RATE;
                            frame = FRAME_CAMERA;
                            twist = [0.0, 0.0, 0.0, 0.1, -0.05, 0.0];
                        }
                        _ => {
                            mode = MODE_JOINT_RATE;
                            frame = FRAME_BASE;
                            twist = [0.0, 0.0, 0.0, 0.0, 0.1, 0.0];
                        }
                    }
                } else if name.ends_with("_floor") && (26..36).contains(&i) {
                    // Deterministically exercise FLOOR downward clamp, diagonal slide, lateral slide,
                    // upward escape, and MODE_JOINT_RATE wrist pitch floor bisection.
                    frame = FRAME_BASE;
                    match i {
                        26..=31 => twist = [0.0, 0.0, -0.25, 0.0, 0.0, 0.0],
                        32..=33 => twist = [0.0, 0.08, -0.10, 0.0, 0.0, 0.0],
                        34 => twist = [0.0, 0.08, 0.0, 0.0, 0.0, 0.0],
                        _ => twist = [0.0, 0.0, 0.12, 0.0, 0.0, 0.0],
                    }
                }
                let speed_scale = if !fast && (22..26).contains(&i) {
                    if i == 23 { 0.1 } else { 0.3 }
                } else {
                    0.5 + 0.5 * lcg(&mut seed).abs()
                };
                let inp = JogInput { q_meas: meas, echo: q, twist, frame, mode, dt_s: 0.02 + 0.01 * lcg(&mut seed).abs(), speed_scale };
                let out = st.step(&m, &inp);
                let commit = out.status == status::OK || out.status == status::SINGULAR;
                if commit {
                    st.commit();
                    q = out.q_target;
                }
                steps.push(json!({
                    "q_meas": inp.q_meas, "echo": inp.echo, "twist": inp.twist, "frame": inp.frame,
                    "mode": inp.mode, "dt_s": inp.dt_s, "speed_scale": inp.speed_scale,
                    "q_target": out.q_target, "tcp": out.tcp, "status": out.status, "limited": out.limited,
                    "scale": out.scale, "lag": out.lag, "residual": out.residual, "commit": commit,
                }));
            }
            seqs.push(json!({"seed": q0, "steps": steps}));
        }
        profiles.push(json!({"name": name, "arm_dof": cfg.arm_dof(), "snapshot": snap_json, "fk": fk, "sequences": seqs}));
    }
    json!({"kin_abi": armd::jog::KIN_ABI, "profiles": profiles})
}

#[test]
fn self_test_accepts_json_roundtrip_one_ulp_lag_cap() {
    // R2 edge case: tau_s = 0.017 (and other decimal overrides) can produce a derived cap whose
    // serde_json decimal round-trip differs by 1 ULP; self_test must compare with tolerance.
    let mut cfg = b601();
    cfg.jog_lag = Some(Box::new(armd::jog::JogLagPolicy {
        tau_s: vec![0.017, 0.70, 0.70, 0.185, 0.185, 0.185],
        dead_band_rad: None,
        feedback_age_s: None,
    }));
    cfg.validate().unwrap();
    let mut snap = snapshot(&cfg);
    self_test(&cfg, &snap, &live(&cfg)).expect("JSON roundtrip must pass self_test");
    // Explicit 1-ULP shift on max_velocity[0] still passes self_test.
    let v0 = snap.jog_lag.max_velocity[0].unwrap();
    snap.jog_lag.max_velocity[0] = Some(f64::from_bits(v0.to_bits() - 1));
    self_test(&cfg, &snap, &live(&cfg)).expect("1-ULP shift must pass self_test");
    // Over-tolerance shift on max_velocity[0] must be rejected (rebuild validates derived cap).
    let mut bad_v = snap.clone();
    bad_v.jog_lag.max_velocity[0] = Some(v0 + 2e-12 * v0.abs().max(1.0));
    assert_eq!(
        self_test(&cfg, &bad_v, &live(&cfg)).expect_err("over-tolerance max_velocity must fail").check,
        "rebuild"
    );
    // Over-tolerance shift on tau_s[0] with consistent derived cap must be rejected by jog_lag check.
    let mut bad_tau = snapshot(&cfg);
    bad_tau.jog_lag.tau_s[0] += 2e-12;
    bad_tau.jog_lag.max_velocity[0] = armd::jog::lag::derive_joint_lag_cap(
        bad_tau.jog_lag.tau_s[0],
        bad_tau.jog_lag.dead_band_rad[0],
        bad_tau.jog_lag.feedback_age_s,
        bad_tau.jog_lag.period_s,
        f64::from(bad_tau.servo_max_lead_rad),
    )
    .unwrap();
    assert_eq!(
        self_test(&cfg, &bad_tau, &live(&cfg)).expect_err("over-tolerance tau_s must fail").check,
        "jog_lag"
    );
}

#[test]
fn parity_vectors_are_deterministic_and_exercise_statuses() {
    let a = parity_vectors();
    let b = parity_vectors();
    assert_eq!(a, b);
    let mut seen = std::collections::BTreeSet::new();
    let mut seen_jr_frames = std::collections::BTreeSet::new();
    let mut seen_limited = 0u32;
    let mut committed = 0;
    for p in a["profiles"].as_array().unwrap() {
        for s in p["sequences"].as_array().unwrap() {
            for st in s["steps"].as_array().unwrap() {
                seen.insert(st["status"].as_u64().unwrap());
                if st["mode"].as_u64() == Some(u64::from(MODE_JOINT_RATE)) {
                    seen_jr_frames.insert(st["frame"].as_u64().unwrap());
                }
                seen_limited |= st["limited"].as_u64().unwrap() as u32;
                committed += usize::from(st["commit"].as_bool().unwrap());
            }
        }
    }
    assert!(committed > 100, "committed {committed}, statuses {seen:?}");
    for want in [status::OK, status::SINGULAR, status::REFUSED, status::BRANCH] {
        assert!(seen.contains(&u64::from(want)), "status {want} missing from the vectors: {seen:?}");
    }
    for want_f in [FRAME_BASE, FRAME_CAMERA] {
        assert!(seen_jr_frames.contains(&u64::from(want_f)), "MODE_JOINT_RATE frame {want_f} missing: {seen_jr_frames:?}");
    }
    for (name, bit) in [
        ("ANGULAR_CAP", armd::jog::step::limited::ANGULAR_CAP),
        ("VELOCITY", armd::jog::step::limited::VELOCITY),
        ("LAG_CAP", armd::jog::step::limited::LAG_CAP),
        ("LAG_HOLD", armd::jog::step::limited::LAG_HOLD),
        ("POSITION_LIMIT", armd::jog::step::limited::POSITION_LIMIT),
        ("FLOOR", armd::jog::step::limited::FLOOR),
    ] {
        assert_ne!(seen_limited & bit, 0, "limited flag {name} missing from parity vectors ({seen_limited:#b})");
    }
    if let Ok(path) = std::env::var("ARMD_JOG_VECTORS_OUT") {
        std::fs::write(&path, serde_json::to_vec(&a).unwrap()).unwrap();
        eprintln!("wrote {path}; statuses {seen:?}, committed {committed}");
    }
}

#[test]
fn abi_slot_handles_reseed_and_staleness() {
    use armd::wasm_api::jog::{self as abi, IO_FLAGS, IO_MODE, IO_Q_RESEED, IO_Q_TARGET, IO_STATUS};
    let cfg = b601();
    let r: Value = serde_json::from_str(&abi::init_json("{not json")).unwrap();
    assert_eq!(r["ok"], false);
    assert_eq!(r["code"], "INVALID_COMMAND");
    let body = json!({"snapshot": snapshot(&cfg), "model_rev": "b-1-abcd0123", "build_id": abi::BUILD_ID, "kin_abi": armd::jog::KIN_ABI});
    let r: Value = serde_json::from_str(&abi::init_json(&body.to_string())).unwrap();
    assert_eq!(r["ok"], true, "{r}");
    assert_eq!(r["model_rev"], "b-1-abcd0123");
    assert_eq!(r["build_id"], abi::BUILD_ID);
    let h = r["handle"].as_u64().unwrap() as u32;
    let io = unsafe { std::slice::from_raw_parts_mut(abi::io_ptr(h), abi::IO_LEN) };
    let mut seed = B601_INSPECT;
    seed[6] = 0.42; // jaw: copied through
    io[IO_Q_RESEED..IO_Q_RESEED + 8].copy_from_slice(&seed);
    io[8..16].copy_from_slice(&seed);
    io[16..24].copy_from_slice(&seed);
    io[24] = 0.05;
    io[31] = 0.02;
    io[32] = 1.0;
    io[IO_FLAGS] = 1.0;
    assert_eq!(abi::step(h), status::OK);
    assert_eq!(io[IO_FLAGS], 0.0, "reseed flag consumed");
    assert_eq!(io[IO_STATUS], 0.0);
    assert_eq!(io[IO_Q_TARGET + 6], 0.42);
    assert_ne!(io[IO_Q_TARGET], seed[0] + 1.0);
    assert_eq!(abi::commit(h), status::OK);
    // joint-rate mode through IO_MODE moves only J4/J5 and keeps J1-J3 and J6 unchanged;
    // IO_FRAME selects look_wmax_base_rps (0) vs view_wmax_rps (2), rejecting other frames.
    let prev: [f64; 8] = std::array::from_fn(|i| io[IO_Q_TARGET + i]);
    io[8..16].copy_from_slice(&prev);
    io[16..24].copy_from_slice(&prev);
    io[24..30].copy_from_slice(&[0.0, 0.0, 0.0, 0.0, 1.5, 0.0]);
    io[30] = 0.0; // FRAME_BASE: 1.5 rad/s is within look_wmax_base_rps (1.5)
    io[IO_MODE] = 1.0;
    io[32] = 0.3;
    assert_eq!(abi::step(h), status::OK);
    assert_eq!((io[55] as u32) & armd::jog::step::limited::ANGULAR_CAP, 0, "base frame 1.5 rad/s must not hit ANGULAR_CAP");
    assert!(((io[IO_Q_TARGET + 4] - prev[4]) - 1.5 * 0.3 * 0.02).abs() < 1e-12);
    io[30] = 2.0; // FRAME_CAMERA: 1.5 rad/s is clamped to view_wmax_rps (0.8)
    assert_eq!(abi::step(h), status::OK);
    assert_ne!((io[55] as u32) & armd::jog::step::limited::ANGULAR_CAP, 0, "camera frame 1.5 rad/s must hit ANGULAR_CAP");
    assert!(((io[IO_Q_TARGET + 4] - prev[4]) - 0.8 * 0.3 * 0.02).abs() < 1e-12);
    io[30] = 1.0; // FRAME_TOOL: rejected in MODE_JOINT_RATE
    assert_eq!(abi::step(h), status::INVALID_INPUT);
    io[30] = 0.0;
    io[24..30].copy_from_slice(&[0.0, 0.0, 0.0, -0.8, 0.8, 0.0]);
    io[32] = 0.6;
    assert_eq!(abi::step(h), status::OK);
    for j in [0, 1, 2, 5] {
        assert_eq!(io[IO_Q_TARGET + j], prev[j], "joint-rate ABI must leave J{} unchanged", j + 1);
    }
    assert!(io[IO_Q_TARGET + 3] < prev[3], "J4 must move negatively");
    assert!(io[IO_Q_TARGET + 4] > prev[4], "J5 must move positively");
    assert_eq!(abi::commit(h), status::OK);
    // invalid IO_MODE encodings and off-axis joint rates fail closed with no candidate mutation
    let committed: [f64; 8] = std::array::from_fn(|i| io[IO_Q_TARGET + i]);
    io[8..16].copy_from_slice(&committed);
    io[16..24].copy_from_slice(&committed);
    for bad_mode in [f64::NAN, 0.5, -1.0, 2.0, f64::INFINITY] {
        let alt_seed = [0.1, -1.0, -1.4, 1.2, 0.2, 0.1, 0.42, 0.0];
        io[IO_Q_RESEED..IO_Q_RESEED + 8].copy_from_slice(&alt_seed);
        io[IO_FLAGS] = 1.0;
        io[24..30].copy_from_slice(&[0.0, 0.0, 0.0, -0.5, 0.0, 0.0]);
        io[IO_MODE] = bad_mode;
        assert_eq!(abi::step(h), status::INVALID_INPUT, "bad IO_MODE {bad_mode:?} must fail");
        assert_eq!(io[IO_FLAGS], 1.0, "bad IO_MODE {bad_mode:?} must not consume FLAG_RESEED");
        assert_eq!(&io[IO_Q_TARGET..IO_Q_TARGET + 8], &committed, "q_ref/q_cand must stay unchanged on bad mode {bad_mode:?}");
        // Restore reseed slot and clear flag before checking that the prior committed target survived.
        io[IO_Q_RESEED..IO_Q_RESEED + 8].copy_from_slice(&committed);
        io[IO_FLAGS] = 0.0;
    }
    // Verify prior committed state survived and FLAG_RESEED still works on a subsequent valid mode.
    io[IO_MODE] = 1.0;
    io[24..30].copy_from_slice(&[0.0; 6]);
    assert_eq!(abi::step(h), status::OK);
    assert_eq!(&io[IO_Q_TARGET..IO_Q_TARGET + 8], &committed, "committed target must survive rejected reseed+bad-mode");
    let new_seed = [0.05, -1.167, -1.565, 1.435, 0.0, 0.0, 0.42, 0.0];
    io[IO_Q_RESEED..IO_Q_RESEED + 8].copy_from_slice(&new_seed);
    io[8..16].copy_from_slice(&new_seed);
    io[16..24].copy_from_slice(&new_seed);
    io[IO_FLAGS] = 1.0;
    io[IO_MODE] = 2.0;
    assert_eq!(abi::step(h), status::INVALID_INPUT);
    assert_eq!(io[IO_FLAGS], 1.0, "FLAG_RESEED preserved across invalid IO_MODE");
    io[IO_MODE] = 1.0;
    assert_eq!(abi::step(h), status::OK, "preserved FLAG_RESEED succeeds once IO_MODE is valid");
    assert_eq!(io[IO_FLAGS], 0.0, "FLAG_RESEED consumed on valid IO_MODE");
    assert_eq!(&io[IO_Q_TARGET..IO_Q_TARGET + 6], &new_seed[..6], "reseed applied on valid IO_MODE");
    assert_eq!(abi::commit(h), status::OK);
    let committed: [f64; 8] = std::array::from_fn(|i| io[IO_Q_TARGET + i]);
    io[IO_MODE] = 1.0;
    for off_axis in [[0.2, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.2]] {
        io[24..30].copy_from_slice(&off_axis);
        assert_eq!(abi::step(h), status::INVALID_INPUT, "off-axis {off_axis:?} must fail");
        assert_eq!(&io[IO_Q_TARGET..IO_Q_TARGET + 8], &committed, "q_cand must stay unchanged on off-axis {off_axis:?}");
    }
    io[IO_MODE] = 0.0;
    // a second init replaces the slot and invalidates the handle
    let r2: Value = serde_json::from_str(&abi::init_json(&serde_json::to_string(&snapshot(&cfg)).unwrap())).unwrap();
    let h2 = r2["handle"].as_u64().unwrap() as u32;
    assert_ne!(h, h2);
    assert_eq!(abi::step(h), status::INVALID_HANDLE);
    assert!(abi::io_ptr(h).is_null());
    assert_eq!(abi::free(h), status::INVALID_HANDLE);
    assert_eq!(abi::free(h2), status::OK);
    assert_eq!(abi::step(h2), status::INVALID_HANDLE);
}
