//! Unit tests for Task A3: `grasp_setup` third floor source, `jog_floor_margin_m`,
//! downward clamp with lateral sliding, lowest gripper corner check, and upward escape.

use crate::calibration::{
    effective_floor_for_with_grasp, CalibrationFile, CalibrationStale, FLOOR_BELOW_TABLE_M,
};
use crate::grasp::{prepare_setup_update, GraspSetup};
use crate::jog::snapshot::{
    resolve_jog_floor_margin_m, served_period_s, JogModel, KinSnapshot, DEFAULT_JOG_FLOOR_MARGIN_M,
    FEETECH_JOG_FLOOR_MARGIN_M,
};
use crate::jog::step::{limited, status, FRAME_BASE, FRAME_CAMERA, MODE_CARTESIAN, MODE_JOINT_RATE};
use crate::jog::{JogInput, JogState};
use crate::kinematics as k;
use crate::model::{ArmConfig, CameraMount};
use crate::supervisor::SupervisorInner;
use serde_json::json;

fn dm_cfg() -> ArmConfig {
    ArmConfig::rebot_dm()
}

fn so_cfg() -> ArmConfig {
    ArmConfig::from_profile_file(concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json"))
        .expect("so_arm101 profile")
}

fn model_of(cfg: &ArmConfig) -> JogModel {
    let snap = KinSnapshot::from_config(cfg, Vec::new(), served_period_s(cfg), Vec::new()).unwrap();
    JogModel::from_snapshot(&snap).unwrap()
}

fn min_cp_z(m: &JogModel, q: &[f64; 8]) -> f64 {
    let end = m.frames(q).end;
    m.floor_check_points()
        .iter()
        .map(|pt| end.p[2] + end.r[2][0] * pt[0] + end.r[2][1] * pt[1] + end.r[2][2] * pt[2])
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn grasp_setup_third_floor_source_priority_and_refresh() {
    let tool = crate::tool::ActiveToolInfo::default();
    let profile_floor = 0.0f32;

    // 1. Default GraspSetup (table_z_source = None) never raises the floor, even if table_z_m > 0.
    let unset = GraspSetup { table_z_m: 0.05, table_z_source: None, ..Default::default() };
    let (eff, src, z) = effective_floor_for_with_grasp(profile_floor, None, "fp", None, &tool, Some(&unset));
    assert_eq!(eff, profile_floor);
    assert_eq!(src, "profile");
    assert_eq!(z, None);

    // 2. Explicit manual or tcp_touch GraspSetup acts as third source when no valid calibration exists.
    for tag in ["manual", "tcp_touch"] {
        let gs = GraspSetup { table_z_m: 0.050, table_z_source: Some(tag.into()), ..Default::default() };
        let (eff, src, z) = effective_floor_for_with_grasp(profile_floor, None, "fp", None, &tool, Some(&gs));
        assert_eq!(src, "grasp_setup");
        assert!((f64::from(eff) - (0.050 - FLOOR_BELOW_TABLE_M)).abs() < 1e-6, "eff={eff}");
        assert_eq!(z, Some(0.050));
    }

    // 3. Stale camera calibration falls back to explicit grasp_setup.
    let mut cal = CalibrationFile {
        camera_mount: CameraMount {
            q_end_cam: Some([1.0, 0.0, 0.0, 0.0]),
            offset_m: Some([0.0, 0.0, 0.03]),
            ..Default::default()
        },
        intrinsics: Some(json!({"fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 180.0})),
        table_z_m: Some(0.020),
        table_z_source: Some("camera".into()),
        stale: Some(CalibrationStale { reason: "zero".into(), at: "2026-12-04T00:00:00Z".into() }),
        ..Default::default()
    };
    let gs = GraspSetup { table_z_m: 0.060, table_z_source: Some("tcp_touch".into()), ..Default::default() };
    let (eff, src, _) = effective_floor_for_with_grasp(profile_floor, Some(&cal), "fp", None, &tool, Some(&gs));
    assert_eq!(src, "grasp_setup");
    assert!((f64::from(eff) - 0.057).abs() < 1e-6);

    // 4. Valid camera calibration takes precedence over grasp_setup.
    cal.stale = None;
    let (eff, src, z) = effective_floor_for_with_grasp(profile_floor, Some(&cal), "fp", None, &tool, Some(&gs));
    assert_eq!(src, "calibration_camera");
    assert!((f64::from(eff) - 0.017).abs() < 1e-6);
    assert_eq!(z, Some(0.020));

    // 5. prepare_setup_update stamps "manual" on manual table_z_m patch; set_grasp_setup refreshes floor.
    let mut inner = SupervisorInner::new(dm_cfg());
    let prep = prepare_setup_update(&inner, &json!({"table_z_m": 0.040}), None, false).unwrap();
    assert_eq!(prep.setup.table_z_source.as_deref(), Some("manual"));
    inner.set_grasp_setup(prep.setup);
    assert_eq!(inner.floor_source, "grasp_setup");
    let ws_floor = inner.config.workspace.as_ref().unwrap().floor_z_m;
    assert!((f64::from(ws_floor) - 0.037).abs() < 1e-6, "ws_floor={ws_floor}");
}

#[test]
fn jog_floor_margin_defaults_and_validation() {
    let dm = dm_cfg();
    assert_eq!(resolve_jog_floor_margin_m(&dm).unwrap(), DEFAULT_JOG_FLOOR_MARGIN_M);
    let so = so_cfg();
    assert_eq!(resolve_jog_floor_margin_m(&so).unwrap(), FEETECH_JOG_FLOOR_MARGIN_M);

    let mut custom = dm.clone();
    custom.jog_floor_margin_m = Some(0.012);
    custom.validate().unwrap();
    assert_eq!(resolve_jog_floor_margin_m(&custom).unwrap(), 0.012);
    custom.jog_floor_margin_m = Some(0.0);
    custom.validate().unwrap();
    assert_eq!(resolve_jog_floor_margin_m(&custom).unwrap(), 0.0);

    for bad in [-0.001, 0.26, f64::NAN, f64::INFINITY] {
        let mut c = dm.clone();
        c.jog_floor_margin_m = Some(bad);
        assert!(c.validate().is_err(), "validate must reject jog_floor_margin_m={bad:?}");
        assert!(
            KinSnapshot::from_config(&c, Vec::new(), served_period_s(&c), Vec::new()).is_err(),
            "from_config must reject jog_floor_margin_m={bad:?}"
        );
    }
    let mut snap = KinSnapshot::from_config(&dm, Vec::new(), served_period_s(&dm), Vec::new()).unwrap();
    snap.jog_floor_margin_m = -0.002;
    assert!(JogModel::from_snapshot(&snap).is_err());
}

#[test]
fn cartesian_jog_down_stops_at_floor_slides_laterally_and_escapes_up_on_dm_and_so() {
    let dm_start = [0.0, -0.8, -1.2, 0.4, 0.0, 0.0, 0.0, 0.0];
    let so_start = [0.0, -0.2, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0];

    for (name, mut cfg, q0, table_z, want_margin) in [
        ("dm", dm_cfg(), dm_start, 0.080f32, DEFAULT_JOG_FLOOR_MARGIN_M),
        ("so", so_cfg(), so_start, 0.030f32, FEETECH_JOG_FLOOR_MARGIN_M),
    ] {
        let eff_floor = table_z - FLOOR_BELOW_TABLE_M as f32;
        cfg.workspace.as_mut().unwrap().floor_z_m = eff_floor;
        let m = model_of(&cfg);
        let jog_floor = f64::from(eff_floor) + want_margin;
        assert!((m.jog_floor_z_m().unwrap() - jog_floor).abs() < 1e-12);
        assert!(min_cp_z(&m, &q0) > jog_floor + 0.03, "{name} start must be >30mm above floor");

        let dt = m.served_period_s();
        let mut st = JogState::default();
        st.reseed(&m, &q0);
        let mut q = q0;
        let mut saw_floor = false;

        // 1. Jog straight down until stopped on jog_floor_z_m.
        for _ in 0..500 {
            let inp = JogInput {
                q_meas: q,
                echo: q,
                twist: [0.0, 0.0, -0.15, 0.0, 0.0, 0.0],
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            };
            let out = st.step(&m, &inp);
            assert!(out.status == status::OK || out.status == status::SINGULAR, "{name} down: {out:?}");
            assert_eq!(out.limited & limited::LAG_HOLD, 0, "{name} down triggered LAG_HOLD: {out:?}");
            if out.limited & limited::FLOOR != 0 {
                saw_floor = true;
            }
            st.commit();
            q = out.q_target;
        }
        assert!(saw_floor, "{name}: FLOOR limited bit never set on downward jog");
        let z_stop = min_cp_z(&m, &q);
        assert!(
            (z_stop - jog_floor).abs() <= 0.002,
            "{name}: stopped at min_z={z_stop:.5} m vs jog_floor={jog_floor:.5} m (diff {:.2} mm)",
            (z_stop - jog_floor) * 1000.0
        );

        // 2. Pure lateral motion (+Y) at the floor continues without dropping below floor.
        let p_lat0 = m.tcp_pose(&q).p;
        for _ in 0..25 {
            let inp = JogInput {
                q_meas: q,
                echo: q,
                twist: [0.0, 0.08, 0.0, 0.0, 0.0, 0.0],
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            };
            let out = st.step(&m, &inp);
            assert!(out.status == status::OK || out.status == status::SINGULAR, "{name} lat: {out:?}");
            assert_eq!(out.limited & limited::LAG_HOLD, 0);
            st.commit();
            q = out.q_target;
            assert!(min_cp_z(&m, &q) >= jog_floor - 0.001, "{name} lateral dipped below floor");
        }
        let dy_lat = m.tcp_pose(&q).p[1] - p_lat0[1];
        assert!(dy_lat > 0.015, "{name}: lateral motion at floor stalled (dy={dy_lat:.4} m)");

        // 3. Diagonal motion (-Y + down) at the floor clamps downward component and keeps sliding.
        let p_diag0 = m.tcp_pose(&q).p;
        let mut saw_diag_floor = false;
        for _ in 0..25 {
            let inp = JogInput {
                q_meas: q,
                echo: q,
                twist: [0.0, -0.08, -0.08, 0.0, 0.0, 0.0],
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            };
            let out = st.step(&m, &inp);
            assert!(out.status == status::OK || out.status == status::SINGULAR, "{name} diag: {out:?}");
            if out.limited & limited::FLOOR != 0 {
                saw_diag_floor = true;
            }
            st.commit();
            q = out.q_target;
            assert!(min_cp_z(&m, &q) >= jog_floor - 0.001, "{name} diagonal dipped below floor");
        }
        assert!(saw_diag_floor, "{name}: diagonal down at floor must set FLOOR bit");
        let dy_diag = p_diag0[1] - m.tcp_pose(&q).p[1];
        assert!(dy_diag > 0.015, "{name}: diagonal lateral motion stalled (dy={dy_diag:.4} m)");

        // 4. Moving UP from strictly below the floor is always allowed.
        let mut high_floor_cfg = cfg.clone();
        high_floor_cfg.workspace.as_mut().unwrap().floor_z_m = (z_stop + 0.020) as f32;
        let m_below = model_of(&high_floor_cfg);
        assert!(min_cp_z(&m_below, &q) < m_below.jog_floor_z_m().unwrap() - 0.015);
        st.reseed(&m_below, &q);
        let z_before_up = min_cp_z(&m_below, &q);
        let mut q_up = q;
        for _ in 0..25 {
            let inp = JogInput {
                q_meas: q_up,
                echo: q_up,
                twist: [0.0, 0.0, 0.08, 0.0, 0.0, 0.0],
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            };
            let out = st.step(&m_below, &inp);
            assert!(out.status == status::OK || out.status == status::SINGULAR, "{name} up from below: {out:?}");
            assert_eq!(out.limited & limited::FLOOR, 0, "{name} up from below must not hit FLOOR");
            st.commit();
            q_up = out.q_target;
        }
        let z_after_up = min_cp_z(&m_below, &q_up);
        assert!(
            z_after_up > z_before_up + 0.008,
            "{name}: moving up from below floor did not rise ({z_before_up:.5} -> {z_after_up:.5})"
        );
    }
}

#[test]
fn lowest_gripper_corner_and_joint_rate_wrist_pitch_are_clamped_at_floor() {
    // Roll J6 by 90 deg on B601-DM so the wide jaw corners (Y = +/-0.0925 m) hang vertically
    // ~92.5 mm below the end-link origin [0, 0, 0].
    let mut cfg = dm_cfg();
    let mut q0 = [0.0, -0.8, -1.2, 0.4, 0.0, std::f64::consts::FRAC_PI_2, 0.0, 0.0];
    let m0 = model_of(&cfg);
    let end_z0 = m0.frames(&q0).end.p[2];
    let corner_z0 = min_cp_z(&m0, &q0);
    assert!(
        end_z0 - corner_z0 > 0.080,
        "expected rolled gripper corner >80 mm below end origin (end={end_z0:.4}, corner={corner_z0:.4})"
    );

    // Place jog floor 10 mm below the lowest rolled corner: end origin is still >90 mm above it.
    let target_jog_floor = corner_z0 - 0.010;
    cfg.workspace.as_mut().unwrap().floor_z_m = (target_jog_floor - DEFAULT_JOG_FLOOR_MARGIN_M) as f32;
    let m = model_of(&cfg);
    let mut st = JogState::default();
    st.reseed(&m, &q0);

    for _ in 0..80 {
        let inp = JogInput {
            q_meas: q0,
            echo: q0,
            twist: [0.0, 0.0, -0.10, 0.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: 0.02,
            speed_scale: 1.0,
        };
        let out = st.step(&m, &inp);
        assert!(out.status == status::OK || out.status == status::SINGULAR);
        st.commit();
        q0 = out.q_target;
    }
    let stopped_corner = min_cp_z(&m, &q0);
    let stopped_end = m.frames(&q0).end.p[2];
    assert!(
        (stopped_corner - target_jog_floor).abs() <= 0.001,
        "lowest corner stopped at {stopped_corner:.5} vs {target_jog_floor:.5}"
    );
    assert!(
        stopped_end - target_jog_floor > 0.080,
        "end origin must remain well above floor when jaw corner bounds it"
    );

    // MODE_JOINT_RATE wrist pitch (J4) pushing a check point below the floor is bisected.
    let q_jr = [0.0, -0.8, -1.2, 0.4, 0.0, 0.0, 0.0, 0.0];
    let z_jr0 = min_cp_z(&m0, &q_jr);
    let mut q_probe = q_jr;
    let mut down_sign = 1.0;
    q_probe[3] += 0.05;
    if min_cp_z(&m0, &q_probe) > z_jr0 {
        down_sign = -1.0;
    }
    cfg.workspace.as_mut().unwrap().floor_z_m = (z_jr0 - 0.0005 - DEFAULT_JOG_FLOOR_MARGIN_M) as f32;
    let m_jr = model_of(&cfg);
    st.reseed(&m_jr, &q_jr);
    let out = st.step(
        &m_jr,
        &JogInput {
            q_meas: q_jr,
            echo: q_jr,
            twist: [0.0, 0.0, 0.0, down_sign * 0.8, 0.0, 0.0],
            frame: FRAME_CAMERA,
            mode: MODE_JOINT_RATE,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out.status, status::OK);
    assert_ne!(out.limited & limited::FLOOR, 0, "joint-rate pitch into floor must set FLOOR: {out:?}");
    assert!(
        min_cp_z(&m_jr, &out.q_target) >= m_jr.jog_floor_z_m().unwrap() - 0.001,
        "joint-rate pitch crossed floor"
    );
    // Reversing J4 pitch (upward) must not hit FLOOR.
    let out_up = st.step(
        &m_jr,
        &JogInput {
            q_meas: q_jr,
            echo: q_jr,
            twist: [0.0, 0.0, 0.0, -down_sign * 0.8, 0.0, 0.0],
            frame: FRAME_CAMERA,
            mode: MODE_JOINT_RATE,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_up.status, status::OK);
    assert_eq!(out_up.limited & limited::FLOOR, 0, "joint-rate pitch up must not hit FLOOR");
    let _ = k::norm(&m_jr.tcp_pose(&out_up.q_target).p);
}
