//! Unit tests for Task A3: `jog_floor_margin_m`, downward clamp with lateral sliding,
//! lowest gripper corner check, capsule floor backstop, and upward escape.

use crate::calibration::FLOOR_BELOW_TABLE_M;
use crate::jog::snapshot::{
    resolve_jog_floor_margin_m, served_period_s, JogModel, KinSnapshot, DEFAULT_JOG_FLOOR_MARGIN_M,
    FEETECH_JOG_FLOOR_MARGIN_M,
};
use crate::jog::step::{limited, status, FRAME_BASE, FRAME_CAMERA, MODE_CARTESIAN, MODE_JOINT_RATE};
use crate::jog::{JogInput, JogState};
use crate::kinematics as k;
use crate::model::ArmConfig;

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
    m.min_floor_z(q)
}

#[test]
fn jog_floor_margin_defaults_and_validation() {
    let dm = dm_cfg();
    assert_eq!(resolve_jog_floor_margin_m(&dm).unwrap(), DEFAULT_JOG_FLOOR_MARGIN_M);
    let so = so_cfg();
    assert_eq!(resolve_jog_floor_margin_m(&so).unwrap(), FEETECH_JOG_FLOOR_MARGIN_M);

    let mut custom = dm.clone();
    custom.jog.get_or_insert_with(Default::default).floor_margin_m = Some(0.012);
    custom.validate().unwrap();
    assert_eq!(resolve_jog_floor_margin_m(&custom).unwrap(), 0.012);
    custom.jog.get_or_insert_with(Default::default).floor_margin_m = Some(0.0);
    custom.validate().unwrap();
    assert_eq!(resolve_jog_floor_margin_m(&custom).unwrap(), 0.0);

    for bad in [-0.001, 0.26, f64::NAN, f64::INFINITY] {
        let mut c = dm.clone();
        c.jog.get_or_insert_with(Default::default).floor_margin_m = Some(bad);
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
    let dm_start = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0, 0.0];
    let so_start = [0.0, -0.45, 0.45, 1.35, 0.0, 0.0, 0.0, 0.0];

    for (name, mut cfg, q0, table_z, want_margin) in [
        ("dm", dm_cfg(), dm_start, 0.0098f32, DEFAULT_JOG_FLOOR_MARGIN_M),
        ("so", so_cfg(), so_start, 0.025f32, FEETECH_JOG_FLOOR_MARGIN_M),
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
    // Roll J6 by 90 deg on B601-DM with a horizontal wrist so the wide jaw corners
    // (Y = +/-0.0925 m) hang ~92.5 mm below the end-link origin, then jog down to a realistic
    // table floor where all proximal link capsules stay well above the table.
    let mut cfg = dm_cfg();
    let mut q0 = [0.0, -0.8, -1.2, 0.4, 0.0, std::f64::consts::FRAC_PI_2, 0.0, 0.0];
    let m0 = model_of(&cfg);
    let end_z0 = m0.frames(&q0).end.p[2];
    let corner_z0 = min_cp_z(&m0, &q0);
    assert!(
        end_z0 - corner_z0 > 0.080,
        "expected rolled gripper corner >80 mm below end origin (end={end_z0:.4}, corner={corner_z0:.4})"
    );
    // Use a table height reachable from q0 where all non-base capsules remain above the floor.
    let target_jog_floor = 0.060;
    cfg.workspace.as_mut().unwrap().floor_z_m = (target_jog_floor - DEFAULT_JOG_FLOOR_MARGIN_M) as f32;
    let m = model_of(&cfg);
    assert!(
        m.min_capsule_z(&q0).unwrap() > f64::from(cfg.workspace.as_ref().unwrap().floor_z_m) + 0.015,
        "start pose capsules must be above table floor (cap={:?}, floor={})",
        m.min_capsule_z(&q0),
        cfg.workspace.as_ref().unwrap().floor_z_m
    );

    let mut st = JogState::default();
    st.reseed(&m, &q0);
    for _ in 0..400 {
        let inp = JogInput {
            q_meas: q0,
            echo: q0,
            twist: [0.0, 0.0, -0.15, 0.0, 0.0, 0.0],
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
        (stopped_corner - target_jog_floor).abs() <= 0.002,
        "lowest corner stopped at {stopped_corner:.5} vs {target_jog_floor:.5}"
    );
    assert!(
        stopped_end - target_jog_floor > 0.080,
        "end origin must remain well above floor when jaw corner bounds it (end={stopped_end:.5}, floor={target_jog_floor:.5})"
    );

    // MODE_JOINT_RATE wrist pitch (J4) pushing a check point below the floor is bisected.
    let q_jr = q0;
    let z_jr0 = min_cp_z(&m, &q_jr);
    let mut q_probe = q_jr;
    let mut down_sign = 1.0;
    q_probe[3] += 0.05;
    if min_cp_z(&m, &q_probe) > z_jr0 {
        down_sign = -1.0;
    }
    st.reseed(&m, &q_jr);
    let out = st.step(
        &m,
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
        min_cp_z(&m, &out.q_target) >= target_jog_floor - 0.001,
        "joint-rate pitch crossed floor"
    );
    // Reversing J4 pitch (upward) must not hit FLOOR.
    let out_up = st.step(
        &m,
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
    let _ = k::norm(&m.tcp_pose(&out_up.q_target).p);
}

#[test]
fn lateral_and_up_with_pitch_make_progress_at_floor_on_dm_and_so() {
    let dm_start = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0, 0.0];
    // SO-ARM101 `inspect` preset (angled gripper so pitching dips a corner/capsule at the floor).
    let so_start = [0.0, -0.45, 0.45, 0.95, 0.0, 0.0, 0.0, 0.0];

    for (name, mut cfg, q0, table_z) in [
        ("dm", dm_cfg(), dm_start, 0.0098f32),
        ("so", so_cfg(), so_start, 0.025f32),
    ] {
        let eff_floor = table_z - FLOOR_BELOW_TABLE_M as f32;
        cfg.workspace.as_mut().unwrap().floor_z_m = eff_floor;
        let m = model_of(&cfg);
        let jog_floor = m.jog_floor_z_m().unwrap();
        let dt = m.served_period_s();
        let mut st = JogState::default();
        st.reseed(&m, &q0);
        let mut q = q0;
        let mut saw_down_floor = false;

        // Descend to the floor first.
        for _ in 0..400 {
            let out = st.step(
                &m,
                &JogInput {
                    q_meas: q,
                    echo: q,
                    twist: [0.0, 0.0, -0.15, 0.0, 0.0, 0.0],
                    frame: FRAME_BASE,
                    mode: MODE_CARTESIAN,
                    dt_s: dt,
                    speed_scale: 1.0,
                },
            );
            assert!(out.status == status::OK || out.status == status::SINGULAR);
            if out.limited & limited::FLOOR != 0 {
                saw_down_floor = true;
            }
            st.commit();
            q = out.q_target;
        }
        assert!(saw_down_floor, "{name} did not reach floor");
        let z_at_floor = min_cp_z(&m, &q);
        assert!(z_at_floor >= jog_floor - 0.002, "{name} dipped below jog_floor");

        // Determine pitch sign around base Y that lowers the lowest check point at `q`.
        let mut pitch_down = 0.0f64;
        for sign in [1.0f64, -1.0f64] {
            let mut probe = JogState::default();
            probe.reseed(&m, &q);
            let out = probe.step(
                &m,
                &JogInput {
                    q_meas: q,
                    echo: q,
                    twist: [0.0, 0.0, 0.0, 0.0, sign * 0.8, 0.0],
                    frame: FRAME_BASE,
                    mode: MODE_CARTESIAN,
                    dt_s: dt,
                    speed_scale: 1.0,
                },
            );
            if out.limited & limited::FLOOR != 0 {
                pitch_down = sign * 0.8;
                break;
            }
        }
        assert_ne!(pitch_down, 0.0, "{name}: neither +/- pitch violated floor at floor");

        // 1. Lateral (+Y) + downward pitch at the floor must shed pitch (fallback b: XY only)
        // and continue sliding along the table instead of stalling to 0.
        let mut q_lat = q;
        let p_lat0 = m.tcp_pose(&q_lat).p;
        let mut saw_lat_floor = false;
        st.reseed(&m, &q_lat);
        for _ in 0..25 {
            let out = st.step(
                &m,
                &JogInput {
                    q_meas: q_lat,
                    echo: q_lat,
                    twist: [0.0, 0.08, 0.0, 0.0, pitch_down, 0.0],
                    frame: FRAME_BASE,
                    mode: MODE_CARTESIAN,
                    dt_s: dt,
                    speed_scale: 1.0,
                },
            );
            assert!(out.status == status::OK || out.status == status::SINGULAR, "{name} lat+pitch: {out:?}");
            assert_eq!(out.limited & limited::LAG_HOLD, 0);
            if out.limited & limited::FLOOR != 0 {
                saw_lat_floor = true;
            }
            st.commit();
            q_lat = out.q_target;
            assert!(min_cp_z(&m, &q_lat) >= jog_floor - 0.001, "{name} lat+pitch dipped below floor");
        }
        let dy = m.tcp_pose(&q_lat).p[1] - p_lat0[1];
        assert!(saw_lat_floor, "{name}: lat+pitch must set FLOOR bit");
        assert!(dy > 0.015, "{name}: lat+pitch stalled at floor (dy={dy:.4} m)");

        // 2. Up (+Z) + strong downward pitch at the floor must never stall: when pitch would
        // dip below the floor it sheds pitch via fallback (c) upward-only and lifts cleanly.
        let mut q_up = q;
        let z_up0 = min_cp_z(&m, &q_up);
        let tcp_z0 = m.tcp_pose(&q_up).p[2];
        let mut saw_up_floor = false;
        let pitch_strong = pitch_down.signum() * m.caps.angular_rps;
        st.reseed(&m, &q_up);
        for step in 0..80 {
            let out = st.step(
                &m,
                &JogInput {
                    q_meas: q_up,
                    echo: q_up,
                    twist: [0.0, 0.0, 0.006, 0.0, pitch_strong, 0.0],
                    frame: FRAME_BASE,
                    mode: MODE_CARTESIAN,
                    dt_s: dt,
                    speed_scale: 1.0,
                },
            );
            assert!(out.status == status::OK || out.status == status::SINGULAR, "{name} up+pitch: {out:?}");
            assert_eq!(out.limited & limited::LAG_HOLD, 0);
            if out.limited & limited::FLOOR != 0 {
                saw_up_floor = true;
            }
            if step == 0 && name == "dm" {
                // On DM (no dead-band Z boost), step 0 right on the floor must shed pitch via
                // fallback (c) and lift both TCP and min_cp_z instead of stalling.
                assert_ne!(out.limited & limited::FLOOR, 0, "{name} step 0 up+pitch must shed pitch (FLOOR)");
                assert!(
                    m.tcp_pose(&out.q_target).p[2] > tcp_z0 + 1e-5 && min_cp_z(&m, &out.q_target) > z_up0 + 1e-5,
                    "{name} step 0 up+pitch stalled instead of falling back to upward-only"
                );
            }
            st.commit();
            q_up = out.q_target;
            assert!(min_cp_z(&m, &q_up) >= jog_floor - 0.001, "{name} up+pitch dipped below floor");
        }
        let tcp_dz = m.tcp_pose(&q_up).p[2] - tcp_z0;
        if name == "dm" {
            assert!(saw_up_floor, "{name}: up+pitch must set FLOOR bit when pitch dips floor");
        }
        assert!(tcp_dz > 0.005, "{name}: up+pitch stalled at floor (tcp_dz={tcp_dz:.4} m)");
    }
}

#[test]
fn upward_twist_not_blocked_unless_every_element_goes_lower() {
    // Verify FloorLimits::all_elements_lower distinguishes partial dips from all-lower moves,
    // and that a pure upward Cartesian twist from below the floor is never blocked.
    let mut cfg = dm_cfg();
    let q_low = [0.0, -0.5, -1.5, 1.2, 0.0, 0.0, 0.0, 0.0];
    let m0 = model_of(&cfg);
    let z_cp = min_cp_z(&m0, &q_low);
    // Set floor above current pose so every check point starts strictly below floor.
    cfg.workspace.as_mut().unwrap().floor_z_m = (z_cp + 0.030) as f32;
    let m = model_of(&cfg);
    let f_ref = m.frames(&q_low);
    let fl = super::FloorLimits::compute(&m, &f_ref).unwrap();

    // Pure upward step raises elements -> all_elements_lower must be false and step must not hit FLOOR.
    let mut st = JogState::default();
    st.reseed(&m, &q_low);
    let out_up = st.step(
        &m,
        &JogInput {
            q_meas: q_low,
            echo: q_low,
            twist: [0.0, 0.0, 0.08, 0.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: m.served_period_s(),
            speed_scale: 1.0,
        },
    );
    assert!(out_up.status == status::OK || out_up.status == status::SINGULAR);
    assert_eq!(out_up.limited & limited::FLOOR, 0, "pure upward escape must not be blocked: {out_up:?}");
    assert!(!fl.all_elements_lower(&m, &m.frames(&out_up.q_target)));
    assert!(m.tcp_pose(&out_up.q_target).p[2] > m.tcp_pose(&q_low).p[2] + 5e-4);

    // Pure downward step from below floor lowers elements -> must be clamped with FLOOR and zero motion.
    let out_dn = st.step(
        &m,
        &JogInput {
            q_meas: q_low,
            echo: q_low,
            twist: [0.0, 0.0, -0.08, 0.0, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: m.served_period_s(),
            speed_scale: 1.0,
        },
    );
    assert_ne!(out_dn.limited & limited::FLOOR, 0);
    assert_eq!(out_dn.scale, 0.0);
}

#[test]
fn so_wrist_low_pose_clamps_non_end_capsule_before_daemon_refusal() {
    // Place SO-ARM101 in a wrist-low pose where `wrist_link` / `lower_arm_link` sits well below
    // the end origin and `check_points_end_m` (shoulder forward, elbow flexed upward), then jog down.
    // Client floor must clamp the non-end capsule before `armd`'s hard floor (`workspace_violation`)
    // ever reports a violation.
    let mut cfg = so_cfg();
    let q0 = [0.0, 0.75, -0.75, -0.70, 0.0, 0.0, 0.0, 0.0];
    let m0 = model_of(&cfg);
    let cp_z0 = min_cp_z(&m0, &q0);
    let cap_z0 = m0.min_capsule_z(&q0).expect("so_arm101 has link capsules");
    assert!(
        cp_z0 - cap_z0 > 0.025,
        "expected wrist-low pose where non-end capsule is >25 mm below check_points (cp={cp_z0:.4}, cap={cap_z0:.4})"
    );

    // Put hard floor 15 mm below the lowest capsule so TCP/check_points remain >35 mm above jog_floor.
    let hard_floor = (cap_z0 - 0.015) as f32;
    cfg.workspace.as_mut().unwrap().floor_z_m = hard_floor;
    let m = model_of(&cfg);
    let ws = cfg.workspace.as_ref().unwrap();
    let cam = &cfg.camera_mount;
    let dt = m.served_period_s();
    let mut st = JogState::default();
    st.reseed(&m, &q0);
    let mut q = q0;
    let mut saw_floor = false;

    for step in 0..200 {
        let out = st.step(
            &m,
            &JogInput {
                q_meas: q,
                echo: q,
                twist: [0.0, 0.0, -0.15, 0.0, 0.0, 0.0],
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            },
        );
        assert!(out.status == status::OK || out.status == status::SINGULAR, "step {step}: {out:?}");
        assert_eq!(out.limited & limited::LAG_HOLD, 0);
        if out.limited & limited::FLOOR != 0 {
            saw_floor = true;
        }
        st.commit();
        q = out.q_target;
        let q_f32: Vec<f32> = q[..cfg.dof].iter().map(|&v| v as f32).collect();
        let viol = cfg.arm_model.workspace_violation(&q_f32, ws, cam);
        assert!(
            viol.total == 0.0,
            "step {step}: daemon workspace_violation fired before client FLOOR clamp: {viol:?} (cap_z={:.5}, hard_floor={:.5})",
            m.min_capsule_z(&q).unwrap(),
            hard_floor
        );
    }
    assert!(saw_floor, "client FLOOR bit never fired on SO wrist-low downward jog");
    let cap_stop = m.min_capsule_z(&q).unwrap();
    let cp_stop = min_cp_z(&m, &q);
    assert!(
        cap_stop >= f64::from(hard_floor) + 0.0015 && cap_stop <= f64::from(hard_floor) + 0.004,
        "capsule stopped at {cap_stop:.5} vs hard_floor={hard_floor:.5} (+2mm backstop)"
    );
    assert!(
        cp_stop > m.jog_floor_z_m().unwrap() + 0.020,
        "confirm clamp was driven by non-end capsule, not check_points (cp_stop={cp_stop:.5}, jog_floor={:.5})",
        m.jog_floor_z_m().unwrap()
    );

    // Upward escape from the wrist-low capsule floor clamp must succeed cleanly.
    let cap_before_up = cap_stop;
    for _ in 0..25 {
        let out = st.step(
            &m,
            &JogInput {
                q_meas: q,
                echo: q,
                twist: [0.0, 0.0, 0.08, 0.0, 0.0, 0.0],
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            },
        );
        assert!(out.status == status::OK || out.status == status::SINGULAR);
        st.commit();
        q = out.q_target;
    }
    assert!(
        m.min_capsule_z(&q).unwrap() > cap_before_up + 0.005,
        "upward escape from wrist-low floor clamp did not lift capsule"
    );
}
