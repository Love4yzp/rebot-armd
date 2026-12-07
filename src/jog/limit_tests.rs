//! Unit tests for Task A4: `jog_limit_mode` ("stop" only), directional joint-limit bound
//! (`scale <= room_j / |dq_j|`), 0.10 rad speed taper, closed-loop DM + SO approach across
//! J1 (turn), J2/J3 (lift/forward), J4/J5 (look), and immediate escape.

use super::{
    limited, status, JogInput, JogState, FRAME_BASE, FRAME_CAMERA, LIMIT_TAPER_MIN,
    LIMIT_TAPER_RAD, MODE_CARTESIAN, MODE_JOINT_RATE,
};
use crate::jog::snapshot::{
    resolve_jog_limit_mode, served_period_s, JogLimitMode, JogModel, KinSnapshot, JOG_MAX_DOF,
};
use crate::kinematics as k;
use crate::model::ArmConfig;

const B601_INSPECT: [f64; JOG_MAX_DOF] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0, 0.0];

fn dm_cfg() -> ArmConfig {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/kits/recamera-b601dm/profile/rebot-b601dm.json");
    ArmConfig::from_profile_file(p).expect("b601dm profile")
}

fn so_cfg() -> ArmConfig {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
    ArmConfig::from_profile_file(p).expect("so_arm101 profile")
}

fn make_model(cfg: &ArmConfig) -> JogModel {
    let snap = KinSnapshot::from_config(cfg, Vec::new(), served_period_s(cfg), Vec::new()).unwrap();
    JogModel::from_snapshot(&snap).unwrap()
}

#[test]
fn jog_limit_mode_profile_and_snapshot_validation() {
    // Omitted field defaults to Stop on both profiles.
    for cfg in [dm_cfg(), so_cfg()] {
        assert_eq!(cfg.jog.as_ref().and_then(|j| j.limit_mode), None);
        assert_eq!(resolve_jog_limit_mode(&cfg), JogLimitMode::Stop);
        let snap = KinSnapshot::from_config(&cfg, Vec::new(), served_period_s(&cfg), Vec::new()).unwrap();
        assert_eq!(snap.jog_limit_mode, JogLimitMode::Stop);
        let m = JogModel::from_snapshot(&snap).unwrap();
        assert_eq!(m.jog_limit_mode(), JogLimitMode::Stop);
        let v: serde_json::Value = serde_json::to_value(&snap).unwrap();
        assert_eq!(v["jog_limit_mode"], "stop");
    }

    // Explicit "stop" accepted in profile JSON; "position_priority" and unknown values rejected.
    let mut raw: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json"))
            .unwrap(),
    )
    .unwrap();
    raw["jog"] = serde_json::json!({ "limit_mode": "stop" });
    let ok_cfg: ArmConfig = serde_json::from_value(raw.clone()).expect("jog.limit_mode=stop");
    assert_eq!(ok_cfg.jog.as_ref().and_then(|j| j.limit_mode), Some(JogLimitMode::Stop));

    for bad in ["position_priority", "clamp", ""] {
        raw["jog"] = serde_json::json!({ "limit_mode": bad });
        assert!(
            serde_json::from_value::<ArmConfig>(raw.clone()).is_err(),
            "profile must reject jog.limit_mode={bad:?}"
        );
    }

    // Snapshot JSON also rejects unsupported modes.
    let snap = KinSnapshot::from_config(&dm_cfg(), Vec::new(), 0.02, Vec::new()).unwrap();
    let mut snap_v: serde_json::Value = serde_json::to_value(&snap).unwrap();
    snap_v["jog_limit_mode"] = serde_json::json!("position_priority");
    assert!(
        JogModel::from_json(&snap_v.to_string()).is_err(),
        "snapshot must reject jog_limit_mode=position_priority"
    );
}

#[test]
fn taper_slows_proportionally_inside_010_rad_and_stops_on_limit_preserving_direction() {
    let m = make_model(&dm_cfg());
    let dt = 0.02;
    let hi0 = m.hi[0];
    // At J1 near +pi the arm faces -X, so base -Y rotates J1 positively toward +pi.
    let twist_pos = [0.0, -0.12, 0.0, 0.0, 0.0, 0.0];

    // Measure nominal step outside taper zone (room = 0.15 rad).
    let step_at_room = |room: f64, twist: [f64; 6]| {
        let mut q = B601_INSPECT;
        q[0] = hi0 - room;
        let mut st = JogState::default();
        assert!(st.reseed(&m, &q));
        let out = st.step(
            &m,
            &JogInput {
                q_meas: q,
                echo: q,
                twist,
                frame: FRAME_BASE,
                mode: MODE_CARTESIAN,
                dt_s: dt,
                speed_scale: 1.0,
            },
        );
        (q, out)
    };

    let (q_nom, out_nom) = step_at_room(0.15, twist_pos);
    assert_eq!(out_nom.status, status::OK);
    assert_eq!(out_nom.limited & limited::POSITION_LIMIT, 0);
    let dq0_nom = out_nom.q_target[0] - q_nom[0];
    assert!(dq0_nom > 0.002, "expected positive J1 step, got {dq0_nom}");

    // Inside 0.10 rad: taper scales step smoothly down to 0.1x while keeping direction intact.
    for (room, want_taper) in [(0.08, 0.8), (0.05, 0.5), (0.02, 0.2), (0.005, LIMIT_TAPER_MIN)] {
        let (q, out) = step_at_room(room, twist_pos);
        assert_eq!(out.status, status::OK, "room={room}: {out:?}");
        assert_eq!(out.limited & limited::POSITION_LIMIT, 0, "room={room} should taper before hitting limit");
        let dq0 = out.q_target[0] - q[0];
        let ratio = dq0 / dq0_nom;
        assert!(
            (ratio - want_taper).abs() < 0.02,
            "room={room}: step ratio {ratio:.4} vs expected taper {want_taper:.4}"
        );
        // Direction preserved (pure -Y).
        let dp = k::sub(&m.tcp_pose(&out.q_target).p, &m.tcp_pose(&q).p);
        assert!(dp[1] < 0.0 && dp[0].abs() < 2e-4 && dp[2].abs() < 2e-4, "room={room}: dp={dp:?}");
    }

    // Final step into the limit lands right on hi0 with POSITION_LIMIT | J1 and status::OK.
    let (_, out_land) = step_at_room(0.0001, twist_pos);
    assert_eq!(out_land.status, status::OK, "{out_land:?}");
    assert_ne!(out_land.limited & limited::POSITION_LIMIT, 0);
    assert_ne!(out_land.limited & (1 << 0), 0);
    assert!((out_land.q_target[0] - hi0).abs() < 1e-12, "did not land on limit: {}", out_land.q_target[0]);

    // Already at the limit: scale=0, q_target unchanged, status::OK (no REFUSED), POSITION_LIMIT | J1.
    let (q_at, out_at) = step_at_room(0.0, twist_pos);
    assert_eq!(out_at.status, status::OK, "{out_at:?}");
    assert_eq!(out_at.scale, 0.0);
    assert_eq!(out_at.q_target, q_at);
    assert_eq!(out_at.limited, limited::POSITION_LIMIT | (1 << 0));

    // Moving away from the limit works immediately at full speed with no POSITION_LIMIT.
    let (_, out_away) = step_at_room(0.0, [0.0, 0.12, 0.0, 0.0, 0.0, 0.0]);
    assert_eq!(out_away.status, status::OK);
    assert_eq!(out_away.limited & limited::POSITION_LIMIT, 0);
    assert!(out_away.q_target[0] < hi0 - 0.002, "escape did not move away: {}", out_away.q_target[0]);
}

#[test]
fn simple_turn_and_all_five_joints_stop_at_limit_on_dm_and_so_without_lag_hold() {
    struct Case {
        label: &'static str,
        joint: usize,
        upper: bool,
        q0: [f64; JOG_MAX_DOF],
        mode: u8,
        frame: u8,
        /// Fixed twist, or `None` for Simple-mode rigid turn about J1 axis (`z_sign * dir`).
        twist: Option<[f64; 6]>,
        turn_wz_dir: f64,
    }

    let dm = dm_cfg();
    let so = so_cfg();

    let dm_cases = [
        Case {
            label: "dm_j1_turn",
            joint: 0,
            upper: true,
            q0: [dm.limits[0].max_position as f64 - 0.14, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0, 0.0],
            mode: MODE_CARTESIAN,
            frame: FRAME_BASE,
            twist: None,
            turn_wz_dir: 1.0,
        },
        Case {
            label: "dm_j2_forward",
            joint: 1,
            upper: false,
            q0: [0.0, dm.limits[1].min_position as f64 + 0.12, -2.10, 1.40, 0.0, 0.0, 0.0, 0.0],
            mode: MODE_CARTESIAN,
            frame: FRAME_BASE,
            twist: Some([0.20, 0.0, 0.0, 0.0, 0.0, 0.0]),
            turn_wz_dir: 0.0,
        },
        Case {
            label: "dm_j3_lift",
            joint: 2,
            upper: false,
            q0: [0.0, -0.80, dm.limits[2].min_position as f64 + 0.12, 1.50, 0.0, 0.0, 0.0, 0.0],
            mode: MODE_CARTESIAN,
            frame: FRAME_BASE,
            twist: Some([0.0, 0.0, 0.20, 0.0, 0.0, 0.0]),
            turn_wz_dir: 0.0,
        },
        Case {
            label: "dm_j4_look",
            joint: 3,
            upper: true,
            q0: [0.0, -1.167, -1.565, dm.limits[3].max_position as f64 - 0.14, 0.0, 0.0, 0.0, 0.0],
            mode: MODE_JOINT_RATE,
            frame: FRAME_CAMERA,
            twist: Some([0.0, 0.0, 0.0, 0.8, 0.0, 0.0]),
            turn_wz_dir: 0.0,
        },
        Case {
            label: "dm_j5_look",
            joint: 4,
            upper: true,
            q0: [0.0, -1.167, -1.565, 1.435, dm.limits[4].max_position as f64 - 0.14, 0.0, 0.0, 0.0],
            mode: MODE_JOINT_RATE,
            frame: FRAME_CAMERA,
            twist: Some([0.0, 0.0, 0.0, 0.0, 0.8, 0.0]),
            turn_wz_dir: 0.0,
        },
    ];

    let so_cases = [
        Case {
            label: "so_j1_turn",
            joint: 0,
            upper: true,
            q0: [so.limits[0].max_position as f64 - 0.14, -0.45, 0.45, 0.95, 0.0, 0.0, 0.0, 0.0],
            mode: MODE_CARTESIAN,
            frame: FRAME_BASE,
            twist: None,
            turn_wz_dir: -1.0, // SO J1 axis points -Z, so wz < 0 increases J1
        },
        Case {
            label: "so_j2_back",
            joint: 1,
            upper: false,
            q0: [0.0, so.limits[1].min_position as f64 + 0.12, 1.40, 0.50, 0.0, 0.0, 0.0, 0.0],
            mode: MODE_CARTESIAN,
            frame: FRAME_BASE,
            twist: Some([-0.08, 0.0, 0.0, 0.0, 0.0, 0.0]),
            turn_wz_dir: 0.0,
        },
        Case {
            label: "so_j3_lower",
            joint: 2,
            upper: true,
            q0: [0.0, -1.55, so.limits[2].max_position as f64 - 0.12, 0.20, 0.0, 0.0, 0.0, 0.0],
            mode: MODE_CARTESIAN,
            frame: FRAME_BASE,
            twist: Some([0.0, 0.0, -0.08, 0.0, 0.0, 0.0]),
            turn_wz_dir: 0.0,
        },
        Case {
            label: "so_j4_look",
            joint: 3,
            upper: true,
            q0: [0.0, -0.45, 0.45, so.limits[3].max_position as f64 - 0.14, 0.0, 0.0, 0.0, 0.0],
            mode: MODE_JOINT_RATE,
            frame: FRAME_BASE,
            twist: Some([0.0, 0.0, 0.0, 1.0, 0.0, 0.0]),
            turn_wz_dir: 0.0,
        },
        Case {
            label: "so_j5_look",
            joint: 4,
            upper: true,
            q0: [0.0, -0.45, 0.45, 0.95, so.limits[4].max_position as f64 - 0.14, 0.0, 0.0, 0.0],
            mode: MODE_JOINT_RATE,
            frame: FRAME_BASE,
            twist: Some([0.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
            turn_wz_dir: 0.0,
        },
    ];

    let run_suite = |cfg: &ArmConfig, cases: &[Case], taus: &[f64], j1_pivot: [f64; 2]| {
        let m = make_model(cfg);
        let dt = m.served_period_s();
        for c in cases {
            let mut st = JogState::default();
            assert!(st.reseed(&m, &c.q0), "{}: reseed failed", c.label);
            let mut q_meas = c.q0;
            let mut hit_limit_tick = None;
            let mut saw_taper = false;
            let target_lim = if c.upper { m.hi[c.joint] } else { m.lo[c.joint] };

            let make_twist = |q_ref: &[f64; JOG_MAX_DOF], sign: f64| -> [f64; 6] {
                if let Some(tw) = c.twist {
                    tw.map(|v| v * sign)
                } else {
                    let tcp = m.tcp_pose(q_ref).p;
                    let px = tcp[0] - j1_pivot[0];
                    let py = tcp[1] - j1_pivot[1];
                    let rxy = (px * px + py * py).sqrt().max(0.05);
                    let wz = c.turn_wz_dir * sign * m.caps.angular_rps.min(m.caps.linear_mps / rxy);
                    [-wz * py, wz * px, 0.0, 0.0, 0.0, wz]
                }
            };

            for tick in 0..250 {
                let prev = *st.q_ref();
                let twist = make_twist(&prev, 1.0);
                let out = st.step(
                    &m,
                    &JogInput {
                        q_meas,
                        echo: prev,
                        twist,
                        frame: c.frame,
                        mode: c.mode,
                        dt_s: dt,
                        speed_scale: 1.0,
                    },
                );
                assert!(
                    out.status == status::OK || out.status == status::SINGULAR,
                    "{} tick {tick}: unexpected status {:?}",
                    c.label,
                    out
                );
                assert_eq!(
                    out.limited & limited::LAG_HOLD,
                    0,
                    "{} tick {tick}: unexpected LAG_HOLD: {:?}",
                    c.label,
                    out
                );
                let room = (target_lim - prev[c.joint]).abs();
                if room > 0.005 && room < LIMIT_TAPER_RAD && out.scale < 0.99 {
                    saw_taper = true;
                }
                st.commit();
                for j in 0..m.arm_dof {
                    let alpha = 1.0 - (-dt / taus[j]).exp();
                    q_meas[j] += alpha * (out.q_target[j] - q_meas[j]);
                }
                if (out.limited & limited::POSITION_LIMIT) != 0
                    && (out.limited & (1 << c.joint)) != 0
                {
                    hit_limit_tick = Some(tick);
                    // Hold 5 more ticks at the limit: must stay on limit without refusal or LAG_HOLD.
                    for extra in 0..5 {
                        let p2 = *st.q_ref();
                        let out2 = st.step(
                            &m,
                            &JogInput {
                                q_meas,
                                echo: p2,
                                twist: make_twist(&p2, 1.0),
                                frame: c.frame,
                                mode: c.mode,
                                dt_s: dt,
                                speed_scale: 1.0,
                            },
                        );
                        assert!(
                            out2.status == status::OK || out2.status == status::SINGULAR,
                            "{} hold {extra}: {out2:?}",
                            c.label
                        );
                        assert_eq!(out2.limited & limited::LAG_HOLD, 0, "{} hold {extra}", c.label);
                        assert_ne!(out2.limited & limited::POSITION_LIMIT, 0, "{} hold {extra}", c.label);
                        assert_ne!(out2.limited & (1 << c.joint), 0, "{} hold {extra}", c.label);
                        assert!(out2.scale < 1e-9, "{} hold {extra}: scale={}", c.label, out2.scale);
                        st.commit();
                    }
                    break;
                }
            }

            assert!(hit_limit_tick.is_some(), "{}: never reached J{} limit (q={:.4}, lim={:.4}, min_z={:.4})", c.label, c.joint + 1, st.q_ref()[c.joint], target_lim, m.min_floor_z(st.q_ref()));
            assert!(saw_taper, "{}: never observed speed taper inside 0.10 rad", c.label);
            let dist = (st.q_ref()[c.joint] - target_lim).abs();
            assert!(dist < 0.01, "{}: stopped too far from limit ({dist:.5} rad)", c.label);
            assert!(dist < 1e-6, "{}: step should land right on limit ({dist:.8} rad)", c.label);

            // Moving away works immediately on the very next tick with no POSITION_LIMIT.
            let q_lim = *st.q_ref();
            let out_away = st.step(
                &m,
                &JogInput {
                    q_meas: q_lim,
                    echo: q_lim,
                    twist: make_twist(&q_lim, -1.0),
                    frame: c.frame,
                    mode: c.mode,
                    dt_s: dt,
                    speed_scale: 1.0,
                },
            );
            assert!(
                out_away.status == status::OK || out_away.status == status::SINGULAR,
                "{}: escape failed {out_away:?}",
                c.label
            );
            assert_eq!(out_away.limited & limited::POSITION_LIMIT, 0, "{}: escape had POSITION_LIMIT", c.label);
            let moved_away = if c.upper {
                q_lim[c.joint] - out_away.q_target[c.joint]
            } else {
                out_away.q_target[c.joint] - q_lim[c.joint]
            };
            assert!(moved_away > 1e-3, "{}: escape moved only {moved_away:.6} rad", c.label);
        }
    };

    run_suite(&dm, &dm_cases, &[0.70, 0.70, 0.70, 0.185, 0.185, 0.185], [0.0, 0.0]);
    run_suite(&so, &so_cases, &[0.12, 0.12, 0.12, 0.12, 0.12], [0.0388353, 0.0]);
}

#[test]
fn pinned_joint_allows_orthogonal_motion_and_floor_bisection_clears_short_position_limit() {
    // 1) J5 pinned at upper limit: pure J1 rigid turn must advance freely (sub-1e-9 noise ignored).
    let m = make_model(&dm_cfg());
    let mut q_pin = B601_INSPECT;
    q_pin[4] = m.hi[4];
    let mut st = JogState::default();
    assert!(st.reseed(&m, &q_pin));
    let tcp = m.tcp_pose(&q_pin).p;
    let wz = 0.5;
    let out = st.step(
        &m,
        &JogInput {
            q_meas: q_pin,
            echo: q_pin,
            twist: [-wz * tcp[1], wz * tcp[0], 0.0, 0.0, 0.0, wz],
            frame: FRAME_BASE,
            mode: MODE_CARTESIAN,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out.status, status::OK, "{out:?}");
    assert_eq!(out.limited & limited::POSITION_LIMIT, 0, "pinned J5 must not block pure J1 turn: {out:?}");
    assert!(out.q_target[0] > 0.002, "expected J1 progress, got {}", out.q_target[0]);
    assert!(out.q_target[4] <= m.hi[4], "J5 must stay <= hi");

    // 2) Floor bisection stopping strictly short of a joint limit clears POSITION_LIMIT.
    let mut cfg_fl = dm_cfg();
    let q_low = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0, 0.0];
    let m_tmp = make_model(&cfg_fl);
    let min_z = m_tmp.min_floor_z(&q_low);
    // Put jog floor just below min_z so wrist pitch down hits floor BEFORE reaching J4 upper limit.
    cfg_fl.workspace.as_mut().unwrap().floor_z_m = (min_z - 0.005 - 0.0005) as f32;
    cfg_fl.limits[3].max_position = (q_low[3] + 0.015) as f32;
    let m_fl = make_model(&cfg_fl);
    let mut st_fl = JogState::default();
    assert!(st_fl.reseed(&m_fl, &q_low));
    let out_fl = st_fl.step(
        &m_fl,
        &JogInput {
            q_meas: q_low,
            echo: q_low,
            twist: [0.0, 0.0, 0.0, 1.5, 0.0, 0.0],
            frame: FRAME_BASE,
            mode: MODE_JOINT_RATE,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_fl.status, status::OK);
    if (out_fl.limited & limited::FLOOR) != 0 && out_fl.q_target[3] < m_fl.hi[3] - 1e-6 {
        assert_eq!(
            out_fl.limited & limited::POSITION_LIMIT,
            0,
            "floor stopped step short of J4 limit; POSITION_LIMIT must be clear: {out_fl:?}"
        );
    }
}
