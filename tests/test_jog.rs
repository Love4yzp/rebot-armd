//! WASM jog core (`src/jog`): step behaviour on both profiles, snapshot self-test rejection per
//! table row, and the native parity vectors the CI replays in WASM (`scripts/jog_wasm_parity.mjs`).
//! Set `ARMD_JOG_VECTORS_OUT=<file>` to write the vectors.

use armd::jog::selftest::probe_poses;
use armd::jog::snapshot::{served_period_s, JogModel, KinModelSpec, KinSnapshot};
use armd::jog::step::{status, FRAME_BASE, FRAME_CAMERA, FRAME_TOOL};
use armd::jog::{self_test, JogInput, JogState};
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

fn snapshot(cfg: &ArmConfig) -> KinSnapshot { KinSnapshot::from_config(cfg, Vec::new(), served_period_s(cfg)).unwrap() }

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
    JogInput { q_meas: *q, echo: *q, twist, frame, dt_s: 0.02, speed_scale: 1.0 }
}

#[test]
fn self_test_passes_on_both_profiles_with_modifications() {
    for cfg in [b601(), so101(), b601_modified(), so101_modified()] {
        let s = snapshot(&cfg);
        self_test(&cfg, &s, served_period_s(&cfg)).unwrap_or_else(|e| panic!("{e:?}"));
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
        ("r_end_cam", |s| s.r_end_cam[0][1] += 1e-9, 0),
        ("joint_mapping", |s| s.joint_names.swap(0, 1), 0),
        ("joint_mapping", |s| s.gripper_index = None, 0),
        ("correction", |s| if let KinModelSpec::Builtin { correction, .. } = &mut s.model { *correction = None; }, 1),
        ("tcp_offset", |s| s.tcp_offset[2] += 1e-9, 0),
        ("position_limits", |s| s.position_limits[2][1] = f32::from_bits(s.position_limits[2][1].to_bits() - 1), 0),
        ("servo_velocity_limits", |s| s.servo_max_velocity[0] *= 0.5, 0),
        ("servo_max_lead_rad", |s| s.servo_max_lead_rad *= 1.5, 0),
        ("served_period", |s| s.served_period_s = 0.025, 0),
    ];
    for cfg in [b601_modified(), so101_modified()] {
        let is_builtin = cfg.arm_model.chain().is_none();
        for (check, alter, only) in rows {
            if (*only == 1 && !is_builtin) || (*only == 2 && is_builtin) {
                continue;
            }
            let mut s = snapshot(&cfg);
            alter(&mut s);
            let err = self_test(&cfg, &s, served_period_s(&cfg)).expect_err(check);
            assert_eq!(err.check, *check, "{err:?}");
        }
        // a structurally broken snapshot fails at the rebuild
        let mut s = snapshot(&cfg);
        s.arm_joints.reverse();
        assert_eq!(self_test(&cfg, &s, served_period_s(&cfg)).unwrap_err().check, "rebuild");
    }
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
fn velocity_cap_and_lag_taper_limit_the_step() {
    let cfg = b601();
    let m = model(&cfg);
    let mut st = JogState::default();
    st.reseed(&m, &B601_INSPECT);
    // lag at 95 % of the lead in the direction of motion: the step is held
    let lead = f64::from(cfg.servo_max_lead_rad);
    let out = st.step(&m, &input(&B601_INSPECT, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE));
    let dq0: Vec<f64> = (0..6).map(|i| out.q_target[i] - B601_INSPECT[i]).collect();
    let j = (0..6).max_by(|a, b| dq0[*a].abs().total_cmp(&dq0[*b].abs())).unwrap();
    let mut meas = B601_INSPECT;
    meas[j] -= dq0[j].signum() * 0.95 * lead;
    let out = st.step(&m, &JogInput { q_meas: meas, ..input(&B601_INSPECT, [0.05, 0.0, 0.0, 0.0, 0.0, 0.0], FRAME_BASE) });
    assert_ne!(out.limited & armd::jog::step::limited::LAG_TAPER, 0);
    assert!(out.scale < 1e-9, "scale {}", out.scale);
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
fn joint_limit_clamp_is_refused_by_the_residual() {
    let mut cfg = b601();
    // J1 pinned at its upper limit: a sideways move needs J1 and must be refused
    cfg.limits[0].min_position = -0.001;
    cfg.limits[0].max_position = 0.0;
    let m = model(&cfg);
    let mut st = JogState::default();
    st.reseed(&m, &B601_INSPECT);
    let out = st.step(&m, &input(&B601_INSPECT, [0.0, 0.1, 0.0, 0.0, 0.0, 0.0], FRAME_BASE));
    assert_eq!(out.status, status::REFUSED, "{out:?}");
    assert_eq!(st.q_cand(), st.q_ref());
}

fn lcg(seed: &mut u64) -> f64 {
    *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    ((*seed >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
}

/// Native vectors: per profile the snapshot JSON, FK probes and step sequences with every output.
fn parity_vectors() -> Value {
    let mut profiles = Vec::new();
    for (name, cfg) in [("b601_dm", b601_modified()), ("so_arm101", so101_modified()), ("b601_dm_stock", b601()), ("so_arm101_stock", so101())] {
        let snap = snapshot(&cfg);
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
        for q0 in starts {
            let mut st = JogState::default();
            st.reseed(&m, &q0);
            let mut q = q0;
            let mut steps = Vec::new();
            for i in 0..40 {
                let twist: [f64; 6] = std::array::from_fn(|a| if a < 3 { 0.08 * lcg(&mut seed) } else { 0.6 * lcg(&mut seed) });
                let frame = (i % 3) as u8;
                let mut meas = q;
                meas[0] += 0.002 * lcg(&mut seed);
                let inp = JogInput { q_meas: meas, echo: q, twist, frame, dt_s: 0.02 + 0.01 * lcg(&mut seed).abs(), speed_scale: 0.5 + 0.5 * lcg(&mut seed).abs() };
                let out = st.step(&m, &inp);
                let commit = out.status == status::OK || out.status == status::SINGULAR;
                if commit {
                    st.commit();
                    q = out.q_target;
                }
                steps.push(json!({
                    "q_meas": inp.q_meas, "echo": inp.echo, "twist": inp.twist, "frame": inp.frame,
                    "dt_s": inp.dt_s, "speed_scale": inp.speed_scale,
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
fn parity_vectors_are_deterministic_and_exercise_statuses() {
    let a = parity_vectors();
    let b = parity_vectors();
    assert_eq!(a, b);
    let mut seen = std::collections::BTreeSet::new();
    let mut committed = 0;
    for p in a["profiles"].as_array().unwrap() {
        for s in p["sequences"].as_array().unwrap() {
            for st in s["steps"].as_array().unwrap() {
                seen.insert(st["status"].as_u64().unwrap());
                committed += usize::from(st["commit"].as_bool().unwrap());
            }
        }
    }
    assert!(committed > 100, "committed {committed}, statuses {seen:?}");
    if let Ok(path) = std::env::var("ARMD_JOG_VECTORS_OUT") {
        std::fs::write(&path, serde_json::to_vec(&a).unwrap()).unwrap();
        eprintln!("wrote {path}; statuses {seen:?}, committed {committed}");
    }
}

#[test]
fn abi_slot_handles_reseed_and_staleness() {
    use armd::wasm_api::jog::{self as abi, IO_FLAGS, IO_Q_RESEED, IO_Q_TARGET, IO_STATUS};
    let cfg = b601();
    let r: Value = serde_json::from_str(&abi::init_json("{not json")).unwrap();
    assert_eq!(r["ok"], false);
    assert_eq!(r["code"], "INVALID_COMMAND");
    let body = json!({"snapshot": snapshot(&cfg), "model_rev": "b-1-abcd0123", "build_id": abi::BUILD_ID, "kin_abi": 1});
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
