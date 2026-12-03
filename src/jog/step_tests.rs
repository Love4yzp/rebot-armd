//! Unit tests for smoothed lag taper (offset compensation, low-pass filtering,
//! rate-limited recovery, immediate fail-safe fall, and reseed/commit isolation).

use super::{
    limited, status, JogInput, JogState, FRAME_BASE, TAPER_END, TAPER_LAG_TAU_S,
    TAPER_RISE_RATE_PER_S, TAPER_START,
};
use crate::jog::snapshot::{served_period_s, JogModel, KinSnapshot, JOG_MAX_DOF};
use crate::model::ArmConfig;

const B601_INSPECT: [f64; JOG_MAX_DOF] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0, 0.0];
const SO_INSPECT: [f64; JOG_MAX_DOF] = [0.0, -0.45, 0.45, 0.95, 0.0, 0.0, 0.0, 0.0];

fn make_model(cfg: &ArmConfig) -> JogModel {
    let snap = KinSnapshot::from_config(cfg, Vec::new(), served_period_s(cfg), Vec::new()).unwrap();
    JogModel::from_snapshot(&snap).unwrap()
}

fn so_model() -> JogModel {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
    let cfg = ArmConfig::from_profile_file(p).expect("so_arm101 profile");
    make_model(&cfg)
}

fn b601_model() -> JogModel {
    make_model(&ArmConfig::rebot_dm())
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
fn offset_compensation_removes_static_bias_and_keeps_clamped_safety_bound() {
    let m = so_model();
    let lead = m.lead;
    let taper_start_rad = TAPER_START * lead;
    let max_offset = 0.6 * taper_start_rad;
    let twist = [0.0, 0.0, 0.09, 0.0, 0.0, 0.0]; // z_up at 30% of 0.30 m/s
    let (j, dir) = dominant_joint(&m, &SO_INSPECT, twist);

    // Static servo bias of 0.044 rad opposite to motion direction (matches SO J3 static offset).
    let static_bias = 0.044;
    assert!(static_bias < max_offset);
    let dynamic_lag = 0.095; // below 0.12 rad start threshold on its own, 0.139 rad with bias

    // Uncompensated: total lag 0.139 rad > 0.12 rad triggers LAG_TAPER.
    let mut uncomp = JogState::default();
    assert!(uncomp.reseed(&m, &SO_INSPECT));
    let mut meas_raw = SO_INSPECT;
    meas_raw[j] -= dir * (static_bias + dynamic_lag);
    let out_raw = uncomp.step(
        &m,
        &JogInput {
            q_meas: meas_raw,
            echo: SO_INSPECT,
            twist,
            frame: FRAME_BASE,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_raw.status, status::OK);
    assert_ne!(out_raw.limited & limited::LAG_TAPER, 0);
    assert!(out_raw.scale < 0.75, "expected uncompensated taper, got {}", out_raw.scale);

    // Arming offset compensation: offset = clamp(seed - meas_at_arm, -max_offset, max_offset).
    let mut meas_at_arm = SO_INSPECT;
    meas_at_arm[j] -= dir * static_bias;
    let offset = (SO_INSPECT[j] - meas_at_arm[j]).clamp(-max_offset, max_offset);
    assert!((offset - dir * static_bias).abs() < 1e-12);

    let mut comp = JogState::default();
    assert!(comp.reseed(&m, &SO_INSPECT));
    let mut meas_comp = meas_raw;
    meas_comp[j] += offset;
    let out_comp = comp.step(
        &m,
        &JogInput {
            q_meas: meas_comp,
            echo: SO_INSPECT,
            twist,
            frame: FRAME_BASE,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_eq!(out_comp.status, status::OK);
    assert_eq!(out_comp.limited & limited::LAG_TAPER, 0);
    assert!((out_comp.scale - 1.0).abs() < 1e-12, "scale {}", out_comp.scale);

    // Negative safety check: even with a huge arming mismatch clamped to ±max_offset,
    // a real stall lag above TAPER_END * lead + max_offset still drives scale to 0.
    let clamped_off = (dir * 0.50_f64).clamp(-max_offset, max_offset);
    assert!((clamped_off.abs() - max_offset).abs() < 1e-12);
    let mut stalled = SO_INSPECT;
    stalled[j] = SO_INSPECT[j] - dir * (TAPER_END * lead + max_offset + 0.01) + clamped_off;
    let mut safe_st = JogState::default();
    assert!(safe_st.reseed(&m, &SO_INSPECT));
    let out_stall = safe_st.step(
        &m,
        &JogInput {
            q_meas: stalled,
            echo: SO_INSPECT,
            twist,
            frame: FRAME_BASE,
            dt_s: 0.02,
            speed_scale: 1.0,
        },
    );
    assert_ne!(out_stall.limited & limited::LAG_TAPER, 0);
    assert!(out_stall.scale < 1e-9, "clamped offset must preserve taper stop: {}", out_stall.scale);
}

#[test]
fn lag_low_pass_filters_chatter_and_resets_on_reseed_and_fence() {
    let m = so_model();
    let lead = m.lead;
    let twist = [0.0, 0.0, 0.09, 0.0, 0.0, 0.0];
    let (j, dir) = dominant_joint(&m, &SO_INSPECT, twist);
    let dt = 0.02;
    let alpha = dt / (TAPER_LAG_TAU_S + dt);

    let mut st = JogState::default();
    assert!(st.reseed(&m, &SO_INSPECT));

    // Seed LPF at 0.08 rad lag (below 0.12 rad start).
    let mut meas = SO_INSPECT;
    meas[j] = SO_INSPECT[j] - dir * 0.08;
    let out0 = st.step(
        &m,
        &JogInput { q_meas: meas, echo: SO_INSPECT, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
    );
    assert_eq!(out0.limited & limited::LAG_TAPER, 0);
    assert!((out0.scale - 1.0).abs() < 1e-12);
    st.commit();

    // Uncommitted probe step with a huge spike must NOT advance committed LPF state.
    let q_ref = *st.q_ref();
    let mut spike = q_ref;
    spike[j] = q_ref[j] - dir * 0.145;
    let _probe = st.step(
        &m,
        &JogInput { q_meas: spike, echo: q_ref, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
    );
    assert!((st.lag_lpf[j] - dir * 0.08).abs() < 1e-12, "uncommitted step must not mutate lag_lpf");

    // Single deadband spike to 0.145 rad is smoothed to 0.08 + alpha * (0.145 - 0.08) ≈ 0.0908 < 0.12.
    let expected_lpf = 0.08 + alpha * (0.145 - 0.08);
    assert!(expected_lpf < TAPER_START * lead);
    let out1 = st.step(
        &m,
        &JogInput { q_meas: spike, echo: q_ref, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
    );
    assert_eq!(out1.limited & limited::LAG_TAPER, 0, "single 0.145 rad spike should be filtered below 0.12");
    assert!((out1.scale - 1.0).abs() < 1e-12);
    st.commit();
    assert!((st.lag_lpf[j].abs() - expected_lpf).abs() < 1e-12);

    // Sustained 0.16 rad lag converges past 0.12 rad and engages taper smoothly.
    let mut engaged = false;
    for _ in 0..12 {
        let q = *st.q_ref();
        let mut m_high = q;
        m_high[j] = q[j] - dir * 0.16;
        let out = st.step(
            &m,
            &JogInput { q_meas: m_high, echo: q, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
        );
        st.commit();
        if out.limited & limited::LAG_TAPER != 0 {
            engaged = true;
            assert!(out.scale < 1.0 && out.scale > 0.0);
        }
    }
    assert!(engaged, "sustained 0.16 rad lag must engage taper");
    assert!(st.taper_scale < 1.0);

    // Reseed resets LPF and taper scale immediately: zero-lag step runs at full scale 1.0.
    assert!(st.reseed(&m, &SO_INSPECT));
    assert!(!st.lag_lpf_valid);
    assert!((st.taper_scale - 1.0).abs() < 1e-12);
    let out_after_reseed = st.step(
        &m,
        &JogInput { q_meas: SO_INSPECT, echo: SO_INSPECT, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
    );
    assert_eq!(out_after_reseed.limited & limited::LAG_TAPER, 0);
    assert!((out_after_reseed.scale - 1.0).abs() < 1e-12);
    st.commit();

    // Fence also resets taper state.
    st.fence();
    assert!(!st.lag_lpf_valid);
    assert!((st.taper_scale - 1.0).abs() < 1e-12);
}

#[test]
fn lag_taper_rate_limited_rise_and_immediate_fall() {
    let m = b601_model();
    let lead = m.lead;
    let twist = [0.05, 0.0, 0.0, 0.0, 0.0, 0.0];
    let (j, dir) = dominant_joint(&m, &B601_INSPECT, twist);
    let dt = 0.02;
    let max_rise = TAPER_RISE_RATE_PER_S * dt;

    let mut st = JogState::default();
    assert!(st.reseed(&m, &B601_INSPECT));

    // Step 1: initial lag at 0.85 * lead -> raw taper = (0.90 - 0.85) / 0.30 = 1/6.
    let mut meas_hi = B601_INSPECT;
    meas_hi[j] = B601_INSPECT[j] - dir * 0.85 * lead;
    let out0 = st.step(
        &m,
        &JogInput { q_meas: meas_hi, echo: B601_INSPECT, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
    );
    let expected0 = (TAPER_END - 0.85) / (TAPER_END - TAPER_START);
    assert_ne!(out0.limited & limited::LAG_TAPER, 0);
    assert!((out0.scale - expected0).abs() < 1e-12, "scale {} != {}", out0.scale, expected0);
    st.commit();

    // Steps 2..5: lag drops to 0 immediately, so filtered lag falls below 0.60 * lead after a few frames;
    // scale must rise monotonically by at most TAPER_RISE_RATE_PER_S * dt per step.
    let mut prev = out0.scale;
    for step_idx in 0..8 {
        let q = *st.q_ref();
        let out = st.step(
            &m,
            &JogInput { q_meas: q, echo: q, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
        );
        assert!(out.scale >= prev - 1e-12, "step {step_idx}: scale dropped unexpectedly {} < {}", out.scale, prev);
        assert!(
            out.scale - prev <= max_rise + 1e-12,
            "step {step_idx}: rise {} exceeded max_rise {}",
            out.scale - prev,
            max_rise
        );
        if out.scale < 1.0 {
            assert_ne!(out.limited & limited::LAG_TAPER, 0, "step {step_idx}: LAG_TAPER must remain set while recovering");
            assert_ne!(out.limited & (1 << j), 0, "step {step_idx}: bounding joint bit must remain set while recovering");
        }
        st.commit();
        prev = out.scale;
    }
    assert!(prev > expected0 && prev < 1.0, "expected partial recovery after 8 steps, got {prev}");

    // Mid-recovery immediate fall (fail-safe): inject huge lag so filtered lag jumps past TAPER_END * lead.
    let q_mid = *st.q_ref();
    let mut meas_stall = q_mid;
    // Pick raw lag so that LPF output exceeds TAPER_END * lead in a single step:
    // lpf_next = lpf + alpha * (raw - lpf) > 0.95 * lead.
    let alpha = dt / (TAPER_LAG_TAU_S + dt);
    let raw_needed = (0.95 * lead - (1.0 - alpha) * st.lag_lpf[j].abs()) / alpha;
    meas_stall[j] = q_mid[j] - dir * raw_needed;
    let out_fall = st.step(
        &m,
        &JogInput { q_meas: meas_stall, echo: q_mid, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
    );
    assert_ne!(out_fall.limited & limited::LAG_TAPER, 0);
    assert!(
        out_fall.scale < 1e-9,
        "fail-safe fall must drop immediately from {prev} to 0.0, got {}",
        out_fall.scale
    );
    st.commit();

    // Continue recovering at zero lag until scale reaches 1.0 and LAG_TAPER clears.
    let mut reached_full = false;
    for _ in 0..40 {
        let q = *st.q_ref();
        let out = st.step(
            &m,
            &JogInput { q_meas: q, echo: q, twist, frame: FRAME_BASE, dt_s: dt, speed_scale: 1.0 },
        );
        st.commit();
        if (out.scale - 1.0).abs() < 1e-12 {
            assert_eq!(out.limited & limited::LAG_TAPER, 0);
            reached_full = true;
            break;
        }
    }
    assert!(reached_full, "scale must eventually recover to 1.0");
}
