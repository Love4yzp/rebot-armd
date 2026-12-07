//! Tests for `ARMD_MOCK_SERVO_MODEL` (`src/supervisor/mock_servo.rs`):
//! presets (`damiao_posvel`, `feetech_sts3215`), JSON overrides, fail-closed parsing,
//! lead-gate activation on mock, non-mock driver isolation, and zero RT allocations.

mod common;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::atomic::Ordering;
use std::time::Duration;

use armd::model::{ArmConfig, MotionLimitReason};
use armd::supervisor::mock_servo::{MockServoModel, MAX_DELAY_TICKS, STS3215_QUANT_RAD};
use armd::{ArmSupervisor, SupervisorInner};

struct Counting;
thread_local! {
    static COUNTING_HERE: Cell<bool> = const { Cell::new(false) };
    static ALLOCS_HERE: Cell<usize> = const { Cell::new(0) };
}
fn add_alloc() {
    let _ = ALLOCS_HERE.try_with(|c| c.set(c.get() + 1));
}
fn counting() -> bool {
    COUNTING_HERE.try_with(|c| c.get()).unwrap_or(false)
}
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        if counting() {
            add_alloc();
        }
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        if counting() {
            add_alloc();
        }
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        if counting() {
            add_alloc();
        }
        unsafe { System.realloc(p, l, n) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

fn b601_torqued() -> SupervisorInner {
    let mut inner = common::sim_at(ArmConfig::rebot_dm(), &common::INSPECT);
    inner.motion_frame_timeout = Duration::from_secs(60);
    inner
}

fn admit_servo(inner: &mut SupervisorInner, tgt: Vec<f32>) {
    let epoch = inner.safety.epoch_id();
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).unwrap();
    SupervisorInner::servo(admitted, tgt, epoch).unwrap();
}

#[test]
fn default_mock_mirrors_commanded_without_servo_model() {
    let mut inner = b601_torqued();
    assert!(inner.mock_servo.is_none());
    let mut tgt = common::INSPECT.to_vec();
    tgt[0] += 0.25;
    admit_servo(&mut inner, tgt);
    for _ in 0..5 {
        inner.tick(0.02);
        assert_eq!(inner.measured_positions, inner.commanded_positions);
        assert_eq!(inner.measured_velocities, inner.commanded_velocities);
    }
}

#[test]
fn damiao_posvel_preset_tracks_first_order_lag_with_20ms_feedback() {
    let init = [0.0f32; 7];
    let mut model = MockServoModel::parse("damiao_posvel", 6, &init)
        .unwrap()
        .expect("damiao_posvel enabled");
    let alias = MockServoModel::parse("damiao_b601", 6, &init)
        .unwrap()
        .expect("damiao_b601 alias enabled");
    assert_eq!(model.params(), alias.params());
    assert!((model.params()[0].tau_s - 0.70).abs() < 1e-12);
    assert!((model.params()[2].tau_s - 0.70).abs() < 1e-12);
    assert!((model.params()[3].tau_s - 0.185).abs() < 1e-12);
    assert!((model.params()[5].tau_s - 0.185).abs() < 1e-12);
    assert_eq!(model.params()[0].feedback_hold_ticks, 1);

    let cmd = [1.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, -0.5];
    let v_cmd = [0.0f32; 7];
    let mut meas = init;
    let mut v_meas = [0.0f32; 7];
    let dt = 0.02;

    // 20 ms feedback: every tick updates measured_positions.
    model.step(&cmd, &v_cmd, dt, true, &mut meas, &mut v_meas);
    assert!(meas[0] > 0.0 && meas[3] > meas[0], "J4 faster than J1: {meas:?}");
    // Gripper (joint 6, non-arm) still mirrors commanded.
    assert_eq!(meas[6], -0.5);

    for _ in 1..35 {
        model.step(&cmd, &v_cmd, dt, true, &mut meas, &mut v_meas);
    }
    // After 35 ticks = 0.70 s (= 1 * tau_J1): J1 ~ 1 - e^-1 = 0.6321, J4 ~ 1 - e^(-0.7/0.185) = 0.9773
    let expect_j1 = 1.0 - (-0.70_f64 / 0.70).exp();
    let expect_j4 = 1.0 - (-0.70_f64 / 0.185).exp();
    assert!(
        (f64::from(meas[0]) - expect_j1).abs() < 1e-3,
        "J1 after 0.7s: {} vs {expect_j1}",
        meas[0]
    );
    assert!(
        (f64::from(meas[3]) - expect_j4).abs() < 1e-3,
        "J4 after 0.7s: {} vs {expect_j4}",
        meas[3]
    );
    assert!(v_meas[0] > 0.4 && v_meas[0] < 0.7, "J1 velocity: {}", v_meas[0]);
}

#[test]
fn feetech_sts3215_preset_exhibits_dead_band_stick_slip_delay_and_40ms_hold() {
    let init = [0.0f32; 6];
    let mut model = MockServoModel::parse("feetech_sts3215", 5, &init)
        .unwrap()
        .expect("feetech_sts3215 enabled");
    let p0 = model.params()[0];
    assert!((0.02..=0.05).contains(&p0.dead_band_rad));
    assert!((0.02..=0.05).contains(&p0.stick_rad));
    assert!(p0.stick_rad > p0.dead_band_rad);
    assert_eq!(p0.feedback_hold_ticks, 2);
    assert_eq!(p0.delay_ticks, 4);
    assert!((p0.quant_rad - STS3215_QUANT_RAD).abs() < 1e-12);

    let dt = 0.02;
    let v_cmd = [0.0f32; 6];
    let mut meas = init;
    let mut v_meas = [0.0f32; 6];

    // 1) Command inside break-away stiction (0.04 rad <= 0.05 rad): zero motion even after 20 ticks.
    let small_cmd = [0.04f32, 0.0, 0.0, 0.0, 0.0, 0.3];
    for _ in 0..20 {
        model.step(&small_cmd, &v_cmd, dt, true, &mut meas, &mut v_meas);
        assert_eq!(meas[0], 0.0, "must stay stuck below stick_rad");
        assert_eq!(meas[5], 0.3, "gripper joint mirrors commanded");
    }

    // 2) Step above break-away (0.12 rad): delayed for delay_ticks (4 ticks), then jumps and updates every 2nd tick (40 ms).
    let step_cmd = [0.12f32, 0.0, 0.0, 0.0, 0.0, 0.3];
    let mut hist = Vec::new();
    for _ in 0..40 {
        model.step(&step_cmd, &v_cmd, dt, true, &mut meas, &mut v_meas);
        hist.push(meas[0]);
    }
    // During pure delay (first 4 ticks), measured position has not moved yet.
    assert!(hist[..4].iter().all(|&x| x == 0.0), "expected delay before motion: {:?}", &hist[..8]);
    // After delay, motion occurs and settles within dead_band_rad of 0.12 (0.03 rad).
    let final_q = *hist.last().unwrap();
    assert!((0.08..=0.12).contains(&final_q), "settled inside dead band: {final_q}");
    assert!((0.12 - final_q) >= 0.02, "dead band leaves non-zero steady error: {}", 0.12 - final_q);

    // 40 ms feedback hold: verify odd/even pairs are held constant while moving.
    let mut held_pairs = 0;
    let mut updates = 0;
    for k in 1..20 {
        if hist[k] != hist[k - 1] {
            updates += 1;
            // After an update, the next tick must hold the same value.
            if k + 1 < 20 && hist[k + 1] == hist[k] {
                held_pairs += 1;
            }
        }
    }
    assert!(updates >= 2 && held_pairs >= 2, "expected 40 ms hold updates={updates} held_pairs={held_pairs} hist={:?}", &hist[..20]);

    // Quantization check: every reported sample is a multiple of STS3215_QUANT_RAD.
    for &q in &hist {
        let steps = (f64::from(q) / STS3215_QUANT_RAD).round();
        assert!((f64::from(q) - steps * STS3215_QUANT_RAD).abs() < 1e-5, "unquantized sample {q}");
    }
}

#[test]
fn json_overrides_and_fail_closed_validation() {
    let init = [0.0f32; 7];
    // Off / none / empty disable cleanly.
    for off in ["", "   ", "off", "OFF", "none"] {
        assert!(MockServoModel::parse(off, 6, &init).unwrap().is_none());
    }

    // Preset + partial per-joint and scalar overrides.
    let spec = r#"{"preset":"feetech_sts3215","tau_s":[0.08,0.10],"delay_ticks":2,"feedback_hold_ticks":3}"#;
    let m = MockServoModel::parse(spec, 5, &init).unwrap().unwrap();
    assert!((m.params()[0].tau_s - 0.08).abs() < 1e-12);
    assert!((m.params()[1].tau_s - 0.10).abs() < 1e-12);
    assert!((m.params()[2].tau_s - 0.12).abs() < 1e-12);
    assert_eq!(m.params()[0].delay_ticks, 2);
    assert_eq!(m.params()[4].feedback_hold_ticks, 3);
    assert!((m.params()[0].stick_rad - 0.05).abs() < 1e-12);

    // Standalone JSON without preset.
    let raw = r#"{"tau_s":0.25,"dead_band_rad":0.02}"#;
    let m2 = MockServoModel::parse(raw, 4, &init).unwrap().unwrap();
    assert!((m2.params()[0].tau_s - 0.25).abs() < 1e-12);
    // stick_rad auto-promoted to >= dead_band_rad when omitted.
    assert!((m2.params()[0].stick_rad - 0.02).abs() < 1e-12);

    // Negative failure paths: invalid preset, unknown JSON field, negative tau, stick < dead_band,
    // delay > MAX_DELAY_TICKS, zero hold ticks, wrong array length.
    let bad_specs = [
        "bogus_preset",
        r#"{"unknown_key": 1}"#,
        r#"{"tau_s": -0.1}"#,
        r#"{"dead_band_rad": 0.05, "stick_rad": 0.02}"#,
        &format!(r#"{{"delay_ticks": {}}}"#, MAX_DELAY_TICKS + 1),
        r#"{"feedback_hold_ticks": 0}"#,
        r#"{"tau_s": []}"#,
        r#"{"tau_s": [0.1,0.1,0.1,0.1,0.1,0.1,0.1]}"#,
        "{not valid json",
    ];
    for bad in bad_specs {
        assert!(MockServoModel::parse(bad, 6, &init).is_err(), "should fail closed: {bad}");
    }
}

#[test]
fn lead_gate_engages_on_mock_when_servo_model_is_active() {
    let mut inner = b601_torqued();
    inner.set_mock_servo_spec(Some("damiao_posvel")).unwrap();
    let lead = inner.config.servo_max_lead_rad; // 0.2 rad
    let mut target = common::INSPECT.to_vec();
    let mut saw_lead_limit = false;
    // Stream progressively advancing targets faster than J1 (tau=0.7s) can follow.
    for k in 1..=60 {
        target[0] = common::INSPECT[0] + (k as f32) * 0.015;
        admit_servo(&mut inner, target.clone());
        inner.tick(0.02);
        let lag = (inner.commanded_positions[0] - inner.measured_positions[0]).abs();
        assert!(
            lag <= lead + 0.02,
            "tick {k}: lag {lag} exceeded lead cap {lead} + step margin"
        );
        if inner
            .motion_limit
            .as_ref()
            .is_some_and(|ml| ml.reason == MotionLimitReason::Lead)
        {
            saw_lead_limit = true;
        }
    }
    assert!(saw_lead_limit, "expected armd lead gate to engage on mock with damiao_posvel");
}

#[tokio::test]
async fn non_mock_driver_clears_and_ignores_mock_servo_model() {
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    sup.set_mock_servo_spec(Some("damiao_posvel")).await.unwrap();
    assert!(sup.inner().read().await.mock_servo.is_some());

    let drv = common::TestArm::new();
    sup.try_set_driver(Box::new(drv.clone())).await.unwrap();
    assert!(
        sup.inner().read().await.mock_servo.is_none(),
        "installing a hardware driver must clear mock_servo"
    );

    // Subsequent setter calls are no-ops when a driver is attached.
    sup.set_mock_servo_spec(Some("feetech_sts3215")).await.unwrap();
    assert!(sup.inner().read().await.mock_servo.is_none());
}

#[test]
fn mock_servo_step_is_alloc_free_on_rt_tick() {
    for preset in ["damiao_posvel", "feetech_sts3215"] {
        let mut inner = b601_torqued();
        inner.set_mock_servo_spec(Some(preset)).unwrap();
        // Warm up once before counting (e.g., observation buffers).
        let mut tgt = common::INSPECT.to_vec();
        tgt[0] += 0.08;
        admit_servo(&mut inner, tgt);
        inner.tick(0.02);

        ALLOCS_HERE.with(|c| c.set(0));
        COUNTING_HERE.with(|c| c.set(true));
        for k in 0..100 {
            if let Some(model) = inner.mock_servo.as_mut() {
                inner.commanded_positions[0] = common::INSPECT[0] + (k as f32) * 0.005;
                model.step(
                    &inner.commanded_positions,
                    &inner.commanded_velocities,
                    0.02,
                    true,
                    &mut inner.measured_positions,
                    &mut inner.measured_velocities,
                );
            }
        }
        COUNTING_HERE.with(|c| c.set(false));
        let allocs = ALLOCS_HERE.with(|c| c.get());
        assert_eq!(allocs, 0, "preset {preset} allocated {allocs} times during step");
        // Verify ordering import is used (keeps clippy clean)
        let _ = Ordering::Relaxed;
    }
}
