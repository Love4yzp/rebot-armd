use super::*;
use crate::grasp::{evaluate_gate, HeightSpan, JawGatePass};
use crate::macro_action::SubDone;

fn projected(axis: [f64; 2], cap: f64) -> Result<JawGatePass, Stop> {
    let frame = frame(json!([
        mask("other", 0.1, 0.1, 0.05, 0.05),
        mask("cup", 0.5, 0.5, 0.5, 0.1)
    ]));
    let f = track_ibvs_detection(0.5, 0.5, 0.05, "cup", &frame)?.unwrap();
    let capture = Pose::new(k::rpy_to_r(0.0, 0.0, 0.0), [0.0, 0.0, 0.3]);
    let view = aperture::view(&frame, f, capture)?;
    assert_eq!(view.det.label, "cup");
    let span = HeightSpan {
        lo_z: 0.10,
        hi_z: 0.10,
        source: "test",
    };
    evaluate_gate(
        &cam(),
        &[view],
        span,
        [0.01, 0.0],
        axis,
        0.0,
        0.075,
        Some(cap),
    )
}

#[test]
fn final_axis_and_effective_width_limit_decide_jaw_fit() {
    let pass = projected([0.0, 1.0], 0.06).unwrap();
    near(pass.fit().unwrap().width_m, 0.020);
    near(aperture::preopen_target(&pass, 0.010).unwrap(), 0.030);
    let floor = pass.fit().unwrap().min_opening_m;
    let command = aperture::preopen_target(&pass, 0.0).unwrap() as f32;
    assert!(f64::from(command) > floor);
    assert!(matches!(projected([1.0, 0.0], 0.06), Err(Stop::Fail(code, _)) if code == "TOO_WIDE"));
    assert!(matches!(projected([0.0, 1.0], 0.019), Err(Stop::Fail(code, _)) if code == "TOO_WIDE"));
}

#[test]
fn preopen_requires_measured_and_commanded_clearance() {
    let pass = projected([0.0, 1.0], 0.060).unwrap();
    let mut policy = GripperPolicy::rebot_dm();
    let done = |gap| SubDone {
        settled: Some(true),
        holding: None,
        gripper_gap_rad: gap,
        at: Instant::now(),
    };
    let verify =
        |p: &GripperPolicy, width, gap| aperture::verify_feedback(&pass, p, width, done(gap));
    assert!(
        matches!(verify(&policy, 0.05, Some(5.0)), Err(Stop::Fail(code, _)) if code == "NO_WIDTH_EVIDENCE")
    );
    policy.jaw_opening = Some(crate::model::JawOpening {
        calibrated: true,
        ..crate::model::JawOpening::sim_default()
    });
    for gap in [None, Some(f32::NAN)] {
        assert!(
            matches!(verify(&policy, 0.05, gap), Err(Stop::Fail(code, _)) if code == "NO_WIDTH_EVIDENCE")
        );
    }
    let measured = |m| Some((policy.closed_rad - policy.j7_for(m)).abs());
    // A reading 1 µm below the floor still displays as 0.0030 m per side.
    let floor = pass.fit().unwrap().min_opening_m;
    let command = aperture::preopen_target(&pass, 0.0).unwrap();
    assert!(matches!(
        verify(&policy, command, measured((floor - 1e-6) as f32)),
        Err(Stop::Fail(code, msg)) if code == "OPENING" && msg.contains("0.0030 m per side")
    ));
    assert!(
        matches!(verify(&policy, 0.05, measured(0.020)), Err(Stop::Fail(code, _)) if code == "OPENING")
    );
    assert!(
        matches!(verify(&policy, 0.020, measured(0.05)), Err(Stop::Fail(code, _)) if code == "OPENING")
    );
    verify(&policy, 0.050, measured(0.040)).unwrap();
}

#[test]
fn correction_and_backtracking_require_both_starts_inside_budget() {
    let (input, mut setup, envelope, commanded) = centering_fixture(0.30, 0.20);
    setup.max_step_m = 0.003;
    let mut measured = commanded;
    measured.p[0] += 0.002;
    for offset in [-0.003, 0.005] {
        let mut goal = commanded;
        goal.p[0] += offset;
        assert!(!within_step(&input, &measured, &goal, setup.max_step_m));
    }
    assert!(within_step(&input, &measured, &commanded, setup.max_step_m));
    measured.p[0] += 0.005;
    let f = IbvsFeature {
        center_u_norm: 0.90,
        ..feature()
    };
    assert!(matches!(
        select_motion(&input, measured, f, &cam(), &setup, &envelope, CenteringProgress::default()),
        Err(Stop::Fail(code, _)) if code == "CENTRING_FAILED"
    ));
}
