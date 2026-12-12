//! Camera model with the image orientation (CO-D3): stored calibration values are used as they
//! are; a calibration captured in another orientation is refused before a model is built.

use crate::camera_orientation::CamView;
use crate::grasp::{CamModel, GraspSetup};
use crate::kinematics::{self as k, Pose};
use crate::model::CameraMount;

fn calibrated() -> (crate::chain::ArmModel, CameraMount, GraspSetup, Pose) {
    let mount = CameraMount {
        offset_m: Some([-0.0731, 0.0005, 0.066]),
        q_end_cam: Some(k::r_to_quat(&k::cam_mount(false, 0.0, -38.0))),
        ..Default::default()
    };
    let setup = GraspSetup { fx_px: 820.0, fy_px: 818.0, cx_px: Some(331.0), cy_px: Some(170.5), ..Default::default() };
    let pose = Pose::new(crate::grasp::look_down(&k::IDENTITY), [0.25, 0.05, 0.22]);
    (crate::chain::ArmModel::REBOT_DEV_ARM, mount, setup, pose)
}

#[test]
fn stored_values_are_used_as_they_are_in_every_view() {
    let (arm, mount, setup, _) = calibrated();
    let at = |rot| CamModel::resolved(&arm, &setup, &mount, &CamView { epoch: 1, instance_id: Some("i".into()), rotation_deg: rot });
    let (m0, m180) = (at(0), at(180));
    assert_eq!((m0.rec, m0.cx, m0.cy), (m180.rec, m180.cx, m180.cy));
    assert_eq!(m0.rec, arm.r_end_cam(&mount, setup.camera_tilt_deg));
    assert_eq!((m0.cx, m0.cy), (331.0, 170.5));
}

fn mismatch(r: Result<(), crate::supervisor::ArmError>) -> (serde_json::Value, serde_json::Value) {
    match r {
        Err(crate::supervisor::ArmError::Detailed { status: 409, code, details, .. }) if code == "CALIBRATION_ORIENTATION_MISMATCH" =>
            (details["calibration_rotation"].clone(), details["image_rotation"].clone()),
        other => panic!("{other:?}"),
    }
}

#[test]
fn the_calibration_record_decides_and_a_legacy_calibration_at_180_is_unknown() {
    use crate::camera_orientation::check_calibration as check;
    crate::camera_orientation::set_gate_for_test(180);
    let v180 = crate::camera_orientation::view().unwrap();
    assert!(check(&v180, Some(180), true).is_ok());
    assert_eq!(mismatch(check(&v180, Some(0), true)), (serde_json::json!(0), serde_json::json!(180)));
    // no record (pre-1.6.8 calibration) at 180: unknown, only recalibration fixes it
    assert_eq!(mismatch(check(&v180, None, true)), (serde_json::Value::Null, serde_json::json!(180)));
    // presets (no camera calibration): nothing to mismatch
    assert!(check(&v180, Some(0), false).is_ok());
    crate::camera_orientation::set_gate_for_test(0);
    let v0 = crate::camera_orientation::view().unwrap();
    assert!(check(&v0, None, true).is_ok(), "legacy at 0 counts as 0");
    assert_eq!(mismatch(check(&v0, Some(180), true)), (serde_json::json!(180), serde_json::json!(0)));
    crate::camera_orientation::disable_gate();
    assert!(check(&crate::camera_orientation::view().unwrap(), Some(180), true).is_ok(), "no service: static view");
}

#[test]
fn x_fingerprint_is_the_pre_record_formula() {
    let (_, mount, _, _) = calibrated();
    let intr = serde_json::json!({"fx": 820.0, "fy": 818.0, "cx": 331.0, "cy": 170.5, "k1": 0.1, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0});
    let legacy_text = format!("x1|{}|{}|{}", serde_json::json!([820.0, 818.0, 331.0, 170.5, 0.1, 0.0, 0.0, 0.0, 0.0]),
        serde_json::json!(mount.q_end_cam), serde_json::json!(mount.offset_m));
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in legacy_text.bytes() { h ^= u64::from(b); h = h.wrapping_mul(0x0000_0100_0000_01b3); }
    assert_eq!(crate::calibration::x_fingerprint(Some(&intr), &mount), format!("{h:016x}"));
}
