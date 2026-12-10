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

#[test]
fn a_calibration_captured_in_the_other_orientation_is_refused() {
    crate::camera_orientation::set_gate_for_test(180);
    crate::camera_orientation::set_calibration_rotation(Some(0));
    let e = crate::camera_orientation::view().unwrap_err();
    match e {
        crate::supervisor::ArmError::Detailed { status, code, message, details } => {
            assert_eq!((status, code.as_str()), (409, "CALIBRATION_ORIENTATION_MISMATCH"));
            assert!(message.contains("0°") && message.contains("180°"), "{message}");
            assert_eq!((details["calibration_rotation"].clone(), details["image_rotation"].clone()), (serde_json::json!(0), serde_json::json!(180)));
        }
        other => panic!("{other:?}"),
    }
    // calibration capture and apply stay possible: that is how the user recalibrates
    assert_eq!(crate::camera_orientation::view_for_capture().unwrap().rotation_deg, 180);
    crate::camera_orientation::set_calibration_rotation(Some(180));
    assert!(crate::camera_orientation::view().is_ok());
    crate::camera_orientation::set_calibration_rotation(None);
    assert!(crate::camera_orientation::view().is_ok(), "no calibration: nothing to mismatch");
    crate::camera_orientation::disable_gate();
}

#[test]
fn legacy_values_without_a_stamp_are_0_and_keep_their_fingerprint() {
    let s: GraspSetup = serde_json::from_value(serde_json::json!({"fx_px": 700.0})).unwrap();
    assert_eq!(s.capture_rotation_deg, None);
    assert!(serde_json::to_value(&s).unwrap().get("capture_rotation_deg").is_none());
    let m: CameraMount = serde_json::from_value(serde_json::json!({"flip": false, "rot_deg": 0.0, "tilt_deg": -38.0, "offset_m": null})).unwrap();
    assert_eq!(m.capture_rotation_deg, None);
    assert!(serde_json::to_value(&m).unwrap().get("capture_rotation_deg").is_none());
    assert!(GraspSetup { capture_rotation_deg: Some(90), ..Default::default() }.validate().is_err());
    // the x fingerprint at 0 is the pre-stamp formula (FNV-1a 64 of "x1|intr|q|offset")
    let (_, mount, _, _) = calibrated();
    let intr = serde_json::json!({"fx": 820.0, "fy": 818.0, "cx": 331.0, "cy": 170.5, "k1": 0.1, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0});
    let legacy_text = format!("x1|{}|{}|{}", serde_json::json!([820.0, 818.0, 331.0, 170.5, 0.1, 0.0, 0.0, 0.0, 0.0]),
        serde_json::json!(mount.q_end_cam), serde_json::json!(mount.offset_m));
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in legacy_text.bytes() { h ^= u64::from(b); h = h.wrapping_mul(0x0000_0100_0000_01b3); }
    assert_eq!(crate::calibration::x_fingerprint(Some(&intr), &mount), format!("{h:016x}"));
    let m180 = CameraMount { capture_rotation_deg: Some(180), ..mount };
    assert_ne!(crate::calibration::x_fingerprint(Some(&intr), &m180), format!("{h:016x}"));
}
