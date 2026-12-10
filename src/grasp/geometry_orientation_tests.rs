//! The 0 <-> 180 image delta in the shared camera model ([`CamModel::resolved`], `crate::camera_orientation`).

use crate::camera_orientation::turned;
use crate::grasp::{CamModel, GraspSetup};
use crate::kinematics::{self as k, Pose};
use crate::model::CameraMount;

fn v(deg: u16) -> crate::camera_orientation::CamView { crate::camera_orientation::CamView::capture_basis(deg) }
fn close(a: [f64; 2], b: [f64; 2], tol: f64) -> bool { (a[0] - b[0]).abs() < tol && (a[1] - b[1]).abs() < tol }
fn close3(a: [f64; 3], b: [f64; 3]) -> bool { a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9) }
fn same_r(a: &k::Mat3, b: &k::Mat3) -> bool { (0..3).all(|r| (0..3).all(|c| (a[r][c] - b[r][c]).abs() < 1e-9)) }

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
fn off_centre_box_ray_and_projection_agree_across_0_and_180() {
    let (arm, mount, setup, pose) = calibrated();
    let cam0 = CamModel::resolved(&arm, &setup, &mount, &v(0));
    // an off-centre box centre in the 0° image and the table point under it
    let px0 = [140.0, 95.0];
    let table = cam0.plane_point(&pose, px0, 0.0).expect("ray meets the table");
    // the camera turned 180°: the same point is at (W - x, H - y) of the new image
    let cam180 = CamModel::resolved(&arm, &setup, &mount, &v(180));
    let px180 = cam180.project(&pose, &table).unwrap();
    assert!(close(px180, [640.0 - px0[0], 360.0 - px0[1]], 1e-6), "{px180:?}");
    let back = cam180.plane_point(&pose, px180, 0.0).unwrap();
    assert!(close3(back, table), "{back:?} vs {table:?}");
    // the optical axis does not move, only the image axes turn
    assert!(close3(k::column(&cam180.rec, 2), k::column(&cam0.rec, 2)));
    assert!(close3(k::column(&cam180.rec, 0), k::column(&cam0.rec, 0).map(|v| -v)));
    assert!(close([cam180.cx, cam180.cy], [640.0 - 331.0, 360.0 - 170.5], 1e-12));
}

#[test]
fn calibration_captured_at_180_double_rotation_is_identity() {
    let (arm, mount, setup, pose) = calibrated();
    let cam0 = CamModel::resolved(&arm, &setup, &mount, &v(0));
    let cam180 = CamModel::resolved(&arm, &setup, &mount, &v(180));
    // the same calibration as measured in the 180° image, stamped 180
    let r = k::quat_to_r(mount.q_end_cam.as_ref().unwrap());
    let r180 = r.map(|row| [-row[0], -row[1], row[2]]);
    let mount180 = CameraMount { q_end_cam: Some(k::r_to_quat(&r180)), capture_rotation_deg: Some(180), ..mount.clone() };
    let setup180 = GraspSetup { cx_px: Some(640.0 - 331.0), cy_px: Some(360.0 - 170.5), capture_rotation_deg: Some(180), ..setup.clone() };
    let at180 = CamModel::resolved(&arm, &setup180, &mount180, &v(180));
    let at0 = CamModel::resolved(&arm, &setup180, &mount180, &v(0));
    assert!(same_r(&at180.rec, &cam180.rec) && close([at180.cx, at180.cy], [cam180.cx, cam180.cy], 1e-9));
    assert!(same_r(&at0.rec, &cam0.rec) && close([at0.cx, at0.cy], [cam0.cx, cam0.cy], 1e-9));
    let p = cam0.plane_point(&pose, [500.0, 300.0], 0.0).unwrap();
    assert!(close(at0.project(&pose, &p).unwrap(), [500.0, 300.0], 1e-6));
    assert!(turned(0, 180) && turned(180, 0) && !turned(180, 180) && !turned(0, 0));
}

#[test]
fn grip_pixel_follows_the_image_and_presets_are_sensor_frame() {
    let (arm, mount, setup, _) = calibrated();
    let setup = GraspSetup { grip_pixel_norm: [0.42, 0.81], ..setup };
    assert_eq!(CamModel::resolved(&arm, &setup, &mount, &v(0)).grip_norm(&setup), [0.42, 0.81]);
    let g = CamModel::resolved(&arm, &setup, &mount, &v(180)).grip_norm(&setup);
    assert!(close(g, [0.58, 0.19], 1e-12));
    let s180 = GraspSetup { capture_rotation_deg: Some(180), ..setup.clone() };
    assert_eq!(CamModel::resolved(&arm, &s180, &mount, &v(180)).grip_norm(&s180), [0.42, 0.81]);
    // a preset mount (no q_end_cam) describes the sensor: a stamp does not apply to it
    let preset = CameraMount { rot_deg: 180.0, capture_rotation_deg: Some(180), ..Default::default() };
    let raw = arm.r_end_cam(&preset, 0.0);
    assert!(same_r(&CamModel::resolved(&arm, &setup, &preset, &v(0)).rec, &raw));
    assert!(!same_r(&CamModel::resolved(&arm, &setup, &preset, &v(180)).rec, &raw));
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

#[test]
fn a_setup_write_in_another_image_rebases_the_kept_image_fields() {
    let (arm, mount, setup, _) = calibrated();
    let setup = GraspSetup { grip_pixel_norm: [0.42, 0.81], ..setup };
    // the client works in the 180° image and moves only the grip pixel
    let out = setup.patched(&serde_json::json!({"capture_rotation_deg": 180, "grip_pixel_norm": [0.5, 0.25]})).unwrap();
    assert_eq!(out.capture_rotation_deg, Some(180));
    assert_eq!(out.grip_pixel_norm, [0.5, 0.25]);
    assert_eq!((out.cx_px, out.cy_px), (Some(640.0 - 331.0), Some(360.0 - 170.5)));
    // the camera model of the stored values is unchanged by the rebase
    let a = CamModel::resolved(&arm, &setup, &mount, &v(0));
    let b = CamModel::resolved(&arm, &out, &mount, &v(0));
    assert!(close([a.cx, a.cy], [b.cx, b.cy], 1e-9));
    assert!(close(b.grip_norm(&out), [0.5, 0.75], 1e-12));
    // without a stamp the stored basis stays; an invalid stamp is refused
    assert_eq!(out.patched(&serde_json::json!({"grip_pixel_norm": [0.4, 0.4]})).unwrap().capture_rotation_deg, Some(180));
    assert!(setup.patched(&serde_json::json!({"capture_rotation_deg": 90})).is_err());
}

#[test]
fn depth_measure_rays_and_move_relative_camera_frame_follow_the_image() {
    let (arm, mount, setup, pose) = calibrated();
    let cam0 = CamModel::resolved(&arm, &setup, &mount, &v(0));
    let cam180 = CamModel::resolved(&arm, &setup, &mount, &v(180));
    // depth measurement: optical depth and ray through a box centre give the same base point
    let px0 = [410.0, 120.0];
    let px180 = [640.0 - px0[0], 360.0 - px0[1]];
    let z0 = cam0.table_optical_depth(&pose, px0, 0.0).unwrap();
    let z180 = cam180.table_optical_depth(&pose, px180, 0.0).unwrap();
    assert!((z0 - z180).abs() < 1e-9);
    let p0 = k::add(&cam0.origin(&pose), &cam0.ray_world_per_z(&pose, px0).map(|v| v * z0));
    let p180 = k::add(&cam180.origin(&pose), &cam180.ray_world_per_z(&pose, px180).map(|v| v * z180));
    assert!(close3(p0, p180), "{p0:?} vs {p180:?}");
    // move_relative frame "camera": image right at 180° is sensor left
    let r0 = crate::camera_orientation::image_r_end_cam(&arm, &mount, setup.camera_tilt_deg, &v(0));
    let r180 = crate::camera_orientation::image_r_end_cam(&arm, &mount, setup.camera_tilt_deg, &v(180));
    assert!(close3(k::column(&r180, 0), k::column(&r0, 0).map(|v| -v)));
    assert!(close3(k::column(&r180, 2), k::column(&r0, 2)));
    assert!(same_r(&r180, &cam180.rec));
}
