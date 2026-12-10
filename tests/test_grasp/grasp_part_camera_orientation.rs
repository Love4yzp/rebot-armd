// Camera image orientation (CO-D3): a calibration is valid only in the image orientation it was
// captured in. A grasp with a 0° calibration works at 0° and is refused once the image is turned
// to 180° (CALIBRATION_ORIENTATION_MISMATCH), before any motion.

#[tokio::test]
async fn grasp_with_a_0_degree_calibration_runs_at_0_and_is_refused_at_180() {
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    let rig = rig(setup.clone(), Truth::same(), 0.0, [0.02, -0.015], false).await;
    let start_r = start_pose(&rig).await.r;
    let s = GraspSetup { grip_pixel_norm: calibrate_grip(&rig, &setup, &start_r), ..setup.clone() };
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    armd::camera_orientation::set_calibration_rotation(Some(0));
    // the image turned to 180: refused at admission, the arm does not move
    armd::camera_orientation::set_gate_for_test(180);
    let before = start_pose(&rig).await.p;
    let body = tap(&rig).await;
    let err = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &body).await.expect_err("refused");
    assert_eq!(err.code.as_deref(), Some("CALIBRATION_ORIENTATION_MISMATCH"), "{err:?}");
    assert_eq!(start_pose(&rig).await.p, before);
    // back at 0: the same calibration grasps
    armd::camera_orientation::set_gate_for_test(0);
    let o = run_grasp(&rig).await;
    assert_holding_done(&o, &s, &rig.object, 0.004);
    armd::camera_orientation::set_calibration_rotation(None);
    armd::camera_orientation::disable_gate();
}
