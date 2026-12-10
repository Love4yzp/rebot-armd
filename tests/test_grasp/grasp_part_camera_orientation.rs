// Camera image orientation 180° end to end: the simulated camera delivers the turned image
// (R_end_cam * diag(-1, -1, 1), principal point W - cx, H - cy) and armd's gate says 180; the
// grip pixel and the camera calibration stay as measured at 0° (no recalibration).

/// The simulated camera delivers a 180° image while set.
static SIM_IMAGE_180: AtomicBool = AtomicBool::new(false);

fn sim_image(mut c: CamModel) -> CamModel {
    if SIM_IMAGE_180.load(Ordering::SeqCst) {
        for row in &mut c.rec { row[0] = -row[0]; row[1] = -row[1]; }
        (c.cx, c.cy) = (c.size[0] - c.cx, c.size[1] - c.cy);
    }
    c
}

#[tokio::test]
async fn grasp_at_180_reaches_the_same_target_with_a_0_degree_calibration() {
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    // the grip pixel as recorded in the 0° image
    SIM_IMAGE_180.store(false, Ordering::SeqCst);
    let grip0 = {
        let rig = rig(setup.clone(), Truth::same(), 0.0, [0.02, -0.015], false).await;
        let start_r = start_pose(&rig).await.r;
        calibrate_grip(&rig, &setup, &start_r)
    };
    let mut finals = Vec::new();
    for image_180 in [false, true] {
        SIM_IMAGE_180.store(image_180, Ordering::SeqCst);
        let rig = rig(setup.clone(), Truth::same(), 0.0, [0.02, -0.015], false).await;
        let s = GraspSetup { grip_pixel_norm: grip0, ..setup.clone() };
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        let rot = image_180.then_some(armd::camera_orientation::Orientation::Deg180).or(Some(armd::camera_orientation::Orientation::Deg0));
        armd::camera_orientation::publish_gate(rot, None, true);
        let o = run_grasp(&rig).await;
        println!("image 180 {image_180}: {} {:?}, final xy error {:.2} mm", o.status.state, o.status.code, xy_err(&o.final_pose.p, &rig.object) * 1000.0);
        assert_holding_done(&o, &s, &rig.object, 0.004);
        finals.push(o.final_pose.p);
    }
    armd::camera_orientation::publish_gate(Some(armd::camera_orientation::Orientation::Deg0), None, true);
    SIM_IMAGE_180.store(false, Ordering::SeqCst);
    let d = ((finals[0][0] - finals[1][0]).powi(2) + (finals[0][1] - finals[1][1]).powi(2)).sqrt();
    assert!(d < 0.003, "grasp target in the base frame differs by {:.2} mm between 0° and 180°", d * 1000.0);
}
