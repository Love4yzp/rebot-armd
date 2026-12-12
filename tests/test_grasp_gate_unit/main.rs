//! Unit tests for the frame-bound live jaw gate (`src/grasp/orchestrator/gate.rs`) and
//! `scale_height_bounds` (`src/grasp/orchestrator/probes.rs`).

use armd::chain::ArmModel;
use armd::grasp::{
    evaluate_gate, jaw_cut, look_down, scale_height, scale_height_bounds, CamModel, Detection,
    GraspSetup, HeightSpan, View,
};
use armd::kinematics::Pose;
use armd::macro_action::Stop;
use armd::model::CameraMount;

fn cam_v8() -> CamModel {
    let setup = GraspSetup {
        fx_px: 824.0,
        fy_px: 824.0,
        camera_tilt_deg: -38.0,
        ..GraspSetup::default()
    };
    let mount = CameraMount {
        rot_deg: 0.0,
        tilt_deg: -38.0,
        offset_m: Some([-0.0731, 0.0005, 0.0660]),
        ..CameraMount::default()
    };
    CamModel::resolved(&ArmModel::REBOT_DEV_ARM, &setup, &mount, &armd::camera_orientation::CamView::sensor())
}

fn vertical_cam() -> (CamModel, Pose) {
    let setup = GraspSetup {
        fx_px: 600.0,
        fy_px: 600.0,
        camera_tilt_deg: 0.0,
        ..GraspSetup::default()
    };
    let mount = CameraMount {
        offset_m: Some([0.0, 0.0, 0.0]),
        ..CameraMount::default()
    };
    let cam = CamModel::resolved(&ArmModel::REBOT_DEV_ARM, &setup, &mount, &armd::camera_orientation::CamView::sensor());
    let r = look_down(&ArmModel::REBOT_DEV_ARM.fk(&[0.0, -1.167, -1.565, 1.435, 0.0, 0.0]).r);
    (cam, Pose::new(r, [0.30, 0.0, 0.248]))
}

fn project_box(cam: &CamModel, pose: &Pose, xy: [f64; 2], half: [f64; 2], z: f64) -> [f64; 4] {
    let mut b = [1.0f64, 1.0, 0.0, 0.0];
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            let px = cam
                .project(pose, &[xy[0] + sx * half[0], xy[1] + sy * half[1], z])
                .expect("corner projects");
            let n = cam.to_norm(px);
            b = [b[0].min(n[0]), b[1].min(n[1]), b[2].max(n[0]), b[3].max(n[1])];
        }
    }
    b
}

fn det_from_box(box_norm: [f64; 4]) -> Detection {
    Detection {
        label: "cup".into(),
        score: 0.95,
        raw_score_valid: true,
        box_norm,
        angle_deg: None,
        angle_conf: None,
        grasp_width_px: None,
        mask_focus: false,
        disp_fg: None,
        disp_bg: None,
        depth_conf: None,
        length_px: None,
        jaw_clear: None,
        depth_angle_deg: None,
        depth_angle_conf: None,
        depth_width_px: None,
        contour_norm: None,
    }
}

fn stop_code(err: Stop) -> String {
    match err {
        Stop::Fail(code, _) => code,
        Stop::Cancelled => "CANCELLED".into(),
    }
}

#[test]
fn scale_height_bounds_matches_scale_height_and_brackets_noisy_ratios() {
    let dz = 0.10;
    let d_true = 0.20; // r = (0.20 + 0.10)/0.20 = 1.50
    let s_high = 100.0;
    let s_low = 150.0;

    // Exact clean case: matches scale_height and bounds bracket d_true
    let out = scale_height_bounds(&[s_low; 3], &[s_high; 3], dz);
    let d = out.distance.clone().expect("clean probe passes");
    assert!((d - scale_height(&[s_low; 3], &[s_high; 3], dz).unwrap()).abs() < 1e-12);
    let [d_min, d_max] = out.bounds.expect("bounds present");
    assert!(d_min < d && d < d_max, "[{d_min}, {d_max}] must bracket {d}");

    // Noisy case (±4 %): scale_height rejects with scale_noise, bounds still bracket d_true
    let low_noisy = [s_low * 0.96, s_low, s_low * 1.04];
    let high_noisy = [s_high * 1.04, s_high, s_high * 0.96];
    let out_noisy = scale_height_bounds(&low_noisy, &high_noisy, dz);
    assert!(out_noisy.distance.unwrap_err().starts_with("scale_noise:"));
    let [d_min, d_max] = out_noisy.bounds.expect("noisy probe still yields ratio bounds");
    assert!(d_min < d_true && d_true < d_max, "[{d_min}, {d_max}] must bracket {d_true}");
    assert!(d_min > 0.10 && d_max < 0.35, "bounds should be tight enough to cut height span: [{d_min}, {d_max}]");

    // Small ratio (r = 1.01 < 1.03): rejects scale_change, upper ratio still > 1 so d_min finite
    let out_small = scale_height_bounds(&[101.0; 3], &[100.0; 3], dz);
    assert!(out_small.distance.unwrap_err().starts_with("scale_change:"));
    let [d_min, d_max] = out_small.bounds.expect("small change still gives upper-height bound");
    assert!(d_min > 1.0 && d_max.is_infinite(), "expected finite d_min and infinite d_max: [{d_min}, {d_max}]");

    // Inverted ratio (grew when moving up): bounds None
    let out_inv = scale_height_bounds(&[90.0; 3], &[100.0; 3], dz);
    assert!(out_inv.distance.is_err());
    assert!(out_inv.bounds.is_none());
}

#[test]
fn height_span_all_four_modes_clamp_without_inversion() {
    let acc = HeightSpan::from_accepted(0.0, 0.04, 0.15, 0.015, "scale");
    assert_eq!(acc.source, "scale");
    assert!((acc.lo_z - 0.03).abs() < 1e-12 && (acc.hi_z - 0.05).abs() < 1e-12);

    let prior = HeightSpan::from_prior(0.0, 0.05, 0.15, 0.015);
    assert_eq!(prior.source, "prior");
    assert!((prior.lo_z - 0.04).abs() < 1e-12 && (prior.hi_z - 0.06).abs() < 1e-12);

    let ratio = HeightSpan::from_probe_bounds(0.0, [-0.01, 0.075], 0.15, 0.015);
    assert_eq!(ratio.source, "probe_ratio");
    assert!((ratio.lo_z - 0.015).abs() < 1e-12 && (ratio.hi_z - 0.075).abs() < 1e-12);

    // Negative upper bound (inconsistent noise) falls back to unbounded
    let fallback = HeightSpan::from_probe_bounds(0.0, [-0.5, -0.05], 0.15, 0.015);
    assert_eq!(fallback.source, "unbounded");
    assert!((fallback.lo_z - 0.015).abs() < 1e-12 && (fallback.hi_z - 0.13).abs() < 1e-12);

    // Low positive upper bound below close_h does not invert
    let low_cap = HeightSpan::from_probe_bounds(0.0, [-0.1, 0.01], 0.15, 0.015);
    assert_eq!(low_cap.source, "probe_ratio");
    assert!(low_cap.lo_z <= low_cap.hi_z && (low_cap.hi_z - 0.01).abs() < 1e-12);
}

#[test]
fn multiview_hull_intersection_tightens_unbounded_v8_bound() {
    // 40 mm wide, 90 mm tall object under v8 lens at z=0.248 m (and probe_high at z=0.348 m).
    // With unbounded span [0.015, 0.130]:
    // - single centred view projects 40 mm @ z=0.09 onto z=0.015 -> 40 * 0.233 / 0.158 = 59.0 mm (close to limit)
    // - probe_high view at z=0.348 projects 40 mm @ z=0.09 onto z=0.015 -> 40 * 0.333 / 0.258 = 51.6 mm!
    // Intersection takes the tighter 51.6 mm bound and passes OPENING cleanly.
    let (cam, pose_lo) = vertical_cam();
    let pose_hi = Pose::new(pose_lo.r, [pose_lo.p[0], pose_lo.p[1], pose_lo.p[2] + 0.10]);
    let det_lo = det_from_box(project_box(&cam, &pose_lo, [0.30, 0.0], [0.020, 0.020], 0.09));
    let det_hi = det_from_box(project_box(&cam, &pose_hi, [0.30, 0.0], [0.020, 0.020], 0.09));
    let v_lo = View::from_frames(&det_lo, std::slice::from_ref(&det_lo), pose_lo, cam.size, "centred").unwrap();
    let v_hi = View::from_frames(&det_hi, std::slice::from_ref(&det_hi), pose_hi, cam.size, "probe_high").unwrap();
    let span = HeightSpan::unbounded(0.0, 0.15, 0.015);

    let single = jaw_cut(&cam, std::slice::from_ref(&v_lo), span, [0.30, 0.0], [0.0, 1.0]).unwrap();
    let both = jaw_cut(&cam, &[v_lo, v_hi], span, [0.30, 0.0], [0.0, 1.0]).unwrap();
    assert!(both.width_m() < single.width_m() - 0.005, "both={} vs single={}", both.width_m(), single.width_m());
    assert!((both.width_m() - 0.05163).abs() < 0.001, "expected ~51.6 mm, got {}", both.width_m());

    let pass = evaluate_gate(&cam, &[
        View::from_frames(&det_lo, std::slice::from_ref(&det_lo), pose_lo, cam.size, "centred").unwrap(),
        View::from_frames(&det_hi, std::slice::from_ref(&det_hi), pose_hi, cam.size, "probe_high").unwrap(),
    ], span, [0.30, 0.0], [0.0, 1.0], 0.0093, 0.085, Some(0.075)).expect("40x90 passes with probe_high");
    assert_eq!(pass.views_used(), 2);
    assert_eq!(pass.span_source(), "unbounded");
    assert!(pass.fit().unwrap().reserve_m >= 0.003);
}

#[test]
fn polygon_priority_contour_then_obb_then_box_and_malformed_contour_fallback() {
    let (cam, pose) = vertical_cam();
    let span = HeightSpan::from_accepted(0.0, 0.04, 0.15, 0.015, "scale");
    // Wide 70 mm axis-aligned box, narrow 26 mm OBB, and 20 mm contour
    let wide_box = project_box(&cam, &pose, [0.30, 0.0], [0.035, 0.035], 0.04);
    let proj = |p: [f64; 2]| cam.to_norm(cam.project(&pose, &[p[0], p[1], 0.04]).unwrap());
    let obb = [
        proj([0.28, -0.013]),
        proj([0.32, -0.013]),
        proj([0.32, 0.013]),
        proj([0.28, 0.013]),
    ];
    let contour = vec![
        proj([0.28, -0.010]),
        proj([0.32, -0.010]),
        proj([0.32, 0.010]),
        proj([0.28, 0.010]),
    ];

    // 1. Valid contour takes priority over OBB and box
    let mut det = det_from_box(wide_box);
    det.contour_norm = Some(Ok(contour));
    let v_c = View::from_frames(&det, std::slice::from_ref(&det), pose, cam.size, "centred")
        .unwrap()
        .with_obb(obb);
    let cut_c = jaw_cut(&cam, &[v_c], span, [0.30, 0.0], [0.0, 1.0]).unwrap();
    assert_eq!(cut_c.evidence, "contour");
    assert!(cut_c.width_m() < 0.023, "contour width {}", cut_c.width_m());

    // 2. Malformed contour falls back to OBB
    let mut det_bad = det_from_box(wide_box);
    det_bad.contour_norm = Some(Err("malformed contour".into()));
    let v_obb = View::from_frames(&det_bad, std::slice::from_ref(&det_bad), pose, cam.size, "centred")
        .unwrap()
        .with_obb(obb);
    let cut_o = jaw_cut(&cam, &[v_obb], span, [0.30, 0.0], [0.0, 1.0]).unwrap();
    assert_eq!(cut_o.evidence, "obb");
    assert!(cut_o.width_m() > 0.024 && cut_o.width_m() < 0.030, "obb width {}", cut_o.width_m());

    // 3. Without contour or OBB, falls back to box_norm
    let v_box = View::from_frames(&det_bad, std::slice::from_ref(&det_bad), pose, cam.size, "centred").unwrap();
    let cut_b = jaw_cut(&cam, &[v_box], span, [0.30, 0.0], [0.0, 1.0]).unwrap();
    assert_eq!(cut_b.evidence, "box");
    assert!(cut_b.width_m() > 0.068, "box width {}", cut_b.width_m());
}

#[test]
fn asymmetric_cut_tangential_miss_disjoint_views_clipped_and_degenerate_axis() {
    let (cam, pose) = vertical_cam();
    let span = HeightSpan::from_accepted(0.0, 0.04, 0.15, 0.015, "scale");
    let exact_span = HeightSpan { lo_z: 0.04, hi_z: 0.04, source: "exact" };

    // 1. Asymmetric [-5, +45] mm box relative to TCP (width 50 mm, reserve_pos = -12.5 mm -> OPENING)
    let det_asym = det_from_box(project_box(&cam, &pose, [0.30, 0.020], [0.020, 0.025], 0.04));
    let v_asym = View::from_frames(&det_asym, std::slice::from_ref(&det_asym), pose, cam.size, "centred").unwrap();
    let cut_asym = jaw_cut(&cam, std::slice::from_ref(&v_asym), exact_span, [0.30, 0.0], [0.0, 1.0]).unwrap();
    assert!((cut_asym.lo_m - (-0.005)).abs() < 1e-4 && (cut_asym.hi_m - 0.045).abs() < 1e-4, "{cut_asym:?}");
    let err = evaluate_gate(&cam, &[v_asym], exact_span, [0.30, 0.0], [0.0, 1.0], 0.010, 0.085, Some(0.075)).unwrap_err();
    assert_eq!(stop_code(err), "OPENING");

    // 2. Tangential miss (shifted +35 mm in x, perpendicular to closing axis y) -> TARGET_DISPLACED
    let det_tan = det_from_box(project_box(&cam, &pose, [0.335, 0.0], [0.015, 0.015], 0.04));
    let v_tan = View::from_frames(&det_tan, std::slice::from_ref(&det_tan), pose, cam.size, "centred").unwrap();
    let err = jaw_cut(&cam, &[v_tan], span, [0.30, 0.0], [0.0, 1.0]).unwrap_err();
    assert_eq!(stop_code(err), "TARGET_DISPLACED");

    // 3. Disjoint multi-view closing intervals (object moved +60 mm in y between views) -> TARGET_DISPLACED
    let det_a = det_from_box(project_box(&cam, &pose, [0.30, -0.020], [0.015, 0.010], 0.04));
    let det_b = det_from_box(project_box(&cam, &pose, [0.30, 0.040], [0.015, 0.010], 0.04));
    let va = View::from_frames(&det_a, std::slice::from_ref(&det_a), pose, cam.size, "centred").unwrap();
    let vb = View::from_frames(&det_b, std::slice::from_ref(&det_b), pose, cam.size, "probe_high").unwrap();
    let err = jaw_cut(&cam, &[va, vb], exact_span, [0.30, 0.0], [0.0, 1.0]).unwrap_err();
    assert_eq!(stop_code(err), "TARGET_DISPLACED");

    // 4. Clipped/border view -> View::from_frames returns None; direct View rejected NO_WIDTH_EVIDENCE
    let det_clip = det_from_box([0.0, 0.4, 0.2, 0.6]);
    assert!(View::from_frames(&det_clip, std::slice::from_ref(&det_clip), pose, cam.size, "clipped").is_none());
    let direct_clip = View { det: det_clip, pose, obb_corners_norm: None, label: "clipped" };
    let err = jaw_cut(&cam, &[direct_clip], span, [0.30, 0.0], [0.0, 1.0]).unwrap_err();
    assert_eq!(stop_code(err), "NO_WIDTH_EVIDENCE");

    // 5. Degenerate closing axis -> NO_WIDTH_EVIDENCE
    let det_ok = det_from_box(project_box(&cam, &pose, [0.30, 0.0], [0.015, 0.015], 0.04));
    let v_ok = View::from_frames(&det_ok, std::slice::from_ref(&det_ok), pose, cam.size, "centred").unwrap();
    let err = jaw_cut(&cam, std::slice::from_ref(&v_ok), span, [0.30, 0.0], [0.1, 0.1]).unwrap_err();
    assert_eq!(stop_code(err), "NO_WIDTH_EVIDENCE");

    // 6. recheck_opening rejects opening below min_opening_m and accepts above
    let pass = evaluate_gate(&cam, &[v_ok], exact_span, [0.30, 0.0], [0.0, 1.0], 0.010, 0.085, Some(0.075)).unwrap();
    let min_open = pass.fit().unwrap().min_opening_m;
    assert!(pass.recheck_opening(min_open + 0.001).is_ok());
    let err = pass.recheck_opening(min_open - 0.005).unwrap_err();
    assert_eq!(stop_code(err), "OPENING");

    // Smoke-check v8 CamModel helper builds cleanly
    let _ = cam_v8();
}

#[test]
fn non_convex_banana_contour_uses_projected_hull_and_detects_asymmetric_reserve() {
    let (cam, pose) = vertical_cam();
    let exact_span = HeightSpan { lo_z: 0.035, hi_z: 0.035, source: "exact" };
    // Curved banana: arc radius 0.12 m, ±25 deg, 34 mm thick; centre of curvature at (0.30, -0.105).
    // At x = 0.30 the chord is [-0.002, +0.032], while the bowed tips reach
    // y_min = -0.105 + 0.103 * cos(25 deg) = -0.011650 m; the projected polygon hull spans
    // [-0.011650, +0.032] m along closing axis u = [0, 1].
    let rc = 0.12;
    let half_ang = 25f64.to_radians();
    let w = 0.034;
    let mut world = Vec::new();
    for k in 0..=16 {
        let a = -half_ang + 2.0 * half_ang * k as f64 / 16.0;
        world.push([0.30 + (rc + w / 2.0) * a.sin(), -0.105 + (rc + w / 2.0) * a.cos()]);
    }
    for k in (0..=16).rev() {
        let a = -half_ang + 2.0 * half_ang * k as f64 / 16.0;
        world.push([0.30 + (rc - w / 2.0) * a.sin(), -0.105 + (rc - w / 2.0) * a.cos()]);
    }
    let contour_norm: Vec<[f64; 2]> = world
        .iter()
        .map(|p| cam.to_norm(cam.project(&pose, &[p[0], p[1], 0.035]).unwrap()))
        .collect();
    let mut b = [1.0f64, 1.0, 0.0, 0.0];
    for p in &contour_norm {
        b = [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])];
    }
    let mut det = det_from_box(b);
    det.contour_norm = Some(Ok(contour_norm));
    let view = View::from_frames(&det, std::slice::from_ref(&det), pose, cam.size, "centred").unwrap();

    let expected_lo = -0.105 + (rc - w / 2.0) * half_ang.cos();
    let expected_hi = -0.105 + (rc + w / 2.0);
    let cut = jaw_cut(&cam, std::slice::from_ref(&view), exact_span, [0.30, 0.0], [0.0, 1.0]).unwrap();
    assert_eq!(cut.evidence, "contour");
    assert!((cut.lo_m - expected_lo).abs() < 0.001, "expected hull lo ~ {expected_lo:.6}, got {}", cut.lo_m);
    assert!((cut.hi_m - expected_hi).abs() < 0.001, "expected hull hi ~ {expected_hi:.6}, got {}", cut.hi_m);
    assert!(cut.lo_m < -0.008, "hull must include bowed tips (not just the -0.002 waist chord): {}", cut.lo_m);
    // With 85 mm opening & 12 mm hard_error: reserve_pos = 42.5 - 32 - 12 = -1.5 mm < 3 mm -> OPENING
    let err = evaluate_gate(&cam, &[view], exact_span, [0.30, 0.0], [0.0, 1.0], 0.012, 0.085, Some(0.075)).unwrap_err();
    assert_eq!(stop_code(err), "OPENING");
}

#[test]
fn lobed_contour_beside_tcp_line_is_caught_by_hull_gate() {
    let (cam, pose) = vertical_cam();
    let span = HeightSpan { lo_z: 0.030, hi_z: 0.050, source: "scale" };
    // T-shaped contour centred on TCP (0.30, 0.0), closing axis u = [0, 1]:
    // - Narrow waist right on the TCP closing line x = 0.30: y in [-0.010, +0.010] (only 20 mm!)
    // - Wide lobe beside the TCP line at x in [0.306, 0.320]: y in [-0.040, +0.040] (80 mm!)
    // A chord-only gate along x = 0.30 sees [-0.010, +0.010] and wrongly passes; the projected
    // polygon hull over [span.lo_z, span.hi_z] catches the 80 mm lobe and refuses TOO_WIDE/OPENING.
    let world = [
        [0.294, -0.010],
        [0.306, -0.010],
        [0.306, -0.040],
        [0.320, -0.040],
        [0.320, 0.040],
        [0.306, 0.040],
        [0.306, 0.010],
        [0.294, 0.010],
    ];
    let contour_norm: Vec<[f64; 2]> = world
        .iter()
        .map(|p| cam.to_norm(cam.project(&pose, &[p[0], p[1], 0.040]).unwrap()))
        .collect();
    let mut b = [1.0f64, 1.0, 0.0, 0.0];
    for p in &contour_norm {
        b = [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])];
    }
    let mut det = det_from_box(b);
    det.contour_norm = Some(Ok(contour_norm));
    let view = View::from_frames(&det, std::slice::from_ref(&det), pose, cam.size, "centred").unwrap();

    let cut = jaw_cut(&cam, std::slice::from_ref(&view), span, [0.30, 0.0], [0.0, 1.0]).unwrap();
    assert_eq!(cut.evidence, "contour");
    assert!(cut.lo_m <= -0.038, "lobe on -u side must appear in hull lo_m, got {}", cut.lo_m);
    assert!(cut.hi_m >= 0.038, "lobe on +u side must appear in hull hi_m, got {}", cut.hi_m);
    let err = evaluate_gate(&cam, &[view], span, [0.30, 0.0], [0.0, 1.0], 0.010, 0.085, Some(0.075)).unwrap_err();
    let code = stop_code(err);
    assert!(matches!(code.as_str(), "TOO_WIDE" | "OPENING"), "lobe must be refused, got {code}");
}
