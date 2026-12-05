use mview_stereo::{
    coarse_sweep_step_px, effective_max_height_m, geometry_max_height_m, kinematics, reconstruct,
    Camera, Gray, Params, View, CAMERA_CLEARANCE_M, DEFAULT_SWEEP_MAX_HEIGHT_M,
    DEPTH_BELOW_TABLE_M, MAX_COARSE_STEP_PX, MAX_HEIGHT_MAX_M, MAX_HEIGHT_MIN_M, REF_SWEEP_RANGE_M,
};

fn cam_at(c: [f64; 3], look: [f64; 3]) -> Camera {
    let z = kinematics::unit(&kinematics::sub(&look, &c));
    let x = kinematics::unit(&kinematics::cross(&z, &[0.0, 0.0, 1.0]));
    let y = kinematics::cross(&z, &x);
    Camera {
        r: kinematics::from_columns(&x, &y, &z),
        c,
        fx: 600.0,
        fy: 600.0,
        cx: 160.0,
        cy: 120.0,
    }
}

#[test]
fn geometry_max_height_uses_lowest_camera_minus_clearance_and_clamps() {
    let p = Params::new(0.01);
    let look = [0.3, 0.0, 0.01];
    // Cameras at z = 0.51, 0.36, 0.48 above world 0 -> heights above table (0.01) are 0.50, 0.35, 0.47.
    // Lowest = 0.35 m -> 0.35 - 0.05 = 0.30 m.
    let cams = [
        cam_at([0.1, -0.04, 0.51], look),
        cam_at([0.1, 0.0, 0.36], look),
        cam_at([0.1, 0.04, 0.48], look),
    ];
    let g = geometry_max_height_m(&cams, &p);
    assert!((g - (0.35 - CAMERA_CLEARANCE_M)).abs() < 1e-12, "got {g}");
    assert!((effective_max_height_m(&cams, &p) - 0.30).abs() < 1e-12);

    // Optional cap can only narrow, never widen.
    let p_narrow = Params { max_height_m: Some(0.18), ..p };
    assert!((effective_max_height_m(&cams, &p_narrow) - 0.18).abs() < 1e-12);
    let p_wide = Params { max_height_m: Some(0.55), ..p };
    assert!((effective_max_height_m(&cams, &p_wide) - 0.30).abs() < 1e-12);
    // Cap below lower clamp floors at MAX_HEIGHT_MIN_M.
    let p_tiny = Params { max_height_m: Some(0.01), ..p };
    assert!((effective_max_height_m(&cams, &p_tiny) - MAX_HEIGHT_MIN_M).abs() < 1e-12);

    // Very low camera clamps to MAX_HEIGHT_MIN_M (0.05 m).
    let low_cams = [cam_at([0.1, 0.0, 0.08], look)];
    assert!((geometry_max_height_m(&low_cams, &p) - MAX_HEIGHT_MIN_M).abs() < 1e-12);

    // Very high camera clamps to MAX_HEIGHT_MAX_M (0.60 m).
    let high_cams = [cam_at([0.1, 0.0, 1.20], look)];
    assert!((geometry_max_height_m(&high_cams, &p) - MAX_HEIGHT_MAX_M).abs() < 1e-12);

    // Empty camera slice falls back to DEFAULT_SWEEP_MAX_HEIGHT_M.
    assert!((geometry_max_height_m(&[], &p) - DEFAULT_SWEEP_MAX_HEIGHT_M).abs() < 1e-12);

    // Tilted table plane uses signed height n . c + d.
    let mut p_plane = Params::new(0.0);
    p_plane.plane = Some([0.0, 0.0, 1.0, -0.05]); // table at z = 0.05
    let cams_z = [cam_at([0.1, 0.0, 0.45], look)]; // height above plane = 0.40 -> 0.35
    assert!((geometry_max_height_m(&cams_z, &p_plane) - 0.35).abs() < 1e-12);
}

#[test]
fn coarse_sweep_step_scales_linearly_beyond_reference_range() {
    let base = 0.75;
    // Below or at reference range (0.14 m): unchanged 2 * sweep_step_px = 1.5 px.
    assert!((coarse_sweep_step_px(base, 0.03) - 1.5).abs() < 1e-12);
    assert!((coarse_sweep_step_px(base, REF_SWEEP_RANGE_M) - 1.5).abs() < 1e-12);
    // 1.2x reference range -> 1.2 * 1.5 = 1.8 px (linear scaling).
    assert!((coarse_sweep_step_px(base, 1.2 * REF_SWEEP_RANGE_M) - 1.8).abs() < 1e-12);
    // Larger ranges cap at MAX_COARSE_STEP_PX (2.0 full-res px = 1.0 half-res px Nyquist bound).
    assert!((coarse_sweep_step_px(base, 2.0 * REF_SWEEP_RANGE_M) - MAX_COARSE_STEP_PX).abs() < 1e-12);
    assert!((coarse_sweep_step_px(base, 3.0 * REF_SWEEP_RANGE_M) - MAX_COARSE_STEP_PX).abs() < 1e-12);
}

#[test]
fn reconstruct_measures_tall_200mm_object_and_reports_sweep_range() {
    // Render a textured horizontal top plane at z = 0.20 m (height 200 mm above table z = 0)
    // and a textured table at z = 0.0 m, viewed from three cameras at z = 0.50 m.
    let (w, h) = (320usize, 240usize);
    let top_z = 0.20;
    let look = [0.30, 0.0, 0.10];
    let cams = [
        cam_at([0.12, -0.04, 0.50], look),
        cam_at([0.12, 0.0, 0.50], look),
        cam_at([0.12, 0.04, 0.50], look),
    ];
    let tex = |wx: f64, wy: f64, salt: u64| -> u8 {
        let gx = (wx / 0.005).floor() as i64;
        let gy = (wy / 0.005).floor() as i64;
        let mut h = (gx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ (gy as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9)
            ^ salt;
        h ^= h >> 30;
        h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        h ^= h >> 27;
        (35 + ((h >> 56) as u32 * 185) / 255) as u8
    };
    let render = |cam: &Camera| -> Gray {
        let mut px = vec![120u8; w * h];
        for y in 0..h {
            for x in 0..w {
                let d = cam.ray([x as f64, y as f64]);
                // Check intersection with 60x60 mm top face at z = top_z first.
                let t_top = (top_z - cam.c[2]) / d[2];
                let (tx, ty) = (cam.c[0] + t_top * d[0], cam.c[1] + t_top * d[1]);
                if t_top > 0.05 && (tx - 0.30).abs() <= 0.03 && ty.abs() <= 0.03 {
                    px[y * w + x] = tex(tx, ty, 0x1234_5678);
                } else {
                    let t_tab = (0.0 - cam.c[2]) / d[2];
                    let (gx, gy) = (cam.c[0] + t_tab * d[0], cam.c[1] + t_tab * d[1]);
                    px[y * w + x] = tex(gx, gy, 0x9ABC_DEF0);
                }
            }
        }
        Gray::new(w, h, px).unwrap()
    };
    let views: Vec<View> = cams.iter().map(|&cam| View { cam, img: render(&cam) }).collect();
    // Project the 4 top corners in the reference view (index 1) to form the object box.
    let mut bx = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for sx in [-0.03, 0.03] {
        for sy in [-0.03, 0.03] {
            let q = views[1].cam.project(&[0.30 + sx, sy, top_z]).unwrap();
            bx[0] = bx[0].min(q[0]);
            bx[1] = bx[1].min(q[1]);
            bx[2] = bx[2].max(q[0]);
            bx[3] = bx[3].max(q[1]);
        }
    }
    let bx = [bx[0] - 8.0, bx[1] - 8.0, bx[2] + 8.0, bx[3] + 8.0];
    let region = [bx[0] - 40.0, bx[1] - 40.0, bx[2] + 40.0, bx[3] + 40.0];

    let p = Params::new(0.0);
    let rec = reconstruct(&views, 1, region, bx, &p);
    // Geometry upper bound = 0.50 - 0.05 = 0.45 m.
    assert!((rec.sweep_height_range_m[0] - (-DEPTH_BELOW_TABLE_M)).abs() < 1e-9);
    assert!((rec.sweep_height_range_m[1] - 0.45).abs() < 1e-9, "{:?}", rec.sweep_height_range_m);
    assert!(
        (rec.coarse_step_px - coarse_sweep_step_px(p.sweep_step_px, 0.45 + DEPTH_BELOW_TABLE_M)).abs() < 1e-9
    );
    let m = mview_stereo::measure(&rec.points, &p).expect("200 mm object must be measured");
    assert!((m.height_m - top_z).abs() < 0.005, "height {:.4} vs {top_z}", m.height_m);

    // Narrowing max_height_m below 0.20 m prevents triangulating the 200 mm top face.
    let p_cap = Params { max_height_m: Some(0.12), ..p };
    let rec_cap = reconstruct(&views, 1, region, bx, &p_cap);
    assert!((rec_cap.sweep_height_range_m[1] - 0.12).abs() < 1e-9);
    let high_pts = rec_cap.points.iter().filter(|q| q.in_box && q.x[2] > 0.15).count();
    assert_eq!(high_pts, 0, "capped sweep must not match above 0.12 m");
}

#[test]
fn top_band_footprint_isolates_top_outline_of_tall_box_and_falls_back_when_sparse() {
    use mview_stereo::footprint::{
        top_band_footprint, top_band_thickness_m, PlaneFrame, TOP_BAND_MIN_M,
    };
    use mview_stereo::Point;

    let pt = |x: f64, y: f64, z: f64| Point {
        x: [x, y, z],
        ref_px: [0.0; 2],
        reproj_rms_px: 0.2,
        views: 3,
        in_box: true,
        edge: false,
        consistent: true,
    };

    // Band rule: top 15 %, at least 10 mm.
    assert!((top_band_thickness_m(0.03) - TOP_BAND_MIN_M).abs() < 1e-12);
    assert!((top_band_thickness_m(0.12) - 0.018).abs() < 1e-12);
    assert!((top_band_thickness_m(0.20) - 0.030).abs() < 1e-12);

    // Tall 50 x 50 x 120 mm upright box rotated by 30 deg, PLUS smeared lower side-face points
    // extending +45 mm along +x at mid-height (simulating oblique side-face smear).
    let yaw = 30f64.to_radians();
    let (c, s) = (yaw.cos(), yaw.sin());
    let mut pts = Vec::new();
    for i in 0..=4 {
        for j in 0..=4 {
            let u = -0.025 + 0.0125 * f64::from(i);
            let v = -0.025 + 0.0125 * f64::from(j);
            pts.push(pt(0.30 + u * c - v * s, 0.05 + u * s + v * c, 0.120));
        }
    }
    // Add lower smeared points at z = 0.06 m stretching out to x = 0.37 m (outside top band).
    for i in 0..20 {
        pts.push(pt(0.30 + 0.004 * f64::from(i), 0.05 + 0.001 * f64::from(i % 5), 0.060));
    }

    let p = Params::new(0.0);
    let m = mview_stereo::measure(&pts, &p).unwrap();
    assert_eq!(m.footprint_method, "top_band");
    assert_eq!(m.n_top_band_points, 25);
    assert!((m.height_m - 0.120).abs() < 1e-6);
    assert!((m.width_m - 0.050).abs() < 1e-3, "width {:.4}", m.width_m);
    assert!((m.length_m - 0.050).abs() < 1e-3, "length {:.4}", m.length_m);
    assert!((m.centroid_m[0] - 0.30).abs() < 1e-3 && (m.centroid_m[1] - 0.05).abs() < 1e-3);

    // Rectangular 60 x 30 x 120 mm box rotated 35 deg recovers yaw accurately.
    let yaw_r = 35f64.to_radians();
    let (cr, sr) = (yaw_r.cos(), yaw_r.sin());
    let mut rpts = Vec::new();
    for i in 0..=6 {
        for j in 0..=3 {
            let u = -0.030 + 0.010 * f64::from(i);
            let v = -0.015 + 0.010 * f64::from(j);
            rpts.push(pt(0.28 + u * cr - v * sr, -0.02 + u * sr + v * cr, 0.120));
        }
    }
    let refs: Vec<&Point> = rpts.iter().collect();
    let tb = top_band_footprint(&refs, &PlaneFrame::horizontal(0.0), 0.120, 0.10).unwrap();
    assert!((tb.length_m - 0.060).abs() < 1e-3 && (tb.width_m - 0.030).abs() < 1e-3);
    assert!(tb.yaw_determinate);
    let dy = ((tb.yaw_deg - 35.0) + 90.0).rem_euclid(180.0) - 90.0;
    assert!(dy.abs() < 0.5, "yaw {}", tb.yaw_deg);

    // Sparse top band (< TOP_BAND_MIN_POINTS = 6): falls back to all_points.
    let mut sparse = Vec::new();
    for i in 0..4 {
        sparse.push(pt(0.30 + 0.005 * f64::from(i), 0.0, 0.120));
    }
    for i in 0..10 {
        sparse.push(pt(0.28 + 0.006 * f64::from(i), -0.01 + 0.002 * f64::from(i % 4), 0.050));
    }
    let ms = mview_stereo::measure(&sparse, &p).unwrap();
    assert_eq!(ms.footprint_method, "all_points");
    assert_eq!(ms.n_top_band_points, 0);
}
