
/// Look-down (v5) grasp where only the descent would take the camera to the table: tilt 0, the
/// lens `ahead_m` beyond the jaw-tip plane (along the tool axis), so with the tool vertical it is
/// that far below the TCP. At the default grasp height (15 mm) a lens 9 mm ahead stays 6 mm
/// above the table and the grasp completes; 14.5 mm ahead it would be 0.5 mm above, so the
/// grasp fails WORKSPACE_VIOLATION in the descend phase before that motion is installed (the
/// approach and centring are clear, so it is acked).
#[tokio::test]
async fn look_down_descent_that_would_bring_the_camera_to_the_table_fails() {
    // probe and re-centre off; height_priors feeds live gate while keeping close_h = 15 mm
    let setup = GraspSetup { height_probe_m: 0.0, recentre_height_m: 0.0, height_priors: [("cup".into(), 0.05)].into(), height_sources: vec![HeightSource::Prior], height_grasp_fraction: 0.3, ..GraspSetup::default() };
    for (ahead_m, ok) in [(0.009, true), (0.0145, false)] {
        // lens 30 mm beside the tool axis along the jaws (along x_cam, the wide image axis)
        let truth = Truth { offset: [ahead_m, -0.03, 0.0], ..Truth::same() };
        let rig = rig(setup.clone(), truth, 0.0, [0.0, 0.0], false).await;
        let start_r = start_pose(&rig).await.r;
        let mut s = setup.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        let config = rig.sup.inner().read().await.config.clone();
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("acked: approach and centring are clear");
        let sup = rig.sup.clone();
        let mut lowest = f64::INFINITY;
        let a = wait_done(&rig.sup, id, 60.0, |_| {
            if let Ok(inner) = sup.inner().try_read() { lowest = lowest.min(envelope_min_z(&config, &inner.commanded_positions)); }
        }).await;
        let tcp_z = start_pose(&rig).await.p[2];
        println!("lens {:.1} mm ahead: {} {:?} in {:?}: {:?}, lowest TCP / check point / lens {lowest:.4} m, final TCP z {tcp_z:.4} m",
            ahead_m * 1000.0, a.state, a.code, a.phase, a.message);
        if ok {
            assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
            assert!(lowest >= s.table_z_m + grasp::TABLE_CLEARANCE_M - 1e-6, "{lowest}");
        } else {
            assert_eq!((a.state.as_str(), a.code.as_deref(), a.phase.as_deref()), ("failed", Some("WORKSPACE_VIOLATION"), Some("descend")), "{a:?}");
            assert!(a.message.as_deref().is_some_and(|m| m.contains("table_z_m")), "{a:?}");
            assert!((tcp_z - (s.table_z_m + s.approach_height_m)).abs() < 2e-3, "not descended: TCP z {tcp_z}");
            assert!(lowest >= s.table_z_m + grasp::TABLE_CLEARANCE_M, "{lowest}");
            assert_idle_after(&rig.sup, id).await;
        }
    }
}

/// Detector latency 120..250 ms per result, continuous (`/api/results/latest`) and triggered
/// (perception API 2): a stretch of stale frames (captured 30 s earlier) right after the
/// centring starts or the transition move ends is followed by fresh ones, and the grasp
/// recovers and completes, re-check included.
#[tokio::test]
async fn delayed_detector_recovers_from_stale_frames() {
    for triggered in [false, true] {
        for phase in ["centring", "transition"] {
            let (rig, s) = v8_recheck_rig().await;
            rig.sim.delayed.store(true, Ordering::SeqCst);
            rig.sim.per_request.store(triggered, Ordering::SeqCst);
            let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
            wait_phase(&rig.sup, id, phase, Some(phase == "transition")).await;
            if phase == "transition" {
                // stale from the end of the move: the re-check sees stale frames first
                while rig.sup.inner().read().await.active_trajectory.as_ref().is_some_and(|t| t.action_id == Some(id)) {
                    tokio::time::sleep(Duration::from_millis(2)).await;
                }
            }
            rig.sim.stale.store(true, Ordering::SeqCst);
            tokio::time::sleep(Duration::from_millis(400)).await;
            rig.sim.stale.store(false, Ordering::SeqCst);
            let a = wait_done(&rig.sup, id, 60.0, |_| {}).await;
            let mode = if triggered { "triggered" } else { "continuous" };
            println!("delayed {mode}, stale in {phase}: {} {:?} {:?}, iterations {:?}, final offset {:?}",
                a.state, a.code, a.message, a.iteration, a.final_offset_px);
            assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{mode} {phase}: {a:?}");
            assert!(a.final_offset_px.is_some(), "{mode} {phase}: re-check ran");
            let o = Outcome { status: a, centred_err_m: f64::NAN, final_pose: start_pose(&rig).await, turned: rig.sim.turned.load(Ordering::SeqCst), oriented: false };
            assert_holding_done(&o, &s, &rig.object, 0.004);
        }
    }
}

/// The idle camera gate can take longer than a trigger's old one-second wait.
#[tokio::test]
async fn triggered_grasp_holds_camera_through_descent_and_releases_on_exit() {
    for detector_fails in [false, true] {
        let (rig, _) = v8_recheck_rig().await;
        rig.sim.per_request.store(true, Ordering::SeqCst);
        rig.sim.camera_gate_latency.store(true, Ordering::SeqCst);
        rig.sim.failing.store(detector_fails, Ordering::SeqCst);
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
        let mut held_at_descend = false;
        let a = wait_done(&rig.sup, id, 60.0, |a| {
            if a.phase.as_deref() == Some("descend") {
                held_at_descend |= rig.sim.camera_held.load(Ordering::SeqCst);
            }
        }).await;
        if detector_fails {
            assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("DETECTION_UNAVAILABLE")), "{a:?}");
        } else {
            assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
            assert!(held_at_descend, "camera hold must stay active through descent");
        }
        assert!(!rig.sim.camera_held.load(Ordering::SeqCst), "camera still held after {a:?}");
        assert_eq!(rig.sim.camera_releases.load(Ordering::SeqCst), 1);
    }
}

#[tokio::test]
async fn triggered_grasp_stop_releases_camera_during_pending_read() {
    let (rig, _) = v8_recheck_rig().await;
    rig.sim.per_request.store(true, Ordering::SeqCst);
    rig.sim.camera_gate_latency.store(true, Ordering::SeqCst);
    rig.sim.stall_trigger.store(true, Ordering::SeqCst);
    let id = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap().0;
    tokio::time::timeout(Duration::from_secs(20), async {
        while rig.sim.trigger_calls.lock().unwrap().is_empty() {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    }).await.expect("grasp reached the stalled detector");
    assert!(rig.sim.camera_held.load(Ordering::SeqCst));
    {
        let mut inner = rig.sup.inner().write().await;
        inner.stop_motion();
        inner.request_macro_stop();
    }
    let a = wait_done(&rig.sup, id, 2.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("cancelled", Some("STOPPED")), "{a:?}");
    tokio::time::timeout(Duration::from_secs(1), async {
        while rig.sim.camera_held.load(Ordering::SeqCst) {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    }).await.expect("cancelled grasp released the camera");
    assert_eq!(rig.sim.camera_releases.load(Ordering::SeqCst), 1);
    assert_eq!(rig.sim.trigger_calls.lock().unwrap().len(), 1, "no retry after stop");
}

/// Latest results can recover a timed-out trigger, but still need a capture after settle.
#[tokio::test]
async fn triggered_grasp_needs_fresh_late_frame_after_timeout() {
    for stale in [false, true] {
        let (rig, _) = v8_recheck_rig().await;
        rig.sim.per_request.store(true, Ordering::SeqCst);
        rig.sim.trigger_timeout.store(true, Ordering::SeqCst);
        rig.sim.latest_returns_late_frame.store(true, Ordering::SeqCst);
        rig.sim.stale.store(stale, Ordering::SeqCst);
        let id = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap().0;
        let a = wait_done(&rig.sup, id, 60.0, |_| {}).await;
        if stale {
            assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("TARGET_LOST")), "{a:?}");
            assert!(a.message.as_deref().unwrap().contains("No frame captured after the motion settled"), "{a:?}");
            assert!(!a.phase_ms.contains_key("descend"), "{a:?}");
        } else {
            assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
            assert!(a.phase_ms.contains_key("descend"), "{a:?}");
        }
        assert!(rig.sim.next_frame_calls.load(Ordering::SeqCst) > 0);
    }
}

#[tokio::test]
async fn triggered_grasp_reports_inference_time_when_no_frames_arrive() {
    let (rig, _) = v8_recheck_rig().await;
    rig.sim.per_request.store(true, Ordering::SeqCst);
    rig.sim.trigger_timeout.store(true, Ordering::SeqCst);
    let id = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap().0;
    let a = wait_done(&rig.sup, id, 60.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("TARGET_LOST")), "{a:?}");
    assert!(a.message.as_deref().unwrap().contains("No detection frames arrived (last inference_time_ms: 1524.5)"), "{a:?}");
}

// ---- J6 alignment ----

/// The detector reports the long side at 30 deg from base x: the J6 roll turns the jaw closing
/// direction (end_link y) perpendicular to it, from the angle rather than the box aspect.
#[tokio::test]
async fn align_from_detector_angle_closes_across_the_long_side() {
    let setup = GraspSetup::default();
    let rig = rig(setup.clone(), centred_lens(), 0.0, [0.01, -0.01], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    let long = 30f64.to_radians();
    *rig.sim.angle.lock().unwrap() = Some((long, 0.9));
    let image_angle = rig.sim.image_angle(&start_pose(&rig).await).unwrap().0;
    let o = run_grasp(&rig).await;
    let jaw = kinematics::mat_vec(&o.final_pose.r, &[0.0, 1.0, 0.0]);
    let dot = (jaw[0] * long.cos() + jaw[1] * long.sin()) / jaw[0].hypot(jaw[1]);
    println!("angle 30 deg (image {image_angle:.1} deg): {} {:?} align {:?} turn {:?} rad, jaw . long side {dot:.4}",
        o.status.state, o.status.code, o.status.align, o.status.align_turn_rad);
    assert_holding_done(&o, &s, &rig.object, 0.004);
    assert_eq!(o.status.align.as_deref(), Some("turned:angle"), "{:?}", o.status);
    assert!(dot.abs() < 3f64.to_radians().sin(), "jaws close across the long side: {dot}");
    let turn = f64::from(o.status.align_turn_rad.unwrap());
    assert!(turn.abs() <= std::f64::consts::PI, "{turn}");
    // the expected roll from the pre-align jaw direction (start heading: look-down of the start)
    let jaw0 = kinematics::mat_vec(&grasp::look_down(&start_r), &[0.0, 1.0, 0.0]);
    let t0 = grasp::roll_across_long_side(jaw0, [long.cos(), long.sin(), 0.0]);
    let d = (turn - t0).rem_euclid(std::f64::consts::PI);
    assert!(d.min(std::f64::consts::PI - d) < 2f64.to_radians(), "turn {turn} vs expected {t0} (mod pi)");
    // low confidence: the box aspect decides as before
    let rig = rig_low_conf(&s).await;
    let o = run_grasp(&rig).await;
    assert_holding_done(&o, &s, &rig.object, 0.004);
    assert!(o.status.align.as_deref().is_some_and(|a| a.ends_with(":box")), "{:?}", o.status.align);
}

/// Lens on the tool axis, 6 cm behind the jaw tips: the object under the jaws is in the middle
/// of the image (with `Truth::same` its box reaches the image border at approach height).
fn centred_lens() -> Truth { Truth { offset: [-0.06, 0.0, 0.0], ..Truth::same() } }

async fn rig_low_conf(s: &GraspSetup) -> Rig {
    let rig = rig(s.clone(), centred_lens(), 0.0, [0.01, -0.01], false).await;
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    *rig.sim.angle.lock().unwrap() = Some((30f64.to_radians(), 0.1));
    rig
}

/// Look-down with the lens 4 cm off the tool axis (`Truth::same`, no tilt): with the object
/// under the jaws at approach height its box runs past the image border. The grip pixel is, as
/// `grip_pixel_norm` is defined, where the table point under the jaws appears there. The
/// centring on the grip pixel sees a cut box; the grasp centres it uncut at an aim inside the
/// image, takes the height and the J6 alignment from those frames, and moves the TCP over the
/// box centre's point on the object's top plane (`shift`): the TCP ends over the object.
#[tokio::test]
async fn border_cut_box_is_centred_uncut_then_shifted() {
    let setup = GraspSetup::default();
    let rig = rig(setup.clone(), Truth::same(), 0.0, [0.01, 0.01], false).await;
    let start_r = start_pose(&rig).await.r;
    let under = Pose::new(grasp::look_down(&start_r), [rig.object[0], rig.object[1], setup.table_z_m + setup.approach_height_m]);
    let whole = rig.sim.project_box_whole(&under).expect("object in front of the camera");
    let [w, h] = setup.image_size_px;
    let cut = rig.sim.project_box(&under).expect("box centre inside the image");
    assert!(grasp::touches_border(&cut, setup.image_size_px), "the box under the jaws reaches the border: {whole:?}");
    let mut s = setup.clone();
    let g = rig.sim.cam.project(&under, &[rig.object[0], rig.object[1], setup.table_z_m]).expect("table point in front of the camera");
    s.grip_pixel_norm = [g[0] / w, g[1] / h];
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    let o = run_grasp(&rig).await;
    let a = &o.status;
    println!("border cut: {} {:?}, border {:?} shift {:?} px, height {:?} {:?} {:?}, align {:?}, centred xy error {:.2} mm, final {:.2} mm",
        a.state, a.code, a.border, a.border_shift_px, a.height_source, a.height_reason, a.object_height_m, a.align,
        o.centred_err_m * 1000.0, xy_err(&o.final_pose.p, &rig.object) * 1000.0);
    assert_eq!(a.border.as_deref(), Some("shifted"), "{a:?}");
    assert!(a.border_shift_px.is_some_and(|d| d[0].hypot(d[1]) > 20.0), "{a:?}");
    // the height probe and the J6 alignment ran on the uncut box
    assert_eq!(a.height_source.as_deref(), Some("scale"), "{a:?}");
    assert!(!a.align.as_deref().unwrap_or("").starts_with("skipped"), "{a:?}");
    assert!(a.phase_ms.contains_key("shift"), "{:?}", a.phase_ms);
    // centred on the cut box, without the shift, the TCP ended 1.96 mm off
    assert!(o.centred_err_m <= 0.001, "centred xy error {:.2} mm", o.centred_err_m * 1000.0);
    assert_holding_done(&o, &s, &rig.object, 0.004);
}

// ---- object height from the box scale change ----

/// Rig with the lens on the tool axis, the detector boxing the object's top face at `top` m,
/// grip pixel calibrated (`overrides` applied to the setup).
async fn height_rig(top: f64, overrides: Value) -> (Rig, GraspSetup) { height_rig_with(top, overrides, centred_lens()).await }

async fn height_rig_with(top: f64, overrides: Value, truth: Truth) -> (Rig, GraspSetup) {
    let setup = GraspSetup::default().patched(&overrides).unwrap();
    let rig = rig(setup.clone(), truth, 0.0, [0.01, 0.01], false).await;
    *rig.sim.top.lock().unwrap() = Some(top);
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    (rig, s)
}

/// TCP z (lowest seen) while the jaws close.
async fn run_grasp_close_z(rig: &Rig) -> (armd::motion::ActionStatus, f64) {
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(rig).await).await.expect("grasp accepted");
    let sup = rig.sup.clone();
    let mut close_z = f64::NAN;
    let a = wait_done(&rig.sup, id, 60.0, |a| {
        if a.phase.as_deref() == Some("close") {
            if let Ok(inner) = sup.inner().try_read() { close_z = kinematics::fk(&kinematics::q6(&inner.commanded_positions)).p[2]; }
        }
    }).await;
    (a, close_z)
}

#[tokio::test]
async fn height_probe_estimates_a_tall_object_and_grasps_part_way_up() {
    let (rig, s) = height_rig(0.08, json!({})).await;
    let (a, close_z) = run_grasp_close_z(&rig).await;
    println!("0.08 m object: {} {:?}, height {:?} ({:?} {:?}), close height {:?}, TCP z at close {close_z:.4}",
        a.state, a.code, a.object_height_m, a.height_source, a.height_reason, a.close_height_m);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    assert_eq!(a.height_source.as_deref(), Some("scale"), "{a:?}");
    assert_eq!((a.probe_mode.as_deref(), a.lateral_baseline_m), (Some("up"), None), "{a:?}");
    let h = f64::from(a.object_height_m.unwrap());
    assert!((h - 0.08).abs() <= 0.01, "estimate {h}");
    assert!((f64::from(a.close_height_m.unwrap()) - 0.04).abs() < 0.006, "{a:?}");
    assert!((close_z - (s.table_z_m + f64::from(a.close_height_m.unwrap()))).abs() < 2e-3, "TCP at the close height: {close_z}");
}

#[tokio::test]
async fn height_probe_flat_object_and_disabled_keep_the_grasp_height() {
    for (top, overrides) in [(0.0, json!({})), (0.08, json!({"height_probe_m": 0.0}))] {
        let (rig, s) = height_rig(top, overrides.clone()).await;
        let (a, close_z) = run_grasp_close_z(&rig).await;
        println!("top {top} {overrides}: {} {:?}, height {:?} ({:?} {:?}), close height {:?}, TCP z at close {close_z:.4}",
            a.state, a.code, a.object_height_m, a.height_source, a.height_reason, a.close_height_m);
        assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
        match a.height_source.as_deref() {
            Some("scale") => assert!(f64::from(a.object_height_m.unwrap()).abs() < 0.01, "{a:?}"),
            Some("setup") => {}
            other => panic!("{other:?}"),
        }
        if top > 0.0 { assert_eq!(a.height_reason.as_deref(), Some("disabled")); }
        assert!((f64::from(a.close_height_m.unwrap()) - s.grasp_height_m).abs() < 0.006, "{a:?}");
        assert!((close_z - (s.table_z_m + s.grasp_height_m)).abs() < 0.006, "{close_z}");
    }
}

#[tokio::test]
async fn height_probe_too_tall_object_fails() {
    // lens 12 cm behind the jaw tips: the close top face stays inside the image
    let (rig, s) = height_rig_with(0.135, json!({}), Truth { offset: [-0.12, 0.0, 0.0], ..Truth::same() }).await;
    let (a, _) = run_grasp_close_z(&rig).await;
    println!("0.135 m object: {} {:?} {:?}", a.state, a.code, a.message);
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("OBJECT_TOO_TALL")), "{a:?}");
    let z = start_pose(&rig).await.p[2];
    assert!((z - (s.table_z_m + s.approach_height_m)).abs() < 2e-3, "back at the start pose of the probe: {z}");
    assert_idle_after(&rig.sup, a.id).await;
}

/// A 0.12 m object, taller than approach_height_m − height_probe_m (where the former downward
/// probe took the jaw tips): the probe moves up from the start pose and back, the TCP never goes
/// below the start height during it, and the estimate is valid (or OBJECT_TOO_TALL).
#[tokio::test]
async fn height_probe_moves_up_over_a_tall_object() {
    let (rig, s) = height_rig(0.12, json!({})).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let sup = rig.sup.clone();
    let (mut start_z, mut min_z, mut max_z) = (f64::NAN, f64::INFINITY, f64::NEG_INFINITY);
    let a = wait_done(&rig.sup, id, 60.0, |a| {
        let Ok(inner) = sup.inner().try_read() else { return };
        let z = kinematics::fk(&kinematics::q6(&inner.commanded_positions)).p[2];
        match a.phase.as_deref() {
            Some("centring") => start_z = z,
            Some("probe") => { min_z = min_z.min(z); max_z = max_z.max(z); }
            _ => {}
        }
    }).await;
    println!("0.12 m object: {} {:?}, height {:?} ({:?} {:?}), close height {:?}; probe TCP z min {min_z:.4} max {max_z:.4}, start {start_z:.4} \
              (old downward probe would reach {:.4}, object top {:.3})",
        a.state, a.code, a.object_height_m, a.height_source, a.height_reason, a.close_height_m,
        start_z - 0.04, s.table_z_m + 0.12);
    assert!(min_z.is_finite(), "probe phase observed");
    assert_eq!(a.probe_dz_m, Some(s.height_probe_m as f32), "{a:?}");
    assert!(min_z >= start_z - 1e-3, "TCP below the start height during the probe: {min_z} < {start_z}");
    assert!(max_z > start_z + s.height_probe_m - 2e-3, "moved up: {max_z}");
    match a.code.as_deref() {
        Some("OBJECT_TOO_TALL") => {}
        _ => {
            assert_eq!((a.state.as_str(), a.height_source.as_deref()), ("done", Some("scale")), "{a:?}");
            assert!((f64::from(a.object_height_m.unwrap()) - 0.12).abs() <= 0.01, "{a:?}");
        }
    }
}

/// The workspace ceiling leaves room for a 0.06 m raise but not for the default 0.10 m: the
/// probe falls back to 0.06 m (`probe_dz_m`) and still estimates the height. Without room for
/// either it falls back to the setup height with `probe_unreachable`.
#[tokio::test]
async fn height_probe_falls_back_to_a_shorter_raise() {
    // kit check points reach 0.16 m above the TCP with the tool down; the probe starts at 0.15 m
    for (ceiling, dz) in [(0.15 + 0.16 + 0.08, Some(0.06f32)), (0.15 + 0.16 + 0.03, None)] {
        let s0 = GraspSetup::default();
        let rig = rig_mounted(s0.clone(), centred_lens(), 0.0, look_down_start(0.0, 0.18), [0.01, 0.01], false).await;
        *rig.sim.top.lock().unwrap() = Some(0.08);
        let mut ws = rig.sup.inner().write().await;
        let ws_mut = ws.config.workspace.as_mut().unwrap();
        ws_mut.box_max_m[2] = ceiling as f32;
        // Synthetic ceiling tests end_effector height headroom without tripping on the physical elbow (0.444 m).
        ws_mut.link_capsules.clear();
        drop(ws);
        let start_r = start_pose(&rig).await.r;
        let mut s = s0.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &s0, &start_r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        let (a, _) = run_grasp_close_z(&rig).await;
        println!("ceiling {ceiling:.2} m: {} {:?}, probe_dz_m {:?}, height {:?} ({:?} {:?})",
            a.state, a.code, a.probe_dz_m, a.object_height_m, a.height_source, a.height_reason);
        assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
        assert_eq!(a.probe_dz_m, dz, "{a:?}");
        match dz {
            Some(_) => {
                assert_eq!(a.height_source.as_deref(), Some("scale"), "{a:?}");
                assert!((f64::from(a.object_height_m.unwrap()) - 0.08).abs() <= 0.01, "{a:?}");
            }
            None => assert_eq!(a.height_reason.as_deref(), Some("probe_unreachable"), "{a:?}"),
        }
    }
}

// ---- lateral (parallax) height probe ----

/// Lateral probe on a 0.08 m object: the tool moves ±B/2 along the image x axis at the
/// centring height, the box-centre parallax gives the top within a few mm, and the arm is back
/// at the start pose before the descent. B = 0.02 m: the 138 px wide box (lens 0.13 m above the
/// top) then straddles the principal point at both poses; with 0.04 m it lies on either side of
/// it, no box edge is on the top face at both poses, and the probe falls back (`edge`).
#[tokio::test]
async fn lateral_probe_estimates_the_top_from_parallax() {
    let (rig, s) = height_rig(0.08, json!({"height_probe_mode": "lateral", "lateral_probe_m": 0.02})).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let sup = rig.sup.clone();
    let (mut start, mut min_z, mut max_xy) = (None::<Vec3>, f64::INFINITY, 0.0f64);
    let mut after_probe = None::<Vec3>;
    let a = wait_done(&rig.sup, id, 60.0, |a| {
        let Ok(inner) = sup.inner().try_read() else { return };
        let p = kinematics::fk(&kinematics::q6(&inner.commanded_positions)).p;
        match a.phase.as_deref() {
            Some("centring") => start = Some(p),
            Some("probe") => if let Some(st) = start { min_z = min_z.min(p[2]); max_xy = max_xy.max(xy_err(&p, &st)); },
            Some(_) if min_z.is_finite() && after_probe.is_none() => after_probe = Some(p),
            _ => {}
        }
    }).await;
    println!("lateral 0.08 m: {} {:?}, height {:?} ({:?} {:?} {:?}), baseline {:?} m err {:?} mm; probe min z {min_z:.4}, max xy {max_xy:.4}",
        a.state, a.code, a.object_height_m, a.height_source, a.height_reason, a.probe_mode, a.lateral_baseline_m, a.lateral_baseline_err_mm);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    assert_eq!((a.height_source.as_deref(), a.probe_mode.as_deref(), a.height_reason.as_deref()), (Some("parallax"), Some("lateral"), None), "{a:?}");
    let h = f64::from(a.object_height_m.unwrap());
    assert!((h - 0.08).abs() <= 0.004, "estimate {h}");
    assert!((f64::from(a.lateral_baseline_m.unwrap()) - s.lateral_probe_m).abs() < 1e-3, "{a:?}");
    assert!(a.lateral_baseline_err_mm.unwrap().abs() < 1.0, "{a:?}");
    assert!(a.probe_dz_m.is_none(), "no up move: {a:?}");
    let st = start.expect("centring observed");
    assert!(min_z >= st[2] - 1e-3, "TCP below the start height during the probe: {min_z} < {}", st[2]);
    assert!((max_xy - s.lateral_probe_m / 2.0).abs() < 2e-3, "moved ±B/2 sideways: {max_xy}");
    let back = after_probe.expect("phase after the probe observed");
    assert!(kinematics::norm(&kinematics::sub(&back, &st)) < 2e-3, "back at the start pose: {back:?} vs {st:?}");
}

/// The box would reach the image border at a lateral pose (0.08 m baseline, 0.03 m object at
/// 0.06 m approach height: box 200 x 333 px, predicted shift ±228 px): no lateral move, the up probe
/// runs and the reason is recorded.
#[tokio::test]
async fn lateral_probe_falls_back_to_up_at_the_border() {
    let (rig, _s) = height_rig(0.03, json!({"height_probe_mode": "lateral", "lateral_probe_m": 0.08, "approach_height_m": 0.06})).await;
    let (a, _) = run_grasp_close_z(&rig).await;
    println!("lateral at the border: {} {:?}, height {:?} ({:?} {:?} {:?})", a.state, a.code, a.object_height_m, a.height_source, a.height_reason, a.probe_mode);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    assert_eq!((a.height_source.as_deref(), a.probe_mode.as_deref()), (Some("scale"), Some("up")), "{a:?}");
    assert_eq!(a.height_reason.as_deref(), Some("lateral_fallback:border"), "{a:?}");
    assert!(a.lateral_baseline_m.is_none(), "{a:?}");
    assert!((f64::from(a.object_height_m.unwrap()) - 0.03).abs() <= 0.01, "{a:?}");
}

/// With the default 0.04 m baseline the 138 px box lies right of the principal point at the
/// −B/2 pose and left of it at the +B/2 pose (the shift predicted from the table distance,
/// ±61 px, keeps it across; the seen shift is ±92 px): no edge is on the top face at both
/// poses, the arm returns to the start and the up probe runs (`lateral_fallback:edge`).
#[tokio::test]
async fn lateral_probe_falls_back_to_up_without_a_common_top_face_edge() {
    let (rig, _s) = height_rig(0.08, json!({"height_probe_mode": "lateral"})).await;
    let (a, _) = run_grasp_close_z(&rig).await;
    println!("lateral without a common edge: {} {:?}, height {:?} ({:?} {:?} {:?})", a.state, a.code, a.object_height_m, a.height_source, a.height_reason, a.probe_mode);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    assert_eq!((a.height_source.as_deref(), a.probe_mode.as_deref()), (Some("scale"), Some("up")), "{a:?}");
    assert_eq!(a.height_reason.as_deref(), Some("lateral_fallback:edge"), "{a:?}");
    assert!((f64::from(a.object_height_m.unwrap()) - 0.08).abs() <= 0.01, "{a:?}");
}

/// A keep-out box where the TCP would be at the +B/2 pose: the lateral probe does not move and
/// the up probe runs (`lateral_fallback:unreachable`).
#[tokio::test]
async fn lateral_probe_falls_back_to_up_when_a_pose_is_unreachable() {
    let (rig, s) = height_rig(0.08, json!({"height_probe_mode": "lateral"})).await;
    // base-frame direction of the image x axis at the (look-down) centring orientation
    let r = start_pose(&rig).await.r;
    let x = kinematics::column(&kinematics::cam_rotation(&Pose::new(r, [0.0; 3]), &rig.sim.cam.rec), 0);
    let n = x[0].hypot(x[1]);
    let dir = [x[0] / n, x[1] / n];
    // the TCP is above the object at the centring pose; the box covers 12..40 mm along +dir
    let (c, z) = (rig.object, s.table_z_m + s.approach_height_m);
    let (p0, p1) = ([c[0] + 0.012 * dir[0], c[1] + 0.012 * dir[1]], [c[0] + 0.04 * dir[0], c[1] + 0.04 * dir[1]]);
    let lo = [p0[0].min(p1[0]) - 0.008, p0[1].min(p1[1]) - 0.008, z - 0.005].map(|v| v as f32);
    let hi = [p0[0].max(p1[0]) + 0.008, p0[1].max(p1[1]) + 0.008, z + 0.005].map(|v| v as f32);
    let mut inner = rig.sup.inner().write().await;
    let ws_mut = inner.config.workspace.as_mut().unwrap();
    ws_mut.keepout_boxes = vec![armd::model::KeepoutBox { name: "probe".into(), min_m: lo, max_m: hi }];
    // Place obstacle 4 mm off the descent axis to block only the lateral TCP probe without intersecting wrist link5 during descent.
    ws_mut.link_capsules.clear();
    drop(inner);
    let (a, _) = run_grasp_close_z(&rig).await;
    println!("lateral unreachable: {} {:?} {:?}, height {:?} ({:?} {:?} {:?})", a.state, a.code, a.message, a.object_height_m, a.height_source, a.height_reason, a.probe_mode);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    assert_eq!((a.height_source.as_deref(), a.probe_mode.as_deref()), (Some("scale"), Some("up")), "{a:?}");
    assert_eq!(a.height_reason.as_deref(), Some("lateral_fallback:unreachable"), "{a:?}");
    assert!((f64::from(a.object_height_m.unwrap()) - 0.08).abs() <= 0.01, "{a:?}");
}

// ---- mid-height re-centre and descent contact ----

/// Look-down with the lens on the tool axis, re-centre enabled at 0.08 m (uncut in 640x360): the
/// target is re-centred on the way down; losing it there skips the re-centre and the grasp completes.
#[tokio::test]
async fn recentre_at_mid_height_and_skip_when_lost() {
    for lose in [false, true] {
        let (rig, s) = height_rig(0.05, json!({"recentre_height_m": 0.08})).await;
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
        if lose {
            wait_phase(&rig.sup, id, "recentre", None).await;
            rig.sim.visible.store(false, Ordering::SeqCst);
        }
        let mut phases: Vec<String> = Vec::new();
        let a = wait_done(&rig.sup, id, 60.0, |a| {
            let p = a.phase.as_deref().unwrap_or_default().to_string();
            if phases.last() != Some(&p) { phases.push(p); }
        }).await;
        let final_pose = start_pose(&rig).await;
        println!("re-centre (lost {lose}): {} {:?} recentre {:?} iterations {:?}, final xy error {:.2} mm, phases {phases:?}",
            a.state, a.code, a.recentre, a.recentre_iterations, xy_err(&final_pose.p, &rig.object) * 1000.0);
        assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
        let pos = |p: &str| phases.iter().position(|q| q == p).unwrap_or_else(|| panic!("{p} in {phases:?}"));
        assert!(pos("recentre") < pos("close"), "{phases:?}");
        if !lose { assert!(pos("descend") < pos("recentre"), "{phases:?}"); }
        if lose {
            assert_eq!(a.recentre.as_deref(), Some("skipped:target_lost"), "{a:?}");
        } else {
            assert_eq!(a.recentre.as_deref(), Some("done"), "{a:?}");
            assert!(xy_err(&final_pose.p, &rig.object) < 0.004);
        }
        assert!((final_pose.p[2] - (s.table_z_m + s.lift_height_m)).abs() < 2e-3);
    }
}

/// Descent with a driver reporting residual torques: peaks are logged; with
/// `descend_contact_stop_nm` a J2 residual above it stops the descent where the arm is, and the
/// jaws close there.
#[tokio::test]
async fn descend_logs_residual_peaks_and_stops_on_contact() {
    for (stop, residual) in [(None, 1.0f32), (Some(2.0), 3.0f32)] {
        let setup = GraspSetup { height_probe_m: 0.0, recentre_height_m: 0.0, descend_contact_stop_nm: stop, ..GraspSetup::default() };
        let arm = common::TestArm::new();
        let rig = rig_driven(setup.clone(), centred_lens(), 0.0, look_down_start(0.0, 0.24), [0.0, 0.0], false, Some(arm.clone())).await;
        rig.sup.inner().write().await.config.collision = None;
        let start_r = start_pose(&rig).await.r;
        let mut s = setup.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
        wait_phase(&rig.sup, id, "descend", Some(true)).await;
        // contact below 0.08 m
        let deadline = Instant::now() + Duration::from_secs(20);
        while start_pose(&rig).await.p[2] > s.table_z_m + 0.08 {
            assert!(Instant::now() < deadline, "descent did not reach 0.08 m");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        arm.set_residual(1, residual);
        let mut close_z = f64::NAN;
        let sup = rig.sup.clone();
        let a = wait_done(&rig.sup, id, 40.0, |a| {
            if a.phase.as_deref() == Some("close") {
                if let Ok(inner) = sup.inner().try_read() { close_z = kinematics::fk(&kinematics::q6(&inner.commanded_positions)).p[2]; }
            }
        }).await;
        println!("descent stop {stop:?}, residual {residual}: {} {:?}, peaks {:?} N·m / {:?} rad, contact {:?} at {:?} m, TCP z at close {close_z:.4}",
            a.state, a.code, a.descend_peak_residual_nm, a.descend_peak_tracking_rad, a.descend_contact, a.descend_contact_height_m);
        // the driver rig does not stop the jaws on the object (its ideal servo reports the
        // commanded J7), so the close may end NOT_HOLDING; the descent is what is checked here
        assert!(a.state == "done" || a.code.as_deref() == Some("NOT_HOLDING"), "{a:?}");
        let pk = a.descend_peak_residual_nm.expect("residual peaks logged");
        assert!((pk[0] - residual).abs() < 0.05 && pk[1] < 0.05, "{pk:?}");
        assert!(a.descend_peak_tracking_rad.is_some());
        match stop {
            None => {
                assert_eq!(a.descend_contact, None);
                assert!((close_z - (s.table_z_m + s.grasp_height_m)).abs() < 2e-3, "full descent: {close_z}");
            }
            Some(_) => {
                assert_eq!(a.descend_contact, Some(true), "{a:?}");
                let h = f64::from(a.descend_contact_height_m.unwrap());
                assert!(h > s.grasp_height_m + 0.01 && h < 0.08 + 1e-3, "{h}");
                assert!((close_z - (s.table_z_m + h)).abs() < 3e-3, "closed where it stopped: {close_z} vs {h}");
            }
        }
    }
}

// ---- holding re-check after the lift ----

/// Held through the lift: done. The object slips out after the close (the jaw closes onto its
/// hold target, the grip torque drops): the re-grip closes the jaws fully, DROPPED at lift
/// height, gripper not reopened.
#[tokio::test]
async fn post_lift_recheck_reports_a_dropped_object() {
    for drop_it in [false, true] {
        let setup = GraspSetup::default();
        let rig = rig(setup.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
        let start_r = start_pose(&rig).await.r;
        let mut s = setup.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
        if drop_it {
            wait_phase(&rig.sup, id, "lift", Some(true)).await;
            rig.hold.store(false, Ordering::SeqCst);
            tokio::time::sleep(Duration::from_millis(30)).await;
            rig.sup.inner().write().await.torques[6] = 0.0;
        }
        let a = wait_done(&rig.sup, id, 60.0, |_| {}).await;
        let pose = start_pose(&rig).await;
        let j7 = rig.sup.inner().read().await.commanded_positions[6];
        println!("post-lift (dropped {drop_it}): {} {:?} {:?} holding {:?} gap {:?}, TCP z {:.3}, J7 command {j7:.2}",
            a.state, a.code, a.message, a.holding, a.gripper_gap_rad, pose.p[2]);
        assert!((pose.p[2] - (s.table_z_m + s.lift_height_m)).abs() < 2e-3, "at lift height");
        if drop_it {
            assert_eq!((a.state.as_str(), a.code.as_deref(), a.holding), ("failed", Some("DROPPED"), Some(false)), "{a:?}");
            assert_eq!(a.post_lift.as_deref(), Some("dropped"));
            assert!(a.gripper_gap_rad.is_some_and(|g| g < 0.3), "re-grip closed: {a:?}");
            assert!(j7 > OBJECT_J7 - 0.3, "gripper not reopened: {j7}");
            assert_idle_after(&rig.sup, id).await;
        } else {
            assert_eq!((a.state.as_str(), a.holding, a.post_lift.as_deref()), ("done", Some(true), Some("held")), "{a:?}");
        }
    }
}

/// The object is still in the jaws after the lift but the grip torque is gone (it turned in the
/// jaws; the jaw rests on its hold target): the re-grip stops on it, done with `regripped`.
#[tokio::test]
async fn post_lift_regrip_keeps_a_loose_object() {
    let setup = GraspSetup::default();
    let rig = rig(setup.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, "lift", Some(true)).await;
    // loose: the jaw reaches its hold target, no grip torque
    rig.hold.store(false, Ordering::SeqCst);
    tokio::time::sleep(Duration::from_millis(30)).await;
    rig.sup.inner().write().await.torques[6] = 0.0;
    // the object is still between the jaws: the re-grip stops on it
    wait_phase(&rig.sup, id, "regrip", None).await;
    rig.hold.store(true, Ordering::SeqCst);
    let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;
    let pose = start_pose(&rig).await;
    println!("loose object: {} {:?} holding {:?} gap {:?} post_lift {:?}, TCP z {:.3}", a.state, a.code, a.holding, a.gripper_gap_rad, a.post_lift, pose.p[2]);
    assert_eq!((a.state.as_str(), a.holding, a.post_lift.as_deref()), ("done", Some(true), Some("regripped")), "{a:?}");
    assert!(a.gripper_gap_rad.is_some_and(|g| g >= 0.3), "{a:?}");
    assert!((pose.p[2] - (s.table_z_m + s.lift_height_m)).abs() < 2e-3);
}

/// A wide object stops the grasp before the descent, with a confident angle and with a low one
/// (a disc or a square: the width is valid without an angle).
#[tokio::test]
async fn too_wide_stops_before_descend() {
    for conf in [0.9, 0.05] {
        too_wide_case(conf).await;
    }
}

async fn too_wide_case(conf: f64) {
    let setup = GraspSetup { camera_tilt_deg: 0.0, max_grasp_width_m: 0.060, ..GraspSetup::default() };
    let rig = rig(setup.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
    *rig.sim.half_override.lock().unwrap() = Some([0.035, 0.035]); // real 70 mm wide box
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());

    *rig.sim.angle.lock().unwrap() = Some((0.0, conf));
    *rig.sim.width_px.lock().unwrap() = Some(350.0);

    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let sup = rig.sup.clone();
    let mut min_z = f64::MAX;
    let a = wait_done(&rig.sup, id, 30.0, |_| {
        if let Ok(inner) = sup.inner().try_read() {
            let z = kinematics::fk(&kinematics::q6(&inner.commanded_positions)).p[2];
            if z < min_z { min_z = z; }
        }
    }).await;

    println!("too wide (angle_conf {conf}): {} {:?}, phase {:?}, width {:?}, min TCP z {min_z:.4}", a.state, a.code, a.phase, a.grasp_width_m);
    assert_eq!(a.state, "failed", "{a:?}");
    assert_eq!(a.code.as_deref(), Some("TOO_WIDE"), "{a:?}");
    assert_eq!(a.phase.as_deref(), Some("align"), "{a:?}");
    let measured_w = a.grasp_width_m.expect("grasp_width_m recorded in action");
    assert!(measured_w > 0.060, "measured width {measured_w} should exceed 0.060");
    let approach_z = s.table_z_m + s.approach_height_m;
    assert!(min_z >= approach_z - 0.005, "TCP descended to {min_z:.4}, below approach height {approach_z:.4}");
}

#[tokio::test]
async fn width_within_limit_grasps() {
    let setup = GraspSetup {
        camera_tilt_deg: 0.0,
        max_grasp_width_m: 0.075,
        ..GraspSetup::default()
    };
    let rig = rig(setup.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());

    *rig.sim.angle.lock().unwrap() = Some((0.0, 0.9));
    *rig.sim.width_px.lock().unwrap() = Some(160.0);

    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;

    println!("within limit: {} {:?}, holding {:?}, width {:?}", a.state, a.code, a.holding, a.grasp_width_m);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    let measured_w = a.grasp_width_m.expect("grasp_width_m recorded in action");
    assert!((measured_w - 0.040).abs() < 0.008, "measured width {measured_w} vs expected ~0.040");
}

#[tokio::test]
async fn noisy_angles_skips_align_and_too_wide_fires_along_jaw_axis() {
    let setup = GraspSetup { camera_tilt_deg: 0.0, max_grasp_width_m: 0.060, align_max_angle_spread_deg: 15.0, ..GraspSetup::default() };
    let rig = rig(setup.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
    *rig.sim.half_override.lock().unwrap() = Some([0.035, 0.035]); // real 70 mm wide box
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());

    *rig.sim.angle.lock().unwrap() = Some((0.0, 0.9));
    *rig.sim.angle_noise.lock().unwrap() = Some(40.0);
    *rig.sim.width_px.lock().unwrap() = Some(350.0);

    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;

    assert_eq!(a.state, "failed");
    assert_eq!(a.code.as_deref(), Some("TOO_WIDE"));
    assert_eq!(a.align.as_deref(), Some("skipped:angle_spread"));
    let spread = a.angle_spread_deg.expect("angle_spread_deg recorded");
    assert!(spread > 15.0, "spread {spread} should exceed 15 deg");
    let measured_w = a.grasp_width_m.expect("grasp_width_m recorded");
    assert!(measured_w > 0.060, "measured width along jaw axis {measured_w} should exceed 0.060");
}

#[tokio::test]
async fn dry_run_checks_reachability_without_starting_action() {
    let setup = GraspSetup { camera_tilt_deg: 0.0, ..GraspSetup::default() };
    let mut w = ws_rig_exec_from(setup, centred_lens(), 0.0, look_down_start(0.0, 0.24), [0.0, 0.0], None).await;
    let body_ok = tap(&w.rig).await;
    let mut body_dry = body_ok.clone();
    body_dry["dry_run"] = json!(true);

    // 1. In-reach target passes dry run
    let (reachable, code, message) = grasp::dry_run(&w.rig.sup, &body_dry).await;
    assert!(reachable, "in-reach target should be reachable");
    assert_eq!(code, None);
    assert_eq!(message, None);

    // Verify no action started and no macro alive
    let obs = w.rig.sup.get_observation().await;
    assert!(obs.action.is_none() && obs.previous_action.is_none());

    // 2. Unreachable target (out of reach / workspace violation) fails dry run
    let mut body_out = body_dry.clone();
    body_out["overrides"] = json!({"table_z_m": -0.3, "approach_height_m": 0.1});
    let (reachable, code, message) = grasp::dry_run(&w.rig.sup, &body_out).await;
    assert!(!reachable, "workspace violation target should be unreachable");
    assert!(code.is_some(), "code should be Some on unreachable: {code:?}");
    assert!(message.is_some());

    // 3. WS command_ack supports dry_run
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body_dry).await;
    assert_eq!(res["type"], "command_ack");
    assert_eq!(res["reachable"], true);
    assert!(res["action_id"].is_null(), "dry run should not return action_id");
    let obs = w.rig.sup.get_observation().await;
    assert!(obs.action.is_none() && obs.previous_action.is_none());
}

#[tokio::test]
async fn grasp_diagnostics_phase_ms_and_motions_with_tracking_error() {
    let setup = GraspSetup::default();
    let rig = rig(setup.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());

    // Continuously force measured offset on J1 (measured differs from commanded by 0.02 rad ~ 5 mm)
    let sup_offset = rig.sup.clone();
    let offset_active = Arc::new(AtomicBool::new(true));
    let offset_active_bg = offset_active.clone();
    tokio::spawn(async move {
        while offset_active_bg.load(Ordering::SeqCst) {
            tokio::time::sleep(Duration::from_millis(1)).await;
            let mut inner = sup_offset.inner().write().await;
            if inner.commanded_positions.len() >= 6 && inner.measured_positions.len() >= 6 {
                inner.measured_positions[0] = inner.commanded_positions[0] + 0.02;
            }
        }
    });

    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let a = wait_done(&rig.sup, id, 40.0, |_| {}).await;
    offset_active.store(false, Ordering::SeqCst);
    assert_eq!(a.state, "done");

    // Phase timing verification
    assert!(!a.phase_ms.is_empty(), "phase_ms should not be empty");
    assert!(a.phase_ms.contains_key("approach"), "missing approach phase: {:?}", a.phase_ms);
    assert!(a.phase_ms.contains_key("descend"), "missing descend phase: {:?}", a.phase_ms);
    assert!(a.phase_ms.contains_key("lift"), "missing lift phase: {:?}", a.phase_ms);

    let sum_ms: u32 = a.phase_ms.values().sum();
    let wall_ms = ((a.finished_at.unwrap() - a.started_at) * 1000.0) as u32;
    assert!(sum_ms <= wall_ms + 100, "sum of phase_ms {sum_ms} should be <= wall time {wall_ms}");

    // Motion diagnostics verification
    assert!(!a.motions.is_empty(), "motions should not be empty");
    for m in &a.motions {
        assert!(m.ms > 0, "motion duration should be positive: {:?}", m);
    }
    assert!(a.motions.iter().any(|m| m.track_mm > 1.0), "track_mm should reflect measured offset: {:?}", a.motions);
}

#[tokio::test]
async fn orchestrator_test_pre_open_j7_before_descend() {
    let setup = GraspSetup { pre_open: armd::grasp::PreOpen::On, pre_open_margin_m: 0.015, ..GraspSetup::default() };
    let rig = rig(setup.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    *rig.sim.angle.lock().unwrap() = Some((0.0, 0.1));
    *rig.sim.width_px.lock().unwrap() = Some(160.0);
    let sup = rig.sup.clone();
    let mut pre_descend_j7 = None;
    let body = tap(&rig).await;
    let hard_error_m = grasp::dry_run_task(&rig.sup, rig.sim.as_ref(), &body).await.fields()["jaw"]["hard_error_m"].as_f64().unwrap();
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &body).await.expect("grasp accepted");
    let a = wait_done(&rig.sup, id, 40.0, |_| {
        if let Ok(inner) = sup.inner().try_read() {
            if inner.last_action.as_ref().and_then(|x| x.phase.as_deref()) == Some("descend") && pre_descend_j7.is_none() {
                pre_descend_j7 = inner.commanded_positions.get(6).copied();
            }
        }
    }).await;
    assert_eq!((a.state.as_str(), a.holding, a.pre_open.as_deref()), ("done", Some(true), Some("done")));
    let (pre_w, meas_w) = (a.pre_open_m.unwrap(), f64::from(a.grasp_width_m.unwrap()));
    let app = Pose::new(grasp::look_down(&start_r), [rig.object[0], rig.object[1], s.table_z_m + s.approach_height_m]);
    let hi = Pose::new(app.r, [app.p[0], app.p[1], app.p[2] + f64::from(a.probe_dz_m.unwrap_or(0.0))]);
    let mk_v = |p: Pose| {
        let d = grasp::Detection { label: "cup".into(), score: 0.9, raw_score_valid: true, box_norm: rig.sim.project_box(&p).unwrap(), angle_deg: None, angle_conf: None, grasp_width_px: None, mask_focus: false, disp_fg: None, disp_bg: None, depth_conf: None, length_px: None, jaw_clear: None, depth_angle_deg: None, depth_angle_conf: None, depth_width_px: None, contour_norm: None };
        grasp::View::from_frames(&d, std::slice::from_ref(&d), p, rig.sim.cam.size, "v").unwrap()
    };
    let span = grasp::HeightSpan::from_accepted(s.table_z_m, f64::from(a.object_height_m.unwrap()), s.approach_height_m, f64::from(a.close_height_m.unwrap()), "scale");
    let u3 = kinematics::column(&app.r, 1);
    let fit = grasp::evaluate_gate(&rig.sim.cam, &[mk_v(app), mk_v(hi)], span, [app.p[0], app.p[1]], [u3[0], u3[1]], hard_error_m, 0.085, Some(s.max_grasp_width_m)).unwrap().fit().unwrap();
    let expected_pre_w = (meas_w + s.pre_open_margin_m).max(fit.min_opening_m);
    assert!((f64::from(pre_w) - expected_pre_w).abs() < 0.001, "pre_open_m {pre_w} vs max(w+margin, fit_min)={expected_pre_w:.6}");
    let j7 = pre_descend_j7.expect("J7 captured during descend phase");
    let expected_j7 = -5.7 * (pre_w / 0.085);
    assert!((j7 - expected_j7).abs() < 0.2, "J7 {j7} before descend should be near {expected_j7}");
    let held_w = a.held_width_m.expect("held_width_m recorded");
    assert!(held_w > 0.02 && held_w < 0.06, "held_width_m {held_w} within object bounds");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pre_open_skip_conditions() {
    // 1. PreOpen::Auto without calibration skips with "skipped:uncalibrated"
    let c1 = async {
        let setup_auto = GraspSetup {
            pre_open: armd::grasp::PreOpen::Auto,
            ..GraspSetup::default()
        };
        let r = rig(setup_auto.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
        let start_r = start_pose(&r).await.r;
        let mut s = setup_auto.clone();
        s.grip_pixel_norm = calibrate_grip(&r, &setup_auto, &start_r);
        r.sup.inner().write().await.set_grasp_setup(s.clone());
        *r.sim.width_px.lock().unwrap() = Some(160.0);

        let (id, _) = grasp::start(&r.sup, r.sup.capture_admission_stamp(), r.sim.clone(), &tap(&r).await).await.expect("grasp accepted");
        let a = wait_done(&r.sup, id, 30.0, |_| {}).await;
        assert_eq!(a.pre_open.as_deref(), Some("skipped:uncalibrated"));
    };

    // 2. PreOpen::Off records "off"
    let c2 = async {
        let setup_off = GraspSetup {
            pre_open: armd::grasp::PreOpen::Off,
            ..GraspSetup::default()
        };
        let r = rig(setup_off.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
        let start_r = start_pose(&r).await.r;
        let mut s = setup_off.clone();
        s.grip_pixel_norm = calibrate_grip(&r, &setup_off, &start_r);
        r.sup.inner().write().await.set_grasp_setup(s.clone());
        *r.sim.width_px.lock().unwrap() = Some(160.0);

        let (id, _) = grasp::start(&r.sup, r.sup.capture_admission_stamp(), r.sim.clone(), &tap(&r).await).await.expect("grasp accepted");
        let a = wait_done(&r.sup, id, 30.0, |_| {}).await;
        assert_eq!(a.pre_open.as_deref(), Some("off"));
    };

    // 3. PreOpen::On with width reaching/exceeding open_rad skips with "skipped:open_rad"
    // At approach height 0.15 m, fx 600, 310 px -> ~0.077 m + 0.015 margin = 0.092 m >= 0.085 m (open_rad)
    let c3 = async {
        let setup_wide = GraspSetup {
            pre_open: armd::grasp::PreOpen::On,
            pre_open_margin_m: 0.015,
            max_grasp_width_m: 0.10, // allow wider object to pass TOO_WIDE
            ..GraspSetup::default()
        };
        let r = rig(setup_wide.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
        let start_r = start_pose(&r).await.r;
        let mut s = setup_wide.clone();
        s.grip_pixel_norm = calibrate_grip(&r, &setup_wide, &start_r);
        r.sup.inner().write().await.set_grasp_setup(s.clone());
        *r.sim.width_px.lock().unwrap() = Some(310.0);

        let (id, _) = grasp::start(&r.sup, r.sup.capture_admission_stamp(), r.sim.clone(), &tap(&r).await).await.expect("grasp accepted");
        let a = wait_done(&r.sup, id, 30.0, |_| {}).await;
        assert_eq!(a.pre_open.as_deref(), Some("skipped:open_rad"));
    };

    // 4. No width reported -> "skipped:no_width"
    let c4 = async {
        let setup_nowidth = GraspSetup {
            pre_open: armd::grasp::PreOpen::On,
            ..GraspSetup::default()
        };
        let r = rig(setup_nowidth.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
        let start_r = start_pose(&r).await.r;
        let mut s = setup_nowidth.clone();
        s.grip_pixel_norm = calibrate_grip(&r, &setup_nowidth, &start_r);
        r.sup.inner().write().await.set_grasp_setup(s.clone());
        *r.sim.width_px.lock().unwrap() = None;

        let (id, _) = grasp::start(&r.sup, r.sup.capture_admission_stamp(), r.sim.clone(), &tap(&r).await).await.expect("grasp accepted");
        let a = wait_done(&r.sup, id, 30.0, |_| {}).await;
        assert_eq!(a.pre_open.as_deref(), Some("skipped:no_width"));
    };

    tokio::join!(c1, c2, c3, c4);
}

#[tokio::test]
async fn calibrated_too_wide_limit() {
    let setup = GraspSetup { max_grasp_width_m: 0.075, pre_open_margin_m: 0.015, ..GraspSetup::default() };
    let r = rig(setup.clone(), centred_lens(), 0.0, [0.0, 0.0], false).await;
    *r.sim.half_override.lock().unwrap() = Some([0.0345, 0.0345]); // real 69 mm box (0.065 < 0.069 < 0.075)
    let start_r = start_pose(&r).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&r, &setup, &start_r);
    r.sup.inner().write().await.set_grasp_setup(s.clone());

    // Set calibrated jaw opening: open_rad -5.7 gives 0.080 m opening.
    // Calibrated limit = 0.080 - 0.015 = 0.065 m (below max_grasp_width_m 0.075).
    {
        let mut inner = r.sup.inner().write().await;
        if let Some(p) = inner.config.gripper_policy.as_mut() {
            p.jaw_opening = Some(armd::model::JawOpening {
                points: vec![[0.0, 0.0], [-5.7, 0.080]],
                calibrated: true,
            });
        }
    }

    // Width is 275 px -> ~0.069 m (between 0.065 and 0.075)
    *r.sim.angle.lock().unwrap() = Some((0.0, 0.9));
    *r.sim.width_px.lock().unwrap() = Some(275.0);

    let (id, _) = grasp::start(&r.sup, r.sup.capture_admission_stamp(), r.sim.clone(), &tap(&r).await).await.expect("grasp accepted");
    let a = wait_done(&r.sup, id, 30.0, |_| {}).await;

    assert_eq!(a.state, "failed");
    assert_eq!(a.code.as_deref(), Some("TOO_WIDE"));
    let measured_w = a.grasp_width_m.expect("width recorded");
    assert!(measured_w > 0.065 && measured_w < 0.075, "width {measured_w} between calib limit 0.065 and max 0.075");
}

#[tokio::test]
async fn grasp_records_focus_calls_and_clears_at_end() {
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    let r = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&r).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&r, &setup, &start_r);
    r.sup.inner().write().await.set_grasp_setup(s.clone());

    let body = tap(&r).await;
    let b = body["box_norm"].as_array().unwrap();
    let tapped_box = [
        b[0].as_f64().unwrap(),
        b[1].as_f64().unwrap(),
        b[2].as_f64().unwrap(),
        b[3].as_f64().unwrap(),
    ];

    let (id, _) = grasp::start(&r.sup, r.sup.capture_admission_stamp(), r.sim.clone(), &body).await.expect("grasp accepted");
    let a = wait_done(&r.sup, id, 30.0, |_| {}).await;
    assert_eq!(a.state, "done");

    let calls = r.sim.focus_calls.lock().unwrap().clone();
    assert!(!calls.is_empty(), "focus calls should be recorded");
    // First focus call is set at centring start with the tapped box and label
    assert_eq!(calls[0].0.as_deref(), Some("cup"));
    assert_eq!(calls[0].1, tapped_box);
    assert_eq!(calls[0].2, 2000);
    // Last focus call clears focus with ttl 0
    assert_eq!(calls.last().unwrap().2, 0);
}

#[tokio::test]
async fn grasp_completes_when_mask_focus_fails() {
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    let r = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&r).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&r, &setup, &start_r);
    r.sup.inner().write().await.set_grasp_setup(s.clone());

    // Simulate focus failure (e.g. older detector returning error)
    r.sim.focus_error.store(true, Ordering::SeqCst);

    let (id, _) = grasp::start(&r.sup, r.sup.capture_admission_stamp(), r.sim.clone(), &tap(&r).await).await.expect("grasp accepted");
    let a = wait_done(&r.sup, id, 30.0, |_| {}).await;
    assert_eq!(a.state, "done");
    assert_eq!(a.holding, Some(true));
}

#[tokio::test]
async fn depth_oblique_ransac_skips_probe_and_grasps() {
    let setup = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), ..GraspSetup::default() };
    let rig = rig(setup.clone(), Truth::same(), 20.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());

    rig.sim.per_request.store(true, Ordering::SeqCst);
    rig.sim.depth_available.store(true, Ordering::SeqCst);
    *rig.sim.width_px.lock().unwrap() = Some(40.0);
    *rig.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: false,
        a0: 2.7,
        b0: 0.45,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(65.0),
        drift_per_frame: false,
    });

    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;
    assert_eq!(a.state, "done");
    assert_eq!(a.holding, Some(true));
    assert_eq!(a.probe_dz_m, None, "mechanical height probe should be skipped");
    assert_eq!(a.height_source.as_deref(), Some("depth"));
    assert_eq!(a.depth_anchor.as_deref(), Some("oblique_ransac"));
    assert!(
        (a.object_height_m.unwrap() as f64 - rig.sim.object.height).abs() < 0.005,
        "object height error exceeds 5 mm: {:?}",
        a.object_height_m
    );
    assert!(a.object_length_m.is_some(), "object_length_m should be present");
    assert!(a.grasp_width_m.is_some(), "grasp_width_m should be present");
    assert_eq!(a.jaw_clear, Some(true));
}

#[tokio::test]
async fn depth_metric_model_vertical_and_occluded() {
    let setup = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), ..GraspSetup::default() };
    let rig1 = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r1 = start_pose(&rig1).await.r;
    let mut s1 = setup.clone();
    s1.grip_pixel_norm = calibrate_grip(&rig1, &setup, &start_r1);
    rig1.sup.inner().write().await.set_grasp_setup(s1.clone());

    rig1.sim.per_request.store(true, Ordering::SeqCst);
    rig1.sim.depth_available.store(true, Ordering::SeqCst);
    *rig1.sim.width_px.lock().unwrap() = Some(35.0);
    *rig1.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: true,
        a0: 1.0,
        b0: 0.0,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id, _) = grasp::start(&rig1.sup, rig1.sup.capture_admission_stamp(), rig1.sim.clone(), &tap(&rig1).await).await.expect("grasp accepted");
    let a = wait_done(&rig1.sup, id, 30.0, |_| {}).await;
    assert_eq!(a.state, "done");
    assert_eq!(a.holding, Some(true));
    assert_eq!(a.probe_dz_m, None);
    assert_eq!(a.height_source.as_deref(), Some("depth"));
    assert_eq!(a.depth_anchor.as_deref(), Some("metric_table"));
    assert!((a.object_height_m.unwrap() as f64 - rig1.sim.object.height).abs() < 0.005);

    // 2. Occluded table: no depth calibration, the box-scale probe measures the height
    let rig2 = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r2 = start_pose(&rig2).await.r;
    let mut s2 = setup.clone();
    s2.grip_pixel_norm = calibrate_grip(&rig2, &setup, &start_r2);
    rig2.sup.inner().write().await.set_grasp_setup(s2.clone());

    rig2.sim.per_request.store(true, Ordering::SeqCst);
    rig2.sim.depth_available.store(true, Ordering::SeqCst);
    *rig2.sim.width_px.lock().unwrap() = Some(35.0);
    *rig2.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: true,
        a0: 1.0,
        b0: 0.0,
        occluded_table: true,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id2, _) = grasp::start(&rig2.sup, rig2.sup.capture_admission_stamp(), rig2.sim.clone(), &tap(&rig2).await).await.expect("grasp accepted");
    let a2 = wait_done(&rig2.sup, id2, 30.0, |_| {}).await;
    assert_eq!(a2.state, "done");
    assert_eq!(a2.holding, Some(true));
    assert!(a2.probe_dz_m.is_some(), "probe_height should run when the table is occluded");
    assert_eq!(a2.height_source.as_deref(), Some("scale"));
    assert!(a2.depth_anchor.is_none());

    // 3. TOO_WIDE rejection with wide grasp_width_px
    let rig3 = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r3 = start_pose(&rig3).await.r;
    let mut s3 = setup.clone();
    s3.grip_pixel_norm = calibrate_grip(&rig3, &setup, &start_r3);
    s3.max_grasp_width_m = 0.02; // 20 mm max
    rig3.sup.inner().write().await.set_grasp_setup(s3.clone());

    rig3.sim.per_request.store(true, Ordering::SeqCst);
    rig3.sim.depth_available.store(true, Ordering::SeqCst);
    *rig3.sim.width_px.lock().unwrap() = Some(250.0);
    *rig3.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: true,
        a0: 1.0,
        b0: 0.0,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id3, _) = grasp::start(&rig3.sup, rig3.sup.capture_admission_stamp(), rig3.sim.clone(), &tap(&rig3).await).await.expect("grasp accepted");
    let a3 = wait_done(&rig3.sup, id3, 30.0, |_| {}).await;
    assert_eq!(a3.state, "failed");
    assert_eq!(a3.code.as_deref(), Some("TOO_WIDE"));
}

#[tokio::test]
async fn depth_unanchored_or_low_conf_falls_back_to_probe_height() {
    let setup = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), height_probe_m: 0.04, ..GraspSetup::default() };

    // 1. Low confidence depth (< 0.35 threshold) falls back to probe_height
    let rig1 = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r1 = start_pose(&rig1).await.r;
    let mut s1 = setup.clone();
    s1.grip_pixel_norm = calibrate_grip(&rig1, &setup, &start_r1);
    rig1.sup.inner().write().await.set_grasp_setup(s1.clone());

    rig1.sim.per_request.store(true, Ordering::SeqCst);
    rig1.sim.depth_available.store(true, Ordering::SeqCst);
    *rig1.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: true,
        a0: 1.0,
        b0: 0.0,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.20),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id1, _) = grasp::start(&rig1.sup, rig1.sup.capture_admission_stamp(), rig1.sim.clone(), &tap(&rig1).await).await.expect("grasp accepted");
    let a1 = wait_done(&rig1.sup, id1, 30.0, |_| {}).await;
    assert_eq!(a1.state, "done");
    assert_eq!(a1.holding, Some(true));
    assert_eq!(a1.height_source.as_deref(), Some("scale"));
    assert!(a1.probe_dz_m.is_some(), "mechanical probe_height should have run");

    // 2. Unanchored depth (metric_model = false, vertical pose, occluded table -> calibration fails) falls back to probe_height
    let rig2 = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r2 = start_pose(&rig2).await.r;
    let mut s2 = setup.clone();
    s2.grip_pixel_norm = calibrate_grip(&rig2, &setup, &start_r2);
    rig2.sup.inner().write().await.set_grasp_setup(s2.clone());

    rig2.sim.per_request.store(true, Ordering::SeqCst);
    rig2.sim.depth_available.store(true, Ordering::SeqCst);
    *rig2.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: false,
        a0: 2.7,
        b0: 0.45,
        occluded_table: true,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id2, _) = grasp::start(&rig2.sup, rig2.sup.capture_admission_stamp(), rig2.sim.clone(), &tap(&rig2).await).await.expect("grasp accepted");
    let a2 = wait_done(&rig2.sup, id2, 30.0, |_| {}).await;
    assert_eq!(a2.state, "done");
    assert_eq!(a2.holding, Some(true));
    assert_eq!(a2.height_source.as_deref(), Some("scale"));
    assert!(a2.probe_dz_m.is_some(), "mechanical probe_height should have run");
}

#[tokio::test]
async fn depth_tall_object_fails_when_the_probe_cannot_measure() {
    let setup = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), approach_height_m: 0.10, height_probe_m: 0.04, ..GraspSetup::default() };
    let rig = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());

    rig.sim.per_request.store(true, Ordering::SeqCst);
    rig.sim.depth_available.store(true, Ordering::SeqCst);
    *rig.sim.top.lock().unwrap() = Some(0.09);
    *rig.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: true,
        a0: 1.0,
        b0: 0.0,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;
    assert_eq!(a.state, "failed");
    assert_eq!(a.code.as_deref(), Some("OBJECT_TOO_TALL"));
    // the probe ran and could not measure (the close object touches the border), so the depth
    // height decides
    assert_eq!(a.height_source, None);
}

#[tokio::test]
async fn depth_guards_lens_unknown_table_conflict_and_drift() {
    let setup = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), height_probe_m: 0.04, ..GraspSetup::default() };

    // 1. Truth { known_offset: false, ..Truth::same() } (!lens_known) with depth_available = true skips FK depth anchoring
    let rig1 = rig(setup.clone(), Truth { known_offset: false, ..Truth::same() }, 0.0, [0.0, 0.0], false).await;
    let start_r1 = start_pose(&rig1).await.r;
    let mut s1 = setup.clone();
    s1.grip_pixel_norm = calibrate_grip(&rig1, &setup, &start_r1);
    rig1.sup.inner().write().await.set_grasp_setup(s1.clone());

    rig1.sim.per_request.store(true, Ordering::SeqCst);
    rig1.sim.depth_available.store(true, Ordering::SeqCst);
    *rig1.sim.width_px.lock().unwrap() = Some(35.0);
    *rig1.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: true,
        a0: 1.0,
        b0: 0.0,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id1, _) = grasp::start(&rig1.sup, rig1.sup.capture_admission_stamp(), rig1.sim.clone(), &tap(&rig1).await).await.expect("grasp accepted");
    let a1 = wait_done(&rig1.sup, id1, 30.0, |_| {}).await;
    assert_eq!(a1.state, "done");
    assert_eq!(a1.holding, Some(true));
    assert!(a1.depth_anchor.is_none(), "depth_anchor should be None when lens is unknown");

    // 2. metric_model: true, a0: 1.8, occluded_table: false (visible table contradicts FK) falls back to probe_height
    let rig2 = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r2 = start_pose(&rig2).await.r;
    let mut s2 = setup.clone();
    s2.grip_pixel_norm = calibrate_grip(&rig2, &setup, &start_r2);
    rig2.sup.inner().write().await.set_grasp_setup(s2.clone());

    rig2.sim.per_request.store(true, Ordering::SeqCst);
    rig2.sim.depth_available.store(true, Ordering::SeqCst);
    *rig2.sim.width_px.lock().unwrap() = Some(35.0);
    *rig2.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: true,
        a0: 1.8,
        b0: 0.0,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id2, _) = grasp::start(&rig2.sup, rig2.sup.capture_admission_stamp(), rig2.sim.clone(), &tap(&rig2).await).await.expect("grasp accepted");
    let a2 = wait_done(&rig2.sup, id2, 30.0, |_| {}).await;
    assert_eq!(a2.state, "done");
    assert_eq!(a2.holding, Some(true));
    assert_eq!(a2.height_source.as_deref(), Some("scale"));
    assert!(a2.probe_dz_m.is_some(), "probe_height should have run");

    // 3. Stationary vertical relative model (metric_model: false, a0: 2.7, b0: 0.45, drift_per_frame: false)
    // starting at look_down_start(0.0, 0.26) with approach_height_m: 0.15 calibrates via two_height_fk
    let s3_base = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), approach_height_m: 0.15, height_probe_m: 0.04, ..GraspSetup::default() };
    let rig3 = rig_mounted(s3_base.clone(), Truth::same(), 0.0, look_down_start(0.0, 0.26), [0.0, 0.0], false).await;
    let start_r3 = start_pose(&rig3).await.r;
    let mut s3 = s3_base.clone();
    s3.grip_pixel_norm = calibrate_grip(&rig3, &s3_base, &start_r3);
    rig3.sup.inner().write().await.set_grasp_setup(s3.clone());

    rig3.sim.per_request.store(true, Ordering::SeqCst);
    rig3.sim.depth_available.store(true, Ordering::SeqCst);
    *rig3.sim.width_px.lock().unwrap() = Some(35.0);
    *rig3.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: false,
        a0: 2.7,
        b0: 0.45,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id3, _) = grasp::start(&rig3.sup, rig3.sup.capture_admission_stamp(), rig3.sim.clone(), &tap(&rig3).await).await.expect("grasp accepted");
    let a3 = wait_done(&rig3.sup, id3, 30.0, |_| {}).await;
    assert_eq!(a3.state, "done");
    assert_eq!(a3.holding, Some(true));
    assert_eq!(a3.depth_anchor.as_deref(), Some("two_height_fk"));
    assert!(
        (a3.object_height_m.unwrap() as f64 - rig3.sim.object.height).abs() < 0.005,
        "two_height_fk height error: {:?}",
        a3.object_height_m
    );

    // whereas drift_per_frame: true rejects two_height_fk and falls back to probe_height
    let rig4 = rig_mounted(s3_base.clone(), Truth::same(), 0.0, look_down_start(0.0, 0.26), [0.0, 0.0], false).await;
    let start_r4 = start_pose(&rig4).await.r;
    let mut s4 = s3_base.clone();
    s4.grip_pixel_norm = calibrate_grip(&rig4, &s3_base, &start_r4);
    rig4.sup.inner().write().await.set_grasp_setup(s4.clone());

    rig4.sim.per_request.store(true, Ordering::SeqCst);
    rig4.sim.depth_available.store(true, Ordering::SeqCst);
    *rig4.sim.width_px.lock().unwrap() = Some(35.0);
    *rig4.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: false,
        a0: 2.7,
        b0: 0.45,
        occluded_table: false,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: true,
    });

    let (id4, _) = grasp::start(&rig4.sup, rig4.sup.capture_admission_stamp(), rig4.sim.clone(), &tap(&rig4).await).await.expect("grasp accepted");
    let a4 = wait_done(&rig4.sup, id4, 30.0, |_| {}).await;
    assert_eq!(a4.state, "done");
    assert_eq!(a4.holding, Some(true));
    assert_eq!(a4.height_source.as_deref(), Some("scale"));
    assert!(a4.probe_dz_m.is_some(), "probe_height should have run on drift");

    // 5. metric_model: true, a0: 1.8, occluded_above_z: Some(0.20) starting at look_down_start(0.0, 0.26)
    // with approach_height_m: 0.15 (frame0 at z = 0.26 is occluded and gives no calibration,
    // overhead_frame at z = 0.15 sees conflicting table -> falls back to probe_height)
    let s5_base = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), approach_height_m: 0.15, height_probe_m: 0.04, ..GraspSetup::default() };
    let rig5 = rig_mounted(s5_base.clone(), Truth::same(), 0.0, look_down_start(0.0, 0.26), [0.0, 0.0], false).await;
    let start_r5 = start_pose(&rig5).await.r;
    let mut s5 = s5_base.clone();
    s5.grip_pixel_norm = calibrate_grip(&rig5, &s5_base, &start_r5);
    rig5.sup.inner().write().await.set_grasp_setup(s5.clone());

    rig5.sim.per_request.store(true, Ordering::SeqCst);
    rig5.sim.depth_available.store(true, Ordering::SeqCst);
    *rig5.sim.width_px.lock().unwrap() = Some(35.0);
    *rig5.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model: true,
        a0: 1.8,
        b0: 0.0,
        occluded_table: false,
        occluded_above_z: Some(0.20),
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(60.0),
        drift_per_frame: false,
    });

    let (id5, _) = grasp::start(&rig5.sup, rig5.sup.capture_admission_stamp(), rig5.sim.clone(), &tap(&rig5).await).await.expect("grasp accepted");
    let a5 = wait_done(&rig5.sup, id5, 30.0, |_| {}).await;
    assert_eq!(a5.state, "done");
    assert_eq!(a5.holding, Some(true));
    assert!(a5.depth_anchor.is_none());
    assert_eq!(a5.height_source.as_deref(), Some("scale"));
    assert!(a5.probe_dz_m.is_some(), "probe_height should have run when table contradicted prior");
}

/// e537a3f behaviour: a depth height decides before the probe.
const DEPTH_DECIDES: [HeightSource; 2] = [HeightSource::Depth, HeightSource::Probe];

fn metric_depth() -> DepthSim {
    DepthSim { metric_model: true, a0: 1.0, b0: 0.0, occluded_table: false, occluded_above_z: None, depth_conf: Some(0.95), jaw_clear: Some(true), length_px: Some(60.0), drift_per_frame: false }
}

/// Vertical start, triggered frames with depth inference, grip pixel calibrated.
async fn depth_rig(setup: GraspSetup, depth: DepthSim, width_px: Option<f64>, top: Option<f64>) -> Rig {
    let rig = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s);
    rig.sim.per_request.store(true, Ordering::SeqCst);
    rig.sim.depth_available.store(true, Ordering::SeqCst);
    *rig.sim.width_px.lock().unwrap() = width_px;
    *rig.sim.top.lock().unwrap() = top;
    *rig.sim.depth_sim.lock().unwrap() = Some(depth);
    rig
}

async fn run_to_end(rig: &Rig) -> ActionStatus {
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(rig).await).await.expect("grasp accepted");
    wait_done(&rig.sup, id, 30.0, |_| {}).await
}

/// (source, value, used, record_only, reason) of every height estimate.
fn estimates(a: &ActionStatus) -> Vec<(String, Option<f32>, bool, bool, Option<String>)> {
    a.height_estimates.iter().map(|e: &EstimateEntry| (e.source.clone(), e.value, e.used, e.record_only, e.reason.clone())).collect()
}

#[tokio::test]
async fn default_setup_records_depth_and_the_probe_decides() {
    let rig = depth_rig(GraspSetup { camera_tilt_deg: 0.0, ..GraspSetup::default() }, metric_depth(), Some(35.0), None).await;
    let a = run_to_end(&rig).await;
    println!("record-only depth: {} {:?}, {:?} {:?}, estimates {:?}", a.state, a.code, a.height_source, a.object_height_m, a.height_estimates);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    assert_eq!(a.height_source.as_deref(), Some("scale"));
    assert!(a.probe_dz_m.is_some(), "the probe decides");
    // record-only depth still reports its measurement
    assert_eq!(a.depth_anchor.as_deref(), Some("metric_table"));
    let e = estimates(&a);
    assert_eq!(e.len(), 2, "{e:?}");
    assert_eq!((e[0].0.as_str(), e[0].2, e[0].3, e[0].4.as_deref()), ("depth:metric_table", false, true, None));
    assert!((f64::from(e[0].1.unwrap()) - rig.sim.object.height).abs() < 0.005, "{e:?}");
    assert_eq!((e[1].0.as_str(), e[1].2, e[1].3), ("scale", true, false));
    assert_eq!(e[1].1, a.object_height_m);
}
