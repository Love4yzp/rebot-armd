//! Real B601-DM 2026-12-02: the detector labelled the target `banana` at the scan pose and
//! `vase` (or nothing) at the camera-down acquisition pose; the grasp ended TARGET_LOST.

use super::*;

fn decoy(label: &str, b: [f64; 4]) -> Detection {
    Detection { label: label.into(), score: 0.9, raw_score_valid: true, box_norm: b, angle_deg: None, angle_conf: None, grasp_width_px: None, mask_focus: false, disp_fg: None, disp_bg: None, depth_conf: None, length_px: None, jaw_clear: None, depth_angle_deg: None, depth_angle_conf: None, depth_width_px: None, contour_norm: None }
}

/// The target is labelled otherwise from the centring on, at the same box: the grasp tracks it
/// (continuous and triggered frames), descends, holds, and reports the flips.
#[tokio::test]
async fn relabelled_target_at_the_acquisition_pose_is_grasped() {
    for triggered in [false, true] {
        let (rig, s) = v8_recheck_rig().await;
        rig.sim.per_request.store(triggered, Ordering::SeqCst);
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
        wait_phase(&rig.sup, id, "centring", None).await;
        *rig.sim.relabel.lock().unwrap() = Some("vase".into());
        let mut phases: Vec<String> = Vec::new();
        let a = wait_done(&rig.sup, id, 60.0, |a| {
            let p = a.phase.as_deref().unwrap_or_default().to_string();
            if phases.last() != Some(&p) { phases.push(p); }
        }).await;
        println!("relabelled (triggered {triggered}): {} {:?} {:?}, label_flip {:?}, phases {phases:?}", a.state, a.code, a.message, a.label_flip);
        assert!(phases.iter().any(|p| p == "descend"), "triggered {triggered}: {phases:?} {a:?}");
        let flip = a.label_flip.clone().expect("label flips recorded");
        assert!(flip.count >= 1 && flip.label == "vase", "{flip:?}");
        let v = serde_json::to_value(&a).unwrap();
        assert_eq!(v["label_flip"]["label"], "vase", "{v}");
        let o = Outcome { status: a, centred_err_m: f64::NAN, final_pose: start_pose(&rig).await, turned: rig.sim.turned.load(Ordering::SeqCst), oriented: false };
        assert_holding_done(&o, &s, &rig.object, 0.004);
    }
}

/// The target disappears; another object with another label far from it is not taken for it.
/// Triggered frames (detector latency 120..250 ms each) end the search after `lost_frames`
/// frames, not after `lost_timeout_s`.
#[tokio::test]
async fn other_object_with_another_label_is_not_the_target() {
    for triggered in [false, true] {
        let (rig, s) = v8_recheck_rig().await;
        rig.sim.per_request.store(triggered, Ordering::SeqCst);
        rig.sim.delayed.store(triggered, Ordering::SeqCst);
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
        wait_phase(&rig.sup, id, "centring", None).await;
        rig.sim.extra.lock().unwrap().push(decoy("bottle", [0.80, 0.70, 0.95, 0.95]));
        rig.sim.visible.store(false, Ordering::SeqCst);
        let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;
        println!("decoy (triggered {triggered}): {} {:?} {:?}, label_flip {:?}", a.state, a.code, a.message, a.label_flip);
        assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("TARGET_LOST")), "{a:?}");
        assert!(a.label_flip.is_none(), "{a:?}");
        if triggered {
            let want = format!("not seen in {} fresh frames", s.lost_frames);
            assert!(a.message.as_deref().is_some_and(|m| m.contains(&want)), "{a:?}");
        }
        assert_idle_after(&rig.sup, id).await;
    }
}

/// Real B601-DM 2026-12-02: close up the object fills the image height under another label
/// ([0.357, 0.004, 0.65, 0.987]); a box centred within `match_dist_px` of the prediction is the
/// target and the centring completes. Every centring frame is cut by the image border at the
/// ends of the box only: the jaw gate measures the cross-section at the TCP
/// (`width_source` `cross_section`) and the grasp holds (before: NO_WIDTH_EVIDENCE).
#[tokio::test]
async fn frame_filling_relabelled_box_is_tracked_by_its_centre() {
    let (rig, s) = v8_recheck_rig().await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, "centring", None).await;
    *rig.sim.relabel.lock().unwrap() = Some("vase".into());
    rig.sim.fill.store(true, Ordering::SeqCst);
    let mut phases: Vec<String> = Vec::new();
    let a = wait_done(&rig.sup, id, 60.0, |a| {
        let p = a.phase.as_deref().unwrap_or_default().to_string();
        if p == "transition" { rig.sim.fill.store(false, Ordering::SeqCst); }
        if phases.last() != Some(&p) { phases.push(p); }
    }).await;
    println!("frame-filling: {} {:?} {:?}, label_flip {:?}, phases {phases:?}", a.state, a.code, a.message, a.label_flip);
    assert!(phases.iter().any(|p| p == "transition"), "centring completed: {phases:?} {a:?}");
    assert!(a.label_flip.as_ref().is_some_and(|f| f.count >= 1 && f.label == "vase"), "{a:?}");
    assert_eq!(a.width_source.as_deref(), Some("cross_section"), "{a:?}");
    assert_eq!(serde_json::to_value(&a).unwrap()["width_source"], "cross_section");
    // J6 alignment skips border-cut frames (`skipped:border`): the jaws keep the approach heading,
    // so the jaw-direction check of the unclipped tests does not apply
    assert_eq!(a.align.as_deref(), Some("skipped:border"), "{a:?}");
    let o = Outcome { status: a, centred_err_m: f64::NAN, final_pose: start_pose(&rig).await, turned: rig.sim.turned.load(Ordering::SeqCst), oriented: true };
    assert_holding_done(&o, &s, &rig.object, 0.004);
}

/// The detector's box covers the whole image at the acquisition pose (the object larger than the
/// frame, or a box over everything): every cross-section is cut by the border. The request box
/// seen at the scan pose decides the jaw gate (`width_source` `scan_view`).
#[tokio::test]
async fn frame_covering_box_falls_back_to_the_scan_view_width() {
    let (rig, s) = v8_recheck_rig().await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, "centring", None).await;
    *rig.sim.fill_half.lock().unwrap() = [0.5, 0.5];
    rig.sim.fill.store(true, Ordering::SeqCst);
    let mut phases: Vec<String> = Vec::new();
    let a = wait_done(&rig.sup, id, 60.0, |a| {
        let p = a.phase.as_deref().unwrap_or_default().to_string();
        if p == "transition" { rig.sim.fill.store(false, Ordering::SeqCst); }
        if phases.last() != Some(&p) { phases.push(p); }
    }).await;
    println!("frame-covering: {} {:?} {:?}, width_source {:?}, phases {phases:?}", a.state, a.code, a.message, a.width_source);
    assert_eq!(a.border.as_deref(), Some("cut"), "{a:?}");
    assert_eq!(a.width_source.as_deref(), Some("scan_view"), "{a:?}");
    // J6 alignment skips border-cut frames (`skipped:border`): the jaws keep the approach heading,
    // so the jaw-direction check of the unclipped tests does not apply
    assert_eq!(a.align.as_deref(), Some("skipped:border"), "{a:?}");
    let o = Outcome { status: a, centred_err_m: f64::NAN, final_pose: start_pose(&rig).await, turned: rig.sim.turned.load(Ordering::SeqCst), oriented: true };
    assert_holding_done(&o, &s, &rig.object, 0.004);
}

/// The frame-filling box of the real banana with a mask angle along its long (vertical) side:
/// cut only at its ends, J6 turns the jaws across it, the jaw gate measures the cross-section
/// at the TCP and the grasp holds.
#[tokio::test]
async fn end_clipped_long_box_is_aligned_then_measured_across() {
    let (rig, s) = v8_recheck_rig().await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, "centring", None).await;
    *rig.sim.fill_angle.lock().unwrap() = Some((-89.0, 0.9));
    rig.sim.fill.store(true, Ordering::SeqCst);
    let a = wait_done(&rig.sup, id, 60.0, |a| {
        if a.phase.as_deref() == Some("transition") { rig.sim.fill.store(false, Ordering::SeqCst); }
    }).await;
    println!("end-clipped: {} {:?} {:?}, align {:?} turn {:?}, width_source {:?}", a.state, a.code, a.message, a.align, a.align_turn_rad, a.width_source);
    assert_eq!(a.border.as_deref(), Some("cut"), "{a:?}");
    assert!(a.align.as_deref().is_some_and(|x| x.ends_with(":angle")), "{a:?}");
    assert_eq!(a.width_source.as_deref(), Some("cross_section"), "{a:?}");
    let o = Outcome { status: a, centred_err_m: f64::NAN, final_pose: start_pose(&rig).await, turned: rig.sim.turned.load(Ordering::SeqCst), oriented: true };
    assert_holding_done(&o, &s, &rig.object, 0.004);
}
