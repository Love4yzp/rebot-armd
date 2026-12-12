use super::*;
use crate::model::HolderLabel;
use crate::rt_core::requests::actions::HeldUpdate;

#[test]
fn explicit_object_is_literal_for_both_selectors() {
    let cups = frame(json!([mask("cup", 0.5, 0.5, 0.1, 0.1)]));
    let objects = frame(json!([mask("object", 0.5, 0.5, 0.1, 0.1)]));
    for selector in [
        json!({"strategy":"ibvs","label":"object","point_norm":[0.5,0.5]}),
        json!({"strategy":"ibvs","label":"object","box_norm":[0.45,0.45,0.55,0.55]}),
    ] {
        let req = parse_grasp(&selector, &GraspSetup::default()).unwrap();
        assert!(!req.anonymous_click);
        assert!(acquire(&req, &cups).unwrap().is_none());
        assert_eq!(acquire(&req, &objects).unwrap().unwrap().0, "object");
    }
}

#[test]
fn anonymous_click_binds_one_class_for_tracking_and_held_update() {
    let req = parse_grasp(
        &json!({"strategy":"ibvs","point_norm":[0.5,0.5]}),
        &GraspSetup::default(),
    )
    .unwrap();
    assert!(req.anonymous_click);
    let f = frame(json!([
        mask("book", 0.1, 0.1, 0.1, 0.1),
        mask("cup", 0.5, 0.5, 0.1, 0.1)
    ]));
    let (label, first) = acquire(&req, &f).unwrap().unwrap();
    assert_eq!(first.source_index, 1);
    assert_eq!(label, "cup");
    let tracked = track_ibvs_detection(0.5, 0.5, first.area_norm, label, &f)
        .unwrap()
        .unwrap();
    assert_eq!(tracked.source_index, 1);
    let outcome = GraspOutcome::new((true, Some(0.125)), label, &req.setup);
    assert_eq!(outcome.gap, Some(0.125));
    assert_eq!(
        outcome.held,
        HeldUpdate::Set {
            label: HolderLabel::new("cup"),
            spill_safe: true,
        }
    );
    assert_eq!(
        GraspOutcome::new((false, None), label, &req.setup).held,
        HeldUpdate::Unchanged
    );

    let next = frame(json!([mask("book", 0.5, 0.5, 0.1, 0.1)]));
    assert!(
        track_ibvs_detection(0.5, 0.5, first.area_norm, label, &next)
            .unwrap()
            .is_none()
    );
    let (next_label, _) = acquire(&req, &next).unwrap().unwrap();
    assert_eq!(
        GraspOutcome::new((true, Some(0.2)), next_label, &req.setup).held,
        HeldUpdate::Set {
            label: HolderLabel::new("book"),
            spill_safe: false
        }
    );
}

#[test]
fn inconsistent_boxes_do_not_supply_features_to_either_path() {
    let req = parse_grasp(
        &json!({"strategy":"ibvs","label":"cup","box_norm":[0.45,0.45,0.55,0.55]}),
        &GraspSetup::default(),
    )
    .unwrap();
    let mut det = mask("cup", 0.8, 0.5, 0.1, 0.1);
    det["box_norm"] = json!(req.box_norm);
    let mut f = frame(json!([det]));
    assert!(matches!(f.detections[0].contour_norm, Some(Ok(_))));
    assert!(acquire(&req, &f).unwrap().is_none());
    assert!(track_ibvs_detection(0.8, 0.5, 0.01, "cup", &f)
        .unwrap()
        .is_none());
    for bad in [f64::NAN, f64::INFINITY, 0.95] {
        f.detections[0].box_norm[0] = bad;
        assert!(select_mask(
            &f,
            Selector::Click {
                point: [0.5; 2],
                label: None
            }
        )
        .unwrap()
        .is_none());
    }
}

#[tokio::test]
async fn mismatched_contour_ends_without_moving_or_holding() {
    let q = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -3.0];
    // This mask contains the selected pixel but places its centroid outside the reported box.
    let mut det = mask("cup", 0.65, 0.5, 0.35, 0.1);
    det["box_norm"] = json!([0.45, 0.45, 0.55, 0.55]);
    let mut config = ArmConfig::rebot_dm();
    config.grasp.as_mut().unwrap().lost_frames = 2;
    let source = run_mask_sequence(vec![json!([det]); 2], config, &q).await;
    let inner = source.sup.inner().read().await;
    assert_eq!(
        inner.last_action.as_ref().unwrap().code.as_deref(),
        Some("TARGET_LOST")
    );
    assert_eq!(inner.commanded_positions, q);
    assert_eq!(source.poses.lock().unwrap().len(), 2);
    assert!(inner.held.is_none());
}

#[test]
fn provider_labels_must_fit_without_truncation() {
    for label in ["".to_owned(), "a".repeat(HolderLabel::CAPACITY + 1)] {
        let f = frame(json!([mask(&label, 0.5, 0.5, 0.1, 0.1)]));
        assert_eq!(f.detections.len(), 1);
        assert!(select_mask(
            &f,
            Selector::Click {
                point: [0.5; 2],
                label: None
            }
        )
        .unwrap()
        .is_none());
    }
}

#[test]
fn named_target_cannot_publish_a_different_or_missing_label() {
    let req = parse_grasp(
        &json!({"strategy":"ibvs","label":"cup","box_norm":[0.45,0.45,0.55,0.55]}),
        &GraspSetup::default(),
    )
    .unwrap();
    let mut f = frame(json!([
        mask("book", 0.1, 0.1, 0.1, 0.1),
        mask("cup", 0.5, 0.5, 0.1, 0.1)
    ]));
    let (_, selected) = acquire(&req, &f).unwrap().unwrap();
    let mut focus = MaskFocus {
        label: Some("cup".into()),
        box_norm: req.box_norm,
        ttl_ms: 100,
    };
    assert_eq!(confirmed_label(&req, &focus, &f, selected).unwrap(), "cup");
    focus.label = None;
    assert!(confirmed_label(&req, &focus, &f, selected).is_err());
    focus.label = Some("book".into());
    f.detections[1].label = "book".into();
    assert!(confirmed_label(&req, &focus, &f, selected).is_err());
    f.detections.clear();
    assert!(confirmed_label(&req, &focus, &f, selected).is_err());
}
