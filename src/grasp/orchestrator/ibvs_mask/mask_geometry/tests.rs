use super::{select, Ambiguous, Selector};
use crate::grasp::{parse_detections, Detection, MAX_CONTOUR_VERTICES};
use crate::model::HolderLabel;
use serde_json::json;

const SIZE: [f64; 2] = [100.0; 2];
const CLICK: Selector<'static> = Selector::Click {
    point: [0.5; 2],
    label: None,
};
const BOX: Selector<'static> = Selector::Box {
    bounds: [0.3, 0.3, 0.7, 0.7],
    label: "cup",
};

fn diamond() -> Detection {
    parse_detections(
        &json!([{"label":"cup","score":0.8,"box_norm":[0.3,0.3,0.7,0.7],
        "contour":[[0.5,0.3],[0.7,0.5],[0.5,0.7],[0.3,0.5]]}]),
        SIZE,
    )
    .remove(0)
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
}

#[test]
fn diamond_is_invariant_to_vertex_order_and_accepts_its_boundary() {
    let mut d = diamond();
    let mut angles = Vec::new();
    for i in 0..8 {
        let p = d.contour_norm.as_mut().unwrap().as_mut().unwrap();
        if i == 4 {
            p.reverse();
        }
        p.rotate_left(1);
        let f = select(std::slice::from_ref(&d), SIZE, BOX)
            .unwrap()
            .unwrap();
        near(f.center[0], 0.5);
        near(f.center[1], 0.5);
        near(f.area, 0.08);
        near(f.major_px, 20.0 * 2f64.sqrt());
        near(f.minor_px, f.major_px);
        near(f.jaw_angle.abs(), std::f64::consts::FRAC_PI_4);
        angles.push(f.jaw_angle);
    }
    assert!(angles.iter().all(|&a| a == angles[0]));
    for (point, expected) in [
        ([0.4, 0.4], true),
        ([0.35, 0.35], false),
        ([f64::NAN, 0.5], false),
    ] {
        let sel = Selector::Click {
            point,
            label: Some("cup"),
        };
        assert_eq!(
            select(std::slice::from_ref(&d), SIZE, sel)
                .unwrap()
                .is_some(),
            expected
        );
    }
}

#[test]
fn pixel_axes_use_both_image_dimensions() {
    let mut d = diamond();
    d.contour_norm = Some(Ok(vec![[0.3, 0.3], [0.7, 0.3], [0.7, 0.7], [0.3, 0.7]]));
    let frame = [d];
    let f = select(&frame, [200.0, 100.0], CLICK).unwrap().unwrap();
    near(f.major_px, 80.0);
    near(f.minor_px, 40.0);
    near(f.jaw_angle, -std::f64::consts::FRAC_PI_2);
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::MAX] {
        assert_eq!(select(&frame, [bad, 100.0], CLICK), Ok(None));
    }
}

#[test]
fn anonymous_click_binds_label_and_preserves_each_frame_index() {
    let mut invalid = diamond();
    invalid.raw_score_valid = false;
    let frame = [invalid, diamond()];
    let picked = select(&frame, SIZE, CLICK).unwrap().unwrap();
    assert_eq!((picked.source_index, picked.label), (1, "cup"));
    let track = Selector::Track {
        limits: (0.18, 0.35, 2.8),
        label: picked.label,
        predicted: picked.center,
        area: picked.area,
    };
    let mut other = diamond();
    other.label = "object".into();
    assert_eq!(select(std::slice::from_ref(&other), SIZE, track), Ok(None));
    let next = [other, diamond()];
    assert_eq!(select(&next, SIZE, track).unwrap().unwrap().source_index, 1);
    assert_eq!(select(&next, SIZE, CLICK), Err(Ambiguous));
    let explicit = Selector::Click {
        point: [0.5; 2],
        label: Some("object"),
    };
    assert_eq!(
        select(&next, SIZE, explicit).unwrap().unwrap().source_index,
        0
    );
    for selector in [CLICK, BOX, track] {
        assert_eq!(
            select(&[diamond(), diamond()], SIZE, selector),
            Err(Ambiguous)
        );
    }
    for (predicted, area) in [
        ([0.7, 0.5], 0.08),
        ([0.5; 2], 0.01),
        ([0.5; 2], 0.4),
        ([0.5; 2], f64::NAN),
    ] {
        assert_eq!(
            select(
                &next,
                SIZE,
                Selector::Track {
                    limits: (0.18, 0.35, 2.8),
                    label: picked.label,
                    predicted,
                    area
                }
            ),
            Ok(None)
        );
    }
}

fn rejected(d: Detection) {
    let frame = [d];
    for selector in [
        CLICK,
        BOX,
        Selector::Track {
            limits: (0.18, 0.35, 2.8),
            label: "cup",
            predicted: [0.5; 2],
            area: 0.08,
        },
    ] {
        assert_eq!(select(&frame, SIZE, selector), Ok(None), "{frame:?}");
    }
}

#[test]
fn rejects_invalid_identity_and_untrusted_scores() {
    for label in [
        "".into(),
        " ".into(),
        "obj".into(),
        "cup\0".into(),
        "a".repeat(HolderLabel::CAPACITY + 1),
    ] {
        rejected(Detection { label, ..diamond() });
    }
    for score in [f64::NAN, -0.1, 1.1, f64::INFINITY] {
        rejected(Detection { score, ..diamond() });
    }
    rejected(Detection {
        raw_score_valid: false,
        ..diamond()
    });
}

#[test]
fn malformed_inconsistent_or_self_crossing_masks_cannot_match() {
    for b in [
        [0.45, 0.45, 0.55, 0.55],
        [0.6, 0.3, 0.4, 0.7],
        [f64::NAN, 0.3, 0.7, 0.7],
        [0.3, 0.3, 1.1, 0.7],
    ] {
        rejected(Detection {
            box_norm: b,
            ..diamond()
        });
    }
    for contour_norm in [
        None,
        Some(Err("bad".into())),
        Some(Ok(vec![[0.5; 2]; MAX_CONTOUR_VERTICES + 1])),
        Some(Ok(vec![[0.3, 0.3], [0.5, 0.5], [0.7, 0.7]])),
        Some(Ok(vec![[0.3, 0.3], [0.7, 0.7], [0.3, 0.7], [0.6, 0.3]])),
        Some(Ok(vec![[0.3, 0.3], [0.7, 0.3], [0.7, 0.3], [0.5, 0.7]])),
        Some(Ok(vec![[0.3, 0.3], [0.7, 0.3], [f64::NAN, 0.7]])),
        Some(Ok(vec![[0.3, 0.3], [0.7, 0.3], [0.5, 1.1]])),
    ] {
        rejected(Detection {
            contour_norm,
            ..diamond()
        });
    }
    // Contour bounds overlap by 50%, but the triangle's centroid lies outside the reported box.
    rejected(Detection {
        box_norm: [0.5, 0.3, 0.7, 0.7],
        contour_norm: Some(Ok(vec![[0.3, 0.3], [0.7, 0.5], [0.3, 0.7]])),
        ..diamond()
    });
}

#[test]
fn vertex_limit_and_polygon_simplicity_are_independent_of_area() {
    let ring = |n: usize, step: usize| {
        let vertices = (0..n)
            .map(|i| {
                let angle = std::f64::consts::TAU * (i * step % n) as f64 / n as f64;
                [0.5 + 0.2 * angle.cos(), 0.5 + 0.2 * angle.sin()]
            })
            .collect();
        Detection {
            contour_norm: Some(Ok(vertices)),
            ..diamond()
        }
    };
    let frame = [ring(MAX_CONTOUR_VERTICES, 1)];
    let picked = select(&frame, SIZE, BOX).unwrap().unwrap();
    near(picked.center[0], 0.5);
    near(picked.center[1], 0.5);
    rejected(ring(MAX_CONTOUR_VERTICES + 1, 1));
    // The five-point star has nonzero signed area and the correct centroid and bounds.
    rejected(ring(5, 2));
}

#[test]
fn equal_area_triangles_choose_the_smallest_absolute_jaw_angle() {
    let bounds = [0.0, 0.0, 0.8, 0.6];
    let mut vertices = vec![[0.0, 0.0], [0.8, 0.0], [0.0, 0.6]];
    for i in 0..6 {
        if i == 3 {
            vertices.reverse();
        }
        vertices.rotate_left(1);
        let frame = [Detection {
            box_norm: bounds,
            contour_norm: Some(Ok(vertices.clone())),
            ..diamond()
        }];
        let feature = select(
            &frame,
            SIZE,
            Selector::Box {
                label: "cup",
                bounds,
            },
        )
        .unwrap()
        .unwrap();
        near(feature.major_px, 100.0);
        near(feature.minor_px, 48.0);
        near(feature.jaw_angle.to_degrees(), 53.13010235415598);
    }
}

#[test]
fn tracking_allows_an_offscreen_prediction_but_requires_a_visible_detection() {
    let frame = [Detection {
        box_norm: [0.0, 0.4, 0.1, 0.6],
        contour_norm: Some(Ok(vec![[0.0, 0.4], [0.1, 0.4], [0.1, 0.6], [0.0, 0.6]])),
        ..diamond()
    }];
    let track = |x| {
        select(
            &frame,
            SIZE,
            Selector::Track {
                limits: (0.18, 0.35, 2.8),
                label: "cup",
                predicted: [x, 0.5],
                area: 0.02,
            },
        )
    };
    let f = track(-0.01).unwrap().unwrap();
    near(f.center[0], 0.05);
    near(f.center[1], 0.5);
    for bad in [f64::NAN, f64::NEG_INFINITY, f64::INFINITY] {
        assert_eq!(track(bad), Ok(None));
    }
    let mut offscreen = frame[0].clone();
    offscreen.contour_norm.as_mut().unwrap().as_mut().unwrap()[0][0] = -0.01;
    assert_eq!(
        select(
            &[offscreen],
            SIZE,
            Selector::Track {
                limits: (0.18, 0.35, 2.8),
                label: "cup",
                predicted: [-0.01, 0.5],
                area: 0.02
            }
        ),
        Ok(None)
    );
}
