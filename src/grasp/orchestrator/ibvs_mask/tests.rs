use super::*;
use crate::grasp::{parse_detections, parse_grasp, BoxFuture, DetectionSource};
use crate::{ArmSupervisor, SupervisorInner};
use serde_json::{json, Value};
use std::sync::{Arc, Mutex};

fn mask(label: &str, u: f64, v: f64, width: f64, height: f64) -> Value {
    let (l, r) = (u - width / 2.0, u + width / 2.0);
    let (t, b) = (v - height / 2.0, v + height / 2.0);
    json!({"label":label,"score":1,"box_norm":[l,t,r,b],"contour":[[l,t],[r,t],[r,b],[l,b]]})
}

fn frame(items: Value) -> DetectionFrame {
    let now = Instant::now();
    DetectionFrame {
        frame_id: 1,
        captured_at: now,
        policy_captured_at: Some(now),
        image_size_px: [100.0; 2],
        detections: parse_detections(&items, [100.0; 2]),
        depth: None,
        model_generation: None,
        instance_id: None,
    }
}

fn cam() -> CamModel {
    CamModel {
        rec: k::rpy_to_r(PI, 0.0, 0.0),
        offset: [0.01, 0.0, 0.0],
        fx: 100.0,
        fy: 100.0,
        cx: 50.0,
        cy: 50.0,
        size: [100.0; 2],
        view: crate::camera_orientation::CamView::sensor(),
    }
}

fn feature() -> IbvsFeature {
    IbvsFeature {
        source_index: 0,
        center_u_norm: 0.5,
        center_v_norm: 0.49,
        area_norm: 0.01,
        major_len_px: 10.0,
        minor_len_px: 10.0,
        grasp_angle_rad: 0.0,
        image_w: 100.0,
        image_h: 100.0,
    }
}
fn near(x: f64, y: f64) {
    assert!((x - y).abs() < 1e-8, "{x} vs {y}");
}

struct MaskSequence {
    sup: Arc<ArmSupervisor>,
    frames: Vec<Value>,
    poses: Mutex<Vec<Pose>>,
    focus: Mutex<Vec<[f64; 4]>>,
}

impl DetectionSource for MaskSequence {
    fn mode_info(&self) -> BoxFuture<'_, Result<crate::grasp::ModeInfo, String>> {
        Box::pin(async { Ok(crate::grasp::ModeInfo::parse(Some(&json!({
            "mode":"yolo","enabled":true,"instance_id":"sim","models":{"generation":1}
        })))) })
    }
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn set_inference(&self, _: bool) -> BoxFuture<'_, Result<(), String>> {
        unreachable!("continuous provider already enabled")
    }
    fn set_mask_focus(
        &self,
        label: Option<String>,
        roi: [f64; 4],
        ttl: u64,
    ) -> BoxFuture<'_, Result<(), String>> {
        if self.poses.lock().unwrap().is_empty() {
            assert!(label.is_none(), "point-click selection is initially class agnostic");
        }
        if ttl > 0 {
            self.focus.lock().unwrap().push(roi);
        }
        Box::pin(async { Ok(()) })
    }
    fn next_frame(
        &self,
        after: Option<u64>,
        _: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            let mut inner = self.sup.inner().write().await;
            let pose = inner
                .config
                .arm_model
                .fk_f32(&inner.measured_positions)
                .unwrap();
            let mut poses = self.poses.lock().unwrap();
            let index = poses.len();
            poses.push(pose);
            let item = self.frames.get(index).cloned().unwrap_or_else(|| json!([]));
            let mut f = frame(item.get("untrusted").cloned().unwrap_or_else(|| item.clone()));
            if item.get("untrusted").is_some() {
                f.policy_captured_at = None;
            }
            if item.get("moving").is_some() {
                inner.measured_velocities[5] = 0.5;
            }
            f.frame_id = after.unwrap_or(0) + 1;
            f.instance_id = Some("sim".into());
            f.model_generation = Some(1);
            f.image_size_px = inner.config.grasp.as_ref().unwrap().image_size_px;
            Ok(Some(f))
        })
    }
}

#[cfg(test)]
async fn run_mask_sequence(
    frames: Vec<Value>,
    mut config: ArmConfig,
    q: &[f32],
) -> Arc<MaskSequence> {
    use crate::rt_core::requests::actions::ActionSnapshot;
    config.camera_mount.offset_m.get_or_insert([0.0; 3]);
    config.gripper_policy.as_mut().unwrap().jaw_opening = Some(crate::model::JawOpening {
        calibrated: true,
        ..crate::model::JawOpening::sim_default()
    });
    let setup = config.grasp.as_mut().unwrap();
    setup.cx_px = Some(320.0);
    setup.cy_px = Some(180.0);
    let rec = config.arm_model.r_end_cam(&config.camera_mount, setup.camera_tilt_deg);
    config.camera_mount.q_end_cam = Some(k::r_to_quat(&rec));
    let record = serde_json::from_value(json!({
        "camera_mount": config.camera_mount,
        "intrinsics": {"fx":setup.fx_px,"fy":setup.fy_px,"cx":320,"cy":180,"width":640,"height":360,
                       "k1":0,"k2":0,"k3":0,"p1":0,"p2":0}
    })).unwrap();
    let sup = Arc::new(ArmSupervisor::new(config));
    sup.set_follower("mock").await;
    let stamp = {
        let mut inner = sup.inner().write().await;
        inner.set_calibration(Some(record));
        inner.lease_enabled = false;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
        inner.commanded_positions = q.to_vec();
        inner.measured_positions = q.to_vec();
        inner.target_positions = q.to_vec();
        inner.current_admission_stamp()
    };
    let deadline = Instant::now() + Duration::from_secs(15);
    let snap = ActionSnapshot::capture(&sup, stamp, deadline)
        .await
        .unwrap();
    let pending = crate::grasp::prepare_from_snapshot(
        &snap,
        &json!({
            "strategy":"ibvs","point_norm":[0.5,0.5]
        }),
        stamp.estop_epoch,
    )
    .unwrap();
    let planned = crate::grasp::plan(pending).unwrap();
    let id = {
        let mut inner = sup.inner().write().await;
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::begin_macro(admitted, "grasp", &planned.input, None).unwrap()
    };
    let source = Arc::new(MaskSequence {
        sup: sup.clone(),
        frames,
        poses: Mutex::default(),
        focus: Mutex::default(),
    });
    let ticker = async {
        let mut interval = tokio::time::interval(Duration::from_millis(1));
        loop {
            interval.tick().await;
            sup.inner().write().await.tick(0.02);
        }
    };
    tokio::select! {
        () = crate::grasp::run(sup.clone(), source.clone(), id, planned, stamp, deadline) => {}
        () = ticker => unreachable!(),
    }
    source
}

#[tokio::test]
async fn execution_keeps_travel_opening_and_stops_at_configured_lost_frames() {
    let q = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -3.0];
    let mut config = ArmConfig::rebot_dm();
    config.grasp.as_mut().unwrap().lost_frames = 2;
    let source = run_mask_sequence(vec![], config, &q).await;
    let inner = source.sup.inner().read().await;
    let action = inner.last_action.as_ref().unwrap();
    assert_eq!(
        action.code.as_deref(),
        Some("TARGET_LOST"),
        "{:?}",
        action.message
    );
    assert_eq!(source.poses.lock().unwrap().len(), 2);
    assert_eq!(inner.commanded_positions, q);
}

#[tokio::test]
async fn motion_during_first_exposure_refuses_before_any_target_or_hold() {
    let q = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -3.0];
    let frames = vec![json!({"moving":true})];
    let source = run_mask_sequence(frames, ArmConfig::rebot_dm(), &q).await;
    let inner = source.sup.inner().read().await;
    let action = inner.last_action.as_ref().unwrap();
    assert_eq!((action.state.as_str(), action.code.as_deref()), ("failed", Some("NO_WIDTH_EVIDENCE")));
    assert_eq!(source.poses.lock().unwrap().len(), 1);
    assert_eq!(inner.commanded_positions, q);
    assert!(inner.held.is_none());
}

#[tokio::test]
async fn missing_capture_time_cannot_start_tracking() {
    let q = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -3.0];
    let frames = vec![json!({"untrusted":[mask("object", 0.5, 0.49, 0.06, 0.06)]})];
    let source = run_mask_sequence(frames, ArmConfig::rebot_dm(), &q).await;
    let inner = source.sup.inner().read().await;
    assert_eq!(inner.last_action.as_ref().unwrap().code.as_deref(), Some("TARGET_LOST"));
    assert_eq!(source.poses.lock().unwrap().len(), 6);
    assert_eq!(inner.commanded_positions, q);
}

#[tokio::test]
async fn execution_backtracks_to_the_tracked_pose_and_reacquires_the_mask() {
    let mut frames = vec![json!([mask("object", 0.5, 0.49, 0.06, 0.06)])];
    frames.resize(8, json!([]));
    // Reacquired at P0, but still needs a horizontal correction.
    frames.push(json!([mask("object", 0.57, 0.49, 0.06, 0.06)]));
    let mut config = ArmConfig::rebot_dm();
    config.camera_mount.tilt_deg = -38.0;
    let setup = config.grasp.as_mut().unwrap();
    setup.lost_frames = 14;
    setup.lost_timeout_s = 5.0;
    setup.max_step_m = 0.05;
    let capture = Pose::new(
        ibvs_grasp_rotation(0.0, 46f64.to_radians(), 0.0),
        [0.30, 0.0, 0.17],
    );
    let seed = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
    let (lo, hi) = motion::ik_search_bounds(&config.limits, 6).unwrap();
    let sol = config
        .arm_model
        .solve_dls(&capture, &seed, &lo, &hi, k::PAR.w);
    assert!(sol.ok);
    let mut q = sol.q.map(|v| v as f32).to_vec();
    q.push(-3.0);
    let source = run_mask_sequence(frames, config, &q).await;
    let inner = source.sup.inner().read().await;
    let action = inner.last_action.as_ref().unwrap();
    assert_eq!(
        action.code.as_deref(),
        Some("TARGET_LOST"),
        "{:?}",
        action.message
    );
    let poses = source.poses.lock().unwrap();
    assert_eq!(poses.len(), 23);
    let (p0, p1) = (&poses[0], &poses[1]);
    assert!(k::angle_between(&p0.r, &p1.r) > 0.02);
    // Seven misses at P1, then the mask reappears at P0 and centring resumes.
    assert!(poses[1..8].iter().all(|pose| pose == p1));
    assert!(poses_within(&poses[8], p0, 0.002, 1f64.to_radians()));
    let corrected = &poses[9];
    assert!(p1.p[2] < p0.p[2] - 0.005);
    assert!((corrected.p[2] - p0.p[2]).abs() < 0.002);
    assert!(!poses_within(corrected, p0, 0.002, 1f64.to_radians()));
    assert!(poses[9..16].iter().all(|pose| pose == corrected));
    // A second loss consumes the re-acquired pose, then exhausts history at P0.
    assert!(poses[16..]
        .iter()
        .all(|pose| poses_within(pose, p0, 0.002, 1f64.to_radians())));
    assert_eq!(inner.commanded_positions[6], q[6]);
    let focus = source.focus.lock().unwrap();
    assert!(focus[3][2] - focus[3][0] < 0.24);
    for roi in &focus[4..8] {
        near(roi[2] - roi[0], 0.24);
        near(roi[3] - roi[1], 0.24);
    }
    for (actual, expected) in focus[8].into_iter().zip(focus_box(0.5, 0.49, 0.12, 0.12)) { near(actual, expected); }
}

fn centering_fixture(x: f64, z: f64) -> (PlanInput, GraspSetup, Vec<Vec3>, Pose) {
    let config = ArmConfig::rebot_dm();
    let setup = GraspSetup {
        camera_tilt_deg: -38.0,
        max_iterations: 22,
        max_step_m: 0.045,
        ..Default::default()
    };
    let mut input = PlanInput {
        arm: config.arm_model,
        cam: config.camera_mount,
        limits: config.limits,
        q0: [0.0, -1.167, -1.565, 1.435, 0.0, 0.0],
        j7: 0.0,
        ws: config.workspace,
        tcp_offset: config.tcp_offset,
        goal_frame: GoalFrame::EndLink,
        epoch: 0,
        workspace_revision: 0,
        speed_cap: None,
        power: None,
        static_restricted: false,
    };
    let envelope = crate::grasp::envelope(input.ws.as_ref(), &input.cam, &cam().rec);
    let capture = Pose::new(
        ibvs_grasp_rotation(0.0, 52f64.to_radians(), 0.0),
        [x, 0.0, z],
    );
    input.q0 =
        solve_ik_multiseed(&input, &capture, &input.q0, 0.0).expect("reachable capture pose");
    let pose = input.arm.fk(&input.q0);
    (input, setup, envelope, pose)
}

#[test]
fn distant_centering_recovers_horizontal_reach_by_lowering() {
    // At this height the jaw starts less than 1 mm inside the DM's reach sphere.
    let (input, setup, envelope, pose) = centering_fixture(0.514, 0.30);
    let cam = CamModel::resolved(&input.arm, &setup, &input.cam, &crate::camera_orientation::CamView::sensor());
    let target = CenteringTarget::new(&setup);
    let progress = CenteringProgress::default();
    let feat = IbvsFeature {
        center_v_norm: 0.10,
        ..feature()
    };
    let floor = floor_z(&setup, &pose.r, &envelope);
    let CenteringStep::Move(next) =
        ibvs_centering_step(&pose, &feat, &cam, floor, target, progress).unwrap()
    else {
        panic!("expected an outward correction")
    };
    assert!(next.p[0] > pose.p[0] + 0.005);
    near(next.p[2], pose.p[2] - 0.030);

    // Without lowering, even the smallest outward correction exceeds spherical reach.
    let mut level = next;
    level.p[2] = pose.p[2];
    for goal in centering_candidates(&pose, level, progress.effective_close_height(floor))
        .into_iter()
        .take(9)
    {
        assert!(solve_ik_multiseed(&input, &goal, &input.q0, 0.0).is_none());
    }
    let NextMotion::Center(dest) =
        select_motion(&input, pose, feat, &cam, &setup, &envelope, progress).unwrap()
    else {
        panic!("expected a lower centering step")
    };
    assert!(dest.p[2] < pose.p[2]);
    assert!(checked_leg(
        &input,
        dest,
        0.0,
        &setup,
        &envelope,
        setup.approach_speed_mps
    )
    .is_some());
}

#[test]
fn centred_pose_has_a_connected_descent_on_the_six_joint_profile() {
    let (input, setup, envelope, pose) = centering_fixture(0.30, 0.135);
    let progress = CenteringProgress {
        iter: 18,
        ..Default::default()
    };
    let selected =
        select_motion(&input, pose, feature(), &cam(), &setup, &envelope, progress).unwrap();
    let NextMotion::Descend { pivot, bottom } = selected else {
        panic!("expected a descent")
    };
    near(pivot.p[0], bottom.p[0]);
    near(pivot.p[1], bottom.p[1]);
    assert!(bottom.p[2] < pivot.p[2]);
    assert!(table_violation(&pose, &pivot, &envelope, setup.table_z_m).is_none());
    assert!(table_violation(&pivot, &bottom, &envelope, setup.table_z_m).is_none());
}

#[test]
fn blocked_centering_cannot_select_descent_off_center_or_from_height() {
    for (z, error_v) in [(0.126, 0.10), (0.135, 0.10), (0.22, 0.05)] {
        let (mut input, setup, envelope, pose) = centering_fixture(0.30, z);
        // Positive image V moves the jaw toward -Y. Put the workspace wall
        // at its outermost corner so even the smallest correction is blocked.
        let ws = input.ws.as_mut().unwrap();
        let edge = ws
            .check_points_end_m
            .iter()
            .map(|p| pose.transform_point(&p.map(f64::from))[1])
            .fold(pose.p[1], f64::min);
        ws.box_min_m[1] = edge as f32;
        let feat = IbvsFeature {
            center_v_norm: 0.49 + error_v,
            ..feature()
        };
        let progress = CenteringProgress {
            iter: 18,
            ..Default::default()
        };
        assert!(
            matches!(
                plan_descent(&input, pose, feat, &setup, &envelope),
                Ok(NextMotion::Descend { .. })
            ),
            "descent must be reachable at z={z}"
        );
        let floor = floor_z(&setup, &pose.r, &envelope);
        let close = progress.effective_close_height(floor);
        let selected = select_motion(&input, pose, feat, &cam(), &setup, &envelope, progress);
        if pose.p[2] > close + 0.005 {
            let Ok(NextMotion::Center(lower)) = selected else {
                panic!("expected recovery in place at z={z}, ev={error_v}")
            };
            near(lower.p[0], pose.p[0]);
            near(lower.p[1], pose.p[1]);
            near(lower.p[2], (pose.p[2] - 0.035).max(close));
        } else {
            assert!(matches!(selected, Err(Stop::Fail(code, _)) if code == "CENTRING_FAILED"));
        }

        // Make room for a quarter step only. It can center at the current height.
        let target = CenteringTarget::new(&setup);
        let CenteringStep::Move(next) =
            ibvs_centering_step(&pose, &feat, &cam(), floor, target, progress).unwrap()
        else {
            panic!("expected a centering correction")
        };
        input.ws.as_mut().unwrap().box_min_m[1] =
            (edge + 0.35 * (next.p[1] - pose.p[1])) as f32;
        let Ok(NextMotion::Center(small)) =
            select_motion(&input, pose, feat, &cam(), &setup, &envelope, progress)
        else {
            panic!("smaller centering step should fit")
        };
        near(small.p[2], pose.p[2]);
        near(small.p[1] - pose.p[1], 0.25 * (next.p[1] - pose.p[1]));
    }
}

#[test]
fn diamond_has_diagonal_jaw_angle_and_polygon_area() {
    let mut f = frame(json!([{"label":"object","score":0.9,"box_norm":[0.3,0.3,0.7,0.7],
        "contour":[[0.5,0.3],[0.7,0.5],[0.5,0.7],[0.3,0.5]]}]));
    let sel = Selector::Click { point: [0.5;2], label: None };
    let (_, geom) = select_mask(&f, sel).unwrap().unwrap();
    near(geom.center_u_norm, 0.5);
    near(geom.center_v_norm, 0.5);
    near(geom.area_norm, 0.08);
    near(geom.major_len_px, 20.0 * 2.0f64.sqrt());
    near(geom.major_len_px, geom.minor_len_px);
    near(ibvs_jaw_roll(geom.grasp_angle_rad).abs(), PI / 4.0);
    f.detections[0].contour_norm = Some(Err("malformed".into()));
    f.detections[0].angle_deg = Some(30.0);
    f.detections[0].grasp_width_px = Some(12.0);
    assert!(select_mask(&f, sel).unwrap().is_none());
    f.detections[0].contour_norm = None;
    assert!(select_mask(&f, sel).unwrap().is_none());
}

#[test]
fn predict_motion_then_gate_and_score_candidates() {
    let cam = cam();
    let prev = IbvsFeature {
        center_v_norm: 0.5,
        ..feature()
    };
    let a = Pose::new(k::IDENTITY, [0.0, 0.0, 0.20]);
    let b = Pose::new(k::IDENTITY, [0.025, 0.0, 0.10]);
    let (u, v, area) = predict_ibvs_feature(&a, &b, &prev, &cam, 0.0);
    near(u, 0.25);
    near(v, 0.5);
    near(area, 0.025);
    let mut f = frame(json!([
        mask("object", 0.5, 0.5, 0.16, 0.16),
        mask("object", 0.25, 0.5, 0.08, 0.08),
        mask("cup", 0.25, 0.5, 0.16, 0.16)
    ]));
    assert!(track_ibvs_detection(u, v, area, "banana", &f).unwrap().is_none());
    assert!(track_ibvs_detection(u, v, area, "cup", &f).unwrap().is_some());
    f.detections.extend(
        frame(json!([
            mask("banana", 0.26, 0.5, 0.16, 0.16),
            mask("banana", 0.25, 0.5, 0.32, 0.08)
        ]))
        .detections,
    );
    assert!(matches!(track_ibvs_detection(u, v, area, "banana", &f),
        Err(Stop::Fail(code, _)) if code == "TARGET_AMBIGUOUS"));
    let behind = Pose::new(k::rpy_to_r(PI, 0.0, 0.0), a.p);
    assert_eq!(
        predict_ibvs_feature(&behind, &b, &prev, &cam, 0.0),
        (0.5, 0.5, 0.01)
    );
}

#[test]
fn click_acquisition_uses_mask_containment_before_size_tracking() {
    let req = parse_grasp(&json!({"strategy":"ibvs_mask","point_norm":[0.32,0.32]}), &GraspSetup::default()).unwrap();
    let mut book = mask("book", 0.5, 0.5, 0.4, 0.4);
    book["contour"] = json!([[0.5,0.3],[0.7,0.5],[0.5,0.7],[0.3,0.5]]);
    let mut cup = mask("cup", 0.3, 0.3, 0.6, 0.6);
    let f = frame(json!([book, cup]));
    let (label, feature) = acquire(&req, &f).unwrap().unwrap();
    assert_eq!((label, feature.source_index), ("cup", 1));
    near(feature.area_norm, 0.36);
    cup.as_object_mut().unwrap().remove("score");
    let unscored = frame(json!([book, cup]));
    assert!(!unscored.detections[1].raw_score_valid);
    assert!(acquire(&req, &unscored).unwrap().is_none());
}

#[test]
fn acquisition_refuses_unmatched_mask_and_unusable_contour() {
    let setup = GraspSetup::default();
    let masks = frame(json!([
        {"label":"cup","box_norm":[0.58,0.49,0.60,0.51]},
        {"label":"bowl","box_norm":[0.51,0.49,0.53,0.51]},
        {"label":"cup","score":0.9,"box_norm":[0.49,0.45,0.59,0.55],
         "contour":[[0.54,0.45],[0.59,0.50],[0.54,0.55],[0.49,0.50]]}
    ]));
    // Inside the diamond's bounding box, just outside its lower-left edge.
    let click = parse_grasp(&json!({"label":"cup","strategy":"ibvs_mask","point_norm":[0.50,0.53]}), &setup).unwrap();
    assert!(acquire(&click, &masks).unwrap().is_none());

    // A nearby object without overlap is not the selected box.
    let roi = parse_grasp(
        &json!({"label":"cup","box_norm":[0.46,0.48,0.48,0.52]}),
        &setup,
    )
    .unwrap();
    assert!(acquire(&roi, &masks).unwrap().is_none());
    let missing = frame(json!([
        {"label":"cup","box_norm":[0.45,0.48,0.52,0.56]},
        {"label":"cup","box_norm":[0.45,0.48,0.52,0.56],"contour":[[0,0]]},
        mask("object", 0.5, 0.53, 0.10, 0.10)
    ]));
    assert!(acquire(&click, &missing).unwrap().is_none());
    assert!(acquire(&roi, &missing).unwrap().is_none());
    assert!(track_ibvs_detection(0.5, 0.53, 0.01, "cup", &missing).unwrap().is_none());
    let far = parse_grasp(&json!({"label":"cup","strategy":"ibvs_mask","point_norm":[0.43,0.50]}), &setup).unwrap();
    assert!(acquire(&far, &masks).unwrap().is_none());
    assert!(acquire(&click, &frame(json!([]))).unwrap().is_none());
}

#[test]
fn relaxed_tracking_accepts_larger_displacement_and_area_changes() {
    // Isolate displacement, a smaller mask, and a larger mask.
    for (u, width) in [(0.75, 0.10), (0.5, 0.05), (0.5, 0.20)] {
        let f = frame(json!([mask("cup", u, 0.5, width, width)]));
        let track = |dist, min, max| {
            track_ibvs_detection_with_limits(0.5, 0.5, 0.01, "cup", &f, dist, min, max)
        };
        assert!(track(0.18, 0.35, 2.8).unwrap().is_none());
        near(track(0.30, 0.20, 4.5).unwrap().unwrap().center_u_norm, u);
    }
}

#[test]
fn arm_completion_requires_explicit_settlement() {
    let mut done = SubDone {
        settled: Some(true),
        holding: None,
        gripper_gap_rad: None,
        at: Instant::now(),
    };
    assert_eq!(require_settled("centring", done).unwrap(), done);
    for settled in [None, Some(false)] {
        done.settled = settled;
        assert!(matches!(
            require_settled("align", done),
            Err(Stop::Fail(code, message)) if code == "NOT_SETTLED" && message.contains("align")
        ));
    }
}

#[test]
fn forward_offset_follows_calibrated_dimensions() {
    near(ibvs_forward_offset_with_base(0.005, 0.0, 0.0), 0.005);
    let yaw = 37f64.to_radians();
    near(ibvs_forward_offset_with_base(0.005, yaw, 0.0), 0.005 + 0.032 * yaw.sin());
    near(
        ibvs_forward_offset_with_base(0.005, yaw, FRAC_PI_2),
        ibvs_forward_offset_with_base(0.005, yaw, 0.0) - 0.009,
    );
    near(ibvs_forward_offset_with_base(0.005, -FRAC_PI_2, 0.0), 0.037);
}

#[test]
fn descent_offsets_follow_arm_heading_and_roll_direction() {
    let mut setup = GraspSetup {
        ibvs_forward_offset_m: -0.040,
        ibvs_lateral_offset_m: 0.012,
        ibvs_roll_offset_m: -0.020,
        ..Default::default()
    };
    let yaw = FRAC_PI_2; // forward +Y, left -X
    let diagonal = 45f64.to_radians();
    let pitch = 0.75_f64.asin(); // projected tool +Y normalises to (-0.8, ±0.6)
    let forward = -0.040 + 0.032 - 0.009 * diagonal.sin();
    let mag = -0.020 * diagonal.sin();
    for (mode, ccw, cw) in [
        ("off", [0.0, 0.0], [0.0, 0.0]),
        ("ccw_inner", [-0.8, -0.6], [0.0, 0.0]),
        ("cw_inner", [0.0, 0.0], [0.8, -0.6]),
        ("both_inner", [-0.8, -0.6], [0.8, -0.6]),
        ("ccw_left", [-1.0, 0.0], [0.0, 0.0]),
        ("ccw_right", [1.0, 0.0], [0.0, 0.0]),
    ] {
        setup.ibvs_roll_offset_dir = mode.into();
        for (roll, dir) in [(-diagonal, ccw), (diagonal, cw)] {
            let rot = ibvs_grasp_rotation(yaw, pitch, roll);
            for scale in [0.0, 0.5, 1.0] {
                let [x, y] = ibvs_descent_offset_xy(&rot, yaw, roll, scale, &setup);
                near(x, scale * (-0.012 + mag * dir[0]));
                near(y, scale * (forward + mag * dir[1]));
            }
        }
    }
    // A vertical tool +Y has no horizontal jaw direction. Keep both base offsets.
    setup.ibvs_roll_offset_dir = "ccw_inner".into();
    let rot = ibvs_grasp_rotation(0.0, 0.0, -FRAC_PI_2);
    let [x, y] = ibvs_descent_offset_xy(&rot, 0.0, -FRAC_PI_2, 1.0, &setup);
    near(x, -0.049);
    near(y, 0.012);
    near(ibvs_forward_offset_with_base(-0.05, 0.0, FRAC_PI_2), -0.05);
    near(ibvs_forward_offset_with_base(0.05, FRAC_PI_2, 0.0), 0.06);
}

#[test]
fn descent_ladder_preserves_pitch_roll_scale_and_margin_priority() {
    let roll = 0.6;
    let candidates = ibvs_descent_candidates(52f64.to_radians(), roll);
    let mut expected = Vec::new();
    for margin in [0.015, 0.0] {
        for pitch in [90.0f64, 85.0, 75.0, 65.0] {
            for roll in [roll, roll - PI] {
                expected.push((pitch, roll, 1.0, margin));
            }
        }
    }
    for pitch in [90.0, 85.0, 75.0, 65.0] {
        for roll in [roll * 0.5, 0.0] {
            expected.push((pitch, roll, 1.0, 0.0));
        }
    }
    for pitch in [55.0, 52.0] {
        for roll in [roll, 0.0] {
            for scale in [1.0, 0.5, 0.0] {
                expected.push((pitch, roll, scale, 0.0));
            }
        }
    }
    assert_eq!(candidates.len(), expected.len());
    for (c, (p, r, s, m)) in candidates.iter().zip(expected) {
        near(c.pitch, p.to_radians());
        near(c.roll, r);
        near(c.offset_scale, s);
        near(c.joint_margin, m);
    }
    let zero = ibvs_descent_candidates(52f64.to_radians(), 0.0);
    assert_eq!(zero.len(), 22);
    near(zero[1].roll, -PI);
}

#[test]
fn descent_log_reports_selected_bottom_and_signed_envelope_offset() {
    let setup = GraspSetup {
        table_z_m: -0.012,
        grasp_height_m: 0.025,
        ..Default::default()
    };
    let rot = ibvs_grasp_rotation(0.8, 60f64.to_radians(), -30f64.to_radians());
    let envelope = [[0.0, 0.04, 0.0]];
    // The planner selected the 1 mm IK fallback above the nominal floor.
    let bottom = Pose::new(rot, [0.30, 0.0, floor_z(&setup, &rot, &envelope) + 0.001]);
    let start = Pose::new(rot, [0.30, 0.0, 0.145]);
    let target = CenteringTarget::new(&setup);
    let feat = IbvsFeature {
        center_u_norm: target.reference[0] - 0.03,
        center_v_norm: target.reference[1] + 0.04,
        ..feature()
    };
    let progress = CenteringProgress {
        iter: 19,
        min_centering_z: Some(0.132),
        ..Default::default()
    };
    let log = tempfile::NamedTempFile::new().unwrap();
    let subscriber = tracing_subscriber::fmt()
        .without_time()
        .with_ansi(false)
        .with_writer(Mutex::new(log.reopen().unwrap()))
        .finish();
    tracing::subscriber::with_default(subscriber, || {
        log_descent(17, &setup, &envelope, &bottom, &start, &feat, progress)
    });
    let output = std::fs::read_to_string(log.path()).unwrap();
    assert_eq!(output.lines().count(), 1);
    assert!(output.contains("INFO") && output.contains("IBVS descent selected"));
    let fields: std::collections::HashMap<_, _> = output
        .split_whitespace()
        .filter_map(|field| field.split_once('='))
        .collect();
    assert_eq!(fields["grasp_id"], "17");
    assert_eq!(fields["iter"], "19");
    for (field, expected) in [
        ("eu", -0.03),
        ("ev", 0.04),
        ("err", 0.05),
        ("start_z_mm", 145.0),
        ("close_z_mm", 132.0),
        ("pitch_deg", 60.0),
        ("roll_deg", -30.0),
        ("table_z_mm", -12.0),
        ("grasp_h_mm", 25.0),
        ("lowest_mm", -10.0),
        ("bottom_z_mm", 24.0),
    ] {
        near(fields[field].parse().unwrap(), expected);
    }
}

#[test]
fn vertical_descent_has_no_gripper_corner_lift_at_any_roll() {
    let setup = GraspSetup::default();
    let corners: Vec<_> = crate::model::WorkspacePolicy::rebot_dm()
        .check_points_end_m
        .iter()
        .map(|p| p.map(f64::from))
        .collect();
    let nominal = setup.table_z_m + setup.grasp_height_m.max(TABLE_CLEARANCE_M);
    for degrees in -180..=180 {
        let roll = f64::from(degrees).to_radians();
        let vertical = ibvs_grasp_rotation(0.0, FRAC_PI_2, roll);
        near(floor_z(&setup, &vertical, &corners), nominal);
        let tilted = ibvs_grasp_rotation(0.0, 85f64.to_radians(), roll);
        assert!(floor_z(&setup, &tilted, &corners) > nominal);
    }
}

#[test]
fn centering_converges_bounds_steps_and_exhausts_budget() {
    let setup = GraspSetup {
        camera_tilt_deg: -38.0,
        max_iterations: 22,
        max_step_m: 0.045,
        ..Default::default()
    };
    let target = CenteringTarget::new(&setup);
    let f = feature();
    near(target.pitch.to_degrees(), 52.0);
    let p = Pose::new(
        ibvs_grasp_rotation(0.0, target.pitch, 0.0),
        [0.3, 0.0, 0.11],
    );
    let step = |p: &Pose, f: &IbvsFeature, iter| {
        ibvs_centering_step(
            p,
            f,
            &cam(),
            0.015,
            target,
            CenteringProgress {
                iter,
                ..Default::default()
            },
        )
    };
    assert!(matches!(step(&p, &f, 1), Ok(CenteringStep::Descend)));
    let high = Pose::new(p.r, [0.3, 0.0, 0.30]);
    let CenteringStep::Move(next) = step(&high, &f, 1).unwrap() else {
        panic!("expected descent toward close height")
    };
    near(high.p[2] - next.p[2], 0.035);
    assert!(matches!(step(&high, &f, 18), Ok(CenteringStep::Move(_))));
    // At iteration 18 all three relaxed tolerances must hold.
    for (z, err, pitch_err, descend, near_aligned) in [
        (0.134, 0.054, 7.9_f64, true, true),
        (0.144, 0.054, 7.9, false, true),
        (0.146, 0.054, 7.9, false, false),
        (0.134, 0.056, 7.9, false, false),
        (0.134, 0.054, 8.1, false, false),
    ] {
        let pose = Pose::new(
            ibvs_grasp_rotation(0.0, target.pitch - pitch_err.to_radians(), 0.0),
            [0.3, 0.0, z],
        );
        let feat = IbvsFeature {
            center_u_norm: f.center_u_norm + err,
            ..f
        };
        assert_eq!(
            matches!(step(&pose, &feat, 18).unwrap(), CenteringStep::Descend),
            descend
        );
        assert_eq!(target.near_aligned(&feat, &pose, 0.11), near_aligned);
    }
    let far = IbvsFeature {
        center_u_norm: 0.99,
        center_v_norm: 0.01,
        ..f
    };
    let skew = Pose::new(ibvs_grasp_rotation(-1.0, 0.0, 0.0), high.p);
    let CenteringStep::Move(next) = step(&skew, &far, 1).unwrap() else {
        panic!("expected correction")
    };
    let delta = k::sub(&next.p, &skew.p);
    assert!(delta[0].hypot(delta[1]) <= 0.04500001);
    near(delta[2], -0.030);
    let [_, pitch, yaw] = k::r_to_rpy(&next.r);
    near(pitch.to_degrees(), 12.0);
    near((yaw + 1.0).to_degrees(), 15.0);
    assert!(matches!(step(&skew,&far,22),Err(Stop::Fail(c,_)) if c == "CENTRING_FAILED"));
    let envelope = [[0.0; 3], [0.04, 0.0, 0.0]];
    near(
        floor_z(&setup, &p.r, &envelope),
        setup.table_z_m + setup.grasp_height_m + 0.04 * target.pitch.sin(),
    );
}

#[test]
fn backtracking_keeps_centering_above_the_lost_pose_until_live_alignment() {
    let target = CenteringTarget::new(&GraspSetup {
        camera_tilt_deg: -38.0,
        max_iterations: 22,
        max_step_m: 0.045,
        ..Default::default()
    });
    let p0 = Pose::new(
        ibvs_grasp_rotation(0.0, target.pitch - 7f64.to_radians(), 0.0),
        [0.30, 0.0, 0.145],
    );
    let step = |pose, u_error, progress| {
        let f = IbvsFeature {
            center_u_norm: 0.5 + u_error,
            ..feature()
        };
        ibvs_centering_step(pose, &f, &cam(), 0.015, target, progress).unwrap()
    };
    let mut progress = CenteringProgress::default();
    let CenteringStep::Move(p1) = step(&p0, 0.06, progress) else {
        panic!("expected step down")
    };
    near(p1.p[2], 0.110);
    progress.backtracked(p1.p[2], p0.p[2]);
    let CenteringStep::Move(damped) = step(&p0, 0.06, progress) else {
        panic!("expected recentering")
    };
    near(damped.p[2], p0.p[2]);
    for i in 0..2 {
        near(damped.p[i] - p0.p[i], (p1.p[i] - p0.p[i]) * 0.5);
    }
    near(
        k::r_to_rpy(&damped.r)[1],
        target.pitch - 3.5f64.to_radians(),
    );
    // Reacquiring within the relaxed tolerance also permits an immediate live descent.
    assert!(matches!(step(&p0, 0.044, progress), CenteringStep::Descend));

    progress.damped_after_backtrack = false;
    let CenteringStep::Move(next) = step(&damped, 0.06, progress) else {
        panic!("expected recentering")
    };
    near(next.p[2], p0.p[2]);
    assert!(matches!(
        step(&next, 0.039, progress),
        CenteringStep::Descend
    ));
}

#[test]
fn acquisition_binds_class_and_rejects_ambiguous_or_grazing_boxes() {
    let req = parse_grasp(&json!({"point_norm":[0.5,0.5],"strategy":"ibvs"}), &GraspSetup::default()).unwrap();
    let apple = mask("apple", 0.5, 0.5, 0.1, 0.1);
    let initial = frame(json!([apple]));
    let (label, _) = acquire(&req, &initial).unwrap().unwrap();
    assert_eq!(label, "apple");
    let other = frame(json!([mask("banana", 0.5, 0.5, 0.1, 0.1)]));
    assert!(track_ibvs_detection(0.5, 0.5, 0.01, label, &other).unwrap().is_none());
    assert!(track_ibvs_detection_with_limits(0.5, 0.5, 0.01, label, &other, 0.30, 0.20, 4.5).unwrap().is_none());
    let both = frame(json!([apple, mask("apple", 0.51, 0.5, 0.1, 0.1)]));
    assert!(matches!(acquire(&req, &both), Err(Stop::Fail(code,_)) if code == "TARGET_AMBIGUOUS"));
    let mut roi = req;
    roi.point_norm = None;
    roi.label = "apple".into();
    roi.anonymous_click = false;
    roi.box_norm = [0.54, 0.45, 0.64, 0.55];
    assert!(acquire(&roi, &initial).unwrap().is_none());
    roi.box_norm = [0.45, 0.45, 0.55, 0.55];
    assert!(acquire(&roi, &initial).unwrap().is_some());
    assert!(matches!(acquire(&roi, &both), Err(Stop::Fail(code,_)) if code == "TARGET_AMBIGUOUS"));
}

#[test]
fn centering_obeys_small_translation_and_iteration_budgets() {
    let (input, mut setup, envelope, pose) = centering_fixture(0.30, 0.20);
    setup.max_iterations = 1;
    setup.max_step_m = 0.003;
    let feat = IbvsFeature {center_u_norm: 0.90, ..feature()};
    let select = |iter| select_motion(&input, pose, feat, &cam(), &setup, &envelope,
        CenteringProgress { iter, ..Default::default() });
    let NextMotion::Center(dest) = select(0).unwrap() else { panic!("expected correction") };
    let moved = k::norm(&k::sub(&dest.p, &pose.p));
    assert!(moved > 0.0 && moved <= 0.003000001, "{moved}");
    assert!(matches!(select(1), Err(Stop::Fail(code,_)) if code == "CENTRING_FAILED"));
}

mod aperture_checks;

mod identity;
