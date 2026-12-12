//! Bind every physical projection to the calibrated camera and measured arm.
use super::*;
use crate::macro_action::SubDone;
use crate::rt_core::requests::actions::{ActionPrepEnv, ActionSnapshot};

pub(in crate::grasp) fn check_generation(
    body: &serde_json::Value,
    req: &GraspRequest,
) -> Result<(), ArmError> {
    // Frame ID counts detection results, frame_seq counts delivered camera frames.
    // A point is image-derived even without a box.
    if crate::camera_orientation::gate_active() {
        let generation = body.get("generation");
        crate::camera_orientation::bind_frame(&req.view, generation)?;
        if body["generation"]["frame_seq"].as_u64().is_none() || req.frame_id.is_none() {
            return Err(crate::camera_orientation::generation_required());
        }
    }
    Ok(())
}

pub(in crate::grasp) fn check_camera(
    env: &ActionPrepEnv,
    request: &GraspRequest,
) -> Result<(), ArmError> {
    let unsupported = || {
        MotionError::Unsupported(
            "ibvs_mask requires current hand-eye calibration and matching camera intrinsics".into(),
        )
    };
    let cal = env
        .calibration
        .as_ref()
        .filter(|cal| {
            env.camera_calibrated
                && cal.has_camera()
                && cal.stale.is_none()
                && cal.camera_mount.offset_m.is_some()
                && cal.camera_mount.offset_m == env.config.camera_mount.offset_m
                && cal.camera_mount.q_end_cam == env.config.camera_mount.q_end_cam
        })
        .ok_or_else(unsupported)?;
    let intr =
        crate::calibration::validate_intrinsics(cal.intrinsics.as_ref().ok_or_else(unsupported)?)
            .map_err(|_| unsupported())?;
    let setup = &request.setup;
    for (field, value) in [
        ("fx", Some(setup.fx_px)),
        ("fy", Some(setup.fy_px)),
        ("cx", setup.cx_px),
        ("cy", setup.cy_px),
        ("width", Some(setup.image_size_px[0])),
        ("height", Some(setup.image_size_px[1])),
    ] {
        if !value.is_some_and(|v| intr[field].as_f64().is_some_and(|x| (x - v).abs() <= 1e-6)) {
            return Err(unsupported().into());
        }
    }
    request.view.still_current()
}

// J7's position-force driver uses a fixed 100 ms bound, independent of CAN send timeout.
const JAW_MAX_AGE: Duration = Duration::from_millis(100);

fn fresh(snap: &ActionSnapshot, i: usize, after: Instant, now: Instant, max_age: Duration) -> bool {
    if !snap.env.driver_present {
        return true;
    }
    let Some(at) = snap.feedback_instants.get(i).copied().flatten() else {
        return false;
    };
    let bound = if snap.feedback_queue_bounds.is_empty() {
        at
    } else if let Some(t) = snap.feedback_queue_bounds.get(i).copied().flatten() {
        t
    } else {
        return false;
    };
    after <= bound && bound <= at && at <= now && now.duration_since(bound) <= max_age
}

// A pending sample has no authority. Once the six wrist samples are current,
// reject any movement before considering whether the jaw needs more time.
fn measured(
    snap: &ActionSnapshot,
    anchors: &[Pose],
    after: Instant,
    now: Instant,
    need_jaw: bool,
) -> Result<Option<Pose>, Stop> {
    let joints = snap.env.config.arm_joint_indices();
    if joints.len() != 6 {
        return Err(unstable());
    }
    let mut pending = false;
    for i in joints {
        if !fresh(
            snap,
            i,
            after,
            now,
            crate::measure_multiview::FEEDBACK_MAX_AGE,
        ) {
            pending = true;
            continue;
        }
        let q = *snap.measured_positions.get(i).ok_or_else(unstable)?;
        let v = *snap.measured_velocities.get(i).ok_or_else(unstable)?;
        let cmd = *snap.commanded_positions.get(i).ok_or_else(unstable)?;
        if !(q.is_finite()
            && v.abs() < motion::SETTLE_VEL as f32
            && (cmd - q).abs() < motion::SETTLE_POS_RAD as f32)
        {
            return Err(unstable());
        }
    }
    if pending {
        return Ok(None);
    }
    let pose = snap
        .env
        .config
        .arm_model
        .fk_f32(&snap.measured_positions)
        .ok_or_else(unstable)?;
    if !anchors
        .iter()
        .all(|expected| poses_within(&pose, expected, 0.002, 1f64.to_radians()))
    {
        return Err(unstable());
    }
    if need_jaw && jaw(snap, after, now).is_none() {
        return Ok(None);
    }
    Ok(Some(pose))
}

fn unstable() -> Stop {
    fail(
        "NO_WIDTH_EVIDENCE",
        "IBVS requires fresh, settled measured wrist alignment",
    )
}

fn jaw(snap: &ActionSnapshot, after: Instant, now: Instant) -> Option<f32> {
    let i = snap.env.config.gripper_index()?;
    let q = *snap.measured_positions.get(i)?;
    (q.is_finite() && fresh(snap, i, after, now, JAW_MAX_AGE)).then_some(q)
}

// Wait only for feedback to cross the event boundary. Once all six new samples
// exist, a moving or displaced wrist invalidates this exposure immediately.
async fn sample(
    orch: &Orchestrator,
    plan: &PlannedGrasp,
    anchors: &[Pose],
    after: Instant,
    deadline: Instant,
    need_jaw: bool,
) -> Result<(ActionSnapshot, Pose), Stop> {
    let until = deadline
        .min(orch.deadline)
        .min(Instant::now() + crate::measure_multiview::FEEDBACK_WAIT_MAX);
    loop {
        orch.check().await?;
        let snap = orch.snapshot(orch.deadline).await?;
        check_camera(&snap.env, &plan.request).map_err(arm_fail)?;
        let now = Instant::now();
        if now >= until {
            return Err(unstable());
        }
        if let Some(pose) = measured(&snap, anchors, after, now, need_jaw)? {
            return Ok((snap, pose));
        }
        tokio::time::sleep(crate::macro_action::POLL).await;
    }
}

pub(super) async fn settled_pose(
    orch: &Orchestrator,
    plan: &PlannedGrasp,
    pivot: &Pose,
    after: Instant,
) -> Result<Pose, Stop> {
    Ok(sample(
        orch,
        plan,
        std::slice::from_ref(pivot),
        after,
        orch.deadline,
        false,
    )
    .await?
    .1)
}

pub(super) async fn preopened_jaw(
    orch: &Orchestrator,
    plan: &PlannedGrasp,
    anchors: &[Pose; 2],
    done: SubDone,
) -> Result<f32, Stop> {
    let (snap, _) = sample(orch, plan, anchors, done.at, orch.deadline, true).await?;
    jaw(&snap, done.at, Instant::now()).ok_or_else(unstable)
}

pub(super) async fn contact_pose(
    orch: &Orchestrator,
    plan: &PlannedGrasp,
    after: Instant,
) -> Result<Pose, Stop> {
    Ok(sample(orch, plan, &[], after, orch.deadline, false)
        .await?
        .1)
}

pub(super) async fn exposure(
    orch: &Orchestrator,
    plan: &PlannedGrasp,
    after: &mut Option<u64>,
    focus: &MaskFocus,
    not_before: Instant,
    lost_at: Instant,
    expected: Option<&Pose>,
) -> Result<(DetectionFrame, PlanInput, Pose), Stop> {
    if not_before >= lost_at {
        return Err(target_lost());
    }
    while Instant::now() < not_before {
        orch.check().await?;
        tokio::time::sleep(
            crate::macro_action::POLL.min(not_before.saturating_duration_since(Instant::now())),
        )
        .await;
    }
    let (_, before) = sample(
        orch,
        plan,
        expected.map_or(&[][..], std::slice::from_ref),
        not_before,
        lost_at,
        false,
    )
    .await?;
    let frame = orch
        .next_mask_frame(after, focus, Instant::now(), lost_at)
        .await?;
    let (snap, pose) = sample(orch, plan, &[before], frame.captured_at, lost_at, false).await?;
    let input = snap.plan_input_in(GoalFrame::EndLink).map_err(arm_fail)?;
    Ok((frame, input, pose))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SupervisorInner;

    fn snapshot(now: Instant) -> ActionSnapshot {
        let inner = SupervisorInner::new(ArmConfig::rebot_dm());
        let stamp = inner.current_admission_stamp();
        let mut snap = ActionSnapshot::from_inner(&inner, stamp, now + Duration::from_secs(1));
        std::sync::Arc::make_mut(&mut snap.env).driver_present = true;
        snap.measured_positions = vec![0.0; 7];
        snap.commanded_positions = vec![0.0; 7];
        snap.measured_velocities = vec![0.0; 7];
        snap.feedback_instants = vec![Some(now); 7];
        snap
    }

    #[test]
    fn only_post_preopen_jaw_feedback_within_the_original_limit_is_usable() {
        let now = Instant::now();
        let mut snap = snapshot(now);
        snap.measured_positions[6] = -4.0;
        let before = now - Duration::from_millis(101);
        let value = |s: &ActionSnapshot| jaw(s, before, now);
        assert_eq!(value(&snap), Some(-4.0));
        snap.feedback_queue_bounds = vec![Some(now); 6];
        assert_eq!(value(&snap), None);
        snap.feedback_queue_bounds.push(None);
        assert_eq!(value(&snap), None);
        for t in [before, now + Duration::from_millis(1)] {
            snap.feedback_queue_bounds[6] = Some(t);
            assert_eq!(value(&snap), None);
        }
        let edge = now - Duration::from_millis(100);
        snap.feedback_queue_bounds[6] = Some(edge);
        assert_eq!(value(&snap), Some(-4.0));
        assert_eq!(jaw(&snap, now, now), None);
        for t in [None, Some(before), Some(now + Duration::from_millis(1))] {
            snap.feedback_instants[6] = t;
            assert_eq!(value(&snap), None);
        }
        snap.feedback_instants[6] = Some(now);
        snap.measured_positions[6] = f32::NAN;
        assert_eq!(value(&snap), None);
    }

    #[test]
    fn preopen_cannot_accumulate_two_subthreshold_shifts_or_wait_out_wrist_drift() {
        let now = Instant::now();
        let mut snap = snapshot(now);
        let actual = snap
            .env
            .config
            .arm_model
            .fk_f32(&snap.measured_positions)
            .unwrap();
        let mut settled = actual;
        settled.p[0] -= 0.0019;
        let mut pivot = settled;
        pivot.p[0] -= 0.0019;
        let ok = |s: &ActionSnapshot, anchors: &[Pose]| measured(s, anchors, now, now, true);
        assert!(matches!(ok(&snap, &[settled]), Ok(Some(_))));
        assert!(
            matches!(ok(&snap, &[pivot, settled]), Err(Stop::Fail(code,_)) if code == "NO_WIDTH_EVIDENCE")
        );
        assert!(
            matches!(ok(&snap, &[actual, pivot]), Err(Stop::Fail(code,_)) if code == "NO_WIDTH_EVIDENCE")
        );
        snap.feedback_instants[6] = None;
        assert!(matches!(ok(&snap, &[actual, settled]), Ok(None)));
        assert!(
            matches!(ok(&snap, &[pivot, settled]), Err(Stop::Fail(code,_)) if code == "NO_WIDTH_EVIDENCE")
        );
        snap.measured_velocities[2] = 0.5;
        assert!(
            matches!(ok(&snap, &[actual, settled]), Err(Stop::Fail(code,_)) if code == "NO_WIDTH_EVIDENCE")
        );
    }

    #[test]
    fn fresh_wrist_needs_all_six_post_align_samples_and_matching_feedback_bounds() {
        let now = Instant::now();
        let mut snap = snapshot(now);
        let pose = snap
            .env
            .config
            .arm_model
            .fk_f32(&snap.measured_positions)
            .unwrap();
        let ok = |s: &ActionSnapshot| matches!(measured(s, &[pose], now, now, false), Ok(Some(_)));
        snap.feedback_queue_bounds = vec![];
        assert!(ok(&snap));
        snap.feedback_queue_bounds = vec![Some(now); 5];
        assert!(!ok(&snap));
        snap.feedback_queue_bounds = vec![Some(now); 7];
        assert!(ok(&snap));
        snap.feedback_queue_bounds[5] = None;
        assert!(!ok(&snap));
        snap.feedback_queue_bounds[5] = Some(now - Duration::from_millis(1));
        assert!(!ok(&snap));
        snap.feedback_queue_bounds[5] = Some(now);
        snap.measured_velocities[5] = motion::SETTLE_VEL as f32;
        assert!(!ok(&snap));
        snap.measured_velocities[5] = 0.0;
        snap.measured_positions[5] = 0.04;
        assert!(!ok(&snap));
        snap.commanded_positions[5] = 0.04;
        assert!(!ok(&snap), "wrist moved between capture snapshots");
        snap.commanded_positions[5] = 0.0;
        snap.measured_positions[5] = 0.0;
        snap.feedback_instants.pop();
        snap.feedback_instants.pop();
        assert!(!ok(&snap));
    }
}
