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

fn measured(snap: &ActionSnapshot, pivot: &Pose, after: Instant, now: Instant) -> Option<Pose> {
    let joints = snap.env.config.arm_joint_indices();
    if joints.len() != 6 {
        return None;
    }
    for i in joints {
        let q = *snap.measured_positions.get(i)?;
        let v = *snap.measured_velocities.get(i)?;
        if !(v.abs() < motion::SETTLE_VEL as f32
            && (snap.commanded_positions.get(i)? - q).abs() < motion::SETTLE_POS_RAD as f32)
        {
            return None;
        }
        if snap.env.driver_present {
            let at = snap.feedback_instants.get(i).copied().flatten()?;
            // An explicit unknown queue bound is not a timestamp. A driver with
            // no RX queue reports no vector and uses the receive time as its bound.
            let queued_after = if snap.feedback_queue_bounds.is_empty() {
                at
            } else {
                snap.feedback_queue_bounds.get(i).copied().flatten()?
            };
            if queued_after < after
                || queued_after > at
                || now.checked_duration_since(at)? > Duration::from_millis(250)
            {
                return None;
            }
        }
    }
    let pose = snap.env.config.arm_model.fk_f32(&snap.measured_positions)?;
    poses_within(&pose, pivot, 0.002, 1f64.to_radians()).then_some(pose)
}

pub(super) async fn verify_pose(
    orch: &Orchestrator,
    plan: &PlannedGrasp,
    pivot: &Pose,
    after: Instant,
) -> Result<Pose, Stop> {
    orch.check().await?;
    let snap = orch.snapshot(orch.deadline).await?;
    check_camera(&snap.env, &plan.request).map_err(arm_fail)?;
    measured(&snap, pivot, after, Instant::now()).ok_or_else(unstable)
}

fn unstable() -> Stop {
    fail(
        "NO_WIDTH_EVIDENCE",
        "IBVS requires fresh, settled measured wrist alignment",
    )
}

pub(super) async fn settled_pose(
    orch: &Orchestrator,
    plan: &PlannedGrasp,
    pivot: &Pose,
    done: SubDone,
) -> Result<Pose, Stop> {
    let until = orch
        .deadline
        .min(Instant::now() + crate::measure_multiview::FEEDBACK_WAIT_MAX);
    loop {
        orch.check().await?;
        let snap = orch.snapshot(orch.deadline).await?;
        check_camera(&snap.env, &plan.request).map_err(arm_fail)?;
        let now = Instant::now();
        if now >= until {
            return Err(unstable());
        }
        if let Some(pose) = measured(&snap, pivot, done.at, now) {
            return Ok(pose);
        }
        tokio::time::sleep(crate::macro_action::POLL).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SupervisorInner;

    #[test]
    fn fresh_wrist_needs_all_six_post_align_samples_and_matching_feedback_bounds() {
        let now = Instant::now();
        let inner = SupervisorInner::new(ArmConfig::rebot_dm());
        let stamp = inner.current_admission_stamp();
        let mut snap = ActionSnapshot::from_inner(&inner, stamp, now + Duration::from_secs(1));
        std::sync::Arc::make_mut(&mut snap.env).driver_present = true;
        snap.measured_positions = vec![0.0; 7];
        snap.commanded_positions = vec![0.0; 7];
        snap.measured_velocities = vec![0.0; 7];
        snap.feedback_instants = vec![Some(now); 7];
        let pose = snap
            .env
            .config
            .arm_model
            .fk_f32(&snap.measured_positions)
            .unwrap();
        let ok = |s: &ActionSnapshot| measured(s, &pose, now, now).is_some();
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
        snap.measured_positions[5] = 0.0;
        snap.feedback_instants.pop();
        snap.feedback_instants.pop();
        assert!(!ok(&snap));
    }
}
