//! Keep the final mask with its capture pose. The settled wrist, including a
//! fallback roll, determines the closing axis used by the shared live jaw gate.
use super::*;
use crate::grasp::{HeightSpan, JawGatePass, View};
use crate::macro_action::SubDone;

pub(super) fn view(frame: &DetectionFrame, feature: IbvsFeature, pose: Pose) -> Result<View, Stop> {
    frame
        .detections
        .get(feature.source_index)
        .and_then(|det| View::from_frames_clipped(det, std::slice::from_ref(det), pose, "ibvs"))
        .ok_or_else(|| fail("NO_WIDTH_EVIDENCE", "No settled mask for IBVS descent"))
}

pub(super) fn preopen_target(pass: &JawGatePass, margin: f64) -> Result<f64, Stop> {
    let fit = pass
        .fit()
        .filter(|fit| fit.evidence == "contour")
        .ok_or_else(|| {
            fail(
                "NO_WIDTH_EVIDENCE",
                "IBVS requires a projected contour and a known lens centre",
            )
        })?;
    Ok((fit.width_m + margin)
        .max(0.025)
        // Keep the same 1 µm allowance as top-down for the f32 J7 round trip.
        .max(fit.min_opening_m + 1e-6)
        .min(pass.open_width_m()))
}

pub(super) fn verify_feedback(
    pass: &JawGatePass,
    policy: &GripperPolicy,
    commanded: f64,
    done: SubDone,
) -> Result<(), Stop> {
    let (effective, uncalibrated) =
        Orchestrator::effective_opening_m(Some(policy), commanded, done)?;
    if uncalibrated {
        return Err(fail(
            "NO_WIDTH_EVIDENCE",
            "IBVS requires a calibrated jaw opening",
        ));
    }
    pass.recheck_opening(effective)?;
    Ok(())
}

pub(super) async fn verify_preopen(
    orch: &Orchestrator,
    planned: &PlannedGrasp,
    policy: &GripperPolicy,
    max_opening: f64,
    view: View,
    bottom: Pose,
    alignment: [Pose; 2],
) -> Result<(), Stop> {
    let [_, settled] = alignment;
    let s = &orch.setup;
    let span = HeightSpan::unbounded(s.table_z_m, s.approach_height_m, s.grasp_height_m);
    let limit = orch.max_grasp_width().await;
    let contact = motion::end_to_tcp(&bottom, &orch.tcp_offset).p;
    let pass = orch
        .run_jaw_gate_at(
            Some(motion::end_to_tcp(&settled, &orch.tcp_offset)),
            planned,
            &[view],
            span,
            max_opening,
            false,
            Some(limit),
            "ibvs",
            Some(contact),
            None,
        )
        .await?;
    let width = preopen_target(&pass, s.pre_open_margin_m)?;
    let done = gripper_move_phase(orch, policy, width, "preopen", 0.65, planned.request.close_torque_nm).await?;
    let j7 = evidence::preopened_jaw(orch, planned, &alignment, done).await?;
    let measured = f64::from(policy.opening_m(j7));
    if !measured.is_finite() {
        return Err(fail("NO_WIDTH_EVIDENCE", "Invalid measured pre-open width"));
    }
    verify_feedback(&pass, policy, width.min(measured), done)
}
