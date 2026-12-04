//! Fresh pre-motion multiview target verification (Item B) and live multiview evidence/fallback
//! publication on `ActionStatus` (Item M6).

use std::time::{Duration, Instant};

use super::{Orchestrator, POLL};
use crate::grasp::{rescale_frame_to_cam, MaskFocus, PlannedGrasp};
use crate::grasp_select::MultiviewEvidence;
use crate::macro_action::{fail, Stop};
use crate::measure_multiview::evidence_store::view_association_is_unique;

const FRESH_VERIFY_BUDGET_S: f64 = 3.0;

impl Orchestrator {
    /// Publish `evidence_from` and `multiview_fallback_reason` on live `ActionStatus` (both
    /// `OWNER_EXECUTOR` and Legacy) whenever `measurement_ref` was supplied on the request (M6).
    pub(super) async fn report_multiview_evidence(&self, planned: &PlannedGrasp) {
        if planned.request.measurement_ref.is_none() {
            return;
        }
        let ef = planned.evidence_from;
        let reason = planned.multiview_fallback_reason.clone();
        if self.is_executor() {
            let fallback_reason = reason
                .as_deref()
                .map(|r| self.sup.hub().intern_action_diag_str(self.id, r));
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::MultiviewEvidence {
                evidence_from: crate::rt_core::action_diag::ShortLabel::new_truncated(ef),
                fallback_reason,
            });
        } else {
            self.update_action_if_legacy(|a| {
                a.evidence_from = Some(ef.to_owned());
                a.multiview_fallback_reason = reason;
            })
            .await;
        }
    }

    /// Capture a fresh post-settle detection frame at the start pose BEFORE any gripper opening
    /// or arm approach (Item B). Verifies:
    /// 1. Provider instance matches the measurement's `provider_instance_id` (M2).
    /// 2. A unique same-label detection (no relabel fallback) exists in the fresh frame whose
    ///    reprojected box and mid-height ray agree with the measured 3D footprint (Sim (a)).
    /// Refuses with `MEASUREMENT_REF_TARGET_MOVED` (and zero actuator motion) if the object is
    /// missing, moved, replaced, relabelled, or ambiguous.
    pub(super) async fn verify_fresh_multiview_target(
        &self,
        planned: &PlannedGrasp,
        mv: &MultiviewEvidence,
    ) -> Result<Option<u64>, Stop> {
        self.check().await?;
        let started = Instant::now();
        let not_before = started;
        let budget_s = self.setup.lost_timeout_s.clamp(1.5, FRESH_VERIFY_BUDGET_S);
        let observe_until = (started + Duration::from_secs_f64(budget_s)).min(self.deadline);
        let after = planned.request.frame_id;
        let focus = MaskFocus {
            label: Some(planned.request.label.clone()),
            box_norm: planned.request.box_norm,
            ttl_ms: 2000,
        };
        let mut frame = loop {
            self.check().await?;
            let now = Instant::now();
            if now > observe_until {
                return Err(fail(
                    "MEASUREMENT_REF_TARGET_MOVED",
                    format!(
                        "no fresh detection frame arrived within {budget_s:.1} s to verify measured target '{}'",
                        planned.request.label
                    ),
                ));
            }
            let get = async {
                if self.triggered {
                    tokio::time::timeout_at(
                        observe_until.into(),
                        self.trigger_tracking_frame(after, &focus, not_before, observe_until, true),
                    )
                    .await
                    .unwrap_or(Ok(None))
                } else {
                    self.source.next_frame(after, 200).await
                }
            };
            let next = tokio::select! {
                r = get => r,
                _ = async { loop { tokio::time::sleep(POLL).await; if !self.alive().await { break; } } } => return Err(Stop::Cancelled),
            };
            let f = match next {
                Ok(Some(f)) => f,
                Ok(None) => {
                    if Instant::now() > observe_until {
                        return Err(fail(
                            "MEASUREMENT_REF_TARGET_MOVED",
                            format!(
                                "no fresh detection frame arrived within {budget_s:.1} s to verify measured target '{}'",
                                planned.request.label
                            ),
                        ));
                    }
                    tokio::time::sleep(POLL).await;
                    continue;
                }
                Err(e) => {
                    return Err(fail(
                        "DETECTION_UNAVAILABLE",
                        format!("Detection source failed verifying multiview target: {e}"),
                    ));
                }
            };
            if !self.same_models(&f) {
                return Err(fail("MEASUREMENT_REF_STALE", "model generation changed before grasp start"));
            }
            if let Some(exp) = mv.provider_instance_id.as_deref() {
                if self.instance_id.as_deref() != Some(exp) {
                    return Err(fail(
                        "MEASUREMENT_REF_STALE",
                        format!("vision provider instance changed before grasp start (measured '{exp}')"),
                    ));
                }
            }
            if after.is_some_and(|a| f.frame_id <= a) {
                tokio::time::sleep(POLL).await;
                continue;
            }
            break f;
        };

        rescale_frame_to_cam(&mut frame, &self.cam);
        let pose = self.pose().await;
        let label = &planned.request.label;
        let min_score = 0.0;

        let mut best_match: Option<(usize, f64)> = None;
        let mut last_err: Option<String> = None;
        for (idx, det) in frame.detections.iter().enumerate() {
            if !det.label.eq_ignore_ascii_case(label) || det.score < min_score {
                continue;
            }
            if !det.box_norm.iter().all(|v| v.is_finite())
                || det.box_norm[2] <= det.box_norm[0]
                || det.box_norm[3] <= det.box_norm[1]
            {
                continue;
            }
            match crate::grasp::multiview::check_fresh_detection_against_evidence(
                label,
                &det.box_norm,
                Some(&mv.ref_box_norm),
                mv,
                &self.cam,
                &pose,
            ) {
                Ok(()) => {
                    if best_match.is_none_or(|(_, s)| det.score > s) {
                        best_match = Some((idx, det.score));
                    }
                }
                Err(why) => {
                    last_err = Some(why);
                }
            }
        }
        let Some((best_idx, _)) = best_match else {
            let detail = last_err.unwrap_or_else(|| {
                format!("fresh start frame has no matching '{label}' detection at measured footprint")
            });
            return Err(fail("MEASUREMENT_REF_TARGET_MOVED", detail));
        };
        if !view_association_is_unique(&frame.detections, Some(best_idx), label, min_score) {
            return Err(fail(
                "MEASUREMENT_REF_TARGET_MOVED",
                format!("ambiguous same-label '{label}' detections in fresh start frame"),
            ));
        }
        Ok(Some(frame.frame_id))
    }

    /// Grasp XY anchor on `plane` for camera-down multiview `transition`:
    /// projects the overhead camera-down contour (`last.contour_norm`) onto `plane`, takes its
    /// area centroid, and centres it along the jaw closing axis `perp(mv.yaw_axis())` using the
    /// local cross-section cut (`cut_interval_near`). This lands on the exact centre of a square
    /// box even when multiview stereo had partial top-face coverage, AND lands on the body
    /// midline of a curved banana instead of the empty-air 2D bbox centre. Falls back to
    /// `mv.centroid_m` when no usable contour is available.
    pub(super) fn multiview_grasp_xy(
        &self,
        pose: &crate::kinematics::Pose,
        last: &crate::grasp::Detection,
        plane: f64,
        mv: &MultiviewEvidence,
    ) -> [f64; 2] {
        use crate::grasp_select::{candidates::cut_interval_near, geometry as g};
        if let Some(Ok(pts)) = last.contour_norm.as_ref() {
            if pts.len() >= 3 {
                let projected: Option<Vec<[f64; 2]>> = pts
                    .iter()
                    .map(|p| self.cam.plane_point(pose, self.cam.to_px(*p), plane).map(|q| [q[0], q[1]]))
                    .collect();
                if let Some(mut poly) = projected {
                    g::ensure_ccw(&mut poly);
                    if g::signed_area(&poly) >= 1e-8 {
                        let c = g::centroid(&poly);
                        let close_axis = g::perp2(mv.yaw_axis());
                        if let Some((u_lo, u_hi)) = cut_interval_near(&poly, c, close_axis, None) {
                            let shift = 0.5 * (u_lo + u_hi);
                            return g::add2(c, g::scale2(close_axis, shift));
                        }
                        return c;
                    }
                }
            }
        }
        mv.centroid_m
    }
}
