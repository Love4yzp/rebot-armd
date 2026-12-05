//! Live multiview evidence/fallback publication on `ActionStatus` and contour-midline XY anchor
//! for camera-down transitions.

use super::Orchestrator;
use crate::grasp::PlannedGrasp;
use crate::grasp_select::MultiviewEvidence;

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

    /// Grasp XY anchor on `plane` for camera-down multiview `transition`:
    /// projects the overhead camera-down contour (`last.contour_norm`) onto `plane`, takes its
    /// area centroid, and centres it along the jaw closing axis `perp(mv.yaw_axis())` using the
    /// local cross-section cut (`cut_interval_near`). Falls back to `mv.centroid_m` when no usable
    /// contour is available.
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
