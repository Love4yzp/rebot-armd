//! Allocating tracking ramp-out validation for standalone and wide configurations.

use super::{TrackingOutput, TrackingReject};
use crate::supervisor::SupervisorInner;

impl SupervisorInner {
    /// Ramp residual tracking lead smoothly from `last_issued_positions` to nominal
    /// `commanded_positions` during an ownership handover (park, torque hold, or moving
    /// lease handover) so active lead is never dropped in a single 20 ms step.
    ///
    /// Standalone validation uses a fresh release's workspace sweep allowance.
    pub fn compute_lead_ramp_out(
        &self,
        dt: f64,
        active_limits: &[crate::model::JointLimit],
        keepout_only: bool,
    ) -> Result<TrackingOutput, TrackingReject> {
        let mut budget = crate::chain::SweepBudget::release(0, 0, crate::chain::BASE_SWEEP_FK_CAP);
        self.compute_lead_ramp_out_budgeted(dt, active_limits, keepout_only, &mut budget)
    }

    pub fn compute_lead_ramp_out_with_budget(
        &self,
        dt: f64,
        active_limits: &[crate::model::JointLimit],
        keepout_only: bool,
        budget: &mut usize,
    ) -> Result<TrackingOutput, TrackingReject> {
        let mut sweep = crate::chain::SweepBudget::fixed(*budget, (*budget).max(crate::chain::BASE_SWEEP_FK_CAP));
        let result = self.compute_lead_ramp_out_budgeted(dt, active_limits, keepout_only, &mut sweep);
        *budget -= sweep.charged();
        result
    }

    pub(crate) fn compute_lead_ramp_out_release(
        &mut self, dt: f64, active_limits: &[crate::model::JointLimit], keepout_only: bool,
    ) -> Result<TrackingOutput, TrackingReject> {
        let mut budget = self.take_sweep_budget(false);
        let result = self.compute_lead_ramp_out_budgeted(dt, active_limits, keepout_only, &mut budget);
        self.record_sweep_bisections(&budget, false);
        result
    }

    fn compute_lead_ramp_out_budgeted(
        &self, dt: f64, active_limits: &[crate::model::JointLimit], keepout_only: bool,
        budget: &mut crate::chain::SweepBudget,
    ) -> Result<TrackingOutput, TrackingReject> {
        use std::time::Duration;
        use crate::chain::WorkspaceEvaluator;
        use crate::safety::SafetyError;

        let dof = self.config.dof;
        if !dt.is_finite()
            || dt <= 0.0
            || active_limits.len() != dof
            || self.commanded_positions.len() != dof
            || !self.commanded_positions.iter().all(|q| q.is_finite())
        {
            return Err(TrackingReject::JointLimit("invalid nominal state or dt for lead ramp-out".into()));
        }

        let arm_indices = self.config.arm_joints();
        let fresh_meas = self.hardware_feedback_fresh(Duration::from_millis(100))
            && self.measured_positions.len() == dof
            && self.measured_positions.iter().all(|q| q.is_finite());

        let Some(prev_q) = self.tracking.last_issued_positions.as_deref().filter(|v| v.len() == dof) else {
            return Err(TrackingReject::JointLimit("cannot ramp lead out without prior issued output".into()));
        };
        let prev_v = self.tracking.last_issued_velocities.as_deref().filter(|v| v.len() == dof);

        let mut q_next = self.commanded_positions.clone();
        for &j in arm_indices.iter() {
            let lim = &active_limits[j];
            let pq = prev_q[j];
            let pv = prev_v.map_or(0.0, |v| v[j]);
            let qd = self.commanded_positions[j].clamp(lim.min_position, lim.max_position);
            let stepped = if (qd - pq).abs() <= 1e-6 && pv.abs() <= lim.max_acceleration * dt as f32 {
                qd
            } else {
                let Some((q_s, _, _)) = Self::bounded_servo_step(pq, qd, pv, dt, lim) else {
                    return Err(TrackingReject::JointLimit(format!(
                        "joint {} lead ramp-out infeasible from {pq:.4} toward {qd:.4}",
                        j + 1
                    )));
                };
                q_s
            };
            let mut q_final = stepped;
            if let Some(h) = self.torque_guard.hold {
                if h.joint == j {
                    // Never advance farther into the torque-held direction while ramping out.
                    if (q_final - pq) * h.sign > 1e-6 {
                        q_final = pq;
                    }
                    if (pq - h.hold_q) * h.sign <= 1e-6 && (q_final - h.hold_q) * h.sign > 1e-5 {
                        q_final = h.hold_q;
                    }
                    // Recheck both velocity and acceleration after torque-hold clamping.
                    let v_final = (f64::from(q_final) - f64::from(pq)) / dt;
                    let v_prev_j = prev_v.map_or(0.0, |pv| f64::from(pv[j]));
                    let a_final = (v_final - v_prev_j) / dt;
                    if !v_final.is_finite()
                        || v_final.abs() > f64::from(lim.max_velocity) + 1e-4
                        || !a_final.is_finite()
                        || a_final.abs() > f64::from(lim.max_acceleration) + 1e-3
                    {
                        return Err(TrackingReject::JointLimit(format!(
                            "joint {} torque-hold ramp-out dynamics exceeded (v={v_final:.3}/{:.3}, a={a_final:.3}/{:.3})",
                            j + 1,
                            lim.max_velocity,
                            lim.max_acceleration
                        )));
                    }
                }
            }
            let in_streaming = self.servo_target.is_some() || self.servo_stream_active;
            if in_streaming && fresh_meas {
                let stream_lead = self.config.servo_max_lead_rad;
                let meas = self.measured_positions[j];
                let advancing_pos = q_final > pq + 1e-6;
                let advancing_neg = q_final < pq - 1e-6;
                if (advancing_pos && q_final > meas + stream_lead + 1e-5)
                    || (advancing_neg && q_final < meas - stream_lead - 1e-5)
                {
                    return Err(TrackingReject::JointLimit(format!(
                        "joint {} ramp-out candidate {q_final:.4} rad exceeds streaming measured-lead allowance around {meas:.4}",
                        j + 1
                    )));
                }
            }
            q_next[j] = q_final;
        }

        let budget_start = budget.charged();
        let mut committed_ws_min_d = None;
        let mut committed_keepout_min_d = None;
        if let Some((ws, cam)) = self.workspace_policy() {
            let mut tmp_bufs = crate::chain::EvalBufs::default();
            let eval = WorkspaceEvaluator::new_with_tcp_in_mode(
                &self.config.arm_model, ws, cam, self.config.tcp_offset, &mut tmp_bufs, keepout_only,
            );
            let mut c_prev = eval.alloc_buf();
            eval.eval_into(prev_q, &mut c_prev, "tracking_ramp_out")
                .map_err(|f| TrackingReject::Workspace(SafetyError::from_workspace(f)))?;
            let cached_depths = if keepout_only {
                &self.tracking.ws_keepout_min_depths
            } else {
                &self.tracking.ws_min_depths
            };
            let mut local_min_d = match cached_depths {
                Some((rev, md))
                    if *rev == self.workspace_revision
                        && md.as_slice().len() == eval.total_slots =>
                {
                    md.clone()
                }
                _ => eval.init_min_depths(&c_prev),
            };
            if let Err((_, f)) = eval.sweep_linear_step_budgeted(
                prev_q,
                &q_next,
                &c_prev,
                &mut local_min_d,
                budget,
                "tracking_ramp_out",
                "tracking_ramp_out",
                None,
            ) {
                return Err(TrackingReject::Workspace(SafetyError::from_workspace(f)));
            }
            if fresh_meas {
                let mut c_meas = eval.alloc_buf();
                eval.eval_into(&self.measured_positions, &mut c_meas, "tracking_ramp_out")
                    .map_err(|f| TrackingReject::Workspace(SafetyError::from_workspace(f)))?;
                let mut local_meas_min_d = eval.init_min_depths(&c_meas);
                if let Err((_, f)) = eval.sweep_linear_step_budgeted(
                    &self.measured_positions,
                    &q_next,
                    &c_meas,
                    &mut local_meas_min_d,
                    budget,
                    "tracking_ramp_out",
                    "tracking_ramp_out",
                    None,
                ) {
                    return Err(TrackingReject::Workspace(SafetyError::from_workspace(f)));
                }
            }
            if keepout_only {
                committed_keepout_min_d = Some((self.workspace_revision, local_min_d));
            } else {
                committed_ws_min_d = Some((self.workspace_revision, local_min_d));
            }
        }

        let v_out: Vec<f32> = (0..dof)
            .map(|i| ((f64::from(q_next[i]) - f64::from(prev_q[i])) / dt) as f32)
            .collect();
        Ok(TrackingOutput {
            positions: q_next,
            velocities: v_out,
            multiplier: 0.0,
            withdrawn: false,
            sweep_evals_used: budget.charged() - budget_start,
            ws_min_depths: committed_ws_min_d,
            ws_keepout_min_depths: committed_keepout_min_d,
        })
    }
}
