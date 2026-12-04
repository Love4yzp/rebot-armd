//! Arm output routing, tracking lead/fallback evaluation, and static-load safety stage of `tick_control_inner`.

#[allow(unused_imports)]
use super::super::*;
use super::reference::accepted_step::AcceptedStep;
use crate::driver::rt_contract::ReleaseSchedule;

impl SupervisorInner {
    #[allow(clippy::too_many_arguments)]
    pub(in crate::supervisor) fn tick_arm_output(
        &mut self,
        servo_dt: f64,
        time_scale: f64,
        reference_stepped: bool,
        feedback_fresh: bool,
        transition_owns_bus: bool,
        gravity_output_enabled: bool,
        feetech_schedule: Option<ReleaseSchedule>,
        tx_cutoff: Option<EffectiveTxCutoff>,
        candidate: Option<&mut AcceptedStep>,
        deferred_done: &mut Option<DeferredActionDone>,
        tick_output: &mut TickOutput,
        allow_output_accepted: &mut bool,
        driverless_accepted: &mut bool,
    ) {
        let tracking_active = self.config.joint_tracking.as_ref().is_some_and(|jt| jt.enabled);
        let is_stopped_or_failed_hold = self.safety.state().is_stopped()
            || self.enable_lifecycle == driver_transitions::EnableLifecycle::FailedHold;
        let pending_disable_hold =
            (self.disable_pending || transition_owns_bus) && self.torque_intent == TorqueIntent::On;
        let send_to_bus = !self.disable_pending
            && !transition_owns_bus
            && self.is_torqued
            && self.torque_intent == TorqueIntent::On
            && feedback_fresh
            && self.hardware_feedback_fresh(BUS_LOSS_TIMEOUT);
        let has_fallback_ramp = send_to_bus
            && tracking_active
            && self.driver.is_some()
            && self.enable_lifecycle == driver_transitions::EnableLifecycle::Armed
            && !matches!(self.safety.state(), SafetyState::EStop)
            && (self.tracking.fallback_ramp.is_some() || self.tracking.holding_fallback_pose);

        if let Some(hold) = self.service_feetech_isolated_hold(feetech_schedule, servo_dt, gravity_output_enabled) {
            *tick_output = hold;
        } else if (is_stopped_or_failed_hold && !has_fallback_ramp) || pending_disable_hold {
            self.tracking.invalidate();
            if self.stopped_hold_eligible() {
                if self.driver.is_some() {
                    *tick_output = self.service_stopped_measured_hold(servo_dt, gravity_output_enabled);
                }
            } else {
                self.measured_hold.clear();
            }
        } else if send_to_bus
            && tx_cutoff.is_some_and(|c| c.drv_action_cutoff.is_some_and(|ac| ac <= c.drv_anchor))
        {
            let c = tx_cutoff.expect("checked above");
            self.tracking.invalidate();
            *tick_output = TickOutput::ActionDeadlineRefused {
                drv_now: c.drv_anchor,
                pf_status: crate::driver::PosForceTxStatus::Unobserved,
            };
        } else if send_to_bus {
            if !is_stopped_or_failed_hold {
                self.measured_hold.clear();
            }
            let arm_indices = self.config.arm_joints();
            let has_residual = tracking_active
                && self.tracking.has_residual_lead(&self.commanded_positions, &arm_indices);
            let holding_residual = !reference_stepped
                && self.active_trajectory.is_none()
                && self.servo_target.is_none()
                && self.commanded_velocities.iter().all(|&v| v.abs() <= 1e-6);
            let ramp_out_handover = tracking_active
                && self.driver.is_some()
                && !self.safety.state().is_stopped()
                && (self.pending_normal_unload
                    || self.handover_settling_since.is_some()
                    || self.torque_guard.hold.is_some()
                    || holding_residual)
                && has_residual;
            // Unknown history: plain nominal output until the arm is confirmed at rest.
            let tracking_owned = tracking_active
                && self.driver.is_some()
                && !self.safety.state().is_stopped()
                && !self.pending_normal_unload
                && (self.tracking.history_state != crate::tracking::TrackingHistoryState::Unknown
                    || self.tracking_stationary_evidence());

            if tracking_active
                && self.tracking.fallback_ramp.is_some()
                && (self.active_trajectory.is_some() || self.servo_target.is_some() || self.pending_normal_unload)
            {
                // A new motion or park took over from the issued (braking) state.
                if let Some(old) = self.tracking.fallback_ramp.take() {
                    self.tracking.recycle_fallback_ramp(old);
                }
            }
            if tracking_active && self.tracking.recovery_suspended {
                // Driver emitted an autonomous recovery write; suspend supervisor target
                // writes until fresh post-recovery feedback confirms every joint's baseline.
            } else if tracking_active && self.driver.is_some() && self.tracking.fallback_ramp.is_some() {
                // Rejection-fallback braking ramp, also while the rejection fault is latched.
                // The rejected motion's caps (`FallbackRamp::limits`) stay in force, tightened
                // by the current power governor limit; the ramp keeps its original caps (0 alloc).
                let mut ramp = self.tracking.fallback_ramp.take().expect("checked above");
                let mut governed = std::mem::take(&mut self.scratch.fallback_limits);
                self.active_tracking_limits_into(servo_dt, time_scale, &mut governed);
                let mut orig_va = [(0.0_f32, 0.0_f32); crate::model::MAX_MOTION_DOF];
                let n_lim = ramp.limits.len().min(crate::model::MAX_MOTION_DOF);
                for (slot, l) in orig_va[..n_lim].iter_mut().zip(&ramp.limits[..n_lim]) {
                    *slot = (l.max_velocity, l.max_acceleration);
                }
                for (l, g) in ramp.limits.iter_mut().zip(&governed) {
                    l.max_velocity = l.max_velocity.min(g.max_velocity);
                    l.max_acceleration = l.max_acceleration.min(g.max_acceleration);
                }
                self.scratch.fallback_limits = governed;
                let mut tick_sweep_budget = MAX_KEEPOUT_EVALS_PER_TICK;
                let mut pending = self.tracking_fallback_compute_inline(ramp, servo_dt, &mut tick_sweep_budget);
                for (l, &(v, a)) in pending.ramp.limits[..n_lim].iter_mut().zip(&orig_va[..n_lim]) {
                    l.max_velocity = v;
                    l.max_acceleration = a;
                }
                *tick_output = self.apply_tracking_fallback_step_inline(pending, gravity_output_enabled);
                self.tracking.last_tick_sweep_evals =
                    MAX_KEEPOUT_EVALS_PER_TICK.saturating_sub(tick_sweep_budget);
            } else if ramp_out_handover || tracking_owned {
                let mut active_limits = std::mem::take(&mut self.scratch.fallback_limits);
                self.active_tracking_limits_into(servo_dt, time_scale, &mut active_limits);
                let mut tick_sweep_budget = MAX_KEEPOUT_EVALS_PER_TICK;
                let use_inline = !ramp_out_handover
                    && self.handover_settling_since.is_none()
                    && self.config.dof <= crate::model::MAX_MOTION_DOF;
                let eval_res = if use_inline {
                    self.compute_position_lead_output_inline(
                        servo_dt,
                        false,
                        &active_limits,
                        &mut tick_sweep_budget,
                    )
                } else if ramp_out_handover && self.config.dof <= crate::model::MAX_MOTION_DOF {
                    self.compute_lead_ramp_out_inline(
                        servo_dt,
                        &active_limits,
                        self.pending_normal_unload,
                        &mut tick_sweep_budget,
                    )
                } else if ramp_out_handover {
                    self.compute_lead_ramp_out_with_budget(
                        servo_dt,
                        &active_limits,
                        self.pending_normal_unload,
                        &mut tick_sweep_budget,
                    )
                    .map(|o| {
                        let dof = o.positions.len().min(crate::model::MAX_MOTION_DOF);
                        let mut positions = [0.0_f32; crate::model::MAX_MOTION_DOF];
                        let mut velocities = [0.0_f32; crate::model::MAX_MOTION_DOF];
                        positions[..dof].copy_from_slice(&o.positions[..dof]);
                        velocities[..dof].copy_from_slice(&o.velocities[..dof]);
                        let ws_min_depths_rev = o.ws_min_depths.as_ref().map(|(rev, sb)| {
                            let s = sb.as_slice();
                            if self.ws_eval_bufs.tracking_staged_ws.len() < s.len() {
                                self.ws_eval_bufs.tracking_staged_ws.resize(s.len(), 0.0);
                            }
                            self.ws_eval_bufs.tracking_staged_ws[..s.len()].copy_from_slice(s);
                            (*rev, s.len())
                        });
                        let ws_keepout_min_depths_rev = o.ws_keepout_min_depths.as_ref().map(|(rev, sb)| {
                            let s = sb.as_slice();
                            if self.ws_eval_bufs.tracking_staged_ws.len() < s.len() {
                                self.ws_eval_bufs.tracking_staged_ws.resize(s.len(), 0.0);
                            }
                            self.ws_eval_bufs.tracking_staged_ws[..s.len()].copy_from_slice(s);
                            (*rev, s.len())
                        });
                        crate::tracking::TrackingOutputInline {
                            positions,
                            velocities,
                            dof,
                            multiplier: o.multiplier,
                            withdrawn: o.withdrawn,
                            sweep_evals_used: o.sweep_evals_used,
                            ws_min_depths_rev,
                            ws_keepout_min_depths_rev,
                        }
                    })
                    .map_err(crate::tracking::TrackingRejectRt::from_tracking_reject)
                } else {
                    self.compute_position_lead_output_inline(
                        servo_dt,
                        true,
                        &active_limits,
                        &mut tick_sweep_budget,
                    )
                };
                match eval_res {
                    Ok(out) => {
                        self.scratch.fallback_limits = active_limits;
                        if self.check_static_load_tracking_output(&out.positions[..out.dof], true).is_err() {
                            // Tracking lead or ramp-out output would worsen static load above
                            // cap or under active static overload restriction: do not emit
                            // `out.positions`; halt worsening motion and emit a safe
                            // hold pose. Also cancel any deferred completion captured earlier
                            // on this tick (e.g. `StepStatus::Done` when `active_trajectory`
                            // was already retired) or pending from a prior tick so a refused
                            // release can never report an action as completed.
                            let deferred_this = deferred_done.take();
                            let deferred_prev = self.pending_deferred_done.take();
                            let had_deferred_done = deferred_this.is_some() || deferred_prev.is_some();
                            let extract_id = |d: DeferredActionDone| match d.target {
                                DeferredCompletionTarget::Action(id)
                                | DeferredCompletionTarget::MacroSub { action_id: id, .. }
                                | DeferredCompletionTarget::MacroFinish { action_id: id, .. } => Some(id),
                                DeferredCompletionTarget::ParkRelease(_)
                                | DeferredCompletionTarget::Anonymous => None,
                            };
                            let deferred_action_id = deferred_this
                                .and_then(extract_id)
                                .or_else(|| deferred_prev.and_then(extract_id));
                            let quintic_settle_id = self.quintic_settle.as_ref().map(|(id, _)| *id);
                            if let Some(action_id) = self
                                .active_trajectory
                                .as_ref()
                                .and_then(|a| a.action_id)
                                .or(deferred_action_id)
                                .or(quintic_settle_id)
                            {
                                self.abort_planned_motion_static_load_rt(Some(action_id));
                            } else if self.active_trajectory.is_some()
                                || had_deferred_done
                                || self.pending_normal_unload
                            {
                                self.abort_planned_motion_static_load_rt(None);
                            }
                            if self.servo_target.is_some() || self.servo_stream_active {
                                self.enter_servo_static_load_hold_rt();
                            }
                            // If nominal `commanded_positions` is worse than the last issued
                            // wire pose, stay on the last issued arm pose; otherwise keep the
                            // safe nominal pose.
                            let nominal_worse = self
                                .tracking
                                .last_issued_positions
                                .as_ref()
                                .is_some_and(|v| v.len() == self.commanded_positions.len())
                                && {
                                    let mut nom_buf = [0.0f32; crate::model::MAX_MOTION_DOF];
                                    let n = self.commanded_positions.len().min(nom_buf.len());
                                    nom_buf[..n].copy_from_slice(&self.commanded_positions[..n]);
                                    self.check_static_load_tracking_output(&nom_buf[..n], false).is_err()
                                };
                            if nominal_worse {
                                if let Some(prev) = self.tracking.last_issued_positions.as_deref() {
                                    let gripper_idx = self.config.gripper_index();
                                    for (i, (c, &p)) in self
                                        .commanded_positions
                                        .iter_mut()
                                        .zip(prev.iter())
                                        .enumerate()
                                    {
                                        if Some(i) != gripper_idx {
                                            *c = p;
                                        }
                                    }
                                }
                            }
                            copy_into(&mut self.target_positions, &self.commanded_positions);
                            self.commanded_velocities.fill(0.0);
                            self.commanded_accelerations.fill(0.0);
                            self.tracking.invalidate();
                            self.note_motion_limit(MotionLimitReason::Power, None);
                            let mut targets = std::mem::take(&mut self.scratch.targets);
                            targets.clear();
                            targets.extend(
                                self.commanded_positions
                                    .iter()
                                    .enumerate()
                                    .map(|(i, &p)| JointTarget {
                                        position: p,
                                        velocity: Some(0.0),
                                        torque: if gravity_output_enabled {
                                            self.gravity_torques_ramped.get(i).copied()
                                        } else {
                                            Some(0.0)
                                        },
                                        kp: None,
                                        kd: None,
                                    }),
                            );
                            self.scratch.targets = targets;
                            *tick_output = self.write_output_scratch(servo_dt);
                        } else {
                            let mut targets = std::mem::take(&mut self.scratch.targets);
                            targets.clear();
                            targets.extend(
                                out.positions[..out.dof]
                                    .iter()
                                    .zip(self.commanded_velocities.iter())
                                    .enumerate()
                                    .map(|(i, (&p, &v))| JointTarget {
                                        position: p,
                                        velocity: Some(v),
                                        torque: if gravity_output_enabled {
                                            self.gravity_torques_ramped.get(i).copied()
                                        } else {
                                            Some(0.0)
                                        },
                                        kp: None,
                                        kd: None,
                                    }),
                            );
                            self.scratch.targets = targets;
                            self.jog_rt.stream_output_attempted = candidate.is_none();
                            *tick_output = self.write_output_scratch(servo_dt);
                            match &*tick_output {
                                TickOutput::Complete { .. } => {
                                    let ws_slice = out
                                        .ws_min_depths_rev
                                        .map(|(rev, n)| (rev, &self.ws_eval_bufs.tracking_staged_ws[..n]));
                                    let keepout_slice = out
                                        .ws_keepout_min_depths_rev
                                        .map(|(rev, n)| (rev, &self.ws_eval_bufs.tracking_staged_ws[..n]));
                                    self.tracking.record_issued_and_nominal_inline(
                                        &out.positions[..out.dof],
                                        &out.velocities[..out.dof],
                                        &self.commanded_positions,
                                        servo_dt,
                                        ws_slice,
                                        keepout_slice,
                                    );
                                    if out.withdrawn {
                                        self.tracking.withdrawal_ticks += 1;
                                    }
                                    *allow_output_accepted = true;
                                }
                                TickOutput::Deferred { .. }
                                | TickOutput::Expired { .. }
                                | TickOutput::Error { .. }
                                | TickOutput::EstopInhibited { .. }
                                | TickOutput::LeaseFenced
                                | TickOutput::ActionDeadlineRefused { .. }
                                | TickOutput::None => {
                                    self.tracking.invalidate();
                                }
                            }
                        }
                    }
                    Err(reject) => {
                        let was_streaming = self.servo_target.is_some() || self.servo_stream_active;
                        // Rejection fallback: evaluated from the intact history and park
                        // state BEFORE the hold below invalidates them. Reuses preallocated
                        // `TrackingRuntime` spare buffers (0 RT allocs) and returns
                        // `active_limits` directly to `self.scratch.fallback_limits`.
                        let mut hold_buf = [0.0f32; crate::model::MAX_MOTION_DOF];
                        let hold_len = self.measured_hold_pose_into(&mut hold_buf);
                        let ramp = self.tracking.build_fallback_ramp(
                            &hold_buf[..hold_len],
                            self.pending_normal_unload,
                            &active_limits,
                        );
                        self.scratch.fallback_limits = active_limits;
                        let pending = self.tracking_fallback_compute_inline(ramp, servo_dt, &mut tick_sweep_budget);
                        match reject {
                            crate::tracking::TrackingRejectRt::Workspace(f) if was_streaming => {
                                self.enter_servo_keepout_hold_rt(f);
                            }
                            crate::tracking::TrackingRejectRt::Workspace(f)
                                if self.pending_normal_unload && self.watchdog_park.is_none() =>
                            {
                                self.enter_park_workspace_hold_rt(f);
                            }
                            crate::tracking::TrackingRejectRt::Workspace(f) => {
                                if !self.safety.deferred_logging() {
                                    tracing::warn!("Joint tracking output violated workspace ({} at {}): terminating motion", f.code(), f.phase);
                                }
                                self.hold_measured_pose();
                                self.drop_macro_run("failed", Some("WORKSPACE_VIOLATION"));
                                self.safety.latch(
                                    crate::safety::FaultKind::Other,
                                    crate::safety::FaultDetail::formatted(FaultCode::Other, |buf| {
                                        let _ = core::fmt::write(buf, format_args!("Joint tracking output rejected: {} ({})", f.code(), f.phase));
                                    }),
                                );
                            }
                            crate::tracking::TrackingRejectRt::JointLimit(msg) => {
                                if !self.safety.deferred_logging() {
                                    tracing::warn!(
                                        "Joint tracking output exceeded limits ({}): terminating motion",
                                        msg.as_str()
                                    );
                                }
                                self.hold_measured_pose();
                                self.drop_macro_run("failed", Some("JOINT_LIMIT"));
                                self.safety.latch(
                                    crate::safety::FaultKind::JointLimit,
                                    crate::safety::FaultDetail::formatted(FaultCode::JointLimit, |buf| {
                                        let _ = core::fmt::write(
                                            buf,
                                            format_args!("Joint tracking output rejected: {}", msg.as_str()),
                                        );
                                    }),
                                );
                            }
                        }
                        *tick_output = self.apply_tracking_fallback_step_inline(pending, gravity_output_enabled);
                    }
                }
                self.tracking.last_tick_sweep_evals =
                    MAX_KEEPOUT_EVALS_PER_TICK.saturating_sub(tick_sweep_budget);
            } else {
                if tracking_active {
                    let keep_fallback = self.tracking.holding_fallback_pose
                        && self.safety.state().is_stopped();
                    self.tracking.invalidate();
                    self.tracking.holding_fallback_pose = keep_fallback;
                }
                if self.driver.is_some() {
                    self.jog_rt.stream_output_attempted = candidate.is_none();
                    *tick_output = self.write_untracked_output(
                        feetech_schedule, candidate, servo_dt, gravity_output_enabled,
                    );
                    if matches!(*tick_output, TickOutput::Complete { .. }) {
                        *allow_output_accepted = true;
                    }
                } else {
                    self.jog_rt.stream_output_attempted = candidate.is_none();
                    *driverless_accepted = true;
                }
            }
        } else {
            self.tracking.invalidate();
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.shadow_tap_tick_output(tick_output);
    }
}
