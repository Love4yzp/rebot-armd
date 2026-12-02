//! Trajectory, servo streaming, and braking reference-step stage of `tick_control_inner`.

#[allow(unused_imports)]
use super::super::*;
use super::RefStep;
use crate::trajectory::TrajectoryPoint;

pub(in crate::supervisor) mod accepted_step;

enum Stepped {
    Quintic(bool, f32),
    Action(StepOut),
    Arm(StepOut),
    Replay(StepOut, &'static str, f64),
}

type GripperLearning = (Option<u64>, crate::gripper_baseline::MoveRecord, f64, f32);

impl SupervisorInner {
    pub(in crate::supervisor) fn tick_step_reference(
        &mut self,
        servo_dt: f64,
        dt: f64,
        driver_feedback_ok: bool,
        deferred_done: &mut Option<DeferredActionDone>,
    ) -> RefStep {

        // 3. Step trajectory if active, or step servo target
        if self.active_trajectory.is_none() && !self.pending_normal_unload { self.gripper_motion_hold = None; }
        if !self.pending_normal_unload { self.park_gripper_contact = false; self.park_release = None; }
        if self.pending_normal_unload {
            self.last_heartbeat = Instant::now();
        }
        // Action: the gripper reference (its own stall handling); Arm / Replay / Quintic move
        // J7 as part of a whole-arm reference and pass the J7 stall freeze.
        // Quintic: the sample is in `point_buf` (the scratch's, no allocation)
        let mut point_buf = std::mem::take(&mut self.scratch.point);
        // the scratch's step output: Path / Gripper / Replay steps write into its vectors
        let mut step_buf = std::mem::take(&mut self.scratch.step_out);
        let time_scale = self.motion_time_scale();
        let feedback_fresh = self.driver.is_none() || driver_feedback_ok;
        let mut approach_started: Option<u64> = None;
        // A planned motion's caps outlive its reference: kept from the tick it finishes
        // until it has settled (cleared after the output below).
        let tracking_enabled = self.config.joint_tracking.as_ref().is_some_and(|jt| jt.enabled);
        let caps_before_step = if tracking_enabled {
            self.active_trajectory.as_ref().and_then(|a| a.motion_limits.clone())
        } else {
            None
        };
        let vel_caps_before_step = if tracking_enabled {
            self.active_trajectory.as_ref().and_then(|a| a.motion_vel_caps)
        } else {
            None
        };
        // a gripper action that ended since the last tick without reporting done (lease loss,
        // fault, cancel), or one still installed while the arm is stopped: hold the measured jaw;
        // one that reported done short of its command (stopped on something) and is not holding
        // an object: the same, so the leading command does not keep pressing
        let grip_active = self.gripper_reference_active();
        if self.macro_run.as_ref().is_some_and(|m| m.j7_intent_only) && !grip_active {
            self.j7_admitted_stamp = None;
        }
        let lead = self.config.gripper_index()
            .and_then(|g| Some((self.commanded_positions.get(g)? - self.measured_positions.get(g)?).abs()))
            .filter(|l| l.is_finite()).unwrap_or(0.0);
        let ended = self.gripper_ref_prev && !grip_active;
        if ((ended && !self.gripper_ref_done)
            || (ended && !self.gripper_ref_holding && lead > GRIPPER_END_LEAD_RAD)
            || (grip_active && !self.safety.state().is_operational()))
            && (!self.e_stop_latched.load(Ordering::SeqCst) || feedback_fresh)
        {
            self.hold_gripper_at_measured();
        }
        self.gripper_ref_prev = grip_active;
        self.gripper_ref_done = false;
        self.gripper_ref_holding = false;
        let j7 = self.reference_j7_gate();
        let stepped = self.sample_timed_reference(servo_dt, dt, time_scale, feedback_fresh, j7, false, &mut point_buf, &mut step_buf);
        let grip_learned = self.take_reference_gripper_effects(!j7.stale);
        if let Some(active) = self.active_trajectory.as_mut() {
            if active.first_leg_ended() && active.start_then() { approach_started = active.action_id; }
        }
        self.publish_reference_gripper_learning(grip_learned);
        let reference_stepped = self.apply_timed_reference(stepped, approach_started, &mut point_buf, false, deferred_done);
        self.scratch.point = point_buf;
        if self.macro_run.as_ref().is_some_and(|m| m.j7_intent_only) && !self.gripper_reference_active() {
            self.j7_admitted_stamp = None;
        }
        // not stepped (no Path / Gripper / Replay reference): the buffer goes back unused
        if self.scratch.step_out.positions.capacity() < step_buf.positions.capacity() { self.scratch.step_out = step_buf; }
        if let Some(caps) = caps_before_step {
            if self.active_trajectory.is_none() {
                self.tracking.retained_motion_limits = Some(caps);
            }
        }
        if let Some(vcaps) = vel_caps_before_step {
            if self.active_trajectory.is_none() {
                self.tracking.retained_motion_vel_caps = Some(vcaps);
            }
        }

        self.tick_step_streaming(servo_dt, time_scale, reference_stepped, j7.stale, j7.freeze_pos)
    }

    fn reference_j7_gate(&self) -> J7PosForceGate {
        let stale = self.is_pos_force_j7_stale();
        let freeze_pos = stale.then(|| self.pos_force_j7_freeze_position()).flatten();
        J7PosForceGate { stale, freeze_pos }
    }

    #[allow(clippy::too_many_arguments)]
    fn sample_timed_reference(
        &mut self,
        servo_dt: f64,
        dt: f64,
        time_scale: f64,
        feedback_fresh: bool,
        j7: J7PosForceGate,
        owner_contact: bool,
        point_buf: &mut TrajectoryPoint,
        step_buf: &mut StepOut,
    ) -> Option<(Option<u64>, Stepped)> {
        let (torque_feedback, load_feedback) = if self.driver.is_some() {
            (self.driver_has_torque_feedback, self.driver_has_load_feedback)
        } else {
            (true, false) // Default in simulation / without physical driver
        };
        let J7PosForceGate { stale: j7_pf_stale_before_step, freeze_pos: j7_pf_freeze_pos } = j7;
        let last_action_progress = self.last_action.as_ref().map_or(0.0, |a| a.progress);
        let cap_k = self.gripper_cap_ramp.map(|r| r.k_est);
        self.active_trajectory.as_mut().map(|active| {
            let ctx = StepCtx {
                dt: servo_dt,
                time_scale,
                measured: &self.measured_positions,
                measured_velocities: &self.measured_velocities,
                commanded: &self.commanded_positions,
                commanded_velocities: &self.commanded_velocities,
                torques: &self.torques,
                loads: &self.loads,
                feedback_fresh,
                torque_feedback,
                load_feedback,
                gripper_stalled: self.gripper_stalled,
                gripper_stall_sign: self.gripper_stall_sign,
                gripper_force_capped: self.gripper_stalled && self.gripper_force_capped,
            };
            let out = match &mut active.reference {
                Reference::Quintic(traj) => {
                    // power governor: the reference advances at dt x scale (velocities scaled with it)
                    traj.step_into(dt * time_scale, point_buf);
                    if time_scale < 1.0 { for v in point_buf.velocities.iter_mut() { *v *= time_scale as f32; } }
                    Stepped::Quintic(traj.is_finished(), (traj.elapsed / traj.duration).min(1.0) as f32)
                }
                Reference::Path(path) => { path.step_into(&ctx, step_buf); Stepped::Arm(std::mem::take(step_buf)) }
                Reference::Gripper(grip) => {
                    if j7_pf_stale_before_step {
                        let g = grip.gripper_index;
                        step_buf.positions.clear();
                        step_buf.positions.extend_from_slice(&self.commanded_positions);
                        step_buf.velocities.clear();
                        step_buf.velocities.resize(self.commanded_velocities.len(), 0.0);
                        if let Some(fp) = j7_pf_freeze_pos {
                            if g < step_buf.positions.len() {
                                step_buf.positions[g] = fp;
                            }
                        }
                        step_buf.progress = last_action_progress;
                        step_buf.clear_gripper_stall = false;
                        step_buf.status = StepStatus::Failed {
                            code: "J7_FEEDBACK_STALE",
                            message: crate::motion::StepErrorText::new(
                                "Gripper (J7) position-force feedback became stale (> 100 ms)",
                            ),
                        };
                        Stepped::Action(std::mem::take(step_buf))
                    } else {
                        grip.set_cap_stiffness(cap_k);
                        if owner_contact {
                            grip.step_with_owner_contact(&ctx, step_buf);
                        } else {
                            grip.step_into(&ctx, step_buf);
                        }
                        Stepped::Action(std::mem::take(step_buf))
                    }
                }
                Reference::Replay(replay) => {
                    if let Some(g) = replay.gripper_idx.filter(|_| j7_pf_stale_before_step && replay.gripper) {
                        step_buf.positions.clear();
                        step_buf.positions.extend_from_slice(&self.commanded_positions);
                        step_buf.velocities.clear();
                        step_buf.velocities.resize(self.commanded_velocities.len(), 0.0);
                        if let Some(fp) = j7_pf_freeze_pos {
                            if g < step_buf.positions.len() {
                                step_buf.positions[g] = fp;
                            }
                        }
                        step_buf.progress = last_action_progress;
                        step_buf.clear_gripper_stall = false;
                        step_buf.status = StepStatus::Failed {
                            code: "J7_FEEDBACK_STALE",
                            message: crate::motion::StepErrorText::new(
                                "Gripper (J7) position-force feedback became stale (> 100 ms)",
                            ),
                        };
                        Stepped::Replay(std::mem::take(step_buf), replay.phase_name(), replay.t_s())
                    } else {
                        replay.step_into(&ctx, step_buf);
                        Stepped::Replay(std::mem::take(step_buf), replay.phase_name(), replay.t_s())
                    }
                }
            };
            // same-side approach: progress over both legs; the first leg's end starts the short
            // segment (src/backlash.rs)
            let out = match (active.span.is_some(), out) {
                (true, Stepped::Quintic(f, g)) => Stepped::Quintic(f, active.overall_progress(g)),
                (true, Stepped::Arm(mut o)) => { o.progress = active.overall_progress(o.progress); Stepped::Arm(o) }
                (_, o) => o,
            };
            (active.action_id, out)
        })
    }

    fn take_reference_gripper_effects(&mut self, sampled: bool) -> Option<GripperLearning> {
        let active = self.active_trajectory.as_mut()?;
        let Reference::Gripper(grip) = &mut active.reference else { return None };
        if self.config.gripper_index() == Some(grip.gripper_index) {
            self.gripper_hold_vel_ceiling = Some(grip.wire_velocity_ceiling());
        }
        if !sampled { return None; }
        self.gripper_last_contact = grip.last_contact.or(self.gripper_last_contact);
        grip.take_learning().map(|record| {
            let measured = self.measured_positions.get(grip.gripper_index).copied().unwrap_or(f32::NAN);
            (active.action_id, record, grip.planned_speed, measured)
        })
    }

    fn publish_reference_gripper_learning(&mut self, learned: Option<GripperLearning>) {
        if let Some((action_id, rec, speed, measured)) = learned {
            if rec.calibration && self.rt_executor_owned {
                self.record_executor_calibration_stroke(action_id, rec, speed, measured);
            } else if let Some(cal) = self.gripper_calibration.as_mut().filter(|c| Some(c.id) == action_id) {
                // a calibration stroke: checked and learned by its orchestrator (capacity reserved)
                if cal.records.len() < cal.records.capacity() { cal.records.push(rec); }
            } else if self.gripper_baseline_pending.len() < self.gripper_baseline_pending.capacity().min(GRIPPER_BASELINE_PENDING_MAX) {
                // learned off the tick (gripper_calib::spawn_baseline_persister); capacity is reserved
                self.gripper_baseline_pending.push(rec);
            } else if self.rt_executor_owned {
                self.recycle_or_retire_move_samples(rec.samples);
            }
        }
    }

    fn apply_timed_reference(
        &mut self,
        stepped: Option<(Option<u64>, Stepped)>,
        approach_started: Option<u64>,
        point_buf: &mut TrajectoryPoint,
        accepted: bool,
        deferred_done: &mut Option<DeferredActionDone>,
    ) -> bool {
        let mut reference_stepped = false;
        if let Some(id) = approach_started {
            // macro actions (grasp, place) already have a phase `approach`: theirs is `final_approach`
            if self.macro_run.as_ref().is_some_and(|m| m.id == id) {
                let progress = self.last_action.as_ref().map_or(0.0, |a| a.progress);
                self.set_action_phase(id, "final_approach", progress, None, None);
            } else if let Some(a) = self.last_action.as_mut().filter(|a| a.id == id && a.is_running()) {
                a.phase = Some("approach".into());
            }
        }
        match stepped {
            None => {}
            Some((action_id, Stepped::Action(out))) => {
                reference_stepped = true;
                self.servo_stream_active = false;
                if let StepStatus::Done { holding, .. } = &out.status {
                    self.gripper_ref_done = true;
                    self.gripper_ref_holding = *holding == Some(true);
                }
                *deferred_done = self.apply_action_step(action_id, out);
            }
            Some((action_id, Stepped::Arm(mut out))) => {
                reference_stepped = true;
                self.servo_stream_active = false;
                if !accepted { self.gripper_hold_filter(&mut out.positions, &mut out.velocities); }
                if !accepted && self.check_static_load_admission_commit(&out.positions).is_err() {
                    self.scratch.step_out.positions = out.positions;
                    self.scratch.step_out.velocities = out.velocities;
                    self.abort_planned_motion_static_load_rt(action_id);
                } else {
                    *deferred_done = self.apply_action_step(action_id, out);
                }
            }
            Some((action_id, Stepped::Replay(mut out, phase, t_s))) => {
                reference_stepped = true;
                self.servo_stream_active = false;
                if !accepted { self.gripper_hold_filter(&mut out.positions, &mut out.velocities); }
                if !accepted && self.check_static_load_admission_commit(&out.positions).is_err() {
                    self.scratch.step_out.positions = out.positions;
                    self.scratch.step_out.velocities = out.velocities;
                    self.abort_planned_motion_static_load_rt(action_id);
                } else {
                    if let (Some(id), Some(a)) = (action_id, self.last_action.as_mut()) {
                        if a.id == id && a.is_running() {
                            a.phase = Some(phase.into());
                            a.t_s = Some(t_s as f32);
                        }
                    }
                    *deferred_done = self.apply_action_step(action_id, out);
                }
            }
            Some((action_id, Stepped::Quintic(finished, progress))) => {
                reference_stepped = true;
                self.servo_stream_active = false;
                if !accepted { self.gripper_hold_filter(&mut point_buf.positions, &mut point_buf.velocities); }
                if !accepted && self.check_static_load_admission_commit(&point_buf.positions).is_err() {
                    self.abort_planned_motion_static_load_rt(action_id);
                } else {
                    // swap: the previous command's memory goes back to the scratch
                    std::mem::swap(&mut self.commanded_positions, &mut point_buf.positions);
                    std::mem::swap(&mut self.commanded_velocities, &mut point_buf.velocities);
                    let macro_sub = self.macro_run.as_ref().is_some_and(|m| Some(m.id) == action_id);
                    if let (Some(id), Some(a)) = (action_id, self.last_action.as_mut()) {
                        if a.id == id && a.is_running() && !macro_sub { a.progress = progress; }
                    }
                    if finished && approach_started.is_none() {
                        self.replace_active_trajectory(None);
                        self.commanded_velocities.fill(0.0);
                        if !self.pending_normal_unload {
                            self.safety.mark_motion_finished();
                            if let Some(id) = action_id { self.quintic_settle = Some((id, Settle::default())); }
                        }
                    }
                }
            }
        }

        reference_stepped
    }
    fn tick_step_streaming(
        &mut self,
        servo_dt: f64,
        time_scale: f64,
        mut reference_stepped: bool,
        j7_pf_stale_before_step: bool,
        j7_pf_freeze_pos: Option<f32>,
    ) -> RefStep {
        // Step-5 owner output-boundary revocation recheck (Linearization 2): if `PolicyAuthorization`
        // was bumped after Step 4 consumption or mid-tick before servo stepping, brake immediately
        // so zero policy-derived motion is emitted.
        #[cfg(feature = "policy-runtime")]
        self.recheck_live_policy_authorization_rt();

        #[cfg(not(target_arch = "wasm32"))]
        if self.gripper_stream_jog_armed != 0
            && self.gripper_stream_jog_armed != self.core.hub().jog_fence().current()
        {
            self.release_tagged_jaw();
        }

        // 3.1 Servo streaming (park release / unload settle runs AFTER output acceptance below
        //     so park never advances or cuts torque on a deferred or rejected release).
        if !(self.pending_normal_unload && self.active_trajectory.is_none()) && self.servo_target.is_some() {
            if j7_pf_stale_before_step {
                if let Some(g) = self.config.gripper_index() {
                    if let Some(fp) = j7_pf_freeze_pos {
                        if let Some(st) = self.servo_target.as_mut().filter(|s| s.len() > g) {
                            st[g] = fp;
                        }
                        if g < self.target_positions.len() {
                            self.target_positions[g] = fp;
                        }
                    }
                    self.clear_gripper_stream_target();
                }
            }
            // the target, copied into the scratch (the stream may replace it meanwhile)
            let mut target_buf = std::mem::take(&mut self.scratch.servo_target);
            copy_into(&mut target_buf, self.servo_target.as_deref().unwrap_or(&[]));
            let target = &target_buf;
            // Check jog fence release rule and continuous motion frame timeout:
            // Keep a jog-tagged target only while `jog_armed == jog_gen`; otherwise release
            // immediately into controlled deceleration (preserving the original cause).
            // If > 200ms without a new pose frame (or past the capped jog inactivity deadline),
            // clear servo_target to begin controlled smooth deceleration and advance `jog_gen`.
            #[cfg(not(target_arch = "wasm32"))]
            let jog_ended = self.servo_target_jog_armed != 0
                && self.servo_target_jog_armed != self.core.hub().jog_fence().current();
            #[cfg(target_arch = "wasm32")]
            let jog_ended = false;
            let timed_out = self.servo_target_inactivity_deadline.map_or_else(
                || self.last_motion_frame.elapsed() > self.motion_frame_timeout,
                |deadline| Instant::now() > deadline,
            );
            if jog_ended {
                self.release_servo_target();
                self.servo_settled_ticks.fill(0);
            } else if timed_out {
                self.release_servo_target();
                self.servo_settled_ticks.fill(0);
                #[cfg(not(target_arch = "wasm32"))]
                self.core.hub().jog_fence().advance(crate::rt_core::jog_fence::JogCauseCode::MotionTimeout);
                if self.rt_executor_owned {
                    self.fail_live_policy_from_control_static(
                        "TARGET_TIMEOUT",
                        "No policy target within motion frame timeout; the control loop dropped the target",
                    );
                } else {
                    self.fail_live_policy_from_control("TARGET_TIMEOUT",
                        format!("No policy target for {} ms; the control loop dropped the target", self.motion_frame_timeout.as_millis()));
                }
            } else {
                // Check if any target joint has instantaneous jump > 0.35 rad relative to commanded_positions
                // The 7-DOF gripper is exempt: its far targets are expected (POS_VEL needs a
                // lead to reach speed) and the per-joint servo step below still bounds its
                // velocity and acceleration.
                let gripper_idx = self.config.gripper_index();
                let has_dirty_jump = target.iter().enumerate().any(|(i, &tgt)| {
                    if Some(i) == gripper_idx {
                        false
                    } else if i < self.commanded_positions.len() {
                        let jump = (tgt - self.commanded_positions[i]).abs();
                        jump > 0.35
                    } else {
                        false
                    }
                });

                if has_dirty_jump {
                    if !self.rt_executor_owned {
                        tracing::warn!(
                            "Discarding dirty servo target frame: instantaneous jump exceeds 0.35 rad relative to commanded_positions"
                        );
                    }
                    self.release_servo_target();
                    self.servo_settled_ticks.fill(0);
                    #[cfg(not(target_arch = "wasm32"))]
                    self.core.hub().jog_fence().advance(crate::rt_core::jog_fence::JogCauseCode::DirtyJump);
                    if self.rt_executor_owned {
                        self.fail_live_policy_from_control_static(
                            "SERVO_TARGET_DISCARDED",
                            "The control loop discarded the policy target: it leads the commanded position by more than 0.35 rad",
                        );
                    } else {
                        self.fail_live_policy_from_control("SERVO_TARGET_DISCARDED",
                            "The control loop discarded the policy target: it leads the commanded position by more than 0.35 rad".into());
                    }
                } else {
                    reference_stepped = true;
                    if let Some(g) = gripper_idx {
                        if target.get(g).is_some_and(|&tgt| (tgt - self.commanded_positions[g]).abs() > 1e-4) {
                            self.gripper_hold_vel_ceiling = None;
                        }
                    }
                    let mut reached_flags = std::mem::take(&mut self.scratch.reached);
                    fill_n(&mut reached_flags, false, self.config.dof);
                    let mut next_positions = std::mem::take(&mut self.scratch.next_positions);
                    let mut next_velocities = std::mem::take(&mut self.scratch.next_velocities);
                    copy_into(&mut next_positions, &self.commanded_positions);
                    copy_into(&mut next_velocities, &self.commanded_velocities);
                    let mut infeasible = None;
                    // Speed cap: joint limits capped by servo_max_velocity. Lead cap: in the direction
                    // of travel the stepper target stays within servo_max_lead_rad of the measured
                    // position (torque on, fresh feedback), so the tracking error stays below the bound
                    // whatever the client sends.
                    let mut step_limits = std::mem::take(&mut self.scratch.step_limits);
                    self.servo_limits_into(&mut step_limits);
                    // power governor: scale the velocity cap, never below what the joint can brake
                    // to in this tick (the stepper stays feasible); acceleration unchanged
                    if time_scale < 1.0 {
                        for (i, l) in step_limits.iter_mut().enumerate() {
                            if Some(i) == gripper_idx { continue; }
                            let brake = self.commanded_velocities.get(i).map_or(0.0, |v| v.abs()) - 0.9 * l.max_acceleration * servo_dt as f32;
                            l.max_velocity = (l.max_velocity * time_scale as f32).max(brake).max(1e-3);
                        }
                    }
                    let lead = self.config.servo_max_lead_rad;
                    let lead_gate = self.driver.is_some() && self.is_torqued
                        && self.hardware_feedback_fresh(Duration::from_millis(100));
                    let mut lead_capped = std::mem::take(&mut self.scratch.lead_capped);
                    fill_n(&mut lead_capped, false, self.config.dof);
                    let (mut lead_hit, mut speed_hit, mut limit_hit) = (None::<(usize, f32)>, None, None);
                    for (i, &tgt) in target.iter().enumerate() {
                        if i < self.config.dof {
                            let limit = &step_limits[i];
                            let clamped_tgt = tgt.clamp(limit.min_position, limit.max_position);
                            let mut actual_tgt = if Some(i) == gripper_idx && self.gripper_stalled {
                                self.commanded_positions.get(i).copied().unwrap_or(clamped_tgt)
                            } else {
                                clamped_tgt
                            };
                            let meas = self.measured_positions[i];
                            if lead_gate && Some(i) != gripper_idx && meas.is_finite() {
                                let q = next_positions[i];
                                if actual_tgt > q && actual_tgt > meas + lead {
                                    actual_tgt = meas + lead;
                                    lead_capped[i] = true;
                                } else if actual_tgt < q && actual_tgt < meas - lead {
                                    actual_tgt = meas - lead;
                                    lead_capped[i] = true;
                                }
                            }
                            let step = Self::bounded_servo_step_with_jerk(
                                next_positions[i],
                                actual_tgt,
                                next_velocities[i],
                                servo_dt,
                                limit,
                                self.commanded_accelerations[i],
                                self.config.max_jerk,
                            );
                            let Some((q_next, v_next, reached)) = step else {
                                infeasible = Some(i);
                                break;
                            };
                            // The lead cap shapes this tick only when the unclamped target would
                            // step differently (otherwise the speed cap or the limits bind).
                            let lead_shaping = lead_capped[i] && Self::bounded_servo_step_with_jerk(
                                next_positions[i], clamped_tgt, next_velocities[i], servo_dt, limit,
                                self.commanded_accelerations[i], self.config.max_jerk,
                            ).is_none_or(|(_, v_raw, _)| (v_raw - v_next).abs() > 1.0e-4);
                            next_positions[i] = q_next;
                            next_velocities[i] = v_next;
                            // a lead-capped joint has not reached the client's target
                            reached_flags[i] = reached && !lead_capped[i];
                            let raw = &self.config.limits[i];
                            let excess = (clamped_tgt - actual_tgt).abs();
                            if lead_shaping && lead_hit.is_none_or(|(_, e)| excess > e) {
                                lead_hit = Some((i, excess));
                            } else if !lead_shaping && speed_hit.is_none()
                                && limit.max_velocity < raw.max_velocity
                                && v_next.abs() >= limit.max_velocity - 1.0e-3 {
                                speed_hit = Some(i);
                            }
                            if Some(i) != gripper_idx && limit_hit.is_none()
                                && ((clamped_tgt >= raw.max_position - 1.0e-3 && q_next >= raw.max_position - 5.0e-3)
                                    || (clamped_tgt <= raw.min_position + 1.0e-3 && q_next <= raw.min_position + 5.0e-3)) {
                                limit_hit = Some(i);
                            }
                        }
                    }
                    if let Some(i) = limit_hit { self.note_motion_limit(MotionLimitReason::JointLimit, Some(i)); }
                    if let Some((i, _)) = lead_hit { self.note_motion_limit(MotionLimitReason::Lead, Some(i)); }
                    else if let Some(i) = speed_hit { self.note_motion_limit(MotionLimitReason::Speed, Some(i)); }
                    // Lead-capped without measured progress for the persistence time: blocked.
                    let persistence = Duration::from_millis(self.config.following_error.persistence_ms);
                    let mut blocked = None;
                    for (i, &capped) in lead_capped.iter().enumerate() {
                        let meas = self.measured_positions[i];
                        self.servo_lead_stall[i] = match (capped, self.servo_lead_stall[i]) {
                            (false, _) => None,
                            (true, Some((t0, m0))) if (meas - m0).abs() <= SERVO_BLOCKED_PROGRESS_RAD => {
                                if t0.elapsed() >= persistence && blocked.is_none() { blocked = Some(i); }
                                Some((t0, m0))
                            }
                            (true, _) => Some((Instant::now(), meas)),
                        };
                    }
                    if let Some(i) = infeasible {
                        self.latch_servo_fault(i);
                    } else if let Some(i) = blocked {
                        self.enter_servo_blocked_hold(i, "no progress at the lead cap");
                    } else {
                        match self.servo_step_workspace_rt(&next_positions, "servo_step") {
                            Err(f) => self.enter_servo_keepout_hold_rt(f),
                            Ok(pending_ws) => {
                                if self.check_static_load_admission_commit(&next_positions).is_err() {
                                    self.enter_servo_static_load_hold_rt();
                                } else {
                                    if let Some(n) = pending_ws {
                                        self.commit_servo_ws_min_depths_rt(n);
                                    }
                                    // swap: the previous command's memory goes back to the scratch
                                    std::mem::swap(&mut self.commanded_positions, &mut next_positions);
                                    std::mem::swap(&mut self.commanded_velocities, &mut next_velocities);
                                    copy_into(&mut self.target_positions, &self.commanded_positions);

                                    if self.servo_target_jog_armed != 0 {
                                        let driven_reached = reached_flags[..self.config.dof].iter().all(|&r| r);
                                        self.jog_echo = Some(crate::model::JogEcho {
                                            lease_generation: self.servo_target_jog_lease_gen,
                                            armed: self.servo_target_jog_armed,
                                            driven_seq: self.servo_target_jog_seq,
                                            driven_reached,
                                        });
                                    }

                                    // Update hysteresis counter for each axis: if reached, increment; if not reached, reset to 0
                                    for i in 0..self.config.dof {
                                        if reached_flags[i] {
                                            self.servo_settled_ticks[i] = self.servo_settled_ticks[i].saturating_add(1);
                                        } else {
                                            self.servo_settled_ticks[i] = 0;
                                        }
                                    }

                                    // If all axes have servo_settled_ticks[i] >= 2, mark motion finished
                                    if !self.scheduled_feetech() && self.servo_settled_ticks.iter().all(|&ticks| ticks >= 2) {
                                        self.finish_servo_reference();
                                    }
                                }
                            }
                        }
                    }
                    self.scratch.reached = reached_flags;
                    self.scratch.next_positions = next_positions;
                    self.scratch.next_velocities = next_velocities;
                    self.scratch.step_limits = step_limits;
                    self.scratch.lead_capped = lead_capped;
                }
            }
            self.scratch.servo_target = target_buf;
        }

        if !reference_stepped
            && self.servo_target.is_none()
            && self.active_trajectory.is_none()
            && !self.pending_normal_unload
            && self.gravity_comp.is_none()
            && !self.tracking.recovery_suspended
            && self.tracking.fallback_ramp.is_none()
            && !self.safety.state().is_stopped()
        {
            // A stale/dropped target requests zero velocity. The same feasible
            // interval governs braking, with no small-velocity truncation.
            let mut next_positions = std::mem::take(&mut self.scratch.next_positions);
            let mut next_velocities = std::mem::take(&mut self.scratch.next_velocities);
            copy_into(&mut next_positions, &self.commanded_positions);
            copy_into(&mut next_velocities, &self.commanded_velocities);
            let mut infeasible = None;
            // braking a stream: same limits as streaming (`config.limits`)
            for i in 0..self.config.dof {
                let step = Self::bounded_servo_step_with_jerk(
                    self.commanded_positions[i],
                    self.commanded_positions[i],
                    self.commanded_velocities[i],
                    servo_dt,
                    &self.config.limits[i],
                    self.commanded_accelerations[i],
                    self.config.max_jerk,
                );
                let Some((q_next, v_next, _)) = step else {
                    infeasible = Some(i);
                    break;
                };
                next_positions[i] = q_next;
                next_velocities[i] = v_next;
            }
            let braking = self.commanded_velocities.iter().any(|&v| v != 0.0);
            if let Some(i) = infeasible {
                self.latch_servo_fault(i);
            } else {
                let ws_res = if braking {
                    self.servo_step_workspace_rt(&next_positions, "braking")
                } else {
                    Ok(None)
                };
                match ws_res {
                    Err(f) => self.enter_servo_keepout_hold_rt(f),
                    Ok(pending_ws) => {
                        if braking && self.check_static_load_admission_commit(&next_positions).is_err() {
                            self.enter_servo_static_load_hold_rt();
                        } else {
                            if let Some(n) = pending_ws {
                                self.commit_servo_ws_min_depths_rt(n);
                            }
                            // swap: the previous command's memory goes back to the scratch
                            std::mem::swap(&mut self.commanded_positions, &mut next_positions);
                            std::mem::swap(&mut self.commanded_velocities, &mut next_velocities);
                            copy_into(&mut self.target_positions, &self.commanded_positions);
                            if self.commanded_velocities.iter().all(|&v| v == 0.0) {
                                self.safety.mark_motion_finished();
                                self.clear_servo_ws_min_depths_rt();
                                let keep_stream = self.config.joint_tracking.as_ref().is_some_and(|jt| jt.enabled)
                                    && (braking
                                        || self.tracking.has_residual_lead(
                                            &self.commanded_positions,
                                            &self.config.arm_joints(),
                                        ));
                                if !keep_stream {
                                    self.servo_stream_active = false;
                                }
                            }
                        }
                    }
                }
            }
            self.scratch.next_positions = next_positions;
            self.scratch.next_velocities = next_velocities;
        }

        self.gripper_lead_cap();
        for i in 0..self.config.dof {
            self.commanded_accelerations[i] = if self.safety.state().is_stopped() { 0.0 }
                else { (self.commanded_velocities[i] - self.scratch.before_velocities[i]) / servo_dt as f32 };
        }
        copy_into(&mut self.last_commanded_velocities, &self.commanded_velocities);
        RefStep {
            reference_stepped,
            time_scale,
        }
    }
    fn finish_servo_reference(&mut self) {
        self.release_servo_arm_target();
        self.safety.mark_motion_finished();
        if self.commanded_velocities.iter().all(|&v| v == 0.0) {
            self.clear_servo_ws_min_depths_rt();
            let keep_stream = self.config.joint_tracking.as_ref().is_some_and(|jt| jt.enabled)
                && self.tracking.has_residual_lead(
                    &self.commanded_positions,
                    &self.config.arm_joints(),
                );
            if !keep_stream {
                self.servo_stream_active = false;
            }
        }
    }

}

#[cfg(test)]
mod jog_settled_gripper {
    use super::*;

    #[test]
    fn settled_tagged_arm_keeps_gripper_regulation_until_model_change() {
        let mut inner = SupervisorInner::new(crate::model::ArmConfig::rebot_dm());
        inner.tick(0.02);
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
        inner.rt_executor_owned = true;
        inner.bump_motion_config_revision();

        let g = inner.config.gripper_index().unwrap();
        let jaw = inner.commanded_positions[g];
        let gp = inner.config.gripper_policy.as_mut().unwrap();
        gp.max_close_torque_nm = Some(0.5);
        let dir = (gp.closed_rad - gp.open_rad).signum();
        let lease = inner.acquire_lease("jog-settle").unwrap();
        inner.gripper_stream_lease = Some(lease);
        inner.gripper_stream_target = Some(jaw + 0.2 * dir);
        inner.gripper_stalled = true;
        inner.gripper_force_capped = true;
        inner.gripper_stall_sign = dir;
        inner.gripper_cap_ramp = Some(crate::motion::CapRamp::from_trip(0.7, 0.1));
        inner.last_motion_frame = Instant::now();
        let positions = inner.commanded_positions.clone();
        inner.set_servo_target(&positions, inner.active_kin_hash);

        inner.finish_servo_reference();
        assert!(inner.servo_target.is_none());
        assert_eq!(inner.servo_target_kin_hash, 0);
        assert_eq!(inner.gripper_stream_kin_hash, inner.active_kin_hash);
        assert_eq!(inner.gripper_cap_ramp.unwrap().trips, 1);
        inner.tick_gripper_stall(0.02);
        let regulated = inner.commanded_positions[g];
        assert!((regulated - jaw) * dir > 0.0, "force-cap ramp stopped on settle");

        inner.config.servo_max_lead_rad += 0.015625;
        inner.bump_motion_config_revision();
        inner.fence_stale_model_target();
        assert!(inner.gripper_stream_target.is_none());
        assert_eq!(inner.gripper_cap_ramp.unwrap().trips, 1);
        assert_eq!(inner.gripper_stream_kin_hash, 0);
        assert_eq!(inner.target_positions[g], regulated);
        inner.tick_gripper_stall(0.02);
        assert_eq!(inner.commanded_positions[g], regulated);
    }
}
