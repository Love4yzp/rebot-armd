//! Owner-side transaction for one scheduled Feetech trajectory increment.

use super::*;
use crate::driver::rt_contract::ReleaseSchedule;
use crate::motion::{GripperStepState, PathStepState};
use crate::replay::accepted_step_state::ReplayStepState;

pub(in crate::supervisor) const SERVED_INTERVAL: f64 = 0.040;

pub(in crate::supervisor) struct MotionBaseline {
    positions: [f32; crate::model::MAX_MOTION_DOF],
    velocities: [f32; crate::model::MAX_MOTION_DOF],
    settled_ticks: [u32; crate::model::MAX_MOTION_DOF],
    echo: Option<crate::model::JogEcho>,
}

impl MotionBaseline {
    fn from_owner(owner: &SupervisorInner) -> Self {
        let mut baseline = Self {
            positions: [0.0; crate::model::MAX_MOTION_DOF],
            velocities: [0.0; crate::model::MAX_MOTION_DOF],
            settled_ticks: [0; crate::model::MAX_MOTION_DOF],
            echo: owner.jog_rt.echo,
        };
        let n = owner.config.dof;
        baseline.positions[..n].copy_from_slice(&owner.commanded_positions);
        baseline.velocities[..n].copy_from_slice(&owner.commanded_velocities);
        let sn = n.min(owner.servo_settled_ticks.len());
        baseline.settled_ticks[..sn].copy_from_slice(&owner.servo_settled_ticks[..sn]);
        baseline
    }
}

#[allow(clippy::large_enum_variant)] // The checkpoints are bounded inline; the owner never boxes them.
enum Cursor {
    Quintic(f64),
    Path(PathStepState),
    Replay(ReplayStepState),
    Gripper(GripperStepState),
}

impl Cursor {
    fn capture(reference: &Reference) -> Option<Self> {
        Some(match reference {
            Reference::Quintic(traj) => Self::Quintic(traj.elapsed),
            Reference::Path(traj) => Self::Path(traj.step_state()),
            Reference::Replay(traj) => Self::Replay(traj.step_state()?),
            Reference::Gripper(traj) => Self::Gripper(traj.step_state()),
        })
    }

    fn install(self, reference: &mut Reference) {
        match (self, reference) {
            (Self::Quintic(elapsed), Reference::Quintic(q)) => q.elapsed = elapsed,
            (Self::Path(state), Reference::Path(path)) => path.set_step_state(state),
            (Self::Replay(state), Reference::Replay(replay)) => replay.set_step_state(state),
            (Self::Gripper(state), Reference::Gripper(gripper)) => gripper.set_step_state(state),
            _ => unreachable!("reference kind changed during accepted-step transaction"),
        }
    }

    fn same_kind(&self, reference: &Reference) -> bool {
        matches!(
            (self, reference),
            (Self::Quintic(_), Reference::Quintic(_))
                | (Self::Path(_), Reference::Path(_))
                | (Self::Replay(_), Reference::Replay(_))
                | (Self::Gripper(_), Reference::Gripper(_))
        )
    }
}

impl Stepped {
    fn action_step(&mut self) -> Option<&mut StepOut> {
        match self {
            Self::Action(out) | Self::Arm(out) | Self::Replay(out, ..) => Some(out),
            Self::Quintic(..) => None,
        }
    }

    fn commands<'a>(&'a self, point: &'a TrajectoryPoint) -> (&'a [f32], &'a [f32]) {
        match self {
            Self::Action(out) | Self::Arm(out) | Self::Replay(out, ..) => (&out.positions, &out.velocities),
            Self::Quintic(..) => (&point.positions, &point.velocities),
        }
    }
}

pub(in crate::supervisor) struct AcceptedStep {
    action_id: Option<u64>,
    seq: u64,
    stop: u64,
    lease: u64,
    cursor: Cursor,
    submitted: bool,
    sample: Stepped,
    point: TrajectoryPoint,
    gripper_hold: Option<(f32, f32)>,
    park_contact: bool,
}

impl AcceptedStep {
    fn still_authorized(&self, owner: &SupervisorInner) -> bool {
        owner.control_release_seq == self.seq
            && owner.current_stop_gen() == self.stop
            && owner.current_active_lease_gen() == self.lease
            && owner.safety.state().is_operational()
            && !owner.urgent_stop_unapplied()
            && !owner.disconnect_fence_blocks_output()
            && owner
                .active_trajectory
                .as_ref()
                .is_some_and(|active| active.action_id == self.action_id && self.cursor.same_kind(&active.reference))
    }
}

impl SupervisorInner {
    fn is_jog_stream(&self) -> bool {
        self.jog_rt.target_armed != 0
            || self.jog_rt.gripper_armed != 0
            || self.jog_rt.active_inactivity.is_some()
    }

    pub(in crate::supervisor) fn begin_feetech_motion_release(&mut self, schedule: Option<ReleaseSchedule>) {
        if !self.is_torqued || self.torque_transition.is_some() || self.disable_pending || !self.rt_executor_owned {
            self.feetech_motion_baseline = None;
            self.jog_rt.pending_feetech_gripper_hold = None;
        }
        if schedule.is_some() && self.feetech_motion_baseline.is_none() {
            self.feetech_motion_baseline = Some(MotionBaseline::from_owner(self));
        }
    }

    pub(in crate::supervisor) fn tick_reference_for_release(
        &mut self,
        schedule: Option<ReleaseSchedule>,
        servo_dt: f64,
        dt: f64,
        feedback_fresh: bool,
        done: &mut Option<DeferredActionDone>,
    ) -> (RefStep, Option<AcceptedStep>) {
        if schedule.is_none() && self.feetech_motion_baseline.is_none() {
            return (self.tick_step_reference(servo_dt, dt, feedback_fresh, done), None);
        }
        self.retire_feetech_inhibited_motion();
        let Some(schedule) = schedule else {
            let reference_stepped = self.active_trajectory.is_some();
            return (RefStep { reference_stepped, time_scale: self.motion_time_scale() }, None);
        };
        if self.active_trajectory.is_none() {
            if self.is_jog_stream() {
                if schedule.index % 2 != 0 {
                    #[cfg(feature = "policy-runtime")]
                    self.recheck_live_policy_authorization_rt();
                    self.fence_jog_targets_rt();
                    return (
                        RefStep { reference_stepped: false, time_scale: self.motion_time_scale() },
                        None,
                    );
                }
                return (self.tick_step_reference(SERVED_INTERVAL, dt, feedback_fresh, done), None);
            }
            return (self.tick_step_reference(servo_dt, dt, feedback_fresh, done), None);
        }
        if self.pending_normal_unload {
            self.last_heartbeat = Instant::now();
        } else {
            self.park_gripper_contact = false;
            self.park_release = None;
        }
        #[cfg(feature = "policy-runtime")]
        self.recheck_live_policy_authorization_rt();

        let native_ok = self.active_trajectory.as_ref().is_none_or(|a| match &a.reference {
            Reference::Gripper(grip) => self.read_driver_for_tick().is_some_and(|drv| {
                drv.fresh_joint_states_into(
                    &[grip.gripper_index],
                    Duration::from_millis(100),
                    &mut [crate::model::JointState::default(); 1],
                )
            }),
            Reference::Path(path) if path.settle.is_some() => self.feetech_native_fresh(Duration::from_millis(100)),
            Reference::Replay(replay) if replay.phase_name() == "settle" => {
                self.feetech_native_fresh(Duration::from_millis(100))
            }
            _ => true,
        });
        self.observe_feetech_contact(servo_dt, feedback_fresh && native_ok);
        let time_scale = self.motion_time_scale();
        let eligible = self.last_clock_now.is_some_and(|now| schedule.scheduled_at <= now && now < schedule.cutoff)
            && schedule.index % 2 == 0;
        let candidate = if eligible && native_ok && self.safety.state().is_operational() {
            self.stage_feetech_step(time_scale, feedback_fresh, done)
        } else {
            None
        };
        (RefStep { reference_stepped: true, time_scale }, candidate)
    }

    fn observe_feetech_contact(&mut self, dt: f64, feedback_fresh: bool) {
        let Some(Reference::Gripper(gripper)) = self.active_trajectory.as_mut().map(|a| &mut a.reference) else {
            return;
        };
        gripper.observe_step_contact(&StepCtx {
            dt,
            time_scale: 1.0,
            measured: &self.measured_positions,
            measured_velocities: &self.measured_velocities,
            commanded: &self.commanded_positions,
            commanded_velocities: &self.commanded_velocities,
            torques: &self.torques,
            loads: &self.loads,
            feedback_fresh,
            torque_feedback: self.driver_has_torque_feedback,
            load_feedback: self.driver_has_load_feedback,
            gripper_stalled: self.gripper_stalled,
            gripper_stall_sign: self.gripper_stall_sign,
            gripper_force_capped: self.gripper_stalled && self.gripper_force_capped,
        });
        self.gripper_last_contact = gripper.last_contact.or(self.gripper_last_contact);
    }

    fn stage_feetech_step(
        &mut self,
        time_scale: f64,
        feedback_fresh: bool,
        done: &mut Option<DeferredActionDone>,
    ) -> Option<AcceptedStep> {
        let active = self.active_trajectory.as_mut()?;
        let Some(before) = Cursor::capture(&active.reference) else {
            self.stop_motion();
            return None;
        };
        if let Reference::Gripper(gripper) = &mut active.reference {
            gripper.stage_learning();
        }
        let mut point = std::mem::take(&mut self.scratch.point);
        let mut step_buf = std::mem::take(&mut self.scratch.step_out);
        let (action_id, mut sample) = self.sample_timed_reference(
            SERVED_INTERVAL,
            SERVED_INTERVAL,
            time_scale,
            feedback_fresh,
            self.reference_j7_gate(),
            true,
            &mut point,
            &mut step_buf,
        )?;
        self.scratch.step_out = step_buf;
        let active = self.active_trajectory.as_mut().expect("sampler retains reference");
        let cursor = Cursor::capture(&active.reference).expect("sampled cursor remains bounded");
        before.install(&mut active.reference);

        if let Some(out) = sample.action_step().filter(|o| matches!(o.status, StepStatus::Failed { .. })) {
            let tracking_stall = matches!(out.status, StepStatus::Failed { code: "TRACKING_STALL", .. });
            // Failed safety checks retire on this owner tick, without presenting a new target.
            copy_into(&mut out.positions, &self.commanded_positions);
            out.velocities.fill(0.0);
            self.apply_timed_reference(Some((action_id, sample)), None, &mut point, true, done);
            if tracking_stall {
                // Subsequent scheduled Holds must preserve the measured stop set by failure handling.
                self.feetech_motion_baseline = Some(MotionBaseline::from_owner(self));
            }
            self.scratch.point = point;
            return None;
        }

        let previous_hold = self.gripper_motion_hold;
        let previous_contact = self.park_gripper_contact;
        match &mut sample {
            Stepped::Quintic(..) => self.gripper_hold_filter(&mut point.positions, &mut point.velocities),
            Stepped::Arm(out) | Stepped::Replay(out, ..) => {
                self.gripper_hold_filter(&mut out.positions, &mut out.velocities);
            }
            Stepped::Action(_) => {}
        }
        let gripper_hold = std::mem::replace(&mut self.gripper_motion_hold, previous_hold);
        let park_contact = std::mem::replace(&mut self.park_gripper_contact, previous_contact);
        let (q, dq) = match &mut sample {
            Stepped::Quintic(..) => (&mut point.positions, &mut point.velocities),
            Stepped::Action(out) | Stepped::Arm(out) | Stepped::Replay(out, ..) => {
                (&mut out.positions, &mut out.velocities)
            }
        };
        self.gripper_lead_cap_into(q, dq);
        let ceiling = self.power.static_ceiling_a;
        let valid = self.feetech_step_within_limits(q, dq, false) && self.check_static_load_admission(q).is_ok();
        self.power.static_ceiling_a = ceiling;
        if !valid {
            if let Some(out) = sample.action_step() {
                self.scratch.step_out = std::mem::take(out);
            }
            self.scratch.point = point;
            self.stop_motion();
            return None;
        }
        Some(AcceptedStep {
            action_id,
            seq: self.control_release_seq,
            stop: self.current_stop_gen(),
            lease: self.current_active_lease_gen(),
            cursor,
            submitted: false,
            sample,
            point,
            gripper_hold,
            park_contact,
        })
    }

    fn feetech_step_within_limits(&self, q: &[f32], v: &[f32], streaming: bool) -> bool {
        let Some(accepted) = self.feetech_motion_baseline.as_ref() else {
            return false;
        };
        let dof = self.config.dof;
        let dt = SERVED_INTERVAL as f32;
        q.len() == dof
            && v.len() == dof
            && self.config.limits.iter().enumerate().all(|(i, lim)| {
                let (q, v) = (q[i], v[i]);
                let prev_q = accepted.positions[i];
                let prev_v = accepted.velocities[i];
                let spread = lim.max_acceleration * dt + 2.5e-4;
                let mut max_velocity = lim.max_velocity;
                if streaming {
                    max_velocity = max_velocity.min(2.0);
                    if Some(i) != self.config.gripper_index() {
                        if let Some(cap) =
                            self.config.servo_max_velocity.as_ref().and_then(|caps| caps.get(i).copied().flatten())
                        {
                            max_velocity = max_velocity.min(cap);
                        }
                    }
                }
                let implied_v = (q - prev_q) / dt;
                q.is_finite()
                    && v.is_finite()
                    && (lim.min_position..=lim.max_position).contains(&q)
                    && v.abs().max(implied_v.abs()) <= max_velocity + 2.5e-4
                    && (v - prev_v).abs().max((implied_v - prev_v).abs()) <= spread
            })
    }

    fn restore_feetech_anchor(&mut self) {
        if let Some(accepted) = &self.feetech_motion_baseline {
            self.commanded_positions.copy_from_slice(&accepted.positions[..self.config.dof]);
            copy_into(&mut self.target_positions, &self.commanded_positions);
        }
        self.commanded_velocities.fill(0.0);
        self.commanded_accelerations.fill(0.0);
    }

    pub(in crate::supervisor) fn clear_feetech_baseline_settled_ticks(&mut self) {
        if let Some(accepted) = self.feetech_motion_baseline.as_mut() {
            accepted.settled_ticks.fill(0);
        }
    }

    fn restore_feetech_stream(&mut self) {
        self.restore_feetech_anchor();
        if let Some(accepted) = &self.feetech_motion_baseline {
            self.commanded_velocities.copy_from_slice(&accepted.velocities[..self.config.dof]);
            let n = self.config.dof.min(self.servo_settled_ticks.len());
            self.servo_settled_ticks[..n].copy_from_slice(&accepted.settled_ticks[..n]);
            self.jog_rt.echo = accepted.echo;
        } else {
            self.servo_settled_ticks.fill(0);
            self.jog_rt.echo = None;
        }
        copy_into(&mut self.last_commanded_velocities, &self.commanded_velocities);
    }

    pub(in crate::supervisor) fn retire_feetech_inhibited_motion(&mut self) {
        let has_motion = self.active_trajectory.is_some()
            || self.servo_stream_active
            || self.servo_target.is_some()
            || self.gripper_stream_target.is_some()
            || self.pending_normal_unload;
        if !has_motion {
            return;
        }
        let causal_loss = self.read_driver_for_tick().and_then(|drv| {
            let ext = drv.rt_ext()?;
            (ext.position_inhibit_mask() != 0).then_some(drv.reported_torque_loss_sample_seq())
        });
        if let Some(seq) = causal_loss {
            self.reported_torque_loss_from_motion |=
                seq.is_some_and(|seq| seq != 0 && Some(seq) != self.reported_torque_loss_last_sample_seq);
            self.stop_motion();
            self.commanded_velocities.fill(0.0);
            self.commanded_accelerations.fill(0.0);
            self.tracking.invalidate();
            self.safety.mark_motion_finished();
        }
    }

    pub(in crate::supervisor) fn service_feetech_isolated_hold(
        &mut self,
        schedule: Option<ReleaseSchedule>,
        dt: f64,
        gravity_output_enabled: bool,
    ) -> Option<TickOutput> {
        let slot = schedule?;
        if !self.stopped_hold_eligible() {
            return None;
        }
        let isolated = self.read_driver_for_tick()?.rt_ext()?.isolated_axis_mask();
        if isolated == 0 {
            return None;
        }
        if slot.index % 2 != 0 {
            return Some(TickOutput::None);
        }
        let moving = self.active_trajectory.is_some()
            || self.servo_target.is_some()
            || self.servo_stream_active
            || self.gripper_stream_target.is_some();
        Some(self.service_measured_hold(dt, gravity_output_enabled, false, isolated, !moving))
    }

    pub(in crate::supervisor) fn write_untracked_output(
        &mut self,
        schedule: Option<ReleaseSchedule>,
        candidate: Option<&mut AcceptedStep>,
        servo_dt: f64,
        gravity_output_enabled: bool,
    ) -> TickOutput {
        if schedule.is_none() && self.feetech_motion_baseline.is_some() {
            return TickOutput::None;
        }
        if let Some(schedule) = schedule {
            if schedule.index % 2 != 0 {
                return TickOutput::None;
            }
            if candidate.is_none() {
                if self.active_trajectory.is_some() {
                    return TickOutput::None;
                }
                if self.servo_target.is_none() && !self.servo_stream_active && self.gripper_stream_target.is_none() {
                    self.restore_feetech_anchor();
                    let output = self.service_measured_hold(servo_dt, gravity_output_enabled, true, 0, false);
                    if matches!(&output, TickOutput::Complete { is_hold: true, .. })
                        && self.measured_hold.owner_hold_mask == (1u64 << self.config.dof) - 1
                    {
                        if let Some(accepted) = self.feetech_motion_baseline.as_mut() {
                            accepted.velocities.fill(0.0);
                            accepted.settled_ticks.fill(0);
                        }
                        self.jog_rt.pending_feetech_gripper_hold = None;
                    }
                    return output;
                }
                if !self.feetech_step_within_limits(&self.commanded_positions, &self.commanded_velocities, true) {
                    self.restore_feetech_stream();
                    return TickOutput::None;
                }
            }
        }
        if candidate.as_ref().is_some_and(|step| !step.still_authorized(self)) {
            return TickOutput::None;
        }
        let served = candidate.is_some();
        let output_dt = if served || (schedule.is_some() && self.is_jog_stream()) {
            SERVED_INTERVAL
        } else {
            servo_dt
        };
        let mut targets = std::mem::take(&mut self.scratch.targets);
        targets.clear();
        let (q, v) = candidate.map_or((&self.commanded_positions[..], &self.commanded_velocities[..]), |step| {
            step.submitted = true;
            step.sample.commands(&step.point)
        });
        targets.extend(q.iter().zip(v).enumerate().map(|(i, (&position, &velocity))| JointTarget {
            position,
            velocity: Some(velocity),
            torque: if gravity_output_enabled { self.gravity_torques_ramped.get(i).copied() } else { Some(0.0) },
            kp: None,
            kd: None,
        }));
        self.scratch.targets = targets;
        let mut output = self.write_output_scratch(output_dt);
        if schedule.is_some() {
            if let TickOutput::Complete { is_hold: false, sent_mask, .. } = &mut output {
                *sent_mask = self.read_driver_for_tick().map_or(0, |drv| drv.tx().last_target_tx_sent_mask());
                if *sent_mask == (1u64 << self.config.dof) - 1 {
                    let committed_echo = if !served && self.is_jog_stream() {
                        self.jog_rt.echo
                    } else {
                        self.jog_rt.echo = None;
                        None
                    };
                    if let Some(accepted) = self.feetech_motion_baseline.as_mut() {
                        for (i, target) in self.scratch.targets.iter().enumerate() {
                            accepted.positions[i] = target.position;
                            accepted.velocities[i] = target.velocity.unwrap_or(0.0);
                        }
                        let n = self.config.dof.min(self.servo_settled_ticks.len());
                        accepted.settled_ticks[..n].copy_from_slice(&self.servo_settled_ticks[..n]);
                        accepted.echo = committed_echo;
                    }
                    if let Some((g_idx, hold)) = self.jog_rt.pending_feetech_gripper_hold {
                        let reached = self.scratch.targets.get(g_idx).is_some_and(|t| {
                            (t.position - hold).abs() <= 1e-4 && t.velocity.unwrap_or(0.0).abs() <= 1e-4
                        });
                        if reached || !self.gripper_stalled {
                            self.jog_rt.pending_feetech_gripper_hold = None;
                        }
                    }
                }
            }
        }
        output
    }

    pub(in crate::supervisor) fn reconcile_feetech_step(
        &mut self,
        schedule: Option<ReleaseSchedule>,
        candidate: Option<AcceptedStep>,
        output: &TickOutput,
        done: &mut Option<DeferredActionDone>,
    ) {
        if schedule.is_some() {
            self.retire_feetech_inhibited_motion();
        }
        if candidate.is_none()
            && schedule.is_some_and(|release| release.index % 2 == 0)
            && self.safety.state().is_operational()
            && (self.servo_target.is_some() || self.gripper_stream_target.is_some() || self.servo_stream_active)
        {
            let paid = matches!(output, TickOutput::Complete { is_hold: false, sent_mask, .. }
                if *sent_mask == (1u64 << self.config.dof) - 1);
            if !paid {
                self.restore_feetech_stream();
            } else if self.servo_target.is_some() && self.servo_settled_ticks.iter().all(|&ticks| ticks >= 2) {
                self.finish_servo_reference();
            }
        } else if candidate.is_none() && schedule.is_some_and(|release| release.index % 2 == 0) {
            self.jog_rt.echo = self.feetech_motion_baseline.as_ref().and_then(|b| b.echo);
        }
        let Some(candidate) = candidate else { return };
        let mask = (1u64 << self.config.dof) - 1;
        let accepted = candidate.submitted
            && candidate.still_authorized(self)
            && matches!(output, TickOutput::Complete { is_hold: false, sent_mask, .. } if *sent_mask == mask);
        let AcceptedStep { action_id, cursor, mut sample, mut point, gripper_hold, park_contact, .. } = candidate;
        if accepted {
            let q = sample.commands(&point).0;
            let _ = self.check_static_load_admission_commit(q);
            copy_into(&mut self.last_commanded_velocities, &self.commanded_velocities);
            self.gripper_motion_hold = gripper_hold;
            self.park_gripper_contact = park_contact;
            self.gripper_ref_prev = self.gripper_reference_active();
            self.gripper_ref_done = false;
            self.gripper_ref_holding = false;
            let active = self.active_trajectory.as_mut().expect("accepted reference remains installed");
            cursor.install(&mut active.reference);
            if let Reference::Gripper(gripper) = &mut active.reference {
                gripper.commit_learning_step();
            }
            let next_leg_started = active.first_leg_ended() && active.start_then();
            if next_leg_started {
                if let Stepped::Quintic(finished, _) = &mut sample {
                    *finished = false;
                }
            }
            let approach_started = next_leg_started.then_some(action_id).flatten();
            let learned = self.take_reference_gripper_effects(true);
            self.publish_reference_gripper_learning(learned);
            self.apply_timed_reference(Some((action_id, sample)), approach_started, &mut point, true, done);
            copy_into(&mut self.target_positions, &self.commanded_positions);
            for i in 0..self.config.dof {
                self.commanded_accelerations[i] =
                    (self.commanded_velocities[i] - self.last_commanded_velocities[i]) / SERVED_INTERVAL as f32;
            }
            copy_into(&mut self.last_commanded_velocities, &self.commanded_velocities);
        } else if let Some(out) = sample.action_step() {
            self.scratch.step_out = std::mem::take(out);
        }
        self.scratch.point = point;
    }
}

#[cfg(feature = "testing")]
impl SupervisorInner {
    /// Runs a managed owner release on a fake clock without changing production driver admission.
    #[doc(hidden)]
    pub fn testing_tick_feetech_release(
        &mut self,
        schedule: ReleaseSchedule,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> f64 {
        use crate::rt_core::executor::{driver_release, ControlThreadGuard};
        assert!(
            self.rt_executor_owned
                && self.config.feetech.is_some()
                && self.driver.as_ref().is_some_and(|drv| drv.is_exclusive())
        );
        let _thread = ControlThreadGuard::enter();
        let release_deadline = schedule.scheduled_at + Duration::from_millis(20);
        let mut budget = crate::rt_core::budget::ReleaseBudget::new(
            self.control_release_seq.wrapping_add(1).max(1),
            schedule.scheduled_at,
            release_deadline,
            crate::rt_core::ops::RX_FRAME_BUDGET,
            self.release_tx_budget_limit(),
        );
        budget.schedule = Some(schedule);
        self.poll_hardware_with_budget_and_clock(&mut budget, now_fn);
        let timestamp = self.tick_control_with_clock(0.020, now_fn, release_deadline);
        if let Some(mut release) = self.core.adapter_release.take() {
            let drv = self.driver.as_mut().and_then(|slot| slot.as_exclusive_mut()).expect("exclusive release driver");
            let cutoff = drv.clock_now() + schedule.cutoff.saturating_duration_since(now_fn());
            let _ = driver_release::service_post_output(
                drv,
                &mut release,
                (budget.rx_remaining(), budget.tx_remaining()),
                Some(cutoff),
            );
            driver_release::end_driver_release(drv);
        }
        timestamp
    }
}

#[cfg(all(test, feature = "testing"))]
mod so_arm101_40ms_jog_tests {
    use super::*;
    use crate::driver::ext::BoundedTxExt;
    use crate::driver::rt_contract::{
        ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds,
        StopOutput, TorqueEvidence,
    };
    use crate::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState};
    use crate::model::{ArmConfig, JointState};
    use crate::rt_core::broker::{Authority, BootId};
    use crate::rt_core::ids::ArmId;
    use crate::rt_core::mailbox::{TargetAuthority, TargetFrame, MAX_DOF};
    use crate::rt_core::ops::CommitCtx;
    use crate::supervisor::targets::servo_stream;
    use crate::supervisor_lock::DriverSlot;

    struct LaggingFeetechDriver {
        q: Vec<f32>,
        freeze_measured: bool,
    }

    impl BoundedTxExt for LaggingFeetechDriver {
        fn last_target_tx_sent_mask(&self) -> u64 {
            (1u64 << self.q.len()) - 1
        }
    }

    impl RtDriverExt for LaggingFeetechDriver {
        fn rt_io_bounds(&self) -> RtIoBounds {
            RtIoBounds {
                unit: IoUnit::SerialTransaction,
                max_tx_per_release: 16,
                max_rx_per_release: 16,
                worst_unit_time: Duration::from_micros(500),
                axis_watchdog: None,
                stall_limit: Duration::from_millis(50),
                evidence_reads_required: 1,
                exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
            }
        }
        fn begin_release(&mut self, _io: ReleaseIo) {}
        fn supports_feetech_release_schedule(&self) -> bool { true }
        fn end_release(&mut self) -> ReleaseIoUsed {
            ReleaseIoUsed { rx: 0, tx: 0, rx_drained: true }
        }
        fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
            let n = self.q.len().min(out.len());
            out[..n].fill(TorqueEvidence::UNKNOWN);
            n
        }
        fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
            Ok(StopOutput::Sent { mask: (1u64 << hold.len()) - 1 })
        }
    }

    impl ArmDriver for LaggingFeetechDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                temperature_feedback: true,
                load_feedback: false,
                torque_feedback: false,
                velocity_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
            }
        }
        fn tx_ext(&self) -> Option<&dyn BoundedTxExt> { Some(self) }
        fn tx_ext_mut(&mut self) -> Option<&mut dyn BoundedTxExt> { Some(self) }
        fn rt_ext(&self) -> Option<&dyn RtDriverExt> { Some(self) }
        fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> { Some(self) }
        fn enable_state(&self) -> EnableState { EnableState::Enabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn is_enabled(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); self.q.len()] }
        fn feedback_receive_instants(&self) -> Vec<Option<Instant>> { vec![Some(Instant::now()); self.q.len()] }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(self.q.iter().map(|&position| JointState {
                position, velocity: 0.0, torque: 0.0, temperature: 30.0,
            }).collect())
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            if !self.freeze_measured {
                for (i, t) in targets.iter().enumerate() {
                    if i < self.q.len() { self.q[i] = t.position; }
                }
            }
            Ok(())
        }
        fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> { Ok(()) }
    }

    fn setup_so101(max_jerk: Option<f32>, freeze_measured: bool) -> SupervisorInner {
        let mut cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
        cfg.max_jerk = max_jerk;
        let dof = cfg.dof;
        let drv = LaggingFeetechDriver { q: vec![0.0; dof], freeze_measured };
        let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        core.rt_executor_owned = true;
        core.lease_enabled = false;
        core.tick(0.02);
        let raw_drv = core.driver.take().unwrap().into_driver_recover_for_safe_hold();
        core.driver = Some(DriverSlot::exclusive(raw_drv));
        core.is_torqued = true;
        core.torque_intent = TorqueIntent::On;
        core.safety.set_torque(true).unwrap();
        core.commanded_positions.fill(0.0);
        core.measured_positions.fill(0.0);
        core.target_positions.fill(0.0);
        core.prewarm_rt_buffers();
        core.prewarm_observation_slots();
        core.bump_motion_config_revision();
        core.core.authorize_stream(TargetAuthority {
            stream: Some(servo_stream(0)),
            ..TargetAuthority::default()
        });
        core
    }

    fn tick_idx(core: &mut SupervisorInner, index: u64) {
        let now = Instant::now();
        core.testing_tick_feetech_release(
            ReleaseSchedule { index, scheduled_at: now, cutoff: now + Duration::from_millis(18) },
            &mut Instant::now,
        );
    }

    fn install(core: &mut SupervisorInner, armed: u64, seq: u32, q0: f32) {
        let kin_hash = core.core.hub().kin_model().active_kin_hash();
        let now = Instant::now();
        let mut q = [0.0f32; MAX_DOF];
        q[0] = q0;
        let frame = TargetFrame {
            arm: ArmId::LOCAL,
            boot: BootId(1),
            stream: servo_stream(0),
            seq: u64::from(seq),
            authority: Authority {
                lease_generation: 0,
                epoch: core.safety.epoch_id(),
                stop_generation: 0,
                config_revision: core.workspace_revision,
                parent_generation: 0,
            },
            policy_generation: 0,
            input_at: now,
            vision_at: None,
            vision_frame_id: None,
            deadline: now + Duration::from_secs(1),
            dof: core.config.dof as u8,
            q,
            replaceable: true,
            kin_hash,
            jog_armed: armed,
            jog_seq: seq,
        };
        let ctx = CommitCtx { arm: ArmId::LOCAL, boot: BootId(1), now, stop_generation: 0 };
        assert_eq!(core.consume_target_frame(&frame, &ctx), Ok(()));
    }

    #[test]
    fn so_arm101_40ms_jog_steps_respect_lead_cap_and_jerk_limit() {
        // 1. Lead cap check (measured held at 0.0, target = 0.30 > servo_max_lead_rad = 0.20):
        //    40 ms even steps must converge smoothly up to meas + lead without exceeding lead cap
        //    or tripping feetech_step_within_limits, while odd slots stay stationary.
        let mut core = setup_so101(None, true);
        let lead = core.config.servo_max_lead_rad;
        let armed = core.current_observation().jog_gen;
        tick_idx(&mut core, 0);
        install(&mut core, armed, 1, 0.30);
        for k in 1..=12u64 {
            let even = k * 2;
            tick_idx(&mut core, even);
            let q_even = core.commanded_positions[0];
            assert!(core.safety.state().is_operational());
            assert!(
                q_even <= lead + 1e-4,
                "40 ms step {k} exceeded lead cap: q={q_even} > lead={lead}"
            );
            let echo_even = core.current_observation().jog_echo.expect("paid even echo");
            assert_eq!(echo_even.driven_seq, 1);
            assert!(!echo_even.driven_reached, "lead-capped step must report driven_reached=false");
            tick_idx(&mut core, even + 1);
            assert_eq!(core.commanded_positions[0], q_even, "odd slot must not step");
        }
        assert!(core.commanded_positions[0] > 0.15, "lead-capped jog must advance toward lead cap");

        // 2. Jerk limit check (max_jerk = 50 rad/s^3 on SO-ARM101 at 40 ms served interval):
        //    ramp-up acceleration increments stay within jerk * SERVED_INTERVAL, braking overrides
        //    comfort jerk to stay inside the stopping envelope (same contract as 20 ms), and
        //    every 40 ms step passes feetech_step_within_limits without overshooting or faulting.
        let mut core_j = setup_so101(Some(50.0), false);
        let armed_j = core_j.current_observation().jog_gen;
        tick_idx(&mut core_j, 0);
        install(&mut core_j, armed_j, 1, 0.25);
        let max_da = 50.0 * SERVED_INTERVAL as f32;
        let max_a = core_j.config.limits[0].max_acceleration;
        let mut prev_a = 0.0f32;
        let mut saw_jerk_ramp = false;
        for k in 1..=12u64 {
            let even = k * 2;
            let prev_q = core_j.commanded_positions[0];
            tick_idx(&mut core_j, even);
            assert!(core_j.safety.state().is_operational());
            let a = core_j.commanded_accelerations[0];
            assert!(
                a.abs() <= max_a + 1e-3,
                "40 ms step {k} accel exceeded max_acceleration: a={a}, max_a={max_a}"
            );
            if a > prev_a {
                assert!(
                    a - prev_a <= max_da + 1e-3,
                    "40 ms step {k} ramp-up jerk exceeded bound: prev_a={prev_a}, a={a}"
                );
                saw_jerk_ramp = true;
            }
            assert!(core_j.commanded_positions[0] >= prev_q - 1e-6);
            assert!(
                core_j.commanded_positions[0] <= 0.25 + 1e-4,
                "40 ms step {k} overshot target: q={}",
                core_j.commanded_positions[0]
            );
            prev_a = a;
            let q_even = core_j.commanded_positions[0];
            tick_idx(&mut core_j, even + 1);
            assert_eq!(core_j.commanded_positions[0], q_even);
        }
        assert!(saw_jerk_ramp, "expected jerk-limited ramp-up at 40 ms served interval");
        assert!(core_j.commanded_positions[0] > 0.24, "jerk-limited 40 ms jog must converge to target");
    }
}
