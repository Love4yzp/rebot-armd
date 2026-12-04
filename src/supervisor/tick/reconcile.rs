//! Output classification, deferred completion, park release/settle, and action reconciliation stage of `tick_control_inner`.

#[allow(unused_imports)]
use super::super::*;
use super::OutputAccept;

impl SupervisorInner {
    pub(in crate::supervisor) fn tick_reconcile_output(
        &mut self,
        servo_dt: f64,
        tick_output: TickOutput,
        acc: OutputAccept,
        deferred_done: Option<DeferredActionDone>,
        now_fn: &mut dyn FnMut() -> Instant,
    ) {
        let OutputAccept {
            feetech_release_index,
            allow_output_accepted,
            driverless_accepted,
            gravity_exiting_or_failed,
            gravity_driverless_ok,
            gravity_handback_ran,
            fenced_output_mask,
            deferred_past_cutoff,
        } = acc;
        let action_deadline_refused_at = match tick_output {
            TickOutput::ActionDeadlineRefused { drv_now, .. } => Some(drv_now),
            _ => None,
        };
        let has_pending_motion = matches!(tick_output, TickOutput::None)
            && self.max_tx_joint_no_progress_ticks() > 0
            && self
                .read_driver_for_tick()
                .is_some_and(|drv| drv.tx().pending_motion_tx_len() > 0);
        let j7_stale = tick_output.j7_stale();
        let stream_attempted = std::mem::take(&mut self.jog_rt.stream_output_attempted);
        if feetech_release_index.is_none() {
            if stream_attempted && !self.safety.state().is_stopped() && !self.jog_rt.exhausted {
                if self.driver.is_some() {
                    let full_mask = self.full_dof_mask();
                    let full_submitted = allow_output_accepted
                        && !j7_stale
                        && matches!(
                            tick_output,
                            TickOutput::Complete { is_hold: false, sent_mask, .. }
                                if (sent_mask & full_mask) == full_mask
                        );
                    if full_submitted {
                        self.record_jog_echo_from_targets();
                    }
                } else if driverless_accepted {
                    self.record_jog_echo_from_commanded();
                }
            }
            self.jog_rt.working_tag = None;
        }
        let batch_completed = {
            self.last_output_telemetry = classify_output_telemetry(
                self.driver.is_some(),
                self.config.dof,
                &tick_output,
                driverless_accepted && !self.safety.state().is_stopped(),
                has_pending_motion || deferred_past_cutoff,
                fenced_output_mask,
            );
            self.classify_tick_output(tick_output, true, has_pending_motion)
        };

        if self.servo_stream_active
            && self.servo_target.is_none()
            && (self.safety.state().is_stopped()
                || (self.commanded_velocities.iter().all(|&v| v == 0.0)
                    && !self.tracking.has_residual_lead(
                        &self.commanded_positions,
                        &self.config.arm_joints(),
                    )))
        {
            self.servo_stream_active = false;
        }

        let arm_output_accepted =
            (driverless_accepted || (allow_output_accepted && batch_completed))
                && !self.safety.state().is_stopped();
        let tick_output_accepted = arm_output_accepted && !j7_stale;

        if !gravity_handback_ran {
            let gravity_stiff_hold_completed =
                gravity_exiting_or_failed && (gravity_driverless_ok || batch_completed);
            self.step_gravity_comp_exit(servo_dt, gravity_stiff_hold_completed);
        }

        let mut tick_now = now_fn();
        if let (Some(drv_refused_now), Some(c)) = (action_deadline_refused_at, self.active_tx_cutoff) {
            let translated = c.owner_anchor + drv_refused_now.saturating_duration_since(c.drv_anchor);
            if translated > tick_now {
                tick_now = translated;
            }
        }
        if let Some(done) = deferred_done {
            if !self.safety.state().is_stopped() {
                if j7_stale && done.is_gripper {
                    let g = self.config.gripper_index().unwrap_or(self.config.dof.saturating_sub(1));
                    self.fail_running_gripper_for_j7_stale_rt(g, Some(done));
                } else {
                    self.pending_deferred_done = Some(done);
                }
            }
        }
        if self.pending_deferred_done.is_some() {
            let current_epoch = self.safety.epoch_id();
            let current_lease = self.active_lease.as_ref().map(|l| l.generation);
            let done_still_valid = self.pending_deferred_done.as_ref().is_some_and(|done| {
                !self.safety.state().is_stopped()
                    && done.epoch_id == current_epoch
                    && (done.lease_generation == current_lease
                        || matches!(done.target, DeferredCompletionTarget::ParkRelease(_)))
                    && self.active_trajectory.is_none()
                    && self.servo_target.is_none()
                    && match done.target {
                        DeferredCompletionTarget::Action(id) => {
                            self.last_action.as_ref().is_some_and(|a| a.id == id && a.is_running())
                        }
                        DeferredCompletionTarget::MacroSub { action_id, ticket } => {
                            self.macro_run.as_ref().is_some_and(|m| {
                                m.id == action_id
                                    && m.ticket() == Some(ticket)
                                    && !m.stop_requested
                                    && m.sub == SubState::Running
                            })
                        }
                        DeferredCompletionTarget::MacroFinish { action_id, .. } => {
                            self.macro_run.as_ref().is_some_and(|m| m.id == action_id)
                                && self.last_action.as_ref().is_some_and(|a| a.id == action_id && a.is_running())
                        }
                        DeferredCompletionTarget::ParkRelease(phase) => {
                            self.pending_normal_unload && self.park_release == Some(phase)
                        }
                        DeferredCompletionTarget::Anonymous => {
                            !self.pending_normal_unload
                                && !self.last_action.as_ref().is_some_and(|a| a.is_running())
                        }
                    }
            });
            let deadline_expired_for_sub = matches!(
                self.pending_deferred_done.as_ref().map(|d| d.target),
                Some(DeferredCompletionTarget::MacroSub { action_id, .. })
                    if self.macro_deadline_elapsed(action_id, tick_now)
            );
            if !done_still_valid {
                self.pending_deferred_done = None;
            } else if tick_output_accepted && !deadline_expired_for_sub {
                if let Some(done) = self.pending_deferred_done.take() {
                    if done.clear_releasing {
                        self.releasing = false;
                        self.clear_held_rt();
                    }
                    if !self.pending_normal_unload {
                        self.safety.mark_motion_finished();
                    }
                    match done.target {
                        DeferredCompletionTarget::MacroSub { action_id, ticket } => {
                            if let Some(m) = self.macro_run.as_mut().filter(|m| {
                                m.id == action_id
                                    && m.ticket() == Some(ticket)
                                    && !m.stop_requested
                                    && m.sub == SubState::Running
                            }) {
                                m.sub = SubState::Done(SubDone {
                                    settled: done.settled,
                                    holding: done.holding,
                                    gripper_gap_rad: done.gripper_gap_rad,
                                    at: tick_now,
                                });
                            }
                        }
                        DeferredCompletionTarget::MacroFinish {
                            action_id,
                            state,
                            code,
                            message,
                            clear_held,
                        } => {
                            if clear_held {
                                self.clear_held_rt();
                            }
                            let msg = if !message.is_empty() {
                                if self.rt_executor_owned {
                                    let mut buf = self.take_action_msg_buf(action_id, message.as_str().len().max(160));
                                    buf.clear();
                                    buf.push_str(message.as_str());
                                    Some(buf)
                                } else {
                                    Some(message.as_str().to_owned())
                                }
                            } else {
                                None
                            };
                            self.finish_macro_inner(
                                action_id,
                                state.as_str(),
                                code.as_deref(),
                                msg,
                                done.holding,
                                done.gripper_gap_rad,
                            );
                        }
                        DeferredCompletionTarget::Action(id) => {
                            self.finish_action(
                                id,
                                "done",
                                None,
                                None,
                                done.settled,
                                done.holding,
                                done.gripper_gap_rad,
                            );
                        }
                        DeferredCompletionTarget::ParkRelease(_)
                        | DeferredCompletionTarget::Anonymous => {}
                    }
                }
            }
        }

        // Clear macro replacement-hold pending flag only once an output release is accepted on the bus.
        if tick_output_accepted {
            if let Some(m) = self.macro_run.as_mut() {
                if !m.finishing {
                    m.hold_pending_bus_accept = false;
                }
            }
        }

        // Park release and unload settle advance strictly after output acceptance so neither
        // gripper release progression nor resting-pose settle/torque-off can advance across a
        // deferred or rejected release.
        if self.pending_normal_unload
            && self.active_trajectory.is_none()
            && self.pending_deferred_done.is_none()
            && !self.safety.state().is_stopped()
        {
            if tick_output_accepted {
                if !self.step_park_release() {
                    self.step_unload_settle(servo_dt);
                }
            } else if let Some(settle) = self.unload_settle.as_mut() {
                settle.pending_s += servo_dt;
                let skipped = feetech_release_index.is_some_and(|index| index % 2 != 0);
                if !skipped || self.output_suspended {
                    settle.held_s = 0.0;
                    settle.held_since_s = None;
                    settle.samples.clear();
                }
            }
        }

        // If in simulation (no hardware driver attached), advance mock servo model or mirror commanded into measured
        if self.driver.is_none() {
            if let Some(model) = self.mock_servo.as_mut() {
                model.step(
                    &self.commanded_positions,
                    &self.commanded_velocities,
                    servo_dt,
                    self.is_torqued,
                    &mut self.measured_positions,
                    &mut self.measured_velocities,
                );
            } else {
                copy_into(&mut self.measured_positions, &self.commanded_positions);
                copy_into(&mut self.measured_velocities, &self.commanded_velocities);
            }
            if let Some(g_idx) = self.config.gripper_index() {
                let gripper_moving = matches!(&self.active_trajectory, Some(ActiveTrajectory { reference: Reference::Gripper(_), .. }));
                // the stall torque lasts only while the jaw pushes on the stop; a stale value would
                // end the next gripper motion at once as a stall
                let mut stalled = false;
                if gripper_moving {
                    if let Some(policy) = self.config.gripper_policy.as_ref() {
                        let base_closed = self.base_gripper_policy.as_ref().map_or(policy.closed_rad, |p| p.closed_rad);
                        let stall_offset = self.mock_gripper_stall_offset.unwrap_or(0.0);
                        let stop_rad = base_closed + stall_offset;
                        let dir = if policy.closed_rad >= policy.open_rad { 1.0 } else { -1.0 };
                        let push = (self.commanded_positions[g_idx] - stop_rad) * dir;
                        if push > 1e-4 {
                            self.measured_positions[g_idx] = stop_rad;
                            self.measured_velocities[g_idx] = 0.0;
                            self.torques[g_idx] = dir * (GRIPPER_STALL_LATCH_NM * 1.5 + push * 2.0);
                            stalled = true;
                        }
                    }
                }
                if let (Some((obj, touched)), Some(policy)) = (self.mock_gripper_object, self.config.gripper_policy.as_ref()) {
                    let dir = if policy.closed_rad >= policy.open_rad { 1.0 } else { -1.0 };
                    let push = (self.commanded_positions[g_idx] - obj) * dir;
                    if push > 1e-4 {
                        // squeeze torque rises with the command past the contact (POS_VEL stiffness)
                        self.measured_positions[g_idx] = obj;
                        self.measured_velocities[g_idx] = 0.0;
                        self.torques[g_idx] = dir * (GRIPPER_STALL_LATCH_NM * 1.5 + push * 2.0);
                        stalled = true;
                        self.mock_gripper_object = Some((obj, true));
                    } else if touched && push < -0.5 {
                        self.mock_gripper_object = None;
                    }
                }
                // clear only the torque this mock stall set (tests may inject torques themselves)
                if stalled {
                    self.mock_gripper_stall_torque = true;
                } else if self.mock_gripper_stall_torque {
                    self.torques[g_idx] = 0.0;
                    self.mock_gripper_stall_torque = false;
                }
            }
        }

        if let Some(settling_since) = self.handover_settling_since {
            if self.safety.state().is_stopped() {
                // If arm entered Stopped (Fault, e.g. ThermalTrip, BusLoss, or EStop), terminate
                // handover settling immediately and preserve the existing fault reason!
                self.handover_settling_since = None;
            } else if self.is_fully_settled_armed_hold() {
                self.handover_settling_since = None;
            } else if settling_since.elapsed() > Duration::from_millis(1500) {
                self.stop_motion();
                self.commanded_velocities.fill(0.0);
                self.safety.latch(
                    crate::safety::FaultKind::Other,
                    crate::safety::FaultDetail::Static(crate::safety::StaticFault::HandoverSettlingTimeout),
                );
                self.handover_settling_since = None;
            }
        }

        // Settle and action completion require an accepted output on both tracking-on and
        // tracking-off paths so deferred releases never finalize an action early.
        let settle_dt = if feetech_release_index.is_some() {
            super::reference::accepted_step::SERVED_INTERVAL
        } else {
            servo_dt
        };
        let settle_accepted = tick_output_accepted && (self.quintic_settle.is_none()
            || self.feetech_native_fresh(Duration::from_millis(100)));
        self.reconcile_action(settle_dt, settle_accepted, tick_now);
        self.expire_motion_limit();
        let lease = self.active_lease_gen_at(tick_now);
        let _ = self.jog_gen_now_with_lease(lease);
        #[cfg(any(test, feature = "testing"))]
        self.assert_jog_key_synced_with_lease(lease);
    }

    /// Preserves pre-fence submission evidence right before an urgent-stop or disconnect-fence
    /// block replaces `tick_output` with `TickOutput::None`.
    pub(in crate::supervisor) fn note_mid_tick_fenced_output(
        &self,
        tick_output: &TickOutput,
        slot: &mut Option<Option<u32>>,
    ) {
        let n = self.config.dof.min(crate::rt_core::mailbox::MAX_DOF);
        let full = if n >= 32 { u32::MAX } else { (1u32 << n) - 1 };
        let mask = match *tick_output {
            TickOutput::Complete { is_hold: false, sent_mask, .. }
            | TickOutput::Deferred { is_hold: false, sent_mask, .. } => {
                Some((sent_mask as u32) & full)
            }
            TickOutput::EstopInhibited { .. }
            | TickOutput::LeaseFenced
            | TickOutput::ActionDeadlineRefused { .. } => Some(0),
            TickOutput::Expired { .. }
            | TickOutput::Error { .. }
            | TickOutput::Complete { is_hold: true, .. }
            | TickOutput::Deferred { is_hold: true, .. } => None,
            TickOutput::None => return,
        };
        if slot.is_none() {
            *slot = Some(mask);
        }
    }

    /// Captures read-only per-release timing telemetry from values already present on
    /// `SupervisorInner` (zero alloc, zero driver locks, zero tick-order changes).
    pub(in crate::supervisor) fn capture_recorder_telemetry(
        &self,
    ) -> crate::recording::RecorderSampleTelemetry {
        use crate::rt_core::mailbox::MAX_DOF;
        let dof = self.config.dof.min(MAX_DOF);
        let (out_submitted_mask_opt, out_disposition) = self.last_output_telemetry;
        let (out_submitted_mask, out_submitted_mask_valid) = match out_submitted_mask_opt {
            Some(m) => (m, true),
            None => (0, false),
        };
        let mut fb_rx_t = [0.0f64; MAX_DOF];
        let mut fb_rx_valid_mask = 0u8;
        let mut fb_seq = [0u64; MAX_DOF];
        let mut fb_seq_valid_mask = 0u8;
        if self.driver.is_some() {
            let fb = self.core.feedback();
            // Scheduled RT Feetech pose2 replies cache request-start time (`req_started_at`) in
            // `last_feedback_instant` rather than host RX time (`feetech/rt_dispatch.rs:127`).
            // Without modifying the Feetech correlator, leave `fb_rx_t` null on scheduled Feetech.
            if !self.scheduled_feetech() {
                let instants = fb.instants();
                for j in 0..dof {
                    if let Some(inst) = instants.get(j).copied().flatten() {
                        let t = match inst.checked_duration_since(self.start_time) {
                            Some(d) => d.as_secs_f64(),
                            None => -self.start_time.saturating_duration_since(inst).as_secs_f64(),
                        };
                        if t.is_finite() {
                            fb_rx_t[j] = t;
                            fb_rx_valid_mask |= 1u8 << j;
                        }
                    }
                }
            }
            if fb.has_driver_seqs() {
                let seqs = fb.seqs();
                for j in 0..dof {
                    if let Some(&s) = seqs.get(j) {
                        if s > 0 {
                            fb_seq[j] = s;
                            fb_seq_valid_mask |= 1u8 << j;
                        }
                    }
                }
            }
        }
        crate::recording::RecorderSampleTelemetry {
            fb_rx_t,
            fb_rx_valid_mask,
            fb_seq,
            fb_seq_valid_mask,
            out_submitted_mask,
            out_submitted_mask_valid,
            out_disposition,
        }
    }

    /// Pushes one sample (with read-only timing telemetry) to the active recorder path:
    /// - Executor owner: `Copy` sample over `rt_core/stream` (0 alloc, 0 lock).
    /// - Legacy owner: `RecordRing` (0 alloc) or direct `EpisodeRecorder`.
    pub(in crate::supervisor) fn push_recorder_sample(&mut self, timestamp: f64) {
        if self.rt_executor_owned {
            #[cfg(not(target_arch = "wasm32"))]
            if self
                .sessions
                .slot(crate::rt_core::session::SessionSlot::Recorder)
                .is_some_and(crate::rt_core::session::ActiveSession::is_live)
            {
                let telemetry = self.capture_recorder_telemetry();
                let _ = self.rt_recorder.try_push_sample_with_telemetry(
                    self.control_release_seq,
                    timestamp,
                    &self.measured_positions,
                    &self.commanded_positions,
                    telemetry,
                );
            }
        } else if self.recording_frame_room() {
            let telemetry = self.capture_recorder_telemetry();
            if self.core.recording_active() {
                let seq = self.core.published_seq() + 1;
                if self.core.record_sample_with_telemetry(
                    seq,
                    self.control_release_seq,
                    timestamp,
                    &self.measured_positions,
                    &self.commanded_positions,
                    telemetry,
                ) {
                    let count = self.recording_frames();
                    if let Some(r) = &self.recording {
                        r.note_frame_count(count);
                    }
                }
            } else {
                let dof = self.measured_positions.len().min(self.commanded_positions.len());
                let frame_tele = crate::recording::FrameTelemetry::from_rt_sample(
                    self.control_release_seq,
                    dof,
                    &telemetry,
                );
                self.recorder.append_frame_with_telemetry(
                    RecordFrame {
                        timestamp,
                        observation_state: self.measured_positions.clone(),
                        action: self.commanded_positions.clone(),
                    },
                    frame_tele,
                );
                let count = self.recording_frames();
                if let Some(r) = &self.recording {
                    r.note_frame_count(count);
                }
            }
        }
    }
}

fn classify_output_telemetry(
    has_driver: bool,
    dof: usize,
    tick_output: &TickOutput,
    driverless_accepted: bool,
    deferred_without_output: bool,
    fenced_output_mask: Option<Option<u32>>,
) -> (Option<u32>, crate::recording::OutputDisposition) {
    use crate::recording::OutputDisposition;
    let n = dof.min(crate::rt_core::mailbox::MAX_DOF);
    let full = if n >= 32 { u32::MAX } else { (1u32 << n) - 1 };
    if !has_driver {
        return if driverless_accepted {
            (Some(full), OutputDisposition::Submitted)
        } else {
            (Some(0), OutputDisposition::None)
        };
    }
    match *tick_output {
        TickOutput::Complete { is_hold: false, sent_mask, .. } => {
            let mask = (sent_mask as u32) & full;
            if mask != 0 {
                (Some(mask), OutputDisposition::Submitted)
            } else {
                (Some(0), OutputDisposition::None)
            }
        }
        // Hold `sent_mask` mixes 1-bit/axis (isolated `measured_hold`) and 2-bit/axis (CAN hold
        // slots), so emit `null` rather than mis-decoding axes.
        TickOutput::Complete { is_hold: true, .. } => (None, OutputDisposition::Submitted),
        TickOutput::Deferred { is_hold: false, sent_mask, .. } => {
            (Some((sent_mask as u32) & full), OutputDisposition::Deferred)
        }
        TickOutput::Deferred { is_hold: true, .. } => (None, OutputDisposition::Deferred),
        TickOutput::None => {
            if let Some(mask) = fenced_output_mask {
                (mask, OutputDisposition::Rejected)
            } else if deferred_without_output {
                (Some(0), OutputDisposition::Deferred)
            } else {
                (Some(0), OutputDisposition::None)
            }
        }
        TickOutput::EstopInhibited { .. }
        | TickOutput::LeaseFenced
        | TickOutput::ActionDeadlineRefused { .. } => (Some(0), OutputDisposition::Rejected),
        // `tick_output_from_driver_write` populates `Expired`/`Error::sent_mask` from
        // `hold_sent_mask` (0 for non-hold even after partial CAN progress), so emit `null`.
        TickOutput::Expired { .. } | TickOutput::Error { .. } => {
            (None, OutputDisposition::Rejected)
        }
    }
}
