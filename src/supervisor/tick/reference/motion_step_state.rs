use super::*;

pub(crate) type PathStepState = (f64, f64, Option<Settle>, usize);

impl PathTrajectory {
    pub(crate) fn step_state(&self) -> PathStepState {
        (self.elapsed, self.stalled_for, self.settle.clone(), self.index)
    }

    pub(crate) fn set_step_state(&mut self, state: PathStepState) {
        (self.elapsed, self.stalled_for, self.settle, self.index) = state;
    }
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone, Copy, Default, Debug)]
pub(super) struct GripperLearningStep {
    sample: Option<(f32, f32, f32, f32)>,
    finish_at: Option<f32>,
}

#[cfg(not(target_arch = "wasm32"))]
pub(crate) struct GripperStepState {
    elapsed: f64,
    timeout_s: f64,
    still_for: f64,
    still_anchor: Option<f32>,
    moved: bool,
    phase: GripPhase,
    contact_rad: Option<f32>,
    contact_detector: GripperContactDetector,
    lag_window: GripperProgressWindow,
    last_contact: Option<ContactInfo>,
    loaded: bool,
    progress_ref: (f64, f32),
    window_unloaded: bool,
    cap_k: Option<f32>,
    planned_vel_raw: Option<u16>,
    max_velocity: f32,
    learning: Option<GripperLearningStep>,
}

#[cfg(not(target_arch = "wasm32"))]
impl GripperMotion {
    pub(crate) fn step_state(&self) -> GripperStepState {
        GripperStepState {
            elapsed: self.elapsed,
            timeout_s: self.timeout_s,
            still_for: self.still_for,
            still_anchor: self.still_anchor,
            moved: self.moved,
            phase: self.phase,
            contact_rad: self.contact_rad,
            contact_detector: self.contact_detector,
            lag_window: self.lag_window,
            last_contact: self.last_contact,
            loaded: self.loaded,
            progress_ref: self.progress_ref,
            window_unloaded: self.window_unloaded,
            cap_k: self.cap_k,
            planned_vel_raw: self.planned_vel_raw,
            max_velocity: self.limit.max_velocity,
            learning: self.staged_learning,
        }
    }

    pub(crate) fn set_step_state(&mut self, state: GripperStepState) {
        self.elapsed = state.elapsed;
        self.timeout_s = state.timeout_s;
        self.still_for = state.still_for;
        self.still_anchor = state.still_anchor;
        self.moved = state.moved;
        self.phase = state.phase;
        self.contact_rad = state.contact_rad;
        self.contact_detector = state.contact_detector;
        self.lag_window = state.lag_window;
        self.last_contact = state.last_contact;
        self.loaded = state.loaded;
        self.progress_ref = state.progress_ref;
        self.window_unloaded = state.window_unloaded;
        self.cap_k = state.cap_k;
        self.planned_vel_raw = state.planned_vel_raw;
        self.limit.max_velocity = state.max_velocity;
        self.staged_learning = state.learning;
    }

    pub(crate) fn stage_learning(&mut self) {
        self.staged_learning = Some(GripperLearningStep::default());
    }

    pub(super) fn offer_learning_sample(&mut self, q: f32, tau: f32, v: f32, elapsed_s: f32) {
        if let Some(staged) = &mut self.staged_learning {
            staged.sample = Some((q, tau, v, elapsed_s));
        } else if let Some(samples) = &mut self.samples {
            samples.push_sample(q, tau, v, Some(elapsed_s));
        }
    }

    pub(super) fn finish_learning_at(&mut self, q: f32) {
        if let Some(staged) = &mut self.staged_learning {
            staged.finish_at = Some(q);
            return;
        }
        let Some(samples) = self.samples.take() else {
            return;
        };
        let direction =
            if (self.target - self.start) * self.close_dir() > 0.0 { Direction::Close } else { Direction::Open };
        self.learned = Some(MoveRecord {
            direction,
            start_rad: self.start,
            end_rad: q,
            samples,
            calibration: self.learn == LearnMode::Calibration,
        });
    }

    pub(crate) fn commit_learning_step(&mut self) {
        let Some(staged) = self.staged_learning.take() else {
            return;
        };
        if let Some((q, tau, v, elapsed_s)) = staged.sample {
            self.offer_learning_sample(q, tau, v, elapsed_s);
        }
        if let Some(q) = staged.finish_at {
            self.finish_learning_at(q);
        }
    }

    pub(crate) fn step_with_owner_contact(&mut self, ctx: &StepCtx<'_>, out: &mut StepOut) {
        let positions = std::mem::take(&mut out.positions);
        let velocities = std::mem::take(&mut out.velocities);
        *out = self.step_with_contact(ctx, positions, velocities, false);
    }

    // On scheduled Feetech, the contact detector runs on the 20 ms owner clock.
    pub(crate) fn observe_step_contact(&mut self, ctx: &StepCtx<'_>) {
        if matches!(self.phase, GripPhase::Moving) {
            let q = ctx.commanded[self.gripper_index];
            let clear = (self.target - q) * ctx.gripper_stall_sign < -1e-4;
            self.observe_grasp_contact(ctx, ctx.gripper_stalled && !clear);
        }
    }

    pub(super) fn observe_grasp_contact(&mut self, ctx: &StepCtx<'_>, stalled: bool) {
        // The net-progress window governs stopped torque and following-error contact.
        // While moving, require sustained torque above the measured floor. Observe ordinary
        // stall before it preempts contact so a stopped jaw still reports the contact position.
        let idx = self.gripper_index;
        let q_g = ctx.commanded.get(idx).copied().unwrap_or(0.0);
        let m_g = ctx.measured.get(idx).copied().unwrap_or(0.0);
        let mv_g = ctx.measured_velocities.get(idx).copied().unwrap_or(0.0);
        let tau_g = ctx.torques.get(idx).copied().unwrap_or(0.0);
        let dir = self.close_dir();
        let grasping = self.request.command == GripperCommand::Close && self.request.grasp;
        if grasping && self.contact_rad.is_none() && ctx.feedback_fresh && !(stalled && ctx.gripper_force_capped) {
            let progress_window_s = gripper_progress_window_s(Some(self.planned_speed), 0.10);
            let eval = self.contact_detector.step_with_baseline_data(
                &GripperContactInput {
                    baseline: None,
                    contact_torque_nm: self.policy.contact_torque_nm,
                    max_close_torque_nm: self.policy.max_close_torque_nm,
                    ceiling_torque_estimate_nm: self.ceiling_torque_estimate_nm,
                    stopped_stall_nm: None,
                    measured_pos: m_g,
                    dir,
                    baseline_speed: mv_g.abs(),
                    window_speed: Some(self.planned_speed),
                    tau_abs: tau_g.abs(),
                    dt: ctx.dt,
                    torque_feedback: ctx.torque_feedback,
                    active: self.moved,
                },
                self.baseline.as_ref(),
            );
            let lag_hit = if (q_g - m_g) * dir >= GRIPPER_CONTACT_LAG_RAD && m_g.is_finite() {
                self.lag_window.update(m_g, dir, ctx.dt, progress_window_s).1
            } else {
                self.lag_window.reset();
                false
            };
            if lag_hit || eval.triggered {
                self.contact_rad = Some(m_g);
                self.contact_detector.reset();
                self.lag_window.reset();
                if let Some(raw) = self.planned_vel_raw {
                    let contact_raw = crate::model::DamiaoGripperDrive::quantize_vel_raw(GRIPPER_CONTACT_SPEED).max(1);
                    let next_raw = raw.min(contact_raw);
                    self.planned_vel_raw = Some(next_raw);
                    self.limit.max_velocity = crate::model::DamiaoGripperDrive::step_speed_f32(next_raw);
                } else {
                    self.limit.max_velocity = self.limit.max_velocity.min(GRIPPER_CONTACT_SPEED);
                }
                self.note_load(m_g);
                let tau = tau_g.abs();
                self.last_contact = Some(ContactInfo {
                    at_rad: m_g,
                    torque_nm: tau,
                    threshold_nm: eval.threshold_nm,
                    baseline_nm: eval.baseline_nm,
                    margin_nm: eval.baseline_nm.map(|b| tau - b),
                    source: if eval.triggered { ContactSource::Torque } else { ContactSource::Lag },
                    threshold_source: eval.threshold_source,
                });
            }
        } else {
            self.contact_detector.reset();
            self.lag_window.reset();
        }
    }
}
