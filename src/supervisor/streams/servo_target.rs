use std::time::Instant;

use super::{copy_into, set_vec, SupervisorInner};

/// Owner-side RT state for retained jog targets, gesture inactivity timeout, and echo.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct JogTargetState {
    pub(crate) target_armed: u64,
    pub(crate) target_seq: u32,
    pub(crate) target_lease_gen: u64,
    pub(crate) gripper_armed: u64,
    /// Gesture-level inactivity deadline `(armed, deadline)` that survives single-target settle.
    pub(crate) active_inactivity: Option<(u64, Instant)>,
    pub(crate) echo: Option<crate::model::JogEcho>,
    pub(crate) feetech_accepted_echo: Option<crate::model::JogEcho>,
}

impl SupervisorInner {
    /// End the servo reference and any tagged jaw intent on an abort or supersession.
    pub(crate) fn release_servo_target(&mut self) {
        self.release_servo_arm_target();
        self.jog_rt.active_inactivity = None;
        if self.gripper_stream_kin_hash != 0 || self.jog_rt.gripper_armed != 0 {
            self.release_tagged_jaw();
        }
    }

    /// Successful settle may leave the jaw regulating and preserves gesture-level inactivity
    /// tracking until the gesture ends or times out.
    pub(in crate::supervisor) fn release_servo_arm_target(&mut self) {
        self.servo_target_kin_hash = 0;
        self.jog_rt.target_armed = 0;
        self.jog_rt.target_seq = 0;
        self.jog_rt.target_lease_gen = 0;
        if let Some(v) = self.servo_target.take() {
            self.bump_motion_generation();
            // the spare is empty (capacity 0) while a target holds the buffer: nothing is freed
            if v.capacity() >= self.servo_target_spare.capacity() { self.servo_target_spare = v; }
        }
    }

    /// Clear a target at a call site that previously discarded its buffer.
    pub(crate) fn discard_servo_target(&mut self) {
        if !self.has_tagged_servo_intent() {
            self.servo_target = None;
            self.jog_rt.active_inactivity = None;
        } else {
            self.release_servo_target();
        }
    }

    /// Sets the servo target, in the existing or the spare buffer (no allocation while one
    /// has the capacity).
    pub(in crate::supervisor) fn set_servo_target(&mut self, src: &[f32], kin_hash: u64) {
        self.set_servo_target_with_jog(src, kin_hash, 0, 0, 0, None);
    }

    /// Sets the servo target along with optional jog-gesture metadata (0 = non-jog).
    /// Installing a non-jog servo target over a retained jog-tagged target advances `jog_gen`.
    pub(in crate::supervisor) fn set_servo_target_with_jog(
        &mut self,
        src: &[f32],
        kin_hash: u64,
        jog_armed: u64,
        jog_seq: u32,
        jog_lease_gen: u64,
        inactivity_deadline: Option<Instant>,
    ) {
        if jog_armed == 0
            && (self.jog_rt.target_armed != 0
                || self.jog_rt.gripper_armed != 0
                || self.jog_rt.active_inactivity.is_some())
        {
            #[cfg(not(target_arch = "wasm32"))]
            self.core.hub().jog_fence().advance(crate::rt_core::jog_fence::JogCauseCode::Superseded);
            self.jog_rt.active_inactivity = None;
        }
        self.servo_target_kin_hash = kin_hash;
        self.jog_rt.target_armed = jog_armed;
        self.jog_rt.target_seq = jog_seq;
        self.jog_rt.target_lease_gen = jog_lease_gen;
        if jog_armed != 0 {
            self.jog_rt.active_inactivity = inactivity_deadline.map(|d| (jog_armed, d));
        }
        self.gripper_stream_kin_hash = if self.gripper_stream_target.is_some() { kin_hash } else { 0 };
        self.jog_rt.gripper_armed = if self.gripper_stream_target.is_some() { jog_armed } else { 0 };
        if self.servo_target.is_none() {
            self.bump_motion_generation();
            let mut v = std::mem::take(&mut self.servo_target_spare);
            copy_into(&mut v, src);
            self.servo_target = Some(v);
        } else {
            set_vec(&mut self.servo_target, src);
        }
    }
}

impl SupervisorInner {
    pub(in crate::supervisor) fn clear_gripper_stream_target(&mut self) {
        self.gripper_stream_target = None;
        self.gripper_stream_kin_hash = 0;
        self.jog_rt.gripper_armed = 0;
    }

    pub(crate) fn stale_jog_hash(&self, kin_hash: u64) -> bool {
        kin_hash != 0 && (!self.rt_executor_owned || kin_hash != self.active_kin_hash)
    }

    pub(in crate::supervisor) fn has_tagged_servo_intent(&self) -> bool {
        self.servo_target_kin_hash != 0
            || self.gripper_stream_kin_hash != 0
            || self.jog_rt.target_armed != 0
            || self.jog_rt.gripper_armed != 0
    }

    pub(in crate::supervisor) fn release_tagged_jaw(&mut self) {
        self.clear_gripper_stream_target();
        self.gripper_stream_contact = None;
        self.gripper_stream_contact_detector.reset();
        if let Some((target, command)) = self.config.gripper_index().and_then(|g| {
            self.target_positions.get_mut(g).zip(self.commanded_positions.get(g))
        }) {
            *target = *command;
        }
    }

    /// Enforces the jog fence and gesture-level inactivity deadline before gripper regulation
    /// or any reference/Feetech step reads retained targets (0 alloc, 0 lock).
    pub(crate) fn fence_jog_targets_rt(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let cur = self.core.hub().jog_fence().current();
            if let Some((armed, deadline)) = self.jog_rt.active_inactivity {
                if armed != cur {
                    self.jog_rt.active_inactivity = None;
                } else if Instant::now() > deadline {
                    self.jog_rt.active_inactivity = None;
                    if self.servo_target.is_some() || self.has_tagged_servo_intent() {
                        self.release_servo_target();
                        self.servo_settled_ticks.fill(0);
                    }
                    let _ = self
                        .core
                        .hub()
                        .jog_fence()
                        .abort(armed, crate::rt_core::jog_fence::JogCauseCode::MotionTimeout);
                }
            }
            let cur = self.core.hub().jog_fence().current();
            if self.jog_rt.target_armed != 0 && self.jog_rt.target_armed != cur {
                self.release_servo_target();
                self.servo_settled_ticks.fill(0);
            } else if self.jog_rt.gripper_armed != 0 && self.jog_rt.gripper_armed != cur {
                self.release_tagged_jaw();
            }
        }
    }

    /// Enforces stale-model and jog fences before gripper regulation or reference stepping.
    pub(crate) fn fence_tick_targets_rt(&mut self, fenced_before_intake: bool) {
        if !fenced_before_intake {
            self.fence_stale_model_target();
        }
        self.fence_jog_targets_rt();
    }

    /// Release stale arm and gripper intent before intake or either output stage reads it.
    pub(crate) fn fence_stale_model_target(&mut self) {
        let armed = if self.stale_jog_hash(self.servo_target_kin_hash) {
            let armed = self.jog_rt.target_armed;
            self.release_servo_target();
            let n = self.target_positions.len().min(self.commanded_positions.len());
            self.target_positions[..n].copy_from_slice(&self.commanded_positions[..n]);
            self.servo_settled_ticks.fill(0);
            armed
        } else if self.stale_jog_hash(self.gripper_stream_kin_hash) {
            let armed = self.jog_rt.gripper_armed;
            self.release_tagged_jaw();
            armed
        } else {
            return;
        };
        #[cfg(not(target_arch = "wasm32"))]
        {
            let fence = self.core.hub().jog_fence();
            if armed != 0 {
                let _ = fence.abort(armed, crate::rt_core::jog_fence::JogCauseCode::ModelStale);
            } else {
                fence.advance(crate::rt_core::jog_fence::JogCauseCode::ModelStale);
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = armed;
        self.j7_admitted_stamp = None;
    }
}
