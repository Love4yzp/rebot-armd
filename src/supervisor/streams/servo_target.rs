use std::time::Instant;

use super::{copy_into, set_vec, SupervisorInner};

impl SupervisorInner {
    /// End the servo reference and any tagged jaw intent on an abort or supersession.
    pub(crate) fn release_servo_target(&mut self) {
        self.release_servo_arm_target();
        if self.gripper_stream_kin_hash != 0 || self.gripper_stream_jog_armed != 0 {
            self.release_tagged_jaw();
        }
    }

    /// Successful settle may leave the jaw regulating until the stream ends.
    pub(in crate::supervisor) fn release_servo_arm_target(&mut self) {
        self.servo_target_kin_hash = 0;
        self.servo_target_jog_armed = 0;
        self.servo_target_jog_seq = 0;
        self.servo_target_jog_lease_gen = 0;
        self.servo_target_inactivity_deadline = None;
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
            self.servo_target_inactivity_deadline = None;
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
        if jog_armed == 0 && (self.servo_target_jog_armed != 0 || self.gripper_stream_jog_armed != 0) {
            #[cfg(not(target_arch = "wasm32"))]
            self.core.hub().jog_fence().advance(crate::rt_core::jog_fence::JogCauseCode::Superseded);
        }
        self.servo_target_kin_hash = kin_hash;
        self.servo_target_jog_armed = jog_armed;
        self.servo_target_jog_seq = jog_seq;
        self.servo_target_jog_lease_gen = jog_lease_gen;
        self.servo_target_inactivity_deadline = inactivity_deadline;
        self.gripper_stream_kin_hash = if self.gripper_stream_target.is_some() { kin_hash } else { 0 };
        self.gripper_stream_jog_armed = if self.gripper_stream_target.is_some() { jog_armed } else { 0 };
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
        self.gripper_stream_jog_armed = 0;
    }

    pub(crate) fn stale_jog_hash(&self, kin_hash: u64) -> bool {
        kin_hash != 0 && (!self.rt_executor_owned || kin_hash != self.active_kin_hash)
    }

    pub(in crate::supervisor) fn has_tagged_servo_intent(&self) -> bool {
        self.servo_target_kin_hash != 0
            || self.gripper_stream_kin_hash != 0
            || self.servo_target_jog_armed != 0
            || self.gripper_stream_jog_armed != 0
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

    /// Release stale arm and gripper intent before intake or either output stage reads it.
    pub(crate) fn fence_stale_model_target(&mut self) {
        let armed = if self.stale_jog_hash(self.servo_target_kin_hash) {
            let armed = self.servo_target_jog_armed;
            self.release_servo_target();
            let n = self.target_positions.len().min(self.commanded_positions.len());
            self.target_positions[..n].copy_from_slice(&self.commanded_positions[..n]);
            self.servo_settled_ticks.fill(0);
            armed
        } else if self.stale_jog_hash(self.gripper_stream_kin_hash) {
            let armed = self.gripper_stream_jog_armed;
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
