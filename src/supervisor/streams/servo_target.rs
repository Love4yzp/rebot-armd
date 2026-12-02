use super::{copy_into, set_vec, SupervisorInner};

impl SupervisorInner {
    /// End the servo reference and any tagged jaw intent on an abort or supersession.
    pub(crate) fn release_servo_target(&mut self) {
        self.release_servo_arm_target();
        if self.gripper_stream_kin_hash != 0 {
            self.release_tagged_jaw();
        }
    }

    /// Successful settle may leave the jaw regulating until the stream ends.
    pub(in crate::supervisor) fn release_servo_arm_target(&mut self) {
        self.servo_target_kin_hash = 0;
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
        } else {
            self.release_servo_target();
        }
    }

    /// Sets the servo target, in the existing or the spare buffer (no allocation while one
    /// has the capacity).
    pub(in crate::supervisor) fn set_servo_target(&mut self, src: &[f32], kin_hash: u64) {
        self.servo_target_kin_hash = kin_hash;
        self.gripper_stream_kin_hash = if self.gripper_stream_target.is_some() { kin_hash } else { 0 };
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
    }

    pub(crate) fn stale_jog_hash(&self, kin_hash: u64) -> bool {
        kin_hash != 0 && (!self.rt_executor_owned || kin_hash != self.active_kin_hash)
    }

    pub(in crate::supervisor) fn has_tagged_servo_intent(&self) -> bool {
        self.servo_target_kin_hash != 0 || self.gripper_stream_kin_hash != 0
    }

    fn release_tagged_jaw(&mut self) {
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
        if self.stale_jog_hash(self.servo_target_kin_hash) {
            self.release_servo_target();
            let n = self.target_positions.len().min(self.commanded_positions.len());
            self.target_positions[..n].copy_from_slice(&self.commanded_positions[..n]);
            self.servo_settled_ticks.fill(0);
        } else if self.stale_jog_hash(self.gripper_stream_kin_hash) {
            self.release_tagged_jaw();
        } else {
            return;
        }
        self.j7_admitted_stamp = None;
    }
}
