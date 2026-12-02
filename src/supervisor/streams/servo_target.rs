use super::{copy_into, set_vec, SupervisorInner};

impl SupervisorInner {
    /// Clears the servo target, keeping its buffer for the next one (no free).
    pub(crate) fn release_servo_target(&mut self) {
        if std::mem::take(&mut self.servo_target_kin_hash) != 0 {
            self.gripper_stream_target = None;
            self.gripper_stream_contact = None;
            self.gripper_stream_contact_detector.reset();
            self.gripper_cap_ramp = None;
            let n = self.target_positions.len().min(self.commanded_positions.len());
            self.target_positions[..n].copy_from_slice(&self.commanded_positions[..n]);
        }
        if let Some(v) = self.servo_target.take() {
            self.bump_motion_generation();
            // the spare is empty (capacity 0) while a target holds the buffer: nothing is freed
            if v.capacity() >= self.servo_target_spare.capacity() { self.servo_target_spare = v; }
        }
    }

    /// Clear a target at a call site that previously discarded its buffer.
    pub(crate) fn discard_servo_target(&mut self) {
        if self.servo_target_kin_hash == 0 {
            self.servo_target = None;
        } else {
            self.release_servo_target();
        }
    }

    /// Sets the servo target, in the existing or the spare buffer (no allocation while one
    /// has the capacity).
    pub(in crate::supervisor) fn set_servo_target(&mut self, src: &[f32]) {
        self.servo_target_kin_hash = 0;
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
    pub(crate) fn stale_jog_hash(&self, kin_hash: u64) -> bool {
        kin_hash != 0 && (!self.rt_executor_owned || kin_hash != self.active_kin_hash)
    }

    /// Release stale arm and gripper intent before intake or either output stage reads it.
    pub(crate) fn fence_stale_model_target(&mut self) {
        if !self.stale_jog_hash(self.servo_target_kin_hash) {
            return;
        }
        self.release_servo_target();
        self.servo_settled_ticks.fill(0);
    }
}
