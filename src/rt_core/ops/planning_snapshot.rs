use std::time::Instant;

use super::{ArmId, Authority, CommitCtx, CoreOps, PlanningSnapshot, SupervisorInner};

impl PlanningSnapshot {
    /// Reserve the vector storage before handing a snapshot request to the RT owner.
    pub(crate) fn with_joint_capacity(now: Instant, capacity: usize) -> Self {
        Self {
            arm: ArmId::LOCAL,
            published_seq: 0,
            authority: Authority::default(),
            measured: Vec::with_capacity(capacity),
            commanded: Vec::with_capacity(capacity),
            feedback_instants: Vec::with_capacity(capacity),
            feedback_seqs: Vec::with_capacity(capacity),
            feedback_queue_bounds: Vec::with_capacity(capacity),
            residual_torques: None,
            motion_active: false,
            config_inhibited: false,
            taken_at: now,
        }
    }
}

impl SupervisorInner {
    pub(crate) fn planning_snapshot_in(
        &self,
        ctx: &CommitCtx,
        mut snapshot: PlanningSnapshot,
    ) -> PlanningSnapshot {
        snapshot.arm = self.core.id();
        snapshot.published_seq = self.core.published_seq();
        snapshot.authority = self.authority(ctx);
        snapshot
            .measured
            .extend_from_slice(&self.measured_positions);
        snapshot
            .commanded
            .extend_from_slice(&self.commanded_positions);
        snapshot
            .feedback_instants
            .extend_from_slice(self.core.feedback().instants());
        snapshot
            .feedback_seqs
            .extend_from_slice(self.core.feedback().seqs());
        snapshot
            .feedback_queue_bounds
            .extend_from_slice(&self.joint_feedback_queue_bounds);
        snapshot.residual_torques = self.residual_torques;
        snapshot.motion_active = self.active_trajectory.is_some();
        snapshot.config_inhibited = self.core.motion_inhibited_by_config();
        snapshot.taken_at = ctx.now;
        snapshot
    }
}
