//! Synchronous input sampling shared by both runners. Each runner still owns its
//! snapshot, Hold/Stop side effects and the final commit-time revalidation.
use std::borrow::Cow;
use std::time::Instant;

use super::super::manifest::{VideoEmbeddingSpec, VisionFeatureSpec};
use super::super::vision::{
    evaluate_vision_frame, EmbeddingSampleDecision, VideoEmbeddingHub, VisionFeatureCollector,
    VisionStepDecision,
};
use super::{ChunkFreshnessLimits, ChunkSource, InferenceTicket, TicketVerificationContext};

pub(super) struct InputSampler<'a> {
    pub action_id: u64,
    pub embedding_spec: Option<&'a VideoEmbeddingSpec>,
    pub embedding_hub: Option<&'a VideoEmbeddingHub>,
    pub emb_run_started_ms: u64,
    pub detector: Option<(&'a VisionFeatureSpec, &'a VisionFeatureCollector)>,
    pub run_started_at: Instant,
    pub locked_generation: Option<u64>,
    pub locked_continuity_epoch: Option<u64>,
    pub max_source_joint_age_ms: u64,
    pub max_source_vision_age_ms: Option<u64>,
    pub horizon_ms: u64,
}

pub(super) struct StepInput {
    pub vision_features: Option<Vec<f32>>,
    pub vision_frame_id: Option<u64>,
    pub emb_mapped_and_unc_ms: Option<(u64, u64)>,
    pub chunk_source: ChunkSource,
    pub freshness_limits: ChunkFreshnessLimits,
}

#[derive(Debug)]
pub(super) enum InputRefusal {
    Hold,
    Stop(&'static str, Cow<'static, str>),
}

impl InputSampler<'_> {
    pub fn sample(
        &mut self,
        lease_generation: Option<u64>,
        oldest_input_at: Instant,
        captured_at: Instant,
        prop_age_range_ms: Option<(u64, u64)>,
    ) -> Result<StepInput, InputRefusal> {
        use InputRefusal::{Hold, Stop};

        // The oldest timestamp already accounts for driver-reported joint age.
        let mut source = ChunkSource::from_joint(oldest_input_at, None);
        let mut emb_mapped_and_unc_ms = None;
        let (vision_features, vision_frame_id) =
            if let (Some(spec), Some(hub)) = (self.embedding_spec, self.embedding_hub) {
                let lease = lease_generation.ok_or(Stop(
                    "LEASE_LOST",
                    "Control lease lost or expired before embedding step".into(),
                ))?;
                let win = match hub.sample_window_with_continuity(
                    spec,
                    self.emb_run_started_ms,
                    self.locked_continuity_epoch,
                ) {
                    EmbeddingSampleDecision::Ready(win) => win,
                    EmbeddingSampleDecision::Hold => return Err(Hold),
                    EmbeddingSampleDecision::Stop { reason, message } => {
                        return Err(Stop(reason, message.into()))
                    }
                };
                self.locked_continuity_epoch
                    .get_or_insert(win.handshake_continuity_epoch);
                source.embedding_ticket = Some(InferenceTicket::new(
                    self.action_id,
                    lease,
                    win.producer_epoch,
                    win.model_generation,
                    win.invalidation_generation,
                    win.clock_handshake_generation,
                    win.clock_handshake_expires_at_ms,
                    win.window_newest_deadline_ms,
                    win.window_oldest_deadline_ms,
                ));
                emb_mapped_and_unc_ms =
                    Some((win.newest_oldest_mapped_at_ms, win.effective_uncertainty_ms));
                (Some(win.features), Some(win.newest_frame_id))
            } else if let Some((spec, collector)) = self.detector {
                let frame = collector.latest();
                let now = Instant::now();
                let elapsed = now
                    .saturating_duration_since(captured_at)
                    .as_millis()
                    .min(u64::MAX as u128) as u64;
                let ages = prop_age_range_ms
                    .map(|(lo, hi)| (lo.saturating_add(elapsed), hi.saturating_add(elapsed)));
                match evaluate_vision_frame(
                    frame.as_ref(),
                    spec,
                    self.run_started_at,
                    now,
                    ages,
                    &mut self.locked_generation,
                ) {
                    VisionStepDecision::Ready {
                        features,
                        frame_id,
                        target_identity,
                        ..
                    } => {
                        source.vision_captured_at = frame.as_ref().and_then(|f| f.captured_at);
                        source.vision_target = Some(target_identity);
                        (Some(features.to_vec()), Some(frame_id))
                    }
                    VisionStepDecision::Hold => return Err(Hold),
                    VisionStepDecision::Stop { reason, message } => {
                        return Err(Stop(reason, message.into()))
                    }
                }
            } else {
                (None, None)
            };
        source.vision_generation = self.locked_generation;
        let live_ticket_ctx = self.live_ticket_context(lease_generation);
        Ok(StepInput {
            vision_features,
            vision_frame_id,
            emb_mapped_and_unc_ms,
            chunk_source: source,
            freshness_limits: ChunkFreshnessLimits {
                now: Instant::now(),
                max_source_joint_age_ms: self.max_source_joint_age_ms,
                max_source_vision_age_ms: self.max_source_vision_age_ms,
                horizon_ms: self.horizon_ms,
                vision_generation: source.vision_generation,
                vision_target: source.vision_target,
                live_ticket_ctx,
            },
        })
    }

    fn live_ticket_context(
        &self,
        lease_generation: Option<u64>,
    ) -> Option<TicketVerificationContext> {
        self.embedding_hub.map(|hub| {
            let guard = hub.lock_for_commit();
            let live = guard.live_ticket_state();
            TicketVerificationContext {
                policy_instance_id: live.policy_instance_id,
                lease_generation,
                producer_epoch: live.producer_epoch,
                model_generation: live.model_generation,
                invalidation_generation: live.invalidation_generation,
                clock_handshake_generation: live.clock_handshake_generation,
                now_armd_ms: live.now_armd_ms,
            }
        })
    }
}

#[cfg(test)]
mod tests;
