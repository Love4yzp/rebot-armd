use super::*;

pub(crate) struct ReplayStepState(Phase);

impl ReplayMotion {
    pub(crate) fn step_state(&self) -> Option<ReplayStepState> {
        if matches!(&self.phase, Phase::Approach(trajectory) if trajectory.polynomials.is_heap()) {
            return None;
        }
        Some(ReplayStepState(self.phase.clone()))
    }

    pub(crate) fn set_step_state(&mut self, state: ReplayStepState) {
        self.phase = state.0;
    }

    /// True when dropping this replay motion would free heap memory.
    pub fn has_heap_storage(&self) -> bool {
        matches!(self.episode, ReplayEpisode::Owned(_))
            || matches!(self.samples, ReplaySamples::Owned(_))
            || self.tag.is_some()
            || matches!(&self.phase, Phase::Approach(q) if q.polynomials.is_heap())
    }
}
