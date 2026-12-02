use std::time::{Duration, Instant};

use super::{DetectionFrame, Orchestrator};
use crate::grasp::{MaskFocus, GRASP_PIPELINES};

pub(super) const GRASP_TRIGGER_WAIT_MS: u64 = 2500;
pub(super) const LATE_FRAME_WAIT_MS: u64 = 500;

fn tracking_wait_ms(remaining_ms: u64, reserve_late_poll: bool) -> u64 {
    // Adaptive tracking has a shared planning deadline. Leave at most one third of small
    // windows for the late-frame poll and HTTP overhead, without shrinking the legacy wait.
    let reserve_ms = if reserve_late_poll {
        (remaining_ms / 3).min(LATE_FRAME_WAIT_MS)
    } else {
        0
    };
    (remaining_ms - reserve_ms).min(GRASP_TRIGGER_WAIT_MS)
}

fn adaptive_trigger_timeout_ms(remaining_ms: u64, trigger_ms: u64) -> u64 {
    // Bound transport overhead separately from the provider's wait. Keep at least half
    // the reserve for late results even if the POST or its compatibility retry stalls.
    trigger_ms + ((remaining_ms - trigger_ms) / 2).min(100)
}

impl Orchestrator {
    pub(super) async fn trigger_tracking_frame(
        &self,
        after: Option<u64>,
        focus: &MaskFocus,
        not_before: Instant,
        deadline: Instant,
        reserve_late_poll: bool,
    ) -> Result<Option<DetectionFrame>, String> {
        let remaining_ms = || {
            deadline
                .saturating_duration_since(Instant::now())
                .as_millis() as u64
        };
        let budget_ms = remaining_ms();
        let trigger_ms = tracking_wait_ms(budget_ms, reserve_late_poll);
        if trigger_ms == 0 {
            return Ok(None);
        }
        let request = self
            .source
            .tracking_trigger(GRASP_PIPELINES, trigger_ms, Some(focus));
        let (frame, inference_ms) = if reserve_late_poll {
            let timeout_ms = adaptive_trigger_timeout_ms(budget_ms, trigger_ms);
            tokio::time::timeout(Duration::from_millis(timeout_ms), request)
                .await
                .unwrap_or(Ok((None, None)))?
        } else {
            request.await?
        };
        self.record_inference_time(inference_ms);
        if frame.is_some() {
            return Ok(frame);
        }
        let late_ms = remaining_ms().min(LATE_FRAME_WAIT_MS);
        if late_ms == 0 {
            return Ok(None);
        }
        // A late result is only useful if its capture time can prove it was taken after settle.
        // The caller applies the same time and frame ID checks as for a trigger.
        let identity = self.instance_id.as_deref().zip(self.generation);
        let (late, inference_ms) = self
            .source
            .tracking_next_frame(after, late_ms, identity, not_before)
            .await?;
        self.record_inference_time(inference_ms);
        Ok(late.filter(|frame| frame.policy_captured_at.is_some()))
    }

    fn record_inference_time(&self, inference_ms: Option<f64>) {
        if let Some(ms) = inference_ms {
            *self
                .last_inference_time_ms
                .lock()
                .expect("inference timing lock") = Some(ms);
        }
    }

    pub(super) fn no_frame_message(&self, message: &str) -> String {
        if !self.triggered {
            return message.to_owned();
        }
        let inference_ms = *self
            .last_inference_time_ms
            .lock()
            .expect("inference timing lock");
        let inference_ms =
            inference_ms.map_or_else(|| "unknown".to_owned(), |ms| format!("{ms:.1}"));
        format!("{message} (last inference_time_ms: {inference_ms})")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adaptive_trigger_budget_reserves_time_to_poll_after_a_timeout() {
        let short_window_trigger = tracking_wait_ms(1_000, true);
        assert_eq!(short_window_trigger, 667);
        assert_eq!(
            adaptive_trigger_timeout_ms(1_000, short_window_trigger),
            767
        );
        let capped_trigger = tracking_wait_ms(2_500, true);
        assert_eq!(capped_trigger, 2_000);
        assert_eq!(adaptive_trigger_timeout_ms(2_500, capped_trigger), 2_100);
        assert_eq!(tracking_wait_ms(0, true), 0);
        assert_eq!(tracking_wait_ms(5_500, false), 2_500);
    }
}
