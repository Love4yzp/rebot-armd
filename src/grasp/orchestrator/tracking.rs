use std::time::{Duration, Instant};

use super::{DetectionFrame, Orchestrator, POLL};
use crate::grasp::{rescale_frame_to_cam, Detection, MaskFocus, Tracker, GRASP_PIPELINES};
use crate::macro_action::{fail, Stop};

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
    #[cfg(feature = "ibvs-mask")]
    /// Read one fresh exposure from either a streaming or triggered provider.
    pub(super) async fn next_mask_frame(
        &self,
        after: &mut Option<u64>,
        focus: &MaskFocus,
        not_before: Instant,
        lost_at: Instant,
    ) -> Result<DetectionFrame, Stop> {
        let until = self.deadline.min(lost_at);
        let read = async {
            tokio::time::sleep_until(not_before.into()).await;
            loop {
                self.check().await?;
                let frame = if self.triggered {
                    self.trigger_tracking_frame(*after, focus, not_before, until, false).await
                } else {
                    self.source.next_frame_strict(*after, 200).await
                }.map_err(|e| fail("DETECTION_UNAVAILABLE", e))?;
                if let Some(frame) = frame {
                    if self.generation.is_none() || self.generation != frame.model_generation
                        || self.instance_id.is_none() || self.instance_id != frame.instance_id
                        || frame.image_size_px != self.cam.size
                    {
                        return Err(fail("DETECTION_UNAVAILABLE", "vision provider or model changed during grasp"));
                    }
                    if Instant::now() >= until {
                        return Err(fail("TARGET_LOST", "IBVS lost_timeout_s elapsed"));
                    }
                    if after.is_none_or(|id| frame.frame_id > id) {
                        *after = Some(frame.frame_id);
                        // Receipt time cannot prove that a mask was captured after settling.
                        let now = Instant::now();
                        let fresh = frame.policy_captured_at.is_some_and(|at| at >= not_before && at <= frame.captured_at);
                        if fresh && frame.captured_at <= now {
                            self.check().await?;
                            return Ok(frame);
                        }
                    }
                }
                tokio::time::sleep(POLL).await;
            }
        };
        tokio::select! {
            result = read => result,
            _ = tokio::time::sleep_until(until.into()) => {
                self.check().await?;
                Err(fail("TARGET_LOST", self.no_frame_message("No fresh detection frame")))
            }
            stop = async { loop { tokio::time::sleep(POLL).await; self.check().await?; } } => stop,
        }
    }

    /// Next fresh frame (captured after `since` + settle delay) containing the target.
    /// TARGET_LOST when: frames keep arriving but all predate the settle time, `lost_timeout_s`
    /// after max(now, settle time) (stale frames do not extend it); no frame arrives for
    /// max(3 s, `lost_timeout_s`, two trigger waits plus 500 ms in triggered mode);
    /// fresh frames miss the target `lost_frames` times, or (streaming mode) for `lost_timeout_s`
    /// from max(call, settle time). In triggered mode only `lost_frames` counts: each frame is a
    /// capture on request (0.6..1.5 s on the device), so `lost_timeout_s` would end the
    /// observation after one or two frames (real B601-DM 2026-12-02: "not seen for 2 frames /
    /// 1.6 s" with `lost_frames` 5); the no-frame limit above bounds each wait.
    /// A match under another label than `tracker.label` is recorded ([`Self::record_label_flip`]).
    pub(super) async fn fresh_match(&self, tracker: &Tracker, since: Instant, after: &mut Option<u64>) -> Result<Detection, Stop> {
        let not_before = since + Duration::from_secs_f64(self.setup.settle_delay_s);
        let started = Instant::now();
        let observe_until = started.max(not_before) + Duration::from_secs_f64(self.setup.lost_timeout_s);
        let mut last_frame = if self.triggered { started.max(not_before) } else { started };
        let no_frame_limit = self.setup.lost_timeout_s.max(3.0);
        let no_frame_limit = if self.triggered {
            no_frame_limit.max((2 * GRASP_TRIGGER_WAIT_MS + LATE_FRAME_WAIT_MS) as f64 / 1000.0)
        } else {
            no_frame_limit
        };
        let mut unmatched = 0u32;
        let mut saw_untrusted_ts = false;
        loop {
            self.check().await?;
            let a = *after;
            let focus = MaskFocus {
                label: Some(tracker.label.clone()),
                box_norm: tracker.predicted,
                ttl_ms: 2000,
            };
            let get = async {
                if self.triggered {
                    // The triggered frame is taken once the arm has settled.
                    tokio::time::sleep(not_before.saturating_duration_since(Instant::now())).await;
                    let until = last_frame + Duration::from_secs_f64(no_frame_limit);
                    tokio::time::timeout_at(
                        until.into(),
                        self.trigger_tracking_frame(a, &focus, not_before, until, false),
                    ).await.unwrap_or(Ok(None))
                } else {
                    self.source.next_frame(a, 200).await
                }
            };
            let next = tokio::select! {
                r = get => r,
                _ = async { loop { tokio::time::sleep(POLL).await; if !self.alive().await { break; } } } => return Err(Stop::Cancelled),
            };
            let mut frame = match next {
                Ok(Some(frame)) => frame,
                Ok(None) => {
                    if saw_untrusted_ts && Instant::now() > observe_until {
                        return Err(fail(
                            "NO_WIDTH_EVIDENCE",
                            format!(
                                "No frame with a valid upstream timestamp (age_ms) arrived within {:.1} s",
                                self.setup.lost_timeout_s
                            ),
                        ));
                    }
                    if last_frame.elapsed().as_secs_f64() >= no_frame_limit {
                        return Err(fail("TARGET_LOST", self.no_frame_message("No detection frames arrived")));
                    }
                    continue;
                }
                Err(e) => return Err(fail("DETECTION_UNAVAILABLE", format!("Detection source failed: {e}"))),
            };
            if !self.same_models(&frame) { return Err(fail("DETECTION_UNAVAILABLE", "model changed during grasp")); }
            rescale_frame_to_cam(&mut frame, &self.cam);
            last_frame = Instant::now();
            if after.is_some_and(|a| frame.frame_id <= a) {
                if last_frame > observe_until {
                    if saw_untrusted_ts {
                        return Err(fail(
                            "NO_WIDTH_EVIDENCE",
                            format!(
                                "No frame with a valid upstream timestamp (age_ms) arrived within {:.1} s",
                                self.setup.lost_timeout_s
                            ),
                        ));
                    }
                    return Err(fail(
                        "TARGET_LOST",
                        format!("No new frame arrived after frame_id {} within {:.1} s", after.unwrap_or(0), self.setup.lost_timeout_s),
                    ));
                }
                tokio::time::sleep(POLL).await;
                continue;
            }
            *after = Some(frame.frame_id);
            // Gate evidence requires an upstream frame timestamp (`policy_captured_at.is_some()`,
            // derived from valid upstream `age_ms`): a receipt-time fallback cannot prove settle.
            if self.lens_known && frame.policy_captured_at.is_none() {
                saw_untrusted_ts = true;
                if last_frame > observe_until {
                    return Err(fail(
                        "NO_WIDTH_EVIDENCE",
                        format!(
                            "No frame with a valid upstream timestamp (age_ms) arrived within {:.1} s",
                            self.setup.lost_timeout_s
                        ),
                    ));
                }
                continue;
            }
            if frame.captured_at < not_before
                || frame.policy_captured_at.is_some_and(|pt| pt < not_before)
            {
                if last_frame > observe_until {
                    return Err(fail("TARGET_LOST", format!("No frame captured after the motion settled within {:.1} s", self.setup.lost_timeout_s)));
                }
                continue;
            }
            if let Some(d) = tracker.find(&frame, &self.setup) {
                if !d.label.eq_ignore_ascii_case(&tracker.label) { self.record_label_flip(&d.label).await; }
                return Ok(d);
            }
            unmatched += 1;
            let searched_s = Instant::now().saturating_duration_since(started.max(not_before)).as_secs_f64();
            let timed_out = !self.triggered && searched_s > self.setup.lost_timeout_s;
            if unmatched >= self.setup.lost_frames || timed_out {
                return Err(fail("TARGET_LOST", format!(
                    "Target '{}' not seen in {unmatched} fresh frames / {searched_s:.1} s after settle (lost_frames {}, lost_timeout_s {:.1}{})",
                    tracker.label, self.setup.lost_frames, self.setup.lost_timeout_s, if self.triggered { ", triggered: frames only" } else { "" })));
            }
        }
    }

    /// Counts a tracking match under another label than the request's and publishes the count
    /// and that label (`ActionStatus::label_flip`).
    pub(super) async fn record_label_flip(&self, label: &str) {
        let count = self.label_flips.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
        tracing::info!("Grasp {}: target matched as '{label}' ({count} frames under another label)", self.id);
        self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::LabelFlip {
            count,
            label: crate::rt_core::action_diag::ShortLabel::new_truncated(label),
        });
        self.update_action_if_legacy(|a| a.label_flip = Some(Box::new(crate::motion::LabelFlip { count, label: label.to_owned() }))).await;
    }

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
