use super::*;
use crate::grasp::{BoxFuture, Detection};
use crate::policy_runtime::manifest::{
    VisionLayout, VisionSourceKind, VisionStalePolicy, VisionTargetLostPolicy,
};
use crate::policy_runtime::vision::{
    DetectorTargetIdentity, PolicyVisionFrame, PolicyVisionSource,
};
use std::sync::{Arc, Mutex};
use std::time::Duration;

fn sampler() -> InputSampler<'static> {
    InputSampler {
        action_id: 27,
        embedding_spec: None,
        embedding_hub: None,
        emb_run_started_ms: 0,
        detector: None,
        run_started_at: Instant::now(),
        locked_generation: None,
        locked_continuity_epoch: None,
        max_source_joint_age_ms: 80,
        max_source_vision_age_ms: None,
        horizon_ms: 40,
    }
}

#[test]
fn joint_only_source_uses_oldest_sample_without_double_counting_age() {
    let captured = Instant::now();
    let oldest = captured - Duration::from_millis(19);
    let step = sampler()
        .sample(None, oldest, captured, Some((3, 19)))
        .unwrap();
    assert_eq!(step.chunk_source.joint_captured_at, oldest);
    assert_eq!(step.chunk_source.joint_base_age_ms, None);
    assert_eq!(step.chunk_source.vision_captured_at, None);
    assert_eq!(step.chunk_source.vision_generation, None);
    assert_eq!(step.chunk_source.vision_target, None);
    assert_eq!(step.chunk_source.embedding_ticket, None);
    assert_eq!(step.chunk_source.infer_seq, 0);
    assert_eq!(step.chunk_source.joint_age_ms(captured), 19);
    assert!(step.vision_features.is_none() && step.vision_frame_id.is_none());
    assert!(step.emb_mapped_and_unc_ms.is_none());
    let limits = step.freshness_limits;
    assert!(limits.now >= captured);
    assert_eq!(limits.max_source_joint_age_ms, 80);
    assert_eq!(limits.horizon_ms, 40);
    assert!(limits.max_source_vision_age_ms.is_none() && limits.live_ticket_ctx.is_none());
}

#[test]
fn embedding_lease_loss_precedes_broken_continuity_and_hold_does_not_lock_epoch() {
    let hub = VideoEmbeddingHub::new();
    hub.set_test_now_ms(Some(1_000));
    let spec = VideoEmbeddingSpec {
        embedding_dim: 1,
        history_len: 1,
        max_staleness_ms: 200,
        max_window_span_ms: 200,
        fps_staleness_budget_ms: None,
        encoder_artifact_sha256: "a".repeat(64),
        preprocess_config_sha256: "b".repeat(64),
        embedding_norm: None,
        on_stale: VisionStalePolicy::Stop,
    };
    let mut input = InputSampler {
        embedding_spec: Some(&spec),
        embedding_hub: Some(&hub),
        emb_run_started_ms: hub.now_armd_ms(),
        locked_continuity_epoch: Some(7),
        ..sampler()
    };
    let now = Instant::now();
    assert!(matches!(
        input.sample(None, now, now, None),
        Err(InputRefusal::Stop(
            "LEASE_LOST",
            Cow::Borrowed("Control lease lost or expired before embedding step")
        ))
    ));
    assert!(matches!(
        input.sample(Some(3), now, now, None),
        Err(InputRefusal::Stop("HANDSHAKE_EXPIRED", _))
    ));
    assert_eq!(input.locked_continuity_epoch, Some(7));
    input.locked_continuity_epoch = None;
    assert!(matches!(
        input.sample(Some(3), now, now, None),
        Err(InputRefusal::Hold)
    ));
    assert_eq!(input.locked_continuity_epoch, None);
    hub.advance_test_now_ms(201);
    assert!(matches!(
        input.sample(Some(3), now, now, None),
        Err(InputRefusal::Stop("HANDSHAKE_REQUIRED", _))
    ));
}

struct MockDetectorSource {
    next: Mutex<Option<PolicyVisionFrame>>,
}

impl PolicyVisionSource for MockDetectorSource {
    fn next_frame<'a>(
        &'a self,
        after_frame_id: u64,
        _wait_ms: u64,
    ) -> BoxFuture<'a, Result<Option<PolicyVisionFrame>, String>> {
        let frame = self
            .next
            .lock()
            .unwrap()
            .clone()
            .filter(|f| f.frame_id > after_frame_id);
        Box::pin(async move { Ok(frame) })
    }
}

fn detector_spec() -> VisionFeatureSpec {
    VisionFeatureSpec {
        source: VisionSourceKind::Detector,
        layout: VisionLayout::Top1BoxNormV1,
        target_label: Some("cup".into()),
        min_score: 0.5,
        max_staleness_ms: 250,
        max_sync_skew_ms: 15,
        on_target_lost: VisionTargetLostPolicy::Hold,
        on_stale: VisionStalePolicy::Stop,
        require_model_generation: true,
    }
}

fn sample_detection(label: &str, score: f64, box_norm: [f64; 4]) -> Detection {
    Detection {
        label: label.into(),
        score,
        raw_score_valid: true,
        box_norm,
        angle_deg: None,
        angle_conf: None,
        grasp_width_px: None,
        mask_focus: false,
        disp_fg: None,
        disp_bg: None,
        depth_conf: None,
        length_px: None,
        jaw_clear: None,
        depth_angle_deg: None,
        depth_angle_conf: None,
        depth_width_px: None,
        contour_norm: None,
    }
}

#[tokio::test]
async fn detector_vision_branch_handles_hold_ready_sync_and_stop() {
    let source = Arc::new(MockDetectorSource {
        next: Mutex::new(None),
    });
    let collector = VisionFeatureCollector::start(source.clone(), 10);
    let spec = detector_spec();
    let mut input = InputSampler {
        detector: Some((&spec, &collector)),
        max_source_vision_age_ms: Some(250),
        ..sampler()
    };

    // 1. Hold before any frame arrives (within max_staleness_ms), without locking generation.
    let now = Instant::now();
    assert!(matches!(
        input.sample(None, now, now, Some((0, 0))),
        Err(InputRefusal::Hold)
    ));
    assert_eq!(input.locked_generation, None);

    // 2. Ready: vision frame captured 50ms ago; proprioception captured 30ms ago with
    //    base age range (15, 25) -> synced range (~45, ~55), skew ~5ms <= 15ms.
    let vision_captured_at = Instant::now() - Duration::from_millis(50);
    let box_norm = [0.2, 0.3, 0.6, 0.7];
    *source.next.lock().unwrap() = Some(PolicyVisionFrame {
        frame_id: 11,
        captured_at: Some(vision_captured_at),
        detections: vec![sample_detection("cup", 0.9, box_norm)],
        model_generation: Some(42),
    });
    tokio::time::timeout(Duration::from_secs(1), async {
        while collector.latest().as_ref().map(|f| f.frame_id) != Some(11) {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .expect("collector should receive frame 11");

    let prop_captured_at = Instant::now() - Duration::from_millis(30);
    let oldest = prop_captured_at - Duration::from_millis(25);
    let step = input
        .sample(None, oldest, prop_captured_at, Some((15, 25)))
        .expect("synced detector frame must succeed");

    let expected_target = DetectorTargetIdentity::from_detection(None, "cup", box_norm);
    assert_eq!(step.vision_frame_id, Some(11));
    assert_eq!(step.vision_features.as_ref().map(Vec::len), Some(6));
    assert_eq!(input.locked_generation, Some(42));
    assert_eq!(step.chunk_source.vision_generation, Some(42));
    assert_eq!(step.chunk_source.vision_captured_at, Some(vision_captured_at));
    assert_eq!(step.chunk_source.vision_target, Some(expected_target));
    assert_eq!(step.freshness_limits.vision_generation, Some(42));
    assert_eq!(step.freshness_limits.vision_target, Some(expected_target));

    // 3. Stop when model_generation changes after being locked.
    let fresh_vision_at = Instant::now() - Duration::from_millis(10);
    *source.next.lock().unwrap() = Some(PolicyVisionFrame {
        frame_id: 12,
        captured_at: Some(fresh_vision_at),
        detections: vec![sample_detection("cup", 0.9, box_norm)],
        model_generation: Some(43),
    });
    tokio::time::timeout(Duration::from_secs(1), async {
        while collector.latest().as_ref().map(|f| f.frame_id) != Some(12) {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .expect("collector should receive frame 12");

    let now = Instant::now();
    assert!(matches!(
        input.sample(None, now, now, Some((10, 10))),
        Err(InputRefusal::Stop("VISION_GENERATION_CHANGED", _))
    ));
    assert_eq!(input.locked_generation, Some(42));
}
