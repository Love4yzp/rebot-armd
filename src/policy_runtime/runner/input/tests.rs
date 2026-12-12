use super::*;
use crate::policy_runtime::manifest::VisionStalePolicy;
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
    assert_eq!(step.chunk_source, ChunkSource::from_joint(oldest, None));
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
