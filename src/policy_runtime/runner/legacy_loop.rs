use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::safety::SafetyState;
use crate::supervisor::ArmSupervisor;

use super::super::manifest::{validate_chunking_horizon, VisionStalePolicy};
use super::super::vision::{embedding_hub_for_supervisor, PolicyVisionSource, VisionFeatureCollector};
use super::super::PolicyError;
use super::{runner_fps, UnbindGuard};
use super::chunk_ring::ChunkRunContext;
use super::input::{InputRefusal, InputSampler, StepInput};
use super::commit_gate::{
    active_run_lease_generation, evaluate_final_commit_gate, verify_embedding_release_gate,
    FinalCommitGateOutcome,
};
use super::prepared::PreparedPolicy;
use super::types::{
    max_cached_chunk_source_age_ms, max_policy_input_age_ms, period_us_for_fps,
};

/// Spawn the async policy runner task that executes inference outside the supervisor lock and
/// submits targets via `SupervisorInner::policy_step_with_vision`.
pub fn spawn_policy_runner(
    supervisor: Arc<ArmSupervisor>,
    action_id: u64,
    mut prepared: PreparedPolicy,
    fps: f64,
    deadline: Option<Instant>,
    vision_source: Option<Arc<dyn PolicyVisionSource>>,
    sandbox: Option<Arc<crate::api::sandbox::SandboxState>>,
) -> tokio::task::JoinHandle<()> {
    let video_embedding_spec = prepared.contract().video_embedding.clone();
    let vision_spec = prepared.contract().vision.clone();
    if video_embedding_spec.is_none() && vision_spec.is_some() && vision_source.is_none() {
        return tokio::spawn(async move {
            let mut inner = supervisor.inner().write().await;
            inner.fail_policy_run(
                action_id,
                "VISION_UNAVAILABLE",
                "Policy requires vision input, but no vision source is available",
            );
        });
    }

    let clamped_fps = runner_fps(fps);
    if let Err(err) = validate_chunking_horizon(prepared.contract().chunking, clamped_fps) {
        return tokio::spawn(async move {
            let mut inner = supervisor.inner().write().await;
            inner.fail_policy_run(action_id, "INVALID_POLICY", err.to_string());
        });
    }
    let period = Duration::from_secs_f64(1.0 / clamped_fps);
    let is_chunked = prepared.contract().chunking.chunk_size > 1;
    let replan_every = prepared.contract().chunking.replan_every;
    let horizon_ms = ((replan_every as f64) * (1000.0 / clamped_fps))
        .round()
        .max(0.0) as u64;
    let max_fresh_joint_age_ms = max_policy_input_age_ms(clamped_fps);
    let max_source_joint_age_ms = max_cached_chunk_source_age_ms(clamped_fps, replan_every);
    let max_fresh_vision_age_ms = vision_spec.as_ref().map(|s| s.max_staleness_ms);
    let max_source_vision_age_ms = vision_spec
        .as_ref()
        .map(|s| s.max_staleness_ms.saturating_add(horizon_ms));
    let tokio_dl = deadline.map(tokio::time::Instant::from_std);

    tokio::spawn(async move {
        let embedding_hub = video_embedding_spec
            .as_ref()
            .map(|_| embedding_hub_for_supervisor(&supervisor));

        let _unbind_guard = {
            let mut inner = supervisor.inner().write().await;
            if !inner.is_policy_run_active(action_id) {
                return;
            }
            if let (Some(ref emb), Some(gate)) = (
                &video_embedding_spec,
                inner.active_policy_release_gate(action_id),
            ) {
                if let Err(msg) = verify_embedding_release_gate(gate, emb) {
                    inner.fail_policy_run(action_id, "RELEASE_GATE_INVALID", msg);
                    return;
                }
            }
            inner.set_policy_max_input_age(action_id, max_policy_input_age_ms(clamped_fps));
            inner.set_policy_period_us(action_id, period_us_for_fps(clamped_fps));
            inner.set_policy_residual_enabled(action_id, prepared.residual_enabled());
            let (max_vision_age_ms, hold_on_stale) = match (&video_embedding_spec, &vision_spec) {
                (Some(emb), _) => (Some(emb.effective_staleness_ms_for_fps(clamped_fps)), emb.on_stale == VisionStalePolicy::Hold),
                (None, Some(spec)) => (Some(spec.max_staleness_ms), spec.on_stale == VisionStalePolicy::Hold),
                (None, None) => (None, false),
            };
            inner.set_policy_max_vision_age(action_id, max_vision_age_ms, hold_on_stale);
            let authorization = inner.policy_run.as_ref().map(|r| r.authorization.clone());

            embedding_hub
                .as_ref()
                .zip(video_embedding_spec.as_ref())
                .map(|(hub, spec)| {
                    hub.bind_policy(action_id, spec.clone(), clamped_fps);
                    if let Some(a) = authorization { hub.bind_target_authorization(action_id, a); }
                    UnbindGuard {
                        hub: hub.clone(),
                        action_id,
                    }
                })
        };
        let emb_run_started_ms = embedding_hub
            .as_ref()
            .map_or(0, |h| h.now_armd_ms());

        let collector = if video_embedding_spec.is_none() {
            vision_spec.as_ref().zip(vision_source).map(|(spec, src)| {
                let wait_ms = (spec.max_staleness_ms / 4).clamp(10, 50);
                VisionFeatureCollector::start(src, wait_ms)
            })
        } else {
            None
        };
        let mut sampler = InputSampler {
            action_id,
            embedding_spec: video_embedding_spec.as_ref(),
            embedding_hub: embedding_hub.as_deref(),
            emb_run_started_ms,
            detector: vision_spec.as_ref().zip(collector.as_ref()),
            run_started_at: Instant::now(),
            locked_generation: None,
            locked_continuity_epoch: embedding_hub.as_ref().and_then(|h| h.active_continuity_epoch()),
            max_source_joint_age_ms,
            max_source_vision_age_ms,
            horizon_ms,
        };

        let interval_origin = tokio::time::Instant::now();
        let interval_origin_std = interval_origin.into_std();
        let mut interval = tokio::time::interval_at(interval_origin, period);
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        let period_ns = period.as_nanos().max(1);
        let mut last_committed_period: Option<u64> = None;

        loop {
            if let Some(dl) = tokio_dl {
                tokio::select! {
                    biased;
                    _ = tokio::time::sleep_until(dl) => {
                        prepared.clear_chunk_buffer();
                        let mut inner = supervisor.inner().write().await;
                        inner.finish_policy_run(action_id, "MAX_SECONDS");
                        break;
                    }
                    _ = interval.tick() => {}
                }
            } else {
                interval.tick().await;
            }
            let step_started_at = Instant::now();
            let cur_period = (step_started_at
                .saturating_duration_since(interval_origin_std)
                .as_nanos()
                / period_ns)
                .min(u64::MAX as u128) as u64;
            if is_chunked && last_committed_period.is_some_and(|p| cur_period <= p) {
                continue;
            }
            if let Some(dl) = deadline {
                if Instant::now() >= dl {
                    prepared.clear_chunk_buffer();
                    let mut inner = supervisor.inner().write().await;
                    inner.finish_policy_run(action_id, "MAX_SECONDS");
                    break;
                }
            }

            let (measured, prop_age_range_ms, oldest_input_at, captured_at, snap_lease_gen, run_ctx) = {
                let inner = supervisor.inner().read().await;
                let Some(run) = inner.policy_run.as_ref().filter(|r| r.action_id == action_id) else {
                    prepared.clear_chunk_buffer();
                    break;
                };
                let lease_gen = active_run_lease_generation(&inner, action_id);
                let active_ok = !inner.estop_pending()
                    && !matches!(
                        inner.safety.state(),
                        SafetyState::EStop | SafetyState::Fault(_)
                    )
                    && inner.safety.epoch_id() == run.epoch_id;
                let ctx = ChunkRunContext {
                    mode: run.mode,
                    epoch_id: run.epoch_id,
                    lease_generation: lease_gen,
                    active_ok,
                };
                let now_sample = Instant::now();
                let (age_range, oldest) = match inner.policy_input_age_and_oldest_at(now_sample) {
                    Some((range, oldest)) => (Some(range), oldest),
                    None => (None, now_sample),
                };
                (
                    inner.measured_positions.clone(),
                    age_range,
                    oldest,
                    now_sample,
                    lease_gen,
                    ctx,
                )
            };
            prepared.sync_run_context(run_ctx);
            let base_input_age_ms = prop_age_range_ms.map(|(_, max_prop)| max_prop);

            let StepInput {
                vision_features,
                vision_frame_id,
                emb_mapped_and_unc_ms,
                chunk_source,
                freshness_limits,
            } = match sampler.sample(snap_lease_gen, oldest_input_at, captured_at, prop_age_range_ms) {
                Ok(input) => input,
                Err(InputRefusal::Hold) => {
                    prepared.clear_chunk_buffer();
                    supervisor.inner().write().await.hold_policy_run(action_id);
                    continue;
                }
                Err(InputRefusal::Stop(reason, message)) => {
                    prepared.clear_chunk_buffer();
                    let mut inner = supervisor.inner().write().await;
                    inner.fail_policy_run(action_id, reason, message);
                    break;
                }
            };

            let infer_handle = tokio::task::spawn_blocking(move || {
                let t0 = Instant::now();
                let res = prepared.plan_chunk_step(
                    &measured,
                    vision_features.as_deref(),
                    cur_period,
                    chunk_source,
                    Some(&freshness_limits),
                );
                let infer_us = t0.elapsed().as_micros().min(u64::MAX as u128) as u64;
                (prepared, res.map(|_| infer_us))
            });
            let infer_result = if let Some(dl) = tokio_dl {
                tokio::select! {
                    biased;
                    _ = tokio::time::sleep_until(dl) => {
                        let mut inner = supervisor.inner().write().await;
                        inner.finish_policy_run(action_id, "MAX_SECONDS");
                        break;
                    }
                    res = infer_handle => res,
                }
            } else {
                infer_handle.await
            };

            let infer_us = match infer_result {
                Err(e) => {
                    tracing::warn!("Policy inference task failed for action {action_id}: {e}");
                    let mut inner = supervisor.inner().write().await;
                    inner.fail_policy_run(
                        action_id,
                        "INFERENCE_ERROR",
                        format!("inference task failed: {e}"),
                    );
                    break;
                }
                Ok((p, res)) => {
                    prepared = p;
                    match res {
                        Ok(t) => t,
                        Err(e) => {
                            tracing::warn!("Policy inference failed for action {action_id}: {e}");
                            let reason = match e {
                                PolicyError::NonFinite(_) => "NON_FINITE",
                                _ => "INFERENCE_ERROR",
                            };
                            let mut inner = supervisor.inner().write().await;
                            inner.fail_policy_run(action_id, reason, e.to_string());
                            break;
                        }
                    }
                }
            };

            let mut inner = supervisor.inner().write().await;
            if let Some(dl) = deadline {
                if Instant::now() >= dl {
                    inner.finish_policy_run(action_id, "MAX_SECONDS");
                    break;
                }
            }
            // Read active deployment context under the supervisor write lock before
            // acquiring the synchronous hub commit lock (consistent lock order, no `.await`
            // while holding `HubCommitGuard`).
            let active_gate = inner.active_policy_release_gate(action_id).cloned();
            let sandbox_scene_tool = match (active_gate.is_some(), sandbox.as_ref()) {
                (true, Some(s)) => Some(s.active_scene_and_tool().await),
                _ => None,
            };

            // Synchronous target-commit checks under the supervisor write lock.
            let step_us = step_started_at.elapsed().as_micros().min(u64::MAX as u128) as u64;
            inner.record_policy_step_timing(action_id, infer_us, step_us);

            if let Some(gate) = active_gate {
                if let Some(ref emb) = video_embedding_spec {
                    if let Err(msg) = verify_embedding_release_gate(&gate, emb) {
                        prepared.clear_chunk_buffer();
                        inner.fail_policy_run(action_id, "RELEASE_GATE_INVALID", msg);
                        break;
                    }
                }
                let (scene_id, tool_id) = match sandbox_scene_tool {
                    Some((s, t)) => (s, t),
                    None => (gate.scene_id().to_string(), gate.tool_id().to_string()),
                };
                let calibration_digest = inner.active_calibration_digest();
                let cur_ctx = super::release_gate::ActiveDeploymentContext {
                    scene_id,
                    tool_id,
                    calibration_digest,
                };
                if let Err(e) = gate.verify_deployment(&cur_ctx) {
                    prepared.clear_chunk_buffer();
                    inner.fail_policy_run(action_id, "DEPLOYMENT_CHANGED", e.to_string());
                    break;
                }
            }

            // Final critical-section check (A-R2-1): hold `HubCommitGuard` together with
            // `inner`, read `gate_now` and `collector.latest()` ONCE, enforce current-tick
            // detector/ticket fences + `commit_gate`, and immediately submit to `policy_step_with_vision`.
            let _hub_guard = embedding_hub.as_ref().map(|hub| hub.lock_for_commit());
            let live_lease = active_run_lease_generation(&inner, action_id);
            let (target, committed_period, input_age_ms, post_vision_age_ms) =
                match evaluate_final_commit_gate(
                    &mut prepared,
                    deadline,
                    interval_origin_std,
                    period_ns,
                    last_committed_period,
                    max_fresh_joint_age_ms,
                    max_source_joint_age_ms,
                    max_fresh_vision_age_ms,
                    max_source_vision_age_ms,
                    horizon_ms,
                    video_embedding_spec.as_ref(),
                    vision_spec.as_ref(),
                    _hub_guard.as_ref(),
                    live_lease,
                    collector.as_ref(),
                    chunk_source.vision_generation,
                    base_input_age_ms,
                    captured_at,
                    chunk_source.vision_captured_at,
                    chunk_source.vision_target,
                    chunk_source.embedding_ticket.as_ref(),
                    emb_mapped_and_unc_ms,
                ) {
                    FinalCommitGateOutcome::Submit {
                        target,
                        commit_period,
                        input_age_ms,
                        post_vision_age_ms,
                        ..
                    } => (target, commit_period, input_age_ms, post_vision_age_ms),
                    FinalCommitGateOutcome::Skip => continue,
                    FinalCommitGateOutcome::Hold => {
                        inner.hold_policy_run(action_id);
                        continue;
                    }
                    FinalCommitGateOutcome::Finish(reason) => {
                        inner.finish_policy_run(action_id, reason);
                        break;
                    }
                    FinalCommitGateOutcome::Fail { reason, message } => {
                        inner.fail_policy_run(action_id, reason, message);
                        break;
                    }
                };
            if let Err(e) = inner.policy_step_with_vision(
                action_id,
                target,
                input_age_ms,
                post_vision_age_ms,
                vision_frame_id,
            ) {
                prepared.clear_chunk_buffer();
                tracing::info!("Policy runner {action_id} exited on step: {e}");
                break;
            }
            if is_chunked {
                last_committed_period = Some(committed_period);
            }
        }
    })
}
