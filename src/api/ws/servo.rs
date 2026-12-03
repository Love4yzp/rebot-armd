//! Servo stream classification, generation/sequence validation, and servo handlers (family S).
//!
//! Moved from `api/ws.rs` and `api/ws/motion.rs` without behaviour changes (A1b PR 1).

#[allow(unused_imports)]
use super::*;
use super::dispatch::{
    AdmissionClass, AuthRequirement, DispatchEntry, DispatchHandler, DispatchKey, ExecutorWsRoute,
    FrameKind, LeaseRequirement, OwnerDispatchCtx, OwnerReply, ReplyPolicy,
};
use crate::api::routes::{FaultAvailability, RouteOwnership};

pub(super) const ENTRIES: &[DispatchEntry] = &[
    DispatchEntry {
        key: DispatchKey::frame(FrameKind::Servo),
        handler: DispatchHandler::Owner(dispatch_servo_frame),
        handler_name: "ws::servo::dispatch_servo_frame",
        admission: AdmissionClass::OrdinaryServo,
        lease: LeaseRequirement::RequiredExplicitGeneration,
        auth: AuthRequirement::None,
        reply: ReplyPolicy::ServoRejectOnly,
        ownership: RouteOwnership::ExecutorRequest,
        fault: FaultAvailability::Fenced,
        executor_route: ExecutorWsRoute::Servo,
    },
    DispatchEntry {
        key: DispatchKey::frame(FrameKind::ImplicitServo),
        handler: DispatchHandler::Owner(dispatch_servo_frame),
        handler_name: "ws::servo::dispatch_servo_frame",
        admission: AdmissionClass::OrdinaryServo,
        lease: LeaseRequirement::Required,
        auth: AuthRequirement::None,
        reply: ReplyPolicy::ServoRejectOnly,
        ownership: RouteOwnership::ExecutorRequest,
        fault: FaultAvailability::Fenced,
        executor_route: ExecutorWsRoute::Servo,
    },
    DispatchEntry {
        key: DispatchKey::command("/api/v1/motion/servo"),
        handler: DispatchHandler::Owner(dispatch_servo_command),
        handler_name: "ws::servo::dispatch_servo_command",
        admission: AdmissionClass::OrdinaryServo,
        lease: LeaseRequirement::Required,
        auth: AuthRequirement::None,
        reply: ReplyPolicy::CommandImmediate,
        ownership: RouteOwnership::ExecutorRequest,
        fault: FaultAvailability::Fenced,
        executor_route: ExecutorWsRoute::Servo,
    },
];

/// Legacy has no authority to use a WASM jog model. Handle this before owner dispatch.
pub(super) fn has_legacy_model_rev(entry: Option<&DispatchEntry>, value: &Value) -> bool {
    entry.is_some_and(|e| {
        e.executor_route == ExecutorWsRoute::Servo
            && (value.get("model_rev").is_some()
                || value.get("jog").is_some()
                || (e.key.path == Some("/api/v1/motion/servo") && has_body_model_rev(value)))
    })
}

fn has_body_model_rev(value: &Value) -> bool {
    value.get("body").and_then(|body| body.get("model_rev")).is_some()
}

/// Validated `jog { armed, stop_generation, seq }` header of a WASM jog servo frame (§2.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct JogTag {
    pub armed: u64,
    pub stop_generation: u64,
    pub seq: u32,
}

/// Pre-parsed `jog { armed, seq }` tag for tagging every WS rejection of a frame with a
/// parseable `jog.armed >= 1` (`seq` is `None` / JSON `null` when missing or not a `u32 >= 1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct JogReplyTag {
    pub armed: u64,
    pub seq: Option<u32>,
}

/// Parses `JogReplyTag` once in the WS reader right after JSON parse.
pub(super) fn parse_jog_reply_tag(value: &Value) -> Option<JogReplyTag> {
    let obj = value.get("jog")?.as_object()?;
    let armed = obj.get("armed")?.as_u64().filter(|&a| a >= 1)?;
    let seq = obj
        .get("seq")
        .and_then(Value::as_u64)
        .filter(|&s| s >= 1)
        .and_then(|s| u32::try_from(s).ok());
    Some(JogReplyTag { armed, seq })
}

/// Attaches `jog: { armed, seq }` (`seq` nullable) to any WS refusal reply for a jog frame (§2.1).
pub(super) fn attach_jog_reply_tag(reply: &mut Value, tag: JogReplyTag) {
    reply["jog"] = json!({"armed": tag.armed, "seq": tag.seq});
}

/// Attaches `JogReplyTag` to non-servo WS rejection replies without requesting an off-RT abort
/// (e.g., unauthorized or wrong-generation requests must not abort the active lease holder).
pub(super) fn tag_ws_reject_if_needed(tag: Option<JogReplyTag>, reply: &mut Value) {
    let Some(tag) = tag else { return };
    if reply.get("jog").is_some() {
        return;
    }
    let ty = reply.get("type").and_then(Value::as_str).unwrap_or("");
    let is_reject = matches!(
        ty,
        "servo_reject"
            | "command_reject"
            | "preset_reject"
            | "lease_lost"
            | "lease_rejected"
            | "epoch_sync"
    ) || (ty == "lease_released"
        && reply.get("success").and_then(Value::as_bool) == Some(false));
    if is_reject {
        attach_jog_reply_tag(reply, tag);
    }
}

/// Tags a WS refusal reply with `JogReplyTag` and publishes a lock-free off-RT abort intent
/// iff the frame carried a verified local lease.
pub(super) fn apply_ws_jog_reject(
    supervisor: &ArmSupervisor,
    verified_frame_lease: Option<u64>,
    tag: Option<JogReplyTag>,
    class: crate::rt_core::jog_fence::OffRtAbortClass,
    reply: &mut Value,
) {
    if let Some(tag) = tag {
        attach_jog_reply_tag(reply, tag);
        if let Some(frame_lease) = verified_frame_lease {
            let _ = supervisor
                .hub()
                .jog_fence()
                .request_abort(frame_lease, tag.armed, class);
        }
    }
}

/// Verifies the frame's own lease against the socket's local generation/label and applies
/// [`apply_ws_jog_reject`].
pub(super) fn apply_ws_jog_reject_for_frame(
    supervisor: &ArmSupervisor,
    value: &Value,
    local_generation: &AtomicU64,
    client_label: &Mutex<Option<String>>,
    tag: Option<JogReplyTag>,
    class: crate::rt_core::jog_fence::OffRtAbortClass,
    reply: &mut Value,
) {
    let verified = lease::check_local_command_lease(value, local_generation, client_label);
    apply_ws_jog_reject(supervisor, verified, tag, class, reply);
}

/// Strict parser for `jog { armed, stop_generation, seq }` on ingress.
pub(super) fn parse_jog_tag_strict(value: &Value) -> Result<Option<JogTag>, &'static str> {
    let Some(raw) = value.get("jog") else {
        return Ok(None);
    };
    let Some(obj) = raw.as_object() else {
        return Err("invalid_jog");
    };
    let Some(armed) = obj.get("armed").and_then(Value::as_u64).filter(|&a| a >= 1) else {
        return Err("invalid_jog");
    };
    let Some(stop_generation) = obj.get("stop_generation").and_then(Value::as_u64) else {
        return Err("invalid_jog");
    };
    let Some(seq_u64) = obj.get("seq").and_then(Value::as_u64).filter(|&s| s >= 1) else {
        return Err("invalid_jog");
    };
    let Ok(seq) = u32::try_from(seq_u64) else {
        return Err("invalid_jog");
    };
    Ok(Some(JogTag { armed, stop_generation, seq }))
}

fn dispatch_servo_frame(ctx: &mut OwnerDispatchCtx<'_>) -> Option<OwnerReply> {
    handle_servo_frame(ctx.inner, ctx.stamp, ctx.value, ctx.epoch, ctx.last_sequence)
}

fn dispatch_servo_command(ctx: &mut OwnerDispatchCtx<'_>) -> Option<OwnerReply> {
    let body = &ctx.value["body"];
    let result = validate_command_body_common(body)
        .map_err(invalid_command)
        .and_then(|()| execute_servo_command(ctx.inner, ctx.stamp, body, ctx.epoch));
    Some(match result {
        Ok(started) => OwnerReply::CommandAck {
            snap: AckSnapshot::from_inner(ctx.inner),
            started,
        },
        Err(error) => OwnerReply::CommandReject {
            epoch: ctx.inner.safety.epoch_id(),
            error,
        },
    })
}

/// Explicit `type: "servo"` or `mode: "cartesian_joint_stream"` frames that require an explicit
/// `generation` field before falling through to generic lease checks.
pub(super) fn is_explicit_or_cartesian_servo(kind: &str, value: &Value) -> bool {
    kind == "servo"
        || value.get("mode").and_then(Value::as_str) == Some("cartesian_joint_stream")
}

/// Legacy servo-frame predicate used by Stop/E-stop queue cancellation (`drain_cancellable` and
/// `cancelled_reply`), matching explicit servo, `cartesian_joint_stream`, or any frame carrying
/// a top-level `positions` key.
pub(super) fn is_servo_frame(kind: &str, value: &Value) -> bool {
    is_explicit_or_cartesian_servo(kind, value) || value.get("positions").is_some()
}

/// Pre-lease missing-generation check for explicit / cartesian-stream servo frames.
pub(super) fn is_missing_generation(kind: &str, value: &Value) -> bool {
    is_explicit_or_cartesian_servo(kind, value)
        && value.get("generation").and_then(Value::as_u64).is_none()
}

/// Execute `/api/v1/motion/servo` command under the supervisor write lock.
pub(super) fn execute_servo_command(
    inner: &mut SupervisorInner,
    stamp: crate::supervisor::AdmissionStamp,
    body: &Value,
    epoch: u64,
) -> Result<Started, ApiError> {
    let targets = positions(body.get("targets"))?;
    let admitted = inner.check_admission(stamp).map_err(ArmError::from)?;
    SupervisorInner::servo(admitted, targets, epoch).map_err(ArmError::from)?;
    Ok(None)
}

/// Handle a streaming servo frame (explicit, `cartesian_joint_stream`, or implicit `positions`)
/// under the supervisor write lock. Returns `None` on acceptance or `Some(OwnerReply)` on error
/// (formatted into JSON strictly off-lock).
pub(super) fn handle_servo_frame(
    inner: &mut SupervisorInner,
    stamp: crate::supervisor::AdmissionStamp,
    value: &Value,
    epoch: u64,
    last_sequence: &mut Option<u64>,
) -> Option<OwnerReply> {
    match value.get("sequence_id").and_then(Value::as_u64) {
        _ if inner.calibration_busy => Some(OwnerReply::ServoRejectReason("calibration_busy")),
        None => Some(OwnerReply::ServoRejectReason("missing_sequence_id")),
        Some(sequence)
            if last_sequence.is_some_and(|last| {
                let delta = sequence.wrapping_sub(last);
                delta == 0 || delta > 1000
            }) =>
        {
            Some(OwnerReply::ServoRejectReason("invalid_sequence_id"))
        }
        Some(sequence) => {
            *last_sequence = Some(sequence);
            match positions(value.get("positions")).and_then(|targets| {
                let admitted = inner
                    .check_admission(stamp)
                    .map_err(|error| ApiError::from(ArmError::from(error)))?;
                SupervisorInner::servo(admitted, targets, epoch)
                    .map_err(|error| ApiError::from(ArmError::from(error)))
            }) {
                Ok(()) => None,
                Err(error) => Some(OwnerReply::ServoRejectApi { epoch, error }),
            }
        }
    }
}

fn format_servo_command_refusal(
    request_id: &Value,
    refusal: &crate::rt_core::mailbox::Refusal,
    epoch_id: u64,
) -> Value {
    match refusal.code {
        "LEASE_LOST" | "NO_LEASE" | "STREAM_NOT_AUTHORIZED" => {
            lease::format_command_lease_lost(request_id, epoch_id)
        }
        "EPOCH_MISMATCH" => lease::format_command_epoch_mismatch(request_id, epoch_id),
        "CALIBRATION_BUSY" => lease::format_command_reject_api(
            request_id,
            ApiError(
                StatusCode::CONFLICT,
                "a calibration apply, restore or motor zero is running".into(),
                "MOTION_BUSY".into(),
            ),
            epoch_id,
        ),
        "STOPPED" => json!({
            "type": "command_reject",
            "request_id": request_id,
            "status": 409,
            "code": "STOPPED",
            "error": "STOPPED",
            "message": "Stopped before the action began",
            "epoch_id": epoch_id
        }),
        "STATIC_LOAD_LIMIT" => json!({
            "type": "command_reject",
            "request_id": request_id,
            "status": 422,
            "code": "STATIC_LOAD_LIMIT",
            "error": "STATIC_LOAD_LIMIT",
            "message": crate::power::STATIC_LOAD_LIMIT_MSG,
            "epoch_id": epoch_id
        }),
        code => {
            let (status, error, safety_state) = crate::supervisor::targets::reject_fields(code);
            let mut reply = json!({
                "type": "command_reject",
                "request_id": request_id,
                "status": status,
                "code": code,
                "error": error,
                "message": "servo target refused when the control loop applied it",
                "safety_state": safety_state,
                "epoch_id": epoch_id,
            });
            if let crate::rt_core::mailbox::RefusalDetail::CurrentRevision(rev) = refusal.detail {
                reply["current_revision"] = json!(rev);
            } else {
                crate::chain::attach_workspace_refusal_fields(&mut reply, refusal.detail, "servo_target");
            }
            reply
        }
    }
}

fn translate_immediate_submit_to_command_reject(
    request_id: &Value,
    reply: Value,
    epoch_id: u64,
) -> Value {
    let ty = reply.get("type").and_then(Value::as_str).unwrap_or("");
    if ty == "lease_lost" {
        return lease::format_command_lease_lost(request_id, epoch_id);
    }
    if ty == "epoch_sync" {
        let ep = reply
            .get("epoch_id")
            .and_then(Value::as_u64)
            .unwrap_or(epoch_id);
        return lease::format_command_epoch_mismatch(request_id, ep);
    }
    if reply.get("reason").and_then(Value::as_str) == Some("calibration_busy") {
        return lease::format_command_reject_api(
            request_id,
            ApiError(
                StatusCode::CONFLICT,
                "a calibration apply, restore or motor zero is running".into(),
                "MOTION_BUSY".into(),
            ),
            epoch_id,
        );
    }
    let code = reply
        .get("code")
        .and_then(Value::as_str)
        .unwrap_or("SAFETY_ERROR");
    let (default_status, default_error, default_safety_state) =
        crate::supervisor::targets::reject_fields(code);
    let status = reply
        .get("status")
        .and_then(Value::as_u64)
        .unwrap_or(u64::from(default_status));
    let error = reply
        .get("error")
        .and_then(Value::as_str)
        .unwrap_or(default_error);
    let message = reply
        .get("message")
        .and_then(Value::as_str)
        .unwrap_or("servo target refused");
    let safety_state = reply
        .get("safety_state")
        .cloned()
        .unwrap_or_else(|| json!(default_safety_state));
    let ep = reply
        .get("epoch_id")
        .and_then(Value::as_u64)
        .unwrap_or(epoch_id);
    json!({
        "type": "command_reject",
        "request_id": request_id,
        "status": status,
        "code": code,
        "error": error,
        "message": message,
        "safety_state": safety_state,
        "epoch_id": ep,
    })
}

/// Routes WS servo frames (`type: "servo"`, `mode: "cartesian_joint_stream"`, implicit `positions`)
/// and WS `/api/v1/motion/servo` commands through `TargetPort::submit_servo` when `ArmCore` is
/// owned by the RT executor (`OWNER_EXECUTOR`).
///
/// Returns `None` for non-servo messages (falling through to other executor handlers), or
/// `Some(optional_immediate_reply)` when handled.
#[allow(clippy::too_many_arguments)]
pub(super) async fn handle_executor_ws_servo(
    frame_kind: FrameKind,
    value: &Value,
    stamp: crate::supervisor::AdmissionStamp,
    received_at: Instant,
    jog_reply_tag: Option<JogReplyTag>,
    conn_id: u64,
    recv_connection: &str,
    recv_generation: &AtomicU64,
    recv_client_label: &Mutex<Option<String>>,
    streaming_servo: &mut crate::supervisor::targets::ServoStream,
    cmd_servo: &mut crate::supervisor::targets::ServoStream,
    last_sequence: &mut Option<u64>,
    last_ordinary_request: &mut Option<u64>,
    supervisor: &ArmSupervisor,
    servo_reply_sink: &Arc<dyn Fn(Value) + Send + Sync>,
) -> Option<Option<Value>> {
    let (mut reply_opt, abort_class) = handle_executor_ws_servo_inner(
        frame_kind,
        value,
        stamp,
        received_at,
        conn_id,
        recv_connection,
        recv_generation,
        recv_client_label,
        streaming_servo,
        cmd_servo,
        last_sequence,
        last_ordinary_request,
        supervisor,
        servo_reply_sink,
    )
    .await?;
    if let Some(ref mut reply) = reply_opt {
        if reply.get("type").and_then(Value::as_str) != Some("command_ack") {
            tag_ws_reject_if_needed(jog_reply_tag, reply);
            if let (Some(tag), Some(class)) = (jog_reply_tag, abort_class) {
                if let Some(frame_lease) =
                    lease::check_local_command_lease(value, recv_generation, recv_client_label)
                {
                    let _ = supervisor
                        .hub()
                        .jog_fence()
                        .request_abort(frame_lease, tag.armed, class);
                }
            }
        }
    }
    Some(reply_opt)
}

#[allow(clippy::too_many_arguments)]
async fn handle_executor_ws_servo_inner(
    frame_kind: FrameKind,
    value: &Value,
    stamp: crate::supervisor::AdmissionStamp,
    received_at: Instant,
    conn_id: u64,
    recv_connection: &str,
    recv_generation: &AtomicU64,
    recv_client_label: &Mutex<Option<String>>,
    streaming_servo: &mut crate::supervisor::targets::ServoStream,
    cmd_servo: &mut crate::supervisor::targets::ServoStream,
    last_sequence: &mut Option<u64>,
    last_ordinary_request: &mut Option<u64>,
    supervisor: &ArmSupervisor,
    servo_reply_sink: &Arc<dyn Fn(Value) + Send + Sync>,
) -> Option<(
    Option<Value>,
    Option<crate::rt_core::jog_fence::OffRtAbortClass>,
)> {
    use crate::rt_core::executor::{ServoCommandOutcome, ServoCommandSubmitError};
    use crate::rt_core::jog_fence::OffRtAbortClass;
    use crate::rt_core::publish::kin_model::KinModelHub;
    use crate::supervisor::targets::ServoMessage;

    let is_servo_cmd = frame_kind == FrameKind::Command
        && value.get("path").and_then(Value::as_str) == Some("/api/v1/motion/servo");
    let is_streaming = matches!(frame_kind, FrameKind::Servo | FrameKind::ImplicitServo);
    if !is_streaming && !is_servo_cmd {
        return None;
    }

    // Ingress order for a jog-tagged frame (r12 delta 8):
    // jog-tag parse -> transport capacity (abort) -> causal future-stop (tagged STOPPED, no abort)
    // -> frame field validation (frame-caused refusals may abort) -> RT decides all state.
    // Within servo ingress (after reader-side transport capacity checks), the causal
    // `tag.stop_generation > stamp.stop_gen -> tagged STOPPED (no abort)` check runs ahead of
    // generation, routing/handle, lease/closed-gen, epoch_id, model_rev, kin_hash, positions,
    // and every other field validation.
    let strict_jog_result = parse_jog_tag_strict(value);
    if let Ok(Some(tag)) = strict_jog_result {
        if tag.stop_generation > stamp.stop_gen {
            let mut v = crate::supervisor::targets::servo_reject(
                "STOPPED",
                "Stopped before motion began",
                supervisor.estop_epoch(),
            );
            v["reason"] = json!("stopped");
            return Some((Some(v), None));
        }
    }

    // 1. Explicit `servo` / `cartesian_joint_stream` require an explicit `generation` field
    //    before lease or snapshot checks (exact legacy precedence).
    if frame_kind == FrameKind::Servo && value.get("generation").and_then(Value::as_u64).is_none() {
        return Some((
            Some(json!({"type":"servo_reject", "reason":"missing_generation"})),
            None,
        ));
    }

    let Some(handle) = supervisor.executor_handle() else {
        return Some((
            executor_routing_reject(value, crate::supervisor::OWNER_FAILED),
            None,
        ));
    };
    let mut snap = match supervisor.latest_executor_snapshot().await {
        Ok(s) => s,
        Err(_) => {
            return Some((
                executor_routing_reject(value, crate::supervisor::OWNER_FAILED),
                None,
            ));
        }
    };
    if supervisor.is_estop_latched() && snap.obs.safety_state != crate::safety::SafetyState::EStop {
        if let Ok(fresh) = supervisor.fresh_snapshot(None).await {
            snap = fresh;
        }
    }

    // 2. Lease authority check: local socket identity + closed-generation transport fence apply
    //    to all frames (tagging only, no abort). Jog-tagged streaming frames defer live lease
    //    expiry/ownership to RT `Authority::admits`; untagged frames keep sampled `owner_matches`.
    let is_jog_tagged = is_streaming && value.get("jog").is_some();
    let local_generation = recv_generation.load(Ordering::SeqCst);
    let supplied_generation = value.get("generation").and_then(Value::as_u64).unwrap_or(0);
    let label_matches = {
        let lbl = recv_client_label.lock().unwrap_or_else(|e| e.into_inner());
        value
            .get("client_id")
            .is_none_or(|id| id.as_str() == lbl.as_deref())
    };
    let now = Instant::now();
    let owner_identity_matches = local_generation != 0
        && snap.owner.lease_generation == local_generation
        && (snap.owner.lease_owner_conn_id == conn_id
            || (snap.owner.lease_owner_conn_id == 0
                && snap
                    .owner
                    .lease_owner
                    .as_ref()
                    .is_some_and(|o| o.as_str() == recv_connection)));
    let owner_matches = snap.owner.is_lease_active_at(now) && owner_identity_matches;
    let local_identity_ok = local_generation != 0
        && supplied_generation == local_generation
        && label_matches
        && !handle.is_servo_closed(local_generation);
    let authorized = local_identity_ok && (is_jog_tagged || owner_matches);

    let req_id_val = value.get("request_id").unwrap_or(&Value::Null);
    if !authorized {
        let reply = if is_servo_cmd {
            lease::format_command_lease_lost(req_id_val, snap.obs.epoch_id)
        } else if local_generation == 0 {
            json!({"type":"lease_lost", "generation":0})
        } else {
            json!({
                "type": "lease_lost",
                "generation": local_generation,
                "reason": snap.owner.lease_loss_reason(recv_connection, local_generation),
            })
        };
        return Some((Some(reply), None));
    }

    // 3. Epoch check: syntax error (`epoch_id` missing/non-integer) is frame-intrinsic (aborts);
    //    jog-tagged frames carry the supplied numeric epoch to RT `Authority::admits`, while
    //    non-jog frames keep the legacy sampled comparison.
    let epoch = snap.obs.epoch_id;
    let Some(supplied_epoch) = value.get("epoch_id").and_then(Value::as_u64) else {
        let reply = if is_servo_cmd {
            lease::format_command_epoch_mismatch(req_id_val, epoch)
        } else {
            json!({
                "type": "epoch_sync",
                "epoch_id": epoch,
                "safety_state": snap.obs.safety_state,
            })
        };
        return Some((Some(reply), Some(OffRtAbortClass::IngressRefused)));
    };
    if !is_jog_tagged && supplied_epoch != epoch {
        let reply = if is_servo_cmd {
            lease::format_command_epoch_mismatch(req_id_val, epoch)
        } else {
            json!({
                "type": "epoch_sync",
                "epoch_id": epoch,
                "safety_state": snap.obs.safety_state,
            })
        };
        return Some((Some(reply), None));
    }

    // Preserve ingress stop generation from reader's `AdmissionStamp` (never re-sample)
    // unless overridden by a validated `jog` header below.
    let mut authority = crate::rt_core::broker::Authority {
        lease_generation: local_generation,
        epoch: supplied_epoch,
        stop_generation: stamp.stop_gen,
        config_revision: snap.owner.config_revision,
        parent_generation: 0,
    };

    // Ownership may have moved since the route was selected (routing refusal: tagging only).
    if (value.get("model_rev").is_some() || value.get("jog").is_some())
        && supervisor.owner_mode() != crate::supervisor::OWNER_EXECUTOR
    {
        return Some((
            Some(json!({"type": "servo_reject", "reason": "not_rt_executor"})),
            None,
        ));
    }
    if is_servo_cmd && (has_body_model_rev(value) || value.get("jog").is_some()) {
        let reason = if has_body_model_rev(value) { "invalid_model_rev" } else { "invalid_jog" };
        return Some((
            Some(json!({"type": "servo_reject", "reason": reason})),
            Some(OffRtAbortClass::IngressRefused),
        ));
    }
    if value.get("model_rev").is_some() && value.get("jog").is_none() {
        return Some((
            Some(json!({"type": "servo_reject", "reason": "jog_required"})),
            Some(OffRtAbortClass::IngressRefused),
        ));
    }
    let strict_jog = match strict_jog_result {
        Ok(tag) => tag,
        Err(reason) => {
            return Some((
                Some(json!({"type": "servo_reject", "reason": reason})),
                Some(OffRtAbortClass::IngressRefused),
            ));
        }
    };
    if strict_jog.is_some() && value.get("model_rev").is_none() {
        return Some((
            Some(json!({"type": "servo_reject", "reason": "invalid_jog"})),
            Some(OffRtAbortClass::IngressRefused),
        ));
    }
    let kin_hash = match KinModelHub::parse_servo_kin_hash(value.get("model_rev")) {
        Ok(hash) => hash,
        Err(reason) => {
            return Some((
                Some(json!({"type":"servo_reject", "reason": reason})),
                Some(OffRtAbortClass::IngressRefused),
            ));
        }
    };
    let (jog_armed, jog_seq) = if let Some(tag) = strict_jog {
        authority.stop_generation = tag.stop_generation;
        (tag.armed, tag.seq)
    } else {
        (0, 0)
    };
    if is_streaming {
        let seq_opt = if strict_jog.is_none() {
            if streaming_servo.last_sequence() != *last_sequence {
                streaming_servo.sync_from(local_generation, *last_sequence);
            } else {
                streaming_servo.lease_granted(local_generation);
            }
            value.get("sequence_id").and_then(Value::as_u64)
        } else {
            None
        };
        match positions(value.get("positions")) {
            Ok(targets) => {
                let msg = ServoMessage {
                    sequence_id: seq_opt,
                    positions: &targets,
                    authority,
                    received_at,
                    calibration_busy: snap.owner.calibration_busy,
                    kin_hash,
                    jog_armed,
                    jog_seq,
                };
                match handle.submit_servo_stream(
                    conn_id,
                    recv_connection,
                    servo_reply_sink,
                    streaming_servo,
                    &msg,
                ) {
                    Ok(mut immediate) => {
                        if strict_jog.is_none() {
                            *last_sequence = streaming_servo.last_sequence();
                        }
                        let mut abort_class = None;
                        if let Some(ref mut reply) = immediate {
                            if reply.get("type").and_then(Value::as_str) == Some("lease_lost") {
                                if local_generation != 0 && reply.get("reason").is_none() {
                                    reply["reason"] = json!(snap
                                        .owner
                                        .lease_loss_reason(recv_connection, local_generation));
                                }
                            } else {
                                abort_class = Some(OffRtAbortClass::SubmitRefused);
                            }
                        }
                        Some((immediate, abort_class))
                    }
                    Err(()) => Some((
                        executor_routing_reject(value, crate::supervisor::OWNER_FAILED),
                        None,
                    )),
                }
            }
            Err(api_err) => {
                // Closed-generation transport fence applies to all frames (tagging only).
                if handle.is_servo_closed(local_generation) {
                    return Some((
                        Some(json!({
                            "type": "lease_lost",
                            "generation": local_generation,
                            "reason": snap.owner.lease_loss_reason(recv_connection, local_generation),
                        })),
                        None,
                    ));
                }
                // Tagged jog frames bypass sampled calibration_busy and sequence_id on malformed
                // positions and return the positions parse error directly (frame-intrinsic abort).
                if strict_jog.is_some() {
                    return Some((
                        Some(rejection(api_err, "servo_reject", epoch)),
                        Some(OffRtAbortClass::IngressRefused),
                    ));
                }
                // Preserve exact legacy precedence for untagged frames: calibration_busy ->
                // sequence_id checks (advancing sequence once validated) -> positions error.
                if snap.owner.calibration_busy {
                    return Some((
                        Some(json!({"type":"servo_reject", "reason":"calibration_busy"})),
                        None,
                    ));
                }
                let Some(sequence) = seq_opt else {
                    return Some((
                        Some(json!({"type":"servo_reject", "reason":"missing_sequence_id"})),
                        None,
                    ));
                };
                if streaming_servo.last_sequence().is_some_and(|last| {
                    let delta = sequence.wrapping_sub(last);
                    delta == 0 || delta > 1000
                }) {
                    return Some((
                        Some(json!({"type":"servo_reject", "reason":"invalid_sequence_id"})),
                        None,
                    ));
                }
                streaming_servo.advance_sequence(sequence);
                *last_sequence = streaming_servo.last_sequence();
                Some((
                    Some(rejection(api_err, "servo_reject", epoch)),
                    None,
                ))
            }
        }
    } else {
        // WS command `/api/v1/motion/servo`: validate request_id, calibration_busy, body, targets,
        // submit via `TargetPort::submit_servo`, and await its correlated RT outcome.
        let parsed_request_id = value.get("request_id").and_then(Value::as_u64);
        if parsed_request_id.is_none()
            || last_ordinary_request.is_some_and(|last| parsed_request_id.unwrap() <= last)
        {
            return Some((
                Some(lease::format_command_invalid_request_id(req_id_val)),
                None,
            ));
        }
        *last_ordinary_request = parsed_request_id;

        if snap.owner.calibration_busy {
            return Some((
                Some(lease::format_command_reject_api(
                    req_id_val,
                    ApiError(
                        StatusCode::CONFLICT,
                        "a calibration apply, restore or motor zero is running".into(),
                        "MOTION_BUSY".into(),
                    ),
                    epoch,
                )),
                None,
            ));
        }
        let body = &value["body"];
        if let Err(msg) = validate_command_body_common(body) {
            return Some((
                Some(lease::format_command_reject_api(
                    req_id_val,
                    invalid_command(msg),
                    epoch,
                )),
                None,
            ));
        }
        let targets = match positions(body.get("targets")) {
            Ok(t) => t,
            Err(err) => {
                return Some((
                    Some(lease::format_command_reject_api(req_id_val, err, epoch)),
                    None,
                ));
            }
        };

        cmd_servo.lease_granted(local_generation);
        let cmd_seq = cmd_servo
            .last_sequence()
            .map_or(1, |last| last.wrapping_add(1));
        let msg = ServoMessage {
            sequence_id: Some(cmd_seq),
            positions: &targets,
            authority,
            received_at,
            calibration_busy: snap.owner.calibration_busy,
            kin_hash,
            jog_armed: 0,
            jog_seq: 0,
        };
        let waiter = match handle.submit_servo_command(cmd_servo, &msg) {
            Ok(w) => w,
            Err(ServoCommandSubmitError::Immediate(reply)) => {
                return Some((
                    Some(translate_immediate_submit_to_command_reject(
                        req_id_val, reply, epoch,
                    )),
                    None,
                ));
            }
            Err(ServoCommandSubmitError::Unavailable) => {
                return Some((
                    executor_routing_reject(value, crate::supervisor::OWNER_FAILED),
                    None,
                ));
            }
        };
        let reply = match waiter.wait().await {
            ServoCommandOutcome::Applied {
                result: Ok(()),
                post,
            } => {
                let post = post.unwrap_or(snap);
                return Some((
                    Some(lease::format_command_ack_state(
                        req_id_val,
                        post.obs.epoch_id,
                        &post.obs.safety_state,
                        post.obs.is_torqued,
                        post.owner.gravity_comp_active,
                    )),
                    None,
                ));
            }
            ServoCommandOutcome::Applied {
                result: Err(refusal),
                post,
            } => {
                let post_epoch = post.as_ref().map_or(epoch, |s| s.obs.epoch_id);
                format_servo_command_refusal(req_id_val, &refusal, post_epoch)
            }
            ServoCommandOutcome::Closed => {
                let post_epoch = supervisor
                    .hub()
                    .latest()
                    .map_or(epoch, |s| s.obs.epoch_id);
                lease::format_command_lease_lost(req_id_val, post_epoch)
            }
            ServoCommandOutcome::Coalesced => {
                let post_epoch = supervisor
                    .hub()
                    .latest()
                    .map_or(epoch, |s| s.obs.epoch_id);
                json!({
                    "type": "command_reject",
                    "request_id": req_id_val,
                    "status": 409,
                    "code": "SUPERSEDED",
                    "error": "SUPERSEDED",
                    "message": "Servo command was superseded before the control loop applied it",
                    "epoch_id": post_epoch,
                })
            }
            ServoCommandOutcome::Stopped => {
                return Some((
                    executor_routing_reject(value, crate::supervisor::OWNER_FAILED),
                    None,
                ));
            }
        };
        Some((Some(reply), None))
    }
}

#[cfg(test)]
mod legacy_model_rev_tests {
    use super::*;

    #[test]
    fn every_legacy_servo_route_rejects_presence_of_the_token() {
        for mut frame in [
            json!({"type": "servo", "positions": []}),
            json!({"mode": "cartesian_joint_stream", "positions": []}),
            json!({"positions": []}),
            json!({"type": "command", "path": "/api/v1/motion/servo", "body": {"targets": []}}),
        ] {
            let (_, entry) = super::super::dispatch::classify(&frame);
            assert!(!has_legacy_model_rev(entry, &frame));
            frame["model_rev"] = Value::Null;
            assert!(has_legacy_model_rev(entry, &frame));
        }
    }
}
