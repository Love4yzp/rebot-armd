//! WebSocket cancellation, routing, and status rejection reply formatters.

use serde_json::{json, Value};

use super::dispatch::{self, FrameKind, ReplyPolicy};
use super::servo;
use crate::supervisor::ArmSupervisor;

/// The reply to a message cancelled by a stop / e-stop before it ran (`code` STOPPED /
/// ESTOP_ACTIVE). None for messages that are not acknowledged.
/// Preserves the legacy cancellation precedence (`command` > `preset` > `servo::is_servo_frame`),
/// including mixed-field lease frames carrying `positions` or `mode: "cartesian_joint_stream"`.
pub(super) fn cancelled_reply(
    value: &Value,
    jog_reply_tag: Option<servo::JogReplyTag>,
    code: &str,
    epoch: Option<u64>,
) -> Option<Value> {
    let raw_kind = value.get("type").and_then(Value::as_str).unwrap_or("");
    let mut reply = json!({"status":409, "code":code, "error":code, "message":"Cancelled by a stop before it began"});
    if let Some(ep) = epoch {
        reply["epoch_id"] = json!(ep);
    }
    if raw_kind == "command" {
        reply["type"] = json!("command_reject");
        reply["request_id"] = value.get("request_id").cloned().unwrap_or(Value::Null);
    } else if raw_kind == "preset" {
        reply["type"] = json!("preset_reject");
        reply["name"] = value.get("name").cloned().unwrap_or(Value::Null);
    } else if servo::is_servo_frame(raw_kind, value) {
        reply["type"] = json!("servo_reject");
        reply["reason"] = json!("stopped");
    } else {
        return None;
    }
    if let Some(tag) = jog_reply_tag {
        servo::attach_jog_reply_tag(&mut reply, tag);
    }
    Some(reply)
}

pub(super) fn ws_status_reject(
    value: &Value,
    status: u16,
    code: &str,
    msg: &str,
    servo_reason: &str,
) -> Option<Value> {
    let (kind, entry) = dispatch::classify(value);
    match (kind, entry.map(|e| e.reply)) {
        (FrameKind::AcquireLease, Some(ReplyPolicy::LeaseReply)) => {
            let mut r = json!({"type":"lease_rejected", "status":status, "code":code, "error":code, "message":msg});
            if let Some(s) = value.get("seq").and_then(Value::as_u64) {
                r["seq"] = json!(s);
            }
            Some(r)
        }
        (FrameKind::ReleaseLease, Some(ReplyPolicy::LeaseReply)) => {
            Some(json!({"type":"lease_released", "success":false, "status":status, "code":code, "error":code, "message":msg}))
        }
        (FrameKind::Command, _) => {
            Some(json!({"type":"command_reject", "request_id":value.get("request_id"), "status":status, "code":code, "error":code, "message":msg}))
        }
        (FrameKind::Preset, Some(ReplyPolicy::PresetReply)) => {
            Some(json!({"type":"preset_reject", "name":value.get("name"), "status":status, "code":code, "error":code, "message":msg}))
        }
        (FrameKind::Servo | FrameKind::ImplicitServo, Some(ReplyPolicy::ServoRejectOnly)) => {
            Some(json!({"type":"servo_reject", "reason":servo_reason, "status":status, "code":code, "error":code, "message":msg}))
        }
        _ => None,
    }
}

pub(super) fn owner_routing_reject(
    value: &Value,
    jog_reply_tag: Option<servo::JogReplyTag>,
    supervisor: &ArmSupervisor,
    connection: &str,
    generation: u64,
    verified_frame_lease: Option<u64>,
) -> Option<Value> {
    let mut reply = if supervisor.startup_bus_silent() {
        arm_silent_routing_reject(value)?
    } else {
        let owner_mode = supervisor.owner_mode();
        if owner_mode == crate::supervisor::OWNER_EXECUTOR {
            if let Some(reply) =
                dispatch::executor_unrecognized_reply(value, supervisor, connection, generation)
            {
                reply
            } else {
                executor_routing_reject(value, owner_mode)?
            }
        } else {
            executor_routing_reject(value, owner_mode)?
        }
    };
    servo::apply_ws_jog_reject(
        supervisor,
        verified_frame_lease,
        jog_reply_tag,
        crate::rt_core::jog_fence::OffRtAbortClass::IngressRefused,
        &mut reply,
    );
    Some(reply)
}

pub(super) fn owner_routing_reject_for_frame(
    value: &Value,
    jog_reply_tag: Option<servo::JogReplyTag>,
    supervisor: &ArmSupervisor,
    connection: &str,
    local_generation: &std::sync::atomic::AtomicU64,
    client_label: &std::sync::Mutex<Option<String>>,
) -> Option<Value> {
    let generation = local_generation.load(std::sync::atomic::Ordering::SeqCst);
    let verified_frame_lease =
        super::lease::check_local_command_lease(value, local_generation, client_label);
    owner_routing_reject(
        value,
        jog_reply_tag,
        supervisor,
        connection,
        generation,
        verified_frame_lease,
    )
}

pub(super) fn arm_silent_routing_reject(value: &Value) -> Option<Value> {
    ws_status_reject(
        value,
        503,
        "ARM_SILENT",
        crate::rt_core::executor::start_state::ARM_SILENT,
        "arm_silent",
    )
}

pub(super) fn executor_routing_reject(value: &Value, owner_mode: u8) -> Option<Value> {
    let (code, msg) = if owner_mode == crate::supervisor::OWNER_EXECUTOR {
        (
            "EXECUTOR_ROUTING_PENDING",
            "WebSocket message is not yet routed through the RT executor",
        )
    } else {
        (
            "EXECUTOR_UNAVAILABLE",
            "RT executor ownership is transitioning or unavailable",
        )
    };
    ws_status_reject(value, 503, code, msg, "executor_routing_pending")
}

pub(super) fn backlog_full_reject(value: &Value) -> Option<Value> {
    ws_status_reject(
        value,
        503,
        "BACKLOG_FULL",
        "WebSocket ordinary message backlog is full",
        "backlog_full",
    )
}
