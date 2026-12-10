//! REST handlers: `GET`/`POST /api/v1/vision/orientation`, `POST /api/v1/vision/orientation/restart`.

use std::sync::Arc;

use axum::{extract::State, http::StatusCode, response::{IntoResponse, Response}, Json};
use serde_json::{json, Value};

use super::service::{service, Accepted};
use crate::api::rest::ApiError;
use crate::supervisor::{ArmError, ArmSupervisor};

pub const PATH: &str = "/api/v1/vision/orientation";
pub const RESTART_PATH: &str = "/api/v1/vision/orientation/restart";

fn invalid(message: &str) -> ApiError {
    ArmError::Detailed {
        status: 400,
        code: "INVALID_CAMERA_ORIENTATION".into(),
        message: message.into(),
        details: Box::new(json!({"message_zh": "请求体应为 {\"rotation\": 0 | 180}"})),
    }
    .into()
}

/// The `rotation` of a POST body `{"rotation": 0 | 180}`.
pub fn parse_body(body: &[u8]) -> Result<u16, ApiError> {
    const SHAPE: &str = "Body must be {\"rotation\": 0 | 180}";
    let v: Value = serde_json::from_slice(body).map_err(|_| invalid(SHAPE))?;
    let o = v.as_object().ok_or_else(|| invalid(SHAPE))?;
    if o.keys().any(|k| k != "rotation") { return Err(invalid(SHAPE)); }
    match o.get("rotation").and_then(Value::as_u64) {
        Some(r @ (0 | 180)) => Ok(r as u16),
        _ => Err(invalid(SHAPE)),
    }
}

/// 202 `{revision, state: "restarting", deadline_ms}`.
fn accepted(s: &super::Service, revision: u64) -> Response {
    let deadline_ms = s.observation().deadline_ms;
    (StatusCode::ACCEPTED, Json(json!({"revision": revision, "state": "restarting", "deadline_ms": deadline_ms}))).into_response()
}

/// `GET /api/v1/vision/orientation` (no operator session).
pub async fn get_orientation() -> Json<Value> {
    let s = service();
    rescan(&s).await;
    Json(s.status_json())
}

/// [`super::Service::rescan`] off the async runtime (it may wait for a camera.conf commit).
async fn rescan(s: &std::sync::Arc<super::Service>) {
    let s = std::sync::Arc::clone(s);
    let _ = tokio::task::spawn_blocking(move || s.rescan()).await;
}

/// `POST /api/v1/vision/orientation` (operator): write camera.conf canonically and restart
/// rebot-vision. 202 while restarting, 200 when already in effect.
pub async fn post_orientation(State(supervisor): State<Arc<ArmSupervisor>>, body: axum::body::Bytes) -> Result<Response, ApiError> {
    let rotation = parse_body(&body)?;
    let s = service();
    rescan(&s).await;
    Ok(match s.apply(&supervisor, rotation).await? {
        Accepted::Restarting(revision) => accepted(&s, revision),
        Accepted::Already(revision) => Json(json!({"revision": revision, "state": "ready"})).into_response(),
    })
}

/// `POST /api/v1/vision/orientation/restart` (operator): restart rebot-vision for the saved setting.
pub async fn post_restart(State(supervisor): State<Arc<ArmSupervisor>>) -> Result<Response, ApiError> {
    let s = service();
    rescan(&s).await;
    let revision = s.restart(&supervisor).await?;
    Ok(accepted(&s, revision))
}
