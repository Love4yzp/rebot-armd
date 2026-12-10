//! REST handlers: `GET`/`POST /api/v1/vision/orientation`, `POST .../restart`.
//! Without the service (`ARMD_CAMERA_ORIENTATION` not `on`) every route answers 404, also before
//! any operator check (the POST routes check the operator in the handler, after that).

use std::sync::Arc;

use axum::{extract::State, http::StatusCode, response::{IntoResponse, Response}, Json};
use serde_json::{json, Value};

use super::service::{installed, Accepted, Service};
use crate::api::rest::ApiError;
use crate::supervisor::{ArmError, ArmSupervisor};

pub const PATH: &str = "/api/v1/vision/orientation";
pub const RESTART_PATH: &str = "/api/v1/vision/orientation/restart";

fn invalid(message: &str) -> ApiError {
    ArmError::Detailed {
        status: 400,
        code: "INVALID_CAMERA_ORIENTATION".into(),
        message: message.into(),
        details: Box::new(json!({"message_zh": "请求体格式不对"})),
    }
    .into()
}

fn enabled() -> Result<Arc<Service>, ApiError> {
    installed().ok_or_else(|| ApiError(StatusCode::NOT_FOUND, "Camera image orientation is not enabled on this armd".into(), "NOT_FOUND".into()))
}

/// The operator session of a POST (route policy `InHandler`: checked after the 404 of a disabled service).
fn operator(auth: &crate::auth::OperatorAuth, headers: &axum::http::HeaderMap, path: &str) -> Result<(), ApiError> {
    if auth.is_enforced() && !auth.is_operator(crate::auth::OperatorAuth::extract_token(headers).as_deref()) {
        return Err(ApiError::operator_required(path));
    }
    Ok(())
}

/// The rotation of a POST body `{"rotation": 0 | 180, "retire_calibration"?: bool}`
/// (`retire_calibration` is accepted; the retirement itself is the WS command
/// `/api/v1/calibration/retire`, see [`super::Service::apply`]).
pub fn parse_body(body: &[u8]) -> Result<u16, ApiError> {
    let shape = "Body must be {\"rotation\": 0 | 180, \"retire_calibration\"?: bool}";
    let v: Value = serde_json::from_slice(body).map_err(|_| invalid(shape))?;
    let o = v.as_object().ok_or_else(|| invalid(shape))?;
    if o.keys().any(|k| k != "rotation" && k != "retire_calibration") { return Err(invalid(shape)); }
    if o.get("retire_calibration").is_some_and(|f| !f.is_boolean()) { return Err(invalid(shape)); }
    match o.get("rotation").and_then(Value::as_u64) {
        Some(r @ (0 | 180)) => Ok(r as u16),
        _ => Err(invalid(shape)),
    }
}

/// [`Service::rescan`] off the async runtime (it may wait for a camera.conf commit).
async fn rescan(s: &Arc<Service>) {
    let s = Arc::clone(s);
    let _ = tokio::task::spawn_blocking(move || s.rescan()).await;
}

/// 202 `{revision, state: "restarting", deadline_ms}`.
fn accepted(s: &Service, revision: u64) -> Response {
    let deadline_ms = s.observation().deadline_ms;
    (StatusCode::ACCEPTED, Json(json!({"revision": revision, "state": "restarting", "deadline_ms": deadline_ms}))).into_response()
}

/// `GET /api/v1/vision/orientation` (no operator session).
pub async fn get_orientation() -> Result<Json<Value>, ApiError> {
    let s = enabled()?;
    rescan(&s).await;
    Ok(Json(s.status_json()))
}

/// `POST /api/v1/vision/orientation` (operator): write camera.conf canonically and restart
/// rebot-vision. 202 while restarting, 200 when already in effect.
pub async fn post_orientation(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    headers: axum::http::HeaderMap,
    body: axum::body::Bytes,
) -> Result<Response, ApiError> {
    let s = enabled()?;
    operator(&auth, &headers, PATH)?;
    let rotation = parse_body(&body)?;
    rescan(&s).await;
    Ok(match s.apply(&supervisor, rotation).await? {
        Accepted::Restarting(revision) => accepted(&s, revision),
        Accepted::Already(revision) => Json(json!({"revision": revision, "state": "ready"})).into_response(),
    })
}

/// `POST /api/v1/vision/orientation/restart` (operator): restart rebot-vision for the saved setting.
pub async fn post_restart(
    State(supervisor): State<Arc<ArmSupervisor>>,
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    headers: axum::http::HeaderMap,
) -> Result<Response, ApiError> {
    let s = enabled()?;
    operator(&auth, &headers, RESTART_PATH)?;
    rescan(&s).await;
    let revision = s.restart(&supervisor).await?;
    Ok(accepted(&s, revision))
}
