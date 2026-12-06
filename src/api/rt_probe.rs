//! Read-only HTTP handler for `GET /api/v1/diagnostics/rt-probe` (feature `rt-probe`).
//!
//! Serves the non-RT drained [`crate::rt_core::probe::ProbeRecord`] buffer as JSON Lines
//! (`application/x-ndjson`), prefixed by a metadata line carrying the SPSC drop counter.

use axum::{
    extract::Query,
    http::{header, HeaderName, HeaderValue, StatusCode},
    response::{IntoResponse, Response},
};
use serde::Deserialize;

use crate::rt_core::probe;

#[derive(Debug, Default, Deserialize)]
pub struct RtProbeQuery {
    /// When `1`, clears the non-RT retention store after snapshotting.
    pub clear: Option<u8>,
}

/// `GET /api/v1/diagnostics/rt-probe[?clear=1]`
pub async fn get_rt_probe(Query(q): Query<RtProbeQuery>) -> Response {
    let clear = q.clear.unwrap_or(0) != 0;
    match tokio::task::spawn_blocking(move || {
        let snap = probe::snapshot(clear);
        let drops = snap.ring_dropped;
        let body = probe::format_jsonl(&snap);
        (drops, body)
    })
    .await
    {
        Ok((drops, body)) => {
            let mut resp = (
                [(header::CONTENT_TYPE, "application/x-ndjson; charset=utf-8")],
                body,
            )
                .into_response();
            if let Ok(val) = HeaderValue::from_str(&drops.to_string()) {
                resp.headers_mut()
                    .insert(HeaderName::from_static("x-rt-probe-drops"), val);
            }
            resp
        }
        Err(_) => (StatusCode::INTERNAL_SERVER_ERROR, "rt-probe drain read failed").into_response(),
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use axum::body::Body;
    use axum::http::{Request, StatusCode};
    use tower::ServiceExt;

    use crate::api::create_router_with_auth;
    use crate::auth::OperatorAuth;
    use crate::model::ArmConfig;
    use crate::rt_core::probe;
    use crate::supervisor::ArmSupervisor;

    #[tokio::test]
    async fn rt_probe_endpoint_returns_jsonl_and_tick_reports_flag_state() {
        let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::default()));
        let router = create_router_with_auth(supervisor, OperatorAuth::disabled());

        // Default / flag off -> tick reports rt_probe: false
        probe::disable();
        let tick_off = router
            .clone()
            .oneshot(
                Request::get("/api/v1/diagnostics/tick")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(tick_off.status(), StatusCode::OK);
        let tick_off_bytes = axum::body::to_bytes(tick_off.into_body(), usize::MAX)
            .await
            .unwrap();
        let tick_off_json: serde_json::Value = serde_json::from_slice(&tick_off_bytes).unwrap();
        assert_eq!(tick_off_json["rt_probe"], serde_json::Value::Bool(false));

        // Flag on -> tick reports rt_probe: true and /diagnostics/rt-probe serves JSONL + drops
        probe::enable();
        probe::reset_for_test();
        let tick_on = router
            .clone()
            .oneshot(
                Request::get("/api/v1/diagnostics/tick")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(tick_on.status(), StatusCode::OK);
        let tick_on_bytes = axum::body::to_bytes(tick_on.into_body(), usize::MAX)
            .await
            .unwrap();
        let tick_on_json: serde_json::Value = serde_json::from_slice(&tick_on_bytes).unwrap();
        assert_eq!(tick_on_json["rt_probe"], serde_json::Value::Bool(true));

        let probe_resp = router
            .oneshot(
                Request::get("/api/v1/diagnostics/rt-probe")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(probe_resp.status(), StatusCode::OK);
        assert_eq!(
            probe_resp.headers()["content-type"],
            "application/x-ndjson; charset=utf-8"
        );
        assert_eq!(probe_resp.headers()["x-rt-probe-drops"], "0");
        let probe_bytes = axum::body::to_bytes(probe_resp.into_body(), usize::MAX)
            .await
            .unwrap();
        let text = std::str::from_utf8(&probe_bytes).unwrap();
        let first_line = text.lines().next().expect("meta line");
        let meta: serde_json::Value = serde_json::from_str(first_line).unwrap();
        assert_eq!(meta["type"], "meta");
        assert_eq!(meta["enabled"], true);
        assert_eq!(meta["drops"], 0);
        assert!(meta["ring_capacity"].as_u64().unwrap() >= 8192);

        probe::disable();
    }
}
