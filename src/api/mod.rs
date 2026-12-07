pub mod assets;
pub mod commissioning;
pub mod diagnostics;
#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
pub mod rt_probe;
pub mod proxy;
pub mod rest;
pub mod routes;
pub mod sandbox;
pub mod ws;

use std::sync::Arc;
use axum::{
    body::Body,
    http::{HeaderMap, Request, StatusCode},
    middleware::{self, Next},
    response::Response,
    Router,
};
use tower_http::trace::TraceLayer;

use crate::supervisor::ArmSupervisor;

/// Largest `POST /api/v1/episodes/import` body (a 600 s episode at the control rate is a few MB).
pub const IMPORT_BODY_LIMIT: usize = 64 * 1024 * 1024;

mod precompressed_etags {
    include!(concat!(env!("OUT_DIR"), "/assets/etags.rs"));
}

// The cockpit page assembled and pre-gzipped by build.rs from src/api/index.html and src/api/cockpit/.
static INDEX_ASSET: assets::PrecompressedAsset = assets::PrecompressedAsset {
    content_type: "text/html; charset=utf-8",
    cache_control: "no-cache",
    plain: include_bytes!(concat!(env!("OUT_DIR"), "/cockpit/index.html")),
    gzip: include_bytes!(concat!(env!("OUT_DIR"), "/cockpit/index.html.gz")),
    etag_plain: precompressed_etags::INDEX_HTML_ETAG_PLAIN,
    etag_gzip: precompressed_etags::INDEX_HTML_ETAG_GZIP,
};

pub(super) async fn serve_index(headers: HeaderMap) -> Response {
    assets::serve_precompressed(&headers, &INDEX_ASSET)
}

pub(super) async fn serve_favicon() -> impl axum::response::IntoResponse {
    (
        StatusCode::NO_CONTENT,
        [(axum::http::header::CACHE_CONTROL, "public, max-age=86400")],
    )
}

// JMuxer 2.1.0 (MIT), vendored and pre-gzipped by build.rs; plays the camera's H.264-over-WebSocket stream.
static JMUXER_ASSET: assets::PrecompressedAsset = assets::PrecompressedAsset {
    content_type: "application/javascript; charset=utf-8",
    cache_control: "public, max-age=31536000, immutable",
    plain: include_bytes!("vendor/jmuxer.min.js"),
    gzip: include_bytes!(concat!(env!("OUT_DIR"), "/assets/jmuxer.min.js.gz")),
    etag_plain: precompressed_etags::JMUXER_JS_ETAG_PLAIN,
    etag_gzip: precompressed_etags::JMUXER_JS_ETAG_GZIP,
};

pub(super) async fn serve_jmuxer(headers: HeaderMap) -> Response {
    assets::serve_precompressed(&headers, &JMUXER_ASSET)
}

// Calibration wizard solvers (ES module, imported by index.html on demand; scripts/calib_wizard_selftest.mjs).
static CALIB_WIZARD_JS: &str = include_str!("calib_wizard.js");

pub(super) async fn serve_calib_wizard() -> impl axum::response::IntoResponse {
    (
        [
            (axum::http::header::CONTENT_TYPE, "application/javascript; charset=utf-8"),
            (axum::http::header::CACHE_CONTROL, "no-cache"),
        ],
        CALIB_WIZARD_JS,
    )
}

/// The jog WASM loader (`src/api/jog_wasm.js`, wasm-jog-spec 1.3), pre-gzipped by build.rs and
/// loaded by the cockpit's opt-in `?cart=wasm` path (cockpit/panels/motion/wasm_jog.js).
static JOG_WASM_JS_ASSET: assets::PrecompressedAsset = assets::PrecompressedAsset {
    content_type: "application/javascript; charset=utf-8",
    cache_control: "no-cache",
    plain: include_bytes!("jog_wasm.js"),
    gzip: include_bytes!(concat!(env!("OUT_DIR"), "/assets/jog_wasm.js.gz")),
    etag_plain: precompressed_etags::JOG_WASM_JS_ETAG_PLAIN,
    etag_gzip: precompressed_etags::JOG_WASM_JS_ETAG_GZIP,
};

pub(super) async fn serve_jog_wasm_js(headers: HeaderMap) -> Response {
    assets::serve_precompressed(&headers, &JOG_WASM_JS_ASSET)
}

/// Build the Axum router for the arm daemon with explicit [`crate::auth::OperatorAuth`].
/// The detector control API upstream is `ARMD_DETECTOR_URL` (default `http://127.0.0.1:8090`).
pub fn create_router(supervisor: Arc<ArmSupervisor>, auth: crate::auth::OperatorAuth) -> Router {
    create_router_with_auth(supervisor, auth)
}

/// Alias for [`create_router`] with explicit [`crate::auth::OperatorAuth`].
pub fn create_router_with_auth(supervisor: Arc<ArmSupervisor>, auth: crate::auth::OperatorAuth) -> Router {
    let detector = proxy::DetectorUpstream::from_env();
    let grasp = crate::grasp::GraspDeps::http(detector.clone(), Some(crate::grasp::setup_path_from_env()));
    let diagnostics = crate::diagnostics::DiagnosticsState::global();
    let calibration = crate::calibration::CalibrationDeps::from_env(grasp.setup_path.clone(), detector.clone());
    create_router_calibration_with_auth(supervisor, detector, grasp, diagnostics, calibration, auth)
}

/// [`create_router`] with an explicit detector control API upstream.
pub fn create_router_with_detector(
    supervisor: Arc<ArmSupervisor>,
    detector: proxy::DetectorUpstream,
    auth: crate::auth::OperatorAuth,
) -> Router {
    let grasp = crate::grasp::GraspDeps::http(detector.clone(), Some(crate::grasp::setup_path_from_env()));
    create_router_with(supervisor, detector, grasp, auth)
}

/// [`create_router_with_detector`] with explicit grasp dependencies (detection source, setup file).
pub fn create_router_with(
    supervisor: Arc<ArmSupervisor>,
    detector: proxy::DetectorUpstream,
    grasp: crate::grasp::GraspDeps,
    auth: crate::auth::OperatorAuth,
) -> Router {
    create_router_full(supervisor, detector, grasp, crate::diagnostics::DiagnosticsState::global(), auth)
}

/// [`create_router_with`] with explicit diagnostics files (`/api/v1/diagnostics/*`).
pub fn create_router_full(
    supervisor: Arc<ArmSupervisor>,
    detector: proxy::DetectorUpstream,
    grasp: crate::grasp::GraspDeps,
    diagnostics: crate::diagnostics::DiagnosticsState,
    auth: crate::auth::OperatorAuth,
) -> Router {
    let calibration = crate::calibration::CalibrationDeps::from_env(grasp.setup_path.clone(), detector.clone());
    create_router_calibration(supervisor, detector, grasp, diagnostics, calibration, auth)
}

/// [`create_router_full`] with explicit calibration files (`/api/v1/calibration*`).
pub fn create_router_calibration(
    supervisor: Arc<ArmSupervisor>,
    detector: proxy::DetectorUpstream,
    grasp: crate::grasp::GraspDeps,
    diagnostics: crate::diagnostics::DiagnosticsState,
    calibration: crate::calibration::CalibrationDeps,
    auth: crate::auth::OperatorAuth,
) -> Router {
    create_router_calibration_with_auth(
        supervisor,
        detector,
        grasp,
        diagnostics,
        calibration,
        auth,
    )
}

/// [`create_router`] with explicit [`crate::auth::OperatorAuth`] and [`sandbox::SandboxState`].
pub fn create_router_with_sandbox(
    supervisor: Arc<ArmSupervisor>,
    auth: crate::auth::OperatorAuth,
    sandbox: Arc<sandbox::SandboxState>,
) -> Router {
    let detector = proxy::DetectorUpstream::from_env();
    let grasp = crate::grasp::GraspDeps::http(detector.clone(), Some(crate::grasp::setup_path_from_env()));
    let diagnostics = crate::diagnostics::DiagnosticsState::global();
    let calibration = crate::calibration::CalibrationDeps::from_env(grasp.setup_path.clone(), detector.clone());
    create_router_full_with_sandbox(supervisor, detector, grasp, diagnostics, calibration, auth, sandbox)
}

/// [`create_router_calibration`] with explicit [`crate::auth::OperatorAuth`].
pub fn create_router_calibration_with_auth(
    supervisor: Arc<ArmSupervisor>,
    detector: proxy::DetectorUpstream,
    grasp: crate::grasp::GraspDeps,
    diagnostics: crate::diagnostics::DiagnosticsState,
    calibration: crate::calibration::CalibrationDeps,
    auth: crate::auth::OperatorAuth,
) -> Router {
    create_router_full_with_sandbox(
        supervisor,
        detector,
        grasp,
        diagnostics,
        calibration,
        auth,
        sandbox::SandboxState::new_shared(),
    )
}

pub fn create_router_full_with_sandbox(
    supervisor: Arc<ArmSupervisor>,
    detector: proxy::DetectorUpstream,
    grasp: crate::grasp::GraspDeps,
    diagnostics: crate::diagnostics::DiagnosticsState,
    calibration: crate::calibration::CalibrationDeps,
    auth: crate::auth::OperatorAuth,
    sandbox: Arc<sandbox::SandboxState>,
) -> Router {
    ws::prewarm_dispatch_tables();
    let router = routes::build_rest_router();
    #[cfg(feature = "policy-runtime")]
    let router = router.layer(axum::Extension(
        crate::policy_runtime::vision::embedding_hub_for_supervisor(&supervisor),
    ));
    routes::gate_rest_router(router, supervisor.clone())
        .layer(axum::Extension(detector))
        .layer(axum::Extension(proxy::VisionCache::default()))
        .layer(axum::Extension(grasp))
        .layer(axum::Extension(calibration))
        .layer(axum::Extension(diagnostics))
        .layer(axum::Extension(sandbox))
        .layer(axum::Extension(auth.clone()))
        .layer(middleware::from_fn_with_state(auth, same_origin))
        .layer(TraceLayer::new_for_http())
        .with_state(supervisor)
}

pub(super) async fn require_operator(
    axum::Extension(auth): axum::Extension<crate::auth::OperatorAuth>,
    request: Request<Body>,
    next: Next,
) -> Response {
    if auth.is_enforced() {
        let token = crate::auth::OperatorAuth::extract_token(request.headers());
        if !auth.is_operator(token.as_deref()) {
            return axum::response::IntoResponse::into_response(
                rest::ApiError::operator_required(request.uri().path()),
            );
        }
    }
    next.run(request).await
}

// Browser origin protection is not network authentication. Non-browser clients
// remain suitable only for a trusted network or an authenticated reverse proxy.
async fn same_origin(
    axum::extract::State(auth): axum::extract::State<crate::auth::OperatorAuth>,
    request: Request<Body>,
    next: Next,
) -> Response {
    let is_mutating = !matches!(
        *request.method(),
        axum::http::Method::GET | axum::http::Method::HEAD | axum::http::Method::OPTIONS
    );
    let is_ws_upgrade = request
        .headers()
        .get(axum::http::header::UPGRADE)
        .and_then(|h| h.to_str().ok())
        .is_some_and(|h| h.eq_ignore_ascii_case("websocket"));
    if (is_mutating || is_ws_upgrade) && !auth.validate_origin(request.headers()) {
        return axum::response::IntoResponse::into_response((
            StatusCode::FORBIDDEN,
            "Cross-origin control requests are not allowed",
        ));
    }
    next.run(request).await
}

#[cfg(feature = "policy-runtime")]
fn is_non_loopback_forwarded_addr(raw: &str) -> bool {
    let ip_str = raw
        .strip_prefix('[')
        .and_then(|s| s.split(']').next())
        .unwrap_or_else(|| {
            if raw.matches(':').count() == 1 {
                raw.split(':').next().unwrap_or(raw)
            } else {
                raw
            }
        });
    !ip_str
        .parse::<std::net::IpAddr>()
        .is_ok_and(|ip| ip.is_loopback())
}

#[cfg(feature = "policy-runtime")]
fn header_forwarded_non_loopback(headers: &axum::http::HeaderMap) -> bool {
    if let Some(xff) = headers.get("x-forwarded-for").and_then(|v| v.to_str().ok()) {
        if xff
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .any(is_non_loopback_forwarded_addr)
        {
            return true;
        }
    }
    let Some(fwd) = headers
        .get(axum::http::header::FORWARDED)
        .and_then(|v| v.to_str().ok())
    else {
        return false;
    };
    for dir in fwd.split(',').flat_map(|elem| elem.split(';')) {
        let Some((k, v)) = dir.trim().split_once('=') else {
            continue;
        };
        if k.trim().eq_ignore_ascii_case("for")
            && is_non_loopback_forwarded_addr(v.trim().trim_matches('"'))
        {
            return true;
        }
    }
    false
}

#[cfg(feature = "policy-runtime")]
fn infer_same_host(
    peer_addr: Option<std::net::SocketAddr>,
    headers: &axum::http::HeaderMap,
) -> bool {
    let Some(addr) = peer_addr else {
        return false;
    };
    if !addr.ip().is_loopback() {
        return false;
    }
    !header_forwarded_non_loopback(headers)
}

#[cfg(feature = "policy-runtime")]
struct OptionalPeerAddr(Option<std::net::SocketAddr>);

#[cfg(feature = "policy-runtime")]
impl<S> axum::extract::FromRequestParts<S> for OptionalPeerAddr
where
    S: Send + Sync,
{
    type Rejection = std::convert::Infallible;

    async fn from_request_parts(
        parts: &mut axum::http::request::Parts,
        _state: &S,
    ) -> Result<Self, Self::Rejection> {
        let addr = parts
            .extensions
            .get::<axum::extract::ConnectInfo<std::net::SocketAddr>>()
            .map(|ci| ci.0);
        Ok(Self(addr))
    }
}

#[cfg(feature = "policy-runtime")]
fn embedding_err_to_api(e: crate::policy_runtime::vision::EmbeddingIngestError) -> rest::ApiError {
    let status = StatusCode::from_u16(e.status).unwrap_or(StatusCode::BAD_REQUEST);
    rest::ApiError(status, e.message, e.code.to_string())
}

#[cfg(feature = "policy-runtime")]
async fn post_vision_clock_handshake(
    axum::Extension(hub): axum::Extension<
        Arc<crate::policy_runtime::vision::VideoEmbeddingHub>,
    >,
    OptionalPeerAddr(peer_addr): OptionalPeerAddr,
    headers: axum::http::HeaderMap,
    axum::Json(req): axum::Json<crate::policy_runtime::vision::ClockHandshakeRequest>,
) -> Result<
    axum::Json<crate::policy_runtime::vision::ClockHandshakeResponse>,
    rest::ApiError,
> {
    let socket_same_host = infer_same_host(peer_addr, &headers);
    hub.clock_handshake(req, socket_same_host)
        .map(axum::Json)
        .map_err(embedding_err_to_api)
}

#[cfg(feature = "policy-runtime")]
async fn post_vision_embedding(
    axum::Extension(hub): axum::Extension<
        Arc<crate::policy_runtime::vision::VideoEmbeddingHub>,
    >,
    axum::Json(req): axum::Json<crate::policy_runtime::vision::EmbeddingIngestRequest>,
) -> Result<
    axum::Json<crate::policy_runtime::vision::EmbeddingIngestResponse>,
    rest::ApiError,
> {
    hub.ingest_embedding(req)
        .map(axum::Json)
        .map_err(embedding_err_to_api)
}

#[cfg(all(test, feature = "policy-runtime"))]
mod tests {
    use super::infer_same_host;
    use axum::http::{header, HeaderMap, HeaderValue};
    use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr};

    #[test]
    fn infer_same_host_requires_loopback_peer_and_rejects_forwarded_or_missing_peer() {
        let mut localhost_host_hdr = HeaderMap::new();
        localhost_host_hdr.insert(header::HOST, HeaderValue::from_static("localhost:8765"));
        assert!(!infer_same_host(None, &localhost_host_hdr));

        let lo_v4 = Some(SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 50000));
        let lo_v6 = Some(SocketAddr::new(IpAddr::V6(Ipv6Addr::LOCALHOST), 50000));
        let empty = HeaderMap::new();
        assert!(infer_same_host(lo_v4, &empty));
        assert!(infer_same_host(lo_v6, &empty));

        let mut xff = HeaderMap::new();
        xff.insert("x-forwarded-for", HeaderValue::from_static("192.168.1.50"));
        assert!(!infer_same_host(lo_v4, &xff));

        let remote = Some(SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 20)), 50000));
        assert!(!infer_same_host(remote, &empty));
        assert!(!infer_same_host(remote, &localhost_host_hdr));
    }
}

#[cfg(test)]
mod static_tests {
    use super::{serve_favicon, serve_index, serve_jmuxer, serve_jog_wasm_js};
    use axum::{
        body::Body,
        http::{header, Request, StatusCode},
        routing::get,
        Router,
    };
    use flate2::read::GzDecoder;
    use std::io::Read;
    use tower::ServiceExt;

    #[tokio::test]
    async fn index_and_favicon_do_not_404() {
        let app = Router::new()
            .route("/", get(serve_index))
            .route("/favicon.ico", get(serve_favicon));

        let idx = app
            .clone()
            .oneshot(Request::get("/").body(Body::empty()).unwrap())
            .await
            .unwrap();
        assert_eq!(idx.status(), StatusCode::OK);
        let body = axum::body::to_bytes(idx.into_body(), usize::MAX).await.unwrap();
        let html = std::str::from_utf8(&body).unwrap();
        assert!(html.contains(r#"<link rel="icon""#), "index.html must declare an inline favicon");

        let fav = app
            .oneshot(Request::get("/favicon.ico").body(Body::empty()).unwrap())
            .await
            .unwrap();
        assert_eq!(fav.status(), StatusCode::NO_CONTENT);
    }

    #[tokio::test]
    async fn precompressed_routes_serve_plain_and_gzip_and_roundtrip() {
        let app = Router::new()
            .route("/", get(serve_index))
            .route("/assets/jmuxer.min.js", get(serve_jmuxer))
            .route("/assets/jog_wasm.js", get(serve_jog_wasm_js));

        let cases = [
            ("/", "text/html; charset=utf-8", "no-cache"),
            ("/assets/jmuxer.min.js", "application/javascript; charset=utf-8", "public, max-age=31536000, immutable"),
            ("/assets/jog_wasm.js", "application/javascript; charset=utf-8", "no-cache"),
        ];

        for (path, want_ct, want_cc) in cases {
            // Plain (no Accept-Encoding)
            let r_plain = app
                .clone()
                .oneshot(Request::get(path).body(Body::empty()).unwrap())
                .await
                .unwrap();
            assert_eq!(r_plain.status(), StatusCode::OK, "{path} plain");
            assert_eq!(r_plain.headers()[header::CONTENT_TYPE], want_ct, "{path} plain ct");
            assert!(r_plain.headers().get(header::CONTENT_ENCODING).is_none(), "{path} plain encoding");
            assert_eq!(r_plain.headers()[header::VARY], "Accept-Encoding", "{path} plain vary");
            assert_eq!(r_plain.headers()[header::CACHE_CONTROL], want_cc, "{path} plain cc");
            let etag_plain = r_plain.headers()[header::ETAG].to_str().unwrap().to_string();
            let plain_bytes = axum::body::to_bytes(r_plain.into_body(), usize::MAX).await.unwrap();
            assert!(!plain_bytes.is_empty(), "{path} plain non-empty");

            // Explicit gzip;q=0 -> plain
            let r_q0 = app
                .clone()
                .oneshot(
                    Request::get(path)
                        .header(header::ACCEPT_ENCODING, "br, gzip;q=0")
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(r_q0.status(), StatusCode::OK, "{path} q=0");
            assert!(r_q0.headers().get(header::CONTENT_ENCODING).is_none(), "{path} q=0 encoding");
            assert_eq!(r_q0.headers()[header::ETAG], etag_plain.as_str(), "{path} q=0 etag");
            assert_eq!(axum::body::to_bytes(r_q0.into_body(), usize::MAX).await.unwrap(), plain_bytes);

            // Gzip
            let r_gz = app
                .clone()
                .oneshot(
                    Request::get(path)
                        .header(header::ACCEPT_ENCODING, "gzip, deflate, br")
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(r_gz.status(), StatusCode::OK, "{path} gzip");
            assert_eq!(r_gz.headers()[header::CONTENT_TYPE], want_ct, "{path} gzip ct");
            assert_eq!(r_gz.headers()[header::CONTENT_ENCODING], "gzip", "{path} gzip encoding");
            assert_eq!(r_gz.headers()[header::VARY], "Accept-Encoding", "{path} gzip vary");
            assert_eq!(r_gz.headers()[header::CACHE_CONTROL], want_cc, "{path} gzip cc");
            let etag_gz = r_gz.headers()[header::ETAG].to_str().unwrap().to_string();
            assert_ne!(etag_plain, etag_gz, "{path} etags must differ per encoding");
            let gz_bytes = axum::body::to_bytes(r_gz.into_body(), usize::MAX).await.unwrap();
            assert!(gz_bytes.len() < plain_bytes.len(), "{path} gzip ({}) < plain ({})", gz_bytes.len(), plain_bytes.len());
            // Deterministic RFC 1952 header: magic 1f 8b, method 08, flg 00 (no filename), mtime 0, os 255
            assert_eq!(&gz_bytes[..8], &[0x1f, 0x8b, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00], "{path} deterministic gzip header");
            assert_eq!(gz_bytes[9], 0xff, "{path} deterministic gzip OS byte");

            let mut decoded = Vec::with_capacity(plain_bytes.len());
            GzDecoder::new(&gz_bytes[..]).read_to_end(&mut decoded).unwrap();
            assert_eq!(decoded, plain_bytes.as_ref(), "{path} gzip round-trip mismatch");

            // Conditional 304 for matching encoding ETag; 200 when ETag is from the other encoding
            let r_304 = app
                .clone()
                .oneshot(
                    Request::get(path)
                        .header(header::ACCEPT_ENCODING, "gzip")
                        .header(header::IF_NONE_MATCH, etag_gz.as_str())
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(r_304.status(), StatusCode::NOT_MODIFIED, "{path} 304 gzip");
            assert_eq!(r_304.headers()[header::ETAG], etag_gz.as_str());
            assert_eq!(r_304.headers()[header::VARY], "Accept-Encoding");

            let r_cross = app
                .clone()
                .oneshot(
                    Request::get(path)
                        .header(header::ACCEPT_ENCODING, "gzip")
                        .header(header::IF_NONE_MATCH, etag_plain.as_str())
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(r_cross.status(), StatusCode::OK, "{path} cross-encoding etag must not 304");
            assert_eq!(r_cross.headers()[header::CONTENT_ENCODING], "gzip");
        }
    }
}
