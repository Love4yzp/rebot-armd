use std::sync::Arc;

use armd::api::create_router_with_auth;
use armd::api::routes::{lookup, RestMethod, RouteKey};
use armd::auth::OperatorAuth;
use armd::{model::ArmConfig, ArmSupervisor};
use axum::body::Body;
use axum::http::{header, Request, StatusCode};
use tower::ServiceExt;

#[tokio::test]
async fn safe_hold_injection_is_absent_for_every_auth_state() {
    const PATH: &str = "/api/v1/diagnostics/inject_safe_hold";
    assert!(lookup(RouteKey::rest(RestMethod::Post, PATH)).is_none());

    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    let open = create_router_with_auth(supervisor.clone(), OperatorAuth::disabled());
    let pin = format!("{:06}", std::process::id() % 1_000_000);
    let auth = OperatorAuth::enforced(pin.clone(), 60);
    let (token, _) = auth.unlock(&pin).unwrap();
    assert!(!auth.is_operator(None));
    assert!(auth.is_operator(Some(&token)));
    let locked = create_router_with_auth(supervisor, auth);

    for (mode, router, token) in [
        ("disabled", open, None),
        ("anonymous", locked.clone(), None),
        ("operator", locked, Some(token)),
    ] {
        let mut request = Request::post(PATH);
        if let Some(token) = token {
            request = request.header(header::AUTHORIZATION, format!("Bearer {token}"));
        }
        let response = router.oneshot(request.body(Body::empty()).unwrap()).await.unwrap();
        assert_eq!(response.status(), StatusCode::NOT_FOUND, "{mode}");
    }
}
