use super::*;

#[tokio::test]
async fn generated_handlers_resolve_to_registry_entries_including_head() {
    use tower::ServiceExt;

    let router = build_rest_router()
        .layer(middleware::from_fn(
            |request: Request<Body>, _: Next| async move {
                let mut response = StatusCode::NO_CONTENT.into_response();
                response
                    .extensions_mut()
                    .insert(matched_rest_spec(&request));
                response
            },
        ))
        .with_state(Arc::new(ArmSupervisor::new(
            crate::model::ArmConfig::rebot_dm(),
        )));

    // the camera orientation routes exist only with the service (ARMD_CAMERA_ORIENTATION=on)
    let camera = crate::camera_orientation::enabled();
    for entry in REST_ROUTES.iter().filter(|e| camera || !e.template.starts_with(crate::camera_orientation::api::PATH)) {
        let sample = entry
            .template
            .split('/')
            .map(|segment| {
                if segment.starts_with("{*") {
                    "sample/file"
                } else if segment.starts_with('{') {
                    "sample"
                } else {
                    segment
                }
            })
            .collect::<Vec<_>>()
            .join("/");
        let methods = [
            Some(entry.method.to_http()),
            (entry.method == RestMethod::Get).then_some(Method::HEAD),
        ];
        for method in methods.into_iter().flatten() {
            let response = router
                .clone()
                .oneshot(
                    Request::builder()
                        .method(method.clone())
                        .uri(&sample)
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(
                response.extensions().get::<Option<&'static RouteSpec>>(),
                Some(&Some(&entry.spec)),
                "{method} {sample}",
            );
        }
    }
}

#[tokio::test]
async fn executor_rest_fallback_cannot_bypass_handler_classification_or_fault_fence() {
    use tower::ServiceExt;

    let sup = Arc::new(ArmSupervisor::new(crate::model::ArmConfig::rebot_dm()));
    let handle = sup
        .start_executor(crate::rt_core::executor::ExecutorConfig::for_tests(
            std::time::Duration::from_millis(20),
        ))
        .await
        .unwrap();
    let router = gate_rest_router(
        build_rest_router().route(
            "/api/v1/observation",
            axum::routing::put(|| async { StatusCode::IM_A_TEAPOT }),
        ),
        sup.clone(),
    )
    .with_state(sup.clone());

    let send = |method, path| {
        router.clone().oneshot(
            Request::builder()
                .method(method)
                .uri(path)
                .body(Body::empty())
                .unwrap(),
        )
    };
    let unclassified = send(Method::PUT, "/api/v1/observation").await.unwrap();
    assert_eq!(unclassified.status(), StatusCode::SERVICE_UNAVAILABLE);
    let body = axum::body::to_bytes(unclassified.into_body(), 4096)
        .await
        .unwrap();
    assert!(String::from_utf8_lossy(&body).contains("EXECUTOR_ROUTING_PENDING"));

    sup.internal_fault_lane().latch_control_safe_hold_fence();
    let fenced = send(Method::POST, "/api/v1/torque").await.unwrap();
    assert_eq!(fenced.status(), StatusCode::SERVICE_UNAVAILABLE);
    let body = axum::body::to_bytes(fenced.into_body(), 4096)
        .await
        .unwrap();
    assert!(String::from_utf8_lossy(&body).contains("INTERNAL_FAULT"));
    let fallback = send(Method::OPTIONS, "/api/v1/observation").await.unwrap();
    assert_eq!(fallback.status(), StatusCode::METHOD_NOT_ALLOWED);
    assert!(fallback.headers()[axum::http::header::ALLOW]
        .to_str()
        .unwrap()
        .contains("GET"));
    drop(handle);
}
