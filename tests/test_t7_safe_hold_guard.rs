use armd::{panic_coord::InternalFaultLane, rt_core::safe_hold::mutations_fenced};

#[test]
fn safe_hold_closes_shared_mutation_fence() {
    let lane = InternalFaultLane::new();
    assert!(!mutations_fenced(&lane));
    lane.latch_control_safe_hold_fence();
    assert!(mutations_fenced(&lane));
}

#[tokio::test]
async fn fenced_rest_rejects_mutation_and_keeps_owner_status_available() {
    use std::sync::Arc;

    use armd::{create_router, model::ArmConfig, ArmSupervisor};
    use axum::body::{to_bytes, Body};
    use axum::http::{Request, StatusCode};
    use tower::ServiceExt;

    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    let startup = supervisor.legacy_safe_hold_control();
    startup
        .startup_timeout_restore
        .set(armd::driver::StartupTimeoutRestoreReport {
            skipped_reason: Some("pending calibration commit".into()),
            ..Default::default()
        })
        .unwrap();
    supervisor
        .internal_fault_lane()
        .latch_control_safe_hold_fence();
    let router = create_router(supervisor, armd::OperatorAuth::disabled());
    let blocked = router
        .clone()
        .oneshot(
            Request::post("/api/v1/vision/mode")
                .header("content-type", "application/json")
                .body(Body::from("{}"))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(blocked.status(), StatusCode::SERVICE_UNAVAILABLE);
    let body = to_bytes(blocked.into_body(), 4096).await.unwrap();
    assert!(String::from_utf8_lossy(&body).contains("INTERNAL_FAULT"));

    let status = router
        .oneshot(
            Request::get("/api/v1/owner/status")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(status.status(), StatusCode::OK);
    let body = to_bytes(status.into_body(), 8192).await.unwrap();
    let json: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(json["effective_owner"], "legacy");
    assert_eq!(json["timeout_restore"]["outcome"], "skipped");
    assert_eq!(
        json["timeout_restore"]["skipped_reason"],
        "pending calibration commit"
    );
}
