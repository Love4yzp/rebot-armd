#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn verified_idle_disable_sends_no_frames_and_rest_keeps_its_lease_fence() {
    use armd::rt_core::requests::lease::{OwnerAuthPolicy, TorqueWsOutcome};
    use tower::ServiceExt;

    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits(), clock.clone());
    let driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits())
        .unwrap();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(driver)));
    bus.with(|s| s.push_all_feedback());
    sup.tick(0.02).await;
    {
        let mut core = sup.inner().write().await;
        assert_eq!(core.enable_lifecycle(), armd::supervisor::EnableLifecycle::Disarmed);
        assert!(core.driver.as_ref().unwrap().read().unwrap().is_hardware_disarmed_confirmed());
        // Model an owner that has recorded its already-confirmed disarm.
        core.torque_intent = armd::supervisor::TorqueIntent::Off;
    }
    clock.advance(Duration::from_millis(300));
    let obs = sup.get_observation().await;
    assert_eq!(obs.safety_state, SafetyState::Idle);
    assert!(!obs.is_torqued);

    bus.clear_log();
    let conn = sup.try_claim_ws_slot().unwrap();
    sup.register_ws_connection_for_slot(conn.id())
        .await
        .unwrap();
    let holder = format!("connection:{}", conn.id());
    let generation = sup.acquire_lease(&holder).await.unwrap();
    let disable = |generation, request_id| {
        sup.torque_ws(
            conn,
            generation,
            Some(obs.epoch_id),
            true,
            request_id,
            Ok(false),
            OwnerAuthPolicy::None,
            armd::auth::OperatorGrant::unenforced(),
            sup.capture_admission_stamp(),
        )
    };
    let router = armd::api::create_router(sup.clone(), armd::auth::OperatorAuth::disabled());
    for (index, path) in ["/api/v1/torque", "/api/v1/arm", "/api/v1/torque"]
        .into_iter()
        .enumerate()
    {
        let ack = disable(generation, index as u64 + 1).await.unwrap();
        assert!(
            matches!(
                ack,
                TorqueWsOutcome::Accepted {
                    is_torqued: false,
                    ..
                }
            ),
            "{ack:?}"
        );
        assert_eq!(sup.inner().read().await.torque_intent, armd::supervisor::TorqueIntent::Off);
        let http = router
            .clone()
            .oneshot(
                axum::http::Request::post(path)
                    .header("content-type", "application/json")
                    .body(axum::body::Body::from(r#"{"enable":false}"#))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(http.status(), axum::http::StatusCode::CONFLICT);
        let bytes = axum::body::to_bytes(http.into_body(), 4096).await.unwrap();
        let body: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(body["code"], "LEASE_ACTIVE", "{body}");
    }
    assert_eq!(sup.disable_torque().await.unwrap(), SafetyState::Idle);
    assert!(bus.tx_log().is_empty(), "{:?}", bus.tx_log());

    let stop_gen = sup.current_stop_gen();
    assert!(sup.inner().write().await.authorized_stop());
    assert!(sup.current_stop_gen() > stop_gen);
    let after_stop = disable(generation, 4).await.unwrap();
    assert!(
        matches!(after_stop, TorqueWsOutcome::Accepted { is_torqued: false, .. }),
        "{after_stop:?}"
    );
    assert!(bus.tx_log().is_empty(), "{:?}", bus.tx_log());

    assert!(sup.release_lease(&holder, generation).await);
    let revoked = disable(generation, 5).await.unwrap();
    assert!(matches!(revoked, TorqueWsOutcome::LeaseLost { .. }), "{revoked:?}");
    assert!(bus.tx_log().is_empty(), "{:?}", bus.tx_log());

    let expired = sup.acquire_lease(&holder).await.unwrap();
    {
        let mut core = sup.inner().write().await;
        let timeout = core.lease_timeout;
        core.active_lease.as_mut().unwrap().acquired_at = Instant::now() - timeout;
    }
    let outcome = disable(expired, 6).await.unwrap();
    assert!(matches!(outcome, TorqueWsOutcome::LeaseLost { .. }), "{outcome:?}");
    assert!(bus.tx_log().is_empty(), "{:?}", bus.tx_log());
}

#[test]
fn executor_disable_after_estop_acknowledges_aged_disarm_without_frames() {
    let mut rig = ExecRig::new();
    assert!(rig.fx.core.driver.as_ref().unwrap().read().unwrap().is_hardware_disarmed_confirmed());
    rig.fx.core.torque_intent = armd::supervisor::TorqueIntent::Off;
    rig.clock.advance(Duration::from_millis(300));
    rig.fx.core.apply_stop_policy(StopPolicy::EStopLatch);
    let epoch = rig.fx.core.safety.epoch_id();
    rig.bus.clear_log();
    // Exercise the owner install in isolation from the release's periodic status polls.
    let progress = armd::rt_core::requests::lease::install_torque_off_transition(&mut rig.fx.core);
    assert!(matches!(progress, Ok(Ok(armd::rt_core::ops::TorqueProgress::Done))));
    assert_eq!(*rig.fx.core.safety.state(), SafetyState::EStop);
    assert_eq!(rig.fx.core.safety.epoch_id(), epoch);
    assert!(rig.bus.tx_log().is_empty(), "{:?}", rig.bus.tx_log());
}

#[test]
fn cached_disarm_requires_causal_feedback_and_is_invalidated_by_adverse_status() {
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits(), clock.clone());
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits())
        .unwrap();
    assert!(!driver.has_confirmed_disarm_since_last_enable());

    bus.with(|state| state.push_all_feedback());
    driver.read_joint_states().unwrap();
    assert!(driver.has_confirmed_disarm_since_last_enable());
    clock.advance(Duration::from_millis(300));
    assert!(!driver.is_hardware_disarmed_confirmed());
    assert!(driver.has_confirmed_disarm_since_last_enable());

    bus.with(|state| {
        state.motors[6].enabled = true;
        state.push_feedback(6);
    });
    driver.read_joint_states().unwrap();
    clock.advance(Duration::from_millis(300));
    assert!(!driver.has_confirmed_disarm_since_last_enable());
}
