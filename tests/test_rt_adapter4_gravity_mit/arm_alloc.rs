use super::*;
use armd::rt_core::requests::lease::{ConnectionHandle, LeaseOutcome};

#[tokio::test]
async fn executor_damiao_post_ready_enable_is_heap_free() {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.control_frequency_hz = 50;
    cfg.lease_timeout_ms = 600_000;
    let pose = rest_pose_of(&cfg);
    let bus = configure_damiao_bus(pose, Duration::from_micros(300), TIMEOUT_2000_COUNTS);
    let driver = build_damiao_driver(bus.clone(), &cfg);
    let sup = ArmSupervisor::new(cfg).with_driver(Box::new(driver));
    let mut config = ExecutorConfig::for_tests(PERIOD_50HZ);
    config.alloc_timing = true;
    config.panic_policy = PanicPolicy::StopExecutor;
    let first_publish_counts = Arc::new(std::sync::OnceLock::new());
    let counts_on_writer = Arc::clone(&first_publish_counts);
    let hooks = PersistTestHooks {
        before_publish: Some(Arc::new(move || {
            counts_on_writer.get_or_init(armd::diagnostics::alloc::snapshot_counts);
        })),
        ..Default::default()
    };
    let handle = sup.start_executor_with_hooks(config, hooks).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while first_publish_counts.get().is_none() || sup.hub().latest().is_none() {
        assert!(
            Instant::now() < deadline,
            "timed out waiting for StateHub snapshot"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(first_publish_counts.get(), Some(&AllocCounts::ZERO));
    assert!(bus.with(|s| s.motors.iter().all(|m| !m.enabled)));
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

    let connection = ConnectionHandle::try_new(u64::MAX - 1, "fixture startup").unwrap();
    handle
        .open_connection_async(connection.id())
        .await
        .unwrap()
        .unwrap();
    let lease = sup
        .acquire_lease_ws(connection, "fixture startup", 1)
        .await
        .unwrap();
    let LeaseOutcome::Granted { generation, .. } = lease else {
        panic!("expected lease grant, got {lease:?}");
    };
    let snapshot = handle.planning_snapshot().unwrap();
    assert_eq!(snapshot.authority.lease_generation, generation);
    assert_eq!(snapshot.measured.len(), pose.len());
    assert_eq!(snapshot.commanded.len(), pose.len());
    assert_eq!(snapshot.feedback_instants.len(), pose.len());
    assert_eq!(snapshot.feedback_seqs.len(), pose.len());
    assert_eq!(snapshot.feedback_queue_bounds.len(), pose.len());
    armd::driver::rt_contract::testing::arm_executor_as(&handle, connection.id()).await;
    handle
        .disconnect_connection_async(connection)
        .await
        .unwrap();
    assert!(bus.with(|s| s.motors.iter().all(|m| m.enabled)));
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
    assert_eq!(sup.inner().control_thread_attempts(), 0);
    handle.emergency_disable_and_join();
    assert!(handle.is_exited());
}
