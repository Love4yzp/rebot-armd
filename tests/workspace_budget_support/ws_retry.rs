use super::*;
use serde_json::json;

#[tokio::test]
async fn ws_cartesian_drift_retries_the_same_request() {
    use armd::api::ws::{
        set_test_ws_blocking_plan_paused, test_ws_blocking_plan_blocked_count,
        test_ws_connection_id_for_supervisor,
    };
    use armd::rt_core::requests::actions::ActionSnapshot;

    struct Unpause(String);
    impl Drop for Unpause {
        fn drop(&mut self) {
            set_test_ws_blocking_plan_paused(&self.0, false);
        }
    }

    let q0 = INSPECT;
    let driver = OffsetFollowDriver::stationary(&q0, &[0.0; 7]);
    let live_positions = driver.positions.clone();
    let sup = Arc::new(ArmSupervisor::new(base_cfg()).with_driver(Box::new(driver)));
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = q0.to_vec();
        inner.measured_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
    }
    let exec = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .unwrap();
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let address = listener.local_addr().unwrap();
    let server = tokio::spawn({
        let sup = sup.clone();
        async move {
            axum::serve(
                listener,
                armd::create_router(sup, armd::OperatorAuth::disabled()),
            )
            .await
            .unwrap();
        }
    });
    let (mut ws, generation) = common::controller(address).await;
    let epoch = sup.get_observation().await.epoch_id;
    let reply = common::rpc(
        &mut ws,
        generation,
        epoch,
        "/api/v1/torque",
        json!({"enable": true}),
    )
    .await;
    assert_eq!(reply["type"], "command_ack", "enable: {reply}");
    tokio::time::sleep(Duration::from_millis(60)).await;
    let connection = test_ws_connection_id_for_supervisor(&sup).unwrap();
    let pause = Unpause(connection);
    set_test_ws_blocking_plan_paused(&pause.0, true);

    let epoch = sup.get_observation().await.epoch_id;
    let request_id = 24601;
    common::send(
        &mut ws,
        json!({
            "type": "command", "request_id": request_id, "generation": generation,
            "epoch_id": epoch, "path": "/api/v1/action/move_relative",
            "body": {"frame": "base", "d": [0.01, 0.0, 0.0], "path": "linear"}
        }),
    )
    .await;
    let deadline = Instant::now() + Duration::from_secs(3);
    while test_ws_blocking_plan_blocked_count(&pause.0) != 1 {
        assert!(
            Instant::now() < deadline,
            "the first WS planner did not pause"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let snapshot =
        |deadline| ActionSnapshot::capture(&sup, sup.capture_admission_stamp(), deadline);
    let original = snapshot(deadline).await.unwrap();
    let drift = armd::supervisor::MEASURED_START_DRIFT_TOL_RAD + 0.005;
    live_positions.lock().unwrap()[0] = original.measured_positions[0] + drift;
    loop {
        let live = snapshot(deadline).await.unwrap();
        if (live.measured_positions[0] - original.measured_positions[0]).abs()
            > armd::supervisor::MEASURED_START_DRIFT_TOL_RAD
        {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "the drift did not reach the executor"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    drop(pause);
    let reply = common::next_of(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(reply["request_id"], request_id);
    assert_eq!(
        reply["type"], "command_ack",
        "stale WS plan must retry and install: {reply}"
    );
    assert!(sup.hub().latest().unwrap().rt.owner.motion_active);

    let epoch = sup.get_observation().await.epoch_id;
    common::rpc(&mut ws, generation, epoch, "/api/v1/motion/stop", json!({})).await;
    tokio::time::timeout(Duration::from_secs(3), async {
        while sup.hub().latest().unwrap().rt.owner.motion_active {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("retried motion did not stop during teardown");

    server.abort();
    drop(ws);
    exec.stop_and_join();
}

#[tokio::test]
async fn ws_joint_bridge_retry_keeps_request_id_and_fails_closed_if_drift_persists() {
    use armd::api::ws::{
        set_test_ws_blocking_plan_paused, test_ws_blocking_plan_blocked_count,
        test_ws_connection_id_for_supervisor,
    };
    use armd::chain::EvalBufs;
    use armd::rt_core::executor::PersistTestHooks;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    struct Unpause(String);
    impl Drop for Unpause {
        fn drop(&mut self) {
            set_test_ws_blocking_plan_paused(&self.0, false);
        }
    }

    for recover in [true, false] {
        let (cfg, start, measured, goal) = super::candidate_caps::subdivided_bridge_fixture();
        let driver = OffsetFollowDriver::stationary(&start, &[0.0; 7]);
        let feedback = driver.positions.clone();
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(driver)));
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions.copy_from_slice(&start);
            inner.measured_positions.copy_from_slice(&start);
            inner.target_positions.copy_from_slice(&start);
        }

        let inject = Arc::new(AtomicBool::new(false));
        let bridges = Arc::new(AtomicUsize::new(0));
        let exec = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(20)),
                PersistTestHooks {
                    before_publish: Some(Arc::new({
                        let feedback = feedback.clone();
                        let inject = inject.clone();
                        let bridges = bridges.clone();
                        move || {
                            if inject.load(Ordering::Acquire) && EvalBufs::rt_cert_cell_count() == 1
                            {
                                bridges.fetch_add(1, Ordering::Release);
                                if recover {
                                    feedback.lock().unwrap().copy_from_slice(&start);
                                }
                            }
                        }
                    })),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let server = tokio::spawn({
            let sup = sup.clone();
            async move {
                axum::serve(
                    listener,
                    armd::create_router(sup, armd::OperatorAuth::disabled()),
                )
                .await
                .unwrap()
            }
        });
        let (mut ws, generation) = common::controller(address).await;
        let epoch = sup.get_observation().await.epoch_id;
        let enabled = common::rpc(
            &mut ws,
            generation,
            epoch,
            "/api/v1/torque",
            json!({"enable": true}),
        )
        .await;
        assert_eq!(enabled["type"], "command_ack", "{enabled}");

        let pause = Unpause(test_ws_connection_id_for_supervisor(&sup).unwrap());
        set_test_ws_blocking_plan_paused(&pause.0, true);
        let epoch = sup.get_observation().await.epoch_id;
        let request_id = 24602;
        common::send(
            &mut ws,
            json!({
                "type": "command", "request_id": request_id, "generation": generation,
                "epoch_id": epoch, "path": "/api/v1/motion/jog",
                "body": {"target_positions": goal, "duration_secs": 0.4}
            }),
        )
        .await;
        tokio::time::timeout(Duration::from_secs(3), async {
            while test_ws_blocking_plan_blocked_count(&pause.0) != 1 {
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
            inject.store(true, Ordering::Release);
            feedback.lock().unwrap().copy_from_slice(&measured);
            while sup.hub().latest().unwrap().rt.positions[0] != measured[0] {
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
        })
        .await
        .expect("initial joint planner paused and measured drift published");
        drop(pause);

        let reply = tokio::time::timeout(
            Duration::from_secs(5),
            common::next_of(&mut ws, &["command_ack", "command_reject"]),
        )
        .await
        .expect("bounded bridge retry response");
        assert_eq!(reply["request_id"], request_id);
        assert_eq!(
            bridges.load(Ordering::Acquire),
            1,
            "original live bridge must be evaluated"
        );
        if recover {
            assert_eq!(
                reply["type"], "command_ack",
                "fresh bridge must install: {reply}"
            );
        } else {
            assert_eq!(reply["type"], "command_reject", "{reply}");
            assert_eq!(reply["code"], "PLAN_STALE", "{reply}");
            assert!(!sup.hub().latest().unwrap().rt.owner.motion_active);
        }
        drop(ws);
        server.abort();
        exec.stop_and_join();
    }
}
