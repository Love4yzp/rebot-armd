use super::*;
use crate::model::ArmConfig;
use crate::rt_core::executor::ExecutorConfig;

#[tokio::test]
async fn executor_unknown_frame_without_generation_reports_lease_loss() {
    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    let executor = supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();

    let unknown = json!({"type": "unknown_msg_kind", "foo": 1});
    let with_local_generation = owner_routing_reject(&unknown, None, &supervisor, "ws:1", 7, None);
    let without_local_generation = owner_routing_reject(&unknown, None, &supervisor, "ws:1", 0, None);
    let with_wire_generation = owner_routing_reject(
        &json!({"type": "unknown_msg_kind", "generation": 7, "epoch_id": 1}),
        None,
        &supervisor,
        "ws:1",
        7,
        None,
    );
    let malformed_generations = [json!("7"), json!(0)].map(|generation| {
        owner_routing_reject(
            &json!({"type": "unknown_msg_kind", "generation": generation}),
            None,
            &supervisor,
            "ws:1",
            7,
            None,
        )
    });
    executor.stop_and_join();

    assert_eq!(
        with_local_generation,
        Some(json!({"type": "lease_lost", "generation": 7, "reason": "expired"}))
    );
    assert_eq!(
        without_local_generation,
        Some(json!({"type": "lease_lost", "generation": 0}))
    );
    for reply in malformed_generations {
        assert_eq!(reply, with_local_generation);
    }
    assert_eq!(with_wire_generation, None);
}

#[tokio::test]
async fn executor_distinguishes_unknown_commands_from_unrouted_commands() {
    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    let executor = supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    let epoch = supervisor.fresh_snapshot(None).await.unwrap().obs.epoch_id;

    for (path, body, message) in [
        ("/api/v1/does_not_exist", json!({}), "Unknown actuator command"),
        ("/api/v1/action/does_not_exist", json!({}), "Unknown action"),
        ("/api/v1/action/does_not_exist", json!(null), "Command body must be an object"),
        ("/api/v1/does_not_exist", json!(null), "Command body must be an object"),
    ] {
        let wire_epoch = if body.is_object() { epoch } else { epoch + 1 };
        let command = json!({
            "type": "command", "path": path, "body": body,
            "epoch_id": wire_epoch, "generation": 7, "request_id": 4,
        });
        assert_eq!(
            owner_routing_reject(&command, None, &supervisor, "ws:1", 7, None),
            Some(json!({
                "type": "command_reject", "request_id": 4,
                "status": 400, "code": "INVALID_COMMAND", "error": "INVALID_COMMAND",
                "message": message, "epoch_id": epoch, "safety_state": null,
            })),
        );
    }

    let unrouted = json!({
        "type": "command", "path": crate::api::routes::LEGACY_ONLY_WS_PROBE,
        "request_id": 5, "body": {},
    });
    let reply = owner_routing_reject(&unrouted, None, &supervisor, "ws:1", 7, None).unwrap();
    assert_eq!(reply["status"], 503);
    assert_eq!(reply["code"], "EXECUTOR_ROUTING_PENDING");
    executor.stop_and_join();
}
