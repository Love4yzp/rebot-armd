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
    let with_local_generation = owner_routing_reject(&unknown, &supervisor, "ws:1", 7);
    let without_local_generation = owner_routing_reject(&unknown, &supervisor, "ws:1", 0);
    let with_wire_generation = owner_routing_reject(
        &json!({"type": "unknown_msg_kind", "generation": 7, "epoch_id": 1}),
        &supervisor,
        "ws:1",
        7,
    );
    let malformed_generations = [json!("7"), json!(0)].map(|generation| {
        owner_routing_reject(
            &json!({"type": "unknown_msg_kind", "generation": generation}),
            &supervisor,
            "ws:1",
            7,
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
