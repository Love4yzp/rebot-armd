use super::*;
use crate::model::{ArmConfig, JointLimit, RestingPosePolicy};
use crate::rt_core::broker::DeliveryDecision;
use crate::rt_core::executor::ExecutorConfig;
use crate::rt_core::reply_router::WsWireAckTracker;
use crate::rt_core::requests::lease::{
    ConnectionHandle, LeaseOutcome, OwnerAuthPolicy, TorqueWsOutcome,
};

async fn executor_motion_reply(path: &'static str, body: Value) -> (Value, u64) {
    let mut config = ArmConfig::default();
    config.dof = 2;
    config.limits = vec![
        JointLimit::new("j1", -3.0, 3.0, 2.0, 5.0),
        JointLimit::new("j2", -3.0, 3.0, 2.0, 5.0),
    ];
    config.home_positions = vec![0.0; 2];
    config.resting_pose = Some(RestingPosePolicy {
        positions: None,
        position_tolerances: vec![0.08; 2],
        max_total_deviation: 0.16,
        max_velocity: 0.015,
        joint_max_velocities: vec![],
        support_torque_limits: vec![(0, 1.0)],
        support_load_limits: vec![],
        feedback_max_age_ms: 200,
    });
    let supervisor = Arc::new(ArmSupervisor::new(config));
    let executor = supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();

    let connection = ConnectionHandle::from_ws_id(1).unwrap();
    executor
        .open_connection_with_reply_sink_async(1, Arc::new(|_, _| DeliveryDecision::Delivered))
        .await
        .unwrap()
        .unwrap();
    let LeaseOutcome::Granted { generation, .. } = supervisor
        .acquire_lease_ws(connection, "motion-parity", 0)
        .await
        .unwrap()
    else {
        panic!("expected an executor lease grant");
    };
    let epoch = supervisor.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let torque = supervisor
        .torque_ws(
            connection,
            generation,
            Some(epoch),
            true,
            1,
            Ok(true),
            OwnerAuthPolicy::None,
            crate::auth::OperatorGrant::unenforced(),
            supervisor.capture_admission_stamp(),
        )
        .await
        .unwrap();
    assert!(
        matches!(
            torque,
            TorqueWsOutcome::Accepted {
                is_torqued: true,
                ..
            }
        ),
        "{torque:?}"
    );

    let entry = ENTRIES.iter().find(|e| e.key.path == Some(path)).unwrap();
    let closing = Arc::new(AtomicBool::new(false));
    let tasks = ConnectionTasks::new();
    let mut request_id = Some(1);
    let frame = json!({
        "type": "command",
        "path": path,
        "epoch_id": epoch,
        "generation": generation,
        "request_id": 2,
        "body": body,
    });
    let result = handle_executor_ws_motion(
        FrameKind::Command,
        Some(entry),
        &frame,
        supervisor.capture_admission_stamp(),
        1,
        "motion-parity",
        &Arc::new(AtomicU64::new(generation)),
        &Mutex::new(Some("motion-parity".into())),
        &mut request_id,
        &supervisor,
        &closing,
        &Arc::new(AtomicBool::new(false)),
        &Arc::new(WsWireAckTracker::new()),
        &tasks,
    )
    .await;
    closing.store(true, Ordering::Release);
    tasks.shutdown_and_join(Duration::from_millis(50)).await;
    executor.stop_and_join();
    let Some(actions::ExecutorActionDispatch::Reply { reply, .. }) = result else {
        panic!("expected an executor motion reply");
    };
    (reply, epoch)
}

#[tokio::test]
async fn executor_motion_ack_reports_published_state() {
    let (reply, epoch) = executor_motion_reply(
        "/api/v1/motion/jog",
        json!({"target_positions": [0.1, 0.0], "duration_secs": 1.0}),
    )
    .await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_eq!(reply["request_id"], 2);
    assert_eq!(reply["epoch_id"], epoch);
    assert_eq!(reply["status"], "accepted");
    assert_eq!(reply["safety_state"], "Moving");
    assert_eq!(reply["control_mode"], "position");
    assert_eq!(reply["is_torqued"], true);
    assert!(reply["action_id"].as_u64().is_some_and(|id| id > 0));
    assert_eq!(reply["expected_duration_s"], 1.0);
}

#[tokio::test]
async fn executor_park_ack_includes_settle_allowance() {
    let (reply, _) = executor_motion_reply("/api/v1/motion/unload", json!({})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_eq!(reply["expected_duration_s"], 2.3);
}

#[tokio::test]
async fn motion_ack_uses_the_published_install_and_bounds_a_missing_sample() {
    use crate::rt_core::broker::BootId;
    use crate::rt_core::publish::{state_channel, PublishedOwnerMeta, RtInputs};

    let boot = BootId(42);
    let (mut publisher, hub) = state_channel(2);
    let publish = |publisher: &mut crate::rt_core::publish::StatePublisher, boot, id, state| {
        let mut observation = crate::ArmObservation::blank();
        observation.safety_state = state;
        let mut action = crate::motion::ActionStatus::blank();
        action.id = id;
        observation.action = Some(action);
        let now = Instant::now();
        let _ = publisher.publish(
            id,
            now,
            now + Duration::from_millis(50),
            observation,
            RtInputs {
                positions: &[0.0; 2],
                velocities: &[0.0; 2],
                commanded_positions: &[0.0; 2],
                commanded_velocities: &[0.0; 2],
                feedback_instants: &[None; 2],
                feedback_seqs: &[0; 2],
                feedback_queue_bounds: &[],
                owner: PublishedOwnerMeta { boot, ..PublishedOwnerMeta::default() },
                meta: Default::default(),
                torque_backoff: None,
                power_diag: Default::default(),
            },
        );
    };
    publish(&mut publisher, boot, 1, crate::safety::SafetyState::Armed);
    let before = hub.latest().unwrap();
    let closing = AtomicBool::new(false);
    let waiting = motion_ack_snapshot(
        &hub, before.clone(), boot, 2, &closing, Instant::now() + Duration::from_secs(1),
    );
    tokio::pin!(waiting);
    assert!(futures_util::poll!(&mut waiting).is_pending());
    publish(&mut publisher, boot, 2, crate::safety::SafetyState::Moving);
    let after = waiting.await;
    assert_eq!(after.obs.action.as_ref().unwrap().id, 2);
    assert_eq!(after.obs.safety_state, crate::safety::SafetyState::Moving);

    let expired = motion_ack_snapshot(&hub, before, boot, 3, &closing, Instant::now()).await;
    assert_eq!(expired.obs.action.as_ref().unwrap().id, 2);

    publish(&mut publisher, BootId(43), 3, crate::safety::SafetyState::Idle);
    let changed_owner = motion_ack_snapshot(
        &hub, after, boot, 3, &closing, Instant::now() + Duration::from_secs(1),
    )
    .await;
    assert_eq!(changed_owner.rt.owner.boot, boot);
    assert_eq!(changed_owner.obs.action.as_ref().unwrap().id, 2);
}
