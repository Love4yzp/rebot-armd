use super::{MotionTestDriver, common, parkable_2dof_config};
use armd::api::ws::{
    set_test_ws_blocking_plan_paused, set_test_ws_worker_before_lock_paused,
    test_ws_blocking_plan_blocked_count, test_ws_connection_id_for_supervisor,
    test_ws_worker_before_lock_blocked_count,
};
use armd::driver::rt_contract::testing::PostReadySetup;
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks};
use armd::rt_core::requests::motion::{
    self, DEFAULT_MOTION_PLAN_DEADLINE, MotionInstallError, MotionPlanSnapshot, MotionRequest,
};
use armd::{ArmSupervisor, OperatorAuth, SupervisorInner, create_router};
use serde_json::json;
use std::sync::Arc;
use std::time::Duration;
use tokio::io::DuplexStream;

struct TestListener(Option<DuplexStream>);

impl axum::serve::Listener for TestListener {
    type Io = DuplexStream;
    type Addr = ();

    async fn accept(&mut self) -> (Self::Io, Self::Addr) {
        match self.0.take() {
            Some(stream) => (stream, ()),
            None => std::future::pending().await,
        }
    }

    fn local_addr(&self) -> std::io::Result<()> {
        Ok(())
    }
}

struct Pause {
    key: String,
    set: fn(&str, bool),
    count: fn(&str) -> usize,
}

impl Pause {
    fn new(key: String, set: fn(&str, bool), count: fn(&str) -> usize) -> Self {
        set(&key, true);
        Self { key, set, count }
    }

    async fn blocked(&self) {
        wait_for(|| (self.count)(&self.key) != 0).await;
    }
}

impl Drop for Pause {
    fn drop(&mut self) {
        (self.set)(&self.key, false);
    }
}

async fn wait_for(mut condition: impl FnMut() -> bool) {
    tokio::time::timeout(Duration::from_secs(2), async {
        while !condition() {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .expect("executor fixture did not reach the expected state");
}

#[derive(Clone, Copy)]
enum AfterRefusal {
    Replan,
    Stop,
    ExpireDuringReplan,
}

async fn drive_commanded_start_drift(after_refusal: AfterRefusal) {
    const START: [f32; 2] = [0.6, 0.3];
    const DRIFTED: f32 = 0.7;
    const GOAL: [f32; 2] = [0.8, 0.4];
    const REQUEST: u64 = 24603;

    let driver = MotionTestDriver::new(START.to_vec(), Duration::ZERO, Duration::ZERO, None).0;
    let sup = Arc::new(ArmSupervisor::new(parkable_2dof_config()).with_driver(Box::new(driver)));
    let setup = PostReadySetup::new(|inner, _| {
        inner.commanded_positions[0] = DRIFTED;
        inner.target_positions[0] = DRIFTED;
    });
    let exec = sup
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(10)),
            PersistTestHooks {
                after_release_fixture_setup: Some(setup.hook()),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    let (client, server) = tokio::io::duplex(16 * 1024);
    let app = create_router(sup.clone(), OperatorAuth::disabled());
    let server = tokio::spawn(async move {
        axum::serve(TestListener(Some(server)), app).await.unwrap();
    });
    let (mut ws, _) = tokio_tungstenite::client_async("ws://armd.test/api/v1/ws", client)
        .await
        .unwrap();
    let lease = common::ws_reply(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "drift-test"}),
        &["lease_granted"],
    )
    .await;
    let generation = lease["generation"].as_u64().unwrap();
    let epoch = sup.get_observation().await.epoch_id;
    let torque = common::rpc(
        &mut ws,
        generation,
        epoch,
        "/api/v1/torque",
        json!({"enable": true}),
    )
    .await;
    assert_eq!(torque["type"], "command_ack", "{torque}");

    let connection = test_ws_connection_id_for_supervisor(&sup).unwrap();
    let pause_planner = || {
        Pause::new(
            connection.clone(),
            set_test_ws_blocking_plan_paused,
            test_ws_blocking_plan_blocked_count,
        )
    };
    let first_plan = pause_planner();
    let refusal = Pause::new(
        format!("{connection}:motion_retry"),
        set_test_ws_worker_before_lock_paused,
        test_ws_worker_before_lock_blocked_count,
    );
    let admitted = || exec.broker().lock().unwrap().stats().admitted;
    let before_request = admitted();
    assert_eq!(sup.hub().latest().unwrap().obs.commanded_positions, START);
    let epoch = sup.get_observation().await.epoch_id;
    common::send(
        &mut ws,
        json!({
            "type": "command", "request_id": REQUEST, "generation": generation,
            "epoch_id": epoch, "path": "/api/v1/motion/jog",
            "body": {"target_positions": GOAL, "duration_secs": 0.4}
        }),
    )
    .await;
    first_plan.blocked().await;
    setup.request();
    wait_for(|| sup.hub().latest().unwrap().obs.commanded_positions[0] == DRIFTED).await;
    drop(first_plan);

    let refusal_or_reply = tokio::select! {
        () = refusal.blocked() => None,
        reply = common::next_of(&mut ws, &["command_ack", "command_reject"]) => Some(reply),
    };
    assert!(
        refusal_or_reply.is_none(),
        "first broker attempt must refuse with retryable commanded drift, got {refusal_or_reply:?}"
    );
    assert_eq!(admitted(), before_request + 1);
    assert!(!sup.hub().latest().unwrap().rt.owner.motion_active);

    let second_plan = pause_planner();
    if matches!(after_refusal, AfterRefusal::Stop) {
        let stop_generation = exec.stop_requests().request();
        wait_for(|| sup.hub().latest().unwrap().rt.stop_generation == stop_generation).await;
    }
    drop(refusal);

    let reply = match after_refusal {
        AfterRefusal::Stop => {
            tokio::select! {
                () = second_plan.blocked() => panic!("published stop must prevent dispatch of the retry planner"),
                reply = common::next_of(&mut ws, &["command_ack", "command_reject"]) => reply,
            }
        }
        AfterRefusal::Replan | AfterRefusal::ExpireDuringReplan => {
            second_plan.blocked().await;
            if matches!(after_refusal, AfterRefusal::ExpireDuringReplan) {
                tokio::time::sleep(DEFAULT_MOTION_PLAN_DEADLINE).await;
            }
            drop(second_plan);
            common::next_of(&mut ws, &["command_ack", "command_reject"]).await
        }
    };

    assert_eq!(reply["request_id"], REQUEST, "{reply}");
    match after_refusal {
        AfterRefusal::Replan => {
            assert_eq!(reply["type"], "command_ack", "{reply}");
            assert!(
                reply["action_id"].as_u64().is_some_and(|id| id > 0),
                "{reply}"
            );
            assert_eq!(admitted(), before_request + 2);
        }
        AfterRefusal::Stop | AfterRefusal::ExpireDuringReplan => {
            let expected = match after_refusal {
                AfterRefusal::Stop => "STOPPED",
                _ => "DEADLINE_EXPIRED",
            };
            assert_eq!(reply["type"], "command_reject", "{reply}");
            assert_eq!(reply["code"], expected, "{reply}");
            assert_eq!(
                admitted(),
                before_request + 1,
                "retry must not reach the broker"
            );
            assert!(!sup.hub().latest().unwrap().rt.owner.motion_active);
        }
    }
    drop(ws);
    server.abort();
    exec.stop_and_join();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_ws_commanded_drift_replans_and_acks_original_request() {
    drive_commanded_start_drift(AfterRefusal::Replan).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_ws_stop_after_drift_refusal_prevents_replanning() {
    drive_commanded_start_drift(AfterRefusal::Stop).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_ws_drift_replan_uses_original_deadline() {
    drive_commanded_start_drift(AfterRefusal::ExpireDuringReplan).await;
}

#[test]
fn legacy_motion_freshness_preserves_retry_for_commanded_dimension_drift() {
    let mut inner = SupervisorInner::new(parkable_2dof_config());
    let snapshot = MotionPlanSnapshot::from_supervisor(&inner);
    let plan = motion::prepare_motion(
        &snapshot,
        &MotionRequest::jog(vec![0.1, 0.2], Some(1.0), None),
    )
    .unwrap();
    inner.commanded_positions.pop().unwrap();
    assert_eq!(
        motion::verify_motion_freshness(&inner, &plan.slot),
        Err(MotionInstallError::StartDrifted),
    );
}
