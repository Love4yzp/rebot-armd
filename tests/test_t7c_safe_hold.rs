#![cfg(feature = "testing")]

use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, HoldPassReport, JointHoldStatus,
    JointTarget,
};
use armd::model::{ArmConfig, JointState};
use armd::rt_core::executor::{ExecutorConfig, PanicPolicy, PersistTestHooks, RtExecutorHandle};
use armd::{supervisor::PanicDisableOutcome, ArmSupervisor};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use std::sync::{
    atomic::{AtomicBool, AtomicU32, Ordering},
    Arc,
};
use std::time::{Duration, Instant};
use tokio_tungstenite::{connect_async, tungstenite::Message, MaybeTlsStream, WebSocketStream};

struct Feedback {
    position: AtomicU32,
    paused: AtomicBool,
    entered: AtomicBool,
}

struct Driver {
    shared: Arc<Feedback>,
    enabled: bool,
}

armd::memory_rt_ext!(Driver);

impl ArmDriver for Driver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            ..Default::default()
        }
    }

    fn enable_state(&self) -> EnableState {
        if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![JointState::default(); 6])
    }

    fn read_joint_states_safe_hold(
        &mut self,
        out: &mut Vec<JointState>,
        _: Instant,
        _: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        if self.shared.paused.load(Ordering::Acquire) {
            self.shared.entered.store(true, Ordering::Release);
            while self.shared.paused.load(Ordering::Acquire) {
                std::thread::sleep(Duration::from_millis(1));
            }
        }
        out[0].position = f32::from_bits(self.shared.position.load(Ordering::Acquire));
        Ok((1, false))
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.resize(6, Some(Duration::ZERO));
        out.fill(Some(Duration::ZERO));
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn write_measured_hold_masked(
        &mut self,
        mask: u64,
        targets: &[JointTarget],
    ) -> Result<HoldPassReport, ArmDriverError> {
        self.write_joint_targets(targets)?;
        let mut report = HoldPassReport::empty(targets.len());
        for (axis, status) in report.joint_status.iter_mut().take(report.dof).enumerate() {
            if mask & (1 << axis) != 0 {
                *status = JointHoldStatus::Held;
                report.sent_any = true;
            }
        }
        Ok(report)
    }

    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.enabled = enabled;
        Ok(())
    }
}

type Socket = WebSocketStream<MaybeTlsStream<tokio::net::TcpStream>>;

async fn frame(ws: &mut Socket, predicate: impl Fn(&Value) -> bool) -> Value {
    tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let msg = ws.next().await.unwrap().unwrap();
            if let Message::Text(text) = msg {
                let value: Value = serde_json::from_str(&text).unwrap();
                if predicate(&value) {
                    return value;
                }
            }
        }
    })
    .await
    .expect("expected WebSocket frame")
}

async fn send(ws: &mut Socket, value: Value) {
    ws.send(Message::Text(value.to_string().into()))
        .await
        .unwrap();
}

async fn until(mut predicate: impl FnMut() -> bool) {
    tokio::time::timeout(Duration::from_secs(3), async {
        while !predicate() {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    })
    .await
    .expect("SAFE-HOLD fixture did not progress");
}

async fn fixture(startup: bool) -> (Arc<ArmSupervisor>, Arc<Feedback>, Option<RtExecutorHandle>) {
    let shared = Arc::new(Feedback {
        position: AtomicU32::new(0.25f32.to_bits()),
        paused: AtomicBool::new(false),
        entered: AtomicBool::new(false),
    });
    let supervisor = Arc::new(
        ArmSupervisor::new(ArmConfig::default()).with_driver(Box::new(Driver {
            shared: shared.clone(),
            enabled: true,
        })),
    );
    let tail_panic = Arc::new(AtomicBool::new(false));
    let mut config = ExecutorConfig::for_tests(Duration::from_millis(20));
    config.panic_policy = PanicPolicy::StopExecutor;
    let handle = supervisor
        .start_executor_with_hooks(
            config,
            PersistTestHooks {
                panic_in_startup_setup: startup,
                panic_in_release_tail_once: Some(tail_panic.clone()),
                ..Default::default()
            },
        )
        .await;
    let handle = if startup {
        assert!(handle.is_err());
        None
    } else {
        let handle = handle.unwrap();
        tail_panic.store(true, Ordering::Release);
        Some(handle)
    };
    until(|| {
        supervisor.is_detached_safe_hold_active()
            && supervisor.active_safe_hold_control().ticks() >= 2
    })
    .await;

    (supervisor, shared, handle)
}

async fn exercise_socket_contract(startup: bool) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let (supervisor, shared, handle) = fixture(startup).await;
    let auth = armd::auth::OperatorAuth::enforced("123456", 60);
    let (token, _) = auth.unlock("123456").unwrap();
    let router = armd::api::create_router(supervisor.clone(), auth);
    let server = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    let http = reqwest::Client::builder().no_proxy().build().unwrap();
    let url = |path| format!("http://{addr}/api/v1/{path}");
    let observation = || async {
        http.get(url("observation"))
            .send()
            .await
            .unwrap()
            .error_for_status()
            .unwrap()
            .json::<Value>()
            .await
            .unwrap()
    };
    let first = observation().await;
    assert_eq!(first["positions"][0], 0.25);
    assert_eq!(first["safe_hold"]["reason"], "control_panic");
    assert_eq!(first["safety_state"], "EStop");

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws?obs_hz=50"))
        .await
        .unwrap();
    shared.position.store(0.5f32.to_bits(), Ordering::Release);
    let live = frame(&mut ws, |v| {
        v["positions"][0] == 0.5 && v["safe_hold"]["sample_valid"] == true
    })
    .await;
    assert!(
        live["safe_hold"]["writer_sequence"].as_u64().unwrap()
            > first["safe_hold"]["writer_sequence"].as_u64().unwrap()
    );
    assert_eq!(observation().await["positions"][0], 0.5);

    // No lease acquisition precedes either urgent request.
    let stop =
        |id| json!({"type":"command","path":"/api/v1/motion/stop","request_id":id,"body":{}});
    send(&mut ws, stop(0)).await;
    let denied = frame(&mut ws, |v| v["request_id"] == 0).await;
    assert_eq!(denied["code"], "AUTH_REQUIRED");
    assert_eq!(observation().await["safe_hold"]["stop_requested"], 0);

    send(&mut ws, json!({"type":"auth","token":token})).await;
    let auth = frame(&mut ws, |v| v["type"] == "auth_ack").await;
    assert_eq!(auth["role"], "operator");
    send(&mut ws, stop(1)).await;
    let ack = frame(&mut ws, |v| v["request_id"] == 1).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    assert_eq!(ack["safety_state"], "EStop");
    let generation = ack["stop_generation"].as_u64().unwrap();
    assert_eq!(observation().await["safe_hold"]["stop_applied"], generation);

    let rest_ack = http.post(url("safety/e_stop")).send().await.unwrap();
    assert!(rest_ack.status().is_success());
    let rest_generation = observation().await["safe_hold"]["estop_applied"]
        .as_u64()
        .unwrap();
    send(&mut ws, json!({"type":"estop","request_id":2})).await;
    let ws_ack = frame(&mut ws, |v| v["request_id"] == 2).await;
    assert_eq!(ws_ack["type"], "epoch_sync", "{ws_ack}");
    assert_eq!(
        observation().await["safe_hold"]["estop_applied"],
        rest_generation + 1
    );

    let fenced = http
        .post(url("torque"))
        .json(&json!({"enable":true}))
        .send()
        .await
        .unwrap();
    assert_eq!(fenced.status(), 503);
    assert_eq!(
        fenced.json::<Value>().await.unwrap()["code"],
        "INTERNAL_FAULT"
    );
    assert_eq!(
        http.post(url("motion/stop")).send().await.unwrap().status(),
        404
    );

    shared.paused.store(true, Ordering::Release);
    until(|| shared.entered.load(Ordering::Acquire)).await;
    let stale = frame(&mut ws, |v| {
        v["safe_hold"]["sample_valid"] == false && v["positions"][0] == 0.5
    })
    .await;
    assert!(stale["safe_hold"]["sample_age_ms"].as_u64().unwrap() >= 40);
    let stale_rest = observation().await;
    assert_eq!(
        stale_rest["safe_hold"]["writer_sequence"],
        stale["safe_hold"]["writer_sequence"]
    );
    assert_eq!(stale_rest["feedback_valid"], false);

    send(&mut ws, stop(3)).await;
    send(&mut ws, json!({"type":"estop","request_id":4})).await;
    let mut replies = Vec::new();
    for _ in 0..2 {
        replies.push(frame(&mut ws, |v| v["request_id"] == 3 || v["request_id"] == 4).await);
    }
    replies.sort_by_key(|v| v["request_id"].as_u64().unwrap());
    assert_eq!(replies[0]["code"], "STOP_UNCONFIRMED");
    assert_eq!(replies[1]["code"], "ESTOP_UNCONFIRMED");
    assert_eq!(replies[1]["latched"], true);
    let rest_timeout = http.post(url("safety/e_stop")).send().await.unwrap();
    assert_eq!(rest_timeout.status(), 503);
    assert_eq!(
        rest_timeout.json::<Value>().await.unwrap()["code"],
        "ESTOP_UNCONFIRMED"
    );
    assert!(supervisor.estop_state.is_latched());

    shared.paused.store(false, Ordering::Release);
    ws.close(None).await.unwrap();
    shutdown(&supervisor, handle).await;
    server.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safe_hold_http_ws_startup_panic() {
    exercise_socket_contract(true).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safe_hold_http_ws_control_panic() {
    exercise_socket_contract(false).await;
}

async fn shutdown(supervisor: &Arc<ArmSupervisor>, handle: Option<RtExecutorHandle>) {
    assert_eq!(
        supervisor
            .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
            .await,
        PanicDisableOutcome::Confirmed,
    );
    if let Some(handle) = handle {
        handle.stop_and_join();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safe_hold_panic_fixtures_publish_and_ack_without_sockets() {
    for startup in [true, false] {
        let (supervisor, shared, handle) = fixture(startup).await;
        assert_eq!(supervisor.observation().await.unwrap().positions[0], 0.25);
        shared.position.store(0.5f32.to_bits(), Ordering::Release);
        assert_eq!(
            supervisor.trigger_e_stop_checked().await.unwrap().0,
            armd::safety::SafetyState::EStop
        );
        let obs = supervisor.observation().await.unwrap();
        assert_eq!(obs.positions[0], 0.5);
        assert!(obs.safe_hold.unwrap().estop_applied > 0);
        shutdown(&supervisor, handle).await;
    }
}
