#![cfg(feature = "testing")]

use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, HoldPassReport, JointHoldStatus,
    JointTarget,
};
use armd::model::{ArmConfig, JointState};
use armd::rt_core::executor::{ExecutorConfig, OwnerError, PanicPolicy, PersistTestHooks, RtExecutorHandle};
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
    writes: AtomicU32,
    foreign_writes: AtomicU32,
    disarm_probes: AtomicU32,
    transport_opens: AtomicU32,
    transport_closes: AtomicU32,
    ordinary_batches: AtomicU32,
    measured_batches: AtomicU32,
    held_position: AtomicU32,
    held_mask: AtomicU32,
    hold_connection: AtomicU32,
    disable_frames: AtomicU32,
    pause_release_confirmation: AtomicBool,
}

struct ScriptedTransport {
    script: Arc<Feedback>,
    connection: u32,
}

impl ScriptedTransport {
    fn open(script: Arc<Feedback>) -> Self {
        let connection = script.transport_opens.fetch_add(1, Ordering::Relaxed) + 1;
        Self { script, connection }
    }

    fn record_write(&self) {
        self.script.writes.fetch_add(1, Ordering::Relaxed);
        if std::thread::current().name() != Some("armd-control") {
            self.script.foreign_writes.fetch_add(1, Ordering::Relaxed);
        }
    }
}

impl Drop for ScriptedTransport {
    fn drop(&mut self) {
        self.script.transport_closes.fetch_add(1, Ordering::Release);
    }
}

struct Driver {
    shared: Arc<Feedback>,
    transport: ScriptedTransport,
    enabled: bool,
}

armd::memory_rt_ext!(Driver);

impl ArmDriver for Driver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            velocity_feedback: true,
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
        let mut states = Vec::with_capacity(6);
        self.read_cached_joint_states_into(&mut states);
        Ok(states)
    }

    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.resize(6, JointState::default());
        out[0].position = f32::from_bits(self.shared.position.load(Ordering::Acquire));
        Some(())
    }

    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        out.resize(6, JointState::default());
        self.read_joint_states_safe_hold(out, deadline, max_rx)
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

    fn feedback_all_within(&self, dof: usize, _: Duration) -> bool {
        dof == 6
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        self.transport.record_write();
        self.transport.script.ordinary_batches.fetch_add(1, Ordering::Release);
        Ok(())
    }

    fn write_measured_hold_masked(
        &mut self,
        mask: u64,
        targets: &[JointTarget],
    ) -> Result<HoldPassReport, ArmDriverError> {
        self.transport.record_write();
        let trace = &self.transport.script;
        trace.held_position.store(targets[0].position.to_bits(), Ordering::Relaxed);
        trace.held_mask.store(mask as u32, Ordering::Relaxed);
        trace.hold_connection.store(self.transport.connection, Ordering::Relaxed);
        trace.measured_batches.fetch_add(1, Ordering::Release);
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

    fn safe_hold_release_affected_mask(&self) -> u64 {
        (1u64 << self.shared.disable_frames.load(Ordering::Relaxed)) - 1
    }

    fn begin_safe_hold_release(
        &mut self,
        estop: &armd::rt_core::urgent::SafeHoldReleasePermit<'_>,
        _: Instant,
        _: Instant,
    ) -> Result<armd::driver::TorqueProgress, ArmDriverError> {
        // Exercise the actual authorization and submission boundary through the same
        // transport helper used by the production adapters.
        armd::driver::rt_contract::testing::submit_release_for_testing(estop, || {
            for _ in 0..6 {
                self.transport.record_write();
                self.shared.disable_frames.fetch_add(1, Ordering::Relaxed);
            }
            while self.shared.pause_release_confirmation.load(Ordering::Acquire) {
                std::thread::sleep(Duration::from_millis(1));
            }
            self.enabled = false;
            armd::driver::TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed)
        })
    }

    fn probe_hardware_disarmed_until(&mut self, _: Instant) -> bool {
        self.shared.disarm_probes.fetch_add(1, Ordering::Relaxed);
        false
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

fn fixture_driver(energized: bool) -> (Arc<ArmSupervisor>, Arc<Feedback>) {
    fixture_driver_with_config(energized, ArmConfig::default())
}

fn fixture_driver_with_config(energized: bool, config: ArmConfig) -> (Arc<ArmSupervisor>, Arc<Feedback>) {
    let shared = Arc::new(Feedback {
        position: AtomicU32::new(0.25f32.to_bits()),
        paused: AtomicBool::new(false),
        entered: AtomicBool::new(false),
        writes: AtomicU32::new(0),
        foreign_writes: AtomicU32::new(0),
        disarm_probes: AtomicU32::new(0),
        transport_opens: AtomicU32::new(0),
        transport_closes: AtomicU32::new(0),
        ordinary_batches: AtomicU32::new(0),
        measured_batches: AtomicU32::new(0),
        held_position: AtomicU32::new(0),
        held_mask: AtomicU32::new(0),
        hold_connection: AtomicU32::new(0),
        disable_frames: AtomicU32::new(0),
        pause_release_confirmation: AtomicBool::new(false),
    });
    let supervisor = Arc::new(
        ArmSupervisor::new(config).with_driver(Box::new(Driver {
            shared: shared.clone(),
            transport: ScriptedTransport::open(shared.clone()),
            enabled: energized,
        })),
    );
    (supervisor, shared)
}

async fn fixture(startup: bool) -> (Arc<ArmSupervisor>, Arc<Feedback>, Option<RtExecutorHandle>) {
    let (supervisor, shared) = fixture_driver(startup);
    supervisor.set_lease_enabled(false).await;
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
        armd::driver::rt_contract::testing::arm_executor(&handle).await;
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


#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safe_hold_writer_watchdog_fences_a_blocked_tick_and_keeps_original_writer() {
    for startup in [true, false] {
        let (supervisor, shared, handle) = fixture(startup).await;
        let control = supervisor.active_safe_hold_control();
        if !startup {
            // The injected release panic already fences this variant.
            assert!(supervisor.internal_fault_fenced());
        }
        shared.paused.store(true, Ordering::Release);
        until(|| shared.entered.load(Ordering::Acquire)).await;
        let writes_at_block = shared.writes.load(Ordering::Acquire);
        until(|| control.writer_hung()).await;

        let axum::Json(status) = armd::api::rest::get_owner_status(
            axum::extract::State(supervisor.clone()),
        ).await;
        assert!(status.writer_hung);
        assert!(status.hold_unconfirmed);
        assert_eq!(status.safe_hold_reason, Some("writer_hung"));
        assert!(supervisor.test_estop_latched());
        assert!(supervisor.internal_fault_fenced());
        let restart = supervisor.start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(20)),
            PersistTestHooks::default(),
        ).await;
        assert!(restart.is_err());
        assert!(Arc::ptr_eq(&control, &supervisor.active_safe_hold_control()));
        assert_eq!(shared.writes.load(Ordering::Acquire), writes_at_block);
        assert_eq!(shared.foreign_writes.load(Ordering::Acquire), 0);

        shared.paused.store(false, Ordering::Release);
        until(|| !control.writer_hung() && shared.writes.load(Ordering::Acquire) > writes_at_block).await;
        assert!(supervisor.internal_fault_fenced());
        assert!(supervisor.test_estop_latched());
        assert_eq!(shared.foreign_writes.load(Ordering::Acquire), 0);
        shutdown(&supervisor, handle).await;
    }
}


#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safe_hold_writer_watchdog_late_release_return_detaches_the_same_writer() {
    let (supervisor, shared) = fixture_driver(false);
    supervisor.set_lease_enabled(false).await;
    let handle = supervisor.start_executor_with_hooks(
        ExecutorConfig::for_tests(Duration::from_millis(20)),
        PersistTestHooks::default(),
    ).await.unwrap();
    armd::driver::rt_contract::testing::arm_executor(&handle).await;
    let control = handle.safe_hold_control();
    shared.paused.store(true, Ordering::Release);
    until(|| shared.entered.load(Ordering::Acquire)).await;
    let disarm_probes_at_block = shared.disarm_probes.load(Ordering::Acquire);
    let ordinary_at_block = shared.ordinary_batches.load(Ordering::Acquire);
    let measured_at_block = shared.measured_batches.load(Ordering::Acquire);
    let late_position = 0.375f32.to_bits();
    shared.position.store(late_position, Ordering::Release);
    let shutdown_result = {
        let mut request = std::pin::pin!(
            handle.request_shutdown_until(Instant::now() + Duration::from_secs(2))
        );
        // Poll once while feedback is still blocked to put RequestShutdown in the queue.
        assert!(futures_util::poll!(&mut request).is_pending());
        let writes_at_block = shared.writes.load(Ordering::Acquire);
        until(|| control.writer_hung()).await;
        assert!(supervisor.internal_fault_fenced());
        assert_eq!(shared.writes.load(Ordering::Acquire), writes_at_block);
        assert_eq!(shared.foreign_writes.load(Ordering::Acquire), 0);
        assert!(!supervisor.is_detached_safe_hold_active());

        shared.paused.store(false, Ordering::Release);
        request.await
    };
    assert!(matches!(shutdown_result, Err(OwnerError::Stopped)), "{shutdown_result:?}");
    assert_eq!(shared.disarm_probes.load(Ordering::Acquire), disarm_probes_at_block);
    until(|| control.ticks() > 0 && !control.writer_hung()).await;
    assert!(Arc::ptr_eq(&control, &supervisor.active_safe_hold_control()));
    assert!(supervisor.is_detached_safe_hold_active());
    assert!(supervisor.internal_fault_fenced());
    assert!(supervisor.test_estop_latched());
    assert_eq!(shared.foreign_writes.load(Ordering::Acquire), 0);
    until(|| shared.measured_batches.load(Ordering::Acquire) > measured_at_block).await;
    assert_eq!(shared.ordinary_batches.load(Ordering::Acquire), ordinary_at_block);
    assert_eq!(shared.held_position.load(Ordering::Acquire), late_position);
    assert_eq!(shared.held_mask.load(Ordering::Acquire), 0b11_1111);
    assert_eq!(shared.hold_connection.load(Ordering::Acquire), 1);
    assert_eq!(shared.transport_opens.load(Ordering::Acquire), 1);
    assert_eq!(shared.transport_closes.load(Ordering::Acquire), 0);
    shutdown(&supervisor, Some(handle)).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safe_hold_writer_watchdog_reports_a_startup_stall_before_readiness_timeout() {
    use std::sync::{Condvar, Mutex};
    let (supervisor, shared) = fixture_driver(true);
    let pause = Arc::new((AtomicBool::new(false), Mutex::new(false), Condvar::new()));
    let startup = {
        let supervisor = supervisor.clone();
        let pause = pause.clone();
        tokio::spawn(async move {
            supervisor.start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(20)),
                PersistTestHooks {
                    pause_in_startup_init: Some(pause),
                    panic_disable_timeout: Some(Duration::from_secs(2)),
                    ..Default::default()
                },
            ).await
        })
    };
    until(|| pause.0.load(Ordering::Acquire)).await;
    let status = tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            let axum::Json(status) = armd::api::rest::get_owner_status(
                axum::extract::State(supervisor.clone()),
            ).await;
            if status.writer_hung {
                break status;
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    }).await.expect("startup watchdog did not publish the hang");
    assert_eq!(status.effective_owner, "transferring");
    assert!(status.writer_hung);
    assert!(supervisor.internal_fault_fenced());
    assert!(supervisor.test_estop_latched());
    assert!(status.hold_unconfirmed);
    assert!(!startup.is_finished());
    assert_eq!(shared.writes.load(Ordering::Acquire), 0);

    *pause.1.lock().unwrap() = true;
    pause.2.notify_all();
    assert!(startup.await.unwrap().is_err());
    until(|| supervisor.is_detached_safe_hold_active()).await;
    assert!(supervisor.test_estop_latched());
    assert_eq!(shared.foreign_writes.load(Ordering::Acquire), 0);
    shutdown(&supervisor, None).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn safe_hold_release_post_confirms_then_closes_the_original_transport() {
    use axum::{body::Body, http::{Request, StatusCode}};
    use tower::ServiceExt;

    let mut profile = ArmConfig::default();
    profile.home_positions[0] = 0.25;
    let mut rest = armd::model::RestingPosePolicy::rebot_dm();
    rest.support_torque_limits.clear();
    rest.joint_max_velocities.truncate(profile.dof);
    profile.resting_pose = Some(rest);
    let (supervisor, trace) = fixture_driver_with_config(true, profile);
    let mut config = ExecutorConfig::for_tests(Duration::from_millis(10));
    config.panic_policy = PanicPolicy::StopExecutor;
    let startup = supervisor.start_executor_with_hooks(
        config, PersistTestHooks { panic_in_startup_setup: true, ..Default::default() },
    ).await;
    assert!(startup.is_err());
    until(|| supervisor.is_detached_safe_hold_active() && supervisor.active_safe_hold_control().ticks() >= 2).await;
    assert_eq!(trace.transport_closes.load(Ordering::Acquire), 0);

    let auth = armd::auth::OperatorAuth::enforced("123456", 60);
    let (token, _) = auth.unlock("123456").unwrap();
    let router = armd::api::create_router_with_auth(supervisor.clone(), auth);
    let request = Request::post("/api/v1/safety/safe_hold_release")
        .header("authorization", format!("Bearer {token}"))
        .body(Body::empty()).unwrap();
    trace.pause_release_confirmation.store(true, Ordering::Release);
    let mut response = tokio::spawn(router.oneshot(request));
    let control = supervisor.active_safe_hold_control();
    until(|| trace.disable_frames.load(Ordering::Acquire) == 6 && control.writer_hung()).await;
    let while_hung = tokio::time::timeout(Duration::from_millis(20), &mut response).await;
    trace.pause_release_confirmation.store(false, Ordering::Release);
    assert!(while_hung.is_err(), "Release must await confirmation after submitted disable");
    let response = tokio::time::timeout(Duration::from_secs(2), response)
        .await.unwrap().unwrap().unwrap();
    if response.status() != StatusCode::NO_CONTENT {
        let status = response.status();
        let body = axum::body::to_bytes(response.into_body(), 4096).await.unwrap();
        panic!("Release response {status}: {}", String::from_utf8_lossy(&body));
    }
    assert_eq!(trace.disable_frames.load(Ordering::Acquire), 6);
    assert_eq!(trace.transport_opens.load(Ordering::Acquire), 1);
    assert_eq!(trace.transport_closes.load(Ordering::Acquire), 1);
    assert_eq!(trace.foreign_writes.load(Ordering::Acquire), 0);
    assert!(supervisor.estop_state.is_latched());
    tokio::time::timeout(Duration::from_secs(1), supervisor.wait_for_safe_hold_release_close()).await.unwrap();
    let writes_at_close = trace.writes.load(Ordering::Acquire);
    tokio::time::sleep(Duration::from_millis(35)).await;
    assert_eq!(trace.writes.load(Ordering::Acquire), writes_at_close);
}
