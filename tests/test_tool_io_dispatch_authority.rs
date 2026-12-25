//! Dispatch-authority & fail-closed regression tests for external end-effector I/O (`tool_io`).
//!
//! Covers post-mutex authoritative rechecks across WS, sequences/macros, and failure cleanup:
//! 1. WS `/api/v1/tool/io` `engage` queued behind `ToolIoRuntime::commands` must reject when
//!    `stop_gen` advances before dispatch (never energize after a Stop).
//! 2. Sequence `Step::ToolIo` queued behind `ToolIoRuntime::commands` must never engage or
//!    drop a held workpiece after E-Stop / Stop / cancellation.
//! 3. `cleanup_after_failure` during lease-loss `watchdog_park` (`!lease_active && is_torqued`)
//!    must enter `ParkRetention` synchronously instead of venting mid-air before the 20 Hz tick.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio::sync::{watch, Notify};
use tokio_tungstenite::{connect_async, tungstenite::Message as WsMessage};

use armd::rt_core::requests::lease::{
    ConnectionHandle, LeaseOutcome, OwnerAuthPolicy, TorqueWsOutcome,
};
use armd::sequences;
use armd::tool_io::{
    BoxFuture, EndEffectorError, EndEffectorIo, EndEffectorIoState, EndEffectorLinkState,
    EndEffectorZone, ToolIoRuntime, ToolIoSafetyConfig,
};
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth};

struct BlockingFakeSuction {
    state_tx: watch::Sender<EndEffectorIoState>,
    keepalive: AtomicBool,
    calls: Mutex<Vec<String>>,
    gate_next_call: AtomicBool,
    entered: Notify,
    release_gate: Notify,
}

impl BlockingFakeSuction {
    fn new() -> Arc<Self> {
        let mut st = EndEffectorIoState::disconnected("suction");
        st.link = EndEffectorLinkState::Ready;
        let (state_tx, _) = watch::channel(st);
        Arc::new(Self {
            state_tx,
            keepalive: AtomicBool::new(true),
            calls: Mutex::new(Vec::new()),
            gate_next_call: AtomicBool::new(false),
            entered: Notify::new(),
            release_gate: Notify::new(),
        })
    }

    fn arm_gate(&self) {
        self.gate_next_call.store(true, Ordering::SeqCst);
    }

    fn calls(&self) -> Vec<String> {
        self.calls.lock().unwrap().clone()
    }

    async fn maybe_wait_gate(&self) {
        if self.gate_next_call.swap(false, Ordering::SeqCst) {
            self.entered.notify_one();
            self.release_gate.notified().await;
        }
    }
}

impl EndEffectorIo for BlockingFakeSuction {
    fn kind(&self) -> &'static str {
        "suction"
    }

    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> {
        self.state_tx.subscribe()
    }

    fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.maybe_wait_gate().await;
            self.calls
                .lock()
                .unwrap()
                .push(format!("engage:{zone:?}:{hold_ms:?}"));
            self.state_tx.send_modify(|s| {
                s.vacuum = true;
                s.actuating_mask = match zone {
                    EndEffectorZone::All => 0b11,
                    EndEffectorZone::Zone(1) => 0b01,
                    EndEffectorZone::Zone(2) => 0b10,
                    _ => 0,
                };
                s.venting_mask = 0;
            });
            Ok(())
        })
    }

    fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.maybe_wait_gate().await;
            self.calls
                .lock()
                .unwrap()
                .push(format!("release:{zone:?}:{vent_ms:?}"));
            self.state_tx.send_modify(|s| {
                s.vacuum = false;
                s.actuating_mask = 0;
                s.venting_mask = 0b11;
            });
            Ok(())
        })
    }

    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.maybe_wait_gate().await;
            self.calls.lock().unwrap().push("emergency_cut".into());
            self.state_tx.send_modify(|s| {
                s.vacuum = false;
                s.actuating_mask = 0;
                s.venting_mask = 0;
            });
            Ok(())
        })
    }

    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.maybe_wait_gate().await;
            self.calls.lock().unwrap().push("takeover".into());
            Ok(())
        })
    }

    fn set_keepalive_enabled(&self, enabled: bool) {
        self.keepalive.store(enabled, Ordering::Release);
    }

    fn shutdown(&self) -> BoxFuture<'_, ()> {
        Box::pin(async {})
    }
}

fn suction_config() -> ArmConfig {
    let base = ArmConfig::rebot_dm();
    let mut pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    ))
    .unwrap();
    pack.tcp_offset = Some([0.08, 0.0, 0.0]);
    let mut cfg = armd::tool::apply_tool_overlay(&base, &pack).unwrap();
    cfg.active_tool.commissioning_required = false;
    cfg.lease_timeout_ms = 60_000;
    cfg
}

struct RunningExecutor {
    handle: Option<armd::rt_core::executor::RtExecutorHandle>,
}

impl Drop for RunningExecutor {
    fn drop(&mut self) {
        if let Some(h) = self.handle.take() {
            h.stop_and_join();
        }
    }
}

async fn start_executor(sup: &Arc<ArmSupervisor>) -> RunningExecutor {
    let handle = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(5),
        ))
        .await
        .unwrap();
    handle.attach_external_reply_sink(Arc::new(|_, _| {
        armd::rt_core::broker::DeliveryDecision::Delivered
    }));
    let deadline = Instant::now() + Duration::from_secs(2);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < deadline, "executor did not publish");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    RunningExecutor {
        handle: Some(handle),
    }
}

async fn start_executor_and_arm(
    sup: &Arc<ArmSupervisor>,
) -> (RunningExecutor, ConnectionHandle, u64) {
    let exec = start_executor(sup).await;
    let conn = ConnectionHandle::from_ws_id(1).unwrap();
    sup.register_ws_connection(1).await.unwrap();
    let generation = match sup.acquire_lease_ws(conn, "authority-test", 1).await.unwrap() {
        LeaseOutcome::Granted { generation, .. } => generation,
        other => panic!("lease: {other:?}"),
    };
    let armed = sup
        .torque_ws(
            conn,
            generation,
            Some(sup.estop_epoch()),
            true,
            1,
            Ok(true),
            OwnerAuthPolicy::None,
            armd::auth::OperatorGrant::unenforced(),
            sup.capture_admission_stamp(),
        )
        .await
        .unwrap();
    assert!(
        matches!(armed, TorqueWsOutcome::Accepted { is_torqued: true, .. }),
        "{armed:?}"
    );
    let deadline = Instant::now() + Duration::from_secs(2);
    while !sup.observation().await.unwrap().is_torqued {
        assert!(Instant::now() < deadline, "armed state was not published");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    (exec, conn, generation)
}

async fn recv_ws_reply<S>(ws: &mut S, want_types: &[&str]) -> Value
where
    S: StreamExt<Item = Result<WsMessage, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        assert!(!remaining.is_zero(), "timed out waiting for {want_types:?}");
        let msg = tokio::time::timeout(remaining, ws.next())
            .await
            .expect("ws recv timeout")
            .expect("ws stream ended")
            .expect("ws error");
        if let WsMessage::Text(txt) = msg {
            let v: Value = serde_json::from_str(&txt).unwrap();
            if let Some(ty) = v.get("type").and_then(Value::as_str) {
                if want_types.contains(&ty) {
                    return v;
                }
            }
        }
    }
}

#[tokio::test]
async fn ws_engage_queued_behind_commands_lock_rejects_after_stop_generation_bump() {
    let sup = Arc::new(ArmSupervisor::new(suction_config()));
    let fake = BlockingFakeSuction::new();
    let rt = ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default());
    sup.set_tool_io(rt.clone());
    let _exec = start_executor(&sup).await;

    let app = create_router(sup.clone(), OperatorAuth::disabled());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    ws.send(WsMessage::Text(
        json!({"type": "acquire_lease", "client_id": "op-stop-race"})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let granted = recv_ws_reply(&mut ws, &["lease_granted"]).await;
    let gen = granted["generation"].as_u64().unwrap();
    let epoch = granted["epoch_id"].as_u64().unwrap_or(1);

    // Occupy `ToolIoRuntime::commands` with a gated call so the incoming WS `engage`
    // is admitted at ingress and then waits on `commands.lock().await`.
    fake.arm_gate();
    let rt_blocker = rt.clone();
    let blocker = tokio::spawn(async move {
        let _ = rt_blocker.emergency_cut().await;
    });
    fake.entered.notified().await;

    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 1,
            "generation": gen,
            "epoch_id": epoch,
            "path": "/api/v1/tool/io",
            "body": {"action": "engage", "zone": "all", "hold_ms": 0}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    // Let the WS handler capture its ingress stamp and park on `commands.lock().await`.
    tokio::time::sleep(Duration::from_millis(40)).await;

    // Issue urgent stop on the same WS (bypasses the ordinary queue and bumps `stop_gen`).
    ws.send(WsMessage::Text(
        json!({
            "type": "command",
            "request_id": 2,
            "generation": gen,
            "epoch_id": epoch,
            "path": "/api/v1/motion/stop",
            "body": {}
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let stop_ack = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(stop_ack["type"], "command_ack", "urgent stop must ack: {stop_ack}");

    // Unblock `commands` mutex and read the queued `engage` reply.
    fake.release_gate.notify_one();
    blocker.await.unwrap();

    let reply = recv_ws_reply(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(
        reply["type"], "command_reject",
        "engage queued before Stop must be rejected, got {reply}"
    );
    assert_eq!(reply["code"], "STOPPED", "expected STOPPED reject, got {reply}");
    assert!(
        !fake.calls().iter().any(|c| c.starts_with("engage:")),
        "pump must NEVER engage after Stop, calls={:?}",
        fake.calls()
    );

    server.abort();
}

#[tokio::test]
async fn sequence_tool_io_queued_behind_commands_lock_refuses_engage_after_estop() {
    let sup = Arc::new(ArmSupervisor::new(suction_config()));
    let fake = BlockingFakeSuction::new();
    let rt = ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default());
    sup.set_tool_io(rt.clone());

    let seq_id = {
        let mut inner = sup.inner().write().await;
        let (seq, _) = sequences::save(
            &mut inner,
            &json!({
                "name": "estop-race-seq",
                "steps": [
                    {"type": "tool_io", "action": "engage", "zone": "all", "hold_ms": 0}
                ]
            }),
        )
        .unwrap();
        seq.id
    };

    let (_exec, _conn, _gen) = start_executor_and_arm(&sup).await;

    // Hold `ToolIoRuntime::commands` so the sequence's `Step::ToolIo(Engage)` parks on the lock.
    fake.arm_gate();
    let rt_blocker = rt.clone();
    let blocker = tokio::spawn(async move {
        let _ = rt_blocker.emergency_cut().await;
    });
    fake.entered.notified().await;

    let mut run_stamp = sup.capture_admission_stamp();
    run_stamp.connection_id = 1;
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(
        &sup,
        run_stamp,
        Instant::now() + Duration::from_secs(10),
    )
    .await
    .unwrap();
    let plan = sequences::prepare_run_from_snapshot(
        &snap,
        &json!({"id": seq_id, "repeat": 1}),
        run_stamp.estop_epoch,
        false,
    )
    .unwrap();
    let (action_id, _) = sequences::begin_executor(&sup, run_stamp, plan).await.unwrap();

    // Give the sequence task time to enter `execute_step` and block on `commands.lock().await`.
    tokio::time::sleep(Duration::from_millis(50)).await;

    // Trigger E-Stop while the sequence step is waiting for the mutex.
    let _ = sup.trigger_e_stop().await;
    let deadline = Instant::now() + Duration::from_secs(2);
    while !sup.e_stop_latched.load(Ordering::Acquire) {
        assert!(Instant::now() < deadline, "e_stop did not latch");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // Release mutex blocker; the stale sequence step must NOT energize the pump.
    fake.release_gate.notify_one();
    blocker.await.unwrap();

    let wait_deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Ok(obs) = sup.observation().await {
            if obs.action.as_ref().is_some_and(|a| a.id == action_id && !a.is_running())
                || obs.previous_action.as_ref().is_some_and(|a| a.id == action_id && !a.is_running())
            {
                break;
            }
        }
        assert!(Instant::now() < wait_deadline, "sequence did not finish");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    assert!(
        !fake.calls().iter().any(|c| c.starts_with("engage:")),
        "sequence must NEVER engage suction after E-Stop while awaiting commands lock, calls={:?}",
        fake.calls()
    );
}

#[tokio::test]
async fn cleanup_after_failure_retains_during_lease_loss_watchdog_park_before_20hz_tick() {
    let sup = Arc::new(ArmSupervisor::new(suction_config()));
    let fake = BlockingFakeSuction::new();
    let rt = ToolIoRuntime::new(
        fake.clone(),
        ToolIoSafetyConfig {
            estop_retention: Duration::from_secs(30),
            park_retention_max: Duration::from_secs(60),
            vent_ms: 40,
        },
    );
    sup.set_tool_io(rt.clone());
    // Intentionally do NOT spawn the 20 Hz interlock loop to reproduce the exact race window
    // where `cleanup_after_failure` runs before the background poll observes lease loss.

    let (_exec, conn, gen) = start_executor_and_arm(&sup).await;

    // Engage suction while armed and holding lease.
    rt.engage(EndEffectorZone::All, Some(0)).await.unwrap();
    assert!(rt.handle().state().is_holding_output());

    // Immediately release lease while arm remains torqued (watchdog park carrying payload).
    sup.release_lease_ws(conn, gen).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        let v = armd::tool_io::ArmSafetyView::sample_from(&sup);
        if !v.lease_active && v.is_torqued {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "did not observe !lease_active && is_torqued: {v:?}"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // Cleanup runs BEFORE any 20 Hz interlock tick: must enter ParkRetention, NOT vent mid-air!
    rt.cleanup_after_failure(&sup, 40).await;

    assert!(
        rt.is_retention_active(),
        "cleanup_after_failure must synchronously enter ParkRetention when arm is torqued without lease"
    );
    assert!(
        !fake.calls().iter().any(|c| c.starts_with("release:")),
        "cleanup_after_failure must NOT drop payload mid-air before park completes, calls={:?}",
        fake.calls()
    );
}

#[tokio::test]
async fn sequence_tool_io_release_queued_behind_commands_lock_refuses_drop_after_estop() {
    let sup = Arc::new(ArmSupervisor::new(suction_config()));
    let fake = BlockingFakeSuction::new();
    let rt = ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default());
    sup.set_tool_io(rt.clone());

    let seq_id = {
        let mut inner = sup.inner().write().await;
        let (seq, _) = sequences::save(
            &mut inner,
            &json!({
                "name": "estop-release-race-seq",
                "steps": [
                    {"type": "tool_io", "action": "release", "zone": "all", "vent_ms": 80}
                ]
            }),
        )
        .unwrap();
        seq.id
    };

    let (_exec, _conn, _gen) = start_executor_and_arm(&sup).await;

    // Pre-engage suction so a payload is currently held.
    rt.engage(EndEffectorZone::All, Some(0)).await.unwrap();
    assert!(rt.handle().state().is_holding_output());

    // Hold `commands` mutex using a gated takeover so `Step::ToolIo(Release)` parks on the lock.
    fake.arm_gate();
    let rt_blocker = rt.clone();
    let blocker = tokio::spawn(async move {
        let _ = rt_blocker.release(EndEffectorZone::Zone(2), Some(5)).await;
    });
    fake.entered.notified().await;

    let mut run_stamp = sup.capture_admission_stamp();
    run_stamp.connection_id = 1;
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(
        &sup,
        run_stamp,
        Instant::now() + Duration::from_secs(10),
    )
    .await
    .unwrap();
    let plan = sequences::prepare_run_from_snapshot(
        &snap,
        &json!({"id": seq_id, "repeat": 1}),
        run_stamp.estop_epoch,
        false,
    )
    .unwrap();
    let (action_id, _) = sequences::begin_executor(&sup, run_stamp, plan).await.unwrap();
    tokio::time::sleep(Duration::from_millis(50)).await;

    // Latch E-Stop while sequence release is awaiting the mutex.
    let _ = sup.trigger_e_stop().await;
    let deadline = Instant::now() + Duration::from_secs(2);
    while !sup.e_stop_latched.load(Ordering::Acquire) {
        assert!(Instant::now() < deadline, "e_stop did not latch");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // Re-mark payload holding after blocker completes, then release the gate.
    fake.release_gate.notify_one();
    blocker.await.unwrap();

    let wait_deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Ok(obs) = sup.observation().await {
            if obs.action.as_ref().is_some_and(|a| a.id == action_id && !a.is_running())
                || obs.previous_action.as_ref().is_some_and(|a| a.id == action_id && !a.is_running())
            {
                break;
            }
        }
        assert!(Instant::now() < wait_deadline, "sequence did not finish");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    assert!(
        !fake.calls().iter().any(|c| c == "release:All:Some(80)"),
        "sequence must NEVER vent/drop held workpiece after E-Stop while awaiting commands lock, calls={:?}",
        fake.calls()
    );
}

