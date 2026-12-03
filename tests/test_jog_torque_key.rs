//! Regression tests for `JogKey.torqued` (r12 delta 9): confirmed torque-off advances
//! `jog_gen` once with cause `TORQUE_OFF`; rising edge updates `seen` without advancing;
//! other key changes in the same reconciliation take precedence without double-bumping.

#[path = "common/mod.rs"]
mod common;

use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::model::ArmConfig;
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks};
use armd::rt_core::publish::Snapshot;
use armd::safety::SafetyState;
use armd::supervisor::TorqueIntent;
use armd::{create_router, ArmSupervisor, OperatorAuth, SupervisorInner};
use common::{controller, rpc, send};
use serde_json::json;
use tokio::net::TcpListener;

async fn wait_snap(
    sup: &ArmSupervisor,
    timeout: Duration,
    mut pred: impl FnMut(&Snapshot) -> bool,
) -> Arc<Snapshot> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(s) = sup.hub().latest() {
            if pred(&s) {
                return s;
            }
        }
        assert!(
            Instant::now() < deadline,
            "snapshot condition not met within {timeout:?}: latest={:?}",
            sup.hub().latest().map(|s| (
                s.obs.safety_state.clone(),
                s.obs.is_torqued,
                s.obs.jog_gen,
                s.obs.jog_cause.code.as_str().to_string(),
                s.obs.stop_generation,
                s.owner.lease_generation,
            )),
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

/// Lease expiry -> watchdog park -> confirmed torque-off on mock `armd`:
/// the first Idle observation has `jog_gen == g + 1`, cause `TORQUE_OFF`, and unchanged
/// `stop_generation`; the second Idle observation stays at `g + 1`.
#[tokio::test]
async fn watchdog_park_confirmed_torque_off_advances_jog_gen_once() {
    let cfg = ArmConfig {
        lease_timeout_ms: 200,
        ..ArmConfig::rebot_dm()
    };
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let handle = sup
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(10)),
            PersistTestHooks::default(),
        )
        .await
        .expect("start RT executor");
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

    let (mut ws, gen) = controller(addr).await;
    let _ = wait_snap(&sup, Duration::from_secs(2), |s| s.owner.lease_generation == gen).await;

    let ep = sup.hub().latest().unwrap().obs.epoch_id;
    let ack = rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "torque enable failed: {ack}");

    let armed_snap = wait_snap(&sup, Duration::from_secs(3), |s| {
        s.obs.is_torqued && s.obs.model_rev.is_some()
    })
    .await;
    let model_rev = armed_snap.obs.model_rev.unwrap().as_str().to_string();
    let mut target_q = armed_snap.obs.commanded_positions.clone();
    target_q[0] += 0.08;
    send(
        &mut ws,
        json!({
            "type": "servo",
            "generation": gen,
            "epoch_id": armed_snap.obs.epoch_id,
            "model_rev": model_rev,
            "jog": {
                "armed": armed_snap.obs.jog_gen,
                "stop_generation": armed_snap.obs.stop_generation,
                "seq": 1,
            },
            "positions": target_q,
        }),
    )
    .await;
    let _ = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| e.driven_seq == 1)
    })
    .await;

    // Subscribe before lease expiry so we observe every published tick in order.
    let mut rx = sup.subscribe_telemetry().expect("subscribe telemetry");

    // Stop sending heartbeats -> lease expires -> LEASE_CHANGE while still torqued and parking.
    let parking_snap = wait_snap(&sup, Duration::from_secs(3), |s| {
        s.owner.lease_generation == 0 && s.obs.is_torqued
    })
    .await;
    let g_parking = parking_snap.obs.jog_gen;
    let stop_gen_before = parking_snap.obs.stop_generation;
    assert_eq!(
        parking_snap.obs.jog_cause.code.as_str(),
        "LEASE_CHANGE",
        "lease expiry must advance jog_gen with LEASE_CHANGE while watchdog park runs"
    );

    // Collect the first two Idle (!is_torqued) observations following confirmed torque-off.
    let deadline = Instant::now() + Duration::from_secs(10);
    let mut idle_obs = Vec::new();
    let mut saw_parking_torqued = false;
    while idle_obs.len() < 2 {
        let remaining = deadline.saturating_duration_since(Instant::now());
        assert!(!remaining.is_zero(), "timed out waiting for watchdog park to reach Idle");
        match tokio::time::timeout(remaining, rx.recv()).await {
            Ok(Ok(obs)) => {
                if obs.is_torqued && obs.jog_gen == g_parking {
                    saw_parking_torqued = true;
                } else if saw_parking_torqued
                    && !obs.is_torqued
                    && matches!(obs.safety_state, SafetyState::Idle)
                {
                    idle_obs.push(obs);
                }
            }
            Ok(Err(tokio::sync::broadcast::error::RecvError::Lagged(_))) => continue,
            other => panic!("telemetry receive failed before 2 Idle observations: {other:?}"),
        }
    }

    let first_idle = &idle_obs[0];
    let second_idle = &idle_obs[1];
    assert_eq!(
        first_idle.jog_gen,
        g_parking + 1,
        "first Idle observation after watchdog park torque-off must advance jog_gen once"
    );
    assert_eq!(
        first_idle.jog_cause.code.as_str(),
        "TORQUE_OFF",
        "first Idle observation must report cause TORQUE_OFF"
    );
    assert_eq!(first_idle.jog_cause.gen, g_parking + 1);
    assert_eq!(
        first_idle.stop_generation, stop_gen_before,
        "torque-off must not advance stop_generation"
    );
    assert!(first_idle.jog_echo.is_none());

    assert_eq!(
        second_idle.jog_gen,
        g_parking + 1,
        "second Idle observation must stay at g + 1"
    );
    assert_eq!(second_idle.jog_cause.code.as_str(), "TORQUE_OFF");
    assert_eq!(second_idle.stop_generation, stop_gen_before);

    drop(ws);
    drop(handle);
}

/// Disable at rest advances `jog_gen` once (`TORQUE_OFF`) with `stop_generation` unchanged;
/// a second Idle observation stays at `g + 1`; Enable (rising edge) does not advance `jog_gen`
/// and allows immediately arming a new jog gesture without a manual Stop.
#[tokio::test]
async fn disable_at_rest_advances_once_and_enable_rising_edge_does_not_advance() {
    let cfg = ArmConfig {
        lease_timeout_ms: 30_000,
        ..ArmConfig::rebot_dm()
    };
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let handle = sup
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(10)),
            PersistTestHooks::default(),
        )
        .await
        .expect("start RT executor");
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

    let (mut ws, gen) = controller(addr).await;
    let pre_enable = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == gen && !s.obs.is_torqued && s.obs.model_rev.is_some()
    })
    .await;
    let g_idle = pre_enable.obs.jog_gen;
    let stop_gen_0 = pre_enable.obs.stop_generation;
    let model_rev = pre_enable.obs.model_rev.unwrap().as_str().to_string();

    // 1. Enable (rising edge: false -> true) must NOT advance jog_gen.
    let ack = rpc(&mut ws, gen, pre_enable.obs.epoch_id, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "enable failed: {ack}");
    let enabled = wait_snap(&sup, Duration::from_secs(3), |s| s.obs.is_torqued).await;
    assert_eq!(
        enabled.obs.jog_gen, g_idle,
        "enable rising edge must not advance jog_gen"
    );
    assert_eq!(enabled.obs.stop_generation, stop_gen_0);

    // 2. Disable at rest (falling edge: true -> false) advances jog_gen once with TORQUE_OFF.
    let mut rx = sup.subscribe_telemetry().expect("subscribe telemetry");
    let ack = rpc(&mut ws, gen, enabled.obs.epoch_id, "/api/v1/torque", json!({"enable": false})).await;
    assert_eq!(ack["type"], "command_ack", "disable at rest failed: {ack}");

    let deadline = Instant::now() + Duration::from_secs(3);
    let mut idle_obs = Vec::new();
    while idle_obs.len() < 2 {
        let remaining = deadline.saturating_duration_since(Instant::now());
        assert!(!remaining.is_zero(), "timed out waiting for Idle observations after disable");
        match tokio::time::timeout(remaining, rx.recv()).await {
            Ok(Ok(obs)) => {
                if !obs.is_torqued && matches!(obs.safety_state, SafetyState::Idle) {
                    idle_obs.push(obs);
                }
            }
            Ok(Err(tokio::sync::broadcast::error::RecvError::Lagged(_))) => continue,
            other => panic!("telemetry receive failed: {other:?}"),
        }
    }
    assert_eq!(
        idle_obs[0].jog_gen,
        g_idle + 1,
        "first Idle observation after disable at rest must advance jog_gen once"
    );
    assert_eq!(idle_obs[0].jog_cause.code.as_str(), "TORQUE_OFF");
    assert_eq!(idle_obs[0].jog_cause.gen, g_idle + 1);
    assert_eq!(idle_obs[0].stop_generation, stop_gen_0);

    assert_eq!(
        idle_obs[1].jog_gen,
        g_idle + 1,
        "second Idle observation after disable at rest must stay at g + 1"
    );
    assert_eq!(idle_obs[1].jog_cause.code.as_str(), "TORQUE_OFF");

    // 3. Re-enable (rising edge: false -> true) does NOT advance jog_gen again, and a fresh
    //    jog gesture can arm immediately at g_idle + 1 without a manual Stop.
    let ack = rpc(&mut ws, gen, idle_obs[1].epoch_id, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "re-enable failed: {ack}");
    let reenabled = wait_snap(&sup, Duration::from_secs(3), |s| s.obs.is_torqued).await;
    assert_eq!(
        reenabled.obs.jog_gen,
        g_idle + 1,
        "re-enable rising edge must not advance jog_gen"
    );
    assert_eq!(reenabled.obs.jog_cause.code.as_str(), "TORQUE_OFF");
    assert_eq!(reenabled.obs.stop_generation, stop_gen_0);

    let mut q = reenabled.obs.commanded_positions.clone();
    q[0] += 0.03;
    send(
        &mut ws,
        json!({
            "type": "servo",
            "generation": gen,
            "epoch_id": reenabled.obs.epoch_id,
            "model_rev": model_rev,
            "jog": {
                "armed": reenabled.obs.jog_gen,
                "stop_generation": reenabled.obs.stop_generation,
                "seq": 1,
            },
            "positions": q,
        }),
    )
    .await;
    let echoed = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.obs.jog_echo.is_some_and(|e| e.armed == g_idle + 1 && e.driven_seq == 1)
    })
    .await;
    assert_eq!(echoed.obs.jog_gen, g_idle + 1);

    drop(ws);
    drop(handle);
}

/// Deterministic RT checks for `JogKey.torqued`:
/// - `disable_pending` without confirmed `!is_torqued` does not advance `jog_gen`;
/// - falling edge advances once with `TORQUE_OFF`, second Idle reconciliation stays;
/// - rising edge updates `seen` without advancing;
/// - simultaneous key changes (`stop`, `epoch`, `lease`, `rt_owned`) take precedence over
///   `TORQUE_OFF` without double-bumping;
/// - the test-build oracle (`assert_jog_key_synced_rt`) passes after reconciliation and panics
///   on an unreconciled torque flip.
#[test]
fn jog_key_torque_off_precedence_pending_and_oracle() {
    let mut inner = SupervisorInner::new(ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    });
    inner.rt_executor_owned = true;
    inner.lease_enabled = true;
    inner.register_live_connection(1).expect("register conn");
    let _ = inner.publish_at(0.0, 1, false);
    inner.assert_jog_key_synced_rt();

    let lease = inner.acquire_lease("connection:1").expect("lease");
    let _ = inner.publish_at(0.02, 2, false);
    inner.assert_jog_key_synced_rt();
    let g0 = inner.current_observation().jog_gen;

    // Rising edge: false -> true must NOT advance jog_gen, and oracle passes after publish.
    inner.is_torqued = true;
    inner.torque_intent = TorqueIntent::On;
    inner.safety.set_torque(true).unwrap();
    let _ = inner.publish_at(0.04, 3, false);
    inner.assert_jog_key_synced_rt();
    let obs_on = inner.current_observation();
    assert_eq!(obs_on.jog_gen, g0, "rising edge must not advance jog_gen");

    // Pending disable request (not yet confirmed) must NOT advance jog_gen.
    inner.disable_pending = true;
    let _ = inner.publish_at(0.06, 4, false);
    inner.assert_jog_key_synced_rt();
    assert_eq!(
        inner.current_observation().jog_gen,
        g0,
        "unconfirmed disable_pending must not advance jog_gen"
    );

    // Unreconciled falling edge must trip the test-build oracle.
    inner.is_torqued = false;
    let panic_fall = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        inner.assert_jog_key_synced_rt();
    }));
    assert!(
        panic_fall.is_err(),
        "assert_jog_key_synced_rt must panic on unreconciled torque falling edge"
    );

    // Reconcile confirmed torque-off: advances once to g0 + 1 with TORQUE_OFF.
    inner.disable_pending = false;
    inner.torque_intent = TorqueIntent::Off;
    inner.safety.set_torque(false).unwrap();
    let _ = inner.publish_at(0.08, 5, false);
    inner.assert_jog_key_synced_rt();
    let obs_off1 = inner.current_observation();
    assert_eq!(obs_off1.jog_gen, g0 + 1);
    assert_eq!(obs_off1.jog_cause.code.as_str(), "TORQUE_OFF");

    // Second Idle reconciliation stays at g0 + 1.
    let _ = inner.publish_at(0.10, 6, false);
    inner.assert_jog_key_synced_rt();
    assert_eq!(inner.current_observation().jog_gen, g0 + 1);

    // Unreconciled rising edge must also trip the test-build oracle.
    inner.is_torqued = true;
    let panic_rise = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        inner.assert_jog_key_synced_rt();
    }));
    assert!(
        panic_rise.is_err(),
        "assert_jog_key_synced_rt must panic on unreconciled torque rising edge"
    );
    inner.torque_intent = TorqueIntent::On;
    inner.safety.set_torque(true).unwrap();
    let _ = inner.publish_at(0.12, 7, false);
    inner.assert_jog_key_synced_rt();
    assert_eq!(inner.current_observation().jog_gen, g0 + 1);

    // Precedence 1: stop + torque-off in the same reconciliation -> STOPPED, +1 only.
    let g_before_stop = inner.current_observation().jog_gen;
    inner.stop_gen.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    inner.is_torqued = false;
    let _ = inner.publish_at(0.14, 8, false);
    inner.assert_jog_key_synced_rt();
    let obs_stop = inner.current_observation();
    assert_eq!(obs_stop.jog_gen, g_before_stop + 1);
    assert_eq!(obs_stop.jog_cause.code.as_str(), "STOPPED");

    // Re-torque (rising edge, no advance).
    inner.is_torqued = true;
    let _ = inner.publish_at(0.16, 9, false);
    assert_eq!(inner.current_observation().jog_gen, g_before_stop + 1);

    // Precedence 2: epoch + torque-off in the same reconciliation -> EPOCH_CHANGE, +1 only.
    let g_before_epoch = inner.current_observation().jog_gen;
    inner.safety.latch(
        armd::safety::FaultKind::Other,
        armd::safety::FaultDetail::Static(armd::safety::StaticFault::ControlDeadline),
    );
    inner.is_torqued = false;
    let _ = inner.publish_at(0.18, 10, false);
    inner.assert_jog_key_synced_rt();
    let obs_epoch = inner.current_observation();
    assert_eq!(obs_epoch.jog_gen, g_before_epoch + 1);
    assert_eq!(obs_epoch.jog_cause.code.as_str(), "EPOCH_CHANGE");

    // Re-torque (rising edge, no advance).
    inner.is_torqued = true;
    let _ = inner.publish_at(0.20, 11, false);
    assert_eq!(inner.current_observation().jog_gen, g_before_epoch + 1);

    // Precedence 3: lease change + torque-off in the same reconciliation -> LEASE_CHANGE, +1 only.
    let g_before_lease = inner.current_observation().jog_gen;
    inner.active_lease = None;
    inner.is_torqued = false;
    let _ = inner.publish_at(0.22, 12, false);
    inner.assert_jog_key_synced_rt();
    let obs_lease = inner.current_observation();
    assert_eq!(obs_lease.jog_gen, g_before_lease + 1);
    assert_eq!(obs_lease.jog_cause.code.as_str(), "LEASE_CHANGE");
    assert_ne!(lease, 0);

    // Re-torque (rising edge, no advance).
    inner.is_torqued = true;
    let _ = inner.publish_at(0.24, 13, false);
    assert_eq!(inner.current_observation().jog_gen, g_before_lease + 1);

    // Precedence 4: owner change + torque-off in the same reconciliation -> OWNER_CHANGE, +1 only.
    let g_before_owner = inner.current_observation().jog_gen;
    inner.rt_executor_owned = false;
    inner.is_torqued = false;
    let _ = inner.publish_at(0.26, 14, false);
    inner.assert_jog_key_synced_rt();
    let obs_owner = inner.current_observation();
    assert_eq!(obs_owner.jog_gen, g_before_owner + 1);
    assert_eq!(obs_owner.jog_cause.code.as_str(), "OWNER_CHANGE");
}
