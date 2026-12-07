//! W2-BOOT: every untyped WS observation and every `lease_granted` / `lease_rejected` carries
//! `boot_id`, the 16-digit lowercase hex form of this armd run's `BootId::process()`; it is the
//! same on every frame and across reconnects, and other typed frames do not carry it.
#[path = "../common/mod.rs"]
mod common;

use std::sync::Arc;
use std::time::Duration;

use futures_util::StreamExt;
use serde_json::{json, Value};
use tokio_tungstenite::connect_async;

use armd::model::{ArmConfig, ArmObservation};
use armd::rt_core::broker::BootId;
use armd::ArmSupervisor;
use common::{TestSocket, INSPECT};

fn expected_boot_id() -> String {
    format!("{:016x}", BootId::process().0)
}

fn assert_boot_id(v: &Value) {
    let id = v["boot_id"].as_str().unwrap_or_else(|| panic!("no boot_id in {v}"));
    assert_eq!(id.len(), 16, "{id}");
    assert!(id.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)), "{id}");
    assert_eq!(id, expected_boot_id());
}

async fn next_text(ws: &mut TestSocket) -> String {
    tokio::time::timeout(Duration::from_secs(3), ws.next())
        .await
        .expect("timed out waiting for a frame")
        .unwrap()
        .unwrap()
        .into_text()
        .unwrap()
        .to_string()
}

async fn next_frame(ws: &mut TestSocket) -> Value {
    serde_json::from_str(&next_text(ws).await).unwrap()
}

/// First untyped frame on a read-only socket (no lease requested).
async fn first_observation(ws: &mut TestSocket) -> Value {
    loop {
        let v = next_frame(ws).await;
        if v.get("type").is_none() {
            return v;
        }
    }
}

async fn open(addr: std::net::SocketAddr) -> TestSocket {
    connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap().0
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn boot_id_on_observations_and_lease_replies_stable_across_reconnects() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let (mut ctl, generation, epoch, _sup, addr, _exec) =
        common::executor_torqued_rig(sup, &INSPECT).await;

    // Read-only viewer: its first observation already carries the id.
    let mut viewer = open(addr).await;
    let first = first_observation(&mut viewer).await;
    assert_boot_id(&first);
    for _ in 0..5 {
        let v = first_observation(&mut viewer).await;
        assert_boot_id(&v);
    }

    // Telemetry wire bytes: `{"boot_id":"…",` followed by exactly the observation's own serialization
    // minus its opening brace (the frame is the plain observation with one key prepended).
    let prefix = format!("{{\"boot_id\":\"{}\",", expected_boot_id());
    let text = loop {
        let t = next_text(&mut viewer).await;
        if serde_json::from_str::<Value>(&t).unwrap().get("type").is_none() {
            break t;
        }
    };
    let rest = text.strip_prefix(&prefix).unwrap_or_else(|| panic!("telemetry frame does not start with {prefix}: {text}"));
    let plain = format!("{{{rest}");
    let obs: ArmObservation = serde_json::from_str(&plain).unwrap();
    assert_eq!(serde_json::to_string(&obs).unwrap(), plain, "telemetry frame differs from the observation's serialization");

    // A second client is refused the lease: the rejection carries the id.
    let rej = common::ws_reply(
        &mut viewer,
        json!({"type": "acquire_lease", "client_id": "boot_viewer", "force": false, "seq": 7}),
        &["lease_granted", "lease_rejected"],
    )
    .await;
    assert_eq!(rej["type"], "lease_rejected", "{rej}");
    assert_boot_id(&rej);

    // Other typed frames are unchanged.
    let target: Vec<f32> = INSPECT.iter().enumerate().map(|(i, q)| if i == 0 { q + 0.05 } else { *q }).collect();
    let ack = common::rpc(&mut ctl, generation, epoch, "/api/v1/motion/jog", json!({"target_positions": target, "speed_scale": 0.5})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    assert!(ack.get("boot_id").is_none(), "{ack}");
    let action_id = ack["action_id"].as_u64().expect("action_id");

    // The action-terminal observation carries the id; every untyped frame until then does too.
    let terminal = tokio::time::timeout(Duration::from_secs(10), async {
        loop {
            let v = next_frame(&mut ctl).await;
            if v.get("type").is_some() {
                continue;
            }
            assert_boot_id(&v);
            let a = &v["action"];
            if a["id"].as_u64() == Some(action_id) && matches!(a["state"].as_str(), Some("done" | "failed" | "cancelled")) {
                return v;
            }
        }
    })
    .await
    .expect("no terminal observation for the jog");
    assert_boot_id(&terminal);

    // Reconnect to the same run: same id on the first observation and on a grant.
    drop(ctl);
    drop(viewer);
    let mut again = open(addr).await;
    assert_boot_id(&first_observation(&mut again).await);
    let grant = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let r = common::ws_reply(
                &mut again,
                json!({"type": "acquire_lease", "client_id": "boot_again", "force": false, "seq": 1}),
                &["lease_granted", "lease_rejected"],
            )
            .await;
            assert_boot_id(&r);
            if r["type"] == "lease_granted" {
                return r;
            }
            tokio::time::sleep(Duration::from_millis(200)).await;
        }
    })
    .await
    .expect("lease not granted after the previous holder left");
    assert_boot_id(&grant);
}
