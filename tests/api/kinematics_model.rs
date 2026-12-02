//! `GET /api/v1/kinematics/model` and `model_rev` on a supervisor owned by the RT executor
//! (wasm-jog-spec §2 "Revision", A3). Revision rules at hub level: src/rt_core/publish/kin_model.rs.

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::jog::JogModel;
use armd::rt_core::executor::ExecutorConfig;
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth};
use futures_util::{SinkExt, StreamExt};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

async fn serve_with(auth: OperatorAuth) -> (SocketAddr, Arc<ArmSupervisor>, armd::rt_core::executor::RtExecutorHandle) {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.unwrap();
    let router = create_router(sup.clone(), auth);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    (addr, sup, handle)
}

async fn get(addr: SocketAddr, path: &str) -> (reqwest::StatusCode, Option<String>, serde_json::Value) {
    let res = reqwest::get(format!("http://{addr}{path}")).await.unwrap();
    let cc = res.headers().get("cache-control").map(|v| v.to_str().unwrap().to_string());
    (res.status(), cc, res.json().await.unwrap_or_default())
}

fn rev_parts(rev: &str) -> (String, u64, String) {
    let p: Vec<&str> = rev.split('-').collect();
    assert_eq!(p.len(), 3, "{rev}");
    assert_eq!(p[0].len(), 16);
    assert_eq!(p[2].len(), 8);
    (p[0].into(), p[1].parse().unwrap(), p[2].into())
}

/// The observation's `model_rev` once it equals `want` (None: any non-null), within `ms`.
async fn wait_obs_rev(addr: SocketAddr, want: Option<&str>, ms: u64) -> String {
    let deadline = Instant::now() + Duration::from_millis(ms);
    loop {
        let (_, _, obs) = get(addr, "/api/v1/observation").await;
        if let Some(rev) = obs["model_rev"].as_str() {
            if want.is_none_or(|w| w == rev) {
                return rev.to_string();
            }
        }
        assert!(Instant::now() < deadline, "observation model_rev {} (want {want:?})", obs["model_rev"]);
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn model_endpoint_serves_the_snapshot_and_its_revision() {
    let (addr, _sup, _h) = serve_with(OperatorAuth::disabled()).await;
    // the token appears without a client fetch (build worker)
    let obs_rev = wait_obs_rev(addr, None, 2000).await;
    let (status, cc, body) = get(addr, "/api/v1/kinematics/model").await;
    assert_eq!(status, reqwest::StatusCode::OK, "{body}");
    assert_eq!(cc.as_deref(), Some("no-store"));
    assert_eq!(body["kin_abi"], 1);
    assert_eq!(body["build_id"], armd::wasm_api::jog::BUILD_ID);
    assert_eq!(body["self_test"]["ok"], true, "{body}");
    let rev = body["model_rev"].as_str().unwrap().to_string();
    assert_eq!(rev, obs_rev);
    assert_eq!(&body["sha256"].as_str().unwrap()[..8], rev_parts(&rev).2);
    let snap: armd::jog::KinSnapshot = serde_json::from_value(body["snapshot"].clone()).unwrap();
    let m = JogModel::from_snapshot(&snap).unwrap();
    assert_eq!(m.arm_dof(), 6);
    let cap = &body["wasm_jog"];
    assert_eq!(cap["model_rev"], rev.as_str());
    let reason = cap["reason"].as_str().unwrap_or("");
    assert!(reason.is_empty() || reason == "no_artifact", "{cap}");
    let (_, _, schema) = get(addr, "/api/v1/observation/schema").await;
    assert_eq!(schema["ui"]["wasm_jog"], *cap);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_committed_config_change_restores_the_token_without_a_fetch() {
    let (addr, sup, _h) = serve_with(OperatorAuth::disabled()).await;
    let rev1 = wait_obs_rev(addr, None, 2000).await;
    // a keep-out commit through the RT activation path (lease holder over WS)
    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(serde_json::json!({"type":"acquire_lease","client_id":"jog_test"}).to_string().into())).await.unwrap();
    let mut generation = 0;
    while generation == 0 {
        let v: serde_json::Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if v["type"] == "lease_granted" { generation = v["generation"].as_u64().unwrap(); }
    }
    let epoch = sup.hub().latest().unwrap().obs.epoch_id;
    let b = serde_json::json!({"name":"tray","min_m":[0.30,0.20,0.00],"max_m":[0.40,0.30,0.10]});
    let g0 = sup.hub().kin_model().owner_generation();
    ws.send(Message::Text(serde_json::json!({"type":"command","request_id":1,"generation":generation,"epoch_id":epoch,
        "path":"/api/v1/workspace/keepout","body":{"boxes":[b]}}).to_string().into())).await.unwrap();
    let ack = loop {
        let v: serde_json::Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if v["type"] == "command_ack" || v["type"] == "command_reject" { break v; }
    };
    assert_eq!(ack["type"], "command_ack", "{ack}");
    assert!(sup.hub().kin_model().owner_generation() > g0, "the keep-out activation advanced the owner generation");
    // no endpoint or schema call: the worker rebuilds and the observation token returns
    let t0 = Instant::now();
    let deadline = t0 + Duration::from_millis(1000);
    let rev2 = loop {
        let r = wait_obs_rev(addr, None, 1000).await;
        if r != rev1 { break r; }
        assert!(Instant::now() < deadline, "token still {rev1}");
        tokio::time::sleep(Duration::from_millis(10)).await;
    };
    assert!(rev_parts(&rev2).1 > rev_parts(&rev1).1);
    eprintln!("observation token returned {} ms after the commit ack", t0.elapsed().as_millis());
    let (_, _, body) = get(addr, "/api/v1/kinematics/model").await;
    assert!(body["snapshot"]["keepout"].as_array().unwrap().iter().any(|k| k["name"] == "tray"), "{body}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn no_token_after_handback_to_legacy() {
    let (addr, sup, _h) = serve_with(OperatorAuth::disabled()).await;
    let rev = wait_obs_rev(addr, None, 2000).await;
    sup.handback_to_legacy(Duration::from_secs(3)).await.unwrap();
    // in the handback operation itself: no polling
    assert!(sup.hub().kin_model().observation_rev().is_none());
    assert_eq!(sup.hub().kin_model().servo_model_generation(Some(&serde_json::json!(rev))), Err("model_stale"));
    let (status, _, body) = get(addr, "/api/v1/kinematics/model").await;
    assert_eq!(status, reqwest::StatusCode::SERVICE_UNAVAILABLE, "{body}");
    let reason = body["wasm_jog"]["reason"].as_str().unwrap_or("");
    assert!(reason == "not_rt_executor" || reason == "no_artifact", "{body}");
    assert!(body["wasm_jog"]["model_rev"].is_null(), "{body}");
    let (_, _, obs) = get(addr, "/api/v1/observation").await;
    assert!(obs["model_rev"].is_null(), "a cached sample carried the token: {}", obs["model_rev"]);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn the_token_comes_back_after_estop_and_clear_without_a_fetch() {
    let (addr, _sup, _h) = serve_with(OperatorAuth::disabled()).await;
    let _ = wait_obs_rev(addr, None, 2000).await;
    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    let next = async |ws: &mut tokio_tungstenite::WebSocketStream<_>, kinds: &[&str]| -> serde_json::Value {
        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let v: serde_json::Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
                if kinds.iter().any(|k| v["type"] == *k) { return v; }
            }
        }).await.expect("reply")
    };
    ws.send(Message::Text(serde_json::json!({"type":"acquire_lease","client_id":"jog_clear"}).to_string().into())).await.unwrap();
    let generation = next(&mut ws, &["lease_granted"]).await["generation"].as_u64().unwrap();
    ws.send(Message::Text(serde_json::json!({"type":"estop","request_id":1}).to_string().into())).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    let epoch = loop {
        let (_, _, obs) = get(addr, "/api/v1/observation").await;
        if obs["safety_state"] == "EStop" || obs["safety_state"]["EStop"].is_object() || obs["safety_state"].to_string().contains("EStop") {
            break obs["epoch_id"].as_u64().unwrap();
        }
        assert!(Instant::now() < deadline, "no E-stop: {}", obs["safety_state"]);
        tokio::time::sleep(Duration::from_millis(10)).await;
    };
    ws.send(Message::Text(serde_json::json!({"type":"command","request_id":2,"generation":generation,"epoch_id":epoch,
        "path":"/api/v1/safety/clear_fault","body":{}}).to_string().into())).await.unwrap();
    let reply = next(&mut ws, &["command_ack", "command_reject"]).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    // no endpoint or schema call: the observation carries a token again
    let t0 = Instant::now();
    let rev = wait_obs_rev(addr, None, 500).await;
    eprintln!("token {rev} present {} ms after the Clear ack", t0.elapsed().as_millis());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn model_endpoint_is_operator_only_under_pin_enforcement() {
    let (addr, _sup, _h) = serve_with(OperatorAuth::enforced("123456", 600)).await;
    let client = reqwest::Client::new();
    let res = client.get(format!("http://{addr}/api/v1/kinematics/model")).send().await.unwrap();
    assert_eq!(res.status(), reqwest::StatusCode::FORBIDDEN);
    let unlock = client.post(format!("http://{addr}/api/v1/auth/unlock")).json(&serde_json::json!({"pin": "123456", "set_cookie": false})).send().await.unwrap();
    assert_eq!(unlock.status(), 200);
    let token = unlock.json::<serde_json::Value>().await.unwrap()["token"].as_str().unwrap().to_string();
    let _ = wait_obs_rev(addr, None, 2000).await;
    let res = client.get(format!("http://{addr}/api/v1/kinematics/model")).bearer_auth(&token).send().await.unwrap();
    assert_eq!(res.status(), reqwest::StatusCode::OK);
    let res = client.get(format!("http://{addr}/api/v1/kinematics/jog.wasm")).send().await.unwrap();
    assert_ne!(res.status(), reqwest::StatusCode::FORBIDDEN);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn jog_wasm_route_serves_the_embedded_artifact_or_404() {
    let (addr, _sup, _h) = serve_with(OperatorAuth::disabled()).await;
    let res = reqwest::get(format!("http://{addr}/api/v1/kinematics/jog.wasm")).await.unwrap();
    match armd::rt_core::publish::kin_model::artifact::JOG_WASM {
        Some(bytes) => {
            assert_eq!(res.status(), reqwest::StatusCode::OK);
            let served = res.bytes().await.unwrap();
            assert_eq!(served.as_ref(), bytes);
            // CI compares the sha256 of the served bytes with the built artifact
            if let Ok(path) = std::env::var("ARMD_JOG_SERVED_OUT") {
                std::fs::write(path, &served).unwrap();
            }
        }
        None => assert_eq!(res.status(), reqwest::StatusCode::NOT_FOUND),
    }
}
