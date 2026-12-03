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

async fn serve_with_config(
    cfg: ArmConfig,
    auth: OperatorAuth,
) -> (SocketAddr, Arc<ArmSupervisor>, armd::rt_core::executor::RtExecutorHandle) {
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.unwrap();
    let router = create_router(sup.clone(), auth);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    (addr, sup, handle)
}

async fn serve_with(auth: OperatorAuth) -> (SocketAddr, Arc<ArmSupervisor>, armd::rt_core::executor::RtExecutorHandle) {
    serve_with_config(ArmConfig::rebot_dm(), auth).await
}

async fn get(addr: SocketAddr, path: &str) -> (reqwest::StatusCode, Option<String>, serde_json::Value) {
    let res = reqwest::get(format!("http://{addr}{path}")).await.unwrap();
    let cc = res.headers().get("cache-control").map(|v| v.to_str().unwrap().to_string());
    (res.status(), cc, res.json().await.unwrap_or_default())
}

fn parse_hash(rev: &str) -> u64 {
    assert_eq!(rev.len(), 16);
    let hash = u64::from_str_radix(rev, 16).expect("hex token");
    assert_ne!(hash, 0);
    assert_eq!(rev, format!("{hash:016x}"));
    hash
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
    let (addr, sup, _h) = serve_with(OperatorAuth::disabled()).await;
    // the token appears without a client fetch (build worker)
    let obs_rev = wait_obs_rev(addr, None, 2000).await;
    let (status, cc, body) = get(addr, "/api/v1/kinematics/model").await;
    assert_eq!(status, reqwest::StatusCode::OK, "{body}");
    assert_eq!(cc.as_deref(), Some("no-store"));
    assert_eq!(body["kin_abi"], armd::jog::KIN_ABI);
    assert_eq!(body["build_id"], armd::wasm_api::jog::BUILD_ID);
    assert_eq!(body["self_test"]["ok"], true, "{body}");
    let rev = body["model_rev"].as_str().unwrap().to_string();
    assert_eq!(rev, obs_rev);
    assert_eq!(parse_hash(&rev), sup.hub().kin_model().active_kin_hash());
    assert_eq!(body["sha256"].as_str().unwrap().len(), 64);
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
    let g0 = sup.hub().kin_model().active_kin_hash();
    ws.send(Message::Text(serde_json::json!({"type":"command","request_id":1,"generation":generation,"epoch_id":epoch,
        "path":"/api/v1/workspace/keepout","body":{"boxes":[b]}}).to_string().into())).await.unwrap();
    let ack = loop {
        let v: serde_json::Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if v["type"] == "command_ack" || v["type"] == "command_reject" { break v; }
    };
    assert_eq!(ack["type"], "command_ack", "{ack}");
    assert_ne!(sup.hub().kin_model().active_kin_hash(), g0, "keep-out content changed");
    // no endpoint or schema call: the worker rebuilds and the observation token returns
    let t0 = Instant::now();
    let deadline = t0 + Duration::from_millis(1000);
    let rev2 = loop {
        let r = wait_obs_rev(addr, None, 1000).await;
        if r != rev1 { break r; }
        assert!(Instant::now() < deadline, "token still {rev1}");
        tokio::time::sleep(Duration::from_millis(10)).await;
    };
    assert_ne!(parse_hash(&rev2), parse_hash(&rev1));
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
    assert_eq!(sup.hub().kin_model().servo_kin_hash(Some(&serde_json::json!(rev))), Err("model_stale"));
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

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn jog_wasm_route_negotiates_gzip_and_round_trips_to_uncompressed_bytes() {
    use flate2::read::GzDecoder;
    use std::io::Read;

    let (addr, _sup, _h) = serve_with(OperatorAuth::disabled()).await;
    let client = reqwest::Client::new();
    let url = format!("http://{addr}/api/v1/kinematics/jog.wasm");
    let plain_res = client.get(&url).send().await.unwrap();
    let gz_res = client
        .get(&url)
        .header(reqwest::header::ACCEPT_ENCODING, "gzip, deflate, br")
        .send()
        .await
        .unwrap();
    match armd::rt_core::publish::kin_model::artifact::JOG_WASM {
        Some(expected_plain) => {
            assert_eq!(plain_res.status(), reqwest::StatusCode::OK);
            assert_eq!(plain_res.headers()[reqwest::header::CONTENT_TYPE], "application/wasm");
            assert!(plain_res.headers().get(reqwest::header::CONTENT_ENCODING).is_none());
            assert_eq!(plain_res.headers()[reqwest::header::VARY], "Accept-Encoding");
            assert_eq!(plain_res.headers()[reqwest::header::CACHE_CONTROL], "no-store");
            let etag_plain = plain_res.headers()[reqwest::header::ETAG].to_str().unwrap().to_string();
            let plain_body = plain_res.bytes().await.unwrap();
            assert_eq!(plain_body.as_ref(), expected_plain);

            assert_eq!(gz_res.status(), reqwest::StatusCode::OK);
            assert_eq!(gz_res.headers()[reqwest::header::CONTENT_TYPE], "application/wasm");
            assert_eq!(gz_res.headers()[reqwest::header::CONTENT_ENCODING], "gzip");
            assert_eq!(gz_res.headers()[reqwest::header::VARY], "Accept-Encoding");
            assert_eq!(gz_res.headers()[reqwest::header::CACHE_CONTROL], "no-store");
            let etag_gz = gz_res.headers()[reqwest::header::ETAG].to_str().unwrap().to_string();
            assert_ne!(etag_plain, etag_gz);
            let gz_body = gz_res.bytes().await.unwrap();
            assert!(gz_body.len() < expected_plain.len());
            assert_eq!(&gz_body[..8], &[0x1f, 0x8b, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00]);
            assert_eq!(gz_body[9], 0xff);

            let mut decoded = Vec::with_capacity(expected_plain.len());
            GzDecoder::new(&gz_body[..]).read_to_end(&mut decoded).unwrap();
            assert_eq!(decoded.as_slice(), expected_plain);
            assert_eq!(
                armd::gravity::compute_sha256(&decoded),
                armd::gravity::compute_sha256(expected_plain),
            );

            // gzip;q=0 falls back to plain
            let q0_res = client
                .get(&url)
                .header(reqwest::header::ACCEPT_ENCODING, "br, gzip;q=0")
                .send()
                .await
                .unwrap();
            assert_eq!(q0_res.status(), reqwest::StatusCode::OK);
            assert!(q0_res.headers().get(reqwest::header::CONTENT_ENCODING).is_none());
            assert_eq!(q0_res.bytes().await.unwrap().as_ref(), expected_plain);

            // If-None-Match matches per encoding
            let nm_gz = client
                .get(&url)
                .header(reqwest::header::ACCEPT_ENCODING, "gzip")
                .header(reqwest::header::IF_NONE_MATCH, etag_gz.as_str())
                .send()
                .await
                .unwrap();
            assert_eq!(nm_gz.status(), reqwest::StatusCode::NOT_MODIFIED);
            let nm_cross = client
                .get(&url)
                .header(reqwest::header::ACCEPT_ENCODING, "gzip")
                .header(reqwest::header::IF_NONE_MATCH, etag_plain.as_str())
                .send()
                .await
                .unwrap();
            assert_eq!(nm_cross.status(), reqwest::StatusCode::OK);
            assert_eq!(nm_cross.headers()[reqwest::header::CONTENT_ENCODING], "gzip");
        }
        None => {
            assert_eq!(plain_res.status(), reqwest::StatusCode::NOT_FOUND);
            assert_eq!(gz_res.status(), reqwest::StatusCode::NOT_FOUND);
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_ws_token_frames_are_rejected_without_mutating_target() {
    use armd::SupervisorInner;
    use serde_json::{json, Value};

    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let (epoch, q, baseline) = {
        let mut inner = sup.inner().write().await;
        inner.tick(0.02);
        let admission = inner.current_admission_stamp();
        let admitted = inner.check_admission(admission).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
        let mut q = inner.commanded_positions.clone();
        q[0] += 0.001;
        (inner.safety.epoch_id(), q, inner.target_positions.clone())
    };
    struct DuplexListener(Option<tokio::io::DuplexStream>);
    impl axum::serve::Listener for DuplexListener {
        type Io = tokio::io::DuplexStream;
        type Addr = ();

        async fn accept(&mut self) -> (Self::Io, Self::Addr) {
            match self.0.take() {
                Some(stream) => (stream, ()),
                None => std::future::pending().await,
            }
        }

        fn local_addr(&self) -> std::io::Result<Self::Addr> {
            Ok(())
        }
    }
    let (client, server) = tokio::io::duplex(1 << 18);
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let listener = DuplexListener(Some(server));
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    let (mut ws, _) = tokio_tungstenite::client_async("ws://localhost/api/v1/ws", client)
        .await
        .unwrap();
    let next = async |ws: &mut tokio_tungstenite::WebSocketStream<_>, kind: &str| -> Value {
        tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                let v: Value = serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
                if v["type"] == kind {
                    break v;
                }
            }
        }).await.unwrap_or_else(|_| panic!("no {kind} reply"))
    };
    ws.send(Message::Text(json!({"type":"acquire_lease","client_id":"legacy-token-test"}).to_string().into())).await.unwrap();
    let generation = next(&mut ws, "lease_granted").await["generation"].as_u64().unwrap();
    for mut msg in [
        json!({ "type":"servo", "sequence_id":1, "positions":q }),
        json!({ "mode":"cartesian_joint_stream", "sequence_id":1, "positions":q }),
        json!({ "sequence_id":1, "positions":q }),
        json!({ "type":"command", "request_id":1, "path":"/api/v1/motion/servo", "body":{ "targets":q } }),
    ] {
        msg["generation"] = json!(generation);
        msg["epoch_id"] = json!(epoch);
        msg["model_rev"] = json!("0000000000000001");
        ws.send(Message::Text(msg.to_string().into())).await.unwrap();
        let reply = next(&mut ws, "servo_reject").await;
        assert_eq!(reply["reason"], "not_rt_executor", "{reply}");
        let inner = sup.inner().read().await;
        assert_eq!(inner.target_positions, baseline);
        assert!(inner.servo_target.is_none());
    }

    let misplaced = json!({
        "type": "command", "request_id": 1, "generation": generation, "epoch_id": epoch,
        "path": "/api/v1/motion/servo",
        "body": {"targets": q, "model_rev": "0000000000000001"},
    });
    ws.send(Message::Text(misplaced.to_string().into())).await.unwrap();
    assert_eq!(next(&mut ws, "servo_reject").await["reason"], "not_rt_executor");
    assert_eq!(sup.inner().read().await.target_positions, baseline);

    // Rejections do not consume a sequence number or disable the untagged route.
    let plain = json!({ "type":"servo", "sequence_id":1, "positions":q, "epoch_id":epoch, "generation":generation });
    ws.send(Message::Text(plain.to_string().into())).await.unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        if sup.inner().read().await.target_positions == q {
            break;
        }
        assert!(Instant::now() < deadline, "untagged frame did not install");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn take_back_hashes_legacy_changes_before_exposing_the_model() {
    use axum::body::{to_bytes, Body};
    use axum::http::Request;
    use tower::ServiceExt;

    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let _h = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.unwrap();
    let wait_for_model = async || {
        tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                if let Some(model) = sup.kin_model() {
                    break model;
                }
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        }).await.expect("worker published a model")
    };
    let old = wait_for_model().await.model_rev.clone();
    sup.handback_to_legacy(Duration::from_secs(3)).await.unwrap();

    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let request = Request::builder().uri("/api/v1/observation").body(Body::empty()).unwrap();
    let response = router.oneshot(request).await.unwrap();
    assert_eq!(response.status(), axum::http::StatusCode::OK);
    let body = to_bytes(response.into_body(), 1 << 20).await.unwrap();
    let observation: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert!(observation["model_rev"].is_null(), "cached legacy observation: {observation}");
    assert!(sup.kin_model().is_none());

    sup.inner().write().await.set_keepout_boxes(vec![armd::model::KeepoutBox {
        name: "legacy-change".into(),
        min_m: [0.3, 0.2, 0.0],
        max_m: [0.4, 0.3, 0.1],
    }]).unwrap();
    let _h = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(10))).await.unwrap();
    let model = wait_for_model().await;
    assert_ne!(model.model_rev, old);
    assert_eq!(model.snapshot.keepout[0].name, "legacy-change");
    assert_eq!(sup.hub().kin_model().servo_kin_hash(Some(&serde_json::json!(old))), Err("model_stale"));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn so_arm101_mock_executor_publishes_kinematics_model() {
    let cfg = ArmConfig::from_profile_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/profiles/so_arm101.json"
    ))
    .unwrap();
    let (addr, sup, _h) = serve_with_config(cfg, OperatorAuth::disabled()).await;
    let deadline = Instant::now() + Duration::from_secs(5);
    let model_rev = loop {
        if let Some(s) = sup.hub().latest() {
            if let Some(rev) = s.obs.model_rev {
                break rev.as_str().to_string();
            }
        }
        assert!(Instant::now() < deadline, "SO-ARM101 mock executor must publish model_rev");
        tokio::time::sleep(Duration::from_millis(10)).await;
    };
    let (_, _, obs) = get(addr, "/api/v1/observation").await;
    assert_eq!(obs["model_rev"].as_str(), Some(model_rev.as_str()), "{obs}");
    assert_ne!(sup.hub().kin_model().active_kin_hash(), 0);

    let (status, cc, body) = get(addr, "/api/v1/kinematics/model").await;
    assert_eq!(status, reqwest::StatusCode::OK, "{body}");
    assert_eq!(cc.as_deref(), Some("no-store"));
    assert_eq!(body["model_rev"].as_str(), Some(model_rev.as_str()), "{body}");
    assert_eq!(body["self_test"]["ok"], true, "{body}");
    assert!((body["snapshot"]["caps"]["linear_mps"].as_f64().unwrap() - 0.09).abs() < 1e-12, "{body}");
    assert!((body["snapshot"]["caps"]["angular_rps"].as_f64().unwrap() - 0.3).abs() < 1e-12, "{body}");
    assert_ne!(body["wasm_jog"]["reason"], "feetech_unsupported", "{body}");
    assert_eq!(body["wasm_jog"]["model_rev"].as_str(), Some(model_rev.as_str()), "{body}");
    if body["wasm_jog"]["available"] == false {
        assert_eq!(body["wasm_jog"]["reason"], "no_artifact", "{body}");
    }
}
