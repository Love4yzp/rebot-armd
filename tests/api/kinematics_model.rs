//! `GET /api/v1/kinematics/model` and `model_rev` (wasm-jog-spec §2 "Revision", A3).

use std::net::SocketAddr;
use std::sync::Arc;

use armd::jog::JogModel;
use armd::{create_router, ArmConfig, ArmObservation, ArmSupervisor, OperatorAuth};
use tokio::net::TcpListener;

/// One control tick: the reference path reports the served period the self-test checks.
async fn tick(sup: &ArmSupervisor) { sup.inner().write().await.tick(0.02); }

/// A model-affecting commit: the owner advances its model generation, then the config is
/// published with it (the order of the RT activation path).
async fn commit(sup: &ArmSupervisor, f: impl FnOnce(&mut armd::rt_core::requests::config::PublishedConfig)) {
    sup.inner().write().await.bump_motion_config_revision();
    let g = sup.hub().kin_model().owner_generation();
    sup.published_config_hub().update(|c| {
        f(c);
        c.model_generation = g;
    });
}

async fn serve(config: ArmConfig) -> (SocketAddr, Arc<ArmSupervisor>) {
    let sup = Arc::new(ArmSupervisor::new(config));
    tick(&sup).await;
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    (addr, sup)
}

async fn get(addr: SocketAddr, path: &str) -> (reqwest::StatusCode, Option<String>, serde_json::Value) {
    let res = reqwest::get(format!("http://{addr}{path}")).await.unwrap();
    let cc = res.headers().get("cache-control").map(|v| v.to_str().unwrap().to_string());
    (res.status(), cc, res.json().await.unwrap())
}

fn rev_parts(rev: &str) -> (String, u64, String) {
    let p: Vec<&str> = rev.split('-').collect();
    assert_eq!(p.len(), 3, "{rev}");
    assert_eq!(p[0].len(), 16);
    assert_eq!(p[2].len(), 8);
    (p[0].into(), p[1].parse().unwrap(), p[2].into())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn model_endpoint_serves_the_snapshot_and_its_revision() {
    let (addr, sup) = serve(ArmConfig::rebot_dm()).await;
    let (status, cc, body) = get(addr, "/api/v1/kinematics/model").await;
    assert_eq!(status, reqwest::StatusCode::OK, "{body}");
    assert_eq!(cc.as_deref(), Some("no-store"));
    assert_eq!(body["kin_abi"], 1);
    assert_eq!(body["build_id"], armd::wasm_api::jog::BUILD_ID);
    assert_eq!(body["self_test"]["ok"], true, "{body}");
    let rev = body["model_rev"].as_str().unwrap().to_string();
    let (_, gen1, sha8) = rev_parts(&rev);
    assert_eq!(gen1, 1);
    assert_eq!(&body["sha256"].as_str().unwrap()[..8], sha8);
    // the cockpit's init request is this body
    let snap: armd::jog::KinSnapshot = serde_json::from_value(body["snapshot"].clone()).unwrap();
    let m = JogModel::from_snapshot(&snap).unwrap();
    assert_eq!(m.arm_dof(), 6);
    assert_eq!(m.served_period_s(), 1.0 / 50.0);
    // capability: the self-test passed; the remaining reason is the build or the owner
    let cap = &body["wasm_jog"];
    assert_eq!(cap["model_rev"], rev.as_str());
    let reason = cap["reason"].as_str().unwrap_or("");
    assert!(!reason.starts_with("self_test"), "{cap}");
    let (_, _, schema) = get(addr, "/api/v1/observation/schema").await;
    assert_eq!(schema["ui"]["wasm_jog"], *cap);

    // the observation carries the same revision
    let (_, _, obs) = get(addr, "/api/v1/observation").await;
    let obs: ArmObservation = serde_json::from_value(obs).unwrap();
    assert_eq!(obs.model_rev.as_ref().map(|r| r.as_str().to_string()).as_deref(), Some(rev.as_str()));

    // a publication that leaves the snapshot unchanged keeps the revision
    sup.published_config_hub().update(|c| c.max_episode_s += 1.0); // published without activation
    let (_, _, body) = get(addr, "/api/v1/kinematics/model").await;
    assert_eq!(body["model_rev"], rev.as_str());

    // a committed TCP change advances the generation and the observation follows
    commit(&sup, |c| c.config.tcp_offset = [0.0, 0.0, 0.05]).await;
    let (_, _, body) = get(addr, "/api/v1/kinematics/model").await;
    let rev2 = body["model_rev"].as_str().unwrap().to_string();
    let (_, gen2, _) = rev_parts(&rev2);
    assert_eq!(gen2, 2, "{rev2}");
    assert_eq!(body["snapshot"]["tcp_offset"][2], 0.05);
    let mut deadline = 0;
    loop {
        let (_, _, obs) = get(addr, "/api/v1/observation").await;
        if obs["model_rev"] == rev2.as_str() {
            break;
        }
        deadline += 1;
        assert!(deadline < 100, "observation model_rev {} != {rev2}", obs["model_rev"]);
        tokio::time::sleep(std::time::Duration::from_millis(20)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn jog_wasm_route_serves_the_embedded_artifact_or_404() {
    let (addr, _) = serve(ArmConfig::rebot_dm()).await;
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

async fn rev_of(addr: SocketAddr) -> (u64, String, serde_json::Value) {
    let (_, _, body) = get(addr, "/api/v1/kinematics/model").await;
    let rev = body["model_rev"].as_str().map(str::to_string).unwrap_or_default();
    let gen = if rev.is_empty() { 0 } else { rev_parts(&rev).1 };
    (gen, rev, body)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn joint_zero_change_is_a_model_change() {
    let (addr, sup) = serve(ArmConfig::rebot_dm()).await;
    let (g1, _, _) = rev_of(addr).await;
    let dof = ArmConfig::rebot_dm().dof;
    commit(&sup, |c| c.joint_zero_offsets = vec![0.01; dof]).await;
    let (g2, _, body) = rev_of(addr).await;
    assert!(g2 > g1, "joint zero change kept generation {g1}");
    assert_eq!(body["snapshot"]["joint_zero_offsets"][0], 0.01);
    assert_eq!(body["self_test"]["ok"], true, "{body}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn generation_stays_monotonic_across_a_failed_build() {
    let (addr, sup) = serve(ArmConfig::rebot_dm()).await;
    let (g1, rev1, _) = rev_of(addr).await;
    let saved = sup.published_config_hub().latest().unwrap().joint_zero_offsets.clone();
    // a snapshot that cannot be built (non-finite joint zero): no model
    commit(&sup, |c| c.joint_zero_offsets = vec![f32::NAN; 7]).await;
    let res = reqwest::get(format!("http://{addr}/api/v1/kinematics/model")).await.unwrap();
    assert_eq!(res.status(), reqwest::StatusCode::SERVICE_UNAVAILABLE);
    let body: serde_json::Value = res.json().await.unwrap();
    assert!(body["wasm_jog"]["reason"].as_str().unwrap().starts_with("no_model") || body["wasm_jog"]["reason"] == "no_artifact", "{body}");
    assert!(sup.hub().kin_model().observation_rev().is_none());
    // restoring the original config issues a new generation, never the pre-failure token
    commit(&sup, |c| c.joint_zero_offsets = saved.clone()).await;
    let (g2, rev2, _) = rev_of(addr).await;
    assert!(g2 > g1, "generation reissued: {rev1} -> {rev2}");
    assert_ne!(rev1, rev2);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn concurrent_readers_never_stamp_an_older_config() {
    let (_, sup) = serve(ArmConfig::rebot_dm()).await;
    let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let mut readers = Vec::new();
    for _ in 0..3 {
        let (sup, stop) = (sup.clone(), stop.clone());
        readers.push(std::thread::spawn(move || {
            let mut last = 0;
            while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                let _ = sup.kin_model(true);
                // an exposed revision always names the owner's generation
                if let Some(rev) = sup.hub().kin_model().observation_rev() {
                    let g = rev_parts(rev.as_str()).1;
                    assert!(g >= last, "generation went back {last} -> {g}");
                    last = g;
                }
            }
        }));
    }
    for i in 0..200 {
        let z = 0.001 * f64::from(i % 50 + 1);
        commit(&sup, |c| c.config.tcp_offset = [0.0, 0.0, z]).await;
    }
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    for r in readers {
        r.join().unwrap();
    }
    // the model in force is built from the config that is the latest, at the owner's generation
    let m = sup.kin_model(true).unwrap();
    assert_eq!(m.generation, sup.hub().kin_model().owner_generation());
    let latest = sup.published_config_hub().latest().unwrap();
    assert_eq!(m.snapshot.tcp_offset, latest.config.tcp_offset);
    assert_eq!(sup.hub().kin_model().generation(), m.generation);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn model_endpoint_is_operator_only_under_pin_enforcement() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    tick(&sup).await;
    let router = create_router(sup.clone(), OperatorAuth::enforced("123456", 600));
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    let client = reqwest::Client::new();
    let res = client.get(format!("http://{addr}/api/v1/kinematics/model")).send().await.unwrap();
    assert_eq!(res.status(), reqwest::StatusCode::FORBIDDEN);
    let unlock = client.post(format!("http://{addr}/api/v1/auth/unlock")).json(&serde_json::json!({"pin": "123456", "set_cookie": false})).send().await.unwrap();
    assert_eq!(unlock.status(), 200);
    let token = unlock.json::<serde_json::Value>().await.unwrap()["token"].as_str().unwrap().to_string();
    let res = client.get(format!("http://{addr}/api/v1/kinematics/model")).bearer_auth(&token).send().await.unwrap();
    assert_eq!(res.status(), reqwest::StatusCode::OK);
    // the artifact itself is code, not calibration: public
    let res = client.get(format!("http://{addr}/api/v1/kinematics/jog.wasm")).send().await.unwrap();
    assert_ne!(res.status(), reqwest::StatusCode::FORBIDDEN);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn activation_ahead_of_publication_exposes_no_token() {
    let (addr, sup) = serve(ArmConfig::rebot_dm()).await;
    let (_, rev1, _) = rev_of(addr).await;
    assert!(!rev1.is_empty());
    // the owner activates a change; its publication is paused
    sup.inner().write().await.bump_motion_config_revision();
    let res = reqwest::get(format!("http://{addr}/api/v1/kinematics/model")).await.unwrap();
    assert_eq!(res.status(), reqwest::StatusCode::SERVICE_UNAVAILABLE);
    let body: serde_json::Value = res.json().await.unwrap();
    assert!(body["wasm_jog"]["model_rev"].is_null(), "{body}");
    assert!(sup.hub().kin_model().observation_rev().is_none());
    assert_eq!(sup.hub().kin_model().servo_model_generation(Some(&serde_json::json!(rev1))), Err("model_stale"));
    // the observation sampled after the activation carries no token
    tick(&sup).await;
    let (_, _, obs) = get(addr, "/api/v1/observation").await;
    assert!(obs["model_rev"].is_null(), "{}", obs["model_rev"]);
    // publication resumes: a new token at the owner's generation
    let g = sup.hub().kin_model().owner_generation();
    sup.published_config_hub().update(|c| c.model_generation = g);
    let (g2, rev2, _) = rev_of(addr).await;
    assert_eq!(g2, g);
    assert_ne!(rev1, rev2);
}
