#[path = "../common/mod.rs"]
mod common;

use std::net::SocketAddr;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use futures_util::StreamExt;
use serde_json::{json, Value};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;
use tokio_tungstenite::tungstenite::Message;

use armd::api::proxy::{DetectionWsUpstream, DetectorUpstream};
use armd::api::sandbox::SandboxState;
use armd::api::{create_router_calibration_with_auth, create_router_full_with_sandbox};
use armd::calibration::CalibrationDeps;
use armd::diagnostics::DiagnosticsState;
use armd::grasp::{
    self, BoxFuture, CamModel, DepthFrameInfo, Detection, DetectionFrame, DetectionSource,
    GraspDeps, ModeInfo,
};
use armd::kinematics::{self, WorkspaceViolationDetail};
use armd::model::ArmConfig;
use armd::motion::{ActionStatus, EstimateEntry};
use armd::rt_core::action_diag::{
    ActionDiagKind, ActionDiagPatch, ApproachKind, BorderKind, DiagStr, EstimateListKind,
    PostLiftKind, ShortLabel, ACTION_DIAG_STREAM_CAP,
};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::rt_core::publish::{state_channel, ReadRequirements};
use armd::rt_core::stream::StreamPushError;
use armd::{ArmSupervisor, OperatorAuth};

static VISION_TEST_LOCK: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum OwnerKind {
    Legacy,
    Executor,
}

struct RunningOwner {
    sup: Arc<ArmSupervisor>,
    addr: SocketAddr,
    _exec_handle: Option<RtExecutorHandle>,
    _legacy_ticker: Option<tokio::task::JoinHandle<()>>,
    _tmp: tempfile::TempDir,
}

impl Drop for RunningOwner {
    fn drop(&mut self) {
        if let Some(h) = self._exec_handle.take() {
            h.stop_and_join();
        }
        if let Some(t) = self._legacy_ticker.take() {
            t.abort();
        }
    }
}

async fn wait_for_service_ready(sup: &Arc<ArmSupervisor>) {
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl {
        if sup
            .read_services(ReadRequirements::default())
            .await
            .is_ok()
        {
            return;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    panic!("supervisor failed to publish initial coherent ServiceSnapshot");
}

async fn spawn_owner(
    owner: OwnerKind,
    config: ArmConfig,
    detector: DetectorUpstream,
    ws_up: Option<DetectionWsUpstream>,
    source: Arc<dyn DetectionSource>,
    auth: OperatorAuth,
    sandbox: Option<Arc<SandboxState>>,
    pre_handoff: Option<Box<dyn FnOnce(&mut armd::SupervisorInner) + Send>>,
) -> RunningOwner {
    let tmp = tempfile::tempdir().unwrap();
    let sup = Arc::new(ArmSupervisor::new(config));
    if let Some(init) = pre_handoff {
        let mut inner = sup.inner().write().await;
        init(&mut inner);
    }
    let grasp = GraspDeps {
        source,
        setup_path: Some(tmp.path().join("grasp_setup.json")),
    };
    let calib = CalibrationDeps {
        path: tmp.path().join("calibration.json"),
        backup_dir: tmp.path().join("calib_backups"),
        sessions_dir: tmp.path().join("calib_sessions"),
        setup_path: grasp.setup_path.clone(),
        upstream: detector.clone(),
        vision_timeout: Duration::from_secs(2),
    };
    let diag = DiagnosticsState::global();
    let mut router = match sandbox {
        Some(sb) => create_router_full_with_sandbox(
            sup.clone(),
            detector,
            grasp,
            diag,
            calib,
            auth,
            sb,
        ),
        None => create_router_calibration_with_auth(sup.clone(), detector, grasp, diag, calib, auth),
    };
    if let Some(w) = ws_up {
        router = router.layer(axum::Extension(w));
    }
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });

    let (exec_handle, legacy_ticker) = match owner {
        OwnerKind::Executor => {
            let h = sup
                .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                .await
                .expect("start_executor");
            wait_for_service_ready(&sup).await;
            (Some(h), None)
        }
        OwnerKind::Legacy => {
            let sup_t = sup.clone();
            let jh = tokio::spawn(async move {
                let mut tick = tokio::time::interval(Duration::from_millis(10));
                loop {
                    tick.tick().await;
                    if sup_t.executor_handle().is_some() {
                        break;
                    }
                    let mut inner = sup_t.inner().write().await;
                    let _ = inner.tick(0.01);
                }
            });
            wait_for_service_ready(&sup).await;
            (None, Some(jh))
        }
    };

    RunningOwner {
        sup,
        addr,
        _exec_handle: exec_handle,
        _legacy_ticker: legacy_ticker,
        _tmp: tmp,
    }
}

/// Minimal mock HTTP upstream echoing method + path + status for all vision/detector/camera proxy routes.
async fn spawn_mock_vision_http() -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        loop {
            let Ok((mut sock, _)) = listener.accept().await else {
                break;
            };
            tokio::spawn(async move {
                let mut raw = Vec::new();
                let mut buf = [0u8; 4096];
                while !raw.windows(4).any(|w| w == b"\r\n\r\n") {
                    let Ok(n) = sock.read(&mut buf).await else {
                        return;
                    };
                    if n == 0 {
                        return;
                    }
                    raw.extend_from_slice(&buf[..n]);
                }
                let head = String::from_utf8_lossy(&raw).to_string();
                let first = head.lines().next().unwrap_or("");
                let mut parts = first.split_whitespace();
                let method = parts.next().unwrap_or("GET");
                let path = parts.next().unwrap_or("/");
                let (ct, body): (&str, Vec<u8>) = if path.starts_with("/api/depth") {
                    ("application/octet-stream", b"RDM1test".to_vec())
                } else if path == "/snapshot.jpg" {
                    ("image/jpeg", vec![0xff, 0xd8, 0xff, 0xd9])
                } else if path == "/api/mode" {
                    (
                        "application/json",
                        serde_json::to_vec(&json!({
                            "api_version": 2,
                            "mode": "yolo",
                            "enabled": true,
                            "model_config": {"optimal": true, "missing": [], "mismatched": [], "source": "bundled"},
                            "seen_method": method
                        }))
                        .unwrap(),
                    )
                } else {
                    (
                        "application/json",
                        serde_json::to_vec(&json!({"ok": true, "method": method, "path": path}))
                            .unwrap(),
                    )
                };
                let resp = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: {ct}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    body.len()
                );
                let _ = sock.write_all(resp.as_bytes()).await;
                let _ = sock.write_all(&body).await;
            });
        }
    });
    addr
}

/// Minimal mock WS upstream emitting one JSON frame and closing cleanly.
async fn spawn_mock_detection_ws() -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        loop {
            let Ok((stream, _)) = listener.accept().await else {
                break;
            };
            tokio::spawn(async move {
                if let Ok(mut ws) = tokio_tungstenite::accept_async(stream).await {
                    use futures_util::SinkExt;
                    let _ = ws
                        .send(Message::Text(r#"{"frame_id":42,"detections":[]}"#.into()))
                        .await;
                    tokio::time::sleep(Duration::from_millis(50)).await;
                }
            });
        }
    });
    addr
}

struct DummySource;
impl DetectionSource for DummySource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(false) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn trigger_with_focus(
        &self,
        pipelines: &'static [&'static str],
        wait_ms: u64,
        _focus: Option<&grasp::MaskFocus>,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        self.trigger(pipelines, wait_ms)
    }
    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async { Ok(None) })
    }
}

async fn unlock_token(http: &reqwest::Client, addr: SocketAddr, pin: &str) -> String {
    let v: Value = http
        .post(format!("http://{addr}/api/v1/auth/unlock"))
        .json(&json!({"pin": pin, "set_cookie": false}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    v["token"].as_str().unwrap().to_string()
}

// ============================================================================
// 1. Vision / detector / camera REST proxies (dual-owner + auth + fault fence)
// ============================================================================

#[tokio::test]
async fn dual_owner_vision_detector_camera_rest_proxies_and_auth_fault_parity() {
    let http_up = spawn_mock_vision_http().await;
    let ws_up_addr = spawn_mock_detection_ws().await;
    let detector = DetectorUpstream::parse(&format!("http://{http_up}")).unwrap();
    let ws_up = DetectionWsUpstream(format!("ws://{ws_up_addr}/results"));
    let http = reqwest::Client::new();

    let mut results = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let run = spawn_owner(
            owner,
            ArmConfig::rebot_dm(),
            detector.clone(),
            Some(ws_up.clone()),
            Arc::new(DummySource),
            OperatorAuth::enforced("123456", 1800),
            None,
            None,
        )
        .await;
        let base = format!("http://{}", run.addr);
        let tok = unlock_token(&http, run.addr, "123456").await;

        // Public reads
        let r_mode_get = http.get(format!("{base}/api/v1/vision/mode")).send().await.unwrap();
        let mode_get = (r_mode_get.status().as_u16(), r_mode_get.json::<Value>().await.unwrap());
        let r_inf_get = http.get(format!("{base}/api/v1/detection/inference")).send().await.unwrap();
        let inf_get = (r_inf_get.status().as_u16(), r_inf_get.json::<Value>().await.unwrap());
        let r_lat_get = http.get(format!("{base}/api/v1/detection/latest")).send().await.unwrap();
        let lat_get = (r_lat_get.status().as_u16(), r_lat_get.json::<Value>().await.unwrap());
        let r_mf_get = http.get(format!("{base}/api/v1/detection/mask_focus")).send().await.unwrap();
        let mf_get = (r_mf_get.status().as_u16(), r_mf_get.json::<Value>().await.unwrap());
        let r_subs_get = http.get(format!("{base}/api/v1/vision/subscriptions")).send().await.unwrap();
        let subs_get = (r_subs_get.status().as_u16(), r_subs_get.json::<Value>().await.unwrap());
        // Camera snapshot hits port 8001 unless overridden; unreachable -> 502 (never 503 EXECUTOR_ROUTING_PENDING).
        let r_snap = http.get(format!("{base}/api/v1/camera/snapshot")).send().await.unwrap();
        let snap_status = r_snap.status().as_u16();
        assert_ne!(snap_status, 503, "{owner:?} camera/snapshot must not be gated");

        // Operator-gated routes: rejected without token, succeed with token.
        let depth_unauth = http.get(format!("{base}/api/v1/vision/depth")).send().await.unwrap().status().as_u16();
        assert_eq!(depth_unauth, 403, "{owner:?}");
        let r_depth = http.get(format!("{base}/api/v1/vision/depth")).bearer_auth(&tok).send().await.unwrap();
        let depth_ok = (r_depth.status().as_u16(), r_depth.bytes().await.unwrap().to_vec());

        let post_mode_unauth = http.post(format!("{base}/api/v1/vision/mode")).json(&json!({"mode":"yolo"})).send().await.unwrap().status().as_u16();
        assert_eq!(post_mode_unauth, 403, "{owner:?}");
        let r_mode_post = http.post(format!("{base}/api/v1/vision/mode")).bearer_auth(&tok).json(&json!({"mode":"yolo"})).send().await.unwrap();
        let mode_post = (r_mode_post.status().as_u16(), r_mode_post.json::<Value>().await.unwrap());

        let r_inf_post = http.post(format!("{base}/api/v1/detection/inference")).bearer_auth(&tok).json(&json!({"enabled":true})).send().await.unwrap();
        let inf_post = (r_inf_post.status().as_u16(), r_inf_post.json::<Value>().await.unwrap());

        let r_trig = http.post(format!("{base}/api/v1/detection/trigger")).bearer_auth(&tok).json(&json!({})).send().await.unwrap();
        let trig_post = (r_trig.status().as_u16(), r_trig.json::<Value>().await.unwrap());

        let r_mf_post = http.post(format!("{base}/api/v1/detection/mask_focus")).bearer_auth(&tok).json(&json!({})).send().await.unwrap();
        let mf_post = (r_mf_post.status().as_u16(), r_mf_post.json::<Value>().await.unwrap());

        let r_sub = http.post(format!("{base}/api/v1/vision/subscribe")).bearer_auth(&tok).json(&json!({"client":"c"})).send().await.unwrap();
        let sub_post = (r_sub.status().as_u16(), r_sub.json::<Value>().await.unwrap());

        let r_ka = http.post(format!("{base}/api/v1/vision/subscribe/s1/keepalive")).bearer_auth(&tok).send().await.unwrap();
        let ka_post = (r_ka.status().as_u16(), r_ka.json::<Value>().await.unwrap());

        let r_del = http.delete(format!("{base}/api/v1/vision/subscribe/s1")).bearer_auth(&tok).send().await.unwrap();
        let del_sub = (r_del.status().as_u16(), r_del.json::<Value>().await.unwrap());

        // Detection WS proxies: both `/api/v1/detection/ws` and `/results` bridge upstream frames.
        let mut ws_frames = Vec::new();
        for p in ["/api/v1/detection/ws", "/results"] {
            let (mut ws, _) = connect_async(format!("ws://{}{p}", run.addr)).await.unwrap();
            let txt = tokio::time::timeout(Duration::from_secs(2), ws.next())
                .await
                .unwrap()
                .unwrap()
                .unwrap()
                .into_text()
                .unwrap()
                .to_string();
            ws_frames.push(txt);
        }

        // Fault fence: reads remain allowed, mutating proxies return 503 INTERNAL_FAULT.
        run.sup.internal_fault_lane().latch_control_safe_hold_fence();
        let fault_read = http.get(format!("{base}/api/v1/vision/mode")).send().await.unwrap().status().as_u16();
        let fault_write_resp = http.post(format!("{base}/api/v1/vision/mode")).bearer_auth(&tok).json(&json!({})).send().await.unwrap();
        let fault_write = (
            fault_write_resp.status().as_u16(),
            fault_write_resp.json::<Value>().await.unwrap()["code"]
                .as_str()
                .map(str::to_owned),
        );

        results.push(json!({
            "mode_get": mode_get,
            "inf_get": inf_get,
            "lat_get": lat_get,
            "mf_get": mf_get,
            "subs_get": subs_get,
            "depth_ok": depth_ok,
            "mode_post": mode_post,
            "inf_post": inf_post,
            "trig_post": trig_post,
            "mf_post": mf_post,
            "sub_post": sub_post,
            "ka_post": ka_post,
            "del_sub": del_sub,
            "ws_frames": ws_frames,
            "fault_read": fault_read,
            "fault_write": fault_write,
        }));
    }

    assert_eq!(results[0], results[1], "Legacy and Executor proxy responses must be identical");
    assert_eq!(results[1]["fault_read"], 200);
    assert_eq!(results[1]["fault_write"], json!([503, "INTERNAL_FAULT"]));
}

// ============================================================================
// 2. POST /api/v1/vision/detector + mutual exclusion with depth_measure
// ============================================================================

struct ProviderGate {
    entered: tokio::sync::oneshot::Sender<()>,
    release: tokio::sync::oneshot::Receiver<()>,
}

struct SwitchProvider {
    mode: Mutex<Value>,
    set_models_gate: Mutex<Option<ProviderGate>>,
    trigger_gate: Mutex<Option<ProviderGate>>,
}

impl SwitchProvider {
    fn new() -> Arc<Self> {
        let det = "yolo11n_detection_cv181x_int8";
        let seg = "yolo11n_seg_384x640_cv181x_int8_fuse";
        let cat = json!([
            {"name": det, "kind": "detect", "ion_mb": 10.0},
            {"name": seg, "kind": "segment", "ion_mb": 12.0}
        ]);
        Arc::new(Self {
            mode: Mutex::new(json!({
                "api_version": 2,
                "mode": "yolo",
                "enabled": false,
                "per_request_pipelines": true,
                "available": {"yolo": true, "depth": true},
                "model": {"kind": "detect", "name": det},
                "models": {
                    "generation": 0,
                    "resident": {"detector": det, "depth": null},
                    "swap": {"state": "idle", "generation": 0},
                    "catalogue": cat
                }
            })),
            set_models_gate: Mutex::new(None),
            trigger_gate: Mutex::new(None),
        })
    }

    fn arm_gate(
        slot: &Mutex<Option<ProviderGate>>,
    ) -> (
        tokio::sync::oneshot::Receiver<()>,
        tokio::sync::oneshot::Sender<()>,
    ) {
        let (entered, entered_rx) = tokio::sync::oneshot::channel();
        let (release_tx, release) = tokio::sync::oneshot::channel();
        *slot.lock().unwrap() = Some(ProviderGate { entered, release });
        (entered_rx, release_tx)
    }
}

impl DetectionSource for SwitchProvider {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(false) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn trigger_with_focus(
        &self,
        pipelines: &'static [&'static str],
        wait_ms: u64,
        _focus: Option<&grasp::MaskFocus>,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        self.trigger(pipelines, wait_ms)
    }
    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async { Ok(None) })
    }
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        let v = self.mode.lock().unwrap().clone();
        Box::pin(async move { Ok(ModeInfo::parse(Some(&v))) })
    }
    fn set_models(&self, body: &Value) -> BoxFuture<'_, Result<(u16, Value), String>> {
        let gate = self.set_models_gate.lock().unwrap().take();
        let name = body["detector"].as_str().unwrap().to_string();
        Box::pin(async move {
            if let Some(gate) = gate {
                let _ = gate.entered.send(());
                let _ = gate.release.await;
            }
            let mut m = self.mode.lock().unwrap();
            let gen = m["models"]["generation"].as_u64().unwrap() + 1;
            m["models"]["generation"] = json!(gen);
            m["models"]["resident"]["detector"] = json!(name);
            Ok((202, json!({"generation": gen})))
        })
    }
    fn trigger(
        &self,
        _pipelines: &[&str],
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let gate = self.trigger_gate.lock().unwrap().take();
        Box::pin(async move {
            if let Some(gate) = gate {
                let _ = gate.entered.send(());
                let _ = gate.release.await;
            }
            Ok(Some(DetectionFrame {
                frame_id: 1,
                captured_at: Instant::now(),
                policy_captured_at: None,
                image_size_px: [640.0, 480.0],
                detections: Vec::new(),
                depth: None,
                model_generation: Some(0), instance_id: None
            }))
        })
    }
}

#[tokio::test]
async fn dual_owner_vision_detector_switch_and_measure_mutual_exclusion() {
    let _vision_guard = VISION_TEST_LOCK.lock().await;
    let http = reqwest::Client::new();
    let detector = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let mut results = Vec::new();

    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let provider = SwitchProvider::new();
        let run = spawn_owner(
            owner,
            ArmConfig::rebot_dm(),
            detector.clone(),
            None,
            provider.clone(),
            OperatorAuth::enforced("123456", 1800),
            None,
            None,
        )
        .await;
        let base = format!("http://{}", run.addr);

        let unauth = http
            .post(format!("{base}/api/v1/vision/detector"))
            .json(&json!({"kind": "segment"}))
            .send()
            .await
            .unwrap();
        assert_eq!(unauth.status().as_u16(), 403);
        let tok = unlock_token(&http, run.addr, "123456").await;

        let r1 = http
            .post(format!("{base}/api/v1/vision/detector"))
            .bearer_auth(&tok)
            .json(&json!({"kind": "segment"}))
            .send()
            .await
            .unwrap();
        let v1 = (r1.status().as_u16(), r1.json::<Value>().await.unwrap());

        let r2 = http
            .post(format!("{base}/api/v1/vision/detector"))
            .bearer_auth(&tok)
            .json(&json!({"kind": "segment"}))
            .send()
            .await
            .unwrap();
        let v2 = (r2.status().as_u16(), r2.json::<Value>().await.unwrap());

        // Mutual exclusion direction 1: switch in flight blocks depth_measure with 409 VISION_BUSY.
        let (switch_entered, switch_release) = SwitchProvider::arm_gate(&provider.set_models_gate);
        let http_bg = http.clone();
        let base_bg = base.clone();
        let tok_bg = tok.clone();
        let switch_task = tokio::spawn(async move {
            http_bg
                .post(format!("{base_bg}/api/v1/vision/detector"))
                .bearer_auth(&tok_bg)
                .json(&json!({"kind": "detect"}))
                .send()
                .await
                .unwrap()
                .status()
                .as_u16()
        });
        tokio::time::timeout(Duration::from_secs(5), switch_entered)
            .await
            .expect("switch_task did not enter set_models in time")
            .unwrap();
        let meas_during_switch = http
            .post(format!("{base}/api/v1/grasp/measure"))
            .bearer_auth(&tok)
            .json(&json!({}))
            .send()
            .await
            .unwrap();
        let mds_code = (
            meas_during_switch.status().as_u16(),
            meas_during_switch.json::<Value>().await.unwrap()["code"]
                .as_str()
                .map(str::to_owned),
        );
        let _ = switch_release.send(());
        assert_eq!(switch_task.await.unwrap(), 200);

        // Mutual exclusion direction 2: measure in flight blocks switch with 409 VISION_BUSY.
        let (measure_entered, measure_release) = SwitchProvider::arm_gate(&provider.trigger_gate);
        let http_bg2 = http.clone();
        let base_bg2 = base.clone();
        let tok_bg2 = tok.clone();
        let measure_task = tokio::spawn(async move {
            http_bg2
                .post(format!("{base_bg2}/api/v1/grasp/measure"))
                .bearer_auth(&tok_bg2)
                .json(&json!({}))
                .send()
                .await
                .unwrap()
                .status()
                .as_u16()
        });
        tokio::time::timeout(Duration::from_secs(5), measure_entered)
            .await
            .expect("measure_task did not enter trigger in time")
            .unwrap();
        let switch_during_meas = http
            .post(format!("{base}/api/v1/vision/detector"))
            .bearer_auth(&tok)
            .json(&json!({"kind": "segment"}))
            .send()
            .await
            .unwrap();
        let sdm_code = (
            switch_during_meas.status().as_u16(),
            switch_during_meas.json::<Value>().await.unwrap()["code"]
                .as_str()
                .map(str::to_owned),
        );
        let _ = measure_release.send(());
        assert_eq!(measure_task.await.unwrap(), 200);

        results.push((v1, v2, mds_code, sdm_code));
    }

    assert_eq!(results[0], results[1]);
    assert_eq!(results[1].0 .0, 200);
    assert_eq!(results[1].0 .1["changed"], json!(true));
    assert_eq!(results[1].1 .1["changed"], json!(false));
    assert_eq!(results[1].2, (409, Some("VISION_BUSY".to_string())));
    assert_eq!(results[1].3, (409, Some("VISION_BUSY".to_string())));
}

// ============================================================================
// 3. Sandbox routes + policy-use exclusion (dual-owner + executor pin tests)
// ============================================================================

#[tokio::test]
async fn dual_owner_sandbox_routes_and_policy_use_exclusion() {
    let http = reqwest::Client::new();
    let detector = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();

    let mut summaries = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let sb_dir = tempfile::tempdir().unwrap();
        let sb = Arc::new(SandboxState::new(sb_dir.path().to_path_buf()));
        let run = spawn_owner(
            owner,
            ArmConfig::rebot_dm(),
            detector.clone(),
            None,
            Arc::new(DummySource),
            OperatorAuth::enforced("123456", 1800),
            Some(sb.clone()),
            None,
        )
        .await;
        let base = format!("http://{}", run.addr);
        let tok = unlock_token(&http, run.addr, "123456").await;

        // Catalog reflects running robot identity via read_services (no SupervisorLock on executor).
        let cat: Value = http
            .get(format!("{base}/api/v1/sandbox/catalog"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let running_robot = cat["robot"].as_str().unwrap().to_string();

        // State, reset, io, telemetry, base-assets
        let st_status = http.get(format!("{base}/api/v1/sandbox/state")).send().await.unwrap().status().as_u16();
        let reset_status = http.post(format!("{base}/api/v1/sandbox/reset")).bearer_auth(&tok).json(&json!({})).send().await.unwrap().status().as_u16();
        let io_status = http.post(format!("{base}/api/v1/sandbox/io")).bearer_auth(&tok).json(&json!({})).send().await.unwrap().status().as_u16();
        let tel_status = http.post(format!("{base}/api/v1/sandbox/telemetry")).bearer_auth(&tok).json(&json!({})).send().await.unwrap().status().as_u16();

        // Upload a policy pack, fetch metadata & file, activate mode=none.
        let policy_json = json!({
            "format": "rebot-onnx-policy/v1",
            "id": "pol_dual_1",
            "name": "Dual Test Policy",
            "robot": "b601dm",
            "action_dim": 7,
            "inputs": {},
            "outputs": {},
            "model_file": "model.onnx"
        });
        let up_resp = http
            .post(format!("{base}/api/v1/sandbox/policies"))
            .bearer_auth(&tok)
            .json(&json!({
                "id": "pol_dual_1",
                "policy_json": policy_json,
                "model_onnx_base64": "cG9saWN5"
            }))
            .send()
            .await
            .unwrap();
        let up_status = up_resp.status().as_u16();
        let get_pol_status = http.get(format!("{base}/api/v1/sandbox/policies/pol_dual_1")).send().await.unwrap().status().as_u16();
        let get_pol_file_status = http.get(format!("{base}/api/v1/sandbox/policies/pol_dual_1/files/model.onnx")).send().await.unwrap().status().as_u16();

        let act_status = http
            .post(format!("{base}/api/v1/sandbox/activate"))
            .bearer_auth(&tok)
            .json(&json!({"mode": "none", "policy": "pol_dual_1"}))
            .send()
            .await
            .unwrap()
            .status()
            .as_u16();

        // Deleting active sandbox policy -> 409 POLICY_IN_USE.
        let del_active = http
            .delete(format!("{base}/api/v1/sandbox/policies/pol_dual_1"))
            .bearer_auth(&tok)
            .send()
            .await
            .unwrap();
        let del_active_res = (
            del_active.status().as_u16(),
            del_active.json::<Value>().await.unwrap()["code"].as_str().map(str::to_owned),
        );

        // Deactivate policy pack.
        let deact = http
            .post(format!("{base}/api/v1/sandbox/activate"))
            .bearer_auth(&tok)
            .json(&json!({"mode": "none", "policy": null}))
            .send()
            .await
            .unwrap();
        assert_eq!(deact.status().as_u16(), 200);

        // On Executor, exercise the PolicyPackUseGate load pin + atomic transition to active run pin:
        // - deleting while loading MUST fail with 409 POLICY_IN_USE (blocks any pack, matching legacy
        //   `policy_loading`);
        // - deleting the active running pack MUST fail with 409 POLICY_IN_USE, while deleting an
        //   UNRELATED inactive pack (`pol_unrelated_2`) MUST succeed with 200 (exact Legacy parity);
        // - once the runner drops its guard, deleting `pol_dual_1` succeeds.
        if owner == OwnerKind::Executor {
            let unrelated_up = http
                .post(format!("{base}/api/v1/sandbox/policies"))
                .bearer_auth(&tok)
                .json(&json!({
                    "id": "pol_unrelated_2",
                    "policy_json": {
                        "format": "rebot-onnx-policy/v1",
                        "id": "pol_unrelated_2",
                        "name": "Unrelated Policy",
                        "robot": "b601dm",
                        "action_dim": 7,
                        "inputs": {},
                        "outputs": {},
                        "model_file": "model.onnx"
                    },
                    "model_onnx_base64": "cG9saWN5"
                }))
                .send()
                .await
                .unwrap();
            assert_eq!(unrelated_up.status().as_u16(), 200);

            let load_guard = sb.try_begin_policy_load("pol_dual_1").expect("pin load");
            let del_loading = http
                .delete(format!("{base}/api/v1/sandbox/policies/pol_dual_1"))
                .bearer_auth(&tok)
                .send()
                .await
                .unwrap();
            assert_eq!(del_loading.status().as_u16(), 409);
            assert_eq!(del_loading.json::<Value>().await.unwrap()["code"], "POLICY_IN_USE");

            // Atomic transition load -> active run closes the 1-tick StateHub publication gap.
            let run_guard = load_guard.into_active_run();
            let del_running = http
                .delete(format!("{base}/api/v1/sandbox/policies/pol_dual_1"))
                .bearer_auth(&tok)
                .send()
                .await
                .unwrap();
            assert_eq!(del_running.status().as_u16(), 409);
            assert_eq!(del_running.json::<Value>().await.unwrap()["code"], "POLICY_IN_USE");

            // Unrelated inactive pack B MUST remain deletable while pack A runs (Legacy parity).
            let del_unrelated = http
                .delete(format!("{base}/api/v1/sandbox/policies/pol_unrelated_2"))
                .bearer_auth(&tok)
                .send()
                .await
                .unwrap();
            assert_eq!(del_unrelated.status().as_u16(), 200);
            assert_eq!(del_unrelated.json::<Value>().await.unwrap()["deleted"], json!(true));
            drop(run_guard);
        }

        // Now delete succeeds identically on both owners.
        let del_ok = http
            .delete(format!("{base}/api/v1/sandbox/policies/pol_dual_1"))
            .bearer_auth(&tok)
            .send()
            .await
            .unwrap();
        let del_ok_res = (del_ok.status().as_u16(), del_ok.json::<Value>().await.unwrap());

        // Bundle read works on both owners.
        let bundle_status = http.get(format!("{base}/api/v1/sandbox/bundle")).send().await.unwrap().status().as_u16();
        assert_ne!(bundle_status, 503, "{owner:?} bundle must not be gated");

        summaries.push((
            running_robot,
            st_status,
            reset_status,
            io_status,
            tel_status,
            up_status,
            get_pol_status,
            get_pol_file_status,
            act_status,
            del_active_res,
            del_ok_res,
            bundle_status,
        ));
    }

    assert_eq!(summaries[0], summaries[1]);
    assert_eq!(summaries[1].0, "b601dm");
    assert_eq!(summaries[1].9, (409, Some("POLICY_IN_USE".to_string())));
    assert_eq!(summaries[1].10 .0, 200);
    assert_eq!(summaries[1].10 .1["deleted"], json!(true));
}

// ============================================================================
// 4. Calibration sessions + hover reads (dual-owner + pre-handoff job seeding)
// ============================================================================

#[tokio::test]
async fn dual_owner_calibration_sessions_and_hover_reads_with_handoff() {
    let http = reqwest::Client::new();
    let detector = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let mut results = Vec::new();

    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let seed_job: armd::calib_hover::HoverJob = serde_json::from_value(json!({
            "id": "pre-handoff-job-1",
            "state": "done",
            "code": null,
            "message": null,
            "created_at": "2026-11-26T00:00:00.000Z",
            "updated_at": "2026-11-26T00:00:01.000Z",
            "candidate_fingerprint": "fp-test",
            "params": {
                "approach_speed_mps": 0.1,
                "descent_speed_mps": 0.05,
                "settle_s": 0.2,
                "frames": 3,
                "discard": 1
            },
            "points": [],
            "runs": 1,
            "end": null,
            "action_id": null
        }))
        .unwrap();
        let run = spawn_owner(
            owner,
            ArmConfig::rebot_dm(),
            detector.clone(),
            None,
            Arc::new(DummySource),
            OperatorAuth::enforced("123456", 1800),
            None,
            Some(Box::new(move |inner| {
                inner.hover_jobs.push(seed_job);
            })),
        )
        .await;
        let base = format!("http://{}", run.addr);
        let tok = unlock_token(&http, run.addr, "123456").await;

        // Calibration sessions CRUD: GET public, POST/DELETE operator-gated.
        let unauth_post = http
            .post(format!("{base}/api/v1/calibration/sessions"))
            .json(&json!({"kind": "camera", "views": []}))
            .send()
            .await
            .unwrap()
            .status()
            .as_u16();
        assert_eq!(unauth_post, 403);

        let created: Value = http
            .post(format!("{base}/api/v1/calibration/sessions"))
            .bearer_auth(&tok)
            .json(&json!({"id": "sess_dual_1", "kind": "camera", "views": [{"q": [0.0]}]}))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(created["id"], "sess_dual_1");

        let list: Value = http
            .get(format!("{base}/api/v1/calibration/sessions"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(list["sessions"].as_array().unwrap().len(), 1);

        let fetched: Value = http
            .get(format!("{base}/api/v1/calibration/sessions/sess_dual_1"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(fetched["kind"], "camera");

        let deleted: Value = http
            .delete(format!("{base}/api/v1/calibration/sessions/sess_dual_1"))
            .bearer_auth(&tok)
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(deleted, json!({"deleted": "sess_dual_1"}));

        // Calibration hover reads: pre-handoff job is visible on both Legacy and Executor,
        // and `arm` fields match exactly (including lease_held flip after acquiring a WS lease).
        let hover_no_lease: Value = http
            .get(format!("{base}/api/v1/calibration/hover"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let mut arm_no_lease = hover_no_lease["arm"].clone();
        arm_no_lease.as_object_mut().unwrap().remove("at");

        let (_ws, _gen) = common::controller(run.addr).await;
        tokio::time::sleep(Duration::from_millis(25)).await;
        let hover_job_lease: Value = http
            .get(format!("{base}/api/v1/calibration/hover/pre-handoff-job-1"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let mut arm_with_lease = hover_job_lease["arm"].clone();
        arm_with_lease.as_object_mut().unwrap().remove("at");

        // On Executor: verify an executor-side hover job update survives handback to Legacy AND a
        // second handoff back to Executor without disappearing or reverting.
        if owner == OwnerKind::Executor {
            drop(_ws);
            tokio::time::sleep(Duration::from_millis(25)).await;
            let exec_job: armd::calib_hover::HoverJob = serde_json::from_value(json!({
                "id": "exec-hover-job-2",
                "state": "done",
                "code": null,
                "message": null,
                "created_at": "2026-11-26T00:01:00.000Z",
                "updated_at": "2026-11-26T00:01:05.000Z",
                "candidate_fingerprint": "fp-exec",
                "params": {
                    "approach_speed_mps": 0.1,
                    "descent_speed_mps": 0.05,
                    "settle_s": 0.2,
                    "frames": 3,
                    "discard": 1
                },
                "points": [],
                "runs": 1,
                "end": null,
                "action_id": null
            }))
            .unwrap();
            run.sup.put_hover_job(exec_job).await;
            run.sup
                .handback_to_legacy(Duration::from_secs(2))
                .await
                .expect("handback to legacy");
            let legacy_after: Value = http
                .get(format!("{base}/api/v1/calibration/hover"))
                .send()
                .await
                .unwrap()
                .json()
                .await
                .unwrap();
            let ids_leg: Vec<&str> = legacy_after["jobs"]
                .as_array()
                .unwrap()
                .iter()
                .filter_map(|j| j["id"].as_str())
                .collect();
            assert!(ids_leg.contains(&"pre-handoff-job-1"), "{ids_leg:?}");
            assert!(ids_leg.contains(&"exec-hover-job-2"), "{ids_leg:?}");

            // Second handoff back to Executor preserves both jobs.
            let h2 = run
                .sup
                .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                .await
                .expect("second start_executor");
            wait_for_service_ready(&run.sup).await;
            let exec_after: Value = http
                .get(format!("{base}/api/v1/calibration/hover"))
                .send()
                .await
                .unwrap()
                .json()
                .await
                .unwrap();
            let ids_exec: Vec<&str> = exec_after["jobs"]
                .as_array()
                .unwrap()
                .iter()
                .filter_map(|j| j["id"].as_str())
                .collect();
            assert!(ids_exec.contains(&"pre-handoff-job-1"), "{ids_exec:?}");
            assert!(ids_exec.contains(&"exec-hover-job-2"), "{ids_exec:?}");
            h2.stop_and_join();
        }

        results.push((
            hover_no_lease["jobs"].clone(),
            arm_no_lease,
            hover_job_lease["id"].clone(),
            arm_with_lease,
        ));
    }

    assert_eq!(results[0], results[1]);
    assert_eq!(results[1].1["lease_held"], json!(false));
    assert_eq!(results[1].1["watchdog_park"], json!(false));
    assert_eq!(results[1].2, json!("pre-handoff-job-1"));
    assert_eq!(results[1].3["lease_held"], json!(true));
}

// ============================================================================
// 5. Single-view measure (REST + WS) via read_services (dual-owner)
// ============================================================================

struct SyntheticMeasureSource {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    trigger_delay_ms: AtomicU64,
}

impl DetectionSource for SyntheticMeasureSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(false) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn trigger_with_focus(
        &self,
        pipelines: &'static [&'static str],
        wait_ms: u64,
        _focus: Option<&grasp::MaskFocus>,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        self.trigger(pipelines, wait_ms)
    }
    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async { Ok(None) })
    }
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn trigger(
        &self,
        _pipelines: &[&str],
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let delay = self.trigger_delay_ms.load(Ordering::SeqCst);
        let sup = self.sup.clone();
        let cam = self.cam.clone();
        Box::pin(async move {
            if delay > 0 {
                tokio::time::sleep(Duration::from_millis(delay)).await;
            }
            let svc = sup
                .read_services(ReadRequirements::identity())
                .await
                .map_err(|e| format!("{e}"))?;
            let env = sup.hub().prep_env().unwrap();
            let pose = env
                .config
                .arm_model
                .fk_f32(&svc.snapshot.rt.commanded_positions)
                .unwrap();
            let mut table_samples = Vec::new();
            for row in 0..4 {
                for col in 0..4 {
                    let u_n = 0.15 + 0.2 * col as f64;
                    let v_n = 0.2 + 0.2 * row as f64;
                    let px = cam.to_px([u_n, v_n]);
                    if let Some(p) = cam.plane_point(&pose, px, 0.0) {
                        let o = cam.origin(&pose);
                        let r = cam.rotation(&pose);
                        let z_cam = kinematics::dot(&kinematics::sub(&p, &o), &kinematics::column(&r, 2));
                        if z_cam > 0.05 {
                            table_samples.push([u_n, v_n, 1.0 / z_cam]);
                        }
                    }
                }
            }
            let det = Detection {
                label: "cup".into(),
                score: 0.92,
                raw_score_valid: true,
                box_norm: [0.45, 0.45, 0.55, 0.55],
                angle_deg: Some(0.0),
                angle_conf: Some(0.9),
                grasp_width_px: Some(36.0),
                mask_focus: false,
                disp_fg: Some(1.0 / 0.25),
                disp_bg: Some(1.0 / 0.30),
                depth_conf: Some(0.95),
                length_px: Some(50.0),
                jaw_clear: Some(true),
                depth_angle_deg: None,
                depth_angle_conf: None,
                depth_width_px: None,
                contour_norm: None,
            };
            Ok(Some(DetectionFrame {
                frame_id: 7,
                captured_at: Instant::now(),
                policy_captured_at: None,
                image_size_px: cam.size,
                detections: vec![det],
                depth: Some(DepthFrameInfo {
                    metric_model: true,
                    table_samples,
                }),
                model_generation: Some(1), instance_id: None
            }))
        })
    }
}
