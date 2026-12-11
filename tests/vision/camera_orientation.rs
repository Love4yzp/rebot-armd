//! Camera image orientation (`/api/v1/vision/orientation`) against a fake rebot-vision: camera
//! generations, restart budget, camera.conf commits, admission and refusals.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::{json, Value};

use armd::camera_orientation::{self as co, BoxFut, Service, Settings, VisionPort};
use armd::grasp::{BoxFuture, DetectionFrame, DetectionSource, GraspDeps, ModeInfo};
use armd::model::ArmConfig;
use armd::{ArmSupervisor, OperatorAuth};

static SERIAL: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

struct FakeState {
    instance: u64,
    latched: Option<&'static str>,
    frame_seq: u64,
    /// frames arrive (frame_seq advances on every status read)
    frames: bool,
    unreachable: bool,
    /// a restart starts a new process that latches camera.conf as it is then
    healthy: bool,
    /// an older rebot-vision: no camera_orientation in its status
    old: bool,
    /// a new rebot-vision before its first frame: the key is there, effective null (real wire)
    prelatch: bool,
    hold: bool,
    restart_delay: Duration,
    restarts: u32,
}

struct FakeVision {
    conf: PathBuf,
    st: Mutex<FakeState>,
    release: tokio::sync::Semaphore,
}

impl FakeVision {
    fn new(conf: &Path) -> Arc<Self> {
        let latched = Some(co::conf::load(conf).unwrap().0.effective().name());
        Arc::new(Self {
            conf: conf.to_path_buf(),
            st: Mutex::new(FakeState { instance: 1, latched, frame_seq: 10, frames: true, unreachable: false, healthy: true,
                old: false, prelatch: false, hold: false, restart_delay: Duration::ZERO, restarts: 0 }),
            release: tokio::sync::Semaphore::new(0),
        })
    }
    fn set(&self, f: impl FnOnce(&mut FakeState)) { f(&mut self.st.lock().unwrap()) }
    fn restarts(&self) -> u32 { self.st.lock().unwrap().restarts }
}

impl VisionPort for FakeVision {
    fn status(&self) -> BoxFut<'_, Result<Value, String>> {
        let mut st = self.st.lock().unwrap();
        if st.frames { st.frame_seq += 1; }
        let r = if st.unreachable {
            Err("connection refused".to_string())
        } else if st.prelatch {
            Ok(json!({"instance_id": format!("i{}", st.instance),
                "camera_orientation": {"mirror": 0, "flip": 0, "effective": null, "frame_seq": 0}}))
        } else if st.old {
            Ok(json!({"instance_id": format!("i{}", st.instance), "measured": {"input_fps": 30.0}}))
        } else {
            Ok(json!({"instance_id": format!("i{}", st.instance),
                "camera_orientation": {"effective": st.latched, "frame_seq": st.frame_seq}}))
        };
        Box::pin(async move { r })
    }
    fn restart(&self, budget: Duration) -> BoxFut<'_, Result<(), String>> {
        Box::pin(async move {
            let (hold, delay) = {
                let mut st = self.st.lock().unwrap();
                st.restarts += 1;
                (st.hold, st.restart_delay)
            };
            if hold { self.release.acquire().await.unwrap().forget(); }
            tokio::time::sleep(delay.min(budget)).await;
            let mut st = self.st.lock().unwrap();
            if st.healthy {
                st.instance += 1;
                st.frame_seq = 0;
                st.latched = Some(co::conf::load(&self.conf).unwrap().0.effective().name());
            }
            Ok(())
        })
    }
}

struct NoDetector;

impl DetectionSource for NoDetector {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(false) }) }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> { Box::pin(async { Ok(None) }) }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> { Box::pin(async { Ok(ModeInfo::parse(None)) }) }
}

struct Rig {
    addr: std::net::SocketAddr,
    conf: PathBuf,
    vision: Arc<FakeVision>,
    svc: Arc<Service>,
    _dir: tempfile::TempDir,
}

fn slow_sync(dir: &Path) -> std::io::Result<()> {
    std::thread::sleep(Duration::from_millis(300));
    co::conf::sync_dir(dir)
}

fn failing_sync(_dir: &Path) -> std::io::Result<()> { Err(std::io::Error::other("EIO (test)")) }

async fn rig_with(initial: Option<&str>, auth: OperatorAuth, tune: impl FnOnce(&mut Settings)) -> Rig {
    rig_sup(Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm())), initial, auth, tune).await
}

async fn rig_sup(sup: Arc<ArmSupervisor>, initial: Option<&str>, auth: OperatorAuth, tune: impl FnOnce(&mut Settings)) -> Rig {
    let dir = tempfile::tempdir().unwrap();
    let conf = dir.path().join("camera.conf");
    if let Some(text) = initial { std::fs::write(&conf, text).unwrap(); }
    let vision = FakeVision::new(&conf);
    let mut settings = Settings { conf_path: conf.clone(), restart_timeout: Duration::from_millis(600), poll: Duration::from_millis(10), ..Settings::default() };
    tune(&mut settings);
    let svc = Service::new(settings, vision.clone());
    co::install(svc.clone());
    let deps = GraspDeps { source: Arc::new(NoDetector), setup_path: None };
    let router = armd::api::create_router_with(sup, armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(), deps, auth);
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });
    Rig { addr, conf, vision, svc, _dir: dir }
}

async fn rig(initial: Option<&str>, auth: OperatorAuth) -> Rig {
    let r = rig_with(initial, auth, |_| {}).await;
    r.settle().await;
    r
}

impl Rig {
    async fn post(&self, path: &str, body: Option<Value>, token: Option<&str>) -> (u16, Value) {
        let mut req = reqwest::Client::new().post(format!("http://{}{path}", self.addr));
        if let Some(b) = body { req = req.json(&b); }
        if let Some(t) = token { req = req.bearer_auth(t); }
        let r = req.send().await.unwrap();
        (r.status().as_u16(), r.json().await.unwrap_or(Value::Null))
    }
    async fn set(&self, rotation: Value) -> (u16, Value) {
        self.post("/api/v1/vision/orientation", Some(json!({"rotation": rotation})), None).await
    }
    async fn get(&self) -> Value {
        reqwest::get(format!("http://{}/api/v1/vision/orientation", self.addr)).await.unwrap().json().await.unwrap()
    }
    /// Background monitor steps until the gate is ready.
    async fn settle(&self) -> Value {
        for _ in 0..50 {
            self.svc.monitor_once().await;
            let v = self.get().await;
            if v["state"] == "ready" { return v; }
        }
        panic!("never ready: {}", self.get().await);
    }
    async fn until_state(&self, state: &str) -> Value {
        for _ in 0..300 {
            let v = self.get().await;
            if v["state"] == state { return v; }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        panic!("state never became {state}: {}", self.get().await);
    }
    fn text(&self) -> String { std::fs::read_to_string(&self.conf).unwrap_or_default() }
}

fn code(e: armd::supervisor::ArmError) -> String {
    match e {
        armd::supervisor::ArmError::Detailed { code, .. } | armd::supervisor::ArmError::Rejected { code, .. } => code,
        other => format!("{other:?}"),
    }
}

#[tokio::test]
async fn post_needs_the_operator_and_a_valid_body_and_get_does_not() {
    let _s = SERIAL.lock().await;
    let auth = OperatorAuth::enforced("123456", 1800);
    let (token, _) = auth.unlock("123456").unwrap();
    let r = rig(Some("KEEP=1\n"), auth).await;
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str()), (403, Some("OPERATOR_REQUIRED")), "{v}");
    let (s, v) = r.post("/api/v1/vision/orientation/restart", None, None).await;
    assert_eq!((s, v["code"].as_str()), (403, Some("OPERATOR_REQUIRED")), "{v}");
    // retire_calibration is not a POST field (amendment 9: retire is its own WS command)
    for body in [json!({"rotation": 90}), json!({"rotation": "180"}), json!({"rotation": 180, "mirror": 1}), json!([180]),
        json!({"rotation": 180, "retire_calibration": true})] {
        let (s, v) = r.post("/api/v1/vision/orientation", Some(body.clone()), Some(&token)).await;
        assert_eq!((s, v["code"].as_str()), (400, Some("INVALID_CAMERA_ORIENTATION")), "{body} {v}");
    }
    assert_eq!(r.text(), "KEEP=1\n");
    let resp = reqwest::get(format!("http://{}/api/v1/vision/orientation", r.addr)).await.unwrap();
    assert!(resp.headers().contains_key("date"), "GET carries a Date header");
    let g: Value = resp.json().await.unwrap();
    assert_eq!((g["effective"].as_str(), g["applied"].as_str(), g["state"].as_str()), (Some("deg0"), Some("deg0"), Some("ready")));
    assert_eq!((g["generation"]["instance_id"].as_str(), g["deadline_ms"].clone()), (Some("i1"), Value::Null));
    let (s, v) = r.post("/api/v1/vision/orientation", Some(json!({"rotation": 180})), Some(&token)).await;
    assert_eq!((s, v["state"].as_str()), (202, Some("restarting")), "{v}");
    assert!(v["deadline_ms"].as_u64().is_some(), "{v}");
    r.until_state("ready").await;
    let schema: Value = reqwest::get(format!("http://{}/api/v1/observation/schema", r.addr)).await.unwrap().json().await.unwrap();
    assert_eq!(schema["capabilities"]["camera_orientation"]["version"], 1);
}

#[tokio::test]
async fn file_content_alone_never_opens_the_gate() {
    let _s = SERIAL.lock().await;
    let r = rig_with(Some("CAM_ROTATION=0\n"), OperatorAuth::disabled(), |_| {}).await;
    // started, no vision report yet: closed
    assert_eq!(r.get().await["state"], "restarting");
    assert_eq!(code(co::view().map(|_| ()).unwrap_err()), "VISION_UNAVAILABLE");
    // a report without frames advancing since armd first saw the instance: still closed
    r.vision.set(|s| s.frames = false);
    r.svc.monitor_once().await;
    r.svc.monitor_once().await;
    assert_eq!(r.get().await["state"], "restarting");
    r.vision.set(|s| s.frames = true);
    r.settle().await;
    assert!(co::view().map(|_| ()).is_ok());
}

#[tokio::test]
async fn a_new_instance_with_zero_frames_is_not_ready() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    r.vision.set(|s| s.frames = false);
    let t0 = Instant::now();
    assert_eq!(r.set(json!(180)).await.0, 202);
    let g = r.until_state("failed").await;
    assert_eq!((g["code"].as_str(), g["applied"].clone()), (Some("VISION_RESTART_TIMEOUT"), Value::Null));
    assert!(t0.elapsed() < Duration::from_millis(1500), "one budget: {:?}", t0.elapsed());
    assert_eq!(code(co::view().map(|_| ()).unwrap_err()), "VISION_UNAVAILABLE");
    // frames arrive later: the monitor sees the generation and opens the gate
    r.vision.set(|s| s.frames = true);
    let g = r.settle().await;
    assert_eq!(g["applied"].as_str(), Some("deg180"));
}

#[tokio::test]
async fn one_restart_budget_covers_both_attempts() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    r.vision.set(|s| { s.healthy = false; s.restart_delay = Duration::from_millis(400); });
    let t0 = Instant::now();
    assert_eq!(r.set(json!(180)).await.0, 202);
    let g = r.until_state("failed").await;
    let took = t0.elapsed();
    assert_eq!(g["code"].as_str(), Some("VISION_RESTART_TIMEOUT"));
    assert!(took < Duration::from_millis(900), "budget 600 ms for both attempts, took {took:?}");
    assert!(r.vision.restarts() <= 2);
    r.vision.set(|s| { s.healthy = true; s.restart_delay = Duration::ZERO; });
    let (s, v) = r.post("/api/v1/vision/orientation/restart", None, None).await;
    assert_eq!((s, v["state"].as_str()), (202, Some("restarting")), "{v}");
    assert_eq!(r.until_state("ready").await["applied"].as_str(), Some("deg180"));
}

#[tokio::test]
async fn apply_restarts_vision_and_refuses_camera_work_and_stale_plans_meanwhile() {
    let _s = SERIAL.lock().await;
    let r = rig(Some("# console\nCAM_MIRROR=0\nFOO=1\n"), OperatorAuth::disabled()).await;
    let rev0 = r.get().await["revision"].as_u64().unwrap();
    let planned_at = co::view().unwrap();
    let old_instance = r.get().await["generation"]["instance_id"].as_str().unwrap().to_string();
    r.vision.set(|s| s.hold = true);
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["state"].as_str(), v["revision"].as_u64()), (202, Some("restarting"), Some(rev0 + 1)), "{v}");
    assert_eq!(r.text(), "# console\nFOO=1\nCAM_MIRROR=0\nCAM_FLIP=0\nCAM_ROTATION=180\n");
    let g = r.get().await;
    assert_eq!((g["state"].as_str(), g["applied"].clone(), g["source"].as_str()), (Some("restarting"), Value::Null, Some("armd")));
    assert_eq!(code(armd::vision_detector::try_begin_vision_action().err().unwrap()), "VISION_UNAVAILABLE");
    assert_eq!(code(armd::vision_detector::try_begin_measure().err().unwrap()), "VISION_UNAVAILABLE");
    assert_eq!(r.set(json!(0)).await.1["code"], "CAMERA_ORIENTATION_BUSY");
    r.vision.release.add_permits(1);
    let g = r.until_state("ready").await;
    assert_eq!(g["applied"].as_str(), Some("deg180"));
    assert_eq!(co::view().unwrap().rotation_deg, 180);
    // a plan made before the restart, or a box from the old instance, is refused
    assert_eq!(code(planned_at.still_current().unwrap_err()), "CAMERA_GENERATION_CHANGED");
    assert_eq!(code(co::bind_request(&json!({"generation": {"instance_id": old_instance}})).unwrap_err()), "CAMERA_GENERATION_CHANGED");
    assert!(co::bind_request(&json!({"generation": {"instance_id": g["generation"]["instance_id"]}})).is_ok());
    // an image box always names the generation of its frame (fix5 C)
    assert_eq!(code(co::bind_request(&json!({"box_norm": [0.4, 0.4, 0.6, 0.6]})).unwrap_err()), "CAMERA_GENERATION_REQUIRED");
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["state"].as_str()), (200, Some("ready")), "{v}");
}

#[tokio::test]
async fn busy_and_write_failures_change_nothing_and_dead_vision_can_still_be_fixed() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    {
        let _grasp = armd::vision_detector::try_begin_vision_action().unwrap();
        let (s, v) = r.set(json!(180)).await;
        assert_eq!((s, v["code"].as_str(), v["action_kind"].as_str()), (409, Some("MOTION_BUSY"), Some("grasp")), "{v}");
        assert!(v["message_zh"].as_str().is_some_and(|m| m.contains("抓取")), "{v}");
    }
    {
        let _measure = armd::vision_detector::try_begin_measure().unwrap();
        let (s, v) = r.set(json!(180)).await;
        assert_eq!((s, v["code"].as_str(), v["action_kind"].as_str()), (409, Some("MOTION_BUSY"), Some("measure")), "{v}");
    }
    assert!(!r.conf.exists());
    let rev = r.get().await["revision"].clone();
    std::fs::create_dir(&r.conf).unwrap();
    std::fs::write(r.conf.join("x"), "1").unwrap();
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str()), (500, Some("CAMERA_CONFIG_WRITE_FAILED")), "{v}");
    assert_eq!(r.get().await["revision"], rev);
    std::fs::remove_dir_all(&r.conf).unwrap();
    // vision is down: "Back to 0°" still writes and restarts it
    r.vision.set(|s| s.unreachable = true);
    let (s, _) = r.set(json!(180)).await;
    assert_eq!(s, 202);
    r.vision.set(|s| s.unreachable = false);
    assert_eq!(r.until_state("ready").await["applied"].as_str(), Some("deg180"));
}

#[tokio::test]
async fn a_failed_directory_sync_after_rename_is_reported_as_committed() {
    let _s = SERIAL.lock().await;
    let r = rig_with(None, OperatorAuth::disabled(), |s| s.dir_sync = failing_sync).await;
    r.settle().await;
    let rev = r.get().await["revision"].as_u64().unwrap();
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str(), v["revision"].as_u64(), v["state"].as_str()),
        (500, Some("CAMERA_CONFIG_DURABILITY_UNKNOWN"), Some(rev + 1), Some("restarting")), "{v}");
    assert_eq!(co::conf::parse(r.text().as_bytes()), co::conf::Bits::canonical(180), "on disk");
    let g = r.until_state("ready").await;
    assert_eq!((g["effective"].as_str(), g["applied"].as_str()), (Some("deg180"), Some("deg180")));
}

#[tokio::test]
async fn a_slow_commit_and_a_concurrent_rescan_count_one_armd_revision() {
    let _s = SERIAL.lock().await;
    let r = rig_with(Some("CAM_ROTATION=0\n"), OperatorAuth::disabled(), |s| s.dir_sync = slow_sync).await;
    r.settle().await;
    let rev = r.get().await["revision"].as_u64().unwrap();
    let svc = r.svc.clone();
    let apply = tokio::spawn({ let r_addr = r.addr; async move {
        reqwest::Client::new().post(format!("http://{r_addr}/api/v1/vision/orientation")).json(&json!({"rotation": 180})).send().await.unwrap().status().as_u16()
    }});
    tokio::time::sleep(Duration::from_millis(100)).await; // inside the slow directory sync
    let changed = tokio::task::spawn_blocking(move || svc.rescan()).await.unwrap();
    assert!(!changed, "the rescan waited for the commit and recognised armd's own content");
    assert_eq!(apply.await.unwrap(), 202);
    let g = r.until_state("ready").await;
    assert_eq!((g["revision"].as_u64(), g["source"].as_str()), (Some(rev + 1), Some("armd")));
}

#[tokio::test]
async fn external_edits_close_the_gate_supersede_an_apply_and_mirror_refuses() {
    let _s = SERIAL.lock().await;
    let r = rig(Some("CAM_ROTATION=0\n"), OperatorAuth::disabled()).await;
    let rev0 = r.get().await["revision"].as_u64().unwrap();
    // an edit with the same orientation is still a new revision and closes the gate
    std::fs::write(&r.conf, "# touched\nCAM_ROTATION=0\n").unwrap();
    let g = r.get().await;
    assert_eq!((g["revision"].as_u64(), g["state"].as_str(), g["source"].as_str()), (Some(rev0 + 1), Some("restarting"), Some("external")));
    assert_eq!(code(co::view().map(|_| ()).unwrap_err()), "VISION_UNAVAILABLE");
    // an apply overtaken by an external edit during the restart: restarts once more for it
    r.vision.set(|s| s.hold = true);
    assert_eq!(r.set(json!(180)).await.0, 202);
    std::fs::write(&r.conf, "CAM_MIRROR=1\nCAM_FLIP=1\nCAM_ROTATION=180\n").unwrap(); // = deg0
    let g = r.get().await;
    assert_eq!((g["revision"].as_u64(), g["effective"].as_str()), (Some(rev0 + 3), Some("deg0")));
    r.vision.set(|s| s.hold = false);
    r.vision.release.add_permits(1);
    let g = r.until_state("ready").await;
    assert_eq!((g["applied"].as_str(), g["revision"].as_u64()), (Some("deg0"), Some(rev0 + 3)));
    // mirror-only set elsewhere: refused with the orientation named
    std::fs::write(&r.conf, "CAM_MIRROR=1\n").unwrap();
    assert_eq!(r.get().await["effective"].as_str(), Some("mirrored"));
    match co::view().map(|_| ()).unwrap_err() {
        armd::supervisor::ArmError::Detailed { code, details, .. } => {
            assert_eq!(code, "CAMERA_ORIENTATION_UNSUPPORTED");
            assert_eq!(details["effective"], "mirrored");
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(r.set(json!(0)).await.0, 202);
    let g = r.until_state("ready").await;
    assert_eq!((g["effective"].as_str(), g["applied"].as_str()), (Some("deg0"), Some("deg0")));
}

#[tokio::test]
async fn an_older_rebot_vision_is_usable_at_0_only() {
    let _s = SERIAL.lock().await;
    let r = rig_with(Some("CAM_ROTATION=180\n"), OperatorAuth::disabled(), |_| {}).await;
    r.vision.set(|s| s.old = true);
    r.svc.monitor_once().await;
    let g = r.get().await;
    assert_eq!((g["state"].as_str(), g["code"].as_str()), (Some("failed"), Some("VISION_TOO_OLD")));
    std::fs::write(&r.conf, "CAM_ROTATION=0\n").unwrap();
    r.get().await;
    r.vision.set(|s| s.instance += 1);
    let g = r.settle().await;
    assert_eq!((g["applied"].as_str(), g["code"].as_str()), (Some("deg0"), Some("VISION_TOO_OLD")));
}

#[test]
fn the_restart_command_runs_without_operator_credentials() {
    let dir = tempfile::tempdir().unwrap();
    let out = dir.path().join("env.txt");
    let script = dir.path().join("restart.sh");
    std::fs::write(&script, format!("#!/bin/sh\nenv > {}\n", out.display())).unwrap();
    std::fs::set_permissions(&script, std::os::unix::fs::PermissionsExt::from_mode(0o755)).unwrap();
    // nextest runs each test in its own process: the variables do not leak into other tests
    std::env::set_var("ARMD_OPERATOR_PIN", "4321");
    std::env::set_var("REBOT_OPERATOR_TOKEN", "secret-token");
    let v = co::HttpVision { upstream: armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(), restart_cmd: vec![script.display().to_string()] };
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().unwrap();
    rt.block_on(async { v.restart(Duration::from_secs(5)).await }).unwrap();
    let env = std::fs::read_to_string(&out).unwrap();
    assert!(!env.contains("OPERATOR") && !env.contains("4321") && !env.contains("secret-token"), "{env}");
    assert!(env.contains("PATH="), "{env}");
}

// ---- CO-D2: bound sources, parsers, confirmation, disabled service, detached restart ----

/// A detection source whose frames name a settable rebot-vision instance.
struct InstanceSource { instance: Mutex<Option<String>>, delivered: Mutex<Vec<Option<String>>> }

impl DetectionSource for InstanceSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(false) }) }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let inst = self.instance.lock().unwrap().clone();
        self.delivered.lock().unwrap().push(inst.clone());
        Box::pin(async move {
            Ok(Some(DetectionFrame { frame_id: 1, captured_at: Instant::now(), policy_captured_at: None, image_size_px: [640.0, 360.0],
                detections: Vec::new(), depth: None, model_generation: None, instance_id: inst }))
        })
    }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> { Box::pin(async { Ok(ModeInfo::parse(None)) }) }
}

#[tokio::test]
async fn a_frame_of_another_instance_never_reaches_a_bound_model_and_stops_the_action() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    let view = co::view().unwrap();
    assert_eq!(view.instance_id.as_deref(), Some("i1"));
    let src = Arc::new(InstanceSource { instance: Mutex::new(Some("i1".into())), delivered: Mutex::new(Vec::new()) });
    let bound = co::bind_action(4242, view.clone(), src.clone());
    assert!(bound.next_frame(None, 0).await.unwrap().is_some());
    assert!(co::action_check(4242).is_ok());
    // vision crashed and came back between two monitor polls: its first frame reaches the action
    *src.instance.lock().unwrap() = Some("i9".into());
    let e = bound.next_frame(None, 0).await.unwrap_err();
    assert!(e.starts_with("CAMERA_GENERATION_CHANGED"), "{e}");
    // the gate closed at once: the action's MacroCtx check fails, new plans are refused
    assert_eq!(co::action_check(4242).unwrap_err().0, "CAMERA_GENERATION_CHANGED");
    assert_eq!(code(co::view().unwrap_err()), "VISION_UNAVAILABLE");
    // a frame without an instance while the view names one is refused too
    *src.instance.lock().unwrap() = None;
    assert!(bound.next_frame(None, 0).await.is_err());
    drop(bound);
    assert!(co::action_check(4242).is_ok(), "binding ends with the source");
    r.vision.set(|s| s.instance += 1);
    r.settle().await;
    // late evidence (fix5 H): a model bound to the old view sees a foreign frame after the
    // replacement became ready; the replacement stays ready
    let ready = co::view().unwrap();
    assert_ne!(ready.instance_id, view.instance_id);
    *src.instance.lock().unwrap() = Some("i77".into());
    let late = co::bind_action(4243, view.clone(), src.clone());
    assert!(late.next_frame(None, 0).await.is_err(), "the old model still refuses the frame");
    assert_eq!(co::view().unwrap(), ready, "the gate did not move");
    assert_eq!(r.get().await["state"], "ready");
    // the same instance re-issued with a new epoch (a calibration change, fix6 7): late evidence of
    // the earlier epoch does not close it
    co::calibration_changed();
    let reissued = co::view().unwrap();
    assert_eq!((reissued.instance_id.clone(), reissued.epoch != ready.epoch), (ready.instance_id.clone(), true));
    let late = co::bind_action(4244, ready.clone(), src.clone());
    assert!(late.next_frame(None, 0).await.is_err());
    assert_eq!(co::view().unwrap(), reissued, "the re-issued view stays ready");
    // evidence against the current view still closes the gate
    let now = co::bind_action(4245, reissued.clone(), src.clone());
    assert!(now.next_frame(None, 0).await.is_err());
    assert_eq!(code(co::view().unwrap_err()), "VISION_UNAVAILABLE");
}

#[tokio::test]
async fn cockpit_bodies_with_generation_pass_the_real_parsers_and_a_closed_gate_refuses() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    let g = r.get().await["generation"].clone();
    // bodies as the cockpit sends them (amendment 3)
    let multiview = json!({"label": "cup", "target": {"box_norm": [0.4, 0.4, 0.6, 0.6], "frame_id": 7}, "speed_scale": 0.3, "generation": g});
    let measure = json!({"label": "cup", "pipelines": ["yolo", "depth"], "generation": g});
    let grasp = json!({"label": "cup", "box_norm": [0.4, 0.4, 0.6, 0.6], "frame_id": 7, "generation": g});
    assert!(armd::measure_multiview::parse_request(&multiview).is_ok());
    assert!(armd::depth_measure::parse_request(&measure).is_ok());
    assert!(armd::grasp::parse_grasp(&grasp, &armd::grasp::GraspSetup::default()).is_ok());
    for body in [&multiview, &measure, &grasp] { assert!(co::bind_request(body).is_ok(), "{body}"); }
    // closed gate: every camera-geometry entry refuses
    r.vision.set(|s| s.hold = true);
    assert_eq!(r.set(json!(180)).await.0, 202);
    for body in [&multiview, &measure, &grasp] { assert_eq!(code(co::bind_request(body).unwrap_err()), "VISION_UNAVAILABLE"); }
    assert!(armd::motion::parse_move_relative(&json!({"frame": "camera", "d": [0.01, 0.0, 0.0]})).is_err());
    assert!(armd::motion::parse_move_relative(&json!({"frame": "base", "d": [0.01, 0.0, 0.0]})).is_ok());
    let (s, v) = r.post("/api/v1/grasp/measure", Some(measure.clone()), None).await;
    assert_eq!((s, v["code"].as_str()), (503, Some("VISION_UNAVAILABLE")), "{v}");
    r.vision.release.add_permits(1);
    r.until_state("ready").await;
    // the old generation's boxes are refused after the restart
    for body in [&multiview, &measure, &grasp] { assert_eq!(code(co::bind_request(body).unwrap_err()), "CAMERA_GENERATION_CHANGED"); }
}

#[tokio::test]
async fn a_restart_command_outliving_the_budget_is_not_killed() {
    let dir = tempfile::tempdir().unwrap();
    let done = dir.path().join("done");
    let script = dir.path().join("restart.sh");
    std::fs::write(&script, format!("#!/bin/sh\nsleep 0.6\ntouch {}\n", done.display())).unwrap();
    std::fs::set_permissions(&script, std::os::unix::fs::PermissionsExt::from_mode(0o755)).unwrap();
    let v = co::HttpVision { upstream: armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(), restart_cmd: vec![script.display().to_string()] };
    let e = v.restart(Duration::from_millis(150)).await.unwrap_err();
    assert!(e.contains("still running"), "{e}");
    tokio::time::sleep(Duration::from_millis(1200)).await;
    assert!(done.exists(), "the init script ran to its end after armd stopped waiting");
}

#[tokio::test]
async fn calibration_samples_must_be_of_the_ready_camera_or_a_session_stored_in_the_same_orientation() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    let dir = tempfile::tempdir().unwrap();
    std::env::set_var("ARMD_CALIBRATION_SESSIONS", dir.path()); // own process (nextest)
    let cap = |c: Value| co::capture_rotation_of_samples(json!({"capture": c}).as_object().unwrap(), &co::view().unwrap());
    let g = |i: &str| json!({"instance_id": i, "frame_seq": 4});
    assert_eq!(cap(json!({"orientation": 0, "generations": [g("i1")]})).unwrap(), 0);
    // a sample of the ready instance names its frame too (fix7 2)
    for bad in [json!({"instance_id": "i1"}), json!({"instance_id": "i1", "frame_seq": null}), json!({"instance_id": "i1", "frame_seq": "4"}), json!({"instance_id": "i1", "frame_seq": -1})] {
        assert_eq!(code(cap(json!({"orientation": 0, "generations": [bad.clone()]})).unwrap_err()), "CALIBRATION_CAPTURE_STALE", "{bad}");
    }
    assert_eq!(code(cap(json!({"orientation": 180, "generations": [g("i1")]})).unwrap_err()), "CALIBRATION_CAPTURE_STALE");
    assert_eq!(code(cap(json!({"orientation": 0, "generations": [g("i7")]})).unwrap_err()), "CALIBRATION_CAPTURE_STALE");
    let store = |views: Value| {
        let m = armd::calibration_sessions::store(dir.path(), json!({"kind": "camera", "views": views, "orientation": 180}).as_object().unwrap().clone(), 10).unwrap();
        serde_json::from_str::<Value>(&std::fs::read_to_string(dir.path().join(format!("{}.json", m["id"].as_str().unwrap()))).unwrap()).unwrap()
    };
    // views of the ready instance: armd stamps their orientation (not the client's)
    assert_eq!(store(json!([{"generation": g("i1")}, {"generation": g("i1")}]))["orientation"], 0, "armd writes the orientation, not the client");
    // views of another camera start saved now (fix5 B): no stamp, the record is unknown
    assert!(store(json!([{"generation": g("i7")}]))["orientation"].is_null());
    // a stored view names its frame (fix7 2): no generation, or no integer frame_seq, is refused
    let raw = |views: Value| armd::calibration_sessions::store(dir.path(), json!({"kind": "camera", "views": views}).as_object().unwrap().clone(), 10);
    for views in [json!([{"generation": g("i1")}, {"no_generation": true}]), json!([{"generation": {"instance_id": "i1"}}]),
        json!([{"generation": {"instance_id": "i1", "frame_seq": null}}]), json!([{"generation": {"instance_id": "i1", "frame_seq": "4"}}]),
        json!([{"generation": {"instance_id": "i1", "frame_seq": 4.5}}])] {
        let e = raw(views.clone()).unwrap_err();
        assert_eq!((e.0.as_u16(), e.1), (409, "CALIBRATION_CAPTURE_STALE"), "{views}");
    }
    // a session stored before the record, views with a generation: unknown, not 0
    std::fs::write(dir.path().join("legacy.json"), json!({"id": "legacy", "kind": "camera", "views": [{"generation": g("i5")}]}).to_string()).unwrap();
    std::fs::write(dir.path().join("legacy.meta.json"), json!({"id": "legacy", "kind": "camera", "stored_seq": 1}).to_string()).unwrap();
    r.vision.set(|s| s.instance += 1);
    r.settle().await;
    // fix8 4: an autosave over a loaded session after the restart (its i1 samples plus a new i2
    // view) keeps the record for the samples armd verified before; an unverified one drops it
    let save = |id: &str, views: Value| {
        armd::calibration_sessions::store(dir.path(), json!({"id": id, "kind": "camera", "views": views}).as_object().unwrap().clone(), 10).unwrap();
        serde_json::from_str::<Value>(&std::fs::read_to_string(dir.path().join(format!("{id}.json"))).unwrap()).unwrap()["orientation"].clone()
    };
    assert_eq!(save("auto", json!([{"generation": g("i1")}, {"generation": g("i2")}])), json!(0));
    assert_eq!(save("auto2", json!([{"generation": {"instance_id": "i1", "frame_seq": 99}}, {"generation": g("i2")}])), Value::Null);
    // the stamped session admits its views after the restart; the unstamped ones do not
    assert_eq!(cap(json!({"orientation": 0, "generations": [g("i1"), g("i2")]})).unwrap(), 0);
    // the exact stored sample only (fix6 2): another frame of that camera start, or none, is refused
    assert_eq!(code(cap(json!({"orientation": 0, "generations": [{"instance_id": "i1", "frame_seq": 99}]})).unwrap_err()), "CALIBRATION_CAPTURE_STALE");
    assert_eq!(code(cap(json!({"orientation": 0, "generations": [{"instance_id": "i1"}]})).unwrap_err()), "CALIBRATION_CAPTURE_STALE");
    // no capture at all: refused at 0° too
    assert_eq!(code(co::capture_rotation_of_samples(json!({}).as_object().unwrap(), &co::view().unwrap()).unwrap_err()), "CALIBRATION_CAPTURE_STALE");
    assert_eq!(code(cap(json!({"orientation": 0, "generations": [g("i7"), g("i2")]})).unwrap_err()), "CALIBRATION_CAPTURE_STALE");
    assert_eq!(code(cap(json!({"orientation": 0, "generations": [g("i5")]})).unwrap_err()), "CALIBRATION_CAPTURE_STALE");
}
#[tokio::test]
async fn an_edit_by_the_console_restarts_vision_only_when_no_camera_work_runs() {
    let _s = SERIAL.lock().await;
    let r = rig(Some("CAM_ROTATION=0\n"), OperatorAuth::disabled()).await;
    // K92 with armd alive writes camera.conf only (armd's CLI writer, same flock)
    assert_eq!(co::conf::cli_main(&["set-rotation".into(), "180".into(), "--path".into(), r.conf.display().to_string()]), 0);
    let g0 = r.get().await; // the watcher's rescan
    assert_eq!(g0["source"], "external");
    assert_eq!(code(co::view().unwrap_err()), "VISION_UNAVAILABLE");
    {
        let _measuring = armd::vision_detector::measure_in_flight(); // camera work started before the edit
        r.svc.monitor_once().await;
        assert_eq!(r.vision.restarts(), 0, "never under running camera work");
    }
    r.svc.monitor_once().await;
    let g = r.until_state("ready").await;
    assert_eq!((g["applied"].as_str(), g["source"].as_str()), (Some("deg180"), Some("external")));
    assert_eq!(r.vision.restarts(), 1);
    assert!(g["seq"].as_u64().unwrap() > 0);
}

#[tokio::test]
async fn move_relative_in_the_camera_frame_refuses_with_the_camera_code() {
    let _s = SERIAL.lock().await;
    let r = rig(Some("CAM_ROTATION=0\n"), OperatorAuth::disabled()).await;
    let body = json!({"frame": "camera", "d": [0.01, 0.0, 0.0]});
    assert!(armd::motion::parse_move_relative(&body).is_ok());
    let api = |e: armd::motion::MotionError| armd::api::rest::ApiError::from(armd::supervisor::ArmError::from(e));
    // restarting: 503 VISION_UNAVAILABLE
    r.vision.set(|s| s.hold = true);
    assert_eq!(r.set(json!(180)).await.0, 202);
    let e = api(armd::motion::parse_move_relative(&body).unwrap_err());
    assert_eq!((e.status.as_u16(), e.code.as_deref()), (503, Some("VISION_UNAVAILABLE")));
    r.vision.release.add_permits(1);
    r.until_state("ready").await;
    // mirrored: 409 CAMERA_ORIENTATION_UNSUPPORTED
    std::fs::write(&r.conf, "CAM_MIRROR=1\n").unwrap();
    r.get().await;
    let e = api(armd::motion::parse_move_relative(&body).unwrap_err());
    assert_eq!((e.status.as_u16(), e.code.as_deref()), (409, Some("CAMERA_ORIENTATION_UNSUPPORTED")));
    assert!(armd::motion::parse_move_relative(&json!({"frame": "tool", "d": [0.01, 0.0, 0.0]})).is_ok());
}

#[tokio::test]
async fn a_calibration_apply_is_bound_to_the_camera_view_it_was_parsed_in() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    let body = json!({"intrinsics": {"fx": 820.0, "fy": 818.0, "cx": 331.0, "cy": 170.5, "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
        "width": 640, "height": 360}, "camera_mount": {"offset_m": [-0.07, 0.0, 0.066], "q_end_cam": [1.0, 0.0, 0.0, 0.0]}, "table_z_m": 0.0,
        "capture": {"orientation": 0, "generations": [{"instance_id": "i1", "frame_seq": 3}]}});
    let req = armd::calibration::parse_apply(&body).unwrap();
    assert!(req.view.still_current().is_ok());
    // the camera restarts between the parse and the write: the apply refuses before writing
    r.vision.set(|s| s.hold = true);
    assert_eq!(r.set(json!(180)).await.0, 202);
    assert_eq!(code(req.view.still_current().unwrap_err()), "VISION_UNAVAILABLE");
    // while closed, a new apply is refused at the parse
    assert_eq!(armd::calibration::parse_apply(&body).unwrap_err().code, "VISION_UNAVAILABLE");
    r.vision.release.add_permits(1);
    r.until_state("ready").await;
    assert_eq!(code(req.view.still_current().unwrap_err()), "CAMERA_GENERATION_CHANGED");
}

#[tokio::test]
async fn a_rebot_vision_before_its_first_frame_is_waiting_not_old() {
    let _s = SERIAL.lock().await;
    let r = rig_with(Some("CAM_ROTATION=0\n"), OperatorAuth::disabled(), |_| {}).await;
    r.vision.set(|s| s.prelatch = true);
    for _ in 0..3 { r.svc.monitor_once().await; }
    let g = r.get().await;
    assert_eq!((g["state"].as_str(), g["code"].clone(), g["applied"].clone()), (Some("restarting"), Value::Null, Value::Null), "{g}");
    assert_eq!(code(co::view().unwrap_err()), "VISION_UNAVAILABLE");
    r.vision.set(|s| s.prelatch = false);
    r.settle().await;
}

#[tokio::test]
async fn image_boxes_require_the_generation_and_requests_without_a_box_need_none() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    let g = r.get().await["generation"].clone();
    assert!(co::bind_request(&json!({"label": "cup"})).is_ok(), "Arm.measure() / measure_multiview(label) carry no box");
    assert!(co::bind_request(&json!({"label": "cup", "pipelines": ["yolo", "depth"]})).is_ok());
    let inst_only = json!({"instance_id": g["instance_id"]});
    for body in [json!({"label": "cup", "box_norm": [0.4, 0.4, 0.6, 0.6]}), json!({"label": "cup", "target": {"box_norm": [0.4, 0.4, 0.6, 0.6]}}),
        json!({"label": "cup", "box_norm": [0.4, 0.4, 0.6, 0.6], "generation": null}), json!({"label": "cup", "box_norm": [0.4, 0.4, 0.6, 0.6], "generation": inst_only})] {
        let e = co::bind_request(&body).unwrap_err();
        let text = format!("{e}");
        assert_eq!(code(e), "CAMERA_GENERATION_REQUIRED", "{body}");
        assert!(text.contains("SDK"), "{text}");
    }
    assert!(co::bind_request(&json!({"label": "cup", "box_norm": [0.4, 0.4, 0.6, 0.6], "generation": g})).is_ok());
    // the HTTP measure path (no box) needs no generation: it does not answer CAMERA_GENERATION_REQUIRED
    let (_, v) = r.post("/api/v1/grasp/measure", Some(json!({"label": "cup"})), None).await;
    assert_ne!(v["code"].as_str(), Some("CAMERA_GENERATION_REQUIRED"), "{v}");
    // without the service (feature off) an untagged box binds as before
    co::disable_gate();
    assert!(co::bind_request(&json!({"box_norm": [0.4, 0.4, 0.6, 0.6]})).is_ok());
}

/// Spawn the real armd binary (mock arm) and return its address and process.
fn spawn_armd(flag: Option<&str>) -> (std::net::SocketAddr, std::process::Child) {
    let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
    let dir = tempfile::tempdir().unwrap().keep();
    let mut cmd = std::process::Command::new(env!("CARGO_BIN_EXE_armd"));
    cmd.args(["--follower", "mock", "--port", &port.to_string(), "--operator-pin", "1234", "--log-dir", &dir.display().to_string()])
        .env_remove("ARMD_CAMERA_ORIENTATION").env("ARMD_CAMERA_CONF", dir.join("camera.conf"))
        .env("ARMD_DETECTOR_URL", "http://127.0.0.1:9").stdout(std::process::Stdio::null()).stderr(std::process::Stdio::null());
    if let Some(f) = flag { cmd.env("ARMD_CAMERA_ORIENTATION", f); }
    let child = cmd.spawn().unwrap();
    (std::net::SocketAddr::from(([127, 0, 0, 1], port)), child)
}

async fn wait_up(addr: std::net::SocketAddr) -> Value {
    for _ in 0..200 {
        if let Ok(r) = reqwest::get(format!("http://{addr}/api/v1/observation/schema")).await {
            if r.status().is_success() { return r.json().await.unwrap(); }
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    panic!("armd did not start");
}

#[tokio::test]
async fn armd_without_the_flag_has_no_capability_and_404_before_the_operator_check() {
    let (addr, mut child) = spawn_armd(None);
    let schema = wait_up(addr).await;
    assert!(schema["capabilities"]["camera_orientation"].is_null(), "{}", schema["capabilities"]);
    let c = reqwest::Client::new();
    assert_eq!(c.get(format!("http://{addr}/api/v1/vision/orientation")).send().await.unwrap().status().as_u16(), 404);
    // no operator token: still 404, not OPERATOR_REQUIRED
    for path in ["/api/v1/vision/orientation", "/api/v1/vision/orientation/restart"] {
        let r = c.post(format!("http://{addr}{path}")).json(&json!({"rotation": 180})).send().await.unwrap();
        assert_eq!(r.status().as_u16(), 404, "{path}");
    }
    let _ = child.kill();
    let _ = child.wait();
    // with the flag: capability, GET answers, POST without the operator is refused
    let (addr, mut child) = spawn_armd(Some("on"));
    let schema = wait_up(addr).await;
    assert_eq!(schema["capabilities"]["camera_orientation"]["version"], 1);
    assert_eq!(c.get(format!("http://{addr}/api/v1/vision/orientation")).send().await.unwrap().status().as_u16(), 200);
    let r = c.post(format!("http://{addr}/api/v1/vision/orientation")).json(&json!({"rotation": 180})).send().await.unwrap();
    assert_eq!(r.status().as_u16(), 403);
    let _ = child.kill();
    let _ = child.wait();
}

/// A supervisor with a camera calibration whose orientation record is `record`.
async fn calibrated(dir: &Path, record: Option<u16>) -> Arc<ArmSupervisor> {
    let q = armd::kinematics::r_to_quat(&armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -38.0));
    let file = armd::calibration::CalibrationFile {
        camera_mount: armd::model::CameraMount { offset_m: Some([-0.0731, 0.0005, 0.066]), q_end_cam: Some(q), ..Default::default() },
        intrinsics: Some(json!({"fx": 830.0})), table_z_m: Some(0.01), orientation: record, ..Default::default()
    };
    let cal = dir.join("calibration.json");
    std::fs::write(&cal, serde_json::to_string(&file).unwrap()).unwrap();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    armd::calibration::load_into(&sup, &cal, None).await.unwrap();
    assert!(sup.published_config().await.unwrap().camera_calibrated());
    sup
}

#[tokio::test]
async fn turning_away_from_the_calibration_orientation_is_refused_until_it_is_retired() {
    let _s = SERIAL.lock().await;
    let cdir = tempfile::tempdir().unwrap();
    // recorded 0, image at 0: turning to 180 would leave a mismatched calibration
    let r = rig_sup(calibrated(cdir.path(), Some(0)).await, Some("KEEP=1\n"), OperatorAuth::disabled(), |_| {}).await;
    r.settle().await;
    // a busy camera answers first (fix5 J): retiring would not let the turn through
    let measuring = armd::vision_detector::try_begin_measure().unwrap();
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str(), v["action_kind"].as_str()), (409, Some("MOTION_BUSY"), Some("measure")), "{v}");
    drop(measuring);
    // a calibration / setup write in progress holds the same boundary (fix8 5)
    let writing = armd::vision_detector::try_begin_camera_setup().unwrap();
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str()), (409, Some("CALIBRATION_BUSY")), "{v}");
    drop(writing);
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str(), v["retire_path"].as_str()), (409, Some("CALIBRATION_WOULD_BE_RETIRED"), Some("/api/v1/calibration/retire")), "{v}");
    assert_eq!((r.text(), r.vision.restarts()), ("KEEP=1\n".to_string(), 0), "nothing changed");
    let (s, v) = r.set(json!(0)).await;
    assert_eq!((s, v["state"].as_str()), (200, Some("ready")), "{v}");
    // a calibration without a record at a 0 image counts as 0: refused as well
    let cdir = tempfile::tempdir().unwrap();
    let r = rig_sup(calibrated(cdir.path(), None).await, None, OperatorAuth::disabled(), |_| {}).await;
    r.settle().await;
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str()), (409, Some("CALIBRATION_WOULD_BE_RETIRED")), "{v}");
    // recorded 180 while the image is at 0 (turned elsewhere): turning back to 180 fits it
    let cdir = tempfile::tempdir().unwrap();
    let r = rig_sup(calibrated(cdir.path(), Some(180)).await, None, OperatorAuth::disabled(), |_| {}).await;
    r.settle().await;
    r.vision.set(|s| s.hold = true);
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["state"].as_str()), (202, Some("restarting")), "{v}");
    // while the camera restarts, a calibration / setup write is refused (fix8 5)
    assert_eq!(code(armd::vision_detector::try_begin_camera_setup().err().unwrap()), "VISION_UNAVAILABLE");
    r.vision.release.add_permits(1);
    r.until_state("ready").await;
    co::disable_gate();
}

#[tokio::test]
async fn a_snapshot_names_the_ready_instance_only_when_rebot_vision_reports_it_around_the_fetch() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    // the snapshot server: `swap` makes an external rebot-vision restart happen during the fetch
    let swap = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let (v2, sw2) = (r.vision.clone(), swap.clone());
    let app = axum::Router::new().route("/snapshot.jpg", axum::routing::get(move || {
        let (v2, sw2) = (v2.clone(), sw2.clone());
        async move {
            if sw2.load(std::sync::atomic::Ordering::SeqCst) { v2.set(|s| s.instance += 1); }
            ([(axum::http::header::CONTENT_TYPE, "image/jpeg")], &b"\xff\xd8\xff\xd9"[..])
        }
    }));
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    tokio::spawn(async move { axum::serve(listener, app).await.unwrap(); });
    // no other test of this binary reads the variable
    unsafe { std::env::set_var("ARMD_SNAPSHOT_PORT", port.to_string()) };
    let get = || async {
        let resp = reqwest::get(format!("http://{}/api/v1/camera/snapshot", r.addr)).await.unwrap();
        let h = |k: &str| resp.headers().get(k).and_then(|v| v.to_str().ok()).map(str::to_string);
        (resp.status().as_u16(), h("x-camera-instance-id"), h("x-camera-epoch"))
    };
    let (_, inst, epoch) = get().await;
    assert_eq!((inst.as_deref(), epoch.clone()), (Some("i1"), Some(co::epoch().to_string())));
    // fix8 2: a fingertip sample is exactly what the proxy stamped; an apply accepts it in that epoch only
    let sample = json!({"instance_id": inst, "camera_epoch": epoch.unwrap().parse::<u64>().unwrap(), "kind": "snapshot"});
    let cap = |s: &Value| co::capture_rotation_of_samples(json!({"capture": {"orientation": 0, "generations": [s]}}).as_object().unwrap(), &co::view().unwrap());
    assert_eq!(cap(&sample).unwrap(), 0);
    let mut other = sample.clone();
    other["instance_id"] = json!("i9");
    assert_eq!(code(cap(&other).unwrap_err()), "CALIBRATION_CAPTURE_STALE");
    co::calibration_changed();
    assert_eq!(code(cap(&sample).unwrap_err()), "CALIBRATION_CAPTURE_STALE", "the camera epoch moved");
    // rebot-vision restarted outside armd (the monitor has not seen it): its JPEG gets no provenance
    swap.store(true, std::sync::atomic::Ordering::SeqCst);
    assert_eq!(get().await, (200, None, None));
    swap.store(false, std::sync::atomic::Ordering::SeqCst);
    // the cached ready instance (i1) is not what rebot-vision reports (i2): still none
    assert_eq!(get().await, (200, None, None));
    // closed gate: none
    r.settle().await;
    r.vision.set(|s| s.hold = true);
    assert_eq!(r.set(json!(180)).await.0, 202);
    assert_eq!(get().await, (200, None, None));
    r.vision.release.add_permits(1);
    r.until_state("ready").await;
    co::disable_gate();
}

#[tokio::test]
async fn a_calibrated_principal_point_alone_counts_as_a_camera_calibration() {
    let _s = SERIAL.lock().await;
    let cdir = tempfile::tempdir().unwrap();
    let setup = cdir.path().join("grasp_setup.json");
    std::fs::write(&setup, r#"{"cx_px": 318.0, "cy_px": 181.0}"#).unwrap();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    armd::grasp::load_into(&sup, &setup).await;
    let c = sup.published_config().await.unwrap();
    assert!(!c.camera_calibrated() && c.camera_calibration_present(), "no mount, a principal point (fix5 G)");
    let r = rig_sup(sup, None, OperatorAuth::disabled(), |_| {}).await;
    r.settle().await;
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str()), (409, Some("CALIBRATION_WOULD_BE_RETIRED")), "{v}");
    co::disable_gate();
}
