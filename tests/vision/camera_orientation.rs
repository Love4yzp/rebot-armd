//! Camera image orientation API (`/api/v1/vision/orientation`) against a fake rebot-vision.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde_json::{json, Value};

use armd::camera_orientation::{self as co, BoxFut, Service, Settings, VisionPort};
use armd::grasp::{BoxFuture, DetectionFrame, DetectionSource, GraspDeps, ModeInfo};
use armd::model::ArmConfig;
use armd::{ArmSupervisor, OperatorAuth};

static SERIAL: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

#[derive(Default)]
struct FakeState {
    instance: u64,
    latched: Option<&'static str>,
    unreachable: bool,
    /// restart starts a new process that latches camera.conf as it is then
    healthy: bool,
    hold: bool,
    restarts: u32,
}

struct FakeVision {
    conf: PathBuf,
    st: Mutex<FakeState>,
    release: tokio::sync::Semaphore,
}

impl FakeVision {
    fn new(conf: &Path) -> Arc<Self> {
        Arc::new(Self {
            conf: conf.to_path_buf(),
            st: Mutex::new(FakeState { instance: 1, latched: Some("deg0"), healthy: true, ..Default::default() }),
            release: tokio::sync::Semaphore::new(0),
        })
    }
    fn set(&self, f: impl FnOnce(&mut FakeState)) { f(&mut self.st.lock().unwrap()) }
    fn restarts(&self) -> u32 { self.st.lock().unwrap().restarts }
}

impl VisionPort for FakeVision {
    fn status(&self) -> BoxFut<'_, Result<Value, String>> {
        let st = self.st.lock().unwrap();
        let r = if st.unreachable {
            Err("connection refused".to_string())
        } else {
            Ok(json!({"instance_id": format!("i{}", st.instance), "camera_orientation": {"effective": st.latched},
                "measured": {"input_fps": 30.0}}))
        };
        Box::pin(async move { r })
    }
    fn restart(&self) -> BoxFut<'_, Result<(), String>> {
        Box::pin(async move {
            let hold = {
                let mut st = self.st.lock().unwrap();
                st.restarts += 1;
                st.hold
            };
            if hold { self.release.acquire().await.unwrap().forget(); }
            let mut st = self.st.lock().unwrap();
            if st.healthy {
                st.instance += 1;
                let bits = co::conf::load(&self.conf).unwrap().0;
                st.latched = Some(bits.effective().name());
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
    _dir: tempfile::TempDir,
}

async fn rig(initial: Option<&str>, auth: OperatorAuth) -> Rig {
    let dir = tempfile::tempdir().unwrap();
    let conf = dir.path().join("camera.conf");
    if let Some(text) = initial { std::fs::write(&conf, text).unwrap(); }
    let vision = FakeVision::new(&conf);
    let settings = Settings { conf_path: conf.clone(), restart_timeout: Duration::from_millis(400), poll: Duration::from_millis(10), ..Settings::default() };
    co::install(Service::new(settings, vision.clone()));
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let deps = GraspDeps { source: Arc::new(NoDetector), setup_path: None };
    let router = armd::api::create_router_with(sup, armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(), deps, auth);
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap(); });
    Rig { addr, conf, vision, _dir: dir }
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
    for body in [json!({"rotation": 90}), json!({"rotation": "180"}), json!({"rotation": 180, "mirror": 1}), json!([180])] {
        let (s, v) = r.post("/api/v1/vision/orientation", Some(body.clone()), Some(&token)).await;
        assert_eq!((s, v["code"].as_str()), (400, Some("INVALID_CAMERA_ORIENTATION")), "{body} {v}");
    }
    assert_eq!(r.text(), "KEEP=1\n");
    let g = r.get().await;
    assert_eq!((g["effective"].as_str(), g["applied"].as_str(), g["state"].as_str()), (Some("deg0"), Some("deg0"), Some("ready")));
    assert_eq!(g["configured"], json!({"mirror": 0, "flip": 0, "rotation": 0}));
    assert_eq!(r.vision.restarts(), 0);
    let (s, v) = r.post("/api/v1/vision/orientation", Some(json!({"rotation": 180})), Some(&token)).await;
    assert_eq!((s, v["state"].as_str()), (202, Some("restarting")), "{v}");
    r.until_state("ready").await;
    let schema: Value = reqwest::get(format!("http://{}/api/v1/observation/schema", r.addr)).await.unwrap().json().await.unwrap();
    assert_eq!(schema["capabilities"]["camera_orientation"]["version"], 1);
}

#[tokio::test]
async fn apply_writes_canonically_restarts_vision_and_refuses_camera_work_meanwhile() {
    let _s = SERIAL.lock().await;
    let r = rig(Some("# console\nCAM_MIRROR=0\nFOO=1\n"), OperatorAuth::disabled()).await;
    let rev0 = r.get().await["revision"].as_u64().unwrap();
    r.vision.set(|s| s.hold = true);
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["state"].as_str(), v["revision"].as_u64()), (202, Some("restarting"), Some(rev0 + 1)), "{v}");
    assert_eq!(r.text(), "# console\nCAM_MIRROR=0\nFOO=1\nCAM_FLIP=0\nCAM_ROTATION=180\n");
    let g = r.get().await;
    assert_eq!((g["state"].as_str(), g["applied"].clone(), g["effective"].as_str(), g["source"].as_str()), (Some("restarting"), Value::Null, Some("deg180"), Some("armd")));
    // vision-dependent work is refused while the old process is replaced (no stale frames)
    assert_eq!(code(armd::vision_detector::try_begin_vision_action().err().unwrap()), "VISION_UNAVAILABLE");
    assert_eq!(code(armd::vision_detector::try_begin_measure().err().unwrap()), "VISION_UNAVAILABLE");
    assert_eq!(code(co::admit_geometry().unwrap_err()), "VISION_UNAVAILABLE");
    let (s, v) = r.set(json!(0)).await;
    assert_eq!((s, v["code"].as_str()), (409, Some("CAMERA_ORIENTATION_BUSY")), "{v}");
    let (s, v) = r.post("/api/v1/vision/orientation/restart", None, None).await;
    assert_eq!((s, v["code"].as_str()), (409, Some("CAMERA_ORIENTATION_BUSY")), "{v}");
    let obs = co::service().observation();
    assert_eq!((obs.state, obs.applied), (co::Phase::Restarting, None));
    r.vision.release.add_permits(1);
    let g = r.until_state("ready").await;
    assert_eq!((g["applied"].as_str(), g["code"].clone()), (Some("deg180"), Value::Null));
    assert_eq!(co::geometry_rotation_deg(), 180);
    assert!(co::admit_geometry().is_ok());
    drop(armd::vision_detector::try_begin_vision_action().unwrap());
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["state"].as_str(), v["revision"].as_u64()), (200, Some("ready"), Some(rev0 + 1)), "{v}");
    assert_eq!(r.vision.restarts(), 1);
}

#[tokio::test]
async fn busy_unreachable_and_write_failures_change_nothing() {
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
    r.vision.set(|s| s.unreachable = true);
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str()), (503, Some("VISION_UNAVAILABLE")), "{v}");
    assert!(!r.conf.exists());
    r.vision.set(|s| s.unreachable = false);
    let rev = r.get().await["revision"].clone();
    // the directory is gone: the write fails and the state does not move
    let blocked = r.conf.clone();
    std::fs::create_dir(&blocked).unwrap();
    std::fs::write(blocked.join("x"), "1").unwrap();
    let (s, v) = r.set(json!(180)).await;
    assert_eq!((s, v["code"].as_str()), (500, Some("CAMERA_CONFIG_WRITE_FAILED")), "{v}");
    let g = r.get().await;
    assert_eq!((g["revision"].clone(), g["state"].as_str(), g["effective"].as_str()), (rev, Some("ready"), Some("deg0")));
    assert_eq!(r.vision.restarts(), 0);
    assert!(armd::vision_detector::try_begin_vision_action().is_ok());
}

#[tokio::test]
async fn timeout_retries_once_then_fails_and_restart_recovers() {
    let _s = SERIAL.lock().await;
    let r = rig(None, OperatorAuth::disabled()).await;
    r.vision.set(|s| s.healthy = false);
    let (s, _) = r.set(json!(180)).await;
    assert_eq!(s, 202);
    let g = r.until_state("failed").await;
    assert_eq!((g["code"].as_str(), g["applied"].clone()), (Some("VISION_RESTART_TIMEOUT"), Value::Null));
    assert_eq!(r.vision.restarts(), 2, "one bounded retry");
    assert_eq!(code(co::admit_geometry().unwrap_err()), "VISION_UNAVAILABLE");
    // the reservation is released: the refusal now comes from the orientation state
    assert_eq!(code(armd::vision_detector::try_begin_vision_action().err().unwrap()), "VISION_UNAVAILABLE");
    r.vision.set(|s| s.healthy = true);
    let (s, v) = r.post("/api/v1/vision/orientation/restart", None, None).await;
    assert_eq!((s, v["state"].as_str()), (202, Some("restarting")), "{v}");
    let g = r.until_state("ready").await;
    assert_eq!(g["applied"].as_str(), Some("deg180"));
    assert_eq!(r.vision.restarts(), 3);
}

#[tokio::test]
async fn external_edits_bump_the_revision_supersede_an_apply_and_mirror_refuses() {
    let _s = SERIAL.lock().await;
    let r = rig(Some("CAM_ROTATION=0\n"), OperatorAuth::disabled()).await;
    let rev0 = r.get().await["revision"].as_u64().unwrap();
    // an apply is overtaken by a newer external revision before rebot-vision restarts
    r.vision.set(|s| s.hold = true);
    assert_eq!(r.set(json!(180)).await.0, 202);
    std::fs::write(&r.conf, "CAM_MIRROR=1\nCAM_FLIP=1\nCAM_ROTATION=180\n").unwrap(); // = deg0
    let g = r.get().await;
    assert_eq!((g["revision"].as_u64(), g["source"].as_str(), g["effective"].as_str()), (Some(rev0 + 2), Some("external"), Some("deg0")));
    r.vision.release.add_permits(1);
    let g = r.until_state("ready").await;
    assert_eq!((g["applied"].as_str(), g["revision"].as_u64()), (Some("deg0"), Some(rev0 + 2)));
    assert_eq!(co::geometry_rotation_deg(), 0);
    r.vision.set(|s| s.hold = false);
    // mirror-only set elsewhere: geometry consumers refuse until it is fixed
    std::fs::write(&r.conf, "CAM_MIRROR=1\n").unwrap();
    let g = r.get().await;
    assert_eq!((g["effective"].as_str(), g["revision"].as_u64()), (Some("mirrored"), Some(rev0 + 3)));
    let e = co::admit_geometry().unwrap_err();
    assert_eq!(code(e), "CAMERA_ORIENTATION_UNSUPPORTED");
    assert_eq!(code(armd::vision_detector::try_begin_measure().err().unwrap()), "CAMERA_ORIENTATION_UNSUPPORTED");
    // one click restores 0°: canonical write, mirror cleared
    let (s, _) = r.set(json!(0)).await;
    assert_eq!(s, 202);
    let g = r.until_state("ready").await;
    assert_eq!((g["effective"].as_str(), g["applied"].as_str()), (Some("deg0"), Some("deg0")));
    assert_eq!(co::conf::parse(r.text().as_bytes()), co::conf::Bits::canonical(0));
    assert!(co::admit_geometry().is_ok());
}
