//! The orientation service: camera.conf state (configured / effective / revision), the
//! orientation the running rebot-vision latched (`applied`), the restart job and the watcher.

use std::future::Future;
use std::path::PathBuf;
use std::pin::Pin;
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};

use super::conf::{self, Bits};
use super::{publish_gate, CameraOrientationObs, FailCode, Orientation, Phase};
use crate::supervisor::ArmError;

/// `capabilities.camera_orientation.version`.
pub const CAPABILITY_VERSION: u32 = 1;
/// The reCamera's camera.conf (`ARMD_CAMERA_CONF` overrides).
pub const DEFAULT_CONF_PATH: &str = "/userdata/local/camera.conf";
/// Command that restarts rebot-vision (`ARMD_VISION_RESTART_CMD`, split at spaces).
pub const DEFAULT_RESTART_CMD: &str = "/etc/init.d/K92rebot-teleop restart-vision";
/// Time for one restart until a fresh frame of the new process (placeholder until measured on
/// the device; `ARMD_VISION_RESTART_TIMEOUT_S`).
pub const DEFAULT_RESTART_TIMEOUT: Duration = Duration::from_secs(30);

pub type BoxFut<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// rebot-vision as the service needs it (production: HTTP + the init script; tests: a fake).
pub trait VisionPort: Send + Sync {
    /// `GET /api/status` body; Err when unreachable.
    fn status(&self) -> BoxFut<'_, Result<Value, String>>;
    /// Restart rebot-vision (the old camera holder exits before the new one starts).
    fn restart(&self) -> BoxFut<'_, Result<(), String>>;
}

/// What a status body says about the running vision process.
#[derive(Debug, Clone, PartialEq)]
pub struct VisionReport {
    pub instance_id: Option<String>,
    /// `camera_orientation.effective` latched at camera start; None from an older rebot-vision.
    pub latched: Option<Orientation>,
    /// Frames are arriving (`measured.input_fps` > 0).
    pub frames: bool,
}

impl VisionReport {
    pub fn parse(v: &Value) -> Self {
        Self {
            instance_id: v.get("instance_id").and_then(Value::as_str).map(str::to_string),
            latched: v.pointer("/camera_orientation/effective").and_then(Value::as_str).and_then(Orientation::parse),
            frames: v.pointer("/measured/input_fps").and_then(Value::as_f64).is_some_and(|f| f > 0.0),
        }
    }
}

#[derive(Debug, Clone)]
pub struct Settings {
    pub conf_path: PathBuf,
    pub restart_timeout: Duration,
    /// Status poll period while waiting for the new process.
    pub poll: Duration,
    /// Watcher rescan period (inotify wakes it earlier on Linux).
    pub watch_poll: Duration,
    /// Period of the background `applied` check while ready.
    pub monitor_poll: Duration,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            conf_path: PathBuf::from(DEFAULT_CONF_PATH),
            restart_timeout: DEFAULT_RESTART_TIMEOUT,
            poll: Duration::from_millis(250),
            watch_poll: Duration::from_secs(2),
            monitor_poll: Duration::from_secs(5),
        }
    }
}

impl Settings {
    pub fn from_env() -> Self {
        let mut s = Self::default();
        if let Some(p) = std::env::var_os("ARMD_CAMERA_CONF") { s.conf_path = p.into(); }
        if let Some(t) = std::env::var("ARMD_VISION_RESTART_TIMEOUT_S").ok().and_then(|v| v.parse::<f64>().ok()).filter(|t| *t > 0.0 && *t < 600.0) {
            s.restart_timeout = Duration::from_secs_f64(t);
        }
        s
    }
}

/// Production [`VisionPort`]: rebot-vision's HTTP API and the restart command.
pub struct HttpVision {
    pub upstream: crate::api::proxy::DetectorUpstream,
    pub restart_cmd: Vec<String>,
    pub restart_cmd_timeout: Duration,
}

impl HttpVision {
    pub fn from_env() -> Self {
        let cmd = std::env::var("ARMD_VISION_RESTART_CMD").unwrap_or_else(|_| DEFAULT_RESTART_CMD.to_string());
        Self {
            upstream: crate::api::proxy::DetectorUpstream::from_env(),
            restart_cmd: cmd.split_whitespace().map(str::to_string).collect(),
            restart_cmd_timeout: Duration::from_secs(60),
        }
    }
}

impl VisionPort for HttpVision {
    fn status(&self) -> BoxFut<'_, Result<Value, String>> {
        Box::pin(async move {
            crate::api::proxy::request_json(&self.upstream, "GET", "/api/status", None, Duration::from_secs(2)).await
        })
    }
    fn restart(&self) -> BoxFut<'_, Result<(), String>> {
        Box::pin(async move {
            let (prog, args) = self.restart_cmd.split_first().ok_or("no vision restart command")?;
            let mut cmd = tokio::process::Command::new(prog);
            cmd.args(args).stdin(std::process::Stdio::null()).kill_on_drop(true);
            let out = tokio::time::timeout(self.restart_cmd_timeout, cmd.output())
                .await
                .map_err(|_| format!("{prog} did not finish"))?
                .map_err(|e| format!("{prog}: {e}"))?;
            let tail = String::from_utf8_lossy(&out.stdout);
            let tail = tail.lines().last().unwrap_or("").to_string();
            if out.status.success() {
                tracing::info!("camera orientation: vision restart ({}): {tail}", self.restart_cmd.join(" "));
                Ok(())
            } else {
                Err(format!("{prog} exited with {}: {tail}", out.status))
            }
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Source {
    Armd,
    External,
}

#[derive(Debug)]
struct State {
    configured: Bits,
    /// Last file content seen (None = no file).
    raw: Option<Vec<u8>>,
    revision: u64,
    applied: Option<Orientation>,
    phase: Phase,
    code: Option<FailCode>,
    changed_at_ms: u64,
    source: Source,
    /// Sequence of the restart job that owns `Restarting` (a newer job supersedes it).
    job: u64,
}

pub struct Service {
    settings: Settings,
    vision: Arc<dyn VisionPort>,
    state: Mutex<State>,
}

fn unix_ms() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_millis() as u64)
}

fn detailed(status: u16, code: &str, en: impl Into<String>, zh: impl Into<String>, extra: Value) -> ArmError {
    let mut details = json!({ "message_zh": zh.into() });
    if let (Some(d), Some(e)) = (details.as_object_mut(), extra.as_object()) {
        d.extend(e.clone());
    }
    ArmError::Detailed { status, code: code.into(), message: en.into(), details: Box::new(details) }
}

/// Reply of an accepted POST.
#[derive(Debug, Clone, PartialEq)]
pub enum Accepted {
    /// 202: rebot-vision is restarting.
    Restarting(u64),
    /// 200: the orientation is already in effect.
    Already(u64),
}

/// Contract kind of a running action (`MOTION_BUSY` body `action_kind`).
pub fn busy_kind(action_kind: &str) -> &'static str {
    match action_kind {
        "grasp" | "place" => "grasp",
        "measure_multiview" | "measure" | "calib_hover" => "measure",
        "sequence" | "run_sequence" | "replay" => "sequence",
        k if k.starts_with("policy") => "policy",
        _ => "motion",
    }
}

fn motion_busy(kind: &'static str) -> ArmError {
    let (en, zh) = match kind {
        "grasp" => ("grasp", "抓取"),
        "measure" => ("measurement", "测量"),
        "sequence" => ("motion sequence", "动作"),
        "policy" => ("policy", "策略"),
        _ => ("motion", "运动"),
    };
    detailed(409, "MOTION_BUSY",
        format!("A {en} is running. Change the camera image orientation when it has finished or after Stop."),
        format!("正在执行{zh}。结束后或按「停止」后再改方向。"),
        json!({ "action_kind": kind }))
}

fn orientation_busy() -> ArmError {
    detailed(409, "CAMERA_ORIENTATION_BUSY",
        "The camera is already restarting for an image orientation change. Wait until it has finished.",
        "相机正在为画面方向重启，请等它完成。", json!({}))
}

fn vision_unavailable(why: &str) -> ArmError {
    detailed(503, "VISION_UNAVAILABLE",
        format!("The camera app (rebot-vision) does not answer ({why}). Nothing was changed. Check that rebot-teleop is running, then try again."),
        "相机程序（rebot-vision）没有响应，设置未改变。请确认 rebot-teleop 正在运行后重试。", json!({}))
}

impl Service {
    /// A service reading `settings.conf_path` now (no watcher, no monitor; see [`Self::start`]).
    pub fn new(settings: Settings, vision: Arc<dyn VisionPort>) -> Arc<Self> {
        let (configured, raw) = match conf::load(&settings.conf_path) {
            Ok(v) => v,
            Err(e) => {
                tracing::warn!("camera orientation: cannot read {} ({e}); assuming 0°", settings.conf_path.display());
                (Bits::default(), None)
            }
        };
        Arc::new(Self {
            settings,
            vision,
            state: Mutex::new(State {
                configured,
                raw,
                revision: 1,
                // rebot-vision read the same file at its start; corrected by the first status probe
                applied: Some(configured.effective()),
                phase: Phase::Ready,
                code: None,
                changed_at_ms: unix_ms(),
                source: Source::External,
                job: 0,
            }),
        })
    }

    pub fn settings(&self) -> &Settings { &self.settings }

    fn lock(&self) -> std::sync::MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Publish the geometry gate from `st` when this is the installed service.
    fn publish(&self, st: &State) {
        if !installed().is_some_and(|s| std::ptr::eq(Arc::as_ptr(&s), self)) { return; }
        let eff = st.configured.effective();
        let unsupported = [st.applied, Some(eff)].into_iter().flatten().find(|o| o.rotation_deg().is_none());
        let rotation = st.applied.or(Some(eff)).filter(|o| o.rotation_deg().is_some());
        publish_gate(rotation, unsupported, st.phase == Phase::Ready);
    }

    pub fn observation(&self) -> CameraOrientationObs {
        let st = self.lock();
        CameraOrientationObs { effective: st.configured.effective(), applied: st.applied, revision: st.revision, state: st.phase, code: st.code }
    }

    /// `GET /api/v1/vision/orientation`.
    pub fn status_json(&self) -> Value {
        let st = self.lock();
        json!({
            "configured": {"mirror": u8::from(st.configured.mirror), "flip": u8::from(st.configured.flip), "rotation": st.configured.rotation},
            "effective": st.configured.effective(),
            "applied": st.applied,
            "revision": st.revision,
            "state": st.phase,
            "code": st.code,
            "changed_at_ms": st.changed_at_ms,
            "source": match st.source { Source::Armd => "armd", Source::External => "external" },
        })
    }

    /// Re-read camera.conf; an external change bumps the revision (`source: external`).
    /// Returns true when the file changed.
    pub fn rescan(&self) -> bool {
        let raw = match std::fs::read(&self.settings.conf_path) {
            Ok(r) => Some(r),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
            Err(_) => return false,
        };
        let mut st = self.lock();
        if st.raw == raw { return false; }
        let bits = raw.as_deref().map(conf::parse).unwrap_or_default();
        st.raw = raw;
        if bits != st.configured {
            st.configured = bits;
            st.revision += 1;
            st.source = Source::External;
            st.changed_at_ms = unix_ms();
            tracing::info!("camera orientation: camera.conf changed elsewhere: effective {}", bits.effective().name());
        }
        self.publish(&st);
        true
    }

    /// Admission of an apply / restart: the vision reservation, then no action running or
    /// starting and no torque transition. Stop and E-stop never pass here.
    async fn admit(
        &self,
        supervisor: &Arc<crate::supervisor::ArmSupervisor>,
    ) -> Result<crate::vision_detector::CameraRestartGuard, ArmError> {
        if self.lock().phase == Phase::Restarting {
            return Err(orientation_busy());
        }
        let guard = crate::vision_detector::try_begin_camera_restart().map_err(|why| match why {
            crate::vision_detector::CameraRestartBusy::VisionAction => motion_busy("grasp"),
            crate::vision_detector::CameraRestartBusy::Measure => motion_busy("measure"),
            crate::vision_detector::CameraRestartBusy::Switching => detailed(409, "VISION_BUSY",
                "The vision service is switching models. Change the image orientation when it has finished.",
                "视觉服务正在切换模型，完成后再改画面方向。", json!({})),
            crate::vision_detector::CameraRestartBusy::Restarting => orientation_busy(),
        })?;
        let svc = supervisor.read_services(crate::rt_core::publish::ReadRequirements::default()).await?;
        if let Some(a) = svc.snapshot.obs.action.as_ref().filter(|a| a.is_running() || a.state.as_str() == "starting") {
            return Err(motion_busy(busy_kind(a.kind.as_str())));
        }
        if svc.snapshot.obs.policy.as_ref().is_some_and(|p| p.active) {
            return Err(motion_busy("policy"));
        }
        if svc.snapshot.owner.torque_transition_pending {
            return Err(motion_busy("motion"));
        }
        Ok(guard)
    }

    /// `POST /api/v1/vision/orientation {"rotation": 0|180}`.
    pub async fn apply(
        self: &Arc<Self>,
        supervisor: &Arc<crate::supervisor::ArmSupervisor>,
        rotation: u16,
    ) -> Result<Accepted, ArmError> {
        let target = Orientation::of_rotation(rotation).ok_or_else(|| detailed(400, "INVALID_CAMERA_ORIENTATION",
            "rotation must be 0 or 180", "rotation 只能是 0 或 180", json!({})))?;
        {
            let st = self.lock();
            if st.phase == Phase::Ready && st.configured == Bits::canonical(rotation) && st.applied == Some(target) {
                return Ok(Accepted::Already(st.revision));
            }
        }
        let guard = self.admit(supervisor).await?;
        let before = self.vision.status().await.map_err(|e| vision_unavailable(&e))?;
        let old_instance = VisionReport::parse(&before).instance_id;
        let revision = {
            let mut st = self.lock();
            if st.phase == Phase::Restarting { return Err(orientation_busy()); }
            let text = conf::render(st.raw.as_deref(), Bits::canonical(rotation));
            if let Err(e) = conf::write_atomic(&self.settings.conf_path, &text) {
                tracing::warn!("camera orientation: writing {} failed: {e}", self.settings.conf_path.display());
                return Err(detailed(500, "CAMERA_CONFIG_WRITE_FAILED",
                    format!("The setting was not saved ({e}). The image is unchanged. Try again."),
                    format!("设置没有保存（{e}），画面未改变。请重试。"), json!({})));
            }
            st.raw = Some(text);
            st.configured = Bits::canonical(rotation);
            st.revision += 1;
            st.source = Source::Armd;
            st.changed_at_ms = unix_ms();
            st.revision
        };
        self.spawn_restart(guard, old_instance);
        Ok(Accepted::Restarting(revision))
    }

    /// `POST /api/v1/vision/orientation/restart`: restart rebot-vision for the saved setting.
    pub async fn restart(self: &Arc<Self>, supervisor: &Arc<crate::supervisor::ArmSupervisor>) -> Result<u64, ArmError> {
        let guard = self.admit(supervisor).await?;
        // an unreachable vision is what this button is for: restart it anyway
        let old_instance = self.vision.status().await.ok().and_then(|v| VisionReport::parse(&v).instance_id);
        let revision = self.lock().revision;
        self.spawn_restart(guard, old_instance);
        Ok(revision)
    }

    fn spawn_restart(self: &Arc<Self>, guard: crate::vision_detector::CameraRestartGuard, old_instance: Option<String>) {
        let job = {
            let mut st = self.lock();
            st.job += 1;
            st.phase = Phase::Restarting;
            st.applied = None;
            st.code = None;
            self.publish(&st);
            st.job
        };
        let this = Arc::clone(self);
        tokio::spawn(async move {
            let _guard = guard;
            this.run_restart(job, old_instance).await;
        });
    }

    /// Restart and wait for the new process; one bounded retry.
    async fn run_restart(&self, job: u64, mut old_instance: Option<String>) {
        for attempt in 1..=2 {
            let deadline = Instant::now() + self.settings.restart_timeout;
            if let Err(e) = self.vision.restart().await {
                tracing::warn!("camera orientation: vision restart attempt {attempt} failed: {e}");
            }
            loop {
                if self.lock().job != job { return; }
                if let Ok(v) = self.vision.status().await {
                    let r = VisionReport::parse(&v);
                    let new_process = r.instance_id.is_some() && r.instance_id != old_instance;
                    if new_process && r.frames {
                        let mut st = self.lock();
                        if st.job != job { return; }
                        let eff = st.configured.effective();
                        // an older rebot-vision does not report what it latched: it read the same file
                        let latched = r.latched.unwrap_or(eff);
                        if latched == eff {
                            st.applied = Some(latched);
                            st.phase = Phase::Ready;
                            st.code = None;
                            self.publish(&st);
                            tracing::info!("camera orientation: rebot-vision ready with {} (revision {})", latched.name(), st.revision);
                            return;
                        }
                        // the file changed again while the camera restarted (newer revision): restart
                        // once more for it
                        tracing::info!("camera orientation: vision latched {} but camera.conf is now {}; restarting again", latched.name(), eff.name());
                        old_instance = r.instance_id;
                        break;
                    }
                }
                if Instant::now() >= deadline {
                    if let Some(id) = self.vision.status().await.ok().and_then(|v| VisionReport::parse(&v).instance_id) {
                        old_instance = Some(id);
                    }
                    break;
                }
                tokio::time::sleep(self.settings.poll).await;
            }
        }
        let mut st = self.lock();
        if st.job != job { return; }
        st.phase = Phase::Failed;
        st.code = Some(FailCode::VisionRestartTimeout);
        st.applied = None;
        self.publish(&st);
        tracing::warn!("camera orientation: no fresh frame from a new rebot-vision after 2 attempts ({:?} each)", self.settings.restart_timeout);
    }

    /// One background check while ready: take `applied` from what rebot-vision reports (a vision
    /// restarted by the console or its respawn loop latches the file as it is then).
    /// A failed restart turns ready when rebot-vision comes back on its own with the setting.
    pub async fn monitor_once(&self) {
        if self.lock().phase == Phase::Restarting { return; }
        let Ok(v) = self.vision.status().await else { return };
        let r = VisionReport::parse(&v);
        let Some(latched) = r.latched else { return };
        let mut st = self.lock();
        match st.phase {
            Phase::Ready if st.applied != Some(latched) => {
                tracing::info!("camera orientation: rebot-vision reports {}", latched.name());
                st.applied = Some(latched);
            }
            Phase::Failed if r.frames && latched == st.configured.effective() => {
                tracing::info!("camera orientation: rebot-vision is back with {}", latched.name());
                st.applied = Some(latched);
                st.phase = Phase::Ready;
                st.code = None;
            }
            _ => return,
        }
        self.publish(&st);
    }

    /// Install as the process service, publish the gate, and start the watcher and the monitor.
    pub fn start(self: &Arc<Self>) {
        install(Arc::clone(self));
        self.publish(&self.lock());
        spawn_watcher(Arc::downgrade(self), self.settings.conf_path.clone(), self.settings.watch_poll);
        let weak = Arc::downgrade(self);
        let period = self.settings.monitor_poll;
        tokio::spawn(async move {
            loop {
                let Some(s) = weak.upgrade() else { return };
                s.monitor_once().await;
                drop(s);
                tokio::time::sleep(period).await;
            }
        });
    }
}

// ---- process-wide service ----

static SERVICE: RwLock<Option<Arc<Service>>> = RwLock::new(None);

/// Make `s` the process service (the API, the observation and the geometry gate use it).
pub fn install(s: Arc<Service>) {
    *SERVICE.write().unwrap_or_else(|e| e.into_inner()) = Some(Arc::clone(&s));
    s.publish(&s.lock());
}

pub(super) fn installed() -> Option<Arc<Service>> {
    SERVICE.read().unwrap_or_else(|e| e.into_inner()).clone()
}

/// The process service; without an installed one, a service from the environment is installed
/// (read once, no watcher).
pub fn service() -> Arc<Service> {
    if let Some(s) = installed() { return s; }
    let s = Service::new(Settings::from_env(), Arc::new(HttpVision::from_env()));
    let mut w = SERVICE.write().unwrap_or_else(|e| e.into_inner());
    if let Some(s) = w.as_ref() { return Arc::clone(s); }
    *w = Some(Arc::clone(&s));
    drop(w);
    s.publish(&s.lock());
    s
}

// ---- watcher: inotify on the directory, periodic rescan as fallback ----

fn spawn_watcher(weak: std::sync::Weak<Service>, path: PathBuf, period: Duration) {
    let spawned = std::thread::Builder::new().name("camera-conf-watch".into()).spawn(move || {
        let watch = DirWatch::new(&path);
        loop {
            watch.wait(period);
            let Some(s) = weak.upgrade() else { return };
            s.rescan();
        }
    });
    if let Err(e) = spawned {
        tracing::warn!("camera orientation: watcher thread not started ({e}); camera.conf changes are seen on the next request");
    }
}

/// inotify on the parent directory of camera.conf (rename into place, writes, deletes).
struct DirWatch {
    #[cfg(target_os = "linux")]
    fd: Option<std::os::fd::OwnedFd>,
}

impl DirWatch {
    #[cfg(target_os = "linux")]
    fn new(path: &std::path::Path) -> Self {
        use std::os::fd::FromRawFd;
        use std::os::unix::ffi::OsStrExt;
        let dir = path.parent().filter(|d| !d.as_os_str().is_empty()).unwrap_or(std::path::Path::new("."));
        let Ok(cdir) = std::ffi::CString::new(dir.as_os_str().as_bytes()) else { return Self { fd: None } };
        // SAFETY: plain syscalls; the fd is owned by OwnedFd right after creation.
        let fd = unsafe { libc::inotify_init1(libc::IN_NONBLOCK | libc::IN_CLOEXEC) };
        if fd < 0 { return Self { fd: None }; }
        let owned = unsafe { std::os::fd::OwnedFd::from_raw_fd(fd) };
        let mask = libc::IN_CLOSE_WRITE | libc::IN_MOVED_TO | libc::IN_MOVED_FROM | libc::IN_CREATE | libc::IN_DELETE;
        // SAFETY: valid fd and NUL-terminated path.
        if unsafe { libc::inotify_add_watch(fd, cdir.as_ptr(), mask) } < 0 {
            // no directory yet (first write creates it): periodic rescan only
            return Self { fd: None };
        }
        Self { fd: Some(owned) }
    }

    #[cfg(not(target_os = "linux"))]
    fn new(_path: &std::path::Path) -> Self { Self {} }

    /// Block until a directory event or `period`, whichever comes first.
    #[cfg(target_os = "linux")]
    fn wait(&self, period: Duration) {
        use std::os::fd::AsRawFd;
        let Some(fd) = self.fd.as_ref().map(AsRawFd::as_raw_fd) else {
            std::thread::sleep(period);
            return;
        };
        let mut pfd = libc::pollfd { fd, events: libc::POLLIN, revents: 0 };
        let ms = i32::try_from(period.as_millis()).unwrap_or(i32::MAX);
        // SAFETY: one valid pollfd.
        let n = unsafe { libc::poll(&mut pfd, 1, ms) };
        if n > 0 {
            let mut buf = [0u8; 4096];
            // SAFETY: drain the non-blocking fd into a local buffer.
            while unsafe { libc::read(fd, buf.as_mut_ptr().cast(), buf.len()) } > 0 {}
            // let the writer finish its rename before the rescan
            std::thread::sleep(Duration::from_millis(50));
        } else if n < 0 {
            std::thread::sleep(period);
        }
    }

    #[cfg(not(target_os = "linux"))]
    fn wait(&self, period: Duration) { std::thread::sleep(period); }
}
