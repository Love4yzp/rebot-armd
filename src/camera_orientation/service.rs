//! The orientation service: camera.conf state (configured / effective / revision), the camera
//! generation rebot-vision reports (`applied`), the restart job and the watcher.
//!
//! Geometry is valid only for a camera generation: one rebot-vision process (`instance_id`) that
//! reports the orientation the VI consumed and whose `frame_seq` advanced after armd first saw it.
//! Any camera.conf content change or instance change closes the gate until such a generation is
//! ready; file content alone never opens it.

use std::future::Future;
use std::path::PathBuf;
use std::pin::Pin;
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};

use super::conf::{self, Bits};
use super::{set_gate, CameraOrientationObs, FailCode, Generation, Orientation, Phase, Refusal};
use crate::supervisor::ArmError;

/// `capabilities.camera_orientation.version`.
pub const CAPABILITY_VERSION: u32 = 1;
/// The reCamera's camera.conf (`ARMD_CAMERA_CONF` overrides).
pub const DEFAULT_CONF_PATH: &str = "/userdata/local/camera.conf";
/// Command that restarts rebot-vision (`ARMD_VISION_RESTART_CMD`, split at spaces).
pub const DEFAULT_RESTART_CMD: &str = "/etc/init.d/K92rebot-teleop restart-vision";
/// One budget for both restart attempts until a ready generation (placeholder until measured on
/// the device; `ARMD_VISION_RESTART_TIMEOUT_S`).
pub const DEFAULT_RESTART_TIMEOUT: Duration = Duration::from_secs(30);
/// PATH of the restart command (its environment is otherwise empty: no operator PIN or token).
/// Marker of the one-time legacy calibration check (`ARMD_CAMERA_ORIENTATION_MARKER`), next to
/// calibration.json; its content is the confirmed rotation of unstamped calibrations.
pub const DEFAULT_MARKER_PATH: &str = "/userdata/rebot-teleop/camera-orientation.migrated";
pub const RESTART_PATH_ENV: &str = "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin";

pub type BoxFut<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

/// rebot-vision as the service needs it (production: HTTP + the init script; tests: a fake).
pub trait VisionPort: Send + Sync {
    /// `GET /api/status` body; Err when unreachable.
    fn status(&self) -> BoxFut<'_, Result<Value, String>>;
    /// Restart rebot-vision within `budget` (the old camera holder exits before the new one starts).
    fn restart(&self, budget: Duration) -> BoxFut<'_, Result<(), String>>;
    /// Stamp rebot-vision's stored ArUco intrinsics with the capture rotation `rotation` when
    /// they carry none (confirmation of a legacy calibration); ArUco turns them from then on.
    fn stamp_intrinsics(&self, rotation: u16) -> BoxFut<'_, Result<(), String>>;
}

/// What a status body says about the running vision process.
#[derive(Debug, Clone, PartialEq)]
pub struct VisionReport {
    pub instance_id: Option<String>,
    /// `camera_orientation.effective`: what the VI consumed at this process's camera start;
    /// None from an older rebot-vision.
    pub latched: Option<Orientation>,
    /// The status has `camera_orientation` (a current rebot-vision); with `latched` None it has
    /// not latched the VI yet (before its first frame).
    pub reports_orientation: bool,
    /// `camera_orientation.frame_seq`: delivered frames of this process.
    pub frame_seq: Option<u64>,
}

impl VisionReport {
    pub fn parse(v: &Value) -> Self {
        Self {
            instance_id: v.get("instance_id").and_then(Value::as_str).map(str::to_string),
            latched: v.pointer("/camera_orientation/effective").and_then(Value::as_str).and_then(Orientation::parse),
            reports_orientation: v.get("camera_orientation").is_some_and(Value::is_object),
            frame_seq: v.pointer("/camera_orientation/frame_seq").and_then(Value::as_u64),
        }
    }
}

#[derive(Debug, Clone)]
pub struct Settings {
    pub conf_path: PathBuf,
    pub restart_timeout: Duration,
    /// Status poll period while waiting for a new generation.
    pub poll: Duration,
    /// Watcher rescan period (inotify wakes it earlier on Linux).
    pub watch_poll: Duration,
    /// Status poll period while ready.
    pub monitor_poll: Duration,
    /// Directory fsync of the camera.conf commit (tests inject failures and delays).
    pub dir_sync: conf::DirSync,
    /// Marker of the one-time check of calibrations stored without a capture stamp.
    pub marker_path: PathBuf,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            conf_path: PathBuf::from(DEFAULT_CONF_PATH),
            restart_timeout: DEFAULT_RESTART_TIMEOUT,
            poll: Duration::from_millis(250),
            watch_poll: Duration::from_secs(2),
            monitor_poll: Duration::from_secs(1),
            dir_sync: conf::sync_dir,
            marker_path: PathBuf::from(DEFAULT_MARKER_PATH),
        }
    }
}

impl Settings {
    pub fn from_env() -> Self {
        let mut s = Self::default();
        if let Some(p) = std::env::var_os("ARMD_CAMERA_CONF") { s.conf_path = p.into(); }
        if let Some(p) = std::env::var_os("ARMD_CAMERA_ORIENTATION_MARKER") { s.marker_path = p.into(); }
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
}

impl HttpVision {
    pub fn from_env() -> Self {
        let cmd = std::env::var("ARMD_VISION_RESTART_CMD").unwrap_or_else(|_| DEFAULT_RESTART_CMD.to_string());
        Self { upstream: crate::api::proxy::DetectorUpstream::from_env(), restart_cmd: cmd.split_whitespace().map(str::to_string).collect() }
    }

    /// The restart command with a scrubbed environment: only `PATH` (no operator PIN or token
    /// reaches the init script or rebot-vision).
    pub fn command(&self) -> Result<tokio::process::Command, String> {
        let (prog, args) = self.restart_cmd.split_first().ok_or("no vision restart command")?;
        let mut cmd = tokio::process::Command::new(prog);
        // no kill_on_drop: a restart outliving the budget runs to its end (killing the init
        // script between stop and start would leave no camera process)
        cmd.args(args).env_clear().env("PATH", RESTART_PATH_ENV)
            .stdin(std::process::Stdio::null()).stdout(std::process::Stdio::null()).stderr(std::process::Stdio::null());
        Ok(cmd)
    }
}

impl VisionPort for HttpVision {
    fn stamp_intrinsics(&self, rotation: u16) -> BoxFut<'_, Result<(), String>> {
        Box::pin(async move {
            let path = crate::calibration::VISION_INTRINSICS_PATH;
            let t = Duration::from_secs(5);
            let mut v = crate::api::proxy::request_json(&self.upstream, "GET", path, None, t).await?;
            let o = v.as_object_mut().ok_or("intrinsics reply is not an object")?;
            if rotation == 0 || o.contains_key(super::STAMP_KEY) { return Ok(()); }
            let rev = o.get("revision").cloned().unwrap_or(Value::Null);
            o.insert(super::STAMP_KEY.into(), json!(rotation));
            o.insert("expected_revision".into(), rev);
            let body = serde_json::to_vec(&v).map_err(|e| e.to_string())?;
            let (status, reply) = crate::api::proxy::request_status_json(&self.upstream, "PUT", path, Some(&body), t).await?;
            if status.is_success() { Ok(()) } else { Err(format!("rebot-vision refused the intrinsics stamp ({status}): {reply}")) }
        })
    }
    fn status(&self) -> BoxFut<'_, Result<Value, String>> {
        Box::pin(async move {
            crate::api::proxy::request_json(&self.upstream, "GET", "/api/status", None, Duration::from_secs(2)).await
        })
    }
    fn restart(&self, budget: Duration) -> BoxFut<'_, Result<(), String>> {
        Box::pin(async move {
            let mut child = self.command()?.spawn().map_err(|e| format!("{}: {e}", self.restart_cmd[0]))?;
            // stop waiting at the budget; the command keeps running, the monitor sees its result
            let status = tokio::time::timeout(budget, child.wait())
                .await
                .map_err(|_| "the restart command is still running at the end of the budget".to_string())?
                .map_err(|e| format!("{}: {e}", self.restart_cmd[0]))?;
            if status.success() { Ok(()) } else { Err(format!("exit {status}")) }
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
    changed_at_ms: u64,
    source: Source,
    phase: Phase,
    code: Option<FailCode>,
    applied: Option<Orientation>,
    /// The ready generation: instance and latest frame_seq.
    ready: Option<(String, u64)>,
    /// The instance last reported and its frame_seq when armd first saw it.
    seen: Option<(String, Option<u64>)>,
    /// An instance that cannot become ready (it was running at the last change).
    blocked: Option<String>,
    /// Since when the gate is closed without a restart job.
    closed_since: Instant,
    job: u64,
    job_active: bool,
    deadline_ms: Option<u64>,
    /// Image rotation of every instance seen ready (calibration capture stamps).
    instances: std::collections::HashMap<String, u16>,
    /// A camera.conf edit by someone else: armd restarts rebot-vision when no vision work runs.
    restart_pending: bool,
    /// The last commit renamed camera.conf but its directory sync failed.
    durability_unknown: bool,
    /// Unstamped calibration at an effective 180° awaits the user's confirmation.
    unconfirmed: bool,
}

/// What a status report did to the state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Ready,
    /// A new generation latched another orientation than the file holds now.
    Mismatch,
    Waiting,
}

pub struct Service {
    settings: Settings,
    vision: Arc<dyn VisionPort>,
    state: Mutex<State>,
    /// camera.conf reads and commits, serialized (never held with `state` across I/O waits).
    io: Mutex<()>,
    /// This service drives the geometry gate ([`install`]).
    owns_gate: std::sync::atomic::AtomicBool,
    /// `camera_orientation.seq`: bumps on every published change.
    seq: std::sync::atomic::AtomicU64,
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

impl State {
    /// Close the geometry gate: no applied orientation until a generation other than the one
    /// running now is ready.
    fn close(&mut self, phase: Phase) {
        self.applied = None;
        self.ready = None;
        self.blocked = self.seen.as_ref().map(|s| s.0.clone());
        self.phase = phase;
        self.code = None;
        self.closed_since = Instant::now();
    }

    /// A content change of camera.conf (armd's own commit or an external edit).
    fn changed(&mut self, raw: Option<Vec<u8>>, source: Source) {
        self.configured = raw.as_deref().map(conf::parse).unwrap_or_default();
        self.raw = raw;
        self.revision += 1;
        self.source = source;
        self.changed_at_ms = unix_ms();
        self.restart_pending = source == Source::External;
        self.close(Phase::Restarting);
    }

    fn observe(&mut self, r: &VisionReport) -> Seen {
        let Some(inst) = r.instance_id.clone() else { return Seen::Waiting };
        if self.seen.as_ref().map(|s| &s.0) != Some(&inst) {
            if self.ready.as_ref().is_some_and(|g| g.0 != inst) {
                tracing::info!("camera orientation: rebot-vision instance changed; camera geometry closed");
                self.close(Phase::Restarting);
            }
            self.seen = Some((inst.clone(), r.frame_seq));
        }
        if self.blocked.as_deref() == Some(inst.as_str()) { return Seen::Waiting; }
        let eff = self.configured.effective();
        match (r.latched, r.frame_seq) {
            (Some(latched), Some(seq)) => {
                if let Some(g) = self.ready.as_mut().filter(|g| g.0 == inst) {
                    g.1 = seq;
                    return Seen::Ready;
                }
                let first = self.seen.as_ref().and_then(|s| s.1).unwrap_or(seq);
                if seq <= first { return Seen::Waiting; }
                if latched != eff { return Seen::Mismatch; }
                self.make_ready(latched, inst, seq, None);
                Seen::Ready
            }
            // a current rebot-vision before its first frame: nothing latched yet
            _ if r.reports_orientation => Seen::Waiting,
            _ => {
                // an older rebot-vision does not say what the VI consumed: only 0° is safe
                if self.ready.as_ref().is_some_and(|g| g.0 == inst) { return Seen::Ready; }
                if eff == Orientation::Deg0 {
                    self.make_ready(Orientation::Deg0, inst, 0, Some(FailCode::VisionTooOld));
                    Seen::Ready
                } else {
                    tracing::warn!("camera orientation: rebot-vision does not report its orientation; {} is not usable", eff.name());
                    self.phase = Phase::Failed;
                    self.code = Some(FailCode::VisionTooOld);
                    Seen::Waiting
                }
            }
        }
    }

    fn make_ready(&mut self, latched: Orientation, inst: String, seq: u64, code: Option<FailCode>) {
        tracing::info!("camera orientation: generation {inst} ready with {} (revision {})", latched.name(), self.revision);
        self.applied = Some(latched);
        self.ready = Some((inst, seq));
        self.phase = Phase::Ready;
        self.code = code;
        self.deadline_ms = None;
        if let Some(rot) = latched.rotation_deg() { self.instances.insert(self.ready.as_ref().map(|g| g.0.clone()).unwrap_or_default(), rot); }
    }
}

impl Service {
    /// A service reading `settings.conf_path` now (no watcher, no monitor; see [`Self::start`]).
    /// The gate stays closed until rebot-vision reports a ready generation.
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
            io: Mutex::new(()),
            owns_gate: std::sync::atomic::AtomicBool::new(false),
            state: Mutex::new(State {
                configured, raw, revision: 1, changed_at_ms: unix_ms(), source: Source::External,
                phase: Phase::Restarting, code: None, applied: None, ready: None, seen: None, blocked: None,
                closed_since: Instant::now(), job: 0, job_active: false, deadline_ms: None,
                instances: std::collections::HashMap::new(), restart_pending: false, durability_unknown: false, unconfirmed: false,
            }),
            seq: std::sync::atomic::AtomicU64::new(0),
        })
    }

    pub fn settings(&self) -> &Settings { &self.settings }

    fn lock(&self) -> std::sync::MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Publish the gate and the observation sequence from `st` when this is the installed service.
    fn publish(&self, st: &State) {
        self.seq.fetch_add(1, std::sync::atomic::Ordering::AcqRel);
        if !self.owns_gate.load(std::sync::atomic::Ordering::Acquire) { return; }
        if !installed().is_some_and(|s| std::ptr::eq(Arc::as_ptr(&s), self)) { return; }
        let eff = st.configured.effective();
        let unsupported = [st.applied, Some(eff)].into_iter().flatten().find(|o| o.rotation_deg().is_none());
        let refusal: Refusal = match unsupported {
            Some(Orientation::Mirrored) => super::REFUSE_MIRRORED,
            Some(Orientation::Flipped) => super::REFUSE_FLIPPED,
            _ if st.unconfirmed && st.phase == Phase::Ready => super::REFUSE_UNCONFIRMED,
            _ => super::REFUSE_UNAVAILABLE,
        };
        let ready = match (&st.ready, st.applied.and_then(Orientation::rotation_deg)) {
            (Some(g), Some(rot)) if st.phase == Phase::Ready && unsupported.is_none() && !st.unconfirmed => Some((g.0.clone(), rot)),
            _ => None,
        };
        set_gate(ready, refusal);
    }

    /// Rotation armd saw instance `id` deliver (ready), for calibration capture stamps.
    pub fn instance_rotation(&self, id: &str) -> Option<u16> { self.lock().instances.get(id).copied() }

    /// `POST /api/v1/vision/orientation/confirm`: unstamped calibrations were made at `rotation`;
    /// writes the marker (its content is the rotation) and opens the gate.
    pub async fn confirm(&self, rotation: u16) -> Result<u64, ArmError> {
        if rotation != 0 && rotation != 180 {
            return Err(detailed(400, "INVALID_CAMERA_ORIENTATION", "calibration_rotation must be 0 or 180", "calibration_rotation 只能是 0 或 180", json!({})));
        }
        // rebot-vision's ArUco intrinsics come from the same legacy calibration: stamp them first
        self.vision.stamp_intrinsics(rotation).await.map_err(|e| detailed(503, "VISION_UNAVAILABLE",
            format!("rebot-vision's intrinsics could not be stamped ({e}); nothing was confirmed. Try again."),
            format!("rebot-vision 的内参未能标记（{e}），确认未保存。请重试。"), json!({})))?;
        write_marker(&self.settings.marker_path, rotation).map_err(|e| detailed(500, "CAMERA_CONFIG_WRITE_FAILED",
            format!("The confirmation was not saved ({e}). Try again."), format!("确认没有保存（{e}），请重试。"), json!({})))?;
        super::set_legacy_rotation(rotation);
        let mut st = self.lock();
        st.unconfirmed = false;
        self.publish(&st);
        Ok(st.revision)
    }

    /// One-time check at start: without the marker, an effective 180° image with a stored
    /// calibration that has no capture stamp waits for [`Self::confirm`]; otherwise the marker is
    /// written (legacy stamp 0). With the marker its rotation is the legacy stamp.
    pub fn check_legacy_calibration(&self, has_unstamped_calibration: bool) {
        if let Some(rot) = read_marker(&self.settings.marker_path) {
            super::set_legacy_rotation(rot);
            return;
        }
        let mut st = self.lock();
        if has_unstamped_calibration && st.configured.effective() == Orientation::Deg180 {
            tracing::warn!("camera orientation: calibration stored without an image orientation and the image is at 180°: waiting for confirmation");
            st.unconfirmed = true;
            self.publish(&st);
        } else if let Err(e) = write_marker(&self.settings.marker_path, 0) {
            tracing::warn!("camera orientation: marker {} not written ({e})", self.settings.marker_path.display());
        }
    }

    /// A bound source saw a frame of `instance`: when it is not the ready generation the gate
    /// closes now (no wait for the monitor).
    pub fn foreign(&self, instance: Option<&str>) {
        let mut st = self.lock();
        if st.ready.as_ref().map(|g| g.0.as_str()) == instance && instance.is_some() { return; }
        tracing::warn!("camera orientation: frame of instance {instance:?} outside the ready generation; camera geometry closed");
        st.close(Phase::Restarting);
        self.publish(&st);
    }

    pub fn observation(&self) -> CameraOrientationObs {
        let st = self.lock();
        let (instance_id, frame_seq) = match (&st.ready, &st.seen) {
            (Some(g), _) => (Some(g.0.clone()), Some(g.1)),
            _ => (None, None),
        };
        let code = st.code
            .or(st.unconfirmed.then_some(FailCode::CalibrationOrientationUnconfirmed))
            .or(st.durability_unknown.then_some(FailCode::CameraConfigDurabilityUnknown));
        CameraOrientationObs {
            effective: st.configured.effective(), applied: st.applied, revision: st.revision, state: st.phase, code,
            generation: Generation { instance_id, frame_seq }, deadline_ms: st.deadline_ms,
            seq: self.seq.load(std::sync::atomic::Ordering::Acquire),
        }
    }

    /// `GET /api/v1/vision/orientation`.
    pub fn status_json(&self) -> Value {
        let o = self.observation();
        let st = self.lock();
        json!({
            "configured": {"mirror": u8::from(st.configured.mirror), "flip": u8::from(st.configured.flip), "rotation": st.configured.rotation},
            "effective": o.effective, "applied": o.applied, "revision": o.revision, "state": o.state, "code": o.code,
            "generation": o.generation, "deadline_ms": o.deadline_ms, "seq": o.seq,
            "changed_at_ms": st.changed_at_ms,
            "source": match st.source { Source::Armd => "armd", Source::External => "external" },
        })
    }

    /// Re-read camera.conf under the I/O lock; any content change bumps the revision
    /// (`source: external`) and closes the gate. Returns true when the file changed. Blocking.
    pub fn rescan(&self) -> bool {
        let _io = self.io.lock().unwrap_or_else(|e| e.into_inner());
        let raw = match std::fs::read(&self.settings.conf_path) {
            Ok(r) => Some(r),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
            Err(_) => return false,
        };
        let mut st = self.lock();
        if st.raw == raw { return false; }
        st.changed(raw, Source::External);
        tracing::info!("camera orientation: camera.conf changed elsewhere: effective {}", st.configured.effective().name());
        self.publish(&st);
        true
    }

    /// Admission of an apply / restart: the vision reservation (excludes grasps, measurements,
    /// model switches), then no action running or starting and no torque transition. Stop and
    /// E-stop never pass here.
    async fn admit(
        &self,
        supervisor: &Arc<crate::supervisor::ArmSupervisor>,
    ) -> Result<crate::vision_detector::CameraRestartGuard, ArmError> {
        if self.lock().job_active {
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

    /// Commit the canonical rotation under the I/O lock: read the disk (an external edit seen
    /// first is recorded as such), render, write. Ok(None) = committed durably,
    /// Ok(Some(e)) = committed, durability unknown. Blocking.
    fn commit(&self, rotation: u16) -> Result<Option<String>, String> {
        let _io = self.io.lock().unwrap_or_else(|e| e.into_inner());
        let _flock = conf::lock(&self.settings.conf_path).map_err(|e| e.to_string())?;
        let disk = match std::fs::read(&self.settings.conf_path) {
            Ok(r) => Some(r),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
            Err(e) => return Err(e.to_string()),
        };
        {
            let mut st = self.lock();
            if st.raw != disk {
                st.changed(disk.clone(), Source::External);
                self.publish(&st);
            }
        }
        let text = conf::render(disk.as_deref(), Bits::canonical(rotation));
        let unknown = match conf::write_atomic_with(&self.settings.conf_path, &text, self.settings.dir_sync) {
            Ok(()) => None,
            Err(conf::WriteError::NotCommitted(e)) => return Err(e.to_string()),
            Err(conf::WriteError::DurabilityUnknown(e)) => Some(e.to_string()),
        };
        let mut st = self.lock();
        if st.raw.as_deref() != Some(text.as_slice()) {
            st.changed(Some(text), Source::Armd);
        }
        st.durability_unknown = unknown.is_some();
        self.publish(&st);
        Ok(unknown)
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
        let this = Arc::clone(self);
        let committed = tokio::task::spawn_blocking(move || this.commit(rotation))
            .await
            .map_err(|e| ArmError::Internal(format!("camera.conf writer failed: {e}")))?;
        match committed {
            Err(e) => {
                tracing::warn!("camera orientation: writing {} failed: {e}", self.settings.conf_path.display());
                Err(detailed(500, "CAMERA_CONFIG_WRITE_FAILED",
                    format!("The setting was not saved ({e}). The image is unchanged. Try again."),
                    format!("设置没有保存（{e}），画面未改变。请重试。"), json!({})))
            }
            Ok(unknown) => {
                let revision = self.spawn_restart(guard);
                match unknown {
                    None => Ok(Accepted::Restarting(revision)),
                    Some(e) => Err(detailed(500, "CAMERA_CONFIG_DURABILITY_UNKNOWN",
                        format!("The setting {}° was saved but may not survive a power cut ({e}); the camera restarts with it.", rotation),
                        format!("设置 {rotation}° 已保存，但断电后可能丢失（{e}）；相机正按此设置重启。"),
                        json!({"revision": revision, "state": "restarting"}))),
                }
            }
        }
    }

    /// `POST /api/v1/vision/orientation/restart`: restart rebot-vision for the saved setting.
    pub async fn restart(self: &Arc<Self>, supervisor: &Arc<crate::supervisor::ArmSupervisor>) -> Result<u64, ArmError> {
        let guard = self.admit(supervisor).await?;
        {
            let mut st = self.lock();
            st.close(Phase::Restarting);
            self.publish(&st);
        }
        Ok(self.spawn_restart(guard))
    }

    fn spawn_restart(self: &Arc<Self>, guard: crate::vision_detector::CameraRestartGuard) -> u64 {
        let (job, revision) = {
            let mut st = self.lock();
            st.job += 1;
            st.job_active = true;
            st.phase = Phase::Restarting;
            st.code = None;
            st.deadline_ms = Some(unix_ms() + self.settings.restart_timeout.as_millis() as u64);
            self.publish(&st);
            (st.job, st.revision)
        };
        let this = Arc::clone(self);
        tokio::spawn(async move {
            let _guard = guard;
            this.run_restart(job).await;
        });
        revision
    }

    async fn poll_status(&self) -> Seen {
        match self.vision.status().await {
            Ok(v) => {
                let r = VisionReport::parse(&v);
                let mut st = self.lock();
                let seen = st.observe(&r);
                self.publish(&st);
                seen
            }
            Err(_) => Seen::Waiting,
        }
    }

    /// Restart and wait for a new ready generation within one budget for both attempts. A newer
    /// camera.conf revision during an attempt restarts once more (within the budget).
    async fn run_restart(&self, job: u64) {
        let deadline = Instant::now() + self.settings.restart_timeout;
        let mut ready = false;
        'attempts: for attempt in 1..=2 {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() { break; }
            let rev = self.lock().revision;
            if let Err(e) = self.vision.restart(remaining).await {
                tracing::warn!("camera orientation: vision restart attempt {attempt} failed: {e}");
            }
            loop {
                let seen = self.poll_status().await;
                if seen == Seen::Ready { ready = true; break 'attempts; }
                let (blocked_new_rev, superseded) = {
                    let st = self.lock();
                    (st.revision != rev && st.blocked.is_some() && st.blocked == st.seen.as_ref().map(|s| s.0.clone()), st.job != job)
                };
                if superseded { return; }
                if seen == Seen::Mismatch || blocked_new_rev {
                    tracing::info!("camera orientation: camera.conf changed during the restart; restarting again");
                    let mut st = self.lock();
                    st.close(Phase::Restarting);
                    self.publish(&st);
                    continue 'attempts;
                }
                if Instant::now() >= deadline { break 'attempts; }
                tokio::time::sleep(self.settings.poll).await;
            }
        }
        let mut st = self.lock();
        if st.job != job { return; }
        st.job_active = false;
        st.deadline_ms = None;
        if !ready {
            st.phase = Phase::Failed;
            st.code = Some(FailCode::VisionRestartTimeout);
            st.applied = None;
            tracing::warn!("camera orientation: no ready generation within {:?}", self.settings.restart_timeout);
        }
        self.publish(&st);
    }

    /// One background check (no restart job): track the vision generation; restart rebot-vision
    /// after an external camera.conf edit once no vision work runs; a closed gate with no job
    /// turns `failed` (VISION_UNAVAILABLE) after the restart budget.
    pub async fn monitor_once(self: &Arc<Self>) {
        if self.lock().job_active { return; }
        if self.lock().restart_pending {
            if let Ok(guard) = crate::vision_detector::try_begin_camera_restart() {
                tracing::info!("camera orientation: camera.conf changed elsewhere; restarting rebot-vision");
                self.lock().restart_pending = false;
                self.spawn_restart(guard);
                return;
            }
        }
        let seen = self.poll_status().await;
        let mut st = self.lock();
        if seen != Seen::Ready && !st.job_active && st.phase == Phase::Restarting && st.closed_since.elapsed() >= self.settings.restart_timeout {
            st.phase = Phase::Failed;
            st.code = Some(FailCode::VisionUnavailable);
            self.publish(&st);
        }
    }

    /// Install as the process service, publish the gate, and start the watcher and the monitor.
    /// The monitor first awaits `unstamped` (a calibration stored without capture stamps) for
    /// [`Self::check_legacy_calibration`]; the gate stays closed until then.
    pub fn start(self: &Arc<Self>, unstamped: BoxFut<'static, bool>) {
        install(Arc::clone(self));
        spawn_watcher(Arc::downgrade(self), self.settings.conf_path.clone(), self.settings.watch_poll);
        let weak = Arc::downgrade(self);
        let (ready_period, poll) = (self.settings.monitor_poll, self.settings.poll.max(Duration::from_millis(500)));
        tokio::spawn(async move {
            let unstamped = unstamped.await;
            if let Some(s) = weak.upgrade() { s.check_legacy_calibration(unstamped); }
            loop {
                let Some(s) = weak.upgrade() else { return };
                s.monitor_once().await;
                let ready = s.lock().phase == Phase::Ready;
                drop(s);
                tokio::time::sleep(if ready { ready_period } else { poll }).await;
            }
        });
    }
}

/// Whether armd runs the service: `ARMD_CAMERA_ORIENTATION=on` (exported by the reCamera
/// package's init script). Off: no capability, the orientation routes answer 404, camera geometry
/// uses the static view.
pub fn enabled_from_env() -> bool { std::env::var("ARMD_CAMERA_ORIENTATION").as_deref() == Ok("on") }

/// The orientation feature is on: the flag, or an installed service (tests).
pub fn enabled() -> bool { enabled_from_env() || installed().is_some() }

fn read_marker(path: &std::path::Path) -> Option<u16> {
    let text = std::fs::read_to_string(path).ok()?;
    Some(if text.trim() == "180" { 180 } else { 0 })
}

fn write_marker(path: &std::path::Path, rotation: u16) -> Result<(), String> {
    conf::write_atomic(path, format!("{rotation}\n").as_bytes()).map_err(|e| e.to_string())
}

/// Rotation of instance `id` as the installed service recorded it.
pub(super) fn rotation_of_instance(id: &str) -> Option<u16> { installed()?.instance_rotation(id) }

/// [`Service::foreign`] on the installed service.
pub(super) fn foreign_instance(instance: Option<&str>) {
    if let Some(s) = installed() { s.foreign(instance); }
}

// ---- process-wide service ----

static SERVICE: RwLock<Option<Arc<Service>>> = RwLock::new(None);

/// Make `s` the process service (the API, the observation and the geometry gate use it).
pub fn install(s: Arc<Service>) {
    s.owns_gate.store(true, std::sync::atomic::Ordering::Release);
    *SERVICE.write().unwrap_or_else(|e| e.into_inner()) = Some(Arc::clone(&s));
    s.publish(&s.lock());
}

pub fn installed() -> Option<Arc<Service>> {
    SERVICE.read().unwrap_or_else(|e| e.into_inner()).clone()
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
