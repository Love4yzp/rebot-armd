#[path = "../common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::grasp::{self, BoxFuture, CamModel, DepthFrameInfo, Detection, DetectionFrame, DetectionSource, GraspDeps, GraspSetup, HeightSource, ModeInfo, VisionMode};
use armd::chain::ArmModel;
use armd::estimate::EstimateEntry;
use armd::kinematics::{self, Pose, Vec3};
use armd::motion::ActionStatus;
use armd::model::CameraMount;
use armd::{ArmConfig, ArmSupervisor};
use serde_json::{json, Value};

const DT: f64 = 0.02;
/// Motor angles of the cockpit inspect preset, J6 at its rest angle.
const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
/// The profile's arm model: motor angles -> FK / IK (B601-DM offsets).
const ARM: ArmModel = ArmModel::REBOT_DEV_ARM;
/// J7 where the jaws touch the test object (closed = 0, open = -5.7).
const OBJECT_J7: f32 = -1.5;

struct Object { centre: Vec3, half: [f64; 2], height: f64 }

#[derive(Clone, Debug)]
struct DepthSim {
    metric_model: bool,
    a0: f64,
    b0: f64,
    occluded_table: bool,
    occluded_above_z: Option<f64>,
    depth_conf: Option<f64>,
    jaw_clear: Option<bool>,
    length_px: Option<f64>,
    drift_per_frame: bool,
}

struct SimCamera {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    object: Object,
    label: String,
    visible: AtomicBool,
    enabled: AtomicBool,
    frame: AtomicU64,
    inference_calls: Mutex<Vec<bool>>,
    /// rebot-vision mode API; None = an older detector without `/api/mode`.
    vision: Mutex<Option<VisionMode>>,
    mode_calls: Mutex<Vec<VisionMode>>,
    /// `/api/mode` rejects YOLO modes (no model loaded).
    no_yolo: AtomicBool,
    /// Perception API 2: triggers name their pipelines.
    per_request: AtomicBool,
    camera_gate_latency: AtomicBool,
    camera_held: AtomicBool,
    camera_releases: AtomicU64,
    /// A timed-out trigger can publish a result later on the continuous results route.
    trigger_timeout: AtomicBool,
    stall_trigger: AtomicBool,
    latest_returns_late_frame: AtomicBool,
    trigger_calls: Mutex<Vec<Vec<String>>>,
    next_frame_calls: AtomicU64,
    /// The object moved by this much (m, base x, y) since the rig was built.
    shift: Mutex<[f64; 2]>,
    /// The object is turned 90 deg about world z (long side along world y).
    turned: AtomicBool,
    half_override: Mutex<Option<[f64; 2]>>,
    /// Every frame request fails (detector error).
    failing: AtomicBool,
    /// Frames keep arriving but were captured 30 s ago (a stalled camera behind a live API).
    stale: AtomicBool,
    /// Detector latency: each result arrives 120..250 ms after its capture.
    delayed: AtomicBool,
    /// The detector reports the long side's image angle: (base-frame direction of the long
    /// side (rad), angle_conf).
    angle: Mutex<Option<(f64, f64)>>,
    /// Boxes of the object's top face only, at this height above the table (m), instead of the
    /// whole 0.05 m box.
    top: Mutex<Option<f64>>,
    /// Target grasp width reported by the detector (pixels).
    pub width_px: Mutex<Option<f64>>,
    /// Alternating noise (deg) added to `angle_deg` between frames.
    pub angle_noise: Mutex<Option<f64>>,
    pub focus_calls: Mutex<Vec<(Option<String>, [f64; 4], u64)>>,
    pub focus_error: AtomicBool,
    pub depth_available: AtomicBool,
    pub depth_sim: Mutex<Option<DepthSim>>,
    /// `/api/mode` `model.kind` and `depth_model.metric` (grasp tasks).
    pub model_kind: Mutex<Option<String>>,
    pub depth_metric: AtomicBool,
    /// The provider's mode cannot be read (connection refused).
    pub mode_down: AtomicBool,
    /// Mode readings (`mode_info`, one `GET /api/mode` on the HTTP source).
    pub mode_info_calls: AtomicU64,
    /// `models` of the mode (None: a provider that cannot switch models, POST /api/models 404).
    pub models: Mutex<Option<grasp::ProviderModels>>,
    /// `POST /api/models` bodies; the reply when set (else 202 and the switch is applied).
    pub set_models_calls: Mutex<Vec<Value>>,
    pub set_models_reply: Mutex<Option<(u16, Value)>>,
    /// Frames report this `model_generation` instead of the models' generation.
    pub frame_generation: Mutex<Option<u64>>,
    /// The detector labels the object this instead of `label` (relabel seen close up).
    pub relabel: Mutex<Option<String>>,
    /// Further detections added to every frame.
    pub extra: Mutex<Vec<Detection>>,
    /// The object's box spans 0.98 of the image height about its centre (larger than the frame).
    pub fill: AtomicBool,
    /// Half-extent (normalised x, y) of the box while `fill` is set (default [0.15, 0.49]).
    pub fill_half: Mutex<[f64; 2]>,
    /// Mask angle (deg) and confidence reported while `fill` is set (the fill box's long axis).
    pub fill_angle: Mutex<Option<(f64, f64)>>,
}

impl SimCamera {
    /// YOLO boxes come out: inference on, and with the mode API a YOLO mode.
    fn yolo_running(&self) -> bool {
        match &*self.vision.lock().unwrap() {
            Some(v) => v.enabled && matches!(v.mode.as_str(), "yolo" | "both"),
            None => self.enabled.load(Ordering::SeqCst),
        }
    }
}

impl SimCamera {
    /// One frame through the measured pose.
    async fn frame_now(&self, pace_ms: u64) -> DetectionFrame {
        if pace_ms > 0 {
            tokio::time::sleep(Duration::from_millis(pace_ms)).await;
        }
        let captured = Instant::now();
        let q = self.sup.get_observation().await.positions;
        let pose = ARM.fk(&kinematics::q6(&q));

        let (mut disp_fg, mut disp_bg, mut depth_conf, mut length_px, mut jaw_clear) = (None, None, None, None, None);
        let mut depth = None;
        if let Some(ref sim) = *self.depth_sim.lock().unwrap() {
            let (a_eff, b_eff) = if sim.drift_per_frame && pose.p[2] < 0.20 {
                (sim.a0 * 1.6, sim.b0 - 0.35)
            } else {
                (sim.a0, sim.b0)
            };
            let table_z = 0.0;
            let mut table_samples = Vec::new();
            if !sim.occluded_table && !sim.occluded_above_z.is_some_and(|z| pose.p[2] > z) {
                for u in [20.0, 160.0, 320.0, 480.0, 620.0] {
                    for v in [10.0, 90.0, 180.0, 270.0, 350.0] {
                        if let Some(z_table) = self.cam.table_optical_depth(&pose, [u, v], table_z) {
                            let disp = ((1.0 / z_table) - b_eff) / a_eff;
                            table_samples.push([u, v, disp]);
                        }
                    }
                }
            }
            depth = Some(DepthFrameInfo {
                metric_model: sim.metric_model,
                table_samples,
            });

            let o = &self.object;
            let sh = *self.shift.lock().unwrap();
            let top_h = self.top.lock().unwrap().unwrap_or(o.height);
            let p_top_world = [o.centre[0] + sh[0], o.centre[1] + sh[1], table_z + top_h];

            let p_top_cam = kinematics::mat_vec(&kinematics::transpose(&self.cam.rotation(&pose)), &kinematics::sub(&p_top_world, &self.cam.origin(&pose)));
            let z_fg = p_top_cam[2];
            let z_bg = self.cam.project(&pose, &p_top_world)
                .and_then(|px| self.cam.table_optical_depth(&pose, px, table_z))
                .unwrap_or(z_fg + top_h);

            if z_fg > 0.05 && z_bg > z_fg {
                let d_fg = ((1.0 / z_fg) - b_eff) / a_eff;
                let d_bg = ((1.0 / z_bg) - b_eff) / a_eff;
                disp_fg = Some(d_fg);
                disp_bg = Some(d_bg);
                depth_conf = sim.depth_conf.or(Some(0.95));
                jaw_clear = sim.jaw_clear.or(Some(true));
                length_px = sim.length_px.or(Some(60.0));
            }
        }

        let mut detections = vec![Detection { label: "person".into(), score: 0.5, raw_score_valid: true, box_norm: [0.0, 0.0, 0.08, 0.1], angle_deg: None, angle_conf: None, grasp_width_px: None, mask_focus: false, disp_fg: None, disp_bg: None, depth_conf: None, length_px: None, jaw_clear: None, depth_angle_deg: None, depth_angle_conf: None, depth_width_px: None, contour_norm: None }];
        if self.visible.load(Ordering::SeqCst) {
            if let Some(mut b) = self.project_box(&pose) {
                if self.fill.load(Ordering::SeqCst) {
                    let c = [(b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0];
                    let [hx, hy] = *self.fill_half.lock().unwrap();
                    b = [(c[0] - hx).max(0.0), (c[1] - hy).max(0.0), (c[0] + hx).min(1.0), (c[1] + hy).min(1.0)];
                }
                let fill_angle = if self.fill.load(Ordering::SeqCst) { *self.fill_angle.lock().unwrap() } else { None };
                let (mut angle_deg, angle_conf) = match fill_angle.or_else(|| self.image_angle(&pose)) { Some((a, c)) => (Some(a), Some(c)), None => (None, None) };
                if let (Some(a), Some(noise)) = (angle_deg, *self.angle_noise.lock().unwrap()) {
                    let frame_id = self.frame.load(Ordering::SeqCst);
                    let sign = if frame_id.is_multiple_of(2) { 1.0 } else { -1.0 };
                    angle_deg = Some(a + sign * noise);
                }
                let grasp_width_px = *self.width_px.lock().unwrap();
                let label = self.relabel.lock().unwrap().clone().unwrap_or_else(|| self.label.clone());
                detections.push(Detection { label, score: 0.9, raw_score_valid: true, box_norm: b, angle_deg, angle_conf, grasp_width_px, mask_focus: false, disp_fg, disp_bg, depth_conf, length_px, jaw_clear, depth_angle_deg: None, depth_angle_conf: None, depth_width_px: None, contour_norm: None });
            }
        }
        detections.extend(self.extra.lock().unwrap().iter().cloned());
        let frame_id = self.frame.fetch_add(1, Ordering::SeqCst) + 1;
        if self.delayed.load(Ordering::SeqCst) {
            tokio::time::sleep(Duration::from_millis(120 + (frame_id * 37) % 131)).await;
        }
        let captured_at = if self.stale.load(Ordering::SeqCst) { captured - Duration::from_secs(30) } else { captured };
        let model_generation = (*self.frame_generation.lock().unwrap()).or_else(|| self.models.lock().unwrap().as_ref().map(|m| m.generation));
        DetectionFrame { frame_id, captured_at, policy_captured_at: Some(captured_at), image_size_px: self.cam.size, detections, depth, model_generation }
    }

    /// Image angle (deg, [-90, 90)) of the object's long side when the rig reports one.
    fn image_angle(&self, pose: &Pose) -> Option<(f64, f64)> {
        let (dir, conf) = (*self.angle.lock().unwrap())?;
        let o = &self.object;
        let sh = *self.shift.lock().unwrap();
        let top = self.top.lock().unwrap().unwrap_or(o.height);
        let c = [o.centre[0] + sh[0], o.centre[1] + sh[1], o.centre[2] + top];
        let p0 = self.cam.project(pose, &c)?;
        let p1 = self.cam.project(pose, &[c[0] + 0.02 * dir.cos(), c[1] + 0.02 * dir.sin(), c[2]])?;
        let a = (p1[1] - p0[1]).atan2(p1[0] - p0[0]).to_degrees();
        Some(((a + 90.0).rem_euclid(180.0) - 90.0, conf))
    }

    /// The detector's box: [`Self::project_box_whole`] clamped to the image; None when less
    /// than 4 px of it is inside the image along either axis.
    fn project_box(&self, pose: &Pose) -> Option<[f64; 4]> {
        let [x0, y0, x1, y1] = self.project_box_whole(pose)?;
        let [w, h] = self.cam.size;
        if x1.min(w) - x0.max(0.0) < 4.0 || y1.min(h) - y0.max(0.0) < 4.0 { return None; }
        Some([(x0 / w).clamp(0.0, 1.0), (y0 / h).clamp(0.0, 1.0), (x1 / w).clamp(0.0, 1.0), (y1 / h).clamp(0.0, 1.0)])
    }

    /// The object's whole image box (px), also past the image border.
    fn project_box_whole(&self, pose: &Pose) -> Option<[f64; 4]> {
        let o = &self.object;
        let sh = *self.shift.lock().unwrap();
        let half = { let h = self.half_override.lock().unwrap().unwrap_or(o.half); if self.turned.load(Ordering::SeqCst) { [h[1], h[0]] } else { h } };
        let o = Object { centre: [o.centre[0] + sh[0], o.centre[1] + sh[1], o.centre[2]], half, height: o.height };
        let zs = match *self.top.lock().unwrap() { Some(t) => vec![o.centre[2] + t], None => vec![o.centre[2], o.centre[2] + o.height] };
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for sx in [-1.0, 1.0] { for sy in [-1.0, 1.0] { for &z in &zs {
            let p = self.cam.project(pose, &[o.centre[0] + sx * o.half[0], o.centre[1] + sy * o.half[1], z])?;
            x0 = x0.min(p[0]); y0 = y0.min(p[1]); x1 = x1.max(p[0]); y1 = y1.max(p[1]);
        }}}
        Some([x0, y0, x1, y1])
    }
}

impl DetectionSource for SimCamera {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async move { Ok(self.enabled.load(Ordering::SeqCst)) })
    }
    fn set_inference(&self, enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async move {
            self.enabled.store(enabled, Ordering::SeqCst);
            self.inference_calls.lock().unwrap().push(enabled);
            Ok(())
        })
    }
    fn vision_mode(&self) -> BoxFuture<'_, Result<Option<VisionMode>, String>> {
        Box::pin(async move { Ok(self.vision.lock().unwrap().clone()) })
    }
    fn set_vision_mode(&self, m: &VisionMode) -> BoxFuture<'_, Result<(), String>> {
        let m = m.clone();
        Box::pin(async move {
            if self.no_yolo.load(Ordering::SeqCst) && matches!(m.mode.as_str(), "yolo" | "both") {
                return Err("detector returned 409 Conflict yolo unavailable".into());
            }
            self.mode_calls.lock().unwrap().push(m.clone());
            *self.vision.lock().unwrap() = Some(m);
            Ok(())
        })
    }
    fn next_frame(&self, _after: Option<u64>, wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            self.next_frame_calls.fetch_add(1, Ordering::SeqCst);
            if self.failing.load(Ordering::SeqCst) { return Err("detector returned 503".into()); }
            if self.latest_returns_late_frame.load(Ordering::SeqCst) {
                assert_eq!(wait_ms, 500);
                return Ok(Some(self.frame_now(20).await));
            }
            if !self.yolo_running() {
                tokio::time::sleep(Duration::from_millis(wait_ms)).await;
                return Ok(None);
            }
            Ok(Some(self.frame_now(5).await))
        })
    }
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async move {
            if self.mode_down.load(Ordering::SeqCst) { return Err("connection refused".into()); }
            Ok(self.per_request.load(Ordering::SeqCst))
        })
    }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        Box::pin(async move {
            self.mode_info_calls.fetch_add(1, Ordering::SeqCst);
            let mut m = ModeInfo::compose(self).await?;
            m.model_kind = self.model_kind.lock().unwrap().clone();
            m.yolo_available = !self.no_yolo.load(Ordering::SeqCst);
            m.depth_metric = self.depth_metric.load(Ordering::SeqCst);
            m.models = self.models.lock().unwrap().clone();
            Ok(m)
        })
    }
    fn set_models(&self, body: &Value) -> BoxFuture<'_, Result<(u16, Value), String>> {
        let body = body.clone();
        Box::pin(async move {
            self.set_models_calls.lock().unwrap().push(body.clone());
            if let Some(r) = self.set_models_reply.lock().unwrap().clone() { return Ok(r); }
            let mut models = self.models.lock().unwrap();
            let Some(m) = models.as_mut() else { return Ok((404, json!({"error": "not found"}))) };
            // applied at once (the swap's frame): the detector name is its kind
            if let Some(d) = body.get("detector") {
                m.resident.detector = d.as_str().map(str::to_string);
                *self.model_kind.lock().unwrap() = m.resident.detector.clone();
            }
            if let Some(d) = body.get("depth") {
                m.resident.depth = d.as_str().map(str::to_string);
                self.depth_available.store(m.resident.depth.is_some(), Ordering::SeqCst);
            }
            m.generation += 1;
            Ok((202, json!({"generation": m.generation})))
        })
    }
    fn depth_available(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async move { Ok(self.depth_available.load(Ordering::SeqCst)) })
    }
    fn set_mask_focus(&self, label: Option<String>, box_norm: [f64; 4], ttl_ms: u64) -> BoxFuture<'_, Result<(), String>> {
        if self.focus_error.load(Ordering::SeqCst) {
            return Box::pin(async { Err("simulated focus error".to_string()) });
        }
        self.focus_calls.lock().unwrap().push((label, box_norm, ttl_ms));
        Box::pin(async { Ok(()) })
    }
    fn trigger_with_focus(&self, pipelines: &'static [&'static str], wait_ms: u64, focus: Option<&armd::grasp::MaskFocus>) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        if let Some(f) = focus {
            if !self.focus_error.load(Ordering::SeqCst) {
                self.focus_calls.lock().unwrap().push((f.label.clone(), f.box_norm, f.ttl_ms));
            }
        }
        self.trigger(pipelines, wait_ms)
    }
    fn camera_hold(&self, client: &str, _ttl_ms: u64) -> BoxFuture<'_, Result<Option<grasp::CameraHoldTicket>, String>> {
        let ticket = grasp::CameraHoldTicket { id: client.to_owned(), instance_id: None };
        Box::pin(async move {
            if !self.camera_gate_latency.load(Ordering::SeqCst) {
                return Ok(None);
            }
            self.camera_held.store(true, Ordering::SeqCst);
            Ok(Some(ticket))
        })
    }
    fn camera_release(&self, ticket: &grasp::CameraHoldTicket, client: &str) -> BoxFuture<'_, Result<(), String>> {
        assert_eq!(ticket.id, client);
        Box::pin(async move {
            assert!(self.camera_held.swap(false, Ordering::SeqCst));
            self.camera_releases.fetch_add(1, Ordering::SeqCst);
            Ok(())
        })
    }
    fn tracking_trigger(&self, pipelines: &'static [&'static str], wait_ms: u64, focus: Option<&grasp::MaskFocus>) -> BoxFuture<'_, Result<grasp::FrameRead, String>> {
        let future = self.trigger_with_focus(pipelines, wait_ms, focus);
        Box::pin(async move { future.await.map(|frame| (frame, Some(1524.5))) })
    }
    fn trigger(&self, pipelines: &'static [&'static str], wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            self.trigger_calls.lock().unwrap().push(pipelines.iter().map(|p| p.to_string()).collect());
            if self.failing.load(Ordering::SeqCst) { return Err("detector returned 503".into()); }
            if self.no_yolo.load(Ordering::SeqCst) && pipelines.contains(&"yolo") {
                return Err("detector returned 409 Conflict yolo unavailable".into());
            }
            if self.stall_trigger.load(Ordering::SeqCst) {
                std::future::pending::<()>().await;
            }
            if self.camera_gate_latency.load(Ordering::SeqCst) {
                let latency_ms = if self.camera_held.load(Ordering::SeqCst) { 50 } else { 1200 };
                tokio::time::sleep(Duration::from_millis(wait_ms.min(latency_ms))).await;
                if wait_ms < latency_ms {
                    return Ok(None);
                }
            }
            if self.trigger_timeout.load(Ordering::SeqCst) {
                return Ok(None);
            }
            // runs whatever the global mode is: no continuous inference needed
            Ok(Some(self.frame_now(0).await))
        })
    }
}

struct Truth { tilt_deg: f64, rot_deg: f64, fx: f64, fy: f64, cx_off: f64, cy_off: f64, offset: Vec3, known_offset: bool }

impl Truth {
    fn same() -> Self { Self { tilt_deg: 0.0, rot_deg: 0.0, fx: 600.0, fy: 600.0, cx_off: 0.0, cy_off: 0.0, offset: [-0.06, 0.0, 0.04], known_offset: true } }
    fn cam(&self, setup: &GraspSetup) -> CamModel {
        CamModel {
            rec: kinematics::cam_mount(false, self.rot_deg, setup.camera_tilt_deg + self.tilt_deg),
            offset: self.offset, fx: self.fx, fy: self.fy,
            cx: setup.image_size_px[0] / 2.0 + self.cx_off, cy: setup.image_size_px[1] / 2.0 + self.cy_off,
            size: setup.image_size_px,
        }
    }
}

struct Rig { sup: Arc<ArmSupervisor>, sim: Arc<SimCamera>, object: Vec3, hold: Arc<AtomicBool>, ticker: tokio::task::JoinHandle<()> }

impl Drop for Rig {
    fn drop(&mut self) {
        self.ticker.abort();
    }
}

fn look_down_start(tilt_from_vertical_deg: f64, z: f64) -> ([f32; 7], Pose) {
    let r0 = grasp::look_down(&ARM.fk(&INSPECT).r);
    let p0 = ARM.fk(&INSPECT).p;
    let radial = kinematics::unit(&[p0[0], p0[1], 0.0]);
    let axis = [-radial[1], radial[0], 0.0];
    let r = kinematics::mat_mul(&kinematics::axis_r(&axis, tilt_from_vertical_deg.to_radians()), &r0);
    solve_start(Pose::new(r, [p0[0], p0[1], z]))
}

/// Start with the tool pitched `fraction` of the way from vertical to camera-down (mount `rec`).
fn pitched_start(rec: &kinematics::Mat3, fraction: f64, z: f64) -> ([f32; 7], Pose) {
    let r0 = grasp::look_down(&ARM.fk(&INSPECT).r);
    let w = kinematics::log_v(&kinematics::mul_t(&grasp::camera_down(&r0, rec), &r0));
    let r = kinematics::mat_mul(&kinematics::exp_r(&w.map(|v| v * fraction)), &r0);
    let p0 = ARM.fk(&INSPECT).p;
    solve_start(Pose::new(r, [p0[0], p0[1], z]))
}

fn solve_start(goal: Pose) -> ([f32; 7], Pose) {
    let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
    let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
    let mut q = INSPECT;
    for _ in 0..20 {
        let sol = ARM.solve_dls(&goal, &q, &lo, &hi, kinematics::PAR.w);
        q = sol.q;
        if sol.ok { break; }
    }
    let pose = ARM.fk(&q);
    assert!(kinematics::norm(&kinematics::sub(&pose.p, &goal.p)) < 2e-3, "start pose reachable");
    (std::array::from_fn(|i| if i < 6 { q[i] as f32 } else { 0.0 }), pose)
}

/// Supervisor at a look-down start pose, a ticker at 10x real time, the simulated camera
/// and the grip pixel calibrated with the true model (object under the jaws at approach height).
async fn rig(setup: GraspSetup, truth: Truth, start_tilt_deg: f64, offset_xy: [f64; 2], lease: bool) -> Rig {
    rig_mounted(setup, truth, 0.0, look_down_start(start_tilt_deg, 0.24), offset_xy, lease).await
}

/// [`rig`] with the controller's `camera_mount.rot_deg` and a given start (q, pose).
async fn rig_mounted(setup: GraspSetup, truth: Truth, mount_rot_deg: f32, start: ([f32; 7], Pose), offset_xy: [f64; 2], lease: bool) -> Rig {
    rig_driven(setup, truth, mount_rot_deg, start, offset_xy, lease, None).await
}

/// [`rig_mounted`] with a driver (and the collision guard on) when `arm` is given.
async fn rig_driven(setup: GraspSetup, truth: Truth, mount_rot_deg: f32, start: ([f32; 7], Pose), offset_xy: [f64; 2], lease: bool,
                    arm: Option<common::TestArm>) -> Rig {
    let mut config = ArmConfig::rebot_dm();
    if arm.is_some() { config.collision = Some(armd::collision::CollisionPolicy { enabled: true, ..Default::default() }); }
    // the controller knows the optical centre only when the truth says so (`Truth::same`)
    let offset_m = truth.known_offset.then(|| truth.offset.map(|v| v as f32));
    config.camera_mount = CameraMount { rot_deg: mount_rot_deg, tilt_deg: setup.camera_tilt_deg as f32, offset_m, ..CameraMount::default() };
    let sup = Arc::new(ArmSupervisor::new(config));
    let (q, start) = start;
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = lease;
        if let Some(arm) = &arm {
            arm.0.lock().unwrap().q = q;
            inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(arm.clone())));
        }
        { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        inner.commanded_positions = q.to_vec();
        inner.measured_positions = q.to_vec();
        inner.target_positions = q.to_vec();
        inner.set_grasp_setup(setup.clone());
    }
    let cam = truth.cam(&setup);
    // where the true camera's image centre meets the table
    let look = cam.plane_point(&start, [cam.cx, cam.cy], setup.table_z_m).expect("start view sees the table");
    let object = [look[0] + offset_xy[0], look[1] + offset_xy[1], setup.table_z_m];
    let sim = Arc::new(SimCamera {
        sup: sup.clone(), cam, object: Object { centre: object, half: [0.025, 0.015], height: 0.05 }, label: "cup".into(),
        visible: AtomicBool::new(true), enabled: AtomicBool::new(false), frame: AtomicU64::new(0), inference_calls: Mutex::new(Vec::new()),
        vision: Mutex::new(None), mode_calls: Mutex::new(Vec::new()), no_yolo: AtomicBool::new(false),
        camera_gate_latency: AtomicBool::new(false), camera_held: AtomicBool::new(false),
        camera_releases: AtomicU64::new(0), trigger_timeout: AtomicBool::new(false),
        latest_returns_late_frame: AtomicBool::new(false), stall_trigger: AtomicBool::new(false),
        per_request: AtomicBool::new(false), trigger_calls: Mutex::new(Vec::new()), next_frame_calls: AtomicU64::new(0),
        shift: Mutex::new([0.0; 2]), turned: AtomicBool::new(false), half_override: Mutex::new(None), failing: AtomicBool::new(false), stale: AtomicBool::new(false), delayed: AtomicBool::new(false),
        angle: Mutex::new(None), top: Mutex::new(None), width_px: Mutex::new(None), angle_noise: Mutex::new(None),
        focus_calls: Mutex::new(Vec::new()), focus_error: AtomicBool::new(false),
        depth_available: AtomicBool::new(false), depth_sim: Mutex::new(None),
        model_kind: Mutex::new(None), depth_metric: AtomicBool::new(false), mode_down: AtomicBool::new(false), mode_info_calls: AtomicU64::new(0),
        models: Mutex::new(None), set_models_calls: Mutex::new(Vec::new()), set_models_reply: Mutex::new(None), frame_generation: Mutex::new(None),
        relabel: Mutex::new(None), extra: Mutex::new(Vec::new()), fill: AtomicBool::new(false), fill_half: Mutex::new([0.15, 0.49]), fill_angle: Mutex::new(None),
    });
    let hold = Arc::new(AtomicBool::new(true));
    let (ticker_sup, hold_t) = (sup.clone(), hold.clone());
    let ticker = tokio::spawn(async move {
        let step_one = |ticker_sup: &Arc<ArmSupervisor>, hold_t: &Arc<AtomicBool>| {
            let ticker_sup = ticker_sup.clone();
            let hold_t = hold_t.clone();
            async move {
                ticker_sup.tick(DT).await;
                if hold_t.load(Ordering::SeqCst) {
                    // the jaws stop on the object while closing
                    let mut inner = ticker_sup.inner().write().await;
                    if inner.commanded_positions[6] > OBJECT_J7 && inner.measured_positions[6] >= OBJECT_J7 - 0.3 {
                        inner.measured_positions[6] = OBJECT_J7;
                        inner.measured_velocities[6] = 0.0;
                        inner.torques[6] = 0.3;
                    } else { inner.torques[6] = 0.0; }
                }
            }
        };
        loop {
            let moving = ticker_sup.inner().read().await.active_trajectory.is_some();
            if moving {
                for _ in 0..2 {
                    step_one(&ticker_sup, &hold_t).await;
                    if ticker_sup.inner().read().await.active_trajectory.is_none() { break; }
                }
                tokio::time::sleep(Duration::from_millis(1)).await;
            } else {
                tokio::time::sleep(Duration::from_millis(2)).await;
                step_one(&ticker_sup, &hold_t).await;
            }
        }
    });
    Rig { sup, sim, object, hold, ticker }
}

/// The grip pixel the user would record: the object's box centre with the object under the
/// jaw tips at approach height, at the approach orientation.
fn calibrate_grip(rig: &Rig, setup: &GraspSetup, start_r: &kinematics::Mat3) -> [f64; 2] {
    let r = grasp::look_down(start_r);
    let pose = Pose::new(r, [rig.object[0], rig.object[1], setup.table_z_m + setup.approach_height_m]);
    let b = rig.sim.project_box(&pose).expect("object visible under the jaws");
    grasp::box_centre(&b)
}

async fn start_pose(rig: &Rig) -> Pose { ARM.fk(&kinematics::q6(&rig.sup.get_observation().await.commanded_positions)) }

/// The box the user taps: the current simulated detection of the object.
async fn tap(rig: &Rig) -> Value {
    let pose = start_pose(rig).await;
    let b = rig.sim.project_box(&pose).expect("object visible at start");
    json!({"label": "cup", "box_norm": b, "frame_id": 1, "tag": "t"})
}

async fn wait_done(sup: &ArmSupervisor, id: u64, max_s: f64, mut each: impl FnMut(&armd::motion::ActionStatus)) -> armd::motion::ActionStatus {
    let deadline = Instant::now() + Duration::from_secs_f64(max_s);
    loop {
        assert!(Instant::now() < deadline, "grasp {id} still running: {:?}", sup.get_observation().await.action);
        let obs = sup.get_observation().await;
        let a = obs.action.clone().or(obs.previous_action.clone()).expect("action record");
        if a.id == id {
            each(&a);
            if !a.is_running() { return a; }
        } else if let Some(p) = obs.previous_action.filter(|p| p.id == id) { return p; }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
}

async fn wait_phase(sup: &ArmSupervisor, id: u64, phase: &str, needs_motion: Option<bool>) {
    let deadline = Instant::now() + Duration::from_secs(20);
    loop {
        assert!(Instant::now() < deadline, "phase {phase} not reached: {:?}", sup.get_observation().await.action);
        let obs = sup.get_observation().await;
        if let Some(a) = obs.action.as_ref() {
            let moving = obs.safety_state == armd::safety::SafetyState::Moving;
            if a.id == id && a.phase.as_deref() == Some(phase) && needs_motion.is_none_or(|m| m == moving) { return; }
            assert!(a.is_running(), "grasp ended before {phase}: {a:?}");
        }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
}

fn xy_err(p: &Vec3, o: &Vec3) -> f64 { (p[0] - o[0]).hypot(p[1] - o[1]) }

/// `oriented`: the detector reported an angle the grasp uses (conf >= `align_min_angle_conf`),
/// standing for an object turned off the world axes; its tests check the jaw direction themselves.
struct Outcome { status: armd::motion::ActionStatus, centred_err_m: f64, final_pose: Pose, turned: bool, oriented: bool }

async fn run_grasp(rig: &Rig) -> Outcome {
    let body = tap(rig).await;
    let (id, duration) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &body).await.expect("grasp accepted");
    assert!(duration > 5.0);
    let mut centred_err_m = f64::NAN;
    let sup = rig.sup.clone();
    let object = rig.object;
    let mut seen_align = false;
    let status = wait_done(&rig.sup, id, 40.0, |a| {
        if !seen_align && matches!(a.phase.as_deref(), Some("align" | "descend")) {
            seen_align = true;
            if let Ok(inner) = sup.inner().try_read() {
                centred_err_m = xy_err(&ARM.fk(&kinematics::q6(&inner.commanded_positions)).p, &object);
            }
        }
    }).await;
    let final_pose = start_pose(rig).await;
    if centred_err_m.is_nan() { centred_err_m = xy_err(&final_pose.p, &rig.object); }
    let min_conf = rig.sup.inner().read().await.grasp_setup().map_or(f64::INFINITY, |s| s.align_min_angle_conf);
    let oriented = rig.sim.angle.lock().unwrap().is_some_and(|(_, conf)| conf >= min_conf);
    Outcome { status, centred_err_m, final_pose, turned: rig.sim.turned.load(Ordering::SeqCst), oriented }
}

fn assert_holding_done(o: &Outcome, setup: &GraspSetup, object: &Vec3, max_err_m: f64) {
    let a = &o.status;
    assert_eq!((a.kind.as_str(), a.state.as_str()), ("grasp", "done"), "{a:?}");
    assert_eq!(a.holding, Some(true), "{a:?}");
    assert_eq!(a.phase.as_deref(), Some("done"));
    assert!(a.error_px.unwrap() <= setup.centre_tol_px as f32, "{a:?}");
    let err = xy_err(&o.final_pose.p, object);
    assert!(err <= max_err_m, "final TCP xy error {:.2} mm", err * 1000.0);
    assert!((o.final_pose.p[2] - (setup.table_z_m + setup.lift_height_m)).abs() < 2e-3, "lifted: z {}", o.final_pose.p[2]);
    assert!(kinematics::column(&o.final_pose.r, 0)[2] < -0.99, "tool axis vertical");
    if !o.oriented { assert_jaws_across_short_side(&o.final_pose, o.turned); }
}

/// The jaws (end_link y) close along the object's short side in the world: world y for the
/// object as placed (50 x 30 mm along x / y), world x when it is turned.
fn assert_jaws_across_short_side(pose: &Pose, turned: bool) {
    let jaw = kinematics::column(&pose.r, 1);
    let along = if turned { jaw[0] } else { jaw[1] };
    assert!(along.abs() > 0.99, "jaw axis {jaw:?} not across the short side (turned {turned})");
}

/// J6 alignment in world terms: with the object as placed and turned by 90 deg, the grasp
/// ends with the jaws across the short side; the align phase runs only for the orientation
/// where the start heading has them across the long side.
#[tokio::test]
async fn grasp_align_closes_the_jaws_across_the_short_side() {
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    let mut aligned = Vec::new();
    for turned in [false, true] {
        let rig = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
        rig.sim.turned.store(turned, Ordering::SeqCst);
        let start = start_pose(&rig).await;
        let start_jaw = kinematics::column(&start.r, 1);
        let mut s = setup.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start.r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        let body = tap(&rig).await;
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &body).await.expect("grasp accepted");
        let mut saw_align = false;
        let status = wait_done(&rig.sup, id, 40.0, |a| { saw_align |= a.phase.as_deref() == Some("align") && a.is_running(); }).await;
        let final_pose = start_pose(&rig).await;
        let j6 = rig.sup.inner().read().await.commanded_positions[5];
        println!("turned {turned}: {} {:?}, start jaw {start_jaw:?}, final jaw {:?}, J6 motor {j6:.3}", status.state, status.code, kinematics::column(&final_pose.r, 1));
        assert_eq!((status.state.as_str(), status.holding), ("done", Some(true)), "{status:?}");
        assert_jaws_across_short_side(&final_pose, turned);
        aligned.push(saw_align);
    }
    assert_ne!(aligned[0], aligned[1], "exactly one orientation needs the J6 turn: {aligned:?}");
}

#[tokio::test]
async fn grasp_converges_from_offsets() {
    // controller model = truth; camera tilted 20 deg toward the jaws
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    for offset in [[0.0, 0.0], [0.03, 0.02], [-0.025, 0.03], [0.02, -0.035]] {
        let rig = rig(setup.clone(), Truth::same(), 0.0, offset, false).await;
        let start_r = start_pose(&rig).await.r;
        let mut s = setup.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        let o = run_grasp(&rig).await;
        println!("converge offset {:?}: {} {:?}, iterations {:?}, final pixel error {:.2} px, centred xy error {:.2} mm, final xy error {:.2} mm",
            offset, o.status.state, o.status.code, o.status.iteration, o.status.error_px.unwrap_or(f32::NAN), o.centred_err_m * 1000.0, xy_err(&o.final_pose.p, &rig.object) * 1000.0);
        assert_holding_done(&o, &s, &rig.object, 0.004);
        assert_eq!(*rig.sim.inference_calls.lock().unwrap(), vec![true, false], "inference enabled for the grasp, then restored");
    }
}

#[tokio::test]
async fn grasp_converges_with_wrong_intrinsics_and_mount() {
    // controller: fx = fy = 600, centred principal point, optical centre at the tip (unknown),
    // tilt -8 (toward the jaws); truth: fx 690 / fy 560, principal point off by (+14, -9) px,
    // tilt -11, rot 5 deg, camera 6 cm behind and 4 cm above the tip
    let setup = GraspSetup { camera_tilt_deg: -8.0, ..GraspSetup::default() };
    for (start_tilt, offset) in [(0.0, [0.02, 0.025]), (20.0, [-0.02, 0.0])] {
        let truth = Truth { tilt_deg: -3.0, rot_deg: 5.0, fx: 690.0, fy: 560.0, cx_off: 14.0, cy_off: -9.0, offset: [-0.06, 0.0, 0.04], known_offset: false };
        let rig = rig(setup.clone(), truth, start_tilt, offset, false).await;
        let start_r = start_pose(&rig).await.r;
        let mut s = setup.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        let o = run_grasp(&rig).await;
        println!("wrong model start tilt {start_tilt} offset {:?}: {} {:?}, grip pixel {:?}, iterations {:?}, final pixel error {:.2} px, centred xy error {:.2} mm, final xy error {:.2} mm",
            offset, o.status.state, o.status.code, s.grip_pixel_norm, o.status.iteration, o.status.error_px.unwrap_or(f32::NAN), o.centred_err_m * 1000.0, xy_err(&o.final_pose.p, &rig.object) * 1000.0);
        assert_holding_done(&o, &s, &rig.object, 0.005);
        assert!(o.status.iteration.unwrap() >= 1, "closed loop corrected the coarse estimate");
    }
}

#[tokio::test]
async fn grasp_fails_target_lost_and_restores_inference() {
    let setup = GraspSetup::default();
    let rig = rig(setup, Truth::same(), 0.0, [0.01, 0.01], false).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, "centring", None).await;
    rig.sim.visible.store(false, Ordering::SeqCst);
    let t = Instant::now();
    let a = wait_done(&rig.sup, id, 10.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("TARGET_LOST")), "{a:?}");
    assert!(t.elapsed() < Duration::from_secs(3), "lost within the timeout: {:?}", t.elapsed());
    assert!(!rig.sim.enabled.load(Ordering::SeqCst), "inference restored to off");
    assert_idle_after(&rig.sup, id).await;
}

#[tokio::test]
async fn grasp_fails_centring_when_iterations_run_out() {
    let setup = GraspSetup { max_iterations: 1, servo_gain: 0.2, ..GraspSetup::default() };
    let rig = rig(setup.clone(), Truth::same(), 0.0, [0.03, 0.03], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    // grip pixel far from where the object lands after the coarse approach
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    s.grip_pixel_norm[0] = (s.grip_pixel_norm[0] + 0.15).min(1.0);
    rig.sup.inner().write().await.set_grasp_setup(s);
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    let a = wait_done(&rig.sup, id, 20.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("CENTRING_FAILED")), "{a:?}");
    assert_eq!(a.iteration, Some(1));
}

#[tokio::test]
async fn grasp_not_holding_reopens_and_lifts() {
    let setup = GraspSetup::default();
    let rig = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    rig.hold.store(false, Ordering::SeqCst);
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    let o = run_grasp(&rig).await;
    let a = &o.status;
    assert_eq!((a.state.as_str(), a.code.as_deref(), a.holding), ("failed", Some("NOT_HOLDING"), Some(false)), "{a:?}");
    let inner = rig.sup.inner().read().await;
    let open = inner.config.gripper_policy.as_ref().unwrap().open_rad;
    assert!((inner.commanded_positions[6] - open).abs() < 0.3, "jaws reopened: {}", inner.commanded_positions[6]);
    assert!((o.final_pose.p[2] - (s.table_z_m + s.lift_height_m)).abs() < 2e-3, "lifted");
}

/// No grasp motion remains and the arm holds still.
async fn assert_idle_after(sup: &ArmSupervisor, id: u64) {
    tokio::time::sleep(Duration::from_millis(100)).await;
    let obs0 = sup.get_observation().await;
    assert!(!obs0.action.as_ref().is_some_and(|a| a.id == id && a.is_running()), "grasp run cleared: {:?}", obs0.action);
    assert_ne!(obs0.safety_state, armd::safety::SafetyState::Moving, "no grasp motion left");
    let q0 = obs0.commanded_positions;
    tokio::time::sleep(Duration::from_millis(400)).await;
    let obs1 = sup.get_observation().await;
    if obs1.safety_state != armd::safety::SafetyState::Moving {
        let moved = q0.iter().zip(&obs1.commanded_positions).map(|(a, b)| (a - b).abs()).fold(0.0f32, f32::max);
        assert!(moved < 1e-3, "orchestrator issued no motion after the end ({moved} rad)");
    }
}

async fn cancel_case(phase: &str, moving: Option<bool>, cancel: impl AsyncFnOnce(&Rig)) -> armd::motion::ActionStatus {
    let rig = rig(GraspSetup::default(), Truth::same(), 0.0, [0.02, 0.0], false).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, phase, moving).await;
    let t = Instant::now();
    cancel(&rig).await;
    let a = wait_done(&rig.sup, id, 2.0, |_| {}).await;
    assert!(t.elapsed() < Duration::from_millis(500), "prompt: {:?}", t.elapsed());
    assert_idle_after(&rig.sup, id).await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    assert!(!rig.sim.enabled.load(Ordering::SeqCst), "inference restored");
    a
}

#[tokio::test]
async fn grasp_stop_during_motion_and_between_motions() {
    let a = cancel_case("approach", Some(true), async |rig: &Rig| {
        let mut inner = rig.sup.inner().write().await;
        inner.stop_motion();
        inner.request_macro_stop();
    }).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("cancelled", Some("STOPPED")), "{a:?}");
    let a = cancel_case("centring", Some(false), async |rig: &Rig| {
        let mut inner = rig.sup.inner().write().await;
        inner.stop_motion();
        inner.request_macro_stop();
    }).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("cancelled", Some("STOPPED")), "{a:?}");
}

#[tokio::test]
async fn grasp_estop_ends_it() {
    let a = cancel_case("approach", Some(true), async |rig: &Rig| { rig.sup.trigger_e_stop().await; }).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("ESTOP_ACTIVE")), "{a:?}");
}

#[tokio::test]
async fn grasp_superseded_by_jog() {
    let a = cancel_case("centring", Some(false), async |rig: &Rig| {
        let mut inner = rig.sup.inner().write().await;
        let mut q = inner.commanded_positions.clone();
        q[0] += 0.02;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, q, None, None)) } }.unwrap();
    }).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("cancelled", Some("SUPERSEDED")), "{a:?}");
}

#[tokio::test]
async fn grasp_rejects_servo_frames_while_running() {
    let rig = rig(GraspSetup::default(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, "centring", Some(false)).await;
    let mut inner = rig.sup.inner().write().await;
    let q = inner.commanded_positions.clone();
    let epoch = inner.safety.epoch_id();
    assert_eq!({ let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, q, epoch)) } }, Err(armd::SafetyError::MotionBusy));
}

// ---- WS: ack, lease loss, workspace rejection, setup ----

struct GraspMockState {
    q: [f32; 7],
    prev_j7: f32,
    torqued: bool,
}

#[derive(Clone)]
struct GraspMockDriver {
    state: Arc<Mutex<GraspMockState>>,
    hold: Arc<AtomicBool>,
}

impl armd::driver::ArmDriver for GraspMockDriver {
    fn capabilities(&self) -> armd::driver::DriverCapabilities {
        armd::driver::DriverCapabilities {
            torque_feedback: true,
            temperature_feedback: true,
            ..Default::default()
        }
    }
    fn enable_state(&self) -> armd::driver::EnableState {
        if self.state.lock().unwrap().torqued {
            armd::driver::EnableState::Enabled
        } else {
            armd::driver::EnableState::Disabled
        }
    }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { self.state.lock().unwrap().torqued }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::from_millis(1)); 7] }
    fn read_cached_joint_states_into(&self, out: &mut Vec<armd::model::JointState>) -> Option<()> {
        let mut s = self.state.lock().unwrap();
        let (j7_pos, j7_torque) = if self.hold.load(Ordering::SeqCst)
            && s.q[6] > OBJECT_J7
            && s.prev_j7 >= OBJECT_J7 - 0.3
        {
            (OBJECT_J7, 0.3)
        } else {
            (s.q[6], 0.0)
        };
        s.prev_j7 = j7_pos;
        out.clear();
        for i in 0..7 {
            out.push(armd::model::JointState {
                position: if i == 6 { j7_pos } else { s.q[i] },
                velocity: 0.0,
                temperature: 30.0,
                torque: if i == 6 { j7_torque } else { 0.0 },
            });
        }
        Some(())
    }
    fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> {
        let mut out = Vec::with_capacity(7);
        self.read_cached_joint_states_into(&mut out);
        Ok(out)
    }
    fn write_joint_targets(&mut self, targets: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> {
        let mut s = self.state.lock().unwrap();
        for (i, t) in targets.iter().enumerate().take(7) {
            s.q[i] = t.position;
        }
        Ok(())
    }
    fn set_torque(&mut self, enabled: bool) -> Result<(), armd::driver::ArmDriverError> {
        self.state.lock().unwrap().torqued = enabled;
        Ok(())
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> { Some(self) }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> { Some(self) }
}

impl armd::driver::rt_contract::RtDriverExt for GraspMockDriver {
    fn startup_probe(
        &mut self,
        _deadline: Instant,
        axes: &mut [armd::driver::rt_contract::AxisProbe],
    ) -> armd::driver::rt_contract::ProbeReport {
        use armd::driver::rt_contract::*;
        let torqued = self.state.lock().unwrap().torqued;
        axes.fill(AxisProbe::Answered {
            torque: if torqued { TorqueReg::On } else { TorqueReg::Off },
            fault: None,
            mode: None,
            position_fresh: true,
            at: Instant::now(),
        });
        ProbeReport::PASSIVE
    }
    fn rt_io_bounds(&self) -> armd::driver::rt_contract::RtIoBounds {
        use armd::driver::rt_contract::*;
        RtIoBounds {
            unit: IoUnit::CanFrame,
            max_tx_per_release: 16,
            max_rx_per_release: 16,
            worst_unit_time: Duration::from_micros(500),
            axis_watchdog: None,
            stall_limit: Duration::from_millis(100),
            evidence_reads_required: 1,
            exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
        }
    }
    fn begin_release(&mut self, _io: armd::driver::rt_contract::ReleaseIo) {}
    fn end_release(&mut self) -> armd::driver::rt_contract::ReleaseIoUsed {
        armd::driver::rt_contract::ReleaseIoUsed { rx: 0, tx: 0, rx_drained: true }
    }
    fn torque_evidence_into(&self, out: &mut [armd::driver::rt_contract::TorqueEvidence]) -> usize {
        use armd::driver::rt_contract::*;
        let n = 7usize.min(out.len());
        let state = if self.state.lock().unwrap().torqued { TorqueReg::On } else { TorqueReg::Off };
        out[..n].fill(TorqueEvidence {
            state,
            request_seq: 1,
            last_torque_tx_seq: 1,
            at: Some(Instant::now()),
            reads: 1,
        });
        n
    }
    fn write_stop_hold(&mut self, hold: &[armd::driver::JointTarget]) -> Result<armd::driver::rt_contract::StopOutput, armd::driver::ArmDriverError> {
        let mask = (1u64 << hold.len()) - 1;
        Ok(armd::driver::rt_contract::StopOutput::Sent { mask })
    }
}

struct WsRig {
    rig: Rig,
    ws: common::TestSocket,
    generation: u64,
    epoch: u64,
    addr: std::net::SocketAddr,
    _exec: Option<armd::rt_core::executor::RtExecutorHandle>,
    server: Option<tokio::task::JoinHandle<()>>,
}

impl Drop for WsRig {
    fn drop(&mut self) {
        if let Some(s) = self.server.take() { s.abort(); }
        if let Some(h) = self._exec.take() { h.stop_and_join(); }
    }
}

async fn ws_rig_exec_from(
    setup: GraspSetup,
    truth: Truth,
    mount_rot_deg: f32,
    start: ([f32; 7], Pose),
    offset_xy: [f64; 2],
    setup_path: Option<std::path::PathBuf>,
) -> WsRig {
    let mut config = ArmConfig { lease_timeout_ms: 120_000, ..ArmConfig::rebot_dm() };
    let offset_m = truth.known_offset.then(|| truth.offset.map(|v| v as f32));
    config.camera_mount = CameraMount { rot_deg: mount_rot_deg, tilt_deg: setup.camera_tilt_deg as f32, offset_m, ..CameraMount::default() };
    let (q, start_pose_val) = start;
    let hold = Arc::new(AtomicBool::new(true));
    let drv = GraspMockDriver {
        state: Arc::new(Mutex::new(GraspMockState { q, prev_j7: q[6], torqued: false })),
        hold: hold.clone(),
    };
    let sup = Arc::new(ArmSupervisor::new(config).with_driver(Box::new(drv)));
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = q.to_vec();
        inner.measured_positions = q.to_vec();
        inner.target_positions = q.to_vec();
        inner.set_grasp_setup(setup.clone());
    }
    let cam = truth.cam(&setup);
    let look = cam.plane_point(&start_pose_val, [cam.cx, cam.cy], setup.table_z_m).expect("start view sees the table");
    let object = [look[0] + offset_xy[0], look[1] + offset_xy[1], setup.table_z_m];
    let sim = Arc::new(SimCamera {
        sup: sup.clone(), cam, object: Object { centre: object, half: [0.025, 0.015], height: 0.05 }, label: "cup".into(),
        visible: AtomicBool::new(true), enabled: AtomicBool::new(false), frame: AtomicU64::new(0), inference_calls: Mutex::new(Vec::new()),
        vision: Mutex::new(None), mode_calls: Mutex::new(Vec::new()), no_yolo: AtomicBool::new(false),
        camera_gate_latency: AtomicBool::new(false), camera_held: AtomicBool::new(false),
        camera_releases: AtomicU64::new(0), trigger_timeout: AtomicBool::new(false),
        latest_returns_late_frame: AtomicBool::new(false), stall_trigger: AtomicBool::new(false),
        per_request: AtomicBool::new(false), trigger_calls: Mutex::new(Vec::new()), next_frame_calls: AtomicU64::new(0),
        shift: Mutex::new([0.0; 2]), turned: AtomicBool::new(false), half_override: Mutex::new(None), failing: AtomicBool::new(false), stale: AtomicBool::new(false), delayed: AtomicBool::new(false),
        angle: Mutex::new(None), top: Mutex::new(None), width_px: Mutex::new(None), angle_noise: Mutex::new(None),
        focus_calls: Mutex::new(Vec::new()), focus_error: AtomicBool::new(false),
        depth_available: AtomicBool::new(false), depth_sim: Mutex::new(None),
        model_kind: Mutex::new(None), depth_metric: AtomicBool::new(false), mode_down: AtomicBool::new(false), mode_info_calls: AtomicU64::new(0),
        models: Mutex::new(None), set_models_calls: Mutex::new(Vec::new()), set_models_reply: Mutex::new(None), frame_generation: Mutex::new(None),
        relabel: Mutex::new(None), extra: Mutex::new(Vec::new()), fill: AtomicBool::new(false), fill_half: Mutex::new([0.15, 0.49]), fill_angle: Mutex::new(None),
    });
    let exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start RT executor");
    let deps = GraspDeps { source: sim.clone(), setup_path };
    let router = armd::api::create_router_with(sup.clone(), armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(), deps, armd::OperatorAuth::disabled());
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let srv = tokio::spawn(async move { let _ = axum::serve(listener, router).await; });
    let (mut ws, generation) = common::controller(addr).await;
    let epoch = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let ack = common::rpc(&mut ws, generation, epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let epoch = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let ticker = tokio::spawn(async {});
    let rig = Rig { sup, sim, object, hold, ticker };
    WsRig { rig, ws, generation, epoch, addr, _exec: Some(exec), server: Some(srv) }
}

async fn ws_rig(setup_path: Option<std::path::PathBuf>) -> WsRig {
    ws_rig_exec_from(GraspSetup::default(), Truth::same(), 0.0, look_down_start(0.0, 0.24), [0.0, 0.0], setup_path).await
}

async fn ws_rig_on(rig: Rig, setup_path: Option<std::path::PathBuf>) -> WsRig {
    let deps = GraspDeps { source: rig.sim.clone(), setup_path };
    let router = armd::api::create_router_with(rig.sup.clone(), armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(), deps, armd::OperatorAuth::disabled());
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let srv = tokio::spawn(async move { let _ = axum::serve(listener, router).await; });
    let (ws, generation) = common::controller(addr).await;
    let epoch = rig.sup.get_observation().await.epoch_id;
    WsRig { rig, ws, generation, epoch, addr, _exec: None, server: Some(srv) }
}

async fn heartbeat_until_done(w: &mut WsRig, id: u64, max_s: f64) -> Value {
    let deadline = Instant::now() + Duration::from_secs_f64(max_s);
    let mut last_hb = Instant::now() - Duration::from_secs(1);
    loop {
        assert!(Instant::now() < deadline, "grasp not finished: {:?}", w.rig.sup.get_observation().await.action);
        if last_hb.elapsed() > Duration::from_millis(200) {
            common::send(&mut w.ws, json!({"type":"heartbeat", "generation":w.generation, "epoch_id":w.epoch})).await;
            common::drain(&mut w.ws, 5).await;
            last_hb = Instant::now();
        }
        let obs = w.rig.sup.get_observation().await;
        for a in [obs.action, obs.previous_action].into_iter().flatten() {
            if a.id == id && !a.is_running() { return serde_json::to_value(a).unwrap(); }
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

async fn wait_phase_ws(w: &mut WsRig, id: u64, phase: &str, needs_motion: Option<bool>) {
    let deadline = Instant::now() + Duration::from_secs(30);
    let mut last_hb = Instant::now() - Duration::from_secs(1);
    loop {
        assert!(Instant::now() < deadline, "phase {phase} not reached: {:?}", w.rig.sup.get_observation().await.action);
        if last_hb.elapsed() > Duration::from_millis(200) {
            common::send(&mut w.ws, json!({"type":"heartbeat", "generation":w.generation, "epoch_id":w.epoch})).await;
            last_hb = Instant::now();
        }
        common::drain(&mut w.ws, 2).await;
        let obs = w.rig.sup.get_observation().await;
        if let Some(a) = obs.action.as_ref() {
            let moving = obs.safety_state == armd::safety::SafetyState::Moving;
            if a.id == id && a.phase.as_deref() == Some(phase) && needs_motion.is_none_or(|m| m == moving) { return; }
            assert!(a.is_running(), "grasp ended before {phase}: {a:?}");
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

#[tokio::test]
async fn ws_grasp_acks_and_runs_to_done() {
    let mut w = ws_rig(None).await;
    let start_r = start_pose(&w.rig).await.r;
    let mut s = GraspSetup::default();
    s.grip_pixel_norm = calibrate_grip(&w.rig, &s, &start_r);
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"grip_pixel_norm": s.grip_pixel_norm})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    assert!(ack.get("persisted").is_none(), "no setup file configured");
    let body = tap(&w.rig).await;
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let id = ack["action_id"].as_u64().unwrap();
    assert!(ack["expected_duration_s"].as_f64().unwrap() > 5.0);
    let a = heartbeat_until_done(&mut w, id, 60.0).await;
    assert_eq!((a["kind"].as_str(), a["state"].as_str(), a["holding"].as_bool(), a["tag"].as_str()), (Some("grasp"), Some("done"), Some(true), Some("t")), "{a}");
    let obs = w.rig.sup.get_observation().await;
    assert!((obs.commanded_positions[6] - OBJECT_J7).abs() < 0.3, "commanded J7 holds the grip: {}", obs.commanded_positions[6]);
}

#[tokio::test]
async fn ws_grasp_lease_loss_cancels() {
    let mut w = ws_rig(None).await;
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", tap(&w.rig).await).await;
    let id = ack["action_id"].as_u64().expect("ack");
    wait_phase_ws(&mut w, id, "approach", Some(true)).await;
    let t = Instant::now();
    let reply = common::ws_reply(&mut w.ws, json!({"type":"release_lease", "generation":w.generation}), &["lease_released"]).await;
    assert_eq!(reply["success"], true);
    let a = wait_done(&w.rig.sup, id, 2.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("cancelled", Some("LEASE_LOST")), "{a:?}");
    assert!(t.elapsed() < Duration::from_millis(500));
    assert_idle_after(&w.rig.sup, id).await;
}

#[tokio::test]
async fn ws_grasp_stop_command_cancels() {
    let mut w = ws_rig(None).await;
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", tap(&w.rig).await).await;
    let id = ack["action_id"].as_u64().expect("ack");
    wait_phase_ws(&mut w, id, "centring", Some(false)).await;
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/motion/stop", json!({})).await;
    assert_eq!(ack["type"], "command_ack");
    let a = wait_done(&w.rig.sup, id, 2.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("cancelled", Some("STOPPED")), "{a:?}");
    assert_idle_after(&w.rig.sup, id).await;
}

#[tokio::test]
async fn ws_grasp_rejects_workspace_and_bad_requests() {
    let mut w = ws_rig(None).await;
    // approach height below the workspace floor
    let mut body = tap(&w.rig).await;
    body["overrides"] = json!({"table_z_m": -0.3, "approach_height_m": 0.1});
    let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
    assert_eq!((reply["type"].as_str(), reply["code"].as_str(), reply["status"].as_u64()), (Some("command_reject"), Some("WORKSPACE_VIOLATION"), Some(422)), "{reply}");
    assert!(w.rig.sup.get_observation().await.action.is_none(), "no action started");
    for bad in [json!({"label": "cup"}), json!({"label": "cup", "box_norm": [0.5, 0.5, 0.4, 0.6]}),
                json!({"label": "cup", "box_norm": [0.1, 0.1, 0.2, 0.2], "overrides": {"bogus": 1}})] {
        let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", bad).await;
        assert_eq!((reply["code"].as_str(), reply["status"].as_u64()), (Some("INVALID_COMMAND"), Some(400)), "{reply}");
    }
}

#[tokio::test]
async fn grasp_setup_get_reports_camera_down_acquisition() {
    let mut w = ws_rig(None).await;
    let get = |addr| async move { reqwest::get(format!("http://{addr}/api/v1/grasp/setup")).await.unwrap().json::<Value>().await.unwrap() };
    let v = get(w.addr).await;
    assert_eq!((v["camera_down"].clone(), v.get("camera_down_error")), (json!(false), None), "auto, level mount: grip pixel {v}");
    for (patch, want) in [(json!({"camera_tilt_deg": -36.995}), true), (json!({"acquire_camera_down": "off"}), false), (json!({"acquire_camera_down": "auto", "camera_tilt_deg": 4.0}), false)] {
        let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", patch.clone()).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        assert_eq!(get(w.addr).await["camera_down"], json!(want), "{patch}");
    }
    // "on" without a lens centre: grasps are refused, the GET says why
    let truth = Truth { known_offset: false, ..Truth::same() };
    let mut w = ws_rig_exec_from(GraspSetup::default(), truth, 0.0, look_down_start(0.0, 0.24), [0.0, 0.0], None).await;
    assert_eq!(get(w.addr).await["camera_down"], json!(false), "auto without a lens centre");
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"acquire_camera_down": "on"})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let v = get(w.addr).await;
    assert!(v["camera_down"].is_null() && v["camera_down_error"].as_str().is_some_and(|e| e.contains("offset_m")), "{v}");
}

#[tokio::test]
async fn grasp_setup_persists_round_trip() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("sub").join("grasp_setup.json");
    let mut w = ws_rig(Some(path.clone())).await;
    // the capture needs closed jaws held still for 0.2 s: no simulated object between the
    // jaws (the ticker's hold opens them to OBJECT_J7), and the still window filled
    w.rig.hold.store(false, Ordering::SeqCst);
    let until = Instant::now() + Duration::from_secs(5);
    loop {
        if w.rig.sup.get_observation().await.positions[6].abs() < 1e-3 {
            break;
        }
        assert!(Instant::now() < until, "the arm did not settle with closed jaws");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    tokio::time::sleep(Duration::from_millis(250)).await;
    let tcp_z = start_pose(&w.rig).await.p[2];
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup",
        json!({"table_z_from_tcp": true, "grip_pixel_norm": [0.42, 0.71], "approach_height_m": 0.17, "camera_tilt_deg": 25.0})).await;
    assert_eq!((ack["type"].as_str(), ack["persisted"].as_bool()), (Some("command_ack"), Some(true)), "{ack}");
    assert!((ack["setup"]["table_z_m"].as_f64().unwrap() - tcp_z).abs() < 1e-3);
    let schema = w.rig.sup.get_schema().await;
    assert_eq!(schema.camera_mount.tilt_deg, 25.0, "tilt updates the camera mount");
    // REST read
    let v: Value = reqwest::get(format!("http://{}/api/v1/grasp/setup", w.addr)).await.unwrap().json().await.unwrap();
    assert_eq!(v["setup"]["grip_pixel_norm"], json!([0.42, 0.71]));
    // invalid update is rejected and leaves the file alone
    let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"grasp_height_m": -1.0})).await;
    assert_eq!(reply["code"], "INVALID_COMMAND", "{reply}");
    // a fresh supervisor loads the file
    let fresh = ArmSupervisor::new(ArmConfig::rebot_dm());
    grasp::load_into(&fresh, &path).await;
    let loaded = fresh.inner().read().await.grasp_setup().unwrap();
    assert_eq!(loaded.grip_pixel_norm, [0.42, 0.71]);
    assert_eq!((loaded.approach_height_m, loaded.camera_tilt_deg), (0.17, 25.0));
    assert!((loaded.table_z_m - tcp_z).abs() < 1e-3);
    // missing and invalid files keep the defaults
    let base = GraspSetup::default();
    assert_eq!(grasp::load_setup(&dir.path().join("none.json"), &base), (base.clone(), grasp::LoadOutcome::Missing));
    for text in ["{not json", "{\"grasp_height_m\": 5}", "{\"unknown\": 1}", "[1,2]"] {
        let bad = dir.path().join("bad.json");
        std::fs::write(&bad, text).unwrap();
        let (s, outcome) = grasp::load_setup(&bad, &base);
        assert_eq!(s, base);
        assert!(matches!(outcome, grasp::LoadOutcome::Invalid(_)), "{text}: {outcome:?}");
    }
    // a partial file overrides only its fields
    let part = dir.path().join("part.json");
    std::fs::write(&part, "{\"lift_height_m\": 0.2}").unwrap();
    let (s, outcome) = grasp::load_setup(&part, &base);
    assert_eq!((s.lift_height_m, s.approach_height_m, outcome), (0.2, base.approach_height_m, grasp::LoadOutcome::Loaded));
}

fn vm(mode: &str, enabled: bool) -> VisionMode { VisionMode { mode: mode.into(), enabled } }

#[test]
fn grasp_mode_adds_yolo_and_keeps_aruco() {
    assert_eq!(grasp::grasp_mode("off"), "yolo");
    assert_eq!(grasp::grasp_mode("yolo"), "yolo");
    assert_eq!(grasp::grasp_mode("aruco"), "both");
    assert_eq!(grasp::grasp_mode("both"), "both");
}

#[tokio::test]
async fn grasp_ensures_vision_mode_and_restores_it() {
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    for (before, during) in [(vm("aruco", false), vm("both", true)), (vm("off", false), vm("yolo", true)), (vm("yolo", false), vm("yolo", true))] {
        let rig = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
        let start_r = start_pose(&rig).await.r;
        let mut s = setup.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        *rig.sim.vision.lock().unwrap() = Some(before.clone());
        let o = run_grasp(&rig).await;
        assert_holding_done(&o, &s, &rig.object, 0.004);
        assert_eq!(*rig.sim.mode_calls.lock().unwrap(), vec![during, before.clone()], "mode for the grasp, then the previous one");
        assert_eq!(rig.sim.vision.lock().unwrap().clone(), Some(before));
        assert!(rig.sim.inference_calls.lock().unwrap().is_empty(), "mode API used instead of the inference toggle");
    }
}

#[tokio::test]
async fn grasp_leaves_a_running_yolo_mode_alone_and_restores_after_failure() {
    let setup = GraspSetup::default();
    // already yolo with inference on: no mode request at all
    let rig1 = rig(setup.clone(), Truth::same(), 0.0, [0.01, 0.01], false).await;
    *rig1.sim.vision.lock().unwrap() = Some(vm("both", true));
    let (id, _) = grasp::start(&rig1.sup, rig1.sup.capture_admission_stamp(), rig1.sim.clone(), &tap(&rig1).await).await.unwrap();
    wait_phase(&rig1.sup, id, "centring", None).await;
    rig1.sim.visible.store(false, Ordering::SeqCst);
    let a = wait_done(&rig1.sup, id, 10.0, |_| {}).await;
    assert_eq!(a.code.as_deref(), Some("TARGET_LOST"));
    assert!(rig1.sim.mode_calls.lock().unwrap().is_empty());

    // aruco base mode: restored after a failure as well
    let rig2 = rig(setup.clone(), Truth::same(), 0.0, [0.01, 0.01], false).await;
    *rig2.sim.vision.lock().unwrap() = Some(vm("aruco", true));
    let (id, _) = grasp::start(&rig2.sup, rig2.sup.capture_admission_stamp(), rig2.sim.clone(), &tap(&rig2).await).await.unwrap();
    wait_phase(&rig2.sup, id, "centring", None).await;
    assert_eq!(rig2.sim.vision.lock().unwrap().clone(), Some(vm("both", true)));
    rig2.sim.visible.store(false, Ordering::SeqCst);
    let a = wait_done(&rig2.sup, id, 10.0, |_| {}).await;
    assert_eq!(a.code.as_deref(), Some("TARGET_LOST"));
    assert_eq!(rig2.sim.vision.lock().unwrap().clone(), Some(vm("aruco", true)));
    assert_idle_after(&rig2.sup, id).await;
}

#[tokio::test]
async fn grasp_without_yolo_model_fails_detection_unavailable() {
    let rig = rig(GraspSetup::default(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    *rig.sim.vision.lock().unwrap() = Some(vm("aruco", false));
    rig.sim.no_yolo.store(true, Ordering::SeqCst);
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    let a = wait_done(&rig.sup, id, 10.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("DETECTION_UNAVAILABLE")), "{a:?}");
    assert_eq!(rig.sim.vision.lock().unwrap().clone(), Some(vm("aruco", false)), "mode untouched");
    assert_idle_after(&rig.sup, id).await;
}

/// Perception API 2: a trigger with ["yolo"] per centring step; the global mode (here the
/// cockpit's ArUco, standby) is neither changed nor restored, and no continuous results are read.
#[tokio::test]
async fn grasp_triggers_yolo_per_step_without_touching_the_mode() {
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    for before in [vm("aruco", true), vm("off", false), vm("yolo", false)] {
        let rig = rig(setup.clone(), Truth::same(), 0.0, [0.0, 0.0], false).await;
        let start_r = start_pose(&rig).await.r;
        let mut s = setup.clone();
        s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
        rig.sup.inner().write().await.set_grasp_setup(s.clone());
        *rig.sim.vision.lock().unwrap() = Some(before.clone());
        rig.sim.per_request.store(true, Ordering::SeqCst);
        let o = run_grasp(&rig).await;
        assert_holding_done(&o, &s, &rig.object, 0.004);
        let calls = rig.sim.trigger_calls.lock().unwrap().clone();
        assert!(!calls.is_empty() && calls.iter().all(|p| p == &["yolo".to_string()]), "{calls:?}");
        assert!(calls.len() as u32 >= o.status.iteration.unwrap(), "one trigger per centring step at least");
        assert!(rig.sim.mode_calls.lock().unwrap().is_empty(), "no mode switch");
        assert!(rig.sim.inference_calls.lock().unwrap().is_empty(), "no inference toggle");
        assert_eq!(rig.sim.next_frame_calls.load(Ordering::SeqCst), 0, "no continuous results read");
        assert_eq!(rig.sim.vision.lock().unwrap().clone(), Some(before));
    }
}

#[tokio::test]
async fn grasp_triggers_fail_target_lost_and_without_model() {
    let rig1 = rig(GraspSetup::default(), Truth::same(), 0.0, [0.01, 0.01], false).await;
    rig1.sim.per_request.store(true, Ordering::SeqCst);
    *rig1.sim.vision.lock().unwrap() = Some(vm("aruco", true));
    let (id, _) = grasp::start(&rig1.sup, rig1.sup.capture_admission_stamp(), rig1.sim.clone(), &tap(&rig1).await).await.unwrap();
    wait_phase(&rig1.sup, id, "centring", None).await;
    rig1.sim.visible.store(false, Ordering::SeqCst);
    let a = wait_done(&rig1.sup, id, 10.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("TARGET_LOST")), "{a:?}");
    assert!(rig1.sim.mode_calls.lock().unwrap().is_empty());
    assert_eq!(rig1.sim.vision.lock().unwrap().clone(), Some(vm("aruco", true)));
    assert_idle_after(&rig1.sup, id).await;

    let rig2 = rig(GraspSetup::default(), Truth::same(), 0.0, [0.0, 0.0], false).await;
    rig2.sim.per_request.store(true, Ordering::SeqCst);
    rig2.sim.no_yolo.store(true, Ordering::SeqCst);
    *rig2.sim.vision.lock().unwrap() = Some(vm("aruco", false));
    let (id, _) = grasp::start(&rig2.sup, rig2.sup.capture_admission_stamp(), rig2.sim.clone(), &tap(&rig2).await).await.unwrap();
    let a = wait_done(&rig2.sup, id, 10.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("DETECTION_UNAVAILABLE")), "{a:?}");
    assert!(rig2.sim.mode_calls.lock().unwrap().is_empty());
    assert_idle_after(&rig2.sup, id).await;
}

/// Camera tilt is workspace geometry: it cannot change while a macro runs (so a grasp's own
/// plans are not made stale by a setup update), other setup fields can; idle, it can.
#[test]
fn camera_tilt_change_is_busy_while_a_macro_runs() {
    let mut inner = common::sim_at(ArmConfig::rebot_dm(), &common::INSPECT);
    inner.set_grasp_setup(GraspSetup::default());
    let input = inner.plan_input().unwrap();
    { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_macro(__a, "grasp", &input, None)) } }.unwrap();
    let err = grasp::update_setup(&mut inner, &json!({"camera_tilt_deg": 25.0})).unwrap_err();
    assert_eq!(armd::api::rest::ApiError::from(err).code.as_deref(), Some("MOTION_BUSY"));
    assert_eq!(inner.config.camera_mount.tilt_deg, 0.0);
    grasp::update_setup(&mut inner, &json!({"table_z_m": 0.01})).expect("non-geometry field");
    assert_eq!(inner.workspace_revision, input.workspace_revision, "the running grasp's plans stay fresh");
    let mut inner = common::sim_at(ArmConfig::rebot_dm(), &common::INSPECT);
    inner.set_grasp_setup(GraspSetup::default());
    grasp::update_setup(&mut inner, &json!({"camera_tilt_deg": 25.0})).expect("idle");
    assert_eq!(inner.config.camera_mount.tilt_deg, 25.0);
}

// ---- camera-down acquisition (v8 holder: rot 0, tilt -38) ----

const V8_OFFSET: Vec3 = [-0.0731, 0.0005, 0.066];

/// v8 setup, truth = controller, and a start with the tool pitched half way to camera-down.
fn v8_setup() -> (GraspSetup, Truth, ([f32; 7], Pose)) {
    let setup = GraspSetup { camera_tilt_deg: -38.0, ..GraspSetup::default() };
    let truth = Truth { rot_deg: 0.0, offset: V8_OFFSET, ..Truth::same() };
    (setup, truth, pitched_start(&kinematics::cam_mount(false, 0.0, -38.0), 0.5, 0.22))
}

/// Camera-down grasps with the v8 mount: approach and centre with the optical axis down, then
/// the transition to the tool-vertical pose above the target, align, descend, close, lift.
#[tokio::test]
async fn camera_down_grasp_with_the_v8_mount() {
    let setup = GraspSetup { camera_tilt_deg: -38.0, ..GraspSetup::default() };
    // controller = truth, then truth off by 2 deg tilt, 1 deg rot and fx / fy 5 %
    let cases = [
        ("same", Truth { tilt_deg: 0.0, rot_deg: 0.0, fx: 600.0, fy: 600.0, cx_off: 0.0, cy_off: 0.0, offset: V8_OFFSET, known_offset: true }, [0.0, 0.0], 0.004),
        ("same, offset", Truth { tilt_deg: 0.0, rot_deg: 0.0, fx: 600.0, fy: 600.0, cx_off: 0.0, cy_off: 0.0, offset: V8_OFFSET, known_offset: true }, [0.03, -0.02], 0.004),
        ("perturbed", Truth { tilt_deg: -2.0, rot_deg: 1.0, fx: 630.0, fy: 570.0, cx_off: 6.0, cy_off: -4.0, offset: V8_OFFSET, known_offset: true }, [-0.02, 0.025], 0.012),
    ];
    for (name, truth, offset, max_err) in cases {
        // the operator has the tool pitched half way, so the table below is in view
        let rig = rig_mounted(setup.clone(), truth, 0.0, v8_setup().2, offset, false).await;
        let body = tap(&rig).await;
        let (id, duration) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &body).await.expect("grasp accepted");
        let mut phases: Vec<String> = Vec::new();
        let mut down_err = f64::NAN;
        let sup = rig.sup.clone();
        let cam = rig.sim.cam.clone();
        let status = wait_done(&rig.sup, id, 60.0, |a| {
            let p = a.phase.as_deref().unwrap_or_default().to_string();
            if phases.last() != Some(&p) {
                // optical axis at the end of the centring (first look at the transition phase)
                if p == "transition" {
                    if let Ok(inner) = sup.inner().try_read() {
                        let pose = ARM.fk(&kinematics::q6(&inner.commanded_positions));
                        down_err = (kinematics::column(&cam.rotation(&pose), 2)[2] + 1.0).abs();
                    }
                }
                phases.push(p);
            }
        }).await;
        let final_pose = start_pose(&rig).await;
        let err = xy_err(&final_pose.p, &rig.object);
        println!("v8 {name} offset {offset:?}: {} {:?}, iterations {:?}, error {:.2} px, final offset {:?} px, final xy error {:.2} mm, \
                  expected {duration:.1} s, phases {phases:?}",
            status.state, status.code, status.iteration, status.error_px.unwrap_or(f32::NAN), status.final_offset_px, err * 1000.0);
        let o = Outcome { status, centred_err_m: f64::NAN, final_pose, turned: false, oriented: false };
        assert_holding_done(&o, &setup, &rig.object, max_err);
        // align runs only when the jaws would close across the long side (assert_holding_done
        // checks the final jaw direction)
        let order: Vec<&str> = ["approach", "centring", "transition", "descend", "close", "lift", "done"].into_iter()
            .filter(|p| phases.iter().any(|q| q == p)).collect();
        assert_eq!(order, ["approach", "centring", "transition", "descend", "close", "lift", "done"], "{phases:?}");
        let pos = |p: &str| phases.iter().position(|q| q == p).unwrap();
        assert!(pos("centring") < pos("transition") && pos("transition") < pos("descend"), "{phases:?}");
        if name.starts_with("same") { assert!(down_err < 1e-3, "optical axis vertical while centring: {down_err}"); }
    }
}

/// At a low approach height the target under the jaws is in view after the transition: the
/// re-check records its offset from the (calibrated) grip pixel; motion is unchanged.
#[tokio::test]
async fn camera_down_recheck_records_the_final_offset() {
    let (rig, s) = v8_recheck_rig().await;
    let o = run_grasp(&rig).await;
    println!("v8 re-check at 0.06 m: {} {:?}, grip pixel {:?}, final offset {:?} px, final xy error {:.2} mm",
        o.status.state, o.status.code, s.grip_pixel_norm, o.status.final_offset_px, xy_err(&o.final_pose.p, &rig.object) * 1000.0);
    assert_holding_done(&o, &s, &rig.object, 0.004);
    let off = o.status.final_offset_px.expect("re-check measured");
    assert!(off[0].hypot(off[1]) < 15.0, "{off:?}");
    let v = serde_json::to_value(&o.status).unwrap();
    assert!(v["final_offset_px"].is_array(), "{v}");
}

/// `acquire_camera_down: "on"` without a lens centre is rejected before anything moves.
#[tokio::test]
async fn camera_down_on_without_lens_centre_is_rejected() {
    let setup = GraspSetup { camera_tilt_deg: -20.0, ..GraspSetup::default() };
    let truth = Truth { known_offset: false, ..Truth::same() };
    let rig = rig(setup, truth, 0.0, [0.0, 0.0], false).await;
    let mut body = tap(&rig).await;
    body["overrides"] = json!({"acquire_camera_down": "on"});
    let err = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &body).await.unwrap_err();
    assert_eq!(err.code.as_deref(), Some("INVALID_COMMAND"), "{err:?}");
    assert!(rig.sup.get_observation().await.action.is_none(), "no action started");
    body["overrides"] = json!({"acquire_camera_down": "sideways"});
    assert_eq!(grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &body).await.unwrap_err().code.as_deref(), Some("INVALID_COMMAND"));
}

/// Lowest base-frame z of the TCP, the workspace check points and the lens centre at `q`.
fn envelope_min_z(config: &ArmConfig, q: &[f32]) -> f64 {
    let pose = ARM.fk(&kinematics::q6(q));
    let mut pts: Vec<Vec3> = vec![[0.0; 3]];
    pts.extend(config.workspace.iter().flat_map(|w| w.check_points_end_m.iter().map(|p| p.map(f64::from))));
    pts.extend(config.camera_mount.offset_m.map(|o| o.map(f64::from)));
    pts.iter().map(|p| pose.transform_point(p)[2]).fold(f64::INFINITY, f64::min)
}

/// Raised table and a low approach: the pitched gripper envelope would reach below the table
/// at the requested approach height. The camera-down acquisition raises the TCP so every check
/// point stays above table_z_m + clearance (reported as `acquire_height_m`) through the
/// approach, centring and transition.
#[tokio::test]
async fn camera_down_keeps_the_pitched_envelope_above_a_raised_table() {
    // height probe off: it measures the 5 cm object's top at 0.050 m and fails OBJECT_TOO_TALL
    // against the 0.035 m approach (height_probe_* tests); this test checks the envelope only
    let setup = GraspSetup { camera_tilt_deg: -38.0, table_z_m: 0.10, grasp_height_m: 0.015, approach_height_m: 0.035, height_probe_m: 0.0, ..GraspSetup::default() };
    // rot 90: the tilt pitches the tool about end_link z, the axis along which the check points
    // are 92.5 mm off the tool axis (v8's rot 0 pitches about the jaw axis, end_link y, where
    // they are 34.7 mm off)
    let truth = Truth { rot_deg: 90.0, offset: V8_OFFSET, ..Truth::same() };
    let start = pitched_start(&kinematics::cam_mount(false, 90.0, -38.0), 0.5, 0.30);
    let rig = rig_mounted(setup.clone(), truth, 90.0, start, [0.0, 0.0], false).await;
    let config = rig.sup.inner().read().await.config.clone();
    let body = tap(&rig).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &body).await.expect("grasp accepted");
    let sup = rig.sup.clone();
    let mut lowest = f64::INFINITY;
    let mut at = String::new();
    let a = wait_done(&rig.sup, id, 60.0, |a| {
        if let Ok(inner) = sup.inner().try_read() {
            let z = envelope_min_z(&config, &inner.commanded_positions);
            if z < lowest { lowest = z; at = a.phase.as_deref().unwrap_or_default().to_string(); }
        }
    }).await;
    println!("raised table: {} {:?} acquire_height_m {:?}, lowest envelope point {:.4} m (table {:.3}) in phase {at}",
        a.state, a.code, a.acquire_height_m, lowest, setup.table_z_m);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    let h = a.acquire_height_m.expect("acquisition height raised and reported");
    assert!(f64::from(h) > setup.approach_height_m + 0.01, "{h}");
    assert!(lowest >= setup.table_z_m + 0.004, "envelope {lowest:.4} m reached the table {:.3} m in {at}", setup.table_z_m);
}

/// v8 rig at a 0.06 m approach (the target under the jaws is in view after the transition),
/// grip pixel calibrated.
async fn v8_recheck_rig() -> (Rig, GraspSetup) {
    let (setup, truth, start) = v8_setup();
    // probe off: the 0.05 m test object is within 0.02 m of this approach height, the probe
    // would end the grasp OBJECT_TOO_TALL before the transition these tests look at
    let setup = GraspSetup { approach_height_m: 0.06, height_probe_m: 0.0, ..setup };
    let start_r = start.1.r;
    let rig = rig_mounted(setup.clone(), truth, 0.0, start, [0.01, 0.0], false).await;
    // long side along the camera's offset direction: the box centre then stays within
    // recheck_tol_px of the projected target at this 0.06 m approach (turned the other way
    // the 3D box's image centre is ~54 px from it)
    rig.sim.turned.store(true, Ordering::SeqCst);
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s.clone());
    (rig, s)
}

/// After the transition the model expects the target in view: losing it, finding it moved, or
/// a detector error ends the grasp with that code before the descent.
#[tokio::test]
async fn camera_down_recheck_failures_end_the_grasp_before_descent() {
    for (case, expect) in [("lost", "TARGET_LOST"), ("displaced", "TARGET_DISPLACED"), ("detector", "DETECTION_UNAVAILABLE")] {
        let (rig, s) = v8_recheck_rig().await;
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
        wait_phase(&rig.sup, id, "transition", Some(true)).await;
        match case {
            "lost" => rig.sim.visible.store(false, Ordering::SeqCst),
            "displaced" => *rig.sim.shift.lock().unwrap() = [0.0, 0.02],
            _ => rig.sim.failing.store(true, Ordering::SeqCst),
        }
        let mut phases = Vec::new();
        let a = wait_done(&rig.sup, id, 20.0, |a| {
            let p = a.phase.unwrap_or_default();
            if phases.last() != Some(&p) { phases.push(p); }
        }).await;
        let z = start_pose(&rig).await.p[2];
        println!("re-check {case}: {} {:?} {:?}, final offset {:?}, phases {phases:?}, TCP z {z:.3}", a.state, a.code, a.message, a.final_offset_px);
        assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some(expect)), "{case}: {a:?}");
        assert!(!phases.iter().any(|p| p == "descend" || p == "close"), "{case}: {phases:?}");
        assert!((z - (s.table_z_m + s.approach_height_m)).abs() < 2e-3, "{case}: still at approach height, z {z}");
        assert_idle_after(&rig.sup, id).await;
    }
}

/// Frames that keep arriving but predate the settled motion count against the observation
/// deadline: TARGET_LOST after about `lost_timeout_s`, in the centring loop and in the
/// camera-down re-check, instead of waiting for GRASP_TIMEOUT.
#[tokio::test]
async fn stale_frames_end_the_observation_as_target_lost() {
    let rig1 = rig(GraspSetup::default(), Truth::same(), 0.0, [0.01, 0.01], false).await;
    let (rig2, _) = v8_recheck_rig().await;
    for (case, rig, phase) in [("centring", &rig1, "centring"), ("re-check", &rig2, "transition")] {
        let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(rig).await).await.unwrap();
        wait_phase(&rig.sup, id, phase, Some(case == "re-check")).await;
        rig.sim.stale.store(true, Ordering::SeqCst);
        let t = Instant::now();
        let a = wait_done(&rig.sup, id, 15.0, |_| {}).await;
        println!("stale frames in {case}: {} {:?} {:?} after {:.2} s", a.state, a.code, a.message, t.elapsed().as_secs_f64());
        assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("TARGET_LOST")), "{case}: {a:?}");
        assert!(t.elapsed() < Duration::from_secs(4), "{case}: {:?}", t.elapsed());
        assert_idle_after(&rig.sup, id).await;
    }
}

// ---- ending a camera-down grasp during the transition ----

#[tokio::test]
async fn camera_down_stop_during_the_transition() {
    let (setup, truth, start) = v8_setup();
    let rig = rig_mounted(setup, truth, 0.0, start, [0.0, 0.0], false).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, "transition", Some(true)).await;
    {
        let mut inner = rig.sup.inner().write().await;
        inner.stop_motion();
        inner.request_macro_stop();
    }
    // the record ends under the same lock; generous bound for a loaded host
    let a = wait_done(&rig.sup, id, 10.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref(), a.phase.as_deref()), ("cancelled", Some("STOPPED"), Some("transition")), "{a:?}");
    assert_idle_after(&rig.sup, id).await;
}

#[tokio::test]
async fn camera_down_lease_loss_during_the_transition() {
    let (setup, truth, start) = v8_setup();
    let rig = rig_mounted(setup, truth, 0.0, start, [0.0, 0.0], true).await;
    let mut w = ws_rig_on(rig, None).await;
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", tap(&w.rig).await).await;
    let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("ack {ack}"));
    // keep the lease alive until the transition move runs
    let deadline = Instant::now() + Duration::from_secs(20);
    loop {
        assert!(Instant::now() < deadline, "transition not reached: {:?}", w.rig.sup.get_observation().await.action);
        common::send(&mut w.ws, json!({"type":"heartbeat", "generation":w.generation, "epoch_id":w.epoch})).await;
        common::drain(&mut w.ws, 2).await;
        let inner = w.rig.sup.inner().read().await;
        let a = inner.last_action.as_ref().unwrap();
        assert!(a.is_running(), "{a:?}");
        if a.phase.as_deref() == Some("transition") && inner.active_trajectory.as_ref().is_some_and(|t| t.action_id == Some(id)) { break; }
        drop(inner);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let reply = common::ws_reply(&mut w.ws, json!({"type":"release_lease", "generation":w.generation}), &["lease_released"]).await;
    assert_eq!(reply["success"], true);
    let a = wait_done(&w.rig.sup, id, 10.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref(), a.phase.as_deref()), ("cancelled", Some("LEASE_LOST"), Some("transition")), "{a:?}");
    assert_idle_after(&w.rig.sup, id).await;
}

#[tokio::test]
async fn camera_down_collision_during_the_transition_holds() {
    let (setup, truth, start) = v8_setup();
    let arm = common::TestArm::new();
    let rig = rig_driven(setup, truth, 0.0, start, [0.0, 0.0], false, Some(arm.clone())).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.unwrap();
    wait_phase(&rig.sup, id, "transition", Some(true)).await;
    arm.set_residual(1, -20.0);
    let a = wait_done(&rig.sup, id, 10.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref(), a.phase.as_deref()), ("failed", Some("COLLISION"), Some("transition")), "{a:?}");
    assert!(rig.sup.inner().read().await.collision.hold.is_some(), "collision hold");
    assert_idle_after(&rig.sup, id).await;
    assert!(rig.sup.inner().read().await.macro_run.is_none());
}

/// A raised table where only the camera body reaches it: lens beside the jaw tips (test mount,
/// rot 0, tilt -38, lens 30 mm off the tool axis at the tip plane) with a 90 x 90 x 40 mm body.
/// The TCP, the gripper check points and the lens clear the table on the camera-down
/// acquisition; a body corner does not at the end of the transition, so the grasp is rejected
/// up front (WORKSPACE_VIOLATION). With a 1 mm body the same grasp is accepted.
#[tokio::test]
async fn camera_down_rejects_a_camera_body_that_would_reach_the_table() {
    let setup = GraspSetup { camera_tilt_deg: -38.0, table_z_m: 0.10, grasp_height_m: 0.005, approach_height_m: 0.025, ..GraspSetup::default() };
    for (body, accepted) in [([0.001f32, 0.001, 0.001], true), ([0.09, 0.09, 0.04], false)] {
        let truth = Truth { rot_deg: 0.0, offset: [0.0, 0.0, 0.03], ..Truth::same() };
        let start = pitched_start(&kinematics::cam_mount(false, 0.0, -38.0), 0.5, 0.30);
        let rig = rig_mounted(setup.clone(), truth, 0.0, start, [0.0, 0.0], false).await;
        rig.sup.inner().write().await.config.camera_mount.body_size_m = Some(body);
        let r = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await;
        println!("camera body {body:?}: {:?}", r.as_ref().map(|_| ()).map_err(|e| (e.code.clone(), e.message.clone())));
        if accepted {
            let (id, _) = r.expect("accepted with a 1 mm body");
            rig.sup.inner().write().await.request_macro_stop();
            wait_done(&rig.sup, id, 5.0, |_| {}).await;
        } else {
            let e = r.expect_err("rejected");
            assert_eq!(e.code.as_deref(), Some("WORKSPACE_VIOLATION"), "{e:?}");
            assert!(e.message.contains("table_z_m"), "{e:?}");
        }
    }
    // profile field: optional, validated
    let mut c = ArmConfig::rebot_dm();
    assert!(c.camera_mount.body_size_m.is_none() && c.validate().is_ok());
    c.camera_mount.body_size_m = Some([0.05, 0.3, 0.04]);
    assert!(c.validate().is_err());
}
