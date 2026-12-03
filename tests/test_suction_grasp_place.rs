//! Stage 3 & Stage 4 end-to-end integration tests for native suction `grasp` and `place`:
//! - E-01: Fail-closed checks (uncommissioned tool, missing/unready `tool_io`, rejected `adaptive`,
//!   and schema `capabilities` gating)
//! - E-02: Full `v8_tilt38` suction grasp on a thin 1.6 mm PCB (below `floor_z_m = 0.0` via
//!   compliant lip overtravel), `camera_down` centring, `PrePick`, `ContactGuard` descent,
//!   `Lift`, and `camera_down` Eye-in-Hand post-lift recheck -> `Held`, J7 frozen
//! - E-03: Dropped workpiece still visible on table inside FOV -> `release_and_wait_vent`
//!   (never `emergency_cut`) + `DROPPED` failure
//! - E-04: Mid-action cancel after pump energization -> cleans up via `release_and_wait_vent`
//! - E-05: Suction `place` on thin PCB -> waits full `vent_ms` before `retreat`, never calls
//!   `emergency_cut`, clears `held`, J7 frozen

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::json;
use tokio::sync::watch;

use armd::chain::ArmModel;
use armd::grasp::{
    self, BoxFuture, CamModel, Detection, DetectionFrame, DetectionSource, GraspSetup,
    SuctionGraspSpec, SuctionVerifyMode,
};
use armd::kinematics::{Pose, Vec3};
use armd::model::CameraMount;
use armd::motion::ActionStatus;
use armd::place;
use armd::tool_io::{
    EndEffectorError, EndEffectorIo, EndEffectorIoState, EndEffectorLinkState, EndEffectorZone,
    ToolIoRuntime, ToolIoSafetyConfig,
};
use armd::{ArmConfig, ArmSupervisor, SupervisorInner};

const DT: f64 = 0.02;
const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
const ARM: ArmModel = ArmModel::REBOT_DEV_ARM;
const FROZEN_J7: f32 = -1.23;

struct FakeSuction {
    state_tx: watch::Sender<EndEffectorIoState>,
    keepalive: AtomicBool,
    calls: Mutex<Vec<(Instant, String)>>,
}

impl FakeSuction {
    fn new(link: EndEffectorLinkState) -> Arc<Self> {
        let mut st = EndEffectorIoState::disconnected("suction");
        st.link = link;
        let (state_tx, _) = watch::channel(st);
        Arc::new(Self {
            state_tx,
            keepalive: AtomicBool::new(true),
            calls: Mutex::new(Vec::new()),
        })
    }

    fn call_names(&self) -> Vec<String> {
        self.calls
            .lock()
            .unwrap()
            .iter()
            .map(|(_, s)| s.clone())
            .collect()
    }

    fn first_call_at(&self, prefix: &str) -> Option<Instant> {
        self.calls
            .lock()
            .unwrap()
            .iter()
            .find(|(_, s)| s.starts_with(prefix))
            .map(|(t, _)| *t)
    }

    fn is_vacuum_on(&self) -> bool {
        self.state_tx.borrow().vacuum
    }
}

impl EndEffectorIo for FakeSuction {
    fn kind(&self) -> &'static str {
        "suction"
    }

    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> {
        self.state_tx.subscribe()
    }

    fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls
                .lock()
                .unwrap()
                .push((Instant::now(), format!("engage:{zone:?}:{hold_ms:?}")));
            self.state_tx.send_modify(|s| {
                s.vacuum = true;
                s.actuating_mask = match zone {
                    EndEffectorZone::All => 0b11,
                    EndEffectorZone::Zone(1) => 0b01,
                    EndEffectorZone::Zone(2) => 0b10,
                    _ => 0,
                };
                s.venting_mask = 0;
            });
            Ok(())
        })
    }

    fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls
                .lock()
                .unwrap()
                .push((Instant::now(), format!("release:{zone:?}:{vent_ms:?}")));
            self.state_tx.send_modify(|s| {
                s.vacuum = false;
                s.actuating_mask = 0;
                s.venting_mask = 0b11;
            });
            Ok(())
        })
    }

    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls
                .lock()
                .unwrap()
                .push((Instant::now(), "emergency_cut".into()));
            self.state_tx.send_modify(|s| {
                s.vacuum = false;
                s.actuating_mask = 0;
                s.venting_mask = 0;
            });
            Ok(())
        })
    }

    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async { Ok(()) })
    }

    fn set_keepalive_enabled(&self, enabled: bool) {
        self.keepalive.store(enabled, Ordering::Release);
    }

    fn shutdown(&self) -> BoxFuture<'_, ()> {
        Box::pin(async {})
    }
}

struct SimSuctionCamera {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    object_center: Vec3,
    half_xy: [f64; 2],
    height_m: f64,
    label: String,
    frame_id: AtomicU64,
    /// When true, once the suction pump turns ON and the arm lifts above `table_z + 0.08`,
    /// the object is treated as picked up (no longer visible on the table).
    picked_when_lifted: AtomicBool,
    picked: AtomicBool,
    suction: Arc<FakeSuction>,
}

impl SimSuctionCamera {
    fn project_box(&self, pose: &Pose) -> Option<[f64; 4]> {
        let [w, h] = self.cam.size;
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for z in [self.object_center[2], self.object_center[2] + self.height_m] {
                    let p = self.cam.project(
                        pose,
                        &[
                            self.object_center[0] + sx * self.half_xy[0],
                            self.object_center[1] + sy * self.half_xy[1],
                            z,
                        ],
                    )?;
                    x0 = x0.min(p[0]);
                    y0 = y0.min(p[1]);
                    x1 = x1.max(p[0]);
                    y1 = y1.max(p[1]);
                }
            }
        }
        if x1.min(w) - x0.max(0.0) < 4.0 || y1.min(h) - y0.max(0.0) < 4.0 {
            return None;
        }
        Some([
            (x0 / w).clamp(0.0, 1.0),
            (y0 / h).clamp(0.0, 1.0),
            (x1 / w).clamp(0.0, 1.0),
            (y1 / h).clamp(0.0, 1.0),
        ])
    }
}

impl DetectionSource for SimSuctionCamera {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }

    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }

    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            let pose = {
                let inner = self.sup.inner().read().await;
                inner
                    .config
                    .arm_model
                    .fk_f32(&inner.measured_positions)
                    .unwrap()
            };
            // In run_suction, next_frame is called during centring (vacuum OFF) and during
            // post-lift verify (vacuum ON after lift). If picked_when_lifted is true, once the
            // vacuum has energized the PCB has been lifted off the table.
            if self.picked_when_lifted.load(Ordering::SeqCst) && self.suction.is_vacuum_on() {
                self.picked.store(true, Ordering::SeqCst);
            }
            let mut detections = Vec::new();
            if !self.picked.load(Ordering::SeqCst) {
                if let Some(box_norm) = self.project_box(&pose) {
                    detections.push(Detection {
                        label: self.label.clone(),
                        score: 0.96,
                        raw_score_valid: true,
                        box_norm,
                        angle_deg: None,
                        angle_conf: None,
                        grasp_width_px: None,
                        mask_focus: false,
                        disp_fg: None,
                        disp_bg: None,
                        depth_conf: None,
                        length_px: None,
                        jaw_clear: None,
                        depth_angle_deg: None,
                        depth_angle_conf: None,
                        depth_width_px: None,
                        contour_norm: None,
                    });
                }
            }
            let id = self.frame_id.fetch_add(1, Ordering::SeqCst) + 1;
            let now = Instant::now();
            Ok(Some(DetectionFrame {
                frame_id: id,
                captured_at: now,
                policy_captured_at: Some(now),
                image_size_px: self.cam.size,
                detections,
                depth: None,
                model_generation: None,
            }))
        })
    }
}

fn commissioned_suction_config(setup: &GraspSetup) -> ArmConfig {
    let base = ArmConfig::rebot_dm();
    let mut pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    ))
    .unwrap();
    // Simulate a commissioned suction tool (measured 3D Pivot TCP offset, rigid nozzle root).
    pack.tcp_offset = Some([0.105, 0.0, 0.0]);
    if let Some(ref mut a) = pack.armd {
        a.extra_check_points_end_m = vec![[0.065, 0.0, 0.0]];
    }
    let mut cfg = armd::tool::apply_tool_overlay(&base, &pack).unwrap();
    cfg.active_tool.commissioning_required = false;
    cfg.camera_mount = CameraMount {
        rot_deg: 0.0,
        tilt_deg: setup.camera_tilt_deg as f32,
        offset_m: Some([-0.0731, 0.0005, 0.066]),
        ..CameraMount::default()
    };
    cfg.grasp = Some(setup.clone());
    cfg
}

fn fast_v8_suction_setup(pre_pick_ms: u32, vent_ms: u32) -> GraspSetup {
    GraspSetup {
        table_z_m: 0.0,
        grasp_height_m: 0.0016, // 1.6 mm thin PCB
        approach_height_m: 0.14,
        lift_height_m: 0.12,
        approach_speed_mps: 0.15,
        descend_speed_mps: 0.12,
        camera_tilt_deg: -38.0,
        settle_delay_s: 0.01,
        post_lift_settle_ms: 20,
        height_sources: vec![],
        width_sources: vec![],
        height_probe_m: 0.0,
        align_j6: false,
        suction: Some(SuctionGraspSpec {
            pre_pick_ms,
            compress_m: 0.004,
            max_bellows_overtravel_m: 0.005,
            dwell_ms: 30,
            vent_ms,
            contact_stop_nm: 1.5,
            verify_mode: SuctionVerifyMode::SensorOrVisual,
            ..Default::default()
        }),
        ..Default::default()
    }
}

fn spawn_ticker(sup: Arc<ArmSupervisor>) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        loop {
            let moving = sup.inner().read().await.active_trajectory.is_some();
            if moving {
                for _ in 0..3 {
                    sup.tick(DT).await;
                    if sup.inner().read().await.active_trajectory.is_none() {
                        break;
                    }
                }
                tokio::time::sleep(Duration::from_millis(1)).await;
            } else {
                tokio::time::sleep(Duration::from_millis(2)).await;
                sup.tick(DT).await;
            }
        }
    })
}

async fn wait_action_done(sup: &Arc<ArmSupervisor>, id: u64) -> ActionStatus {
    let deadline = Instant::now() + Duration::from_secs(12);
    loop {
        if let Some(a) = sup.inner().read().await.last_action.clone() {
            if a.id == id && a.state != "running" {
                return a;
            }
        }
        assert!(Instant::now() < deadline, "action {id} timed out");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

#[tokio::test]
async fn e01_fail_closed_commissioning_not_ready_and_adaptive_rejected() {
    let setup = fast_v8_suction_setup(20, 40);

    // 1. Uncommissioned suction tool (placeholder tcp_offset [0,0,0]) must refuse grasp & place.
    let raw_pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    ))
    .unwrap();
    let uncomm_cfg = armd::tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &raw_pack).unwrap();
    assert!(uncomm_cfg.active_tool.commissioning_required);
    let sup_uncomm = Arc::new(ArmSupervisor::new(uncomm_cfg));
    {
        let inner = sup_uncomm.inner().read().await;
        let err_g = grasp::prepare(
            &inner,
            &json!({"label": "pcb", "box_norm": [0.4, 0.4, 0.6, 0.6]}),
            inner.safety.epoch_id(),
        )
        .err()
        .expect("uncommissioned grasp must fail");
        assert!(format!("{err_g:?}").contains("CommissioningRequired"));
        let err_p = place::prepare(
            &inner,
            &json!({"position": [0.22, 0.0, 0.05]}),
            inner.safety.epoch_id(),
        )
        .err()
        .expect("uncommissioned place must fail");
        assert!(format!("{err_p:?}").contains("CommissioningRequired"));
    }

    // 2. Commissioned suction tool WITHOUT tool_io attached -> schema hides grasp/place,
    //    and grasp::start / dry_run / place::start fail closed with TOOL_IO_NOT_READY.
    let cfg = commissioned_suction_config(&setup);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        let q: Vec<f32> = INSPECT
            .iter()
            .map(|&v| v as f32)
            .chain(std::iter::once(FROZEN_J7))
            .collect();
        inner.commanded_positions = q.clone();
        inner.measured_positions = q.clone();
        inner.target_positions = q;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
    }
    let sc_no_io = sup.schema().await.unwrap();
    assert!(!sc_no_io.capabilities.tool_io);
    assert!(!sc_no_io.capabilities.grasp);
    assert!(!sc_no_io.capabilities.place);
    assert!(!sc_no_io.capabilities.gripper);

    let stamp = sup.inner().read().await.current_admission_stamp();
    let cam = CamModel::assumed(&ARM, &setup, &sup.inner().read().await.config.camera_mount);
    let fake_disc = FakeSuction::new(EndEffectorLinkState::Disconnected);
    let source = Arc::new(SimSuctionCamera {
        sup: sup.clone(),
        cam,
        object_center: [0.22, 0.0, 0.0],
        half_xy: [0.04, 0.04],
        height_m: 0.0016,
        label: "pcb".into(),
        frame_id: AtomicU64::new(0),
        picked_when_lifted: AtomicBool::new(true),
        picked: AtomicBool::new(false),
        suction: fake_disc.clone(),
    });
    let body = json!({"label": "pcb", "box_norm": [0.42, 0.42, 0.58, 0.58]});

    // Missing tool_io -> TOOL_IO_NOT_READY
    let err = grasp::start(&sup, stamp, source.clone(), &body)
        .await
        .expect_err("must reject without tool_io");
    assert_eq!(err.code.as_deref(), Some("TOOL_IO_NOT_READY"));

    let (ok, code, _) = grasp::dry_run(&sup, &body).await;
    assert!(!ok);
    assert_eq!(code.as_deref(), Some("TOOL_IO_NOT_READY"));

    let err_p = place::start(&sup, stamp, &json!({"position": [0.22, 0.0, 0.05]}))
        .await
        .expect_err("place must reject without tool_io");
    assert_eq!(err_p.code.as_deref(), Some("TOOL_IO_NOT_READY"));

    // Attached but Disconnected tool_io -> still TOOL_IO_NOT_READY
    let rt_disc = ToolIoRuntime::new(fake_disc, ToolIoSafetyConfig::default());
    sup.set_tool_io(rt_disc);
    let err2 = grasp::start(&sup, stamp, source.clone(), &body)
        .await
        .expect_err("must reject when link != ready");
    assert_eq!(err2.code.as_deref(), Some("TOOL_IO_NOT_READY"));

    // 3. Ready tool_io -> schema enables grasp/grasp_tasks/place while gripper/grasp_select stay false,
    //    and strategy: "adaptive" is rejected with UNSUPPORTED.
    let fake_ready = FakeSuction::new(EndEffectorLinkState::Ready);
    sup.set_tool_io(ToolIoRuntime::new(fake_ready, ToolIoSafetyConfig::default()));
    let sc_ready = sup.schema().await.unwrap();
    assert!(sc_ready.capabilities.tool_io);
    assert!(sc_ready.capabilities.grasp);
    assert!(sc_ready.capabilities.grasp_tasks);
    assert!(sc_ready.capabilities.place);
    assert!(!sc_ready.capabilities.gripper);
    assert!(!sc_ready.capabilities.grasp_select);

    let err_ad = grasp::start(
        &sup,
        stamp,
        source,
        &json!({"label": "pcb", "box_norm": [0.42, 0.42, 0.58, 0.58], "strategy": "adaptive"}),
    )
    .await
    .expect_err("adaptive strategy must be rejected on suction");
    assert_eq!(err_ad.code.as_deref(), Some("UNSUPPORTED"));
}

#[tokio::test]
async fn e02_suction_grasp_v8_tilt38_thin_pcb_and_camera_down_recheck_held() {
    let setup = fast_v8_suction_setup(20, 60);
    let cfg = commissioned_suction_config(&setup);
    let cam = CamModel::assumed(&ARM, &setup, &cfg.camera_mount);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let fake = FakeSuction::new(EndEffectorLinkState::Ready);
    sup.set_tool_io(ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default()));

    let q_start: Vec<f32> = INSPECT
        .iter()
        .map(|&v| v as f32)
        .chain(std::iter::once(FROZEN_J7))
        .collect();
    let start_pose = ARM.fk(&INSPECT);
    let look = cam
        .plane_point(&start_pose, [cam.cx, cam.cy], setup.table_z_m)
        .expect("start pose sees table");
    let obj_center = [look[0], look[1], setup.table_z_m];

    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        inner.commanded_positions = q_start.clone();
        inner.measured_positions = q_start.clone();
        inner.target_positions = q_start;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
    }

    let source = Arc::new(SimSuctionCamera {
        sup: sup.clone(),
        cam,
        object_center: obj_center,
        half_xy: [0.045, 0.045], // 90x90 mm PCB -> eligible for dual suction (`All`)
        height_m: 0.0016,
        label: "pcb".into(),
        frame_id: AtomicU64::new(0),
        picked_when_lifted: AtomicBool::new(true),
        picked: AtomicBool::new(false),
        suction: fake.clone(),
    });
    let init_box = source
        .project_box(&start_pose)
        .expect("object visible from start");
    let ticker = spawn_ticker(sup.clone());

    let stamp = sup.inner().read().await.current_admission_stamp();
    let (id, _) = grasp::start(
        &sup,
        stamp,
        source,
        &json!({"label": "pcb", "box_norm": init_box}),
    )
    .await
    .expect("suction grasp start must succeed");

    let status = wait_action_done(&sup, id).await;
    ticker.abort();

    assert_eq!(status.state, "done", "status={status:?}");
    assert_eq!(status.holding, Some(true));
    assert_eq!(status.post_lift.as_deref(), Some("held"));
    let calls = fake.call_names();
    assert!(
        calls.iter().any(|c| c.starts_with("engage:All")),
        "expected dual engage, got {calls:?}"
    );
    assert!(
        !calls.iter().any(|c| c.starts_with("release") || c == "emergency_cut"),
        "successful hold must not release or cut: {calls:?}"
    );
    let inner = sup.inner().read().await;
    assert_eq!(inner.held.as_ref().map(|h| h.label.as_str()), Some("pcb"));
    assert!(
        (inner.commanded_positions[6] - FROZEN_J7).abs() < 1e-5,
        "J7 must remain frozen during suction grasp"
    );
}

#[tokio::test]
async fn e03_suction_grasp_dropped_detected_in_fov_releases_without_emergency_cut() {
    let setup = fast_v8_suction_setup(20, 40);
    let cfg = commissioned_suction_config(&setup);
    let cam = CamModel::assumed(&ARM, &setup, &cfg.camera_mount);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let fake = FakeSuction::new(EndEffectorLinkState::Ready);
    sup.set_tool_io(ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default()));

    let q_start: Vec<f32> = INSPECT
        .iter()
        .map(|&v| v as f32)
        .chain(std::iter::once(FROZEN_J7))
        .collect();
    let start_pose = ARM.fk(&INSPECT);
    let look = cam
        .plane_point(&start_pose, [cam.cx, cam.cy], setup.table_z_m)
        .unwrap();
    let obj_center = [look[0], look[1], setup.table_z_m];

    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        inner.commanded_positions = q_start.clone();
        inner.measured_positions = q_start.clone();
        inner.target_positions = q_start;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
    }

    let source = Arc::new(SimSuctionCamera {
        sup: sup.clone(),
        cam,
        object_center: obj_center,
        half_xy: [0.020, 0.020], // 40x40 mm compact object -> fail-safe Zone(1) + 20 mm shift
        height_m: 0.0016,
        label: "pcb".into(),
        frame_id: AtomicU64::new(0),
        // Object stays on the table after lift -> simulates dropped / missed pick!
        picked_when_lifted: AtomicBool::new(false),
        picked: AtomicBool::new(false),
        suction: fake.clone(),
    });
    let init_box = source.project_box(&start_pose).unwrap();
    let ticker = spawn_ticker(sup.clone());

    let stamp = sup.inner().read().await.current_admission_stamp();
    let (id, _) = grasp::start(
        &sup,
        stamp,
        source,
        &json!({"label": "pcb", "box_norm": init_box}),
    )
    .await
    .expect("suction grasp start must succeed");

    let status = wait_action_done(&sup, id).await;
    ticker.abort();

    assert_eq!(status.state, "failed", "status={status:?}");
    assert_eq!(status.code.as_deref(), Some("DROPPED"));
    assert_eq!(status.holding, Some(false));
    let calls = fake.call_names();
    assert!(
        calls.iter().any(|c| c.starts_with("engage:Zone(1)")),
        "compact 40mm object must fail-safe to Zone(1), got {calls:?}"
    );
    assert!(
        calls.iter().any(|c| c.starts_with("release:All:Some(40)")),
        "dropped pick must release & vent cleanly, got {calls:?}"
    );
    assert!(
        !calls.iter().any(|c| c == "emergency_cut"),
        "must never follow release with emergency_cut: {calls:?}"
    );
    assert!(!fake.is_vacuum_on());
    assert!(sup.inner().read().await.held.is_none());
}

#[tokio::test]
async fn e04_suction_grasp_cancel_after_engage_releases_and_vents() {
    let setup = fast_v8_suction_setup(400, 40);
    let cfg = commissioned_suction_config(&setup);
    let cam = CamModel::assumed(&ARM, &setup, &cfg.camera_mount);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let fake = FakeSuction::new(EndEffectorLinkState::Ready);
    sup.set_tool_io(ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default()));

    let q_start: Vec<f32> = INSPECT
        .iter()
        .map(|&v| v as f32)
        .chain(std::iter::once(FROZEN_J7))
        .collect();
    let start_pose = ARM.fk(&INSPECT);
    let look = cam
        .plane_point(&start_pose, [cam.cx, cam.cy], setup.table_z_m)
        .unwrap();
    let obj_center = [look[0], look[1], setup.table_z_m];

    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        inner.commanded_positions = q_start.clone();
        inner.measured_positions = q_start.clone();
        inner.target_positions = q_start;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
    }

    let source = Arc::new(SimSuctionCamera {
        sup: sup.clone(),
        cam,
        object_center: obj_center,
        half_xy: [0.045, 0.045],
        height_m: 0.0016,
        label: "pcb".into(),
        frame_id: AtomicU64::new(0),
        picked_when_lifted: AtomicBool::new(true),
        picked: AtomicBool::new(false),
        suction: fake.clone(),
    });
    let init_box = source.project_box(&start_pose).unwrap();
    let ticker = spawn_ticker(sup.clone());

    let stamp = sup.inner().read().await.current_admission_stamp();
    let (id, _) = grasp::start(
        &sup,
        stamp,
        source,
        &json!({"label": "pcb", "box_norm": init_box}),
    )
    .await
    .unwrap();

    // Wait until pump has engaged during pre_pick, then issue a normal stop (not E-Stop).
    let wait_deadline = Instant::now() + Duration::from_secs(8);
    while !fake.is_vacuum_on() {
        assert!(Instant::now() < wait_deadline, "pump never engaged");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    {
        let mut inner = sup.inner().write().await;
        inner.stop_motion();
        inner.request_macro_stop();
    }

    let status = wait_action_done(&sup, id).await;
    // The control tick marks `last_action.state = "cancelled"` immediately on `request_macro_stop`,
    // while the off-RT orchestrator wakes up on its 20 ms poll to run `release_and_wait_vent`.
    let cleanup_deadline = Instant::now() + Duration::from_millis(500);
    while fake.is_vacuum_on() && Instant::now() < cleanup_deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    ticker.abort();

    assert_eq!(status.state, "cancelled", "status={status:?}");
    let calls = fake.call_names();
    assert!(calls.iter().any(|c| c.starts_with("engage:")));
    assert!(
        calls.iter().any(|c| c.starts_with("release:All:Some(40)")),
        "cancel after engage must release & vent cleanly, got {calls:?}"
    );
    assert!(!calls.iter().any(|c| c == "emergency_cut"));
    assert!(!fake.is_vacuum_on());
}

#[tokio::test]
async fn e05_suction_place_thin_pcb_waits_full_vent_ms_before_retreat() {
    let vent_ms = 220u32;
    let setup = fast_v8_suction_setup(20, vent_ms);
    let cfg = commissioned_suction_config(&setup);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let fake = FakeSuction::new(EndEffectorLinkState::Ready);
    let rt = ToolIoRuntime::new(fake.clone(), ToolIoSafetyConfig::default());
    // Simulate currently holding a thin PCB under vacuum.
    rt.handle()
        .engage(EndEffectorZone::All, Some(0))
        .await
        .unwrap();
    sup.set_tool_io(rt);

    let q_start: Vec<f32> = INSPECT
        .iter()
        .map(|&v| v as f32)
        .chain(std::iter::once(FROZEN_J7))
        .collect();
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        inner.commanded_positions = q_start.clone();
        inner.measured_positions = q_start.clone();
        inner.target_positions = q_start;
        inner.held = Some(armd::supervisor::HeldObject {
            label: "pcb".into(),
            spill_safe: false,
        });
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
    }

    let ticker = spawn_ticker(sup.clone());
    let stamp = sup.inner().read().await.current_admission_stamp();
    // Target z = -0.002 m (compliant press onto thin PCB below floor_z_m = 0.0, within max_bellows_overtravel_m = 0.005 m).
    let (id, _) = place::start(
        &sup,
        stamp,
        &json!({
            "position": [0.22, 0.0, -0.002],
            "rpy_deg": [0.0, 90.0, 0.0],
            "approach_height_m": 0.08,
            "release": true,
            "retreat": true,
            "speed_scale": 1.0
        }),
    )
    .await
    .expect("suction place start must succeed");

    let status = wait_action_done(&sup, id).await;
    let finished_at = Instant::now();
    ticker.abort();

    assert_eq!(status.state, "done", "status={status:?}");
    let calls = fake.call_names();
    assert!(
        calls
            .iter()
            .any(|c| c == &format!("release:All:Some({vent_ms})")),
        "expected release with full vent_ms={vent_ms}, got {calls:?}"
    );
    assert!(
        !calls.iter().any(|c| c == "emergency_cut"),
        "place release must NEVER call emergency_cut: {calls:?}"
    );
    let release_at = fake
        .first_call_at("release:")
        .expect("release timestamp recorded");
    let elapsed_after_release = finished_at.saturating_duration_since(release_at);
    assert!(
        elapsed_after_release >= Duration::from_millis(u64::from(vent_ms) - 15),
        "place must wait full vent_ms ({vent_ms} ms) before retreating; elapsed={elapsed_after_release:?}"
    );
    let inner = sup.inner().read().await;
    assert!(inner.held.is_none(), "place release must clear held state");
    assert!(
        (inner.commanded_positions[6] - FROZEN_J7).abs() < 1e-5,
        "J7 must remain frozen during suction place"
    );
}
