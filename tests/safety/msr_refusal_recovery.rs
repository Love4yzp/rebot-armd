//! Motor-settings recovery, milestone 2c (refusal path): end-to-end recovery
//! integration tests on the real RT executor harness with `FakeBus`.
//!
//! Covers:
//! 1. Full cockpit user path without a service restart: Enable refused with
//!    `MOTOR_TIMEOUT_UNSET` (J1–J6 TIMEOUT = 0, 0 `CMD_ENABLE` frames) → Restore
//!    via WS `/api/v1/calibration/mit_timeout` with enforced operator PIN grant,
//!    lease, torque off, verified rest → per-axis readbacks + reservation release
//!    → next Enable succeeds.
//! 2. J7 `CTRL_MODE` path: cold-start 2→4 on explicit Enable, verified-J7 drift
//!    → `ENABLE_FAILED` with typed `ctrl_mode_readback_mismatch` → Clear fault →
//!    next Enable restores 2→4; silent J7 omits typed mismatch detail.
//! 3. Combined J7 mode drift and unset TIMEOUT: clear the existing J7 fault,
//!    verify TIMEOUT before mode repair, Restore, then Enable.
//! 4. Ineligible Restore paths on real executor WS (missing/wrong PIN grant,
//!    failed lease, unsupported J7 target, off rest + live correction, stopped /
//!    E-stop, stale feedback, torqued): assert zero `RID_TIMEOUT` writes.
//! 5. Racing concurrent Restore requests serialize (`CONFIG_BUSY`), emit only
//!    one batch of 6 writes, and cleanly release the reservation.
//! 6. Partial Restore failure (verified J1, transmitted J2 without readback,
//!    untouched J3–J6): assert `applied` / `uncertain` / `not_attempted`,
//!    actual FakeBus registers, transaction release + fail-closed `Reconciling`,
//!    and full reservation release + retry after a pre-TX refusal.
//! 7. Review must-fix N2: Enable succeeds against the live ceiling
//!    `min(lease_expiry, request_deadline)` (not 500 ms), shortened request/lease
//!    deadlines expire with existing `DEADLINE_EXPIRED` / `LEASE_LOST` and zero
//!    `CMD_ENABLE` frames, and the existing `MIT_UNQUALIFIED` path is retained.

#[path = "../mit_support/mod.rs"]
mod mit_support;
#[path = "msr_enable_reprobe.rs"]
mod enable_reprobe;

use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::api::proxy::DetectorUpstream;
use armd::calibration::CalibrationDeps;
use armd::driver::{
    gripper_drive_from_profile, ArmDriver, DamiaoArmDriver, RangeCheckStatus,
    MOTOR_TIMEOUT_UNSET_RECOVERY_ACTION, MOTOR_TIMEOUT_UNSET_REPAIR_HINT,
};
use armd::grasp::GraspDeps;
use armd::mit::{self, MitJointQualification, MitQualificationFile};
use armd::model::{ArmConfig, MotorSettingsRestoreWatermark, MOTOR_SETTINGS_RESTORE_WATERMARK_KEY};
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::config_iface::{ConfigDomain, HoldState};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::rt_core::requests::config::{ConfigReply, ConfigRequest, CALIBRATION_PENDING_MARKER_NAME};
use armd::safety::SafetyState;
use armd::tracking::{JointTrackingConfig, TrackingStrategy};
use armd::{ArmSupervisor, OperatorAuth};
use futures_util::{SinkExt, StreamExt};
use mit_support::{assert_no_flash_write, FakeBus, SW_VER};
use serde_json::{json, Value};
use tokio::io::{AsyncRead, AsyncWrite, DuplexStream};
use tokio::net::TcpListener;
use tokio_tungstenite::{client_async, connect_async};
use tokio_tungstenite::tungstenite::client::IntoClientRequest;
use tokio_tungstenite::tungstenite::Message;

type WsStream<S = tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>> =
    tokio_tungstenite::WebSocketStream<S>;

struct DuplexListener(Option<DuplexStream>);

impl axum::serve::Listener for DuplexListener {
    type Io = DuplexStream;
    type Addr = ();

    async fn accept(&mut self) -> (DuplexStream, ()) {
        match self.0.take() {
            Some(stream) => (stream, ()),
            None => std::future::pending().await,
        }
    }

    fn local_addr(&self) -> std::io::Result<()> {
        Ok(())
    }
}

fn ms(v: u64) -> Duration {
    Duration::from_millis(v)
}

fn b601_config(lease_timeout_ms: u64) -> ArmConfig {
    ArmConfig {
        lease_timeout_ms,
        ..ArmConfig::rebot_dm()
    }
}

fn b601_limits(cfg: &ArmConfig) -> Vec<DamiaoLimits> {
    cfg.damiao_ranges
        .as_ref()
        .expect("rebot_dm damiao_ranges")
        .iter()
        .map(|r| r.limits())
        .collect()
}

fn pending_marker_path(calib_path: &Path) -> PathBuf {
    calib_path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join(CALIBRATION_PENDING_MARKER_NAME)
}

fn timeout_writes(bus: &FakeBus) -> Vec<(u16, u32)> {
    bus.tx_log()
        .into_iter()
        .filter(|f| {
            f.id == 0x7FF
                && f.dlc == 8
                && f.data[2] == damiao::REG_WRITE
                && f.data[3] == damiao::RID_TIMEOUT
        })
        .map(|f| {
            let id = u16::from_le_bytes([f.data[0], f.data[1]]);
            let val = u32::from_le_bytes([f.data[4], f.data[5], f.data[6], f.data[7]]);
            (id, val)
        })
        .collect()
}

fn enable_tx_count(bus: &FakeBus) -> usize {
    bus.tx_log()
        .iter()
        .filter(|f| f.data == damiao::CMD_ENABLE)
        .count()
}

struct ExecRig {
    sup: Arc<ArmSupervisor>,
    bus: FakeBus,
    handle: RtExecutorHandle,
    addr: Option<SocketAddr>,
    feeder_stop: Arc<AtomicBool>,
    feeder_paused: Arc<AtomicBool>,
    feeder_jh: tokio::task::JoinHandle<()>,
    server_jh: tokio::task::JoinHandle<()>,
    _dir: tempfile::TempDir,
    calib_path: PathBuf,
}

impl ExecRig {
    async fn start(
        cfg: ArmConfig,
        auth: OperatorAuth,
        init_bus: impl FnOnce(&mut mit_support::FakeBusState, &ArmConfig),
    ) -> Self {
        Self::start_with_setup(cfg, auth, init_bus, |_| {}).await
    }

    async fn start_with_setup(
        cfg: ArmConfig,
        auth: OperatorAuth,
        init_bus: impl FnOnce(&mut mit_support::FakeBusState, &ArmConfig),
        setup_sup: impl FnOnce(&mut armd::SupervisorInner),
    ) -> Self {
        Self::start_with_listener(cfg, auth, init_bus, setup_sup, None, false).await
    }

    async fn start_duplex(
        cfg: ArmConfig,
        init_bus: impl FnOnce(&mut mit_support::FakeBusState, &ArmConfig),
    ) -> (Self, WsStream<DuplexStream>) {
        let (client, server) = tokio::io::duplex(16 * 1024);
        let rig = Self::start_with_listener(
            cfg, OperatorAuth::disabled(), init_bus, |_| {}, Some(server), false,
        ).await;
        let (ws, _) = client_async("ws://localhost/api/v1/ws?obs_hz=5", client).await.unwrap();
        (rig, ws)
    }

    async fn start_with_listener(
        cfg: ArmConfig,
        auth: OperatorAuth,
        init_bus: impl FnOnce(&mut mit_support::FakeBusState, &ArmConfig),
        setup_sup: impl FnOnce(&mut armd::SupervisorInner),
        duplex: Option<DuplexStream>,
        unpowered_at_range_probe: bool,
    ) -> Self {
        Box::pin(async move {
        let dir = tempfile::tempdir().unwrap();
        let calib_path = dir.path().join("calibration.json");
        let setup_path = dir.path().join("grasp_setup.json");

        let limits = b601_limits(&cfg);
        let rest = cfg.resting_positions();
        let bus = FakeBus::new(&limits);
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest.get(i).copied().unwrap_or(0.0);
                m.v = 0.0;
                m.tau = 0.0;
                m.enabled = false;
                m.set_reg_u32(
                    damiao::RID_CTRL_MODE,
                    if i == 6 {
                        damiao::CTRL_MODE_POS_FORCE
                    } else {
                        damiao::CTRL_MODE_POS_VEL
                    },
                );
                m.set_reg_u32(damiao::RID_TIMEOUT, 0);
            }
            init_bus(s, &cfg);
            if unpowered_at_range_probe {
                for motor in &mut s.motors {
                    motor.silent = true;
                }
            } else {
                s.push_all_feedback();
            }
        });

        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
            .with_joint_limits(limits)
            .unwrap()
            .with_gripper_drive(gripper_drive_from_profile(&cfg).unwrap())
            .unwrap()
            .with_timeout_verification(cfg.expected_timeout_counts.clone())
            .unwrap();
        if unpowered_at_range_probe {
            // Use the RT startup range probe. Its RX-only pump leaves the first
            // status query to the startup survey even while the motors are silent.
            assert!(drv.startup_pre_owner_io(Instant::now() + Duration::from_secs(2)));
            bus.with(|s| {
                for motor in &mut s.motors {
                    motor.silent = false;
                }
                s.push_all_feedback();
            });
        } else {
            assert_eq!(drv.check_mapping_ranges().status, RangeCheckStatus::Passed);
        }

        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_operator_auth_enforced(auth.is_enforced()).await;
        if unpowered_at_range_probe {
            // Let the startup owner make the first status query. Polling here via
            // try_set_driver can leave an overlapping 0xCC before the startup survey.
            sup.try_mount_startup_driver(Box::new(drv)).await.unwrap();
        } else {
            sup.try_set_driver(Box::new(drv)).await.unwrap();
        }
        {
            let mut inner = sup.inner().write().await;
            setup_sup(&mut inner);
        }

        let feeder_stop = Arc::new(AtomicBool::new(false));
        let feeder_paused = Arc::new(AtomicBool::new(false));
        let fb_bus = bus.clone();
        let fb_stop = Arc::clone(&feeder_stop);
        let fb_paused = Arc::clone(&feeder_paused);
        let feeder_jh = tokio::spawn(async move {
            while !fb_stop.load(Ordering::Acquire) {
                if !fb_paused.load(Ordering::Acquire) {
                    fb_bus.with(|s| {
                        if s.rx.len() < 16 && s.pending.len() < 16 {
                            s.push_all_feedback();
                        }
                    });
                }
                tokio::time::sleep(ms(10)).await;
            }
        });

        let handle = sup
            .start_executor(ExecutorConfig::for_tests(ms(10)))
            .await
            .expect("start RT executor");

        let dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < dl {
            if sup.observation().await.is_ok_and(|o| o.feedback_valid) {
                break;
            }
            tokio::time::sleep(ms(10)).await;
        }
        assert!(
            sup.observation().await.is_ok_and(|o| o.feedback_valid),
            "executor did not publish fresh observation"
        );

        let det_up = DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
        let grasp_deps = GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
        let cal_deps = CalibrationDeps::new(calib_path.clone(), Some(setup_path), det_up.clone());
        let app = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            auth,
        );
        let (addr, server_jh) = if let Some(stream) = duplex {
            (None, tokio::spawn(async move {
                axum::serve(DuplexListener(Some(stream)), app).await.unwrap();
            }))
        } else {
            let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
            (Some(listener.local_addr().unwrap()), tokio::spawn(async move {
                axum::serve(listener, app).await.unwrap();
            }))
        };

        Self {
            sup,
            bus,
            handle,
            addr,
            feeder_stop,
            feeder_paused,
            feeder_jh,
            server_jh,
            _dir: dir,
            calib_path,
        }
        })
        .await
    }

    async fn connect_ws(&self, headers: &[(&str, &str)]) -> WsStream {
        let mut req = format!("ws://{}/api/v1/ws?obs_hz=5", self.addr.unwrap())
            .into_client_request()
            .unwrap();
        for (k, v) in headers {
            let name = axum::http::HeaderName::from_bytes(k.as_bytes()).unwrap();
            let val = axum::http::HeaderValue::from_str(v).unwrap();
            req.headers_mut().insert(name, val);
        }
        let (ws, _) = connect_async(req).await.expect("WS connect");
        ws
    }

    async fn unlock_pin(&self, pin: &str) -> (u16, Option<String>) {
        let client = reqwest::Client::new();
        let resp = client
            .post(format!("http://{}/api/v1/auth/unlock", self.addr.unwrap()))
            .json(&json!({ "pin": pin }))
            .send()
            .await
            .unwrap();
        let status = resp.status().as_u16();
        if status == 200 {
            let body: Value = resp.json().await.unwrap();
            (status, body["token"].as_str().map(str::to_owned))
        } else {
            (status, None)
        }
    }

    async fn epoch(&self) -> u64 {
        self.sup.observation().await.unwrap().epoch_id
    }

    async fn calibration_hold_state(&self) -> Option<HoldState> {
        match self
            .sup
            .dispatch_config_request(ConfigRequest::InspectHold(ConfigDomain::Calibration))
            .await
            .unwrap()
        {
            ConfigReply::HoldInspected { state, .. } => state,
            _ => panic!("unexpected InspectHold reply"),
        }
    }

    async fn assert_calibration_released(&self, ctx: &str) {
        let pub_cfg = self.sup.published_config().await.unwrap();
        assert!(
            !pub_cfg.calibration_busy && pub_cfg.calibration_txn_id.is_none(),
            "{ctx}: calibration txn still busy: busy={}, txn_id={:?}",
            pub_cfg.calibration_busy,
            pub_cfg.calibration_txn_id
        );
        assert_eq!(
            self.calibration_hold_state().await,
            None,
            "{ctx}: ConfigDomain::Calibration reservation was not released"
        );
        assert!(
            !pending_marker_path(&self.calib_path).exists(),
            "{ctx}: pending commit marker was not removed"
        );
    }

    async fn shutdown(self) {
        self.feeder_stop.store(true, Ordering::Release);
        let _ = self.feeder_jh.await;
        self.handle.stop_and_join();
        self.server_jh.abort();
    }
}

async fn ws_next_matching<S: AsyncRead + AsyncWrite + Unpin>(ws: &mut WsStream<S>, want: &[&str], timeout: Duration) -> Value {
    let dl = Instant::now() + timeout;
    while Instant::now() < dl {
        let rem = dl.saturating_duration_since(Instant::now());
        let next = tokio::time::timeout(rem.min(ms(200)), ws.next()).await;
        if let Ok(Some(Ok(Message::Text(txt)))) = next {
            if let Ok(v) = serde_json::from_str::<Value>(&txt) {
                if v["type"].as_str().is_some_and(|t| want.contains(&t)) {
                    return v;
                }
            }
        }
    }
    panic!("timed out waiting for WS frame in {want:?}");
}

async fn ws_send_expect<S: AsyncRead + AsyncWrite + Unpin>(ws: &mut WsStream<S>, msg: Value, want: &[&str]) -> Value {
    ws.send(Message::Text(msg.to_string().into())).await.unwrap();
    ws_next_matching(ws, want, Duration::from_secs(10)).await
}

async fn ws_acquire_lease<S: AsyncRead + AsyncWrite + Unpin>(ws: &mut WsStream<S>, client_id: &str) -> u64 {
    let r = ws_send_expect(
        ws,
        json!({"type": "acquire_lease", "client_id": client_id, "force": false, "seq": 1}),
        &["lease_granted"],
    )
    .await;
    r["generation"].as_u64().unwrap()
}

async fn ws_cmd<S: AsyncRead + AsyncWrite + Unpin>(
    ws: &mut WsStream<S>,
    req_id: u64,
    gen: u64,
    epoch_id: u64,
    path: &str,
    body: Value,
) -> Value {
    ws_send_expect(
        ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": gen,
            "epoch_id": epoch_id,
            "path": path,
            "body": body,
        }),
        &["command_ack", "command_reject"],
    )
    .await
}

fn assert_restore_watermark(reply: &Value, epoch: u64, before: f64, after: f64) {
    let wire = &reply[MOTOR_SETTINGS_RESTORE_WATERMARK_KEY];
    let watermark: MotorSettingsRestoreWatermark = serde_json::from_value(wire.clone())
        .unwrap_or_else(|err| panic!("invalid Restore watermark ({err}): {reply}"));
    assert_eq!(*wire, json!(watermark));
    assert_eq!(watermark.epoch_id, epoch);
    assert_eq!(watermark.driver_generation, 1, "the harness installed one driver");
    assert!((before * 1000.0) as u64 <= watermark.retired_uptime_ms, "{reply}");
    assert!(watermark.retired_uptime_ms <= (after * 1000.0) as u64, "{reply}");
    println!("Restore terminal: {reply}");
}

fn assert_timeout_unset_refusal(rej: &Value, expected_joints: &[&str]) {
    assert_eq!(rej["type"], json!("command_reject"), "{rej}");
    assert_eq!(rej["status"], json!(409), "{rej}");
    assert_eq!(rej["code"], json!("MOTOR_TIMEOUT_UNSET"), "{rej}");
    assert_eq!(rej["safety_state"], json!("Idle"), "{rej}");
    assert_eq!(
        rej["recovery_action"],
        json!(MOTOR_TIMEOUT_UNSET_RECOVERY_ACTION),
        "{rej}"
    );
    assert_eq!(rej["repair"], json!(MOTOR_TIMEOUT_UNSET_REPAIR_HINT), "{rej}");
    assert_eq!(rej["joints"], json!(expected_joints), "{rej}");
    for j in expected_joints {
        assert_eq!(rej["expected"][j], json!(2000), "{rej}");
        assert_eq!(rej["observed"][j], json!(0), "{rej}");
    }
    let msg = rej["message"].as_str().unwrap_or("");
    assert!(
        !msg.contains("Calibration page") && !msg.contains("cockpit banner"),
        "MOTOR_TIMEOUT_UNSET message must not embed English workflow: {msg}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_end_to_end_timeout_refusal_restore_and_enable_without_restart() {
    let rig = ExecRig::start(
        b601_config(5_000),
        OperatorAuth::enforced("246810", 1800),
        |s, _cfg| {
            // Default rig sets J1..J6 RID_TIMEOUT=0 and J7 CTRL_MODE=4 at folded rest. The motors
            // do not keep Enable's TIMEOUT restore, so Enable refuses and the banner Restore runs.
            for m in &mut s.motors[..6] {
                m.ignore_timeout_writes = true;
            }
        },
    )
    .await;

    let (status, tok) = rig.unlock_pin("246810").await;
    assert_eq!(status, 200);
    let cookie = format!("rebot_op={}", tok.unwrap());
    let mut ws = rig.connect_ws(&[("Cookie", &cookie)]).await;
    let gen = ws_acquire_lease(&mut ws, "msr_e2e").await;

    // 1. Enable refused with MOTOR_TIMEOUT_UNSET (J1..J6 TIMEOUT = 0), 0 CMD_ENABLE frames.
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let rej = ws_cmd(&mut ws, 1, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_timeout_unset_refusal(
        &rej,
        &["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"],
    );
    assert_eq!(enable_tx_count(&rig.bus), 0, "0 CMD_ENABLE frames on TIMEOUT refusal");
    let obs = rig.sup.observation().await.unwrap();
    assert_eq!(obs.safety_state, SafetyState::Idle);
    assert!(!obs.is_torqued);
    assert!(obs.fault.is_none());

    // 2. Restore via WS /api/v1/calibration/mit_timeout with verified rest, torque off, grant, lease.
    rig.bus.with(|s| s.motors.iter_mut().for_each(|m| m.ignore_timeout_writes = false));
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let restore = ws_cmd(
        &mut ws,
        2,
        gen,
        ep,
        mit::TIMEOUT_PATH,
        json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false}),
    )
    .await;
    assert_eq!(restore["type"], json!("command_ack"), "Restore failed: {restore}");
    assert_eq!(restore["dry_run"], json!(false));
    assert_eq!(restore["timeout_counts"], json!(2000));
    let rows = restore["commissioning"].as_array().expect("commissioning array");
    assert_eq!(rows.len(), 6, "expected 6 per-axis readbacks: {restore}");
    for (idx, row) in rows.iter().enumerate() {
        let j1 = (idx + 1) as u64;
        assert_eq!(row["before"]["joint"], json!(j1));
        assert_eq!(row["before"]["timeout_raw"], json!(0));
        assert_eq!(row["written_raw"], json!(2000));
        assert_eq!(row["ack_raw"], json!(2000));
        assert_eq!(row["readback"]["joint"], json!(j1));
        assert_eq!(row["readback"]["timeout_raw"], json!(2000));
    }
    assert_no_flash_write(&rig.bus.tx_log());
    assert_eq!(enable_tx_count(&rig.bus), 0, "Restore must emit 0 CMD_ENABLE frames");
    assert_eq!(
        timeout_writes(&rig.bus),
        vec![(1, 2000), (2, 2000), (3, 2000), (4, 2000), (5, 2000), (6, 2000)]
    );
    rig.bus.with(|s| {
        for j in 0..6 {
            assert_eq!(s.motors[j].reg_u32(damiao::RID_TIMEOUT), 2000);
        }
        assert_eq!(s.motors[6].reg_u32(damiao::RID_TIMEOUT), 0, "J7 TIMEOUT untouched");
    });
    rig.assert_calibration_released("after full Restore").await;

    // 3. Next Enable succeeds on the same executor without a service restart.
    let ep = rig.epoch().await;
    let ack = ws_cmd(&mut ws, 3, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], json!("command_ack"), "Enable after Restore failed: {ack}");
    let obs = rig.sup.observation().await.unwrap();
    assert_eq!(obs.safety_state, SafetyState::Armed);
    assert!(obs.is_torqued);
    assert!(obs.fault.is_none());

    let _ = ws.close(None).await;
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_j7_ctrl_mode_path_clear_fault_and_enable_restores_mode_4() {
    let rig = ExecRig::start(b601_config(5_000), OperatorAuth::disabled(), |s, _cfg| {
        for j in 0..6 {
            s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
        }
        // Cold start: J7 is in CTRL_MODE = 2 (POS_VEL) against base mode 4 (POS_FORCE).
        s.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL);
    })
    .await;

    let mut ws = rig.connect_ws(&[]).await;
    let gen = ws_acquire_lease(&mut ws, "msr_j7").await;

    // 1. Cold-start Enable restores J7 CTRL_MODE 2 -> 4 directly and arms without fault.
    let ep = rig.epoch().await;
    let ack_cold = ws_cmd(&mut ws, 1, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack_cold["type"], json!("command_ack"), "cold-start J7 enable failed: {ack_cold}");
    assert_eq!(
        rig.bus.with(|s| s.motors[6].ctrl_mode()),
        damiao::CTRL_MODE_POS_FORCE
    );

    // Disable cleanly so J7=4 remains verified in driver state.
    let ep = rig.epoch().await;
    let off1 = ws_cmd(&mut ws, 2, gen, ep, "/api/v1/torque", json!({"enable": false})).await;
    assert_eq!(off1["type"], json!("command_ack"), "disable failed: {off1}");

    // 2. Verified J7 drifts 4 -> 2 while idle: Enable fails with typed ctrl_mode_readback_mismatch.
    rig.bus.with(|s| {
        s.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL);
    });
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let rej_j7 = ws_cmd(&mut ws, 3, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(rej_j7["type"], json!("command_reject"), "{rej_j7}");
    assert_eq!(rej_j7["status"], json!(409));
    assert_eq!(rej_j7["code"], json!("ENABLE_FAILED"));
    assert_eq!(
        rej_j7["ctrl_mode_readback_mismatch"],
        json!({"joint": 7, "expected": 4, "observed": 2}),
        "{rej_j7}"
    );
    assert_eq!(enable_tx_count(&rig.bus), 0, "0 CMD_ENABLE frames on J7 mode mismatch");
    assert!(matches!(rig.sup.observation().await.unwrap().safety_state, SafetyState::Fault(_)));

    // 3. Clear fault -> next explicit Enable fixes J7 CTRL_MODE 2 -> 4 and arms cleanly.
    let ep = rig.epoch().await;
    let cf = ws_cmd(&mut ws, 4, gen, ep, "/api/v1/safety/clear_fault", json!({})).await;
    assert_eq!(cf["type"], json!("command_ack"), "clear_fault failed: {cf}");
    assert_eq!(rig.sup.observation().await.unwrap().safety_state, SafetyState::Idle);

    let ep = rig.epoch().await;
    let ack_fix = ws_cmd(&mut ws, 5, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack_fix["type"], json!("command_ack"), "Enable after clear_fault failed: {ack_fix}");
    assert_eq!(
        rig.bus.with(|s| s.motors[6].ctrl_mode()),
        damiao::CTRL_MODE_POS_FORCE
    );

    // 4. Disable, silence J7 -> typed, recoverable MOTOR_NO_REPLY naming J7, without a
    //    ctrl_mode_readback_mismatch and without leaving Idle.
    let ep = rig.epoch().await;
    assert_eq!(
        ws_cmd(&mut ws, 6, gen, ep, "/api/v1/torque", json!({"enable": false})).await["type"],
        json!("command_ack")
    );
    rig.bus.with(|s| s.motors[6].silent = true);
    let ep = rig.epoch().await;
    let rej_silent = ws_cmd(&mut ws, 7, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(rej_silent["type"], json!("command_reject"), "{rej_silent}");
    assert_eq!(rej_silent["code"], json!("MOTOR_NO_REPLY"), "{rej_silent}");
    assert_eq!(rej_silent["joints"], json!(["gripper"]), "{rej_silent}");
    assert_eq!(rej_silent["recoverable"], json!(true), "{rej_silent}");
    assert!(
        !rej_silent.as_object().unwrap().contains_key("ctrl_mode_readback_mismatch"),
        "silent J7 must not claim a mode mismatch: {rej_silent}"
    );
    assert_eq!(rig.sup.observation().await.unwrap().safety_state, SafetyState::Idle);

    let _ = ws.close(None).await;
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_combined_2026_11_30_incident_order_and_restore_before_enable() {
    {
        let (rig, mut ws) = ExecRig::start_duplex(
            b601_config(5_000),
            |s, _cfg| {
                for j in 0..6 {
                    s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
                }
            },
        )
        .await;
        let gen = ws_acquire_lease(&mut ws, "msr_inc_a").await;

        // Establish verified J7=4 then disable cleanly.
        let ep = rig.epoch().await;
        assert_eq!(
            ws_cmd(&mut ws, 1, gen, ep, "/api/v1/torque", json!({"enable": true})).await["type"],
            json!("command_ack")
        );
        let ep = rig.epoch().await;
        assert_eq!(
            ws_cmd(&mut ws, 2, gen, ep, "/api/v1/torque", json!({"enable": false})).await["type"],
            json!("command_ack")
        );

        rig.bus.with(|s| {
            s.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL);
        });
        rig.bus.clear_log();

        // Step 1: Enable hits J7 mismatch ENABLE_FAILED first.
        let ep = rig.epoch().await;
        let rej_j7 = ws_cmd(&mut ws, 3, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(rej_j7["code"], json!("ENABLE_FAILED"), "{rej_j7}");
        assert_eq!(
            rej_j7["ctrl_mode_readback_mismatch"],
            json!({"joint": 7, "expected": 4, "observed": 2})
        );
        assert_eq!(enable_tx_count(&rig.bus), 0);
        assert!(matches!(rig.sup.observation().await.unwrap().safety_state, SafetyState::Fault(_)));

        // While faulted, Restore is blocked with 0 config writes.
        let ep = rig.epoch().await;
        let blocked_restore = ws_cmd(
            &mut ws,
            4,
            gen,
            ep,
            mit::TIMEOUT_PATH,
            json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false}),
        )
        .await;
        assert_eq!(blocked_restore["type"], json!("command_reject"), "{blocked_restore}");
        assert_eq!(blocked_restore["code"], json!("MIT_TIMEOUT_ARMED"));
        assert!(timeout_writes(&rig.bus).is_empty());

        // Step 2: Clear fault returns to Idle.
        let ep = rig.epoch().await;
        let cf = ws_cmd(&mut ws, 5, gen, ep, "/api/v1/safety/clear_fault", json!({})).await;
        assert_eq!(cf["type"], json!("command_ack"), "{cf}");

        // Step 3: TIMEOUT registers are now unset and the motors do not keep Enable's restore
        // write. Refuse before any CTRL_MODE write.
        rig.bus.with(|s| {
            for j in 0..6 {
                s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 0);
                s.motors[j].ignore_timeout_writes = true;
            }
        });
        rig.bus.clear_log();
        let ep = rig.epoch().await;
        let rej_to = ws_cmd(&mut ws, 6, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_timeout_unset_refusal(
            &rej_to,
            &["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"],
        );
        assert_eq!(enable_tx_count(&rig.bus), 0);
        assert_eq!(
            rig.bus.with(|s| s.motors[6].ctrl_mode()),
            damiao::CTRL_MODE_POS_VEL,
            "unverified TIMEOUT must block J7 mode repair"
        );
        assert_eq!(rig.sup.observation().await.unwrap().safety_state, SafetyState::Idle);

        // Step 4: Restore J1..J6 TIMEOUT=2000.
        rig.bus.with(|s| s.motors.iter_mut().for_each(|m| m.ignore_timeout_writes = false));
        let ep = rig.epoch().await;
        let restore = ws_cmd(
            &mut ws,
            7,
            gen,
            ep,
            mit::TIMEOUT_PATH,
            json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false}),
        )
        .await;
        assert_eq!(restore["type"], json!("command_ack"), "{restore}");
        rig.assert_calibration_released("incident Part A").await;

        // Step 5: Final Enable succeeds cleanly.
        let ep = rig.epoch().await;
        let ok = ws_cmd(&mut ws, 8, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ok["type"], json!("command_ack"), "{ok}");
        let obs = rig.sup.observation().await.unwrap();
        assert_eq!(obs.safety_state, SafetyState::Armed);
        assert!(obs.is_torqued);

        let _ = ws.close(None).await;
        rig.shutdown().await;
    }

    {
        let (rig, mut ws) = ExecRig::start_duplex(b601_config(5_000), |s, _cfg| {
            for j in 0..6 {
                s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
            }
        })
        .await;
        let gen = ws_acquire_lease(&mut ws, "msr_inc_b").await;

        let ep = rig.epoch().await;
        assert_eq!(
            ws_cmd(&mut ws, 1, gen, ep, "/api/v1/torque", json!({"enable": true})).await["type"],
            json!("command_ack")
        );
        let ep = rig.epoch().await;
        assert_eq!(
            ws_cmd(&mut ws, 2, gen, ep, "/api/v1/torque", json!({"enable": false})).await["type"],
            json!("command_ack")
        );

        rig.bus.with(|s| {
            s.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL);
        });
        let ep = rig.epoch().await;
        let rej_j7 = ws_cmd(&mut ws, 3, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(rej_j7["code"], json!("ENABLE_FAILED"));
        assert_eq!(
            rej_j7["ctrl_mode_readback_mismatch"],
            json!({"joint": 7, "expected": 4, "observed": 2})
        );
        rig.bus.with(|s| {
            for motor in &mut s.motors[..6] {
                motor.set_reg_u32(damiao::RID_TIMEOUT, 0);
            }
        });

        let ep = rig.epoch().await;
        assert_eq!(
            ws_cmd(&mut ws, 4, gen, ep, "/api/v1/safety/clear_fault", json!({})).await["type"],
            json!("command_ack")
        );

        // FailedHold keeps is_torqued=true across clear_fault (never silently disables torque):
        // direct Restore is refused with MIT_TIMEOUT_ARMED (0 writes) until admitted Torque off.
        rig.bus.clear_log();
        let ep = rig.epoch().await;
        let rej_torqued = ws_cmd(
            &mut ws,
            5,
            gen,
            ep,
            mit::TIMEOUT_PATH,
            json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false}),
        )
        .await;
        assert_eq!(rej_torqued["type"], json!("command_reject"), "{rej_torqued}");
        assert_eq!(rej_torqued["code"], json!("MIT_TIMEOUT_ARMED"), "{rej_torqued}");
        assert!(timeout_writes(&rig.bus).is_empty());

        // Admitted Torque off at rest clears FailedHold -> Restore writes J1..J6 TIMEOUT=2000
        // while J7 is still mode 2 -> next Enable restores J7 2->4 and arms immediately.
        let ep = rig.epoch().await;
        assert_eq!(
            ws_cmd(&mut ws, 6, gen, ep, "/api/v1/torque", json!({"enable": false})).await["type"],
            json!("command_ack")
        );
        let ep = rig.epoch().await;
        let restore = ws_cmd(
            &mut ws,
            7,
            gen,
            ep,
            mit::TIMEOUT_PATH,
            json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false}),
        )
        .await;
        assert_eq!(restore["type"], json!("command_ack"), "{restore}");
        assert_eq!(rig.bus.with(|s| s.motors[6].ctrl_mode()), damiao::CTRL_MODE_POS_VEL);

        let ep = rig.epoch().await;
        let ok = ws_cmd(&mut ws, 8, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ok["type"], json!("command_ack"), "{ok}");
        assert_eq!(rig.bus.with(|s| s.motors[6].ctrl_mode()), damiao::CTRL_MODE_POS_FORCE);

        let _ = ws.close(None).await;
        rig.shutdown().await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_ineligible_restore_paths_perform_zero_config_writes() {
    let cfg = b601_config(5_000);
    let home: Vec<f32> = cfg.resting_positions().to_vec();
    let rig = ExecRig::start(cfg, OperatorAuth::enforced("246810", 1800), |_s, _cfg| {}).await;

    let restore_body = json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false});

    // 1. Wrong PIN unlock rejected at HTTP; missing PIN grant rejected on WS with 0 writes.
    let (bad_pin_status, bad_tok) = rig.unlock_pin("000000").await;
    assert_eq!(bad_pin_status, 403, "wrong PIN must be rejected");
    assert!(bad_tok.is_none());

    let mut ws_no_pin = rig.connect_ws(&[]).await;
    let gen_no_pin = ws_acquire_lease(&mut ws_no_pin, "no_pin").await;
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let r_nopin = ws_cmd(&mut ws_no_pin, 1, gen_no_pin, ep, mit::TIMEOUT_PATH, restore_body.clone()).await;
    assert_eq!(r_nopin["type"], json!("command_reject"), "{r_nopin}");
    assert_eq!(r_nopin["status"], json!(403), "{r_nopin}");
    assert_eq!(r_nopin["code"], json!("OPERATOR_REQUIRED"), "{r_nopin}");
    assert!(timeout_writes(&rig.bus).is_empty(), "missing PIN must emit 0 writes");

    // Invalid Bearer token also rejected with 0 writes.
    let mut ws_bad_tok = rig
        .connect_ws(&[("Authorization", "Bearer bogus_invalid_token")])
        .await;
    let ep = rig.epoch().await;
    let r_badtok = ws_cmd(&mut ws_bad_tok, 1, gen_no_pin, ep, mit::TIMEOUT_PATH, restore_body.clone()).await;
    assert_eq!(r_badtok["type"], json!("command_reject"), "{r_badtok}");
    assert!(timeout_writes(&rig.bus).is_empty(), "bad token must emit 0 writes");
    let _ = ws_bad_tok.close(None).await;

    // 2. Authorized operator WS, but failed lease (another client still holds lease + wrong gen).
    let (ok_status, tok) = rig.unlock_pin("246810").await;
    assert_eq!(ok_status, 200);
    let cookie = format!("rebot_op={}", tok.unwrap());
    let mut ws_op = rig.connect_ws(&[("Cookie", &cookie)]).await;
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let r_badlease = ws_cmd(&mut ws_op, 1, gen_no_pin + 99, ep, mit::TIMEOUT_PATH, restore_body.clone()).await;
    assert_eq!(r_badlease["type"], json!("command_reject"), "{r_badlease}");
    assert_eq!(r_badlease["code"], json!("LEASE_LOST"), "{r_badlease}");
    assert!(timeout_writes(&rig.bus).is_empty(), "failed lease must emit 0 writes");
    let _ = ws_no_pin.close(None).await;

    // Operator takes control (force lease) for the remaining gate tests.
    let lease = ws_send_expect(
        &mut ws_op,
        json!({"type": "acquire_lease", "client_id": "op_gate", "force": true, "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = lease["generation"].as_u64().unwrap();

    // 3. Unsupported targets (J7 included) -> 400 INVALID_COMMAND, 0 writes.
    rig.bus.clear_log();
    for bad_joints in [json!([7]), json!([1, 2, 3, 4, 5, 6, 7])] {
        let ep = rig.epoch().await;
        let r_j7 = ws_cmd(
            &mut ws_op,
            2,
            gen,
            ep,
            mit::TIMEOUT_PATH,
            json!({"joints": bad_joints, "timeout_counts": 2000, "dry_run": false}),
        )
        .await;
        assert_eq!(r_j7["type"], json!("command_reject"), "{r_j7}");
        assert_eq!(r_j7["status"], json!(400), "{r_j7}");
        assert_eq!(r_j7["code"], json!("INVALID_COMMAND"), "{r_j7}");
    }
    assert!(timeout_writes(&rig.bus).is_empty(), "J7 target must emit 0 writes");

    // 4. Off rest (move J3 outside 0.08 rad tolerance) -> ARM_NOT_AT_RESTING_POSE, 0 writes.
    rig.bus.with(|s| s.motors[2].q = home[2] + 0.14);
    tokio::time::sleep(ms(50)).await;
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let r_off = ws_cmd(&mut ws_op, 3, gen, ep, mit::TIMEOUT_PATH, restore_body.clone()).await;
    assert_eq!(r_off["type"], json!("command_reject"), "{r_off}");
    assert_eq!(r_off["code"], json!("ARM_NOT_AT_RESTING_POSE"), "{r_off}");
    assert!(timeout_writes(&rig.bus).is_empty(), "off-rest must emit 0 writes");
    rig.assert_calibration_released("after off-rest refusal").await;
    // Correct J3 back to folded rest.
    rig.bus.with(|s| s.motors[2].q = home[2]);
    tokio::time::sleep(ms(50)).await;

    // 5. Stopped (E-stop via REST /api/v1/safety/e_stop) -> MIT_TIMEOUT_ARMED, 0 writes.
    let estop_resp = reqwest::Client::new()
        .post(format!("http://{}/api/v1/safety/e_stop", rig.addr.unwrap()))
        .send()
        .await
        .unwrap();
    assert_eq!(estop_resp.status().as_u16(), 200);
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let r_stopped = ws_cmd(&mut ws_op, 5, gen, ep, mit::TIMEOUT_PATH, restore_body.clone()).await;
    assert_eq!(r_stopped["type"], json!("command_reject"), "{r_stopped}");
    assert_eq!(r_stopped["code"], json!("MIT_TIMEOUT_ARMED"), "{r_stopped}");
    assert!(timeout_writes(&rig.bus).is_empty(), "stopped must emit 0 writes");
    rig.assert_calibration_released("after stopped refusal").await;
    let ep = rig.epoch().await;
    assert_eq!(
        ws_cmd(&mut ws_op, 6, gen, ep, "/api/v1/safety/clear_fault", json!({})).await["type"],
        json!("command_ack")
    );

    // 6. Stale feedback / insufficient K=3 probes -> refused with 0 writes.
    rig.feeder_paused.store(true, Ordering::Release);
    rig.bus.with(|s| {
        for m in &mut s.motors {
            m.no_feedback = true;
        }
    });
    tokio::time::sleep(ms(160)).await;
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let r_stale = ws_cmd(&mut ws_op, 7, gen, ep, mit::TIMEOUT_PATH, restore_body.clone()).await;
    assert_eq!(r_stale["type"], json!("command_reject"), "{r_stale}");
    assert!(timeout_writes(&rig.bus).is_empty(), "stale feedback must emit 0 writes");
    rig.assert_calibration_released("after stale feedback refusal").await;

    // Re-enable feedback and verify all registers are still 0 before testing torqued refusal.
    rig.bus.with(|s| {
        for j in 0..6 {
            assert_eq!(s.motors[j].reg_u32(damiao::RID_TIMEOUT), 0);
        }
        for m in &mut s.motors {
            m.no_feedback = false;
        }
    });
    rig.feeder_paused.store(false, Ordering::Release);
    tokio::time::sleep(ms(60)).await;

    // 7. Torqued (arm enabled) -> MIT_TIMEOUT_ARMED, 0 writes.
    rig.bus.with(|s| {
        for j in 0..6 {
            s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
        }
    });
    let ep = rig.epoch().await;
    assert_eq!(
        ws_cmd(&mut ws_op, 8, gen, ep, "/api/v1/torque", json!({"enable": true})).await["type"],
        json!("command_ack")
    );
    rig.bus.clear_log();
    let ep = rig.epoch().await;
    let r_torqued = ws_cmd(
        &mut ws_op,
        9,
        gen,
        ep,
        mit::TIMEOUT_PATH,
        json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 1500, "dry_run": false}),
    )
    .await;
    assert_eq!(r_torqued["type"], json!("command_reject"), "{r_torqued}");
    assert_eq!(r_torqued["code"], json!("MIT_TIMEOUT_ARMED"), "{r_torqued}");
    assert!(timeout_writes(&rig.bus).is_empty(), "torqued must emit 0 writes");
    assert_no_flash_write(&rig.bus.tx_log());
    rig.bus.with(|s| {
        for j in 0..6 {
            assert_eq!(s.motors[j].reg_u32(damiao::RID_TIMEOUT), 2000);
        }
    });

    let _ = ws_op.close(None).await;
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_racing_restore_requests_serialize_and_release_reservation() {
    let rig = ExecRig::start(b601_config(5_000), OperatorAuth::disabled(), |s, _cfg| {
        // Delay one REG_WRITE ack within REGISTER_REPLY_TIMEOUT (50 ms) so the second racing WS
        // command arrives while the first transaction holds the calibration reservation.
        s.delay_next_reg_write_ack = Some(ms(25));
    })
    .await;

    let mut ws = rig.connect_ws(&[]).await;
    let gen = ws_acquire_lease(&mut ws, "msr_race").await;
    let ep = rig.epoch().await;
    rig.bus.clear_log();

    let body = json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false});
    // Send two Restore commands back-to-back without awaiting the first.
    for req_id in [10u64, 11u64] {
        ws.send(Message::Text(
            json!({
                "type": "command",
                "request_id": req_id,
                "generation": gen,
                "epoch_id": ep,
                "path": mit::TIMEOUT_PATH,
                "body": body,
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
    }

    let r1 = ws_next_matching(&mut ws, &["command_ack", "command_reject"], Duration::from_secs(10)).await;
    let r2 = ws_next_matching(&mut ws, &["command_ack", "command_reject"], Duration::from_secs(10)).await;
    let replies = [&r1, &r2];
    let acks: Vec<&Value> = replies.iter().copied().filter(|r| r["type"] == "command_ack").collect();
    let rejs: Vec<&Value> = replies.iter().copied().filter(|r| r["type"] == "command_reject").collect();
    assert_eq!(acks.len(), 1, "exactly one racing Restore must succeed: {replies:?}");
    assert_eq!(rejs.len(), 1, "exactly one racing Restore must be rejected: {replies:?}");
    assert_eq!(rejs[0]["status"], json!(409), "{:?}", rejs[0]);
    assert_eq!(rejs[0]["code"], json!("CONFIG_BUSY"), "{:?}", rejs[0]);
    assert_eq!(
        timeout_writes(&rig.bus).len(),
        6,
        "racing loser must emit 0 overlapping TIMEOUT writes"
    );
    assert_no_flash_write(&rig.bus.tx_log());
    rig.assert_calibration_released("after racing Restore").await;

    // Subsequent Enable works cleanly once the reservation is released.
    let ep = rig.epoch().await;
    let en = ws_cmd(&mut ws, 12, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(en["type"], json!("command_ack"), "Enable after racing Restore failed: {en}");

    let _ = ws.close(None).await;
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_partial_restore_reports_applied_uncertain_not_attempted_and_releases_txn() {
    // Part A: J1 verified, J2 write transmitted onto FakeBus without write ACK / readback,
    // J3..J6 untouched -> applied: [1], uncertain: [2], not_attempted: [3, 4, 5, 6].
    {
        let (rig, mut ws) = ExecRig::start_duplex(b601_config(5_000), |s, _cfg| {
            // J2 accepts the REG_WRITE (mutating its register to 2000) but drops its write ACK,
            // leaving J2 transmitted without readback confirmation.
            s.motors[1].no_write_ack = true;
        })
        .await;
        let gen = ws_acquire_lease(&mut ws, "msr_partial").await;
        let ep = rig.epoch().await;
        rig.bus.clear_log();
        let before = rig.sup.observation().await.unwrap().timestamp;

        let rej = ws_cmd(
            &mut ws,
            1,
            gen,
            ep,
            mit::TIMEOUT_PATH,
            json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false}),
        )
        .await;
        assert_eq!(rej["type"], json!("command_reject"), "{rej}");
        assert_eq!(rej["status"], json!(502), "{rej}");
        assert_restore_watermark(&rej, ep, before, rig.sup.observation().await.unwrap().timestamp);
        assert_eq!(rej["code"], json!("MIT_TIMEOUT_FAILED"), "{rej}");
        assert_eq!(rej["applied"], json!([1]), "{rej}");
        assert_eq!(rej["uncertain"], json!([2]), "{rej}");
        assert_eq!(rej["not_attempted"], json!([3, 4, 5, 6]), "{rej}");

        let comm = rej["commissioning"].as_array().expect("commissioning array");
        assert_eq!(comm.len(), 1, "only verified J1 appears in commissioning: {rej}");
        assert_eq!(comm[0]["readback"]["joint"], json!(1));
        assert_eq!(comm[0]["readback"]["timeout_raw"], json!(2000));

        // Inspect actual FakeBus wire frames and motor registers.
        assert_no_flash_write(&rig.bus.tx_log());
        assert_eq!(timeout_writes(&rig.bus), vec![(1, 2000), (2, 2000)]);
        rig.bus.with(|s| {
            assert_eq!(s.motors[0].reg_u32(damiao::RID_TIMEOUT), 2000, "J1 verified");
            assert_eq!(s.motors[1].reg_u32(damiao::RID_TIMEOUT), 2000, "J2 write transmitted");
            for j in 2..6 {
                assert_eq!(s.motors[j].reg_u32(damiao::RID_TIMEOUT), 0, "J{} untouched", j + 1);
            }
            assert_eq!(s.motors[6].reg_u32(damiao::RID_TIMEOUT), 0, "J7 untouched");
        });

        // ExecutorTxnGuard releases calibration_busy/txn_id while fail-closed B3 Reconciling
        // hold + pending marker + fault remain active because hardware RAM was partially mutated.
        let pub_cfg = rig.sup.published_config().await.unwrap();
        assert!(!pub_cfg.calibration_busy && pub_cfg.calibration_txn_id.is_none());
        assert_eq!(rig.calibration_hold_state().await, Some(HoldState::Reconciling));
        assert!(pending_marker_path(&rig.calib_path).exists());
        assert!(matches!(rig.sup.observation().await.unwrap().safety_state, SafetyState::Fault(_)));

        let _ = ws.close(None).await;
        rig.shutdown().await;
    }

    // Part B: Pre-TX failure (J1 reply_id != MST_ID before any write leaves host) ->
    // applied: [], uncertain: [], not_attempted: [1..6], 0 writes, FULL reservation release,
    // and manual Retry succeeds end-to-end once the motor identity is healthy.
    {
        let (rig, mut ws) = ExecRig::start_duplex(b601_config(5_000), |s, _cfg| {
            s.motors[0].set_reg_u32(damiao::RID_MST_ID, 0x55);
        })
        .await;
        let gen = ws_acquire_lease(&mut ws, "msr_pretx_retry").await;
        let ep = rig.epoch().await;
        rig.bus.clear_log();

        let body = json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false});
        let rej = ws_cmd(&mut ws, 1, gen, ep, mit::TIMEOUT_PATH, body.clone()).await;
        assert_eq!(rej["type"], json!("command_reject"), "{rej}");
        assert_eq!(rej["code"], json!("MIT_TIMEOUT_FAILED"), "{rej}");
        assert_eq!(rej["applied"], json!([]));
        assert_eq!(rej["uncertain"], json!([]));
        assert_eq!(rej["not_attempted"], json!([1, 2, 3, 4, 5, 6]));
        assert!(timeout_writes(&rig.bus).is_empty(), "pre-TX refusal must emit 0 writes");
        rig.assert_calibration_released("after pre-TX failure").await;

        // Fix J1 MST_ID and manually Retry -> all 6 verified, then Enable succeeds.
        rig.bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_MST_ID, 0x11));
        let ep = rig.epoch().await;
        let before = rig.sup.observation().await.unwrap().timestamp;
        let ok = ws_cmd(&mut ws, 2, gen, ep, mit::TIMEOUT_PATH, body).await;
        assert_eq!(ok["type"], json!("command_ack"), "Retry after pre-TX release failed: {ok}");
        assert_eq!(ok["commissioning"].as_array().unwrap().len(), 6);
        assert_restore_watermark(&ok, ep, before, rig.sup.observation().await.unwrap().timestamp);
        rig.assert_calibration_released("after Retry success").await;

        let ep = rig.epoch().await;
        let en = ws_cmd(&mut ws, 3, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(en["type"], json!("command_ack"), "Enable after Retry failed: {en}");

        let _ = ws.close(None).await;
        rig.shutdown().await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_enable_shortened_deadline_and_mit_unqualified_preserved() {
    // Part A (N2): Live ceiling is bounded by lease expiry + request deadline (not 500 ms).
    // 1. Shortened lease expiry mid-handshake expires with existing LEASE_LOST and 0 CMD_ENABLE.
    // 2. Normal default live ceiling (5 s lease, 5 s WS request) succeeds cleanly.
    {
        let slow_tx = Arc::new(AtomicBool::new(false));
        let slow_tx_cb = Arc::clone(&slow_tx);
        let rig = ExecRig::start(b601_config(90), OperatorAuth::disabled(), move |s, _cfg| {
            for j in 0..6 {
                s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
            }
            // Keep per-TX delay modest (2 ms, well inside REGISTER_REPLY_TIMEOUT = 50 ms) so
            // the shortened 90 ms lease expires cleanly as EnableAuthorityExpired -> LEASE_LOST
            // before any CMD_ENABLE frame leaves the host.
            s.on_tx = Some(Arc::new(move || {
                if slow_tx_cb.load(Ordering::Acquire) {
                    std::thread::sleep(ms(2));
                }
            }));
        })
        .await;
        let mut ws = rig.connect_ws(&[]).await;
        let gen = ws_acquire_lease(&mut ws, "msr_n2_short_lease").await;

        // Burn most of the 90 ms lease so Enable is admitted while the lease is still valid
        // (~15 ms left) and expires mid-readback before CMD_ENABLE.
        tokio::time::sleep(ms(75)).await;
        slow_tx.store(true, Ordering::Release);
        rig.bus.clear_log();
        let ep = rig.epoch().await;
        let rej = ws_cmd(&mut ws, 1, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(rej["type"], json!("command_reject"), "{rej}");
        let code = rej["code"].as_str().unwrap_or("");
        assert!(
            matches!(code, "LEASE_LOST" | "DEADLINE_EXPIRED"),
            "shortened lease/deadline must return existing LEASE_LOST or DEADLINE_EXPIRED, got: {rej}"
        );
        assert_eq!(enable_tx_count(&rig.bus), 0, "shortened authority must emit 0 CMD_ENABLE frames");

        let _ = ws.close(None).await;
        rig.shutdown().await;
    }

    // Part B (N2 request deadline): Shortened request deadline expires with DEADLINE_EXPIRED
    // and 0 CMD_ENABLE frames; restoring the default live ceiling allows Enable to succeed.
    {
        let rig = ExecRig::start(b601_config(5_000), OperatorAuth::disabled(), |s, _cfg| {
            for j in 0..6 {
                s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
            }
        })
        .await;
        let mut ws = rig.connect_ws(&[]).await;
        let gen = ws_acquire_lease(&mut ws, "msr_n2_req_dl").await;

        // 1 ms request deadline expires before the 10 ms executor release admits TorqueOn.
        rig.sup.set_legacy_torque_deadline_for_test(Some(ms(1)));
        rig.bus.clear_log();
        let ep = rig.epoch().await;
        let rej = ws_cmd(&mut ws, 1, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(rej["type"], json!("command_reject"), "{rej}");
        let code = rej["code"].as_str().unwrap_or("");
        assert!(
            matches!(code, "DEADLINE_EXPIRED" | "LEASE_LOST"),
            "shortened request deadline must return DEADLINE_EXPIRED or LEASE_LOST, got: {rej}"
        );
        assert_eq!(enable_tx_count(&rig.bus), 0, "expired request deadline must emit 0 CMD_ENABLE");

        // Restore default live ceiling (5 s lease, 5 s WS request) -> Enable succeeds.
        rig.sup.set_legacy_torque_deadline_for_test(None);
        let ep = rig.epoch().await;
        let ok = ws_cmd(&mut ws, 2, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ok["type"], json!("command_ack"), "Enable at live ceiling failed: {ok}");

        let _ = ws.close(None).await;
        rig.shutdown().await;
    }

    // Part C: Retain existing MIT_UNQUALIFIED path on an MIT-configured profile when the MIT
    // joint (J4) has TIMEOUT = 0 at Enable time (zero CMD_ENABLE frames).
    {
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints {
            j.strategy = TrackingStrategy::Position;
        }
        let j4 = &mut jt.joints[3];
        j4.strategy = TrackingStrategy::Mit;
        j4.kp = 10.0;
        j4.kd = 0.3;
        j4.hold_kp = Some(12.0);
        j4.hold_kd = Some(0.4);
        j4.effort_limit_nm = 3.0;
        j4.gravity_scale = 1.0;
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            workspace: None,
            joint_tracking: Some(jt),
            ..ArmConfig::rebot_dm()
        };
        let l4 = b601_limits(&cfg)[3];
        let qual = MitQualificationFile {
            version: mit::QUALIFICATION_VERSION,
            joints: vec![MitJointQualification {
                profile_id: "rebot_b601dm".into(),
                joint: 4,
                joint_name: cfg.joint_names[3].clone(),
                zero_fingerprint: mit::zero_fingerprint(0.0),
                motor_id: 4,
                reply_id: 0x14,
                esc_id: 4,
                mst_id: 0x14,
                sw_ver: SW_VER,
                pmax: l4.p_max,
                vmax: l4.v_max,
                tmax: l4.t_max,
                timeout_raw: 2000,
                timeout_unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
                timeout_unit_verified: true,
                tested_response: "disabled".into(),
                measured_expiry_ms: 101.0,
                worst_latency_ms: 8.0,
                load_envelope: "unloaded, supported".into(),
                max_kp: 15.0,
                max_kd: 0.5,
                effort_ceiling_nm: 4.0,
                date: "2026-11-22T00:00:00Z".into(),
                trace_id: "msr-2c".into(),
            }],
            invalidated: None,
        };
        let rig = ExecRig::start_with_setup(
            cfg,
            OperatorAuth::disabled(),
            |s, _cfg| {
                for j in 0..6 {
                    s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
                }
                // J4 loses RAM TIMEOUT = 0 while qualified for 2000.
                s.motors[3].set_reg_u32(damiao::RID_TIMEOUT, 0);
            },
            move |inner| {
                inner.set_calibration(Some(armd::calibration::CalibrationFile {
                    mit_qualification: serde_json::to_value(qual).ok(),
                    ..Default::default()
                }));
            },
        )
        .await;

        let mut ws = rig.connect_ws(&[]).await;
        let gen = ws_acquire_lease(&mut ws, "msr_mit_unqual").await;
        rig.bus.clear_log();
        let ep = rig.epoch().await;
        let rej = ws_cmd(&mut ws, 1, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(rej["type"], json!("command_reject"), "{rej}");
        assert_eq!(rej["status"], json!(409), "{rej}");
        let msg = rej["message"].as_str().unwrap_or("");
        assert!(
            rej["code"].as_str() == Some("MIT_UNQUALIFIED") || msg.contains("MIT_UNQUALIFIED"),
            "MIT profile mid-run TIMEOUT mismatch must surface MIT_UNQUALIFIED, got: {rej}"
        );
        assert!(
            msg.contains("timeout_raw readback 0 != qualified 2000"),
            "expected J4 qualification timeout mismatch detail, got: {rej}"
        );
        assert_ne!(rej["code"], json!("MOTOR_TIMEOUT_UNSET"), "{rej}");
        assert_eq!(enable_tx_count(&rig.bus), 0, "MIT_UNQUALIFIED must emit 0 CMD_ENABLE frames");

        let _ = ws.close(None).await;
        rig.shutdown().await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_repeated_idle_disable_ws_aliases_emit_no_disable_frames() {
    let (rig, mut ws) = ExecRig::start_duplex(b601_config(5_000), |s, _| {
        for m in &mut s.motors[..6] { m.ignore_timeout_writes = true; }
    }).await;
    let generation = ws_acquire_lease(&mut ws, "idle_disable").await;
    let epoch = rig.epoch().await;
    let refusal = ws_cmd(&mut ws, 1, generation, epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(refusal["code"], "MOTOR_TIMEOUT_UNSET", "{refusal}");
    rig.bus.clear_log();
    for (request, path) in ["/api/v1/torque", "/api/v1/arm", "/api/v1/torque"]
        .into_iter()
        .enumerate()
    {
        let reply = ws_cmd(&mut ws, request as u64 + 2, generation, epoch, path,
            json!({"enable": false})).await;
        assert_eq!(reply["type"], "command_ack", "{reply}");
        assert_eq!(reply["is_torqued"], false, "{reply}");
    }
    assert!(rig.bus.tx_log().iter().all(|frame| frame.data != damiao::CMD_DISABLE));
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_observation_projects_refusal_and_restore_without_scan() {
    use armd::model::{MotorSettingsRestoreGate as Gate, MotorSettingsRowStatus as Row, MotorSettingsState as State};

    let (rig, mut ws) = ExecRig::start_duplex(b601_config(5_000), |s, _| {
        for m in &mut s.motors[..6] { m.ignore_timeout_writes = true; }
    }).await;
    let gen = ws_acquire_lease(&mut ws, "msr_observation").await;
    let ep = rig.epoch().await;
    let before = rig.sup.observation().await.unwrap().motor_settings.unwrap();
    let target = before.restore_target.unwrap();
    assert_eq!(target.joints, [1, 2, 3, 4, 5, 6]);
    assert_eq!(target.timeout_counts, 2000);
    assert_eq!(before.state, State::Unknown);
    assert_eq!(before.restore_gate, Gate::Ready, "{before:?}");
    assert!(before.watermark.unwrap().sweep_start_uptime_ms.is_none());
    rig.bus.with(|s| s.motors[2].q += 0.14);
    tokio::time::sleep(ms(60)).await;
    let off_rest = rig.sup.observation().await.unwrap().motor_settings.unwrap();
    assert_eq!(off_rest.restore_gate, Gate::OffRest, "{off_rest:?}");
    let denied = ws_cmd(&mut ws, 10, gen, ep, mit::TIMEOUT_PATH,
        json!({"joints": target.joints, "timeout_counts": 2000, "dry_run": false})).await;
    assert_eq!(denied["code"], "ARM_NOT_AT_RESTING_POSE", "{denied}");
    assert!(denied.get(MOTOR_SETTINGS_RESTORE_WATERMARK_KEY).is_some(), "{denied}");
    assert!(timeout_writes(&rig.bus).is_empty());
    rig.bus.with(|s| s.motors[2].q -= 0.14);
    tokio::time::sleep(ms(60)).await;

    let refusal = ws_cmd(&mut ws, 11, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(refusal["code"], "MOTOR_TIMEOUT_UNSET", "{refusal}");
    let mismatch = rig.sup.observation().await.unwrap().motor_settings.unwrap();
    assert_eq!(mismatch.state, State::Mismatch);
    assert_eq!(mismatch.restore_gate, Gate::Ready);
    assert_eq!(mismatch.rows.len(), 6);
    for (joint, row) in (1..=6).zip(mismatch.rows.as_slice()) {
        assert_eq!((row.joint, row.expected, row.observed, row.status), (joint, 2000, Some(0), Row::Mismatch));
    }
    let wm = mismatch.watermark.unwrap();
    assert_eq!(wm.driver_generation, before.watermark.unwrap().driver_generation);
    assert!(wm.first_seen_uptime_ms <= wm.last_sample_uptime_ms);
    assert!(wm.last_sample_uptime_ms.is_some());
    assert!(wm.sweep_start_uptime_ms.is_none());
    println!("motor_settings JSON {}", serde_json::to_string(&mismatch).unwrap());

    let stream_settings = tokio::time::timeout(ms(1500), async {
        loop {
            if let Message::Text(frame) = ws.next().await.unwrap().unwrap() {
                let value: Value = serde_json::from_str(&frame).unwrap();
                let settings = &value["motor_settings"];
                if settings["state"] == "mismatch" {
                    break settings.clone();
                }
            }
        }
    }).await.expect("stream did not publish the refusal evidence");
    assert_eq!(stream_settings["rows"], serde_json::to_value(mismatch.rows).unwrap());
    assert!(stream_settings["watermark"].get("sweep_start_uptime_ms").is_none());

    rig.bus.with(|s| s.motors.iter_mut().for_each(|m| m.ignore_timeout_writes = false));
    let alternate = ws_cmd(&mut ws, 12, gen, ep, mit::TIMEOUT_PATH,
        json!({"joints": [1], "timeout_counts": 1000, "dry_run": false})).await;
    assert_eq!(alternate["type"], "command_ack", "{alternate}");
    let mismatched = rig.sup.observation().await.unwrap().motor_settings.unwrap();
    assert_eq!(mismatched.state, State::Mismatch);
    assert_eq!(mismatched.rows.as_slice()[0].observed, Some(1000));
    assert_eq!(mismatched.rows.as_slice()[0].status, Row::Mismatch);

    let restored = ws_cmd(&mut ws, 13, gen, ep, mit::TIMEOUT_PATH,
        json!({"joints": target.joints, "timeout_counts": 2000, "dry_run": false})).await;
    assert_eq!(restored["type"], "command_ack", "{restored}");
    let ready = rig.sup.observation().await.unwrap().motor_settings.unwrap();
    assert_eq!(ready.state, State::ReadyToEnable);
    assert_eq!(ready.rows.len(), 6);
    assert!(ready.rows.as_slice().iter().all(|row| row.status == Row::Match && row.observed == Some(2000)));
    assert!(serde_json::to_value(ready).unwrap().get("rows").is_none());

    let enabled = ws_cmd(&mut ws, 14, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(enabled["type"], "command_ack", "{enabled}");
    let torque_on = rig.sup.observation().await.unwrap().motor_settings.unwrap();
    assert_eq!(torque_on.restore_gate, Gate::TorqueOn, "{torque_on:?}");
    rig.shutdown().await;

    // A Damiao driver requires explicit register targets. Run the no-target profile
    // through the same executor owner without mounting a Damiao driver.
    let unsupported = ArmSupervisor::new(ArmConfig {
        expected_timeout_counts: None,
        ..b601_config(5_000)
    });
    let handle = unsupported.start_executor(ExecutorConfig::for_tests(ms(10))).await.unwrap();
    let observation = unsupported.observation().await.unwrap();
    assert!(!observation.positions.is_empty());
    assert!(observation.motor_settings.is_none());
    assert!(serde_json::to_value(observation).unwrap().get("motor_settings").is_none());
    handle.stop_and_join();
}
