//! W1-SAFE Commit 2 tests (tests-first): canonical `resting_pose` rest-pose envelope
//! across stopped torque-off, Damiao + RobStride driver gates (including K=3 whole-arm
//! causal window and multi-tick continuation), WS `mit_timeout` write vs `0.05` scalar
//! `motor_zero`, capability fail-closed, and `ZeroOffsetDriver` offset re-projection.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::{
    ArmDriver, ArmDriverError, DamiaoArmDriver, DisableKind, DriverCapabilities, JointTarget,
    PartialDisableReason, RestPoseGateStatus, RobStrideArmDriver, TorqueProgress, TxBudget,
};
use armd::model::{ArmConfig, JointState, RestingPosePolicy};
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::executor::ExecutorConfig;
use armd::safety::{FaultCode, FaultReason, SafetyError};
use armd::transport::{CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, TransportError};
use armd::{ArmSupervisor, OperatorAuth, SupervisorInner};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

fn ms(v: u64) -> Duration {
    Duration::from_millis(v)
}

fn b601_limits() -> [DamiaoLimits; 7] {
    let ranges = ArmConfig::rebot_dm().damiao_ranges.unwrap();
    std::array::from_fn(|i| ranges[i].limits())
}

#[derive(Clone, Copy)]
struct DmMotor {
    id: u16,
    q: f32,
    v: f32,
    tau: f32,
    enabled: bool,
    ctrl_mode: u32,
    timeout_counts: u32,
    set_zero_count: usize,
    limits: DamiaoLimits,
}

impl DmMotor {
    fn fb_frame(&self) -> CanFrame {
        let l = &self.limits;
        let p = damiao::float_to_uint(self.q, l.p_min, l.p_max, 16);
        let v = damiao::float_to_uint(self.v, l.v_min, l.v_max, 12);
        let t = damiao::float_to_uint(self.tau, l.t_min, l.t_max, 12);
        let state = u8::from(self.enabled);
        let data = [
            ((state & 0x0F) << 4) | (self.id as u8 & 0x0F),
            (p >> 8) as u8,
            p as u8,
            (v >> 4) as u8,
            (((v & 0x0F) << 4) | ((t >> 8) & 0x0F)) as u8,
            t as u8,
            30,
            30,
        ];
        CanFrame::new_standard(0x10 + self.id, &data).unwrap()
    }
}

struct DmBusState {
    clock: Option<Arc<MockClock>>,
    motors: [DmMotor; 7],
    rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    tx_log: Vec<CanFrame>,
    fail_disables_after: Option<usize>,
    disables_accepted: usize,
}

impl DmBusState {
    fn now(&self) -> Instant {
        self.clock.as_ref().map_or_else(Instant::now, |c| c.now())
    }

    fn push_all_fb(&mut self) {
        let now = self.now();
        for m in &self.motors {
            self.rx
                .push_back((m.fb_frame(), Some(CanRxTime::Monotonic(now))));
        }
    }
}

#[derive(Clone)]
struct DmBus(Arc<Mutex<DmBusState>>);

impl DmBus {
    fn with_mock_clock() -> (Self, Arc<MockClock>) {
        let clock = Arc::new(MockClock::new());
        (Self::new_inner(Some(clock.clone())), clock)
    }

    fn wall_clock() -> Self {
        Self::new_inner(None)
    }

    fn new_inner(clock: Option<Arc<MockClock>>) -> Self {
        let limits = b601_limits();
        let home = ArmConfig::rebot_dm().home_positions;
        let motors = std::array::from_fn(|i| DmMotor {
            id: (i + 1) as u16,
            q: home[i],
            v: 0.0,
            tau: 0.0,
            enabled: false,
            ctrl_mode: if i == 6 {
                damiao::CTRL_MODE_POS_FORCE
            } else {
                damiao::CTRL_MODE_POS_VEL
            },
            timeout_counts: if i == 6 { 0 } else { 2000 },
            set_zero_count: 0,
            limits: limits[i],
        });
        Self(Arc::new(Mutex::new(DmBusState {
            clock,
            motors,
            rx: VecDeque::new(),
            tx_log: Vec::new(),
            fail_disables_after: None,
            disables_accepted: 0,
        })))
    }

    fn with<R>(&self, f: impl FnOnce(&mut DmBusState) -> R) -> R {
        f(&mut self.0.lock().unwrap())
    }

    fn push_all_fb(&self) {
        self.with(|s| s.push_all_fb());
    }

    fn disable_count(&self) -> usize {
        self.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count()
        })
    }

    fn set_zero_count(&self) -> usize {
        self.with(|s| s.motors.iter().map(|m| m.set_zero_count).sum())
    }
}

impl CanTransport for DmBus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let mut s = self.0.lock().unwrap();
        if frame.data == damiao::CMD_DISABLE {
            if let Some(limit) = s.fail_disables_after {
                if s.disables_accepted >= limit {
                    return Err(TransportError::WouldBlock);
                }
                s.disables_accepted += 1;
            }
        }
        s.tx_log.push(*frame);
        let now = s.now();
        if frame.id == 0x7FF && frame.dlc == 8 {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let op = frame.data[2];
            let rid = frame.data[3];
            if let Some(m) = s.motors.iter_mut().find(|m| m.id == id) {
                match op {
                    0xCC => {
                        let f = m.fb_frame();
                        s.rx.push_back((f, Some(CanRxTime::Monotonic(now))));
                    }
                    damiao::REG_READ => {
                        let bytes = match rid {
                            damiao::RID_CTRL_MODE => m.ctrl_mode.to_le_bytes(),
                            damiao::RID_TIMEOUT => m.timeout_counts.to_le_bytes(),
                            damiao::RID_PMAX => m.limits.p_max.to_le_bytes(),
                            damiao::RID_VMAX => m.limits.v_max.to_le_bytes(),
                            damiao::RID_TMAX => m.limits.t_max.to_le_bytes(),
                            damiao::RID_ESC_ID => u32::from(m.id).to_le_bytes(),
                            damiao::RID_MST_ID => (0x10u32 + u32::from(m.id)).to_le_bytes(),
                            damiao::RID_SW_VER => 0x0001_0001u32.to_le_bytes(),
                            _ => 0u32.to_le_bytes(),
                        };
                        let data = [
                            frame.data[0],
                            frame.data[1],
                            damiao::REG_READ,
                            rid,
                            bytes[0],
                            bytes[1],
                            bytes[2],
                            bytes[3],
                        ];
                        let rep = CanFrame::new_standard(0x10 + m.id, &data).unwrap();
                        s.rx.push_back((rep, Some(CanRxTime::Monotonic(now))));
                    }
                    damiao::REG_WRITE => {
                        let val = u32::from_le_bytes([
                            frame.data[4],
                            frame.data[5],
                            frame.data[6],
                            frame.data[7],
                        ]);
                        if rid == damiao::RID_TIMEOUT {
                            m.timeout_counts = val;
                        } else if rid == damiao::RID_CTRL_MODE {
                            m.ctrl_mode = val;
                        }
                        let rep = CanFrame::new_standard(0x10 + m.id, &frame.data).unwrap();
                        s.rx.push_back((rep, Some(CanRxTime::Monotonic(now))));
                    }
                    _ => {}
                }
            }
            return Ok(());
        }
        let base_id = (frame.id & 0xFF) as u16;
        if let Some(m) = s.motors.iter_mut().find(|m| m.id == base_id) {
            if frame.data == damiao::CMD_ENABLE {
                m.enabled = true;
            } else if frame.data == damiao::CMD_DISABLE {
                m.enabled = false;
            } else if frame.data == damiao::CMD_SET_ZERO {
                m.set_zero_count += 1;
                m.q = 0.0;
            }
            let f = m.fb_frame();
            s.rx.push_back((f, Some(CanRxTime::Monotonic(now))));
        }
        Ok(())
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.receive_with_rx_time().map(|(f, _)| f)
    }

    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        let mut s = self.0.lock().unwrap();
        if let Some(f) = s.rx.pop_front() {
            return Ok(f);
        }
        Err(TransportError::WouldBlock)
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        self.0
            .lock()
            .unwrap()
            .clock
            .as_ref()
            .map(|c| c.clone() as Arc<dyn DriverClock>)
    }

    fn supports_nonblocking_rt(&self) -> bool {
        true
    }

    fn supports_bounded_flush(&self) -> bool {
        true
    }
}

fn make_damiao_driver(bus: DmBus, cfg: &ArmConfig) -> DamiaoArmDriver<DmBus> {
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, (1..=7).collect())
        .with_joint_limits(b601_limits().to_vec())
        .unwrap()
        .with_gripper_drive(armd::driver::gripper_drive_from_profile(cfg).unwrap())
        .unwrap()
        .with_timeout_verification(cfg.expected_timeout_counts.clone())
        .unwrap();
    drv.check_mapping_ranges();
    drv
}

fn make_rs_fb_frame(id: u8, q: f32, v: f32, tau: f32, fault_flags: u8) -> CanFrame {
    let p_u16 = (((q + 4.0 * std::f32::consts::PI) / (8.0 * std::f32::consts::PI)).clamp(0.0, 1.0)
        * 65535.0) as u16;
    let v_u16 = (((v + 44.0) / 88.0).clamp(0.0, 1.0) * 65535.0) as u16;
    let t_u16 = (((tau + 17.0) / 34.0).clamp(0.0, 1.0) * 65535.0) as u16;
    let ext_id = (2u32 << 24)
        | (u32::from(fault_flags) << 16)
        | (u32::from(id) << 8)
        | 0xFDu32;
    let data = [
        (p_u16 >> 8) as u8,
        p_u16 as u8,
        (v_u16 >> 8) as u8,
        v_u16 as u8,
        (t_u16 >> 8) as u8,
        t_u16 as u8,
        0x01,
        0x2C,
    ];
    CanFrame::new_extended(ext_id, &data).unwrap()
}

struct RsBusState {
    clock: Arc<MockClock>,
    rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    tx_log: Vec<CanFrame>,
}

#[derive(Clone)]
struct RsBus(Arc<Mutex<RsBusState>>);

impl RsBus {
    fn new(clock: Arc<MockClock>) -> Self {
        Self(Arc::new(Mutex::new(RsBusState {
            clock,
            rx: VecDeque::new(),
            tx_log: Vec::new(),
        })))
    }

    fn push_all(&self, q: [f32; 6], v: [f32; 6], tau: [f32; 6]) {
        let mut s = self.0.lock().unwrap();
        let now = s.clock.now();
        for i in 0..6 {
            s.rx.push_back((
                make_rs_fb_frame((i + 1) as u8, q[i], v[i], tau[i], 0),
                Some(CanRxTime::Monotonic(now)),
            ));
        }
    }

    fn take_tx(&self) -> Vec<CanFrame> {
        std::mem::take(&mut self.0.lock().unwrap().tx_log)
    }
}

impl CanTransport for RsBus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        self.0.lock().unwrap().tx_log.push(*frame);
        Ok(())
    }
    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.receive_with_rx_time().map(|(f, _)| f)
    }
    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        self.0
            .lock()
            .unwrap()
            .rx
            .pop_front()
            .ok_or(TransportError::WouldBlock)
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(self.0.lock().unwrap().clock.clone())
    }
    fn supports_nonblocking_rt(&self) -> bool {
        true
    }
    fn supports_bounded_flush(&self) -> bool {
        true
    }
}

async fn ws_next_non_state(
    ws: &mut tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
) -> Value {
    let dl = Instant::now() + Duration::from_secs(5);
    while Instant::now() < dl {
        let msg = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .expect("WS recv timeout")
            .expect("WS closed")
            .expect("WS err");
        if let Message::Text(txt) = msg {
            let v: Value = serde_json::from_str(&txt).unwrap();
            let ty = v["type"].as_str().unwrap_or("");
            if matches!(
                ty,
                "lease_granted" | "command_ack" | "command_reject" | "error"
            ) {
                return v;
            }
        }
    }
    panic!("timed out waiting for WS response");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_j6_minus_0067_passes_stopped_torque_off_and_mit_timeout_but_refuses_motor_zero() {
    let cfg = ArmConfig::rebot_dm();
    let home = cfg.home_positions.clone();
    let j6_rest_offset = home[5] - 0.067;

    // Part A: Stopped torque-off at J6 = home[5] - 0.067 (within 0.08 resting_pose tolerance,
    // outside 0.05 rest_pose_tolerance_rad) MUST succeed!
    {
        let (bus, clock) = DmBus::with_mock_clock();
        bus.with(|s| {
            s.motors[5].q = j6_rest_offset;
            s.push_all_fb();
        });
        let mut drv = make_damiao_driver(bus.clone(), &cfg);
        drv.read_joint_states().unwrap();
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        for _ in 0..4 {
            clock.advance(ms(12));
            bus.push_all_fb();
            inner.tick(0.02);
        }
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
        assert!(inner.is_torqued);

        // Latch a Fault while stopped and gather K=3 fresh rest samples at J6 = -0.067.
        inner
            .safety
            .trigger_fault_coded(FaultCode::HardwareFault, FaultReason::Other("test fault".into()));
        for _ in 0..5 {
            clock.advance(ms(25));
            bus.with(|s| {
                s.motors[5].q = j6_rest_offset;
                s.motors[5].v = 0.0;
                s.push_all_fb();
            });
            inner.tick(0.02);
        }
        bus.with(|s| s.tx_log.clear());
        inner
            .may_disable_torque_while_stopped()
            .expect("J6 at -0.067 (<= 0.08 resting_pose tol) must pass stopped torque-off");
        inner
            .disable_torque()
            .expect("stopped disable_torque must succeed at J6 = -0.067");
        assert!(
            bus.disable_count() >= 7,
            "CMD_DISABLE must be transmitted for all 7 joints"
        );
        assert!(!inner.is_torqued);
    }

    // Part B: Over real WS with RT Executor: at J6 = -0.067, disarmed & stationary:
    // - WS /api/v1/calibration/mit_timeout MUST succeed and write + readback 2000 on J6.
    // - WS /api/v1/calibration/motor_zero MUST be REFUSED (keeps 0.05 rad scalar)!
    {
        let bus = DmBus::wall_clock();
        bus.with(|s| {
            s.motors[5].q = j6_rest_offset;
            s.motors[5].timeout_counts = 0;
            s.push_all_fb();
        });
        let drv = make_damiao_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(ms(20)))
            .await
            .expect("start RT executor");

        // Feed continuous fresh feedback from a background task so K=3 rest window stays confirmed.
        let stop_feed = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let feed_bus = bus.clone();
        let feed_stop = Arc::clone(&stop_feed);
        let feeder = tokio::spawn(async move {
            while !feed_stop.load(std::sync::atomic::Ordering::Relaxed) {
                feed_bus.push_all_fb();
                tokio::time::sleep(ms(10)).await;
            }
        });
        tokio::time::sleep(ms(80)).await;

        let tmp_dir = tempfile::tempdir().unwrap();
        let calib_path = tmp_dir.path().join("calibration.json");
        let setup_path = tmp_dir.path().join("grasp_setup.json");
        let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
        let grasp_deps = armd::grasp::GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
        let cal_deps =
            armd::calibration::CalibrationDeps::new(calib_path, Some(setup_path), det_up.clone());
        let app = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            OperatorAuth::disabled(),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            axum::serve(listener, app).await.unwrap();
        });
        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
            .await
            .unwrap();
        ws.send(Message::Text(
            json!({"type": "acquire_lease", "client_id": "w1-rest", "force": false, "seq": 1})
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
        let lease_msg = ws_next_non_state(&mut ws).await;
        assert_eq!(lease_msg["type"], "lease_granted", "lease failed: {lease_msg}");
        let gen = lease_msg["generation"].as_u64().unwrap();
        let epoch = lease_msg["epoch_id"].as_u64().unwrap_or(1);

        // 1. WS mit_timeout write on J6 at -0.067 MUST succeed!
        ws.send(Message::Text(
            json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": epoch,
                "path": armd::mit::TIMEOUT_PATH,
                "body": { "joints": [6], "timeout_counts": 2000, "dry_run": false }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let t_reply = ws_next_non_state(&mut ws).await;
        assert_eq!(
            t_reply["type"], "command_ack",
            "WS mit_timeout at J6=-0.067 must succeed under resting_pose envelope, got: {t_reply}"
        );
        assert_eq!(
            bus.with(|s| s.motors[5].timeout_counts),
            2000,
            "J6 TIMEOUT must be written and verified as 2000"
        );

        // 2. WS motor_zero at J6=-0.067 MUST be REFUSED (0.05 rad scalar preserved)!
        ws.send(Message::Text(
            json!({
                "type": "command",
                "request_id": 2,
                "generation": gen,
                "epoch_id": epoch,
                "path": armd::motor_zero::PATH,
                "body": { "joints": [6], "method": "motor", "force": true, "dry_run": false }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let mz_reply = ws_next_non_state(&mut ws).await;
        assert_eq!(
            mz_reply["type"], "command_reject",
            "motor_zero at J6=-0.067 (> 0.05 scalar) must be refused, got: {mz_reply}"
        );
        assert_eq!(mz_reply["code"], "ARM_NOT_AT_RESTING_POSE", "{mz_reply}");
        assert_eq!(bus.set_zero_count(), 0, "0 CMD_SET_ZERO frames allowed");

        stop_feed.store(true, std::sync::atomic::Ordering::Relaxed);
        let _ = feeder.await;
        server.abort();
        handle.stop_and_join();
    }
}

#[test]
fn w1safe_aggregate_total_deviation_refuses_torque_off_and_blocks_k3_accumulation() {
    let cfg = ArmConfig::rebot_dm();
    let home = cfg.home_positions.clone();
    let (bus, clock) = DmBus::with_mock_clock();
    // Every arm joint is +0.04 rad (individually <= 0.05 AND <= 0.08), but total = 0.24 > 0.22!
    bus.with(|s| {
        for i in 0..6 {
            s.motors[i].q = home[i] + 0.04;
        }
        s.push_all_fb();
    });
    let mut drv = make_damiao_driver(bus.clone(), &cfg);
    drv.read_joint_states().unwrap();

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();

    // Releases 1 & 2: total deviation 0.24 > 0.22.
    for _ in 0..2 {
        clock.advance(ms(12));
        bus.push_all_fb();
        inner.tick(0.02);
    }
    assert!(
        inner.may_disable_torque_while_stopped().is_err(),
        "aggregate total deviation 0.24 > 0.22 must refuse stopped torque-off"
    );
    let gate_status_over = inner
        .driver
        .as_ref()
        .unwrap()
        .with_ref(|d| d.rest_pose_gate_status())
        .unwrap();
    assert_eq!(
        gate_status_over,
        RestPoseGateStatus::RefusedNonRest,
        "driver gate must report RefusedNonRest when total_dev 0.24 > 0.22"
    );

    // Release 3: move all 6 arm joints to exact rest (total_dev = 0.0 <= 0.22).
    // Releases 1-2 MUST NOT have accumulated K=2 credit, so 1 good release MUST NOT confirm K=3!
    clock.advance(ms(12));
    bus.with(|s| {
        for i in 0..6 {
            s.motors[i].q = home[i];
        }
        s.push_all_fb();
    });
    inner.tick(0.02);
    let status_after_1_good = inner
        .driver
        .as_ref()
        .unwrap()
        .with_ref(|d| d.rest_pose_gate_status())
        .unwrap();
    assert_ne!(
        status_after_1_good,
        RestPoseGateStatus::Confirmed,
        "releases 1-2 with total_dev > 0.22 must NOT count toward K=3 window"
    );

    // Releases 4 & 5 (each +12 ms -> 3 consecutive good whole-arm releases spanning 24 ms >= 20 ms):
    for _ in 0..2 {
        clock.advance(ms(12));
        bus.push_all_fb();
        inner.tick(0.02);
    }
    let status_after_3_good = inner
        .driver
        .as_ref()
        .unwrap()
        .with_ref(|d| d.rest_pose_gate_status())
        .unwrap();
    assert_eq!(
        status_after_3_good,
        RestPoseGateStatus::Confirmed,
        "3 consecutive good whole-arm releases spanning >= 20 ms must confirm K=3"
    );
    assert!(
        inner.may_disable_torque_while_stopped().is_ok(),
        "stopped torque-off must succeed once K=3 whole-arm envelope confirms"
    );
}

#[test]
fn w1safe_velocity_and_support_torque_violations_refuse_damiao_and_robstride() {
    // 1. Damiao velocity violation (J1.v = 0.02 > 0.005) and support-torque violation (J2.tau = 3.0 > 2.333)
    {
        let cfg = ArmConfig::rebot_dm();
        let (bus, clock) = DmBus::with_mock_clock();
        bus.push_all_fb();
        let mut drv = make_damiao_driver(bus.clone(), &cfg);
        drv.read_joint_states().unwrap();
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        for _ in 0..4 {
            clock.advance(ms(12));
            bus.push_all_fb();
            inner.tick(0.02);
        }
        assert!(inner.may_disable_torque_while_stopped().is_ok());

        // Inject velocity violation on J1 (max_velocity_of(0) = 0.005)
        clock.advance(ms(12));
        bus.with(|s| {
            s.motors[0].v = 0.02;
            s.push_all_fb();
        });
        inner.tick(0.02);
        assert!(
            inner.may_disable_torque_while_stopped().is_err(),
            "J1 velocity 0.02 > 0.005 must refuse stopped torque-off"
        );
        assert_eq!(
            inner
                .driver
                .as_ref()
                .unwrap()
                .with_ref(|d| d.rest_pose_gate_status())
                .unwrap(),
            RestPoseGateStatus::RefusedNonRest
        );

        // Return to still, confirm K=3, then inject support torque violation on J2 (limit 2.333)
        for _ in 0..3 {
            clock.advance(ms(12));
            bus.with(|s| {
                s.motors[0].v = 0.0;
                s.motors[1].tau = 0.0;
                s.push_all_fb();
            });
            inner.tick(0.02);
        }
        assert!(inner.may_disable_torque_while_stopped().is_ok());

        clock.advance(ms(12));
        bus.with(|s| {
            s.motors[1].tau = 3.0;
            s.push_all_fb();
        });
        inner.tick(0.02);
        assert!(
            inner.may_disable_torque_while_stopped().is_err(),
            "J2 support torque 3.0 > 2.333 must refuse stopped torque-off"
        );
        assert_eq!(
            inner
                .driver
                .as_ref()
                .unwrap()
                .with_ref(|d| d.rest_pose_gate_status())
                .unwrap(),
            RestPoseGateStatus::RefusedNonRest
        );
    }

    // 2. RobStride: J2=0.067 (<= 0.08 tol, > 0.05 scalar) passes; total_dev/vel/torque refuse.
    {
        let mut cfg = ArmConfig::default();
        cfg.dof = 6;
        cfg.joint_names = (1..=6).map(|i| format!("joint_{i}")).collect();
        cfg.limits.truncate(6);
        cfg.home_positions = vec![0.0; 6];
        cfg.rest_pose_tolerance_rad = 0.05;
        cfg.resting_pose = Some(RestingPosePolicy {
            positions: Some(vec![0.0; 6]),
            position_tolerances: vec![0.15, 0.08, 0.08, 0.08, 0.08, 0.08],
            max_total_deviation: 0.22,
            max_velocity: 0.015,
            joint_max_velocities: vec![0.005, 0.005, 0.005, 0.015, 0.015, 0.015],
            support_torque_limits: vec![(1, 2.333)],
            support_load_limits: vec![],
            feedback_max_age_ms: 100,
        });
        let clock = Arc::new(MockClock::new());
        let bus = RsBus::new(clock.clone());
        let mut drv = RobStrideArmDriver::new(bus.clone(), vec![1, 2, 3, 4, 5, 6]);
        drv.read_joint_states().unwrap();
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.is_torqued = true;
        inner
            .safety
            .trigger_fault_coded(FaultCode::HardwareFault, FaultReason::Other("rs".into()));

        // J2 = 0.067 within [0.08] -> K=3 confirms and allows disable!
        for _ in 0..3 {
            clock.advance(ms(12));
            bus.push_all([0.0, 0.067, 0.0, 0.0, 0.0, 0.0], [0.0; 6], [0.0; 6]);
            inner.tick(0.02);
        }
        assert_eq!(
            inner
                .driver
                .as_ref()
                .unwrap()
                .with_ref(|d| d.rest_pose_gate_status())
                .unwrap(),
            RestPoseGateStatus::Confirmed,
            "RobStride J2=0.067 must confirm under resting_pose 0.08 tolerance"
        );
        assert!(inner.may_disable_torque_while_stopped().is_ok());

        // Support torque violation on RobStride J2 (tau = 3.0 > 2.333) -> RefusedNonRest, 0 TX.
        clock.advance(ms(12));
        bus.push_all([0.0, 0.067, 0.0, 0.0, 0.0, 0.0], [0.0; 6], [0.0, 3.0, 0.0, 0.0, 0.0, 0.0]);
        inner.tick(0.02);
        let _ = bus.take_tx();
        assert_eq!(
            inner
                .driver
                .as_ref()
                .unwrap()
                .with_ref(|d| d.rest_pose_gate_status())
                .unwrap(),
            RestPoseGateStatus::RefusedNonRest
        );
        assert!(matches!(
            inner.disable_torque(),
            Err(SafetyError::TorqueOffWouldDrop { .. })
        ));
        assert!(bus.take_tx().is_empty(), "0 type-4 frames on torque violation");
    }
}

#[test]
fn w1safe_missing_capability_fails_closed_and_zero_offset_reprojects_envelope() {
    struct MockCapDriver {
        caps: DriverCapabilities,
        states: Vec<JointState>,
    }
    impl ArmDriver for MockCapDriver {
        fn capabilities(&self) -> DriverCapabilities {
            self.caps
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(self.states.clone())
        }
        fn write_joint_targets(
            &mut self,
            _targets: &[JointTarget],
        ) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn rest_pose_gate_status(&self) -> RestPoseGateStatus {
            RestPoseGateStatus::Confirmed
        }
        fn fresh_joint_positions_into(
            &self,
            joints: &[usize],
            _max_age: Duration,
            out: &mut [f32],
        ) -> bool {
            for (slot, &j) in out.iter_mut().zip(joints.iter()) {
                *slot = self.states[j].position;
            }
            true
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            out.clear();
            out.extend_from_slice(&self.states);
            Some(())
        }
    }

    let cfg = ArmConfig::rebot_dm();
    let states: Vec<JointState> = cfg
        .home_positions
        .iter()
        .map(|&q| JointState {
            position: q,
            velocity: 0.0,
            torque: 0.0,
            temperature: 30.0,
        })
        .collect();

    // Missing torque_feedback when support_torque_limits is non-empty -> fails closed!
    let inner_no_tau = SupervisorInner::new(cfg.clone()).with_driver(Box::new(MockCapDriver {
        caps: DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: false,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        },
        states: states.clone(),
    }));
    assert!(
        inner_no_tau.may_disable_torque_while_stopped().is_err(),
        "missing torque_feedback with support_torque_limits must fail closed"
    );

    // Missing velocity_feedback when max_velocity is configured -> fails closed!
    let inner_no_vel = SupervisorInner::new(cfg.clone()).with_driver(Box::new(MockCapDriver {
        caps: DriverCapabilities {
            velocity_feedback: false,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        },
        states,
    }));
    assert!(
        inner_no_vel.may_disable_torque_while_stopped().is_err(),
        "missing velocity_feedback with max_velocity must fail closed"
    );

    // ZeroOffsetDriver offset update re-projects RestPoseEnvelope AND resets K=3 window!
    let home = cfg.home_positions.clone();
    let (bus, clock) = DmBus::with_mock_clock();
    bus.with(|s| {
        s.motors[5].q = home[5] - 0.067;
        s.push_all_fb();
    });
    let mut raw_drv = make_damiao_driver(bus.clone(), &cfg);
    raw_drv.read_joint_states().unwrap();
    let wrapped = armd::joint_zero::ZeroOffsetDriver::new(Box::new(raw_drv), &[0.0; 7]);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(wrapped));
    inner.lease_enabled = false;
    for _ in 0..3 {
        clock.advance(ms(12));
        bus.push_all_fb();
        inner.tick(0.02);
    }
    assert_eq!(
        inner
            .driver
            .as_ref()
            .unwrap()
            .with_ref(|d| d.rest_pose_gate_status())
            .unwrap(),
        RestPoseGateStatus::Confirmed
    );

    // Shift J6 zero offset by +0.10 rad: raw (home[5] - 0.067) is now joint-space (home[5] - 0.167)!
    inner
        .driver
        .as_mut()
        .unwrap()
        .with_mut(|d| {
            d.joint_zero_mut()
                .set_joint_zero_offsets(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.10, 0.0]);
        })
        .unwrap();
    assert_ne!(
        inner
            .driver
            .as_ref()
            .unwrap()
            .with_ref(|d| d.rest_pose_gate_status())
            .unwrap(),
        RestPoseGateStatus::Confirmed,
        "offset change must reset K=3 rest window immediately"
    );
    clock.advance(ms(12));
    bus.push_all_fb();
    inner.tick(0.02);
    assert_eq!(
        inner
            .driver
            .as_ref()
            .unwrap()
            .with_ref(|d| d.rest_pose_gate_status())
            .unwrap(),
        RestPoseGateStatus::RefusedNonRest,
        "old raw motor pose must now be RefusedNonRest after offset shift"
    );

    // Move motor to new shifted rest pose (motor = home[5] + 0.10 - 0.067 -> joint = home[5] - 0.067).
    for _ in 0..3 {
        clock.advance(ms(12));
        bus.with(|s| {
            s.motors[5].q = home[5] + 0.10 - 0.067;
            s.push_all_fb();
        });
        inner.tick(0.02);
    }
    assert_eq!(
        inner
            .driver
            .as_ref()
            .unwrap()
            .with_ref(|d| d.rest_pose_gate_status())
            .unwrap(),
        RestPoseGateStatus::Confirmed,
        "re-projected envelope must confirm at shifted motor pose after K=3"
    );
}

#[test]
fn w1safe_multi_tick_disable_continuation_enforces_full_envelope() {
    let cfg = ArmConfig::rebot_dm();
    let (bus, clock) = DmBus::with_mock_clock();
    bus.with(|s| {
        for m in &mut s.motors {
            m.enabled = true;
        }
        s.push_all_fb();
    });
    // Cap per-tick TX budget to 4 frames so initial disable pass sends J1-J4 and leaves J5-J7 pending.
    let mut drv = make_damiao_driver(bus.clone(), &cfg).with_tx_budget(TxBudget {
        max_frames: 4,
        max_duration: ms(10),
        frame_max_age: ms(500),
    });
    drv.read_joint_states().unwrap();
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.is_torqued = true;
    for _ in 0..3 {
        clock.advance(ms(25));
        bus.push_all_fb();
        inner.tick(0.02);
    }

    // Inject backpressure after 4 CMD_DISABLE frames so tick 1 dispatches J1-J4 and leaves J5-J7 pending.
    bus.with(|s| {
        s.tx_log.clear();
        s.fail_disables_after = Some(4);
        s.disables_accepted = 0;
    });
    let started_at = clock.now();
    let first = inner
        .driver
        .as_mut()
        .unwrap()
        .with_mut(|d| {
            d.begin_control_release(100);
            d.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 64)
        })
        .unwrap();
    assert!(
        matches!(first, Ok(TorqueProgress::Pending { .. })),
        "backpressure after 4 disables must split disable across ticks: {first:?}"
    );
    assert_eq!(
        bus.disable_count(),
        4,
        "first tick must dispatch 4 disable frames (J1-J4) and pause on backpressure"
    );

    // Before the second tick dispatches J5-J7, clear backpressure and spike J5 velocity above
    // max_velocity_of(4) = 0.015 while position stays at 0.0! Continuation MUST abort with
    // PartialDisable(MotionBeyondRest { joint: 4 }).
    clock.advance(ms(25));
    bus.with(|s| {
        s.fail_disables_after = None;
        s.motors[4].v = 0.05;
        s.push_all_fb();
    });
    let second = inner
        .driver
        .as_mut()
        .unwrap()
        .with_mut(|d| {
            d.begin_control_release(101);
            d.poll_torque_budgeted(clock.now() + ms(5), 64)
        })
        .unwrap();
    assert!(
        matches!(
            second,
            Err(ArmDriverError::PartialDisable {
                reason: PartialDisableReason::MotionBeyondRest { joint: 4 },
                ..
            })
        ),
        "multi-tick disable continuation must enforce velocity envelope on remaining joints, got: {second:?}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_m3_motor_zero_uses_scalar_only_while_mit_timeout_enforces_canonical_envelope() {
    let cfg = ArmConfig::rebot_dm();
    let home = cfg.home_positions.clone();
    let bus = DmBus::wall_clock();
    // Every arm joint is +0.045 rad (within 0.05 rad scalar!), while aggregate deviation is
    // 6 * 0.045 = 0.27 > 0.22 max_total_deviation AND J2 torque 3.0 > 2.333 support limit:
    // - Canonical resting_pose envelope (mit_timeout / stopped torque-off) MUST REFUSE.
    // - Motor-zero (both single-joint initial admission and multi-joint [1, 2] mid-batch) MUST SUCCEED
    //   using the 0.05 rad scalar ONLY (Addendum 1 / decision item 2).
    bus.with(|s| {
        for i in 0..6 {
            s.motors[i].q = home[i] + 0.045;
            s.motors[i].v = 0.0;
            s.motors[i].timeout_counts = 0;
        }
        s.motors[1].tau = 3.0;
        s.push_all_fb();
    });
    let drv = make_damiao_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    sup.try_set_driver(Box::new(drv)).await.unwrap();
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(ms(20)))
        .await
        .expect("start RT executor");

    let stop_feed = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let feed_bus = bus.clone();
    let feed_stop = Arc::clone(&stop_feed);
    let feeder = tokio::spawn(async move {
        while !feed_stop.load(std::sync::atomic::Ordering::Relaxed) {
            feed_bus.push_all_fb();
            tokio::time::sleep(ms(10)).await;
        }
    });
    tokio::time::sleep(ms(80)).await;

    let tmp_dir = tempfile::tempdir().unwrap();
    let calib_path = tmp_dir.path().join("calibration.json");
    let setup_path = tmp_dir.path().join("grasp_setup.json");
    let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let grasp_deps = armd::grasp::GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
    let cal_deps =
        armd::calibration::CalibrationDeps::new(calib_path, Some(setup_path), det_up.clone());
    let app = armd::api::create_router_calibration(
        sup.clone(),
        det_up,
        grasp_deps,
        armd::diagnostics::DiagnosticsState::global(),
        cal_deps,
        OperatorAuth::disabled(),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        axum::serve(listener, app).await.unwrap();
    });
    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    ws.send(Message::Text(
        json!({"type": "acquire_lease", "client_id": "w1-m3", "force": false, "seq": 1})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let lease_msg = ws_next_non_state(&mut ws).await;
    assert_eq!(lease_msg["type"], "lease_granted", "lease failed: {lease_msg}");
    let gen = lease_msg["generation"].as_u64().unwrap();
    let epoch = lease_msg["epoch_id"].as_u64().unwrap_or(1);

    // 1. WS mit_timeout MUST be refused by the canonical envelope (total_dev 0.27 > 0.22, J2 tau > 2.333).
    ws.send(Message::Text(
        json!({
            "type": "command",
            "request_id": 1,
            "generation": gen,
            "epoch_id": epoch,
            "path": armd::mit::TIMEOUT_PATH,
            "body": { "joints": [1], "timeout_counts": 2000, "dry_run": false }
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let t_reply = ws_next_non_state(&mut ws).await;
    assert_eq!(
        t_reply["type"], "command_reject",
        "WS mit_timeout must enforce canonical resting_pose envelope, got: {t_reply}"
    );
    assert_eq!(t_reply["code"], "ARM_NOT_AT_RESTING_POSE", "{t_reply}");

    // 2. WS motor_zero on [1, 2] MUST SUCCEED because every joint is within 0.05 rad scalar!
    ws.send(Message::Text(
        json!({
            "type": "command",
            "request_id": 2,
            "generation": gen,
            "epoch_id": epoch,
            "path": armd::motor_zero::PATH,
            "body": { "joints": [1, 2], "method": "motor", "force": true, "dry_run": false }
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();
    let mz_reply = ws_next_non_state(&mut ws).await;
    assert_eq!(
        mz_reply["type"], "command_ack",
        "motor_zero at +0.045 rad/joint (within 0.05 scalar) must succeed without requiring canonical envelope, got: {mz_reply}"
    );
    assert_eq!(
        bus.set_zero_count(),
        2,
        "both J1 and J2 CMD_SET_ZERO frames must be emitted"
    );

    stop_feed.store(true, std::sync::atomic::Ordering::Relaxed);
    let _ = feeder.await;
    server.abort();
    handle.stop_and_join();
}

#[test]
fn w1safe_m4_profile_validation_rejects_resting_pose_feedback_max_age_too_small_for_k3() {
    // Formula: max((K-1) * period_ms, 20 ms K=3 min span) + margin <= min(feedback_max_age_ms, 100 ms),
    // where K = 3 and jitter margin = max(period_ms / 2, 10 ms).
    //
    // 50 Hz (period = 20 ms): min required = max(40, 20) + max(10, 10) = 50 ms.
    for bad_ms in [0u64, 10, 20, 49] {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        cfg.resting_pose.as_mut().unwrap().feedback_max_age_ms = bad_ms;
        let err = cfg
            .validate()
            .expect_err(&format!("50 Hz feedback_max_age_ms={bad_ms} must be rejected"));
        assert!(
            err.contains("resting_pose.feedback_max_age_ms") && err.contains("50 ms"),
            "expected clear config error mentioning resting_pose.feedback_max_age_ms and 50 ms, got: {err}"
        );
    }
    for ok_ms in [50u64, 100] {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        cfg.resting_pose.as_mut().unwrap().feedback_max_age_ms = ok_ms;
        cfg.validate()
            .unwrap_or_else(|e| panic!("50 Hz feedback_max_age_ms={ok_ms} must pass: {e}"));
    }

    // 200 Hz (period = 5 ms): the startup TIMEOUT gate raises the age floor to 40 ms.
    let mut cfg_200 = ArmConfig::rebot_dm();
    cfg_200.control_frequency_hz = 200;
    cfg_200.tx_budget_ms = Some(2);
    cfg_200.resting_pose.as_mut().unwrap().feedback_max_age_ms = 39;
    let err_200 = cfg_200
        .validate()
        .expect_err("200 Hz feedback_max_age_ms=39 must be rejected (< 40 ms)");
    assert!(
        err_200.contains("resting_pose.feedback_max_age_ms") && err_200.contains("40 ms"),
        "got: {err_200}"
    );
    cfg_200.resting_pose.as_mut().unwrap().feedback_max_age_ms = 40;
    cfg_200.validate().expect("200 Hz feedback_max_age_ms=40 must pass");

    // Boundary 25 Hz (period = 40 ms): (3-1)*40 + max(20, 10) = 100 ms <= min(100, 100) -> PASS!
    let mut cfg_25 = ArmConfig::rebot_dm();
    cfg_25.control_frequency_hz = 25;
    cfg_25.resting_pose.as_mut().unwrap().feedback_max_age_ms = 100;
    cfg_25
        .validate()
        .expect("25 Hz feedback_max_age_ms=100 (effective 100 ms >= 100 ms) must pass");
    cfg_25.resting_pose.as_mut().unwrap().feedback_max_age_ms = 99;
    let err_25_99 = cfg_25
        .validate()
        .expect_err("25 Hz feedback_max_age_ms=99 (< 100 ms) must be rejected");
    assert!(
        err_25_99.contains("resting_pose.feedback_max_age_ms") && err_25_99.contains("100 ms"),
        "got: {err_25_99}"
    );

    // Boundary 20 Hz (period = 50 ms): (3-1)*50 + max(25, 10) = 125 ms > min(250, 100) = 100 ms -> REJECT!
    let mut cfg_20 = ArmConfig::rebot_dm();
    cfg_20.control_frequency_hz = 20;
    cfg_20.resting_pose.as_mut().unwrap().feedback_max_age_ms = 250;
    let err_20 = cfg_20
        .validate()
        .expect_err("20 Hz feedback_max_age_ms=250 (effective 100 ms < 125 ms) must be rejected");
    assert!(
        err_20.contains("resting_pose.feedback_max_age_ms")
            && err_20.contains("100 ms")
            && err_20.contains("125 ms"),
        "got: {err_20}"
    );

    // 15 Hz (period = 67 ms): (3-1)*67 + max(33, 10) = 167 ms > min(250, 100) = 100 ms -> REJECT!
    let mut cfg_15 = ArmConfig::rebot_dm();
    cfg_15.control_frequency_hz = 15;
    cfg_15.resting_pose.as_mut().unwrap().feedback_max_age_ms = 250;
    let err_15 = cfg_15
        .validate()
        .expect_err("15 Hz feedback_max_age_ms=250 (effective 100 ms < 167 ms) must be rejected");
    assert!(
        err_15.contains("resting_pose.feedback_max_age_ms")
            && err_15.contains("100 ms")
            && err_15.contains("167 ms"),
        "got: {err_15}"
    );

    // Without resting_pose configured, low frequency is not rejected by resting_pose validation.
    let mut cfg_no_rp = ArmConfig::rebot_dm();
    cfg_no_rp.control_frequency_hz = 10;
    cfg_no_rp.resting_pose = None;
    cfg_no_rp
        .validate()
        .expect("profile without resting_pose must not fail resting_pose feedback_max_age_ms check");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_r2_m3_legacy_ws_motor_zero_uses_scalar_gate_only() {
    let cfg = ArmConfig::rebot_dm();
    let home = cfg.home_positions.clone();

    // Part A: Legacy WS motor_zero at +0.045 rad/joint (within 0.05 scalar, total_dev 0.27 > 0.22
    // canonical envelope, J2 tau 3.0 > 2.333) MUST SUCCEED via the scalar MotorZeroDisable gate!
    {
        let bus = DmBus::wall_clock();
        bus.with(|s| {
            for i in 0..6 {
                s.motors[i].q = home[i] + 0.045;
                s.motors[i].v = 0.0;
                s.motors[i].timeout_counts = 2000;
            }
            s.motors[1].tau = 3.0;
            s.push_all_fb();
        });
        let drv = make_damiao_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        assert_eq!(sup.owner_mode(), armd::supervisor::OWNER_LEGACY);

        // Background legacy tick loop keeps feedback fresh and builds K=3 scalar window.
        let stop_loop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let loop_stop = Arc::clone(&stop_loop);
        let loop_bus = bus.clone();
        let loop_sup = sup.clone();
        let ticker = tokio::spawn(async move {
            while !loop_stop.load(std::sync::atomic::Ordering::Relaxed) {
                loop_bus.push_all_fb();
                loop_sup.tick(0.02).await;
                tokio::time::sleep(ms(12)).await;
            }
        });
        tokio::time::sleep(ms(100)).await;

        let tmp_dir = tempfile::tempdir().unwrap();
        let calib_path = tmp_dir.path().join("calibration.json");
        let setup_path = tmp_dir.path().join("grasp_setup.json");
        let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
        let grasp_deps = armd::grasp::GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
        let cal_deps =
            armd::calibration::CalibrationDeps::new(calib_path, Some(setup_path), det_up.clone());
        let app = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            OperatorAuth::disabled(),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            axum::serve(listener, app).await.unwrap();
        });
        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
            .await
            .unwrap();
        ws.send(Message::Text(
            json!({"type": "acquire_lease", "client_id": "w1-r2-m3", "force": false, "seq": 1})
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
        let lease_msg = ws_next_non_state(&mut ws).await;
        assert_eq!(lease_msg["type"], "lease_granted", "lease failed: {lease_msg}");
        let gen = lease_msg["generation"].as_u64().unwrap();
        let epoch = lease_msg["epoch_id"].as_u64().unwrap_or(1);

        ws.send(Message::Text(
            json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": epoch,
                "path": armd::motor_zero::PATH,
                "body": { "joints": [1, 2], "method": "motor", "force": true, "dry_run": false }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let mz_reply = ws_next_non_state(&mut ws).await;
        assert_eq!(
            mz_reply["type"], "command_ack",
            "legacy WS motor_zero at +0.045 rad/joint (within 0.05 scalar) must succeed via scalar MotorZeroDisable gate, got: {mz_reply}"
        );
        assert_eq!(bus.set_zero_count(), 2, "legacy WS motor_zero must emit 2 CMD_SET_ZERO frames");

        stop_loop.store(true, std::sync::atomic::Ordering::Relaxed);
        let _ = ticker.await;
        server.abort();
    }

    // Part B: Legacy WS motor_zero at J6 = -0.067 (inside 0.08 envelope, outside 0.05 scalar)
    // MUST STILL BE REFUSED with 0 CMD_SET_ZERO!
    {
        let bus = DmBus::wall_clock();
        bus.with(|s| {
            s.motors[5].q = home[5] - 0.067;
            s.motors[5].v = 0.0;
            s.push_all_fb();
        });
        let drv = make_damiao_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();

        let stop_loop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let loop_stop = Arc::clone(&stop_loop);
        let loop_bus = bus.clone();
        let loop_sup = sup.clone();
        let ticker = tokio::spawn(async move {
            while !loop_stop.load(std::sync::atomic::Ordering::Relaxed) {
                loop_bus.push_all_fb();
                loop_sup.tick(0.02).await;
                tokio::time::sleep(ms(12)).await;
            }
        });
        tokio::time::sleep(ms(100)).await;

        let tmp_dir = tempfile::tempdir().unwrap();
        let calib_path = tmp_dir.path().join("calibration.json");
        let setup_path = tmp_dir.path().join("grasp_setup.json");
        let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
        let grasp_deps = armd::grasp::GraspDeps::http(det_up.clone(), Some(setup_path.clone()));
        let cal_deps =
            armd::calibration::CalibrationDeps::new(calib_path, Some(setup_path), det_up.clone());
        let app = armd::api::create_router_calibration(
            sup.clone(),
            det_up,
            grasp_deps,
            armd::diagnostics::DiagnosticsState::global(),
            cal_deps,
            OperatorAuth::disabled(),
        );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            axum::serve(listener, app).await.unwrap();
        });
        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws"))
            .await
            .unwrap();
        ws.send(Message::Text(
            json!({"type": "acquire_lease", "client_id": "w1-r2-m3b", "force": false, "seq": 1})
                .to_string()
                .into(),
        ))
        .await
        .unwrap();
        let lease_msg = ws_next_non_state(&mut ws).await;
        let gen = lease_msg["generation"].as_u64().unwrap();
        let epoch = lease_msg["epoch_id"].as_u64().unwrap_or(1);

        ws.send(Message::Text(
            json!({
                "type": "command",
                "request_id": 1,
                "generation": gen,
                "epoch_id": epoch,
                "path": armd::motor_zero::PATH,
                "body": { "joints": [6], "method": "motor", "force": true, "dry_run": false }
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let mz_reply = ws_next_non_state(&mut ws).await;
        assert_eq!(
            mz_reply["type"], "command_reject",
            "legacy WS motor_zero at J6=-0.067 (> 0.05 scalar) must be refused, got: {mz_reply}"
        );
        assert_eq!(mz_reply["code"], "ARM_NOT_AT_RESTING_POSE", "{mz_reply}");
        assert_eq!(bus.set_zero_count(), 0);

        stop_loop.store(true, std::sync::atomic::Ordering::Relaxed);
        let _ = ticker.await;
        server.abort();
    }
}
