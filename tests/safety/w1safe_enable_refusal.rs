//! W1-SAFE Commit 1 tests: attempt-scoped enable-TX evidence, zero-frame `MOTOR_TIMEOUT_UNSET`
//! refusal across both owners (Legacy + RT Executor), shutdown disarm proof after refusal,
//! post-idle TIMEOUT recheck, and J7 pre-enable hold energization fail-closed proof.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::auth::OperatorGrant;
use armd::driver::{gripper_drive_from_profile, ArmDriver, DamiaoArmDriver, EnableState};
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::executor::ExecutorConfig;
use armd::rt_core::requests::lease::{OwnerAuthPolicy, TorqueWsOutcome};
use armd::supervisor::EnableLifecycle;
use armd::transport::{CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, TransportError};
use armd::{
    create_router, ArmConfig, ArmSupervisor, FaultCode, OperatorAuth, SafetyState,
    SupervisorInner, TorqueIntent,
};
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
struct SimMotor {
    id: u16,
    q: f32,
    v: f32,
    tau: f32,
    enabled: bool,
    silent: bool,
    ctrl_mode: u32,
    timeout_counts: u32,
    limits: DamiaoLimits,
}

impl SimMotor {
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

struct BusState {
    clock: Option<Arc<MockClock>>,
    motors: [SimMotor; 7],
    rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    tx_log: Vec<CanFrame>,
    fail_pos_force_tx_non_bp: bool,
    fail_flush_after_pos_force: bool,
    saw_pos_force_hold: bool,
    drop_enable: bool,
    auto_keep_fresh_fb: bool,
    /// Motors store RAM TIMEOUT writes (0x55) and ACK them, like a powered Damiao motor.
    accept_timeout_writes: bool,
}

impl BusState {
    fn now(&self) -> Instant {
        self.clock.as_ref().map_or_else(Instant::now, |c| c.now())
    }

    fn push_all_fb(&mut self) {
        let now = self.now();
        for m in &self.motors {
            if !m.silent {
                self.rx
                    .push_back((m.fb_frame(), Some(CanRxTime::Monotonic(now))));
            }
        }
    }
}

#[derive(Clone)]
struct W1Bus(Arc<Mutex<BusState>>);

impl W1Bus {
    fn with_mock_clock() -> (Self, Arc<MockClock>) {
        let clock = Arc::new(MockClock::new());
        let bus = Self::new_inner(Some(clock.clone()));
        (bus, clock)
    }

    fn wall_clock() -> Self {
        Self::new_inner(None)
    }

    fn new_inner(clock: Option<Arc<MockClock>>) -> Self {
        let limits = b601_limits();
        let motors = std::array::from_fn(|i| SimMotor {
            id: (i + 1) as u16,
            q: 0.0,
            v: 0.0,
            tau: 0.0,
            enabled: false,
            silent: false,
            ctrl_mode: if i == 6 {
                damiao::CTRL_MODE_POS_FORCE
            } else {
                damiao::CTRL_MODE_POS_VEL
            },
            timeout_counts: if i == 6 { 0 } else { 2000 },
            limits: limits[i],
        });
        Self(Arc::new(Mutex::new(BusState {
            clock,
            motors,
            rx: VecDeque::new(),
            tx_log: Vec::new(),
            fail_pos_force_tx_non_bp: false,
            fail_flush_after_pos_force: false,
            saw_pos_force_hold: false,
            drop_enable: false,
            auto_keep_fresh_fb: false,
            accept_timeout_writes: false,
        })))
    }

    fn with<R>(&self, f: impl FnOnce(&mut BusState) -> R) -> R {
        f(&mut self.0.lock().unwrap())
    }

    fn enable_tx_count(&self) -> usize {
        self.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_ENABLE)
                .count()
        })
    }

    fn timeout_write_joints(&self) -> Vec<u16> {
        self.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_TIMEOUT)
                .map(|f| u16::from_le_bytes([f.data[0], f.data[1]]))
                .collect()
        })
    }

    fn disable_tx_count(&self) -> usize {
        self.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count()
        })
    }
}

impl CanTransport for W1Bus {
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
    fn flush_is_noop(&self) -> bool {
        false
    }
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let mut s = self.0.lock().unwrap();
        s.tx_log.push(*frame);
        let now = s.now();

        // J7 PosForce pre-enable hold frame (`0x307`)
        if frame.id == damiao::POS_FORCE_BASE_ID as u32 + 7 {
            s.saw_pos_force_hold = true;
            if s.fail_pos_force_tx_non_bp {
                return Err(TransportError::Timeout);
            }
            if let Some(m) = s.motors.get(6).copied() {
                if !m.silent {
                    s.rx.push_back((m.fb_frame(), Some(CanRxTime::Monotonic(now))));
                }
            }
            return Ok(());
        }

        if frame.id == 0x7FF && frame.data[2] == damiao::REG_READ {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let rid = frame.data[3];
            if let Some(m) = s.motors.iter().find(|m| m.id == id && !m.silent).copied() {
                let val = match rid {
                    damiao::RID_CTRL_MODE => Some(m.ctrl_mode.to_le_bytes()),
                    damiao::RID_PMAX => Some(m.limits.p_max.to_le_bytes()),
                    damiao::RID_VMAX => Some(m.limits.v_max.to_le_bytes()),
                    damiao::RID_TMAX => Some(m.limits.t_max.to_le_bytes()),
                    damiao::RID_TIMEOUT => Some(m.timeout_counts.to_le_bytes()),
                    _ => None,
                };
                if let Some(v) = val {
                    let [lo, hi] = id.to_le_bytes();
                    let rep = CanFrame::new_standard(
                        0x10 + id,
                        &[lo, hi, damiao::REG_READ, rid, v[0], v[1], v[2], v[3]],
                    )
                    .unwrap();
                    s.rx.push_back((rep, Some(CanRxTime::Monotonic(now))));
                }
            }
            return Ok(());
        }

        if frame.id == 0x7FF && frame.data[2] == damiao::REG_WRITE && frame.data[3] == damiao::RID_TIMEOUT {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let accept = s.accept_timeout_writes;
            if let Some(m) = s.motors.iter_mut().find(|m| m.id == id && !m.silent) {
                if accept && !m.enabled {
                    m.timeout_counts = u32::from_le_bytes([frame.data[4], frame.data[5], frame.data[6], frame.data[7]]);
                    let [lo, hi] = id.to_le_bytes();
                    let v = m.timeout_counts.to_le_bytes();
                    let rep = CanFrame::new_standard(
                        0x10 + id,
                        &[lo, hi, damiao::REG_WRITE, damiao::RID_TIMEOUT, v[0], v[1], v[2], v[3]],
                    )
                    .unwrap();
                    s.rx.push_back((rep, Some(CanRxTime::Monotonic(now))));
                }
            }
            return Ok(());
        }

        if frame.id == 0x7FF && frame.data[2] == 0xCC {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            if let Some(m) = s.motors.iter().find(|m| m.id == id && !m.silent).copied() {
                s.rx.push_back((m.fb_frame(), Some(CanRxTime::Monotonic(now))));
            }
            return Ok(());
        }

        if frame.data == damiao::CMD_ENABLE {
            if s.drop_enable {
                return Ok(());
            }
            if let Some(m) = s.motors.iter_mut().find(|m| u32::from(m.id) == frame.id && !m.silent) {
                m.enabled = true;
                let fb = m.fb_frame();
                s.rx.push_back((fb, Some(CanRxTime::Monotonic(now))));
            }
            return Ok(());
        }

        if frame.data == damiao::CMD_DISABLE {
            if let Some(m) = s.motors.iter_mut().find(|m| u32::from(m.id) == frame.id && !m.silent) {
                m.enabled = false;
                let fb = m.fb_frame();
                s.rx.push_back((fb, Some(CanRxTime::Monotonic(now))));
            }
            return Ok(());
        }

        // POS_VEL or MIT control frames echo feedback
        let base_id = if frame.id >= 0x100 && frame.id < 0x110 {
            frame.id - 0x100
        } else {
            frame.id
        };
        if let Some(m) = s.motors.iter().find(|m| u32::from(m.id) == base_id && !m.silent).copied() {
            s.rx.push_back((m.fb_frame(), Some(CanRxTime::Monotonic(now))));
        }
        Ok(())
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.receive_with_rx_time().map(|(f, _)| f)
    }

    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        let mut s = self.0.lock().unwrap();
        if let Some(item) = s.rx.pop_front() {
            return Ok(item);
        }
        if s.auto_keep_fresh_fb {
            s.auto_keep_fresh_fb = false;
        }
        Err(TransportError::WouldBlock)
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        let mut s = self.0.lock().unwrap();
        if s.fail_flush_after_pos_force && s.saw_pos_force_hold {
            s.fail_flush_after_pos_force = false;
            return Err(TransportError::Timeout);
        }
        Ok(())
    }
}

fn make_dm_driver(bus: W1Bus, cfg: &ArmConfig) -> DamiaoArmDriver<W1Bus> {
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, (1..=7).collect())
        .with_joint_limits(b601_limits().to_vec())
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(cfg).unwrap())
        .unwrap()
        .with_timeout_verification(cfg.expected_timeout_counts.clone())
        .unwrap();
    let rc = drv.check_mapping_ranges();
    assert_eq!(rc.status, armd::driver::RangeCheckStatus::Passed);
    drv
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_legacy_ws_zero_frame_timeout_unset_stays_idle_disarmed_and_allows_shutdown() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let (bus, clock) = W1Bus::with_mock_clock();
    // Simulate J2 and J6 having TIMEOUT = 0 after motor power cycle.
    bus.with(|s| {
        s.motors[1].timeout_counts = 0;
        s.motors[5].timeout_counts = 0;
    });
    let drv = make_dm_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(drv)).await.unwrap();

    let conn = sup.try_claim_ws_slot().unwrap();
    sup.register_ws_connection_for_slot(conn.id()).await.unwrap();
    let (lease_gen, epoch) = {
        let mut inner = sup.inner().write().await;
        let g = inner.acquire_lease(conn.as_str()).unwrap();
        bus.with(|s| s.push_all_fb());
        inner.tick_control(0.02);
        clock.advance(ms(20));
        bus.with(|s| s.push_all_fb());
        inner.tick_control(0.02);
        (g, inner.safety.epoch_id())
    };

    bus.with(|s| s.tx_log.clear());
    let sup_ws = sup.clone();
    let ws_task = tokio::spawn(async move {
        let stamp = sup_ws.inner().read().await.current_admission_stamp();
        sup_ws
            .torque_ws(
                conn,
                lease_gen,
                Some(epoch),
                true,
                101,
                Ok(true),
                OwnerAuthPolicy::None,
                OperatorGrant::unenforced(),
                stamp,
            )
            .await
    });

    for _ in 0..40 {
        if ws_task.is_finished() {
            break;
        }
        clock.advance(ms(10));
        bus.with(|s| s.push_all_fb());
        {
            let mut inner = sup.inner().write().await;
            inner.tick_control(0.02);
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    }

    let outcome = ws_task.await.unwrap().unwrap();
    let TorqueWsOutcome::Rejected { error, .. } = outcome else {
        panic!("expected Rejected MOTOR_TIMEOUT_UNSET on legacy WS, got {outcome:?}");
    };
    assert_eq!(
        error.code.as_deref(),
        Some("MOTOR_TIMEOUT_UNSET"),
        "expected MOTOR_TIMEOUT_UNSET, got {error:?}"
    );
    assert_eq!(
        error.safety_state.as_deref(),
        Some("Idle"),
        "zero-frame refusal must stay Idle, got {error:?}"
    );
    let details = error
        .details
        .as_deref()
        .expect("MOTOR_TIMEOUT_UNSET must include details {joints, expected, observed, repair}");
    let joints = details["joints"].as_array().expect("details.joints array");
    assert_eq!(
        joints,
        &vec![json!("joint_2"), json!("joint_6")],
        "must name all affected joints: {details}"
    );
    assert_eq!(details["expected"]["joint_2"], json!(2000));
    assert_eq!(details["expected"]["joint_6"], json!(2000));
    assert_eq!(details["observed"]["joint_2"], json!(0));
    assert_eq!(details["observed"]["joint_6"], json!(0));
    assert_eq!(
        details["recovery_action"],
        json!("restore_motor_settings"),
        "MOTOR_TIMEOUT_UNSET must expose recovery_action: {details}"
    );
    let repair = details["repair"].as_str().expect("details.repair string");
    assert_eq!(
        repair,
        armd::driver::MOTOR_TIMEOUT_UNSET_REPAIR_HINT,
        "repair hint must use the neutral compatibility label: {repair}"
    );
    assert!(
        !error.message.contains(repair) && !error.message.contains("Calibration page"),
        "MOTOR_TIMEOUT_UNSET message must not embed the English workflow: {}",
        error.message
    );

    assert_eq!(bus.enable_tx_count(), 0, "must transmit zero CMD_ENABLE frames");

    let mut inner = sup.inner().write().await;
    assert_eq!(*inner.safety.state(), SafetyState::Idle);
    assert!(inner.safety.fault().is_none(), "must not latch any fault");
    assert!(!inner.is_torqued, "is_torqued must remain false");
    assert_eq!(inner.enable_lifecycle(), EnableLifecycle::Disarmed);
    assert_eq!(inner.torque_intent, TorqueIntent::Off);

    // Shutdown after zero-frame refusal must succeed via read-only disarm proof with 0 CMD_DISABLE.
    bus.with(|s| {
        s.tx_log.clear();
        s.push_all_fb();
    });
    assert!(
        inner.request_shutdown(),
        "shutdown after zero-frame refusal must succeed via read-only disarm proof"
    );
    assert_eq!(
        bus.disable_tx_count(),
        0,
        "read-only shutdown proof must transmit zero CMD_DISABLE frames"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_enable_after_motor_power_cycle_restores_timeout_then_enables() {
    let cfg = ArmConfig {
        lease_timeout_ms: 5_000,
        ..ArmConfig::rebot_dm()
    };
    let bus = W1Bus::wall_clock();
    // B601-DM 2026-12-02: the motors were power-cycled (TIMEOUT 0) and J4 rests 0.105 rad off
    // the resting pose with torque off. Enable restores TIMEOUT on the disabled motors first.
    bus.with(|s| {
        s.accept_timeout_writes = true;
        s.motors[3].q = 0.105;
        s.motors[1].timeout_counts = 0;
        s.motors[3].timeout_counts = 0;
        s.push_all_fb();
    });
    let drv = make_dm_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(drv)).await.unwrap();

    // Background feeder keeps wall-clock fake feedback fresh on the executor thread.
    let bus_feed = bus.clone();
    let stop_feed = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let stop_feed_bg = stop_feed.clone();
    let feed_task = tokio::spawn(async move {
        while !stop_feed_bg.load(std::sync::atomic::Ordering::Relaxed) {
            bus_feed.with(|s| s.push_all_fb());
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    });

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();

    // Wait for fresh published snapshot.
    let dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl {
        if sup.observation().await.is_ok_and(|o| o.feedback_valid) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws?obs_hz=5"))
        .await
        .unwrap();

    async fn ws_cmd(
        ws: &mut tokio_tungstenite::WebSocketStream<
            tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
        >,
        msg: Value,
        want_types: &[&str],
    ) -> Value {
        ws.send(Message::Text(msg.to_string().into()))
            .await
            .unwrap();
        let dl = Instant::now() + Duration::from_secs(5);
        while Instant::now() < dl {
            let next = tokio::time::timeout(Duration::from_millis(200), ws.next()).await;
            if let Ok(Some(Ok(Message::Text(txt)))) = next {
                if let Ok(v) = serde_json::from_str::<Value>(&txt) {
                    if let Some(t) = v["type"].as_str() {
                        if want_types.contains(&t) {
                            return v;
                        }
                    }
                }
            }
        }
        panic!("timed out waiting for {want_types:?}");
    }

    let lease = ws_cmd(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "w1safe_exec_restore", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = lease["generation"].as_u64().unwrap();
    let ep = sup.observation().await.unwrap().epoch_id;

    bus.with(|s| s.tx_log.clear());
    let ack = ws_cmd(
        &mut ws,
        json!({"type": "command", "request_id": 1, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
        &["command_reject", "command_ack"],
    )
    .await;
    assert_eq!(ack["type"], json!("command_ack"), "enable must restore TIMEOUT then enable: {ack}");
    let writes = bus.timeout_write_joints();
    assert_eq!(writes, vec![2, 4], "one RAM TIMEOUT write per unset joint, none elsewhere");
    let first_write = bus.with(|s| {
        s.tx_log.iter().position(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_TIMEOUT)
    });
    let first_enable = bus.with(|s| s.tx_log.iter().position(|f| f.data == damiao::CMD_ENABLE));
    assert!(first_write.unwrap() < first_enable.expect("enable frames after restore"), "TIMEOUT is written before any CMD_ENABLE");
    assert!(bus.with(|s| s.motors[..6].iter().all(|m| m.timeout_counts == 2000)));
    let dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl && !sup.observation().await.is_ok_and(|o| o.is_torqued) {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(sup.observation().await.unwrap().is_torqued);

    let _ = ws.close(None).await;
    let _ = handle.request_shutdown_async().await;
    stop_feed.store(true, std::sync::atomic::Ordering::Relaxed);
    let _ = feed_task.await;
    server.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_executor_ws_zero_frame_timeout_unset_request_bound_and_allows_shutdown() {
    let cfg = ArmConfig {
        lease_timeout_ms: 5_000,
        ..ArmConfig::rebot_dm()
    };
    let bus = W1Bus::wall_clock();
    bus.with(|s| {
        s.motors[1].timeout_counts = 0;
        s.motors[5].timeout_counts = 0;
        s.push_all_fb();
    });
    let drv = make_dm_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(drv)).await.unwrap();

    // Background feeder keeps wall-clock fake feedback fresh on the executor thread.
    let bus_feed = bus.clone();
    let stop_feed = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let stop_feed_bg = stop_feed.clone();
    let feed_task = tokio::spawn(async move {
        while !stop_feed_bg.load(std::sync::atomic::Ordering::Relaxed) {
            bus_feed.with(|s| s.push_all_fb());
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    });

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();

    // Wait for fresh published snapshot.
    let dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl {
        if sup.observation().await.is_ok_and(|o| o.feedback_valid) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws?obs_hz=5"))
        .await
        .unwrap();

    async fn ws_cmd(
        ws: &mut tokio_tungstenite::WebSocketStream<
            tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
        >,
        msg: Value,
        want_types: &[&str],
    ) -> Value {
        ws.send(Message::Text(msg.to_string().into()))
            .await
            .unwrap();
        let dl = Instant::now() + Duration::from_secs(5);
        while Instant::now() < dl {
            let next = tokio::time::timeout(Duration::from_millis(200), ws.next()).await;
            if let Ok(Some(Ok(Message::Text(txt)))) = next {
                if let Ok(v) = serde_json::from_str::<Value>(&txt) {
                    if let Some(t) = v["type"].as_str() {
                        if want_types.contains(&t) {
                            return v;
                        }
                    }
                }
            }
        }
        panic!("timed out waiting for {want_types:?}");
    }

    let lease = ws_cmd(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "w1safe_exec", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = lease["generation"].as_u64().unwrap();
    let ep = sup.observation().await.unwrap().epoch_id;

    // Request 1: J2 and J6 TIMEOUT = 0 -> command_reject MOTOR_TIMEOUT_UNSET, Idle + Disarmed.
    bus.with(|s| s.tx_log.clear());
    let rej1 = ws_cmd(
        &mut ws,
        json!({"type": "command", "request_id": 1, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
        &["command_reject", "command_ack"],
    )
    .await;
    assert_eq!(rej1["type"], json!("command_reject"), "must reject: {rej1}");
    assert_eq!(
        rej1["code"],
        json!("MOTOR_TIMEOUT_UNSET"),
        "expected MOTOR_TIMEOUT_UNSET: {rej1}"
    );
    assert_eq!(rej1["safety_state"], json!("Idle"), "must stay Idle: {rej1}");
    assert_eq!(
        rej1["joints"],
        json!(["joint_2", "joint_6"]),
        "must report affected joints at top-level: {rej1}"
    );
    assert_eq!(rej1["expected"]["joint_2"], json!(2000));
    assert_eq!(rej1["observed"]["joint_2"], json!(0));
    assert_eq!(
        rej1["recovery_action"],
        json!("restore_motor_settings"),
        "missing recovery_action: {rej1}"
    );
    assert_eq!(
        rej1["repair"],
        json!(armd::driver::MOTOR_TIMEOUT_UNSET_REPAIR_HINT),
        "unexpected repair hint: {rej1}"
    );
    assert!(
        rej1["message"]
            .as_str()
            .is_some_and(|m| !m.contains("Calibration page") && !m.contains("cockpit banner")),
        "message must not embed English workflow: {rej1}"
    );
    assert_eq!(bus.enable_tx_count(), 0, "0 CMD_ENABLE frames on refusal");

    let obs = sup.observation().await.unwrap();
    assert_eq!(obs.safety_state, SafetyState::Idle);
    assert!(!obs.is_torqued);
    assert!(obs.fault.is_none());

    // Request 2: now ONLY J3 has TIMEOUT = 0 -> request-bound witness reports ONLY joint_3.
    bus.with(|s| {
        s.motors[1].timeout_counts = 2000;
        s.motors[5].timeout_counts = 2000;
        s.motors[2].timeout_counts = 0;
        s.tx_log.clear();
    });
    let rej2 = ws_cmd(
        &mut ws,
        json!({"type": "command", "request_id": 2, "generation": gen, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
        &["command_reject", "command_ack"],
    )
    .await;
    assert_eq!(rej2["code"], json!("MOTOR_TIMEOUT_UNSET"), "{rej2}");
    assert_eq!(rej2["joints"], json!(["joint_3"]), "{rej2}");
    assert_eq!(rej2["observed"]["joint_3"], json!(0));
    assert_eq!(bus.enable_tx_count(), 0);

    let _ = ws.close(None).await;
    // Shutdown after refusal must succeed cleanly via read-only disarm proof with 0 CMD_DISABLE.
    bus.with(|s| s.tx_log.clear());
    let shut = handle
        .request_shutdown_async()
        .await
        .unwrap();
    assert!(shut, "executor shutdown after zero-frame refusal must succeed");
    assert_eq!(bus.disable_tx_count(), 0, "read-only shutdown sends 0 CMD_DISABLE");

    stop_feed.store(true, std::sync::atomic::Ordering::Relaxed);
    let _ = feed_task.await;
    handle.stop_and_join();
    server.abort();
}

#[test]
fn w1safe_second_enable_rechecks_timeout_after_idle_power_cycle() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let (bus, clock) = W1Bus::with_mock_clock();
    let drv = make_dm_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;

    for _ in 0..3 {
        clock.advance(ms(15));
        bus.with(|s| s.push_all_fb());
        inner.tick(0.02);
    }
    {
        let s = inner.current_admission_stamp();
        inner
            .check_admission(s)
            .and_then(|a| SupervisorInner::enable_torque(a))
            .expect("first enable with TIMEOUT=2000 must succeed");
    }
    assert!(inner.is_torqued);

    // Disable cleanly at rest (K=3 across >= 20 ms after post-motion settle).
    for _ in 0..5 {
        clock.advance(ms(25));
        bus.with(|s| s.push_all_fb());
        inner.tick(0.02);
    }
    inner.disable_torque().expect("disable at rest must succeed");
    for _ in 0..10 {
        if !inner.is_torqued && !inner.disable_pending {
            break;
        }
        clock.advance(ms(20));
        bus.with(|s| s.push_all_fb());
        inner.tick(0.02);
    }
    assert!(!inner.is_torqued, "arm must finish disabling before idle power-cycle test");
    assert_eq!(*inner.safety.state(), SafetyState::Idle);

    // Simulate motor power cycle while idle: J4 loses RAM TIMEOUT (no BusLoss latched).
    bus.with(|s| {
        s.motors[3].timeout_counts = 0;
        s.tx_log.clear();
        s.push_all_fb();
    });
    clock.advance(ms(20));
    inner.tick(0.02);

    let s = inner.current_admission_stamp();
    let err = inner
        .check_admission(s)
        .and_then(|a| SupervisorInner::enable_torque(a))
        .expect_err("second enable after idle RAM TIMEOUT loss must refuse");
    let api = armd::api::rest::ApiError::from(armd::ArmError::Safety(err));
    assert_eq!(
        api.code.as_deref(),
        Some("MOTOR_TIMEOUT_UNSET"),
        "expected MOTOR_TIMEOUT_UNSET, got {api:?}"
    );
    assert_eq!(bus.enable_tx_count(), 0, "zero CMD_ENABLE frames sent");
    assert_eq!(*inner.safety.state(), SafetyState::Idle);
    assert!(!inner.is_torqued);
    assert_eq!(inner.enable_lifecycle(), EnableLifecycle::Disarmed);
}

#[test]
fn mixed_enable_timeout_readback_clears_only_the_repaired_joint_after_estop_reset() {
    use armd::model::MotorSettingsRowStatus;

    let cfg = ArmConfig::rebot_dm();
    let (bus, clock) = W1Bus::with_mock_clock();
    let driver = make_dm_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(driver));
    inner.lease_enabled = false;
    bus.with(|state| {
        state.motors[2].timeout_counts = 0;
        state.motors[3].timeout_counts = 0;
    });

    let mismatch_rows = |inner: &SupervisorInner| {
        inner.current_observation().motor_settings.unwrap().rows.as_slice().iter()
            .filter(|row| row.status == MotorSettingsRowStatus::Mismatch)
            .map(|row| (row.joint, row.expected, row.observed))
            .collect::<Vec<_>>()
    };
    let try_enable = |inner: &mut SupervisorInner| {
        for _ in 0..3 {
            clock.advance(ms(20));
            bus.with(|state| state.push_all_fb());
            inner.tick(0.02);
        }
        let stamp = inner.current_admission_stamp();
        let refusal = inner.check_admission(stamp)
            .and_then(SupervisorInner::enable_torque)
            .expect_err("TIMEOUT mismatch must refuse enable");
        let api = armd::api::rest::ApiError::from(armd::ArmError::Safety(refusal));
        assert_eq!(api.code.as_deref(), Some("MOTOR_TIMEOUT_UNSET"), "{api:?}");
        api
    };

    let first = try_enable(&mut inner);
    assert_eq!(first.details.unwrap()["joints"], json!(["joint_3", "joint_4"]));
    assert_eq!(mismatch_rows(&inner), [(3, 2000, Some(0)), (4, 2000, Some(0))]);

    assert!(inner.request_and_consume_estop_for_test());
    assert_eq!(*inner.safety.state(), SafetyState::EStop);
    assert_eq!(inner.clear_fault().unwrap(), SafetyState::Idle);
    assert_eq!(mismatch_rows(&inner), [(3, 2000, Some(0)), (4, 2000, Some(0))]);

    bus.with(|state| {
        state.motors[2].timeout_counts = 2000;
        state.tx_log.clear();
    });
    let second = try_enable(&mut inner);
    assert_eq!(second.details.unwrap()["joints"], json!(["joint_4"]));
    assert_eq!(mismatch_rows(&inner), [(4, 2000, Some(0))]);
    let observation = inner.current_observation().motor_settings.unwrap();
    let repaired = observation.rows.as_slice().iter().find(|row| row.joint == 3).unwrap();
    assert_eq!(repaired.status, MotorSettingsRowStatus::Match);
    assert_eq!(repaired.observed, Some(2000));
    assert_eq!(bus.enable_tx_count(), 0);
    assert_eq!(inner.enable_lifecycle(), EnableLifecycle::Disarmed);
}

#[test]
fn w1safe_j7_post_hold_failure_counts_as_possibly_energized() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };

    // Case A: J7 PosForce pre-enable 0x307 hold transmitted, then flush fails -> possibly energized!
    {
        let (bus, clock) = W1Bus::with_mock_clock();
        bus.with(|s| s.fail_flush_after_pos_force = true);
        let mut drv = make_dm_driver(bus.clone(), &cfg);
        bus.with(|s| s.push_all_fb());
        drv.read_joint_states().unwrap();
        clock.advance(ms(10));
        bus.with(|s| s.push_all_fb());

        let err = drv
            .set_torque(true)
            .expect_err("flush failure after J7 pre-enable 0x307 hold must fail enable");
        assert!(
            err.to_string().contains("hold") || err.to_string().contains("PosForce"),
            "unexpected error: {err}"
        );
        assert!(
            drv.enable_frames_dispatched(),
            "J7 pre-enable 0x307 hold must mark attempt as enable_frames_dispatched()"
        );
        assert!(
            !drv.is_hardware_disarmed_confirmed(),
            "J7 pre-enable 0x307 hold must invalidate hardware disarm confirmation fail-closed"
        );
    }

    // Case B: Ambiguous non-backpressure TX error on J7 pre-enable 0x307 hold inside Supervisor ->
    // MUST enter FailedHold + latch EnableFailed (never falsely Idle/Disarmed).
    {
        let (bus, clock) = W1Bus::with_mock_clock();
        bus.with(|s| s.fail_pos_force_tx_non_bp = true);
        let drv = make_dm_driver(bus.clone(), &cfg);
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        clock.advance(ms(10));
        bus.with(|s| s.push_all_fb());
        inner.tick(0.02);

        let s = inner.current_admission_stamp();
        let err = inner
            .check_admission(s)
            .and_then(|a| SupervisorInner::enable_torque(a))
            .expect_err("ambiguous J7 pre-enable hold TX error must fail enable");
        let api = armd::api::rest::ApiError::from(armd::ArmError::Safety(err));
        assert_ne!(
            api.code.as_deref(),
            Some("MOTOR_TIMEOUT_UNSET"),
            "must not classify J7 post-hold failure as MOTOR_TIMEOUT_UNSET: {api:?}"
        );
        assert_eq!(
            inner.enable_lifecycle(),
            EnableLifecycle::FailedHold,
            "J7 post-hold failure must enter FailedHold"
        );
        assert!(inner.is_torqued, "J7 post-hold failure must stay is_torqued=true");
        assert_eq!(
            inner.safety.fault().map(|f| f.code),
            Some(FaultCode::EnableFailed),
            "J7 post-hold failure must latch EnableFailed"
        );
        let _ = EnableState::Disabled;
    }
}

#[test]
fn w1safe_m5_timeout_unset_message_and_cockpit_display_include_repair_hint() {
    let cfg = ArmConfig::rebot_dm();
    let mut info = armd::driver::MotorTimeoutUnsetInfo::empty();
    info.record(1, 2000, 0);
    info.record(5, 2000, 500);
    let details = info.into_details(&cfg.joint_names);

    // 1. Wire `message` keeps joint diagnostic details and omits the embedded English workflow,
    // while `recovery_action` and compatibility `repair` carry the machine-readable and neutral labels.
    assert_eq!(details.recovery_action, "restore_motor_settings");
    assert_eq!(details.repair, armd::driver::MOTOR_TIMEOUT_UNSET_REPAIR_HINT);
    let msg_lower = details.message.to_ascii_lowercase();
    assert!(
        details.message.contains("joint_2=0") && details.message.contains("joint_6=500"),
        "MOTOR_TIMEOUT_UNSET message must include affected joints and observed values, got: {}",
        details.message
    );
    assert!(
        !msg_lower.contains("cockpit banner")
            && !details.message.contains("TIMEOUT write in the cockpit Calibration page")
            && !msg_lower.contains("restart the service"),
        "MOTOR_TIMEOUT_UNSET message must not embed the English workflow, got: {}",
        details.message
    );
    // Keep compatibility with existing substring checks ("joint N TIMEOUT readback mismatch: ...").
    assert!(details.message.contains("joint 2 TIMEOUT readback mismatch: expected 2000 counts, observed 0 counts"));

    // Fallback ApiError::motor_timeout_unset(None, &[]) uses the same recovery_action/repair and workflow-free message.
    let fallback = armd::api::rest::ApiError::motor_timeout_unset(None, &[]);
    let fb_details = fallback
        .details
        .as_deref()
        .expect("fallback MOTOR_TIMEOUT_UNSET must include details");
    assert_eq!(fb_details["recovery_action"], json!("restore_motor_settings"));
    assert_eq!(fb_details["repair"], json!(armd::driver::MOTOR_TIMEOUT_UNSET_REPAIR_HINT));
    assert!(
        !fallback.message.to_ascii_lowercase().contains("cockpit banner")
            && !fallback.message.contains("TIMEOUT write in the cockpit Calibration page")
            && !fallback.message.to_ascii_lowercase().contains("restart the service"),
        "fallback MOTOR_TIMEOUT_UNSET message must not embed the English workflow, got: {}",
        fallback.message
    );

    // 2. Cockpit JS: evaluate `core.js::rpcError` + check `safety.js` enable failure toast path.
    let core_path = concat!(env!("CARGO_MANIFEST_DIR"), "/src/api/cockpit/shared/core.js");
    let safety_path = concat!(env!("CARGO_MANIFEST_DIR"), "/src/api/cockpit/panels/motion/safety.js");
    let full_reply = json!({
        "type": "command_reject",
        "code": "MOTOR_TIMEOUT_UNSET",
        "status": 409,
        "message": details.message,
        "recovery_action": details.recovery_action,
        "joints": details.joints,
        "expected": details.expected,
        "observed": details.observed,
        "repair": details.repair,
    });
    let separate_reply = json!({
        "type": "command_reject",
        "code": "MOTOR_TIMEOUT_UNSET",
        "status": 409,
        "message": "joint 2 TIMEOUT readback mismatch",
        "recovery_action": "restore_motor_settings",
        "joints": ["joint_2"],
        "expected": {"joint_2": 2000},
        "observed": {"joint_2": 0},
        "repair": armd::driver::MOTOR_TIMEOUT_UNSET_REPAIR_HINT,
    });
    let script = format!(
        r#"
const fs = require('fs');
const vm = require('vm');
const coreSrc = fs.readFileSync({core:?}, 'utf8');
const safetySrc = fs.readFileSync({safety:?}, 'utf8');
const ctx = {{
  location: {{ search: '', hostname: '127.0.0.1' }},
  window: {{ addEventListener() {{}} }},
  URLSearchParams,
  document: {{ getElementById: () => null, querySelectorAll: () => [], body: {{ classList: {{ toggle() {{}} }} }} }},
  t: (k) => k,
  LANG: 'en',
  S: {{}},
  msRefusals: [],
  msNoteRefusal: (reply) => ctx.msRefusals.push(reply),
  opRefused: () => {{}},
  msNoteEnableFailed: () => {{}},
  formatWorkspaceViolation: () => '',
  wsEdgeAndDir: () => ({{ edge: '' }}),
  formatWsDist: () => '',
  performance: {{ now: () => 0 }},
  setTimeout, clearTimeout,
}};
vm.createContext(ctx);
vm.runInContext(coreSrc, ctx);
const r1 = ctx.rpcError({full});
if (!r1.message.includes('joint_2=0') || !r1.message.includes('Enable restores it automatically when the motors are disabled; if it still fails, restore motor settings from the cockpit banner or restart the service.')) {{
  throw new Error('rpcError dropped new repair hint on full reply: ' + r1.message);
}}
const dupCount = r1.message.split('restore motor settings from the cockpit banner').length - 1;
if (dupCount !== 1) {{
  throw new Error('rpcError duplicated repair hint (' + dupCount + 'x): ' + r1.message);
}}
const r2 = ctx.rpcError({sep});
if (!r2.message.includes('Enable restores it automatically when the motors are disabled; if it still fails, restore motor settings from the cockpit banner or restart the service.')) {{
  throw new Error('rpcError failed to surface separate repair field: ' + r2.message);
}}
// rpcError only formats; the incident ledger routes MOTOR_TIMEOUT_UNSET from either Enable control to the
// motor-settings banner (no toast).
if (ctx.msRefusals.length !== 0) throw new Error('rpcError must not record refusals itself: ' + JSON.stringify(ctx.msRefusals));
for (const src of ['main', 'latch']) {{
  const e = vm.runInContext(`lgInject(${{JSON.stringify(src)}}, ${{JSON.stringify({full})}})`, ctx);
  const inc = vm.runInContext('LEDGER.entries.find((x) => x.id === ' + e.incident + ')', ctx);
  if (!inc || inc.owner !== 'motor_settings' || inc.kind !== 'timeout' || inc.source_control !== src) {{
    throw new Error('MOTOR_TIMEOUT_UNSET from ' + src + ' Enable is not owned by the motor-settings banner: ' + JSON.stringify(inc));
  }}
}}
if (!safetySrc.includes('MOTOR_TIMEOUT_UNSET')) {{
  throw new Error('safety.js must document the MOTOR_TIMEOUT_UNSET enable failure routing');
}}
console.log('COCKPIT_M5_OK');
"#,
        core = core_path,
        safety = safety_path,
        full = full_reply,
        sep = separate_reply,
    );
    let out = std::process::Command::new("node")
        .args(["-e", &script])
        .output()
        .expect("run node to verify cockpit M5");
    assert!(
        out.status.success(),
        "cockpit M5 JS check failed:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(String::from_utf8_lossy(&out.stdout).contains("COCKPIT_M5_OK"));
}

/// Enables at rest, disables, then power-cycles the motors while idle: J2 and J4 lose RAM TIMEOUT
/// and J4 rests `j4_q` rad from the resting pose (torque off).
fn idle_power_cycle_rig(accept_writes: bool, j4_q: f32) -> (SupervisorInner, W1Bus, Arc<MockClock>) {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let (bus, clock) = W1Bus::with_mock_clock();
    let drv = make_dm_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    for _ in 0..3 {
        clock.advance(ms(15));
        bus.with(|s| s.push_all_fb());
        inner.tick(0.02);
    }
    let s = inner.current_admission_stamp();
    inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).expect("first enable");
    for _ in 0..5 {
        clock.advance(ms(25));
        bus.with(|s| s.push_all_fb());
        inner.tick(0.02);
    }
    inner.disable_torque().expect("disable at rest");
    for _ in 0..10 {
        if !inner.is_torqued && !inner.disable_pending {
            break;
        }
        clock.advance(ms(20));
        bus.with(|s| s.push_all_fb());
        inner.tick(0.02);
    }
    assert!(!inner.is_torqued);
    bus.with(|s| {
        s.accept_timeout_writes = accept_writes;
        s.motors[1].timeout_counts = 0;
        s.motors[3].timeout_counts = 0;
        s.motors[3].q = j4_q;
        s.tx_log.clear();
        s.push_all_fb();
    });
    clock.advance(ms(20));
    inner.tick(0.02);
    (inner, bus, clock)
}

#[test]
fn enable_after_idle_power_cycle_restores_timeout_on_disabled_motors_then_enables() {
    // J4 0.25 rad off rest: beyond every resting-pose limit; the restore needs only the disarm proof.
    let (mut inner, bus, _clock) = idle_power_cycle_rig(true, 0.25);
    let s = inner.current_admission_stamp();
    inner
        .check_admission(s)
        .and_then(|a| SupervisorInner::enable_torque(a))
        .expect("enable restores TIMEOUT on disabled motors, then enables");
    assert!(inner.is_torqued);
    assert_eq!(bus.timeout_write_joints(), vec![2, 4]);
    assert!(bus.with(|s| s.motors[..6].iter().all(|m| m.timeout_counts == 2000)));
    let (first_write, first_enable) = bus.with(|s| {
        (
            s.tx_log.iter().position(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE),
            s.tx_log.iter().position(|f| f.data == damiao::CMD_ENABLE),
        )
    });
    assert!(first_write.unwrap() < first_enable.unwrap(), "TIMEOUT write precedes CMD_ENABLE");
}

#[test]
fn enable_refuses_timeout_unset_when_restore_readback_still_mismatches() {
    let (mut inner, bus, _clock) = idle_power_cycle_rig(false, 0.0);
    let s = inner.current_admission_stamp();
    let err = inner
        .check_admission(s)
        .and_then(|a| SupervisorInner::enable_torque(a))
        .expect_err("a motor that does not keep the write still refuses");
    let api = armd::api::rest::ApiError::from(armd::ArmError::Safety(err));
    assert_eq!(api.code.as_deref(), Some("MOTOR_TIMEOUT_UNSET"), "{api:?}");
    assert_eq!(bus.timeout_write_joints(), vec![2, 4], "exactly one restore attempt per enable");
    assert_eq!(bus.enable_tx_count(), 0);
    assert!(!inner.is_torqued);
    assert_eq!(inner.enable_lifecycle(), EnableLifecycle::Disarmed);
}

#[test]
fn enable_never_writes_timeout_while_a_motor_reports_enabled() {
    let (mut inner, bus, _clock) = idle_power_cycle_rig(true, 0.0);
    bus.with(|s| {
        s.motors[2].enabled = true; // J3 reports state 1: no disarm proof
        s.push_all_fb();
    });
    inner.tick(0.02);
    let s = inner.current_admission_stamp();
    let _ = inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a));
    assert!(bus.timeout_write_joints().is_empty(), "no TIMEOUT write without the disarm proof");
}
