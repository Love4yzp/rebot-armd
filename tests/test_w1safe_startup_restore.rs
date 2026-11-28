//! Startup Damiao RAM TIMEOUT reconciliation and enable-time verification.

mod mit_support;

use std::io;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use armd::driver::{gripper_drive_from_profile, ArmDriver, ArmDriverError, DamiaoArmDriver, RangeCheckStatus};
use armd::mit::{self, MitJointQualification, MitQualificationFile};
use armd::model::ArmConfig;
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::executor::ExecutorConfig;
use armd::safety::{SafetyError, SafetyState};
use armd::tracking::{JointTrackingConfig, TrackingStrategy};
use armd::transport::{CanFrame, MockClock};
use armd::{create_router, ArmSupervisor, OperatorAuth, SupervisorInner, TorqueIntent};
use futures_util::{SinkExt, StreamExt};
use mit_support::{assert_no_flash_write, FakeBus, SW_VER};
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn b601_limits() -> Vec<DamiaoLimits> {
    ArmConfig::rebot_dm()
        .damiao_ranges
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect()
}

fn make_clocked_bus() -> (FakeBus, MockClock) {
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&b601_limits(), clock.clone());
    bus.with(|s| {
        s.tx_step = Duration::from_micros(50);
        s.immediate_replies = true;
        let home = ArmConfig::rebot_dm().home_positions;
        for (i, m) in s.motors.iter_mut().enumerate() {
            m.q = home[i];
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
    });
    (bus, clock)
}

fn make_dm_driver(bus: FakeBus, cfg: &ArmConfig) -> DamiaoArmDriver<FakeBus> {
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, (1..=7).collect())
        .with_joint_limits(b601_limits())
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(cfg).unwrap())
        .unwrap()
        .with_timeout_verification(cfg.expected_timeout_counts.clone())
        .unwrap();
    let rc = drv.check_mapping_ranges();
    assert_eq!(rc.status, RangeCheckStatus::Passed);
    drv
}

#[derive(Clone, Default)]
struct LogBuf(Arc<Mutex<Vec<u8>>>);

impl LogBuf {
    fn text(&self) -> String {
        String::from_utf8_lossy(&self.0.lock().unwrap()).into_owned()
    }
}

struct LogWriter(Arc<Mutex<Vec<u8>>>);

impl io::Write for LogWriter {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(buf);
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for LogBuf {
    type Writer = LogWriter;
    fn make_writer(&'a self) -> Self::Writer {
        LogWriter(Arc::clone(&self.0))
    }
}

fn with_captured_logs<R>(f: impl FnOnce() -> R) -> (R, String) {
    let buf = LogBuf::default();
    let sub = tracing_subscriber::fmt()
        .with_ansi(false)
        .with_max_level(tracing::Level::INFO)
        .with_writer(buf.clone())
        .finish();
    let out = tracing::subscriber::with_default(sub, f);
    (out, buf.text())
}

fn count_timeout_writes(bus: &FakeBus) -> Vec<(u16, u32)> {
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

fn count_cmd_enables(bus: &FakeBus) -> usize {
    bus.tx_log()
        .iter()
        .filter(|f| f.data == damiao::CMD_ENABLE)
        .count()
}

fn mit_config_j4() -> ArmConfig {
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
    ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(jt),
        ..ArmConfig::rebot_dm()
    }
}

fn record_j4(timeout_raw: u32) -> MitQualificationFile {
    let l = b601_limits()[3];
    MitQualificationFile {
        version: mit::QUALIFICATION_VERSION,
        joints: vec![MitJointQualification {
            profile_id: "rebot_b601dm".into(),
            joint: 4,
            joint_name: ArmConfig::rebot_dm().joint_names[3].clone(),
            zero_fingerprint: mit::zero_fingerprint(0.0),
            motor_id: 4,
            reply_id: 0x14,
            esc_id: 4,
            mst_id: 0x14,
            sw_ver: SW_VER,
            pmax: l.p_max,
            vmax: l.v_max,
            tmax: l.t_max,
            timeout_raw,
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
            trace_id: "w1safe".into(),
        }],
        invalidated: None,
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_startup_restore_at_rest_incl_j6_minus_0067_writes_affected_only_reports_readback_and_enables_both_owners() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };

    // --- Part A: Legacy owner ---
    let (bus, clock) = make_clocked_bus();
    let j6_q = cfg.home_positions[5] - 0.067; // within 0.08 resting_pose, outside 0.05 scalar
    bus.with(|s| {
        s.motors[5].q = j6_q;
    });
    let drv = make_dm_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    sup.try_set_driver(Box::new(drv)).await.unwrap();
    bus.clear_log();

    let (report, logs) = {
        let mut inner = sup.inner().write().await;
        with_captured_logs(|| inner.startup_restore_motor_timeout())
    };
    assert!(report.skipped_reason.is_none(), "expected restore to run at J6=-0.067, got: {report:?}");
    assert!(report.disarmed_confirmed, "cold-boot disarm must be confirmed: {report:?}");
    assert!(report.failed.is_empty(), "no joints should fail: {report:?}");
    assert!(report.overwritten.is_empty());
    assert_eq!(report.written.len(), 6, "all J1..J6 must be restored from 0 -> 2000: {report:?}");
    for (idx, r) in report.written.iter().enumerate() {
        assert_eq!((r.joint, r.before, r.counts), (idx, Some(0), 2000));
        assert_eq!((r.ack, r.readback), (Some(2000), Some(2000)));
    }

    // Wire assertions: 6 RAM 0x55 writes for J1..J6 only, J7 untouched, 0 flash 0xAA, 0 CMD_ENABLE.
    assert_no_flash_write(&bus.tx_log());
    assert_eq!(count_cmd_enables(&bus), 0, "startup restore must emit 0 CMD_ENABLE frames");
    let writes = count_timeout_writes(&bus);
    assert_eq!(
        writes,
        vec![(1, 2000), (2, 2000), (3, 2000), (4, 2000), (5, 2000), (6, 2000)],
        "must write RAM TIMEOUT=2000 to J1..J6 only (J7 untouched): {writes:?}"
    );
    bus.with(|s| {
        for j in 0..6 {
            assert_eq!(s.motors[j].reg_u32(damiao::RID_TIMEOUT), 2000);
        }
        assert_eq!(s.motors[6].reg_u32(damiao::RID_TIMEOUT), 0, "J7 must stay TIMEOUT=0");
    });

    // INFO log assertions: 1 INFO line per written joint with joint name + 0 -> 2000.
    let info_lines: Vec<&str> = logs
        .lines()
        .filter(|l| l.contains("INFO") && l.contains("Startup TIMEOUT restore"))
        .collect();
    assert_eq!(info_lines.len(), 6, "expected 1 INFO line per written joint, got:\n{logs}");
    for j in 0..6 {
        let jname = &cfg.joint_names[j];
        assert!(
            info_lines.iter().any(|l| l.contains(jname) && l.contains("0 -> 2000")),
            "missing INFO line for {jname} in:\n{logs}"
        );
    }

    // Cold-boot disarm proof reconciled -> torque_intent == Off and shutdown_ready() == true.
    {
        let inner = sup.inner().read().await;
        assert_eq!(inner.torque_intent, TorqueIntent::Off);
        assert!(inner.shutdown_ready(), "startup disarm proof must reconcile shutdown_ready()");
    }

    // Subsequent enable on Legacy owner succeeds cleanly!
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        clock.advance(ms(20));
        bus.with(|s| s.push_all_feedback());
        inner.tick_control(0.02);
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        let st = SupervisorInner::enable_torque(adm).expect("enable must succeed after startup restore");
        assert_eq!(st, SafetyState::Armed);
        assert!(inner.is_torqued);
    }

    // --- Part B: RT Executor owner (via ArmSupervisor::startup_restore_motor_timeout BEFORE start_executor) ---
    let (bus_e, _clock_e) = make_clocked_bus();
    bus_e.with(|s| {
        // Use wall clock for live RT executor test.
        s.clock = None;
        s.motors[5].q = j6_q;
    });
    let drv_e = make_dm_driver(bus_e.clone(), &cfg);
    let sup_e = Arc::new(ArmSupervisor::new(cfg.clone()));
    sup_e.try_set_driver(Box::new(drv_e)).await.unwrap();
    bus_e.clear_log();

    let report_e = sup_e.startup_restore_motor_timeout().await;
    assert_eq!(report_e.written.len(), 6, "executor startup restore failed: {report_e:?}");
    assert_eq!(count_cmd_enables(&bus_e), 0);
    assert_no_flash_write(&bus_e.tx_log());
    assert_eq!(bus_e.with(|s| s.motors[6].reg_u32(damiao::RID_TIMEOUT)), 0);

    // Now start RT executor and enable via real WS /api/v1/ws!
    let stop_feed = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let feed_bus = bus_e.clone();
    let feed_stop = Arc::clone(&stop_feed);
    let feeder = tokio::spawn(async move {
        while !feed_stop.load(std::sync::atomic::Ordering::Relaxed) {
            feed_bus.with(|s| s.push_all_feedback());
            tokio::time::sleep(ms(10)).await;
        }
    });
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup_e.clone(), OperatorAuth::disabled());
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });
    let handle = sup_e
        .start_executor(ExecutorConfig::for_tests(ms(10)))
        .await
        .unwrap();
    tokio::time::sleep(ms(50)).await;

    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/api/v1/ws?obs_hz=5"))
        .await
        .unwrap();
    async fn ws_expect(
        ws: &mut tokio_tungstenite::WebSocketStream<
            tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
        >,
        msg: Value,
        want: &[&str],
    ) -> Value {
        ws.send(Message::Text(msg.to_string().into())).await.unwrap();
        let dl = std::time::Instant::now() + Duration::from_secs(5);
        while std::time::Instant::now() < dl {
            if let Ok(Some(Ok(Message::Text(txt)))) =
                tokio::time::timeout(ms(200), ws.next()).await
            {
                if let Ok(v) = serde_json::from_str::<Value>(&txt) {
                    if v["type"].as_str().is_some_and(|t| want.contains(&t)) {
                        return v;
                    }
                }
            }
        }
        panic!("timed out waiting for {want:?}");
    }
    let lease = ws_expect(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "w1safe_startup", "force": false, "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let gen = lease["generation"].as_u64().unwrap();
    let epoch = sup_e.observation().await.unwrap().epoch_id;
    let ack = ws_expect(
        &mut ws,
        json!({"type": "command", "request_id": 1, "generation": gen, "epoch_id": epoch, "path": "/api/v1/torque", "body": {"enable": true}}),
        &["command_ack", "command_reject"],
    )
    .await;
    assert_eq!(
        ack["type"], "command_ack",
        "RT executor enable must succeed after startup restore, got: {ack}"
    );
    stop_feed.store(true, std::sync::atomic::Ordering::Relaxed);
    let _ = feeder.await;
    server.abort();
    handle.stop_and_join();
}

#[tokio::test]
async fn w1safe_b1_exact_match_skips_and_nonzero_mismatch_is_overwritten() {
    let cfg = ArmConfig::rebot_dm();
    let (bus, _) = make_clocked_bus();
    bus.with(|s| {
        for joint in &mut s.motors[..6] {
            joint.set_reg_u32(damiao::RID_TIMEOUT, 2000);
        }
        s.motors[1].set_reg_u32(damiao::RID_TIMEOUT, 0);
        s.motors[5].set_reg_u32(damiao::RID_TIMEOUT, 500);
    });
    let sup = ArmSupervisor::new(cfg);
    sup.try_set_driver(Box::new(make_dm_driver(bus.clone(), &ArmConfig::rebot_dm())))
        .await.unwrap();
    bus.clear_log();

    let mut inner = sup.inner().write().await;
    let (report, logs) = with_captured_logs(|| inner.startup_restore_motor_timeout());
    assert_eq!(count_timeout_writes(&bus), [(2, 2000), (6, 2000)]);
    assert_eq!(report.written.iter().map(|r| r.joint).collect::<Vec<_>>(), [1, 5]);
    assert_eq!(report.overwritten, [(5, 2000, 500)]);
    assert_eq!(bus.with(|s| s.motors[5].reg_u32(damiao::RID_TIMEOUT)), 2000);
    assert_eq!(bus.with(|s| s.motors[6].reg_u32(damiao::RID_TIMEOUT)), 0);
    assert!(logs.lines().any(|l| l.contains("WARN") && l.contains("joint_6") && l.contains("500")));
    assert_no_flash_write(&bus.tx_log());
    assert_eq!(count_cmd_enables(&bus), 0);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_startup_restore_off_rest_envelope_or_enabled_motor_writes_zero_frames_logs_warn_and_enable_refuses() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let cases: &[(&str, fn(&mut mit_support::FakeBusState, &ArmConfig))] = &[
        ("off_rest_position", |s, cfg| {
            s.motors[1].q = cfg.home_positions[1] + 0.25;
        }),
        ("aggregate_total_dev", |s, cfg| {
            for j in 0..6 {
                s.motors[j].q = cfg.home_positions[j] + 0.04; // sum 0.24 > 0.22
            }
        }),
        ("joint_moving_velocity", |s, _cfg| {
            s.motors[0].v = 0.02; // > 0.005
        }),
        ("support_torque_exceeded", |s, _cfg| {
            s.motors[1].tau = 5.0; // > 3.5
        }),
        ("motor_physically_enabled", |s, _cfg| {
            s.motors[2].enabled = true; // state == 1
        }),
    ];

    for (label, mutate) in cases {
        let (bus, clock) = make_clocked_bus();
        bus.with(|s| mutate(s, &cfg));
        let drv = make_dm_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();

        let (report, logs) = {
            let mut inner = sup.inner().write().await;
            with_captured_logs(|| inner.startup_restore_motor_timeout())
        };
        assert!(
            report.written.is_empty(),
            "[{label}] must restore 0 joints, got: {report:?}"
        );
        assert!(
            report.skipped_reason.is_some(),
            "[{label}] must report skipped_reason, got: {report:?}"
        );
        assert!(
            count_timeout_writes(&bus).is_empty(),
            "[{label}] must emit 0 TIMEOUT write frames"
        );
        assert_eq!(count_cmd_enables(&bus), 0, "[{label}] must emit 0 CMD_ENABLE frames");
        assert!(
            logs.lines().any(|l| l.contains("WARN")),
            "[{label}] must emit a WARN log, got:\n{logs}"
        );
        if *label == "motor_physically_enabled" {
            assert!(!report.disarmed_confirmed, "[{label}] must not confirm disarm when state=1");
        } else {
            // Subsequent enable on disarmed off-rest arm must refuse cleanly with MOTOR_TIMEOUT_UNSET.
            bus.clear_log();
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            clock.advance(ms(20));
            bus.with(|s| s.push_all_feedback());
            inner.tick_control(0.02);
            let stamp = inner.current_admission_stamp();
            let adm = inner.check_admission(stamp).unwrap();
            let err = SupervisorInner::enable_torque(adm).unwrap_err();
            assert!(
                matches!(err, SafetyError::MotorTimeoutUnset(_)),
                "[{label}] enable must refuse with MotorTimeoutUnset, got: {err:?}"
            );
            assert_eq!(count_cmd_enables(&bus), 0);
            assert_eq!(*inner.safety.state(), SafetyState::Idle);
            assert!(!inner.is_torqued);
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_startup_restore_readback_mismatch_and_lost_ack_are_advisory() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };

    // Case 1: Readback mismatch — J2 ACKs the write with 2000 but ignores it so separate 0x33
    // readback still returns 0 -> WARN logs the advisory result; enable re-verifies and refuses.
    {
        let (bus, clock) = make_clocked_bus();
        bus.with(|s| {
            s.motors[1].ignore_reg_writes = true;
        });
        let drv = make_dm_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();

        let (report, logs) = {
            let mut inner = sup.inner().write().await;
            with_captured_logs(|| inner.startup_restore_motor_timeout())
        };
        assert!(report.skipped_reason.is_none());
        assert!(report.failed.is_empty(), "{report:?}");
        assert_eq!((report.written[1].ack, report.written[1].readback), (Some(2000), Some(0)));
        assert!(
            logs.lines().any(|l| l.contains("WARN")
                && (l.contains("joint_2") || l.contains("J2"))
                && l.contains("advisory ACK/readback; enable re-verifies TIMEOUT")),
            "uncertain write must log 'advisory ACK/readback; enable re-verifies TIMEOUT', got:\n{logs}"
        );
        assert_no_flash_write(&bus.tx_log());
        assert_eq!(count_cmd_enables(&bus), 0);

        bus.clear_log();
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        clock.advance(ms(20));
        bus.with(|s| s.push_all_feedback());
        inner.tick_control(0.02);
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        let err = SupervisorInner::enable_torque(adm).unwrap_err();
        match err {
            SafetyError::MotorTimeoutUnset(details) => {
                assert!(details.joints.contains(&"joint_2".to_string()), "got: {details:?}");
            }
            other => panic!("expected MotorTimeoutUnset naming joint_2, got: {other:?}"),
        }
        assert_eq!(count_cmd_enables(&bus), 0);
        assert_eq!(*inner.safety.state(), SafetyState::Idle);
        assert!(!inner.is_torqued);
    }

    // Case 2: Lost ACK + motor actually applied 2000 -> WARN logs "write uncertain; enable
    // re-verifies TIMEOUT", and subsequent enable re-reads TIMEOUT=2000 on preflight and succeeds!
    {
        let (bus, clock) = make_clocked_bus();
        bus.with(|s| {
            s.motors[1].no_write_ack = true;
            s.motors[1].ignore_reg_writes = false;
        });
        let drv = make_dm_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();

        let (report, logs) = {
            let mut inner = sup.inner().write().await;
            with_captured_logs(|| inner.startup_restore_motor_timeout())
        };
        assert!(report.skipped_reason.is_none());
        assert!(report.failed.is_empty(), "{report:?}");
        assert_eq!((report.written[1].ack, report.written[1].readback), (None, Some(2000)));
        assert!(
            logs.lines().any(|l| l.contains("WARN")
                && (l.contains("joint_2") || l.contains("J2"))
                && l.contains("advisory ACK/readback; enable re-verifies TIMEOUT")
                && !l.contains("enable will refuse")),
            "lost ACK WARN must say 'advisory ACK/readback; enable re-verifies TIMEOUT' (not 'enable will refuse'), got:\n{logs}"
        );
        assert_eq!(bus.with(|s| s.motors[1].reg_u32(damiao::RID_TIMEOUT)), 2000);
        assert_no_flash_write(&bus.tx_log());
        assert_eq!(count_cmd_enables(&bus), 0);

        // Enable preflight re-reads RID_TIMEOUT from J1..J6, verifies 2000, and arms cleanly.
        bus.clear_log();
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        clock.advance(ms(20));
        bus.with(|s| s.push_all_feedback());
        inner.tick_control(0.02);
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        let st = SupervisorInner::enable_torque(adm)
            .expect("enable must succeed after verified preflight readback when motor applied 2000");
        assert_eq!(st, SafetyState::Armed);
        assert!(inner.is_torqued);
        assert!(
            bus.tx_log().iter().any(|f| {
                f.id == 0x7FF
                    && f.data[2] == damiao::REG_READ
                    && f.data[3] == damiao::RID_TIMEOUT
                    && u16::from_le_bytes([f.data[0], f.data[1]]) == 2
            }),
            "enable preflight must re-read J2 RID_TIMEOUT before arming"
        );
    }

    // Case 3: Lost ACK + motor did NOT apply (stays 0) -> WARN logs "write uncertain; enable
    // re-verifies TIMEOUT", and subsequent enable re-reads TIMEOUT=0 and refuses MOTOR_TIMEOUT_UNSET!
    {
        let (bus, clock) = make_clocked_bus();
        bus.with(|s| {
            s.motors[1].no_write_ack = true;
            s.motors[1].ignore_reg_writes = true;
        });
        let drv = make_dm_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();

        let (report, logs) = {
            let mut inner = sup.inner().write().await;
            with_captured_logs(|| inner.startup_restore_motor_timeout())
        };
        assert!(report.skipped_reason.is_none());
        assert!(report.failed.is_empty(), "{report:?}");
        assert_eq!((report.written[1].ack, report.written[1].readback), (None, Some(0)));
        assert!(
            logs.lines().any(|l| l.contains("WARN")
                && (l.contains("joint_2") || l.contains("J2"))
                && l.contains("advisory ACK/readback; enable re-verifies TIMEOUT")
                && !l.contains("enable will refuse")),
            "lost ACK WARN must say 'advisory ACK/readback; enable re-verifies TIMEOUT', got:\n{logs}"
        );
        assert_eq!(bus.with(|s| s.motors[1].reg_u32(damiao::RID_TIMEOUT)), 0);

        bus.clear_log();
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        clock.advance(ms(20));
        bus.with(|s| s.push_all_feedback());
        inner.tick_control(0.02);
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        let err = SupervisorInner::enable_torque(adm).unwrap_err();
        match err {
            SafetyError::MotorTimeoutUnset(details) => {
                assert_eq!(details.joints, vec!["joint_2"]);
                assert_eq!(details.observed.get("joint_2"), Some(&0));
            }
            other => panic!("expected MotorTimeoutUnset naming joint_2=0, got: {other:?}"),
        }
        assert_eq!(count_cmd_enables(&bus), 0);
        assert_eq!(*inner.safety.state(), SafetyState::Idle);
        assert!(!inner.is_torqued);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_startup_restore_mit_configured_profile_restores_before_mit_gate_and_enables() {
    let cfg = mit_config_j4();
    let (bus, clock) = make_clocked_bus();
    let drv = make_dm_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    sup.try_set_driver(Box::new(drv)).await.unwrap();
    {
        let mut inner = sup.inner().write().await;
        inner.set_calibration(Some(armd::calibration::CalibrationFile {
            mit_qualification: serde_json::to_value(record_j4(2000)).ok(),
            ..Default::default()
        }));
    }
    bus.clear_log();

    let report = sup.startup_restore_motor_timeout().await;
    assert_eq!(report.written.len(), 6, "MIT profile startup restore failed: {report:?}");
    assert_eq!(bus.with(|s| s.motors[3].reg_u32(damiao::RID_TIMEOUT)), 2000);
    assert_eq!(bus.with(|s| s.motors[6].reg_u32(damiao::RID_TIMEOUT)), 0);
    assert_no_flash_write(&bus.tx_log());

    // Now enable: mit_gate runs and sees TIMEOUT=2000 matching the qualification record!
    let mut inner = sup.inner().write().await;
    inner.lease_enabled = false;
    clock.advance(ms(20));
    bus.with(|s| s.push_all_feedback());
    inner.tick_control(0.02);
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    let st = SupervisorInner::enable_torque(adm).expect("MIT profile must arm after startup TIMEOUT restore");
    assert_eq!(st, SafetyState::Armed);
    assert!(inner.is_torqued && inner.mit_gate_error.is_none());
}

/// Thin `CanTransport` wrapper around `FakeBus` that invokes `on_after_tx` AFTER `FakeBus::transmit`
/// drops its mutex, allowing deterministic mid-transaction state mutations (e.g. during
/// `identity_of` or between J1 and J2 writes) without mutex re-entrancy.
#[derive(Clone)]
struct InterceptBus {
    inner: FakeBus,
    on_after_tx: Arc<Mutex<Box<dyn FnMut(&armd::transport::CanFrame, &FakeBus) + Send>>>,
}

impl InterceptBus {
    fn new<F>(inner: FakeBus, on_after_tx: F) -> Self
    where
        F: FnMut(&armd::transport::CanFrame, &FakeBus) + Send + 'static,
    {
        Self {
            inner,
            on_after_tx: Arc::new(Mutex::new(Box::new(on_after_tx))),
        }
    }
}

impl armd::transport::CanTransport for InterceptBus {
    fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
        self.inner.clock()
    }
    fn supports_bounded_flush(&self) -> bool {
        self.inner.supports_bounded_flush()
    }
    fn supports_nonblocking_rt(&self) -> bool {
        self.inner.supports_nonblocking_rt()
    }
    fn transmit(&mut self, frame: &armd::transport::CanFrame) -> Result<(), armd::transport::TransportError> {
        let res = self.inner.transmit(frame);
        if res.is_ok() || res.as_ref().is_err_and(|e| e.is_tx_backpressure()) {
            (self.on_after_tx.lock().unwrap())(frame, &self.inner);
        }
        res
    }
    fn receive(&mut self) -> Result<armd::transport::CanFrame, armd::transport::TransportError> {
        self.inner.receive()
    }
    fn receive_timestamped(
        &mut self,
    ) -> Result<(armd::transport::CanFrame, Option<std::time::Instant>), armd::transport::TransportError> {
        self.inner.receive_timestamped()
    }
    fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
        self.inner.flush()
    }
    fn flush_is_noop(&self) -> bool {
        self.inner.flush_is_noop()
    }
}

fn make_intercept_dm_driver(bus: InterceptBus, cfg: &ArmConfig) -> DamiaoArmDriver<InterceptBus> {
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, (1..=7).collect())
        .with_joint_limits(b601_limits())
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(cfg).unwrap())
        .unwrap()
        .with_timeout_verification(cfg.expected_timeout_counts.clone())
        .unwrap();
    let rc = drv.check_mapping_ranges();
    assert_eq!(rc.status, RangeCheckStatus::Passed);
    drv
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_b1_startup_write_gate_rechecks_disarm_envelope_freshness_immediately_before_each_0x55() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };

    // Mutate the plant during J1's advisory read, immediately before gathering evidence.
    // Every subcase must emit ZERO 0x55 frames, stop the restore loop (not touching J2..J6),
    // and emit a WARN log.
    let pre_j1_cases: &[(&str, fn(&mut mit_support::FakeBusState, &ArmConfig))] = &[
        ("enabled_mid_identity", |s, _cfg| {
            s.motors[2].enabled = true; // J3 flips to state=1 during J1 identity_of
        }),
        ("moved_off_rest_mid_identity", |s, cfg| {
            s.motors[1].q = cfg.home_positions[1] + 0.25; // J2 moves off rest during J1 identity_of
        }),
        ("moving_velocity_mid_identity", |s, _cfg| {
            s.motors[0].v = 0.05; // J1 starts moving during J1 identity_of
        }),
        ("feedback_muted_after_gather", |s, _cfg| {
            // J3 stops answering 0xCC polls (cached gather feedback is still < 100 ms old!)
            s.motors[2].no_feedback = true;
        }),
    ];

    for (label, mutate) in pre_j1_cases {
        let (bus, _clock) = make_clocked_bus();
        let cfg_clone = cfg.clone();
        let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
            if frame.id == 0x7FF
                && frame.data[2] == damiao::REG_READ
                && frame.data[3] == damiao::RID_TIMEOUT
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
            {
                inner.with(|s| mutate(s, &cfg_clone));
            }
        });
        let drv = make_intercept_dm_driver(ibus, &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();

        let (report, logs) = {
            let mut inner = sup.inner().write().await;
            with_captured_logs(|| inner.startup_restore_motor_timeout())
        };
        assert!(
            count_timeout_writes(&bus).is_empty(),
            "[{label}] must send 0 TIMEOUT 0x55 frames when state changed before send, got: {:?}",
            count_timeout_writes(&bus)
        );
        assert!(
            report.written.is_empty(),
            "[{label}] must restore 0 joints, got: {report:?}"
        );
        assert_eq!(
            report.failed.len(),
            1,
            "[{label}] must stop restore after J1 without attempting J2..J6, got: {:?}",
            report.failed
        );
        assert_eq!(report.failed[0].0, 0);
        assert!(
            logs.lines().any(|l| l.contains("WARN")),
            "[{label}] must emit a WARN log, got:\n{logs}"
        );
    }

}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_m1_disarm_proof_not_recorded_when_lost_during_restore_so_shutdown_probes_again() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };

    // Case A: J3 flips to physically enabled (state=1) during J1's advisory read.
    // Restore stops with 0 writes; disarm proof MUST NOT be recorded, torque_intent stays On,
    // shutdown_ready() stays false, and request_shutdown() probes hardware and refuses (false)!
    {
        let (bus, _clock) = make_clocked_bus();
        let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
            if frame.id == 0x7FF
                && frame.data[2] == damiao::REG_READ
                && frame.data[3] == damiao::RID_TIMEOUT
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
            {
                inner.with(|s| s.motors[2].enabled = true);
            }
        });
        let drv = make_intercept_dm_driver(ibus, &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();

        let mut inner = sup.inner().write().await;
        let report = inner.startup_restore_motor_timeout();
        assert!(!report.disarmed_confirmed, "must not claim disarm confirmed after J3 enabled mid-restore: {report:?}");
        assert_eq!(inner.torque_intent, TorqueIntent::On, "torque_intent must remain On when disarm proof lost");
        assert!(!inner.shutdown_ready(), "shutdown_ready() must stay false when disarm proof lost");
        bus.clear_log();
        assert!(
            !inner.request_shutdown(),
            "request_shutdown() must probe hardware and refuse while J3 is enabled"
        );
        assert!(
            bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
            "request_shutdown() must actively probe hardware with 0xCC when disarm proof was not recorded"
        );
    }

    // Case B: J3 stops answering feedback (no_feedback=true) during J1's advisory read.
    // Cached feedback from initial gather is still < 250 ms old, yet fresh disarm proof was lost!
    {
        let (bus, _clock) = make_clocked_bus();
        let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
            if frame.id == 0x7FF
                && frame.data[2] == damiao::REG_READ
                && frame.data[3] == damiao::RID_TIMEOUT
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
            {
                inner.with(|s| s.motors[2].no_feedback = true);
            }
        });
        let drv = make_intercept_dm_driver(ibus, &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();

        let mut inner = sup.inner().write().await;
        let report = inner.startup_restore_motor_timeout();
        assert!(!report.disarmed_confirmed, "must not claim disarm confirmed after J3 went silent mid-restore: {report:?}");
        assert_eq!(inner.torque_intent, TorqueIntent::On);
        assert!(!inner.shutdown_ready());
        // R2-M1: request_shutdown() MUST send a fresh 0xCC status poll answered AFTER the
        // request — it MUST NOT return true from J3's cached (< 250 ms) disabled feedback!
        bus.clear_log();
        assert!(
            !inner.request_shutdown_until(std::time::Instant::now() + ms(60)),
            "request_shutdown() must refuse when silent J3 does not answer a fresh post-request 0xCC poll"
        );
        assert!(
            bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
            "request_shutdown() must transmit fresh 0xCC status polls"
        );
    }

    // Case B2 (R2-M1 direct): even without startup restore, if every axis had fresh (< 50 ms)
    // cached state=0 feedback and J3 then goes silent BEFORE request_shutdown(), shutdown MUST
    // send fresh 0xCC polls and refuse instead of returning true from cached feedback.
    {
        let (bus, clock) = make_clocked_bus();
        let drv = make_dm_driver(bus.clone(), &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        let mut inner = sup.inner().write().await;
        clock.advance(ms(10));
        bus.with(|s| s.push_all_feedback());
        inner.tick_control(0.02);
        assert!(
            inner
                .driver
                .as_ref()
                .unwrap()
                .with_ref(|d| d.is_hardware_disarmed_confirmed())
                .unwrap(),
            "precondition: cached disarm proof is currently true from recent feedback"
        );
        // Now J3 goes silent before shutdown is requested (cached feedback is still only 20 ms old).
        bus.with(|s| s.motors[2].no_feedback = true);
        clock.advance(ms(20));
        bus.clear_log();
        assert!(
            !inner.request_shutdown_until(std::time::Instant::now() + ms(60)),
            "shutdown probe must not return true from cached feedback of silent J3"
        );
        assert!(
            bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
            "shutdown probe must send fresh 0xCC status polls after the request"
        );
    }

    // Case C: J3 flips to physically enabled (state=1) AFTER the final (J6) 0x55 write!
    {
        let (bus, _clock) = make_clocked_bus();
        let mut fired = false;
        let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
            if !fired
                && frame.id == 0x7FF
                && frame.data[2] == damiao::REG_WRITE
                && frame.data[3] == damiao::RID_TIMEOUT
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 6
            {
                fired = true;
                inner.with(|s| s.motors[2].enabled = true);
            }
        });
        let drv = make_intercept_dm_driver(ibus, &cfg);
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();

        let mut inner = sup.inner().write().await;
        let report = inner.startup_restore_motor_timeout();
        assert!(!report.disarmed_confirmed, "must detect J3 enabled after final restore write: {report:?}");
        assert_eq!(inner.torque_intent, TorqueIntent::On);
        assert!(!inner.shutdown_ready());
        assert!(!inner.request_shutdown());
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_m1_doc_mit_midrun_timeout_mismatch_surfaces_mit_unqualified_and_rt_scope_accurate() {
    // 1. Runtime proof: on an MIT-configured profile, a mid-run motor power loss that resets
    //    RID_TIMEOUT = 0 on the MIT joint (J4) surfaces as MIT_UNQUALIFIED on re-enable with
    //    0 CMD_ENABLE frames transmitted.
    let cfg = mit_config_j4();
    let (bus, clock) = make_clocked_bus();
    let drv = make_dm_driver(bus.clone(), &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    sup.try_set_driver(Box::new(drv)).await.unwrap();
    {
        let mut inner = sup.inner().write().await;
        inner.set_calibration(Some(armd::calibration::CalibrationFile {
            mit_qualification: serde_json::to_value(record_j4(2000)).ok(),
            ..Default::default()
        }));
    }
    let report = sup.startup_restore_motor_timeout().await;
    assert_eq!(report.written.len(), 6);

    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        clock.advance(ms(20));
        bus.with(|s| s.push_all_feedback());
        inner.tick_control(0.02);
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        assert_eq!(SupervisorInner::enable_torque(adm).unwrap(), SafetyState::Armed);

        // Disable at rest (K=3).
        for _ in 0..5 {
            clock.advance(ms(25));
            bus.with(|s| s.push_all_feedback());
            inner.tick_control(0.02);
        }
        inner.disable_torque().unwrap();
        for _ in 0..10 {
            if !inner.is_torqued && !inner.disable_pending {
                break;
            }
            clock.advance(ms(20));
            bus.with(|s| s.push_all_feedback());
            inner.tick_control(0.02);
        }
        assert!(!inner.is_torqued);

        // Mid-run motor power loss resets J4 (MIT joint) RID_TIMEOUT to 0.
        bus.with(|s| {
            s.motors[3].set_reg_u32(damiao::RID_TIMEOUT, 0);
            s.tx_log.clear();
            s.push_all_feedback();
        });
        clock.advance(ms(20));
        inner.tick_control(0.02);
        let stamp = inner.current_admission_stamp();
        let err = inner
            .check_admission(stamp)
            .and_then(|a| SupervisorInner::enable_torque(a))
            .expect_err("MIT profile mid-run TIMEOUT=0 mismatch must refuse enable");
        let api = armd::api::rest::ApiError::from(armd::ArmError::Safety(err));
        assert!(
            api.message.contains("MIT_UNQUALIFIED") || api.code.as_deref() == Some("MIT_UNQUALIFIED"),
            "MIT profile mid-run TIMEOUT mismatch must surface as MIT_UNQUALIFIED, got: {api:?}"
        );
        assert_eq!(count_cmd_enables(&bus), 0, "0 CMD_ENABLE frames on MIT_UNQUALIFIED refusal");
    }

    // 2. Documentation accuracy check (`docs/mit_qualification.md` and `docs/agent_action_api.md`).
    let mit_doc = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/docs/mit_qualification.md"))
        .expect("read docs/mit_qualification.md");
    let api_doc = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/docs/agent_action_api.md"))
        .expect("read docs/agent_action_api.md");
    for (name, doc) in [("mit_qualification.md", &mit_doc), ("agent_action_api.md", &api_doc)] {
        assert!(
            !doc.contains("The RT control path never writes motor registers")
                && !doc.contains("the RT path never writes registers")
                && !doc.contains("RT 路径不写寄存器"),
            "{name} must not claim the RT path never writes any registers (CTRL_MODE restore exists)"
        );
        assert!(
            doc.contains("no automatic TIMEOUT writes on the RT path"),
            "{name} must state 'no automatic TIMEOUT writes on the RT path'"
        );
        assert!(
            doc.contains("CTRL_MODE"),
            "{name} must note that CTRL_MODE restore exists on the RT path"
        );
        assert!(
            doc.contains("MIT_UNQUALIFIED"),
            "{name} must document that MIT-configured profile mid-run mismatch surfaces as MIT_UNQUALIFIED"
        );
    }
    assert!(
        api_doc.contains("RT 路径不自动写入 TIMEOUT 寄存器"),
        "agent_action_api.md Chinese text must state 'RT 路径不自动写入 TIMEOUT 寄存器'"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_b1_skips_joint_that_now_matches_before_its_advisory_read() {
    let cfg = ArmConfig::rebot_dm();
    let (bus, clock) = make_clocked_bus();
    bus.with(|s| {
        for j in 2..6 {
            s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
        }
    });
    let mut fired = false;
    let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
        if !fired
            && frame.id == 0x7FF
            && frame.data[2] == damiao::REG_WRITE
            && frame.data[3] == damiao::RID_TIMEOUT
            && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
        {
            fired = true;
            inner.with(|s| s.motors[1].set_reg_u32(damiao::RID_TIMEOUT, 2000));
        }
    });
    let drv = make_intercept_dm_driver(ibus, &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    sup.try_set_driver(Box::new(drv)).await.unwrap();
    bus.clear_log();

    let report = sup.inner().write().await.startup_restore_motor_timeout();
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)]);
    assert_eq!(report.written.len(), 1);
    assert!(report.failed.is_empty(), "{report:?}");

    // Subsequent enable succeeds because every J1..J6 reads 2000!
    let mut inner = sup.inner().write().await;
    inner.lease_enabled = false;
    clock.advance(ms(20));
    bus.with(|s| s.push_all_feedback());
    inner.tick_control(0.02);
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    let st = SupervisorInner::enable_torque(adm)
        .expect("enable must succeed when J2 already transitioned to configured TIMEOUT=2000");
    assert_eq!(st, SafetyState::Armed);
    assert!(inner.is_torqued);
}

fn is_timeout_frame(frame: &CanFrame, joint: u16, op: u8) -> bool {
    frame.id == 0x7FF && frame.dlc == 8
        && frame.data[..4] == [joint as u8, (joint >> 8) as u8, op, damiao::RID_TIMEOUT]
}

fn single_target_config() -> ArmConfig {
    let mut cfg = ArmConfig::rebot_dm();
    // R-B: every Damiao axis has an explicit expected count; zero is intentional for J2..J7.
    cfg.expected_timeout_counts.as_mut().unwrap()[1..].fill(Some(0));
    cfg
}

#[tokio::test]
async fn w1safe_b1_missing_and_ambiguous_advisory_reads_still_attempt_one_ram_write() {
    for ambiguous in [false, true] {
        let cfg = single_target_config();
        let (bus, _) = make_clocked_bus();
        let mut first_read = true;
        let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
            if first_read && is_timeout_frame(frame, 1, damiao::REG_READ) {
                first_read = false;
                bus.with(|s| {
                    if ambiguous {
                        let mut conflict = *s.rx.back().unwrap();
                        conflict.data[4..].copy_from_slice(&2000u32.to_le_bytes());
                        s.push_rx_at(conflict, s.now());
                    } else {
                        s.rx.pop_back().unwrap();
                    }
                });
            }
        });
        let sup = ArmSupervisor::new(cfg.clone());
        sup.try_set_driver(Box::new(make_intercept_dm_driver(ibus, &cfg))).await.unwrap();
        bus.clear_log();
        let report = sup.inner().write().await.startup_restore_motor_timeout();
        assert_eq!(count_timeout_writes(&bus), [(1, 2000)]);
        assert_eq!(report.written[0].before, None);
        assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 2000);
    }
}

#[tokio::test]
async fn w1safe_b1_t5_lost_write_with_stale_ack_and_readback_remains_advisory() {
    let cfg = ArmConfig::rebot_dm();
    let (bus, clock) = make_clocked_bus();
    bus.with(|s| {
        for joint in &mut s.motors[1..6] {
            joint.set_reg_u32(damiao::RID_TIMEOUT, 2000);
        }
    });
    let mut stale_from_write = None;
    let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
        if is_timeout_frame(frame, 1, damiao::REG_WRITE) {
            bus.with(|s| {
                assert!(s.tx_lost);
                s.tx_lost = false;
                let mut stale = *frame;
                stale.id = u32::from(s.motors[0].reply_id);
                s.push_rx_at(stale, s.now());
                stale_from_write = Some(stale);
            });
        } else if is_timeout_frame(frame, 1, damiao::REG_READ) {
            let Some(mut stale) = stale_from_write.take() else { return };
            bus.with(|s| {
                let current = s.rx.pop_back().unwrap();
                assert_eq!(current.data[4..], 0u32.to_le_bytes());
                stale.data[2] = damiao::REG_READ;
                s.push_rx_at(stale, s.now());
            });
        }
    });
    let sup = ArmSupervisor::new(cfg.clone());
    let drop_write = bus.clone();
    let drv = make_intercept_dm_driver(ibus, &cfg).with_before_final_tx_gate_hook(Arc::new(move |frame| {
        if is_timeout_frame(frame, 1, damiao::REG_WRITE) {
            drop_write.with(|s| s.tx_lost = true);
        }
    }));
    sup.try_set_driver(Box::new(drv)).await.unwrap();
    bus.clear_log();
    let mut inner = sup.inner().write().await;
    let (report, logs) = with_captured_logs(|| inner.startup_restore_motor_timeout());
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)]);
    assert_eq!(report.written.len(), 1, "{report:?}");
    assert_eq!(report.written[0].before, Some(0));
    assert_eq!((report.written[0].ack, report.written[0].readback), (Some(2000), Some(2000)));
    assert!(!logs.contains("verified"), "{logs}");
    assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 0);
    inner.lease_enabled = false;
    clock.advance(ms(20));
    bus.with(|s| s.push_all_feedback());
    inner.tick_control(0.02);
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    assert!(matches!(SupervisorInner::enable_torque(adm), Err(SafetyError::MotorTimeoutUnset(_))));
    assert_eq!(count_cmd_enables(&bus), 0);
}

#[tokio::test]
async fn w1safe_b1_flush_failure_after_submission_stops_further_writes() {
    let cfg = ArmConfig::rebot_dm();
    let (bus, _) = make_clocked_bus();
    bus.with(|s| s.fail_next_reg_write_flush = true);
    let sup = ArmSupervisor::new(cfg.clone());
    sup.try_set_driver(Box::new(make_dm_driver(bus.clone(), &cfg))).await.unwrap();
    bus.clear_log();

    let report = sup.inner().write().await.startup_restore_motor_timeout();
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)]);
    assert_eq!(report.written.iter().map(|r| r.joint).collect::<Vec<_>>(), [0]);
    assert_eq!((report.written[0].ack, report.written[0].readback), (None, None));
    assert_eq!(report.failed.iter().map(|(j, _)| *j).collect::<Vec<_>>(), [0]);
    assert_eq!(bus.with(|s| s.motors[1].reg_u32(damiao::RID_TIMEOUT)), 0);
}

#[tokio::test]
async fn w1safe_b1_t1_adverse_j7_at_transmit_vetoes_cached_disabled_feedback() {
    for state in [0, 1] {
        let cfg = single_target_config();
        let (bus, _) = make_clocked_bus();
        let inject = bus.clone();
        let reached = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let hit = reached.clone();
        let drv = make_dm_driver(bus.clone(), &cfg).with_before_final_tx_gate_hook(Arc::new(move |f| {
            if is_timeout_frame(f, 1, damiao::REG_WRITE) {
                hit.store(true, std::sync::atomic::Ordering::Relaxed);
                inject.with(|s| {
                    s.motors[6].state_override = Some(state);
                    let sample = s.motors[6].feedback_frame();
                    s.push_rx_at(sample, None);
                    s.motors[6].state_override = None;
                    // A later clean sample must not erase the adverse evidence.
                    s.push_feedback(6);
                });
            }
        }));
        let sup = ArmSupervisor::new(cfg);
        sup.try_set_driver(Box::new(drv)).await.unwrap();
        bus.clear_log();
        let report = sup.inner().write().await.startup_restore_motor_timeout();
        assert!(reached.load(std::sync::atomic::Ordering::Relaxed), "{report:?}");
        assert!(count_timeout_writes(&bus).is_empty(), "J7 state {state}: {report:?}");
        assert_eq!(report.failed[0].0, 0);
    }
}

#[tokio::test]
async fn w1safe_b1_t2_queued_old_j7_sample_cannot_satisfy_silent_round() {
    let cfg = ArmConfig::rebot_dm();
    let (bus, _) = make_clocked_bus();
    bus.with(|s| {
        for joint in &mut s.motors[1..6] {
            joint.set_reg_u32(damiao::RID_TIMEOUT, 2000);
        }
    });
    let mut gathering = false;
    let mut rounds = 0;
    let next_poll_answered = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let answered = next_poll_answered.clone();
    let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
        gathering |= is_timeout_frame(frame, 1, damiao::REG_READ);
        if gathering && frame.id == 0x7FF && frame.data[..3] == [7, 0, 0xCC] {
            rounds += 1;
            if rounds == 1 {
                bus.with(|s| {
                    // Preserve a queued old J7 sample across the round-1 pause.
                    let now = s.now().unwrap();
                    s.delayed.push((now + ms(3), s.motors[6].feedback_frame()));
                });
            } else if rounds == 2 {
                bus.with(|s| {
                    assert_eq!(s.rx.pop_back(), Some(s.motors[6].feedback_frame()));
                });
            } else if rounds == 3 {
                // The fixed gather aborts in round 2. Its next poll is disarm verification.
                assert!(bus.with(|s| s.rx.back() == Some(&s.motors[6].feedback_frame())));
                answered.store(true, std::sync::atomic::Ordering::Relaxed);
            }
        }
    });
    let sup = ArmSupervisor::new(cfg.clone());
    sup.try_set_driver(Box::new(make_intercept_dm_driver(ibus, &cfg))).await.unwrap();
    bus.clear_log();
    let report = sup.inner().write().await.startup_restore_motor_timeout();
    assert!(count_timeout_writes(&bus).is_empty(), "{report:?}");
    assert_eq!(report.failed[0].0, 0);
    assert!(next_poll_answered.load(std::sync::atomic::Ordering::Relaxed));
}

#[test]
fn w1safe_b1_m1_feedback_cutoff_refuses_write_after_final_estop_gap() {
    let cfg = single_target_config();
    let (bus, clock) = make_clocked_bus();
    let cutoff_gap = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let hook_seen = cutoff_gap.clone();
    let mut drv = make_dm_driver(bus.clone(), &cfg);
    drv.set_tx_budget(armd::driver::TxBudget { max_duration: ms(200), ..drv.tx_budget() });
    drv.set_rest_envelope(armd::driver::RestPoseEnvelope::from_config(&cfg));
    drv = drv.with_before_final_tx_gate_hook(Arc::new(move |frame| {
        if is_timeout_frame(frame, 1, damiao::REG_WRITE) {
            hook_seen.store(true, std::sync::atomic::Ordering::Relaxed);
        }
    }));

    let mut advanced = false;
    let mut estop_ok = || {
        if cutoff_gap.swap(false, std::sync::atomic::Ordering::Relaxed) {
            advanced = true;
            clock.advance(ms(120));
            bus.with(|s| s.push_all_feedback());
        }
        Ok(())
    };
    let result = drv.reconcile_startup_timeout(0, 2000, &mut estop_ok);
    assert!(advanced, "final gate must run before the evidence expires");
    assert!(matches!(result, Err(ArmDriverError::Transport(armd::transport::TransportError::Timeout))), "{result:?}");
    assert!(count_timeout_writes(&bus).is_empty());
}
#[tokio::test]
async fn w1safe_b1_backpressure_requires_fresh_gather() {
    let cfg = single_target_config();
    let (bus, _) = make_clocked_bus();
    bus.with(|s| s.stall_reg_writes = true);
    let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
        if is_timeout_frame(frame, 1, damiao::REG_WRITE) {
            bus.with(|s| {
                assert_eq!(s.motors[0].reg_u32(damiao::RID_TIMEOUT), 0);
                s.stall_reg_writes = false;
                s.motors[6].no_feedback = true;
            });
        }
    });
    let sup = ArmSupervisor::new(cfg.clone());
    sup.try_set_driver(Box::new(make_intercept_dm_driver(ibus, &cfg))).await.unwrap();
    bus.clear_log();
    let report = sup.inner().write().await.startup_restore_motor_timeout();
    // FakeBus logs the refused syscall. A second call would submit.
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)]);
    assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 0);
    assert!(report.written.is_empty(), "{report:?}");
    assert_eq!(report.failed[0].0, 0);
}

#[tokio::test]
async fn w1safe_b1_t3_50hz_50ms_allows_startup_write() {
    let mut cfg = single_target_config();
    cfg.control_frequency_hz = 50;
    cfg.resting_pose.as_mut().unwrap().feedback_max_age_ms = 50;
    cfg.validate().unwrap();
    let (bus, _) = make_clocked_bus();
    let sup = ArmSupervisor::new(cfg.clone());
    sup.try_set_driver(Box::new(make_dm_driver(bus.clone(), &cfg))).await.unwrap();
    bus.clear_log();
    let report = sup.inner().write().await.startup_restore_motor_timeout();
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)], "{report:?}");
    assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 2000);
}

#[test]
fn w1safe_b1_t6_validator_rejects_100hz_30ms() {
    let mut cfg = single_target_config();
    cfg.control_frequency_hz = 100;
    cfg.tx_budget_ms = Some(2);
    cfg.resting_pose.as_mut().unwrap().feedback_max_age_ms = 30;
    let err = cfg.validate().unwrap_err();
    assert!(err.contains("resting_pose.feedback_max_age_ms") && err.contains("40 ms"), "{err}");
    cfg.resting_pose.as_mut().unwrap().feedback_max_age_ms = 40;
    cfg.validate().unwrap();
}

#[tokio::test]
async fn w1safe_b1_t4_delayed_zero_still_reconciles_actual_nonzero() {
    let cfg = single_target_config();
    let (bus, _) = make_clocked_bus();
    bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 500));
    let mut first_read = true;
    let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
        if first_read && is_timeout_frame(frame, 1, damiao::REG_READ) {
            first_read = false;
            bus.with(|s| {
                let mut stale = s.rx.pop_back().unwrap();
                assert_eq!(u32::from_le_bytes(stale.data[4..].try_into().unwrap()), 500);
                stale.data[4..].fill(0);
                s.delayed.push((s.now().unwrap() + ms(2), stale));
            });
        }
    });
    let sup = ArmSupervisor::new(cfg.clone());
    sup.try_set_driver(Box::new(make_intercept_dm_driver(ibus, &cfg))).await.unwrap();
    bus.clear_log();
    let mut inner = sup.inner().write().await;
    let (report, logs) = with_captured_logs(|| inner.startup_restore_motor_timeout());
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)], "{report:?}");
    assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 2000);
    assert_eq!(report.written[0].before, Some(0));
    // The real old value is unknowable to the driver because it only received the stale zero.
    assert!(report.overwritten.is_empty(), "only the stale zero was observed");
    assert!(!logs.contains("verified"), "{logs}");
}

#[tokio::test]
async fn w1safe_b1_timeout_changed_after_identity_is_written() {
    let cfg = single_target_config();
    let (bus, _) = make_clocked_bus();
    let mut first_read = true;
    let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
        if first_read && is_timeout_frame(frame, 1, damiao::REG_READ) {
            first_read = false;
            bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 500));
        }
    });
    let sup = ArmSupervisor::new(cfg.clone());
    sup.try_set_driver(Box::new(make_intercept_dm_driver(ibus, &cfg))).await.unwrap();
    bus.clear_log();
    let report = sup.inner().write().await.startup_restore_motor_timeout();
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)], "{report:?}");
    assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 2000);
}

#[test]
fn w1safe_b1_enable_stale_2000_with_ram_zero_and_lost_current_reply_sends_no_energising_frames() {
    assert_stale_timeout_reply_is_discarded(false);
}

#[test]
fn w1safe_b1_enable_exact_50ms_boundary_reply_is_dropped() {
    assert_stale_timeout_reply_is_discarded(true);
}

fn assert_stale_timeout_reply_is_discarded(exact: bool) {
    for reacquire in [false, true] {
        let cfg = single_target_config();
        let (bus, clock) = make_clocked_bus();
        bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 2000));
        let cutoff = Arc::new(std::sync::OnceLock::new());
        let hook_cutoff = cutoff.clone();
        let mut reads = 0;
        let mut stale = None;
        let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
            if !is_timeout_frame(frame, 1, damiao::REG_READ) {
                return;
            }
            reads += 1;
            bus.with(|s| {
                if reads == 1 {
                    let reply = *s.rx.back().unwrap();
                    stale = Some(reply);
                    if !exact {
                        s.delayed.push((s.now().unwrap() + ms(12), reply));
                    }
                } else {
                    let current = s.rx.pop_back().unwrap();
                    assert_eq!(u32::from_le_bytes(current.data[4..].try_into().unwrap()), 0);
                    if exact {
                        s.push_rx_at(stale.unwrap(), hook_cutoff.get().copied());
                    }
                }
            });
        });
        let mut drv = make_intercept_dm_driver(ibus.clone(), &cfg);
        let identity = drv.commissioning_ext_mut().unwrap().read_motor_identity(&[0]).unwrap();
        assert_eq!(identity[0].timeout_raw, 2000);
        let prior_tx = bus.with(|s| *s.tx_times.last().unwrap()).unwrap();
        bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 0));
        let quiet_start = if reacquire {
            let at = clock.now();
            drv = make_intercept_dm_driver(ibus, &cfg);
            at
        } else {
            prior_tx
        };
        let boundary = quiet_start + ms(50);
        cutoff.set(boundary).unwrap();
        bus.with(|s| {
            s.tx_step = Duration::ZERO;
            s.push_all_feedback();
        });
        bus.clear_log();
        let mut progress = drv.begin_torque(true).unwrap();
        let mut polled_boundary = false;
        let err = (0..200).find_map(|_| {
            assert!(matches!(progress, armd::driver::TorqueProgress::Pending { .. }), "{progress:?}");
            let now = clock.now();
            let next = if exact && now < boundary { (now + ms(1)).min(boundary) } else { now + ms(1) };
            clock.advance(next.duration_since(now));
            let result = drv.poll_torque(clock.now() + ms(10));
            if exact && next == boundary {
                polled_boundary = true;
                assert!(!bus.tx_log().iter().any(|f| is_timeout_frame(f, 1, damiao::REG_READ)));
            }
            match result {
                Ok(p) => { progress = p; None }
                Err(err) => Some(err),
            }
        }).expect("enable did not refuse within 200 ms");
        assert_eq!(polled_boundary, exact);
        assert!(matches!(err, ArmDriverError::TimeoutReadbackMissing { joint: 0, .. }), "{err:?}");
        bus.with(|s| {
            let request = s.tx_log.iter().position(|f| is_timeout_frame(f, 1, damiao::REG_READ)).unwrap();
            assert!(s.tx_times[request].unwrap() > boundary);
            assert!(s.tx_log.iter().all(|f| f.data != damiao::CMD_ENABLE && (f.id < 0x100 || f.id == 0x7FF)));
            assert!(!s.motors[0].enabled);
        });
    }
}
