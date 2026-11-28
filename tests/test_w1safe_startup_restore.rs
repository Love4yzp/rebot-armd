//! W1-SAFE Commit 3 (Addendum 1): startup-only automatic Damiao RAM `RID_TIMEOUT` restore.
//!
//! Covers:
//! 1. Cold-boot at rest (including J6 at `-0.067` rad inside `resting_pose` 0.08 tolerance and
//!    outside `0.05` scalar): gathers K=3 fresh disabled samples, writes RAM `0x55` (`2000`) to
//!    affected J1–J6 only (J7 untouched, 0 `0xAA` flash writes, 0 `CMD_ENABLE`), verifies ACK +
//!    separate `0x33` readback, logs 1 `INFO` line per written joint, reconciles cold-boot disarm
//!    proof (`shutdown_ready()`), and subsequent `enable()` succeeds on both Legacy and RT Executor.
//! 2. Subset-only mismatch (`J2 = 0`, `J6 = 500` non-zero wrong, rest `2000`): writes ONLY `J2`,
//!    never overwrites non-zero wrong `J6`, logs `WARN` naming `J6`, and enable refuses
//!    `MOTOR_TIMEOUT_UNSET` naming `joint_6` (`expected: [2000], observed: [500]`).
//! 3. Off-rest position, aggregate total deviation, velocity, support torque, or physically
//!    enabled motor (`state = 1`): writes 0 register frames, logs `WARN`, and enable refuses
//!    `MOTOR_TIMEOUT_UNSET` with 0 `CMD_ENABLE` frames.
//! 4. Readback mismatch (`ignore_reg_writes`) or missing ACK: non-fatal `WARN` naming affected
//!    joint(s); subsequent enable refuses `MOTOR_TIMEOUT_UNSET` naming the joint.
//! 5. MIT-configured profile at rest restores `TIMEOUT = 2000` before `mit_gate` and enables.

mod mit_support;

use std::io;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use armd::driver::{gripper_drive_from_profile, DamiaoArmDriver, RangeCheckStatus};
use armd::mit::{self, MitJointQualification, MitQualificationFile};
use armd::model::ArmConfig;
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::executor::ExecutorConfig;
use armd::safety::{SafetyError, SafetyState};
use armd::tracking::{JointTrackingConfig, TrackingStrategy};
use armd::transport::MockClock;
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
    let mut drv = DamiaoArmDriver::new(bus, (1..=7).collect())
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
async fn w1safe_startup_restore_at_rest_incl_j6_minus_0067_writes_affected_only_verifies_readback_logs_info_and_enables_both_owners() {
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
    assert!(report.non_zero_mismatches.is_empty());
    assert_eq!(report.restored.len(), 6, "all J1..J6 must be restored from 0 -> 2000: {report:?}");
    for (idx, r) in report.restored.iter().enumerate() {
        assert_eq!((r.joint, r.before, r.after), (idx, 0, 2000));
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
    assert_eq!(report_e.restored.len(), 6, "executor startup restore failed: {report_e:?}");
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

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_startup_restore_subset_only_writes_only_zero_joints_and_skips_nonzero_wrong_timeout() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let (bus, clock) = make_clocked_bus();
    bus.with(|s| {
        for j in 0..6 {
            s.motors[j].set_reg_u32(damiao::RID_TIMEOUT, 2000);
        }
        s.motors[1].set_reg_u32(damiao::RID_TIMEOUT, 0); // J2 unset -> restore
        s.motors[5].set_reg_u32(damiao::RID_TIMEOUT, 500); // J6 non-zero mismatch -> DO NOT overwrite
        s.motors[6].set_reg_u32(damiao::RID_TIMEOUT, 0); // J7 gripper -> untouched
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
    assert_eq!(report.restored.len(), 1);
    assert_eq!(report.restored[0].joint, 1);
    assert_eq!(report.restored[0].after, 2000);
    assert_eq!(report.non_zero_mismatches, vec![(5, 2000, 500)]);
    assert_eq!(count_timeout_writes(&bus), vec![(2, 2000)], "ONLY J2 must be written");
    assert_eq!(bus.with(|s| s.motors[5].reg_u32(damiao::RID_TIMEOUT)), 500, "non-zero wrong TIMEOUT must not be overwritten");
    assert_eq!(bus.with(|s| s.motors[6].reg_u32(damiao::RID_TIMEOUT)), 0, "J7 untouched");
    assert!(
        logs.lines().any(|l| l.contains("WARN") && l.contains("joint_6") && l.contains("500")),
        "expected WARN naming joint_6 non-zero mismatch, got:\n{logs}"
    );

    // Subsequent enable refuses with MOTOR_TIMEOUT_UNSET naming ONLY joint_6 (500 vs 2000), 0 CMD_ENABLE.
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
            assert_eq!(details.joints, vec!["joint_6"]);
            assert_eq!(details.expected.get("joint_6"), Some(&2000));
            assert_eq!(details.observed.get("joint_6"), Some(&500));
        }
        other => panic!("expected MotorTimeoutUnset for joint_6, got: {other:?}"),
    }
    assert_eq!(count_cmd_enables(&bus), 0);
    assert_eq!(*inner.safety.state(), SafetyState::Idle);
    assert!(!inner.is_torqued);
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
            report.restored.is_empty(),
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
async fn w1safe_startup_restore_readback_mismatch_and_lost_ack_uncertain_write_enable_verifies() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };

    // Case 1: Readback mismatch — J2 ACKs the write with 2000 but ignores it so separate 0x33
    // readback still returns 0 -> WARN logs uncertain write; enable re-verifies and refuses.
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
        assert!(
            report.failed.iter().any(|(j, _)| *j == 1),
            "J2 readback mismatch must be recorded in report.failed: {report:?}"
        );
        assert!(
            logs.lines().any(|l| l.contains("WARN")
                && (l.contains("joint_2") || l.contains("J2"))
                && l.contains("write uncertain; enable re-verifies TIMEOUT")),
            "uncertain write must log 'write uncertain; enable re-verifies TIMEOUT', got:\n{logs}"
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
        assert!(
            report.failed.iter().any(|(j, _)| *j == 1),
            "lost ACK on J2 must be recorded in report.failed: {report:?}"
        );
        assert!(
            logs.lines().any(|l| l.contains("WARN")
                && (l.contains("joint_2") || l.contains("J2"))
                && l.contains("write uncertain; enable re-verifies TIMEOUT")
                && !l.contains("enable will refuse")),
            "lost ACK WARN must say 'write uncertain; enable re-verifies TIMEOUT' (not 'enable will refuse'), got:\n{logs}"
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
        assert!(report.failed.iter().any(|(j, _)| *j == 1));
        assert!(
            logs.lines().any(|l| l.contains("WARN")
                && (l.contains("joint_2") || l.contains("J2"))
                && l.contains("write uncertain; enable re-verifies TIMEOUT")
                && !l.contains("enable will refuse")),
            "lost ACK WARN must say 'write uncertain; enable re-verifies TIMEOUT', got:\n{logs}"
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
    assert_eq!(report.restored.len(), 6, "MIT profile startup restore failed: {report:?}");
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
    let mut drv = DamiaoArmDriver::new(bus, (1..=7).collect())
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
async fn w1safe_b1_startup_write_gate_rechecks_disarm_envelope_freshness_and_zero_immediately_before_each_0x55() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };

    // Subcase 1..4: mutate state AFTER initial gather + scan, right during J1's pre-write
    // identity read (2nd time RID_TIMEOUT is read from J1), so any pre-call check already passed!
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
        let mut j1_timeout_reads = 0usize;
        let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
            if frame.id == 0x7FF
                && frame.data[2] == damiao::REG_READ
                && frame.data[3] == damiao::RID_TIMEOUT
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
            {
                j1_timeout_reads += 1;
                // Read #1 = initial scan in restore_startup_timeout_joints;
                // Read #2 = identity_of(0) inside the per-joint write call, right before 0x55!
                if j1_timeout_reads == 2 {
                    inner.with(|s| mutate(s, &cfg_clone));
                }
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
            report.restored.is_empty(),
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

    // Subcase 5: J2's RID_TIMEOUT changes from 0 to non-zero (500) between the initial scan and
    // J2's write (triggered right when J1's 0x55 is sent). J1 succeeds, J2 is NOT overwritten
    // (stays 500, 0x55 NOT sent for J2), and restore STOPS before J3..J6!
    let (bus, _clock) = make_clocked_bus();
    let mut fired = false;
    let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
        if !fired
            && frame.id == 0x7FF
            && frame.data[2] == damiao::REG_WRITE
            && frame.data[3] == damiao::RID_TIMEOUT
            && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
        {
            fired = true;
            inner.with(|s| s.motors[1].set_reg_u32(damiao::RID_TIMEOUT, 500));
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
    assert_eq!(
        count_timeout_writes(&bus),
        vec![(1, 2000)],
        "only J1 may be written; J2 (now non-zero 500) and J3..J6 must receive 0 writes"
    );
    assert_eq!(report.restored.len(), 1);
    assert_eq!(report.restored[0].joint, 0);
    assert_eq!(
        bus.with(|s| s.motors[1].reg_u32(damiao::RID_TIMEOUT)),
        500,
        "J2 non-zero TIMEOUT=500 must never be overwritten"
    );
    assert_eq!(
        bus.with(|s| s.motors[2].reg_u32(damiao::RID_TIMEOUT)),
        0,
        "restore must stop on J2 change without touching J3..J6"
    );
    assert_eq!(report.failed.len(), 1);
    assert_eq!(report.failed[0].0, 1);
    assert!(
        logs.lines().any(|l| l.contains("WARN")),
        "must emit a WARN log when J2 TIMEOUT changed to non-zero, got:\n{logs}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn w1safe_m1_disarm_proof_not_recorded_when_lost_during_restore_so_shutdown_probes_again() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };

    // Case A: J3 flips to physically enabled (state=1) during J1's pre-write identity read.
    // Restore stops with 0 writes; disarm proof MUST NOT be recorded, torque_intent stays On,
    // shutdown_ready() stays false, and request_shutdown() probes hardware and refuses (false)!
    {
        let (bus, _clock) = make_clocked_bus();
        let mut j1_timeout_reads = 0usize;
        let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
            if frame.id == 0x7FF
                && frame.data[2] == damiao::REG_READ
                && frame.data[3] == damiao::RID_TIMEOUT
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
            {
                j1_timeout_reads += 1;
                if j1_timeout_reads == 2 {
                    inner.with(|s| s.motors[2].enabled = true);
                }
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

    // Case B: J3 stops answering feedback (no_feedback=true) during J1's pre-write identity read.
    // Cached feedback from initial gather is still < 250 ms old, yet fresh disarm proof was lost!
    {
        let (bus, _clock) = make_clocked_bus();
        let mut j1_timeout_reads = 0usize;
        let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
            if frame.id == 0x7FF
                && frame.data[2] == damiao::REG_READ
                && frame.data[3] == damiao::RID_TIMEOUT
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
            {
                j1_timeout_reads += 1;
                if j1_timeout_reads == 2 {
                    inner.with(|s| s.motors[2].no_feedback = true);
                }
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
    assert_eq!(report.restored.len(), 6);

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
async fn w1safe_r2_minor_pre_send_stop_when_target_already_configured_logs_enable_reverifies() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let (bus, clock) = make_clocked_bus();
    // J1=0, J2=0, J3..J6 already 2000. When J1's 0x55 write is sent, J2's RID_TIMEOUT becomes
    // the configured value 2000 before J2's write runs -> J2 is left untouched, WARN must say
    // "leaving untouched; enable re-verifies TIMEOUT" (NOT "enable will refuse"), and subsequent
    // enable() verifies 2000 on all J1..J6 and succeeds!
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

    let (report, logs) = {
        let mut inner = sup.inner().write().await;
        with_captured_logs(|| inner.startup_restore_motor_timeout())
    };
    assert_eq!(count_timeout_writes(&bus), vec![(1, 2000)]);
    assert_eq!(report.restored.len(), 1);
    assert!(
        logs.lines().any(|l| l.contains("WARN")
            && l.contains("joint_2")
            && l.contains("leaving untouched; enable re-verifies TIMEOUT")
            && !l.contains("enable will refuse")),
        "pre-send stop WARN must say 'leaving untouched; enable re-verifies TIMEOUT' (not 'enable will refuse'), got:\n{logs}"
    );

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LateStartupChange {
    StaleZero,
    Enabled(usize),
    Backpressure,
    Nonzero,
}

async fn assert_late_startup_change_refuses(change: LateStartupChange) {
    let cfg = ArmConfig::rebot_dm();
    let (bus, _clock) = make_clocked_bus();
    let mut identity_done = false;
    let mut timeout_reads = 0;
    let mut fired = false;
    let ibus = InterceptBus::new(bus.clone(), move |frame, inner| {
        if frame.id != 0x7FF {
            return;
        }
        let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
        let op = frame.data[2];
        let rid = frame.data[3];
        if id == 1 && op == damiao::REG_READ && rid == damiao::RID_TIMEOUT {
            timeout_reads += 1;
            identity_done |= timeout_reads == 2;
            if timeout_reads == 3 && change == LateStartupChange::StaleZero {
                inner.with(|s| {
                    let current = s.rx.pop_back().unwrap();
                    assert_eq!(damiao::parse_register_reply(&current).unwrap().as_u32(), 500);
                    s.delayed.push((s.now().unwrap() + ms(2), current));
                });
            }
            if timeout_reads == 3 && change == LateStartupChange::Backpressure {
                inner.with(|s| s.fail_tx_once_after = Some(0));
            }
        }
        if !identity_done || fired {
            return;
        }
        if id == 7 && op == 0xCC {
            fired = change != LateStartupChange::Backpressure;
            inner.with(|s| match change {
                LateStartupChange::StaleZero => {
                    s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 500);
                    let stale = armd::transport::CanFrame::new_standard(
                        s.motors[0].reply_id,
                        &[1, 0, damiao::REG_READ, damiao::RID_TIMEOUT, 0, 0, 0, 0],
                    ).unwrap();
                    s.push_rx_at(stale, s.now());
                }
                LateStartupChange::Enabled(joint) => {
                    s.motors[joint].enabled = true;
                    let fb = s.motors[joint].feedback_frame();
                    s.delayed.push((s.now().unwrap() + ms(1), fb));
                }
                LateStartupChange::Nonzero => s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 500),
                LateStartupChange::Backpressure => {}
            });
        }
        if change == LateStartupChange::Backpressure
            && id == 1 && op == damiao::REG_WRITE && rid == damiao::RID_TIMEOUT
        {
            fired = true;
            inner.with(|s| {
                assert_eq!(s.motors[0].reg_u32(damiao::RID_TIMEOUT), 0);
                s.motors[6].enabled = true;
                s.push_feedback(6);
            });
        }
    });
    let drv = make_intercept_dm_driver(ibus, &cfg);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(drv)).await.unwrap();
    bus.clear_log();
    let report = sup.inner().write().await.startup_restore_motor_timeout();
    if change == LateStartupChange::Backpressure {
        // FakeBus logs the rejected syscall too. The first attempt must be the only attempt.
        assert_eq!(count_timeout_writes(&bus), [(1, 2000)]);
        assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 0);
    } else {
        assert_eq!(count_timeout_writes(&bus), [], "{change:?}");
    }
    assert!(report.restored.is_empty(), "{report:?}");
    assert_eq!(report.failed.iter().map(|(j, _)| *j).collect::<Vec<_>>(), [0]);
    if matches!(change, LateStartupChange::StaleZero | LateStartupChange::Nonzero) {
        assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 500);
    }
}

#[tokio::test]
async fn w1safe_b1_delayed_zero_before_current_nonzero() {
    assert_late_startup_change_refuses(LateStartupChange::StaleZero).await;
}

#[tokio::test]
async fn w1safe_b1_j3_enabled_after_identity() {
    assert_late_startup_change_refuses(LateStartupChange::Enabled(2)).await;
}

#[tokio::test]
async fn w1safe_b1_j7_enabled_after_identity() {
    assert_late_startup_change_refuses(LateStartupChange::Enabled(6)).await;
}

#[tokio::test]
async fn w1safe_b1_backpressure_then_j7_enabled() {
    assert_late_startup_change_refuses(LateStartupChange::Backpressure).await;
}

#[tokio::test]
async fn w1safe_b1_timeout_changed_after_identity() {
    assert_late_startup_change_refuses(LateStartupChange::Nonzero).await;
}
