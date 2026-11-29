//! Socket-free startup coverage. This binary owns the process-global RT readiness fixture.

#![cfg(feature = "testing")]

#[path = "mit_support/mod.rs"]
mod mit_support;

use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::auth::{OperatorGrant, OperatorRequirement};
use armd::calibration::CalibrationFile;
use armd::diagnostics::tick::ControlThreadSched;
use armd::driver::{gripper_drive_from_profile, DamiaoArmDriver, TxBudget};
use armd::mit::{self, MitJointQualification, MitQualificationFile};
use armd::model::{ArmConfig, OwnerReason, TrackingStrategy};
use armd::protocol::damiao;
use armd::rt_core::broker::{ClientId, DeliveryDecision, Reply, TransitionOp};
use armd::rt_core::executor::{resolve_startup_owner, ExecutorConfig, RtExecutorHandle, RtOwner};
use armd::rt_core::publish::PublishedModeProgress;
use armd::rt_core::requests::config::{capture_config_admission, run_executor_mit_hand_back};
use armd::rt_core::requests::lease::{
    prepare_torque, ConnectionHandle, LeaseOutcome, OwnerAuthPolicy, TorqueWsOutcome,
};
use armd::rt_core::sched::{self, RtReadiness};
use armd::rt_core::urgent::{UrgentStop, UrgentStopOutcome};
use armd::supervisor::{ArmError, ArmSupervisor, MitHandBackReason, OWNER_EXECUTOR};
use mit_support::{FakeBus, SW_VER};

const J4: usize = 3;
const PERIOD: Duration = Duration::from_millis(20);
const COMMAND_TIMEOUT: Duration = Duration::from_secs(3);
const TIMEOUT_COUNTS: u32 = 2000;

fn mit_profile() -> ArmConfig {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    let tracking = cfg.joint_tracking.as_mut().unwrap();
    tracking.enabled = true;
    let j4 = &mut tracking.joints[J4];
    j4.strategy = TrackingStrategy::Mit;
    j4.kp = 10.0;
    j4.kd = 0.3;
    j4.hold_kp = Some(12.0);
    j4.hold_kd = Some(0.4);
    j4.effort_limit_nm = 3.0;
    cfg
}

#[test]
fn mit_profile_uses_the_startup_owner_resolution_gate() {
    let profile = mit_profile();
    assert_eq!(mit::mit_joint_mask(&profile), 1 << J4);
    let auto = resolve_startup_owner(None, None, None, "rebot-dm", &profile).unwrap();
    // T7 changes this expectation when it removes the MIT eligibility gate.
    assert_eq!(auto.effective, RtOwner::Legacy);
    assert_eq!(auto.reason, OwnerReason::AutoFallbackMitProfile);
    let explicit =
        resolve_startup_owner(Some("executor"), None, None, "rebot-dm", &profile).unwrap_err();
    assert!(explicit.contains("MIT-configured profile"), "{explicit}");
}

async fn mount(initial_mit: bool, enabled: bool) -> (Arc<ArmSupervisor>, FakeBus) {
    let cfg = mit_profile();
    let limits: Vec<_> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|range| range.limits())
        .collect();
    let j4_limits = limits[J4];
    let qualification = MitQualificationFile {
        version: mit::QUALIFICATION_VERSION,
        joints: vec![MitJointQualification {
            profile_id: "rebot_b601dm".into(),
            joint: 4,
            joint_name: cfg.joint_names[J4].clone(),
            zero_fingerprint: mit::zero_fingerprint(0.0),
            motor_id: 4,
            reply_id: 0x14,
            esc_id: 4,
            mst_id: 0x14,
            sw_ver: SW_VER,
            pmax: j4_limits.p_max,
            vmax: j4_limits.v_max,
            tmax: j4_limits.t_max,
            timeout_raw: TIMEOUT_COUNTS,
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
            trace_id: "test".into(),
        }],
        invalidated: None,
    };
    let bus = FakeBus::new(&limits);
    bus.with(|state| {
        state.immediate_replies = true;
        state.poll_feeds_watchdog = false;
        for (idx, motor) in state.motors.iter_mut().enumerate() {
            let timeout = if idx == 6 { 0 } else { TIMEOUT_COUNTS };
            motor.set_reg_u32(damiao::RID_TIMEOUT, timeout);
            let mode = match idx {
                6 => damiao::CTRL_MODE_POS_FORCE,
                J4 if initial_mit => damiao::CTRL_MODE_MIT,
                _ => damiao::CTRL_MODE_POS_VEL,
            };
            motor.set_reg_u32(damiao::RID_CTRL_MODE, mode);
            motor.enabled = enabled;
        }
        state.push_all_feedback();
    });
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(&cfg).unwrap())
        .unwrap()
        .with_tx_budget(TxBudget {
            max_frames: 16,
            ..TxBudget::default()
        });
    driver.check_mapping_ranges();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.try_set_driver(Box::new(driver)).await.unwrap();
    sup.inner()
        .write()
        .await
        .set_calibration(Some(CalibrationFile {
            mit_qualification: serde_json::to_value(qualification).ok(),
            ..Default::default()
        }));
    (sup, bus)
}

fn mode_writes(bus: &FakeBus) -> usize {
    bus.tx_log()
        .iter()
        .filter(|frame| {
            frame.id == 0x7FF
                && frame.data[2] == damiao::REG_WRITE
                && frame.data[3] == damiao::RID_CTRL_MODE
        })
        .count()
}

fn readiness(memory_locked: bool) {
    sched::set_readiness(RtReadiness::from_sched(&ControlThreadSched {
        policy: "fifo".into(),
        priority: 45,
        realtime: true,
        requested_priority: Some(45),
        cpu: None,
        memory_locked: Some(memory_locked),
        memory_lock: Some(if memory_locked { "locked" } else { "failed" }.into()),
        errors: vec![],
    }));
}

async fn start(sup: &ArmSupervisor) -> RtExecutorHandle {
    sup.start_dispatcher().unwrap();
    let exec = sup
        .start_executor(ExecutorConfig::for_tests(PERIOD))
        .await
        .unwrap();
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    sup.fresh_snapshot(None).await.unwrap();
    exec
}

async fn command_enable(
    sup: &ArmSupervisor,
    conn: ConnectionHandle,
    generation: u64,
    request: u64,
) -> TorqueWsOutcome {
    let epoch = sup.get_observation().await.epoch_id;
    sup.torque_ws(
        conn,
        generation,
        Some(epoch),
        true,
        request,
        Ok(true),
        OwnerAuthPolicy::None,
        OperatorGrant::unenforced(),
        capture_config_admission(sup, conn.id(), generation, None),
    )
    .await
    .unwrap()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_startup_enable_requires_scheduler_and_fresh_admission_proof() {
    let (sup, bus) = mount(false, false).await;
    let exec = start(&sup).await;
    let conn = ConnectionHandle::from_ws_id(1).unwrap();
    exec.open_connection_sync(conn.id()).unwrap().unwrap();
    let _sink = exec
        .register_connection_reply_sink(
            ClientId(conn.id()),
            Arc::new(|_, _| DeliveryDecision::Delivered),
            Some(16),
        )
        .unwrap();
    let LeaseOutcome::Granted { generation, .. } =
        sup.acquire_lease_ws(conn, "MIT startup", 1).await.unwrap()
    else {
        panic!("startup lease was not granted");
    };

    readiness(false);
    bus.clear_log();
    let rejected = command_enable(&sup, conn, generation, 2).await;
    let TorqueWsOutcome::Rejected { error, .. } = rejected else {
        panic!("expected scheduling refusal, got {rejected:?}");
    };
    assert!(error.message.contains("MIT_UNQUALIFIED"), "{error:?}");
    assert!(error.message.contains("locked memory"), "{error:?}");
    assert!(!sup.get_observation().await.is_torqued);
    assert!(!bus
        .tx_log()
        .iter()
        .any(|frame| frame.data == damiao::CMD_ENABLE));
    assert_eq!(mode_writes(&bus), 0);

    readiness(true);
    let enable = command_enable(&sup, conn, generation, 3).await;
    assert!(
        matches!(
            enable,
            TorqueWsOutcome::Accepted {
                is_torqued: true,
                ..
            }
        ),
        "{enable:?}"
    );

    let deadline = Instant::now() + COMMAND_TIMEOUT;
    loop {
        let snapshot = sup.fresh_snapshot(None).await.unwrap();
        if snapshot.rt.owner.mode_switch.is_some_and(|mode| {
            mode.progress == PublishedModeProgress::Confirmed && mode.confirmed_mask == 1 << J4
        }) {
            break;
        }
        assert!(Instant::now() < deadline, "MIT activation did not confirm");
        tokio::time::sleep(PERIOD).await;
    }
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_MIT
    );

    // Complete the rearm handback, then exercise the next owner admission without the
    // qualification that the public route would normally perform for that request.
    run_executor_mit_hand_back(
        &sup,
        MitHandBackReason::Rearm,
        capture_config_admission(&sup, conn.id(), generation, None),
        Some((conn.to_holder_label(), generation)),
        OperatorRequirement::NotRequired,
        ClientId(conn.id()),
        COMMAND_TIMEOUT,
    )
    .await
    .unwrap();
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_POS_VEL
    );
    let enable_count = bus
        .tx_log()
        .iter()
        .filter(|frame| frame.data == damiao::CMD_ENABLE)
        .count();
    let snap = sup.fresh_snapshot(None).await.unwrap();
    let now = Instant::now();
    let replay = prepare_torque(
        &snap.owner,
        conn,
        generation,
        Some(snap.obs.epoch_id),
        true,
        4,
        sup.capture_admission_stamp(),
        now,
        now + COMMAND_TIMEOUT,
    )
    .unwrap();
    drop(snap);
    let reply = exec
        .submit_transition_async(
            replay.client,
            replay.client_seq,
            replay.authority,
            replay.deadline,
            TransitionOp::TorqueOn,
        )
        .await
        .unwrap();
    assert!(
        matches!(
            reply,
            Reply::Refused {
                code: "MIT_UNQUALIFIED",
                ..
            }
        ),
        "{reply:?}"
    );

    assert_eq!(
        bus.tx_log()
            .iter()
            .filter(|f| f.data == damiao::CMD_ENABLE)
            .count(),
        enable_count,
    );

    let rearm = command_enable(&sup, conn, generation, 5).await;
    assert!(
        matches!(
            rearm,
            TorqueWsOutcome::Accepted {
                is_torqued: true,
                ..
            }
        ),
        "{rearm:?}"
    );
    let stop_before = sup.stop_generation();
    let stop = sup
        .urgent_stop(UrgentStop {
            connection: conn.to_holder_label(),
            lease_generation: generation,
            epoch: Some(sup.get_observation().await.epoch_id),
            request_id: 6,
            request_id_valid: true,
            body_error: None,
        })
        .await
        .unwrap();
    assert!(
        matches!(
            stop,
            UrgentStopOutcome::Applied { stop_generation, is_torqued: true, .. }
                if stop_generation > stop_before
        ),
        "{stop:?}"
    );
    tokio::task::spawn_blocking(move || exec.emergency_disable_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_disabled_restart_preserves_mode_until_qualification() {
    let (sup, bus) = mount(true, false).await;
    let exec = start(&sup).await;
    assert!(!sup.get_observation().await.is_torqued);
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_MIT
    );
    assert!(!bus.with(|state| state.motors[J4].enabled));
    assert_eq!(mode_writes(&bus), 0);
    // Startup feedback is insufficient for a bare handback. The refusal must retain
    // the executor and leave the motor's physical mode untouched.
    let refused = sup.handback_to_legacy(COMMAND_TIMEOUT).await.unwrap_err();
    assert!(
        matches!(
            refused,
            ArmError::Rejected { ref code, .. } if code == "HANDBACK_REQUIRES_LIVE_RECEIVER"
        ),
        "{refused:?}"
    );
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_MIT
    );
    assert_eq!(mode_writes(&bus), 0);
    tokio::task::spawn_blocking(move || exec.stop_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mit_energized_restart_preserves_mode_with_current_startup_owner() {
    let (sup, bus) = mount(true, true).await;
    let exec = start(&sup).await;
    let observed = sup.get_observation().await;
    // T7 will classify this startup as energized SAFE-HOLD. Pin the current
    // physical/software discrepancy until startup readiness is wired there.
    assert!(!observed.is_torqued);
    assert_eq!(observed.safety_state, armd::safety::SafetyState::Idle);
    assert!(bus.with(|state| state.motors[J4].enabled));
    assert_eq!(
        bus.with(|state| state.motors[J4].ctrl_mode()),
        damiao::CTRL_MODE_MIT
    );
    assert_eq!(mode_writes(&bus), 0);
    tokio::task::spawn_blocking(move || exec.emergency_disable_and_join())
        .await
        .unwrap();
}
