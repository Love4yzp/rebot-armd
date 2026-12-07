use std::fs;
use std::net::SocketAddr;
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use futures_util::{SinkExt, StreamExt};
use tempfile::tempdir;
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;
use tokio_tungstenite::tungstenite::Message;

use armd::api::create_router_with_sandbox;
use armd::api::sandbox::SandboxState;
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::{ArmConfig, JointLimit, JointState};
use armd::motion::MotionError;
use armd::policy_runtime::{
    compute_policy_deadline, compute_release_digest, encode_rmlp_bytes,
    parse_policy_start_request, prepare_policy, spawn_policy_runner, validate_policy_fps,
    Activation, ActiveDeploymentContext, MlpLayerSpec, PolicyBackend, PolicyError, PolicyMode,
    PolicyRunStart, PolicySnapshot, PreparedPolicy, ReleaseGate, StrictPolicyContract,
    EMPTY_CALIBRATION_DIGEST, MAX_POLICY_FPS, MAX_POLICY_SECONDS, MIN_LIVE_POLICY_FPS,
};
use armd::{ArmError, ArmSupervisor, FaultReason, OperatorAuth, SafetyError, SafetyState};

fn make_6dof_config() -> ArmConfig {
    let mut cfg = ArmConfig::default();
    cfg.dof = 6;
    cfg.joint_names = (1..=6).map(|i| format!("j{i}")).collect();
    cfg.limits = (1..=6)
        .map(|i| JointLimit::new(format!("j{i}"), -2.0, 2.0, 2.0, 10.0))
        .collect();
    cfg.home_positions = vec![0.0; 6];
    cfg.lease_timeout_ms = 5_000;
    cfg
}

fn write_rmlp_pack(
    dir: &Path,
    joint_names: &[&str],
    unit_mode: &str,
    layers: &[MlpLayerSpec],
    extra_manifest: serde_json::Value,
) -> String {
    let rmlp = encode_rmlp_bytes(layers).unwrap();
    let mut manifest = serde_json::json!({
        "format": "rebot-onnx-policy/v1",
        "name": "test_policy",
        "unit_mode": unit_mode,
        "action_dim": joint_names.len(),
        "action_space": "joint_positions",
        "joint_names": joint_names,
        "model_file": "model.rmlp"
    });
    if let (Some(m_obj), Some(e_obj)) = (manifest.as_object_mut(), extra_manifest.as_object()) {
        for (k, v) in e_obj {
            m_obj.insert(k.clone(), v.clone());
        }
    }
    let pj_bytes = serde_json::to_vec_pretty(&manifest).unwrap();
    fs::write(dir.join("policy.json"), &pj_bytes).unwrap();
    fs::write(dir.join("model.rmlp"), &rmlp).unwrap();
    compute_release_digest(&pj_bytes, &rmlp, "model.rmlp")
}

/// Minimal dummy hardware driver (not mock, not sim) for real-arm gate tests.
struct DummyRealDriver {
    q: Vec<f32>,
    torqued: bool,
}

impl DummyRealDriver {
    fn new(dof: usize) -> Self {
        Self {
            q: vec![0.0; dof],
            torqued: false,
        }
    }
}

impl ArmDriver for DummyRealDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: false,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn enable_state(&self) -> EnableState {
        if self.torqued {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }
    fn is_feedback_valid(&self) -> bool {
        true
    }
    fn has_driver_fresh_position_api(&self) -> bool {
        true
    }
    fn fresh_joint_positions_into(&self, joints: &[usize], _max_age: Duration, out: &mut [f32]) -> bool {
        for (dst, &j) in out.iter_mut().zip(joints) {
            let Some(&p) = self.q.get(j) else { return false; };
            *dst = p;
        }
        true
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.extend(self.q.iter().map(|&p| JointState {
            position: p,
            velocity: 0.0,
            torque: 0.0,
            temperature: 30.0,
        }));
        Some(())
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::ZERO); self.q.len()]
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(self
            .q
            .iter()
            .map(|&p| JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            })
            .collect())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        for (i, t) in targets.iter().enumerate().take(self.q.len()) {
            self.q[i] = t.position;
        }
        Ok(())
    }
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.torqued = enabled;
        Ok(())
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }
    fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> {
        Some(self)
    }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> {
        Some(self)
    }
}

impl armd::driver::rt_contract::RtDriverExt for DummyRealDriver {
    fn startup_probe(
        &mut self,
        _deadline: Instant,
        axes: &mut [armd::driver::rt_contract::AxisProbe],
    ) -> armd::driver::rt_contract::ProbeReport {
        use armd::driver::rt_contract::*;
        axes.fill(AxisProbe::Answered {
            torque: if self.torqued { TorqueReg::On } else { TorqueReg::Off },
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
        let n = self.q.len().min(out.len());
        let state = if self.torqued { TorqueReg::On } else { TorqueReg::Off };
        out[..n].fill(TorqueEvidence {
            state,
            request_seq: 1,
            last_torque_tx_seq: 1,
            at: Some(Instant::now()),
            reads: 1,
        });
        n
    }
    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<armd::driver::rt_contract::StopOutput, ArmDriverError> {
        let mask = (1u64 << hold.len()) - 1;
        Ok(armd::driver::rt_contract::StopOutput::Sent { mask })
    }
}

#[tokio::test]
async fn shadow_mode_runs_and_never_mutates_servo_target() {
    let dir = tempdir().unwrap();
    // Constant bias output [0.12, -0.05, 0.08, 0.0, -0.10, 0.04] with zero weights.
    let expected = [0.12f32, -0.05, 0.08, 0.0, -0.10, 0.04];
    let layers = vec![MlpLayerSpec::new(
        6,
        6,
        Activation::None,
        vec![0.0; 36],
        expected.to_vec(),
    )];
    let digest = write_rmlp_pack(
        dir.path(),
        &["j1", "j2", "j3", "j4", "j5", "j6"],
        "rad",
        &layers,
        serde_json::json!({}),
    );

    let cfg = make_6dof_config();
    let prepared = prepare_policy(dir.path(), &cfg).unwrap();
    assert_eq!(prepared.artifact_digest(), digest);
    assert_eq!(prepared.backend_name(), "mlp");

    let sup = Arc::new(ArmSupervisor::new(cfg));
    // Intentionally leave untorqued (Idle) to confirm Shadow works without torque!
    let gen = sup.acquire_lease("conn-shadow").await.unwrap();
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-shadow".into(),
                lease_generation: gen,
                policy_id: "shadow_p".into(),
                artifact_digest: prepared.artifact_digest().to_string(),
                backend: prepared.backend_name().to_string(),
                mode: PolicyMode::Shadow,
                sim_only: false,
                max_first_step_rad: prepared.contract().max_first_step_rad,
                max_step_rad: prepared.contract().max_step_rad,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap()
    };

    let runner = spawn_policy_runner(
        sup.clone(),
        action_id,
        prepared,
        25.0,
        compute_policy_deadline(Some(0.25)).unwrap(),
        None,
        None,
    );
    for _ in 0..8 {
        tokio::time::sleep(Duration::from_millis(20)).await;
        sup.tick(0.02).await;
    }
    let _ = runner.await;

    let obs = sup.get_observation().await;
    let p = obs.policy.expect("policy observation must be populated");
    assert!(!p.active);
    assert_eq!(p.action_id, action_id);
    assert_eq!(p.artifact_digest, digest);
    assert_eq!(p.backend, "mlp");
    assert_eq!(p.mode, "shadow");
    assert!(p.steps > 0, "expected shadow steps > 0");
    assert_eq!(p.stop_reason.as_deref(), Some("MAX_SECONDS"));
    let shadow_tgt = p.last_shadow_target.expect("last_shadow_target present");
    for i in 0..6 {
        assert!(
            (shadow_tgt[i] - expected[i]).abs() < 1e-6,
            "shadow_tgt[{i}]={} vs {}",
            shadow_tgt[i],
            expected[i]
        );
        assert_eq!(obs.positions[i], 0.0, "shadow must not move joint {i}");
        assert_eq!(obs.commanded_positions[i], 0.0);
    }
    assert!(sup.inner().read().await.servo_target.is_none());
}

#[tokio::test]
async fn live_mode_moves_mock_arm_and_enforces_first_step_jump_limit() {
    // Part A: small target within max_first_step_rad moves mock arm.
    let dir_ok = tempdir().unwrap();
    let target_ok = [0.15f32, -0.10, 0.05, 0.0, 0.0, 0.0];
    let layers_ok = vec![MlpLayerSpec::new(
        6,
        6,
        Activation::None,
        vec![0.0; 36],
        target_ok.to_vec(),
    )];
    write_rmlp_pack(
        dir_ok.path(),
        &["j1", "j2", "j3", "j4", "j5", "j6"],
        "rad",
        &layers_ok,
        serde_json::json!({}),
    );

    let cfg = make_6dof_config();
    let prepared_ok = prepare_policy(dir_ok.path(), &cfg).unwrap();
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let gen = sup.acquire_lease("conn-live").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-live".into(),
                lease_generation: gen,
                policy_id: "live_ok".into(),
                artifact_digest: prepared_ok.artifact_digest().to_string(),
                backend: prepared_ok.backend_name().to_string(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: prepared_ok.contract().max_first_step_rad,
                max_step_rad: prepared_ok.contract().max_step_rad,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap()
    };

    let runner = spawn_policy_runner(
        sup.clone(),
        action_id,
        prepared_ok,
        25.0,
        compute_policy_deadline(Some(0.35)).unwrap(),
        None,
        None,
    );
    for _ in 0..20 {
        tokio::time::sleep(Duration::from_millis(20)).await;
        sup.tick(0.02).await;
    }
    let _ = runner.await;

    let obs = sup.get_observation().await;
    assert!(obs.positions[0] > 0.05, "expected j1 to move toward 0.15, got {}", obs.positions[0]);
    assert!(obs.positions[1] < -0.03, "expected j2 to move toward -0.10, got {}", obs.positions[1]);
    let p = obs.policy.unwrap();
    assert!(p.steps > 0);
    assert_eq!(p.stop_reason.as_deref(), Some("MAX_SECONDS"));

    // Part B: large first-step jump (> default 0.25 rad) rejected without mutating servo_target.
    let dir_jump = tempdir().unwrap();
    let layers_jump = vec![MlpLayerSpec::new(
        6,
        6,
        Activation::None,
        vec![0.0; 36],
        vec![0.60, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    write_rmlp_pack(
        dir_jump.path(),
        &["j1", "j2", "j3", "j4", "j5", "j6"],
        "rad",
        &layers_jump,
        serde_json::json!({}),
    );
    let prepared_jump = prepare_policy(dir_jump.path(), &cfg).unwrap();
    let sup2 = Arc::new(ArmSupervisor::new(cfg.clone()));
    let gen2 = sup2.acquire_lease("conn-jump").await.unwrap();
    sup2.enable_torque(sup2.capture_admission_stamp()).await.unwrap();
    sup2.tick(0.02).await;
    let epoch2 = sup2.get_observation().await.epoch_id;

    let jump_action = {
        let mut inner = sup2.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch2,
                connection_id: "conn-jump".into(),
                lease_generation: gen2,
                policy_id: "live_jump".into(),
                artifact_digest: prepared_jump.artifact_digest().to_string(),
                backend: prepared_jump.backend_name().to_string(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: prepared_jump.contract().max_first_step_rad,
                max_step_rad: prepared_jump.contract().max_step_rad,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap()
    };

    let runner2 = spawn_policy_runner(
        sup2.clone(),
        jump_action,
        prepared_jump,
        25.0,
        compute_policy_deadline(Some(0.5)).unwrap(),
        None,
        None,
    );
    let _ = runner2.await;

    let obs2 = sup2.get_observation().await;
    assert_eq!(obs2.positions[0], 0.0, "jump-rejected policy must not move arm");
    assert!(sup2.inner().read().await.servo_target.is_none());
    let p2 = obs2.policy.unwrap();
    assert!(!p2.active);
    assert_eq!(p2.stop_reason.as_deref(), Some("JUMP_LIMIT"));

    // Part C: tighter contract.max_first_step_rad (0.05) and max_step_rad (0.04) enforced.
    let mut inner = sup2.inner().write().await;
    let id_c = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
            epoch_id: epoch2,
            connection_id: "conn-jump".into(),
            lease_generation: gen2,
            policy_id: "step_cap".into(),
            artifact_digest: "abc".into(),
            backend: "mlp".into(),
            mode: PolicyMode::Live,
            sim_only: false,
            max_first_step_rad: Some(0.10),
            max_step_rad: Some(0.04),
            tag: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
        })) } }
        .unwrap();
    inner.policy_step(id_c, vec![0.05, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0)).unwrap();
    // Second step jumps 0.05 -> 0.12 (delta 0.07 > 0.04): must terminate and clear servo_target!
    let err = inner
        .policy_step(id_c, vec![0.12, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0))
        .unwrap_err();
    assert!(
        matches!(err, ArmError::Rejected { ref code, .. } if code == "STEP_LIMIT"),
        "expected STEP_LIMIT, got {err:?}"
    );
    assert!(inner.servo_target.is_none());
    assert_eq!(
        inner.policy_observation().unwrap().stop_reason.as_deref(),
        Some("STEP_LIMIT")
    );
}

#[tokio::test]
async fn late_frame_after_stop_estop_preempt_and_blocked_hold_is_rejected() {
    let cfg = make_6dof_config();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let gen1 = sup.acquire_lease("conn-1").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch1 = sup.get_observation().await.epoch_id;

    // 1. After stop + newer jog action started: late policy_step must fail and NOT clear newer action or mutate servo_target.
    let id1 = {
        let mut inner = sup.inner().write().await;
        let id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch1,
                connection_id: "conn-1".into(),
                lease_generation: gen1,
                policy_id: "p1".into(),
                artifact_digest: "d1".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap();
        assert!(inner.stop_policy_run(Some(id), "STOPPED"));
        // Start a newer jog action.
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog_action(__a, vec![0.1, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0.5), Some(epoch1), "joint_move")) } }
            .unwrap();
        let active_traj_before = inner.active_trajectory.is_some();
        assert!(active_traj_before);
        let err = inner
            .policy_step(id, vec![0.05, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0))
            .unwrap_err();
        assert!(matches!(err, ArmError::Rejected { ref code, .. } if code == "POLICY_NOT_ACTIVE"));
        assert!(inner.servo_target.is_none(), "late frame must not set servo_target");
        assert!(inner.active_trajectory.is_some(), "late frame must not clear newer action");
        assert!(inner.last_action.as_ref().unwrap().is_running());
        inner.stop_motion();
        id
    };
    let _ = id1;
    sup.tick(0.02).await;

    // 2. After lease preemption: late policy_step rejected, stop_reason = LEASE_LOST, servo_target untouched.
    let id2 = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch1,
                connection_id: "conn-1".into(),
                lease_generation: gen1,
                policy_id: "p2".into(),
                artifact_digest: "d2".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap()
    };
    let (_gen2, _) = sup.preempt_lease("conn-2", "other").await.unwrap();
    {
        let mut inner = sup.inner().write().await;
        assert_eq!(
            inner.policy_observation().unwrap().stop_reason.as_deref(),
            Some("LEASE_LOST")
        );
        let err = inner
            .policy_step(id2, vec![0.02, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0))
            .unwrap_err();
        assert!(matches!(err, ArmError::Rejected { ref code, .. } if code == "POLICY_NOT_ACTIVE"));
        assert!(inner.servo_target.is_none());
    }

    // Re-settle handover & re-arm for step 3 (blocked hold) and step 4 (e-stop).
    {
        let mut inner = sup.inner().write().await;
        inner.handover_settling_since = None;
    }
    let gen3 = sup.acquire_lease("conn-2").await.unwrap();
    let epoch3 = sup.get_observation().await.epoch_id;

    // 3. After servo_blocked_hold: policy_step MUST NOT clear servo_blocked_hold and must reject with BLOCKED_HOLD.
    let id3 = {
        let mut inner = sup.inner().write().await;
        let id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch3,
                connection_id: "conn-2".into(),
                lease_generation: gen3,
                policy_id: "p3".into(),
                artifact_digest: "d3".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap();
        inner.servo_blocked_hold = true;
        let err = inner
            .policy_step(id, vec![0.02, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0))
            .unwrap_err();
        assert!(matches!(err, ArmError::Rejected { ref code, .. } if code == "BLOCKED_HOLD"));
        assert!(inner.servo_blocked_hold, "policy_step must NEVER clear servo_blocked_hold");
        assert!(inner.servo_target.is_none());
        assert_eq!(
            inner.policy_observation().unwrap().stop_reason.as_deref(),
            Some("BLOCKED_HOLD")
        );
        // Second late frame after blocked_hold
        let err2 = inner
            .policy_step(id, vec![0.03, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0))
            .unwrap_err();
        assert!(matches!(err2, ArmError::Rejected { ref code, .. } if code == "POLICY_NOT_ACTIVE"));
        assert!(inner.servo_blocked_hold);
        inner.servo_blocked_hold = false;
        id
    };
    let _ = id3;

    // 4. After e_stop: policy_step rejected, stop_reason = ESTOP, servo_target None.
    let id4 = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch3,
                connection_id: "conn-2".into(),
                lease_generation: gen3,
                policy_id: "p4".into(),
                artifact_digest: "d4".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap()
    };
    let (state, _epoch_after) = sup.trigger_e_stop().await;
    assert_eq!(state, SafetyState::EStop);
    {
        let mut inner = sup.inner().write().await;
        assert_eq!(
            inner.policy_observation().unwrap().stop_reason.as_deref(),
            Some("ESTOP")
        );
        let err = inner
            .policy_step(id4, vec![0.01, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0))
            .unwrap_err();
        assert!(matches!(err, ArmError::Rejected { ref code, .. } if code == "POLICY_NOT_ACTIVE"));
        assert!(inner.servo_target.is_none());
    }
}

#[tokio::test]
async fn policy_frames_do_not_renew_external_lease_watchdog() {
    let mut cfg = make_6dof_config();
    cfg.lease_timeout_ms = 120; // short watchdog timeout
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let gen = sup.acquire_lease("conn-wd").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let action_id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
                epoch_id: epoch,
                connection_id: "conn-wd".into(),
                lease_generation: gen,
                policy_id: "wd_policy".into(),
                artifact_digest: "dw".into(),
                backend: "mlp".into(),
                mode: PolicyMode::Live,
                sim_only: false,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })) } }
            .unwrap()
    };

    // Keep feeding policy_step without calling heartbeat() past lease_timeout_ms (120 ms).
    let mut saw_step = false;
    let mut terminated = false;
    for k in 0..12 {
        tokio::time::sleep(Duration::from_millis(20)).await;
        {
            let mut inner = sup.inner().write().await;
            let res = inner.policy_step(
                action_id,
                vec![0.01 * ((k + 1).min(5) as f32), 0.0, 0.0, 0.0, 0.0, 0.0],
                Some(0),
            );
            if res.is_ok() {
                saw_step = true;
            } else {
                terminated = true;
            }
        }
        let obs = sup.tick(0.02).await;
        if matches!(obs.safety_state, SafetyState::Fault(FaultReason::WatchdogTimeout)) {
            terminated = true;
            break;
        }
    }

    assert!(saw_step, "first steps before lease timeout should succeed");
    assert!(terminated, "watchdog must fire even while policy_step runs");
    let obs = sup.get_observation().await;
    assert_eq!(
        obs.safety_state,
        SafetyState::Fault(FaultReason::WatchdogTimeout)
    );
    let p = obs.policy.unwrap();
    assert!(!p.active);
    assert!(
        matches!(p.stop_reason.as_deref(), Some("WATCHDOG_TIMEOUT" | "LEASE_LOST")),
        "unexpected stop_reason: {:?}",
        p.stop_reason
    );
    assert!(sup.inner().read().await.servo_target.is_none());
}

#[tokio::test]
async fn real_driver_rejects_live_mode_but_allows_shadow() {
    let cfg = make_6dof_config();
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(DummyRealDriver::new(6))));
    sup.set_follower("rebot-rs").await;

    let schema = sup.get_schema().await;
    let pr = schema.capabilities.policy_runtime.expect("policy_runtime capability present");
    assert!(pr.backends.contains(&"mlp".to_string()));
    assert_eq!(
        pr.inputs,
        vec![
            "proprioception".to_string(),
            "detector_top1_box_norm_v1".to_string()
        ]
    );
    assert_eq!(
        pr.modes,
        vec!["shadow".to_string(), "live_gated".to_string()],
        "real driver must advertise shadow and live_gated"
    );

    let gen = sup.acquire_lease("conn-real").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let mut inner = sup.inner().write().await;
    let live_err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
            epoch_id: epoch,
            connection_id: "conn-real".into(),
            lease_generation: gen,
            policy_id: "p_real".into(),
            artifact_digest: "dr".into(),
            backend: "mlp".into(),
            mode: PolicyMode::Live,
            sim_only: false,
            max_first_step_rad: None,
            max_step_rad: None,
            tag: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
        })) } }
        .unwrap_err();
    assert!(
        matches!(live_err, ArmError::Rejected { status: 403, ref code, .. } if code == "OPERATOR_CONFIRMATION_REQUIRED"),
        "expected OPERATOR_CONFIRMATION_REQUIRED, got {live_err:?}"
    );

    let shadow_id = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
            epoch_id: epoch,
            connection_id: "conn-real".into(),
            lease_generation: gen,
            policy_id: "p_real".into(),
            artifact_digest: "dr".into(),
            backend: "mlp".into(),
            mode: PolicyMode::Shadow,
            sim_only: false,
            max_first_step_rad: None,
            max_step_rad: None,
            tag: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
        })) } }
        .unwrap();
    inner
        .policy_step(shadow_id, vec![0.1, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0))
        .unwrap();
    assert!(inner.servo_target.is_none());
}

#[tokio::test]
async fn mutual_exclusion_between_policy_and_other_motions() {
    let cfg = make_6dof_config();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let gen = sup.acquire_lease("conn-mx").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let mut inner = sup.inner().write().await;
    let pid = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
            epoch_id: epoch,
            connection_id: "conn-mx".into(),
            lease_generation: gen,
            policy_id: "mx".into(),
            artifact_digest: "dmx".into(),
            backend: "mlp".into(),
            mode: PolicyMode::Shadow,
            sim_only: false,
            max_first_step_rad: None,
            max_step_rad: None,
            tag: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
        })) } }
        .unwrap();

    // servo, jog, second policy must all fail with MotionBusy.
    assert_eq!(
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, vec![0.0; 6], epoch)) } }.unwrap_err(),
        SafetyError::MotionBusy
    );
    let jog_err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, vec![0.1, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0.5), Some(epoch))) } }
        .unwrap_err();
    assert!(matches!(jog_err, ArmError::Motion(_)), "{jog_err:?}");

    let second_err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
            epoch_id: epoch,
            connection_id: "conn-mx".into(),
            lease_generation: gen,
            policy_id: "mx2".into(),
            artifact_digest: "dmx2".into(),
            backend: "mlp".into(),
            mode: PolicyMode::Shadow,
            sim_only: false,
            max_first_step_rad: None,
            max_step_rad: None,
            tag: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
        })) } }
        .unwrap_err();
    assert!(
        matches!(second_err, ArmError::Safety(SafetyError::MotionBusy)),
        "{second_err:?}"
    );

    assert!(inner.stop_policy_run(Some(pid), "STOPPED"));

    // Start a jog trajectory, then verify begin_policy_run returns MotionBusy.
    { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog(__a, vec![0.1, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0.5), Some(epoch))) } }
        .unwrap();
    let busy_err = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
            epoch_id: epoch,
            connection_id: "conn-mx".into(),
            lease_generation: gen,
            policy_id: "mx3".into(),
            artifact_digest: "dmx3".into(),
            backend: "mlp".into(),
            mode: PolicyMode::Shadow,
            sim_only: false,
            max_first_step_rad: None,
            max_step_rad: None,
            tag: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
        })) } }
        .unwrap_err();
    assert!(
        matches!(busy_err, ArmError::Safety(SafetyError::MotionBusy)),
        "{busy_err:?}"
    );
}

#[tokio::test]
async fn ws_policy_start_and_stop_end_to_end() {
    let sandbox_dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    let sup = Arc::new(ArmSupervisor::new(make_6dof_config()));
    let _exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(20),
        ))
        .await
        .unwrap();
    let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox);

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr: SocketAddr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    // Upload an RMLP policy pack over HTTP.
    let client = reqwest::Client::new();
    upload_rmlp_pack(
        &client,
        addr,
        "ws_demo_policy",
        vec![0.10, -0.05, 0.0, 0.0, 0.0, 0.0],
        serde_json::json!({}),
    )
    .await;

    // Check schema capabilities.
    let schema: serde_json::Value = client
        .get(format!("http://{addr}/api/v1/observation/schema"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(
        schema["capabilities"]["policy_runtime"]["inputs"],
        serde_json::json!(["proprioception", "detector_top1_box_norm_v1"])
    );
    assert_eq!(
        schema["capabilities"]["policy_runtime"]["features"],
        serde_json::json!(["speed_gate", "policy_stats", "policy_delete"])
    );
    assert!(schema["capabilities"]["policy_runtime"]["modes"]
        .as_array()
        .unwrap()
        .iter()
        .any(|v| v == "live_sim"));

    // Connect WS, acquire lease, enable torque, start policy, observe steps, stop policy.
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        serde_json::json!({"type": "acquire_lease", "client_id": "ws_test"})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen = loop {
        let msg: serde_json::Value =
            serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if msg["type"] == "lease_granted" {
            break msg["generation"].as_u64().unwrap();
        }
    };

    async fn send_cmd(
        ws: &mut tokio_tungstenite::WebSocketStream<
            tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
        >,
        req_id: u64,
        gen: u64,
        epoch: u64,
        path: &str,
        body: serde_json::Value,
    ) -> serde_json::Value {
        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": req_id,
                "generation": gen,
                "epoch_id": epoch,
                "path": path,
                "body": body,
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
                if v["type"] == "command_ack" || v["type"] == "command_reject" {
                    return v;
                }
            }
        })
        .await
        .unwrap()
    }

    let ack_torque = send_cmd(
        &mut ws,
        1,
        gen,
        1,
        "/api/v1/torque",
        serde_json::json!({"enable": true}),
    )
    .await;
    assert_eq!(ack_torque["type"], "command_ack");

    let ack_start = send_cmd(
        &mut ws,
        2,
        gen,
        1,
        "/api/v1/action/policy/start",
        serde_json::json!({"policy_id": "ws_demo_policy", "mode": "live", "fps": 25.0, "max_seconds": 3.0}),
    )
    .await;
    assert_eq!(ack_start["type"], "command_ack", "{ack_start}");
    assert_eq!(ack_start["policy_id"], "ws_demo_policy");
    assert_eq!(ack_start["backend"], "mlp");
    assert_eq!(ack_start["mode"], "live");
    assert!(ack_start["action_id"].as_u64().is_some());
    assert!(!ack_start["artifact_digest"].as_str().unwrap().is_empty());

    // Wait until observation shows steps > 0 and j1 moved.
    let mut moved = false;
    for _ in 0..30 {
        tokio::time::sleep(Duration::from_millis(30)).await;
        let obs: serde_json::Value = client
            .get(format!("http://{addr}/api/v1/observation"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        if obs["policy"]["steps"].as_u64().unwrap_or(0) > 0
            && obs["positions"][0].as_f64().unwrap_or(0.0) > 0.02
        {
            moved = true;
            break;
        }
    }
    assert!(moved, "arm did not move during live WS policy run");

    let ack_stop = send_cmd(
        &mut ws,
        3,
        gen,
        1,
        "/api/v1/action/policy/stop",
        serde_json::json!({}),
    )
    .await;
    assert_eq!(ack_stop["type"], "command_ack", "{ack_stop}");
    assert_eq!(ack_stop["stopped"], true);

    let obs_after = sup.get_observation().await;
    let p_after = obs_after.policy.unwrap();
    assert!(!p_after.active);
    assert_eq!(p_after.stop_reason.as_deref(), Some("STOPPED"));
}

#[tokio::test]
async fn blocked_hold_during_tick_terminates_live_policy_and_is_not_cleared() {
    struct PinnedDriver {
        q: Vec<f32>,
        torqued: bool,
    }
    impl ArmDriver for PinnedDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: false,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState {
            if self.torqued { EnableState::Enabled } else { EnableState::Disabled }
        }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); 6] }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(self.q.iter().map(|&p| JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 }).collect())
        }
        fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            // Joint 0 stays pinned at 0.0 (does not move when commanded), triggering blocked hold.
            Ok(())
        }
        fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
            self.torqued = enabled;
            Ok(())
        }
    }

    let mut cfg = make_6dof_config();
    cfg.following_error.persistence_ms = 60;
    cfg.servo_max_lead_rad = 0.05;
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(PinnedDriver { q: vec![0.0; 6], torqued: false })));
    sup.set_follower("sim").await;
    let gen = sup.acquire_lease("conn-bh").await.unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    sup.tick(0.02).await;
    let epoch = sup.get_observation().await.epoch_id;

    let id = {
        let mut inner = sup.inner().write().await;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_policy_run(__a, PolicyRunStart {
            epoch_id: epoch,
            connection_id: "conn-bh".into(),
            lease_generation: gen,
            policy_id: "bh".into(),
            artifact_digest: "dbh".into(),
            backend: "mlp".into(),
            mode: PolicyMode::Live,
            sim_only: false,
            max_first_step_rad: None,
            max_step_rad: None,
            tag: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
        })) } }.unwrap()
    };

    let mut terminated_during_tick = false;
    for _ in 0..20 {
        {
            let mut inner = sup.inner().write().await;
            if inner.policy_step(id, vec![0.20, 0.0, 0.0, 0.0, 0.0, 0.0], Some(0)).is_err() {
                terminated_during_tick = true;
                break;
            }
        }
        tokio::time::sleep(Duration::from_millis(15)).await;
        sup.tick(0.02).await;
        let inner = sup.inner().read().await;
        if inner.servo_blocked_hold && !inner.policy_run_active() {
            terminated_during_tick = true;
            break;
        }
    }
    assert!(terminated_during_tick, "tick() must enter blocked hold and terminate live policy");
    let inner = sup.inner().read().await;
    assert!(inner.servo_blocked_hold, "servo_blocked_hold must stay true");
    assert!(inner.servo_target.is_none());
    assert_eq!(inner.policy_observation().unwrap().stop_reason.as_deref(), Some("BLOCKED_HOLD"));
}

#[tokio::test]
async fn shadow_mode_with_so101_norm_and_permuted_joints_matches_exact_math() {
    let dir = tempdir().unwrap();
    // Identity MLP on permuted joints ["j3", "j1", "j2", "j4", "j5", "j6"] with normalization + so101_norm.
    let w = (0..36).map(|i| if i % 7 == 0 { 1.0 } else { 0.0 }).collect();
    let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, w, vec![0.0; 6])];
    write_rmlp_pack(
        dir.path(),
        &["j3", "j1", "j2", "j4", "j5", "j6"],
        "so101_norm",
        &layers,
        serde_json::json!({
            "normalization": {
                "state_mean": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "state_std": [100.0, 100.0, 100.0, 100.0, 100.0, 100.0],
                "action_mean": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "action_std": [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]
            }
        }),
    );
    let cfg = make_6dof_config();
    let mut prepared = prepare_policy(dir.path(), &cfg).unwrap();
    let measured = [0.5f32, -1.0, 0.25, 0.0, 1.5, -0.5];
    let out = prepared.step_infer(&measured).unwrap();
    for i in 0..6 {
        assert!((out[i] - measured[i]).abs() < 1e-4, "out[{i}]={} vs {}", out[i], measured[i]);
    }
}

fn b64_encode(bytes: &[u8]) -> String {
    const B64: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut b64 = String::new();
    for chunk in bytes.chunks(3) {
        let b0 = chunk[0] as usize;
        let b1 = if chunk.len() > 1 { chunk[1] as usize } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as usize } else { 0 };
        b64.push(B64[b0 >> 2] as char);
        b64.push(B64[((b0 & 3) << 4) | (b1 >> 4)] as char);
        b64.push(if chunk.len() > 1 { B64[((b1 & 0xF) << 2) | (b2 >> 6)] as char } else { '=' });
        b64.push(if chunk.len() > 2 { B64[b2 & 0x3F] as char } else { '=' });
    }
    b64
}

async fn upload_rmlp_pack(
    client: &reqwest::Client,
    addr: SocketAddr,
    policy_id: &str,
    bias: Vec<f32>,
    extra: serde_json::Value,
) {
    let layers = vec![MlpLayerSpec::new(6, 6, Activation::None, vec![0.0; 36], bias)];
    let rmlp_bytes = encode_rmlp_bytes(&layers).unwrap();
    let mut policy_json = serde_json::json!({
        "format": "rebot-onnx-policy/v1",
        "id": policy_id,
        "name": policy_id,
        "unit_mode": "rad",
        "action_dim": 6,
        "action_space": "joint_positions",
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
        "inputs": {"state": {"shape": [1, 6], "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"]}},
        "outputs": {"action": {"shape": [1, 6], "space": "joint_positions"}},
        "model_file": "model.rmlp"
    });
    if let (Some(m_obj), Some(e_obj)) = (policy_json.as_object_mut(), extra.as_object()) {
        for (k, v) in e_obj {
            m_obj.insert(k.clone(), v.clone());
        }
    }
    for attempt in 0..50 {
        let resp = client
            .post(format!("http://{addr}/api/v1/sandbox/policies"))
            .json(&serde_json::json!({
                "id": policy_id,
                "policy_json": policy_json,
                "files": {
                    "model.rmlp": format!("base64:{}", b64_encode(&rmlp_bytes)),
                }
            }))
            .send()
            .await
            .unwrap();
        if resp.status() == reqwest::StatusCode::TOO_MANY_REQUESTS && attempt < 49 {
            tokio::time::sleep(Duration::from_millis(15)).await;
            continue;
        }
        assert_eq!(resp.status(), reqwest::StatusCode::OK);
        return;
    }
}

#[tokio::test]
async fn max_seconds_validation_and_deadline_reject_invalid_values_without_panic() {
    // 1. Direct helper checks (including NaN / Inf / 1e20 / <= 0 / > MAX_POLICY_SECONDS).
    for bad in [1e20_f64, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0, 0.0, MAX_POLICY_SECONDS + 1.0] {
        let err = compute_policy_deadline(Some(bad)).unwrap_err();
        assert!(
            matches!(err, MotionError::InvalidCommand(_)),
            "expected InvalidCommand for {bad:?}, got {err:?}"
        );
    }
    assert!(compute_policy_deadline(None).unwrap().is_none());
    assert!(compute_policy_deadline(Some(MAX_POLICY_SECONDS)).unwrap().is_some());

    // 2. parse_policy_start_request rejects extreme and invalid max_seconds without panicking.
    for bad in [
        serde_json::json!(1e20),
        serde_json::json!(-1.0),
        serde_json::json!(0.0),
        serde_json::json!(MAX_POLICY_SECONDS + 0.1),
        serde_json::json!("NaN"),
    ] {
        let body = serde_json::json!({
            "policy_id": "p_bad_max",
            "mode": "shadow",
            "max_seconds": bad,
        });
        let err = parse_policy_start_request(&body).unwrap_err();
        assert!(matches!(err, MotionError::InvalidCommand(_)), "{err:?}");
    }

    // 3. WS /api/v1/action/policy/start rejects invalid max_seconds without installing a PolicyRun.
    let sandbox_dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    let sup = Arc::new(ArmSupervisor::new(make_6dof_config()));
    let _exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(20),
        ))
        .await
        .unwrap();
    let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr: SocketAddr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });
    let client = reqwest::Client::new();
    upload_rmlp_pack(&client, addr, "p_max", vec![0.0; 6], serde_json::json!({})).await;

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        serde_json::json!({"type": "acquire_lease", "client_id": "max_sec_ws"})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen = loop {
        let msg: serde_json::Value =
            serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if msg["type"] == "lease_granted" {
            break msg["generation"].as_u64().unwrap();
        }
    };

    for (idx, bad_secs) in [serde_json::json!(1e20), serde_json::json!(-1.0), serde_json::json!(0.0)]
        .into_iter()
        .enumerate()
    {
        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": (idx + 1) as u64,
                "generation": gen,
                "epoch_id": 1,
                "path": "/api/v1/action/policy/start",
                "body": {"policy_id": "p_max", "mode": "shadow", "max_seconds": bad_secs},
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        let reply = tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
                if v["type"] == "command_ack" || v["type"] == "command_reject" {
                    return v;
                }
            }
        })
        .await
        .unwrap();
        assert_eq!(reply["type"], "command_reject", "{reply}");
        assert_eq!(reply["code"], "INVALID_COMMAND", "{reply}");
        assert!(sup.get_observation().await.policy.is_none());
    }
}

#[tokio::test]
async fn live_mode_rejects_low_fps_and_shadow_accepts_1hz() {
    assert_eq!(MIN_LIVE_POLICY_FPS, 10.0);

    // Direct parser and validator assertions.
    for low in [1.0_f64, 5.0, 9.9] {
        let body = serde_json::json!({"policy_id": "p1", "mode": "live", "fps": low});
        let err = parse_policy_start_request(&body).unwrap_err();
        assert!(matches!(err, MotionError::InvalidCommand(_)), "live fps={low}: {err:?}");
        assert!(matches!(validate_policy_fps(PolicyMode::Live, low), Err(MotionError::InvalidCommand(_))));
    }
    let high_err = validate_policy_fps(PolicyMode::Live, MAX_POLICY_FPS + 1.0).unwrap_err();
    assert!(matches!(high_err, MotionError::InvalidCommand(_)));

    let live_ok = parse_policy_start_request(&serde_json::json!({"policy_id": "p1", "mode": "live", "fps": 20.0})).unwrap();
    assert_eq!(live_ok.fps, Some(20.0));
    let shadow_1hz = parse_policy_start_request(&serde_json::json!({"policy_id": "p1", "mode": "shadow", "fps": 1.0})).unwrap();
    assert_eq!(shadow_1hz.fps, Some(1.0));
    assert!(matches!(validate_policy_fps(PolicyMode::Shadow, 0.5), Err(MotionError::InvalidCommand(_))));

    // WS end-to-end: contract.fps = 5.0 is rejected in Live mode when request omits fps,
    // accepted in Shadow mode; explicit fps = 1.0/5.0 in Live is rejected, fps = 20.0 accepted.
    let sandbox_dir = tempdir().unwrap();
    let sandbox = Arc::new(SandboxState::new(sandbox_dir.path().to_path_buf()));
    let sup = Arc::new(ArmSupervisor::new(make_6dof_config()));
    let _exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
            Duration::from_millis(20),
        ))
        .await
        .unwrap();
    let router = create_router_with_sandbox(sup.clone(), OperatorAuth::disabled(), sandbox);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr: SocketAddr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });
    let client = reqwest::Client::new();
    upload_rmlp_pack(&client, addr, "p_fps_5", vec![0.0; 6], serde_json::json!({"fps": 5.0})).await;

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    ws.send(Message::Text(
        serde_json::json!({"type": "acquire_lease", "client_id": "fps_ws"})
            .to_string()
            .into(),
    ))
    .await
    .unwrap();
    let gen = loop {
        let msg: serde_json::Value =
            serde_json::from_str(&ws.next().await.unwrap().unwrap().into_text().unwrap()).unwrap();
        if msg["type"] == "lease_granted" {
            break msg["generation"].as_u64().unwrap();
        }
    };

    async fn send_ws_cmd(
        ws: &mut tokio_tungstenite::WebSocketStream<
            tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
        >,
        req_id: u64,
        gen: u64,
        path: &str,
        body: serde_json::Value,
    ) -> serde_json::Value {
        ws.send(Message::Text(
            serde_json::json!({
                "type": "command",
                "request_id": req_id,
                "generation": gen,
                "epoch_id": 1,
                "path": path,
                "body": body,
            })
            .to_string()
            .into(),
        ))
        .await
        .unwrap();
        tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                let txt = ws.next().await.unwrap().unwrap().into_text().unwrap();
                let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
                if v["type"] == "command_ack" || v["type"] == "command_reject" {
                    return v;
                }
            }
        })
        .await
        .unwrap()
    }

    assert_eq!(send_ws_cmd(&mut ws, 1, gen, "/api/v1/torque", serde_json::json!({"enable": true})).await["type"], "command_ack");

    // Live with explicit fps = 1.0 -> rejected
    let r1 = send_ws_cmd(&mut ws, 2, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "p_fps_5", "mode": "live", "fps": 1.0})).await;
    assert_eq!(r1["type"], "command_reject", "{r1}");
    assert_eq!(r1["code"], "INVALID_COMMAND", "{r1}");
    assert!(sup.get_observation().await.policy.is_none());

    // Live omitting fps while contract has fps = 5.0 -> rejected
    let r2 = send_ws_cmd(&mut ws, 3, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "p_fps_5", "mode": "live"})).await;
    assert_eq!(r2["type"], "command_reject", "{r2}");
    assert_eq!(r2["code"], "INVALID_COMMAND", "{r2}");
    assert!(sup.get_observation().await.policy.is_none());

    // Shadow omitting fps while contract has fps = 5.0 -> accepted
    let r3 = send_ws_cmd(&mut ws, 4, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "p_fps_5", "mode": "shadow"})).await;
    assert_eq!(r3["type"], "command_ack", "{r3}");
    assert_eq!(send_ws_cmd(&mut ws, 5, gen, "/api/v1/action/policy/stop", serde_json::json!({})).await["type"], "command_ack");

    // Live with explicit fps = 20.0 overriding contract fps = 5.0 -> accepted
    let r4 = send_ws_cmd(&mut ws, 6, gen, "/api/v1/action/policy/start", serde_json::json!({"policy_id": "p_fps_5", "mode": "live", "fps": 20.0})).await;
    assert_eq!(r4["type"], "command_ack", "{r4}");
    assert_eq!(send_ws_cmd(&mut ws, 7, gen, "/api/v1/action/policy/stop", serde_json::json!({})).await["type"], "command_ack");
}
