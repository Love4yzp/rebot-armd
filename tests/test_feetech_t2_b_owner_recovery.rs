use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::auth::OperatorGrant;
use armd::driver::rt_contract::{
    AxisIsolationState, AxisPositionInhibit, AxisProbe, ExemptTxBound, ExemptTxClass, IoUnit, ProbeReport, ReleaseIo,
    RecoveryPreseedAuthorization, ReleaseIoUsed, ReleaseSchedule, RtAdmissionMetrics, RtDriverExt,
    RtIoBounds, StopOutput, TorqueEvidence, TorqueReg,
};
use armd::driver::zero_offset::ZeroOffsetDriver;
use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, FeetechArmDriver, HoldPassReport,
    JointHoldStatus, JointTarget, RestPoseGateStatus, TorqueOutcome, TorqueProgress,
    TxBatchOutcome,
};
use armd::model::{
    ArmConfig, FeetechLimitJoint, FeetechLimitRefusal, FeetechSetting, FeetechSettingMismatch, IsolatedAxisRecord, JointState, PositionInhibitReason,
    PositionInhibitRefusalDetails, PositionInhibitRefusalKind, PositionInhibitsObservation,
    GoalWriteOverrunMetrics, TorqueSampleSource, FEETECH_POSITION_INHIBITED_CODE, FEETECH_POSITION_OUTSIDE_LIMITS,
};
use armd::rt_core::executor::ExecutorConfig;
use armd::rt_core::mailbox::MAX_DOF;
use armd::rt_core::requests::lease::{
    map_torque_code_to_api_error, ConnectionHandle, LeaseOutcome, OwnerAuthPolicy, TorqueWsOutcome,
};
use armd::rt_core::safe_hold::{SafeHoldBuffers, SafeHoldControl};
use armd::safety::SafetyState;
use armd::supervisor::{ArmSupervisor, SupervisorInner, TorqueIntent};
use armd::transport::{MockClock, MockTransport};

#[derive(Clone)]
struct ProducerState {
    dof: usize,
    motor_ids: Vec<u16>,
    positions: Vec<f32>,
    feedback_valid: bool,
    enable_state: EnableState,
    disarmed_confirmed: bool,
    any_enabled: bool,
    rest_status: RestPoseGateStatus,
    motor_status: Vec<u8>,
    inhibits: Vec<Option<AxisPositionInhibit>>,
    isolated: Vec<Option<AxisIsolationState>>,
    admission_metrics: Option<RtAdmissionMetrics>,
    evidence: Vec<TorqueEvidence>,
    begin_torque_calls: usize,
    clear_calls: usize,
    defer_preseed: bool,
    preseed_pending: bool,
    recovery_authorization: Option<RecoveryPreseedAuthorization>,
    preseed_writes: usize,
    limit_refusal: Option<FeetechLimitRefusal>,
    hold_writes: Vec<(u64, f32)>,
    preseed_egress_err: Option<&'static str>,
    enable_on_reads_after_tx: u8,
    tx_seq: u64,
}

impl ProducerState {
    fn new(dof: usize) -> Self {
        Self {
            dof, motor_ids: (1..=(dof as u16)).collect(), positions: vec![0.0; dof],
            feedback_valid: true, enable_state: EnableState::Enabled, disarmed_confirmed: false,
            any_enabled: true, rest_status: RestPoseGateStatus::Confirmed, motor_status: vec![0; dof],
            inhibits: vec![None; dof], isolated: vec![None; dof], admission_metrics: None,
            evidence: vec![TorqueEvidence::UNKNOWN; dof], begin_torque_calls: 0, clear_calls: 0,
            defer_preseed: false, preseed_pending: false, recovery_authorization: None, preseed_writes: 0, hold_writes: Vec::new(),
            limit_refusal: None, preseed_egress_err: None, enable_on_reads_after_tx: 2, tx_seq: 1,
        }
    }

    fn record_preseed(&mut self, now: Instant) {
        self.tx_seq += 1;
        self.enable_state = EnableState::Enabled;
        self.disarmed_confirmed = false;
        self.any_enabled = true;
        for ev in &mut self.evidence {
            *ev = TorqueEvidence {
                state: TorqueReg::On,
                request_seq: self.tx_seq + 1,
                last_torque_tx_seq: self.tx_seq,
                at: Some(now),
                reads: self.enable_on_reads_after_tx,
            };
        }
    }

    fn set_disarmed(&mut self, rest: RestPoseGateStatus) {
        self.enable_state = EnableState::Disabled;
        self.disarmed_confirmed = true;
        self.any_enabled = false;
        self.rest_status = rest;
    }

    #[allow(clippy::too_many_arguments)]
    fn latch(&mut self, joint: usize, reason: PositionInhibitReason, latched: u8, live: u8, torque: TorqueReg, at: Instant, release: u64) {
        self.motor_status[joint] = live;
        self.inhibits[joint] = Some(AxisPositionInhibit {
            joint: joint as u8, motor_id: self.motor_ids[joint], reason,
            latched_status_bits: latched, live_status_bits: live, last_attributable_torque: torque,
            last_torque_at: Some(at), sample_source: TorqueSampleSource::AuthorityRead, triggering_release: release,
        });
    }

    fn isolate(&mut self, joint: usize, misses: u8, at: Instant) {
        self.isolated[joint] = Some(AxisIsolationState {
            joint: joint as u8, motor_id: self.motor_ids[joint], consecutive_clean_misses: misses, last_sample_at: Some(at),
        });
    }

    fn inhibit_mask(&self) -> u64 {
        self.inhibits.iter().enumerate().filter_map(|(i, v)| v.as_ref().map(|_| 1u64 << i)).fold(0, |a, b| a | b)
    }

    fn isolated_mask(&self) -> u64 {
        self.isolated.iter().enumerate().filter_map(|(i, v)| v.as_ref().map(|_| 1u64 << i)).fold(0, |a, b| a | b)
    }
}

struct TestLatchProducer {
    clock: MockClock,
    state: Arc<Mutex<ProducerState>>,
    stop_gate: Option<armd::rt_core::urgent::EstopGate>,
}

impl TestLatchProducer {
    fn new(dof: usize) -> (Self, Arc<Mutex<ProducerState>>, MockClock) {
        let (clock, state) = (MockClock::new(), Arc::new(Mutex::new(ProducerState::new(dof))));
        (Self { clock: clock.clone(), state: Arc::clone(&state), stop_gate: None }, state, clock)
    }
}

impl ArmDriver for TestLatchProducer {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities { velocity_feedback: true, torque_feedback: false, temperature_feedback: true, torque_feedforward: false, enable_feedback: true, load_feedback: true }
    }
    fn clock_now(&self) -> Instant { self.clock.now() }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn is_feedback_valid(&self) -> bool { self.state.lock().unwrap().feedback_valid }
    fn enable_state(&self) -> EnableState { self.state.lock().unwrap().enable_state }
    fn is_hardware_disarmed_confirmed(&self) -> bool { self.state.lock().unwrap().disarmed_confirmed }
    fn has_any_joint_enabled(&self) -> bool { self.state.lock().unwrap().any_enabled }
    fn rest_pose_gate_status(&self) -> RestPoseGateStatus { self.state.lock().unwrap().rest_status }
    fn set_estop_gate(&mut self, gate: armd::rt_core::urgent::EstopGate) {
        self.stop_gate = Some(gate);
    }
    fn has_hardware_fault(&self) -> bool {
        let s = self.state.lock().unwrap();
        s.motor_status.iter().enumerate().any(|(j, &b)| b != 0 && !(j + 1 == s.dof && b == 0x20))
    }
    fn motor_status(&self) -> Option<Vec<u8>> { Some(self.state.lock().unwrap().motor_status.clone()) }
    fn motor_status_into(&self, out: &mut Vec<u8>) -> bool { out.clear(); out.extend_from_slice(&self.state.lock().unwrap().motor_status); true }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let s = self.state.lock().unwrap();
        vec![Some(if s.feedback_valid { Duration::from_millis(10) } else { Duration::from_secs(2) }); s.dof]
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        let s = self.state.lock().unwrap();
        let age = if s.feedback_valid { Duration::from_millis(10) } else { Duration::from_secs(2) };
        out.clear();
        out.resize(s.dof, Some(age));
    }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        let s = self.state.lock().unwrap();
        out.clear();
        out.resize(s.dof, Some(if s.feedback_valid { 10 } else { 2000 }));
    }
    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        let s = self.state.lock().unwrap();
        let age = if s.feedback_valid { Duration::from_millis(10) } else { Duration::from_secs(2) };
        dof == s.dof && age <= max_age
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(self.state.lock().unwrap().positions.iter().map(|&p| JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 }).collect())
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        for &p in &self.state.lock().unwrap().positions { out.push(JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 }); }
        Some(())
    }
    fn read_joint_states_budgeted(&mut self, out: &mut Vec<JointState>, _: Instant, _: u16) -> Result<(u16, bool), ArmDriverError> {
        let states = self.read_joint_states()?;
        out.clear(); out.extend(states);
        Ok((1, false))
    }
    fn joint_loads_into(&self, out: &mut Vec<f32>) -> bool { out.clear(); out.resize(self.state.lock().unwrap().dof, 0.0); true }
    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
    fn write_measured_hold_masked(&mut self, hold_mask: u64, targets: &[JointTarget]) -> Result<HoldPassReport, ArmDriverError> {
        let mut s = self.state.lock().unwrap();
        let dof = s.dof.min(MAX_DOF).min(targets.len());
        let mut report = HoldPassReport::empty(dof);
        let (inh, iso) = (s.inhibit_mask(), s.isolated_mask());
        let mut unheld = 0usize;
        for j in 0..dof {
            let bit = 1u64 << j;
            if (hold_mask & bit) == 0 { report.joint_status[j] = JointHoldStatus::SkippedOff; }
            else if (inh & bit) != 0 { report.joint_status[j] = JointHoldStatus::Inhibited; unheld += 1; }
            else if (iso & bit) != 0 { report.joint_status[j] = JointHoldStatus::UnheldNoFreshFeedback; unheld += 1; }
            else { report.joint_status[j] = JointHoldStatus::Held; report.sent_any = true; }
        }
        if report.sent_any {
            let sent = report.joint_status.iter().take(dof).enumerate().fold(0, |mask, (i, status)| {
                if *status == JointHoldStatus::Held { mask | (1 << i) } else { mask }
            });
            s.hold_writes.push((sent, targets[dof - 1].position));
        }
        if unheld > 0 { report.outcome = TxBatchOutcome::Deferred { pending: unheld }; }
        Ok(report)
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> { self.begin_torque_budgeted(enable, 64).map(|_| ()) }
    fn begin_torque_budgeted(&mut self, enable: bool, _: u16) -> Result<TorqueProgress, ArmDriverError> {
        let now = self.clock.now();
        let mut s = self.state.lock().unwrap();
        s.begin_torque_calls += 1;
        if let (true, Some(refusal)) = (enable, s.limit_refusal) {
            return Err(ArmDriverError::FeetechPositionOutsideLimits(refusal));
        }
        if enable && s.defer_preseed {
            s.preseed_pending = true;
            return Ok(TorqueProgress::Pending { wake: now });
        }
        if enable {
            s.preseed_writes += 1;
            s.record_preseed(now);
        } else {
            s.enable_state = EnableState::Disabled; s.disarmed_confirmed = true; s.any_enabled = false;
        }
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn poll_torque(&mut self, _: Instant) -> Result<TorqueProgress, ArmDriverError> {
        let mut s = self.state.lock().unwrap();
        assert!(s.preseed_pending);
        s.preseed_pending = false;
        if let Some(authorization) = s.recovery_authorization.take() {
            if self.stop_gate.as_ref().is_some_and(|gate| {
                gate.pending() || gate.generations().1 != authorization.stop_generation
            }) {
                return Err(ArmDriverError::EstopInhibited);
            }
            if s.inhibit_mask() != authorization.inhibit_mask || !s.disarmed_confirmed {
                return Err(ArmDriverError::ProtocolStatic("FEETECH_POSITION_INHIBITED_DISARM_REQUIRED"));
            }
            if s.rest_status != RestPoseGateStatus::Confirmed || !s.feedback_valid {
                return Err(ArmDriverError::ProtocolStatic("FEETECH_POSITION_INHIBITED_REST_REQUIRED"));
            }
        }
        s.preseed_writes += 1;
        s.record_preseed(self.clock.now());
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn rt_ext(&self) -> Option<&dyn RtDriverExt> { Some(self) }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> { Some(self) }
}

impl RtDriverExt for TestLatchProducer {
    fn startup_probe(&mut self, _: Instant, axes: &mut [AxisProbe]) -> ProbeReport {
        let state = self.state.lock().unwrap();
        if state.disarmed_confirmed {
            axes.fill(AxisProbe::Answered {
                torque: TorqueReg::Off,
                fault: None,
                mode: None,
                position_fresh: state.feedback_valid,
                at: self.clock.now(),
            });
        }
        ProbeReport::PASSIVE
    }

    fn supports_position_inhibits(&self) -> bool { true }

    fn supports_feetech_release_schedule(&self) -> bool { true }

    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::SerialTransaction, max_tx_per_release: 3, max_rx_per_release: 64,
            worst_unit_time: Duration::from_millis(4), axis_watchdog: None,
            stall_limit: Duration::from_millis(100), evidence_reads_required: 2,
            exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
        }
    }
    fn begin_release(&mut self, _: ReleaseIo) {}
    fn end_release(&mut self) -> ReleaseIoUsed { ReleaseIoUsed { rx: 0, tx: 0, rx_drained: true } }
    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let s = self.state.lock().unwrap();
        let n = out.len().min(s.evidence.len());
        out[..n].copy_from_slice(&s.evidence[..n]);
        n
    }
    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        let dof = hold.len().min(MAX_DOF);
        let mask = (1u64 << dof) - 1;
        let report = self.write_measured_hold_masked(mask, hold)?;
        let sent = report.joint_status.iter().take(dof).enumerate()
            .filter(|(_, st)| matches!(st, JointHoldStatus::Held | JointHoldStatus::HeldStaleTarget))
            .fold(0u64, |acc, (j, _)| acc | (1u64 << j));
        if sent == mask { Ok(StopOutput::Sent { mask }) } else { Ok(StopOutput::Deferred { unsent_mask: mask & !sent }) }
    }
    fn position_inhibits_into(&self, out: &mut [Option<AxisPositionInhibit>]) -> usize {
        let s = self.state.lock().unwrap();
        out.fill(None);
        let mut n = 0;
        for rec in s.inhibits.iter().flatten() { if n < out.len() { out[n] = Some(*rec); n += 1; } }
        n
    }
    fn position_inhibit_mask(&self) -> u64 { self.state.lock().unwrap().inhibit_mask() }
    fn isolated_axes_into(&self, out: &mut [Option<AxisIsolationState>]) -> usize {
        let s = self.state.lock().unwrap();
        out.fill(None);
        let mut n = 0;
        for rec in s.isolated.iter().flatten() { if n < out.len() { out[n] = Some(*rec); n += 1; } }
        n
    }
    fn isolated_axis_mask(&self) -> u64 { self.state.lock().unwrap().isolated_mask() }
    fn rt_admission_metrics(&self) -> Option<RtAdmissionMetrics> { self.state.lock().unwrap().admission_metrics }
    fn position_status_into(&self, out: &mut [u8]) -> usize {
        let s = self.state.lock().unwrap();
        let n = out.len().min(s.motor_status.len());
        out[..n].copy_from_slice(&s.motor_status[..n]);
        n
    }
    fn begin_recovery_preseed(
        &mut self,
        authorization: RecoveryPreseedAuthorization,
    ) -> Option<Result<TorqueProgress, ArmDriverError>> {
        let mut s = self.state.lock().unwrap();
        s.begin_torque_calls += 1;
        s.preseed_pending = true;
        s.recovery_authorization = Some(authorization);
        Some(Ok(TorqueProgress::Pending { wake: self.clock.now() }))
    }
    fn check_recovery_preseed_egress(&self) -> Result<(), &'static str> {
        self.state.lock().unwrap().preseed_egress_err.map_or(Ok(()), Err)
    }
    fn confirm_recovery_clear_inhibits(&mut self, expected_mask: u64) -> bool {
        let mut s = self.state.lock().unwrap();
        s.clear_calls += 1;
        if s.inhibit_mask() != expected_mask || expected_mask == 0 { return false; }
        s.inhibits.fill(None);
        true
    }
}

fn six_dof_config() -> ArmConfig {
    let mut cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    cfg.lease_timeout_ms = 600_000;
    cfg.joint_names = vec!["shoulder_pan".into(), "shoulder_lift".into(), "elbow_flex".into(), "wrist_flex".into(), "wrist_roll".into(), "gripper".into()];
    cfg.gripper_joint = Some(5);
    cfg
}

async fn setup_leased_ws(sup: &ArmSupervisor) -> (ConnectionHandle, u64, u64) {
    let conn = sup.try_claim_ws_slot().unwrap();
    sup.register_ws_connection_for_slot(conn.id()).await.unwrap();
    let mut inner = sup.inner().write().await;
    let lease_gen = inner.acquire_lease(&format!("connection:{}", conn.id())).unwrap();
    let epoch = inner.safety.epoch_id();
    (conn, lease_gen, epoch)
}

async fn send_leased_enable(sup: &ArmSupervisor, conn: ConnectionHandle, lease_gen: u64, epoch: u64, req_id: u64) -> TorqueWsOutcome {
    let stamp = sup.inner().read().await.current_admission_stamp();
    sup.torque_ws(conn, lease_gen, Some(epoch), true, req_id, Ok(true), OwnerAuthPolicy::None, OperatorGrant::unenforced(), stamp).await.unwrap()
}

fn parse_refusal(outcome: TorqueWsOutcome) -> PositionInhibitRefusalDetails {
    match outcome {
        TorqueWsOutcome::Rejected { error, .. } => {
            assert_eq!(error.code.as_deref(), Some(FEETECH_POSITION_INHIBITED_CODE));
            serde_json::from_value(*error.details.expect("structured refusal details")).unwrap()
        }
        other => panic!("expected Rejected(FEETECH_POSITION_INHIBITED), got {other:?}"),
    }
}

#[test]
fn production_feetech_rt_admission_remains_refused() {
    let driver = FeetechArmDriver::new(MockTransport::new(), vec![1, 2, 3, 4, 5, 6]);
    assert!(driver.supports_rt_executor().is_err());
    assert!(driver.qualify_rt_executor().is_err());
}

#[tokio::test]
async fn executor_enable_limit_refusal_keeps_idle_and_preserves_per_request_witness() {
    let (driver, state, _) = TestLatchProducer::new(6);
    state.lock().unwrap().set_disarmed(RestPoseGateStatus::Confirmed);
    let sup = Arc::new(ArmSupervisor::new(six_dof_config()));
    sup.try_set_driver(Box::new(driver)).await.unwrap();
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .unwrap();
    let conn = sup.try_claim_ws_slot().unwrap();
    sup.register_ws_connection_for_slot(conn.id()).await.unwrap();
    let LeaseOutcome::Granted { generation, .. } =
        sup.acquire_lease_ws(conn, "feetech-qualification", 1).await.unwrap()
    else {
        panic!("expected lease grant");
    };
    let epoch = sup.observation().await.unwrap().epoch_id;

    let mismatch = FeetechSettingMismatch {
        servo_id: 6,
        setting: FeetechSetting::OverloadTorque,
        expected: 40,
        observed: 25,
    };
    for (req_id, joint, present, min, max) in [(1, 2, 800, 856, 3900), (2, 6, 320, 1332, 2048)] {
        let mut joints = [None; MAX_DOF];
        joints[usize::from(joint) - 1] = Some(FeetechLimitJoint { joint: std::num::NonZeroU8::new(joint).unwrap(), present, min, max, mode: 0 });
        {
            let mut state = state.lock().unwrap();
            // The startup survey classified the driver as off. Periodic proof
            // can still be unavailable when the first Enable is rejected.
            state.disarmed_confirmed = req_id == 2;
            state.limit_refusal = Some(FeetechLimitRefusal {
                joints: if req_id == 1 { joints } else { [None; MAX_DOF] },
                unreadable_mask: 0,
                setting_mismatch: (req_id == 2).then_some(mismatch),
            });
        }
        let outcome = sup.torque_ws(
            conn, generation, Some(epoch), true, req_id, Ok(true),
            OwnerAuthPolicy::None, OperatorGrant::unenforced(), sup.capture_admission_stamp(),
        ).await.unwrap();
        let TorqueWsOutcome::Rejected { error, epoch_id } = outcome else {
            panic!("expected typed Enable refusal, got {outcome:?}");
        };
        assert_eq!(epoch_id, epoch);
        assert_eq!(error.status, axum::http::StatusCode::CONFLICT);
        assert_eq!(error.code.as_deref(), Some(FEETECH_POSITION_OUTSIDE_LIMITS));
        assert_eq!(
            *error.details.expect("structured Feetech limits"),
            if req_id == 1 {
                serde_json::json!({
                    "recoverable": true,
                    "joints": [{"joint": joint, "present": present, "min": min, "max": max, "mode": 0}],
                    "unreadable_joints": [],
                })
            } else {
                assert!(error.message.contains("Servo 6 overload torque (expected 40, observed 25)"));
                serde_json::json!({
                    "recoverable": true, "joints": [], "unreadable_joints": [],
                    "setting_mismatch": {
                        "servo_id": 6, "setting": "overload torque", "expected": 40, "observed": 25,
                    },
                })
            },
        );
        let obs = sup.observation().await.unwrap();
        assert_eq!(obs.safety_state, SafetyState::Idle);
        assert!(!obs.is_torqued);
    }
    {
        let state = state.lock().unwrap();
        assert_eq!(state.begin_torque_calls, 2);
        assert_eq!(state.preseed_writes, 0);
        assert!(state.hold_writes.is_empty());
        assert!(state.disarmed_confirmed);
    }
    handle.stop_and_join();
}

#[test]
fn safe_hold_reports_inhibited_axis_incomplete_even_when_feedback_stale() {
    let cfg = six_dof_config();
    let (mut drv, state, clock) = TestLatchProducer::new(6);
    let mut t = clock.now();
    state.lock().unwrap().latch(1, PositionInhibitReason::TorqueOff, 0x00, 0x00, TorqueReg::Off, t, 17);

    let ctrl = SafeHoldControl::new();
    let mut buffers = SafeHoldBuffers::from_config(&cfg, Duration::from_millis(20));
    buffers.step_driver_with_shadow(&mut drv, &ctrl, t + Duration::from_millis(20), &mut || t, None);

    assert_eq!(ctrl.inhibited_axis_mask(), 1u64 << 1);
    assert_ne!(ctrl.unheld_axis_mask() & (1u64 << 1), 0);
    assert!(ctrl.holding_unconfirmed());
    assert_eq!(ctrl.hold_tx_count(), 1);

    // Stale feedback: SAFE-HOLD stays unconfirmed + bus_loss without manufacturing hold/E-stop proof.
    state.lock().unwrap().feedback_valid = false;
    t += Duration::from_millis(20);
    buffers.step_driver_with_shadow(&mut drv, &ctrl, t + Duration::from_millis(20), &mut || t, None);
    assert!(ctrl.bus_loss_latched());
    assert!(ctrl.holding_unconfirmed());
    assert_eq!(ctrl.inhibited_axis_mask(), 1u64 << 1);
    assert_ne!(ctrl.unheld_axis_mask() & (1u64 << 1), 0);
}

#[test]
fn safe_hold_isolated_silent_id_runs_under_bus_loss_and_probe_readmission_keeps_fault() {
    let cfg = six_dof_config();
    let (mut drv, state, clock) = TestLatchProducer::new(6);
    let mut t = clock.now();
    { let mut s = state.lock().unwrap(); s.isolate(2, 2, t); s.feedback_valid = false; }
    assert_eq!(state.lock().unwrap().inhibit_mask(), 0);

    let ctrl = SafeHoldControl::new();
    let mut buffers = SafeHoldBuffers::from_config(&cfg, Duration::from_millis(20));
    buffers.step_driver_with_shadow(&mut drv, &ctrl, t + Duration::from_millis(20), &mut || t, None);
    assert_eq!(ctrl.inhibited_axis_mask(), 0);
    assert_eq!(ctrl.isolated_axis_mask(), 1u64 << 2);
    assert!(ctrl.bus_loss_latched());
    assert!(ctrl.holding_unconfirmed());

    // Read-only probe re-admission restores Line membership only; BUS_LOSS latch persists.
    { let mut s = state.lock().unwrap(); s.isolated[2] = None; s.feedback_valid = true; }
    t += Duration::from_millis(20);
    buffers.step_driver_with_shadow(&mut drv, &ctrl, t + Duration::from_millis(20), &mut || t, None);
    assert_eq!(ctrl.isolated_axis_mask(), 0);
    assert!(ctrl.bus_loss_latched());
}

#[test]
fn observation_wire_shape_bounded_records_and_zero_offset_wrapper_forwarding() {
    let cfg = six_dof_config();
    let (drv, state, clock) = TestLatchProducer::new(6);
    let now = clock.now();
    {
        let mut s = state.lock().unwrap();
        s.latch(1, PositionInhibitReason::AdverseStatus, 0x04, 0x00, TorqueReg::Off, now, 42);
        s.motor_status[5] = 0x20; // benign gripper-only overload
        s.isolate(3, 2, now);
        s.admission_metrics = Some(RtAdmissionMetrics { goal_write_overruns: 3, goal_write_overrun_limit: Some(5), max_goal_acceptance_us: Some(27_700) });
    }
    let wrapped = ZeroOffsetDriver::new(Box::new(drv), &[0.0; 6]);
    let inner = SupervisorInner::new(cfg).with_driver(Box::new(wrapped));

    let obs = inner.current_observation();
    let json = serde_json::to_value(&obs).unwrap();
    let pi: PositionInhibitsObservation = serde_json::from_value(json["position_inhibits"].clone()).unwrap();
    let iso: Vec<IsolatedAxisRecord> = serde_json::from_value(json["isolated_axes"].clone()).unwrap();
    let metrics: GoalWriteOverrunMetrics = serde_json::from_value(json["rt_admission_metrics"].clone()).unwrap();

    assert_eq!(pi.code.as_str(), FEETECH_POSITION_INHIBITED_CODE);
    assert_eq!(pi.entries.len(), 1);
    assert_eq!((pi.entries[0].joint, pi.entries[0].joint_name.as_str(), pi.entries[0].motor_id), (1, "shoulder_lift", 2));
    assert_eq!((pi.entries[0].reason, pi.entries[0].latched_status_bits, pi.entries[0].live_status_bits), (PositionInhibitReason::AdverseStatus, 0x04, 0x00));
    assert_eq!((pi.entries[0].last_attributable_torque, pi.entries[0].sample_source, pi.entries[0].triggering_release), (EnableState::Disabled, TorqueSampleSource::AuthorityRead, 42));
    assert_eq!(pi.blocking_live_status_mask, 0);

    assert_eq!((iso[0].joint, iso[0].joint_name.as_str(), iso[0].motor_id, iso[0].consecutive_clean_misses), (3, "wrist_flex", 4, 2));
    assert_eq!((metrics.overrun_count, metrics.admission_limit, metrics.max_observed_us), (3, Some(5), Some(27_700)));

    { let mut s = state.lock().unwrap(); s.inhibits.fill(None); s.isolated.fill(None); s.admission_metrics = None; }
    let clean = serde_json::to_value(inner.current_observation()).unwrap();
    assert!(clean.get("position_inhibits").is_none() && clean.get("isolated_axes").is_none() && clean.get("rt_admission_metrics").is_none());
}

#[tokio::test]
async fn recovery_refused_while_holding_preserves_hold_and_gripper_goal_zero_gap() {
    let (drv, state, clock) = TestLatchProducer::new(6);
    state.lock().unwrap().latch(1, PositionInhibitReason::TorqueOff, 0x00, 0x00, TorqueReg::Off, clock.now(), 9);

    state.lock().unwrap().positions[5] = 0.42;
    let sup = ArmSupervisor::new(six_dof_config()).with_driver(Box::new(drv));
    let (conn, lease_gen, epoch) = setup_leased_ws(&sup).await;
    let step_owner = |inner: &mut SupervisorInner, index| {
        let now = clock.now();
        inner.testing_tick_feetech_release(
            ReleaseSchedule { index, scheduled_at: now, cutoff: now + Duration::from_millis(18) },
            &mut || now,
        );
        clock.advance(Duration::from_millis(20));
    };
    {
        let mut inner = sup.inner().write().await;
        let driver = inner.driver.take().unwrap().into_driver_recover_for_safe_hold();
        inner.driver = Some(armd::supervisor_lock::DriverSlot::exclusive(driver));
        inner.rt_executor_owned = true;
        inner.safety.set_torque(true).unwrap();
        inner.is_torqued = true;
        inner.torque_intent = TorqueIntent::On;
        inner.measured_positions[5] = 0.42;
        inner.commanded_positions[5] = 0.42;
        step_owner(&mut inner, 0);
        inner.publish_at(0.0, 1, false);
    }
    assert_eq!(state.lock().unwrap().hold_writes.as_slice(), &[(0b11_1101, 0.42)]);
    let details = parse_refusal(send_leased_enable(&sup, conn, lease_gen, epoch, 1).await);

    assert_eq!(details.refusal_kind, PositionInhibitRefusalKind::DisarmAndRestRequired);
    assert!(!details.prerequisites.disarmed_confirmed && details.on_site_recovery);
    assert_eq!(details.joints[0].as_str(), "shoulder_lift");
    assert_eq!(state.lock().unwrap().begin_torque_calls, 0);
    assert_eq!(state.lock().unwrap().inhibit_mask(), 1u64 << 1);
    let inner = sup.inner().read().await;
    assert!(inner.is_torqued && inner.torque_intent == TorqueIntent::On && (inner.commanded_positions[5] - 0.42).abs() < 1e-6);
    drop(inner);
    {
        let mut inner = sup.inner().write().await;
        step_owner(&mut inner, 1);
        assert_eq!(state.lock().unwrap().hold_writes.as_slice(), &[(0b11_1101, 0.42)]);
        step_owner(&mut inner, 2);
    }
    let hold_writes = state.lock().unwrap().hold_writes.clone();
    assert_eq!(hold_writes.as_slice(), &[(0b11_1101, 0.42), (0b11_1101, 0.42)]);
}

#[tokio::test]
async fn recovery_refused_for_non_rest_sticky_live_status_and_park_rearm_caller() {
    let (drv, state, clock) = TestLatchProducer::new(6);
    {
        let mut s = state.lock().unwrap();
        s.set_disarmed(RestPoseGateStatus::RefusedNonRest);
        s.latch(1, PositionInhibitReason::AdverseStatus, 0x04, 0x00, TorqueReg::Off, clock.now(), 11);
    }
    let sup = ArmSupervisor::new(six_dof_config()).with_driver(Box::new(drv));
    { let mut inner = sup.inner().write().await; inner.is_torqued = false; inner.torque_intent = TorqueIntent::Off; inner.publish_at(0.1, 1, false); }
    let (conn, lease_gen, epoch) = setup_leased_ws(&sup).await;

    // 1. Non-rest refused before preseed.
    let d1 = parse_refusal(send_leased_enable(&sup, conn, lease_gen, epoch, 1).await);
    assert_eq!(d1.refusal_kind, PositionInhibitRefusalKind::RestRequired);
    assert!(d1.prerequisites.disarmed_confirmed && !d1.prerequisites.at_verified_rest);
    assert_eq!(state.lock().unwrap().begin_torque_calls, 0);

    // 2. Sticky live status 0x04 on J2 refuses with joint + motor ID + raw bits.
    { let mut s = state.lock().unwrap(); s.rest_status = RestPoseGateStatus::Confirmed; s.motor_status[1] = 0x04; s.inhibits[1].as_mut().unwrap().live_status_bits = 0x04; }
    sup.inner().write().await.publish_at(0.2, 2, false);
    let d2 = parse_refusal(send_leased_enable(&sup, conn, lease_gen, epoch, 2).await);
    assert_eq!(d2.refusal_kind, PositionInhibitRefusalKind::BlockingLiveStatus);
    assert!(!d2.prerequisites.live_status_clear && d2.on_site_recovery);
    assert_eq!((d2.blocking_live_joints[0].joint_name.as_str(), d2.blocking_live_joints[0].motor_id, d2.blocking_live_joints[0].live_status_bits), ("shoulder_lift", 2, 0x04));
    assert_eq!(state.lock().unwrap().begin_torque_calls, 0);

    // 3. Combined gripper adverse status (0x24) still blocks even when J2 live status clears.
    { let mut s = state.lock().unwrap(); s.motor_status[1] = 0x00; s.inhibits[1].as_mut().unwrap().live_status_bits = 0x00; s.motor_status[5] = 0x24; }
    {
        let mut inner = sup.inner().write().await;
        inner.motor_errors.resize_with(6, || None);
        inner.motor_errors[5] = Some(armd::model::MotorError {
            code: 0x24,
            name: std::borrow::Cow::Borrowed("gripper status"),
        });
        inner.publish_at(0.3, 3, false);
    }
    let d3 = parse_refusal(send_leased_enable(&sup, conn, lease_gen, epoch, 3).await);
    assert_eq!(d3.refusal_kind, PositionInhibitRefusalKind::BlockingLiveStatus);
    assert_eq!(d3.blocking_live_joints.len(), 1);
    let blocker = d3.blocking_live_joints[0];
    assert_eq!((blocker.joint_name.as_str(), blocker.motor_id, blocker.live_status_bits), ("gripper", 6, 0x24));
    assert_eq!(state.lock().unwrap().begin_torque_calls, 0);

    // 4. Non-operator caller refusal wire shape.
    let api_err = map_torque_code_to_api_error("FEETECH_POSITION_INHIBITED_CALLER_NOT_AUTHORIZED", Some(&SafetyState::Idle));
    assert_eq!(api_err.code.as_deref(), Some(FEETECH_POSITION_INHIBITED_CODE));
    let parsed: PositionInhibitRefusalDetails = serde_json::from_value(*api_err.details.unwrap()).unwrap();
    assert_eq!(parsed.refusal_kind, PositionInhibitRefusalKind::CallerNotAuthorized);
}

#[tokio::test]
async fn clear_fault_and_insufficient_verify_reads_cannot_clear_inhibit_latch() {
    let (drv, state, clock) = TestLatchProducer::new(6);
    {
        let mut s = state.lock().unwrap();
        s.set_disarmed(RestPoseGateStatus::Confirmed);
        s.latch(1, PositionInhibitReason::TorqueOff, 0x00, 0x00, TorqueReg::Off, clock.now(), 19);
    }
    let sup = ArmSupervisor::new(six_dof_config()).with_driver(Box::new(drv));
    { let mut inner = sup.inner().write().await; inner.is_torqued = false; inner.torque_intent = TorqueIntent::Off; inner.safety.trigger_e_stop(); inner.publish_at(0.1, 1, false); }

    let _ = sup.clear_fault().await;
    assert_eq!(state.lock().unwrap().inhibit_mask(), 1u64 << 1, "Clear Fault must preserve inhibit latch");
    let (conn, lease_gen, epoch) = setup_leased_ws(&sup).await;

    // Preseed egress refusal: 0 begin_torque TX, latch preserved.
    state.lock().unwrap().preseed_egress_err = Some("FEETECH_POSITION_INHIBITED_BLOCKING_STATUS");
    let d1 = parse_refusal(send_leased_enable(&sup, conn, lease_gen, epoch, 1).await);
    assert_eq!(d1.refusal_kind, PositionInhibitRefusalKind::BlockingLiveStatus);
    { let s = state.lock().unwrap(); assert_eq!((s.begin_torque_calls, s.inhibit_mask()), (0, 1u64 << 1)); }

    // Single On read after preseed fails recovery and preserves latch.
    { let mut s = state.lock().unwrap(); s.preseed_egress_err = None; s.enable_on_reads_after_tx = 1; }
    assert!(matches!(send_leased_enable(&sup, conn, lease_gen, epoch, 2).await, TorqueWsOutcome::Rejected { .. }));
    { let s = state.lock().unwrap(); assert_eq!((s.inhibit_mask(), s.clear_calls), (1u64 << 1, 0)); }
}

#[tokio::test]
async fn recovery_enable_succeeds_after_disarm_rest_clear_live_status_and_two_on_reads() {
    let (drv, state, clock) = TestLatchProducer::new(6);
    {
        let mut s = state.lock().unwrap();
        s.positions = vec![0.1, -0.2, 0.3, -0.1, 0.05, 0.55];
        s.set_disarmed(RestPoseGateStatus::Confirmed);
        s.enable_on_reads_after_tx = 2;
        s.latch(1, PositionInhibitReason::AdverseStatus, 0x04, 0x00, TorqueReg::Off, clock.now(), 55);
    }
    let sup = ArmSupervisor::new(six_dof_config()).with_driver(Box::new(drv));
    {
        let mut inner = sup.inner().write().await;
        inner.is_torqued = false; inner.torque_intent = TorqueIntent::Off; inner.commanded_positions[5] = 0.12;
        inner.publish_at(0.1, 1, false);
        assert!(inner.current_observation().position_inhibits.as_ref().unwrap().recovery_ready);
    }
    let (conn, lease_gen, epoch) = setup_leased_ws(&sup).await;
    match send_leased_enable(&sup, conn, lease_gen, epoch, 1).await {
        TorqueWsOutcome::Accepted { safety_state, is_torqued, .. } => { assert_eq!(safety_state, SafetyState::Armed); assert!(is_torqued); }
        other => panic!("expected recovery Enable Accepted, got {other:?}"),
    }
    { let s = state.lock().unwrap(); assert_eq!((s.begin_torque_calls, s.clear_calls, s.inhibit_mask()), (1, 1, 0)); }
    let inner = sup.inner().read().await;
    assert!(inner.active_trajectory.is_none() && (inner.commanded_positions[5] - 0.55).abs() < 1e-6 && inner.current_observation().position_inhibits.is_none());
}

#[tokio::test]
async fn deferred_recovery_preseed_refuses_when_pose_leaves_rest() {
    let (drv, state, clock) = TestLatchProducer::new(6);
    {
        let mut s = state.lock().unwrap();
        s.set_disarmed(RestPoseGateStatus::Confirmed);
        s.latch(1, PositionInhibitReason::TorqueOff, 0, 0, TorqueReg::Off, clock.now(), 25);
        s.defer_preseed = true;
    }
    let sup = ArmSupervisor::new(six_dof_config()).with_driver(Box::new(drv));
    {
        let mut inner = sup.inner().write().await;
        inner.is_torqued = false;
        inner.torque_intent = TorqueIntent::Off;
        inner.publish_at(0.1, 1, false);
    }
    let (conn, lease_gen, epoch) = setup_leased_ws(&sup).await;
    let invalidates_rest = async {
        loop {
            {
                let mut s = state.lock().unwrap();
                if s.preseed_pending {
                    assert_eq!(s.preseed_writes, 0);
                    s.rest_status = RestPoseGateStatus::RefusedNonRest;
                    break;
                }
            }
            tokio::task::yield_now().await;
        }
        sup.control_tick(0.02).await;
    };
    let enable = send_leased_enable(&sup, conn, lease_gen, epoch, 1);
    tokio::pin!(enable);
    tokio::time::timeout(Duration::from_secs(2), async {
        tokio::select! {
            outcome = &mut enable => panic!("Enable completed before deferred preseed: {outcome:?}"),
            () = invalidates_rest => {}
        }
    }).await.unwrap();
    let outcome = tokio::time::timeout(Duration::from_secs(2), enable).await.unwrap();
    assert!(matches!(outcome, TorqueWsOutcome::Rejected { .. }));
    let observed = {
        let s = state.lock().unwrap();
        (s.preseed_writes, s.inhibit_mask(), s.clear_calls)
    };
    assert_eq!(observed, (0, 1 << 1, 0));
}

#[global_allocator]
static ALLOC: armd::diagnostics::alloc::TimedAlloc = armd::diagnostics::alloc::TimedAlloc;

#[test]
fn owner_publication_does_not_allocate_through_latch_lifecycle() {
    let (drv, state, clock) = TestLatchProducer::new(6);
    let mut inner = SupervisorInner::new(six_dof_config()).with_driver(Box::new(drv));
    inner.prewarm_observation_slots();
    inner.publish_at(0.0, 1, false);
    use armd::diagnostics::alloc::{snapshot_counts, time_this_thread, AllocCounts};
    time_this_thread();
    let before = snapshot_counts();
    {
        let mut s = state.lock().unwrap();
        s.latch(1, PositionInhibitReason::TorqueOff, 0, 0, TorqueReg::Off, clock.now(), 6);
        s.isolate(3, 2, clock.now());
        drop(s);
        inner.publish_at(0.1, 6, false);
        inner.publish_at(0.2, 7, false);
        state.lock().unwrap().set_disarmed(RestPoseGateStatus::Confirmed);
        inner.is_torqued = false;
        inner.torque_intent = TorqueIntent::Off;
        inner.publish_at(0.3, 8, false);
        let mut s = state.lock().unwrap();
        s.inhibits.fill(None);
        s.isolated.fill(None);
        drop(s);
        for generation in 9..=12 {
            inner.publish_at(0.4, generation, false);
        }
    }
    assert_eq!(snapshot_counts().delta_since(before), AllocCounts::default());
}

#[tokio::test]
async fn park_rearm_install_refuses_inhibited_axis_without_preseed() {
    use armd::rt_core::requests::motion::{
        install_park, prepare_motion, MotionInstallError, MotionPlanSnapshot, MotionRequest,
    };

    let (drv, state, clock) = TestLatchProducer::new(6);
    {
        let mut s = state.lock().unwrap();
        s.set_disarmed(RestPoseGateStatus::Confirmed);
        s.latch(1, PositionInhibitReason::TorqueOff, 0, 0, TorqueReg::Off, clock.now(), 1);
    }
    let sup = ArmSupervisor::new(six_dof_config()).with_driver(Box::new(drv));
    let (_, _, epoch) = setup_leased_ws(&sup).await;
    let mut inner = sup.inner().write().await;
    inner.is_torqued = true;
    inner.pending_rearm = true;
    assert!(inner.holding_after_clear());
    let plan = prepare_motion(&MotionPlanSnapshot::from_supervisor(&inner), &MotionRequest::park())
        .expect("park plan from holding after clear");
    let stamp = inner.current_admission_stamp();
    let result = install_park(&mut inner, stamp, &plan.slot, None, Some(epoch), false);
    assert!(matches!(result, Err(MotionInstallError::EnableFailed)), "{result:?}");
    assert!(inner.holding_after_clear());
    assert!(inner.active_trajectory.is_none());
    let s = state.lock().unwrap();
    assert_eq!((s.begin_torque_calls, s.inhibit_mask()), (0, 1 << 1));
}
