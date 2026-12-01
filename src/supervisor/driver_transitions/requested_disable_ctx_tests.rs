use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use super::*;
use crate::driver::ext::{BoundedTxExt, RequestedDisableContext, RequestedDisablePark};
use crate::driver::rt_contract::{ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds, StopOutput, TorqueEvidence};
use crate::driver::{ArmDriver, ArmDriverError, DisableKind, DisableProtectiveReason, DriverCapabilities, EnableState, JointTarget, RestPoseGateStatus, TorqueOutcome, TorqueProgress};
use crate::model::JointState;
use crate::rt_core::broker::{BootId, Capacities};
use crate::rt_core::budget::ReleaseBudget;
use crate::rt_core::executor::driver_release;
use crate::rt_core::ops::{ReleaseEngine, ServiceBudget};
use crate::rt_core::urgent::StopRequests;
use crate::supervisor_lock::DriverSlot;
use crate::transport::{DriverClock, MockClock};

#[derive(Default)]
struct Trace {
    installed: Option<RequestedDisableContext>,
    events: Vec<(&'static str, Option<RequestedDisableContext>)>,
    fail_next_begin: bool,
    finish_next_poll: bool,
    pending: bool,
}

struct RecordingDriver {
    dof: usize,
    clock: Arc<MockClock>,
    trace: Arc<Mutex<Trace>>,
    expose_tx_ext: bool,
}

impl RecordingDriver {
    fn record(&self, tag: &'static str) {
        let mut t = self.trace.lock().unwrap();
        let ctx = t.installed;
        t.events.push((tag, ctx));
    }
    fn begin_common(&self, tag: &'static str) -> Result<TorqueProgress, ArmDriverError> {
        self.record(tag);
        let mut t = self.trace.lock().unwrap();
        if t.fail_next_begin {
            t.fail_next_begin = false;
            t.pending = false;
            return Err(ArmDriverError::Transport(crate::transport::TransportError::WouldBlock));
        }
        t.pending = true;
        Ok(TorqueProgress::Pending { wake: self.clock.now() })
    }
}

impl BoundedTxExt for RecordingDriver {
    fn set_requested_disable_context(&mut self, ctx: Option<RequestedDisableContext>) {
        self.trace.lock().unwrap().installed = ctx;
    }
}

impl RtDriverExt for RecordingDriver {
    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::SerialTransaction, max_tx_per_release: 3, max_rx_per_release: 64,
            worst_unit_time: Duration::from_millis(1), axis_watchdog: None, stall_limit: Duration::from_millis(10),
            evidence_reads_required: 2, exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
        }
    }
    fn begin_release(&mut self, _: ReleaseIo) {}
    fn torque_evidence_into(&self, _: &mut [TorqueEvidence]) -> usize { 0 }
    fn write_stop_hold(&mut self, _: &[JointTarget]) -> Result<StopOutput, ArmDriverError> { Ok(StopOutput::Sent { mask: 0 }) }
    fn service_post_output(&mut self) -> Result<(), ArmDriverError> { self.record("post_output"); Ok(()) }
    fn end_release(&mut self) -> ReleaseIoUsed { ReleaseIoUsed { rx: 0, tx: 0, rx_drained: true } }
}

impl ArmDriver for RecordingDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities { enable_feedback: true, velocity_feedback: true, torque_feedback: true, temperature_feedback: true, ..DriverCapabilities::default() }
    }
    fn driver_clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone()) }
    fn clock_now(&self) -> Instant { self.clock.now() }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn supports_budgeted_disable_await(&self) -> bool { true }
    fn rest_pose_gate_status(&self) -> RestPoseGateStatus { RestPoseGateStatus::Confirmed }
    fn fresh_joint_states_into(&self, joints: &[usize], _: Duration, out: &mut [JointState]) -> bool {
        out[..joints.len()].fill(JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 });
        true
    }
    fn fresh_joint_states_with_scratch(&self, joints: &[usize], max_age: Duration, _: &mut Vec<JointState>, out: &mut [JointState]) -> bool {
        self.fresh_joint_states_into(joints, max_age, out)
    }
    fn tx_ext(&self) -> Option<&dyn BoundedTxExt> { self.expose_tx_ext.then_some(self as _) }
    fn tx_ext_mut(&mut self) -> Option<&mut dyn BoundedTxExt> { self.expose_tx_ext.then_some(self as _) }
    fn rt_ext(&self) -> Option<&dyn RtDriverExt> { Some(self) }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> { Some(self) }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { true }
    fn enable_state(&self) -> EnableState { EnableState::Enabled }
    fn torque_transition_pending(&self) -> bool { self.trace.lock().unwrap().pending }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::from_millis(1)); self.dof] }
    fn feedback_instants(&self) -> Vec<Option<Instant>> { vec![Some(self.clock.now()); self.dof] }
    fn feedback_seqs(&self) -> Vec<u64> { vec![1; self.dof] }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 }; self.dof])
    }
    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
    fn begin_disable_torque_budgeted(&mut self, kind: DisableKind, _: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.begin_common(if matches!(kind, DisableKind::DisableProtective { .. }) { "begin_protective" } else { "begin_disable" })
    }
    fn begin_disable_torque(&mut self, kind: DisableKind) -> Result<TorqueProgress, ArmDriverError> { self.begin_disable_torque_budgeted(kind, 0) }
    fn begin_client_park_disable(&mut self, _: Option<u16>, _: Option<u64>) -> Result<TorqueProgress, ArmDriverError> { self.begin_common("begin_client_park") }
    fn begin_client_park_disable_with_kind(&mut self, _: DisableKind, _: Option<u16>, _: Option<u64>) -> Result<TorqueProgress, ArmDriverError> { self.begin_common("begin_client_park_retry") }
    fn poll_torque_budgeted(&mut self, _: Instant, _: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.record("poll_torque");
        let mut t = self.trace.lock().unwrap();
        if t.finish_next_poll { t.finish_next_poll = false; t.pending = false; Ok(TorqueProgress::Done(TorqueOutcome::Confirmed)) }
        else { Ok(TorqueProgress::Pending { wake: self.clock.now() }) }
    }
    fn poll_torque(&mut self, dl: Instant) -> Result<TorqueProgress, ArmDriverError> { self.poll_torque_budgeted(dl, 64) }
}

fn setup_inner(rt_owned: bool, expose_tx_ext: bool) -> (SupervisorInner, Arc<MockClock>, Arc<Mutex<Trace>>) {
    let clock = Arc::new(MockClock::new());
    let trace = Arc::new(Mutex::new(Trace::default()));
    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
    inner.lease_enabled = false;
    inner.is_torqued = true;
    inner.rt_executor_owned = rt_owned;
    inner.safety.set_torque(true).unwrap();
    inner.measured_positions = inner.config.resting_positions().to_vec();
    inner.commanded_positions = inner.measured_positions.clone();
    inner.commanded_velocities.fill(0.0);
    inner.attach_stop_requests(StopRequests::new());
    let drv = Box::new(RecordingDriver { dof: inner.config.dof, clock: clock.clone(), trace: trace.clone(), expose_tx_ext });
    inner.driver = Some(if rt_owned { DriverSlot::exclusive(drv) } else { DriverSlot::legacy(drv) });
    (inner, clock, trace)
}

#[test]
fn owner_scopes_mint_install_clear_and_retry_requested_disable_context() {
    let (mut inner, clock, trace) = setup_inner(true, true);
    let now = clock.now();
    // 1. Broker RT start -> poll -> post-output -> finish carry identical key & clear on exit.
    assert!(inner.begin_disable_torque_transition().unwrap().is_ok());
    assert!(trace.lock().unwrap().installed.is_none());
    let ctx1 = inner.active_requested_disable_context().expect("active ctx after begin");
    assert_eq!((ctx1.key.owner_generation, ctx1.key.op_seq, ctx1.attempt_id, ctx1.park), (1, 1, 1, None));

    let budget = ServiceBudget { now, deadline: now + Duration::from_millis(10), max_rx_frames: 64 };
    assert!(inner.service_torque_transition_with_clock(&budget, &mut || clock.now()).is_some());
    assert!(trace.lock().unwrap().installed.is_none());

    let (mut engine, _, _, _) = ReleaseEngine::new(BootId(1), Capacities::default());
    let ledger = ReleaseBudget::new(1, clock.now(), clock.now() + Duration::from_millis(20), 64, 3);
    assert!(driver_release::begin_step2_adapter_release(&mut inner, &ledger, &mut || clock.now()).is_some());
    let stop = AtomicBool::new(false);
    driver_release::end_executor_release(&mut inner, &mut engine, true, false, false, &stop, &mut || clock.now()).unwrap().unwrap();
    assert!(trace.lock().unwrap().installed.is_none());

    trace.lock().unwrap().finish_next_poll = true;
    assert!(inner.service_torque_transition_with_clock(&budget, &mut || clock.now()).is_some());
    assert!(inner.active_requested_disable_context().is_none());
    assert_eq!(trace.lock().unwrap().events, vec![("begin_disable", Some(ctx1)), ("poll_torque", Some(ctx1)), ("post_output", Some(ctx1)), ("poll_torque", Some(ctx1))]);

    // 2. Client park failure -> background retry keeps same key, advances attempt_id & attempt_started_at.
    trace.lock().unwrap().events.clear();
    trace.lock().unwrap().fail_next_begin = true;
    inner.safety.set_torque(true).unwrap();
    inner.is_torqued = true;
    inner.begin_park_disable_transition(false, Some(42));
    let park_ctx = inner.active_requested_disable_context().expect("park retry retains ctx");
    assert_eq!(park_ctx.key.op_seq, 2);
    assert_eq!(park_ctx.park, Some(RequestedDisablePark { watchdog: false, action_id: Some(42), expected_stop_gen: Some(0) }));
    clock.advance(Duration::from_millis(30));
    let retry_t = clock.now();
    let b2 = ServiceBudget { now: retry_t, deadline: retry_t + Duration::from_millis(10), max_rx_frames: 64 };
    inner.service_background_disable_with_clock(&b2, &mut || clock.now());
    let retried = inner.active_requested_disable_context().expect("retried ctx committed");
    assert_eq!((retried.key, retried.attempt_id, retried.logical_started_at, retried.attempt_started_at), (park_ctx.key, 2, park_ctx.logical_started_at, retry_t));
    assert!(trace.lock().unwrap().installed.is_none());

    // 3. Protective disable supersedes with None context and clears requested-disable state.
    let _ = inner.request_disable_bounded(DisableKind::DisableProtective { reason: DisableProtectiveReason::Thermal });
    assert!(inner.active_requested_disable_context().is_none());
    assert_eq!(trace.lock().unwrap().events.last().copied(), Some(("begin_protective", None)));

    // 4. Watchdog park keeps key; owner_generation advance invalidates it; E-stop bookkeeping mints/installs nothing.
    let (mut inner2, _, trace2) = setup_inner(true, true);
    inner2.begin_park_disable_transition(true, Some(99));
    let wd_ctx = inner2.active_requested_disable_context().expect("watchdog park ctx");
    assert_eq!(wd_ctx.park, Some(RequestedDisablePark { watchdog: true, action_id: Some(99), expected_stop_gen: None }));
    assert_eq!(trace2.lock().unwrap().events, vec![("begin_disable", Some(wd_ctx))]);
    inner2.advance_owner_generation();
    assert!(inner2.active_requested_disable_context().is_none());

    let (mut inner3, _, trace3) = setup_inner(true, true);
    inner3.estop_state.request_and_latch();
    inner3.begin_park_disable_transition(false, Some(77));
    assert!(trace3.lock().unwrap().events.is_empty());
    assert!(inner3.active_requested_disable_context().is_none());
}

#[test]
fn legacy_ws_non_feetech_contracts_and_production_admission_stay_intact() {
    let (mut inner, _clock, trace) = setup_inner(false, true);
    let dl = Instant::now() + Duration::from_secs(2);
    assert!(matches!(inner.begin_disable_torque_transition_legacy(dl).unwrap(), LegacyTorqueStart::Pending { .. }));
    let ws_ctx = inner.active_requested_disable_context().expect("legacy ws ctx");
    assert_eq!((ws_ctx.key.op_seq, ws_ctx.attempt_id), (1, 1));
    assert!(trace.lock().unwrap().installed.is_none());
    trace.lock().unwrap().finish_next_poll = true;
    inner.torque_transition = None;
    assert!(inner.service_legacy_pending_disable());
    assert!(inner.active_requested_disable_context().is_none());
    assert_eq!(trace.lock().unwrap().events, vec![("begin_disable", Some(ws_ctx)), ("poll_torque", Some(ws_ctx))]);

    // Non-Feetech driver (default no-op BoundedTxExt) keeps existing disable contract intact.
    let (mut noop_inner, _, noop_trace) = setup_inner(true, false);
    assert!(noop_inner.begin_disable_torque_transition().unwrap().is_ok());
    assert_eq!(noop_trace.lock().unwrap().events, vec![("begin_disable", None)]);

    // Production Feetech RT admission stays refused (default Err on ArmDriver::supports_rt_executor).
    let transport = crate::transport::mock::MockTransport::new();
    let feetech = crate::driver::FeetechArmDriver::new(transport, vec![1]);
    assert!(feetech.supports_rt_executor().is_err());
}
