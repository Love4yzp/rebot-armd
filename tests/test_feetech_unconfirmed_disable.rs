//! A requested disable the driver cannot prove stays pending (2026-12-02 SO-ARM101: in
//! Fault(BusLoss) a WS torque(false) was acked `is_torqued=false` while all six servos stayed on;
//! Feetech returned `Done(Unconfirmed)` and the supervisor treated it as success).

use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::driver::{
    ArmDriver, ArmDriverError, DisableKind, DriverCapabilities, EnableState, JointTarget,
    TorqueOutcome, TorqueProgress as DrvTorqueProgress,
};
use armd::model::JointState;
use armd::rt_core::broker::{BootId, Capacities, ClientId, Submit, TransitionOp};
use armd::rt_core::ops::{CoreOps, ReleaseFixture, VirtualClock};
use armd::rt_core::broker::Outcome;
use armd::safety::{FaultDetail, FaultKind};
use armd::transport::{MockClock, TransportError};
use armd::{ArmConfig, SupervisorInner};

#[derive(Default)]
struct Ctrl {
    temperature_c: AtomicU32,
    /// Disable writes that still end without proof (`Done(Unconfirmed)`), like a Feetech
    /// job whose six axes never gave two Off replies.
    unproven_left: AtomicUsize,
    disable_calls: AtomicUsize,
}

struct UnprovenDriver {
    dof: usize,
    positions: Vec<f32>,
    enabled: bool,
    clock: MockClock,
    ctrl: Arc<Ctrl>,
    pending: bool,
}

impl UnprovenDriver {
    fn state(&self, p: f32) -> JointState {
        let t = f32::from_bits(self.ctrl.temperature_c.load(Ordering::SeqCst));
        JointState { position: p, velocity: 0.0, torque: 0.0, temperature: t }
    }
    fn age(&self) -> Duration { Duration::from_millis(1) }
}

impl ArmDriver for UnprovenDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            ..DriverCapabilities::default()
        }
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(self.positions.iter().map(|&p| self.state(p)).collect())
    }
    fn read_joint_states_budgeted(&mut self, out: &mut Vec<JointState>, _: Instant, _: u16) -> Result<(u16, bool), ArmDriverError> {
        out.clear();
        for &p in &self.positions { out.push(self.state(p)); }
        Ok((self.dof as u16, false))
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        for &p in &self.positions { out.push(self.state(p)); }
        Some(())
    }
    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> { self.enabled = enable; Ok(()) }
    fn begin_disable_torque_budgeted(&mut self, _: DisableKind, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
        self.ctrl.disable_calls.fetch_add(1, Ordering::SeqCst);
        self.pending = true;
        Ok(DrvTorqueProgress::Pending { wake: self.clock.now() })
    }
    fn begin_torque_budgeted(&mut self, enable: bool, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
        assert!(enable, "disable must route through begin_disable_torque_budgeted");
        self.enabled = true;
        Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn poll_torque_budgeted(&mut self, _: Instant, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
        if !std::mem::take(&mut self.pending) {
            return Err(ArmDriverError::Transport(TransportError::WouldBlock));
        }
        let left = self.ctrl.unproven_left.load(Ordering::SeqCst);
        if left > 0 {
            self.ctrl.unproven_left.store(left - 1, Ordering::SeqCst);
            return Ok(DrvTorqueProgress::Done(TorqueOutcome::Unconfirmed));
        }
        self.enabled = false;
        Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn torque_transition_pending(&self) -> bool { self.pending }
    fn disable_unconfirmed_is_pending(&self) -> bool { true }
    fn is_enabled(&self) -> bool { self.enabled }
    fn enable_state(&self) -> EnableState { if self.enabled { EnableState::Enabled } else { EnableState::Disabled } }
    fn is_feedback_valid(&self) -> bool { true }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(self.age()); self.dof] }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { out.clear(); out.resize(self.dof, Some(self.age())); }
    fn has_driver_fresh_position_api(&self) -> bool { true }
    fn fresh_joint_positions_into(&self, joints: &[usize], max_age: Duration, out: &mut [f32]) -> bool {
        if joints.is_empty() || out.len() < joints.len() || self.age() > max_age { return false; }
        for (dst, &j) in out.iter_mut().zip(joints) { *dst = self.positions[j]; }
        true
    }
    fn clock_now(&self) -> Instant { self.clock.now() }
}

#[test]
fn unconfirmed_requested_disable_stays_pending_through_bus_loss() {
    let cfg = ArmConfig { lease_timeout_ms: 60_000, ..ArmConfig::rebot_dm() };
    let mclock = MockClock::new();
    let ctrl = Arc::new(Ctrl::default());
    ctrl.temperature_c.store(33.0f32.to_bits(), Ordering::SeqCst);
    let drv = UnprovenDriver {
        dof: cfg.dof,
        positions: cfg.resting_positions().to_vec(),
        enabled: false,
        clock: mclock.clone(),
        ctrl: Arc::clone(&ctrl),
        pending: false,
    };
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.rt_executor_owned = true;
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.prewarm_rt_buffers();
    let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
        inner,
        BootId(42),
        Capacities { commands: 8, plans: 1, replies: 16 },
        VirtualClock::from_mock_clock(mclock.clone()),
    );
    let a0 = fx.core.authority(&fx.ctx(fx.now()));
    b.submit(ClientId(1), 1, a0, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn)).unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    assert!(fx.core.is_torqued);
    assert!(matches!(fx.step().transition_ended, Some((_, Outcome::Completed))));

    fx.core.safety.latch(FaultKind::BusLoss, FaultDetail::BusLoss);
    // Writes ignored: the first window and the next retries end without proof.
    ctrl.unproven_left.store(usize::MAX, Ordering::SeqCst);
    let a1 = fx.core.authority(&fx.ctx(fx.now()));
    b.submit(ClientId(1), 2, a1, fx.now() + Duration::from_secs(1), Submit::Transition(TransitionOp::TorqueOff)).unwrap();
    let mut ended = None;
    let t0 = mclock.now();
    while mclock.now().saturating_duration_since(t0) < Duration::from_secs(1) {
        let report = fx.step();
        ended = ended.or(report.transition_ended.map(|(_, outcome)| outcome));
        if let Some((_, result)) = report.command { assert!(result.is_ok(), "torque-off refused: {result:?}"); }
    }
    assert!(matches!(ended, Some(Outcome::Failed("FEEDBACK_UNCONFIRMED"))), "unproven torque-off must end unconfirmed: {ended:?}");
    assert!(fx.core.is_torqued, "torque reported off without proof");
    assert!(fx.core.disable_pending);
    assert!(fx.core.safety.has_latched_fault_kind(FaultKind::BusLoss));
    let first = ctrl.disable_calls.load(Ordering::SeqCst);
    assert!((5..=8).contains(&first), "initial write plus one retry per 200 ms, got {first}");

    // One axis still withholds its second Off reply on the next window.
    ctrl.unproven_left.store(1, Ordering::SeqCst);
    let t1 = mclock.now();
    while ctrl.unproven_left.load(Ordering::SeqCst) > 0 && mclock.now().saturating_duration_since(t1) < Duration::from_millis(400) {
        let _ = fx.step();
    }
    assert_eq!(ctrl.unproven_left.load(Ordering::SeqCst), 0);
    assert!(fx.core.is_torqued && fx.core.disable_pending, "partial proof keeps the disable pending");

    // Six Off replies: the next retry proves the disable and retries stop.
    let t2 = mclock.now();
    while fx.core.disable_pending && mclock.now().saturating_duration_since(t2) < Duration::from_millis(400) {
        let _ = fx.step();
    }
    assert!(!fx.core.disable_pending, "retry must end once every axis proves off");
    assert!(!fx.core.is_torqued);
    let calls = ctrl.disable_calls.load(Ordering::SeqCst);
    for _ in 0..30 { let _ = fx.step(); }
    assert_eq!(ctrl.disable_calls.load(Ordering::SeqCst), calls, "no retries after proof");
}
