//! Protective (thermal) disable stays pending until proven (2026-12-02 SO-ARM101 S4 soak:
//! DisableUnconfirmed stopped the retries and armd held torque for ~45 min).

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::driver::{
    ArmDriver, ArmDriverError, DisableKind, DriverCapabilities, EnableState, JointTarget,
    TorqueOutcome, TorqueProgress as DrvTorqueProgress,
};
use armd::model::JointState;
use armd::rt_core::broker::{BootId, Capacities, ClientId, Submit, TransitionOp};
use armd::rt_core::ops::{CoreOps, ReleaseFixture, VirtualClock};
use armd::safety::{FaultCode, FaultKind};
use armd::transport::{MockClock, TransportError};
use armd::{ArmConfig, SafetyState, SupervisorInner};

#[derive(Default)]
struct Ctrl {
    temperature_c: AtomicU32,
    /// Verification replies dropped: protective disables never confirm, feedback goes stale.
    replies_dropped: AtomicBool,
    protective_calls: AtomicUsize,
}

struct ThermalDriver {
    dof: usize,
    positions: Vec<f32>,
    enabled: bool,
    clock: MockClock,
    ctrl: Arc<Ctrl>,
}

impl ThermalDriver {
    fn state(&self, p: f32) -> JointState {
        let t = f32::from_bits(self.ctrl.temperature_c.load(Ordering::SeqCst));
        JointState { position: p, velocity: 0.0, torque: 0.0, temperature: t }
    }
    fn age(&self) -> Duration {
        if self.ctrl.replies_dropped.load(Ordering::SeqCst) { Duration::from_millis(900) } else { Duration::from_millis(1) }
    }
}

impl ArmDriver for ThermalDriver {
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
    fn begin_disable_torque_budgeted(&mut self, kind: DisableKind, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
        if matches!(kind, DisableKind::DisableProtective { .. }) {
            self.ctrl.protective_calls.fetch_add(1, Ordering::SeqCst);
        }
        if self.ctrl.replies_dropped.load(Ordering::SeqCst) {
            return Err(ArmDriverError::Transport(TransportError::WouldBlock));
        }
        self.enabled = false;
        Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn begin_torque_budgeted(&mut self, enable: bool, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
        assert!(enable, "disable must route through begin_disable_torque_budgeted");
        self.enabled = true;
        Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn poll_torque_budgeted(&mut self, _: Instant, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
        Err(ArmDriverError::Transport(TransportError::WouldBlock))
    }
    fn torque_transition_pending(&self) -> bool { false }
    fn is_enabled(&self) -> bool { self.enabled }
    fn enable_state(&self) -> EnableState { if self.enabled { EnableState::Enabled } else { EnableState::Disabled } }
    fn is_feedback_valid(&self) -> bool { !self.ctrl.replies_dropped.load(Ordering::SeqCst) }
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
fn protective_thermal_disable_retries_through_bus_loss_until_proven() {
    let cfg = ArmConfig { lease_timeout_ms: 60_000, ..ArmConfig::rebot_dm() };
    let mclock = MockClock::new();
    let ctrl = Arc::new(Ctrl::default());
    ctrl.temperature_c.store(33.0f32.to_bits(), Ordering::SeqCst);
    let drv = ThermalDriver {
        dof: cfg.dof,
        // Away from rest: the cut is a moving one, not a rest-pose disable.
        positions: cfg.resting_positions().iter().map(|p| p + 0.3).collect(),
        enabled: false,
        clock: mclock.clone(),
        ctrl: Arc::clone(&ctrl),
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

    // Thermal trip with every verification reply dropped: feedback ages, BusLoss latches.
    ctrl.replies_dropped.store(true, Ordering::SeqCst);
    ctrl.temperature_c.store(80.0f32.to_bits(), Ordering::SeqCst);
    let t0 = mclock.now();
    while mclock.now().saturating_duration_since(t0) < Duration::from_millis(600) {
        let _ = fx.step();
    }
    assert!(fx.core.safety.has_latched_fault_kind(FaultKind::ThermalTrip));
    assert!(fx.core.safety.has_latched_fault_code(FaultCode::DriverWriteFailed), "DisableUnconfirmed exposed");
    let burst = ctrl.protective_calls.load(Ordering::SeqCst);
    assert!(burst >= 1);
    // Later samples are cool and BusLoss is latched; the cut must keep retrying at a bounded rate.
    ctrl.temperature_c.store(33.0f32.to_bits(), Ordering::SeqCst);
    let t1 = mclock.now();
    while mclock.now().saturating_duration_since(t1) < Duration::from_secs(2) {
        let _ = fx.step();
        assert!(matches!(fx.core.safety.state(), SafetyState::Fault(_)), "motion stays inhibited");
    }
    let slow = ctrl.protective_calls.load(Ordering::SeqCst) - burst;
    assert!((5..=11).contains(&slow), "2 s at one retry per 200 ms, got {slow}");
    assert!(fx.core.disable_pending);

    // Replies return: the next retry proves every axis off and ends the retry without a client command.
    ctrl.replies_dropped.store(false, Ordering::SeqCst);
    let t2 = mclock.now();
    while fx.core.disable_pending && mclock.now().saturating_duration_since(t2) < Duration::from_millis(400) {
        let _ = fx.step();
    }
    assert!(!fx.core.disable_pending, "retry must end once the axes prove off");
    assert!(!fx.core.is_torqued);
    let calls = ctrl.protective_calls.load(Ordering::SeqCst);
    for _ in 0..30 { let _ = fx.step(); }
    assert_eq!(ctrl.protective_calls.load(Ordering::SeqCst), calls, "no retries after proof");
}
