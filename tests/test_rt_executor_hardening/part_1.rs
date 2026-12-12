#[path = "../mit_support/mod.rs"]
mod mit_support;

use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use armd::diagnostics::alloc::TimedAlloc;
use armd::driver::{BusRecoveryExt, JointModeExt, MitExt,
    is_estop_inhibited, ArmDriver, ArmDriverError, DamiaoArmDriver, DriverCapabilities, EnableState,
    GripperPosForce, JointMode, JointTarget, TorqueOutcome, TorqueProgress,
};
use armd::driver::rt_contract::testing::arm_executor;
use armd::model::{ArmConfig, JointState};
use armd::protocol::damiao::DamiaoLimits;
use armd::rt_core::broker::{ClientId, Outcome, Reply, RequestId, Submit, TransitionOp};
use armd::rt_core::executor::{ExecutorConfig, PanicPolicy, PersistTestHooks, RtExecutorHandle};
use armd::rt_core::urgent::EstopGate;
use armd::safety::{FaultCode, FaultReason, SafetyError, SafetyManager, SafetyState, RETIRED_STATE_CAPACITY};
use armd::sim_driver::{SimArmDriver, SimCommand, SimState};

#[path = "../common/sim_bootstrap.rs"]
mod sim_bootstrap;
use armd::supervisor::{ArmSupervisor, PanicDisableOutcome, PreemptError};
use armd::tracking::JointTrackingConfig;
use armd::transport::{CanFrame, CanTransport, DriverClock, MockCanTransport, MockClock, TransportError};
use mit_support::FakeBus;

#[global_allocator]
static ALLOC: TimedAlloc = TimedAlloc;

fn dm_limits() -> Vec<DamiaoLimits> {
    ArmConfig::rebot_dm()
        .damiao_ranges
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect()
}

async fn wait_until_async(timeout: Duration, mut pred: impl FnMut() -> bool) {
    let deadline = Instant::now() + timeout;
    while !pred() {
        assert!(Instant::now() < deadline, "condition timed out after {timeout:?}");
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

fn inject_panic_after_enable() -> (Arc<AtomicBool>, Arc<dyn Fn() + Send + Sync>) {
    let trigger = Arc::new(AtomicBool::new(false));
    let publish_trigger = trigger.clone();
    let panic_hook = Arc::new(move || {
        assert!(
            !publish_trigger.swap(false, Ordering::AcqRel),
            "simulated RT executor panic before publishing"
        );
    });
    (trigger, panic_hook)
}

fn submit_broker_transition(handle: &RtExecutorHandle, seq: u64, op: TransitionOp) -> RequestId {
    let snap = handle.planning_snapshot().expect("planning_snapshot");
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut broker = handle.broker().lock().unwrap();
    broker
        .submit(ClientId(1), seq, snap.authority, deadline, Submit::Transition(op))
        .expect("submit transition")
}

#[path = "../common/broker_wait.rs"]
mod broker_wait;
use broker_wait::wait_broker_terminal;

#[test]
fn broker_reply_selection_preserves_refusals_and_ignores_other_requests() {
    use armd::rt_core::broker::{ActionId, CommandRefusalDetail};
    use broker_wait::select_reply;

    let request = RequestId(3);
    let terminal = |r: Reply| matches!(r, Reply::Terminal { .. }).then_some(r);
    let refused = Reply::Refused {
        request, code: "PLAN_STALE", detail: Some(CommandRefusalDetail::StartDrifted),
    };
    let ack = Reply::Ack { request, commit_seq: 7, action: Some(ActionId(2)) };
    let done = Reply::Terminal { request, action: ActionId(2), outcome: Outcome::Completed, children: 0 };
    assert_eq!(select_reply(request, ack, terminal), None);
    assert_eq!(select_reply(request, done, terminal), Some(Ok(done)));
    assert_eq!(select_reply(RequestId(4), done, terminal), None);
    assert_eq!(select_reply(RequestId(4), refused, terminal), None);
    assert_eq!(select_reply(request, refused, terminal), Some(Err(refused)));
    assert_eq!(select_reply(request, refused, Some), Some(Ok(refused)));
    assert_eq!(select_reply(request, ack, Some), Some(Ok(ack)));
}

/// Clock wrapper that optionally triggers a hook (e.g., latching E-stop) inside `sleep()`.
#[derive(Clone)]
struct HookClock {
    inner: MockClock,
    on_sleep: Option<Arc<dyn Fn() + Send + Sync>>,
    sleeps: Arc<AtomicUsize>,
}

impl DriverClock for HookClock {
    fn clock_id(&self) -> u64 { self.inner.clock_id() }
    fn now(&self) -> Instant { self.inner.now() }
    fn sleep(&self, d: Duration) {
        self.sleeps.fetch_add(1, Ordering::SeqCst);
        if let Some(ref hook) = self.on_sleep {
            hook();
        }
        self.inner.sleep(d);
    }
    fn yield_now(&self) { self.inner.yield_now() }
}

/// Controllable CAN wrapper over `FakeBus` for deterministic WouldBlock + flush E-stop injection.
#[derive(Clone)]
struct FaultInjectBus {
    inner: FakeBus,
    clock: HookClock,
    tx_calls: Arc<AtomicUsize>,
    flush_calls: Arc<AtomicUsize>,
    would_block_first_n: Arc<AtomicUsize>,
    estop_on_tx_ordinal: Option<(Arc<AtomicU64>, Arc<AtomicUsize>)>,
}

impl FaultInjectBus {
    fn new(inner: FakeBus, clock: HookClock) -> Self {
        Self {
            inner,
            clock,
            tx_calls: Arc::new(AtomicUsize::new(0)),
            flush_calls: Arc::new(AtomicUsize::new(0)),
            would_block_first_n: Arc::new(AtomicUsize::new(0)),
            estop_on_tx_ordinal: None,
        }
    }
}

impl CanTransport for FaultInjectBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(Arc::new(self.clock.clone())) }
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let ord = self.tx_calls.fetch_add(1, Ordering::SeqCst) + 1;
        let wb = self.would_block_first_n.load(Ordering::SeqCst);
        if ord <= wb {
            return Err(TransportError::WouldBlock);
        }
        let r = self.inner.transmit(frame);
        if let Some((ref ctr, ref target)) = self.estop_on_tx_ordinal {
            let t = target.load(Ordering::SeqCst);
            if t > 0 && ord == t {
                ctr.fetch_add(1, Ordering::SeqCst);
            }
        }
        r
    }
    fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> { self.inner.receive_timestamped() }
    fn flush(&mut self) -> Result<(), TransportError> {
        self.flush_calls.fetch_add(1, Ordering::SeqCst);
        self.inner.flush()
    }
    fn supports_bounded_flush(&self) -> bool { true }
    fn supports_nonblocking_rt(&self) -> bool { true }
}

// ============================================================================
// 1 & 2. Damiao legacy mode-restore retry E-stop gate + final flush E-stop check
// ============================================================================

#[test]
fn damiao_legacy_mode_restore_retry_and_final_target_flush_respect_estop_gate() {
    let base_clock = MockClock::new();

    // (a) Legacy mode-restore retry (`rt_no_sleep == false`): 1st transmit returns WouldBlock,
    // E-stop latches inside the 100 us retry sleep -> attempt 2 MUST NOT transmit, flush MUST NOT run,
    // and `begin_torque(true)` returns `EstopInhibited`!
    let raw_r = FakeBus::with_clock(&dm_limits(), base_clock.clone());
    raw_r.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let estop_req_r = Arc::new(AtomicU64::new(0));
    let estop_app_r = Arc::new(AtomicU64::new(0));
    let latch_hook = estop_req_r.clone();
    let hook_clock = HookClock {
        inner: base_clock.clone(),
        on_sleep: Some(Arc::new(move || {
            latch_hook.fetch_add(1, Ordering::SeqCst);
        })),
        sleeps: Arc::new(AtomicUsize::new(0)),
    };
    let bus_r = FaultInjectBus::new(raw_r.clone(), hook_clock.clone());
    let mut drv_r = DamiaoArmDriver::new_without_timeout_check(bus_r.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap()
        .with_gripper_pos_force(GripperPosForce {
            joint: 6,
            current_raw: 1500,
            close_speed_rad_s: 1.0,
            closed_rad: -0.2,
            open_rad: 0.6,
            calibrated: true,
            ceiling_torque_nm: Some(1.0),
            torque_reference: Some("bench".into()),
        })
        .unwrap();
    drv_r.set_estop_gate(EstopGate::new(estop_req_r.clone(), estop_app_r));
    drv_r.read_joint_states().unwrap();
    // Establish an empty-queue receive bound before pushing fresh J7 feedback so
    // `fresh_measured_position(6)` passes and `begin_torque(true)` enters `write_modes_send`.
    raw_r.with(|s| s.push_all_feedback());
    drv_r.read_joint_states().unwrap();
    // Legacy path (`rt_no_sleep` remains false); inject WouldBlock on attempt 1 of mode restore.
    bus_r.tx_calls.store(0, Ordering::SeqCst);
    bus_r.flush_calls.store(0, Ordering::SeqCst);
    hook_clock.sleeps.store(0, Ordering::SeqCst);
    bus_r.would_block_first_n.store(1, Ordering::SeqCst);
    let err = drv_r.begin_torque(true).unwrap_err();
    assert!(is_estop_inhibited(&err), "expected EstopInhibited on retry pause E-stop, got {err:?}");
    assert_eq!(hook_clock.sleeps.load(Ordering::SeqCst), 1, "expected exactly one 100us retry sleep");
    assert_eq!(bus_r.tx_calls.load(Ordering::SeqCst), 1, "retry attempt 2 must NOT transmit after E-stop");
    assert_eq!(bus_r.flush_calls.load(Ordering::SeqCst), 0, "flush must NOT run after retry E-stop");
    assert!(!drv_r.torque_transition_pending());

    // Legacy `set_joint_modes` rollback:
    // - While E-stop is latched (`abort_flag = true`), CTRL_MODE writes are `ModeWrite` and are
    //   refused with 0 TX frames (no mode register changes during latched E-stop).
    // - Once the E-stop latch is cleared, `set_joint_modes` still retries through `WouldBlock`
    //   and succeeds on the off-tick legacy path.
    let raw_gc = FakeBus::with_clock(&dm_limits(), base_clock.clone());
    raw_gc.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let gc_clock = HookClock {
        inner: base_clock.clone(),
        on_sleep: None,
        sleeps: Arc::new(AtomicUsize::new(0)),
    };
    let bus_gc = FaultInjectBus::new(raw_gc.clone(), gc_clock.clone());
    let mut drv_gc = DamiaoArmDriver::new_without_timeout_check(bus_gc.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let hold = vec![JointTarget::position(0.0); 7];
    // Enter MIT mode on J1..J6 first (like gravity_comp), then latch E-stop and attempt rollback.
    let mit_modes = vec![
        JointMode::Mit, JointMode::Mit, JointMode::Mit,
        JointMode::Mit, JointMode::Mit, JointMode::Mit,
        JointMode::Position,
    ];
    drv_gc.read_joint_states().unwrap();
    drv_gc.set_joint_modes(&mit_modes, &hold).unwrap();
    let gc_req = Arc::new(AtomicU64::new(1));
    let gc_app = Arc::new(AtomicU64::new(1));
    let gc_abort = Arc::new(AtomicBool::new(true));
    drv_gc.set_estop_gate(EstopGate::new(gc_req, gc_app));
    drv_gc.set_abort_flag(gc_abort.clone());
    // Refresh fresh feedback (empty-queue boundary + state).
    drv_gc.read_joint_states().unwrap();
    raw_gc.with(|s| s.push_all_feedback());
    drv_gc.read_joint_states().unwrap();
    bus_gc.tx_calls.store(0, Ordering::SeqCst);
    gc_clock.sleeps.store(0, Ordering::SeqCst);
    let pos_modes = vec![JointMode::Position; 7];
    let latched_err = drv_gc
        .set_joint_modes(&pos_modes, &hold)
        .expect_err("latched E-stop must refuse CTRL_MODE rollback writes");
    assert!(is_estop_inhibited(&latched_err), "expected EstopInhibited, got {latched_err:?}");
    assert_eq!(bus_gc.tx_calls.load(Ordering::SeqCst), 0, "latched rollback must transmit 0 CTRL_MODE frames");

    // After latch clearance, legacy off-tick rollback retries WouldBlock and succeeds.
    gc_abort.store(false, Ordering::SeqCst);
    bus_gc.would_block_first_n.store(1, Ordering::SeqCst);
    drv_gc
        .set_joint_modes(&pos_modes, &hold)
        .expect("legacy gravity-comp exit set_joint_modes retries WouldBlock after latch clear");
    assert!(gc_clock.sleeps.load(Ordering::SeqCst) >= 1, "legacy gravity-comp exit should retry WouldBlock");

    // (b1) Normal PosVel target batch: E-stop arrives during the 7th (final) target transmit ->
    // `write_joint_targets` MUST return `EstopInhibited` and skip `can.flush()` (`flush_calls == 0`)!
    let raw_t = FakeBus::with_clock(&dm_limits(), base_clock.clone());
    raw_t.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let estop_req_t = Arc::new(AtomicU64::new(0));
    let estop_app_t = Arc::new(AtomicU64::new(0));
    let t_clock = HookClock { inner: base_clock.clone(), on_sleep: None, sleeps: Arc::new(AtomicUsize::new(0)) };
    let trig_t = Arc::new(AtomicUsize::new(0));
    let mut bus_t = FaultInjectBus::new(raw_t.clone(), t_clock);
    bus_t.estop_on_tx_ordinal = Some((estop_req_t.clone(), trig_t.clone()));
    let mut drv_t = DamiaoArmDriver::new_without_timeout_check(bus_t.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_t.set_estop_gate(EstopGate::new(estop_req_t.clone(), estop_app_t));
    drv_t.read_joint_states().unwrap();
    drv_t.check_mapping_ranges();
    drv_t.set_torque(true).unwrap();
    bus_t.tx_calls.store(0, Ordering::SeqCst);
    bus_t.flush_calls.store(0, Ordering::SeqCst);
    estop_req_t.store(0, Ordering::SeqCst);
    trig_t.store(7, Ordering::SeqCst); // latches during final frame #7!
    let targets = vec![JointTarget::position(0.0); 7];
    let err_t = drv_t.write_joint_targets(&targets).unwrap_err();
    assert!(is_estop_inhibited(&err_t), "final-frame E-stop must return EstopInhibited, got {err_t:?}");
    assert_eq!(bus_t.tx_calls.load(Ordering::SeqCst), 7);
    assert_eq!(bus_t.flush_calls.load(Ordering::SeqCst), 0, "can.flush() must be skipped on final-frame E-stop");

    // (b2) Fenced MIT target batch: E-stop arrives during the 7th (final) target transmit ->
    // `write_joint_targets` MUST skip `can.flush()`, trip the MIT fence, and return `EstopInhibited`!
    let raw_f = FakeBus::with_clock(&dm_limits(), base_clock.clone());
    raw_f.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let estop_req_f = Arc::new(AtomicU64::new(0));
    let estop_app_f = Arc::new(AtomicU64::new(0));
    let f_clock = HookClock { inner: base_clock.clone(), on_sleep: None, sleeps: Arc::new(AtomicUsize::new(0)) };
    let trig_f = Arc::new(AtomicUsize::new(0));
    let mut bus_f = FaultInjectBus::new(raw_f.clone(), f_clock);
    bus_f.estop_on_tx_ordinal = Some((estop_req_f.clone(), trig_f.clone()));
    let mut drv_f = DamiaoArmDriver::new_without_timeout_check(bus_f.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_f.set_estop_gate(EstopGate::new(estop_req_f.clone(), estop_app_f));
    drv_f.read_joint_states().unwrap();
    drv_f.check_mapping_ranges();
    drv_f.set_torque(true).unwrap();
    drv_f.set_mit_deadline_fence(Some(Duration::from_millis(45)), Duration::from_millis(10));
    bus_f.tx_calls.store(0, Ordering::SeqCst);
    bus_f.flush_calls.store(0, Ordering::SeqCst);
    estop_req_f.store(0, Ordering::SeqCst);
    trig_f.store(7, Ordering::SeqCst); // latches during final frame #7!
    let err_f = drv_f.write_joint_targets(&targets).unwrap_err();
    assert!(is_estop_inhibited(&err_f), "fenced final-frame E-stop must return EstopInhibited, got {err_f:?}");
    assert_eq!(bus_f.tx_calls.load(Ordering::SeqCst), 7);
    assert_eq!(bus_f.flush_calls.load(Ordering::SeqCst), 0, "fenced can.flush() must be skipped on final-frame E-stop");
    assert!(drv_f.mit_fence_trip().is_some(), "interrupted fenced batch must trip MIT fence");
}

// ============================================================================
// 3. Bounded multi-slot off-thread fault reclamation + fail-closed when full
// ============================================================================

#[test]
fn safety_multi_slot_off_thread_reclaim_preserves_consecutive_faults_and_fails_closed_when_full() {
    let mut sm = SafetyManager::new();
    sm.set_off_thread_reclaim(true);

    // (a) Consecutive faults (`Other(String)` -> `ThermalTrip` -> `ClearFault`) without draining in between:
    // neither slot overwrites the other, and `clear_fault` + popping retired arcs does 0 alloc/free!
    sm.trigger_fault_coded(FaultCode::Other, FaultReason::Other("sole-ref hardware fault".into()));
    let hw_arc_weak = Arc::downgrade(&sm.state_arc());
    sm.trigger_fault_coded(
        FaultCode::ThermalTrip,
        FaultReason::ThermalTrip { joint_idx: 0, temperature: 95.0, limit: 85.0 },
    );
    assert!(hw_arc_weak.upgrade().is_some(), "consecutive ThermalTrip must NOT drop previous heap Fault");
    assert_eq!(sm.retired_state_arcs_len(), 1);

    armd::diagnostics::alloc::time_this_thread();
    let _ = armd::diagnostics::alloc::take();
    let cleared = sm.clear_fault().expect("clear_fault succeeds while reclaim ring has room");
    let first = sm.pop_retired_state_arc();
    let second = sm.pop_retired_state_arc();
    let clear_allocs = armd::diagnostics::alloc::take();
    assert_eq!(cleared, SafetyState::Idle);
    assert_eq!(clear_allocs.calls, 0, "clear_fault + pop_retired_state_arc must do 0 alloc/free: {clear_allocs:?}");
    assert!(matches!(first.as_deref(), Some(SafetyState::Fault(FaultReason::Other(s))) if s == "sole-ref hardware fault"));
    assert!(matches!(second.as_deref(), Some(SafetyState::Fault(FaultReason::ThermalTrip { .. }))));
    assert_eq!(sm.retired_state_arcs_len(), 0);
    drop(first);
    drop(second);
    assert!(hw_arc_weak.upgrade().is_none(), "retired Fault dropped cleanly once released off-thread");

    // (b) Fill all `RETIRED_STATE_CAPACITY` (16) slots + latch a 17th heap Fault -> FAIL CLOSED!
    let mut weaks = Vec::new();
    for i in 0..RETIRED_STATE_CAPACITY {
        sm.trigger_fault_coded(FaultCode::Other, FaultReason::Other(format!("fault-{i}")));
        weaks.push(Arc::downgrade(&sm.state_arc()));
        sm.clear_fault().unwrap();
    }
    assert!(sm.retired_state_arcs_full());
    assert_eq!(sm.retired_state_arcs_len(), RETIRED_STATE_CAPACITY);

    sm.trigger_fault_coded(FaultCode::Other, FaultReason::Other("latched-17".into()));
    let latched_weak = Arc::downgrade(&sm.state_arc());

    // `clear_fault()` MUST fail closed: keep `latched-17` faulted and drop 0 retired arcs!
    let err = sm.clear_fault().unwrap_err();
    assert!(matches!(err, SafetyError::ClearFaultRejected(_)), "expected ClearFaultRejected when full, got {err:?}");
    assert!(matches!(sm.state(), SafetyState::Fault(FaultReason::Other(s)) if s == "latched-17"));
    assert_eq!(sm.retired_state_arcs_len(), RETIRED_STATE_CAPACITY);
    assert!(weaks.iter().all(|w| w.upgrade().is_some()), "no queued Fault Arc may be overwritten/dropped");

    // Heap-bearing faults (`Other(String)` and `JointLimitExceeded { joint_name: String }`) while full:
    //   - `trigger_fault_coded_lazy` MUST NOT invoke the closure (0 alloc / 0 free!)
    //   - `try_trigger_fault_coded` with a prebuilt heap FaultReason MUST return `Err((epoch, reason))`
    //     without freeing `reason` on the RT thread (0 alloc / 0 free until dropped off-measurement!)
    assert!(!sm.can_accept_fault_transition());
    let ep_before = sm.epoch_id();
    let lazy_called = AtomicBool::new(false);
    let prebuilt_other = FaultReason::Other("prebuilt-heap-other-payload".into());
    let prebuilt_jl = FaultReason::JointLimitExceeded {
        joint_idx: 2,
        joint_name: "prebuilt_joint_3_elbow".into(),
        value: 3.1,
        min: -2.0,
        max: 2.0,
    };
    let _ = armd::diagnostics::alloc::take();
    let ep_after_lazy = sm.trigger_fault_coded_lazy(FaultCode::Other, || {
        lazy_called.store(true, Ordering::SeqCst);
        FaultReason::Other("must-never-allocate".into())
    });
    let res_other = sm.try_trigger_fault_coded(FaultCode::Other, prebuilt_other);
    let res_jl = sm.try_trigger_fault_coded(FaultCode::JointLimit, prebuilt_jl);
    let ep_after_th = sm.trigger_fault_coded(
        FaultCode::ThermalTrip,
        FaultReason::ThermalTrip { joint_idx: 1, temperature: 96.0, limit: 85.0 },
    );
    let overflow_allocs = armd::diagnostics::alloc::take();
    assert!(!lazy_called.load(Ordering::SeqCst), "lazy closure must not run when reclaim queue is full");
    assert!(ep_after_lazy > ep_before);
    assert!(ep_after_th > ep_after_lazy);
    assert_eq!(
        overflow_allocs.calls, 0,
        "fail-closed lazy/fallible heap fault transitions while full must do 0 alloc/free: {overflow_allocs:?}"
    );
    let (_, ret_other) = res_other.expect_err("try_trigger_fault_coded must return Err when full");
    let (_, ret_jl) = res_jl.expect_err("try_trigger_fault_coded(JointLimit) must return Err when full");
    drop(ret_other);
    drop(ret_jl);
    assert!(matches!(sm.state(), SafetyState::Fault(FaultReason::Other(s)) if s == "latched-17"));
    assert!(latched_weak.upgrade().is_some());

    // Draining 1 slot off-thread restores room so `clear_fault()` now succeeds!
    let popped = sm.pop_retired_state_arc().unwrap();
    drop(popped);
    assert_eq!(sm.clear_fault().unwrap(), SafetyState::Idle);
    sm.drain_retired_state_arcs_off_thread();
    assert!(latched_weak.upgrade().is_none());
}

// ============================================================================
// 4. PositionLead enable completion on a sub-release wake: 0 alloc / 0 free
// ============================================================================

#[path = "../mit_support/scripted_clock.rs"]
mod scripted_clock;
use scripted_clock::ScriptedClock;
use armd::rt_core::executor::ExecutorClock;

struct DelayedWakeDriver {
    dof: usize,
    clock: Arc<ScriptedClock>,
    confirm_delay: Duration,
    states: Vec<JointState>,
    enabled: bool,
    pending: Option<(bool, Instant)>,
}

impl DelayedWakeDriver {
    fn new(dof: usize, clock: Arc<ScriptedClock>, confirm_delay: Duration) -> Self {
        Self {
            dof,
            clock,
            confirm_delay,
            states: vec![
                JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 };
                dof
            ],
            enabled: false,
            pending: None,
        }
    }
}

armd::memory_rt_ext!(DelayedWakeDriver);

impl ArmDriver for DelayedWakeDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn enable_state(&self) -> EnableState { if self.enabled { EnableState::Enabled } else { EnableState::Disabled } }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> { Ok(self.states.clone()) }
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        out.clear();
        out.extend_from_slice(&self.states);
        Ok(())
    }
    fn read_joint_states_budgeted(&mut self, out: &mut Vec<JointState>, _: Instant, _: u16) -> Result<(u16, bool), ArmDriverError> {
        self.read_joint_states_into(out)?;
        Ok((self.dof as u16, false))
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.extend_from_slice(&self.states);
        Some(())
    }
    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.enabled = enabled;
        Ok(())
    }
    fn begin_torque(&mut self, enabled: bool) -> Result<TorqueProgress, ArmDriverError> {
        let ready_at = self.clock.now() + self.confirm_delay;
        self.pending = Some((enabled, ready_at));
        Ok(TorqueProgress::Pending { wake: ready_at })
    }
    fn begin_torque_budgeted(&mut self, enabled: bool, _: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.begin_torque(enabled)
    }
    fn poll_torque(&mut self, _: Instant) -> Result<TorqueProgress, ArmDriverError> {
        let Some((enabled, ready_at)) = self.pending else {
            return Err(ArmDriverError::Protocol("no transition".into()));
        };
        if self.clock.now() >= ready_at {
            self.pending = None;
            self.enabled = enabled;
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
        } else {
            Ok(TorqueProgress::Pending { wake: ready_at })
        }
    }
    fn poll_torque_budgeted(&mut self, deadline: Instant, _: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.poll_torque(deadline)
    }
    fn torque_transition_pending(&self) -> bool { self.pending.is_some() }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn clock_now(&self) -> Instant { self.clock.now() }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { self.enabled }
    fn fresh_joint_positions_into(&self, joints: &[usize], max_age: Duration, out: &mut [f32]) -> bool {
        if joints.is_empty() || out.len() < joints.len() || Duration::from_millis(1) > max_age {
            return false;
        }
        for (dst, &j) in out.iter_mut().zip(joints.iter()) {
            let Some(s) = self.states.get(j) else {
                return false;
            };
            if !s.position.is_finite() {
                return false;
            }
            *dst = s.position;
        }
        true
    }
    fn feedback_all_within(&self, dof: usize, _: Duration) -> bool { dof == self.dof }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { out.clear(); out.resize(self.dof, Some(Duration::from_millis(1))); }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) { out.clear(); out.resize(self.dof, Some(1)); }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) { out.clear(); out.resize(self.dof, Some(self.clock.now())); }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) { out.clear(); out.resize(self.dof, Some(self.clock.now())); }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) { out.clear(); }
    fn feedback_queue_bounds_into(&self, out: &mut Vec<Option<Instant>>) { out.clear(); }
    fn motor_status_into(&self, out: &mut Vec<u8>) -> bool { out.clear(); out.resize(self.dof, u8::from(self.enabled)); true }
    fn joint_loads_into(&self, out: &mut Vec<f32>) -> bool { out.clear(); false }
    armd::ext_accessors!(joint_mode);
}
impl armd::driver::JointModeExt for DelayedWakeDriver { fn take_recovery_writes_into(&mut self, out: &mut Vec<usize>) { out.clear(); } }

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn position_lead_enable_completion_on_sub_release_wake_does_zero_allocs() {
    let mut cfg = ArmConfig::rebot_dm();
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true; // PositionLead on all 6 arm joints (no MIT joints -> admitted by RT gate!)
    cfg.joint_tracking = Some(jt);

    const PERIOD_NS: u64 = 10_000_000;
    const CONFIRM_NS: u64 = 14_000_000;
    let clock = ScriptedClock::new();
    let drv = DelayedWakeDriver::new(7, clock.clone(), Duration::from_nanos(CONFIRM_NS));
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.register_ws_connection(1).await.unwrap();
    let mut exec_cfg = ExecutorConfig::for_tests(Duration::from_nanos(PERIOD_NS));
    exec_cfg.alloc_timing = true;
    let hooks = PersistTestHooks { clock: Some(clock.clone()), ..Default::default() };
    let handle = sup.start_executor_with_hooks(exec_cfg, hooks).await.expect("PositionLead profile admitted");
    clock.advance_and_park(4 * PERIOD_NS, 5 * PERIOD_NS, Duration::from_secs(1));
    assert_eq!(handle.stats().steps.load(Ordering::Relaxed), 4);

    // Enable, invalidate the tracking buffers, then re-enable and reuse them. Stop
    // at each 14 ms confirmation before a periodic release can complete it instead.
    let ops = [TransitionOp::TorqueOn, TransitionOp::TorqueOff, TransitionOp::TorqueOn];
    for (index, op) in ops.into_iter().enumerate() {
        let deadline = Instant::now() + Duration::from_secs(2);
        let wakes = handle.stats().completed_wakes.load(Ordering::Acquire);
        let authority = sup.hub().latest().unwrap().owner.authority_at(clock.now());
        let req = handle.broker().lock().unwrap().submit(
            ClientId(1), index as u64 + 1, authority,
            clock.now() + Duration::from_secs(5), Submit::Transition(op),
        ).unwrap();
        let release = (5 + 2 * index as u64) * PERIOD_NS;
        let wake = release + CONFIRM_NS;
        let remaining = || deadline.saturating_duration_since(Instant::now());
        clock.advance_and_park(wake, release + 2 * PERIOD_NS, remaining());
        assert_eq!(wait_broker_terminal(&handle, req, remaining()), Outcome::Completed);
        assert!(Instant::now() < deadline, "transition {req:?} exceeded the test deadline");
        assert_eq!(clock.now_ns(), wake, "missing sub-release wake for {req:?}");
        assert_eq!(handle.stats().completed_wakes.load(Ordering::Acquire), wakes + 1);
        assert_eq!(handle.stats().wake_alloc_calls.load(Ordering::Relaxed), 0, "{req:?}");
    }
    handle.stop_and_join();
}

// ============================================================================
// 5 & 6. SimArmDriver single transport writer + non-blocking RT reads
// ============================================================================

struct PollCountingSim {
    addr: String,
    stop: Arc<AtomicBool>,
    polls_seen: Arc<AtomicUsize>,
    thread: Option<thread::JoinHandle<()>>,
}

impl PollCountingSim {
    fn start(dof: usize, init_q: Vec<f32>) -> Self {
        let sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let addr = format!("udp://{}", sock.local_addr().unwrap());
        sock.set_read_timeout(Some(Duration::from_millis(10))).unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let polls_seen = Arc::new(AtomicUsize::new(0));
        let (stop_c, polls_c) = (stop.clone(), polls_seen.clone());
        let thread = thread::spawn(move || {
            let mut buf = [0u8; 4096];
            let mut seq = 0u64;
            let mut ack = 0u64;
            let mut enable_seq = 0u64;
            let mut hello_nonce = None;
            let mut enabled = false;
            let mut peer = None;
            while !stop_c.load(Ordering::Acquire) {
                if let Ok((n, from)) = sock.recv_from(&mut buf) {
                    let Ok(cmd) = serde_json::from_slice::<SimCommand>(&buf[..n]) else { continue };
                    if cmd.kind == "hello" {
                        hello_nonce = Some(cmd.seq);
                        peer = Some(from);
                    } else if cmd.kind == "poll" {
                        polls_c.fetch_add(1, Ordering::SeqCst);
                    } else if cmd.kind == "cmd"
                        && cmd.seq > ack
                        && cmd.session == Some(1)
                        && cmd.writer_id == Some(1)
                    {
                        ack = cmd.seq;
                        if let Some(en) = cmd.enable {
                            enable_seq = cmd.seq;
                            enabled = en;
                        }
                    }
                }
                // Real simulator telemetry continues during the read-only startup survey.
                let Some(peer) = peer else { continue };
                seq += 1;
                let state = SimState {
                    v: 2,
                    kind: "state".into(),
                    session: 1,
                    writer_id: 1,
                    hello_nonce,
                    seq,
                    applied_seq: ack,
                    enable_seq,
                    modes: vec![armd::sim_driver::SimMode::PosVel; dof],
                    mode_seq: vec![0; dof],
                    enabled,
                    q: init_q.clone(),
                    dq: vec![0.0; dof],
                    tau: vec![0.1; dof],
                    temp: vec![30.0; dof],
                    loads: None,
                    t: seq as f64 * 0.01,
                };
                if let Ok(bytes) = serde_json::to_vec(&state) {
                    let _ = sock.send_to(&bytes, peer);
                }
            }
        });
        Self { addr, stop, polls_seen, thread: Some(thread) }
    }
}

impl Drop for PollCountingSim {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(t) = self.thread.take() { let _ = t.join(); }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sim_driver_rt_single_transport_writer_and_nonblocking_under_contended_rx_lock() {
    let init_q = vec![0.05, -0.02, 0.02, -0.02, 0.02, -0.02, 0.0];

    // (a) Single transport writer under RT executor (through `ZeroOffsetDriver` delegation):
    // after `start_executor`, `armd-sim-rx` sends ZERO keepalive polls across > 120 ms idle
    // while `armd-control` sends keepalive polls and keeps fresh feedback alive!
    let sim = PollCountingSim::start(7, init_q.clone());
    let drv = SimArmDriver::connect(&sim.addr, 7).unwrap();
    let rx_keepalives = drv.rx_keepalives_counter();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg.alloc_timing = true;
    let handle = sup.start_executor(cfg).await.unwrap();

    // Wait 1 step so `set_rt_mode(true)` has completed before snapshotting counters.
    wait_until_async(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 3).await;
    let rx_ka_at_handoff = rx_keepalives.load(Ordering::Acquire);
    let sim_polls_at_handoff = sim.polls_seen.load(Ordering::Acquire);

    // Stay completely idle (torque off, no commands) for 130 ms (> 6x the 20 ms keepalive period).
    tokio::time::sleep(Duration::from_millis(130)).await;

    assert_eq!(
        rx_keepalives.load(Ordering::Acquire),
        rx_ka_at_handoff,
        "armd-sim-rx must send 0 keepalive datagrams after RT ownership transfer"
    );
    let owner_polls = sim.polls_seen.load(Ordering::Acquire) - sim_polls_at_handoff;
    assert!(
        owner_polls >= 3,
        "RT owner (armd-control) must transmit keepalive polls during idle periods (saw {owner_polls})"
    );
    let obs = sup.observation().await.unwrap();
    assert!(obs.feedback_valid, "owner-driven keepalives must keep simulator feedback fresh");
    assert!((obs.positions[0] - 0.05).abs() < 1e-3);
    handle.stop_and_join();

    // (b) Non-blocking under contended RX mutex: hold the RX mutex on a helper thread while BOTH
    // direct `read_joint_states_budgeted` AND live RT executor releases continue advancing on schedule!
    let sim_b = PollCountingSim::start(7, init_q.clone());
    let mut drv_b = SimArmDriver::connect(&sim_b.addr, 7).unwrap();
    let rx_lock_b = drv_b.test_rx_lock_handle();
    drv_b.set_rt_mode(true);
    let mut states = Vec::with_capacity(7);
    let mut ages = Vec::with_capacity(7);
    let mut age_ms = Vec::with_capacity(7);
    let mut instants = Vec::with_capacity(7);
    let mut status = Vec::with_capacity(7);
    let deadline = Instant::now() + Duration::from_secs(2);
    drv_b.rt_ext_mut().unwrap().begin_release(armd::driver::rt_contract::ReleaseIo {
        release_seq: 1,
        tx_cutoff: deadline,
        rx_remaining: 0,
        tx_remaining: 3,
    });
    loop {
        drv_b.read_joint_states_budgeted(&mut states, Instant::now() + Duration::from_millis(5), 64).unwrap();
        if drv_b.is_feedback_valid() && (states[0].position - 0.05).abs() < 1e-3 {
            break;
        }
        assert!(Instant::now() < deadline, "sim_b feedback did not arrive");
        thread::sleep(Duration::from_millis(5));
    }

    // Hold `shared` mutex from another thread while calling `&mut self` (`read_joint_states_budgeted`)
    // AND `&self` RT methods -> MUST return immediately without blocking and do 0 alloc/free!
    let (held_tx, held_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (rel_tx, rel_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let holder = thread::spawn(move || {
        let _g = rx_lock_b.lock();
        let _ = held_tx.send(());
        let _ = rel_rx.recv();
    });
    held_rx.recv_timeout(Duration::from_secs(2)).unwrap();

    armd::diagnostics::alloc::time_this_thread();
    let _ = armd::diagnostics::alloc::take();
    let t0 = Instant::now();
    drv_b.read_joint_states_budgeted(&mut states, Instant::now() + Duration::from_millis(5), 64).unwrap();
    assert_eq!(drv_b.enable_state(), EnableState::Disabled);
    assert!(drv_b.is_feedback_valid());
    assert!(drv_b.feedback_all_within(7, Duration::from_secs(1)));
    assert_eq!(drv_b.rejected_datagrams(), 0);
    drv_b.feedback_ages_into(&mut ages);
    drv_b.feedback_age_ms_into(&mut age_ms);
    drv_b.feedback_instants_into(&mut instants);
    assert!(drv_b.motor_status_into(&mut status));
    let elapsed = t0.elapsed();
    let allocs = armd::diagnostics::alloc::take();
    rel_tx.send(()).unwrap();
    holder.join().unwrap();
    assert!(elapsed < Duration::from_millis(10), "RT reads blocked behind RX lock: {elapsed:?}");
    assert_eq!(allocs.calls, 0, "contended RT reads allocated: {allocs:?}");
    assert!((states[0].position - 0.05).abs() < 1e-3);
    assert_eq!(ages.len(), 7);
    assert_eq!(status, vec![0u8; 7]);

    drv_b.rt_ext_mut().unwrap().end_release();

    // (b2) Suspend the RX writer during a keepalive and request RT ownership.
    let mut drv_ka = SimArmDriver::connect(&sim_b.addr, 7).unwrap();
    let ka_guard = drv_ka.test_hold_rx_keepalive();
    let (done_tx, done_rx) = std::sync::mpsc::sync_channel(1);
    let handoff_thread = thread::spawn(move || {
        drv_ka.set_rt_mode(true);
        done_tx.send(drv_ka).ok();
    });
    let mut drv_ka = done_rx.recv_timeout(Duration::from_secs(1))
        .expect("set_rt_mode(true) must return while RX keepalive is in flight");
    handoff_thread.join().unwrap();
    use armd::driver::RtWriterState;
    assert_eq!(drv_ka.rt_writer_state(), RtWriterState::Unconfirmed);
    drv_ka.rt_ext_mut().unwrap().begin_release(armd::driver::rt_contract::ReleaseIo {
        release_seq: 1,
        tx_cutoff: Instant::now() + Duration::from_secs(1),
        rx_remaining: 0,
        tx_remaining: 1,
    });
    let polls_before = drv_ka.rx_keepalives_sent();
    assert!(matches!(
        drv_ka.write_joint_targets(&std::array::from_fn::<_, 7, _>(|_| JointTarget::position(0.0))),
        Err(ArmDriverError::TxDeferred { .. })
    ));
    let _ = drv_ka.read_joint_states().unwrap();
    assert_eq!(drv_ka.owner_keepalives_sent(), 0);
    assert_eq!(drv_ka.rx_keepalives_sent(), polls_before);

    drop(ka_guard);
    assert_eq!(drv_ka.rt_writer_state(), RtWriterState::Confirmed);
    drv_ka.write_joint_targets(&std::array::from_fn::<_, 7, _>(|_| JointTarget::position(0.0))).unwrap();
    drv_ka.rt_ext_mut().unwrap().end_release();
    for _ in 0..3 {
        drv_ka.set_rt_mode(false);
        let guard = drv_ka.test_hold_rx_keepalive();
        drv_ka.set_rt_mode(true);
        assert_eq!(drv_ka.rt_writer_state(), RtWriterState::Unconfirmed);
        drop(guard);
        assert_eq!(drv_ka.rt_writer_state(), RtWriterState::Confirmed);
    }

    // (c) Live RT executor releases continue advancing while the RX mutex is held continuously!
    let sim_c = PollCountingSim::start(7, init_q);
    let drv_c = SimArmDriver::connect(&sim_c.addr, 7).unwrap();
    let rx_lock_c = drv_c.test_rx_lock_handle();
    let sup_c = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_c)));
    sup_c.set_lease_enabled(false).await;
    let h_c = sup_c.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
    wait_until_async(Duration::from_secs(2), || {
        h_c.observation().is_ok_and(|o| o.feedback_valid && (o.positions[0] - 0.05).abs() < 1e-3)
    })
    .await;
    let (h2_tx, h2_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (r2_tx, r2_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let holder_c = thread::spawn(move || {
        let _g = rx_lock_c.lock();
        let _ = h2_tx.send(());
        let _ = r2_rx.recv();
    });
    h2_rx.recv_timeout(Duration::from_secs(2)).unwrap();
    let steps_before = h_c.stats().steps.load(Ordering::Relaxed);
    wait_until_async(Duration::from_secs(1), || {
        h_c.stats().steps.load(Ordering::Relaxed) >= steps_before + 8
    })
    .await;
    r2_tx.send(()).unwrap();
    holder_c.join().unwrap();
    h_c.stop_and_join();
}

// ============================================================================
// 5. Fresh Damiao enable_state Unknown, shutdown gate refusal, and panic disable
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn damiao_fresh_unknown_shutdown_gate_and_panic_disable_paths() {
    let feedback_frame = |id: u8, state: u8| {
        CanFrame::new_standard(0x10 + id as u16, &[state << 4 | id, 0x80, 0, 0x80, 0x08, 0, 30, 32]).unwrap()
    };

    // (a) Fresh Damiao driver with no feedback MUST NOT report Disabled; partial feedback is still Unknown.
    let mut fresh = DamiaoArmDriver::new_without_timeout_check(MockCanTransport::new(), vec![1, 2]);
    assert_eq!(fresh.enable_state(), EnableState::Unknown, "fresh Damiao driver without feedback must be Unknown");
    fresh.can_mut().provide_rx_frame(feedback_frame(1, 0));
    fresh.read_joint_states().unwrap();
    assert_eq!(
        fresh.enable_state(),
        EnableState::Unknown,
        "partial startup feedback must not report Disabled"
    );
    fresh.can_mut().provide_rx_frame(feedback_frame(2, 0));
    fresh.read_joint_states().unwrap();
    assert_eq!(
        fresh.enable_state(),
        EnableState::Disabled,
        "telemetry reports Disabled once all motors report fresh state=0"
    );

    // On a frozen MockClock, begin_torque(false) stays Pending across bounded 20 ms repeats.
    let frozen_clock = MockClock::new();
    let frozen_bus = FakeBus::with_clock(&dm_limits(), frozen_clock.clone());
    frozen_bus.with(|s| {
        s.immediate_replies = false;
        s.push_all_feedback();
    });
    let mut frozen_drv = DamiaoArmDriver::new_without_timeout_check(frozen_bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    frozen_drv.read_joint_states().unwrap();
    assert_eq!(
        frozen_drv.enable_state(),
        EnableState::Disabled,
        "fresh state-0 feedback from all motors reports Disabled telemetry"
    );
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    frozen_drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    for step in 0..3 {
        if step > 0 {
            frozen_clock.advance(Duration::from_millis(10));
        }
        frozen_bus.with(|s| s.push_all_feedback());
        frozen_drv.read_joint_states().unwrap();
    }
    let prog = frozen_drv.begin_torque(false).unwrap();
    assert!(matches!(prog, TorqueProgress::Pending { .. }));
    assert!(frozen_drv.torque_transition_pending());
    let prog0 = frozen_drv.poll_torque(frozen_clock.now() + Duration::from_millis(50)).unwrap();
    assert!(matches!(prog0, TorqueProgress::Pending { .. }));
    frozen_clock.advance(Duration::from_millis(20));
    let prog2 = frozen_drv.poll_torque(frozen_clock.now() + Duration::from_millis(50)).unwrap();
    assert!(matches!(prog2, TorqueProgress::Pending { .. }));
    frozen_clock.advance(Duration::from_millis(20));
    let prog3 = frozen_drv.poll_torque(frozen_clock.now() + Duration::from_millis(50)).unwrap();
    assert_eq!(prog3, TorqueProgress::Done(TorqueOutcome::Confirmed));
    assert!(!frozen_drv.torque_transition_pending());
    assert_eq!(frozen_drv.enable_state(), EnableState::Disabled);

    // (b) Shutdown gate refuses until accepted disable sets torque_intent = Off (Legacy + Executor).
    let bus_gate = FakeBus::new(&dm_limits());
    bus_gate.with(|s| {
        for m in &mut s.motors {
            m.silent = true;
        }
    });
    let drv_gate = DamiaoArmDriver::new_without_timeout_check(bus_gate.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let sup_gate = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_gate)));
    sup_gate.set_lease_enabled(false).await;
    assert!(!sup_gate.shutdown_ready().await, "shutdown_ready must refuse fresh Damiao Unknown state");
    assert!(
        !sup_gate.request_shutdown().await.unwrap(),
        "request_shutdown must refuse Unknown state before any feedback arrives"
    );

    // Keep the executor fixture's commissioning survey independent of the
    // unanswered read-only polls in the legacy fixture above.
    let bus_gate = FakeBus::new(&dm_limits());
    let drv_gate = DamiaoArmDriver::new_without_timeout_check(bus_gate.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let sup_gate = ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_gate));
    sup_gate.set_lease_enabled(false).await;
    let h_gate = sup_gate
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    wait_until_async(Duration::from_secs(1), || h_gate.stats().steps.load(Ordering::Relaxed) >= 3).await;
    bus_gate.with(|s| s.motors.iter_mut().for_each(|motor| motor.silent = true));
    assert!(
        !sup_gate.shutdown_ready().await,
        "executor shutdown_ready must continue refusing Unknown with silent motors"
    );
    assert!(
        !sup_gate.request_shutdown().await.unwrap(),
        "executor request_shutdown must refuse Unknown until disable feedback arrives"
    );
    // Once state-0 feedback arrives from every motor, shutdown gate confirms.
    bus_gate.with(|s| {
        for m in &mut s.motors {
            m.silent = false;
        }
        s.push_all_feedback();
    });
    // A second shutdown signal starts ProcessExit disable after the refusal.
    let _ = sup_gate.request_shutdown().await.unwrap();
    wait_until_async(Duration::from_secs(1), || {
        h_gate.shutdown_ready().unwrap_or(false)
    })
    .await;
    assert!(sup_gate.request_shutdown().await.unwrap());
    h_gate.shutdown_and_join().unwrap();

    // (c) Executor panic path issues disable frames (CMD_DISABLE) to all 7 motors on virtual bus and confirms.
    let bus_panic = FakeBus::new(&dm_limits());
    bus_panic.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv_panic = DamiaoArmDriver::new_without_timeout_check(bus_panic.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_panic.read_joint_states().unwrap();
    drv_panic.check_mapping_ranges();
    let sup_panic = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_panic)));
    sup_panic.set_lease_enabled(false).await;
    sup_panic.register_ws_connection(1).await.unwrap();

    let mut cfg_panic = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg_panic.panic_policy = PanicPolicy::StopExecutor;
    let (panic_trigger, before_publish) = inject_panic_after_enable();
    let hooks_panic = PersistTestHooks { before_publish: Some(before_publish), ..Default::default() };
    let h_panic = sup_panic.start_executor_with_hooks(cfg_panic, hooks_panic).await.unwrap();
    arm_executor(&h_panic).await;
    assert!(bus_panic.with(|s| s.motors.iter().all(|m| m.enabled)));
    bus_panic.clear_log();
    panic_trigger.store(true, Ordering::Release);
    wait_until_async(Duration::from_secs(2), || h_panic.is_in_safe_hold()).await;
    assert!(sup_panic.e_stop_latched.load(Ordering::SeqCst));
    assert!(
        bus_panic.with(|s| {
            s.motors.iter().all(|m| m.enabled)
                && !s.tx_log.iter().any(|f| f.data == armd::protocol::damiao::CMD_DISABLE)
        }),
        "DRV-F1: executor panic while energized must enter SAFE-HOLD without disabling torque"
    );
    let h_panic_em = h_panic.clone();
    let outcome_panic = tokio::task::spawn_blocking(move || h_panic_em.emergency_disable_and_join())
        .await
        .unwrap();
    assert_eq!(outcome_panic, PanicDisableOutcome::Confirmed);
    let (all_disabled, disable_ids) = bus_panic.with(|s| {
        let ids: Vec<u32> = s
            .tx_log
            .iter()
            .filter(|f| f.data == armd::protocol::damiao::CMD_DISABLE)
            .map(|f| f.id)
            .collect();
        (s.motors.iter().all(|m| !m.enabled), ids)
    });
    assert!(all_disabled, "all 7 virtual motors must be disabled by ProcessExit from SAFE-HOLD");
    for motor_id in 1u32..=7 {
        assert!(
            disable_ids.contains(&motor_id),
            "missing CMD_DISABLE frame for motor {motor_id} in ProcessExit tx_log: {disable_ids:?}"
        );
    }
    h_panic.stop_and_join();

    // (d) Executor panic with completely silent motors enters SAFE-HOLD (0 disables on bus loss),
    // and deliberate ProcessExit disable stays bounded within timeout (never hangs).
    let bus_silent = FakeBus::new(&dm_limits());
    bus_silent.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv_silent = DamiaoArmDriver::new_without_timeout_check(bus_silent.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_silent.read_joint_states().unwrap();
    drv_silent.check_mapping_ranges();
    let sup_silent = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_silent)));
    sup_silent.set_lease_enabled(false).await;
    sup_silent.register_ws_connection(1).await.unwrap();
    let mut cfg_silent = ExecutorConfig::for_tests(Duration::from_millis(5));
    cfg_silent.panic_policy = PanicPolicy::StopExecutor;
    let (panic_trigger, before_publish) = inject_panic_after_enable();
    let h_silent = sup_silent
        .start_executor_with_hooks(cfg_silent, PersistTestHooks { before_publish: Some(before_publish), ..Default::default() })
        .await
        .unwrap();
    arm_executor(&h_silent).await;
    bus_silent.with(|s| {
        for motor in &mut s.motors {
            motor.silent = true;
        }
    });
    bus_silent.clear_log();
    panic_trigger.store(true, Ordering::Release);
    wait_until_async(Duration::from_secs(2), || h_silent.is_in_safe_hold()).await;
    assert!(
        bus_silent.with(|s| !s.tx_log.iter().any(|f| f.data == armd::protocol::damiao::CMD_DISABLE)),
        "DRV-F1: bus loss in SAFE-HOLD must not issue CMD_DISABLE"
    );
    let t_silent = Instant::now();
    let h_silent_em = h_silent.clone();
    let _ = tokio::task::spawn_blocking(move || h_silent_em.emergency_disable_and_join())
        .await
        .unwrap();
    assert!(t_silent.elapsed() < Duration::from_millis(1200), "silent ProcessExit disable took {:?}", t_silent.elapsed());
    assert!(
        bus_silent.with(|s| s.tx_log.iter().any(|f| f.data == armd::protocol::damiao::CMD_DISABLE)),
        "silent ProcessExit disable path must still issue CMD_DISABLE frames"
    );
    h_silent.stop_and_join();

    // (e) Legacy panic disable helper issues disable frames on virtual bus and bounds lock contention.
    let bus_leg = FakeBus::new(&dm_limits());
    bus_leg.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv_leg = DamiaoArmDriver::new_without_timeout_check(bus_leg.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_leg.read_joint_states().unwrap();
    drv_leg.check_mapping_ranges();
    let sup_leg = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_leg)));
    sup_leg.set_lease_enabled(false).await;
    sup_leg.enable_torque(sup_leg.capture_admission_stamp()).await.unwrap();
    bus_leg.with(|s| s.tx_log.clear());

    let sup_leg_ref = sup_leg.clone();
    sup_leg_ref.authorize_process_exit_for_test();
    let outcome = tokio::task::spawn_blocking(move || {
        sup_leg_ref.attempt_legacy_panic_disable(Duration::from_millis(250))
    })
    .await
    .unwrap();
    assert_eq!(outcome, PanicDisableOutcome::Confirmed);
    assert!(bus_leg.with(|s| s.motors.iter().all(|m| !m.enabled)));
    assert!(bus_leg.with(|s| {
        (1u32..=7).all(|id| s.tx_log.iter().any(|f| f.id == id && f.data == armd::protocol::damiao::CMD_DISABLE))
    }));

    // Held supervisor write lock -> bounded TimedOut without blocking indefinitely.
    let _hold = sup_leg.inner().write().await;
    let sup_leg_timeout = sup_leg.clone();
    let t_to = Instant::now();
    let outcome_to = tokio::task::spawn_blocking(move || {
        sup_leg_timeout.attempt_legacy_panic_disable(Duration::from_millis(60))
    })
    .await
    .unwrap();
    assert_eq!(outcome_to, PanicDisableOutcome::TimedOut);
    assert!(t_to.elapsed() < Duration::from_millis(400), "bounded timeout overran: {:?}", t_to.elapsed());
}

// ============================================================================
// 6. SimArmDriver pending-E-stop send gate & pre-publish maintenance ordering
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sim_driver_estop_gate_and_pre_publish_maintenance_ordering() {
    // (a) Direct SimArmDriver UDP peer capturing every outbound "cmd" datagram.
    let peer = UdpSocket::bind("127.0.0.1:0").unwrap();
    peer.set_read_timeout(Some(Duration::from_millis(40))).unwrap();
    let (mut drv, _) = sim_bootstrap::connect(&peer, 3, 1);
    let req = Arc::new(AtomicU64::new(0));
    let app = Arc::new(AtomicU64::new(0));
    let latched = Arc::new(AtomicBool::new(false));
    drv.set_estop_gate(EstopGate::new(req.clone(), app.clone()));
    drv.set_abort_flag(latched.clone());

    let drain_cmds = |sock: &UdpSocket| -> Vec<SimCommand> {
        let mut cmds = Vec::new();
        let mut buf = [0u8; 4096];
        let until = Instant::now() + Duration::from_millis(45);
        while Instant::now() < until {
            let rem = until.saturating_duration_since(Instant::now());
            let _ = sock.set_read_timeout(Some(rem.max(Duration::from_millis(1))));
            match sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    if let Ok(cmd) = serde_json::from_slice::<SimCommand>(&buf[..n]) {
                        if cmd.kind == "cmd" {
                            cmds.push(cmd);
                        }
                    }
                }
                Err(_) => break,
            }
        }
        cmds
    };
    let _ = drain_cmds(&peer);

    // Exercise the EXACT post-serialization pre-send gate inside `send_ref`: E-stop is clear
    // (`req == 0, latched == false`) before every driver entry point so all early checks pass,
    // and the hook injects E-stop strictly AFTER JSON serialization and right BEFORE the final
    // gate + `send_nonblocking`!
    let targets = [JointTarget::position(0.1), JointTarget::position(0.2), JointTarget::position(0.3)];
    let hook_hits = Arc::new(AtomicUsize::new(0));
    {
        let req_h = req.clone();
        let hits = hook_hits.clone();
        drv.set_before_send_hook(Some(Arc::new(move || {
            hits.fetch_add(1, Ordering::SeqCst);
            req_h.store(1, Ordering::SeqCst);
        })));
    }
    let err_t = drv.write_joint_targets(&targets).unwrap_err();
    assert!(is_estop_inhibited(&err_t), "expected EstopInhibited at final target send gate: {err_t:?}");
    assert_eq!(hook_hits.load(Ordering::SeqCst), 1, "must reach post-serialization send_ref boundary");

    // Reset E-stop before `set_joint_modes`; hook injects pending E-stop after serialization ->
    // 0 datagrams sent AND modes restored to Position!
    req.store(0, Ordering::SeqCst);
    let err_m = drv
        .set_joint_modes(&[JointMode::Mit, JointMode::Mit, JointMode::Mit], &targets)
        .unwrap_err();
    assert!(is_estop_inhibited(&err_m), "expected EstopInhibited at final set_joint_modes gate: {err_m:?}");
    assert_eq!(hook_hits.load(Ordering::SeqCst), 2, "must reach post-serialization send_ref boundary");
    assert!(
        drv.max_command_velocity(0).is_some(),
        "post-serialization E-stop refusal in set_joint_modes must restore joint modes"
    );

    // Reset E-stop before `begin_torque(true)`; hook injects latched E-stop after serialization ->
    // 0 datagrams sent AND no pending torque transition!
    req.store(0, Ordering::SeqCst);
    {
        let latched_h = latched.clone();
        let hits = hook_hits.clone();
        drv.set_before_send_hook(Some(Arc::new(move || {
            hits.fetch_add(1, Ordering::SeqCst);
            latched_h.store(true, Ordering::SeqCst);
        })));
    }
    let err_en = drv.begin_torque(true).unwrap_err();
    assert!(is_estop_inhibited(&err_en), "expected EstopInhibited at final enable send gate: {err_en:?}");
    assert_eq!(hook_hits.load(Ordering::SeqCst), 3, "must reach post-serialization send_ref boundary");
    assert!(!drv.torque_transition_pending(), "refused enable must not leave pending torque transition");
    assert!(
        drain_cmds(&peer).is_empty(),
        "zero UDP cmd datagrams may be transmitted when E-stop arrives after serialization"
    );

    // Requested disable (`begin_torque(false)`) without a calibrated rest-pose gate / fresh rest
    // feedback is refused by Rule A′ when E-stop arrives right before `send_nonblocking`, whereas
    // `DisableProtective` (thermal / process-exit) is NEVER inhibited even when BOTH pending and
    // latched E-stop arrive right before `send_nonblocking`!
    {
        let req_h = req.clone();
        let latched_h = latched.clone();
        let hits = hook_hits.clone();
        drv.set_before_send_hook(Some(Arc::new(move || {
            hits.fetch_add(1, Ordering::SeqCst);
            req_h.store(1, Ordering::SeqCst);
            latched_h.store(true, Ordering::SeqCst);
        })));
    }
    req.store(0, Ordering::SeqCst);
    latched.store(false, Ordering::SeqCst);
    let err_dis_req = drv.begin_torque(false).unwrap_err();
    assert!(
        matches!(err_dis_req, armd::driver::ArmDriverError::TorqueOffWouldDrop),
        "DisableRequested without rest pose must fail closed under E-stop: {err_dis_req:?}"
    );
    assert_eq!(hook_hits.load(Ordering::SeqCst), 4);
    assert!(
        drain_cmds(&peer).is_empty(),
        "zero UDP cmd datagrams may be transmitted when DisableRequested is refused"
    );
    let _ = drv
        .begin_disable_torque(armd::driver::DisableKind::DisableProtective {
            reason: armd::driver::DisableProtectiveReason::Thermal,
        })
        .unwrap();
    assert_eq!(hook_hits.load(Ordering::SeqCst), 5);
    let dis_cmds = drain_cmds(&peer);
    assert_eq!(dis_cmds.len(), 1, "protective disable cmd must still transmit under E-stop: {dis_cmds:?}");
    assert_eq!(dis_cmds[0].enable, Some(false));
    assert!(dis_cmds[0].targets.is_none());

    // Initially enabled driver against a peer that becomes disabled while E-stop stays latched:
    // a hold target packet MUST omit `enable` (preserving the peer's torque state) so it NEVER
    // re-energizes a disabled or restarted peer under latched E-stop!
    let peer2 = UdpSocket::bind("127.0.0.1:0").unwrap();
    peer2.set_read_timeout(Some(Duration::from_millis(80))).unwrap();
    let (mut drv2, _) = sim_bootstrap::connect(&peer2, 3, 1);
    let req2 = Arc::new(AtomicU64::new(0));
    let app2 = Arc::new(AtomicU64::new(0));
    let latched2 = Arc::new(AtomicBool::new(false));
    drv2.set_estop_gate(EstopGate::new(req2.clone(), app2.clone()));
    drv2.set_abort_flag(latched2.clone());

    // 1. Enable torque and have peer acknowledge `enabled: true`.
    let mut buf2 = [0u8; 4096];
    let _ = drv2.begin_torque(true).unwrap();
    let (en_cmd, armd_addr) = loop {
        let (n, from) = peer2.recv_from(&mut buf2).expect("peer2 recv enable cmd");
        if let Ok(cmd) = serde_json::from_slice::<SimCommand>(&buf2[..n]) {
            if cmd.kind == "cmd" {
                break (cmd, from);
            }
        }
    };
    assert_eq!(en_cmd.enable, Some(true));
    let mut peer_enabled = en_cmd.enable.unwrap_or(false);
    assert!(peer_enabled);
    let ack_state = SimState {
        v: 2,
        kind: "state".into(),
        session: 1,
        writer_id: 1,
        hello_nonce: None,
        seq: 2,
        applied_seq: en_cmd.seq,
        enable_seq: en_cmd.seq,
        modes: vec![armd::sim_driver::SimMode::PosVel; 3],
        mode_seq: vec![0; 3],
        enabled: true,
        q: vec![0.0; 3],
        dq: vec![0.0; 3],
        tau: vec![0.0; 3],
        temp: vec![30.0; 3],
        loads: None,
        t: 0.01,
    };
    peer2.send_to(&serde_json::to_vec(&ack_state).unwrap(), armd_addr).unwrap();
    let confirm_deadline = Instant::now() + Duration::from_millis(500);
    while drv2.torque_transition_pending() {
        assert!(Instant::now() < confirm_deadline, "sim enable confirmation timed out");
        let _ = drv2.poll_torque(Instant::now() + Duration::from_millis(20)).unwrap();
        thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(drv2.enable_state(), EnableState::Enabled);

    // 2. Latch and apply E-stop (`req == app == 1, latched == true`), then peer disables/restarts.
    req2.store(1, Ordering::SeqCst);
    app2.store(1, Ordering::SeqCst);
    latched2.store(true, Ordering::SeqCst);
    peer_enabled = false;
    let _ = drain_cmds(&peer2);

    // Explicit enable is still inhibited by latched E-stop.
    assert!(is_estop_inhibited(&drv2.begin_torque(true).unwrap_err()));
    assert!(drain_cmds(&peer2).is_empty(), "latched E-stop must inhibit enable send");

    // Applied E-stop hold target packet transmits targets WITHOUT `enable`, so the disabled peer
    // preserves `peer_enabled == false` and is NEVER energized by a hold packet!
    drv2.write_joint_targets(&targets).unwrap();
    let hold_cmds = drain_cmds(&peer2);
    assert_eq!(hold_cmds.len(), 1, "applied E-stop hold write must succeed: {hold_cmds:?}");
    assert!(hold_cmds[0].targets.is_some());
    assert_eq!(
        hold_cmds[0].enable,
        None,
        "target hold packet must omit `enable` so it never energizes a disabled peer"
    );
    if let Some(en) = hold_cmds[0].enable {
        peer_enabled = en;
    }
    assert!(
        !peer_enabled,
        "peer that became disabled while E-stop stayed latched must stay disabled after hold packet"
    );

    // (b) Maintenance mutating state runs BEFORE publication: when `request_shutdown()` (refused ->
    // `StopPolicy::EStopLatch` while torqued) or `clear_fault()` returns, the already-published
    // `StateHub` snapshot MUST immediately reflect the new state without waiting for another tick!
    let bus_m = FakeBus::new(&dm_limits());
    bus_m.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv_m = DamiaoArmDriver::new_without_timeout_check(bus_m.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv_m.read_joint_states().unwrap();
    drv_m.check_mapping_ranges();
    let sup_m = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_m)));
    sup_m.set_lease_enabled(false).await;
    sup_m.register_ws_connection(1).await.unwrap();
    // Use a long period (80 ms) so if maintenance had mutated state AFTER Step 6 publish,
    // immediately inspecting `hub().latest()` upon receiving the reply would observe the stale
    // pre-mutation state for up to 80 ms!
    let h_m = sup_m
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(80)))
        .await
        .unwrap();
    let req_on = submit_broker_transition(&h_m, 1, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&h_m, req_on, Duration::from_secs(2)), Outcome::Completed);

    // Refused `request_shutdown` runs `EStopLatch` BEFORE Step 6 publish -> `hub().latest()`
    // IMMEDIATELY reports `SafetyState::EStop` the instant the maintenance reply arrives!
    let seq_before_sd = sup_m.hub().published_seq();
    assert!(!sup_m.request_shutdown().await.unwrap());
    let snap_sd = sup_m.hub().latest().expect("published snapshot after refused request_shutdown");
    assert!(
        snap_sd.meta.seq > seq_before_sd,
        "refused request_shutdown must publish a fresh snapshot before replying ({} <= {})",
        snap_sd.meta.seq,
        seq_before_sd
    );
    assert_eq!(
        snap_sd.obs.safety_state,
        SafetyState::EStop,
        "StateHub snapshot must already reflect EStop when refused request_shutdown replies"
    );

    // `clear_fault` runs BEFORE Step 6 publish -> `hub().latest()` IMMEDIATELY reports `SafetyState::Idle`!
    let seq_before_cf = sup_m.hub().published_seq();
    assert_eq!(sup_m.clear_fault().await.unwrap(), SafetyState::Idle);
    let snap_cf = sup_m.hub().latest().expect("published snapshot after clear_fault");
    assert!(snap_cf.meta.seq > seq_before_cf);
    assert_eq!(
        snap_cf.obs.safety_state,
        SafetyState::Idle,
        "StateHub snapshot must already reflect Idle when clear_fault replies"
    );

    h_m.stop_and_join();
}

// ============================================================================
// 7. Detached shell lease calls refused after executor transfer
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn detached_shell_lease_calls_refuse_after_executor_transfer_without_shadowing_owner() {
    let cfg = ArmConfig { lease_timeout_ms: 5_000, ..ArmConfig::rebot_dm() };
    let sup = Arc::new(ArmSupervisor::new(cfg));
    // Establish an active lease on the real owner BEFORE transferring ownership.
    let (owner_gen, _) = sup.preempt_lease("owner-conn", "owner-client").await.unwrap();
    let owner_epoch = sup.get_observation().await.epoch_id;
    assert!(sup.is_lease_active().await);

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    wait_until_async(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;

    // Every legacy library lease call on the detached shell MUST refuse with an explicit error
    // (or `false` for boolean release/validate) and NEVER create a shadow lease on the shell!
    assert_eq!(
        sup.acquire_lease("shadow-client").await,
        Err(("OWNER_TRANSFERRED".to_string(), 0)),
        "acquire_lease on detached shell must refuse with OWNER_TRANSFERRED"
    );
    assert_eq!(
        sup.preempt_lease("shadow-conn", "shadow-client").await,
        Err(PreemptError::OwnerTransferred),
        "preempt_lease on detached shell must refuse with OwnerTransferred"
    );
    assert_eq!(
        sup.heartbeat("owner-conn", owner_epoch).await,
        Err(SafetyError::OwnerTransferred),
        "heartbeat on detached shell must refuse with OwnerTransferred"
    );
    assert!(
        !sup.release_lease("owner-conn", owner_gen).await,
        "release_lease on detached shell must return false"
    );
    assert!(
        !sup.validate_servo_lease("owner-conn", owner_gen).await,
        "validate_servo_lease on detached shell must return false"
    );

    // Direct `SupervisorInner` calls on the detached shell also refuse and keep shell empty.
    {
        let mut shell = sup.inner().write().await;
        assert_eq!(shell.acquire_lease("direct-shadow"), Err(("OWNER_TRANSFERRED".to_string(), 0)));
        assert_eq!(shell.preempt_lease("direct-shadow", "direct"), Err(PreemptError::OwnerTransferred));
        assert_eq!(shell.heartbeat("owner-conn", owner_epoch), Err(SafetyError::OwnerTransferred));
        assert!(!shell.release_lease("owner-conn", owner_gen));
        assert!(!shell.validate_servo_lease("owner-conn", owner_gen));
        assert!(shell.active_lease.is_none(), "detached shell must never acquire a shadow lease");
    }

    // Meanwhile the real RT owner still holds the original `"owner-client"` lease!
    let obs = sup.observation().await.expect("live observation from RT owner");
    assert_eq!(obs.lease_holder.as_deref(), Some("owner-client"));
    assert!(sup.is_lease_active().await);

    handle.stop_and_join();
    // Once the RT owner has exited, `is_lease_active()` must NOT keep reporting an active lease
    // from the stale final snapshot.
    assert!(
        !sup.is_lease_active().await,
        "exited executor must not report an active lease from stale final snapshot"
    );
}
