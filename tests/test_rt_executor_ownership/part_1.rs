#[path = "../common/mod.rs"]
mod common;
#[path = "../mit_support/mod.rs"]
mod mit_support;

#[global_allocator]
static ALLOC: armd::diagnostics::alloc::TimedAlloc = armd::diagnostics::alloc::TimedAlloc;

use std::net::{SocketAddr, TcpListener, UdpSocket};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread::{self, ThreadId};
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::http::{Request, StatusCode};
use serde_json::json;
use tower::ServiceExt;

use armd::driver::{JointModeExt,
    ArmDriver, ArmDriverError, DamiaoArmDriver, DriverCapabilities, EnableState, FashionStarArmDriver,
    FeetechArmDriver, JointTarget, TorqueOutcome, TorqueProgress,
};
use armd::model::JointState;
use armd::protocol::damiao::DamiaoLimits;
use armd::rt_core::broker::{
    Authority, BootId, Capacities, ClientId, ImmediateOp, Outcome, Reply, RequestId, Submit,
    TransitionOp,
};
use armd::rt_core::config_iface::{ConfigAuthority, ConfigDomain};
use armd::rt_core::executor::{
    assert_not_in_rt_release, in_rt_release, ExecutorClock, ExecutorConfig, MaintenanceOp,
    OwnerError, PanicPolicy, PersistTestHooks, ReleaseGuard, RtExecutorHandle,
};
use armd::rt_core::ids::ArmId;
use armd::rt_core::mailbox::{Refusal, StreamId, TargetFrame, MAX_DOF};
use armd::rt_core::ops::{
    Checkpoint, Committed, CoreOps, HardwarePoll, PlanSlot, PlanningSnapshot, Primitive,
    ReleaseEngine, ReleaseFixture, ServiceBudget,
};
use armd::sim_driver::{SimArmDriver, SimCommand, SimState};
use armd::supervisor::{OWNER_EXECUTOR, OWNER_FAILED, OWNER_LEGACY};
use armd::supervisor_lock::SupervisorLock;
use armd::transport::{CanFrame, CanTransport, DriverClock, MockClock, MockTransport, TransportError};
use armd::{
    create_router_with_auth, ArmConfig, ArmError, ArmSupervisor, OperatorAuth, SafetyState,
    SupervisorInner,
};
use common::INSPECT;
use mit_support::FakeBus;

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
    while Instant::now() < deadline {
        if pred() {
            return;
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    assert!(pred(), "async condition not satisfied within {timeout:?}");
}

// ============================================================================
// Shared test doubles
// ============================================================================

/// Driver double recording every calling `ThreadId` and verifying no Tokio runtime is active
/// once ownership has been handed over to the RT executor.
struct ThreadAuditDriver {
    dof: usize,
    positions: Vec<f32>,
    enabled: bool,
    enforce_rt_context: Arc<AtomicBool>,
    threads: Arc<Mutex<Vec<ThreadId>>>,
    tokio_entered: Arc<AtomicBool>,
    missing_guard: Arc<AtomicBool>,
    write_count: Arc<AtomicUsize>,
    read_count: Arc<AtomicUsize>,
    torque_pending: Option<(bool, Instant)>,
    confirm_delay: Duration,
    clock: Option<Arc<dyn ExecutorClock>>,
}

impl ThreadAuditDriver {
    fn new(dof: usize) -> (
        Self,
        Arc<AtomicBool>,
        Arc<Mutex<Vec<ThreadId>>>,
        Arc<AtomicBool>,
        Arc<AtomicBool>,
        Arc<AtomicUsize>,
        Arc<AtomicUsize>,
    ) {
        let enforce = Arc::new(AtomicBool::new(false));
        let threads = Arc::new(Mutex::new(Vec::with_capacity(1024)));
        let tokio_entered = Arc::new(AtomicBool::new(false));
        let missing_guard = Arc::new(AtomicBool::new(false));
        let writes = Arc::new(AtomicUsize::new(0));
        let reads = Arc::new(AtomicUsize::new(0));
        let drv = Self {
            dof,
            positions: vec![0.0; dof],
            enabled: false,
            enforce_rt_context: enforce.clone(),
            threads: threads.clone(),
            tokio_entered: tokio_entered.clone(),
            missing_guard: missing_guard.clone(),
            write_count: writes.clone(),
            read_count: reads.clone(),
            torque_pending: None,
            confirm_delay: Duration::from_millis(14),
            clock: None,
        };
        (drv, enforce, threads, tokio_entered, missing_guard, writes, reads)
    }

    fn with_clock(mut self, clock: Arc<dyn ExecutorClock>) -> Self {
        self.clock = Some(clock);
        self
    }

    fn now(&self) -> Instant {
        self.clock.as_ref().map_or_else(Instant::now, |c| c.now())
    }

    fn record_access(&self) {
        if self.enforce_rt_context.load(Ordering::Acquire) {
            self.threads.lock().unwrap().push(thread::current().id());
            if tokio::runtime::Handle::try_current().is_ok() {
                self.tokio_entered.store(true, Ordering::SeqCst);
            }
            if !in_rt_release() {
                self.missing_guard.store(true, Ordering::SeqCst);
            }
        }
    }
}

armd::memory_rt_ext!(ThreadAuditDriver);

impl ArmDriver for ThreadAuditDriver {
    armd::memory_rt_ext!(accessors);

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
        self.record_access();
        self.read_count.fetch_add(1, Ordering::Relaxed);
        Ok(self.positions.iter().map(|&p| JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 }).collect())
    }
    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _deadline: Instant,
        _max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.record_access();
        self.read_count.fetch_add(1, Ordering::Relaxed);
        out.clear();
        out.extend(self.positions.iter().map(|&p| JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 }));
        Ok((self.dof as u16, false))
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.extend(self.positions.iter().map(|&p| JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 }));
        Some(())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        self.record_access();
        self.write_count.fetch_add(1, Ordering::Relaxed);
        for (p, t) in self.positions.iter_mut().zip(targets) {
            *p = t.position;
        }
        Ok(())
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        self.record_access();
        self.enabled = enable;
        Ok(())
    }
    fn begin_torque_budgeted(&mut self, enable: bool, _max_rx_frames: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.record_access();
        let wake = self.now() + self.confirm_delay;
        self.torque_pending = Some((enable, wake));
        Ok(TorqueProgress::Pending { wake })
    }
    fn poll_torque_budgeted(
        &mut self,
        _deadline: Instant,
        _max_rx_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.record_access();
        if let Some((enable, ready_at)) = self.torque_pending {
            if self.now() >= ready_at {
                self.enabled = enable;
                self.torque_pending = None;
                return Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
            }
            return Ok(TorqueProgress::Pending { wake: ready_at });
        }
        Err(ArmDriverError::Protocol("no torque transition pending".into()))
    }
    fn torque_transition_pending(&self) -> bool { self.torque_pending.is_some() }
    fn clock_now(&self) -> Instant { self.now() }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { self.enabled }
    fn fresh_joint_positions_into(&self, joints: &[usize], max_age: Duration, out: &mut [f32]) -> bool {
        if joints.is_empty() || out.len() < joints.len() || Duration::from_millis(1) > max_age {
            return false;
        }
        for (dst, &j) in out.iter_mut().zip(joints.iter()) {
            let Some(&p) = self.positions.get(j) else {
                return false;
            };
            if !p.is_finite() {
                return false;
            }
            *dst = p;
        }
        true
    }
    fn enable_state(&self) -> EnableState { if self.enabled { EnableState::Enabled } else { EnableState::Disabled } }
    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        dof == self.dof && Duration::from_millis(1) <= max_age
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::from_millis(1)); self.dof] }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        out.resize(self.dof, Some(Duration::from_millis(1)));
    }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        out.resize(self.dof, Some(1));
    }
    fn feedback_instants(&self) -> Vec<Option<Instant>> { vec![Some(self.now()); self.dof] }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.resize(self.dof, Some(self.now()));
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.resize(self.dof, Some(self.now()));
    }
    fn feedback_seqs(&self) -> Vec<u64> { vec![1; self.dof] }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        out.resize(self.dof, 1);
    }
    fn feedback_queue_bounds_into(&self, out: &mut Vec<Option<Instant>>) { out.clear(); }
    fn joint_loads_into(&self, out: &mut Vec<f32>) -> bool { out.clear(); false }
    fn motor_status_into(&self, out: &mut Vec<u8>) -> bool {
        out.clear();
        out.resize(self.dof, if self.enabled { 1 } else { 0 });
        true
    }
    armd::ext_accessors!(joint_mode);
}
impl armd::driver::JointModeExt for ThreadAuditDriver { fn take_recovery_writes_into(&mut self, out: &mut Vec<usize>) { out.clear(); } }

/// Drop probe recording the `ThreadId` on which `Drop::drop` ran.
struct DropProbe {
    dropped_on: Arc<Mutex<Vec<ThreadId>>>,
}

impl Drop for DropProbe {
    fn drop(&mut self) {
        self.dropped_on.lock().unwrap().push(thread::current().id());
    }
}

/// Clock wrapper counting every `DriverClock::sleep` call (proves 0 retry sleeps in RT mode).
#[derive(Clone)]
struct CountingClock {
    inner: MockClock,
    pauses: Arc<AtomicUsize>,
}

impl DriverClock for CountingClock {
    fn clock_id(&self) -> u64 { self.inner.clock_id() }
    fn now(&self) -> Instant { self.inner.now() }
    fn sleep(&self, d: Duration) {
        self.pauses.fetch_add(1, Ordering::Relaxed);
        self.inner.sleep(d);
    }
    fn yield_now(&self) { self.inner.yield_now(); }
}

/// Counting wrapper over `FakeBus` (or custom CAN transport) to verify exact RX call bounds.
#[derive(Clone)]
struct CountingBus {
    inner: FakeBus,
    rx_calls: Arc<AtomicUsize>,
    supports_flush: bool,
    supports_rt: bool,
    stall_flush: Arc<AtomicBool>,
    clock: Option<MockClock>,
    clock_pauses: Arc<AtomicUsize>,
    estop_on_tx: Option<(Arc<std::sync::atomic::AtomicU64>, usize)>,
    estop_state_on_tx: Option<(Arc<armd::rt_core::urgent::EstopState>, usize)>,
    tx_seen: Arc<AtomicUsize>,
}

impl CountingBus {
    fn new(inner: FakeBus, clock: Option<MockClock>) -> Self {
        Self {
            inner,
            rx_calls: Arc::new(AtomicUsize::new(0)),
            supports_flush: true,
            supports_rt: true,
            stall_flush: Arc::new(AtomicBool::new(false)),
            clock,
            clock_pauses: Arc::new(AtomicUsize::new(0)),
            estop_on_tx: None,
            estop_state_on_tx: None,
            tx_seen: Arc::new(AtomicUsize::new(0)),
        }
    }
}

impl CanTransport for CountingBus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let n = self.tx_seen.fetch_add(1, Ordering::Relaxed) + 1;
        if let Some((req_count, after)) = &self.estop_on_tx {
            if n >= *after {
                req_count.fetch_add(1, Ordering::SeqCst);
            }
        }
        if let Some((state, after)) = &self.estop_state_on_tx {
            if n >= *after {
                state.fetch_add_generation(1, Ordering::SeqCst);
            }
        }
        self.inner.transmit(frame)
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.rx_calls.fetch_add(1, Ordering::Relaxed);
        self.inner.receive()
    }

    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
        self.rx_calls.fetch_add(1, Ordering::Relaxed);
        self.inner.receive_timestamped()
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        if self.stall_flush.load(Ordering::Acquire) {
            if let Some(c) = &self.clock {
                c.advance(Duration::from_millis(10));
            }
            return Err(TransportError::WouldBlock);
        }
        self.inner.flush()
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        self.clock.clone().map(|c| {
            Arc::new(CountingClock {
                inner: c,
                pauses: self.clock_pauses.clone(),
            }) as Arc<dyn DriverClock>
        })
    }

    fn supports_bounded_flush(&self) -> bool {
        self.supports_flush
    }

    fn supports_nonblocking_rt(&self) -> bool {
        self.supports_rt
    }
}

/// Loopback UDP responder for `SimArmDriver` parity tests (always binds `127.0.0.1:0`).
struct LoopbackSim {
    addr: String,
    stop: Arc<AtomicBool>,
    enabled: Arc<AtomicBool>,
    thread: Option<thread::JoinHandle<()>>,
}

impl LoopbackSim {
    fn start(dof: usize, initial_q: Vec<f32>) -> Self {
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        let addr = format!("udp://{}", socket.local_addr().unwrap());
        socket.set_read_timeout(Some(Duration::from_millis(10))).unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let enabled = Arc::new(AtomicBool::new(false));
        let q = Arc::new(Mutex::new(initial_q));
        let (stop_c, enabled_c, q_c) = (stop.clone(), enabled.clone(), q);
        let handle = thread::Builder::new()
            .name("test-sim-udp".into())
            .spawn(move || {
                let mut buf = [0u8; 4096];
                let mut seq = 0u64;
                let mut ack = 0u64;
                let mut enable_seq = 0u64;
                let mut hello_nonce = None;
                let mut peer: Option<SocketAddr> = None;
                let mut last_tx = Instant::now() - Duration::from_secs(1);
                while !stop_c.load(Ordering::Acquire) {
                    if let Ok((n, from)) = socket.recv_from(&mut buf) {
                        peer = Some(from);
                        if let Ok(cmd) = serde_json::from_slice::<SimCommand>(&buf[..n]) {
                            if cmd.kind == "hello" { hello_nonce = Some(cmd.seq); }
                            if cmd.kind == "cmd" && cmd.seq > ack && cmd.session == Some(1) && cmd.writer_id == Some(1) {
                                ack = cmd.seq;
                                if cmd.enable.is_some() { enable_seq = cmd.seq; }
                                if let Some(en) = cmd.enable {
                                    enabled_c.store(en, Ordering::Release);
                                }
                                if let Some(targets) = cmd.targets {
                                    let mut cur = q_c.lock().unwrap();
                                    for (i, t) in targets.iter().enumerate().take(dof) {
                                        cur[i] = match t {
                                            armd::sim_driver::SimTarget::PosVel { q, .. } => *q,
                                            armd::sim_driver::SimTarget::Mit { q, .. } => *q,
                                        };
                                    }
                                }
                            }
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
                                enabled: enabled_c.load(Ordering::Acquire),
                                q: q_c.lock().unwrap().clone(),
                                dq: vec![0.0; dof],
                                tau: vec![0.0; dof],
                                temp: vec![30.0; dof],
                                loads: None,
                                t: seq as f64 * 0.005,
                            };
                            if let Ok(bytes) = serde_json::to_vec(&state) {
                                let _ = socket.send_to(&bytes, from);
                                last_tx = Instant::now();
                            }
                        }
                    } else if let Some(p) = peer {
                        if last_tx.elapsed() >= Duration::from_millis(5) {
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
                                enabled: enabled_c.load(Ordering::Acquire),
                                q: q_c.lock().unwrap().clone(),
                                dq: vec![0.0; dof],
                                tau: vec![0.0; dof],
                                temp: vec![30.0; dof],
                                loads: None,
                                t: seq as f64 * 0.005,
                            };
                            if let Ok(bytes) = serde_json::to_vec(&state) {
                                let _ = socket.send_to(&bytes, p);
                                last_tx = Instant::now();
                            }
                        }
                    }
                }
            })
            .unwrap();
        Self { addr, stop, enabled, thread: Some(handle) }
    }
}

impl Drop for LoopbackSim {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn submit_broker_transition(handle: &RtExecutorHandle, seq: u64, op: TransitionOp) -> RequestId {
    let snap = handle.planning_snapshot().unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut b = handle.broker().lock().unwrap();
    b.submit(ClientId(1), seq, snap.authority, deadline, Submit::Transition(op)).unwrap()
}

fn wait_broker_terminal(handle: &RtExecutorHandle, req: RequestId, timeout: Duration) -> Outcome {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        let mut found = None;
        handle.broker().lock().unwrap().poll(|_, r| {
            if let Reply::Terminal { request, outcome, .. } = r {
                if request == req {
                    found = Some(outcome);
                }
            }
            true
        });
        if let Some(o) = found {
            return o;
        }
        thread::sleep(Duration::from_millis(2));
    }
    panic!("broker request {req:?} did not reach terminal within {timeout:?}");
}

// ============================================================================
// 1. Single bus writer, no Tokio entry during release, and handoff lifecycle
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn single_bus_writer_no_tokio_entry_and_handoff_gates() {
    let (drv, enforce, threads, tokio_entered, missing_guard, writes, reads) = ThreadAuditDriver::new(7);
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.register_ws_connection(1).await.unwrap();

    enforce.store(true, Ordering::Release);
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .expect("initial transfer succeeds");
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);

    // Duplicate transfer is rejected with 409 OWNER_ALREADY_TRANSFERRED.
    match sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await {
        Err(ArmError::Rejected { status: 409, code, .. }) => assert_eq!(code, "OWNER_ALREADY_TRANSFERRED"),
        Ok(_) => panic!("duplicate start_executor unexpectedly succeeded"),
        Err(other) => panic!("unexpected error: {other:?}"),
    }

    // Exercise torque transition (includes sub-release wakes) and periodic output writes.
    let req_on = submit_broker_transition(&handle, 1, TransitionOp::TorqueOn);
    assert_eq!(wait_broker_terminal(&handle, req_on, Duration::from_secs(2)), Outcome::Completed);
    wait_until_async(Duration::from_secs(1), || {
        writes.load(Ordering::Relaxed) >= 5 && reads.load(Ordering::Relaxed) >= 5
    })
    .await;

    // Every driver touch after handoff came strictly from `executor_thread_id`, outside Tokio,
    // and inside `ReleaseGuard`.
    let exec_tid = handle.executor_thread_id();
    let seen = threads.lock().unwrap().clone();
    assert!(seen.len() >= 10, "expected >= 10 driver calls, got {}", seen.len());
    assert!(
        seen.iter().all(|&tid| tid == exec_tid),
        "found bus access from non-executor thread: {seen:?} (executor={exec_tid:?})"
    );
    assert!(!tokio_entered.load(Ordering::SeqCst), "driver observed active Tokio runtime inside RT release");
    assert!(!missing_guard.load(Ordering::SeqCst), "driver called without ReleaseGuard active");

    // Legacy mutators fail closed with 503 OWNER_TRANSFERRED.
    let (dummy_drv, ..) = ThreadAuditDriver::new(7);
    assert!(matches!(
        sup.try_set_driver(Box::new(dummy_drv)).await,
        Err(ArmError::Rejected { status: 503, ref code, .. }) if code == "OWNER_TRANSFERRED"
    ));
    assert!(matches!(
        sup.disable_torque().await,
        Err(ArmError::Rejected { status: 503, ref code, .. }) if code == "OWNER_TRANSFERRED"
    ));
    assert!(matches!(
        sup.servo(sup.capture_admission_stamp(), vec![0.0; 7], 0).await,
        Err(ArmError::Rejected { status: 503, ref code, .. }) if code == "OWNER_TRANSFERRED"
    ));
    assert!(matches!(
        sup.jog(sup.capture_admission_stamp(), vec![0.0; 7], Some(1.0), None).await,
        Err(ArmError::Rejected { status: 503, ref code, .. }) if code == "OWNER_TRANSFERRED"
    ));

    // `shutdown_and_join` refuses until `request_shutdown` confirms safe exit.
    assert_eq!(handle.shutdown_and_join(), Err(OwnerError::ShutdownNotConfirmed));

    // Refused shutdown while torqued latches E-stop and keeps executor alive.
    assert!(!sup.request_shutdown().await.unwrap());
    assert!(!handle.is_exited());
    assert_eq!(handle.shutdown_and_join(), Err(OwnerError::ShutdownNotConfirmed));

    // Clear fault + disable torque -> shutdown confirms -> `shutdown_and_join` succeeds.
    assert_eq!(sup.clear_fault().await.unwrap(), SafetyState::Idle);
    let req_off = submit_broker_transition(&handle, 2, TransitionOp::TorqueOff);
    assert_eq!(wait_broker_terminal(&handle, req_off, Duration::from_secs(2)), Outcome::Completed);
    assert!(sup.request_shutdown().await.unwrap());
    handle.shutdown_and_join().expect("shutdown_and_join after confirmation");
    assert!(handle.is_exited());
}

// ============================================================================
// 2. Queued legacy callers across handoff, cancel rollback, init failures, panic
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn queued_legacy_callers_cancel_rollback_and_init_failures() {
    // (a) Async cancellation while waiting for `inner.write()` rolls back Transferring -> Legacy.
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    {
        let _hold = sup.inner().write().await;
        let fut = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)));
        let res = tokio::time::timeout(Duration::from_millis(20), fut).await;
        assert!(res.is_err(), "start_executor should be parked on inner.write()");
        // `fut` is dropped here; `TransferGuard` rolls back to `OWNER_LEGACY`.
    }
    assert_eq!(sup.owner_mode(), OWNER_LEGACY);

    // (b) A driverless recoverable init failure settles terminally without a retained writer.
    let sup_rec = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let hooks_rec = PersistTestHooks { fail_init: Some(true), ..Default::default() };
    let err = sup_rec
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_rec)
        .await
        .err()
        .expect("recoverable initialization must fail");
    assert!(matches!(err, ArmError::Internal(_)));
    assert!(err.to_string().contains("simulated executor init failure (recoverable)"), "{err}");
    assert_eq!(sup_rec.owner_mode(), OWNER_FAILED);
    assert!(sup_rec.inner().read().await.driver.is_none());
    assert!(!sup_rec.has_detached_safe_hold());
    assert!(sup_rec.observation().await.is_err());

    {
        let mut inner = sup.inner().write().await;
        inner.measured_positions[0] = 0.42;
        inner.commanded_positions[0] = 0.42;
        inner.target_positions[0] = 0.42;
    }
    // (c) Queued legacy callers waiting on `inner.write()` while `start_executor` transfers.
    let guard = sup.inner().write().await;
    let sup_t = sup.clone();
    let transfer = tokio::spawn(async move {
        sup_t.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await
    });
    tokio::time::sleep(Duration::from_millis(15)).await;
    let sup_m1 = sup.clone();
    let queued_set_torque = tokio::spawn(async move { sup_m1.enable_torque(sup_m1.capture_admission_stamp()).await });
    let sup_m2 = sup.clone();
    let queued_try_drv = tokio::spawn(async move {
        let (d, ..) = ThreadAuditDriver::new(7);
        sup_m2.try_set_driver(Box::new(d)).await
    });
    let sup_tick = sup.clone();
    let queued_tick = tokio::spawn(async move { sup_tick.control_tick(0.02).await });
    tokio::time::sleep(Duration::from_millis(15)).await;
    drop(guard);

    let handle = transfer.await.unwrap().expect("transfer succeeds");
    assert!(matches!(
        queued_set_torque.await.unwrap(),
        Err(ArmError::Rejected { status: 503, ref code, .. }) if code == "OWNER_TRANSFERRED"
    ));
    assert!(matches!(
        queued_try_drv.await.unwrap(),
        Err(ArmError::Rejected { status: 503, ref code, .. }) if code == "OWNER_TRANSFERRED"
    ));
    queued_tick.await.unwrap();
    // Observation serves live executor publication (positions[0] == 0.42, NOT detached 0.0!).
    wait_until_async(Duration::from_secs(1), || handle.stats().steps.load(Ordering::Relaxed) >= 2).await;
    let obs = sup.observation().await.expect("live observation from StateHub");
    assert!((obs.positions[0] - 0.42).abs() < 1e-4, "obs read detached shell: {:?}", obs.positions);
    handle.stop_and_join();

    // (d) Non-recoverable init failure (`fail_init: Some(false)`) enters terminal `OWNER_FAILED`.
    let sup_fail = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let hooks_lost = PersistTestHooks { fail_init: Some(false), ..Default::default() };
    let err = sup_fail
        .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks_lost)
        .await;
    assert!(matches!(err, Err(ArmError::Internal(_))));
    assert_eq!(sup_fail.owner_mode(), OWNER_FAILED);
    assert!(sup_fail.observation().await.is_err());
    assert!(sup_fail.request_shutdown().await.is_err());
    assert!(sup_fail.enable_torque(sup_fail.capture_admission_stamp()).await.is_err());
    assert!(sup_fail.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.is_err());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_panic_under_stop_policy_latches_estop_and_wakes_waiters() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(4));
    cfg.panic_policy = PanicPolicy::StopExecutor;
    let hooks = PersistTestHooks { panic_on_release: Some(2), ..Default::default() };
    let handle = sup.start_executor_with_hooks(cfg, hooks).await.unwrap();

    wait_until_async(Duration::from_secs(2), || handle.is_exited()).await;
    assert_eq!(handle.observation(), Err(OwnerError::Stopped));
    assert_eq!(handle.request_shutdown(), Err(OwnerError::Stopped));
    match sup.trigger_e_stop_checked().await {
        Err(ArmError::Rejected { status: 503, code, .. }) => assert_eq!(code, "EXECUTOR_STOPPED"),
        other => panic!("expected 503 EXECUTOR_STOPPED after executor panic, got {other:?}"),
    }
    handle.stop_and_join();
}

// ============================================================================
// 3. Negative panic tests for ReleaseGuard / no Tokio / no legacy lock entry
// ============================================================================

#[test]
#[should_panic(expected = "forbidden Tokio or legacy supervisor lock entry during RT release")]
fn assert_not_in_rt_release_panics_inside_guard() {
    let _g = ReleaseGuard::enter();
    assert_not_in_rt_release("unit_probe");
}

#[tokio::test]
#[should_panic(expected = "forbidden Tokio or legacy supervisor lock entry during RT release")]
async fn supervisor_lock_write_tick_panics_inside_release_guard() {
    let lock = SupervisorLock::new(0u32);
    let _g = ReleaseGuard::enter();
    let _ = lock.write_tick().await;
}

#[tokio::test]
#[should_panic(expected = "forbidden Tokio or legacy supervisor lock entry during RT release")]
async fn supervisor_control_tick_panics_inside_release_guard() {
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    let _g = ReleaseGuard::enter();
    sup.control_tick(0.02).await;
}

#[tokio::test]
#[should_panic(expected = "forbidden Tokio or legacy supervisor lock entry during RT release")]
async fn supervisor_trigger_e_stop_panics_inside_release_guard() {
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    let _g = ReleaseGuard::enter();
    let _ = sup.trigger_e_stop().await;
}

// ============================================================================
// 4. Exact per-release order & unconditional checkpoints on ReleaseEngine
// ============================================================================

/// Minimal 1-poll-delayed torque driver for deterministic release-order testing.
struct StepConfirmDriver {
    dof: usize,
    enabled: bool,
    pending: Option<bool>,
}

armd::memory_rt_ext!(StepConfirmDriver);

impl ArmDriver for StepConfirmDriver {
    armd::memory_rt_ext!(accessors);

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
        Ok(vec![JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 }; self.dof])
    }
    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _deadline: Instant,
        _max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        out.clear();
        out.resize(self.dof, JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 });
        Ok((self.dof as u16, false))
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.resize(self.dof, JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 });
        Some(())
    }
    fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> { self.enabled = enable; Ok(()) }
    fn begin_torque_budgeted(&mut self, enable: bool, _max_rx_frames: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.pending = Some(enable);
        Ok(TorqueProgress::Pending { wake: Instant::now() + Duration::from_secs(1) })
    }
    fn poll_torque_budgeted(
        &mut self,
        _deadline: Instant,
        _max_rx_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if let Some(enable) = self.pending.take() {
            self.enabled = enable;
            return Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
        }
        Err(ArmDriverError::Protocol("no torque transition pending".into()))
    }
    fn torque_transition_pending(&self) -> bool { self.pending.is_some() }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { self.enabled }
    fn enable_state(&self) -> EnableState {
        if self.enabled { EnableState::Enabled } else { EnableState::Disabled }
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::from_millis(1)); self.dof] }
    fn feedback_instants(&self) -> Vec<Option<Instant>> { vec![Some(Instant::now()); self.dof] }
    fn feedback_seqs(&self) -> Vec<u64> { vec![1; self.dof] }
}

struct OrderRecordingCore {
    inner: SupervisorInner,
    log: Arc<Mutex<Vec<&'static str>>>,
    published: bool,
    /// Shared broker handle polled INSIDE `publish()` so any terminal prematurely emitted
    /// before publication fails inside the release itself.
    broker: Option<Arc<Mutex<armd::rt_core::broker::Broker<PlanSlot>>>>,
    replies_seen_during_publish: Vec<Reply>,
}

impl CoreOps for OrderRecordingCore {
    fn authority(&self, ctx: &armd::rt_core::ops::CommitCtx) -> Authority { self.inner.authority(ctx) }
    fn planning_snapshot(&self, ctx: &armd::rt_core::ops::CommitCtx) -> PlanningSnapshot {
        self.inner.planning_snapshot(ctx)
    }
    fn apply_estop(&mut self) -> bool {
        let applied = self.inner.apply_estop();
        if applied {
            self.log.lock().unwrap().push("apply_estop");
        }
        applied
    }
    fn apply_stop(&mut self) {
        self.log.lock().unwrap().push("apply_stop");
        self.inner.apply_stop();
    }
    fn poll_hardware(&mut self, budget: &ServiceBudget) -> HardwarePoll {
        self.log.lock().unwrap().push("poll_hardware");
        self.inner.poll_hardware(budget)
    }
    fn poll_transition_wake(&mut self, budget: &ServiceBudget) -> HardwarePoll {
        self.log.lock().unwrap().push("poll_transition_wake");
        self.inner.poll_transition_wake(budget)
    }
    fn commit_primitive(
        &mut self,
        d: &armd::rt_core::broker::Descriptor,
        p: &Primitive,
        ctx: &armd::rt_core::ops::CommitCtx,
    ) -> Result<Committed, &'static str> {
        self.log.lock().unwrap().push("commit_primitive");
        self.inner.commit_primitive(d, p, ctx)
    }
    fn commit_install_slot(
        &mut self,
        d: &armd::rt_core::broker::Descriptor,
        slot: &armd::rt_core::requests::motion::PreparedMotionSlot,
        ctx: &armd::rt_core::ops::CommitCtx,
    ) -> Result<Committed, armd::rt_core::ops::CommitRefusal> {
        self.log.lock().unwrap().push("commit_primitive");
        self.inner.commit_install_slot(d, slot, ctx)
    }
    fn set_boot_id(&mut self, boot: BootId) {
        self.inner.set_boot_id(boot);
    }
    fn commit_immediate(
        &mut self,
        d: &armd::rt_core::broker::Descriptor,
        op: ImmediateOp,
        ctx: &armd::rt_core::ops::CommitCtx,
    ) -> Result<Committed, &'static str> {
        self.log.lock().unwrap().push("commit_immediate");
        self.inner.commit_immediate(d, op, ctx)
    }
    fn commit_transition(
        &mut self,
        d: &armd::rt_core::broker::Descriptor,
        op: TransitionOp,
        ctx: &armd::rt_core::ops::CommitCtx,
    ) -> Result<Committed, &'static str> {
        self.log.lock().unwrap().push("commit_transition");
        self.inner.commit_transition(d, op, ctx)
    }
    fn consume_target(&mut self, f: &TargetFrame, ctx: &armd::rt_core::ops::CommitCtx) -> Result<(), Refusal> {
        self.log.lock().unwrap().push("consume_target");
        self.inner.consume_target(f, ctx)
    }
    fn advance(&mut self, dt: f64, gen: u64) { self.inner.advance(dt, gen); }
    fn advance_output(&mut self, dt: f64, gen: u64) -> f64 {
        self.log.lock().unwrap().push("advance_output");
        self.inner.advance_output(dt, gen)
    }
    fn publish(&mut self, ts: f64, gen: u64) {
        self.published = true;
        self.log.lock().unwrap().push("publish");
        self.inner.publish(ts, gen);
        // Sample the broker reply queue INSIDE Step 6 `publish()` (before Step 7 runs) so a
        // reversed Step 7 -> Step 6 order is caught directly inside the release.
        if let Some(ref broker) = self.broker {
            broker.lock().unwrap().poll(|_, r| {
                self.replies_seen_during_publish.push(r);
                true
            });
        }
    }
    fn now_timestamp(&self) -> f64 {
        self.inner.now_timestamp()
    }
    fn action_outcome(&self, action: armd::rt_core::broker::ActionId) -> Option<Outcome> {
        self.log.lock().unwrap().push("action_outcome");
        assert!(self.published, "action_outcome must run strictly AFTER publish");
        self.inner.action_outcome(action)
    }
}

#[test]
fn exact_release_order_and_unconditional_checkpoints() {
    let log = Arc::new(Mutex::new(Vec::new()));
    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(StepConfirmDriver {
        dof: 7,
        enabled: false,
        pending: None,
    }));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.tick(0.02);

    let (mut engine, broker, mut tw, stop) =
        ReleaseEngine::new(BootId(7), Capacities { commands: 4, plans: 2, replies: 8 });
    inner.set_boot_id(BootId(7));
    let broker = Arc::new(Mutex::new(broker));
    let mut core = OrderRecordingCore {
        inner,
        log: log.clone(),
        published: false,
        broker: Some(broker.clone()),
        replies_seen_during_publish: Vec::new(),
    };
    let log_hook = log.clone();
    engine.on_checkpoint(move |cp| {
        log_hook.lock().unwrap().push(match cp {
            Checkpoint::BeforeCommit => "cp:BeforeCommit",
            Checkpoint::BeforeTarget => "cp:BeforeTarget",
            Checkpoint::BeforeOutput => "cp:BeforeOutput",
        });
    });

    let now = Instant::now();
    let deadline = now + Duration::from_secs(5);
    let auth0 = core.authority(&engine.ctx(now));

    // Release 1: install a pending torque transition so Release 2 tests poll-boundary delivery before Step 3.
    let req_tr = broker
        .lock()
        .unwrap()
        .submit(ClientId(1), 1, auth0, deadline, Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    let r1 = engine.step(&mut core, || now, 0.02, now + Duration::from_millis(20), 1);
    assert!(r1.command.unwrap().1.is_ok(), "{r1:?}");
    // Unconditional BeforeTarget fired even with no target queued!
    assert!(log.lock().unwrap().contains(&"cp:BeforeTarget"));
    broker.lock().unwrap().poll(|_, _| true);

    // Release 2: authorized stop at Step 1 + transition completes on Step 2 poll (arm becomes torqued!)
    // + 2 queued ordinary commands (at most 1 taken: short quintic finishing in 1 tick)
    // + 2 targets coalesced to 1 (consumed after BeforeTarget) + advance_output + publish + action_outcome.
    log.lock().unwrap().clear();
    core.published = false;
    core.replies_seen_during_publish.clear();
    stop.request();
    let auth1 = Authority { stop_generation: stop.current(), ..core.authority(&engine.ctx(now)) };
    let start = core.inner.commanded_positions.clone();
    let mut target_q = start.clone();
    target_q[0] += 0.001;
    let mut plan_snap = armd::rt_core::requests::motion::MotionPlanSnapshot::from_supervisor(&core.inner);
    plan_snap.authority = armd::rt_core::requests::motion::PlanAuthority {
        boot: BootId(7),
        epoch: auth1.epoch,
        lease_generation: auth1.lease_generation,
        stop_generation: auth1.stop_generation,
        deadline,
    };
    let jog_plan = armd::rt_core::requests::motion::prepare_motion(
        &plan_snap,
        &armd::rt_core::requests::motion::MotionRequest::jog(target_q, Some(0.01), None),
    ).unwrap();
    let req_install = broker
        .lock()
        .unwrap()
        .submit(ClientId(1), 2, auth1, deadline, Submit::Install(&move |slot: &mut PlanSlot| armd::rt_core::requests::motion::stage_jog(slot, &jog_plan.slot)))
        .unwrap();
    let req_imm = broker
        .lock()
        .unwrap()
        .submit(ClientId(1), 3, auth1, deadline, Submit::Immediate(ImmediateOp::Heartbeat))
        .unwrap();
    let frame = |seq| TargetFrame {
        arm: ArmId::LOCAL,
        boot: BootId(7),
        stream: StreamId(1),
        seq,
        authority: auth1,
        policy_generation: 0,
        input_at: now,
        vision_at: None,
        vision_frame_id: None,
        deadline,
        dof: 7,
        q: [0.0; MAX_DOF],
        replaceable: true, kin_hash: 0, jog_armed: 0, jog_seq: 0,
    };
    tw.submit(frame(10));
    tw.submit(frame(11));

    let r2 = engine.step(&mut core, || now, 0.05, now + Duration::from_millis(20), 2);
    assert!(r2.stopped);
    assert_eq!(r2.command.unwrap().0, req_install, "at most one ordinary descriptor committed: {r2:?}");
    assert!(r2.command.unwrap().1.is_ok(), "{r2:?}");
    assert_eq!(r2.target.map(|t| t.0), Some(11), "latest coalesced target consumed");
    assert!(r2.transition_ended.is_some());

    assert_eq!(
        *log.lock().unwrap(),
        vec![
            "apply_stop",
            "poll_hardware",
            "cp:BeforeCommit",
            "commit_primitive",
            "cp:BeforeTarget",
            "consume_target",
            "cp:BeforeOutput",
            "advance_output",
            "publish",
            "action_outcome",
        ]
    );

    // Assert INSIDE the release (via `publish()` hook): Step 3's non-superseding `req_install` ACK
    // was already queued by Step 6, while `req_tr`'s transition terminal was NOT emitted yet.
    assert!(
        matches!(
            core.replies_seen_during_publish.as_slice(),
            [Reply::Ack { request, .. }] if *request == req_install
        ),
        "transition terminal must NOT be delivered before/during Step 6 publish: {:?}",
        core.replies_seen_during_publish
    );
    // Strictly AFTER Step 6 publish (in Step 7), `req_tr`'s transition terminal is delivered!
    let mut replies = Vec::new();
    broker.lock().unwrap().poll(|_, r| {
        replies.push(r);
        true
    });
    assert!(
        matches!(
            replies.as_slice(),
            [Reply::Terminal { request, outcome: Outcome::Completed, .. }] if *request == req_tr
        ),
        "transition terminal must be emitted strictly after Step 6 publish: {replies:?}"
    );

    // Also verify sub-release `service_wake` publishes strictly BEFORE delivering a transition terminal
    // by polling `w_broker` directly INSIDE `wake_core::publish()`!
    let (mut w_eng, w_broker, _w_tw, _w_stop) =
        ReleaseEngine::new(BootId(8), Capacities { commands: 4, plans: 2, replies: 8 });
    let w_broker = Arc::new(Mutex::new(w_broker));
    let mut wake_core = OrderRecordingCore {
        inner: {
            let mut i = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(StepConfirmDriver {
                dof: 7,
                enabled: false,
                pending: None,
            }));
            i.lease_enabled = false;
            i.register_live_connection(1).unwrap();
            i.tick(0.02);
            i
        },
        log: Arc::new(Mutex::new(Vec::new())),
        published: false,
        broker: Some(w_broker.clone()),
        replies_seen_during_publish: Vec::new(),
    };
    let w_auth = wake_core.authority(&w_eng.ctx(now));
    let w_req = w_broker
        .lock()
        .unwrap()
        .submit(ClientId(1), 1, w_auth, deadline, Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    let mut w_rep = w_eng.step(&mut wake_core, || now, 0.02, now + Duration::from_millis(20), 1);
    assert!(w_rep.command.unwrap().1.is_ok());
    w_broker.lock().unwrap().poll(|_, _| true);
    wake_core.log.lock().unwrap().clear();
    wake_core.published = false;
    wake_core.replies_seen_during_publish.clear();
    let wake_published = w_eng.service_wake(&mut wake_core, now, now + Duration::from_millis(20), 2, &mut w_rep);
    assert!(wake_published, "completing wake must publish updated state before terminal");
    assert!(wake_core.published);
    assert_eq!(*wake_core.log.lock().unwrap(), vec!["poll_transition_wake", "publish"]);
    assert!(
        wake_core.replies_seen_during_publish.is_empty(),
        "service_wake transition terminal must NOT be emitted before publish(): {:?}",
        wake_core.replies_seen_during_publish
    );
    let mut wake_replies = Vec::new();
    w_broker.lock().unwrap().poll(|_, r| {
        wake_replies.push(r);
        true
    });
    assert!(
        matches!(wake_replies.as_slice(), [Reply::Terminal { request, outcome: Outcome::Completed, .. }] if *request == w_req),
        "{wake_replies:?}"
    );
    assert!(wake_core.inner.core.hub().latest().unwrap().obs.is_torqued);

    // Advance settle window (SETTLE_HOLD_S = 0.2s, servo_dt capped at 0.1s) so `req_install`
    // completes cleanly (`Outcome::Completed`) and `req_imm` is consumed on Release 3.
    let mut install_ended = r2.ended;
    let mut r3_cmd = None;
    for step_idx in 3..=6 {
        log.lock().unwrap().clear();
        core.published = false;
        core.replies_seen_during_publish.clear();
        let r = engine.step(&mut core, || now, 0.1, now + Duration::from_millis(20), step_idx);
        if step_idx == 3 {
            r3_cmd = r.command.map(|(req, _)| req);
        }
        if let Some(ended) = r.ended {
            install_ended = Some(ended);
            assert_eq!(log.lock().unwrap().last(), Some(&"action_outcome"));
            break;
        }
    }
    assert_eq!(r3_cmd, Some(req_imm), "second queued command must be taken on Release 3");
    assert!(matches!(install_ended, Some((_, Outcome::Completed))), "install must finish Completed: {install_ended:?}");
    replies.clear();
    broker.lock().unwrap().poll(|_, r| {
        replies.push(r);
        true
    });
    assert!(
        replies.iter().any(|r| matches!(r, Reply::Terminal { request, outcome: Outcome::Completed, .. } if *request == req_install)),
        "{replies:?}"
    );

    // Next release: E-stop AND authorized stop both pending -> `apply_estop` runs strictly BEFORE
    // `apply_stop` and `poll_hardware`.
    log.lock().unwrap().clear();
    core.published = false;
    core.inner.e_stop_latched.store(true, Ordering::SeqCst);
    core.inner.requested_estop_count.fetch_add(1, Ordering::SeqCst);
    stop.request();
    let r_es = engine.step(&mut core, || now, 0.02, now + Duration::from_millis(20), 7);
    assert!(r_es.stopped);
    let log_es = log.lock().unwrap().clone();
    assert_eq!(
        log_es,
        vec![
            "apply_estop",
            "apply_stop",
            "poll_hardware",
            "cp:BeforeCommit",
            "cp:BeforeTarget",
            "cp:BeforeOutput",
            "advance_output",
            "publish",
        ]
    );
}

// ============================================================================
// 5. Single budgeted RX pass, zero-RX begin_torque_budgeted, unsupported drivers
// ============================================================================

#[test]
fn single_budgeted_rx_pass_and_zero_rx_torque_begin_and_unsupported_serial() {
    let clock = MockClock::new();
    let raw_bus = FakeBus::with_clock(&dm_limits(), clock.clone());
    let bus = CountingBus::new(raw_bus.clone(), Some(clock.clone()));
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    raw_bus.with(|s| s.push_all_feedback());
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();

    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() })
        .with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.tick(0.02);

    // (a) Queue 100 feedback frames -> Step 2 poll caps at 64 frames (`budget_exhausted == true`),
    // and Step 5 `tick_control` performs ZERO extra `can.receive()` calls!
    raw_bus.with(|s| {
        for _ in 0..15 {
            s.push_all_feedback(); // 15 * 7 = 105 frames
        }
    });
    bus.rx_calls.store(0, Ordering::SeqCst);
    let now = Instant::now();
    let poll = inner.poll_hardware(&ServiceBudget::for_release(now, now + Duration::from_millis(20)));
    let rx_after_poll = bus.rx_calls.load(Ordering::SeqCst);
    assert!(poll.rx_frames <= 64 && rx_after_poll <= 64, "poll={poll:?}, rx_calls={rx_after_poll}");
    assert!(poll.budget_exhausted, "expected budget_exhausted on 105 queued frames: {poll:?}");

    let _ts = inner.advance_output(0.02, 1);
    let rx_after_output = bus.rx_calls.load(Ordering::SeqCst);
    assert_eq!(rx_after_output, rx_after_poll, "Step 5 advance_output must reuse Step 2 poll with 0 extra RX");

    // (b) `begin_torque_budgeted(true, 0)` after an UN-DRAINED read enters `DrainBeforeEnable`
    // with ZERO `can.receive()` calls and ZERO enable TX frames until Step 2 drains!
    raw_bus.clear_log();
    let rx_before_begin = bus.rx_calls.load(Ordering::SeqCst);
    let (mut fx, mut broker, _tw, _stop) =
        ReleaseFixture::new(inner, BootId(9), Capacities { commands: 4, plans: 2, replies: 8 });
    // Put a fresh backlog so Step 2 ends with `last_read_drained == false`, then commit TorqueOn in Step 3.
    raw_bus.with(|s| {
        for _ in 0..12 {
            s.push_all_feedback();
        }
    });
    let a = fx.core.authority(&fx.ctx(fx.now()));
    broker
        .submit(ClientId(1), 1, a, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn))
        .unwrap();
    let rep = fx.step();
    assert!(rep.command.unwrap().1.is_ok(), "{rep:?}");
    assert!(rep.poll.budget_exhausted);
    let enable_tx_during_backlog = raw_bus
        .tx_log()
        .iter()
        .filter(|f| f.data == armd::protocol::damiao::CMD_ENABLE)
        .count();
    assert_eq!(
        enable_tx_during_backlog, 0,
        "begin_torque_budgeted(_, 0) with undrained RX must defer enable to DrainBeforeEnable"
    );
    assert!(bus.rx_calls.load(Ordering::SeqCst) - rx_before_begin <= 64);

    // Next releases drain the remaining backlog, send enables, and confirm!
    let mut ended = None;
    for _ in 0..25 {
        clock.advance(Duration::from_millis(20));
        let r = fx.step();
        if let Some((_, o)) = r.transition_ended {
            ended = Some(o);
            break;
        }
    }
    assert_eq!(ended, Some(Outcome::Completed));
    assert!(fx.core.is_torqued);

    // (c) Direct `poll_hardware` with `max_rx_frames = 1` caps RX at 1 frame even during a transition!
    raw_bus.with(|s| s.motors[0].torque_reply_delay = Duration::from_millis(200));
    let a2 = fx.core.authority(&fx.ctx(fx.now()));
    broker
        .submit(ClientId(1), 2, a2, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOff))
        .unwrap();
    let r_off = fx.step();
    assert!(r_off.command.unwrap().1.is_ok());
    raw_bus.with(|s| s.push_all_feedback());
    bus.rx_calls.store(0, Ordering::SeqCst);
    let p_cap1 = fx.core.poll_hardware(&ServiceBudget {
        now: fx.now(),
        deadline: fx.now() + Duration::from_millis(5),
        max_rx_frames: 1,
    });
    assert!(p_cap1.rx_frames <= 1 && bus.rx_calls.load(Ordering::SeqCst) <= 1, "{p_cap1:?}");

    // (d) Direct zero-RX `begin_torque_budgeted(false, 0)` does 0 `can.receive()` calls.
    let mut drv2 = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    drv2.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    drv2.read_joint_states().unwrap();
    for step in 0..3 {
        if step > 0 {
            clock.advance(Duration::from_millis(10));
        }
        raw_bus.with(|s| s.push_all_feedback());
        drv2.read_joint_states().unwrap();
    }
    bus.rx_calls.store(0, Ordering::SeqCst);
    let _ = drv2.begin_torque_budgeted(false, 0).unwrap();
    assert_eq!(bus.rx_calls.load(Ordering::SeqCst), 0, "begin_torque_budgeted(false, 0) must do 0 RX");

    // (e) Serial drivers fail closed with UNSUPPORTED on budgeted methods.
    let mut ft = FeetechArmDriver::new(MockTransport::new(), vec![1, 2, 3, 4, 5, 6]);
    let mut fs = FashionStarArmDriver::new(MockTransport::new(), vec![1, 2, 3, 4, 5, 6]);
    let mut buf = Vec::new();
    let dl = Instant::now() + Duration::from_millis(5);
    assert!(ft.read_joint_states_budgeted(&mut buf, dl, 64).unwrap_err().to_string().contains("UNSUPPORTED"));
    assert!(ft.begin_torque_budgeted(true, 0).unwrap_err().to_string().contains("UNSUPPORTED"));
    assert!(ft.clear_fault_budgeted(dl).unwrap_err().to_string().contains("UNSUPPORTED"));
    assert!(fs.read_joint_states_budgeted(&mut buf, dl, 64).unwrap_err().to_string().contains("UNSUPPORTED"));
    assert!(fs.begin_torque_budgeted(true, 0).unwrap_err().to_string().contains("UNSUPPORTED"));
    assert!(fs.clear_fault_budgeted(dl).unwrap_err().to_string().contains("UNSUPPORTED"));
}

// ============================================================================
// 6. Release clock across overruns (`skipped_releases`) and sub-release wakes
// ============================================================================

/// Deterministic scripted clock gating executor sleeps to an explicit virtual time ceiling
/// (`limit_ns`) so release cadence, overruns, and sub-release wakes execute identically under
/// arbitrary host CPU scheduling load.
struct ScriptedExecutorClock {
    base: Instant,
    state: Mutex<ScriptedClockState>,
    cv: Condvar,
}

struct ScriptedClockState {
    now_ns: u64,
    limit_ns: u64,
    waiting_for_ns: Option<u64>,
}

impl ScriptedExecutorClock {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            base: Instant::now(),
            state: Mutex::new(ScriptedClockState {
                now_ns: 0,
                limit_ns: 0,
                waiting_for_ns: None,
            }),
            cv: Condvar::new(),
        })
    }

    fn advance_limit_to(&self, limit_ns: u64) {
        let mut s = self.state.lock().unwrap();
        if limit_ns > s.limit_ns {
            s.limit_ns = limit_ns;
        }
        self.cv.notify_all();
    }

    fn wait_until_parked_at(&self, target_ns: u64, timeout: Duration) {
        let deadline = Instant::now() + timeout;
        let mut s = self.state.lock().unwrap();
        while s.waiting_for_ns != Some(target_ns) {
            let rem = deadline.saturating_duration_since(Instant::now());
            assert!(
                !rem.is_zero(),
                "timed out waiting for scripted executor clock to park at {} ms (now={} ms, limit={} ms, waiting_for={:?})",
                target_ns / 1_000_000,
                s.now_ns / 1_000_000,
                s.limit_ns / 1_000_000,
                s.waiting_for_ns.map(|ns| ns / 1_000_000)
            );
            let (next, _) = self.cv.wait_timeout(s, rem).unwrap();
            s = next;
        }
    }
}
