//! Active RT zero-allocation and zero-lock proofs for W1-SAFE paths on `armd-control`:
//! 1. Zero-frame `MOTOR_TIMEOUT_UNSET` enable refusal (incl. `TimeoutUnsetRtWitness` push &
//!    request-bound retrieval) executes with 0 heap allocations, 0 frees, and 0 driver locks.
//! 2. `ParkRearm` (`InstallPark` from `holding_after_clear` when physically disarmed with
//!    `TIMEOUT = 0`) executes zero-frame `MOTOR_TIMEOUT_UNSET` with 0 allocs, 0 frees, 0 locks.
//! 3. J7 pre-enable `0x307` hold non-backpressure TX failure counts as possibly energized
//!    (`FailedHold` + `EnableFailed`, never zero-frame `Disarmed`) with 0 allocs, 0 frees, 0 locks.
//! 4. Unified `resting_pose` envelope on stopped `TorqueOff` (J6 `-0.067` confirm; aggregate total
//!    deviation, velocity, and support-torque refusals) executes with 0 allocs, 0 frees, 0 locks.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use armd::driver::{
    gripper_drive_from_profile, ArmDriver, DamiaoArmDriver, RangeCheckStatus,
};
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::broker::{
    Authority, BootId, Broker, Capacities, ClientId, DeliveryDecision, Outcome, Reply, RequestId,
    Submit, TransitionOp,
};
use armd::rt_core::ops::{CoreOps, PlanSlot, ReleaseFixture};
use armd::rt_core::requests::motion::{self as req, MotionPlanSnapshot, MotionRequest};
use armd::safety::{FaultCode, FaultReason, SafetyState};
use armd::supervisor::{EnableLifecycle, StoppedTorqueOffRefusal};
use armd::transport::{CanFrame, CanTransport, DriverClock, MockClock, TransportError};
use armd::{ArmConfig, SupervisorInner, TorqueIntent};

thread_local! {
    static WATCH: Cell<bool> = const { Cell::new(false) };
    static ALLOCS: Cell<u64> = const { Cell::new(0) };
    static FREES: Cell<u64> = const { Cell::new(0) };
}

struct Counting;

fn bump(c: &'static std::thread::LocalKey<Cell<u64>>) {
    if WATCH.try_with(Cell::get).unwrap_or(false) {
        let _ = c.try_with(|n| n.set(n.get() + 1));
    }
}

// SAFETY: forwards directly to System; thread-local counters are const-initialized without destructors.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        bump(&ALLOCS);
        unsafe { System.alloc(l) }
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        bump(&ALLOCS);
        unsafe { System.alloc_zeroed(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        bump(&FREES);
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        bump(&ALLOCS);
        bump(&FREES);
        unsafe { System.realloc(p, l, n) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

fn counted<R>(f: impl FnOnce() -> R) -> (R, u64, u64) {
    ALLOCS.with(|c| c.set(0));
    FREES.with(|c| c.set(0));
    WATCH.with(|w| w.set(true));
    let r = f();
    WATCH.with(|w| w.set(false));
    (r, ALLOCS.with(Cell::get), FREES.with(Cell::get))
}

#[derive(Clone, Copy)]
struct Motor {
    id: u16,
    q: f32,
    v: f32,
    tau: f32,
    enabled: bool,
    ctrl_mode: u32,
    timeout_counts: u32,
    /// False: the motor acknowledges TIMEOUT writes but does not keep them.
    keeps_timeout_writes: bool,
    limits: DamiaoLimits,
}

impl Motor {
    fn feedback_frame(&self) -> CanFrame {
        let l = &self.limits;
        let p = damiao::float_to_uint(self.q, l.p_min, l.p_max, 16);
        let v = damiao::float_to_uint(self.v, l.v_min, l.v_max, 12);
        let t = damiao::float_to_uint(self.tau, l.t_min, l.t_max, 12);
        let state = u8::from(self.enabled);
        let data = [
            (state << 4) | (self.id as u8 & 0x0f),
            (p >> 8) as u8,
            p as u8,
            (v >> 4) as u8,
            (((v & 0x0f) << 4) | ((t >> 8) & 0x0f)) as u8,
            t as u8,
            30,
            30,
        ];
        CanFrame::new_standard(0x10 + self.id, &data).unwrap()
    }
}

struct BusState {
    motors: [Motor; 7],
    rx: VecDeque<(CanFrame, Option<std::time::Instant>)>,
    clock: Arc<MockClock>,
    enable_tx_count: u64,
    disable_tx_count: u64,
    fail_pos_force_hold_tx: bool,
}

impl BusState {
    fn push_all_feedback(&mut self) {
        let ts = self.clock.now();
        for m in &self.motors {
            self.rx.push_back((m.feedback_frame(), Some(ts)));
        }
    }
}

#[derive(Clone)]
struct ZeroAllocW1Bus(Arc<Mutex<BusState>>);

impl ZeroAllocW1Bus {
    fn new(clock: Arc<MockClock>) -> Self {
        let cfg = ArmConfig::rebot_dm();
        let limits: Vec<DamiaoLimits> = cfg
            .damiao_ranges
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let motors = std::array::from_fn(|i| Motor {
            id: (i + 1) as u16,
            q: cfg.home_positions[i],
            v: 0.0,
            tau: 0.0,
            enabled: false,
            ctrl_mode: if i == 6 {
                damiao::CTRL_MODE_POS_FORCE
            } else {
                damiao::CTRL_MODE_POS_VEL
            },
            timeout_counts: if i == 6 { 0 } else { 2000 },
            keeps_timeout_writes: true,
            limits: limits[i],
        });
        Self(Arc::new(Mutex::new(BusState {
            motors,
            rx: VecDeque::with_capacity(256),
            clock,
            enable_tx_count: 0,
            disable_tx_count: 0,
            fail_pos_force_hold_tx: false,
        })))
    }

    fn with<R>(&self, f: impl FnOnce(&mut BusState) -> R) -> R {
        f(&mut self.0.lock().unwrap())
    }
}

impl CanTransport for ZeroAllocW1Bus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(self.0.lock().unwrap().clock.clone() as Arc<dyn DriverClock>)
    }
    fn supports_bounded_flush(&self) -> bool {
        true
    }
    fn supports_nonblocking_rt(&self) -> bool {
        true
    }
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let mut s = self.0.lock().unwrap();
        let now = s.clock.now();
        if frame.id == 0x307 && s.fail_pos_force_hold_tx {
            // Non-backpressure transport error on J7 pre-enable 0x307 hold (ambiguous delivery).
            return Err(TransportError::NotOpen);
        }
        if frame.id == 0x7FF && frame.data[2] == 0xCC {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            if let Some(f) = s.motors.iter().find(|m| m.id == id).map(Motor::feedback_frame) {
                s.rx.push_back((f, Some(now)));
            }
            return Ok(());
        }
        if frame.id == 0x7FF && frame.data[2] == damiao::REG_READ {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let rid = frame.data[3];
            if let Some(m) = s.motors.iter().find(|m| m.id == id) {
                let val: Option<[u8; 4]> = match rid {
                    damiao::RID_CTRL_MODE => Some(m.ctrl_mode.to_le_bytes()),
                    damiao::RID_PMAX => Some(m.limits.p_max.to_le_bytes()),
                    damiao::RID_VMAX => Some(m.limits.v_max.to_le_bytes()),
                    damiao::RID_TMAX => Some(m.limits.t_max.to_le_bytes()),
                    damiao::RID_TIMEOUT => Some(m.timeout_counts.to_le_bytes()),
                    _ => None,
                };
                if let Some(v) = val {
                    let [lo, hi] = id.to_le_bytes();
                    let reply = CanFrame::new_standard(
                        0x10 + id,
                        &[lo, hi, damiao::REG_READ, rid, v[0], v[1], v[2], v[3]],
                    )
                    .unwrap();
                    s.rx.push_back((reply, Some(now)));
                }
            }
            return Ok(());
        }
        if frame.id == 0x7FF && frame.data[2] == damiao::REG_WRITE {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let rid = frame.data[3];
            let v = [frame.data[4], frame.data[5], frame.data[6], frame.data[7]];
            if let Some(m) = s.motors.iter_mut().find(|m| m.id == id) {
                if rid == damiao::RID_CTRL_MODE {
                    m.ctrl_mode = u32::from_le_bytes(v);
                } else if rid == damiao::RID_TIMEOUT && m.keeps_timeout_writes {
                    m.timeout_counts = u32::from_le_bytes(v);
                }
                let [lo, hi] = id.to_le_bytes();
                let reply = CanFrame::new_standard(
                    0x10 + id,
                    &[lo, hi, damiao::REG_WRITE, rid, v[0], v[1], v[2], v[3]],
                )
                .unwrap();
                s.rx.push_back((reply, Some(now)));
            }
            return Ok(());
        }
        if let Some(m) = s.motors.iter_mut().find(|m| u32::from(m.id) == frame.id) {
            if frame.data == damiao::CMD_ENABLE {
                m.enabled = true;
                let f = m.feedback_frame();
                s.enable_tx_count += 1;
                s.rx.push_back((f, Some(now)));
            } else if frame.data == damiao::CMD_DISABLE {
                m.enabled = false;
                let f = m.feedback_frame();
                s.disable_tx_count += 1;
                s.rx.push_back((f, Some(now)));
            }
            return Ok(());
        }
        if let Some(f) = s
            .motors
            .iter()
            .find(|m| u32::from(m.id) + 0x100 == frame.id || u32::from(m.id) + 0x300 == frame.id)
            .map(Motor::feedback_frame)
        {
            s.rx.push_back((f, Some(now)));
        }
        Ok(())
    }
    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.receive_timestamped().map(|(f, _)| f)
    }
    fn receive_timestamped(
        &mut self,
    ) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
        self.0
            .lock()
            .unwrap()
            .rx
            .pop_front()
            .ok_or(TransportError::WouldBlock)
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }
}

const BOOT: BootId = BootId(88);
const RELEASE: Duration = Duration::from_millis(20);

fn build_fixture(
    setup_bus: impl FnOnce(&mut BusState),
) -> (
    ReleaseFixture<SupervisorInner>,
    Broker<PlanSlot>,
    ZeroAllocW1Bus,
    Arc<MockClock>,
) {
    let clock = Arc::new(MockClock::new());
    let bus = ZeroAllocW1Bus::new(clock.clone());
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let limits: Vec<DamiaoLimits> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    bus.with(|s| {
        setup_bus(s);
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(&cfg).unwrap())
        .unwrap()
        .with_timeout_verification(cfg.expected_timeout_counts.clone())
        .unwrap();
    drv.read_joint_states().unwrap();
    assert_eq!(drv.check_mapping_ranges().status, RangeCheckStatus::Passed);

    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.tick(0.02);
    inner.test_into_exclusive_driver().unwrap();

    let (mut fx, b, _tw, _stop) = ReleaseFixture::new(
        inner,
        BOOT,
        Capacities {
            commands: 8,
            plans: 2,
            replies: 16,
        },
    );
    // Warm up triple-buffer observation slots and K=3 causal rest window off the counted region.
    for _ in 0..5 {
        clock.advance(RELEASE);
        bus.with(|s| s.push_all_feedback());
        fx.step();
    }
    (fx, b, bus, clock)
}

fn drain_broker_replies(b: &mut Broker<PlanSlot>) -> Vec<Reply> {
    let mut out = Vec::new();
    b.try_poll(|_, r| {
        out.push(r);
        DeliveryDecision::Delivered
    });
    out
}

#[test]
fn w1safe_rt_zero_frame_motor_timeout_unset_refusal_and_witness_zero_alloc_zero_lock() {
    let (mut fx, mut b, bus, clock) = build_fixture(|s| {
        s.motors[1].timeout_counts = 0; // J2
        s.motors[5].timeout_counts = 0; // J6
        // Enable's one restore attempt does not stick: the refusal path, write included, stays
        // allocation- and lock-free.
        s.motors[1].keeps_timeout_writes = false;
        s.motors[5].keeps_timeout_writes = false;
    });
    // Reconcile initial cold-boot disarm proof before submitting TorqueOn.
    let auth: Authority = fx.core.authority(&fx.ctx(fx.now()));
    let req1: RequestId = b
        .submit(
            ClientId(1),
            1,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();

    let locks_before = fx.core.test_driver_lock_attempts();
    bus.with(|s| {
        s.enable_tx_count = 0;
        s.push_all_feedback();
    });

    let (ended, allocs, frees) = counted(|| {
        let mut terminal = None;
        for _ in 0..20 {
            let rep = fx.step();
            clock.advance(RELEASE);
            bus.with(|s| s.push_all_feedback());
            if let Some((_, out)) = rep.transition_ended {
                terminal = Some(out);
                break;
            }
        }
        terminal
    });

    assert_eq!(allocs, 0, "zero-frame MOTOR_TIMEOUT_UNSET refusal must allocate 0 times");
    assert_eq!(frees, 0, "zero-frame MOTOR_TIMEOUT_UNSET refusal must free 0 times");
    assert_eq!(
        fx.core.test_driver_lock_attempts(),
        locks_before,
        "Exclusive RT driver must incur 0 mutex lock attempts"
    );
    assert_eq!(ended, Some(Outcome::Failed("MOTOR_TIMEOUT_UNSET")));
    assert_eq!(bus.with(|s| s.enable_tx_count), 0, "zero CMD_ENABLE frames must be sent");
    assert_eq!(*fx.core.safety.state(), SafetyState::Idle);
    assert!(!fx.core.is_torqued);
    assert_eq!(fx.core.torque_intent, TorqueIntent::Off);
    assert_eq!(fx.core.enable_lifecycle(), EnableLifecycle::Disarmed);

    let replies = drain_broker_replies(&mut b);
    assert!(
        replies.iter().any(|r| matches!(
            r,
            Reply::Terminal {
                request,
                outcome: Outcome::Failed("MOTOR_TIMEOUT_UNSET"),
                ..
            } if *request == req1
        )),
        "expected MOTOR_TIMEOUT_UNSET terminal for req1, got {replies:?}"
    );
    let witness = b
        .take_timeout_unset_witness(req1)
        .expect("request-bound TimeoutUnsetRtWitness must be present");
    assert_eq!(witness.0.joint_mask, (1 << 1) | (1 << 5));
    assert_eq!(witness.0.expected[1], 2000);
    assert_eq!(witness.0.observed[1], 0);
    assert_eq!(witness.0.expected[5], 2000);
    assert_eq!(witness.0.observed[5], 0);

    // Restore J2 & J6 TIMEOUT=2000 and verify a second TorqueOn succeeds with 0 allocs/frees/locks
    // and produces no stale witness.
    bus.with(|s| {
        s.motors[1].timeout_counts = 2000;
        s.motors[5].timeout_counts = 2000;
        s.motors[1].keeps_timeout_writes = true;
        s.motors[5].keeps_timeout_writes = true;
        s.push_all_feedback();
    });
    let auth2: Authority = fx.core.authority(&fx.ctx(fx.now()));
    let req2: RequestId = b
        .submit(
            ClientId(1),
            2,
            auth2,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
    let locks2 = fx.core.test_driver_lock_attempts();
    let (ended2, a2, f2) = counted(|| {
        let mut terminal = None;
        for _ in 0..25 {
            let rep = fx.step();
            clock.advance(RELEASE);
            bus.with(|s| s.push_all_feedback());
            if let Some((_, out)) = rep.transition_ended {
                terminal = Some(out);
                break;
            }
        }
        terminal
    });
    assert_eq!((a2, f2), (0, 0), "subsequent enable must allocate/free 0 times");
    assert_eq!(fx.core.test_driver_lock_attempts(), locks2);
    assert_eq!(ended2, Some(Outcome::Completed));
    assert!(fx.core.is_torqued);
    let _ = drain_broker_replies(&mut b);
    assert!(
        b.take_timeout_unset_witness(req2).is_none(),
        "successful enable must not inherit prior request's witness"
    );
}

#[test]
fn w1safe_rt_park_rearm_motor_timeout_unset_zero_alloc_zero_lock() {
    let (mut fx, mut b, bus, clock) = build_fixture(|_| {});
    // Arm, latch a fault, and clear it so the supervisor legitimately enters `holding_after_clear`
    // (`is_torqued = true`, `pending_rearm = true`, `SafetyState::Idle`).
    let auth0: Authority = fx.core.authority(&fx.ctx(fx.now()));
    b.submit(
        ClientId(1),
        1,
        auth0,
        fx.now() + Duration::from_secs(5),
        Submit::Transition(TransitionOp::TorqueOn),
    )
    .unwrap();
    for _ in 0..25 {
        let rep = fx.step();
        clock.advance(RELEASE);
        bus.with(|s| s.push_all_feedback());
        if rep.transition_ended.is_some() {
            break;
        }
    }
    assert!(fx.core.is_torqued);
    fx.core.safety.trigger_fault_coded(
        FaultCode::DriverWriteFailed,
        FaultReason::Other("simulated fault".into()),
    );
    clock.advance(RELEASE);
    bus.with(|s| s.push_all_feedback());
    fx.step();
    fx.core
        .clear_fault_executor(std::time::Instant::now() + Duration::from_secs(2))
        .unwrap();
    assert!(
        fx.core.holding_after_clear(),
        "clear_fault while torqued must enter holding_after_clear"
    );
    let _ = drain_broker_replies(&mut b);

    // Simulate motor power-cycle before park rearm: all motors drop to state=0 and RAM TIMEOUT=0,
    // and fresh feedback confirms every axis is physically disarmed.
    bus.with(|s| {
        for j in 0..7 {
            s.motors[j].enabled = false;
            if j < 6 {
                s.motors[j].timeout_counts = 0;
            }
        }
        s.push_all_feedback();
    });
    clock.advance(RELEASE);
    fx.step();
    assert!(fx.core.holding_after_clear());

    let snap = MotionPlanSnapshot::from_supervisor(&fx.core);
    let park_plan = req::prepare_motion(&snap, &MotionRequest::park()).unwrap();
    let auth: Authority = fx.core.authority(&fx.ctx(fx.now()));
    let req_park: RequestId = b
        .submit(
            ClientId(1),
            2,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::InstallPark(&|slot: &mut PlanSlot| req::stage_park(slot, &park_plan.slot)),
        )
        .unwrap();

    let locks_before = fx.core.test_driver_lock_attempts();
    bus.with(|s| {
        s.enable_tx_count = 0;
        s.push_all_feedback();
    });
    let (ended, allocs, frees) = counted(|| {
        let mut terminal = None;
        for _ in 0..25 {
            let rep = fx.step();
            clock.advance(RELEASE);
            bus.with(|s| s.push_all_feedback());
            if let Some((_, out)) = rep.ended {
                terminal = Some(out);
                break;
            }
        }
        terminal
    });
    assert_eq!(allocs, 0, "ParkRearm MOTOR_TIMEOUT_UNSET must allocate 0 times");
    assert_eq!(frees, 0, "ParkRearm MOTOR_TIMEOUT_UNSET must free 0 times");
    assert_eq!(fx.core.test_driver_lock_attempts(), locks_before);
    assert_eq!(ended, Some(Outcome::Failed("MOTOR_TIMEOUT_UNSET")));
    assert_eq!(bus.with(|s| s.enable_tx_count), 0);
    assert_eq!(*fx.core.safety.state(), SafetyState::Idle);
    assert!(!fx.core.is_torqued);
    assert_eq!(fx.core.enable_lifecycle(), EnableLifecycle::Disarmed);

    let replies = drain_broker_replies(&mut b);
    assert!(
        replies.iter().any(|r| matches!(
            r,
            Reply::Terminal {
                request,
                outcome: Outcome::Failed("MOTOR_TIMEOUT_UNSET"),
                ..
            } if *request == req_park
        )),
        "expected MOTOR_TIMEOUT_UNSET terminal for ParkRearm, got {replies:?}"
    );
    let witness = b
        .take_timeout_unset_witness(req_park)
        .expect("ParkRearm MOTOR_TIMEOUT_UNSET must attach TimeoutUnsetRtWitness");
    assert_eq!(witness.0.joint_mask, 0x3F);
}

#[test]
fn w1safe_rt_j7_post_hold_failure_counts_possibly_energized_zero_alloc_zero_lock() {
    let (mut fx, mut b, bus, clock) = build_fixture(|s| {
        s.fail_pos_force_hold_tx = true;
    });
    let auth: Authority = fx.core.authority(&fx.ctx(fx.now()));
    let _req: RequestId = b
        .submit(
            ClientId(1),
            1,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();

    let locks_before = fx.core.test_driver_lock_attempts();
    bus.with(|s| s.push_all_feedback());
    let (ended, allocs, frees) = counted(|| {
        let mut terminal = None;
        for _ in 0..25 {
            let rep = fx.step();
            clock.advance(RELEASE);
            bus.with(|s| s.push_all_feedback());
            if let Some((_, out)) = rep.transition_ended {
                terminal = Some(out);
                break;
            }
        }
        terminal
    });

    assert_eq!(allocs, 0, "J7 post-hold enable failure must allocate 0 times");
    assert_eq!(frees, 0, "J7 post-hold enable failure must free 0 times");
    assert_eq!(fx.core.test_driver_lock_attempts(), locks_before);
    assert!(
        matches!(ended, Some(Outcome::Failed(code)) if code != "MOTOR_TIMEOUT_UNSET"),
        "J7 pre-enable hold failure must not take zero-frame MOTOR_TIMEOUT_UNSET path, got {ended:?}"
    );
    assert_eq!(fx.core.enable_lifecycle(), EnableLifecycle::FailedHold);
    assert!(fx.core.is_torqued);
    assert_eq!(fx.core.torque_intent, TorqueIntent::On);
    assert!(matches!(fx.core.safety.state(), SafetyState::Fault(_)));
}

#[test]
fn w1safe_rt_rest_envelope_confirm_and_refusals_zero_alloc_zero_lock() {
    // Part A: J6 = home[5] - 0.067 passes resting_pose envelope (0.08) with 0 allocs/frees/locks.
    {
        let (mut fx, mut b, bus, clock) = build_fixture(|s| {
            s.motors[5].q -= 0.067;
        });
        // Arm first (off counted region).
        let auth: Authority = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        for _ in 0..25 {
            let rep = fx.step();
            clock.advance(RELEASE);
            bus.with(|s| s.push_all_feedback());
            if rep.transition_ended.is_some() {
                break;
            }
        }
        assert!(fx.core.is_torqued);
        fx.core.safety.trigger_fault_coded(
            FaultCode::DriverWriteFailed,
            FaultReason::Other("simulated fault".into()),
        );
        for _ in 0..4 {
            clock.advance(Duration::from_millis(25));
            bus.with(|s| s.push_all_feedback());
            fx.step();
        }
        let _ = drain_broker_replies(&mut b);

        let auth_off: Authority = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            2,
            auth_off,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOff),
        )
        .unwrap();
        let locks_before = fx.core.test_driver_lock_attempts();
        let (ended, allocs, frees) = counted(|| {
            let mut terminal = None;
            for _ in 0..20 {
                let rep = fx.step();
                clock.advance(Duration::from_millis(25));
                bus.with(|s| s.push_all_feedback());
                if let Some((_, out)) = rep.transition_ended {
                    terminal = Some(out);
                    break;
                }
            }
            terminal
        });
        assert_eq!((allocs, frees), (0, 0), "J6=-0.067 stopped TorqueOff must allocate/free 0 times");
        assert_eq!(fx.core.test_driver_lock_attempts(), locks_before);
        assert_eq!(ended, Some(Outcome::Completed));
        assert!(!fx.core.is_torqued);
    }

    // Part B: Aggregate total deviation, velocity, and support torque refusals — 0 allocs/frees/locks.
    let cases: &[(&str, fn(&mut BusState), fn(Option<StoppedTorqueOffRefusal>) -> bool)] = &[
        (
            "aggregate_total_deviation",
            |s| {
                for j in 0..6 {
                    s.motors[j].q += 0.04; // sum 0.24 > 0.22
                }
            },
            |r| matches!(r, Some(StoppedTorqueOffRefusal::TotalDeviationExceeded { .. })),
        ),
        (
            "joint_velocity",
            |s| {
                s.motors[0].v = 0.02; // > 0.005
            },
            |r| matches!(r, Some(StoppedTorqueOffRefusal::JointMoving { joint_index: 0, .. })),
        ),
        (
            "support_torque",
            |s| {
                s.motors[1].tau = 5.0; // > 3.5
            },
            |r| matches!(r, Some(StoppedTorqueOffRefusal::SupportTorqueExceeded { joint_index: 1, .. })),
        ),
    ];

    for (label, mutate, check_refusal) in cases {
        let (mut fx, mut b, bus, clock) = build_fixture(|_| {});
        let auth: Authority = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            auth,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        for _ in 0..25 {
            let rep = fx.step();
            clock.advance(RELEASE);
            bus.with(|s| s.push_all_feedback());
            if rep.transition_ended.is_some() {
                break;
            }
        }
        assert!(fx.core.is_torqued);
        fx.core.safety.trigger_fault_coded(
            FaultCode::DriverWriteFailed,
            FaultReason::Other("simulated fault".into()),
        );
        bus.with(|s| {
            mutate(s);
            s.disable_tx_count = 0;
        });
        for _ in 0..4 {
            clock.advance(Duration::from_millis(25));
            bus.with(|s| s.push_all_feedback());
            fx.step();
        }
        let _ = drain_broker_replies(&mut b);

        let auth_off: Authority = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            2,
            auth_off,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOff),
        )
        .unwrap();
        let locks_before = fx.core.test_driver_lock_attempts();
        let (rep, allocs, frees) = counted(|| fx.step());
        assert_eq!((allocs, frees), (0, 0), "[{label}] RT refusal must allocate/free 0 times");
        assert_eq!(fx.core.test_driver_lock_attempts(), locks_before);
        assert_eq!(
            rep.command.map(|(_, res)| res),
            Some(Err("TORQUE_OFF_WOULD_DROP")),
            "[{label}] expected TORQUE_OFF_WOULD_DROP refusal"
        );
        assert_eq!(bus.with(|s| s.disable_tx_count), 0, "[{label}] 0 CMD_DISABLE frames");
        assert!(
            check_refusal(fx.core.last_stopped_torque_off_refusal()),
            "[{label}] unexpected refusal: {:?}",
            fx.core.last_stopped_torque_off_refusal()
        );
    }
}
