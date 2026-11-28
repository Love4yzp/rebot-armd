//! Golden characterization suite for W1-EXEC-B `SupervisorInner::tick_control_inner`
//! body extractions (`gripper`, `reconciliation`, `reference`, and `output`).
//!
//! Established on base commit `948ef052` before any extraction and kept byte-identical
//! across all subsequent extraction commits. Every behavioral test verifies:
//! - exact CAN TX trace `(id, data)` via lock-free scripted transport (`rtrb` ring)
//! - exact injected `now_fn` read count
//! - `AllocCounts::ZERO` via `armd::diagnostics::alloc::snapshot_counts` (`TimedAlloc`)
//! - zero RT lock attempts via `rt_gate::{rt_lock_attempts, thread_rt_lock_attempts}`
//!   and `SupervisorLock` / `DriverLock` control-thread attempt counters
//! - both accepted and refused paths for each tick region.

#[path = "common/source_scan.rs"]
#[allow(dead_code)]
mod source_scan;
mod mit_support;

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use armd::diagnostics::alloc::{self, AllocCounts, TimedAlloc};
use armd::driver::{ArmDriver, DamiaoArmDriver};
use armd::model::MotionLimitReason;
use armd::motion::{GripperCommand, GripperRequest};
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::executor::{ControlThreadGuard, ReleaseGuard};
use armd::rt_core::rt_gate;
use armd::supervisor::SupervisorInner;
use armd::supervisor_lock::{DriverLock, SupervisorLock};
use armd::transport::{CanFrame, CanTransport, DriverClock, MockClock, TransportError};
use armd::ArmConfig;
use mit_support::FakeBus;

#[global_allocator]
static ALLOC: TimedAlloc = TimedAlloc;

const EXPECTED_LIVE_NOW_READS: usize = if cfg!(feature = "policy-runtime") { 9 } else { 8 };
const EXPECTED_EXPIRED_NOW_READS: usize = if cfg!(feature = "policy-runtime") { 11 } else { 10 };

fn dm_limits() -> Vec<DamiaoLimits> {
    ArmConfig::rebot_dm()
        .damiao_ranges
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect()
}

fn decode_pos_vel_position(frame: &CanFrame) -> f32 {
    f32::from_le_bytes([frame.data[0], frame.data[1], frame.data[2], frame.data[3]])
}

#[derive(Clone, Copy)]
struct ScriptedMotor {
    id: u16,
    q: f32,
    v: f32,
    tau: f32,
    enabled: bool,
    limits: DamiaoLimits,
    ctrl_mode: u32,
    temperature_c: u8,
}

impl ScriptedMotor {
    fn new(id: u16, limits: DamiaoLimits, initial_q: f32) -> Self {
        Self {
            id,
            q: initial_q,
            v: 0.0,
            tau: 0.0,
            enabled: false,
            limits,
            ctrl_mode: damiao::CTRL_MODE_POS_VEL,
            temperature_c: 30,
        }
    }

    fn reply_id(&self) -> u16 {
        0x10 + self.id
    }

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
            self.temperature_c,
            self.temperature_c,
        ];
        CanFrame::new_standard(self.reply_id(), &data).unwrap()
    }

    fn reg_reply(&self, op: u8, rid: u8, value: [u8; 4]) -> CanFrame {
        let [lo, hi] = self.id.to_le_bytes();
        CanFrame::new_standard(
            self.reply_id(),
            &[lo, hi, op, rid, value[0], value[1], value[2], value[3]],
        )
        .unwrap()
    }

    fn read_reg(&self, rid: u8) -> Option<[u8; 4]> {
        match rid {
            damiao::RID_ESC_ID => Some(u32::from(self.id).to_le_bytes()),
            damiao::RID_MST_ID => Some((0x10 + u32::from(self.id)).to_le_bytes()),
            damiao::RID_SW_VER => Some(mit_support::SW_VER.to_le_bytes()),
            damiao::RID_CTRL_MODE => Some(self.ctrl_mode.to_le_bytes()),
            damiao::RID_PMAX => Some(self.limits.p_max.to_le_bytes()),
            damiao::RID_VMAX => Some(self.limits.v_max.to_le_bytes()),
            damiao::RID_TMAX => Some(self.limits.t_max.to_le_bytes()),
            damiao::RID_TIMEOUT => Some(0u32.to_le_bytes()),
            _ => None,
        }
    }
}

struct GoldenBusControls {
    enobufs_target_id: AtomicU32,
    enobufs_remaining: AtomicUsize,
    j7_tau_bits: AtomicU32,
    j7_freeze_pos: AtomicBool,
    tx_ring_dropped: AtomicU64,
}

impl GoldenBusControls {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            enobufs_target_id: AtomicU32::new(0),
            enobufs_remaining: AtomicUsize::new(0),
            j7_tau_bits: AtomicU32::new(0.0f32.to_bits()),
            j7_freeze_pos: AtomicBool::new(false),
            tx_ring_dropped: AtomicU64::new(0),
        })
    }

    fn arm_enobufs(&self, target_id: u32, count: usize) {
        self.enobufs_target_id.store(target_id, Ordering::Release);
        self.enobufs_remaining.store(count, Ordering::Release);
    }

    fn set_j7_tau(&self, tau_nm: f32) {
        self.j7_tau_bits.store(tau_nm.to_bits(), Ordering::Release);
    }

    fn set_j7_freeze(&self, freeze: bool) {
        self.j7_freeze_pos.store(freeze, Ordering::Release);
    }
}

struct GoldenScriptedBus {
    motors: [ScriptedMotor; 7],
    rx: VecDeque<CanFrame>,
    tx_ring: rtrb::Producer<CanFrame>,
    clock: MockClock,
    ctrl: Arc<GoldenBusControls>,
}

impl GoldenScriptedBus {
    fn new(
        limits: &[DamiaoLimits],
        clock: MockClock,
        initial_q: [f32; 7],
    ) -> (Self, rtrb::Consumer<CanFrame>, Arc<GoldenBusControls>) {
        assert_eq!(limits.len(), 7);
        let motors = std::array::from_fn(|i| ScriptedMotor::new(i as u16 + 1, limits[i], initial_q[i]));
        let (prod, cons) = rtrb::RingBuffer::<CanFrame>::new(4096);
        let ctrl = GoldenBusControls::new();
        let mut bus = Self {
            motors,
            rx: VecDeque::with_capacity(256),
            tx_ring: prod,
            clock,
            ctrl: Arc::clone(&ctrl),
        };
        for i in 0..7 {
            let f = bus.motors[i].feedback_frame();
            bus.rx.push_back(f);
        }
        (bus, cons, ctrl)
    }

    fn handle_frame(&mut self, frame: &CanFrame) {
        if frame.id == 0x7FF {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let (op, rid) = (frame.data[2], frame.data[3]);
            let Some(k) = self.motors.iter().position(|m| m.id == id) else {
                return;
            };
            let reply = match op {
                0xCC => Some(self.motors[k].feedback_frame()),
                damiao::REG_READ => self.motors[k]
                    .read_reg(rid)
                    .map(|val| self.motors[k].reg_reply(damiao::REG_READ, rid, val)),
                damiao::REG_WRITE => {
                    let val = [frame.data[4], frame.data[5], frame.data[6], frame.data[7]];
                    if rid == damiao::RID_CTRL_MODE {
                        self.motors[k].ctrl_mode = u32::from_le_bytes(val);
                    }
                    Some(self.motors[k].reg_reply(damiao::REG_WRITE, rid, val))
                }
                _ => None,
            };
            if let Some(r) = reply {
                if self.rx.len() < self.rx.capacity() {
                    self.rx.push_back(r);
                }
            }
            return;
        }
        let cmd = frame.data;
        if let Some(k) = self.motors.iter().position(|m| u32::from(m.id) == frame.id) {
            if cmd == damiao::CMD_ENABLE {
                self.motors[k].enabled = true;
            } else if cmd == damiao::CMD_DISABLE {
                self.motors[k].enabled = false;
            }
            let fb = self.motors[k].feedback_frame();
            if self.rx.len() < self.rx.capacity() {
                self.rx.push_back(fb);
            }
            return;
        }
        if let Some(k) = self
            .motors
            .iter()
            .position(|m| u32::from(m.id) + 0x100 == frame.id || u32::from(m.id) + 0x300 == frame.id)
        {
            if self.motors[k].enabled {
                if k == 6 {
                    self.motors[k].tau = f32::from_bits(self.ctrl.j7_tau_bits.load(Ordering::Acquire));
                    if !self.ctrl.j7_freeze_pos.load(Ordering::Acquire) {
                        self.motors[k].q = decode_pos_vel_position(frame);
                    }
                } else {
                    self.motors[k].q = decode_pos_vel_position(frame);
                }
                self.motors[k].v = 0.0;
            }
            let fb = self.motors[k].feedback_frame();
            if self.rx.len() < self.rx.capacity() {
                self.rx.push_back(fb);
            }
        }
    }
}

impl CanTransport for GoldenScriptedBus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let target_id = self.ctrl.enobufs_target_id.load(Ordering::Acquire);
        if target_id != 0 && frame.id == target_id {
            let hit = self
                .ctrl
                .enobufs_remaining
                .fetch_update(Ordering::AcqRel, Ordering::Acquire, |n| n.checked_sub(1))
                .is_ok();
            if hit {
                return Err(TransportError::NoBufferSpace);
            }
        }
        self.handle_frame(frame);
        if self.tx_ring.push(*frame).is_err() {
            self.ctrl.tx_ring_dropped.fetch_add(1, Ordering::AcqRel);
        }
        Ok(())
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.rx.pop_front().ok_or(TransportError::Timeout)
    }

    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        let f = self.receive()?;
        Ok((f, Some(self.clock.now())))
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(Arc::new(self.clock.clone()))
    }
}

fn drain_tx(cons: &mut rtrb::Consumer<CanFrame>) -> Vec<(u32, [u8; 8])> {
    let mut out = Vec::new();
    while let Ok(f) = cons.pop() {
        out.push((f.id, f.data));
    }
    out
}

struct RtHarness {
    inner: SupervisorInner,
    tx_cons: rtrb::Consumer<CanFrame>,
    ctrl: Arc<GoldenBusControls>,
    clock: MockClock,
    sup_lock_sentinel: SupervisorLock<()>,
    drv_lock_counter: Arc<AtomicU64>,
}

impl RtHarness {
    fn new(initial_q: [f32; 7]) -> Self {
        let clock = MockClock::new();
        let limits = dm_limits();
        let (bus, mut tx_cons, ctrl) = GoldenScriptedBus::new(&limits, clock.clone(), initial_q);
        let mut drv = DamiaoArmDriver::new(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        drv.set_torque(true).unwrap();
        drv.set_rt_mode(true);

        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.is_torqued = true;
        inner.safety.set_torque(true).unwrap();
        inner.motion_frame_timeout = Duration::from_secs(10);
        inner.rt_executor_owned = true;
        inner.safety.set_off_thread_reclaim(true);
        let drv_lock_counter = Arc::new(AtomicU64::new(0));
        inner
            .driver
            .as_mut()
            .unwrap()
            .attach_counter(Arc::clone(&drv_lock_counter));
        inner.driver = Some(inner.driver.take().unwrap().into_exclusive().ok().unwrap());

        // Warm up 2 ticks so measured/commanded/target vectors and scratch buffers are synced.
        for _ in 0..2 {
            clock.advance(Duration::from_millis(20));
            let now = clock.now();
            let mut now_fn = || now;
            inner.tick_control_with_clock(0.02, &mut now_fn, now + Duration::from_millis(20));
            let _ = drain_tx(&mut tx_cons);
        }

        Self {
            inner,
            tx_cons,
            ctrl,
            clock,
            sup_lock_sentinel: SupervisorLock::new(()),
            drv_lock_counter,
        }
    }

    fn measured_tick(&mut self, deadline_offset: Duration) -> TickSample {
        self.clock.advance(Duration::from_millis(20));
        let now = self.clock.now();
        let dl = now + deadline_offset;
        let now_reads = AtomicUsize::new(0);
        let mut now_fn = || {
            now_reads.fetch_add(1, Ordering::Relaxed);
            now
        };

        let sup_before = self.sup_lock_sentinel.control_thread_attempts();
        let drv_before = self.drv_lock_counter.load(Ordering::Acquire);
        let thread_locks_before = rt_gate::thread_rt_lock_attempts();
        let global_locks_before = rt_gate::rt_lock_attempts();
        let alloc_before = alloc::snapshot_counts();
        {
            let _cg = ControlThreadGuard::enter();
            let _rg = ReleaseGuard::enter();
            self.inner.tick_control_with_clock(0.02, &mut now_fn, dl);
        }
        let alloc_delta = alloc::snapshot_counts().delta_since(alloc_before);
        let thread_lock_delta = rt_gate::thread_rt_lock_attempts().saturating_sub(thread_locks_before);
        let global_lock_delta = rt_gate::rt_lock_attempts().saturating_sub(global_locks_before);
        let sup_lock_delta = self
            .sup_lock_sentinel
            .control_thread_attempts()
            .saturating_sub(sup_before);
        let drv_lock_delta = self
            .drv_lock_counter
            .load(Ordering::Acquire)
            .saturating_sub(drv_before);

        assert_eq!(self.ctrl.tx_ring_dropped.load(Ordering::Acquire), 0);
        let tx = drain_tx(&mut self.tx_cons);
        TickSample {
            tx,
            now_reads: now_reads.load(Ordering::Relaxed),
            alloc_delta,
            thread_lock_delta,
            global_lock_delta,
            sup_lock_delta,
            drv_lock_delta,
        }
    }
}

struct TickSample {
    tx: Vec<(u32, [u8; 8])>,
    now_reads: usize,
    alloc_delta: AllocCounts,
    thread_lock_delta: u64,
    global_lock_delta: u64,
    sup_lock_delta: u64,
    drv_lock_delta: u64,
}

impl TickSample {
    fn assert_rt_clean(&self, ctx: &str) {
        assert_eq!(self.alloc_delta, AllocCounts::ZERO, "{ctx}: expected 0 allocs");
        assert_eq!(self.thread_lock_delta, 0, "{ctx}: expected 0 thread_rt_lock_attempts");
        assert_eq!(self.global_lock_delta, 0, "{ctx}: expected 0 global rt_lock_attempts");
        assert_eq!(self.sup_lock_delta, 0, "{ctx}: expected 0 SupervisorLock attempts");
        assert_eq!(self.drv_lock_delta, 0, "{ctx}: expected 0 DriverLock attempts");
    }
}

fn run_on_timed_thread<F: FnOnce() + Send + 'static>(f: F) {
    thread::spawn(move || {
        alloc::time_this_thread();
        f();
    })
    .join()
    .unwrap();
}

// ============================================================================
// Region 1: Gripper stall (`tick_gripper_stall`, supervisor.rs 1426..1884)
// ============================================================================

#[test]
fn golden_gripper_accepted_free_close_advances_and_emits_tx() {
    run_on_timed_thread(|| {
        let mut h = RtHarness::new([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0]);
        h.ctrl.set_j7_tau(0.05);
        h.ctrl.set_j7_freeze(false);

        let ep = h.inner.safety.epoch_id();
        let req = GripperRequest {
            command: GripperCommand::Move,
            fraction: Some(0.10), // target ~ -0.57 rad (closing from -1.0 toward 0.0)
            grasp: false,
            speed: 1.0,
            timeout_s: Some(6.0),
            tag: None,
        };
        {
            let s = h.inner.current_admission_stamp();
            let a = h.inner.check_admission(s).unwrap();
            SupervisorInner::start_gripper(a, req, ep).unwrap();
        }

        let start_j7 = h.inner.commanded_positions[6];
        let mut prev_j7 = start_j7;
        for step in 0..8 {
            let sample = h.measured_tick(Duration::from_millis(20));
            sample.assert_rt_clean("gripper_accepted");
            assert_eq!(sample.now_reads, EXPECTED_LIVE_NOW_READS, "step {step}: now_fn read count drifted");
            assert_eq!(
                sample.tx.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
                vec![0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107],
                "step {step}: expected 7 POS_VEL TX frames"
            );
            assert!(!h.inner.gripper_stalled, "step {step}: free close must not stall");
            assert!(!h.inner.gripper_force_capped);
            assert_eq!(h.inner.gripper_force_trips, 0);
            let cur_j7 = h.inner.commanded_positions[6];
            assert!(cur_j7 > prev_j7 + 1e-4, "step {step}: J7 must advance toward closed ({prev_j7} -> {cur_j7})");
            let wire_j7 = f32::from_le_bytes(sample.tx[6].1[0..4].try_into().unwrap());
            assert!((wire_j7 - cur_j7).abs() < 1e-5, "step {step}: wire J7 matches commanded");
            prev_j7 = cur_j7;
        }
        assert!(prev_j7 > start_j7 + 0.05);
    });
}

#[test]
fn golden_gripper_refused_over_cap_latches_stall_and_holds_measured() {
    run_on_timed_thread(|| {
        let mut h = RtHarness::new([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0]);
        // Prime feedback with J7 stalled at -1.0 and torque 2.5 N·m (> max_close_torque_nm 1.0 N·m).
        h.ctrl.set_j7_freeze(true);
        h.ctrl.set_j7_tau(2.5);
        // One idle tick delivers the 2.5 N·m reply into the RX queue for the next tick's poll.
        let prime = h.measured_tick(Duration::from_millis(20));
        prime.assert_rt_clean("gripper_refused_prime");
        assert!(!h.inner.gripper_stalled, "idle hold without closing drive must not latch cap");

        // Now drive J7 closed via servo stream so closing == true when the over-cap sample is polled.
        let ep = h.inner.safety.epoch_id();
        let mut target = h.inner.commanded_positions.clone();
        target[6] = -0.5;
        {
            let s = h.inner.current_admission_stamp();
            let a = h.inner.check_admission(s).unwrap();
            SupervisorInner::servo(a, target, ep).unwrap();
        }
        h.inner.last_motion_frame = Instant::now();

        let sample = h.measured_tick(Duration::from_millis(20));
        sample.assert_rt_clean("gripper_refused");
        assert_eq!(sample.now_reads, EXPECTED_LIVE_NOW_READS, "gripper_refused: now_fn read count drifted");
        assert_eq!(
            sample.tx.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
            vec![0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107],
        );

        let p_meas = h.inner.measured_positions[6];
        assert!(h.inner.gripper_stalled, "over-cap torque while closing must latch stall");
        assert!(h.inner.gripper_force_capped, "must mark gripper_force_capped");
        assert_eq!(h.inner.gripper_force_trips, 1);
        assert_eq!(h.inner.gripper_stall_sign, 1.0);
        assert!((h.inner.commanded_positions[6] - p_meas).abs() < 1e-5);
        assert_eq!(h.inner.commanded_velocities[6], 0.0);
        assert!((h.inner.target_positions[6] - p_meas).abs() < 1e-5);
        assert_eq!(
            h.inner.motion_limit.as_ref().map(|m| m.reason),
            Some(MotionLimitReason::GripperForce)
        );
        let wire_j7 = f32::from_le_bytes(sample.tx[6].1[0..4].try_into().unwrap());
        assert!(
            (wire_j7 - p_meas).abs() < 1e-5,
            "refused over-cap tick must transmit measured hold {p_meas}, got {wire_j7}"
        );
    });
}

// ============================================================================
// Region 2: Reference step (`tick_step_reference`, supervisor.rs 2214..2814)
// ============================================================================

#[test]
fn golden_reference_accepted_quintic_and_servo_step() {
    run_on_timed_thread(|| {
        // Sub-case A: Quintic trajectory stepping
        let mut h = RtHarness::new([0.0; 7]);
        let ep = h.inner.safety.epoch_id();
        let mut goal = h.inner.commanded_positions.clone();
        goal[0] = 0.25;
        {
            let s = h.inner.current_admission_stamp();
            let a = h.inner.check_admission(s).unwrap();
            SupervisorInner::jog_action(a, goal, Some(0.5), Some(ep), "joint_move").unwrap();
        }

        let mut prev_q0 = h.inner.commanded_positions[0];
        let mut prev_v0 = 0.0f32;
        for step in 0..4 {
            let sample = h.measured_tick(Duration::from_millis(20));
            sample.assert_rt_clean("reference_accepted_quintic");
            assert_eq!(sample.now_reads, EXPECTED_LIVE_NOW_READS, "quintic step {step}: now_fn read count");
            assert_eq!(
                sample.tx.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
                vec![0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107],
            );
            let q0 = h.inner.commanded_positions[0];
            let v0 = h.inner.commanded_velocities[0];
            let a0 = h.inner.commanded_accelerations[0];
            assert!(q0 > prev_q0, "quintic step {step}: J1 must advance");
            assert!((a0 - (v0 - prev_v0) / 0.02).abs() < 1e-4, "quintic accel formula");
            assert_eq!(h.inner.last_commanded_velocities[0], v0);
            let wire_j1 = f32::from_le_bytes(sample.tx[0].1[0..4].try_into().unwrap());
            assert!((wire_j1 - q0).abs() < 1e-5);
            prev_q0 = q0;
            prev_v0 = v0;
        }

        // Sub-case B: Servo streaming step within 0.35 rad jump bound
        let mut h2 = RtHarness::new([0.0; 7]);
        let ep2 = h2.inner.safety.epoch_id();
        let mut tgt = h2.inner.commanded_positions.clone();
        tgt[0] = 0.20;
        {
            let s = h2.inner.current_admission_stamp();
            let a = h2.inner.check_admission(s).unwrap();
            SupervisorInner::servo(a, tgt, ep2).unwrap();
        }
        h2.inner.last_motion_frame = Instant::now();
        let sample = h2.measured_tick(Duration::from_millis(20));
        sample.assert_rt_clean("reference_accepted_servo");
        assert_eq!(sample.now_reads, EXPECTED_LIVE_NOW_READS, "servo step: now_fn read count");
        assert!(h2.inner.commanded_positions[0] > 0.0);
        assert!(h2.inner.commanded_velocities[0] > 0.0);
        assert_eq!(
            h2.inner.last_commanded_velocities[0],
            h2.inner.commanded_velocities[0]
        );
    });
}

#[test]
fn golden_reference_refused_dirty_servo_jump_discards_and_brakes() {
    run_on_timed_thread(|| {
        let mut h = RtHarness::new([0.0; 7]);
        let ep = h.inner.safety.epoch_id();
        // Establish non-zero velocity via one valid servo step first.
        let mut valid_tgt = h.inner.commanded_positions.clone();
        valid_tgt[0] = 0.20;
        {
            let s = h.inner.current_admission_stamp();
            let a = h.inner.check_admission(s).unwrap();
            SupervisorInner::servo(a, valid_tgt, ep).unwrap();
        }
        h.inner.last_motion_frame = Instant::now();
        let step1 = h.measured_tick(Duration::from_millis(20));
        step1.assert_rt_clean("reference_refused_setup");
        let q_before_dirty = h.inner.commanded_positions[0];
        let v_before_dirty = h.inner.commanded_velocities[0];
        assert!(v_before_dirty > 0.0, "setup tick must build positive J1 velocity");

        // Replace servo target with a dirty jump (> 0.35 rad ahead of commanded_positions[0]).
        let mut dirty = h.inner.commanded_positions.clone();
        dirty[0] = q_before_dirty + 0.50;
        h.inner.servo_target = Some(dirty);
        h.inner.last_motion_frame = Instant::now();

        let sample = h.measured_tick(Duration::from_millis(20));
        sample.assert_rt_clean("reference_refused_dirty_jump");
        assert_eq!(sample.now_reads, EXPECTED_LIVE_NOW_READS, "dirty-jump refused tick: now_fn read count");
        assert_eq!(
            sample.tx.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
            vec![0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107],
        );
        assert!(h.inner.servo_target.is_none(), "dirty jump must discard servo_target");
        assert!(h.inner.servo_settled_ticks.iter().all(|&t| t == 0));
        // Braking tail runs in the same tick (`!reference_stepped`) and decelerates toward zero.
        let v_after = h.inner.commanded_velocities[0];
        let q_after = h.inner.commanded_positions[0];
        assert!(
            v_after < v_before_dirty,
            "braking tail must decelerate velocity ({v_before_dirty} -> {v_after})"
        );
        assert!(q_after < q_before_dirty + 0.05, "must not jump toward dirty target");
        let wire_j1 = f32::from_le_bytes(sample.tx[0].1[0..4].try_into().unwrap());
        assert!((wire_j1 - q_after).abs() < 1e-5);
    });
}

// ============================================================================
// Region 3: Output (`tick_emit_output` candidate, supervisor.rs 3030..3587)
// ============================================================================

#[test]
fn golden_output_accepted_and_refused_expired_cutoff() {
    run_on_timed_thread(|| {
        // Accepted path: live deadline emits all 7 POS_VEL frames.
        let mut h_ok = RtHarness::new([0.0; 7]);
        let ep = h_ok.inner.safety.epoch_id();
        let mut goal = h_ok.inner.commanded_positions.clone();
        goal[0] = 0.20;
        {
            let s = h_ok.inner.current_admission_stamp();
            let a = h_ok.inner.check_admission(s).unwrap();
            SupervisorInner::jog_action(a, goal.clone(), Some(0.5), Some(ep), "joint_move").unwrap();
        }
        let ok_sample = h_ok.measured_tick(Duration::from_millis(20));
        ok_sample.assert_rt_clean("output_accepted");
        assert_eq!(ok_sample.now_reads, EXPECTED_LIVE_NOW_READS, "output_accepted: now_fn read count");
        assert_eq!(
            ok_sample.tx.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
            vec![0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107],
        );

        // Refused path: release deadline already expired (`offset == 0`) -> 0 wire TX frames.
        let mut h_exp = RtHarness::new([0.0; 7]);
        let ep2 = h_exp.inner.safety.epoch_id();
        {
            let s = h_exp.inner.current_admission_stamp();
            let a = h_exp.inner.check_admission(s).unwrap();
            SupervisorInner::jog_action(a, goal, Some(0.5), Some(ep2), "joint_move").unwrap();
        }
        let exp_sample = h_exp.measured_tick(Duration::ZERO);
        exp_sample.assert_rt_clean("output_refused_expired");
        assert_eq!(exp_sample.now_reads, EXPECTED_EXPIRED_NOW_READS, "output_refused_expired: now_fn read count");
        assert!(
            exp_sample.tx.is_empty(),
            "expired release cutoff must emit 0 TX frames, got {}",
            exp_sample.tx.len()
        );
    });
}

// ============================================================================
// Region 4: Reconciliation (`tick_reconcile_output`, supervisor.rs 3823..4088)
// ============================================================================

fn start_short_gripper_close(h: &mut RtHarness) -> u64 {
    let ep = h.inner.safety.epoch_id();
    let req = GripperRequest {
        command: GripperCommand::Move,
        fraction: Some(0.01), // target = -0.057 rad from -0.097 rad (0.04 rad close at 2.0 rad/s -> 1-2 ticks)
        grasp: false,
        speed: 2.0,
        timeout_s: Some(6.0),
        tag: None,
    };
    let s = h.inner.current_admission_stamp();
    let a = h.inner.check_admission(s).unwrap();
    SupervisorInner::start_gripper(a, req, ep).unwrap().0
}

#[test]
fn golden_reconcile_accepted_commits_deferred_done_on_complete_tx() {
    run_on_timed_thread(|| {
        let mut h = RtHarness::new([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.097]);
        let action_id = start_short_gripper_close(&mut h);

        let mut finished_tick = None;
        for step in 0..40 {
            let sample = h.measured_tick(Duration::from_millis(20));
            sample.assert_rt_clean("reconcile_accepted");
            assert_eq!(sample.now_reads, EXPECTED_LIVE_NOW_READS, "reconcile_accepted step {step}: now_fn read count");
            assert_eq!(
                sample.tx.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
                vec![0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107],
            );
            if h.inner.last_action.as_ref().is_some_and(|a| a.id == action_id && a.state == "done") {
                finished_tick = Some(step);
                break;
            }
        }
        assert!(
            finished_tick.is_some(),
            "short gripper close must commit deferred_done on Complete TX (last_action={:?})",
            h.inner.last_action
        );
        assert!(h.inner.active_trajectory.is_none());
    });
}

#[test]
fn golden_reconcile_refused_backpressure_holds_deferred_done_until_accepted() {
    run_on_timed_thread(|| {
        // First measure the exact tick index at which `active_trajectory` completes.
        let mut h_probe = RtHarness::new([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.097]);
        let probe_id = start_short_gripper_close(&mut h_probe);
        let mut done_step = None;
        for step in 0..40 {
            let _ = h_probe.measured_tick(Duration::from_millis(20));
            if h_probe.inner.last_action.as_ref().is_some_and(|a| a.id == probe_id && a.state == "done") {
                done_step = Some(step);
                break;
            }
        }
        let done_step = done_step.expect("probe must finish within 40 ticks");

        // Replay identically, injecting ENOBUFS on `0x101` on `done_step` so `tick_output` is
        // `TickOutput::Deferred` (`tick_output_accepted == false`).
        let mut h = RtHarness::new([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.097]);
        let action_id = start_short_gripper_close(&mut h);
        for _ in 0..done_step {
            let s = h.measured_tick(Duration::from_millis(20));
            s.assert_rt_clean("reconcile_refused_pre");
            assert_eq!(s.now_reads, EXPECTED_LIVE_NOW_READS);
        }

        h.ctrl.arm_enobufs(0x101, 1);
        let refused = h.measured_tick(Duration::from_millis(20));
        refused.assert_rt_clean("reconcile_refused_enobufs");
        assert_eq!(refused.now_reads, EXPECTED_LIVE_NOW_READS, "reconcile_refused: now_fn read count");
        assert!(
            refused.tx.len() < 7,
            "ENOBUFS on 0x101 must produce incomplete/deferred batch, got {} frames",
            refused.tx.len()
        );
        assert!(
            h.inner.active_trajectory.is_none(),
            "reference step completed on done_step"
        );
        assert_eq!(
            h.inner.last_action.as_ref().map(|a| (a.id, a.state.as_str())),
            Some((action_id, "running")),
            "reconciliation must NOT finalize deferred_done when tick_output is Deferred"
        );

        // Next tick completes cleanly -> reconciliation commits the held `pending_deferred_done`.
        let accepted = h.measured_tick(Duration::from_millis(20));
        accepted.assert_rt_clean("reconcile_refused_recovery");
        assert_eq!(accepted.now_reads, EXPECTED_LIVE_NOW_READS, "reconcile_refused_recovery: now_fn read count");
        assert_eq!(
            h.inner.last_action.as_ref().map(|a| (a.id, a.state.as_str())),
            Some((action_id, "done")),
            "next accepted release must commit held pending_deferred_done"
        );
    });
}

// ============================================================================
// Legacy FakeBus + DriverLock / SupervisorLock parity sanity check
// ============================================================================

#[test]
fn golden_legacy_fakebus_driver_lock_and_now_fn_count() {
    let clock = MockClock::new();
    let limits = dm_limits();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    let mut drv = DamiaoArmDriver::new(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();
    drv.set_torque(true).unwrap();

    let drv_counter = Arc::new(AtomicU64::new(0));
    let drv_lock = DriverLock::with_counter(Box::new(drv), Arc::clone(&drv_counter));
    assert_eq!(drv_lock.control_thread_attempts(), 0);
    drop(drv_lock);

    // Build fresh FakeBus-backed legacy supervisor with DriverSlot counter attached.
    let bus2 = FakeBus::with_clock(&dm_limits(), clock.clone());
    let mut drv2 = DamiaoArmDriver::new(bus2.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(dm_limits())
        .unwrap();
    drv2.read_joint_states().unwrap();
    drv2.check_mapping_ranges();
    drv2.set_torque(true).unwrap();

    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv2));
    inner.lease_enabled = false;
    inner.is_torqued = true;
    inner.safety.set_torque(true).unwrap();
    inner
        .driver
        .as_mut()
        .unwrap()
        .attach_counter(Arc::clone(&drv_counter));

    clock.advance(Duration::from_millis(20));
    let now = clock.now();
    let reads = AtomicUsize::new(0);
    let mut now_fn = || {
        reads.fetch_add(1, Ordering::Relaxed);
        now
    };
    bus2.clear_log();
    inner.tick_control_with_clock(0.02, &mut now_fn, now + Duration::from_millis(20));
    assert_eq!(reads.load(Ordering::Relaxed), EXPECTED_LIVE_NOW_READS);
    assert_eq!(drv_counter.load(Ordering::Acquire), 0);
    let ids: Vec<u32> = bus2.tx_log().into_iter().map(|f| f.id).collect();
    assert_eq!(ids, vec![0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107]);
}

// ============================================================================
// Source-level invariants for `src/supervisor/tick/` and `src/supervisor.rs`
// ============================================================================

#[test]
fn golden_tick_extract_source_invariants() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let sup_path = manifest_dir.join("src/supervisor.rs");
    let sup_raw = std::fs::read_to_string(&sup_path).expect("read src/supervisor.rs");
    let sup_cleaned = source_scan::blank_rust_comments_and_literals(&sup_raw);
    let sup_prod = source_scan::strip_cfg_test_items_cleaned(&sup_cleaned);

    // `tick_control_inner` must retain `#[inline(never)]` and all three `tick_phase` marks.
    let compact_sup: String = sup_prod.chars().filter(|c| !c.is_ascii_whitespace()).collect();
    assert!(
        compact_sup.contains("#[inline(never)]fntick_control_inner("),
        "src/supervisor.rs must preserve #[inline(never)] on fn tick_control_inner"
    );
    assert_eq!(
        compact_sup.matches("self.tick_phase(1)").count(),
        1,
        "tick_control_inner must retain self.tick_phase(1)"
    );
    assert_eq!(
        compact_sup.matches("self.tick_phase(2)").count(),
        1,
        "tick_control_inner must retain self.tick_phase(2)"
    );
    assert_eq!(
        compact_sup.matches("self.tick_phase(3)").count(),
        1,
        "tick_control_inner must retain self.tick_phase(3)"
    );

    // Every production file under `src/supervisor/tick/` (once created by extraction commits):
    // - must contain ZERO `tick_phase` calls/references
    // - gripper and reference files must contain ZERO `now_fn` references.
    let tick_dir = manifest_dir.join("src/supervisor/tick");
    if tick_dir.is_dir() {
        let mut files = Vec::new();
        source_scan::collect_rs_files(&tick_dir, &mut files);
        for path in files {
            let raw = std::fs::read_to_string(&path)
                .unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
            let cleaned = source_scan::blank_rust_comments_and_literals(&raw);
            let prod = source_scan::strip_cfg_test_items_cleaned(&cleaned);
            let rel = path.strip_prefix(&manifest_dir).unwrap_or(&path);
            assert_eq!(
                prod.matches("tick_phase").count(),
                0,
                "{} must not contain tick_phase",
                rel.display()
            );
            let fname = path
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or_default();
            let is_gripper_or_ref = fname.contains("gripper")
                || fname.contains("reference")
                || prod.contains("fn tick_gripper_stall")
                || prod.contains("fn tick_step_reference");
            if is_gripper_or_ref {
                assert_eq!(
                    prod.matches("now_fn").count(),
                    0,
                    "{} must not contain now_fn",
                    rel.display()
                );
            }
        }
    }
}
