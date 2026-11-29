use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::diagnostics::alloc::AllocCounts;
use armd::diagnostics::tick::{reset_tx_metrics, take_tx_metrics, TxFrameKindTotals};
use armd::driver::{
    gripper_drive_from_profile, ArmDriver, ArmDriverError, DamiaoArmDriver, DriverCapabilities,
    EnableState, JointTarget, TorqueOutcome, TorqueProgress, DAMIAO_TX_RELEASE_PUBLISH_MARGIN,
};
use armd::model::JointState;
use armd::protocol::damiao::{self, DamiaoLimits};
use armd::rt_core::broker::{
    Authority, BootId, Capacities, ClientId, DeliveryDecision, Outcome, Submit, TransitionOp,
};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks};
use armd::rt_core::ops::{
    parse_sub_release_margin_ms, CoreOps, ReleaseEngine, ReleaseFixture, SubReleaseBudget,
    SubReleaseWakeKind, VirtualClock, DEFAULT_SUB_RELEASE_MARGIN, MAX_SERVICE_WAKES,
    SUB_RELEASE_SHADOW_MARGIN,
};
use armd::transport::{
    CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, RxClockSample, TransportError,
};
use armd::{ArmConfig, ArmSupervisor, SafetyState, SupervisorInner};

const BOOT: BootId = BootId(0xB601_5B01);
const RELEASE_PERIOD: Duration = Duration::from_millis(20);
const MAX_GUARDED_RELEASE: Duration = Duration::from_millis(16);
const DT: f64 = 0.02;
const TIMEOUT_2000_COUNTS: u32 = 2000;
const MAX_ALLOWED_CTRL_GAP: Duration = Duration::from_millis(40);
const TX_STEP: Duration = Duration::from_micros(500);
/// Measured SG2002 Window-1 non-CAN control/obs/publish + shadow overhead (~1.0 ms).
const SG2002_CPU_OVERHEAD: Duration = Duration::from_micros(950);

struct SeedRng(u64);
impl SeedRng {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_add(0x9E37_79B9_7F4A_7C15))
    }
    fn next_u64(&mut self) -> u64 {
        let mut z = self.0;
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn range(&mut self, lo: u64, hi_inclusive: u64) -> u64 {
        lo + (self.next_u64() % (hi_inclusive - lo + 1))
    }
}

/// SG2002 SPI/IRQ interference model (`mcp251xfd` FIFO 80 preempting `armd-control` FIFO 79):
/// TX 0.5 ms/frame + IRQ interference (100-280 us/frame, bursts up to 750 us), RX 1.0-1.5 ms/pass.
struct IrqInterferenceModel {
    rng: SeedRng,
    tick_index: u64,
    tx_in_tick: u32,
}

impl IrqInterferenceModel {
    fn new(seed: u64) -> Self {
        Self {
            rng: SeedRng::new(seed ^ 0x51A0_F1F0),
            tick_index: 0,
            tx_in_tick: 0,
        }
    }

    fn begin_release(&mut self) {
        self.tick_index = self.tick_index.wrapping_add(1);
        self.tx_in_tick = 0;
    }

    fn on_tx_frame(&mut self) -> Duration {
        self.tx_in_tick = self.tx_in_tick.saturating_add(1);
        let base_irq_us = self.rng.range(110, 270);
        let burst_us = if self.tick_index.is_multiple_of(31) && self.tx_in_tick == 4 {
            self.rng.range(450, 750)
        } else if self.tx_in_tick > 8 {
            self.rng.range(240, 440)
        } else {
            0
        };
        Duration::from_micros(base_irq_us + burst_us)
    }

    fn on_rx_frame(&mut self) -> Duration {
        // ~155-215 us/frame -> ~1.08-1.50 ms for a 7-motor RX drain pass.
        Duration::from_micros(self.rng.range(155, 215))
    }
}

#[derive(Clone, Copy)]
struct SimMotor {
    id: u16,
    q: f32,
    v: f32,
    temp_c: u8,
    enabled: bool,
    fault_state: u8,
    timeout_counts: u32,
    last_ctrl_at: Option<Instant>,
    max_ctrl_gap: Duration,
    watchdog_expiries: usize,
    drop_enable_count: usize,
    reply_delay: Duration,
    limits: DamiaoLimits,
}

impl SimMotor {
    fn feedback_frame(&self) -> CanFrame {
        let l = &self.limits;
        let p = damiao::float_to_uint(self.q, l.p_min, l.p_max, 16);
        let v = damiao::float_to_uint(self.v, l.v_min, l.v_max, 12);
        let t = damiao::float_to_uint(0.0, l.t_min, l.t_max, 12);
        let state = if self.fault_state != 0 {
            self.fault_state
        } else {
            u8::from(self.enabled)
        };
        let data = [
            ((state & 0x0F) << 4) | (self.id as u8 & 0x0F),
            (p >> 8) as u8,
            p as u8,
            (v >> 4) as u8,
            (((v & 0x0F) << 4) | ((t >> 8) & 0x0F)) as u8,
            t as u8,
            self.temp_c,
            self.temp_c,
        ];
        CanFrame::new_standard(0x10 + self.id, &data).unwrap()
    }

    fn watchdog_limit(&self) -> Option<Duration> {
        (self.timeout_counts > 0).then(|| {
            Duration::from_micros(
                u64::from(self.timeout_counts) * u64::from(damiao::TIMEOUT_UNIT_US_DOCUMENTED),
            )
        })
    }

    fn check_watchdog(&mut self, now: Instant) {
        if !self.enabled {
            return;
        }
        let Some(limit) = self.watchdog_limit() else {
            return;
        };
        if let Some(last) = self.last_ctrl_at {
            if now.saturating_duration_since(last) >= limit {
                self.enabled = false;
                self.fault_state = 0xD;
                self.last_ctrl_at = None;
                self.watchdog_expiries += 1;
            }
        }
    }

    fn record_ctrl_refresh(&mut self, now: Instant) {
        if !self.enabled {
            return;
        }
        if let Some(prev) = self.last_ctrl_at {
            let gap = now.saturating_duration_since(prev);
            if gap > self.max_ctrl_gap {
                self.max_ctrl_gap = gap;
            }
        }
        self.last_ctrl_at = Some(now);
    }
}

struct SgBusState {
    clock: Arc<MockClock>,
    motors: [SimMotor; 7],
    ctrl_modes: [u32; 7],
    irq: IrqInterferenceModel,
    immediate_init: bool,
    max_disables_per_tick: Option<usize>,
    disables_this_tick: usize,
    suppress_reply_mask: u8,
    rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    delayed: Vec<(Instant, CanFrame)>,
}

impl SgBusState {
    fn run_watchdogs(&mut self) {
        let now = self.clock.now();
        for m in &mut self.motors {
            m.check_watchdog(now);
        }
    }

    fn flush_due_delayed(&mut self) {
        self.run_watchdogs();
        let now = self.clock.now();
        let mut due = Vec::new();
        let mut i = 0;
        while i < self.delayed.len() {
            if self.delayed[i].0 <= now {
                due.push(self.delayed.swap_remove(i));
            } else {
                i += 1;
            }
        }
        due.sort_by_key(|(ready_at, _)| *ready_at);
        for (ready_at, frame) in due {
            self.rx
                .push_back((frame, Some(CanRxTime::Monotonic(ready_at))));
        }
    }

    fn push_all_feedback_now(&mut self) {
        self.flush_due_delayed();
        let now = self.clock.now();
        for m in &self.motors {
            self.rx
                .push_back((m.feedback_frame(), Some(CanRxTime::Monotonic(now))));
        }
    }

    fn enqueue_reply(&mut self, idx: usize, frame: CanFrame, now: Instant) {
        if !self.immediate_init && (self.suppress_reply_mask & (1u8 << idx)) != 0 {
            return;
        }
        if self.immediate_init {
            self.rx
                .push_back((frame, Some(CanRxTime::Monotonic(now))));
        } else {
            let ready_at = now + self.motors[idx].reply_delay;
            self.delayed.push((ready_at, frame));
        }
    }
}

#[derive(Clone)]
struct SgBus(Arc<Mutex<SgBusState>>);

impl SgBus {
    fn new(clock: Arc<MockClock>, seed: u64, reply_delays_ms: [u64; 7]) -> Self {
        let limits: Vec<DamiaoLimits> = ArmConfig::rebot_dm()
            .damiao_ranges
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let motors = std::array::from_fn(|i| SimMotor {
            id: (i + 1) as u16,
            q: if i == 6 { -0.14 } else { 0.0 },
            v: 0.0,
            temp_c: 31,
            enabled: false,
            fault_state: 0,
            timeout_counts: if i < 6 { TIMEOUT_2000_COUNTS } else { 0 },
            last_ctrl_at: None,
            max_ctrl_gap: Duration::ZERO,
            watchdog_expiries: 0,
            drop_enable_count: 0,
            reply_delay: Duration::from_millis(reply_delays_ms[i]),
            limits: limits[i],
        });
        let mut ctrl_modes = [damiao::CTRL_MODE_POS_VEL; 7];
        ctrl_modes[6] = damiao::CTRL_MODE_POS_FORCE;
        Self(Arc::new(Mutex::new(SgBusState {
            clock,
            motors,
            ctrl_modes,
            irq: IrqInterferenceModel::new(seed),
            immediate_init: true,
            max_disables_per_tick: None,
            disables_this_tick: 0,
            suppress_reply_mask: 0,
            rx: VecDeque::with_capacity(512),
            delayed: Vec::new(),
        })))
    }

    fn with<R>(&self, f: impl FnOnce(&mut SgBusState) -> R) -> R {
        f(&mut self.0.lock().unwrap())
    }

    fn begin_release(&self) {
        self.with(|s| {
            s.disables_this_tick = 0;
            s.irq.begin_release();
            s.run_watchdogs();
        });
    }

    fn total_expiries(&self) -> usize {
        self.with(|s| {
            s.run_watchdogs();
            s.motors.iter().map(|m| m.watchdog_expiries).sum()
        })
    }

    fn max_arm_ctrl_gap(&self) -> Duration {
        self.with(|s| {
            s.run_watchdogs();
            s.motors[..6]
                .iter()
                .map(|m| m.max_ctrl_gap)
                .max()
                .unwrap_or(Duration::ZERO)
        })
    }
}

impl CanTransport for SgBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(self.0.lock().unwrap().clock.clone() as Arc<dyn DriverClock>)
    }
    fn supports_bounded_flush(&self) -> bool {
        true
    }
    fn supports_nonblocking_rt(&self) -> bool {
        true
    }
    fn rx_clock_sample(&self) -> Option<RxClockSample> {
        let s = self.0.lock().unwrap();
        Some(RxClockSample {
            rx_now: CanRxTime::Monotonic(s.clock.now()),
            realtime_minus_monotonic_ns: None,
        })
    }

    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let mut s = self.0.lock().unwrap();
        s.run_watchdogs();
        if !frame.is_extended
            && frame.dlc == 8
            && frame.data == damiao::CMD_DISABLE
            && s.max_disables_per_tick
                .is_some_and(|cap| s.disables_this_tick >= cap)
        {
            return Err(TransportError::WouldBlock);
        }
        if !s.immediate_init {
            let irq_extra = s.irq.on_tx_frame();
            s.clock.advance(TX_STEP + irq_extra);
        }
        s.run_watchdogs();
        let now = s.clock.now();

        if frame.id == 0x7FF && frame.data[2] == damiao::REG_WRITE {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let rid = frame.data[3];
            let raw = u32::from_le_bytes([frame.data[4], frame.data[5], frame.data[6], frame.data[7]]);
            if let Some(idx) = s.motors.iter().position(|m| m.id == id) {
                if rid == damiao::RID_CTRL_MODE {
                    s.ctrl_modes[idx] = raw;
                } else if rid == damiao::RID_TIMEOUT {
                    s.motors[idx].timeout_counts = raw;
                }
                let reply = CanFrame::new_standard(0x10 + id, &frame.data).unwrap();
                s.enqueue_reply(idx, reply, now);
            }
            return Ok(());
        }

        if frame.id == 0x7FF && frame.data[2] == damiao::REG_READ {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let rid = frame.data[3];
            if let Some((idx, m)) = s.motors.iter().enumerate().find(|(_, m)| m.id == id) {
                let ctrl_mode = s.ctrl_modes[idx];
                let val: Option<[u8; 4]> = match rid {
                    damiao::RID_CTRL_MODE => Some(ctrl_mode.to_le_bytes()),
                    damiao::RID_PMAX => Some(m.limits.p_max.to_le_bytes()),
                    damiao::RID_VMAX => Some(m.limits.v_max.to_le_bytes()),
                    damiao::RID_TMAX => Some(m.limits.t_max.to_le_bytes()),
                    damiao::RID_TIMEOUT => Some(m.timeout_counts.to_le_bytes()),
                    damiao::RID_ESC_ID => Some(u32::from(id).to_le_bytes()),
                    damiao::RID_MST_ID => Some((0x10 + u32::from(id)).to_le_bytes()),
                    damiao::RID_SW_VER => Some(0x3831_3037u32.to_le_bytes()),
                    _ => None,
                };
                if let Some(v) = val {
                    let [lo, hi] = id.to_le_bytes();
                    let reply = CanFrame::new_standard(
                        0x10 + id,
                        &[lo, hi, damiao::REG_READ, rid, v[0], v[1], v[2], v[3]],
                    )
                    .unwrap();
                    s.enqueue_reply(idx, reply, now);
                }
            }
            return Ok(());
        }

        if frame.id == 0x7FF && frame.data[2] == 0xCC {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            if let Some(idx) = s.motors.iter().position(|m| m.id == id) {
                let fb = s.motors[idx].feedback_frame();
                s.enqueue_reply(idx, fb, now);
            }
            return Ok(());
        }

        if !frame.is_extended && frame.dlc == 8 && frame.data == damiao::CMD_ENABLE {
            if let Some(idx) = s.motors.iter().position(|m| u32::from(m.id) == frame.id) {
                if s.motors[idx].drop_enable_count > 0 {
                    s.motors[idx].drop_enable_count -= 1;
                    return Ok(());
                }
                s.motors[idx].enabled = true;
                s.motors[idx].fault_state = 0;
                s.motors[idx].last_ctrl_at = Some(now);
                let fb = s.motors[idx].feedback_frame();
                s.enqueue_reply(idx, fb, now);
            }
            return Ok(());
        }

        if !frame.is_extended && frame.dlc == 8 && frame.data == damiao::CMD_DISABLE {
            s.disables_this_tick += 1;
            if let Some(idx) = s.motors.iter().position(|m| u32::from(m.id) == frame.id) {
                s.motors[idx].enabled = false;
                s.motors[idx].last_ctrl_at = None;
                let fb = s.motors[idx].feedback_frame();
                s.enqueue_reply(idx, fb, now);
            }
            return Ok(());
        }

        if let Some(idx) = s.motors.iter().position(|m| u32::from(m.id) + 0x100 == frame.id) {
            if s.motors[idx].enabled && s.ctrl_modes[idx] == damiao::CTRL_MODE_POS_VEL {
                let target_q =
                    f32::from_le_bytes([frame.data[0], frame.data[1], frame.data[2], frame.data[3]]);
                if target_q.is_finite() {
                    s.motors[idx].q = target_q;
                    s.motors[idx].v = 0.0;
                }
                s.motors[idx].record_ctrl_refresh(now);
            }
            let fb = s.motors[idx].feedback_frame();
            s.enqueue_reply(idx, fb, now);
            return Ok(());
        }

        if let Some(idx) = s.motors.iter().position(|m| u32::from(m.id) + 0x300 == frame.id) {
            if s.motors[idx].enabled && s.ctrl_modes[idx] == damiao::CTRL_MODE_POS_FORCE {
                let target_q =
                    f32::from_le_bytes([frame.data[0], frame.data[1], frame.data[2], frame.data[3]]);
                let vel_raw = u16::from_le_bytes([frame.data[4], frame.data[5]]);
                if target_q.is_finite() && vel_raw > 0 {
                    s.motors[idx].q = target_q;
                    s.motors[idx].v = 0.0;
                }
                s.motors[idx].record_ctrl_refresh(now);
            }
            let fb = s.motors[idx].feedback_frame();
            s.enqueue_reply(idx, fb, now);
            return Ok(());
        }

        Ok(())
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.receive_with_rx_time().map(|(f, _)| f)
    }

    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        let mut s = self.0.lock().unwrap();
        s.flush_due_delayed();
        if let Some(item) = s.rx.pop_front() {
            if !s.immediate_init {
                let rx_cost = s.irq.on_rx_frame();
                s.clock.advance(rx_cost);
                s.run_watchdogs();
            }
            Ok(item)
        } else {
            Err(TransportError::WouldBlock)
        }
    }

    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        let (f, t) = self.receive_with_rx_time()?;
        let inst = t.map(|rt| match rt {
            CanRxTime::Monotonic(i) => i,
            CanRxTime::KernelRealtimeNs(_) => self.0.lock().unwrap().clock.now(),
        });
        Ok((f, inst))
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        let mut s = self.0.lock().unwrap();
        s.run_watchdogs();
        Ok(())
    }
}

fn build_sg2002_config() -> ArmConfig {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.lease_timeout_ms = 600_000;
    cfg.workspace = None;
    cfg.resting_pose = Some(armd::model::RestingPosePolicy {
        positions: Some(vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.14]),
        ..armd::model::RestingPosePolicy::rebot_dm()
    });
    cfg
}

fn build_sg2002_driver(bus: SgBus, cfg: &ArmConfig) -> DamiaoArmDriver<SgBus> {
    let limits: Vec<DamiaoLimits> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    let gripper = gripper_drive_from_profile(cfg).unwrap();
    let tx_budget = cfg.damiao_tx_budget();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(gripper)
        .unwrap()
        .with_tx_budget(tx_budget);
    drv.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback_now());
    drv.read_joint_states().unwrap();
    assert_eq!(
        drv.check_mapping_ranges().status,
        armd::driver::RangeCheckStatus::Passed
    );
    bus.with(|s| s.immediate_init = false);
    drv
}

#[derive(Default)]
struct SimStats {
    releases: u64,
    skips: u64,
    over_16ms: u64,
    max_release: Duration,
    max_tx_in_release: u32,
    max_wakes_in_release: u32,
    total_wakes: u64,
    by_kind: TxFrameKindTotals,
}

impl SimStats {
    fn record(&mut self, elapsed: Duration, wakes: u32, skipped_periods: u64) {
        self.releases += 1;
        if elapsed > self.max_release {
            self.max_release = elapsed;
        }
        if elapsed > MAX_GUARDED_RELEASE {
            self.over_16ms += 1;
        }
        self.skips += skipped_periods;
        if wakes > self.max_wakes_in_release {
            self.max_wakes_in_release = wakes;
        }
        self.total_wakes += u64::from(wakes);
        let tx = take_tx_metrics();
        self.by_kind.add_counts(tx.by_kind);
        if tx.frames > self.max_tx_in_release {
            self.max_tx_in_release = tx.frames;
        }
    }
}

/// Real periodic release scheduler shared identically by guarded and unguarded simulations.
/// Counts skips directly from periodic deadline advancement (`while clock.now() > next_release_at`)
/// rather than deriving skips from a separate elapsed-duration heuristic.
struct PeriodicScheduler {
    next_release_at: Instant,
    period: Duration,
}

impl PeriodicScheduler {
    fn new(start: Instant, period: Duration) -> Self {
        Self {
            next_release_at: start,
            period,
        }
    }

    fn resync(&mut self, now: Instant) {
        self.next_release_at = now;
    }

    fn finish_release(&mut self, clock: &Arc<MockClock>) -> u64 {
        let mut next = self.next_release_at + self.period;
        let mut skipped = 0u64;
        while clock.now() > next {
            skipped += 1;
            next += self.period;
        }
        let rem = next.saturating_duration_since(clock.now());
        if !rem.is_zero() {
            clock.advance(rem);
        }
        self.next_release_at = next;
        skipped
    }
}

#[derive(Clone, Copy)]
enum Window2Policy {
    /// Production guarded policy (`SubReleaseBudget` + `MAX_SERVICE_WAKES = 1` + post-Step-5 refresh).
    Guarded(Option<Duration>),
    /// Pre-fix unguarded policy on the same `ReleaseEngine`, `SgBus`, and `PeriodicScheduler`:
    /// stale Step-2 `urgent_wake` + `MAX_SERVICE_WAKES = 8` + unmargined `release_deadline` +
    /// 2 ms urgent cutoff.
    UnguardedPreFix,
}

fn step_executor_with_policy(
    core: &mut SupervisorInner,
    engine: &mut ReleaseEngine,
    clock: &Arc<MockClock>,
    bus: &SgBus,
    sched: &mut PeriodicScheduler,
    policy: Window2Policy,
    stats: &mut SimStats,
) -> armd::rt_core::ops::ReleaseReport {
    reset_tx_metrics();
    bus.begin_release();
    let release_start = clock.now();
    let release_deadline = release_start + RELEASE_PERIOD;
    let next_gen = engine.releases() + 1;
    let mut now_fn = || clock.now();

    let pre_step5_urgent_wake = if matches!(policy, Window2Policy::UnguardedPreFix)
        && engine.transition().is_some()
    {
        core.post_output_urgent_wake(true, clock.now(), None)
    } else {
        None
    };

    let mut report = engine.step(core, &mut now_fn, DT, release_deadline, next_gen);

    match policy {
        Window2Policy::Guarded(margin_override) => {
            let margin = margin_override
                .unwrap_or_else(|| SubReleaseBudget::default_margin_for_period(RELEASE_PERIOD));
            let wake_budget =
                SubReleaseBudget::for_release(release_start, release_deadline, RELEASE_PERIOD, margin);
            if report.wakes < MAX_SERVICE_WAKES {
                if let Some((wake, kind)) = wake_budget.admit_next_wake(
                    clock.now(),
                    engine.has_pending_urgent(core),
                    &report.poll,
                ) {
                    let now = clock.now();
                    let urgent_stop_pending =
                        kind == SubReleaseWakeKind::UrgentStop || engine.has_pending_urgent(core);
                    let exec_cutoff = if urgent_stop_pending {
                        wake_budget.urgent_stop_cutoff
                    } else {
                        wake_budget.transition_start_cutoff
                    };
                    let target_wake = if urgent_stop_pending { now } else { wake };
                    if now < exec_cutoff && target_wake <= exec_cutoff {
                        let target = target_wake.min(wake_budget.wake_deadline);
                        if target > now {
                            clock.advance(target.saturating_duration_since(now));
                        }
                        let post_now = clock.now();
                        let urgent_stop_now =
                            urgent_stop_pending || engine.has_pending_urgent(core);
                        if let Some(allow_transition_poll) =
                            wake_budget.post_sleep_allow_transition_poll(post_now, urgent_stop_now)
                        {
                            report.wakes += 1;
                            let _ = engine.service_wake_with_clock_opts(
                                core,
                                &mut now_fn,
                                wake_budget.poll_deadline,
                                next_gen,
                                allow_transition_poll,
                                &mut report,
                            );
                        }
                    }
                }
            }
        }
        Window2Policy::UnguardedPreFix => {
            if pre_step5_urgent_wake.is_some() {
                report.poll.urgent_wake = pre_step5_urgent_wake;
            }
            let optional_cutoff = release_deadline
                .checked_sub(Duration::from_millis(9))
                .unwrap_or(release_start);
            let urgent_cutoff = release_deadline
                .checked_sub(DAMIAO_TX_RELEASE_PUBLISH_MARGIN)
                .unwrap_or(release_start);
            let mut next = report
                .poll
                .admitted_wake_before(optional_cutoff, urgent_cutoff);
            while let Some((wake, is_urgent)) = next {
                if report.wakes >= 8 {
                    break;
                }
                let exec_cutoff = if is_urgent {
                    urgent_cutoff
                } else {
                    optional_cutoff
                };
                if clock.now() >= exec_cutoff || wake > exec_cutoff {
                    break;
                }
                if wake > clock.now() {
                    clock.advance(wake.saturating_duration_since(clock.now()));
                }
                report.wakes += 1;
                let _ = engine.service_wake_with_clock(
                    core,
                    &mut now_fn,
                    release_deadline,
                    next_gen,
                    &mut report,
                );
                next = report
                    .poll
                    .admitted_wake_before(optional_cutoff, urgent_cutoff);
            }
        }
    }

    // Account for measured SG2002 control-loop CPU + publish + shadow-flush overhead in the
    // real mock clock before the periodic scheduler advances to the next release boundary.
    clock.advance(SG2002_CPU_OVERHEAD);
    let elapsed = clock.now().saturating_duration_since(release_start);
    let skipped = sched.finish_release(clock);
    stats.record(elapsed, report.wakes, skipped);
    report
}

fn step_executor_guarded(
    fx: &mut ReleaseFixture<SupervisorInner>,
    clock: &Arc<MockClock>,
    bus: &SgBus,
    stats: &mut SimStats,
) -> armd::rt_core::ops::ReleaseReport {
    reset_tx_metrics();
    bus.begin_release();
    let release_start = clock.now();
    let peak_t = Arc::new(Mutex::new(release_start));
    let peak_ref = peak_t.clone();
    let clk = clock.clone();
    let rep = fx.step_with_clock(move || {
        let now = clk.now();
        let mut p = peak_ref.lock().unwrap();
        if now > *p {
            *p = now;
        }
        now
    });
    let peak = *peak_t.lock().unwrap();
    let simulated_work = peak.saturating_duration_since(release_start) + SG2002_CPU_OVERHEAD;
    let skipped = u64::from(simulated_work > RELEASE_PERIOD);
    stats.record(simulated_work, rep.wakes, skipped);
    rep
}

struct CycleSimOutcome {
    stats: SimStats,
    max_gap: Duration,
    expiries: usize,
    max_en_ticks: u32,
    max_dis_ticks: u32,
}

/// Runs the exact same SG2002 enable -> hold -> immediate rest-disable workload on one shared
/// `ReleaseEngine` + `PeriodicScheduler`, varying ONLY the Window-2 wake guard policy.
fn run_enable_hold_rest_disable_workload(
    seed: u64,
    cycles: u64,
    guarded: bool,
    margin_override: Option<Duration>,
) -> CycleSimOutcome {
    let clock = Arc::new(MockClock::new());
    let bus = SgBus::new(clock.clone(), seed, [1, 2, 2, 1, 3, 2, 2]);
    bus.with(|s| s.max_disables_per_tick = Some(2));
    let cfg = build_sg2002_config();
    let drv = build_sg2002_driver(bus.clone(), &cfg);
    let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    core.lease_enabled = false;
    core.rt_executor_owned = true;
    core.register_live_connection(1).unwrap();
    core.set_boot_id(BOOT);

    let (mut engine, mut broker, _tw, _stop) = ReleaseEngine::new(
        BOOT,
        Capacities {
            commands: 64,
            plans: 8,
            replies: 128,
        },
    );
    core.attach_closed_bitset(broker.closed_bitset());

    let policy = if guarded {
        Window2Policy::Guarded(margin_override)
    } else {
        Window2Policy::UnguardedPreFix
    };
    let mut sched = PeriodicScheduler::new(clock.now(), RELEASE_PERIOD);
    let mut stats = SimStats::default();
    let mut seq = 1u64;
    let mut max_en_ticks = 0u32;
    let mut max_dis_ticks = 0u32;

    for cycle in 0..cycles {
        let _ = broker.try_poll(|_, _| DeliveryDecision::Delivered);

        // Exercise stale idle -> FRESHEN on every 4th cycle.
        if cycle % 4 == 0 {
            clock.advance(Duration::from_millis(120));
            sched.resync(clock.now());
        } else {
            for _ in 0..5 {
                let _ = step_executor_with_policy(
                    &mut core,
                    &mut engine,
                    &clock,
                    &bus,
                    &mut sched,
                    policy,
                    &mut stats,
                );
            }
        }

        // Drop enable frames on odd/every-3rd cycles to force multi-tick enable retries.
        if cycle % 2 == 1 {
            bus.with(|s| s.motors[6].drop_enable_count = 1);
        }
        if cycle % 3 == 0 {
            bus.with(|s| s.motors[0].drop_enable_count = 1);
        }

        let auth = core.authority(&engine.ctx(clock.now()));
        broker
            .submit(
                ClientId(1),
                seq,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        seq += 1;

        let mut en_ok = false;
        let mut en_ticks = 0u32;
        for _ in 0..35 {
            en_ticks += 1;
            let rep = step_executor_with_policy(
                &mut core,
                &mut engine,
                &clock,
                &bus,
                &mut sched,
                policy,
                &mut stats,
            );
            if let Some((_, Outcome::Completed)) = rep.transition_ended {
                en_ok = true;
                break;
            }
        }
        assert!(en_ok, "cycle {cycle} (guarded={guarded}): enable failed/timed out");
        max_en_ticks = max_en_ticks.max(en_ticks);

        // Hold for 25 ticks (0.5 s).
        for _ in 0..25 {
            let _ = step_executor_with_policy(
                &mut core,
                &mut engine,
                &clock,
                &bus,
                &mut sched,
                policy,
                &mut stats,
            );
        }

        // Brief motion away and back to rest, then immediate stop + TorqueOff on arrival
        // (0 settle ticks -> unconfirmed K=3 rest window -> enters AwaitRestGate + multi-tick Disable).
        {
            let mut target = core.commanded_positions.clone();
            target[0] = 0.12;
            core.servo_target = Some(target);
        }
        for _ in 0..6 {
            let _ = step_executor_with_policy(
                &mut core,
                &mut engine,
                &clock,
                &bus,
                &mut sched,
                policy,
                &mut stats,
            );
        }
        {
            let rest = core.config.resting_positions();
            core.servo_target = Some(rest.to_vec());
        }
        for _ in 0..24 {
            let _ = step_executor_with_policy(
                &mut core,
                &mut engine,
                &clock,
                &bus,
                &mut sched,
                policy,
                &mut stats,
            );
            if core.measured_positions[0].abs() < 0.005 {
                break;
            }
        }
        core.stop_motion();

        let auth = core.authority(&engine.ctx(clock.now()));
        broker
            .submit(
                ClientId(1),
                seq,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        seq += 1;

        let mut dis_outcome = None;
        let mut dis_ticks = 0u32;
        for _ in 0..50 {
            dis_ticks += 1;
            let rep = step_executor_with_policy(
                &mut core,
                &mut engine,
                &clock,
                &bus,
                &mut sched,
                policy,
                &mut stats,
            );
            if let Some((_, o)) = rep.transition_ended {
                dis_outcome = Some(o);
                break;
            }
        }
        assert_eq!(
            dis_outcome,
            Some(Outcome::Completed),
            "cycle {cycle} (guarded={guarded}): rest-disable failed (state={:?}, torqued={})",
            core.safety.state(),
            core.is_torqued
        );
        max_dis_ticks = max_dis_ticks.max(dis_ticks);
        assert!(!core.is_torqued);
        assert!(matches!(core.safety.state(), SafetyState::Idle));
    }

    CycleSimOutcome {
        stats,
        max_gap: bus.max_arm_ctrl_gap(),
        expiries: bus.total_expiries(),
        max_en_ticks,
        max_dis_ticks,
    }
}

#[test]
fn executor_enable_hold_rest_disable_20x_sg2002_sim() {
    assert_eq!(
        SubReleaseBudget::default_margin_for_period(RELEASE_PERIOD),
        DEFAULT_SUB_RELEASE_MARGIN
    );
    let out = run_enable_hold_rest_disable_workload(0x5B20_2026, 20, true, None);
    let stats = &out.stats;

    println!(
        "[SUBRELEASE-SIM guarded-cycle-20x] releases={} skips={} over_16ms={} max_release_ms={:.2} max_wakes_per_rel={} total_wakes={} max_tx={} max_gap_ms={:.2} expiries={} max_en_ticks={} max_dis_ticks={} by_kind={:?}",
        stats.releases,
        stats.skips,
        stats.over_16ms,
        stats.max_release.as_secs_f64() * 1e3,
        stats.max_wakes_in_release,
        stats.total_wakes,
        stats.max_tx_in_release,
        out.max_gap.as_secs_f64() * 1e3,
        out.expiries,
        out.max_en_ticks,
        out.max_dis_ticks,
        stats.by_kind,
    );

    assert_eq!(out.expiries, 0, "TIMEOUT=2000 must have 0 watchdog expiries");
    assert!(
        out.max_gap <= MAX_ALLOWED_CTRL_GAP,
        "max arm watchdog gap {:?} > 40 ms",
        out.max_gap
    );
    assert_eq!(stats.skips, 0, "expected 0 skipped releases");
    assert!(
        stats.max_release <= MAX_GUARDED_RELEASE,
        "max release {:?} exceeded 16 ms budget",
        stats.max_release
    );
    assert!(
        stats.max_wakes_in_release <= MAX_SERVICE_WAKES,
        "wakes per release {} exceeded MAX_SERVICE_WAKES ({})",
        stats.max_wakes_in_release,
        MAX_SERVICE_WAKES
    );

    // Also prove all transition deadlines (FRESHEN, Readback, Enable Confirm, Multi-tick Rest-Disable)
    // still succeed under 100% sub-release wake deferral (`sub_release_margin = 20 ms`, 0 wakes!).
    let deferred = run_enable_hold_rest_disable_workload(
        0x5B20_2026,
        5,
        true,
        Some(RELEASE_PERIOD),
    );
    println!(
        "[SUBRELEASE-SIM full-deferral-5x] releases={} skips={} over_16ms={} max_release_ms={:.2} total_wakes={} max_gap_ms={:.2} expiries={} max_en_ticks={} max_dis_ticks={}",
        deferred.stats.releases,
        deferred.stats.skips,
        deferred.stats.over_16ms,
        deferred.stats.max_release.as_secs_f64() * 1e3,
        deferred.stats.total_wakes,
        deferred.max_gap.as_secs_f64() * 1e3,
        deferred.expiries,
        deferred.max_en_ticks,
        deferred.max_dis_ticks,
    );
    assert_eq!(deferred.stats.total_wakes, 0, "margin=20ms must defer every transition wake");
    assert_eq!(deferred.stats.skips, 0);
    assert!(deferred.stats.max_release <= MAX_GUARDED_RELEASE);
    assert_eq!(deferred.expiries, 0);
    assert!(deferred.max_gap <= MAX_ALLOWED_CTRL_GAP);
}

#[test]
fn executor_j1_motion_with_stops_sg2002_sim() {
    let clock = Arc::new(MockClock::new());
    let bus = SgBus::new(clock.clone(), 0x5B11_0006, [1, 2, 2, 1, 3, 2, 2]);
    bus.with(|s| s.max_disables_per_tick = Some(2));
    let cfg = build_sg2002_config();
    let drv = build_sg2002_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.rt_executor_owned = true;
    inner.register_live_connection(1).unwrap();
    let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
        inner,
        BOOT,
        Capacities {
            commands: 64,
            plans: 8,
            replies: 128,
        },
        VirtualClock::from_mock_clock((*clock).clone()),
    );

    let mut stats = SimStats::default();
    let mut seq = 1u64;

    // 6 full J1 motion cycles with mid-motion stops, return-to-rest, and immediate rest-disable
    // (mirroring rc3 full run's idle_tail_start transition phase).
    for cycle in 0..6u64 {
        let _ = broker.try_poll(|_, _| DeliveryDecision::Delivered);
        clock.advance(Duration::from_millis(120));
        bus.with(|s| s.motors[6].drop_enable_count = usize::from(cycle % 2 == 0));

        let auth = fx.core.authority(&fx.ctx(fx.now()));
        broker
            .submit(
                ClientId(1),
                seq,
                auth,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        seq += 1;
        let mut en_ok = false;
        for _ in 0..35 {
            let rep = step_executor_guarded(&mut fx, &clock, &bus, &mut stats);
            if let Some((_, Outcome::Completed)) = rep.transition_ended {
                en_ok = true;
                break;
            }
        }
        assert!(en_ok, "J1 cycle {cycle}: enable failed");

        // 150 ticks (3 s) sinusoidal J1 motion with 2 mid-motion stops.
        for tick in 0u64..150 {
            if tick == 50 || tick == 100 {
                fx.core.stop_motion();
                for _ in 0..5 {
                    let _ = step_executor_guarded(&mut fx, &clock, &bus, &mut stats);
                }
            }
            let phase = (tick as f32) * 0.02 * std::f32::consts::TAU * 0.4;
            let mut target = fx.core.commanded_positions.clone();
            target[0] = 0.30 * phase.sin();
            fx.core.servo_target = Some(target);
            let _ = step_executor_guarded(&mut fx, &clock, &bus, &mut stats);
        }

        // Return to rest, stop immediately upon arrival, and trigger rest-disable (`idle_tail_start` phase).
        let rest = fx.core.config.resting_positions();
        fx.core.servo_target = Some(rest.to_vec());
        for _ in 0..40 {
            let _ = step_executor_guarded(&mut fx, &clock, &bus, &mut stats);
            if fx.core.measured_positions[0].abs() < 0.005 {
                break;
            }
        }
        fx.core.stop_motion();

        let auth2 = fx.core.authority(&fx.ctx(fx.now()));
        broker
            .submit(
                ClientId(1),
                seq,
                auth2,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        seq += 1;
        let mut dis_ok = false;
        for _ in 0..50 {
            let rep = step_executor_guarded(&mut fx, &clock, &bus, &mut stats);
            if let Some((_, Outcome::Completed)) = rep.transition_ended {
                dis_ok = true;
                break;
            }
        }
        assert!(dis_ok, "J1 cycle {cycle}: idle_tail_start rest-disable failed");
    }

    let max_gap = bus.max_arm_ctrl_gap();
    let expiries = bus.total_expiries();

    println!(
        "[SUBRELEASE-SIM guarded-j1-stops] releases={} skips={} over_16ms={} max_release_ms={:.2} max_wakes_per_rel={} total_wakes={} max_tx={} max_gap_ms={:.2} expiries={} by_kind={:?}",
        stats.releases,
        stats.skips,
        stats.over_16ms,
        stats.max_release.as_secs_f64() * 1e3,
        stats.max_wakes_in_release,
        stats.total_wakes,
        stats.max_tx_in_release,
        max_gap.as_secs_f64() * 1e3,
        expiries,
        stats.by_kind,
    );

    assert_eq!(expiries, 0, "TIMEOUT=2000 must have 0 watchdog expiries");
    assert!(
        max_gap <= MAX_ALLOWED_CTRL_GAP,
        "max arm watchdog gap {:?} > 40 ms",
        max_gap
    );
    assert_eq!(stats.skips, 0, "expected 0 skipped releases");
    assert!(
        stats.max_release <= MAX_GUARDED_RELEASE,
        "max release {:?} exceeded 16 ms budget",
        stats.max_release
    );
    assert!(stats.max_wakes_in_release <= MAX_SERVICE_WAKES);
}

#[test]
fn positive_control_without_subrelease_guard_reproduces_overrun() {
    // Run the EXACT SAME 20-cycle SG2002 workload and timing model (zero extra synthetic timing
    // penalty!) without the sub-release guard and prove it reproduces > 20 ms release overruns
    // and skipped releases!
    let out = run_enable_hold_rest_disable_workload(0x5B20_2026, 20, false, None);
    let stats = &out.stats;

    println!(
        "[SUBRELEASE-SIM unguarded-cycle-20x] releases={} skips={} over_16ms={} max_release_ms={:.2} max_wakes_per_rel={} total_wakes={} max_tx={} max_gap_ms={:.2} expiries={} max_en_ticks={} max_dis_ticks={} by_kind={:?}",
        stats.releases,
        stats.skips,
        stats.over_16ms,
        stats.max_release.as_secs_f64() * 1e3,
        stats.max_wakes_in_release,
        stats.total_wakes,
        stats.max_tx_in_release,
        out.max_gap.as_secs_f64() * 1e3,
        out.expiries,
        out.max_en_ticks,
        out.max_dis_ticks,
        stats.by_kind,
    );

    assert!(
        stats.max_release > RELEASE_PERIOD && stats.skips >= 1,
        "positive control MUST reproduce > 20 ms overrun and >= 1 skipped release on identical workload without guard (got max={:?}, skips={})",
        stats.max_release,
        stats.skips
    );
}

/// Mock driver that schedules an immediate sub-release wake chain (`wake = now + offset`) to
/// verify `MAX_SERVICE_WAKES == 1` and configurable `sub_release_margin`.
struct WakeProbeDriver {
    clock: Arc<MockClock>,
    q: Vec<f32>,
    enabled: bool,
    pending_polls_left: u32,
    wake_offset: Duration,
    rx_at: Vec<Option<Instant>>,
    seqs: Vec<u64>,
}

impl WakeProbeDriver {
    fn new(clock: Arc<MockClock>, pending_polls: u32, wake_offset: Duration) -> Self {
        let now = clock.now();
        Self {
            clock,
            q: vec![0.0; 7],
            enabled: false,
            pending_polls_left: pending_polls,
            wake_offset,
            rx_at: vec![Some(now); 7],
            seqs: vec![1; 7],
        }
    }
}
