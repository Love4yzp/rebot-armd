//! Lock-free owner diagnostics, drained and formatted off the control thread.

use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use crate::rt_core::ids::ArmId;

/// Diagnostic fields recorded on the RT thread when an authorized stop arrives during a
/// watchdog park; formatted and logged off-thread via [`StopDiagSlot::drain_and_log`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StopDiagRecord {
    pub count: u64,
    pub arm: ArmId,
    pub park_elapsed_us: u64,
    pub park_budget_us: u64,
}

/// Preallocated, lock-free diagnostic slot for `authorized_stop` on the RT thread.
///
/// The RT path only performs plain atomic stores (zero allocations, zero formatting, zero
/// tracing); normal-priority periodic paths ([`crate::rt_core::publish::StateHub::latest`], driven by
/// the dispatcher loop) drain and format via [`Self::drain_and_log_once`].
#[derive(Debug)]
pub struct StopDiagSlot {
    count: AtomicU64,
    drained: AtomicU64,
    arm: AtomicU32,
    park_elapsed_us: AtomicU64,
    park_budget_us: AtomicU64,
}

impl StopDiagSlot {
    pub const fn new() -> Self {
        Self {
            count: AtomicU64::new(0),
            drained: AtomicU64::new(0),
            arm: AtomicU32::new(0),
            park_elapsed_us: AtomicU64::new(0),
            park_budget_us: AtomicU64::new(0),
        }
    }

    /// Records an authorized stop ignored because a watchdog park is running (RT thread:
    /// atomic stores only).
    pub fn record_park_ignored(&self, arm: ArmId, elapsed_s: f64, budget_s: f64) {
        let to_us = |s: f64| if s.is_finite() && s >= 0.0 { (s * 1_000_000.0).min(u64::MAX as f64) as u64 } else { 0 };
        self.arm.store(u32::from(arm.0), Ordering::Relaxed);
        self.park_elapsed_us.store(to_us(elapsed_s), Ordering::Relaxed);
        self.park_budget_us.store(to_us(budget_s), Ordering::Relaxed);
        self.count.fetch_add(1, Ordering::Release);
    }

    /// Total park-ignored stop events recorded so far.
    pub fn count(&self) -> u64 { self.count.load(Ordering::Acquire) }

    /// Returns newly recorded events since `*seen` and advances `*seen` (off-thread).
    pub fn poll(&self, seen: &mut u64) -> Option<StopDiagRecord> {
        let now = self.count.load(Ordering::Acquire);
        if now == *seen { return None; }
        let delta = now.wrapping_sub(*seen);
        *seen = now;
        Some(StopDiagRecord {
            count: delta,
            arm: ArmId(self.arm.load(Ordering::Relaxed) as u16),
            park_elapsed_us: self.park_elapsed_us.load(Ordering::Relaxed),
            park_budget_us: self.park_budget_us.load(Ordering::Relaxed),
        })
    }

    fn emit_log(rec: &StopDiagRecord) {
        tracing::info!(
            "Stop during a watchdog park (arm {}, elapsed {:.2} s / budget {:.2} s, {} event(s)): the park continues (only a new lease takes it over)",
            rec.arm.0,
            rec.park_elapsed_us as f64 / 1_000_000.0,
            rec.park_budget_us as f64 / 1_000_000.0,
            rec.count,
        );
    }

    /// Off-thread drain with caller-managed cursor: formats and emits `tracing::info!` for
    /// newly recorded events since `*seen`.
    pub fn drain_and_log(&self, seen: &mut u64) -> Option<StopDiagRecord> {
        let rec = self.poll(seen)?;
        Self::emit_log(&rec);
        Some(rec)
    }

    /// Off-thread shared drain called by normal-priority periodic paths (e.g.
    /// `StateHub::refresh` driven by the supervisor dispatcher loop): claims unlogged events
    /// via CAS on `self.drained` so each recorded stop event is emitted once.
    pub fn drain_and_log_once(&self) -> Option<StopDiagRecord> {
        loop {
            let prev = self.drained.load(Ordering::Acquire);
            let now = self.count.load(Ordering::Acquire);
            if now == prev { return None; }
            if self.drained.compare_exchange(prev, now, Ordering::AcqRel, Ordering::Acquire).is_ok() {
                let rec = StopDiagRecord {
                    count: now.wrapping_sub(prev),
                    arm: ArmId(self.arm.load(Ordering::Relaxed) as u16),
                    park_elapsed_us: self.park_elapsed_us.load(Ordering::Relaxed),
                    park_budget_us: self.park_budget_us.load(Ordering::Relaxed),
                };
                Self::emit_log(&rec);
                return Some(rec);
            }
        }
    }
}

impl Default for StopDiagSlot {
    fn default() -> Self { Self::new() }
}

static STOP_DIAG: StopDiagSlot = StopDiagSlot::new();

/// Preallocated diagnostic slot written by [`SupervisorInner::authorized_stop`] until step 1
/// moves it onto `ArmCore` / `ExecutorStats`.
pub fn stop_diag() -> &'static StopDiagSlot { &STOP_DIAG }

/// Lock-free fixed-size diagnostic slot for RT gripper force-cap warnings (0 allocs, 0 tracing
/// calls on `armd-control`; drained and emitted off-thread in `StateHub::refresh`).
pub struct GripperForceDiagSlot {
    unavail_count: AtomicU64,
    unavail_drained: AtomicU64,
    unavail_bus_fresh: std::sync::atomic::AtomicBool,
    unavail_has_torque: std::sync::atomic::AtomicBool,
    cap_trip_count: AtomicU64,
    cap_trip_drained: AtomicU64,
    cap_tau_milli_nm: AtomicU32,
    cap_limit_milli_nm: AtomicU32,
    cap_pos_milli_rad: std::sync::atomic::AtomicI32,
    cap_trips: AtomicU32,
    stream_stop_count: AtomicU64,
    stream_stop_drained: AtomicU64,
    stream_stop_max_trips: AtomicU32,
}

impl GripperForceDiagSlot {
    pub const fn new() -> Self {
        Self {
            unavail_count: AtomicU64::new(0),
            unavail_drained: AtomicU64::new(0),
            unavail_bus_fresh: std::sync::atomic::AtomicBool::new(false),
            unavail_has_torque: std::sync::atomic::AtomicBool::new(false),
            cap_trip_count: AtomicU64::new(0),
            cap_trip_drained: AtomicU64::new(0),
            cap_tau_milli_nm: AtomicU32::new(0),
            cap_limit_milli_nm: AtomicU32::new(0),
            cap_pos_milli_rad: std::sync::atomic::AtomicI32::new(0),
            cap_trips: AtomicU32::new(0),
            stream_stop_count: AtomicU64::new(0),
            stream_stop_drained: AtomicU64::new(0),
            stream_stop_max_trips: AtomicU32::new(0),
        }
    }

    pub fn record_feedback_unavailable(&self, bus_fresh: bool, has_torque: bool) {
        self.unavail_bus_fresh.store(bus_fresh, Ordering::Relaxed);
        self.unavail_has_torque.store(has_torque, Ordering::Relaxed);
        self.unavail_count.fetch_add(1, Ordering::Release);
    }

    pub fn record_cap_trip(&self, tau_abs: f32, limit_nm: f32, pos_rad: f32, trips: u32) {
        let to_u32 = |v: f32| if v.is_finite() && v >= 0.0 { (v * 1000.0).min(u32::MAX as f32) as u32 } else { 0 };
        let to_i32 = |v: f32| if v.is_finite() { (v * 1000.0).clamp(i32::MIN as f32, i32::MAX as f32) as i32 } else { 0 };
        self.cap_tau_milli_nm.store(to_u32(tau_abs), Ordering::Relaxed);
        self.cap_limit_milli_nm.store(to_u32(limit_nm), Ordering::Relaxed);
        self.cap_pos_milli_rad.store(to_i32(pos_rad), Ordering::Relaxed);
        self.cap_trips.store(trips, Ordering::Relaxed);
        self.cap_trip_count.fetch_add(1, Ordering::Release);
    }

    pub fn record_stream_stopped(&self, max_trips: u32) {
        self.stream_stop_max_trips.store(max_trips, Ordering::Relaxed);
        self.stream_stop_count.fetch_add(1, Ordering::Release);
    }

    #[cfg(test)]
    pub fn counts(&self) -> (u64, u64, u64) {
        (
            self.unavail_count.load(Ordering::Acquire),
            self.cap_trip_count.load(Ordering::Acquire),
            self.stream_stop_count.load(Ordering::Acquire),
        )
    }

    pub fn drain_and_log_once(&self) {
        loop {
            let prev = self.unavail_drained.load(Ordering::Acquire);
            let now = self.unavail_count.load(Ordering::Acquire);
            if now == prev { break; }
            if self.unavail_drained.compare_exchange(prev, now, Ordering::AcqRel, Ordering::Acquire).is_ok() {
                tracing::warn!(
                    "Gripper close stopped ({} event(s)): feedback_fresh={} torque_feedback={} while max_close_torque_nm is active; holding",
                    now.wrapping_sub(prev),
                    self.unavail_bus_fresh.load(Ordering::Relaxed),
                    self.unavail_has_torque.load(Ordering::Relaxed),
                );
                break;
            }
        }
        loop {
            let prev = self.cap_trip_drained.load(Ordering::Acquire);
            let now = self.cap_trip_count.load(Ordering::Acquire);
            if now == prev { break; }
            if self.cap_trip_drained.compare_exchange(prev, now, Ordering::AcqRel, Ordering::Acquire).is_ok() {
                tracing::warn!(
                    "Gripper torque cap ({} event(s)): |tau| {:.2} N·m above {:.2} N·m at {:.3} rad (trip {} on this contact); holding",
                    now.wrapping_sub(prev),
                    self.cap_tau_milli_nm.load(Ordering::Relaxed) as f32 / 1000.0,
                    self.cap_limit_milli_nm.load(Ordering::Relaxed) as f32 / 1000.0,
                    self.cap_pos_milli_rad.load(Ordering::Relaxed) as f32 / 1000.0,
                    self.cap_trips.load(Ordering::Relaxed),
                );
                break;
            }
        }
        loop {
            let prev = self.stream_stop_drained.load(Ordering::Acquire);
            let now = self.stream_stop_count.load(Ordering::Acquire);
            if now == prev { break; }
            if self.stream_stop_drained.compare_exchange(prev, now, Ordering::AcqRel, Ordering::Acquire).is_ok() {
                tracing::warn!(
                    "Gripper torque cap tripped {} times on one contact under a stream ({} event(s)); stopping the stream",
                    self.stream_stop_max_trips.load(Ordering::Relaxed),
                    now.wrapping_sub(prev),
                );
                break;
            }
        }
    }
}

impl Default for GripperForceDiagSlot {
    fn default() -> Self { Self::new() }
}

static GRIPPER_FORCE_DIAG: GripperForceDiagSlot = GripperForceDiagSlot::new();

pub(crate) fn gripper_force_diag() -> &'static GripperForceDiagSlot { &GRIPPER_FORCE_DIAG }
