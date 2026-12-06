//! Measurement-only RT release probe for stop-class release slack (PR4a-2 step 1).
//!
//! Compiled strictly behind `--features rt-probe` (excluded from release builds).
//! When compiled in with `--rt-probe` off (the default), each control release performs
//! a single relaxed atomic bool load (`PROBE_ENABLED`) and zero clock reads or memory writes.
//! When enabled, a preallocated fixed-size SPSC ring (`RING_CAPACITY = 8192`) captures one
//! fixed-size `Copy` [`ProbeRecord`] per release on the RT thread (zero allocations, zero locks),
//! drained by a normal-priority non-RT background thread (`armd-rt-probe`) and served by
//! `GET /api/v1/diagnostics/rt-probe`.

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
mod imp {
    use std::cell::Cell;
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::sync::{Arc, Mutex, OnceLock};
    use std::thread;
    use std::time::Duration;

    use rtrb::{Consumer, Producer, PushError, RingBuffer};
    use serde::{Deserialize, Serialize};

    /// Fixed capacity of the preallocated RT -> non-RT SPSC probe ring (>= 8192).
    pub const RING_CAPACITY: usize = 8192;

    /// Bounded non-RT retention buffer capacity (65 536 releases ~= 21.8 min at 50 Hz).
    pub const DRAIN_BUFFER_CAPACITY: usize = 65_536;

    /// Non-RT background drain poll interval (normal thread priority, zero RT wakeup syscalls).
    const DRAIN_POLL_INTERVAL: Duration = Duration::from_millis(20);

    // ---- Skip-reason bitflags (why shadow work was skipped on a release) ----
    pub const SKIP_STEP_ERR: u32 = 1 << 0;
    pub const SKIP_POST_OUTPUT_FAILURE: u32 = 1 << 1;
    pub const SKIP_STOPPED_THIS_RELEASE: u32 = 1 << 2;
    pub const SKIP_WAKE_SHADOW_URGENT: u32 = 1 << 3;
    pub const SKIP_RELEASE_FLAGS: u32 = 1 << 4;
    pub const SKIP_CONTROL_STOP: u32 = 1 << 5;
    pub const SKIP_PROGRESS_TRIPPED: u32 = 1 << 6;
    pub const SKIP_SAFE_HOLD_REQUESTED: u32 = 1 << 7;
    pub const SKIP_ESTOP_LATCHED: u32 = 1 << 8;
    pub const SKIP_NO_SHADOW_WINDOW: u32 = 1 << 9;
    pub const SKIP_SHADOW_DISABLED: u32 = 1 << 10;
    pub const SKIP_BUDGET_EXPIRED: u32 = 1 << 11;
    pub const SKIP_FEETECH_SHUTDOWN_PROOF: u32 = 1 << 12;

    // ---- TX outcome / path bitflags ----
    pub const TX_SENT: u32 = 1 << 0;
    pub const TX_MISSING: u32 = 1 << 1;
    pub const TX_REFUSED: u32 = 1 << 2;
    pub const TX_SUB_RELEASE_WAKE: u32 = 1 << 3;
    pub const TX_DRIVER_TAIL: u32 = 1 << 4;
    pub const TX_URGENT_SENT: u32 = 1 << 5;
    pub const TX_PERIODIC_SENT: u32 = 1 << 6;
    pub const TX_SUB_WAKE_URGENT_STOP: u32 = 1 << 7;
    pub const TX_PROTECTION_SENT: u32 = 1 << 8;

    /// Active urgent-TX provenance context on the RT thread (managed by [`UrgentTxGuard`]).
    #[repr(u8)]
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
    pub enum UrgentTxContext {
        #[default]
        None = 0,
        Urgent = 1,
        Protection = 2,
    }

    /// Release event classification for per-class slack & budget analysis.
    ///
    /// First release of a stop-class episode is classified as `Stop` / `StopLeaseLoss` / `Estop` /
    /// `SafeHold`; subsequent held releases while remaining stopped/latched are classified as
    /// `*_hold` (`repeated_hold = true`) so repeated holds never inflate event counts.
    #[repr(u8)]
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
    #[serde(rename_all = "snake_case")]
    pub enum ProbeEventClass {
        #[default]
        Periodic = 0,
        StopHold = 1,
        StopLeaseLossHold = 2,
        EstopHold = 3,
        SafeHoldHold = 4,
        Urgent = 5,
        Stop = 6,
        StopLeaseLoss = 7,
        Estop = 8,
        SafeHold = 9,
    }

    impl ProbeEventClass {
        #[inline]
        pub const fn as_str(self) -> &'static str {
            match self {
                Self::Periodic => "periodic",
                Self::StopHold => "stop_hold",
                Self::StopLeaseLossHold => "stop_lease_loss_hold",
                Self::EstopHold => "estop_hold",
                Self::SafeHoldHold => "safe_hold_hold",
                Self::Urgent => "urgent",
                Self::Stop => "stop",
                Self::StopLeaseLoss => "stop_lease_loss",
                Self::Estop => "estop",
                Self::SafeHold => "safe_hold",
            }
        }

        /// True for first-episode stop/urgent event releases (excludes periodic & repeated holds).
        #[inline]
        pub const fn is_event(self) -> bool {
            matches!(
                self,
                Self::Urgent | Self::Stop | Self::StopLeaseLoss | Self::Estop | Self::SafeHold
            )
        }

        /// Maps a triggering event class to its repeated-hold counterpart.
        #[inline]
        pub const fn to_hold(self) -> Option<Self> {
            match self {
                Self::Stop => Some(Self::StopHold),
                Self::StopLeaseLoss => Some(Self::StopLeaseLossHold),
                Self::Estop => Some(Self::EstopHold),
                Self::SafeHold => Some(Self::SafeHoldHold),
                _ => None,
            }
        }

        /// Returns the higher-precedence class
        /// (`SafeHold > Estop > StopLeaseLoss > Stop > Urgent > *_Hold > Periodic`).
        #[inline]
        pub const fn escalate(self, next: Self) -> Self {
            if (next as u8) > (self as u8) {
                next
            } else {
                self
            }
        }
    }

    /// Fixed-size `Copy` record written once per release into the preallocated SPSC ring.
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
    pub struct ProbeRecord {
        pub session_id: u64,
        pub release_seq: u64,
        pub period_ns: u64,
        pub event_class: ProbeEventClass,
        pub skip_reason_bits: u32,
        pub tx_flags: u32,
        pub repeated_hold: bool,
        pub feetech_shutdown_proof: bool,
        pub shadow_ran: bool,
        pub t_scheduled_ns: u64,
        pub t_wake_ns: u64,
        pub t_urgent_accepted_ns: u64,
        pub t_last_tx_done_ns: u64,
        pub t_sub_wake_enter_ns: u64,
        pub t_sub_wake_done_ns: u64,
        pub t_driver_tail_enter_ns: u64,
        pub t_driver_tail_done_ns: u64,
        pub t_slot_enter_ns: u64,
        pub t_slot_done_ns: u64,
        pub t_release_end_ns: u64,
        pub t_next_planned_ns: u64,
        pub t_next_wake_ns: u64,
        pub wake_skipped: u64,
        pub overrun_skipped: u64,
        pub next_wake_skipped: u64,
        pub shadow_queue_depth_before: u32,
        pub shadow_queue_depth_after: u32,
        pub shadow_staging_drain_ns: u64,
        pub shadow_staging_drain_items: u32,
        pub shadow_tap_commit_ns: u64,
        pub shadow_tap_commit_items: u32,
        pub shadow_latch_scan_ns: u64,
        pub shadow_latch_scan_items: u32,
        pub shadow_reducer_ns: u64,
        pub shadow_reducer_cpu_ns: u64,
        pub shadow_reducer_items: u32,
        pub shadow_reducer_max_item_ns: u64,
        pub shadow_total_cpu_ns: u64,
    }

    const _: () = {
        const fn assert_copy<T: Copy>() {}
        assert_copy::<ProbeRecord>();
    };

    /// Lock-free, zero-allocation SPSC producer end for [`ProbeRecord`].
    pub struct ProbeProducer {
        tx: Producer<ProbeRecord>,
        dropped: Arc<AtomicU64>,
    }

    impl ProbeProducer {
        /// Pushes one record without allocating or blocking; increments drop counter on overflow.
        #[inline]
        pub fn try_push(&mut self, rec: ProbeRecord) -> bool {
            match self.tx.push(rec) {
                Ok(()) => true,
                Err(PushError::Full(_)) => {
                    self.dropped.fetch_add(1, Ordering::Relaxed);
                    false
                }
            }
        }

        #[inline]
        pub fn dropped(&self) -> u64 {
            self.dropped.load(Ordering::Relaxed)
        }
    }

    /// Lock-free SPSC consumer end for [`ProbeRecord`].
    pub struct ProbeConsumer {
        rx: Consumer<ProbeRecord>,
        dropped: Arc<AtomicU64>,
    }

    impl ProbeConsumer {
        #[inline]
        pub fn try_pop(&mut self) -> Option<ProbeRecord> {
            self.rx.pop().ok()
        }

        pub fn drain_into(&mut self, out: &mut Vec<ProbeRecord>) -> usize {
            let mut n = 0;
            while let Ok(rec) = self.rx.pop() {
                out.push(rec);
                n += 1;
            }
            n
        }

        #[inline]
        pub fn dropped(&self) -> u64 {
            self.dropped.load(Ordering::Relaxed)
        }
    }

    /// Allocates a fixed-size SPSC ring of `capacity` records and its shared drop counter.
    pub fn probe_ring(capacity: usize) -> (ProbeProducer, ProbeConsumer) {
        let cap = capacity.max(1);
        let (tx, rx) = RingBuffer::<ProbeRecord>::new(cap);
        let dropped = Arc::new(AtomicU64::new(0));
        (
            ProbeProducer {
                tx,
                dropped: Arc::clone(&dropped),
            },
            ProbeConsumer { rx, dropped },
        )
    }

    /// Monotonic nanoseconds matching `control_loop::mono_now_ns()` (`CLOCK_MONOTONIC` on Linux).
    #[cfg(target_os = "linux")]
    #[inline]
    pub fn mono_ns() -> u64 {
        let mut ts: libc::timespec = unsafe { std::mem::zeroed() };
        unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
        ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
    }

    #[cfg(not(target_os = "linux"))]
    #[inline]
    pub fn mono_ns() -> u64 {
        static START: OnceLock<std::time::Instant> = OnceLock::new();
        START.get_or_init(std::time::Instant::now).elapsed().as_nanos() as u64
    }

    #[inline]
    pub fn thread_cpu_ns() -> u64 {
        crate::diagnostics::tick::thread_cpu_ns()
    }

    /// Global runtime toggle controlled by `--rt-probe` (default off).
    static PROBE_ENABLED: AtomicBool = AtomicBool::new(false);

    /// Monotonically increasing executor session counter (incremented once per `ProbeSession::enter`).
    static NEXT_SESSION_ID: AtomicU64 = AtomicU64::new(0);

    /// Returns the most recently started executor session id (0 before any session starts).
    #[inline]
    pub fn current_session_id() -> u64 {
        NEXT_SESSION_ID.load(Ordering::Relaxed)
    }

    /// Single relaxed atomic bool load; returns `false` when `--rt-probe` is not enabled.
    #[inline]
    pub fn is_enabled() -> bool {
        PROBE_ENABLED.load(Ordering::Relaxed)
    }

    struct DrainStore {
        records: VecDeque<ProbeRecord>,
        total_drained: u64,
        store_evicted: u64,
    }

    impl DrainStore {
        fn new() -> Self {
            Self {
                records: VecDeque::with_capacity(RING_CAPACITY),
                total_drained: 0,
                store_evicted: 0,
            }
        }
    }

    struct ProbeHub {
        /// Taken ONCE by `control_loop::run` before entering the RT loop and returned on exit.
        /// Never locked during any RT release.
        producer_slot: Mutex<Option<ProbeProducer>>,
        /// Non-RT consumer drained continuously by `"armd-rt-probe"` and on-demand by HTTP reads.
        consumer: Mutex<ProbeConsumer>,
        dropped: Arc<AtomicU64>,
        store: Mutex<DrainStore>,
        drain_started: AtomicBool,
    }

    impl ProbeHub {
        fn new() -> Self {
            let (prod, cons) = probe_ring(RING_CAPACITY);
            let dropped = Arc::clone(&prod.dropped);
            Self {
                producer_slot: Mutex::new(Some(prod)),
                consumer: Mutex::new(cons),
                dropped,
                store: Mutex::new(DrainStore::new()),
                drain_started: AtomicBool::new(false),
            }
        }

        fn ensure_drain_thread(hub: &'static Self) {
            if hub
                .drain_started
                .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                let _ = thread::Builder::new()
                    .name("armd-rt-probe".into())
                    .spawn(move || loop {
                        hub.drain_now();
                        thread::sleep(DRAIN_POLL_INTERVAL);
                    });
            }
        }

        fn drain_now(&self) -> usize {
            let mut cons = self.consumer.lock().unwrap_or_else(|e| e.into_inner());
            let mut drained = 0usize;
            let mut store = self.store.lock().unwrap_or_else(|e| e.into_inner());
            while let Some(rec) = cons.try_pop() {
                if let Some(prev) = store.records.back_mut() {
                    if prev.t_next_wake_ns == 0
                        && prev.session_id == rec.session_id
                        && prev.release_seq.wrapping_add(1) == rec.release_seq
                    {
                        prev.t_next_wake_ns = rec.t_wake_ns;
                        prev.next_wake_skipped = rec.wake_skipped;
                    }
                }
                if store.records.len() >= DRAIN_BUFFER_CAPACITY {
                    store.records.pop_front();
                    store.store_evicted = store.store_evicted.saturating_add(1);
                }
                store.records.push_back(rec);
                store.total_drained = store.total_drained.saturating_add(1);
                drained += 1;
            }
            drained
        }

        fn take_producer(&self) -> Option<ProbeProducer> {
            self.producer_slot
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .take()
        }

        fn return_producer(&self, prod: ProbeProducer) {
            *self.producer_slot.lock().unwrap_or_else(|e| e.into_inner()) = Some(prod);
        }
    }

    static GLOBAL_HUB: OnceLock<ProbeHub> = OnceLock::new();

    fn global_hub() -> &'static ProbeHub {
        GLOBAL_HUB.get_or_init(ProbeHub::new)
    }

    /// Preallocates the 8192-record SPSC ring, spawns the normal-priority non-RT drain thread,
    /// and enables runtime probing. Safe to call repeatedly.
    pub fn enable() {
        let hub = global_hub();
        ProbeHub::ensure_drain_thread(hub);
        PROBE_ENABLED.store(true, Ordering::Release);
    }

    /// Disables runtime probing (flag off: subsequent releases execute only one relaxed bool load).
    pub fn disable() {
        PROBE_ENABLED.store(false, Ordering::Release);
    }

    /// Status payload returned by `POST /api/v1/diagnostics/rt-probe`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
    pub struct ProbeStatus {
        pub enabled: bool,
        pub drops: u64,
        pub records: usize,
    }

    /// Drains any pending SPSC records into the non-RT store and returns current status counts.
    pub fn status() -> ProbeStatus {
        let enabled = is_enabled();
        let Some(hub) = GLOBAL_HUB.get() else {
            return ProbeStatus {
                enabled,
                drops: 0,
                records: 0,
            };
        };
        hub.drain_now();
        let store = hub.store.lock().unwrap_or_else(|e| e.into_inner());
        ProbeStatus {
            enabled,
            drops: hub.dropped.load(Ordering::Relaxed),
            records: store.records.len(),
        }
    }

    /// Snapshot returned by the non-RT drain endpoint (`GET /api/v1/diagnostics/rt-probe`).
    #[derive(Debug, Clone)]
    pub struct ProbeSnapshot {
        pub enabled: bool,
        pub session_id: u64,
        pub ring_capacity: usize,
        pub ring_dropped: u64,
        pub store_evicted: u64,
        pub total_drained: u64,
        pub records: Vec<ProbeRecord>,
    }

    /// Drains any pending SPSC records into the non-RT store and returns a snapshot.
    /// If `clear` is true, clears the retained non-RT store after copying.
    pub fn snapshot(clear: bool) -> ProbeSnapshot {
        let enabled = is_enabled();
        let session_id = current_session_id();
        let Some(hub) = GLOBAL_HUB.get() else {
            return ProbeSnapshot {
                enabled,
                session_id,
                ring_capacity: RING_CAPACITY,
                ring_dropped: 0,
                store_evicted: 0,
                total_drained: 0,
                records: Vec::new(),
            };
        };
        hub.drain_now();
        let mut store = hub.store.lock().unwrap_or_else(|e| e.into_inner());
        let records: Vec<ProbeRecord> = if clear {
            store.records.drain(..).collect()
        } else {
            store.records.iter().copied().collect()
        };
        ProbeSnapshot {
            enabled,
            session_id,
            ring_capacity: RING_CAPACITY,
            ring_dropped: hub.dropped.load(Ordering::Relaxed),
            store_evicted: store.store_evicted,
            total_drained: store.total_drained,
            records,
        }
    }

    /// Test helper: drains SPSC ring and clears stored records + drop counter.
    #[cfg(any(test, feature = "testing"))]
    pub fn reset_for_test() {
        if let Some(hub) = GLOBAL_HUB.get() {
            hub.drain_now();
            let mut store = hub.store.lock().unwrap_or_else(|e| e.into_inner());
            store.records.clear();
            store.total_drained = 0;
            store.store_evicted = 0;
            hub.dropped.store(0, Ordering::Relaxed);
        }
    }

    // ---- Per-thread RT scratch (zero alloc, zero lock) ----
    thread_local! {
        static ACTIVE_ON: Cell<bool> = const { Cell::new(false) };
        static ACTIVE_REC: Cell<ProbeRecord> = const {
            Cell::new(ProbeRecord {
                session_id: 0,
                release_seq: 0,
                period_ns: 0,
                event_class: ProbeEventClass::Periodic,
                skip_reason_bits: 0,
                tx_flags: 0,
                repeated_hold: false,
                feetech_shutdown_proof: false,
                shadow_ran: false,
                t_scheduled_ns: 0,
                t_wake_ns: 0,
                t_urgent_accepted_ns: 0,
                t_last_tx_done_ns: 0,
                t_sub_wake_enter_ns: 0,
                t_sub_wake_done_ns: 0,
                t_driver_tail_enter_ns: 0,
                t_driver_tail_done_ns: 0,
                t_slot_enter_ns: 0,
                t_slot_done_ns: 0,
                t_release_end_ns: 0,
                t_next_planned_ns: 0,
                t_next_wake_ns: 0,
                wake_skipped: 0,
                overrun_skipped: 0,
                next_wake_skipped: 0,
                shadow_queue_depth_before: 0,
                shadow_queue_depth_after: 0,
                shadow_staging_drain_ns: 0,
                shadow_staging_drain_items: 0,
                shadow_tap_commit_ns: 0,
                shadow_tap_commit_items: 0,
                shadow_latch_scan_ns: 0,
                shadow_latch_scan_items: 0,
                shadow_reducer_ns: 0,
                shadow_reducer_cpu_ns: 0,
                shadow_reducer_items: 0,
                shadow_reducer_max_item_ns: 0,
                shadow_total_cpu_ns: 0,
            })
        };
        static SLOT_CPU_START_NS: Cell<u64> = const { Cell::new(0) };
        static REDUCER_PHASE_START_NS: Cell<u64> = const { Cell::new(0) };
        static REDUCER_PHASE_CPU_START_NS: Cell<u64> = const { Cell::new(0) };
        static REDUCER_MAX_ITEM_NS: Cell<u64> = const { Cell::new(0) };
        static ACTIVE_EPISODE_HOLD: Cell<Option<ProbeEventClass>> = const { Cell::new(None) };
        /// Release-local urgent/protection TX provenance managed strictly via [`UrgentTxGuard`].
        static URGENT_TX_CONTEXT: Cell<UrgentTxContext> = const { Cell::new(UrgentTxContext::None) };
    }

    /// Stack-only RAII guard for [`URGENT_TX_CONTEXT`]. Restores the previous context on drop,
    /// including when a panic unwinds through `catch_unwind`. Zero allocations, zero locks.
    pub struct UrgentTxGuard {
        prev: UrgentTxContext,
        active: bool,
    }

    impl UrgentTxGuard {
        #[inline]
        pub fn enter(ctx: UrgentTxContext) -> Self {
            if !ACTIVE_ON.with(Cell::get) {
                return Self {
                    prev: UrgentTxContext::None,
                    active: false,
                };
            }
            let prev = URGENT_TX_CONTEXT.with(|c| c.replace(ctx));
            Self { prev, active: true }
        }
    }

    impl Drop for UrgentTxGuard {
        #[inline]
        fn drop(&mut self) {
            if self.active {
                URGENT_TX_CONTEXT.with(|c| c.set(self.prev));
            }
        }
    }

    #[inline]
    pub fn is_release_active() -> bool {
        ACTIVE_ON.with(Cell::get)
    }

    #[inline]
    fn with_active_rec(f: impl FnOnce(&mut ProbeRecord)) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        ACTIVE_REC.with(|c| {
            let mut rec = c.get();
            f(&mut rec);
            c.set(rec);
        });
    }

    /// Stack-owned RT control-loop session guard.
    /// Acquires the preallocated SPSC producer ONCE before applying `SCHED_FIFO` and returns it
    /// on drop. Per-release recording is decided once at `begin_release` via one relaxed bool load.
    pub struct ProbeSession {
        producer: Option<ProbeProducer>,
        session_id: u64,
        recording: bool,
    }

    impl ProbeSession {
        /// Enters a control-loop probe session. Must be called BEFORE `SCHED_FIFO` is applied
        /// so runtime `POST /api/v1/diagnostics/rt-probe` toggles perform zero allocations and
        /// zero locks on the RT control thread.
        pub fn enter() -> Self {
            ACTIVE_EPISODE_HOLD.with(|c| c.set(None));
            URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
            let session_id = NEXT_SESSION_ID.fetch_add(1, Ordering::Relaxed) + 1;
            Self {
                producer: global_hub().take_producer(),
                session_id,
                recording: false,
            }
        }

        /// Monotonic session id assigned to this executor session.
        #[inline]
        pub fn session_id(&self) -> u64 {
            self.session_id
        }

        /// True iff the current release is actively recording (decided once at `begin_release`).
        #[inline]
        pub fn is_recording(&self) -> bool {
            self.recording
        }

        /// Starts a release. Decides recording ONCE from a single relaxed atomic bool load.
        /// When disabled, performs zero TLS writes, zero clock reads, and zero ring operations.
        #[inline]
        pub fn begin_release(
            &mut self,
            release_seq: u64,
            period_ns: u64,
            t_scheduled_ns: u64,
            t_wake_ns: u64,
            wake_skipped: u64,
            t_next_planned_ns: u64,
        ) {
            let on = is_enabled();
            self.recording = on;
            if !on {
                return;
            }
            URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
            ACTIVE_REC.with(|c| {
                c.set(ProbeRecord {
                    session_id: self.session_id,
                    release_seq,
                    period_ns,
                    event_class: ProbeEventClass::Periodic,
                    t_scheduled_ns,
                    t_wake_ns,
                    t_next_planned_ns,
                    wake_skipped,
                    ..ProbeRecord::default()
                });
            });
            ACTIVE_ON.with(|c| c.set(true));
        }

        /// Finishes the current release strictly after completion seal.
        /// Uses the per-release `self.recording` decision (never re-reads the global atomic) so
        /// a toggle mid-release always finishes the started record cleanly and never half-publishes.
        #[inline]
        pub fn finish_release(
            &mut self,
            planned_before_overrun_ns: u64,
            next_after_overrun_ns: u64,
            period_ns: u64,
        ) {
            if !self.recording {
                return;
            }
            self.recording = false;
            ACTIVE_ON.with(|c| c.set(false));
            URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
            let end_ns = mono_ns();
            let mut rec = ACTIVE_REC.with(Cell::get);
            rec.t_release_end_ns = end_ns;
            rec.t_next_planned_ns = planned_before_overrun_ns;
            if period_ns > 0 && next_after_overrun_ns > planned_before_overrun_ns {
                rec.overrun_skipped =
                    next_after_overrun_ns.saturating_sub(planned_before_overrun_ns) / period_ns;
            }
            if rec.event_class.is_event()
                && (rec.tx_flags & (TX_URGENT_SENT | TX_PROTECTION_SENT)) == 0
                && (rec.tx_flags & TX_REFUSED) == 0
            {
                rec.tx_flags |= TX_MISSING;
            }
            if let Some(prod) = self.producer.as_mut() {
                prod.try_push(rec);
            }
        }
    }

    impl Drop for ProbeSession {
        fn drop(&mut self) {
            self.recording = false;
            ACTIVE_ON.with(|c| c.set(false));
            ACTIVE_EPISODE_HOLD.with(|c| c.set(None));
            URGENT_TX_CONTEXT.with(|c| c.set(UrgentTxContext::None));
            if let Some(prod) = self.producer.take() {
                if let Some(hub) = GLOBAL_HUB.get() {
                    hub.return_producer(prod);
                }
            }
        }
    }

    // ---- Zero-alloc RT call-site recorders (no-op unless ACTIVE_ON) ----

    #[inline]
    pub fn mark_urgent_accepted(class: ProbeEventClass) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        with_active_rec(|rec| {
            rec.event_class = rec.event_class.escalate(class);
            if rec.t_urgent_accepted_ns == 0 {
                rec.t_urgent_accepted_ns = now;
            }
        });
    }

    /// Stamps a successful transport write at the driver transport boundary (`Ok(())` only).
    /// Urgent/protection vs periodic provenance comes strictly from [`UrgentTxGuard`] or an
    /// already-accepted stop-class release, not inferred from frame kind.
    #[inline]
    pub fn mark_transport_tx_ok() {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let ctx = URGENT_TX_CONTEXT.with(Cell::get);
        let is_protection = ctx == UrgentTxContext::Protection;
        let is_urgent =
            ctx != UrgentTxContext::None || ACTIVE_REC.with(|c| c.get().event_class.is_event());
        if is_urgent {
            let now = mono_ns();
            let extra = if is_protection {
                TX_URGENT_SENT | TX_PROTECTION_SENT
            } else {
                TX_URGENT_SENT
            };
            with_active_rec(|rec| {
                rec.tx_flags |= TX_SENT | extra;
                rec.t_last_tx_done_ns = now;
            });
        } else {
            with_active_rec(|rec| {
                rec.tx_flags |= TX_SENT | TX_PERIODIC_SENT;
            });
        }
    }

    #[inline]
    pub fn mark_tx_refused() {
        with_active_rec(|rec| {
            rec.tx_flags |= TX_REFUSED;
        });
    }

    /// Records refusal/expiration bits from high-level `TickOutput` without stamping `t_last_tx_done_ns`
    /// (successful TX completion is stamped strictly at the transport boundary).
    #[inline]
    pub(crate) fn mark_tick_output(out: &crate::supervisor::types::TickOutput, cap_expired: bool) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        use crate::supervisor::types::TickOutput;
        match out {
            TickOutput::Expired { .. }
            | TickOutput::Error { .. }
            | TickOutput::EstopInhibited { .. }
            | TickOutput::LeaseFenced
            | TickOutput::ActionDeadlineRefused { .. } => {
                mark_tx_refused();
            }
            TickOutput::None if cap_expired => {
                mark_tx_refused();
            }
            TickOutput::Complete { .. } | TickOutput::Deferred { .. } | TickOutput::None => {}
        }
    }

    #[inline]
    pub fn mark_sub_wake_enter(t_ns: u64) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        with_active_rec(|rec| {
            rec.tx_flags |= TX_SUB_RELEASE_WAKE;
            if rec.t_sub_wake_enter_ns == 0 {
                rec.t_sub_wake_enter_ns = t_ns;
            }
        });
    }

    /// Records sub-release wake completion; only `urgent_stop_progressed` marks urgent-stop
    /// progress (`TX_SUB_WAKE_URGENT_STOP` + `Urgent` escalation), keeping ordinary transition
    /// or lifecycle wakes distinct.
    #[inline]
    pub fn mark_sub_wake_done(t_ns: u64, urgent_stop_progressed: bool) {
        with_active_rec(|rec| {
            rec.t_sub_wake_done_ns = t_ns;
            if urgent_stop_progressed {
                rec.tx_flags |= TX_SUB_WAKE_URGENT_STOP;
                rec.event_class = rec.event_class.escalate(ProbeEventClass::Urgent);
            }
        });
    }

    #[inline]
    pub fn mark_driver_tail_enter() {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        with_active_rec(|rec| {
            rec.tx_flags |= TX_DRIVER_TAIL;
            rec.t_driver_tail_enter_ns = now;
        });
    }

    #[inline]
    pub fn mark_driver_tail_done() {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        with_active_rec(|rec| {
            rec.t_driver_tail_done_ns = now;
        });
    }

    #[inline]
    pub fn mark_feetech_shutdown_proof() {
        with_active_rec(|rec| {
            rec.feetech_shutdown_proof = true;
            rec.skip_reason_bits |= SKIP_FEETECH_SHUTDOWN_PROOF;
        });
    }

    #[inline]
    pub fn mark_budget_expired() {
        with_active_rec(|rec| {
            rec.skip_reason_bits |= SKIP_BUDGET_EXPIRED;
        });
    }

    #[inline]
    pub fn mark_slot_enter(
        core: &crate::supervisor::SupervisorInner,
        step_err: bool,
        post_output_fail: bool,
        stopped_this_release: bool,
        wake_shadow_urgent: bool,
        step_release_flags: u32,
        control_stop: bool,
        progress_tripped: bool,
        no_shadow_window: bool,
    ) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        let cpu_now = thread_cpu_ns();
        SLOT_CPU_START_NS.with(|c| c.set(cpu_now));
        let safe_hold_req = core.sessions.is_safe_hold_requested();
        let estop_latched = core.estop_state.is_latched();
        let shadow_enabled = core.torque_shadow.is_enabled();
        let q_before = core.torque_shadow.pending_len().min(u32::MAX as usize) as u32;
        let is_stopped_state = core.safety.state().is_stopped();

        let mut bits = 0u32;
        if step_err {
            bits |= SKIP_STEP_ERR;
        }
        if post_output_fail {
            bits |= SKIP_POST_OUTPUT_FAILURE;
        }
        if stopped_this_release {
            bits |= SKIP_STOPPED_THIS_RELEASE;
        }
        if wake_shadow_urgent {
            bits |= SKIP_WAKE_SHADOW_URGENT;
        }
        if step_release_flags != 0 {
            bits |= SKIP_RELEASE_FLAGS;
        }
        if control_stop {
            bits |= SKIP_CONTROL_STOP;
        }
        if progress_tripped {
            bits |= SKIP_PROGRESS_TRIPPED;
        }
        if safe_hold_req {
            bits |= SKIP_SAFE_HOLD_REQUESTED;
        }
        if estop_latched {
            bits |= SKIP_ESTOP_LATCHED;
        }
        if no_shadow_window {
            bits |= SKIP_NO_SHADOW_WINDOW;
        }
        if !shadow_enabled {
            bits |= SKIP_SHADOW_DISABLED;
        }

        let prev_hold = ACTIVE_EPISODE_HOLD.with(Cell::get);
        let safe_hold_active = post_output_fail || safe_hold_req || progress_tripped;
        let estop_applied_now =
            (step_release_flags & crate::diagnostics::tick::RELEASE_FLAG_ESTOP_APPLIED) != 0;
        let is_torqued = core.is_torqued;

        with_active_rec(|rec| {
            rec.t_slot_enter_ns = now;
            rec.skip_reason_bits |= bits;
            rec.shadow_queue_depth_before = q_before;
            classify_release_episode(
                rec,
                prev_hold,
                safe_hold_active,
                estop_applied_now,
                estop_latched,
                stopped_this_release,
                is_stopped_state,
                is_torqued,
            );
            let next_hold = next_episode_hold_state(
                rec.event_class,
                prev_hold,
                is_stopped_state,
                is_torqued,
                estop_latched,
            );
            ACTIVE_EPISODE_HOLD.with(|c| c.set(next_hold));
        });
    }

    /// Pure episode classifier separating first-release events (`Stop`, `StopLeaseLoss`, `Estop`,
    /// `SafeHold`) from repeated hold releases (`*_hold`, `repeated_hold = true`).
    #[inline]
    pub(crate) fn classify_release_episode(
        rec: &mut ProbeRecord,
        prev_hold: Option<ProbeEventClass>,
        safe_hold_active: bool,
        estop_applied_now: bool,
        estop_latched: bool,
        stopped_this_release: bool,
        is_stopped_state: bool,
        is_torqued: bool,
    ) {
        if safe_hold_active {
            if prev_hold == Some(ProbeEventClass::SafeHoldHold) {
                rec.event_class = rec.event_class.escalate(ProbeEventClass::SafeHoldHold);
                rec.repeated_hold = true;
            } else {
                rec.event_class = rec.event_class.escalate(ProbeEventClass::SafeHold);
            }
        } else if estop_applied_now {
            rec.event_class = rec.event_class.escalate(ProbeEventClass::Estop);
        } else if estop_latched && rec.event_class != ProbeEventClass::Estop {
            rec.event_class = rec.event_class.escalate(ProbeEventClass::EstopHold);
            rec.repeated_hold = true;
        } else if stopped_this_release {
            rec.event_class = rec.event_class.escalate(ProbeEventClass::Stop);
        } else if is_stopped_state && is_torqued && rec.event_class == ProbeEventClass::Periodic {
            if let Some(hold_cls) = prev_hold {
                rec.event_class = hold_cls;
                rec.repeated_hold = true;
            }
        }
        if rec.event_class.is_event() {
            rec.repeated_hold = false;
        }
    }

    #[inline]
    pub(crate) fn next_episode_hold_state(
        class: ProbeEventClass,
        prev_hold: Option<ProbeEventClass>,
        is_stopped_state: bool,
        is_torqued: bool,
        estop_latched: bool,
    ) -> Option<ProbeEventClass> {
        if let Some(hold_cls) = class.to_hold() {
            Some(hold_cls)
        } else if estop_latched {
            Some(ProbeEventClass::EstopHold)
        } else if is_stopped_state && is_torqued {
            prev_hold
        } else {
            None
        }
    }

    #[inline]
    pub fn mark_slot_done(core: &crate::supervisor::SupervisorInner, shadow_ran: bool) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let now = mono_ns();
        let cpu_ns = if shadow_ran {
            thread_cpu_ns().saturating_sub(SLOT_CPU_START_NS.with(Cell::get))
        } else {
            0
        };
        let q_after = core.torque_shadow.pending_len().min(u32::MAX as usize) as u32;
        with_active_rec(|rec| {
            rec.t_slot_done_ns = now;
            rec.shadow_ran = shadow_ran;
            rec.shadow_queue_depth_after = q_after;
            rec.shadow_total_cpu_ns = cpu_ns;
        });
    }

    #[inline]
    pub fn phase_start() -> u64 {
        if ACTIVE_ON.with(Cell::get) {
            mono_ns()
        } else {
            0
        }
    }

    #[inline]
    pub fn mark_staging_drain(start_ns: u64, items: usize) {
        if start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let elapsed = mono_ns().saturating_sub(start_ns);
        let n = items.min(u32::MAX as usize) as u32;
        with_active_rec(|rec| {
            rec.shadow_staging_drain_ns = rec.shadow_staging_drain_ns.saturating_add(elapsed);
            rec.shadow_staging_drain_items = rec.shadow_staging_drain_items.saturating_add(n);
        });
    }

    #[inline]
    pub fn mark_tap_commit(start_ns: u64, items: usize) {
        if start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let elapsed = mono_ns().saturating_sub(start_ns);
        let n = items.min(u32::MAX as usize) as u32;
        with_active_rec(|rec| {
            rec.shadow_tap_commit_ns = rec.shadow_tap_commit_ns.saturating_add(elapsed);
            rec.shadow_tap_commit_items = rec.shadow_tap_commit_items.saturating_add(n);
        });
    }

    #[inline]
    pub fn mark_latch_scan(start_ns: u64, items: u32) {
        if start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let elapsed = mono_ns().saturating_sub(start_ns);
        with_active_rec(|rec| {
            rec.shadow_latch_scan_ns = rec.shadow_latch_scan_ns.saturating_add(elapsed);
            rec.shadow_latch_scan_items = rec.shadow_latch_scan_items.saturating_add(items);
        });
    }

    #[inline]
    pub fn mark_reducer_begin() {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        REDUCER_PHASE_START_NS.with(|c| c.set(mono_ns()));
        REDUCER_PHASE_CPU_START_NS.with(|c| c.set(thread_cpu_ns()));
        REDUCER_MAX_ITEM_NS.with(|c| c.set(0));
    }

    #[inline]
    pub fn mark_reducer_item_done(item_start_ns: u64) {
        if item_start_ns == 0 || !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let elapsed = mono_ns().saturating_sub(item_start_ns);
        REDUCER_MAX_ITEM_NS.with(|c| {
            if elapsed > c.get() {
                c.set(elapsed);
            }
        });
    }

    #[inline]
    pub fn mark_reducer_end(processed: usize) {
        if !ACTIVE_ON.with(Cell::get) {
            return;
        }
        let start = REDUCER_PHASE_START_NS.with(|c| c.replace(0));
        if start == 0 {
            return;
        }
        let wall = mono_ns().saturating_sub(start);
        let cpu = thread_cpu_ns().saturating_sub(REDUCER_PHASE_CPU_START_NS.with(|c| c.replace(0)));
        let max_item = REDUCER_MAX_ITEM_NS.with(|c| c.replace(0));
        let n = processed.min(u32::MAX as usize) as u32;
        with_active_rec(|rec| {
            rec.shadow_reducer_ns = rec.shadow_reducer_ns.saturating_add(wall);
            rec.shadow_reducer_cpu_ns = rec.shadow_reducer_cpu_ns.saturating_add(cpu);
            rec.shadow_reducer_items = rec.shadow_reducer_items.saturating_add(n);
            if max_item > rec.shadow_reducer_max_item_ns {
                rec.shadow_reducer_max_item_ns = max_item;
            }
        });
    }

    /// Formats a [`ProbeSnapshot`] as JSON Lines: first line is a metadata header object
    /// (`{"type":"meta", ...}` including `drops`), followed by one JSON record per line.
    pub fn format_jsonl(snap: &ProbeSnapshot) -> String {
        use std::fmt::Write as _;
        let mut out = String::with_capacity(256 + snap.records.len().saturating_mul(320));
        let _ = writeln!(
            out,
            "{{\"type\":\"meta\",\"enabled\":{},\"session_id\":{},\"ring_capacity\":{},\"drops\":{},\"store_evicted\":{},\"total_drained\":{},\"count\":{}}}",
            snap.enabled,
            snap.session_id,
            snap.ring_capacity,
            snap.ring_dropped,
            snap.store_evicted,
            snap.total_drained,
            snap.records.len(),
        );
        for rec in &snap.records {
            if let Ok(line) = serde_json::to_string(rec) {
                out.push_str(&line);
                out.push('\n');
            }
        }
        out
    }
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
pub use imp::*;

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[inline]
pub const fn is_enabled() -> bool {
    false
}

// ---- Compile-to-nothing call-site macros when `rt-probe` feature is off ----

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_session_enter {
    () => {
        $crate::rt_core::probe::ProbeSession::enter()
    };
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_session_enter {
    () => {
        ()
    };
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_phase_start {
    () => {
        $crate::rt_core::probe::phase_start()
    };
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_phase_start {
    () => {
        ()
    };
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_urgent_tx_guard {
    (urgent_if, $cond:expr) => {
        if $crate::rt_core::probe::is_release_active() && ($cond) {
            Some($crate::rt_core::probe::UrgentTxGuard::enter(
                $crate::rt_core::probe::UrgentTxContext::Urgent,
            ))
        } else {
            None
        }
    };
    (protection) => {
        if $crate::rt_core::probe::is_release_active() {
            Some($crate::rt_core::probe::UrgentTxGuard::enter(
                $crate::rt_core::probe::UrgentTxContext::Protection,
            ))
        } else {
            None
        }
    };
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_urgent_tx_guard {
    ($($tt:tt)*) => {
        ()
    };
}

#[cfg(all(feature = "rt-probe", not(target_arch = "wasm32")))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_mark {
    (begin_release, $sess:expr, $seq:expr, $period:expr, $sched:expr, $wake:expr, $wskip:expr, $next_plan:expr) => {
        ($sess).begin_release($seq, $period, $sched, $wake, $wskip, $next_plan)
    };
    (finish_release, $sess:expr, $planned:expr, $after:expr, $period:expr) => {
        if ($sess).is_recording() {
            ($sess).finish_release($planned, $after, $period);
        }
    };
    (urgent_accepted, $class:ident) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_urgent_accepted($crate::rt_core::probe::ProbeEventClass::$class);
        }
    };
    (transport_tx_ok) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_transport_tx_ok();
        }
    };
    (tx_refused) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_tx_refused();
        }
    };
    (tx_output, $out:expr, $cap_exp:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_tick_output($out, $cap_exp);
        }
    };
    (sub_wake_enter, $t:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_sub_wake_enter($t);
        }
    };
    (sub_wake_done, $t:expr, $urgent_progressed:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_sub_wake_done($t, $urgent_progressed);
        }
    };
    (driver_tail_enter) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_driver_tail_enter();
        }
    };
    (driver_tail_done) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_driver_tail_done();
        }
    };
    (feetech_shutdown_proof) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_feetech_shutdown_proof();
        }
    };
    (budget_expired) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_budget_expired();
        }
    };
    (slot_enter, $core:expr, $step_err:expr, $pof:expr, $stopped:expr, $wsu:expr, $rflags:expr, $cstop:expr, $ptrip:expr, $nosw:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_slot_enter($core, $step_err, $pof, $stopped, $wsu, $rflags, $cstop, $ptrip, $nosw);
        }
    };
    (slot_done, $core:expr, $ran:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_slot_done($core, $ran);
        }
    };
    (staging_drain, $t0:expr, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_staging_drain($t0, $n);
        }
    };
    (tap_commit, $t0:expr, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_tap_commit($t0, $n);
        }
    };
    (latch_scan, $t0:expr, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_latch_scan($t0, $n);
        }
    };
    (reducer_begin) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_reducer_begin();
        }
    };
    (reducer_item_done, $t0:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_reducer_item_done($t0);
        }
    };
    (reducer_end, $n:expr) => {
        if $crate::rt_core::probe::is_release_active() {
            $crate::rt_core::probe::mark_reducer_end($n);
        }
    };
}

#[cfg(not(all(feature = "rt-probe", not(target_arch = "wasm32"))))]
#[macro_export]
#[doc(hidden)]
macro_rules! __rt_probe_mark {
    ($($tt:tt)*) => {{}};
}

pub use crate::__rt_probe_mark as mark;
pub use crate::__rt_probe_phase_start as phase_start;
pub use crate::__rt_probe_session_enter as session_enter;
pub use crate::__rt_probe_urgent_tx_guard as urgent_tx_guard;

#[cfg(all(test, feature = "rt-probe", not(target_arch = "wasm32")))]
mod tests {
    use super::*;
    use std::sync::Mutex;

    /// Serializes unit tests that mutate the process-global `PROBE_ENABLED` / `GLOBAL_HUB`
    /// so `cargo test --lib` (multi-threaded) is as deterministic as `cargo nextest`.
    static TEST_PROBE_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn ring_wrap_and_drop_count_are_exact() {
        let (mut prod, mut cons) = probe_ring(8);
        assert_eq!(prod.dropped(), 0);
        // Push 8 (full), then 3 overflow -> 3 drops
        for seq in 1..=11u64 {
            let ok = prod.try_push(ProbeRecord {
                release_seq: seq,
                ..ProbeRecord::default()
            });
            assert_eq!(ok, seq <= 8);
        }
        assert_eq!(prod.dropped(), 3);
        assert_eq!(cons.dropped(), 3);

        // Drain 4 to force ring wrap-around on subsequent pushes
        let mut got = Vec::new();
        for _ in 0..4 {
            got.push(cons.try_pop().unwrap().release_seq);
        }
        assert_eq!(got, vec![1, 2, 3, 4]);

        // Push 6 more: 4 succeed (wrapping), 2 drop
        for seq in 100..106u64 {
            let ok = prod.try_push(ProbeRecord {
                release_seq: seq,
                ..ProbeRecord::default()
            });
            assert_eq!(ok, seq < 104);
        }
        assert_eq!(prod.dropped(), 5);

        let mut rest = Vec::new();
        let n = cons.drain_into(&mut rest);
        assert_eq!(n, 8);
        let seqs: Vec<u64> = rest.iter().map(|r| r.release_seq).collect();
        assert_eq!(seqs, vec![5, 6, 7, 8, 100, 101, 102, 103]);
    }

    #[test]
    fn default_ring_capacity_meets_design_minimum() {
        const { assert!(RING_CAPACITY >= 8192) };
        let (mut prod, mut cons) = probe_ring(RING_CAPACITY);
        for seq in 1..=(RING_CAPACITY as u64) {
            assert!(prod.try_push(ProbeRecord {
                release_seq: seq,
                ..ProbeRecord::default()
            }));
        }
        assert!(!prod.try_push(ProbeRecord::default()));
        assert_eq!(prod.dropped(), 1);
        assert_eq!(cons.try_pop().unwrap().release_seq, 1);
    }

    #[test]
    fn event_class_escalation_and_jsonl_roundtrip() {
        assert_eq!(
            ProbeEventClass::Periodic.escalate(ProbeEventClass::Stop),
            ProbeEventClass::Stop
        );
        assert_eq!(
            ProbeEventClass::Stop.escalate(ProbeEventClass::Urgent),
            ProbeEventClass::Stop
        );
        assert_eq!(
            ProbeEventClass::Stop.escalate(ProbeEventClass::StopLeaseLoss),
            ProbeEventClass::StopLeaseLoss
        );
        assert_eq!(
            ProbeEventClass::StopLeaseLoss.escalate(ProbeEventClass::Estop),
            ProbeEventClass::Estop
        );
        assert_eq!(
            ProbeEventClass::Estop.escalate(ProbeEventClass::SafeHold),
            ProbeEventClass::SafeHold
        );

        let rec = ProbeRecord {
            session_id: 7,
            release_seq: 42,
            period_ns: 20_000_000,
            event_class: ProbeEventClass::Stop,
            skip_reason_bits: SKIP_STOPPED_THIS_RELEASE,
            tx_flags: TX_SENT,
            t_urgent_accepted_ns: 1_000,
            t_last_tx_done_ns: 2_500,
            t_slot_enter_ns: 3_000,
            t_slot_done_ns: 3_000,
            t_release_end_ns: 4_000,
            t_next_planned_ns: 20_000_000,
            t_next_wake_ns: 20_100_000,
            ..ProbeRecord::default()
        };
        let snap = ProbeSnapshot {
            enabled: true,
            session_id: 7,
            ring_capacity: RING_CAPACITY,
            ring_dropped: 2,
            store_evicted: 0,
            total_drained: 1,
            records: vec![rec],
        };
        let body = format_jsonl(&snap);
        let lines: Vec<&str> = body.lines().collect();
        assert_eq!(lines.len(), 2);
        let meta: serde_json::Value = serde_json::from_str(lines[0]).unwrap();
        assert_eq!(meta["type"], "meta");
        assert_eq!(meta["session_id"], 7);
        assert_eq!(meta["drops"], 2);
        assert_eq!(meta["count"], 1);
        let decoded: ProbeRecord = serde_json::from_str(lines[1]).unwrap();
        assert_eq!(decoded, rec);
    }

    #[test]
    fn toggle_off_marks_evaluate_zero_argument_clock_reads_and_mid_release_toggle_stays_coherent() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());

        disable();
        reset_for_test();
        let mut sess = ProbeSession::enter();

        // 1. Toggle OFF: mark macros must NOT evaluate argument expressions (zero clock reads).
        let clock_reads = AtomicUsize::new(0);
        let counting_clock = || -> u64 {
            clock_reads.fetch_add(1, Ordering::Relaxed);
            123_456
        };
        sess.begin_release(1, 20_000_000, 1_000, 1_010, 0, 20_001_000);
        assert!(!sess.is_recording());
        assert!(!is_release_active());
        crate::rt_core::probe::mark!(sub_wake_enter, counting_clock());
        crate::rt_core::probe::mark!(sub_wake_done, counting_clock(), true);
        crate::rt_core::probe::mark!(finish_release, &mut sess, counting_clock(), counting_clock(), 20_000_000);
        assert_eq!(
            clock_reads.load(Ordering::Relaxed),
            0,
            "toggle-off release must evaluate zero clock arguments at mark sites"
        );
        assert_eq!(status().records, 0);

        // 2. Toggle OFF -> ON mid-release: current release still records nothing, never half-publishes.
        sess.begin_release(2, 20_000_000, 20_001_000, 20_001_020, 0, 40_001_000);
        assert!(!sess.is_recording());
        enable();
        crate::rt_core::probe::mark!(sub_wake_enter, counting_clock());
        assert_eq!(clock_reads.load(Ordering::Relaxed), 0);
        crate::rt_core::probe::mark!(finish_release, &mut sess, 40_001_000, 40_001_000, 20_000_000);
        assert_eq!(status().records, 0, "OFF->ON mid-release must not half-publish");

        // 3. Toggle ON -> OFF mid-release: started record completes cleanly with t_release_end_ns > 0.
        sess.begin_release(3, 20_000_000, 40_001_000, 40_001_050, 0, 60_001_000);
        assert!(sess.is_recording());
        disable();
        crate::rt_core::probe::mark!(sub_wake_enter, counting_clock());
        assert_eq!(clock_reads.load(Ordering::Relaxed), 1);
        crate::rt_core::probe::mark!(finish_release, &mut sess, 60_001_000, 60_001_000, 20_000_000);

        // Next release is OFF -> emits nothing and does not push anything.
        sess.begin_release(4, 20_000_000, 60_001_000, 60_001_060, 0, 80_001_000);
        assert!(!sess.is_recording());
        crate::rt_core::probe::mark!(finish_release, &mut sess, 80_001_000, 80_001_000, 20_000_000);
        drop(sess);

        let snap = snapshot(true);
        assert_eq!(snap.records.len(), 1);
        assert_eq!(snap.records[0].release_seq, 3);
        assert!(snap.records[0].t_release_end_ns > 0, "ON->OFF mid-release must finish completely");
        assert_eq!(snap.records[0].t_sub_wake_enter_ns, 123_456);
    }

    #[test]
    fn transport_tx_attribution_and_sub_wake_distinction() {
        let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        enable();
        reset_for_test();
        let mut sess = ProbeSession::enter();

        // Release 1: periodic release (even a hold/disable frame) + non-urgent transition wake
        // -> stays Periodic, TX_PERIODIC_SENT only, t_last_tx_done_ns == 0.
        sess.begin_release(10, 20_000_000, 1000, 1010, 0, 20_001_000);
        crate::rt_core::probe::mark!(transport_tx_ok);
        crate::rt_core::probe::mark!(sub_wake_enter, 4000);
        {
            let _g = crate::rt_core::probe::urgent_tx_guard!(urgent_if, false);
            crate::rt_core::probe::mark!(transport_tx_ok);
        }
        crate::rt_core::probe::mark!(sub_wake_done, 5000, false);
        crate::rt_core::probe::mark!(finish_release, &mut sess, 20_001_000, 20_001_000, 20_000_000);

        // Release 2: urgent sub-wake guard -> TX_URGENT_SENT + t_last_tx_done_ns > 0,
        // and cleared immediately when guard drops.
        sess.begin_release(11, 20_000_000, 20_001_000, 20_001_010, 0, 40_001_000);
        crate::rt_core::probe::mark!(sub_wake_enter, 24_000_000);
        {
            let _g = crate::rt_core::probe::urgent_tx_guard!(urgent_if, true);
            crate::rt_core::probe::mark!(transport_tx_ok);
        }
        crate::rt_core::probe::mark!(sub_wake_done, 25_000_000, true);
        crate::rt_core::probe::mark!(finish_release, &mut sess, 40_001_000, 40_001_000, 20_000_000);

        // Release 3: stop-class release (urgent_accepted) -> transport TX stamped urgent.
        sess.begin_release(12, 20_000_000, 40_001_000, 40_001_010, 0, 60_001_000);
        crate::rt_core::probe::mark!(urgent_accepted, Stop);
        crate::rt_core::probe::mark!(transport_tx_ok);
        crate::rt_core::probe::mark!(finish_release, &mut sess, 60_001_000, 60_001_000, 20_000_000);
        drop(sess);
        disable();

        let snap = snapshot(true);
        assert_eq!(snap.records.len(), 3);
        let r1 = snap.records[0];
        assert_eq!(r1.event_class, ProbeEventClass::Periodic);
        assert_ne!(r1.tx_flags & TX_PERIODIC_SENT, 0);
        assert_eq!(r1.tx_flags & TX_URGENT_SENT, 0);
        assert_eq!(r1.tx_flags & TX_SUB_WAKE_URGENT_STOP, 0);
        assert_eq!(r1.t_last_tx_done_ns, 0);

        let r2 = snap.records[1];
        assert_eq!(r2.event_class, ProbeEventClass::Urgent);
        assert_ne!(r2.tx_flags & TX_URGENT_SENT, 0);
        assert_ne!(r2.tx_flags & TX_SUB_WAKE_URGENT_STOP, 0);
        assert!(r2.t_last_tx_done_ns > 0);

        let r3 = snap.records[2];
        assert_eq!(r3.event_class, ProbeEventClass::Stop);
        assert_ne!(r3.tx_flags & TX_URGENT_SENT, 0);
        assert!(r3.t_last_tx_done_ns > 0);
    }

    #[test]
    fn session_id_monotonic_and_drain_does_not_pair_across_sessions() {
        let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        enable();
        reset_for_test();

        let mut s1 = ProbeSession::enter();
        let id1 = s1.session_id();
        s1.begin_release(1, 20_000_000, 1_000, 1_010, 0, 20_001_000);
        crate::rt_core::probe::mark!(finish_release, &mut s1, 20_001_000, 20_001_000, 20_000_000);
        s1.begin_release(2, 20_000_000, 20_001_000, 20_001_050, 0, 40_001_000);
        crate::rt_core::probe::mark!(finish_release, &mut s1, 40_001_000, 40_001_000, 20_000_000);
        drop(s1);

        // Simulated executor restart: release_seq restarts at 3 (or 1), but session_id increments.
        // Even if the new session emits seq == prev_seq + 1 (3), drain must NOT link t_next_wake_ns.
        let mut s2 = ProbeSession::enter();
        let id2 = s2.session_id();
        assert!(id2 > id1, "session_id must be strictly monotonic across restarts");
        s2.begin_release(3, 20_000_000, 100_000_000, 100_000_090, 0, 120_000_000);
        crate::rt_core::probe::mark!(finish_release, &mut s2, 120_000_000, 120_000_000, 20_000_000);
        s2.begin_release(4, 20_000_000, 120_000_000, 120_000_120, 0, 140_000_000);
        crate::rt_core::probe::mark!(finish_release, &mut s2, 140_000_000, 140_000_000, 20_000_000);
        drop(s2);
        disable();

        let snap = snapshot(true);
        assert_eq!(snap.records.len(), 4);
        assert_eq!(snap.records[0].session_id, id1);
        assert_eq!(snap.records[0].t_next_wake_ns, 20_001_050); // paired within session 1
        assert_eq!(snap.records[1].session_id, id1);
        assert_eq!(snap.records[1].t_next_wake_ns, 0); // NOT paired across session boundary
        assert_eq!(snap.records[2].session_id, id2);
        assert_eq!(snap.records[2].t_next_wake_ns, 120_000_120); // paired within session 2
        assert_eq!(snap.records[3].session_id, id2);
        assert_eq!(snap.records[3].t_next_wake_ns, 0);
    }

    #[test]
    fn goal_protection_torque_off_on_periodic_release_records_protection_tx_and_no_tx_missing() {
        let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        enable();
        reset_for_test();
        let mut sess = ProbeSession::enter();

        // Normal periodic release where neither `stopped` nor `progress.tripped()` is set,
        // yet Feetech goal-drift protection sends a protective torque-off in the driver tail
        // before returning `FeetechGoalMismatch` (which later classifies the release SafeHold).
        sess.begin_release(1, 20_000_000, 1_000, 1_010, 0, 20_001_000);
        crate::rt_core::probe::mark!(driver_tail_enter);
        {
            let _tail_g = crate::rt_core::probe::urgent_tx_guard!(urgent_if, false);
            {
                let _prot_g = crate::rt_core::probe::urgent_tx_guard!(protection);
                crate::rt_core::probe::mark!(transport_tx_ok);
            }
        }
        crate::rt_core::probe::mark!(driver_tail_done);
        // Simulate `post_output_failure = Some(FeetechGoalMismatch)` escalating release to SafeHold.
        crate::rt_core::probe::mark!(urgent_accepted, SafeHold);
        crate::rt_core::probe::mark!(finish_release, &mut sess, 20_001_000, 20_001_000, 20_000_000);

        // Next periodic release must NOT inherit protection context.
        sess.begin_release(2, 20_000_000, 20_001_000, 20_001_010, 0, 40_001_000);
        crate::rt_core::probe::mark!(transport_tx_ok);
        crate::rt_core::probe::mark!(finish_release, &mut sess, 40_001_000, 40_001_000, 20_000_000);
        drop(sess);
        disable();

        let snap = snapshot(true);
        assert_eq!(snap.records.len(), 2);
        let r1 = snap.records[0];
        assert_eq!(r1.event_class, ProbeEventClass::SafeHold);
        assert_ne!(r1.tx_flags & TX_URGENT_SENT, 0);
        assert_ne!(r1.tx_flags & TX_PROTECTION_SENT, 0);
        assert_eq!(r1.tx_flags & TX_MISSING, 0, "successful goal-protection TX must not set TX_MISSING");
        assert!(r1.t_last_tx_done_ns > 0);

        let r2 = snap.records[1];
        assert_eq!(r2.event_class, ProbeEventClass::Periodic);
        assert_ne!(r2.tx_flags & TX_PERIODIC_SENT, 0);
        assert_eq!(r2.tx_flags & (TX_URGENT_SENT | TX_PROTECTION_SENT), 0);
        assert_eq!(r2.t_last_tx_done_ns, 0);
    }

    #[test]
    fn urgent_tx_guard_clears_context_on_caught_panic() {
        let _lock = TEST_PROBE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        enable();
        reset_for_test();
        let mut sess = ProbeSession::enter();

        sess.begin_release(1, 20_000_000, 1_000, 1_010, 0, 20_001_000);
        let res_urgent = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _g = crate::rt_core::probe::urgent_tx_guard!(urgent_if, true);
            panic!("simulated panic inside urgent guarded scope");
        }));
        assert!(res_urgent.is_err());

        let res_prot = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _g = crate::rt_core::probe::urgent_tx_guard!(protection);
            panic!("simulated panic inside protection guarded scope");
        }));
        assert!(res_prot.is_err());

        // After both caught panics, TLS context must be cleared so a periodic write stays periodic.
        crate::rt_core::probe::mark!(transport_tx_ok);
        crate::rt_core::probe::mark!(finish_release, &mut sess, 20_001_000, 20_001_000, 20_000_000);
        drop(sess);
        disable();

        let snap = snapshot(true);
        assert_eq!(snap.records.len(), 1);
        let r = snap.records[0];
        assert_eq!(r.event_class, ProbeEventClass::Periodic);
        assert_ne!(r.tx_flags & TX_PERIODIC_SENT, 0);
        assert_eq!(r.tx_flags & (TX_URGENT_SENT | TX_PROTECTION_SENT), 0);
        assert_eq!(r.t_last_tx_done_ns, 0);
    }

    #[test]
    fn event_class_first_episode_vs_repeated_hold_separation() {
        // 1. Stop episode: first release is Stop (not repeated_hold), next held release is StopHold.
        let mut r1 = ProbeRecord::default();
        classify_release_episode(&mut r1, None, false, false, false, true, true, true);
        assert_eq!(r1.event_class, ProbeEventClass::Stop);
        assert!(!r1.repeated_hold);
        let h1 = next_episode_hold_state(r1.event_class, None, true, true, false);
        assert_eq!(h1, Some(ProbeEventClass::StopHold));

        let mut r2 = ProbeRecord::default();
        classify_release_episode(&mut r2, h1, false, false, false, false, true, true);
        assert_eq!(r2.event_class, ProbeEventClass::StopHold);
        assert!(r2.repeated_hold);

        // Resuming motion clears active hold episode back to Periodic.
        let h_moving = next_episode_hold_state(ProbeEventClass::Periodic, h1, false, true, false);
        assert_eq!(h_moving, None);

        // 2. E-stop episode: first release with estop_applied_now is Estop; subsequent latched
        //    releases are EstopHold (never inflating Estop event count).
        let mut e1 = ProbeRecord::default();
        classify_release_episode(&mut e1, None, false, true, true, true, true, true);
        assert_eq!(e1.event_class, ProbeEventClass::Estop);
        assert!(!e1.repeated_hold);
        let eh1 = next_episode_hold_state(e1.event_class, None, true, true, true);
        assert_eq!(eh1, Some(ProbeEventClass::EstopHold));

        let mut e2 = ProbeRecord::default();
        classify_release_episode(&mut e2, eh1, false, false, true, false, true, true);
        assert_eq!(e2.event_class, ProbeEventClass::EstopHold);
        assert!(e2.repeated_hold);

        // 3. Safe-hold episode: triggering release is SafeHold; subsequent is SafeHoldHold.
        let mut s1 = ProbeRecord::default();
        classify_release_episode(&mut s1, None, true, false, false, false, true, true);
        assert_eq!(s1.event_class, ProbeEventClass::SafeHold);
        assert!(!s1.repeated_hold);
        let sh1 = next_episode_hold_state(s1.event_class, None, true, true, false);
        assert_eq!(sh1, Some(ProbeEventClass::SafeHoldHold));

        let mut s2 = ProbeRecord::default();
        classify_release_episode(&mut s2, sh1, true, false, false, false, true, true);
        assert_eq!(s2.event_class, ProbeEventClass::SafeHoldHold);
        assert!(s2.repeated_hold);
    }
}
