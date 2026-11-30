//! Deterministic clock trait, parked allocation probes, and test hooks.

use super::*;

#[cfg(test)]
type ReleaseLedgerProbe = Arc<
    dyn Fn(crate::rt_core::budget::ReleaseBudget, crate::rt_core::budget::ReleaseBudget) + Send + Sync,
>;

#[cfg(feature = "testing")]
use crate::driver::rt_contract::testing::FixtureSetupHook;

/// Deterministic clock hook for [`RtExecutor`] tests (`PersistTestHooks::clock`).
/// Production runs leave `hooks.clock == None` and use real `Instant::now()`, `CLOCK_MONOTONIC`,
/// and `clock_nanosleep` with zero overhead.
#[doc(hidden)]
pub trait ExecutorClock: Send + Sync {
    fn now(&self) -> Instant;
    fn now_ns(&self) -> u64;
    /// Sleeps until `target_ns` (or until `stop` is set). Returns `false` without sleeping if
    /// `now_ns() >= target_ns` on entry, or `true` if the thread genuinely slept/parked.
    fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool;
    fn sleep(&self, dur: Duration, stop: &AtomicBool);
    fn wake(&self) {}
}

/// RAII owner of one raw heap allocation created for allocation-counter positive controls.
/// Freed on drop (typically off-thread, or at release/wake local destruction for final-free controls).
#[doc(hidden)]
pub struct ParkedAlloc {
    pub(super) ptr: *mut u8,
    pub(super) layout: std::alloc::Layout,
}

// SAFETY: uniquely owns the raw allocation until dropped or reallocated.
unsafe impl Send for ParkedAlloc {}

impl ParkedAlloc {
    /// Allocates `size` bytes (align 8) via `std::alloc::alloc` and writes a sentinel byte.
    pub fn new_alloc(size: usize) -> Self {
        let layout = std::alloc::Layout::from_size_align(size.max(8), 8).expect("valid layout");
        // SAFETY: layout has non-zero size.
        let ptr = unsafe { std::alloc::alloc(layout) };
        assert!(!ptr.is_null(), "allocation failed");
        // SAFETY: ptr is valid for `layout.size()` bytes.
        unsafe { *ptr = 0xA5; }
        Self { ptr, layout }
    }

    /// Allocates `size` zeroed bytes (align 8) via `std::alloc::alloc_zeroed`.
    pub fn new_alloc_zeroed(size: usize) -> Self {
        let layout = std::alloc::Layout::from_size_align(size.max(8), 8).expect("valid layout");
        // SAFETY: layout has non-zero size.
        let ptr = unsafe { std::alloc::alloc_zeroed(layout) };
        assert!(!ptr.is_null(), "zeroed allocation failed");
        Self { ptr, layout }
    }

    /// Reallocates this buffer in place via `std::alloc::realloc` without triggering `Drop`.
    pub fn realloc_to(self, new_size: usize) -> Self {
        let this = std::mem::ManuallyDrop::new(self);
        let new_size = new_size.max(8);
        let new_layout = std::alloc::Layout::from_size_align(new_size, this.layout.align()).expect("valid layout");
        // SAFETY: `this.ptr` was allocated with `this.layout`, `new_size > 0`, and `ManuallyDrop` prevents double-free.
        let ptr = unsafe { std::alloc::realloc(this.ptr, this.layout, new_size) };
        assert!(!ptr.is_null(), "reallocation failed");
        Self { ptr, layout: new_layout }
    }
}

impl Drop for ParkedAlloc {
    fn drop(&mut self) {
        // SAFETY: `self.ptr` was allocated with `self.layout` and is uniquely owned here.
        unsafe { std::alloc::dealloc(self.ptr, self.layout); }
    }
}

/// Allocation-free positive-control descriptor injected in the release tail or sub-release wake tail
/// (exact 1-for-1 heap-op counts with zero wrapper allocations or frees).
#[doc(hidden)]
pub enum TailAllocProbe {
    /// Performs exactly 1 `GlobalAlloc::alloc` and parks it off-thread (`alloc=1, dealloc=0`).
    AllocOnce { park: Arc<Mutex<Option<ParkedAlloc>>> },
    /// Performs exactly 1 `GlobalAlloc::alloc_zeroed` and parks it off-thread (`alloc_zeroed=1`).
    AllocZeroedOnce { park: Arc<Mutex<Option<ParkedAlloc>>> },
    /// Performs exactly 1 `GlobalAlloc::realloc` on a pre-allocated buffer and parks it off-thread (`realloc=1`).
    ReallocOnce { existing: Option<ParkedAlloc>, park: Arc<Mutex<Option<ParkedAlloc>>> },
    /// Moves a pre-allocated buffer into a release/wake-scope local so its final `dealloc` runs
    /// during scope-exit local destruction (`dealloc=1`).
    FinalFreeLocal { local: Option<ParkedAlloc> },
    /// Performs BOTH 1 `GlobalAlloc::alloc` (parked off-thread) AND 1 final `dealloc` via
    /// scope-exit local destruction (`alloc=1, dealloc=1`).
    AllocAndFinalFreeLocal {
        local: Option<ParkedAlloc>,
        park: Arc<Mutex<Option<ParkedAlloc>>>,
    },
}

/// Deterministic test hooks for persistence barriers, failure injection, and overrun tests.
#[doc(hidden)]
#[derive(Clone, Default)]
pub struct PersistTestHooks {
    /// Runs on `armd-persist` after grant and before `rename_only()`; `true` exits worker immediately.
    pub after_grant_before_rename: Option<Arc<dyn Fn() -> bool + Send + Sync>>,
    /// Runs on `armd-persist` after `rename_only()` + dir sync and before `Activate`; `true` exits worker immediately.
    pub after_rename_before_activate: Option<Arc<dyn Fn() -> bool + Send + Sync>>,
    /// Runs on `armd-control` after `persist_cmd_rx.is_abandoned()` and before `pop()`.
    pub after_abandoned_check_before_pop: Option<Arc<dyn Fn() + Send + Sync>>,
    /// Overrides parent-directory `sync_all` (e.g. simulate EIO -> `DurableUnconfirmed`).
    pub dir_sync_override: Option<Arc<dyn Fn(&Path) -> std::io::Result<()> + Send + Sync>>,
    /// Forces `ConfigAuthority::persisted()` to fail once (tests Persistence #5 fail-closed reconcile).
    pub fail_persisted_once: Option<Arc<AtomicBool>>,
    /// Forces `armd-persist` to exit cleanly right after pushing the terminal command of its first job.
    pub exit_after_first_job: bool,
    /// Triggers a panic on the N-th release (1-based) on `armd-control`.
    pub panic_on_release: Option<u64>,
    /// Forces `armd-control` init to fail (`Some(true)` returns `real`; `Some(false)` drops `real`).
    pub fail_init: Option<bool>,
    /// Simulates `armd-control` thread spawn failure before ownership is sent to the thread.
    pub fail_control_spawn: bool,
    /// Simulates `armd-rt-monitor` spawn failure before writer custody is transferred.
    pub fail_monitor_spawn: bool,
    /// Injects a one-shot sleep inside the next release body (tests overrun + `skipped_releases`).
    pub release_delay_once: Option<Arc<Mutex<Option<Duration>>>>,
    /// Injects a one-shot sleep strictly AFTER StateHub publication, `tick_us` end mark,
    /// `UsageMark::now()`, and the first dispatcher wake (tests full `release_us` tail coverage).
    pub post_publish_delay_once: Option<Arc<Mutex<Option<Duration>>>>,
    /// Optional deterministic clock for testing release cadence, skipped releases, and sub-release wakes.
    pub clock: Option<Arc<dyn ExecutorClock>>,
    /// Pauses `armd-persist` while `true` (tests persistence queue saturation).
    pub pause_persist_worker: Option<Arc<AtomicBool>>,
    /// Forces `armd-persist` to leave the final `PersistReply` unpopped when exiting (tests surviving off-thread drain).
    pub leave_final_reply_queued: bool,
    /// Optional probe payload attached to the `PersistReply` (tests off-thread drop `ThreadId`).
    pub reply_drop_probe: Option<Arc<Mutex<Option<Box<dyn Any + Send>>>>>,
    /// Optional probe payload carried across `PersistCmd::Reserve` -> `PersistReply::Reserved`
    /// (tests off-thread drop `ThreadId` of actual persistence request payloads).
    pub payload_drop_probe: Option<Arc<Mutex<Option<Box<dyn Any + Send>>>>>,
    /// Positive control: performs one deliberate heap allocation+drop inside the next sub-release wake body.
    pub inject_wake_alloc_once: Option<Arc<AtomicBool>>,
    /// Positive control: exact one-shot heap probe run in the release tail (strictly AFTER `diag_tx.push`
    /// and `hub.wake()`) whose `local` drops at release-scope local destruction.
    pub inject_release_tail_once: Option<Arc<Mutex<Option<TailAllocProbe>>>>,
    /// Positive control: exact one-shot heap probe run in the sub-release wake tail (strictly AFTER
    /// `service_wake` / ack / reclaim drains) whose `local` drops at wake-scope local destruction.
    pub inject_wake_tail_once: Option<Arc<Mutex<Option<TailAllocProbe>>>>,
    /// Injects one pre-built `(PendingZeroCheckPersist, Option<drop_probe>)` on the next release
    /// (tests executor release-tail `persist_job_tx` saturation and off-thread rejected-job drop
    /// with 0 allocations in `actions.rs`).
    pub inject_pending_persist_job_once:
        Option<Arc<Mutex<Option<(PendingZeroCheckPersist, Option<Box<dyn Any + Send>>)>>>>,
    /// Positive control: performs one deliberate `Box::new` allocation inside the next release
    /// body when the `AtomicBool` is true, storing the raw pointer in the `AtomicPtr` for
    /// off-thread reclamation so the release measures `lock_alloc_calls == 1`.
    pub inject_release_alloc_once: Option<Arc<(AtomicBool, std::sync::atomic::AtomicPtr<u64>)>>,
    /// Runs on `armd-control` while handling `MaintenanceOp::CommitShutdown` before replying.
    pub on_commit_shutdown: Option<Arc<dyn Fn() + Send + Sync>>,
    /// Overrides `PANIC_DISABLE_TIMEOUT` for deterministic deadline-observer tests.
    pub panic_disable_timeout: Option<Duration>,
    /// Invoked by the independent panic deadline observer when a blocking driver call stalls
    /// past the panic-disable deadline under `PanicPolicy::StopExecutor`.
    pub on_panic_disable_timeout: Option<Arc<dyn Fn() + Send + Sync>>,
    /// Runs on `armd-control` strictly before Step 6 `StateHub` publication.
    pub before_publish: Option<Arc<dyn Fn() + Send + Sync>>,
    /// Installs test state between releases, outside the measured release.
    #[cfg(feature = "testing")]
    pub after_release_fixture_setup: Option<FixtureSetupHook>,
    /// Receives the ledgers before and after adapter release cleanup.
    #[cfg(test)]
    pub(crate) after_release_ledger: Option<ReleaseLedgerProbe>,
    /// Overrides the bounded reconciliation retry interval for `armd-persist` dir-fsync recovery.
    pub reconcile_retry_interval: Option<Duration>,
    /// Overrides the maximum reconciliation retry attempts for `armd-persist` dir-fsync recovery.
    pub reconcile_max_attempts: Option<u32>,
    /// Runs on `armd-persist` in zero-check reconciliation after the worker-side operator sample
    /// and before `FinishReconcile` is queued (tests owner-side grant validation at commit time).
    pub before_finish_reconcile: Option<Arc<dyn Fn() + Send + Sync>>,
    /// Runs on `armd-persist` after the owner activated a zero-check candidate and before it is
    /// renamed over the official path; `true` exits the worker there (simulated crash).
    pub after_activate_before_publish: Option<Arc<dyn Fn() -> bool + Send + Sync>>,
    /// Fault-injection hook: fails the post-activation official rename (`<official>.pending` ->
    /// `<official>`) once in `publish_pending`.
    pub fail_publish_rename_once: Option<Arc<AtomicBool>>,
    /// Fault-injection hook: fails the post-activation parent-directory fsync once in
    /// `publish_pending` (`DirFsyncUnconfirmed`).
    pub fail_publish_dir_sync_once: Option<Arc<AtomicBool>>,
    /// Deterministic barrier on `armd-persist` strictly AFTER the stop check inside `publish_gate`
    /// and strictly BEFORE `std::fs::rename(&pending, &official)` (tests stop-vs-rename handback
    /// serialization and publish-gate timeout).
    pub before_publish_rename: Option<Arc<dyn Fn() + Send + Sync>>,
    /// Overrides [`DEFAULT_HANDBACK_PUBLISH_GATE_TIMEOUT`] for deterministic stuck-filesystem
    /// handback tests.
    pub handback_publish_gate_timeout: Option<Duration>,
    /// Overrides the owner-side post-activation publication deadline (defaults to
    /// [`crate::supervisor::config::CONFIG_PROPOSAL_BUDGET`], 5 s) for deterministic tests.
    pub publish_deadline_budget: Option<Duration>,
    /// Fault-injection hook: panics in `control_thread_main` startup setup BEFORE `init_res`
    /// `catch_unwind` to verify outer unwind ownership retention.
    pub panic_in_startup_setup: bool,
    /// Fault-injection hook: panics once in the release tail (after `diag_tx.push` and tail
    /// allocation accounting) to verify outer unwind ownership retention into SAFE-HOLD.
    pub panic_in_release_tail_once: Option<Arc<AtomicBool>>,
    /// Fault-injection hook: pauses `armd-control` inside startup init after `core` has been
    /// extracted from the Legacy shell and before `StartupGate::try_settle_ready`.
    /// Tuple is `(entered, gate_open_mutex, gate_cv)`.
    pub pause_in_startup_init: Option<Arc<(AtomicBool, Mutex<bool>, Condvar)>>,
    /// Fault-injection hook: simulates `zero_check_stream_tx.try_push(...)` saturation once on
    /// `armd-control` release tail so tests verify `PERSIST_FAILED` + zero-alloc context discard.
    pub fail_zero_check_stream_push_once: Option<Arc<AtomicBool>>,
}
