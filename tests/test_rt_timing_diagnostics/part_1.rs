use std::collections::VecDeque;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use armd::api::{create_router_full, proxy::DetectorUpstream};
use armd::diagnostics::alloc::{AllocCounts, TimedAlloc};
use armd::diagnostics::tick::{
    classify_release_duration_ns, classify_wake_lateness_ns, take_current_wake_lateness_ns,
    TickSample, TickStats, WakeLatenessGuard, TICK_WINDOW,
};
use armd::diagnostics::DiagnosticsState;
use armd::rt_core::executor::{
    run_periodic_with_clock, ExecutorClock, ExecutorConfig, ExecutorStats, PersistTestHooks,
    DIAG_RING_CAPACITY,
};
use armd::rt_core::sched::{observe_current_thread, MemoryLock};
use armd::{ArmConfig, ArmSupervisor};

#[global_allocator]
static ALLOC: TimedAlloc = TimedAlloc;

// ============================================================================
// Scripted Clock with Deterministic Per-Release Wakeup Lateness Injection
// ============================================================================

struct LatenessClock {
    base: Instant,
    state: Mutex<LatenessClockState>,
    cv: Condvar,
}

struct LatenessClockState {
    now_ns: u64,
    remaining_releases: u64,
    completed_sleeps: u64,
    lateness_queue_ns: VecDeque<u64>,
    waiting_for_ns: Option<u64>,
}

impl LatenessClock {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            base: Instant::now(),
            state: Mutex::new(LatenessClockState {
                now_ns: 0,
                remaining_releases: 0,
                completed_sleeps: 0,
                lateness_queue_ns: VecDeque::new(),
                waiting_for_ns: None,
            }),
            cv: Condvar::new(),
        })
    }

    /// Advances the scripted clock monotonically by `delta_ns` (simulating in-release work).
    fn advance_ns(&self, delta_ns: u64) {
        let mut s = self.state.lock().unwrap();
        s.now_ns = s.now_ns.saturating_add(delta_ns);
        self.cv.notify_all();
    }

    /// Runs `latenesses_ns.len()` releases in lockstep, waking each release at
    /// `scheduled_ns + lateness_ns` and waiting until the control loop parks for the next release.
    fn run_schedule(&self, latenesses_ns: &[u64]) {
        let mut s = self.state.lock().unwrap();
        let start_completed = s.completed_sleeps;
        let expected = start_completed + latenesses_ns.len() as u64;
        for &l in latenesses_ns {
            s.lateness_queue_ns.push_back(l);
        }
        s.remaining_releases += latenesses_ns.len() as u64;
        self.cv.notify_all();
        let deadline = Instant::now() + Duration::from_secs(5);
        while s.completed_sleeps < expected || s.waiting_for_ns.is_none() {
            let rem = deadline.saturating_duration_since(Instant::now());
            assert!(
                !rem.is_zero(),
                "timed out waiting for scripted lateness schedule (completed={}/{}, wait={:?})",
                s.completed_sleeps,
                expected,
                s.waiting_for_ns
            );
            let (next, _) = self.cv.wait_timeout(s, rem).unwrap();
            s = next;
        }
    }
}

impl ExecutorClock for LatenessClock {
    fn now(&self) -> Instant {
        self.base + Duration::from_nanos(self.state.lock().unwrap().now_ns)
    }

    fn now_ns(&self) -> u64 {
        self.state.lock().unwrap().now_ns
    }

    fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
        let mut s = self.state.lock().unwrap();
        if s.now_ns >= target_ns {
            self.cv.notify_all();
            return false;
        }
        while !stop.load(Ordering::Acquire) && s.remaining_releases == 0 {
            s.waiting_for_ns = Some(target_ns);
            self.cv.notify_all();
            s = self.cv.wait(s).unwrap();
        }
        s.waiting_for_ns = None;
        if stop.load(Ordering::Acquire) {
            self.cv.notify_all();
            return true;
        }
        s.remaining_releases -= 1;
        let lateness = s.lateness_queue_ns.pop_front().unwrap_or(0);
        s.now_ns = target_ns.max(s.now_ns).saturating_add(lateness);
        s.completed_sleeps += 1;
        self.cv.notify_all();
        true
    }

    fn sleep(&self, dur: Duration, stop: &AtomicBool) {
        if stop.load(Ordering::Acquire) {
            return;
        }
        let mut s = self.state.lock().unwrap();
        s.now_ns = s.now_ns.saturating_add(dur.as_nanos().min(u128::from(u64::MAX)) as u64);
        self.cv.notify_all();
    }

    fn wake(&self) {
        let _g = self.state.lock().unwrap();
        self.cv.notify_all();
    }
}

async fn serve(supervisor: Arc<ArmSupervisor>) -> std::net::SocketAddr {
    serve_with_auth(supervisor, armd::OperatorAuth::disabled()).await
}

async fn serve_with_auth(
    supervisor: Arc<ArmSupervisor>,
    auth: armd::OperatorAuth,
) -> std::net::SocketAddr {
    let grasp = armd::grasp::GraspDeps::http(DetectorUpstream::from_env(), None);
    let router = create_router_full(
        supervisor,
        DetectorUpstream::from_env(),
        grasp,
        DiagnosticsState::default(),
        auth,
    );
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });
    addr
}

fn pause_hub(sup: &Arc<ArmSupervisor>) -> (mpsc::SyncSender<()>, thread::JoinHandle<()>) {
    let (held_tx, held_rx) = mpsc::sync_channel::<()>(1);
    let (rel_tx, rel_rx) = mpsc::sync_channel::<()>(1);
    let hub = sup.hub().clone();
    let jh = thread::spawn(move || {
        let _guard = hub.reader_guard();
        let _ = held_tx.send(());
        let _ = rel_rx.recv();
    });
    held_rx
        .recv_timeout(Duration::from_secs(2))
        .expect("acquire hub reader_guard");
    (rel_tx, jh)
}

/// Acquires `hub.reader_guard()` and runs one clean primer release so `armd-dispatch` wakes,
/// finishes its pre-lock `drain_sinks()` call, and deterministically blocks on `hub.latest()`
/// before the caller's paused burst starts.
fn pause_dispatch_at_hub(
    sup: &Arc<ArmSupervisor>,
    clock: &LatenessClock,
) -> (mpsc::SyncSender<()>, thread::JoinHandle<()>) {
    let pair = pause_hub(sup);
    clock.run_schedule(&[0]);
    thread::sleep(Duration::from_millis(10));
    pair
}

/// Shared 10-release schedule on a 10 ms period exercising exact boundaries, sub-µs >1 ms
/// classification, and multi-period skips:
/// - Sorted `wake_lateness_us`: [200, 500, 1000, 1000, 2500, 5000, 6200, 10000, 12000, 23400]
///   -> p50 = 2500, p99 = 23400, max = 23400
/// - Strict raw-ns thresholds: over_1ms = 7, over_5ms = 4, over_10ms = 2
/// - Skipped releases on 10 ms period: 1 (10 ms) + 2 (23.4 ms) + 1 (12 ms) = 4
const SCRIPTED_PERIOD_NS: u64 = 10_000_000;
const SCRIPTED_LATENESS_NS: [u64; 10] = [
    200_000,    //  200 us | over: (0,0,0) | skip: 0
    1_000_000,  // 1000 us | over: (0,0,0) | skip: 0 (exact 1.000000 ms is NOT > 1 ms)
    1_000_500,  // 1000 us | over: (1,0,0) | skip: 0 (1.000500 ms IS > 1 ms despite 1000 us trunc)
    2_500_000,  // 2500 us | over: (1,0,0) | skip: 0
    5_000_000,  // 5000 us | over: (1,0,0) | skip: 0 (exact 5.000000 ms is NOT > 5 ms)
    6_200_000,  // 6200 us | over: (1,1,0) | skip: 0
    10_000_000, // 10000 us | over: (1,1,0) | skip: 1 (exact 10.000000 ms -> hits next grid point)
    23_400_000, // 23400 us | over: (1,1,1) | skip: 2
    500_000,    //  500 us | over: (0,0,0) | skip: 0
    12_000_000, // 12000 us | over: (1,1,1) | skip: 1
];

// ============================================================================
// 1. Classifier boundaries, TickStats fallback, and WakeLatenessGuard unwind
// ============================================================================

#[test]
fn classify_wake_lateness_ns_boundaries_and_guard_unwind_safety() {
    assert_eq!(classify_wake_lateness_ns(0), (0, false, false, false));
    assert_eq!(classify_wake_lateness_ns(999_999), (999, false, false, false));
    assert_eq!(classify_wake_lateness_ns(1_000_000), (1_000, false, false, false));
    assert_eq!(classify_wake_lateness_ns(1_000_001), (1_000, true, false, false));
    assert_eq!(classify_wake_lateness_ns(5_000_000), (5_000, true, false, false));
    assert_eq!(classify_wake_lateness_ns(5_000_001), (5_000, true, true, false));
    assert_eq!(classify_wake_lateness_ns(10_000_000), (10_000, true, true, false));
    assert_eq!(classify_wake_lateness_ns(10_000_001), (10_000, true, true, true));
    assert_eq!(classify_wake_lateness_ns(u64::MAX), (u32::MAX, true, true, true));

    // Single authority: ExecutorStats owns cumulative raw-ns threshold counts, while TickStats
    // computes window percentiles from TickSample::wake_lateness_us.
    let exec_stats = ExecutorStats::default();
    let mut stats = TickStats::default();
    for &ns in &SCRIPTED_LATENESS_NS {
        let us = exec_stats.record_wake_lateness_ns(ns);
        stats.record(&TickSample {
            tick_us: 500,
            wake_lateness_us: us,
            ..Default::default()
        });
    }
    let snap = stats.snapshot();
    assert_eq!(snap.wake_lateness_us.p50, 2_500);
    assert_eq!(snap.wake_lateness_us.p99, 23_400);
    assert_eq!(snap.wake_lateness_us.max, 23_400);
    assert_eq!(exec_stats.wake_lateness_over_1ms.load(Ordering::Relaxed), 7);
    assert_eq!(exec_stats.wake_lateness_over_5ms.load(Ordering::Relaxed), 4);
    assert_eq!(exec_stats.wake_lateness_over_10ms.load(Ordering::Relaxed), 2);

    // WakeLatenessGuard restores prior thread-local value even across panic unwind.
    let _ = take_current_wake_lateness_ns();
    let res = std::panic::catch_unwind(|| {
        let _g = WakeLatenessGuard::enter(7_500_000);
        panic!("simulated step panic");
    });
    assert!(res.is_err());
    assert_eq!(take_current_wake_lateness_ns(), 0);
}

// ============================================================================
// 2. Legacy owner: HTTP /api/v1/diagnostics/tick with scripted clock
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_owner_http_diagnostics_reports_exact_lateness_skips_and_sched() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    sup.set_lease_enabled(false).await;
    let clock = LatenessClock::new();
    let stop = Arc::new(AtomicBool::new(false));
    let loop_stats = Arc::new(ExecutorStats::default());
    sup.attach_legacy_loop_stats(loop_stats.clone());

    let rt = tokio::runtime::Handle::current();
    let sup_t = sup.clone();
    let clock_t = clock.clone();
    let stop_t = stop.clone();
    let stats_t = loop_stats.clone();
    let jh = thread::Builder::new()
        .name("armd-control".into())
        .spawn(move || {
            sup_t.set_control_thread_sched(observe_current_thread(&MemoryLock::Skipped(
                "test".into(),
            )));
            run_periodic_with_clock(
                Duration::from_nanos(SCRIPTED_PERIOD_NS),
                &stop_t,
                &stats_t,
                Some(clock_t.as_ref()),
                |dt| {
                    rt.block_on(sup_t.control_tick(dt));
                },
            );
        })
        .unwrap();

    clock.run_schedule(&SCRIPTED_LATENESS_NS);

    let addr = serve(sup.clone()).await;
    let body: serde_json::Value = reqwest::get(format!("http://{addr}/api/v1/diagnostics/tick"))
        .await
        .unwrap()
        .json()
        .await
        .unwrap();

    stop.store(true, Ordering::Release);
    clock.wake();
    jh.join().unwrap();

    assert_eq!(body["owner_mode"], "legacy");
    assert!(body["control_thread"]["policy"].as_str().is_some_and(|p| !p.is_empty()), "{body}");
    assert!(body["control_thread"]["priority"].is_i64(), "{body}");
    assert_eq!(body["window"], 10);
    assert_eq!(body["since_boot_ticks"], 10);
    assert_eq!(body["skipped_releases"], 4);
    assert_eq!(body["diag_dropped"], 0);
    assert_eq!(body["wake_lateness_us"]["p50"], 2_500);
    assert_eq!(body["wake_lateness_us"]["p99"], 23_400);
    assert_eq!(body["wake_lateness_us"]["max"], 23_400);
    assert_eq!(body["wake_lateness_over_1ms"], 7);
    assert_eq!(body["wake_lateness_over_5ms"], 4);
    assert_eq!(body["wake_lateness_over_10ms"], 2);
    assert!(body["max_tick"]["wake_lateness_us"].is_u64(), "{body}");
    for key in ["tick_us", "lock_us", "wait_us", "post_us", "period_us"] {
        assert!(body[key]["max"].is_u64(), "missing {key}");
    }
}

// ============================================================================
// 3. Executor owner: HTTP /api/v1/diagnostics/tick + diag_dropped + zero alloc
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_owner_http_diagnostics_exact_lateness_skips_diag_dropped_and_zero_alloc() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    sup.set_lease_enabled(false).await;
    let clock = LatenessClock::new();

    let mut cfg = ExecutorConfig::for_tests(Duration::from_nanos(SCRIPTED_PERIOD_NS));
    cfg.alloc_timing = true;
    let handle = sup
        .start_executor_with_hooks(
            cfg,
            PersistTestHooks {
                clock: Some(clock.clone()),
                ..Default::default()
            },
        )
        .await
        .unwrap();

    clock.run_schedule(&SCRIPTED_LATENESS_NS);
    assert_eq!(
        handle.stats().completed_releases.load(Ordering::Acquire),
        10
    );
    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "Q1 timing instrumentation must perform 0 heap ops on armd-control"
    );

    let addr = serve(sup.clone()).await;
    let body: serde_json::Value = reqwest::get(format!("http://{addr}/api/v1/diagnostics/tick"))
        .await
        .unwrap()
        .json()
        .await
        .unwrap();

    assert_eq!(body["owner_mode"], "executor");
    assert!(body["control_thread"]["policy"].as_str().is_some_and(|p| !p.is_empty()), "{body}");
    assert!(body["control_thread"]["priority"].is_i64(), "{body}");
    assert_eq!(body["window"], 10);
    assert_eq!(body["since_boot_ticks"], 10);
    assert_eq!(body["skipped_releases"], 4);
    assert_eq!(body["diag_dropped"], 0);
    assert_eq!(body["wake_lateness_us"]["p50"], 2_500);
    assert_eq!(body["wake_lateness_us"]["p99"], 23_400);
    assert_eq!(body["wake_lateness_us"]["max"], 23_400);
    assert_eq!(body["wake_lateness_over_1ms"], 7);
    assert_eq!(body["wake_lateness_over_5ms"], 4);
    assert_eq!(body["wake_lateness_over_10ms"], 2);
    assert!(body["max_tick"]["wake_lateness_us"].is_u64(), "{body}");

    // Saturate the droppable `diag_tx` ring (cap 256) by stalling `armd-dispatch` at `hub.latest()`
    // via `pause_dispatch_at_hub`, and place a 15 ms lateness + 1 skip on the final dropped release.
    let (rel_hub, hub_jh) = pause_dispatch_at_hub(&sup, &clock);
    let mut sat_schedule = vec![100_000u64; DIAG_RING_CAPACITY + 19];
    sat_schedule.push(15_000_000); // > 10 ms, +1 skip on a guaranteed-dropped TickSample!
    clock.run_schedule(&sat_schedule);
    rel_hub.send(()).unwrap();
    hub_jh.join().unwrap();

    let body2: serde_json::Value = reqwest::get(format!("http://{addr}/api/v1/diagnostics/tick"))
        .await
        .unwrap()
        .json()
        .await
        .unwrap();

    assert_eq!(body2["owner_mode"], "executor");
    assert!(
        body2["diag_dropped"].as_u64().unwrap() >= 10,
        "expected diag_dropped >= 10 under full ring, got {}",
        body2["diag_dropped"]
    );
    // Cumulative counters outside `diag_tx` must include the dropped final release (+1 skip, +1 over 1/5/10 ms).
    assert_eq!(body2["skipped_releases"], 5);
    assert_eq!(body2["wake_lateness_over_1ms"], 8);
    assert_eq!(body2["wake_lateness_over_5ms"], 5);
    assert_eq!(body2["wake_lateness_over_10ms"], 3);
    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "saturated diag ring Q1 updates must remain 0 heap ops on armd-control"
    );

    handle.stop_and_join();
}

// ============================================================================
// 4. `scripts/rt_qual/analyze.py`: Q1 fields, diag_dropped, and legacy compat
// ============================================================================

fn run_analyze(load_path: &std::path::Path, devstat_path: Option<&std::path::Path>) -> String {
    let manifest = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let script = manifest.join("scripts/rt_qual/analyze.py");
    let mut cmd = Command::new("python3");
    cmd.arg(&script).arg("--load").arg(load_path);
    if let Some(ds) = devstat_path {
        cmd.arg("--devstat").arg(ds);
    }
    let out = cmd.output().expect("run python3 analyze.py");
    assert!(
        out.status.success(),
        "analyze.py failed ({}): {}",
        out.status,
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8(out.stdout).expect("utf-8 report")
}

fn base_tick_json(period_max: u64, tick_max: u64) -> serde_json::Value {
    serde_json::json!({
        "window": 100,
        "tick_us": { "p50": 500, "p99": 900, "max": tick_max },
        "lock_us": { "p50": 400, "p99": 800, "max": tick_max.saturating_sub(50) },
        "late_count": 0,
        "since_boot_ticks": 100,
        "wait_us": { "p50": 0, "p99": 0, "max": 0 },
        "post_us": { "p50": 10, "p99": 20, "max": 30 },
        "period_us": { "p50": 20000, "p99": 20100, "max": period_max },
        "reader_hold_us": { "p50": 0, "p99": 0, "max": 0 },
        "writer_hold_us": { "p50": 0, "p99": 0, "max": 0 },
        "stats_wait_us": { "p50": 0, "p99": 0, "max": 0 },
        "reader_acquire_us": { "p50": 0, "p99": 0, "max": 0 },
        "writer_acquire_us": { "p50": 0, "p99": 0, "max": 0 },
        "lock_phases": {
            "pre_us": { "p50": 10, "p99": 20, "max": 30 },
            "rx_us": { "p50": 100, "p99": 200, "max": 300 },
            "control_us": { "p50": 100, "p99": 200, "max": 300 },
            "tx_us": { "p50": 100, "p99": 200, "max": 300 },
            "finish_us": { "p50": 20, "p99": 30, "max": 40 },
            "obs_us": { "p50": 50, "p99": 80, "max": 100 },
            "publish_us": { "p50": 10, "p99": 20, "max": 30 }
        },
        "max_tick": {
            "tick_us": tick_max, "wait_us": 0, "lock_us": tick_max.saturating_sub(50),
            "post_us": 30, "period_us": period_max,
            "pre_us": 30, "rx_us": 300, "control_us": 300, "tx_us": 300,
            "finish_us": 40, "obs_us": 100, "publish_us": 30,
            "lock_cpu_us": 500, "lock_vcsw": 0, "lock_ivcsw": 0,
            "lock_majflt": 0, "lock_minflt": 0, "lock_alloc_calls": 0,
            "waited_for": null, "longest_hold": null
        },
        "max_lock": null,
        "control_thread": {
            "policy": "fifo", "priority": 45, "realtime": true,
            "requested_priority": 45, "memory_locked": true, "memory_lock": "locked"
        }
    })
}

#[test]
fn analyze_py_uses_q1_fields_handles_diag_dropped_and_keeps_legacy_compat() {
    let dir = tempfile::tempdir().unwrap();

    // (a) Legacy tickload.json lacking Q1/monotonic fields: proxies & gaps preserved, verdict DIAGNOSTIC ONLY.
    let legacy_path = dir.path().join("legacy_tickload.json");
    let t0 = base_tick_json(22_000, 1_500);
    let mut t1 = base_tick_json(23_000, 1_800);
    t1["since_boot_ticks"] = serde_json::json!(200);
    let legacy = serde_json::json!({ "fault": null, "ticks": [t0, t1] });
    std::fs::write(&legacy_path, serde_json::to_string_pretty(&legacy).unwrap()).unwrap();
    let legacy_rep = run_analyze(&legacy_path, None);
    assert!(legacy_rep.contains("**Overall Verdict: DIAGNOSTIC ONLY"), "{legacy_rep}");
    assert!(legacy_rep.contains("PASS (proxy)"), "{legacy_rep}");
    assert!(legacy_rep.contains("Wake Overrun Proxy (ms)"), "{legacy_rep}");
    assert!(legacy_rep.contains("3.00 (sched overrun proxy)"), "{legacy_rep}");
    assert!(legacy_rep.contains("`skipped_releases`:"), "{legacy_rep}");
    assert!(legacy_rep.contains("`wake_lateness_us`:"), "{legacy_rep}");

    // (b) Full Q1 JSONL with release_us + monotonic counters + diag_dropped == 0:
    //     real fields used, closed gaps omitted!
    let q1_path = dir.path().join("q1_clean.jsonl");
    let mut q0 = base_tick_json(26_000, 1_500);
    q0["instance_id"] = serde_json::json!("armd-test-1");
    q0["boot_id"] = serde_json::json!("boot-uuid-test-1");
    q0["process_start_unix_ns"] = serde_json::json!(1_700_000_000_000_000_000u64);
    q0["owner_mode"] = serde_json::json!("executor");
    q0["loop_active"] = serde_json::json!(true);
    q0["stats_snapshot_lapped"] = serde_json::json!(false);
    q0["stats_writer_drops"] = serde_json::json!(0);
    q0["in_flight_release_us"] = serde_json::json!(0);
    q0["release_us"] = serde_json::json!({ "p50": 600, "p99": 1000, "max": 1600 });
    q0["releases_started"] = serde_json::json!(100);
    q0["releases_total"] = serde_json::json!(100);
    q0["release_us_max_ever"] = serde_json::json!(1600);
    q0["releases_over_10ms"] = serde_json::json!(0);
    q0["releases_over_15ms"] = serde_json::json!(0);
    q0["releases_over_20ms"] = serde_json::json!(0);
    q0["wake_late_max_ever"] = serde_json::json!(750);
    q0["skipped_releases"] = serde_json::json!(0);
    q0["diag_dropped"] = serde_json::json!(0);
    q0["wake_lateness_us"] = serde_json::json!({ "p50": 120, "p99": 400, "max": 750 });
    q0["wake_lateness_over_1ms"] = serde_json::json!(0);
    q0["wake_lateness_over_5ms"] = serde_json::json!(0);
    q0["wake_lateness_over_10ms"] = serde_json::json!(0);

    let mut q_mid = q0.clone();
    q_mid["since_boot_ticks"] = serde_json::json!(250);
    q_mid["releases_started"] = serde_json::json!(250);
    q_mid["releases_total"] = serde_json::json!(250);
    q_mid["wake_lateness_us"] = serde_json::json!({ "p50": 150, "p99": 500, "max": 800 });
    q_mid["wake_late_max_ever"] = serde_json::json!(800);

    let mut q1 = q_mid.clone();
    q1["since_boot_ticks"] = serde_json::json!(300);
    q1["releases_started"] = serde_json::json!(300);
    q1["releases_total"] = serde_json::json!(300);

    let q1_lines = format!(
        "{}\n{}\n{}\n{}\n{}\n",
        serde_json::json!({ "type": "meta", "run_id": "q1-clean", "enabled_loads": { "obs_poll": true } }),
        serde_json::json!({ "type": "sample", "run_id": "q1-clean", "phase": "baseline", "elapsed_s": 0.0, "tick": q0, "counters": { "obs_ok": 0 } }),
        serde_json::json!({ "type": "sample", "run_id": "q1-clean", "phase": "idle_tail_start", "elapsed_s": 3.0, "tick": q_mid, "counters": { "obs_ok": 20 } }),
        serde_json::json!({ "type": "sample", "run_id": "q1-clean", "phase": "final", "elapsed_s": 4.2, "tick": q1, "counters": { "obs_ok": 20 }, "safety_state": "Idle" }),
        serde_json::json!({ "type": "summary", "run_id": "q1-clean", "stop_reason": "completed", "fault": null, "safety_state": "Idle", "terminal_safety_verified": true, "counters": { "obs_ok": 20 } }),
    );
    std::fs::write(&q1_path, q1_lines).unwrap();
    let q1_rep = run_analyze(&q1_path, None);
    assert!(q1_rep.contains("**Owner mode**: `executor`"), "{q1_rep}");
    assert!(q1_rep.contains("`wake_lateness_us` p99/max (ms)"), "{q1_rep}");
    assert!(q1_rep.contains("0.80 (wake lateness)"), "must use real wake_lateness_us.max (0.80 ms), not period proxy (6.00 ms):\n{q1_rep}");
    assert!(q1_rep.contains("skipped_releases delta=0"), "{q1_rep}");
    assert!(!q1_rep.contains("Wake Overrun Proxy"), "{q1_rep}");
    let gaps_sec = q1_rep.split("## 6. Diagnostic Gaps").nth(1).expect("gaps section");
    assert!(!gaps_sec.contains("`skipped_releases`:"), "closed gap should be omitted:\n{gaps_sec}");
    assert!(!gaps_sec.contains("`wake_lateness_us`:"), "closed gap should be omitted:\n{gaps_sec}");

    // (c) All other gates PASS + devstat confirms ARMD_ALLOC_TIMING=1, EXCEPT diag_dropped delta > 0
    // -> MUST force Overall Verdict to INCOMPLETE (not PASS)!
    let devstat_path = dir.path().join("devstat.txt");
    std::fs::write(
        &devstat_path,
        "=== META ===\nrun_id=q1-drop\n=== ONCE_START ===\n--- armd_version ---\nARMD_ALLOC_TIMING=1\n=== ONCE_END ===\n",
    )
    .unwrap();
    let drop_path = dir.path().join("q1_drop.jsonl");
    let mut d0 = q0.clone();
    d0["control_thread_lock_attempts"] = serde_json::json!(0);
    d0["control_thread_alloc_ops"] = serde_json::json!(0);
    d0["enqueue_to_wire_us"] = serde_json::json!({ "p50": 100, "p99": 200, "max": 250 });
    let mut d_mid = d0.clone();
    d_mid["since_boot_ticks"] = serde_json::json!(250);
    d_mid["releases_started"] = serde_json::json!(250);
    d_mid["releases_total"] = serde_json::json!(250);
    d_mid["diag_dropped"] = serde_json::json!(5);
    let mut d1 = d_mid.clone();
    d1["since_boot_ticks"] = serde_json::json!(300);
    d1["releases_started"] = serde_json::json!(300);
    d1["releases_total"] = serde_json::json!(300);
    let drop_lines = format!(
        "{}\n{}\n{}\n{}\n{}\n",
        serde_json::json!({ "type": "meta", "run_id": "q1-drop", "enabled_loads": { "obs_poll": true } }),
        serde_json::json!({ "type": "sample", "run_id": "q1-drop", "phase": "baseline", "elapsed_s": 0.0, "tick": d0, "counters": { "obs_ok": 0 } }),
        serde_json::json!({ "type": "sample", "run_id": "q1-drop", "phase": "idle_tail_start", "elapsed_s": 3.0, "tick": d_mid, "counters": { "obs_ok": 20 } }),
        serde_json::json!({ "type": "sample", "run_id": "q1-drop", "phase": "final", "elapsed_s": 4.2, "tick": d1, "counters": { "obs_ok": 20 }, "safety_state": "Idle" }),
        serde_json::json!({ "type": "summary", "run_id": "q1-drop", "stop_reason": "completed", "fault": null, "safety_state": "Idle", "terminal_safety_verified": true, "counters": { "obs_ok": 20 } }),
    );
    std::fs::write(&drop_path, drop_lines).unwrap();
    let drop_rep = run_analyze(&drop_path, Some(&devstat_path));
    assert!(
        drop_rep.contains("**Overall Verdict: INCOMPLETE (diagnostic samples dropped: diag_dropped delta=5)**"),
        "{drop_rep}"
    );
    assert!(drop_rep.contains("INCOMPLETE (diag_dropped > 0)"), "{drop_rep}");

    // (d) diag_dropped > 0 WITH an observed in-run release breach (>= 20 ms) -> MUST still be FAIL!
    let breach_path = dir.path().join("q1_drop_breach.jsonl");
    let mut b1 = d1.clone();
    b1["release_us"]["max"] = serde_json::json!(25_000);
    b1["release_us_max_ever"] = serde_json::json!(25_000);
    b1["releases_over_20ms"] = serde_json::json!(1);
    b1["tick_us"]["max"] = serde_json::json!(25_000);
    b1["max_tick"]["tick_us"] = serde_json::json!(25_000);
    let breach_lines = format!(
        "{}\n{}\n{}\n{}\n",
        serde_json::json!({ "type": "meta", "run_id": "q1-drop-breach" }),
        serde_json::json!({ "type": "sample", "run_id": "q1-drop-breach", "phase": "baseline", "tick": d0 }),
        serde_json::json!({ "type": "sample", "run_id": "q1-drop-breach", "phase": "final", "tick": b1 }),
        serde_json::json!({ "type": "summary", "run_id": "q1-drop-breach", "stop_reason": "completed", "fault": null }),
    );
    std::fs::write(&breach_path, breach_lines).unwrap();
    let breach_rep = run_analyze(&breach_path, Some(&devstat_path));
    assert!(breach_rep.contains("**Overall Verdict: FAIL**"), "{breach_rep}");

    // (e) Missing required `diag_dropped` with all other criteria clean -> MUST be INVALID (not PASS)!
    let missing_dd_path = dir.path().join("q1_missing_diag_dropped.jsonl");
    let mut m0 = d0.clone();
    m0.as_object_mut().unwrap().remove("diag_dropped");
    let mut m1 = m0.clone();
    m1["since_boot_ticks"] = serde_json::json!(300);
    m1["releases_started"] = serde_json::json!(300);
    m1["releases_total"] = serde_json::json!(300);
    std::fs::write(
        &missing_dd_path,
        format!(
            "{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "q1-missing-dd" }),
            serde_json::json!({ "type": "sample", "run_id": "q1-missing-dd", "phase": "baseline", "tick": m0 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-missing-dd", "phase": "final", "tick": m1 }),
            serde_json::json!({ "type": "summary", "run_id": "q1-missing-dd", "stop_reason": "completed", "fault": null }),
        ),
    )
    .unwrap();
    let missing_dd_rep = run_analyze(&missing_dd_path, Some(&devstat_path));
    assert!(missing_dd_rep.contains("**Overall Verdict: INVALID"), "{missing_dd_rep}");
    assert!(missing_dd_rep.contains("diag_dropped (2/2)"), "{missing_dd_rep}");

    // (f) Mid-run counter reset `0 -> 7 -> 0` on `diag_dropped` & `since_boot_ticks` decrease -> INVALID!
    let reset_dd_path = dir.path().join("q1_reset_dd.jsonl");
    let mut r0 = d0.clone();
    r0["diag_dropped"] = serde_json::json!(0);
    let mut r1 = d0.clone();
    r1["since_boot_ticks"] = serde_json::json!(200);
    r1["releases_started"] = serde_json::json!(200);
    r1["releases_total"] = serde_json::json!(200);
    r1["diag_dropped"] = serde_json::json!(7);
    let mut r2 = d0.clone();
    r2["since_boot_ticks"] = serde_json::json!(50);
    r2["releases_started"] = serde_json::json!(50);
    r2["releases_total"] = serde_json::json!(50);
    r2["diag_dropped"] = serde_json::json!(0);
    std::fs::write(
        &reset_dd_path,
        format!(
            "{}\n{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "q1-reset-dd" }),
            serde_json::json!({ "type": "sample", "run_id": "q1-reset-dd", "phase": "baseline", "tick": r0 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-reset-dd", "phase": "full_load", "tick": r1 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-reset-dd", "phase": "final", "tick": r2 }),
            serde_json::json!({ "type": "summary", "run_id": "q1-reset-dd", "stop_reason": "completed", "fault": null }),
        ),
    )
    .unwrap();
    let reset_dd_rep = run_analyze(&reset_dd_path, Some(&devstat_path));
    assert!(reset_dd_rep.contains("**Overall Verdict: INVALID"), "{reset_dd_rep}");
    assert!(reset_dd_rep.contains("counter decreased mid-run (restart/reset): releases_total"), "{reset_dd_rep}");

    // (g) Mid-run counter reset `0 -> 7 -> 0` on `skipped_releases` (verified in-run breach 0->7 before reset) -> FAIL!
    let reset_skip_path = dir.path().join("q1_reset_skip.jsonl");
    let mut s0 = d0.clone();
    s0["skipped_releases"] = serde_json::json!(0);
    let mut s1 = d0.clone();
    s1["since_boot_ticks"] = serde_json::json!(200);
    s1["releases_started"] = serde_json::json!(200);
    s1["releases_total"] = serde_json::json!(200);
    s1["skipped_releases"] = serde_json::json!(7);
    let mut s2 = d0.clone();
    s2["since_boot_ticks"] = serde_json::json!(50);
    s2["releases_started"] = serde_json::json!(50);
    s2["releases_total"] = serde_json::json!(50);
    s2["skipped_releases"] = serde_json::json!(0);
    std::fs::write(
        &reset_skip_path,
        format!(
            "{}\n{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "q1-reset-skip" }),
            serde_json::json!({ "type": "sample", "run_id": "q1-reset-skip", "phase": "baseline", "tick": s0 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-reset-skip", "phase": "full_load", "tick": s1 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-reset-skip", "phase": "final", "tick": s2 }),
            serde_json::json!({ "type": "summary", "run_id": "q1-reset-skip", "stop_reason": "completed", "fault": null }),
        ),
    )
    .unwrap();
    let reset_skip_rep = run_analyze(&reset_skip_path, Some(&devstat_path));
    assert!(reset_skip_rep.contains("**Overall Verdict: FAIL**"), "{reset_skip_rep}");
    assert!(reset_skip_rep.contains("skipped_releases delta=7"), "{reset_skip_rep}");

    // (h) Partial missing `diag_dropped` on middle sample -> INVALID!
    let partial_dd_path = dir.path().join("q1_partial_dd.jsonl");
    let mut p1 = d0.clone();
    p1["since_boot_ticks"] = serde_json::json!(200);
    p1["releases_started"] = serde_json::json!(200);
    p1["releases_total"] = serde_json::json!(200);
    p1.as_object_mut().unwrap().remove("diag_dropped");
    let mut p2 = d0.clone();
    p2["since_boot_ticks"] = serde_json::json!(300);
    p2["releases_started"] = serde_json::json!(300);
    p2["releases_total"] = serde_json::json!(300);
    std::fs::write(
        &partial_dd_path,
        format!(
            "{}\n{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "q1-partial-dd" }),
            serde_json::json!({ "type": "sample", "run_id": "q1-partial-dd", "phase": "baseline", "tick": d0 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-partial-dd", "phase": "full_load", "tick": p1 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-partial-dd", "phase": "final", "tick": p2 }),
            serde_json::json!({ "type": "summary", "run_id": "q1-partial-dd", "stop_reason": "completed", "fault": null }),
        ),
    )
    .unwrap();
    let partial_dd_rep = run_analyze(&partial_dd_path, Some(&devstat_path));
    assert!(partial_dd_rep.contains("**Overall Verdict: INVALID"), "{partial_dd_rep}");
    assert!(partial_dd_rep.contains("diag_dropped (1/3)"), "{partial_dd_rep}");

    // (i) Recurring phase `full_load -> cooldown -> full_load`: skip occurring during `cooldown`
    // must be attributed strictly to `cooldown` (2 / 0), NOT `full_load` (0 / 0)!
    let recur_path = dir.path().join("q1_recurring_phase.jsonl");
    let mut f0 = q0.clone();
    f0["skipped_releases"] = serde_json::json!(0);
    let mut c1 = q0.clone();
    c1["since_boot_ticks"] = serde_json::json!(200);
    c1["releases_started"] = serde_json::json!(200);
    c1["releases_total"] = serde_json::json!(200);
    c1["skipped_releases"] = serde_json::json!(2);
    let mut f2 = q0.clone();
    f2["since_boot_ticks"] = serde_json::json!(300);
    f2["releases_started"] = serde_json::json!(300);
    f2["releases_total"] = serde_json::json!(300);
    f2["skipped_releases"] = serde_json::json!(2);
    std::fs::write(
        &recur_path,
        format!(
            "{}\n{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "q1-recur" }),
            serde_json::json!({ "type": "sample", "run_id": "q1-recur", "phase": "full_load", "tick": f0 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-recur", "phase": "cooldown", "tick": c1 }),
            serde_json::json!({ "type": "sample", "run_id": "q1-recur", "phase": "full_load", "tick": f2 }),
            serde_json::json!({ "type": "summary", "run_id": "q1-recur", "stop_reason": "completed", "fault": null }),
        ),
    )
    .unwrap();
    let recur_rep = run_analyze(&recur_path, None);
    let fl_line = recur_rep.lines().find(|l| l.starts_with("| `full_load` |")).expect("full_load row");
    let cd_line = recur_rep.lines().find(|l| l.starts_with("| `cooldown` |")).expect("cooldown row");
    assert!(fl_line.contains("| 0 / 0 |"), "full_load must show 0 skips, got: {fl_line}");
    assert!(cd_line.contains("| 2 / 0 |"), "cooldown must show 2 skips, got: {cd_line}");
}

// ============================================================================
// 5. Full `release_us` (25 ms post-publish), >1000-tick rollover, & baseline mark (both owners)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn post_publish_25ms_delay_rollover_and_baseline_mark_both_owners() {
    // Exact boundary classification: 19_999_999 ns is < 20 ms; 20_000_000 ns is >= 20 ms.
    assert_eq!(classify_release_duration_ns(9_999_999), (9_999, false, false, false));
    assert_eq!(classify_release_duration_ns(10_000_000), (10_000, true, false, false));
    assert_eq!(classify_release_duration_ns(14_999_999), (14_999, true, false, false));
    assert_eq!(classify_release_duration_ns(15_000_000), (15_000, true, true, false));
    assert_eq!(classify_release_duration_ns(19_999_999), (19_999, true, true, false));
    assert_eq!(classify_release_duration_ns(20_000_000), (20_000, true, true, true));
    assert_eq!(classify_release_duration_ns(u64::MAX), (u32::MAX, true, true, true));

    // ---- (A) Legacy owner: 25 ms post-publish work + >1000-tick rollover + baseline mark ----
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        sup.set_lease_enabled(false).await;
        let clock = LatenessClock::new();
        let stop = Arc::new(AtomicBool::new(false));
        let loop_stats = Arc::new(ExecutorStats::default());
        sup.attach_legacy_loop_stats(loop_stats.clone());
        let post_delay_ns = Arc::new(std::sync::atomic::AtomicU64::new(25_000_000));

        let rt = tokio::runtime::Handle::current();
        let sup_t = sup.clone();
        let clock_t = clock.clone();
        let stop_t = stop.clone();
        let stats_t = loop_stats.clone();
        let delay_t = post_delay_ns.clone();
        let jh = thread::Builder::new()
            .name("armd-control".into())
            .spawn(move || {
                run_periodic_with_clock(
                    Duration::from_millis(20),
                    &stop_t,
                    &stats_t,
                    Some(clock_t.as_ref()),
                    |dt| {
                        rt.block_on(sup_t.control_tick(dt));
                        // Simulate work AFTER tick_shared/StateHub publication and tick_us end mark.
                        let d = delay_t.swap(0, Ordering::AcqRel);
                        if d > 0 {
                            clock_t.advance_ns(d);
                        }
                    },
                );
            })
            .unwrap();

        clock.run_schedule(&[0]);
        let addr = serve(sup.clone()).await;
        let client = reqwest::Client::new();
        let body: serde_json::Value = client
            .get(format!("http://{addr}/api/v1/diagnostics/tick"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(body["owner_mode"], "legacy");
        assert!(body["instance_id"].as_str().is_some_and(|s| !s.is_empty()));
        assert!(body["tick_us"]["max"].as_u64().unwrap() < 20_000, "tick_us missed post-publish delay: {body}");
        assert!(body["release_us"]["max"].as_u64().unwrap() >= 25_000, "release_us must include 25ms post-publish work: {body}");
        assert!(body["release_us_max_ever"].as_u64().unwrap() >= 25_000, "{body}");
        assert_eq!(body["releases_over_20ms"], 1);
        assert_eq!(body["releases_over_15ms"], 1);
        assert_eq!(body["releases_over_10ms"], 1);
        assert_eq!(body["releases_total"], 1);

        // Roll over TICK_WINDOW + 50 clean releases: window max ages out, monotonic peaks persist!
        let clean = vec![0u64; TICK_WINDOW + 50];
        clock.run_schedule(&clean);
        let rolled: serde_json::Value = client
            .get(format!("http://{addr}/api/v1/diagnostics/tick"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(rolled["window"], TICK_WINDOW);
        assert!(
            rolled["release_us"]["max"].as_u64().unwrap() < 20_000,
            "windowed release_us.max should have aged out past 1000 ticks: {}",
            rolled["release_us"]
        );
        assert!(rolled["release_us_max_ever"].as_u64().unwrap() >= 25_000);
        assert_eq!(rolled["releases_over_20ms"], 1);
        assert_eq!(rolled["releases_total"], (TICK_WINDOW + 51) as u64);

        // Operator baseline marker: pending -> active after next release; superseded POSTs collapse cleanly.
        let m1: serde_json::Value = client
            .post(format!("http://{addr}/api/v1/diagnostics/tick/mark"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(m1["marker_id"], 1);
        assert_eq!(m1["status"], "pending");
        let pending_get: serde_json::Value = client
            .get(format!("http://{addr}/api/v1/diagnostics/tick"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(pending_get["since_marker"]["marker_id"], 1);
        assert_eq!(pending_get["since_marker"]["status"], "pending");

        // Overlapping mark request #2 supersedes #1 before the next release acknowledges.
        let m2: serde_json::Value = client
            .post(format!("http://{addr}/api/v1/diagnostics/tick/mark"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(m2["marker_id"], 2);

        // 1 release acknowledges marker #2 at its completion (not charged to marker #2),
        // then 2 post-marker releases run (one with 12 ms duration + 3 ms wake lateness).
        clock.run_schedule(&[0]);
        post_delay_ns.store(12_000_000, Ordering::Release);
        clock.run_schedule(&[3_000_000, 0]);
        let marked: serde_json::Value = client
            .get(format!("http://{addr}/api/v1/diagnostics/tick"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(marked["since_marker"]["marker_id"], 2);
        assert_eq!(marked["since_marker"]["status"], "active");
        assert_eq!(marked["since_marker"]["releases_total_delta"], 2);
        assert_eq!(marked["since_marker"]["releases_over_10ms_delta"], 1);
        assert_eq!(marked["since_marker"]["releases_over_20ms_delta"], 0);
        assert_eq!(marked["since_marker"]["release_us_max"], 12_000);
        assert_eq!(marked["since_marker"]["wake_late_max"], 3_000);
        // Process-lifetime peaks never reset!
        assert!(marked["release_us_max_ever"].as_u64().unwrap() >= 25_000);
        assert_eq!(marked["releases_over_20ms"], 1);

        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();

        // Stopped legacy loop -> POST /mark must return 503.
        let stopped_resp = client
            .post(format!("http://{addr}/api/v1/diagnostics/tick/mark"))
            .send()
            .await
            .unwrap();
        assert_eq!(stopped_resp.status(), reqwest::StatusCode::SERVICE_UNAVAILABLE);
    }

    // ---- (B) Legacy owner on production wall clock: real 25 ms post-publish sleep ----
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        sup.set_lease_enabled(false).await;
        let stop = Arc::new(AtomicBool::new(false));
        let loop_stats = Arc::new(ExecutorStats::default());
        sup.attach_legacy_loop_stats(loop_stats.clone());
        let slept = Arc::new(AtomicBool::new(false));

        let rt = tokio::runtime::Handle::current();
        let sup_t = sup.clone();
        let stop_t = stop.clone();
        let stats_t = loop_stats.clone();
        let slept_t = slept.clone();
        let jh = thread::Builder::new()
            .name("armd-control".into())
            .spawn(move || {
                armd::rt_core::executor::run_periodic(
                    Duration::from_millis(5),
                    &stop_t,
                    &stats_t,
                    |dt| {
                        rt.block_on(sup_t.control_tick(dt));
                        if !slept_t.swap(true, Ordering::AcqRel) {
                            thread::sleep(Duration::from_millis(25));
                        } else {
                            stop_t.store(true, Ordering::Release);
                        }
                    },
                );
            })
            .unwrap();
        jh.join().unwrap();
        let snap = sup.tick_stats();
        assert!(snap.release_us.max >= 25_000, "real clock release_us.max={}", snap.release_us.max);
        assert!(snap.release_us_max_ever >= 25_000);
        assert_eq!(snap.releases_over_20ms, 1);
    }

    // ---- (C) Executor owner: 25 ms post-publish work + >1000-tick rollover + mark + 0 alloc ----
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        sup.set_lease_enabled(false).await;
        let clock = LatenessClock::new();
        let post_delay = Arc::new(Mutex::new(Some(Duration::from_millis(25))));

        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(20));
        cfg.alloc_timing = true;
        let handle = sup
            .start_executor_with_hooks(
                cfg,
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    post_publish_delay_once: Some(post_delay.clone()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();

        clock.run_schedule(&[0]);
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
        let addr = serve(sup.clone()).await;
        let client = reqwest::Client::new();
        let body: serde_json::Value = client
            .get(format!("http://{addr}/api/v1/diagnostics/tick"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(body["owner_mode"], "executor");
        assert!(
            body["boot_id"].as_str().is_some_and(|s| !s.is_empty()),
            "GET /diagnostics/tick must expose non-empty boot_id: {body}"
        );
        assert!(
            body["process_start_unix_ns"].as_u64().is_some_and(|ns| ns > 0),
            "GET /diagnostics/tick must expose positive process_start_unix_ns: {body}"
        );
        assert!(body["tick_us"]["max"].as_u64().unwrap() < 20_000, "tick_us should exclude post-publish delay: {body}");
        assert!(body["release_us"]["max"].as_u64().unwrap() >= 25_000, "release_us must include 25ms post-publish delay: {body}");
        assert!(body["release_us_max_ever"].as_u64().unwrap() >= 25_000);
        assert_eq!(body["releases_over_20ms"], 1);
        assert_eq!(body["releases_over_15ms"], 1);
        assert_eq!(body["releases_over_10ms"], 1);
        assert_eq!(body["releases_total"], 1);

        // Roll over >1000 clean releases in chunks smaller than DIAG_RING_CAPACITY so diag_dropped stays 0.
        let chunk = vec![0u64; 100];
        for _ in 0..11 {
            clock.run_schedule(&chunk);
            let _ = sup.tick_stats();
        }
        let rolled: serde_json::Value = client
            .get(format!("http://{addr}/api/v1/diagnostics/tick"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(rolled["window"], TICK_WINDOW);
        assert_eq!(rolled["diag_dropped"], 0);
        assert!(
            rolled["release_us"]["max"].as_u64().unwrap() < 20_000,
            "windowed release_us.max must have aged out after 1100 ticks: {}",
            rolled["release_us"]
        );
        assert!(rolled["release_us_max_ever"].as_u64().unwrap() >= 25_000);
        assert_eq!(rolled["releases_over_20ms"], 1);
        assert_eq!(rolled["releases_total"], 1101);

        // Baseline mark in executor mode + 0 heap ops on armd-control.
        let mark_resp: serde_json::Value = client
            .post(format!("http://{addr}/api/v1/diagnostics/tick/mark"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(mark_resp["marker_id"], 1);
        assert_eq!(mark_resp["status"], "pending");
        clock.run_schedule(&[0]); // acknowledges marker #1 at end of release
        *post_delay.lock().unwrap() = Some(Duration::from_millis(16));
        clock.run_schedule(&[2_000_000, 0]);
        let marked: serde_json::Value = client
            .get(format!("http://{addr}/api/v1/diagnostics/tick"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(marked["since_marker"]["marker_id"], 1);
        assert_eq!(marked["since_marker"]["status"], "active");
        assert_eq!(marked["since_marker"]["releases_total_delta"], 2);
        assert_eq!(marked["since_marker"]["releases_over_15ms_delta"], 1);
        assert_eq!(marked["since_marker"]["releases_over_20ms_delta"], 0);
        assert_eq!(marked["since_marker"]["release_us_max"], 16_000);
        assert_eq!(marked["since_marker"]["wake_late_max"], 2_000);
        assert_eq!(
            handle.stats().total_allocs(),
            AllocCounts::ZERO,
            "monotonic counters + baseline marker must perform 0 heap ops on armd-control"
        );

        handle.stop_and_join();
        let stopped_resp = client
            .post(format!("http://{addr}/api/v1/diagnostics/tick/mark"))
            .send()
            .await
            .unwrap();
        assert_eq!(stopped_resp.status(), reqwest::StatusCode::SERVICE_UNAVAILABLE);
    }
}

// ============================================================================
// 6. Operator auth & same-origin enforcement on POST /api/v1/diagnostics/tick/mark (both owners)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn mark_endpoint_enforces_operator_auth_and_same_origin_both_owners() {
    let client = reqwest::Client::new();

    // (a) Legacy owner with OperatorAuth enforced
    {
        let auth = armd::OperatorAuth::enforced("1234", 3600);
        let (token, _) = auth.unlock("1234").unwrap();
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = LatenessClock::new();
        let stop = Arc::new(AtomicBool::new(false));
        let loop_stats = Arc::new(ExecutorStats::default());
        sup.attach_legacy_loop_stats(loop_stats.clone());
        let rt = tokio::runtime::Handle::current();
        let sup_t = sup.clone();
        let clock_t = clock.clone();
        let stop_t = stop.clone();
        let stats_t = loop_stats.clone();
        let jh = thread::spawn(move || {
            run_periodic_with_clock(Duration::from_millis(20), &stop_t, &stats_t, Some(clock_t.as_ref()), |dt| {
                rt.block_on(sup_t.control_tick(dt));
            });
        });
        clock.run_schedule(&[0]);
        let addr = serve_with_auth(sup.clone(), auth).await;
        let url = format!("http://{addr}/api/v1/diagnostics/tick/mark");

        // Missing token -> 401/403
        let r_unauth = client.post(&url).send().await.unwrap();
        assert!(
            matches!(r_unauth.status(), reqwest::StatusCode::UNAUTHORIZED | reqwest::StatusCode::FORBIDDEN),
            "expected 401/403 without token, got {}",
            r_unauth.status()
        );
        // Cross-origin -> 403 even with valid token
        let r_xorigin = client
            .post(&url)
            .header("Origin", "http://evil.example")
            .header("Authorization", format!("Bearer {token}"))
            .send()
            .await
            .unwrap();
        assert_eq!(r_xorigin.status(), reqwest::StatusCode::FORBIDDEN);
        // Valid same-origin operator token -> 200
        let r_ok = client
            .post(&url)
            .header("Authorization", format!("Bearer {token}"))
            .send()
            .await
            .unwrap();
        assert_eq!(r_ok.status(), reqwest::StatusCode::OK);

        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();
    }

    // (b) Executor owner with OperatorAuth enforced
    {
        let auth = armd::OperatorAuth::enforced("1234", 3600);
        let (token, _) = auth.unlock("1234").unwrap();
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = LatenessClock::new();
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(20)),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        clock.run_schedule(&[0]);
        let addr = serve_with_auth(sup.clone(), auth).await;
        let url = format!("http://{addr}/api/v1/diagnostics/tick/mark");

        let r_unauth = client.post(&url).send().await.unwrap();
        assert!(
            matches!(r_unauth.status(), reqwest::StatusCode::UNAUTHORIZED | reqwest::StatusCode::FORBIDDEN),
            "expected 401/403 in executor mode without token, got {}",
            r_unauth.status()
        );
        let r_xorigin = client
            .post(&url)
            .header("Origin", "http://evil.example")
            .header("Authorization", format!("Bearer {token}"))
            .send()
            .await
            .unwrap();
        assert_eq!(r_xorigin.status(), reqwest::StatusCode::FORBIDDEN);
        let r_ok = client
            .post(&url)
            .header("Authorization", format!("Bearer {token}"))
            .send()
            .await
            .unwrap();
        assert_eq!(r_ok.status(), reqwest::StatusCode::OK);
        handle.stop_and_join();
    }
}
