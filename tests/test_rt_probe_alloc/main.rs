//! Allocation and lock-freedom proof for the measurement-only RT probe (`feature = "rt-probe"`).
//!
//! Verifies under [`TimedAlloc`] and [`armd::rt_core::rt_gate`]:
//! 1. Standalone SPSC probe ring push, wrap-around, and drop counting perform 0 heap ops and 0 RT locks.
//! 2. Full RT executor releases with `rt-probe` compiled in and `--rt-probe` OFF perform 0 heap ops,
//!    0 RT locks, and emit 0 probe records.
//! 3. Full RT executor releases with `rt-probe` compiled in and `--rt-probe` ON perform 0 heap ops,
//!    0 RT locks, 0 drops, and record paired periodic + stop-class timestamps and skip-reason bits.

use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use armd::diagnostics::alloc::{self, AllocCounts, TimedAlloc};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks};
use armd::rt_core::probe::{
    self, ProbeEventClass, ProbeRecord, RING_CAPACITY, SKIP_STOPPED_THIS_RELEASE,
};
use armd::rt_core::rt_gate;
use armd::{ArmConfig, ArmSupervisor};

#[global_allocator]
static ALLOC: TimedAlloc = TimedAlloc;

#[path = "../mit_support/scripted_clock.rs"]
mod scripted_clock;
use scripted_clock::ScriptedClock;

fn alloc_cfg(period: Duration) -> ExecutorConfig {
    let mut cfg = ExecutorConfig::for_tests(period);
    cfg.alloc_timing = true;
    cfg
}

#[test]
fn probe_ring_wrap_drop_and_zero_alloc_zero_lock() {
    let (mut prod, mut cons) = probe::probe_ring(8);
    const { assert!(RING_CAPACITY >= 8192) };

    let jh = thread::spawn(move || {
        alloc::time_this_thread();
        let lock_before = rt_gate::rt_lock_attempts();
        let before = alloc::snapshot_counts();

        // Fill 8 slots + overflow 4 -> 4 drops, 0 allocs
        for seq in 1..=12u64 {
            let pushed = prod.try_push(ProbeRecord {
                release_seq: seq,
                event_class: if seq % 3 == 0 {
                    ProbeEventClass::Stop
                } else {
                    ProbeEventClass::Periodic
                },
                ..ProbeRecord::default()
            });
            assert_eq!(pushed, seq <= 8);
        }
        assert_eq!(prod.dropped(), 4);

        // Drain 5 slots to force wrap-around
        let mut popped = [0u64; 5];
        for slot in &mut popped {
            *slot = cons.try_pop().expect("record").release_seq;
        }
        assert_eq!(popped, [1, 2, 3, 4, 5]);

        // Push 7 more: 5 succeed (wrapping across ring end), 2 drop -> total 6 drops
        for seq in 100..107u64 {
            let pushed = prod.try_push(ProbeRecord {
                release_seq: seq,
                ..ProbeRecord::default()
            });
            assert_eq!(pushed, seq < 105);
        }
        assert_eq!(prod.dropped(), 6);
        assert_eq!(cons.dropped(), 6);

        let after = alloc::snapshot_counts();
        let lock_after = rt_gate::rt_lock_attempts();

        assert_eq!(
            after.delta_since(before),
            AllocCounts::ZERO,
            "SPSC probe ring push/pop/wrap/drop must perform strictly 0 heap operations"
        );
        assert_eq!(
            lock_after - lock_before,
            0,
            "SPSC probe ring must perform 0 RT lock attempts"
        );

        let mut remaining = Vec::new();
        assert_eq!(cons.drain_into(&mut remaining), 8);
        let seqs: Vec<u64> = remaining.iter().map(|r| r.release_seq).collect();
        assert_eq!(seqs, vec![6, 7, 8, 100, 101, 102, 103, 104]);
    });
    jh.join().unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn probe_executor_flag_off_zero_alloc_zero_lock_zero_records() {
    probe::disable();
    probe::reset_for_test();

    let clock = ScriptedClock::new();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();

    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        ..Default::default()
    };
    let period_ns = 20_000_000u64;
    let lock_before = rt_gate::rt_lock_attempts();
    let handle = sup
        .start_executor_with_hooks(alloc_cfg(Duration::from_nanos(period_ns)), hooks)
        .await
        .unwrap();

    clock.run_steps(period_ns, 5);
    handle.stop_requests().request();
    clock.run_steps(period_ns, 3);

    assert_eq!(handle.stats().completed_releases.load(Ordering::Acquire), 8);
    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "flag-off RT releases must perform strictly 0 heap allocations"
    );
    assert_eq!(
        rt_gate::rt_lock_attempts() - lock_before,
        0,
        "flag-off RT releases must perform 0 RT lock attempts"
    );

    handle.stop_and_join();

    let snap = probe::snapshot(true);
    assert!(!snap.enabled);
    assert_eq!(snap.ring_dropped, 0);
    assert!(
        snap.records.is_empty(),
        "flag-off run must emit 0 probe records, got {}",
        snap.records.len()
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn probe_executor_flag_on_zero_alloc_zero_lock_captures_stop_and_periodic() {
    probe::enable();
    probe::reset_for_test();

    let clock = ScriptedClock::new();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();

    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        ..Default::default()
    };
    let period_ns = 20_000_000u64;
    let lock_before = rt_gate::rt_lock_attempts();
    let handle = sup
        .start_executor_with_hooks(alloc_cfg(Duration::from_nanos(period_ns)), hooks)
        .await
        .unwrap();

    // Run 4 normal periodic releases, request an authorized stop, then run 4 more releases.
    clock.run_steps(period_ns, 4);
    handle.stop_requests().request();
    clock.run_steps(period_ns, 4);

    assert_eq!(handle.stats().completed_releases.load(Ordering::Acquire), 8);
    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "flag-on RT releases must perform strictly 0 heap allocations"
    );
    assert_eq!(
        rt_gate::rt_lock_attempts() - lock_before,
        0,
        "flag-on RT releases must perform 0 RT lock attempts"
    );

    handle.stop_and_join();
    probe::disable();

    let snap = probe::snapshot(true);
    assert_eq!(snap.ring_dropped, 0, "expected zero SPSC drops");
    assert_eq!(
        snap.records.len(),
        8,
        "expected 8 probed releases, got {}",
        snap.records.len()
    );

    let periodic_count = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::Periodic)
        .count();
    let stop_recs: Vec<&ProbeRecord> = snap
        .records
        .iter()
        .filter(|r| r.event_class == ProbeEventClass::Stop)
        .collect();
    assert!(periodic_count >= 4, "expected >=4 periodic records, got {periodic_count}");
    assert!(
        !stop_recs.is_empty(),
        "expected at least one stop-class record in {:?}",
        snap.records
            .iter()
            .map(|r| (r.release_seq, r.event_class, r.skip_reason_bits))
            .collect::<Vec<_>>()
    );

    let stop_rec = stop_recs[0];
    assert!(stop_rec.t_wake_ns > 0);
    assert!(stop_rec.t_urgent_accepted_ns > 0);
    assert!(stop_rec.t_slot_enter_ns > 0);
    assert!(stop_rec.t_release_end_ns >= stop_rec.t_slot_enter_ns);
    assert!(stop_rec.t_next_planned_ns > 0);
    assert!(stop_rec.t_next_wake_ns > 0, "subsequent release must stamp t_next_wake_ns");
    assert_ne!(
        stop_rec.skip_reason_bits & SKIP_STOPPED_THIS_RELEASE,
        0,
        "stop-class release must set SKIP_STOPPED_THIS_RELEASE"
    );
    assert!(!stop_rec.shadow_ran, "stop-class release must still skip shadow flush");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn probe_runtime_http_toggle_off_to_on_to_off_zero_alloc_zero_lock() {
    use axum::body::Body;
    use axum::http::{header, Request, StatusCode};
    use tower::ServiceExt;

    probe::disable();
    probe::reset_for_test();

    let clock = ScriptedClock::new();
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();

    let auth = armd::OperatorAuth::enforced("135790", 1800);
    let (token, _) = auth.unlock("135790").unwrap();
    let router = armd::create_router_with_auth(sup.clone(), auth);

    let hooks = PersistTestHooks {
        clock: Some(clock.clone()),
        ..Default::default()
    };
    let period_ns = 20_000_000u64;
    let lock_before = rt_gate::rt_lock_attempts();
    let handle = sup
        .start_executor_with_hooks(alloc_cfg(Duration::from_nanos(period_ns)), hooks)
        .await
        .unwrap();

    // 1. Flag starts OFF: 4 releases emit 0 probe records and 0 allocs/locks.
    clock.run_steps(period_ns, 4);
    assert_eq!(probe::status().records, 0);
    assert!(!probe::is_enabled());
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

    // 2. Unauthorized POST rejected (403) and keeps probe OFF.
    let unauth = router
        .clone()
        .oneshot(
            Request::post("/api/v1/diagnostics/rt-probe")
                .header(header::CONTENT_TYPE, "application/json")
                .body(Body::from(r#"{"enabled":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(unauth.status(), StatusCode::FORBIDDEN);
    assert!(!probe::is_enabled());

    // 3. Authorized POST enabled=true -> subsequent releases emit records with 0 RT allocs/locks.
    let on_resp = router
        .clone()
        .oneshot(
            Request::post("/api/v1/diagnostics/rt-probe")
                .header(header::AUTHORIZATION, format!("Bearer {token}"))
                .header(header::CONTENT_TYPE, "application/json")
                .body(Body::from(r#"{"enabled":true}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(on_resp.status(), StatusCode::OK);
    let on_json: serde_json::Value =
        serde_json::from_slice(&axum::body::to_bytes(on_resp.into_body(), usize::MAX).await.unwrap())
            .unwrap();
    assert_eq!(on_json["enabled"], true);
    assert_eq!(on_json["drops"], 0);

    clock.run_steps(period_ns, 5);
    handle.stop_requests().request();
    clock.run_steps(period_ns, 2);

    // 4. Authorized POST enabled=false -> flush transition record on next wake, then no new records.
    let off_resp = router
        .clone()
        .oneshot(
            Request::post("/api/v1/diagnostics/rt-probe")
                .header(header::AUTHORIZATION, format!("Bearer {token}"))
                .header(header::CONTENT_TYPE, "application/json")
                .body(Body::from(r#"{"enabled":false}"#))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(off_resp.status(), StatusCode::OK);
    let off_json: serde_json::Value =
        serde_json::from_slice(&axum::body::to_bytes(off_resp.into_body(), usize::MAX).await.unwrap())
            .unwrap();
    assert_eq!(off_json["enabled"], false);
    assert_eq!(off_json["drops"], 0);

    // Step 1 release to flush pending_prev from the final ON release, then record count must freeze.
    clock.run_steps(period_ns, 1);
    let after_off_count = probe::status().records;
    assert_eq!(
        after_off_count, 7,
        "expected exactly the 7 ON-block releases to be recorded, got {after_off_count}"
    );

    // Step 5 more releases while OFF -> zero new records!
    clock.run_steps(period_ns, 5);
    assert_eq!(
        probe::status().records,
        after_off_count,
        "no new records may appear after POST enabled=false"
    );

    // Verify 0 RT heap allocations and 0 RT lock attempts across the entire toggle lifecycle!
    assert_eq!(
        handle.stats().total_allocs(),
        AllocCounts::ZERO,
        "runtime HTTP toggle must perform strictly 0 RT heap allocations"
    );
    assert_eq!(
        rt_gate::rt_lock_attempts() - lock_before,
        0,
        "runtime HTTP toggle must perform 0 RT lock attempts"
    );

    handle.stop_and_join();

    let snap = probe::snapshot(true);
    assert_eq!(snap.ring_dropped, 0);
    assert_eq!(snap.records.len(), 7);
    assert!(
        snap.records.iter().any(|r| r.event_class == ProbeEventClass::Stop),
        "ON block must capture the stop release"
    );
    assert!(
        snap.records.iter().all(|r| r.t_next_wake_ns > 0),
        "ON->OFF transition must stamp t_next_wake_ns on the final ON release"
    );
}
