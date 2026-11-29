
// ============================================================================
// 7. Shutdown final-overrun skips, clean shutdown, panic accounting, & bounded odd stats_seq
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn shutdown_overrun_skips_clean_exit_and_panic_accounting_both_owners() {
    // (a) Legacy: 25 ms overrun on final release (20 ms period) -> 1 skip accounted at loop exit!
    {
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
                clock_t.advance_ns(25_000_000);
            });
        });
        clock.run_schedule(&[0]);
        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();
        assert_eq!(loop_stats.skipped_releases.load(Ordering::Acquire), 1);
        assert_eq!(loop_stats.releases_over_20ms.load(Ordering::Acquire), 1);
        assert_eq!(loop_stats.releases_total.load(Ordering::Acquire), 1);
    }

    // (b) Legacy: clean release followed by late stop wake past next_ns -> 0 false-positive skips!
    {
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
        // Advance clock 30 ms while parked in sleep_until, then stop: release did NOT overrun!
        clock.advance_ns(30_000_000);
        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();
        assert_eq!(loop_stats.skipped_releases.load(Ordering::Acquire), 0);
        assert_eq!(loop_stats.releases_total.load(Ordering::Acquire), 1);
    }

    // (c) Legacy: first-release panic after 25 ms overrun accounts both release duration and exit skip!
    {
        let clock = LatenessClock::new();
        let stop = Arc::new(AtomicBool::new(false));
        let loop_stats = Arc::new(ExecutorStats::default());
        let clock_t = clock.clone();
        let stop_t = stop.clone();
        let stats_t = loop_stats.clone();
        let jh = thread::spawn(move || {
            let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                run_periodic_with_clock(Duration::from_millis(20), &stop_t, &stats_t, Some(clock_t.as_ref()), |_| {
                    clock_t.advance_ns(25_000_000);
                    panic!("simulated legacy release panic");
                });
            }));
        });
        // Unblock 1 release; thread exits via panic unwind rather than parking again.
        {
            let mut s = clock.state.lock().unwrap();
            s.lateness_queue_ns.push_back(0);
            s.remaining_releases = 1;
            clock.cv.notify_all();
        }
        jh.join().unwrap();
        assert_eq!(loop_stats.skipped_releases.load(Ordering::Acquire), 1);
        assert_eq!(loop_stats.releases_over_20ms.load(Ordering::Acquire), 1);
        assert_eq!(loop_stats.releases_total.load(Ordering::Acquire), 1);
        assert!(!loop_stats.is_loop_active());
    }

    // (d) Executor: 25 ms final overrun -> 1 skip on shutdown; clean exit -> 0 skips; odd stats_seq terminates!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = LatenessClock::new();
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(20)),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    post_publish_delay_once: Some(Arc::new(Mutex::new(Some(Duration::from_millis(25))))),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        clock.run_schedule(&[0]);
        handle.stop_and_join();
        assert_eq!(handle.stats().skipped_releases.load(Ordering::Acquire), 1);
        assert_eq!(handle.stats().releases_over_20ms.load(Ordering::Acquire), 1);
        assert_eq!(handle.stats().releases_total.load(Ordering::Acquire), 1);

        // Bounded termination when monotonic stats_seq is held odd.
        handle.stats().set_odd_stats_seq_for_test(true);
        let snap = sup.tick_stats();
        handle.stats().set_odd_stats_seq_for_test(false);
        assert!(snap.stats_snapshot_lapped);
    }

    // (d2) Executor: clean release followed by late stop wake past next_ns -> 0 false-positive skips!
    {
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
        clock.advance_ns(30_000_000);
        handle.stop_and_join();
        assert_eq!(handle.stats().skipped_releases.load(Ordering::Acquire), 0);
        assert_eq!(handle.stats().releases_total.load(Ordering::Acquire), 1);
    }

    // (e) Executor: first-release panic with 25 ms overrun accounts skips & duration before StopExecutor exit.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = LatenessClock::new();
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(20)),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    panic_on_release: Some(1),
                    post_publish_delay_once: Some(Arc::new(Mutex::new(Some(Duration::from_millis(25))))),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        {
            let mut s = clock.state.lock().unwrap();
            s.lateness_queue_ns.push_back(0);
            s.remaining_releases = 1;
            clock.cv.notify_all();
        }
        let deadline = Instant::now() + Duration::from_secs(2);
        while !handle.is_exited() && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert!(handle.is_exited());
        assert_eq!(handle.stats().skipped_releases.load(Ordering::Acquire), 1);
        assert_eq!(handle.stats().releases_over_20ms.load(Ordering::Acquire), 1);
        assert_eq!(handle.stats().releases_total.load(Ordering::Acquire), 1);
        handle.stop_and_join();
    }

    // (f) Mark requested DURING a 25 ms final release (20 ms period), then stop (BOTH owners):
    // final overrun skip must be attributed to the pre-marker release, NEVER to the 0-release marker!
    // Plus (g) stop-vs-mark overlap exposes terminal `"inactive"` instead of hanging `"pending"`.
    {
        // Legacy owner:
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = LatenessClock::new();
        let stop = Arc::new(AtomicBool::new(false));
        let loop_stats = Arc::new(ExecutorStats::default());
        sup.attach_legacy_loop_stats(loop_stats.clone());
        let (entered_tx, entered_rx) = std::sync::mpsc::channel();
        let (resume_tx, resume_rx) = std::sync::mpsc::channel();
        let rt = tokio::runtime::Handle::current();
        let sup_t = sup.clone();
        let clock_t = clock.clone();
        let stop_t = stop.clone();
        let stats_t = loop_stats.clone();
        let jh = thread::spawn(move || {
            run_periodic_with_clock(Duration::from_millis(20), &stop_t, &stats_t, Some(clock_t.as_ref()), |dt| {
                rt.block_on(sup_t.control_tick(dt));
                clock_t.advance_ns(25_000_000);
                let _ = entered_tx.send(());
                let _ = resume_rx.recv();
            });
        });
        {
            let mut s = clock.state.lock().unwrap();
            s.lateness_queue_ns.push_back(0);
            s.remaining_releases = 1;
            clock.cv.notify_all();
        }
        entered_rx.recv_timeout(Duration::from_secs(2)).unwrap();
        // Request marker WHILE this final 25 ms release is in flight, then arm post-stats tail too.
        let marker_id = sup.mark_tick_baseline().unwrap();
        assert_eq!(marker_id, 1);
        loop_stats.post_stats_delay_once_ns.store(2_000_000, Ordering::Release);
        resume_tx.send(()).unwrap();
        // Wait for loop to park after release #1, then stop cleanly.
        {
            let mut s = clock.state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while s.waiting_for_ns.is_none() && Instant::now() < deadline {
                let (next, _) = clock.cv.wait_timeout(s, Duration::from_millis(20)).unwrap();
                s = next;
            }
            assert!(s.waiting_for_ns.is_some());
        }
        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();

        let snap = sup.tick_stats();
        assert_eq!(snap.releases_total, 1);
        assert_eq!(snap.skipped_releases, 1);
        assert_eq!(snap.releases_over_20ms, 1);
        let sm = snap.since_marker.expect("active marker");
        assert_eq!(sm.status, "active");
        assert_eq!(sm.releases_total_delta, Some(0));
        assert_eq!(sm.skipped_releases_delta, Some(0));
        assert_eq!(sm.releases_over_20ms_delta, Some(0));
        assert_eq!(sm.release_us_max, Some(0));

        // Stop-vs-mark overlap: a request published right as loop exits exposes terminal `"inactive"`.
        let pending_after_stop = loop_stats.request_marker();
        let snap_inactive = sup.tick_stats();
        let sm_inactive = snap_inactive.since_marker.expect("inactive marker");
        assert_eq!(sm_inactive.marker_id, pending_after_stop);
        assert_eq!(sm_inactive.status, "inactive");
    }

    {
        // Executor owner: request marker before/during a 25 ms final release, then stop.
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = LatenessClock::new();
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(20)),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    post_publish_delay_once: Some(Arc::new(Mutex::new(Some(Duration::from_millis(25))))),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        // Wait until executor is parked before release #1, then issue mark + run 1 overrunning release + stop.
        {
            let mut s = clock.state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while s.waiting_for_ns.is_none() && Instant::now() < deadline {
                let (next, _) = clock.cv.wait_timeout(s, Duration::from_millis(20)).unwrap();
                s = next;
            }
            assert!(s.waiting_for_ns.is_some());
        }
        assert_eq!(sup.mark_tick_baseline().unwrap(), 1);
        handle.stats().post_stats_delay_once_ns.store(2_000_000, Ordering::Release);
        clock.run_schedule(&[0]);
        handle.stop_and_join();

        let snap = sup.tick_stats();
        assert_eq!(snap.releases_total, 1);
        assert_eq!(snap.skipped_releases, 1);
        assert_eq!(snap.releases_over_20ms, 1);
        let sm = snap.since_marker.expect("active marker");
        assert_eq!(sm.status, "active");
        assert_eq!(sm.releases_total_delta, Some(0));
        assert_eq!(sm.skipped_releases_delta, Some(0));
        assert_eq!(sm.releases_over_20ms_delta, Some(0));
        assert_eq!(sm.release_us_max, Some(0));

        // Stop-vs-mark overlap on executor exposes terminal `"inactive"`.
        let pending_after_stop = handle.stats().request_marker();
        let snap_inactive = sup.tick_stats();
        let sm_inactive = snap_inactive.since_marker.expect("inactive marker");
        assert_eq!(sm_inactive.marker_id, pending_after_stop);
        assert_eq!(sm_inactive.status, "inactive");
    }
}

// ============================================================================
// 8. Legacy lock-free `tick_stats` under concurrent HTTP reader flood & paused reader
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_lock_free_stats_under_concurrent_http_readers_never_blocks_control_thread() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    sup.set_lease_enabled(false).await;
    let stop = Arc::new(AtomicBool::new(false));
    let loop_stats = Arc::new(ExecutorStats::default());
    sup.attach_legacy_loop_stats(loop_stats.clone());

    let rt = tokio::runtime::Handle::current();
    let sup_t = sup.clone();
    let stop_t = stop.clone();
    let stats_t = loop_stats.clone();
    let control_jh = thread::Builder::new()
        .name("armd-control".into())
        .spawn(move || {
            armd::rt_core::executor::run_periodic(
                Duration::from_millis(1),
                &stop_t,
                &stats_t,
                |dt| {
                    rt.block_on(sup_t.control_tick(dt));
                },
            );
        })
        .unwrap();

    // Causal non-blocking proof: freeze a reader thread mid-snapshot inside `window_with_hook`
    // and assert the live legacy control thread publishes >= 20 additional releases BEFORE
    // the paused reader is allowed to resume!
    let wait_initial = Instant::now() + Duration::from_secs(2);
    while loop_stats.releases_total.load(Ordering::Acquire) < 10 && Instant::now() < wait_initial {
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    let (paused_tx, paused_rx) = std::sync::mpsc::channel();
    let (resume_tx, resume_rx) = std::sync::mpsc::channel();
    let ring = Arc::clone(sup.tick_stats_ring_for_test());
    let paused_reader_jh = thread::spawn(move || {
        let mut paused_once = false;
        let _ = ring.window_with_hook(|slot_i| {
            if slot_i == 1 && !paused_once {
                paused_once = true;
                let _ = paused_tx.send(());
                let _ = resume_rx.recv();
            }
        });
    });
    paused_rx.recv_timeout(Duration::from_secs(2)).expect("reader paused mid-snapshot");
    let before_while_paused = loop_stats.releases_total.load(Ordering::Acquire);
    let pause_deadline = Instant::now() + Duration::from_secs(2);
    while loop_stats.releases_total.load(Ordering::Acquire) < before_while_paused + 20
        && Instant::now() < pause_deadline
    {
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
    let after_while_paused = loop_stats.releases_total.load(Ordering::Acquire);
    assert!(
        after_while_paused >= before_while_paused + 20,
        "legacy control thread must keep publishing while reader is frozen mid-snapshot ({before_while_paused} -> {after_while_paused})"
    );
    resume_tx.send(()).unwrap();
    paused_reader_jh.join().unwrap();

    let addr = serve(sup.clone()).await;
    let url = format!("http://{addr}/api/v1/diagnostics/tick");
    let readers_stop = Arc::new(AtomicBool::new(false));
    let reads_ok = Arc::new(std::sync::atomic::AtomicU64::new(0));
    let mut reader_handles = Vec::new();
    for _ in 0..4 {
        let url_r = url.clone();
        let stop_r = readers_stop.clone();
        let ok_r = reads_ok.clone();
        reader_handles.push(tokio::spawn(async move {
            let client = reqwest::Client::new();
            while !stop_r.load(Ordering::Acquire) {
                let body: serde_json::Value = client
                    .get(&url_r)
                    .send()
                    .await
                    .unwrap()
                    .json()
                    .await
                    .unwrap();
                assert_eq!(body["owner_mode"], "legacy");
                assert_eq!(body["stats_wait_us"]["max"], 0);
                ok_r.fetch_add(1, Ordering::Relaxed);
            }
        }));
    }

    // Let control loop execute >= 150 releases while 4 HTTP readers continuously hammer /diagnostics/tick.
    let deadline = Instant::now() + Duration::from_secs(5);
    while (loop_stats.releases_total.load(Ordering::Acquire) < 150
        || reads_ok.load(Ordering::Relaxed) < 40)
        && Instant::now() < deadline
    {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    readers_stop.store(true, Ordering::Release);
    for h in reader_handles {
        h.await.unwrap();
    }
    stop.store(true, Ordering::Release);
    control_jh.join().unwrap();

    let snap = sup.tick_stats();
    assert!(snap.releases_total >= 150, "releases_total={}", snap.releases_total);
    assert!(reads_ok.load(Ordering::Relaxed) >= 40);
    // Serialization compatibility field (causal non-blocking progress is proved by the paused-reader
    // hook above where >= 20 releases publish while a reader thread is frozen mid-snapshot).
    assert_eq!(snap.stats_wait_us.max, 0, "legacy stats_wait_us compatibility field must stay 0");
    assert_eq!(snap.stats_writer_drops, 0, "single legacy control thread must have 0 writer drops");
    assert!(!snap.stats_snapshot_lapped);
}

// ============================================================================
// 9. `analyze.py`: INVALID rules, contradiction/rollover/MIT/alloc checks, & `load.py` boundaries
// ============================================================================

#[test]
fn analyze_py_invalid_rules_rollover_breach_and_clean_pass() {
    let dir = tempfile::tempdir().unwrap();
    let devstat_path = dir.path().join("devstat.txt");
    std::fs::write(
        &devstat_path,
        "=== META ===\nrun_id=q1-fix\n=== ONCE_START ===\n--- armd_version ---\nARMD_ALLOC_TIMING=1\n=== ONCE_END ===\n",
    )
    .unwrap();

    let make_clean = |ticks: u64, elapsed_s: f64| -> serde_json::Value {
        let mut t = base_tick_json(20_100, 1_200);
        t["instance_id"] = serde_json::json!("armd-inst-1");
        t["boot_id"] = serde_json::json!("boot-uuid-1111");
        t["process_start_unix_ns"] = serde_json::json!(1_700_000_000_000_000_000u64);
        t["owner_mode"] = serde_json::json!("executor");
        t["loop_active"] = serde_json::json!(true);
        t["stats_snapshot_lapped"] = serde_json::json!(false);
        t["stats_writer_drops"] = serde_json::json!(0);
        t["in_flight_release_us"] = serde_json::json!(0);
        t["since_boot_ticks"] = serde_json::json!(ticks);
        t["release_us"] = serde_json::json!({ "p50": 550, "p99": 950, "max": 1_400 });
        t["releases_started"] = serde_json::json!(ticks);
        t["releases_total"] = serde_json::json!(ticks);
        t["release_us_max_ever"] = serde_json::json!(1_400);
        t["releases_over_10ms"] = serde_json::json!(0);
        t["releases_over_15ms"] = serde_json::json!(0);
        t["releases_over_20ms"] = serde_json::json!(0);
        t["wake_late_max_ever"] = serde_json::json!(400);
        t["skipped_releases"] = serde_json::json!(0);
        t["diag_dropped"] = serde_json::json!(0);
        t["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 400 });
        t["wake_lateness_over_1ms"] = serde_json::json!(0);
        t["wake_lateness_over_5ms"] = serde_json::json!(0);
        t["wake_lateness_over_10ms"] = serde_json::json!(0);
        t["control_thread_lock_attempts"] = serde_json::json!(0);
        t["control_thread_alloc_ops"] = serde_json::json!(0);
        t["enqueue_to_wire_us"] = serde_json::json!({ "p50": 80, "p99": 150, "max": 200 });
        serde_json::json!({
            "type": "sample",
            "phase": "baseline",
            "elapsed_s": elapsed_s,
            "tick": t,
            "counters": { "obs_ok": if elapsed_s > 0.0 { 25 } else { 0 } },
            "safety_state": "Idle"
        })
    };

    let make_idle_start = |ticks: u64, elapsed_s: f64| -> serde_json::Value {
        let mut s = make_clean(ticks, elapsed_s);
        s["phase"] = serde_json::json!("idle_tail_start");
        s["counters"] = serde_json::json!({ "obs_ok": 25 });
        s
    };

    let write_and_run_raw = |name: &str, lines: &[serde_json::Value], include_summary: bool| -> String {
        let p = dir.path().join(name);
        let mut buf = format!(
            "{}\n",
            serde_json::json!({ "type": "meta", "run_id": name, "enabled_loads": { "obs_poll": true } })
        );
        for l in lines {
            let mut rec = l.clone();
            if let Some(obj) = rec.as_object_mut() {
                obj.entry("run_id").or_insert_with(|| serde_json::json!(name));
            }
            buf.push_str(&format!("{rec}\n"));
        }
        if include_summary {
            buf.push_str(&format!(
                "{}\n",
                serde_json::json!({
                    "type": "summary",
                    "run_id": name,
                    "stop_reason": "completed",
                    "fault": null,
                    "safety_state": "Idle",
                    "terminal_safety_verified": true,
                    "counters": { "obs_ok": 25 }
                })
            ));
        }
        std::fs::write(&p, buf).unwrap();
        run_analyze(&p, Some(&devstat_path))
    };

    let write_and_run = |name: &str, lines: &[serde_json::Value]| -> String {
        let mut owned: Vec<serde_json::Value> = lines.to_vec();
        if let Some(last) = owned.last_mut() {
            if last.get("type").and_then(|v| v.as_str()) == Some("sample")
                && last.get("tick").is_some_and(|v| v.is_object())
            {
                last["phase"] = serde_json::json!("final");
            }
        }
        write_and_run_raw(name, &owned, true)
    };

    // 1. Clean full-coverage run (baseline -> idle_tail_start -> settled final >= 1.0 s later) -> PASS
    let clean_rep = write_and_run(
        "clean.jsonl",
        &[make_clean(100, 0.0), make_idle_start(250, 3.0), make_clean(300, 4.2)],
    );
    assert!(clean_rep.contains("**Overall Verdict: PASS**"), "{clean_rep}");

    // 2. Counter reset (releases_total decreased 300 -> 50) -> INVALID
    let reset_rep = write_and_run("reset.jsonl", &[make_clean(300, 0.0), make_clean(50, 4.0)]);
    assert!(reset_rep.contains("**Overall Verdict: INVALID"), "{reset_rep}");
    assert!(reset_rep.contains("counter decreased mid-run (restart/reset): releases_total"), "{reset_rep}");

    // 3. Same/higher counters across a daemon restart (instance_id changed) -> INVALID
    let mut restart_s1 = make_clean(250, 4.0);
    restart_s1["tick"]["instance_id"] = serde_json::json!("armd-inst-2");
    let restart_rep = write_and_run("restart_id.jsonl", &[make_clean(100, 0.0), restart_s1]);
    assert!(restart_rep.contains("**Overall Verdict: INVALID"), "{restart_rep}");
    assert!(restart_rep.contains("instance_id changed"), "{restart_rep}");

    // 3b. Kernel reboot (`boot_id` changed) or `panic = "abort"` process restart (`process_start_unix_ns` changed),
    //     or missing/placeholder/boolean/zero boot identity -> INVALID!
    let mut reboot_s1 = make_clean(250, 4.0);
    reboot_s1["tick"]["boot_id"] = serde_json::json!("boot-uuid-2222");
    let reboot_rep = write_and_run("reboot_id.jsonl", &[make_clean(100, 0.0), reboot_s1]);
    assert!(reboot_rep.contains("**Overall Verdict: INVALID"), "{reboot_rep}");
    assert!(reboot_rep.contains("boot_id changed"), "{reboot_rep}");

    let mut proc_restart_s1 = make_clean(250, 4.0);
    proc_restart_s1["tick"]["process_start_unix_ns"] = serde_json::json!(1_700_000_005_000_000_000u64);
    let proc_restart_rep = write_and_run("proc_restart.jsonl", &[make_clean(100, 0.0), proc_restart_s1]);
    assert!(proc_restart_rep.contains("**Overall Verdict: INVALID"), "{proc_restart_rep}");
    assert!(proc_restart_rep.contains("process_start_unix_ns changed"), "{proc_restart_rep}");

    let mut placeholder_boot = make_clean(250, 4.0);
    placeholder_boot["tick"]["boot_id"] = serde_json::json!("unknown-boot");
    let placeholder_rep = write_and_run("placeholder_boot.jsonl", &[make_clean(100, 0.0), placeholder_boot]);
    assert!(placeholder_rep.contains("**Overall Verdict: INVALID"), "{placeholder_rep}");
    assert!(placeholder_rep.contains("boot_id (1/2)"), "{placeholder_rep}");

    let mut bool_start = make_clean(250, 4.0);
    bool_start["tick"]["process_start_unix_ns"] = serde_json::json!(true);
    let bool_start_rep = write_and_run("bool_start.jsonl", &[make_clean(100, 0.0), bool_start]);
    assert!(bool_start_rep.contains("**Overall Verdict: INVALID"), "{bool_start_rep}");
    assert!(bool_start_rep.contains("process_start_unix_ns (1/2)"), "{bool_start_rep}");

    let mut zero_start = make_clean(250, 4.0);
    zero_start["tick"]["process_start_unix_ns"] = serde_json::json!(0);
    let zero_start_rep = write_and_run("zero_start.jsonl", &[make_clean(100, 0.0), zero_start]);
    assert!(zero_start_rep.contains("**Overall Verdict: INVALID"), "{zero_start_rep}");
    assert!(zero_start_rep.contains("process_start_unix_ns (1/2)"), "{zero_start_rep}");

    // 4. Failed poll (tick: null + tick_error) -> INVALID
    let failed_poll_line = serde_json::json!({
        "type": "sample", "phase": "full_load", "elapsed_s": 2.0,
        "tick": null, "tick_error": "URLError: timed out"
    });
    let poll_fail_rep = write_and_run(
        "failed_poll.jsonl",
        &[make_clean(100, 0.0), failed_poll_line.clone(), make_clean(300, 4.0)],
    );
    assert!(poll_fail_rep.contains("**Overall Verdict: INVALID"), "{poll_fail_rep}");
    assert!(poll_fail_rep.contains("failed poll(s): 1"), "{poll_fail_rep}");

    // 5. All-failed JSONL (0 valid samples) -> INVALID (must not crash!)
    let all_fail_rep = write_and_run("all_failed.jsonl", &[failed_poll_line]);
    assert!(all_fail_rep.contains("**Overall Verdict: INVALID (all 1 poll(s) failed"), "{all_fail_rep}");

    // 6. Single-sample run -> INVALID (cannot compute delta)
    let one_rep = write_and_run("single.jsonl", &[make_clean(100, 0.0)]);
    assert!(one_rep.contains("**Overall Verdict: INVALID"), "{one_rep}");
    assert!(one_rep.contains("fewer than 2 tick samples"), "{one_rep}");

    // 7. Zero releases completed (releases_total: 100 -> 100) -> INVALID
    let zero_rep = write_and_run("zero_rel.jsonl", &[make_clean(100, 0.0), make_clean(100, 4.0)]);
    assert!(zero_rep.contains("**Overall Verdict: INVALID"), "{zero_rep}");
    assert!(zero_rep.contains("zero releases completed"), "{zero_rep}");

    // 8. Missing or malformed required fields (release_us: {}, missing wait_us) -> INVALID (never 0!)
    let mut bad_rel = make_clean(300, 4.0);
    bad_rel["tick"]["release_us"] = serde_json::json!({});
    let bad_rel_rep = write_and_run("malformed_rel.jsonl", &[make_clean(100, 0.0), bad_rel]);
    assert!(bad_rel_rep.contains("**Overall Verdict: INVALID"), "{bad_rel_rep}");
    assert!(bad_rel_rep.contains("release_us (1/2)"), "{bad_rel_rep}");

    let mut no_wait = make_clean(300, 4.0);
    no_wait["tick"].as_object_mut().unwrap().remove("wait_us");
    let no_wait_rep = write_and_run("missing_wait.jsonl", &[make_clean(100, 0.0), no_wait]);
    assert!(no_wait_rep.contains("**Overall Verdict: INVALID"), "{no_wait_rep}");
    assert!(no_wait_rep.contains("wait_us.max (1/2)"), "{no_wait_rep}");

    // 9. Sample gap > 1000 ticks with missing monotonic counters -> INVALID mentioning sample gap!
    let mut gap0 = make_clean(100, 0.0);
    let mut gap1 = make_clean(2500, 48.0);
    for key in [
        "releases_started",
        "releases_total",
        "release_us_max_ever",
        "releases_over_10ms",
        "releases_over_15ms",
        "releases_over_20ms",
        "wake_late_max_ever",
    ] {
        gap0["tick"].as_object_mut().unwrap().remove(key);
        gap1["tick"].as_object_mut().unwrap().remove(key);
    }
    let gap_rep = write_and_run("window_gap.jsonl", &[gap0, gap1]);
    assert!(gap_rep.contains("**Overall Verdict: INVALID"), "{gap_rep}");
    assert!(gap_rep.contains("sample gap (2400 ticks > window 1000) with missing monotonic counters"), "{gap_rep}");

    // 10. Owner mode changed mid-run -> INVALID
    let mut sw1 = make_clean(300, 4.0);
    sw1["tick"]["owner_mode"] = serde_json::json!("legacy");
    let sw_rep = write_and_run("owner_switch.jsonl", &[make_clean(100, 0.0), sw1]);
    assert!(sw_rep.contains("**Overall Verdict: INVALID"), "{sw_rep}");
    assert!(sw_rep.contains("owner_mode changed mid-run"), "{sw_rep}");

    // 11. Lock-free lapped snapshot -> INVALID
    let mut lap1 = make_clean(300, 4.0);
    lap1["tick"]["stats_snapshot_lapped"] = serde_json::json!(true);
    let lap_rep = write_and_run("lapped.jsonl", &[make_clean(100, 0.0), lap1]);
    assert!(lap_rep.contains("**Overall Verdict: INVALID"), "{lap_rep}");
    assert!(lap_rep.contains("stats_snapshot_lapped=true"), "{lap_rep}");

    // 12. Pre-run boot spike in samples[0] (releases_over_20ms: 1 -> 1) does NOT falsely FAIL clean run!
    let mut pre0 = make_clean(100, 0.0);
    pre0["tick"]["release_us"]["max"] = serde_json::json!(25_000);
    pre0["tick"]["release_us_max_ever"] = serde_json::json!(25_000);
    pre0["tick"]["releases_over_20ms"] = serde_json::json!(1);
    let mut pre_mid = make_idle_start(250, 3.0);
    pre_mid["tick"]["release_us"]["max"] = serde_json::json!(25_000);
    pre_mid["tick"]["release_us_max_ever"] = serde_json::json!(25_000);
    pre_mid["tick"]["releases_over_20ms"] = serde_json::json!(1);
    let mut pre1 = make_clean(300, 4.2);
    pre1["tick"]["release_us"]["max"] = serde_json::json!(25_000);
    pre1["tick"]["release_us_max_ever"] = serde_json::json!(25_000);
    pre1["tick"]["releases_over_20ms"] = serde_json::json!(1);
    let pre_rep = write_and_run("prerun_spike.jsonl", &[pre0, pre_mid, pre1]);
    assert!(pre_rep.contains("**Overall Verdict: PASS**"), "{pre_rep}");

    // 13. In-run 25 ms spike that aged out past 1000-tick window (releases_over_20ms: 0 -> 1) -> FAIL!
    let mut roll1 = make_clean(1600, 30.0);
    roll1["tick"]["release_us"]["max"] = serde_json::json!(1_500);
    roll1["tick"]["release_us_max_ever"] = serde_json::json!(25_000);
    roll1["tick"]["releases_over_20ms"] = serde_json::json!(1);
    let roll_rep = write_and_run("rollover_breach.jsonl", &[make_clean(100, 0.0), roll1]);
    assert!(roll_rep.contains("**Overall Verdict: FAIL**"), "{roll_rep}");

    // 14. Blocker #3: direct 25 ms in-run evidence (HWM 1_400 -> 25_000 + ticks_ago=0) with
    //     releases_over_20ms 0->0 MUST FAIL (never PASS)!
    let mut contra1 = make_clean(300, 4.0);
    contra1["tick"]["release_us"]["max"] = serde_json::json!(25_000);
    contra1["tick"]["release_us_max_ever"] = serde_json::json!(25_000);
    contra1["tick"]["max_release"] = serde_json::json!({ "release_us": 25_000, "ticks_ago": 0 });
    let contra_rep = write_and_run("contra_breach.jsonl", &[make_clean(100, 0.0), contra1]);
    assert!(contra_rep.contains("**Overall Verdict: FAIL**"), "{contra_rep}");

    // 15. Blocker #3: ambiguous contradiction (both samples report 25 ms max with releases_over_20ms=0) -> INVALID!
    let mut amb0 = make_clean(100, 0.0);
    amb0["tick"]["release_us"]["max"] = serde_json::json!(25_000);
    amb0["tick"]["release_us_max_ever"] = serde_json::json!(25_000);
    let mut amb1 = make_clean(300, 4.0);
    amb1["tick"]["release_us"]["max"] = serde_json::json!(25_000);
    amb1["tick"]["release_us_max_ever"] = serde_json::json!(25_000);
    let amb_rep = write_and_run("contra_ambig.jsonl", &[amb0, amb1]);
    assert!(amb_rep.contains("**Overall Verdict: INVALID"), "{amb_rep}");
    assert!(amb_rep.contains("contradictory telemetry"), "{amb_rep}");

    // 16. Blocker #4: truncated JSONL (no summary or non-final tail), terminal uncompleted release,
    //     and live in-flight stall >= 20 ms!
    let mut fin_ok = make_clean(300, 4.0);
    fin_ok["phase"] = serde_json::json!("final");
    let no_sum_rep = write_and_run_raw("no_summary.jsonl", &[make_clean(100, 0.0), fin_ok], false);
    assert!(no_sum_rep.contains("**Overall Verdict: INVALID"), "{no_sum_rep}");
    assert!(no_sum_rep.contains("missing terminal summary record"), "{no_sum_rep}");

    let non_final_rep = write_and_run_raw("non_final.jsonl", &[make_clean(100, 0.0), make_clean(300, 4.0)], true);
    assert!(non_final_rep.contains("**Overall Verdict: INVALID"), "{non_final_rep}");
    assert!(non_final_rep.contains("expected 'final'"), "{non_final_rep}");

    let mut uncomp1 = make_clean(300, 4.0);
    uncomp1["tick"]["releases_started"] = serde_json::json!(301);
    let uncomp_rep = write_and_run("uncompleted_inflight.jsonl", &[make_clean(100, 0.0), uncomp1]);
    assert!(uncomp_rep.contains("**Overall Verdict: INVALID"), "{uncomp_rep}");
    assert!(uncomp_rep.contains("uncompleted in-flight release"), "{uncomp_rep}");

    let mut stall1 = make_clean(300, 4.0);
    stall1["tick"]["releases_started"] = serde_json::json!(301);
    stall1["tick"]["in_flight_release_us"] = serde_json::json!(25_000);
    let stall_rep = write_and_run("stalled_inflight.jsonl", &[make_clean(100, 0.0), stall1]);
    assert!(stall_rep.contains("**Overall Verdict: FAIL**"), "{stall_rep}");

    // 17. Major #1: malformed coherence metadata ("true" string, missing stats_writer_drops, unknown owner) -> INVALID!
    let mut str_lap = make_clean(300, 4.0);
    str_lap["tick"]["stats_snapshot_lapped"] = serde_json::json!("true");
    let str_lap_rep = write_and_run("str_lapped.jsonl", &[make_clean(100, 0.0), str_lap]);
    assert!(str_lap_rep.contains("**Overall Verdict: INVALID"), "{str_lap_rep}");
    assert!(str_lap_rep.contains("stats_snapshot_lapped (1/2)"), "{str_lap_rep}");

    let mut no_wd = make_clean(300, 4.0);
    no_wd["tick"].as_object_mut().unwrap().remove("stats_writer_drops");
    let no_wd_rep = write_and_run("no_writer_drops.jsonl", &[make_clean(100, 0.0), no_wd]);
    assert!(no_wd_rep.contains("**Overall Verdict: INVALID"), "{no_wd_rep}");
    assert!(no_wd_rep.contains("stats_writer_drops (1/2)"), "{no_wd_rep}");

    let mut bad_owner = make_clean(300, 4.0);
    bad_owner["tick"]["owner_mode"] = serde_json::json!("transferring");
    let bad_owner_rep = write_and_run("bad_owner.jsonl", &[make_clean(100, 0.0), bad_owner]);
    assert!(bad_owner_rep.contains("**Overall Verdict: INVALID"), "{bad_owner_rep}");
    assert!(bad_owner_rep.contains("owner_mode (1/2)"), "{bad_owner_rep}");

    // 18. Major #2: rolled wake peak (100 -> 25_000 on wake_late_max_ever with 100 us windows) -> MIT FAIL!
    //     And pre-run high wake_late_max_ever across >1000-tick gap without since_marker -> INCOMPLETE!
    let mut wake_roll0 = make_clean(100, 0.0);
    wake_roll0["tick"]["wake_lateness_us"] = serde_json::json!({ "p50": 50, "p99": 80, "max": 100 });
    wake_roll0["tick"]["wake_late_max_ever"] = serde_json::json!(100);
    let mut wake_roll1 = make_clean(1600, 30.0);
    wake_roll1["tick"]["wake_lateness_us"] = serde_json::json!({ "p50": 50, "p99": 80, "max": 100 });
    wake_roll1["tick"]["wake_late_max_ever"] = serde_json::json!(25_000);
    let wake_roll_rep = write_and_run("rolled_wake.jsonl", &[wake_roll0, wake_roll1]);
    assert!(wake_roll_rep.contains("**Overall Verdict: FAIL**"), "{wake_roll_rep}");

    let mut wake_mask0 = make_clean(100, 0.0);
    wake_mask0["tick"]["wake_late_max_ever"] = serde_json::json!(20_000);
    let mut wake_mask_mid = make_idle_start(1600, 30.0);
    wake_mask_mid["tick"]["wake_late_max_ever"] = serde_json::json!(20_000);
    let mut wake_mask1 = make_clean(1650, 31.2);
    wake_mask1["tick"]["wake_late_max_ever"] = serde_json::json!(20_000);
    let wake_mask_rep = write_and_run("masked_wake.jsonl", &[wake_mask0, wake_mask_mid, wake_mask1]);
    assert!(wake_mask_rep.contains("**Overall Verdict: INCOMPLETE"), "{wake_mask_rep}");
    assert!(wake_mask_rep.contains("masks in-run wake peak"), "{wake_mask_rep}");

    // 19. Major #4: missing/proxy-only allocation evidence MUST NEVER produce PASS!
    let mut no_alloc0 = make_clean(100, 0.0);
    let mut no_alloc_mid = make_idle_start(250, 3.0);
    let mut no_alloc1 = make_clean(300, 4.2);
    for sample in [&mut no_alloc0, &mut no_alloc_mid, &mut no_alloc1] {
        let obj = sample["tick"].as_object_mut().unwrap();
        obj.remove("control_thread_alloc_ops");
        obj.remove("max_tick");
        obj.remove("max_lock");
        obj.remove("max_release");
    }
    let no_alloc_rep = write_and_run("no_alloc_evidence.jsonl", &[no_alloc0, no_alloc_mid, no_alloc1]);
    assert!(no_alloc_rep.contains("**Overall Verdict: INCOMPLETE"), "{no_alloc_rep}");
    assert!(no_alloc_rep.contains("INCOMPLETE (missing/malformed allocation evidence)"), "{no_alloc_rep}");

    let mut proxy_alloc0 = make_clean(100, 0.0);
    let mut proxy_alloc_mid = make_idle_start(250, 3.0);
    let mut proxy_alloc1 = make_clean(300, 4.2);
    proxy_alloc0["tick"].as_object_mut().unwrap().remove("control_thread_alloc_ops");
    proxy_alloc_mid["tick"].as_object_mut().unwrap().remove("control_thread_alloc_ops");
    proxy_alloc1["tick"].as_object_mut().unwrap().remove("control_thread_alloc_ops");
    let proxy_alloc_rep = write_and_run("proxy_alloc_only.jsonl", &[proxy_alloc0, proxy_alloc_mid, proxy_alloc1]);
    assert!(proxy_alloc_rep.contains("**Overall Verdict: INCOMPLETE"), "{proxy_alloc_rep}");
    assert!(proxy_alloc_rep.contains("PASS (proxy)"), "{proxy_alloc_rep}");

    let mut alloc_breach1 = make_clean(300, 4.0);
    alloc_breach1["tick"]["control_thread_alloc_ops"] = serde_json::json!(2);
    let alloc_breach_rep = write_and_run("alloc_breach.jsonl", &[make_clean(100, 0.0), alloc_breach1]);
    assert!(alloc_breach_rep.contains("**Overall Verdict: FAIL**"), "{alloc_breach_rep}");
}

// ============================================================================
// 10. Post-stats tail stalls, executor sub-release overrun catch-up, in-flight stall, & load.py boundaries
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn tail_stall_sub_release_overrun_in_flight_stall_and_load_py_boundaries() {
    // (a) Legacy: 25 ms stall STRICTLY AFTER ring.record_staged & commit_release_outcome (right before sleep)
    //     MUST still appear in rolling `release_us.max`, `release_us_max_ever`, `releases_over_20ms`, and `skipped_releases`!
    {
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
        loop_stats.post_stats_delay_once_ns.store(25_000_000, Ordering::Release);
        clock.run_schedule(&[0]);
        let snap = sup.tick_stats();
        assert!(snap.release_us.max >= 25_000, "rolling release_us missed post-stats tail: {snap:?}");
        assert!(snap.release_us_max_ever >= 25_000);
        assert_eq!(snap.releases_over_20ms, 1);
        assert_eq!(snap.skipped_releases, 1);
        assert_eq!(snap.releases_started, 1);
        assert_eq!(snap.releases_total, 1);

        // Continuing clean release must NOT double-count skips or thresholds.
        clock.run_schedule(&[0]);
        let snap2 = sup.tick_stats();
        assert_eq!(snap2.releases_over_20ms, 1);
        assert_eq!(snap2.skipped_releases, 1);
        assert_eq!(snap2.releases_total, 2);

        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();
    }

    // (b) Executor: 25 ms stall STRICTLY AFTER diag_tx.push + hub.wake + commit_release_outcome + completed_releases
    //     MUST update rolling `release_us.max`, `release_us_max_ever`, `releases_over_20ms`, `skipped_releases`, with 0 allocs!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = LatenessClock::new();
        let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(20));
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
        handle.stats().post_stats_delay_once_ns.store(25_000_000, Ordering::Release);
        clock.run_schedule(&[0]);
        let snap = sup.tick_stats();
        assert!(snap.release_us.max >= 25_000, "executor rolling release_us missed post-stats tail: {snap:?}");
        assert!(snap.release_us_max_ever >= 25_000);
        assert_eq!(snap.releases_over_20ms, 1);
        assert_eq!(snap.skipped_releases, 1);
        assert_eq!(snap.releases_started, 1);
        assert_eq!(snap.releases_total, 1);
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

        // Continuing loop preserves exact skip count (no catch-up skip loss, no double count).
        clock.run_schedule(&[0]);
        let snap2 = sup.tick_stats();
        assert_eq!(snap2.releases_over_20ms, 1);
        assert_eq!(snap2.skipped_releases, 1);
        assert_eq!(snap2.releases_total, 2);
        handle.stop_and_join();
    }

    // (c) Blocker #2: Executor release with 10 ms scheduled sub-release sleep + 15 ms wake work
    //     (= 25 ms wall span on a 20 ms period) followed by continuing releases -> MUST record
    //     `release_us >= 25 ms` (no sub-release wait subtraction), `releases_over_20ms == 1`, AND
    //     `skipped_releases == 1` even while the loop continues!
    {
        use armd::driver::{
            ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget, TorqueOutcome,
            TorqueProgress,
        };
        use armd::model::JointState;
        use armd::rt_core::broker::{Authority, ClientId, Submit, TransitionOp};

        struct SubReleaseOverrunDriver {
            dof: usize,
            q: Vec<f32>,
            enabled: bool,
            rx_at: Vec<Option<Instant>>,
            seqs: Vec<u64>,
            pending_target: Option<(bool, Instant)>,
            clock: Arc<LatenessClock>,
            wake_delay: Duration,
            wake_work_ns: u64,
        }
        armd::memory_rt_ext!(SubReleaseOverrunDriver);

        impl ArmDriver for SubReleaseOverrunDriver {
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
            fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
            fn clock_now(&self) -> Instant { self.clock.now() }
            fn enable_state(&self) -> EnableState {
                if self.enabled { EnableState::Enabled } else { EnableState::Disabled }
            }
            fn is_feedback_valid(&self) -> bool { true }
            fn feedback_ages(&self) -> Vec<Option<Duration>> {
                let now = self.clock.now();
                self.rx_at.iter().map(|t| t.map(|t| now.saturating_duration_since(t))).collect()
            }
            fn feedback_instants(&self) -> Vec<Option<Instant>> { self.rx_at.clone() }
            fn feedback_seqs(&self) -> Vec<u64> { self.seqs.clone() }
            fn feedback_receive_instants(&self) -> Vec<Option<Instant>> { self.rx_at.clone() }
            fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
                let now = self.clock.now();
                out.clear();
                out.extend(self.rx_at.iter().map(|t| t.map(|t| now.saturating_duration_since(t))));
            }
            fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
                let now = self.clock.now();
                self.rx_at.len() == dof
                    && self.rx_at.iter().all(|t| t.is_some_and(|t| now.saturating_duration_since(t) <= max_age))
            }
            fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
                let now = self.clock.now();
                out.clear();
                out.extend(self.rx_at.iter().map(|t| t.map(|t| now.saturating_duration_since(t).as_millis() as u64)));
            }
            fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
                out.clear();
                out.extend_from_slice(&self.rx_at);
            }
            fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
                out.clear();
                out.extend_from_slice(&self.seqs);
            }
            fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
                out.clear();
                out.extend_from_slice(&self.rx_at);
            }
            fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
                let mut out = Vec::with_capacity(self.dof);
                self.read_joint_states_into(&mut out)?;
                Ok(out)
            }
            fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
                let now = self.clock.now();
                out.clear();
                for i in 0..self.dof {
                    out.push(JointState { position: self.q[i], velocity: 0.0, torque: 0.0, temperature: 30.0 });
                    self.rx_at[i] = Some(now);
                    self.seqs[i] += 1;
                }
                Ok(())
            }
            fn read_joint_states_budgeted(
                &mut self,
                out: &mut Vec<JointState>,
                _deadline: Instant,
                _max_frames: u16,
            ) -> Result<(u16, bool), ArmDriverError> {
                self.read_joint_states_into(out)?;
                Ok((self.dof as u16, false))
            }
            fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
                for (i, t) in targets.iter().enumerate().take(self.dof) {
                    self.q[i] = t.position;
                }
                Ok(())
            }
            fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
                self.enabled = enable;
                Ok(())
            }
            fn begin_torque_budgeted(&mut self, enable: bool, _max_frames: u16) -> Result<TorqueProgress, ArmDriverError> {
                let wake = self.clock.now() + self.wake_delay;
                self.pending_target = Some((enable, wake));
                Ok(TorqueProgress::Pending { wake })
            }
            fn poll_torque_budgeted(&mut self, _deadline: Instant, _max_frames: u16) -> Result<TorqueProgress, ArmDriverError> {
                let Some((target, wake)) = self.pending_target else {
                    return Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
                };
                if self.clock.now() < wake {
                    return Ok(TorqueProgress::Pending { wake });
                }
                self.pending_target = None;
                // Simulate 15 ms work inside the sub-release wake after 10 ms scheduled sub-release wait -> 25 ms total!
                self.clock.advance_ns(self.wake_work_ns);
                self.enabled = target;
                Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
            }
            fn abort_enable(&mut self) {
                if matches!(self.pending_target, Some((true, _))) {
                    self.pending_target = None;
                }
            }
            fn torque_transition_pending(&self) -> bool {
                self.pending_target.is_some()
            }
        }

        let clock = LatenessClock::new();
        let now = clock.now();
        let drv = SubReleaseOverrunDriver {
            dof: 7,
            q: vec![0.0; 7],
            enabled: false,
            rx_at: vec![Some(now); 7],
            seqs: vec![1; 7],
            pending_target: None,
            clock: clock.clone(),
            // 30 ms confirm delay on a 20 ms period: release #2 starts TorqueOn at T+40ms (wake=T+70ms),
            // release #3 wakes at T+60ms, sleeps 10 ms to sub-release wake T+70ms, then does 15 ms work -> 25 ms!
            wake_delay: Duration::from_millis(30),
            wake_work_ns: 15_000_000,
        };
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        sup.inner().write().await.register_live_connection(1).unwrap();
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
        // Run 1 clean baseline release so epoch is published, then submit TorqueOn to trigger
        // a 10 ms scheduled sub-release wait + 15 ms wake work (= 25 ms) followed by 2 continuing releases.
        clock.run_schedule(&[0]);
        let auth = Authority {
            lease_generation: 0,
            epoch: sup.hub().latest().map_or(1, |s| s.obs.epoch_id),
            stop_generation: handle.stop_requests().current(),
            config_revision: 0,
            parent_generation: 0,
        };
        handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                1,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        // 4 sleep_until_ns calls: release #2 periodic wake, release #2 sub-release wake (10 ms),
        // release #3 periodic wake, release #4 periodic wake.
        clock.run_schedule(&[0, 0, 0, 0]);
        let snap = sup.tick_stats();
        assert_eq!(handle.stats().wakes.load(Ordering::Acquire), 1, "must exercise real Window-2 sub-release wake");
        assert!(snap.release_us.max >= 25_000, "sub-release wait must NOT be subtracted from release_us: {snap:?}");
        assert!(snap.release_us_max_ever >= 25_000);
        assert_eq!(snap.releases_over_20ms, 1);
        assert_eq!(snap.skipped_releases, 1, "continuing loop must account 25 ms overrun skip immediately");
        assert_eq!(snap.releases_total, 4);
        handle.stop_and_join();
    }

    // (d) Blocker #4: Live in-flight release stall (> 20 ms) is immediately visible via `releases_started > releases_total`
    //     and `in_flight_release_us >= 20_000`, AND `load.py` captures baseline strictly BEFORE workers start
    //     even with `--baseline-s 0` and writes settled `final` + `summary`!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let stop = Arc::new(AtomicBool::new(false));
        let loop_stats = Arc::new(ExecutorStats::default());
        sup.attach_legacy_loop_stats(loop_stats.clone());
        let stall_armed = Arc::new(AtomicBool::new(true));
        let (stalled_tx, stalled_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel();
        let rt = tokio::runtime::Handle::current();
        let sup_t = sup.clone();
        let stop_t = stop.clone();
        let stats_t = loop_stats.clone();
        let armed_t = stall_armed.clone();
        let jh = thread::spawn(move || {
            armd::rt_core::executor::run_periodic(Duration::from_millis(5), &stop_t, &stats_t, |dt| {
                rt.block_on(sup_t.control_tick(dt));
                if armed_t.swap(false, Ordering::AcqRel) {
                    let _ = stalled_tx.send(());
                    let _ = release_rx.recv();
                }
            });
        });

        stalled_rx.recv_timeout(Duration::from_secs(2)).unwrap();
        tokio::time::sleep(Duration::from_millis(25)).await;
        let live = sup.tick_stats();
        assert!(live.releases_started > live.releases_total, "expected in-flight release: {live:?}");
        assert!(
            live.in_flight_release_us >= 20_000,
            "expected live in_flight_release_us >= 20_000, got {}",
            live.in_flight_release_us
        );
        release_tx.send(()).unwrap();

        // Run real `scripts/rt_qual/load.py` with `--baseline-s 0` against live HTTP router.
        let addr = serve(sup.clone()).await;
        let dir = tempfile::tempdir().unwrap();
        let out_jsonl = dir.path().join("load.jsonl");
        let script = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("scripts/rt_qual/load.py");
        let output = tokio::task::spawn_blocking(move || {
            Command::new("python3")
                .arg(&script)
                .args([
                    "--host",
                    "127.0.0.1",
                    "--port",
                    &addr.port().to_string(),
                    "--duration",
                    "0.4",
                    "--baseline-s",
                    "0",
                    "--cooldown-s",
                    "0",
                    "--sample-interval",
                    "0.2",
                    "--no-motion",
                    "--no-record",
                    "--no-measure",
                    "--no-ws-stream",
                    "--no-blackbox-log",
                    "--no-bulk-http",
                    "--obs-poll",
                    "--output",
                ])
                .arg(&out_jsonl)
                .output()
                .expect("run load.py")
        })
        .await
        .unwrap();
        assert!(
            output.status.success(),
            "load.py failed: stdout={} stderr={}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
        let raw = std::fs::read_to_string(dir.path().join("load.jsonl")).unwrap();
        let recs: Vec<serde_json::Value> = raw
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        let sample_recs: Vec<&serde_json::Value> = recs
            .iter()
            .filter(|r| r.get("type").and_then(|v| v.as_str()) == Some("sample"))
            .collect();
        assert!(sample_recs.len() >= 3, "expected >= 3 samples (baseline, idle_tail_start, final): {raw}");
        assert_eq!(sample_recs[0]["phase"], "baseline");
        assert_eq!(
            sample_recs[0]["counters"]["obs_ok"], 0,
            "baseline sample MUST complete before any load worker fires even with --baseline-s 0"
        );
        assert_eq!(
            sample_recs[sample_recs.len() - 2]["phase"],
            "idle_tail_start",
            "load.py must persist idle_tail_start immediately before final: {raw}"
        );
        let last_sample = *sample_recs.last().unwrap();
        assert_eq!(last_sample["phase"], "final");
        assert_eq!(
            last_sample["tick"]["releases_started"],
            last_sample["tick"]["releases_total"],
            "settled final sample must cover all started releases: {last_sample}"
        );
        assert_eq!(
            last_sample["tick"]["in_flight_release_us"], 0,
            "settled final sample must have in_flight_release_us == 0: {last_sample}"
        );
        let summary_rec = recs.last().unwrap();
        assert_eq!(summary_rec["type"], "summary");
        assert_eq!(summary_rec["stop_reason"], "completed");
        assert_eq!(summary_rec["terminal_safety_verified"], true);
        assert!(
            summary_rec["idle_tail_elapsed_s"].as_f64().unwrap_or(0.0) >= 1.0,
            "load.py must wait >= 1.0 s of idle releases before final sample: {summary_rec}"
        );
        // Verify live load.py output has zero INVALID findings in analyze.py!
        let live_rep = run_analyze(&dir.path().join("load.jsonl"), None);
        assert!(
            !live_rep.contains("**Overall Verdict: INVALID"),
            "live load.py run must not be INVALID:\n{live_rep}"
        );

        stop.store(true, Ordering::Release);
        jh.join().unwrap();
    }
}
