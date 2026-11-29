
// ============================================================================
// 11. Three synthetic false-PASS cases (final-during-tail, legacy-unsealed, interrupted),
//     strict JSONL grammar, conservative MIT wake scoping, and live load.py SIGINT capture
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn synthetic_false_pass_cases_grammar_mit_and_load_py_interrupt() {
    let dir = tempfile::tempdir().unwrap();
    let devstat_path = dir.path().join("devstat.txt");
    std::fs::write(
        &devstat_path,
        "=== META ===\nrun_id=q1-fix3\n=== ONCE_START ===\n--- armd_version ---\nARMD_ALLOC_TIMING=1\n=== ONCE_END ===\n",
    )
    .unwrap();

    let make_tick = |ticks: u64| -> serde_json::Value {
        let mut t = base_tick_json(20_100, 1_200);
        t["instance_id"] = serde_json::json!("armd-fix3-1");
        t["boot_id"] = serde_json::json!("boot-uuid-fix3-1");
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
        t
    };

    let write_jsonl_full = |name: &str,
                            run_id: &str,
                            t0: serde_json::Value,
                            t_mid: serde_json::Value,
                            t1: serde_json::Value,
                            summary: serde_json::Value|
     -> std::path::PathBuf {
        let p = dir.path().join(name);
        let content = format!(
            "{}\n{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": run_id, "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": run_id, "phase": "baseline", "elapsed_s": 0.0, "tick": t0, "counters": { "obs_ok": 0 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": run_id, "phase": "idle_tail_start", "elapsed_s": 3.0, "tick": t_mid, "counters": { "obs_ok": 25 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": run_id, "phase": "final", "elapsed_s": 4.2, "tick": t1, "counters": { "obs_ok": 25 }, "safety_state": "Idle" }),
            summary,
        );
        std::fs::write(&p, content).unwrap();
        p
    };

    let complete_summary = |run_id: &str, stop_reason: &str, stop_detail: Option<&str>| -> serde_json::Value {
        serde_json::json!({
            "type": "summary",
            "run_id": run_id,
            "stop_reason": stop_reason,
            "stop_detail": stop_detail,
            "fault": null,
            "safety_state": "Idle",
            "terminal_safety_verified": true,
            "terminal_observation_error": null,
            "counters": { "obs_ok": 25 }
        })
    };

    // 0. Positive control: complete native capture -> PASS.
    let pos_path = write_jsonl_full(
        "positive_control.jsonl",
        "pos-1",
        make_tick(100),
        make_tick(250),
        make_tick(300),
        complete_summary("pos-1", "completed", None),
    );
    let pos_rep = run_analyze(&pos_path, Some(&devstat_path));
    assert!(pos_rep.contains("**Overall Verdict: PASS**"), "positive control must PASS:\n{pos_rep}");

    // 1. Synthetic case 1: `final-during-tail` (mutates ONLY final sample's in_flight_release_us = 5000) -> INVALID!
    let mut tail_t1 = make_tick(300);
    tail_t1["in_flight_release_us"] = serde_json::json!(5_000);
    let tail_path = write_jsonl_full(
        "final-during-tail.jsonl",
        "final-during-tail",
        make_tick(100),
        make_tick(250),
        tail_t1,
        complete_summary("final-during-tail", "completed", None),
    );
    let tail_rep = run_analyze(&tail_path, Some(&devstat_path));
    assert!(tail_rep.contains("**Overall Verdict: INVALID"), "final-during-tail must be INVALID:\n{tail_rep}");
    assert!(
        tail_rep.contains("final sample captured during active in-flight release"),
        "final-during-tail must cite exact reason:\n{tail_rep}"
    );

    // 2. Synthetic case 2: `legacy-unsealed` (legacy tickload.json) -> ALWAYS DIAGNOSTIC ONLY (never PASS)!
    let legacy_path = dir.path().join("legacy-unsealed.json");
    let lt0 = base_tick_json(20_100, 1_200);
    let mut lt1 = base_tick_json(20_100, 1_250);
    lt1["since_boot_ticks"] = serde_json::json!(300);
    let legacy_obj = serde_json::json!({ "fault": null, "ticks": [lt0, lt1] });
    std::fs::write(&legacy_path, serde_json::to_string_pretty(&legacy_obj).unwrap()).unwrap();
    let legacy_rep = run_analyze(&legacy_path, Some(&devstat_path));
    assert!(
        legacy_rep.contains("**Overall Verdict: DIAGNOSTIC ONLY (legacy tickload.json; cannot certify Stage 3 §6 gate)**"),
        "legacy-unsealed must be DIAGNOSTIC ONLY:\n{legacy_rep}"
    );
    assert!(legacy_rep.contains("PASS (proxy)"), "legacy-unsealed must retain proxy breakdowns:\n{legacy_rep}");

    // 3. Synthetic case 3: `interrupted` (mutates ONLY summary.stop_reason = "interrupted") -> INVALID!
    let int_path = write_jsonl_full(
        "interrupted.jsonl",
        "interrupted",
        make_tick(100),
        make_tick(250),
        make_tick(300),
        complete_summary("interrupted", "interrupted", Some("signal:2")),
    );
    let int_rep = run_analyze(&int_path, Some(&devstat_path));
    assert!(int_rep.contains("**Overall Verdict: INVALID"), "interrupted must be INVALID:\n{int_rep}");
    assert!(
        int_rep.contains("stop_reason='interrupted'"),
        "interrupted must cite exact stop_reason:\n{int_rep}"
    );

    // 4. Additional stop_reason enum cases: "error" -> INVALID, "fault" -> FAIL, unknown -> INVALID.
    let err_path = write_jsonl_full(
        "stop_error.jsonl",
        "err-1",
        make_tick(100),
        make_tick(250),
        make_tick(300),
        complete_summary("err-1", "error", Some("idle_tail_insufficient_release_progress")),
    );
    let err_rep = run_analyze(&err_path, Some(&devstat_path));
    assert!(err_rep.contains("**Overall Verdict: INVALID"), "{err_rep}");
    assert!(err_rep.contains("stop_reason='error'"), "{err_rep}");

    let fault_path = write_jsonl_full(
        "stop_fault.jsonl",
        "flt-1",
        make_tick(100),
        make_tick(250),
        make_tick(300),
        complete_summary("flt-1", "fault", Some("safety_state=EStop")),
    );
    let fault_rep = run_analyze(&fault_path, Some(&devstat_path));
    assert!(fault_rep.contains("**Overall Verdict: FAIL**"), "{fault_rep}");

    // 5. Strict JSONL grammar checks: malformed JSON, duplicate object keys at top-level & nested,
    //    nonstandard NaN/Infinity constants, trailing record after summary, foreign run_id,
    //    loop_active == false -> ALL INVALID!
    let malformed_path = dir.path().join("malformed.jsonl");
    std::fs::write(
        &malformed_path,
        format!(
            "{}\n{}\n{{broken json\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "m1", "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": "m1", "phase": "baseline", "elapsed_s": 0.0, "tick": make_tick(100) }),
            serde_json::json!({ "type": "sample", "run_id": "m1", "phase": "final", "elapsed_s": 4.2, "tick": make_tick(300) }),
            complete_summary("m1", "completed", None),
        ),
    )
    .unwrap();
    let mal_rep = run_analyze(&malformed_path, Some(&devstat_path));
    assert!(mal_rep.contains("**Overall Verdict: INVALID"), "{mal_rep}");
    assert!(mal_rep.contains("malformed JSON at line 3"), "{mal_rep}");

    // Blocker #2a: duplicate key in summary ("interrupted" overwritten by "completed") with otherwise valid gate evidence -> INVALID!
    let dup_sum_path = dir.path().join("dup_summary_key.jsonl");
    std::fs::write(
        &dup_sum_path,
        format!(
            "{}\n{}\n{}\n{}\n{{\"type\":\"summary\",\"run_id\":\"dup-s\",\"stop_reason\":\"interrupted\",\"stop_reason\":\"completed\",\"fault\":null,\"safety_state\":\"Idle\",\"terminal_safety_verified\":true,\"counters\":{{\"obs_ok\":25}}}}\n",
            serde_json::json!({ "type": "meta", "run_id": "dup-s", "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": "dup-s", "phase": "baseline", "elapsed_s": 0.0, "tick": make_tick(100), "counters": { "obs_ok": 0 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": "dup-s", "phase": "idle_tail_start", "elapsed_s": 3.0, "tick": make_tick(250), "counters": { "obs_ok": 25 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": "dup-s", "phase": "final", "elapsed_s": 4.2, "tick": make_tick(300), "counters": { "obs_ok": 25 }, "safety_state": "Idle" }),
        ),
    )
    .unwrap();
    let dup_sum_rep = run_analyze(&dup_sum_path, Some(&devstat_path));
    assert!(dup_sum_rep.contains("**Overall Verdict: INVALID"), "duplicate summary key must be INVALID:\n{dup_sum_rep}");
    assert!(dup_sum_rep.contains("duplicate JSON object key 'stop_reason'"), "{dup_sum_rep}");

    // Blocker #2b: nested duplicate key in tick ("releases_over_20ms":1 overwritten by 0) -> INVALID!
    let dup_tick_raw = serde_json::to_string(&make_tick(300))
        .unwrap()
        .replacen("\"releases_over_20ms\":0", "\"releases_over_20ms\":1,\"releases_over_20ms\":0", 1);
    let dup_tick_path = dir.path().join("dup_tick_key.jsonl");
    std::fs::write(
        &dup_tick_path,
        format!(
            "{}\n{}\n{}\n{{\"type\":\"sample\",\"run_id\":\"dup-t\",\"phase\":\"final\",\"elapsed_s\":4.2,\"tick\":{},\"counters\":{{\"obs_ok\":25}},\"safety_state\":\"Idle\"}}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "dup-t", "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": "dup-t", "phase": "baseline", "elapsed_s": 0.0, "tick": make_tick(100), "counters": { "obs_ok": 0 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": "dup-t", "phase": "idle_tail_start", "elapsed_s": 3.0, "tick": make_tick(250), "counters": { "obs_ok": 25 }, "safety_state": "Idle" }),
            dup_tick_raw,
            complete_summary("dup-t", "completed", None),
        ),
    )
    .unwrap();
    let dup_tick_rep = run_analyze(&dup_tick_path, Some(&devstat_path));
    assert!(dup_tick_rep.contains("**Overall Verdict: INVALID"), "nested duplicate key must be INVALID:\n{dup_tick_rep}");
    assert!(dup_tick_rep.contains("duplicate JSON object key 'releases_over_20ms'"), "{dup_tick_rep}");

    // Blocker #2c: nonstandard NaN constant -> INVALID!
    let nan_path = dir.path().join("nonstandard_nan.jsonl");
    std::fs::write(
        &nan_path,
        format!(
            "{}\n{}\n{}\n{{\"type\":\"sample\",\"run_id\":\"nan-1\",\"phase\":\"final\",\"elapsed_s\":NaN,\"tick\":{},\"counters\":{{\"obs_ok\":25}},\"safety_state\":\"Idle\"}}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "nan-1", "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": "nan-1", "phase": "baseline", "elapsed_s": 0.0, "tick": make_tick(100), "counters": { "obs_ok": 0 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": "nan-1", "phase": "idle_tail_start", "elapsed_s": 3.0, "tick": make_tick(250), "counters": { "obs_ok": 25 }, "safety_state": "Idle" }),
            serde_json::to_string(&make_tick(300)).unwrap(),
            complete_summary("nan-1", "completed", None),
        ),
    )
    .unwrap();
    let nan_rep = run_analyze(&nan_path, Some(&devstat_path));
    assert!(nan_rep.contains("**Overall Verdict: INVALID"), "NaN constant must be INVALID:\n{nan_rep}");
    assert!(nan_rep.contains("nonstandard JSON constant 'NaN'"), "{nan_rep}");

    // Blocker #1a: meta + full_load + final 10 ms later + completed (no baseline, no idle_tail_start) -> INVALID!
    let short_nobase_path = dir.path().join("full_load_10ms_final.jsonl");
    std::fs::write(
        &short_nobase_path,
        format!(
            "{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "short-1", "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": "short-1", "phase": "full_load", "elapsed_s": 0.0, "tick": make_tick(100), "counters": { "obs_ok": 5 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": "short-1", "phase": "final", "elapsed_s": 0.01, "tick": make_tick(101), "counters": { "obs_ok": 5 }, "safety_state": "Idle" }),
            complete_summary("short-1", "completed", None),
        ),
    )
    .unwrap();
    let short_nobase_rep = run_analyze(&short_nobase_path, Some(&devstat_path));
    assert!(short_nobase_rep.contains("**Overall Verdict: INVALID"), "full_load->final 10 ms capture must be INVALID:\n{short_nobase_rep}");
    assert!(short_nobase_rep.contains("expected 'baseline'"), "{short_nobase_rep}");
    assert!(short_nobase_rep.contains("missing idle_tail_start"), "{short_nobase_rep}");

    // Blocker #1b: short idle tail duration (0.4 s < 1.0 s) and insufficient releases_total progress (2 < 10) -> INVALID!
    let short_tail_path = dir.path().join("short_idle_tail.jsonl");
    std::fs::write(
        &short_tail_path,
        format!(
            "{}\n{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "st-1", "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": "st-1", "phase": "baseline", "elapsed_s": 0.0, "tick": make_tick(100), "counters": { "obs_ok": 0 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": "st-1", "phase": "idle_tail_start", "elapsed_s": 3.0, "tick": make_tick(250), "counters": { "obs_ok": 25 }, "safety_state": "Idle" }),
            serde_json::json!({ "type": "sample", "run_id": "st-1", "phase": "final", "elapsed_s": 3.4, "tick": make_tick(252), "counters": { "obs_ok": 25 }, "safety_state": "Idle" }),
            complete_summary("st-1", "completed", None),
        ),
    )
    .unwrap();
    let short_tail_rep = run_analyze(&short_tail_path, Some(&devstat_path));
    assert!(short_tail_rep.contains("**Overall Verdict: INVALID"), "{short_tail_rep}");
    assert!(short_tail_rep.contains("idle tail duration 0.400s < required 1.000s"), "{short_tail_rep}");
    assert!(short_tail_rep.contains("insufficient releases_total progress across idle tail"), "{short_tail_rep}");

    // Blocker #1c: requested obs_poll enabled in meta but obs_ok == 0 -> INVALID!
    let mut no_load_sum = complete_summary("nl-1", "completed", None);
    no_load_sum["counters"]["obs_ok"] = serde_json::json!(0);
    let no_load_path = write_jsonl_full(
        "requested_load_skipped.jsonl",
        "nl-1",
        make_tick(100),
        make_tick(250),
        make_tick(300),
        no_load_sum,
    );
    let no_load_rep = run_analyze(&no_load_path, Some(&devstat_path));
    assert!(no_load_rep.contains("**Overall Verdict: INVALID"), "{no_load_rep}");
    assert!(no_load_rep.contains("requested load(s) did not run (obs_poll)"), "{no_load_rep}");

    // Major #6a: unverified terminal safety state (terminal_safety_verified == false) -> INVALID!
    let mut unv_sum = complete_summary("unv-1", "completed", None);
    unv_sum["terminal_safety_verified"] = serde_json::json!(false);
    unv_sum["terminal_observation_error"] = serde_json::json!("HTTP_500");
    let unv_path = write_jsonl_full(
        "unverified_safety.jsonl",
        "unv-1",
        make_tick(100),
        make_tick(250),
        make_tick(300),
        unv_sum,
    );
    let unv_rep = run_analyze(&unv_path, Some(&devstat_path));
    assert!(unv_rep.contains("**Overall Verdict: INVALID"), "{unv_rep}");
    assert!(unv_rep.contains("unverified terminal safety state"), "{unv_rep}");
    assert!(unv_rep.contains("| Fault / stop trace check | `0 faults` | unverified terminal safety observation | INVALID |"), "{unv_rep}");

    // Major #7: mixed process restart + fault AND mixed host reboot + release breach -> INVALID
    //           (process continuity checked BEFORE hard_fail), while retaining observed FAIL rows!
    let mut restart_flt_t1 = make_tick(300);
    restart_flt_t1["process_start_unix_ns"] = serde_json::json!(1_700_000_999_000_000_000u64);
    let restart_flt_path = write_jsonl_full(
        "restart_and_fault.jsonl",
        "rf-1",
        make_tick(100),
        make_tick(250),
        restart_flt_t1,
        complete_summary("rf-1", "fault", Some("safety_state=EStop")),
    );
    let restart_flt_rep = run_analyze(&restart_flt_path, Some(&devstat_path));
    assert!(
        restart_flt_rep.contains("**Overall Verdict: INVALID (process restart: process_start_unix_ns changed"),
        "restart+fault MUST return INVALID (not FAIL):\n{restart_flt_rep}"
    );
    assert!(
        restart_flt_rep.contains("| Fault / stop trace check | `0 faults` | stop_reason=fault (safety_state=EStop) | FAIL |"),
        "restart+fault MUST retain observed fault in gate table:\n{restart_flt_rep}"
    );

    let mut reboot_breach_mid = make_tick(250);
    reboot_breach_mid["releases_over_20ms"] = serde_json::json!(1);
    reboot_breach_mid["release_us_max_ever"] = serde_json::json!(25_000);
    reboot_breach_mid["release_us"]["max"] = serde_json::json!(25_000);
    let mut reboot_breach_t1 = reboot_breach_mid.clone();
    reboot_breach_t1["boot_id"] = serde_json::json!("boot-uuid-fix3-2");
    reboot_breach_t1["since_boot_ticks"] = serde_json::json!(300);
    reboot_breach_t1["releases_started"] = serde_json::json!(300);
    reboot_breach_t1["releases_total"] = serde_json::json!(300);
    let reboot_breach_path = write_jsonl_full(
        "reboot_and_breach.jsonl",
        "rb-1",
        make_tick(100),
        reboot_breach_mid,
        reboot_breach_t1,
        complete_summary("rb-1", "completed", None),
    );
    let reboot_breach_rep = run_analyze(&reboot_breach_path, Some(&devstat_path));
    assert!(
        reboot_breach_rep.contains("**Overall Verdict: INVALID (host reboot: boot_id changed"),
        "reboot+breach MUST return INVALID:\n{reboot_breach_rep}"
    );
    assert!(
        reboot_breach_rep.contains("| Every release (`release_us`) |") && reboot_breach_rep.contains("| FAIL |"),
        "reboot+breach MUST retain observed release FAIL in gate table:\n{reboot_breach_rep}"
    );

    let trailing_path = dir.path().join("trailing_after_summary.jsonl");
    std::fs::write(
        &trailing_path,
        format!(
            "{}\n{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "t1", "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": "t1", "phase": "baseline", "elapsed_s": 0.0, "tick": make_tick(100) }),
            serde_json::json!({ "type": "sample", "run_id": "t1", "phase": "final", "elapsed_s": 4.2, "tick": make_tick(300) }),
            complete_summary("t1", "completed", None),
            serde_json::json!({ "type": "sample", "run_id": "t1", "phase": "full_load", "elapsed_s": 4.5, "tick": make_tick(305) }),
        ),
    )
    .unwrap();
    let trailing_rep = run_analyze(&trailing_path, Some(&devstat_path));
    assert!(trailing_rep.contains("**Overall Verdict: INVALID"), "{trailing_rep}");
    assert!(trailing_rep.contains("trailing sample record after terminal summary"), "{trailing_rep}");

    let foreign_path = dir.path().join("foreign_run_id.jsonl");
    std::fs::write(
        &foreign_path,
        format!(
            "{}\n{}\n{}\n{}\n",
            serde_json::json!({ "type": "meta", "run_id": "r-a", "enabled_loads": { "obs_poll": true } }),
            serde_json::json!({ "type": "sample", "run_id": "r-a", "phase": "baseline", "elapsed_s": 0.0, "tick": make_tick(100) }),
            serde_json::json!({ "type": "sample", "run_id": "r-other", "phase": "final", "elapsed_s": 4.2, "tick": make_tick(300) }),
            complete_summary("r-a", "completed", None),
        ),
    )
    .unwrap();
    let foreign_rep = run_analyze(&foreign_path, Some(&devstat_path));
    assert!(foreign_rep.contains("**Overall Verdict: INVALID"), "{foreign_rep}");
    assert!(foreign_rep.contains("foreign run_id"), "{foreign_rep}");

    let mut inactive_t1 = make_tick(300);
    inactive_t1["loop_active"] = serde_json::json!(false);
    let inactive_path = write_jsonl_full(
        "loop_inactive.jsonl",
        "inact-1",
        make_tick(100),
        make_tick(250),
        inactive_t1,
        complete_summary("inact-1", "completed", None),
    );
    let inactive_rep = run_analyze(&inactive_path, Some(&devstat_path));
    assert!(inactive_rep.contains("**Overall Verdict: INVALID"), "{inactive_rep}");
    assert!(inactive_rep.contains("loop_active=false"), "{inactive_rep}");

    // 6. Conservative MIT wake scoping:
    // (6a) Baseline-only pre-run 19.5 ms wake carried in mixed window (ticks 100 -> 300) -> INCOMPLETE (NOT false FAIL!).
    let mut b19_0 = make_tick(100);
    b19_0["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 19_500 });
    b19_0["wake_late_max_ever"] = serde_json::json!(19_500);
    let mut b19_mid = make_tick(250);
    b19_mid["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 19_500 });
    b19_mid["wake_late_max_ever"] = serde_json::json!(19_500);
    let mut b19_1 = make_tick(300);
    b19_1["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 19_500 });
    b19_1["wake_late_max_ever"] = serde_json::json!(19_500);
    let b19_path = write_jsonl_full(
        "mit_prerun_19ms.jsonl",
        "mit-19",
        b19_0,
        b19_mid,
        b19_1,
        complete_summary("mit-19", "completed", None),
    );
    let b19_rep = run_analyze(&b19_path, Some(&devstat_path));
    assert!(b19_rep.contains("**Overall Verdict: INCOMPLETE"), "baseline-only 19.5 ms wake must be INCOMPLETE, not FAIL/PASS:\n{b19_rep}");

    // (6b) Pre-run 30 ms HWM + 25 ms mixed window (no aligned marker) -> INCOMPLETE (never false PASS!).
    let mut hw30_0 = make_tick(100);
    hw30_0["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 400 });
    hw30_0["wake_late_max_ever"] = serde_json::json!(30_000);
    let mut hw30_mid = make_tick(250);
    hw30_mid["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 25_000 });
    hw30_mid["wake_late_max_ever"] = serde_json::json!(30_000);
    let mut hw30_1 = make_tick(300);
    hw30_1["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 25_000 });
    hw30_1["wake_late_max_ever"] = serde_json::json!(30_000);
    let hw30_path = write_jsonl_full(
        "mit_mixed_25ms_hwm30.jsonl",
        "mit-hw30",
        hw30_0,
        hw30_mid,
        hw30_1,
        complete_summary("mit-hw30", "completed", None),
    );
    let hw30_rep = run_analyze(&hw30_path, Some(&devstat_path));
    assert!(hw30_rep.contains("**Overall Verdict: INCOMPLETE"), "mixed 25 ms window under 30 ms HWM must not PASS:\n{hw30_rep}");

    // (6c) Late marker across 1500-tick gap with 20 ms pre-run HWM (upper bound 46.6 ms >= 45 ms) -> INCOMPLETE!
    let mut lm0 = make_tick(100);
    lm0["wake_late_max_ever"] = serde_json::json!(20_000);
    let mut lm_mid = make_tick(1600);
    lm_mid["wake_late_max_ever"] = serde_json::json!(20_000);
    lm_mid["since_marker"] = serde_json::json!({
        "marker_id": 1, "status": "active", "releases_total_delta": 50, "wake_late_max": 200
    });
    let mut lm1 = make_tick(1650);
    lm1["wake_late_max_ever"] = serde_json::json!(20_000);
    lm1["since_marker"] = serde_json::json!({
        "marker_id": 1, "status": "active", "releases_total_delta": 100, "wake_late_max": 200
    });
    let lm_path = write_jsonl_full(
        "mit_late_marker.jsonl",
        "mit-lm",
        lm0,
        lm_mid,
        lm1,
        complete_summary("mit-lm", "completed", None),
    );
    let lm_rep = run_analyze(&lm_path, Some(&devstat_path));
    assert!(lm_rep.contains("**Overall Verdict: INCOMPLETE"), "late unaligned marker must NOT mask 1500-tick gap with 20 ms HWM:\n{lm_rep}");

    // (6d) Properly baseline-aligned marker across 1500-tick gap with 20 ms pre-run HWM -> PASS!
    let mut am0 = make_tick(100);
    am0["wake_late_max_ever"] = serde_json::json!(20_000);
    am0["since_marker"] = serde_json::json!({
        "marker_id": 2, "status": "active", "releases_total_delta": 0, "wake_late_max": 0
    });
    let mut am_mid = make_tick(1600);
    am_mid["wake_late_max_ever"] = serde_json::json!(20_000);
    am_mid["since_marker"] = serde_json::json!({
        "marker_id": 2, "status": "active", "releases_total_delta": 1500, "wake_late_max": 300
    });
    let mut am1 = make_tick(1650);
    am1["wake_late_max_ever"] = serde_json::json!(20_000);
    am1["since_marker"] = serde_json::json!({
        "marker_id": 2, "status": "active", "releases_total_delta": 1550, "wake_late_max": 300
    });
    let am_path = write_jsonl_full(
        "mit_aligned_marker.jsonl",
        "mit-am",
        am0,
        am_mid,
        am1,
        complete_summary("mit-am", "completed", None),
    );
    let am_rep = run_analyze(&am_path, Some(&devstat_path));
    assert!(am_rep.contains("**Overall Verdict: PASS**"), "properly baseline-aligned marker must PASS:\n{am_rep}");

    // (6e) Strictly post-rollover window (1200 - 100 >= 1000) with 25 ms wake even under 30 ms pre-run HWM -> FAIL!
    let mut pr0 = make_tick(100);
    pr0["wake_late_max_ever"] = serde_json::json!(30_000);
    let mut pr_mid = make_tick(1200);
    pr_mid["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 25_000 });
    pr_mid["wake_late_max_ever"] = serde_json::json!(30_000);
    let mut pr1 = make_tick(1250);
    pr1["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 25_000 });
    pr1["wake_late_max_ever"] = serde_json::json!(30_000);
    let pr_path = write_jsonl_full(
        "mit_post_rollover_25ms.jsonl",
        "mit-pr",
        pr0,
        pr_mid,
        pr1,
        complete_summary("mit-pr", "completed", None),
    );
    let pr_rep = run_analyze(&pr_path, Some(&devstat_path));
    assert!(pr_rep.contains("**Overall Verdict: FAIL**"), "post-rollover 25 ms wake must FAIL:\n{pr_rep}");

    // (6f) Minor #8: 1,100-tick gap with 500 us pre-run wake HWM and 400 us observed peak
    //      (conservative MIT upper bound = 20 + 0.50 + 1.40 + 0.20 + 5 = 27.10 ms << 45 ms) -> PASS!
    let mut lo0 = make_tick(100);
    lo0["wake_late_max_ever"] = serde_json::json!(500);
    lo0["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 400 });
    let mut lo_mid = make_tick(1200);
    lo_mid["wake_late_max_ever"] = serde_json::json!(500);
    lo_mid["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 400 });
    let mut lo1 = make_tick(1250);
    lo1["wake_late_max_ever"] = serde_json::json!(500);
    lo1["wake_lateness_us"] = serde_json::json!({ "p50": 100, "p99": 300, "max": 400 });
    let lo_path = write_jsonl_full(
        "mit_gap_low_hwm_500us.jsonl",
        "mit-lo",
        lo0,
        lo_mid,
        lo1,
        complete_summary("mit-lo", "completed", None),
    );
    let lo_rep = run_analyze(&lo_path, Some(&devstat_path));
    assert!(
        lo_rep.contains("**Overall Verdict: PASS**"),
        "1,100-tick gap bounded by 500 us HWM (< 45 ms MIT) MUST PASS:\n{lo_rep}"
    );

    // 7. Live `load.py` tests:
    //    (7a) Major #5: signal handler re-entry while holding BOTH SharedState._lock & Event._cond -> 0 deadlock!
    {
        let scripts_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("scripts/rt_qual");
        let py_code = r#"
import os, signal, sys
sys.path.insert(0, sys.argv[1])
import load
state = load.SharedState()
handler = load.make_signal_handler(state)
prev = signal.signal(signal.SIGINT, handler)
try:
    # Hold BOTH SharedState._lock and interrupt_event._cond on the main thread while delivering
    # two nested SIGINTs to verify zero same-thread lock re-entry deadlock!
    with state._lock:
        with state.interrupt_event._cond:
            os.kill(os.getpid(), signal.SIGINT)
            os.kill(os.getpid(), signal.SIGINT)
    assert state.apply_pending_signal() is True
    assert state.get_stop_reason() == ("interrupted", f"signal:{signal.SIGINT}")
    assert state.workers_stop.is_set()
    assert state.interrupt_event.is_set()
finally:
    signal.signal(signal.SIGINT, prev)
"#;
        let out = Command::new("python3")
            .args(["-B", "-c", py_code])
            .arg(&scripts_dir)
            .output()
            .expect("run signal re-entry test");
        assert!(
            out.status.success(),
            "signal re-entry test failed: stdout={} stderr={}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
    }

    //    (7b) Blocker #1e + Major #6b: live `load.py` against real/stub HTTP servers verifying:
    //         - deadline expiring during --baseline-s before load starts -> stop_reason="error", exit 3, INVALID!
    //         - post-idle /api/v1/observation HTTP 500 while /diagnostics/tick succeeds -> stop_reason="error",
    //           terminal_safety_verified=false, safety_state=null, INVALID!
    {
        let scripts_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("scripts/rt_qual");
        let out_deadline = dir.path().join("live_deadline_before_load.jsonl");
        let out_obs_fail = dir.path().join("live_terminal_obs_fail.jsonl");
        let py_stub = r#"
import http.server, json, socketserver, subprocess, sys, threading, time

scripts_dir, out_deadline, out_obs_fail = sys.argv[1], sys.argv[2], sys.argv[3]
mode = {"fail_obs_after": 999999, "obs_calls": 0, "tick_calls": 0}

class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass
    def do_GET(self):
        if self.path.startswith("/api/v1/diagnostics/tick"):
            mode["tick_calls"] += 1
            n = 100 + mode["tick_calls"] * 25
            payload = {
                "instance_id": "stub-1", "boot_id": "boot-stub-1",
                "process_start_unix_ns": 1700000000000000000,
                "owner_mode": "executor", "loop_active": True,
                "stats_snapshot_lapped": False, "stats_writer_drops": 0,
                "in_flight_release_us": 0, "since_boot_ticks": n,
                "releases_started": n, "releases_total": n,
                "release_us": {"p50": 500, "p99": 900, "max": 1200},
                "release_us_max_ever": 1200, "releases_over_10ms": 0,
                "releases_over_15ms": 0, "releases_over_20ms": 0,
                "wake_lateness_us": {"p50": 50, "p99": 100, "max": 200},
                "wake_late_max_ever": 200, "skipped_releases": 0,
                "diag_dropped": 0, "tick_us": {"p50": 500, "p99": 900, "max": 1200},
                "period_us": {"p50": 20000, "p99": 20100, "max": 20200},
                "lock_us": {"max": 0}, "wait_us": {"max": 0},
                "reader_hold_us": {"max": 0}, "writer_hold_us": {"max": 0},
            }
            body = json.dumps(payload).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/api/v1/observation"):
            mode["obs_calls"] += 1
            if mode["obs_calls"] > mode["fail_obs_after"]:
                self.send_response(500)
                self.end_headers()
                self.wfile.write(b'{"error":"simulated terminal obs failure"}')
                return
            body = json.dumps({"safety_state": "Idle", "fault": None, "feedback_age_ms": [1.0]}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(b"{}")

class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True

srv = Server(("127.0.0.1", 0), Handler)
port = srv.server_address[1]
t = threading.Thread(target=srv.serve_forever, daemon=True)
t.start()
try:
    # Case A: deadline (0.05 s) expires during --baseline-s (0.25 s) before load starts -> exit 3, error!
    rc_a = subprocess.run([
        sys.executable, "-B", f"{scripts_dir}/load.py",
        "--host", "127.0.0.1", "--port", str(port),
        "--duration", "0.05", "--baseline-s", "0.25", "--cooldown-s", "0",
        "--no-motion", "--no-record", "--no-measure", "--no-ws-stream",
        "--no-blackbox-log", "--no-bulk-http", "--obs-poll",
        "--output", out_deadline,
    ], check=False)
    assert rc_a.returncode == 3, f"expected exit 3 on skipped load, got {rc_a.returncode}"

    # Case B: post-idle /observation fails (HTTP 500) after load & pre-idle observation succeed -> exit 3!
    # With --duration 0.15, obs-poll at 5 Hz runs ~1 call + pre-idle call = fail after call 2!
    mode["obs_calls"] = 0
    mode["tick_calls"] = 0
    mode["fail_obs_after"] = 2
    rc_b = subprocess.run([
        sys.executable, "-B", f"{scripts_dir}/load.py",
        "--host", "127.0.0.1", "--port", str(port),
        "--duration", "0.15", "--baseline-s", "0", "--cooldown-s", "0",
        "--obs-hz", "5", "--no-motion", "--no-record", "--no-measure",
        "--no-ws-stream", "--no-blackbox-log", "--no-bulk-http", "--obs-poll",
        "--output", out_obs_fail,
    ], check=False)
    assert rc_b.returncode == 3, f"expected exit 3 on terminal obs failure, got {rc_b.returncode}"
finally:
    srv.shutdown()
"#;
        let out = Command::new("python3")
            .args(["-B", "-c", py_stub])
            .arg(&scripts_dir)
            .arg(&out_deadline)
            .arg(&out_obs_fail)
            .output()
            .expect("run load.py stub tests");
        assert!(
            out.status.success(),
            "load.py stub tests failed: stdout={} stderr={}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );

        let dl_raw = std::fs::read_to_string(&out_deadline).unwrap();
        let dl_sum: serde_json::Value = serde_json::from_str(dl_raw.lines().last().unwrap()).unwrap();
        assert_eq!(dl_sum["stop_reason"], "error");
        let dl_rep = run_analyze(&out_deadline, Some(&devstat_path));
        assert!(dl_rep.contains("**Overall Verdict: INVALID"), "{dl_rep}");

        let ob_raw = std::fs::read_to_string(&out_obs_fail).unwrap();
        let ob_sum: serde_json::Value = serde_json::from_str(ob_raw.lines().last().unwrap()).unwrap();
        assert_eq!(ob_sum["stop_reason"], "error");
        assert_eq!(ob_sum["terminal_safety_verified"], false);
        assert!(ob_sum["safety_state"].is_null(), "failed terminal obs must NOT leave stale safety_state: {ob_sum}");
        let ob_rep = run_analyze(&out_obs_fail, Some(&devstat_path));
        assert!(ob_rep.contains("**Overall Verdict: INVALID"), "{ob_rep}");
    }

    //    (7c) Live `load.py` SIGINT interruption test (on lock-free RT executor so Lock Gate stays clean):
    //         sends SIGINT mid-run and verifies `stop_reason == "interrupted"` + exit code 130 + `analyze.py` INVALID!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(5)),
                PersistTestHooks::default(),
            )
            .await
            .unwrap();
        let addr = serve(sup.clone()).await;
        let out_jsonl = dir.path().join("live_interrupted.jsonl");
        let script = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("scripts/rt_qual/load.py");
        let mut child = Command::new("python3")
            .arg(&script)
            .args([
                "--host",
                "127.0.0.1",
                "--port",
                &addr.port().to_string(),
                "--duration",
                "10.0",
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
            .spawn()
            .expect("spawn load.py");
        // Wait until baseline sample is written, then send SIGINT.
        let wait_deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < wait_deadline {
            if let Ok(text) = std::fs::read_to_string(&out_jsonl) {
                if text.lines().count() >= 2 {
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        #[cfg(unix)]
        unsafe {
            libc::kill(child.id() as libc::pid_t, libc::SIGINT);
        }
        let status = tokio::task::spawn_blocking(move || child.wait().expect("wait load.py"))
            .await
            .unwrap();
        assert_eq!(status.code(), Some(130), "SIGINT load.py should exit 130, got {status:?}");
        let raw = std::fs::read_to_string(&out_jsonl).unwrap();
        let recs: Vec<serde_json::Value> = raw
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        let summary = recs.last().unwrap();
        assert_eq!(summary["type"], "summary");
        assert_eq!(summary["stop_reason"], "interrupted");
        let rep = run_analyze(&out_jsonl, None);
        assert!(rep.contains("**Overall Verdict: INVALID"), "live interrupted run must be INVALID:\n{rep}");
        assert!(rep.contains("stop_reason='interrupted'"), "{rep}");

        handle.stop_and_join();
    }
}

// ============================================================================
// 12. Monotonic write/reset exclusivity under concurrent HTTP GET + POST /mark flood,
//     and executor 32-release paused-consumer amendment retention + saturation accounting
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn monotonic_counters_exclusive_and_mark_resets_only_since_marker_both_owners() {
    async fn run_owner_mark_flood(use_executor: bool) {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        sup.set_lease_enabled(false).await;
        let stop = Arc::new(AtomicBool::new(false));
        let mut legacy_jh: Option<thread::JoinHandle<()>> = None;
        let mut exec_handle = None;

        if use_executor {
            let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
            cfg.alloc_timing = true;
            let h = sup
                .start_executor_with_hooks(
                    cfg,
                    PersistTestHooks {
                        post_publish_delay_once: Some(Arc::new(Mutex::new(Some(Duration::from_millis(25))))),
                        ..Default::default()
                    },
                )
                .await
                .unwrap();
            let wait_spike = Instant::now() + Duration::from_secs(3);
            while h.stats().releases_over_20ms.load(Ordering::Acquire) == 0 && Instant::now() < wait_spike {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(h.stats().releases_over_20ms.load(Ordering::Acquire) >= 1);
            exec_handle = Some(h);
        } else {
            let loop_stats = Arc::new(ExecutorStats::default());
            sup.attach_legacy_loop_stats(loop_stats.clone());
            loop_stats.post_stats_delay_once_ns.store(25_000_000, Ordering::Release);
            let rt = tokio::runtime::Handle::current();
            let sup_t = sup.clone();
            let stop_t = stop.clone();
            let stats_t = loop_stats.clone();
            legacy_jh = Some(
                thread::Builder::new()
                    .name("armd-control".into())
                    .spawn(move || {
                        armd::rt_core::executor::run_periodic(
                            Duration::from_millis(5),
                            &stop_t,
                            &stats_t,
                            |dt| {
                                rt.block_on(sup_t.control_tick(dt));
                            },
                        );
                    })
                    .unwrap(),
            );
            let wait_spike = Instant::now() + Duration::from_secs(3);
            while loop_stats.releases_over_20ms.load(Ordering::Acquire) == 0 && Instant::now() < wait_spike {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert!(loop_stats.releases_over_20ms.load(Ordering::Acquire) >= 1);
        }

        let addr = serve(sup.clone()).await;
        let tick_url = format!("http://{addr}/api/v1/diagnostics/tick");
        let mark_url = format!("http://{addr}/api/v1/diagnostics/tick/mark");

        let flood_stop = Arc::new(AtomicBool::new(false));
        let marks_issued = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let marker_task = {
            let stop_m = flood_stop.clone();
            let count_m = marks_issued.clone();
            let url_m = mark_url.clone();
            tokio::spawn(async move {
                let client = reqwest::Client::new();
                while !stop_m.load(Ordering::Acquire) {
                    let resp = client.post(&url_m).send().await.unwrap();
                    assert_eq!(resp.status(), reqwest::StatusCode::OK);
                    count_m.fetch_add(1, Ordering::Relaxed);
                    tokio::time::sleep(Duration::from_millis(12)).await;
                }
            })
        };

        let client = reqwest::Client::new();
        let keys = [
            "releases_started",
            "releases_total",
            "release_us_max_ever",
            "releases_over_10ms",
            "releases_over_15ms",
            "releases_over_20ms",
            "wake_late_max_ever",
            "skipped_releases",
            "diag_dropped",
            "wake_lateness_over_1ms",
            "wake_lateness_over_5ms",
            "wake_lateness_over_10ms",
        ];
        let mut prev = [0u64; 12];
        let mut saw_active_clean_marker = false;
        let mut polls = 0u32;
        let deadline = Instant::now() + Duration::from_secs(3);
        while (polls < 35 || marks_issued.load(Ordering::Relaxed) < 5 || !saw_active_clean_marker)
            && Instant::now() < deadline
        {
            let body: serde_json::Value = client
                .get(&tick_url)
                .send()
                .await
                .unwrap()
                .json()
                .await
                .unwrap();
            for (i, k) in keys.iter().enumerate() {
                let v = body[*k].as_u64().expect(k);
                assert!(
                    v >= prev[i],
                    "process-lifetime monotonic counter `{k}` decreased ({} -> {v}) under GET+POST /mark flood",
                    prev[i]
                );
                prev[i] = v;
            }
            // Initial 25 ms spike must NEVER be erased from lifetime counters by POST /mark.
            assert!(body["release_us_max_ever"].as_u64().unwrap() >= 25_000);
            assert!(body["releases_over_20ms"].as_u64().unwrap() >= 1);
            assert!(body["skipped_releases"].as_u64().unwrap() >= 1);
            assert_eq!(body["stats_writer_drops"], 0);
            if let Some(sm) = body["since_marker"].as_object() {
                if sm.get("status").and_then(|v| v.as_str()) == Some("active")
                    && sm.get("releases_total_delta").and_then(|v| v.as_u64()).unwrap_or(0) >= 1
                    && sm.get("releases_over_20ms_delta").and_then(|v| v.as_u64()) == Some(0)
                    && sm.get("release_us_max").and_then(|v| v.as_u64()).unwrap_or(u64::MAX) < 20_000
                {
                    saw_active_clean_marker = true;
                }
            }
            polls += 1;
            tokio::time::sleep(Duration::from_millis(8)).await;
        }
        assert!(saw_active_clean_marker, "explicit POST /mark must reset since_marker interval cleanly while keeping lifetime peaks");

        flood_stop.store(true, Ordering::Release);
        marker_task.await.unwrap();
        if let Some(h) = exec_handle {
            assert_eq!(h.stats().total_allocs(), AllocCounts::ZERO);
            h.stop_and_join();
        } else {
            stop.store(true, Ordering::Release);
            legacy_jh.unwrap().join().unwrap();
        }
    }

    run_owner_mark_flood(false).await;
    run_owner_mark_flood(true).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_amend_ring_retains_32_paused_releases_and_accounts_saturation() {
    // 1. Genuinely pause `armd-dispatch` via `pause_hub(&sup)` for 32 consecutive executor releases
    //    (> old 16-slot table) with distinct tail amendments: all 32 samples and all 32 amendments
    //    accumulate undrained in `diag_tx` / `diag_amend_tx`, and draining preserves every amended
    //    `release_us` in `LockFreeTickStats` with `diag_dropped == 0` and `stats_writer_drops == 0`.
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

    const COUNT: usize = 32;
    let (rel_hub1, hub_jh1) = pause_dispatch_at_hub(&sup, &clock);
    for i in 0..COUNT {
        let delay_ns = 2_000_000u64 + (i as u64) * 100_000;
        handle.stats().post_stats_delay_once_ns.store(delay_ns, Ordering::Release);
        clock.run_schedule(&[0]);
    }
    rel_hub1.send(()).unwrap();
    hub_jh1.join().unwrap();

    let snap = sup.tick_stats();
    assert_eq!(snap.releases_total, (COUNT + 1) as u64);
    assert_eq!(snap.diag_dropped, 0, "32 paused amended releases must not overflow 256-slot diag/amend rings");
    assert_eq!(snap.stats_writer_drops, 0);
    assert!(!snap.stats_snapshot_lapped);
    let samples = sup.tick_samples();
    assert_eq!(samples.len(), COUNT + 1);
    for (i, s) in samples[1..].iter().enumerate() {
        let expected_min_us = 2_000u32 + (i as u32) * 100;
        assert!(
            s.release_us >= expected_min_us,
            "release #{i} (seq={}) lost tail amendment: got {} us, expected >= {expected_min_us} us",
            s.release_seq,
            s.release_us
        );
    }
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

    // 2. Overflow test: block `armd-dispatch` at `hub.latest()` and burst > DIAG_RING_CAPACITY (256)
    //    amended releases so ring saturation is deterministically accounted in `diag_dropped` with 0 heap allocs.
    const OVERFLOW_BURST: usize = DIAG_RING_CAPACITY + 32;
    let (rel_hub2, hub_jh2) = pause_dispatch_at_hub(&sup, &clock);
    for _ in 0..OVERFLOW_BURST {
        handle.stats().post_stats_delay_once_ns.store(1_500_000, Ordering::Release);
        clock.run_schedule(&[0]);
    }
    rel_hub2.send(()).unwrap();
    hub_jh2.join().unwrap();

    let after = sup.tick_stats();
    assert_eq!(after.releases_total, (COUNT + 2 + OVERFLOW_BURST) as u64);
    assert!(
        after.diag_dropped >= 32,
        "overflowing 256-slot diag/amend rings must increment diag_dropped >= 32, got {}",
        after.diag_dropped
    );
    assert_eq!(after.stats_writer_drops, 0);
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
    handle.stop_and_join();
}

#[test]
fn analyze_py_renders_phases_us_max_wait_and_sched_trace_and_sched_trace_sh_works() {
    let dir = tempfile::tempdir().unwrap();
    let manifest = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let analyze_py = manifest.join("scripts/rt_qual/analyze.py");
    let sched_trace_sh = manifest.join("scripts/rt_qual/sched_trace.sh");

    // 1. analyze.py renders phases_us + mid_nvcsw/mid_nivcsw for max_release and holder/command/handoff for max_wait.
    let mut t0 = base_tick_json(20_100, 1_500);
    t0["instance_id"] = serde_json::json!("armd-pm-1");
    t0["boot_id"] = serde_json::json!("boot-uuid-pm-1");
    t0["process_start_unix_ns"] = serde_json::json!(1_700_000_000_000_000_000u64);
    t0["owner_mode"] = serde_json::json!("legacy");
    t0["loop_active"] = serde_json::json!(true);
    t0["stats_snapshot_lapped"] = serde_json::json!(false);
    t0["stats_writer_drops"] = serde_json::json!(0);
    t0["in_flight_release_us"] = serde_json::json!(0);
    t0["release_us"] = serde_json::json!({ "p50": 800, "p99": 2_000, "max": 24_500 });
    t0["releases_started"] = serde_json::json!(100);
    t0["releases_total"] = serde_json::json!(100);
    t0["release_us_max_ever"] = serde_json::json!(24_500);
    t0["releases_over_10ms"] = serde_json::json!(1);
    t0["releases_over_15ms"] = serde_json::json!(1);
    t0["releases_over_20ms"] = serde_json::json!(1);
    t0["wake_late_max_ever"] = serde_json::json!(400);
    t0["skipped_releases"] = serde_json::json!(0);
    t0["diag_dropped"] = serde_json::json!(0);
    t0["wake_lateness_us"] = serde_json::json!({ "p50": 50, "p99": 200, "max": 400 });
    t0["wait_us"] = serde_json::json!({ "p50": 0, "p99": 100, "max": 6_400 });
    t0["max_release"] = serde_json::json!({
        "tick_us": 24_300,
        "release_us": 24_500,
        "wait_us": 50,
        "lock_us": 1_800,
        "post_us": 75,
        "period_us": 20_100,
        "pre_us": 30, "rx_us": 300, "control_us": 400, "tx_us": 500,
        "finish_us": 40, "obs_us": 100, "publish_us": 30,
        "phases_us": {
            "alloc_read": 4,
            "ack_flush": 11,
            "terminal": 17_500,
            "guard_drop": 38,
            "post": 75,
            "publish": 120
        },
        "lock_cpu_us": 1_200, "lock_vcsw": 1, "lock_ivcsw": 3,
        "mid_nvcsw": 1, "mid_nivcsw": 3,
        "lock_majflt": 0, "lock_minflt": 0, "lock_alloc_calls": 0,
        "waited_for": null, "longest_hold": null,
        "ticks_ago": 5
    });
    t0["max_wait"] = serde_json::json!({
        "tick_us": 7_800,
        "release_us": 7_900,
        "wait_us": 6_400,
        "lock_us": 1_100,
        "post_us": 40,
        "period_us": 20_050,
        "pre_us": 20, "rx_us": 200, "control_us": 300, "tx_us": 300,
        "finish_us": 30, "obs_us": 80, "publish_us": 20,
        "phases_us": {
            "alloc_read": 2, "ack_flush": 3, "terminal": 4,
            "guard_drop": 5, "post": 40, "publish": 20
        },
        "lock_cpu_us": 900, "lock_vcsw": 0, "lock_ivcsw": 0,
        "mid_nvcsw": 0, "mid_nivcsw": 0,
        "lock_majflt": 0, "lock_minflt": 0, "lock_alloc_calls": 0,
        "waited_for": {
            "kind": "write",
            "location": "src/supervisor.rs:1234",
            "command": "/api/v1/motion/jog",
            "action_id": 99,
            "hold_us": 6_100,
            "acquire_us": 5,
            "acquired_before_wait_us": 200,
            "released_before_lock_us": 280
        },
        "handoff_us": 280,
        "longest_hold": null,
        "ticks_ago": 12
    });
    let mut t1 = t0.clone();
    t1["since_boot_ticks"] = serde_json::json!(200);
    t1["releases_started"] = serde_json::json!(200);
    t1["releases_total"] = serde_json::json!(200);
    let load_path = dir.path().join("pm_load.jsonl");
    let lines = format!(
        "{}\n{}\n{}\n{}\n",
        serde_json::json!({ "type": "meta", "run_id": "pm-test", "enabled_loads": { "obs_poll": true } }),
        serde_json::json!({ "type": "sample", "run_id": "pm-test", "phase": "baseline", "elapsed_s": 0.0, "tick": t0, "counters": { "obs_ok": 1 } }),
        serde_json::json!({ "type": "sample", "run_id": "pm-test", "phase": "final", "elapsed_s": 2.0, "tick": t1, "counters": { "obs_ok": 10 }, "safety_state": "Idle" }),
        serde_json::json!({ "type": "summary", "run_id": "pm-test", "stop_reason": "completed", "fault": null, "safety_state": "Idle", "terminal_safety_verified": true, "counters": { "obs_ok": 10 } }),
    );
    std::fs::write(&load_path, lines).unwrap();

    // 2. Synthetic ftrace sched_switch trace (both SG2002 5.10 no-TGID and 6.x TGID formats).
    let trace_path = dir.path().join("sched_trace.txt");
    std::fs::write(
        &trace_path,
        concat!(
            "# tracer: nop\n",
            "#\n",
            "    armd-control-4200  [000] d...  100.001000: sched_switch: prev_comm=armd-control prev_pid=4200 prev_prio=20 prev_state=R ==> next_comm=irq/42-spi0 next_pid=115 next_prio=49\n",
            "     irq/42-spi0-115   [000] d...  100.005250: sched_switch: prev_comm=irq/42-spi0 prev_pid=115 prev_prio=49 prev_state=S ==> next_comm=armd-control next_pid=4200 next_prio=20\n",
            "    armd-control-4200  [000] d...  100.010000: sched_switch: prev_comm=armd-control prev_pid=4200 prev_prio=20 prev_state=S ==> next_comm=swapper/0 next_pid=0 next_prio=120\n",
            "       swapper/0-0     [000] d...  100.011500: sched_switch: prev_comm=swapper/0 prev_pid=0 prev_prio=120 prev_state=R ==> next_comm=armd-control next_pid=4200 next_prio=20\n",
            "    armd-control-4200  ( 4100) [000] d..1. 100.020000: sched_switch: prev_comm=armd-control prev_pid=4200 prev_prio=20 prev_state=S ==> next_comm=kworker/0:1H next_pid=88 next_prio=100\n",
            "    kworker/0:1H-88    (   88) [000] d...  100.025000: sched_wakeup: comm=armd-control pid=4200 prio=20 target_cpu=000\n",
            "    kworker/0:1H-88    (   88) [000] d..1. 100.032750: sched_switch: prev_comm=kworker/0:1H prev_pid=88 prev_prio=100 prev_state=I ==> next_comm=armd-control next_pid=4200 next_prio=20\n",
        ),
    )
    .unwrap();

    // Combined mode: --load + --sched-trace + --control-tid.
    let combined = Command::new("python3")
        .arg(&analyze_py)
        .arg("--load")
        .arg(&load_path)
        .arg("--sched-trace")
        .arg(&trace_path)
        .arg("--control-tid")
        .arg("4200")
        .output()
        .expect("run analyze.py combined");
    assert!(
        combined.status.success(),
        "analyze.py combined failed: {}",
        String::from_utf8_lossy(&combined.stderr)
    );
    let rep = String::from_utf8(combined.stdout).unwrap();
    assert!(rep.contains("### Release Phase Marks (`max_release`)"), "{rep}");
    assert!(rep.contains("| 4 | 11 | 17500 | 38 | 75 | 120 | 1/3 |"), "{rep}");
    assert!(rep.contains("### Worst Lock Wait Breakdown (`max_wait`)"), "{rep}");
    assert!(rep.contains("`write@src/supervisor.rs:1234` | `/api/v1/motion/jog` | 6.10 | 280 |"), "{rep}");
    assert!(rep.contains("## 7. Scheduler Switch-Outs (`sched_trace`)"), "{rep}");
    assert!(rep.contains("**Over threshold**: `2`"), "{rep}");
    assert!(rep.contains("| 1 | `100.020000` | `100.032750` | **12.750** | `S` | `kworker/0:1H` | 88 | 100 |"), "{rep}");
    assert!(rep.contains("| 2 | `100.001000` | `100.005250` | **4.250** | `R` | `irq/42-spi0` | 115 | 49 |"), "{rep}");
    assert!(!rep.contains("swapper/0"), "1.5 ms switch-out must be filtered out:\n{rep}");

    // Standalone mode: --sched-trace without --load.
    let standalone = Command::new("python3")
        .arg(&analyze_py)
        .arg("--sched-trace")
        .arg(&trace_path)
        .arg("--control-tid")
        .arg("4200")
        .output()
        .expect("run analyze.py standalone");
    assert!(standalone.status.success());
    let srep = String::from_utf8(standalone.stdout).unwrap();
    assert!(srep.contains("kworker/0:1H"), "{srep}");
    assert!(srep.contains("irq/42-spi0"), "{srep}");
    assert!(!srep.contains("swapper/0"), "{srep}");

    // 3. sched_trace.sh absent ftrace -> exits 2 with clear message.
    let absent = Command::new("sh")
        .arg(&sched_trace_sh)
        .arg("--trace-dir")
        .arg(dir.path().join("no_such_tracefs"))
        .arg("--duration")
        .arg("1")
        .arg("--output")
        .arg(dir.path().join("unused.txt"))
        .output()
        .expect("run sched_trace.sh absent");
    assert_eq!(absent.status.code(), Some(2), "expected exit 2 when ftrace absent");
    let absent_err = String::from_utf8_lossy(&absent.stderr);
    assert!(absent_err.contains("ftrace unavailable"), "{absent_err}");

    // 4. sched_trace.sh against a fake tracefs directory restores tracing_on=0 & event enables on exit.
    let fake_trace = dir.path().join("fake_tracefs");
    std::fs::create_dir_all(fake_trace.join("events/sched/sched_switch")).unwrap();
    std::fs::create_dir_all(fake_trace.join("events/sched/sched_wakeup")).unwrap();
    std::fs::write(fake_trace.join("tracing_on"), "0\n").unwrap();
    std::fs::write(fake_trace.join("current_tracer"), "function\n").unwrap();
    std::fs::write(fake_trace.join("buffer_size_kb"), "1408\n").unwrap();
    std::fs::write(fake_trace.join("trace"), "# tracer: nop\n").unwrap();
    std::fs::write(fake_trace.join("events/sched/sched_switch/enable"), "0\n").unwrap();
    std::fs::write(fake_trace.join("events/sched/sched_wakeup/enable"), "0\n").unwrap();
    let cap_out = dir.path().join("captured.txt");
    let ok = Command::new("sh")
        .arg(&sched_trace_sh)
        .arg("--trace-dir")
        .arg(&fake_trace)
        .arg("--duration")
        .arg("1")
        .arg("--buffer-size-kb")
        .arg("2048")
        .arg("--output")
        .arg(&cap_out)
        .output()
        .expect("run sched_trace.sh fake tracefs");
    assert!(
        ok.status.success(),
        "sched_trace.sh failed: {}",
        String::from_utf8_lossy(&ok.stderr)
    );
    assert_eq!(std::fs::read_to_string(fake_trace.join("tracing_on")).unwrap().trim(), "0");
    assert_eq!(std::fs::read_to_string(fake_trace.join("current_tracer")).unwrap().trim(), "nop");
    assert_eq!(std::fs::read_to_string(fake_trace.join("buffer_size_kb")).unwrap().trim(), "2048");
    assert_eq!(std::fs::read_to_string(fake_trace.join("events/sched/sched_switch/enable")).unwrap().trim(), "0");
    assert_eq!(std::fs::read_to_string(fake_trace.join("events/sched/sched_wakeup/enable")).unwrap().trim(), "0");
    assert!(cap_out.exists());
}

/// Fix 2 (PUB-STALL): verify overrun-only (> 15 ms) `post_phases_us` and `post_cpu_us` across
/// step return → ring publication → completion seal on BOTH control owners (`legacy` and `executor`),
/// with zero breakdown emitted on normal (< 15 ms) releases and zero RT heap allocations.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pub_stall_overrun_only_post_phases_and_cpu_both_owners() {
    for use_executor in [false, true] {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = LatenessClock::new();
        let stop = Arc::new(AtomicBool::new(false));
        let mut exec_handle = None;
        let mut legacy_jh = None;

        let stats_ref: Arc<ExecutorStats> = if use_executor {
            let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(50));
            cfg.alloc_timing = true;
            let h = sup
                .start_executor_with_hooks(
                    cfg,
                    PersistTestHooks {
                        clock: Some(clock.clone()),
                        ..Default::default()
                    },
                )
                .await
                .unwrap();
            let s = Arc::clone(h.stats());
            exec_handle = Some(h);
            s
        } else {
            let loop_stats = Arc::new(ExecutorStats::default());
            sup.attach_legacy_loop_stats(Arc::clone(&loop_stats));
            let sup_t = Arc::clone(&sup);
            let clock_t = clock.clone();
            let stop_t = Arc::clone(&stop);
            let stats_t = Arc::clone(&loop_stats);
            let rt = tokio::runtime::Handle::current();
            legacy_jh = Some(thread::spawn(move || {
                run_periodic_with_clock(
                    Duration::from_millis(50),
                    &stop_t,
                    &stats_t,
                    Some(clock_t.as_ref()),
                    |dt| {
                        rt.block_on(sup_t.control_tick(dt));
                    },
                );
            }));
            loop_stats
        };

        // 1. Normal (< 15 ms) release: `post_phases_us` and `post_cpu_us` MUST be None / omitted.
        clock.run_schedule(&[0]);
        let normal = sup.tick_stats();
        assert_eq!(normal.releases_total, 1, "exec={use_executor}");
        let mr_norm = normal.max_release.expect("normal max_release");
        assert!(
            mr_norm.sample.post_phases_us.is_none(),
            "non-overrun release must omit post_phases_us (exec={use_executor}): {mr_norm:?}"
        );
        assert!(
            mr_norm.sample.post_cpu_us.is_none(),
            "non-overrun release must omit post_cpu_us (exec={use_executor}): {mr_norm:?}"
        );
        let norm_json = serde_json::to_value(&normal).unwrap();
        assert!(
            norm_json["max_release"].get("post_phases_us").is_none(),
            "non-overrun JSON must omit post_phases_us: {norm_json}"
        );
        assert!(
            norm_json["max_release"].get("post_cpu_us").is_none(),
            "non-overrun JSON must omit post_cpu_us: {norm_json}"
        );

        // 2. Synthetic overrun (> 15 ms): inject a 12 ms post-stats stall + 6 ms pre-seal stall
        // (total >= 18 ms > 15 ms) so both step_to_ring/ring_to_seal spans are exercised on both owners.
        stats_ref
            .post_stats_delay_once_ns
            .store(12_000_000, Ordering::Release);
        stats_ref
            .pre_seal_delay_once_ns
            .store(6_000_000, Ordering::Release);
        clock.run_schedule(&[0]);

        let overrun = sup.tick_stats();
        assert_eq!(overrun.releases_total, 2, "exec={use_executor}");
        assert!(
            overrun.releases_over_15ms >= 1,
            "synthetic overrun must cross 15 ms threshold (exec={use_executor}): {overrun:?}"
        );
        let mr = overrun.max_release.expect("overrun max_release");
        let pp = mr.sample.post_phases_us.expect("overrun must populate post_phases_us");
        let cpu = mr.sample.post_cpu_us.expect("overrun must populate post_cpu_us");

        if use_executor {
            // In executor, both post_stats_delay_once_ns (12 ms) and pre_seal_delay_once_ns (6 ms)
            // fall between diag_tx.push+hub.wake and commit_release_outcome_with_clock (`ring_to_seal_us`).
            assert!(
                pp.ring_to_seal_us >= 17_000,
                "executor overrun must attribute 12+6 ms stall to ring_to_seal_us: {pp:?}"
            );
        } else {
            // In legacy, post_stats_delay_once_ns (12 ms) falls in `step_to_ring_us` and
            // pre_seal_delay_once_ns (6 ms) falls in `ring_to_seal_us`.
            assert!(
                pp.step_to_ring_us >= 11_000,
                "legacy overrun must attribute 12 ms pre-publish stall to step_to_ring_us: {pp:?}"
            );
            assert!(
                pp.ring_to_seal_us >= 5_000,
                "legacy overrun must attribute 6 ms pre-seal stall to ring_to_seal_us: {pp:?}"
            );
        }
        // Virtual-clock sleep burns almost no CPU; post_cpu_us must remain bounded and present.
        assert!(
            cpu < 5_000,
            "synthetic sleep overrun should report low thread CPU time (exec={use_executor}): cpu={cpu}"
        );

        let ov_json = serde_json::to_value(&overrun).unwrap();
        let pp_json = &ov_json["max_release"]["post_phases_us"];
        assert!(pp_json["step_to_ring_us"].is_u64(), "{ov_json}");
        assert!(pp_json["ring_publish_us"].is_u64(), "{ov_json}");
        assert!(pp_json["ring_to_seal_us"].is_u64(), "{ov_json}");
        assert!(pp_json["seal_us"].is_u64(), "{ov_json}");
        assert!(ov_json["max_release"]["post_cpu_us"].is_u64(), "{ov_json}");

        if let Some(h) = exec_handle {
            assert_eq!(
                h.stats().total_allocs(),
                AllocCounts::ZERO,
                "executor PUB-STALL overrun diagnostics must remain strictly 0-alloc"
            );
            h.stop_and_join();
        } else {
            stop.store(true, Ordering::Release);
            clock.wake();
            legacy_jh.unwrap().join().unwrap();
        }
    }
}
