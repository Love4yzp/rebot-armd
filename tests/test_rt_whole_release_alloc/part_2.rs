
#[test]
fn a8_blocked_zero_check_store_offset_serialization_zero_alloc() {
    for capacity_available in [false, true] {
        thread::spawn(move || {
            let dir = tempfile::tempdir().unwrap();
            let mut inner = armd::SupervisorInner::new(ArmConfig::rebot_dm());
            inner.lease_enabled = false;
            inner.gripper_calib_path = Some(dir.path().join("calib.json"));
            inner.defer_zero_check_persist = true;
            inner.persist_capacity_available = capacity_available;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            armd::SupervisorInner::enable_torque(admitted).unwrap();
            let epoch = inner.safety.epoch_id();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            let (id, _) = armd::SupervisorInner::start_gripper_zero_check(
                admitted,
                &serde_json::json!({"threshold_rad": 0.10, "store_offset": true}),
                epoch,
            )
            .unwrap();
            alloc::time_this_thread();
            let before = alloc::snapshot_counts();
            inner.finish_action(id, "done", None, None, None, None, None);
            let delta = alloc::snapshot_counts().delta_since(before);
            assert_eq!(
                delta,
                AllocCounts::ZERO,
                "zero_check(store_offset=true, capacity={capacity_available}) allocated on RT: {delta:?}"
            );
            if capacity_available {
                assert!(inner.pending_zero_check_persist.is_some());
                assert_eq!(inner.zero_check_persisting, Some(id));
            } else {
                assert!(inner.pending_zero_check_persist.is_none());
                assert_eq!(
                    inner.last_action.as_ref().and_then(|a| a.code.as_deref()),
                    Some("PERSIST_FAILED")
                );
            }
        })
        .join()
        .unwrap();
    }
}

#[test]
fn phase_marks_csw_mark_and_staged_publish_zero_alloc() {
    use armd::diagnostics::tick::{
        mid_csw_delta, stash_periodic_sample_with_post_end, take_periodic_sample_with_post_end,
        us, CswMark, Holder, LockFreeTickStats, ReleasePhasesUs, ThreadUsage, TickSample,
        UsageMark, WakeLatenessGuard,
    };

    let (delta, snap) = thread::spawn(|| {
        let lf = LockFreeTickStats::new();
        let loc = std::panic::Location::caller();
        alloc::time_this_thread();

        // Warm up TLS slots once before measuring.
        {
            let _g = WakeLatenessGuard::enter_periodic(100, true);
            stash_periodic_sample_with_post_end(TickSample::default(), Instant::now());
            let _ = take_periodic_sample_with_post_end();
        }
        let _ = CswMark::now();
        let _ = UsageMark::now();
        let _ = alloc::take();

        let before = alloc::snapshot_counts();
        for i in 0..200u32 {
            let _g = WakeLatenessGuard::enter_periodic(u64::from(i) * 1_000, true);
            let started = Instant::now();
            let usage_start = UsageMark::now();
            let locked = Instant::now();
            let usage_locked = UsageMark::now();
            let mid_csw_start = CswMark::now();
            let lock_end = Instant::now();
            let _allocs = alloc::take();
            let after_alloc_read = Instant::now();
            let after_ack_flush = Instant::now();
            let after_terminal = Instant::now();
            let released = Instant::now();
            let usage_released = UsageMark::now();
            let (mid_nvcsw, mid_nivcsw) = mid_csw_delta(&mid_csw_start, &usage_released);
            let done = Instant::now();
            let holder = Holder {
                kind: "write",
                location: loc,
                command: Some("/api/v1/motion/jog"),
                direction: None,
                action_id: Some(u64::from(i)),
                io_timing: None,
                hold_us: 50,
                acquire_us: 2,
                acquired_before_wait_us: 10,
                released_before_lock_us: 5,
            };
            let sample = TickSample {
                tick_us: us(done.saturating_duration_since(started)),
                release_us: 0,
                wait_us: i,
                lock_us: us(lock_end.saturating_duration_since(locked)),
                post_us: us(done.saturating_duration_since(released)),
                phases_us: ReleasePhasesUs {
                    alloc_read: us(after_alloc_read.saturating_duration_since(lock_end)),
                    ack_flush: us(after_ack_flush.saturating_duration_since(after_alloc_read)),
                    terminal: us(after_terminal.saturating_duration_since(after_ack_flush)),
                    guard_drop: us(released.saturating_duration_since(after_terminal)),
                    post: us(done.saturating_duration_since(released)),
                    publish: 0,
                },
                usage: ThreadUsage {
                    mid_nvcsw,
                    mid_nivcsw,
                    ..armd::diagnostics::tick::thread_usage(&usage_start, &usage_locked, &usage_released)
                },
                waited_for: Some(holder),
                longest_hold: Some(holder),
                ..Default::default()
            };
            stash_periodic_sample_with_post_end(sample, done);
            let (stashed, post_end) = take_periodic_sample_with_post_end().expect("stashed sample");
            let seq = lf
                .record_staged_with_publish(&stashed, || {
                    let now = Instant::now();
                    (
                        us(now.saturating_duration_since(started)),
                        us(now.saturating_duration_since(post_end)),
                    )
                })
                .expect("record_staged_with_publish");
            lf.amend_slot_release_and_publish_us(seq, 1, 1);
            lf.amend_slot_post_overrun(
                seq,
                16_000,
                200,
                armd::diagnostics::tick::PostOverrunPhasesUs {
                    step_to_ring_us: 100,
                    ring_publish_us: 50,
                    ring_to_seal_us: 30,
                    seal_us: 20,
                    ..Default::default()
                },
                40,
            );
        }
        let delta = alloc::snapshot_counts().delta_since(before);
        (delta, lf.snapshot())
    })
    .join()
    .unwrap();

    assert_eq!(
        delta,
        AllocCounts::ZERO,
        "phase marks + CswMark + record_staged_with_publish must allocate 0 bytes: {delta:?}"
    );
    let mw = snap.max_wait.expect("max_wait");
    assert_eq!(mw.sample.wait_us, 199);
    assert_eq!(mw.handoff_us, Some(5));
    assert!(snap.max_release.unwrap().sample.phases_us.publish >= 1);
}

#[test]
fn terminal_capture_action_completion_dwell_saturation_and_positive_control_zero_alloc() {
    use std::sync::atomic::AtomicUsize;

    // 1) Legacy control release (`control_tick`, `keep = false`): verify zero allocations on
    //    action completion, 50 dwell ticks (0 captures per tick), ring saturation (counted &
    //    marked, no dwell retry), and positive control proving `alloc::take()` covers capture.
    let (legacy_clean, legacy_dwell, legacy_sat, legacy_pos_sample_calls, legacy_pos_mono) =
        thread::spawn(|| {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            rt.block_on(async {
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
                sup.set_lease_enabled(false).await;
                sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
                sup.inner().write().await.prewarm_observation_slots();
                // Warm up all 3 triple-buffer slots + TLS stats before opting in.
                for _ in 0..4 {
                    sup.control_tick(0.02).await;
                }

                alloc::time_this_thread();
                let _ = alloc::take();

                // (a) Real in-tick trajectory completion on legacy control release:
                //     `tick_control_inner` -> `finish_action` -> `capture_edge_terminals`
                //     (`capture_from` + SPSC push) all execute strictly inside the measured window.
                sup.inner().write().await.test_start_zero_heap_jog_rt(0.02, 0.04);
                let b_complete = alloc::snapshot_counts();
                for _ in 0..40 {
                    sup.control_tick(0.02).await;
                    if sup.test_terminal_capture_stats().captured >= 1 {
                        break;
                    }
                }
                let d_complete = alloc::snapshot_counts().delta_since(b_complete);
                let s_complete = sup.tick_samples().last().copied().unwrap();
                assert_eq!(s_complete.usage.lock_alloc_calls, 0, "completion lock_alloc_calls must be 0");
                let st_complete = sup.test_terminal_capture_stats();
                assert_eq!((st_complete.captured, st_complete.saturated, st_complete.ever_saturated), (1, 0, false));

                // (b) 50 dwell ticks after terminal action: 0 additional captures, 0 heap ops.
                let b_dwell = alloc::snapshot_counts();
                for _ in 0..50 {
                    sup.control_tick(0.02).await;
                }
                let d_dwell = alloc::snapshot_counts().delta_since(b_dwell);
                let s_dwell = sup.tick_samples().last().copied().unwrap();
                assert_eq!(s_dwell.usage.lock_alloc_calls, 0, "dwell lock_alloc_calls must be 0");
                let st_dwell = sup.test_terminal_capture_stats();
                assert_eq!(st_dwell.captured, 1, "dwell must perform 0 captures per tick");
                assert_eq!(st_dwell.saturated, 0);

                // (c) Ring saturation: pause drain, cap ring at 4, complete 8 more real in-tick
                //     jogs -> 4 captured, 5 saturated, ever_saturated=true, 0 heap ops, and
                //     20 dwell ticks do not retry.
                sup.test_set_terminal_capture_drain_paused(true);
                sup.test_set_terminal_capture_push_cap(4);
                let mut d_sat = AllocCounts::ZERO;
                for k in 0..8 {
                    let delta = if k % 2 == 0 { -0.02 } else { 0.02 };
                    sup.inner().write().await.test_start_zero_heap_jog_rt(delta, 0.04);
                    let target_total = 1 + (k + 1) as u64;
                    for _ in 0..40 {
                        let before_tick = alloc::snapshot_counts();
                        sup.control_tick(0.02).await;
                        let delta_tick = alloc::snapshot_counts().delta_since(before_tick);
                        d_sat.alloc += delta_tick.alloc;
                        d_sat.alloc_zeroed += delta_tick.alloc_zeroed;
                        d_sat.realloc += delta_tick.realloc;
                        d_sat.dealloc += delta_tick.dealloc;
                        assert_eq!(
                            sup.tick_samples().last().copied().unwrap().usage.lock_alloc_calls,
                            0,
                            "saturated completion release lock_alloc_calls must be 0"
                        );
                        let st = sup.test_terminal_capture_stats();
                        if st.captured + st.saturated >= target_total {
                            break;
                        }
                    }
                }
                let b_sat_dwell = alloc::snapshot_counts();
                for _ in 0..20 {
                    sup.control_tick(0.02).await;
                }
                let d_sat_dwell = alloc::snapshot_counts().delta_since(b_sat_dwell);
                d_sat.alloc += d_sat_dwell.alloc;
                d_sat.alloc_zeroed += d_sat_dwell.alloc_zeroed;
                d_sat.realloc += d_sat_dwell.realloc;
                d_sat.dealloc += d_sat_dwell.dealloc;
                let st_sat = sup.test_terminal_capture_stats();
                assert_eq!(st_sat.captured, 4, "cap=4 (1 already queued + 3 more)");
                assert_eq!(st_sat.saturated, 5, "5 saturated edges must be counted exactly once each");
                assert!(st_sat.ever_saturated, "ever_saturated must latch true");
                let s_sat = sup.tick_samples().last().copied().unwrap();
                assert_eq!(s_sat.usage.lock_alloc_calls, 0, "saturated release lock_alloc_calls must be 0");

                // (d) Positive control: inject a heap allocation strictly inside capture_edge_terminals
                //     and verify BOTH `lock_alloc_calls` (moved `alloc::take()`) AND monotonic counts fail.
                let fired = Arc::new(AtomicUsize::new(0));
                let fired_c = Arc::clone(&fired);
                sup.inner().write().await.terminal_capture_test_hook = Some(Arc::new(move |_, entering| {
                    if entering && fired_c.fetch_add(1, Ordering::AcqRel) == 0 {
                        let b = Box::new([0xA5u8; 128]);
                        std::hint::black_box(&b);
                        drop(b);
                    }
                }));
                let b_pos = alloc::snapshot_counts();
                sup.control_tick(0.02).await;
                let d_pos = alloc::snapshot_counts().delta_since(b_pos);
                let s_pos = sup.tick_samples().last().copied().unwrap();
                sup.inner().write().await.terminal_capture_test_hook = None;
                (d_complete, d_dwell, d_sat, s_pos.usage.lock_alloc_calls, d_pos)
            })
        })
        .join()
        .unwrap();

    assert_eq!(legacy_clean, AllocCounts::ZERO, "legacy terminal completion must allocate 0 bytes");
    assert_eq!(legacy_dwell, AllocCounts::ZERO, "legacy dwell must allocate 0 bytes");
    assert_eq!(legacy_sat, AllocCounts::ZERO, "legacy saturated ring must allocate 0 bytes");
    assert!(
        legacy_pos_sample_calls >= 2,
        "positive control: injected alloc in capture MUST be caught by TickSample.usage.lock_alloc_calls (got {legacy_pos_sample_calls})"
    );
    assert!(
        legacy_pos_mono.alloc >= 1 && legacy_pos_mono.dealloc >= 1,
        "positive control: injected alloc in capture MUST be caught by monotonic AllocCounts (got {legacy_pos_mono:?})"
    );

    // 2) RT Executor (`start_executor_with_hooks`): action completion, dwell (0 captures/tick),
    //    ring saturation, and positive control on `armd-control`.
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    rt.block_on(async {
        let clock = ScriptedClock::new();
        let (drv, _) = WakeDriver::new(7, Duration::from_millis(14), Some(clock.clone()));
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        sup.test_set_terminal_capture_drain_paused(true);
        sup.test_set_terminal_capture_push_cap(2);
        sup.register_ws_connection(1).await.unwrap();

        let hook_arm = Arc::new(AtomicBool::new(false));
        let hook_arm_c = Arc::clone(&hook_arm);
        sup.inner().write().await.terminal_capture_test_hook = Some(Arc::new(move |_, entering| {
            if entering && hook_arm_c.swap(false, Ordering::AcqRel) {
                let b = Box::new(0x55AA_u64);
                std::hint::black_box(&b);
                drop(b);
            }
        }));

        // Capture motion config snapshot before starting executor.
        let motion_cfg = {
            let inner = sup.inner().read().await;
            Arc::new(armd::rt_core::requests::motion::MotionConfigSnapshot::from_supervisor(&inner))
        };

        let hooks = PersistTestHooks {
            clock: Some(clock.clone()),
            ..Default::default()
        };
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig {
                    alloc_timing: true,
                    ..ExecutorConfig::for_tests(Duration::from_millis(10))
                },
                hooks,
            )
            .await
            .unwrap();
        let period_ns = 10_000_000u64;
        clock.run_steps(period_ns, 3);
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

        // Enable torque (sub-release wake) then run 4 short jogs -> 2 captured, 2 saturated.
        let auth0 = Authority {
            lease_generation: 0,
            epoch: sup.capture_admission_stamp().estop_epoch,
            stop_generation: 0,
            config_revision: 0,
            parent_generation: 0,
        };
        let _tok = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                1,
                auth0,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        clock.run_steps(period_ns, 4);

        let mut client_seq = 10u64;
        for k in 0..4u64 {
            let snap = sup.hub().latest().unwrap();
            let from = snap.rt.commanded_positions.clone();
            let v0 = vec![0.0f32; from.len()];
            let mut to = from.clone();
            to[0] += if k % 2 == 0 { 0.02 } else { -0.02 };
            let msnap = armd::rt_core::requests::motion::MotionPlanSnapshot {
                config: Arc::clone(&motion_cfg),
                commanded_positions: from.clone(),
                commanded_velocities: v0.clone(),
                measured_positions: from,
                measured_velocities: v0,
                torque_hold: None,
                power_hold: None,
                static_restricted: false,
                holding_after_clear: false,
                mit_active: false,
                has_active_trajectory: false,
                authority: armd::rt_core::requests::motion::PlanAuthority {
                    boot: snap.rt.boot_id,
                    epoch: snap.obs.epoch_id,
                    lease_generation: 0,
                    stop_generation: snap.rt.stop_generation,
                    deadline: clock.now() + Duration::from_secs(5),
                },
                workspace_revision: snap.rt.workspace_revision,
                motion_config_revision: snap.rt.motion_config_revision,
            };
            let jog_slot = armd::rt_core::requests::motion::prepare_motion(
                &msnap,
                &armd::rt_core::requests::motion::MotionRequest::jog(to, Some(0.05), None),
            )
            .unwrap()
            .slot;
            client_seq += 1;
            let auth = Authority {
                lease_generation: 0,
                epoch: snap.obs.epoch_id,
                stop_generation: snap.rt.stop_generation,
                config_revision: 0,
                parent_generation: 0,
            };
            let req = handle
                .broker()
                .lock()
                .unwrap()
                .submit(
                    ClientId(1),
                    client_seq,
                    auth,
                    clock.now() + Duration::from_secs(5),
                    Submit::Install(&move |s: &mut PlanSlot| {
                        armd::rt_core::requests::motion::stage_jog(s, &jog_slot);
                    }),
                )
                .unwrap();
            // Advance until this jog reaches a terminal state (bounded).
            let mut finished = false;
            for _ in 0..80 {
                clock.run_steps(period_ns, 1);
                let _ = drain_broker(&handle);
                if let Some(s) = sup.hub().latest() {
                    if s.obs
                        .action
                        .as_ref()
                        .is_some_and(|a| a.id > k && !a.is_running())
                    {
                        finished = true;
                        break;
                    }
                }
            }
            assert!(finished, "jog {k} ({req:?}) did not reach terminal state");
        }

        let stats_after_moves = sup.test_terminal_capture_stats();
        assert_eq!(stats_after_moves.captured, 2, "push_cap=2: {stats_after_moves:?}");
        assert_eq!(stats_after_moves.saturated, 2, "2 actions must saturate: {stats_after_moves:?}");
        assert!(stats_after_moves.ever_saturated);
        assert_eq!(
            handle.stats().total_allocs(),
            AllocCounts::ZERO,
            "RT executor action completion + saturation must perform 0 heap ops"
        );

        // 20 dwell releases: 0 additional captures, 0 additional saturates, 0 heap ops.
        clock.run_steps(period_ns, 20);
        let stats_after_dwell = sup.test_terminal_capture_stats();
        assert_eq!(stats_after_dwell.captured, stats_after_moves.captured);
        assert_eq!(stats_after_dwell.saturated, stats_after_moves.saturated);
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

        // Positive control on RT executor: arm the capture hook allocation -> total_allocs() > 0.
        hook_arm.store(true, Ordering::Release);
        clock.run_steps(period_ns, 1);
        let pos_allocs = handle.stats().total_allocs();
        assert!(
            pos_allocs.alloc >= 1 && pos_allocs.dealloc >= 1,
            "positive control: injected capture alloc on RT executor must be caught: {pos_allocs:?}"
        );

        handle.stop_and_join();
    });
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn cf1_calibration_and_software_zero_executor_zero_rt_alloc() {
    use armd::calibration::{CalibrationDeps, ExecutorCalibAuth};
    use armd::model::HolderLabel;
    use armd::motor_zero::{self, MotorZeroRequest};
    use armd::rt_core::requests::config::capture_config_admission;

    let dir = tempfile::tempdir().unwrap();
    let calib_path = dir.path().join("calibration.json");
    let setup_path = dir.path().join("grasp_setup.json");

    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let lease_conn = "alloc-cf1-conn".to_string();
    let (lease_gen, epoch) = {
        let mut inner = sup.inner().write().await;
        inner.measured_positions = vec![0.0, 0.25, -0.25, 0.0, 0.0, 0.0, 0.0];
        inner.commanded_positions = inner.measured_positions.clone();
        inner.target_positions = inner.measured_positions.clone();
        // Seed populated tracking history WITH occupied spares so executor handoff
        // (`normalize_spares_off_thread`) normalizes colliding spares while preserving active
        // history, and the first RT tick + software-zero activation execute 0 allocs / 0 frees.
        inner.tracking.record_issued(vec![0.1; 7], vec![0.01; 7]);
        inner.tracking.invalidate(); // moves vectors into spare_issued_*
        inner.tracking.record_issued(vec![0.2; 7], vec![0.02; 7]);
        inner.tracking.last_nominal = Some((vec![0.2; 7], vec![0.0; 7]));
        let g = inner.acquire_lease(&lease_conn).unwrap();
        (g, inner.safety.epoch_id())
    };
    let handle = sup
        .start_executor(alloc_cfg(Duration::from_millis(2)))
        .await
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    while sup.hub().latest().is_none() {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

    let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let cal_deps = CalibrationDeps::new(calib_path, Some(setup_path), det_up);

    // Software joint zero + joint-zero restore on Executor MUST perform 0 RT allocs/frees.
    let auth_zero = ExecutorCalibAuth {
        admission: capture_config_admission(&sup, 1, lease_gen, Some(epoch)),
        lease_holder: Some((HolderLabel::new(&lease_conn), lease_gen)),
        operator_grant: armd::auth::OperatorGrant::unenforced(),
        auth_check: Arc::new(|| Ok(())),
        txn_id: None,
    };
    let sw_req = MotorZeroRequest {
        joints: vec![1, 2],
        dry_run: false,
        force: false,
        method: Some("software".into()),
    };
    let sw_out = motor_zero::run_software_executor(&sup, &cal_deps, sw_req, auth_zero)
        .await
        .expect("software zero on executor");
    let backup = sw_out["restore"]["backup"].as_str().unwrap().to_string();

    let auth_restore = ExecutorCalibAuth {
        admission: capture_config_admission(&sup, 1, lease_gen, Some(epoch)),
        lease_holder: Some((HolderLabel::new(&lease_conn), lease_gen)),
        operator_grant: armd::auth::OperatorGrant::unenforced(),
        auth_check: Arc::new(|| Ok(())),
        txn_id: None,
    };
    let _restored = motor_zero::restore_executor(&sup, &cal_deps, backup, auth_restore)
        .await
        .expect("joint-zero restore on executor");

    let counts = handle.stats().total_allocs();
    let lock_attempts = sup.inner().control_thread_attempts();
    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
    assert_eq!(
        counts,
        AllocCounts::ZERO,
        "C-F1 software zero + restore allocated on RT: {counts:?}"
    );
    assert_eq!(lock_attempts, 0, "C-F1 attempted SupervisorLock on RT");

    // Directly verify zero RT alloc/free when TrackingRuntime holds occupied active history,
    // occupied spares, heap-backed SlotBuf depths (len > 16), AND a populated FallbackRamp
    // simultaneously at the moment of software-zero invalidation.
    let mut inner = armd::supervisor::SupervisorInner::new(ArmConfig::rebot_dm());
    inner.tracking.record_issued(vec![0.1; 7], vec![0.01; 7]);
    inner.tracking.invalidate(); // fills spares
    inner.tracking.record_issued_with_ws_depths(
        vec![0.2; 7],
        vec![0.02; 7],
        Some((1, armd::kinematics::SlotBuf::zeros(32))),
        Some((1, armd::kinematics::SlotBuf::zeros(32))),
    );
    inner.tracking.last_nominal = Some((vec![0.2; 7], vec![0.0; 7]));
    inner.tracking.fallback_ramp = Some(armd::tracking::FallbackRamp {
        hold: vec![0.0; 7],
        keepout_only: false,
        limits: Vec::with_capacity(7),
    });
    alloc::time_this_thread();
    let before = alloc::snapshot_counts();
    let retired = inner.tracking.invalidate_retiring_for_test();
    let delta = alloc::snapshot_counts().delta_since(before);
    assert_eq!(
        delta,
        AllocCounts::ZERO,
        "invalidate_retiring allocated/freed on RT with occupied spares + heap depths + fallback_ramp: {delta:?}"
    );
    // Dropping `retired` off-RT frees the displaced buffers (positive control: dealloc > 0).
    let before_drop = alloc::snapshot_counts();
    drop(retired);
    let drop_delta = alloc::snapshot_counts().delta_since(before_drop);
    assert!(
        drop_delta.dealloc >= 6,
        "retired tracking payload must actually own displaced heap buffers for off-RT drop: {drop_delta:?}"
    );
    drop(inner);
}

// ============================================================================
// Primitive 5: Reusable RT Allocation & Lock Gate Suite
// (Success, Rejection, Recovery, Park, and Lock-Boundary Positive Controls)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_gate_success_rejection_recovery_and_park_zero_alloc_zero_lock() {
    use armd::rt_core::rt_gate::RtReleaseGate;
    use armd::rt_core::requests::motion::{
        prepare_motion, stage_jog, stage_park, MotionConfigSnapshot, MotionPlanSnapshot,
        MotionRequest,
    };
    use armd::safety::SafetyState;

    let clock = ScriptedClock::new();
    let (drv, _) = WakeDriver::new(7, Duration::from_millis(4), Some(clock.clone()));
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.register_ws_connection(1).await.unwrap();

    let motion_cfg = {
        let inner = sup.inner().read().await;
        Arc::new(MotionConfigSnapshot::from_supervisor(&inner))
    };

    let estop_req = sup.inner().read().await.requested_estop_count.clone();
    let tail_probe: Arc<Mutex<Option<TailAllocProbe>>> = Arc::new(Mutex::new(None));
    let parked_alloc: Arc<Mutex<Option<ParkedAlloc>>> = Arc::new(Mutex::new(None));

    let period_ns = 10_000_000u64;
    let handle = sup
        .start_executor_with_hooks(
            alloc_cfg(Duration::from_nanos(period_ns)),
            PersistTestHooks {
                clock: Some(clock.clone()),
                inject_release_tail_once: Some(Arc::clone(&tail_probe)),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    let gate = RtReleaseGate::new(&sup, &handle);

    // Warm up initial publication under the gate.
    let (_, warm_delta) = gate.run_phase("warmup_publish", || {
        clock.run_steps(period_ns, 3);
        ((), sup.hub().latest().is_some())
    });
    assert!(warm_delta.releases >= 3);

    let mut client_seq = 1u64;
    let next_auth = || {
        let s = sup.hub().latest().expect("published obs");
        Authority {
            lease_generation: 0,
            epoch: s.obs.epoch_id,
            stop_generation: s.rt.stop_generation,
            config_revision: 0,
            parent_generation: 0,
        }
    };

    // 1. SUCCESS: TorqueOn with real sub-release confirmation wake.
    let (_, en_delta) = gate.run_phase("success_torque_on_subrelease_wake", || {
        let auth = next_auth();
        client_seq += 1;
        let req = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                client_seq,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        let mut completed = false;
        for _ in 0..8 {
            clock.run_steps(period_ns, 1);
            let rs = drain_broker(&handle);
            if rs.iter().any(|r| {
                matches!(r, Reply::Terminal { request, outcome: Outcome::Completed, .. } if *request == req)
            }) {
                completed = true;
                break;
            }
        }
        let enabled = sup
            .hub()
            .latest()
            .is_some_and(|s| s.obs.enable_state == EnableState::Enabled);
        ((), completed && enabled)
    });
    assert!(en_delta.is_clean());

    // 2. SUCCESS: Motion install + execution + terminal completion.
    let (_, jog_delta) = gate.run_phase("success_jog_install_and_complete", || {
        let snap = sup.hub().latest().unwrap();
        let msnap = MotionPlanSnapshot::from_published(&snap, Arc::clone(&motion_cfg)).unwrap();
        let mut to = snap.rt.commanded_positions.clone();
        to[0] += 0.04;
        let prepared = prepare_motion(&msnap, &MotionRequest::jog(to.clone(), Some(0.05), None)).unwrap();
        let auth = next_auth();
        client_seq += 1;
        let req = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                client_seq,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Install(&|s: &mut PlanSlot| stage_jog(s, &prepared.slot)),
            )
            .unwrap();
        let mut completed = false;
        for _ in 0..100 {
            clock.run_steps(period_ns, 1);
            let rs = drain_broker(&handle);
            if rs.iter().any(|r| {
                matches!(r, Reply::Terminal { request, outcome: Outcome::Completed, .. } if *request == req)
            }) {
                completed = true;
                break;
            }
        }
        let reached = sup
            .hub()
            .latest()
            .is_some_and(|s| (s.rt.commanded_positions[0] - to[0]).abs() < 1e-3);
        ((), completed && reached)
    });
    assert!(jog_delta.is_clean());

    // 3. REJECTION: Expired deadline & wrong epoch (zero alloc, zero lock).
    let (_, rej_delta) = gate.run_phase("rejection_expired_deadline_and_wrong_epoch", || {
        let auth = next_auth();
        let expired_dl = clock.now().checked_sub(Duration::from_millis(1)).unwrap_or(clock.now());
        client_seq += 1;
        let r_exp = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                client_seq,
                auth,
                expired_dl,
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        let bad_epoch_auth = Authority {
            epoch: auth.epoch.saturating_add(99),
            ..auth
        };
        client_seq += 1;
        let r_ep = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                client_seq,
                bad_epoch_auth,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        clock.run_steps(period_ns, 4);
        let rs = drain_broker(&handle);
        let saw_expired = rs.iter().any(|r| {
            matches!(r, Reply::Refused { request, code: "DEADLINE_EXPIRED", .. } if *request == r_exp)
        });
        let saw_epoch = rs.iter().any(|r| {
            matches!(r, Reply::Refused { request, code: "EPOCH_MISMATCH", .. } if *request == r_ep)
        });
        ((), saw_expired && saw_epoch)
    });
    assert!(rej_delta.is_clean());

    // 4. PARK: Client InstallPark (moves to rest, settles, disables through TorqueTransition).
    let (_, park_delta) = gate.run_phase("park_install_move_settle_disable", || {
        let snap = sup.hub().latest().unwrap();
        let msnap = MotionPlanSnapshot::from_published(&snap, Arc::clone(&motion_cfg)).unwrap();
        let park_plan = prepare_motion(&msnap, &MotionRequest::park()).unwrap();
        let auth = next_auth();
        client_seq += 1;
        let r_park = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                client_seq,
                auth,
                clock.now() + Duration::from_secs(10),
                Submit::InstallPark(&|s: &mut PlanSlot| stage_park(s, &park_plan.slot)),
            )
            .unwrap();
        let mut park_done = false;
        for _ in 0..320 {
            clock.run_steps(period_ns, 2);
            let rs = drain_broker(&handle);
            if rs.iter().any(|r| {
                matches!(r, Reply::Terminal { request, outcome: Outcome::Completed, .. } if *request == r_park)
            }) {
                park_done = true;
                break;
            }
        }
        let s_after = sup.hub().latest().unwrap();
        let parked_ok =
            park_done && !s_after.obs.is_torqued && s_after.obs.safety_state == SafetyState::Idle;
        ((), parked_ok)
    });
    assert!(park_delta.is_clean());

    // 5. RECOVERY: E-Stop latch (Idle -> EStop) followed by ClearFault recovery (EStop -> Idle).
    let epoch_before_estop = sup.hub().latest().unwrap().obs.epoch_id;
    let (_, estop_delta) = gate.run_phase("recovery_estop_latch", || {
        estop_req.fetch_add(1, Ordering::SeqCst);
        clock.run_steps(period_ns, 3);
        let s = sup.hub().latest().unwrap();
        (
            (),
            s.obs.safety_state == SafetyState::EStop && s.obs.epoch_id > epoch_before_estop,
        )
    });
    assert!(estop_delta.is_clean());

    let (_, clear_delta) = gate
        .run_phase_async("recovery_clear_fault_to_idle", async {
            let clock_pump = Arc::clone(&clock);
            let clear_fut = handle.clear_fault_async();
            tokio::pin!(clear_fut);
            let mut cleared = None;
            for _ in 0..20 {
                let c = Arc::clone(&clock_pump);
                let _ = tokio::task::spawn_blocking(move || c.run_steps(period_ns, 1)).await;
                if let Ok(res) = tokio::time::timeout(Duration::from_millis(5), &mut clear_fut).await
                {
                    cleared = Some(res);
                    break;
                }
            }
            let ok = matches!(cleared, Some(Ok(Ok(_))));
            let back_idle = sup
                .hub()
                .latest()
                .is_some_and(|s| s.obs.safety_state == SafetyState::Idle);
            ((), ok && back_idle)
        })
        .await;
    assert!(clear_delta.is_clean());

    // 6. POSITIVE CONTROL (Allocation): inject one release-tail allocation and confirm the gate catches it.
    let prealloc_free = ParkedAlloc::new_alloc(64);
    let pos_guard = gate.begin_phase("positive_control_injected_alloc");
    *tail_probe.lock().unwrap() = Some(TailAllocProbe::AllocAndFinalFreeLocal {
        local: Some(prealloc_free),
        park: Arc::clone(&parked_alloc),
    });
    clock.run_steps(period_ns, 1);
    let pos_delta = pos_guard.finish();
    assert!(
        !pos_delta.is_clean() && pos_delta.release_allocs.alloc >= 1 && pos_delta.release_allocs.dealloc >= 1,
        "gate positive control must catch injected RT heap allocation/deallocation: {pos_delta:?}"
    );
    drop(parked_alloc.lock().unwrap().take());

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

#[test]
fn rt_gate_marked_release_mode_switch_success_and_rollback_zero_alloc_zero_lock() {
    use std::collections::VecDeque;
    use armd::driver::{gripper_drive_from_profile, DamiaoArmDriver, TxBudget};
    use armd::motor_mode::{
        ControlMode, ModeProgress, ModeSwitch, ModeSwitchPlan, ModeSwitchRecovery,
        ReleaseBudget as ModeSwitchBudget,
    };
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::rt_core::budget::ReleaseBudget;
    use armd::rt_core::rt_gate::measure_marked_release;
    use armd::transport::{CanFrame, CanTransport, DriverClock, MockClock, TransportError};

    /// Exclusively owned, lock-free, pre-allocated CAN transport for marked RT release proofs.
    /// Acquires zero mutexes anywhere (not even test-harness locks) and performs zero allocations
    /// once constructed.
    struct LockFreeCanBus {
        clock: Arc<MockClock>,
        limits: [DamiaoLimits; 7],
        enabled: [bool; 7],
        ctrl_mode: [u32; 7],
        tmax_override: [Option<f32>; 7],
        rx: VecDeque<(CanFrame, Instant)>,
    }

    impl LockFreeCanBus {
        fn new(clock: Arc<MockClock>, limits: [DamiaoLimits; 7], j2_bad_tmax: Option<f32>) -> Self {
            let mut ctrl_mode = [damiao::CTRL_MODE_POS_VEL; 7];
            ctrl_mode[6] = damiao::CTRL_MODE_POS_FORCE;
            let mut tmax_override = [None; 7];
            tmax_override[1] = j2_bad_tmax;
            let mut bus = Self {
                clock,
                limits,
                enabled: [false; 7],
                ctrl_mode,
                tmax_override,
                rx: VecDeque::with_capacity(256),
            };
            bus.push_all_feedback();
            bus
        }

        fn feedback_frame(&self, idx: usize) -> CanFrame {
            let l = &self.limits[idx];
            let p = damiao::float_to_uint(0.0, l.p_min, l.p_max, 16);
            let v = damiao::float_to_uint(0.0, l.v_min, l.v_max, 12);
            let t = damiao::float_to_uint(0.0, l.t_min, l.t_max, 12);
            let state = u8::from(self.enabled[idx]);
            let id = (idx + 1) as u8;
            let data = [
                ((state & 0x0F) << 4) | (id & 0x0F),
                (p >> 8) as u8,
                p as u8,
                (v >> 4) as u8,
                (((v & 0x0F) << 4) | ((t >> 8) & 0x0F)) as u8,
                t as u8,
                30,
                30,
            ];
            CanFrame::new_standard(0x10 + u16::from(id), &data).unwrap()
        }

        fn push_all_feedback(&mut self) {
            let now = self.clock.now();
            for i in 0..7 {
                self.rx.push_back((self.feedback_frame(i), now));
            }
        }
    }

    impl CanTransport for LockFreeCanBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(Arc::clone(&self.clock) as Arc<dyn DriverClock>)
        }
        fn supports_bounded_flush(&self) -> bool {
            true
        }
        fn supports_nonblocking_rt(&self) -> bool {
            true
        }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            self.clock.advance(Duration::from_micros(200));
            let now = self.clock.now();
            if frame.id == 0x7FF && frame.dlc == 8 {
                let mid = u16::from_le_bytes([frame.data[0], frame.data[1]]);
                let idx = usize::from(mid.saturating_sub(1));
                if idx < 7 {
                    let op = frame.data[2];
                    let rid = frame.data[3];
                    if op == damiao::REG_READ {
                        let bytes: [u8; 4] = match rid {
                            damiao::RID_CTRL_MODE => self.ctrl_mode[idx].to_le_bytes(),
                            damiao::RID_TIMEOUT => (if idx < 6 { 2000u32 } else { 0u32 }).to_le_bytes(),
                            damiao::RID_PMAX => self.limits[idx].p_max.to_le_bytes(),
                            damiao::RID_VMAX => self.limits[idx].v_max.to_le_bytes(),
                            damiao::RID_TMAX => (if self.enabled[idx] {
                                self.tmax_override[idx].unwrap_or(self.limits[idx].t_max)
                            } else {
                                self.limits[idx].t_max
                            })
                            .to_le_bytes(),
                            _ => 0u32.to_le_bytes(),
                        };
                        let data = [
                            frame.data[0],
                            frame.data[1],
                            damiao::REG_READ,
                            rid,
                            bytes[0],
                            bytes[1],
                            bytes[2],
                            bytes[3],
                        ];
                        self.rx
                            .push_back((CanFrame::new_standard(0x10 + mid, &data).unwrap(), now));
                    } else if op == damiao::REG_WRITE && rid == damiao::RID_CTRL_MODE {
                        let val = u32::from_le_bytes([
                            frame.data[4],
                            frame.data[5],
                            frame.data[6],
                            frame.data[7],
                        ]);
                        self.ctrl_mode[idx] = val;
                        self.rx.push_back((
                            CanFrame::new_standard(0x10 + mid, &frame.data[..8]).unwrap(),
                            now,
                        ));
                    } else if op == 0xCC {
                        self.rx.push_back((self.feedback_frame(idx), now));
                    }
                }
                return Ok(());
            }
            let base = if (0x101..=0x107).contains(&frame.id) {
                Some((frame.id - 0x101) as usize)
            } else if (0x301..=0x307).contains(&frame.id) {
                Some((frame.id - 0x301) as usize)
            } else if (0x001..=0x007).contains(&frame.id) {
                Some((frame.id - 0x001) as usize)
            } else {
                None
            };
            if let Some(idx) = base {
                if frame.data == damiao::CMD_ENABLE {
                    self.enabled[idx] = true;
                } else if frame.data == damiao::CMD_DISABLE {
                    self.enabled[idx] = false;
                }
                self.rx.push_back((self.feedback_frame(idx), now));
            }
            Ok(())
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.receive_timestamped().map(|(f, _)| f)
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            match self.rx.pop_front() {
                Some((f, ts)) => Ok((f, Some(ts))),
                None => Err(TransportError::WouldBlock),
            }
        }
    }

    let setup_driver = |j2_bad_tmax: Option<f32>| {
        let clock = Arc::new(MockClock::new());
        let cfg = ArmConfig::rebot_dm();
        let limits_vec: Vec<DamiaoLimits> = cfg
            .damiao_ranges
            .as_ref()
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let limits: [DamiaoLimits; 7] = limits_vec.clone().try_into().unwrap();
        let bus = LockFreeCanBus::new(Arc::clone(&clock), limits, j2_bad_tmax);
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits_vec)
            .unwrap()
            .with_gripper_drive(gripper_drive_from_profile(&cfg).unwrap())
            .unwrap();
        let mut b = TxBudget::default();
        b.max_frames = 16;
        drv.set_tx_budget(b);
        drv.set_rt_mode(true);
        let _ = drv.check_mapping_ranges();
        let _ = drv.read_joint_states();
        drv.set_torque(true).expect("enable torque");
        let _ = drv.read_joint_states();
        (clock, drv)
    };

    thread::spawn(move || {
        // 1. Success: real Damiao ModeSwitch confirm under marked RT release (zero mutexes, zero allocs).
        let (clock, mut drv) = setup_driver(None);
        let plan = ModeSwitchPlan::confirm_gripper(6, ControlMode::PositionForce).unwrap();
        let mut ms = ModeSwitch::new(plan);
        let mut allow_tx = || Ok(());
        let no_stop = || false;
        let (_, delta_ok) = measure_marked_release("mode_switch_confirm_success", || {
            let mut confirmed = false;
            for seq in 1..=15u64 {
                clock.advance(Duration::from_millis(20));
                drv.begin_control_release(seq);
                let now = clock.now();
                drv.set_tx_release_deadline(Some(now + Duration::from_millis(10)));
                let mut ledger = ReleaseBudget::new(seq, now, now + Duration::from_millis(10), 64, 16);
                let b = ModeSwitchBudget::from_ledger(&ledger, now, now + Duration::from_millis(10), Duration::from_millis(20), 16);
                let p = ms.step_with_gate_and_stop_proof_ledger(&mut drv, &mut allow_tx, &no_stop, b, &mut ledger);
                drv.set_tx_release_deadline(None);
                if p == ModeProgress::Confirmed {
                    confirmed = true;
                    break;
                }
            }
            ((), confirmed)
        });
        delta_ok.assert_clean();

        // 2. Recovery: real Damiao ModeSwitch rollback on J2 RangeMismatch after J1 switched (zero mutexes, zero allocs).
        let (clock_rb, mut drv_rb) = setup_driver(Some(99.0));
        drv_rb.set_axis_impedance_ranges_verified(1, false);
        let plan_rb = ModeSwitchPlan::switch_axes(
            &[(0, ControlMode::Impedance), (1, ControlMode::Impedance)],
            ModeSwitchRecovery::RollbackToPrevious,
        )
        .unwrap();
        let mut ms_rb = ModeSwitch::new(plan_rb);
        let (_, delta_rb) = measure_marked_release("mode_switch_rollback_recovery", || {
            let mut rolled_back = false;
            for seq in 1..=40u64 {
                clock_rb.advance(Duration::from_millis(20));
                drv_rb.begin_control_release(seq);
                let now = clock_rb.now();
                drv_rb.set_tx_release_deadline(Some(now + Duration::from_millis(10)));
                let mut ledger = ReleaseBudget::new(seq, now, now + Duration::from_millis(10), 64, 16);
                let b = ModeSwitchBudget::from_ledger(&ledger, now, now + Duration::from_millis(10), Duration::from_millis(20), 16);
                let p = ms_rb.step_with_gate_and_stop_proof_ledger(&mut drv_rb, &mut allow_tx, &no_stop, b, &mut ledger);
                drv_rb.set_tx_release_deadline(None);
                if matches!(
                    p,
                    ModeProgress::RolledBack {
                        failed_joint: 1,
                        reason: armd::motor_mode::ModeSwitchFailure::RangeMismatch,
                    }
                ) {
                    rolled_back = true;
                    break;
                }
            }
            let j1_restored = drv_rb.axis_confirmed_mode(0) == Some(ControlMode::PositionVelocity);
            ((), rolled_back && j1_restored)
        });
        delta_rb.assert_clean();

        // 3. Positive control: injected heap allocation inside measure_marked_release is caught.
        let (_, delta_pos) = measure_marked_release("positive_control_marked_release_alloc", || {
            let b = Box::new([0xAAu8; 64]);
            std::hint::black_box(&b);
            drop(b);
            ((), true)
        });
        assert!(
            delta_pos.allocs.alloc >= 1 && delta_pos.allocs.dealloc >= 1,
            "positive control must detect injected alloc/dealloc: {delta_pos:?}"
        );
    })
    .join()
    .unwrap();
}

#[test]
fn rt_gate_lock_boundary_assertions_reject_before_touching_lock() {
    use armd::rt_core::executor::{ControlThreadGuard, ReleaseGuard};
    use armd::rt_core::publish::state_channel;
    use armd::rt_core::record_ring::RecordRing;
    use armd::rt_core::reply_router::WsWireAckTracker;
    use armd::rt_core::requests::config::{PublishedConfig, PublishedConfigHub};
    use armd::rt_core::requests::lease::conn_lifecycle_channel;
    use armd::rt_core::rt_gate::thread_rt_lock_attempts;
    use armd::rt_core::urgent::urgent_stop_channel;
    use armd::supervisor_lock::{DriverLock, SupervisorLock};

    fn assert_rejected_on_both_marks(label: &str, mut touch: impl FnMut()) {
        // 1. Inside ControlThreadGuard (marked RT control thread).
        let before_t = thread_rt_lock_attempts();
        let res_t = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _tg = ControlThreadGuard::enter();
            touch();
        }));
        assert!(res_t.is_err(), "{label}: must panic on marked RT control thread");
        assert!(
            thread_rt_lock_attempts() > before_t,
            "{label}: must increment thread_rt_lock_attempts() strictly before panicking on RT control thread"
        );

        // 2. Inside ReleaseGuard alone (marked RT release).
        let before_r = thread_rt_lock_attempts();
        let res_r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _rg = ReleaseGuard::enter();
            touch();
        }));
        assert!(res_r.is_err(), "{label}: must panic inside marked RT release");
        assert!(
            thread_rt_lock_attempts() > before_r,
            "{label}: must increment thread_rt_lock_attempts() strictly before panicking inside RT release"
        );
    }

    // Hold StateHub::state and RecordRing::assembly on this thread while spawning a marked RT
    // thread to prove rejection happens strictly BEFORE touching the underlying mutex (no deadlock).
    let (_pub, hub) = state_channel(7);
    let _hub_hold = hub.reader_guard();
    let ring = Arc::new(RecordRing::new_for_test(7));
    let _ring_hold = ring.consumer_guard();
    let (urgent_client, _urgent_intake) = urgent_stop_channel(4, Arc::new(AtomicBool::new(false)));
    let (conn_client, _conn_intake) = conn_lifecycle_channel(Arc::new(AtomicBool::new(false)));
    let cfg_hub = Arc::new(PublishedConfigHub::new(
        PublishedConfig::from_inner(&armd::SupervisorInner::new(ArmConfig::rebot_dm())),
        0,
    ));
    let wire_ack = Arc::new(WsWireAckTracker::new());
    let sup_lock = Arc::new(SupervisorLock::new(0u32));
    let drv_lock = Arc::new(DriverLock::new(
        Box::new(WakeDriver::new(7, Duration::from_millis(1), None).0),
    ));

    let hub_t = Arc::clone(&hub);
    let ring_t = Arc::clone(&ring);
    let cfg_t = Arc::clone(&cfg_hub);
    let wire_t = Arc::clone(&wire_ack);
    let sup_t = Arc::clone(&sup_lock);
    let drv_t = Arc::clone(&drv_lock);

    thread::spawn(move || {
        assert_rejected_on_both_marks("StateHub::state.latest (contended)", || {
            let _ = hub_t.latest();
        });
        assert_rejected_on_both_marks("StateHub::motion_config", || {
            let _ = hub_t.motion_config();
        });
        assert_rejected_on_both_marks("StateHub::service_identity", || {
            let _ = hub_t.service_identity();
        });
        assert_rejected_on_both_marks("RecordRing::assembly.drain (contended)", || {
            let _ = ring_t.drain();
        });
        assert_rejected_on_both_marks("UrgentStopClient::inner", || {
            let _ = urgent_client.in_flight();
        });
        assert_rejected_on_both_marks("ConnLifecycleClient::inner", || {
            let _ = conn_client.live_slot_count();
        });
        assert_rejected_on_both_marks("PublishedConfigHub::slot", || {
            let _ = cfg_t.latest();
        });
        assert_rejected_on_both_marks("WsWireAckTracker::inner", || {
            let _ = wire_t.is_ack_barrier_active();
        });
        assert_rejected_on_both_marks("SupervisorLock::try_read", || {
            let _ = sup_t.try_read();
        });
        assert_rejected_on_both_marks("DriverLock::try_lock", || {
            drop(drv_t.try_lock());
        });
    })
    .join()
    .unwrap();
}
