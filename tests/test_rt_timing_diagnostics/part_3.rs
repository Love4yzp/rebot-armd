
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn completion_published_strictly_last_never_visible_during_tail_both_owners() {
    /// Allocation-free wrapper clock that pauses inside `sleep()` when armed so the test thread
    /// can poll `sup.tick_stats()` deterministically while post-push/post-step tail work is open.
    struct TailBarrierClock {
        inner: Arc<LatenessClock>,
        arm_barrier: AtomicBool,
        barrier_state: Mutex<(bool, bool)>, // (entered, released)
        barrier_cv: Condvar,
    }

    impl TailBarrierClock {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                inner: LatenessClock::new(),
                arm_barrier: AtomicBool::new(false),
                barrier_state: Mutex::new((false, false)),
                barrier_cv: Condvar::new(),
            })
        }

        fn wait_entered(&self) {
            let mut g = self.barrier_state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while !g.0 {
                let rem = deadline.saturating_duration_since(Instant::now());
                assert!(!rem.is_zero(), "timed out waiting for tail barrier entry");
                g = self.barrier_cv.wait_timeout(g, rem).unwrap().0;
            }
        }

        fn release_barrier(&self) {
            let mut g = self.barrier_state.lock().unwrap();
            g.1 = true;
            self.barrier_cv.notify_all();
        }
    }

    impl ExecutorClock for TailBarrierClock {
        fn now(&self) -> Instant { self.inner.now() }
        fn now_ns(&self) -> u64 { self.inner.now_ns() }
        fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
            self.inner.sleep_until_ns(target_ns, stop)
        }
        fn sleep(&self, dur: Duration, stop: &AtomicBool) {
            self.inner.sleep(dur, stop);
            if self.arm_barrier.swap(false, Ordering::AcqRel) {
                let mut g = self.barrier_state.lock().unwrap();
                g.0 = true;
                self.barrier_cv.notify_all();
                while !g.1 && !stop.load(Ordering::Acquire) {
                    g = self.barrier_cv.wait(g).unwrap();
                }
            }
        }
        fn wake(&self) {
            self.inner.wake();
            self.release_barrier();
        }
    }

    // (a) Legacy owner: poll during open tail stall MUST see releases_started == 1, releases_total == 0,
    //     in_flight_release_us > 0, and NEVER releases_total == 1 before the tail seals.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = TailBarrierClock::new();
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
        clock.arm_barrier.store(true, Ordering::Release);
        {
            let mut s = clock.inner.state.lock().unwrap();
            s.lateness_queue_ns.push_back(0);
            s.remaining_releases = 1;
            clock.inner.cv.notify_all();
        }
        clock.wait_entered();
        tokio::time::sleep(Duration::from_millis(2)).await;

        for _ in 0..8 {
            let mid = sup.tick_stats();
            assert!(mid.loop_active);
            assert_eq!(mid.releases_started, 1, "release started must be visible during tail: {mid:?}");
            assert_eq!(mid.releases_total, 0, "completion MUST NOT publish before tail finishes: {mid:?}");
            assert!(mid.in_flight_release_us > 0, "in_flight_release_us must stay nonzero during tail: {mid:?}");
            assert!(!mid.stats_snapshot_lapped);
        }

        clock.release_barrier();
        // Wait until parked for release #2.
        {
            let mut s = clock.inner.state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while (s.completed_sleeps < 1 || s.waiting_for_ns.is_none()) && Instant::now() < deadline {
                let (next, _) = clock.inner.cv.wait_timeout(s, Duration::from_millis(20)).unwrap();
                s = next;
            }
            assert!(s.waiting_for_ns.is_some());
        }
        let sealed = sup.tick_stats();
        assert!(sealed.loop_active);
        assert_eq!(sealed.releases_started, 1);
        assert_eq!(sealed.releases_total, 1);
        assert_eq!(sealed.in_flight_release_us, 0);
        assert!(sealed.release_us.max >= 25_000);
        assert!(sealed.release_us_max_ever >= 25_000);
        assert_eq!(sealed.releases_over_20ms, 1);
        assert_eq!(sealed.skipped_releases, 1);

        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();
        let after_stop = sup.tick_stats();
        assert!(!after_stop.loop_active);
        assert_eq!(after_stop.in_flight_release_us, 0);
    }

    // (b) Executor owner: poll during open post-diag_tx.push tail MUST see releases_started == 1,
    //     releases_total == 0, in_flight_release_us > 0, and NEVER releases_total == 1 until sealed.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = TailBarrierClock::new();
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
        clock.arm_barrier.store(true, Ordering::Release);
        {
            let mut s = clock.inner.state.lock().unwrap();
            s.lateness_queue_ns.push_back(0);
            s.remaining_releases = 1;
            clock.inner.cv.notify_all();
        }
        clock.wait_entered();
        tokio::time::sleep(Duration::from_millis(2)).await;

        for _ in 0..8 {
            let mid = sup.tick_stats();
            assert!(mid.loop_active);
            assert_eq!(mid.releases_started, 1);
            assert_eq!(mid.releases_total, 0, "executor completion MUST NOT publish before tail finishes: {mid:?}");
            assert!(mid.in_flight_release_us > 0, "executor in_flight_release_us must stay nonzero during tail: {mid:?}");
            assert!(!mid.stats_snapshot_lapped);
        }

        clock.release_barrier();
        {
            let mut s = clock.inner.state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while (s.completed_sleeps < 1 || s.waiting_for_ns.is_none()) && Instant::now() < deadline {
                let (next, _) = clock.inner.cv.wait_timeout(s, Duration::from_millis(20)).unwrap();
                s = next;
            }
            assert!(s.waiting_for_ns.is_some());
        }
        let sealed = sup.tick_stats();
        assert!(sealed.loop_active);
        assert_eq!(sealed.releases_started, 1);
        assert_eq!(sealed.releases_total, 1);
        assert_eq!(sealed.in_flight_release_us, 0);
        assert!(sealed.release_us.max >= 25_000);
        assert!(sealed.release_us_max_ever >= 25_000);
        assert_eq!(sealed.releases_over_20ms, 1);
        assert_eq!(sealed.skipped_releases, 1);
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

        handle.stop_and_join();
        let after_stop = sup.tick_stats();
        assert!(!after_stop.loop_active);
        assert_eq!(after_stop.in_flight_release_us, 0);
    }

    // (c) Finding #3: Preemption strictly AFTER sample amendment and B2 tail-allocation accounting
    //     and BEFORE the completion seal, with next grid point still in the future (50 ms period,
    //     18 ms pre-amend + 4 ms pre-seal = 22 ms >= 20 ms while next grid at 50 ms is NOT crossed).
    //     Both owners MUST keep releases_total == 0 / in_flight > 0 during pre-seal preemption,
    //     then record releases_over_20ms == 1 and release_us_max_ever >= 22_000 at seal!
    for use_executor in [false, true] {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = TailBarrierClock::new();
        let stop = Arc::new(AtomicBool::new(false));
        let mut legacy_jh = None;
        let mut exec_handle = None;
        let stats_ref = if use_executor {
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
            let s = h.stats().clone();
            exec_handle = Some(h);
            s
        } else {
            let loop_stats = Arc::new(ExecutorStats::default());
            sup.attach_legacy_loop_stats(loop_stats.clone());
            let rt = tokio::runtime::Handle::current();
            let sup_t = sup.clone();
            let clock_t = clock.clone();
            let stop_t = stop.clone();
            let stats_t = loop_stats.clone();
            legacy_jh = Some(thread::spawn(move || {
                run_periodic_with_clock(Duration::from_millis(50), &stop_t, &stats_t, Some(clock_t.as_ref()), |dt| {
                    rt.block_on(sup_t.control_tick(dt));
                });
            }));
            loop_stats
        };

        // First release: stall 22 ms strictly AFTER sample amendment / B2 tail-allocation
        // accounting and BEFORE `commit_release_outcome_with_clock`, pausing on the barrier to
        // verify zero premature completion while the next 50 ms grid point is still in the future.
        stats_ref.pre_seal_delay_once_ns.store(22_000_000, Ordering::Release);
        clock.arm_barrier.store(true, Ordering::Release);
        {
            let mut s = clock.inner.state.lock().unwrap();
            s.lateness_queue_ns.push_back(0);
            s.remaining_releases = 1;
            clock.inner.cv.notify_all();
        }
        clock.wait_entered();
        tokio::time::sleep(Duration::from_millis(2)).await;

        let mid = sup.tick_stats();
        assert_eq!(mid.releases_started, 1);
        assert_eq!(
            mid.releases_total, 0,
            "owner(exec={use_executor}) MUST NOT publish completion during pre-seal preemption: {mid:?}"
        );
        assert!(mid.in_flight_release_us > 0);

        clock.release_barrier();
        {
            let mut s = clock.inner.state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while (s.completed_sleeps < 1 || s.waiting_for_ns.is_none()) && Instant::now() < deadline {
                let (next, _) = clock.inner.cv.wait_timeout(s, Duration::from_millis(20)).unwrap();
                s = next;
            }
            assert!(s.waiting_for_ns.is_some());
        }

        let sealed = sup.tick_stats();
        assert_eq!(sealed.releases_total, 1);
        assert_eq!(sealed.in_flight_release_us, 0);
        assert_eq!(
            sealed.releases_over_20ms, 1,
            "pre-seal preemption crossing 20 ms (with next grid point still in future) MUST record breach (exec={use_executor}): {sealed:?}"
        );
        assert!(sealed.release_us_max_ever >= 22_000, "{sealed:?}");
        assert_eq!(sealed.skipped_releases, 0, "50 ms grid point was NOT crossed: {sealed:?}");

        // Second release: 18 ms pre-amend + 4 ms pre-seal (split across the old timestamp line!) = 22 ms!
        stats_ref.post_stats_delay_once_ns.store(18_000_000, Ordering::Release);
        stats_ref.pre_seal_delay_once_ns.store(4_000_000, Ordering::Release);
        clock.inner.run_schedule(&[0]);
        let sealed2 = sup.tick_stats();
        assert_eq!(sealed2.releases_total, 2);
        assert_eq!(
            sealed2.releases_over_20ms, 2,
            "18 ms pre-amend + 4 ms post-amend/pre-seal preemption MUST cross 20 ms threshold (exec={use_executor}): {sealed2:?}"
        );
        assert_eq!(sealed2.skipped_releases, 0);

        if let Some(h) = exec_handle {
            assert_eq!(h.stats().total_allocs(), AllocCounts::ZERO);
            h.stop_and_join();
        } else {
            stop.store(true, Ordering::Release);
            clock.wake();
            legacy_jh.unwrap().join().unwrap();
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn loop_exit_and_wait_boundary_skip_accounting_both_owners() {
    /// Wrapper clock that advances `now_ns` inside `sleep()` and optionally flips `stop`
    /// immediately after advancing (simulating post-commit preemption followed by shutdown
    /// before the next sleep entry).
    struct BoundaryDelayClock {
        inner: Arc<LatenessClock>,
        stop_after_sleep: Mutex<Option<Arc<AtomicBool>>>,
    }

    impl BoundaryDelayClock {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                inner: LatenessClock::new(),
                stop_after_sleep: Mutex::new(None),
            })
        }
    }

    impl ExecutorClock for BoundaryDelayClock {
        fn now(&self) -> Instant { self.inner.now() }
        fn now_ns(&self) -> u64 { self.inner.now_ns() }
        fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
            self.inner.sleep_until_ns(target_ns, stop)
        }
        fn sleep(&self, dur: Duration, _stop: &AtomicBool) {
            let add_ns = dur.as_nanos().min(u128::from(u64::MAX)) as u64;
            self.inner.advance_ns(add_ns);
            if let Some(flag) = self.stop_after_sleep.lock().unwrap().take() {
                flag.store(true, Ordering::Release);
            }
        }
        fn wake(&self) { self.inner.wake(); }
    }

    // ---- (1) Legacy owner: all boundary & loop-exit cases ----
    // (1a) Post-commit exact-deadline equality (20 ms on 20 ms grid) & 25 ms preemption on CONTINUATION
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

        // Exact-deadline equality: now_ns == next_ns after release #1 seals -> 1 skip, no spin, release #2 runs.
        loop_stats.before_sleep_delay_once_ns.store(20_000_000, Ordering::Release);
        clock.run_schedule(&[0]);
        let s1 = sup.tick_stats();
        assert_eq!(s1.releases_total, 1);
        assert_eq!(s1.skipped_releases, 1, "exact now_ns == next_ns must account 1 skip: {s1:?}");

        // 25 ms post-commit preemption on continuation -> +1 skip (total 2), release #2 runs cleanly.
        loop_stats.before_sleep_delay_once_ns.store(25_000_000, Ordering::Release);
        clock.run_schedule(&[0]);
        let s2 = sup.tick_stats();
        assert_eq!(s2.releases_total, 2);
        assert_eq!(s2.skipped_releases, 2, "25 ms post-commit preemption must account +1 skip: {s2:?}");

        // Clean release #3 followed by late stop during genuine sleep -> 0 extra skips!
        clock.run_schedule(&[0]);
        clock.advance_ns(50_000_000);
        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();
        let s3 = sup.tick_stats();
        assert_eq!(s3.releases_total, 3);
        assert_eq!(s3.skipped_releases, 2, "clean stop during genuine sleep must add 0 skips: {s3:?}");
        assert!(!s3.loop_active);
    }

    // (1b) Legacy owner: post-commit 25 ms preemption + immediate stop -> loop-exit final pass accounts 1 skip!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = BoundaryDelayClock::new();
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

        *clock.stop_after_sleep.lock().unwrap() = Some(stop.clone());
        loop_stats.before_sleep_delay_once_ns.store(25_000_000, Ordering::Release);
        {
            let mut s = clock.inner.state.lock().unwrap();
            s.lateness_queue_ns.push_back(0);
            s.remaining_releases = 1;
            clock.inner.cv.notify_all();
        }
        jh.join().unwrap();
        let snap = sup.tick_stats();
        assert_eq!(snap.releases_total, 1);
        assert_eq!(snap.skipped_releases, 1, "loop-exit final accounting pass must count tail-crossed deadline: {snap:?}");
        assert!(!snap.loop_active);
    }

    // (1c) Legacy owner: stop before first release -> 0 skips (even if clock jumped past first deadline).
    {
        let clock = LatenessClock::new();
        let stop = Arc::new(AtomicBool::new(false));
        let loop_stats = Arc::new(ExecutorStats::default());
        let clock_t = clock.clone();
        let stop_t = stop.clone();
        let stats_t = loop_stats.clone();
        let jh = thread::spawn(move || {
            run_periodic_with_clock(Duration::from_millis(20), &stop_t, &stats_t, Some(clock_t.as_ref()), |_| {});
        });
        // Wait for loop to park on first deadline, advance clock past it, then stop.
        {
            let mut s = clock.state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while s.waiting_for_ns.is_none() && Instant::now() < deadline {
                s = clock.cv.wait_timeout(s, Duration::from_millis(20)).unwrap().0;
            }
            assert!(s.waiting_for_ns.is_some());
        }
        clock.advance_ns(50_000_000);
        stop.store(true, Ordering::Release);
        clock.wake();
        jh.join().unwrap();
        assert_eq!(loop_stats.releases_total.load(Ordering::Acquire), 0);
        assert_eq!(loop_stats.skipped_releases.load(Ordering::Acquire), 0);
        assert!(!loop_stats.is_loop_active());
    }

    // ---- (2) Executor owner: all boundary & loop-exit cases ----
    // (2a) Exact-deadline equality + 25 ms post-commit preemption on continuation + clean stop during sleep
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

        handle.stats().before_sleep_delay_once_ns.store(20_000_000, Ordering::Release);
        clock.run_schedule(&[0]);
        let s1 = sup.tick_stats();
        assert_eq!(s1.releases_total, 1);
        assert_eq!(s1.skipped_releases, 1, "executor exact now_ns == next_ns must account 1 skip: {s1:?}");

        handle.stats().before_sleep_delay_once_ns.store(25_000_000, Ordering::Release);
        clock.run_schedule(&[0]);
        let s2 = sup.tick_stats();
        assert_eq!(s2.releases_total, 2);
        assert_eq!(s2.skipped_releases, 2, "executor 25 ms post-commit preemption must account +1 skip: {s2:?}");
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);

        clock.run_schedule(&[0]);
        clock.advance_ns(50_000_000);
        handle.stop_and_join();
        let s3 = sup.tick_stats();
        assert_eq!(s3.releases_total, 3);
        assert_eq!(s3.skipped_releases, 2, "executor clean stop during genuine sleep must add 0 skips: {s3:?}");
        assert!(!s3.loop_active);
    }

    // (2b) Executor owner: post-commit 25 ms preemption + stop -> loop-exit final pass accounts 1 skip!
    {
        struct StopOnBoundaryClock {
            inner: Arc<LatenessClock>,
            trigger_stop: AtomicBool,
            entered_sleep: Mutex<bool>,
            cv: Condvar,
        }
        impl ExecutorClock for StopOnBoundaryClock {
            fn now(&self) -> Instant { self.inner.now() }
            fn now_ns(&self) -> u64 { self.inner.now_ns() }
            fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
                self.inner.sleep_until_ns(target_ns, stop)
            }
            fn sleep(&self, dur: Duration, stop: &AtomicBool) {
                let add_ns = dur.as_nanos().min(u128::from(u64::MAX)) as u64;
                self.inner.advance_ns(add_ns);
                if self.trigger_stop.swap(false, Ordering::AcqRel) {
                    stop.store(true, Ordering::Release);
                    let mut g = self.entered_sleep.lock().unwrap();
                    *g = true;
                    self.cv.notify_all();
                }
            }
            fn wake(&self) { self.inner.wake(); }
        }

        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let clock = Arc::new(StopOnBoundaryClock {
            inner: LatenessClock::new(),
            trigger_stop: AtomicBool::new(true),
            entered_sleep: Mutex::new(false),
            cv: Condvar::new(),
        });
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
        handle.stats().before_sleep_delay_once_ns.store(25_000_000, Ordering::Release);
        {
            let mut s = clock.inner.state.lock().unwrap();
            s.lateness_queue_ns.push_back(0);
            s.remaining_releases = 1;
            clock.inner.cv.notify_all();
        }
        let deadline = Instant::now() + Duration::from_secs(2);
        while !handle.is_exited() && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert!(handle.is_exited(), "executor should exit after stop set in post-commit boundary");
        handle.stop_and_join();
        let snap = sup.tick_stats();
        assert_eq!(snap.releases_total, 1);
        assert_eq!(snap.skipped_releases, 1, "executor loop-exit final pass must count tail-crossed deadline: {snap:?}");
        assert!(!snap.loop_active);
    }

    // (2c) Executor owner: stop before first release -> 0 skips!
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
        {
            let mut s = clock.state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while s.waiting_for_ns.is_none() && Instant::now() < deadline {
                s = clock.cv.wait_timeout(s, Duration::from_millis(20)).unwrap().0;
            }
            assert!(s.waiting_for_ns.is_some());
        }
        clock.advance_ns(50_000_000);
        handle.stop_and_join();
        let snap = sup.tick_stats();
        assert_eq!(snap.releases_total, 0);
        assert_eq!(snap.skipped_releases, 0);
        assert!(!snap.loop_active);
    }

    // ---- (3) Finding #4: Real Linux wall-clock check-to-sleep shutdown test on BOTH owners ----
    // Preempt strictly AFTER `mono_now_ns() >= at_ns` passes inside `sleep_until_ns` and BEFORE
    // entering the kernel futex sleep; request shutdown AFTER the next grid point has expired.
    // Both owners MUST preserve the crossed deadline (`skipped_releases >= 1`), while a genuine
    // idle-sleep shutdown (stop requested BEFORE next grid point) MUST add 0 skips!
    for use_executor in [false, true] {
        // (3a) Check-to-sleep boundary preemption across 10 ms period + shutdown -> skipped_releases >= 1!
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let stop = Arc::new(AtomicBool::new(false));
        let mut legacy_jh = None;
        let mut exec_handle = None;
        let stats_ref = if use_executor {
            let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(10));
            cfg.alloc_timing = true;
            let h = sup
                .start_executor_with_hooks(cfg, PersistTestHooks::default())
                .await
                .unwrap();
            let s = h.stats().clone();
            exec_handle = Some(h);
            s
        } else {
            let loop_stats = Arc::new(ExecutorStats::default());
            sup.attach_legacy_loop_stats(loop_stats.clone());
            let rt = tokio::runtime::Handle::current();
            let sup_t = sup.clone();
            let stop_t = stop.clone();
            let stats_t = loop_stats.clone();
            legacy_jh = Some(thread::spawn(move || {
                armd::rt_core::executor::run_periodic(Duration::from_millis(10), &stop_t, &stats_t, |dt| {
                    rt.block_on(sup_t.control_tick(dt));
                });
            }));
            loop_stats
        };

        // Wait for at least 1 real release to complete cleanly, then arm a 35 ms stall right at
        // the check-to-sleep boundary (after `mono_now_ns() >= at_ns`, before kernel wait).
        let wait_r1 = Instant::now() + Duration::from_secs(2);
        while stats_ref.releases_total.load(Ordering::Acquire) < 1 && Instant::now() < wait_r1 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(stats_ref.releases_total.load(Ordering::Acquire) >= 1);
        let skips_before = stats_ref.skipped_releases.load(Ordering::Acquire);
        stats_ref.check_to_sleep_delay_once_ns.store(35_000_000, Ordering::Release);
        // Wait until the control thread consumes the one-shot hook (entered the check-to-sleep stall).
        let wait_hook = Instant::now() + Duration::from_secs(2);
        while stats_ref.check_to_sleep_delay_once_ns.load(Ordering::Acquire) != 0 && Instant::now() < wait_hook {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        assert_eq!(stats_ref.check_to_sleep_delay_once_ns.load(Ordering::Acquire), 0);
        // Let >= 18 ms elapse so the 10 ms deadline expires BEFORE shutdown is requested.
        tokio::time::sleep(Duration::from_millis(18)).await;
        if let Some(h) = exec_handle {
            h.stop_and_join();
            assert_eq!(h.stats().total_allocs(), AllocCounts::ZERO);
        } else {
            stats_ref.signal_stop(&stop);
            legacy_jh.unwrap().join().unwrap();
        }
        let snap = sup.tick_stats();
        assert!(!snap.loop_active);
        assert!(
            snap.skipped_releases > skips_before,
            "check-to-sleep shutdown past deadline MUST preserve crossed grid point (exec={use_executor}, before={skips_before}, snap={snap:?})"
        );

        // (3b) Real Linux wall-clock genuine idle sleep shutdown (40 ms period, stop 2 ms into sleep) -> 0 skips!
        let sup_idle = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let stop_idle = Arc::new(AtomicBool::new(false));
        let mut legacy_idle_jh = None;
        let mut exec_idle = None;
        let stats_idle = if use_executor {
            let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(40));
            cfg.alloc_timing = true;
            let h = sup_idle
                .start_executor_with_hooks(cfg, PersistTestHooks::default())
                .await
                .unwrap();
            let s = h.stats().clone();
            exec_idle = Some(h);
            s
        } else {
            let loop_stats = Arc::new(ExecutorStats::default());
            sup_idle.attach_legacy_loop_stats(loop_stats.clone());
            let rt = tokio::runtime::Handle::current();
            let sup_t = sup_idle.clone();
            let stop_t = stop_idle.clone();
            let stats_t = loop_stats.clone();
            legacy_idle_jh = Some(thread::spawn(move || {
                armd::rt_core::executor::run_periodic(Duration::from_millis(40), &stop_t, &stats_t, |dt| {
                    rt.block_on(sup_t.control_tick(dt));
                });
            }));
            loop_stats
        };
        let wait_idle_r1 = Instant::now() + Duration::from_secs(2);
        while stats_idle.releases_total.load(Ordering::Acquire) < 1 && Instant::now() < wait_idle_r1 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(stats_idle.releases_total.load(Ordering::Acquire) >= 1);
        let skips_idle_before = stats_idle.skipped_releases.load(Ordering::Acquire);
        tokio::time::sleep(Duration::from_millis(3)).await;
        if let Some(h) = exec_idle {
            h.stop_and_join();
            assert_eq!(h.stats().total_allocs(), AllocCounts::ZERO);
        } else {
            stats_idle.signal_stop(&stop_idle);
            legacy_idle_jh.unwrap().join().unwrap();
        }
        let snap_idle = sup_idle.tick_stats();
        assert!(!snap_idle.loop_active);
        assert_eq!(
            snap_idle.skipped_releases, skips_idle_before,
            "genuine idle-sleep shutdown BEFORE deadline must add 0 skips (exec={use_executor}): {snap_idle:?}"
        );
    }
}
