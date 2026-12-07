//! Unit tests for the RT executor (periodic runner, ownership, maintenance, E-stop, drains).

use super::*;

#[test]
fn releases_are_absolute_and_skip_missed_ones() {
    let mut r = Releases { period_ns: 20, next_ns: 100 };
    assert_eq!(r.advance(101), 0);
    assert_eq!(r.next_ns(), 120);
    assert_eq!(r.advance(135), 0);
    assert_eq!(r.next_ns(), 140);
    assert_eq!(r.advance(190), 2);
    assert_eq!(r.next_ns(), 200);
    assert_eq!(r.advance(220), 1);
    assert_eq!(r.next_ns(), 240);
}

#[test]
fn releases_overrun_and_exit_skip_accounting_is_exact_and_never_double_counts() {
    // Case 1: clean release (ends before next_ns) -> 0 overrun, 0 exit skips.
    let mut r = Releases { period_ns: 20, next_ns: 20 };
    assert_eq!(r.advance(20), 0); // next_ns = 40
    assert_eq!(r.advance_overrun(25), 0);
    assert_eq!(r.next_ns(), 40);
    assert_eq!(r.missed_at_exit(25), 0);

    // Case 2: 25ms release on 20ms grid (starts at 20, ends at 45) -> 1 skip immediately,
    // next_ns advances past end_ns to 60 so continuing OR exiting yields 1 (never 0, never 2).
    let mut r = Releases { period_ns: 20, next_ns: 20 };
    assert_eq!(r.advance(20), 0); // next_ns = 40
    assert_eq!(r.advance_overrun(45), 1);
    assert_eq!(r.next_ns(), 60);
    assert_eq!(r.missed_at_exit(45), 0);
    assert_eq!(r.advance(60), 0); // next on-grid release at 60 adds 0
    assert_eq!(r.next_ns(), 80);

    // Exact boundary end_ns == next_ns also counts 1 immediately.
    let mut r = Releases { period_ns: 20, next_ns: 20 };
    assert_eq!(r.advance(20), 0); // next_ns = 40
    assert_eq!(r.advance_overrun(39), 0);
    assert_eq!(r.advance_overrun(40), 1);
    assert_eq!(r.next_ns(), 60);

    // Case 3: 12ms release on 5ms grid (starts at 5, ends at 17): skips 10 & 15 (2 total).
    let mut r = Releases { period_ns: 5, next_ns: 5 };
    assert_eq!(r.advance(5), 0); // next_ns = 10
    assert_eq!(r.advance_overrun(17), 2);
    assert_eq!(r.next_ns(), 20);
    assert_eq!(r.missed_at_exit(17), 0);
    assert_eq!(r.advance(20), 0);
    assert_eq!(r.next_ns(), 25);

    // Case 4: 45ms release on 10ms grid (starts at 30, ends at 75): skips 40, 50, 60, 70 (4 total).
    let mut r = Releases { period_ns: 10, next_ns: 30 };
    assert_eq!(r.advance(30), 0); // next_ns = 40
    assert_eq!(r.advance_overrun(75), 4);
    assert_eq!(r.next_ns(), 80);
    assert_eq!(r.missed_at_exit(75), 0);
    assert_eq!(r.advance(80), 0);
    assert_eq!(r.next_ns(), 90);
}

#[test]
fn steps_run_with_elapsed_time_until_stopped() {
    let stop = AtomicBool::new(false);
    let stats = ExecutorStats::default();
    let mut dts = Vec::with_capacity(16);
    run_periodic(Duration::from_millis(2), &stop, &stats, |dt| {
        dts.push(dt);
        if dts.len() == 5 { stop.store(true, Ordering::Release); }
    });
    assert_eq!(dts.len(), 5);
    assert!(dts.iter().all(|dt| *dt > 0.0 && *dt < 0.5), "{dts:?}");
    assert_eq!(stats.steps.load(Ordering::Relaxed), 5);
}

#[test]
fn run_periodic_with_deadline_tracks_scheduled_grid_after_overrun() {
    // Part 1: Real-clock overrun skips missed grid points at completion (`advance_overrun`)
    // and resynchronizes step 2 onto the exact scheduled grid without phase drift.
    let period = Duration::from_millis(20);
    let stop = AtomicBool::new(false);
    let stats = ExecutorStats::default();
    let mut step_idx = 0usize;
    let mut first_deadline: Option<Instant> = None;
    let mut second_deadline: Option<Instant> = None;
    run_periodic_with_deadline(period, &stop, &stats, |_dt, release_deadline| {
        step_idx += 1;
        if step_idx == 1 {
            first_deadline = Some(release_deadline);
            // Overrun past the 20 ms grid boundary into the middle of the next slot (+30 ms).
            std::thread::sleep(Duration::from_millis(30));
        } else if step_idx == 2 {
            second_deadline = Some(release_deadline);
            stop.store(true, Ordering::Release);
        }
    });
    let d1 = first_deadline.expect("step 1 deadline");
    let d2 = second_deadline.expect("step 2 deadline");
    assert!(
        stats.skipped_releases.load(Ordering::Acquire) >= 1,
        "30 ms overrun on 20 ms grid must account >= 1 skipped release"
    );
    // Step 2's deadline must align to an integer multiple (>= 2) of `period` from step 1's
    // deadline (within timer/Instant read jitter).
    let grid_delta = d2.saturating_duration_since(d1);
    let periods = ((grid_delta.as_nanos() as f64) / (period.as_nanos() as f64)).round();
    assert!(periods >= 2.0, "expected >= 2 period advance after 30 ms overrun, got {grid_delta:?}");
    let expected = Duration::from_nanos((periods as u64) * (period.as_nanos() as u64));
    let phase_err = grid_delta.abs_diff(expected);
    assert!(
        phase_err < Duration::from_millis(3),
        "scheduled grid phase drifted: d1->d2={grid_delta:?}, expected={expected:?}, err={phase_err:?}"
    );

    // Part 2: When a release wakes late into the middle of a grid slot (or crosses a grid
    // boundary due to wake lateness), `release_deadline` stays pinned to the scheduled grid
    // (`remaining < period`), NEVER `woke + period`.
    struct ScriptedWakeClock {
        origin: Instant,
        now_ns: AtomicU64,
        wakes: AtomicU64,
    }
    impl ExecutorClock for ScriptedWakeClock {
        fn now(&self) -> Instant {
            self.origin + Duration::from_nanos(self.now_ns.load(Ordering::Acquire))
        }
        fn now_ns(&self) -> u64 {
            self.now_ns.load(Ordering::Acquire)
        }
        fn sleep_until_ns(&self, target_ns: u64, _stop: &AtomicBool) -> bool {
            let cur = self.now_ns.load(Ordering::Acquire);
            if cur >= target_ns {
                return false;
            }
            let wake_idx = self.wakes.fetch_add(1, Ordering::AcqRel);
            let lateness_ns = match wake_idx {
                0 => 0,           // step 1: on time (+0 ms)
                1 => 10_000_000,  // step 2: +10 ms late into 20 ms slot -> 10 ms remaining
                _ => 30_000_000,  // step 3: +30 ms late across 1 slot -> 1 skip, 10 ms remaining
            };
            self.now_ns.store(target_ns + lateness_ns, Ordering::Release);
            true
        }
        fn sleep(&self, dur: Duration, _stop: &AtomicBool) {
            self.now_ns.fetch_add(dur.as_nanos() as u64, Ordering::AcqRel);
        }
    }
    let clock = ScriptedWakeClock {
        origin: Instant::now(),
        now_ns: AtomicU64::new(0),
        wakes: AtomicU64::new(0),
    };
    let stop2 = AtomicBool::new(false);
    let stats2 = ExecutorStats::default();
    let mut deadlines = Vec::new();
    let mut remainings = Vec::new();
    run_periodic_with_deadline_and_clock(period, &stop2, &stats2, Some(&clock), |_dt, deadline| {
        let now = clock.now();
        deadlines.push(deadline);
        remainings.push(deadline.saturating_duration_since(now));
        if deadlines.len() == 3 {
            stop2.store(true, Ordering::Release);
        }
    });
    assert_eq!(remainings.len(), 3);
    assert_eq!(remainings[0], Duration::from_millis(20));
    assert_eq!(
        remainings[1],
        Duration::from_millis(10),
        "late step 2 (+10 ms wake) must keep scheduled grid deadline (10 ms remaining, not woke + 20 ms)"
    );
    assert_eq!(
        remainings[2],
        Duration::from_millis(10),
        "late step 3 (+30 ms wake crossing 1 slot) must keep scheduled grid deadline (10 ms remaining)"
    );
    assert_eq!(deadlines[1].saturating_duration_since(deadlines[0]), Duration::from_millis(20));
    assert_eq!(deadlines[2].saturating_duration_since(deadlines[1]), Duration::from_millis(40));
    assert_eq!(stats2.skipped_releases.load(Ordering::Acquire), 1);
}

#[test]
fn owner_env_and_startup_gate_fail_closed() {
    use crate::model::{ArmConfig, OwnerReason};

    assert_eq!(RtOwner::from_var(None).unwrap(), RtOwner::Executor);
    assert_eq!(RtOwner::from_var(Some("auto")).unwrap(), RtOwner::Executor);
    assert!(RtOwner::from_var(Some("legacy")).is_err());
    assert_eq!(RtOwner::from_var(Some("executor")).unwrap(), RtOwner::Executor);
    assert!(RtOwner::from_var(Some("unknown")).is_err());

    // Precedence: CLI `--owner` > `ARMD_RT_OWNER` > `arm.armd_owner` > `Auto`.
    assert_eq!(
        RequestedRtOwner::resolve(None, None, None).unwrap(),
        (RequestedRtOwner::Auto, OwnerSource::Default)
    );
    assert_eq!(
        RequestedRtOwner::resolve(None, None, Some("legacy")).unwrap(),
        (RequestedRtOwner::Executor, OwnerSource::Config)
    );
    assert_eq!(
        RequestedRtOwner::resolve(None, Some("executor"), Some("legacy")).unwrap(),
        (RequestedRtOwner::Executor, OwnerSource::Env)
    );
    assert!(RequestedRtOwner::resolve(
        Some("legacy"), Some("executor"), Some("executor")
    ).unwrap_err().contains("Nothing was opened or sent to the arm."));
    assert_eq!(
        RequestedRtOwner::resolve(Some("auto"), Some("legacy"), Some("legacy")).unwrap(),
        (RequestedRtOwner::Auto, OwnerSource::Cli)
    );
    let bad_cli = RequestedRtOwner::resolve(Some("bogus"), Some("executor"), None).unwrap_err();
    assert!(bad_cli.contains("--owner"), "{bad_cli}");
    let bad_env = RequestedRtOwner::resolve(None, Some("bogus"), Some("legacy")).unwrap_err();
    assert!(bad_env.contains("ARMD_RT_OWNER"), "{bad_env}");
    let bad_cfg = RequestedRtOwner::resolve(None, None, Some("bogus")).unwrap_err();
    assert!(bad_cfg.contains("arm.armd_owner"), "{bad_cfg}");

    let dm = ArmConfig::rebot_dm();
    let rs = ArmConfig::from_profile_file("profiles/rebot_b601_rs.json").unwrap();
    let fs = ArmConfig::from_profile_file("profiles/star_arm102.json").unwrap();
    for (follower, cfg) in [
        ("rebot-dm", &dm),
        ("mock", &dm),
        ("sim", &dm),
        ("rebot-rs", &rs),
    ] {
        let res = resolve_startup_owner(None, None, None, follower, cfg).unwrap();
        assert_eq!(res.effective, RtOwner::Executor, "{follower}");
        assert_eq!(res.reason, OwnerReason::AutoQualified, "{follower}");
        assert_eq!(res.alias_reason, None);
    }
    #[cfg(target_os = "linux")]
    for follower in ["fashionstar", "star-arm102"] {
        let res = resolve_startup_owner(None, None, None, follower, &fs).unwrap();
        assert_eq!(res.effective, RtOwner::Executor, "{follower}");
        assert_eq!(res.reason, OwnerReason::AutoQualified, "{follower}");
        assert_eq!(res.alias_reason, None);
        let missing = resolve_startup_owner(None, None, None, follower, &dm).unwrap_err();
        assert!(missing.contains("fashionstar"), "{follower}: {missing}");
    }
    #[cfg(not(target_os = "linux"))]
    let _ = &fs;
    let rs_missing = resolve_startup_owner(None, None, None, "rebot-rs", &dm).unwrap_err();
    assert!(rs_missing.contains("robstride"), "{rs_missing}");
    let pending: &[&str] = if cfg!(target_os = "linux") {
        &["so-arm100"]
    } else {
        &["so-arm100", "fashionstar", "star-arm102"]
    };
    for &follower in pending {
        let error = resolve_startup_owner(None, None, None, follower, &dm).unwrap_err();
        assert!(error.contains("Nothing was opened or sent to the arm."), "{error}");
        assert_eq!(validate_startup_owner(RtOwner::Executor, follower).unwrap_err(), error);
    }

    let mut mit_cfg = ArmConfig::rebot_dm();
    let jt = mit_cfg.joint_tracking.as_mut().unwrap();
    jt.enabled = true;
    jt.joints[0].strategy = crate::model::TrackingStrategy::Mit;
    let auto = resolve_startup_owner(None, None, None, "rebot-dm", &mit_cfg).unwrap();
    assert_eq!(auto.effective, RtOwner::Executor);
    assert_eq!(auto.reason, OwnerReason::AutoQualified);
    let explicit = resolve_startup_owner(Some("executor"), None, None, "rebot-dm", &mit_cfg).unwrap();
    assert_eq!(explicit.effective, RtOwner::Executor);
    assert_eq!(explicit.reason, OwnerReason::ExplicitCli);
}

#[test]
fn maint_client_drains_final_commit_reply_after_observing_exited() {
    let (req_tx, _req_rx) = RingBuffer::<MaintRequest>::new(4);
    let (mut rep_tx, rep_rx) = RingBuffer::<MaintReply>::new(4);
    let exited = Arc::new(AtomicBool::new(false));
    let mut inner = MaintClientInner {
        req_tx,
        rep_rx,
        in_flight: 1,
        next_id: 2,
        closed: false,
        waiters: HashMap::new(),
        exited: exited.clone(),
        hub: crate::rt_core::publish::state_channel(7).1,
    };
    let (tx, rx) = mpsc::sync_channel(1);
    inner.waiters.insert(1, MaintWaiter::Sync(tx));

    // Simulate the exact race: consumer observes an empty reply queue, then producer pushes
    // `ShutdownCommitted(true)` and stores `exited = true` before consumer checks `exited`.
    inner.drain_replies_with_hook(|| {
        rep_tx
            .push(MaintReply {
                id: 1,
                result: MaintenanceResult::ShutdownCommitted(true),
                returned_offsets: None,
                returned_probe: None,
                returned_driver_config_error: None,
                returned_pending: None,
                returned_samples: None,
                returned_baseline: None,
                returned_planning: None,
            })
            .unwrap();
        exited.store(true, Ordering::Release);
    });

    let delivered = rx.try_recv().expect("commit reply must be delivered, not lost to exited");
    assert!(matches!(delivered, Ok(MaintenanceResult::ShutdownCommitted(true))));
    assert!(inner.waiters.is_empty());
    assert_eq!(inner.in_flight, 0);
}

#[test]
fn estop_registry_drains_final_ack_after_observing_exited() {
    let (mut ack_tx, ack_rx) = RingBuffer::<EstopAck>::new(4);
    let overflow = Arc::new(AtomicU64::new(0));
    let exited = Arc::new(AtomicBool::new(false));
    let mut reg = EstopRegistry::default();
    reg.attach_executor(ack_rx, overflow, exited.clone());
    let mut rx = reg.register(7);

    reg.drain_with_hook(|| {
        ack_tx
            .push(EstopAck {
                first_gen: 7,
                last_gen: 7,
                state: Arc::new(SafetyState::EStop),
                epoch: 42,
            })
            .unwrap();
        exited.store(true, Ordering::Release);
    });

    let delivered = rx.try_recv().expect("final estop ack must be delivered, not lost to exited");
    assert_eq!(delivered.unwrap(), (SafetyState::EStop, 42));
    assert!(reg.waiters.is_empty());
}

#[test]
fn estop_registry_is_bounded_o1_and_prunes_closed_waiters() {
    let mut reg = EstopRegistry::default();
    let mut rxs = Vec::with_capacity(ESTOP_REGISTRY_CAPACITY);
    for g in 1..=(ESTOP_REGISTRY_CAPACITY as u64) {
        rxs.push(reg.register(g));
    }
    assert_eq!(reg.waiters.len(), ESTOP_REGISTRY_CAPACITY);
    // Full registry refuses without growing past ESTOP_REGISTRY_CAPACITY.
    let mut overflow_rx = reg.register(ESTOP_REGISTRY_CAPACITY as u64 + 1);
    assert_eq!(reg.waiters.len(), ESTOP_REGISTRY_CAPACITY);
    let err = overflow_rx.try_recv().expect("immediate rejection").unwrap_err();
    assert!(err.to_string().contains("ESTOP_QUEUE_FULL"), "{err}");

    // Dropping the oldest waiter lets the next register prune it in O(1) and succeed.
    drop(rxs.remove(0));
    let mut rx_reused = reg.register(ESTOP_REGISTRY_CAPACITY as u64 + 2);
    assert_eq!(reg.waiters.len(), ESTOP_REGISTRY_CAPACITY);
    assert!(rx_reused.try_recv().is_err(), "reused slot must stay pending until ACK");

    // Monotonic ACK pops all matching waiters from the front without allocation.
    reg.record_ack(EstopAck {
        first_gen: 1,
        last_gen: ESTOP_REGISTRY_CAPACITY as u64 + 2,
        state: Arc::new(SafetyState::EStop),
        epoch: 99,
    });
    assert!(reg.waiters.is_empty());
    assert_eq!(rx_reused.try_recv().unwrap().unwrap(), (SafetyState::EStop, 99));
    for mut rx in rxs {
        assert_eq!(rx.try_recv().unwrap().unwrap(), (SafetyState::EStop, 99));
    }
}

#[test]
fn estop_registry_resolves_early_ack_and_out_of_order_off_reader() {
    let mut reg = EstopRegistry::default();
    // ACK for req=1 arrives and is drained BEFORE the off-reader task registers req=1.
    reg.record_ack(EstopAck {
        first_gen: 1,
        last_gen: 1,
        state: Arc::new(SafetyState::EStop),
        epoch: 11,
    });
    // Even after a later ACK for req=2 at epoch 15, registering req=1 resolves to pinned epoch 11.
    reg.record_ack(EstopAck {
        first_gen: 2,
        last_gen: 2,
        state: Arc::new(SafetyState::EStop),
        epoch: 15,
    });
    match reg.register_or_resolve(1) {
        EstopWait::Resolved(Ok((st, ep))) => assert_eq!((st, ep), (SafetyState::EStop, 11)),
        _ => panic!("early ACK for req=1 must resolve immediately to pinned epoch 11"),
    }
    // Out-of-order off-reader registration: req=5 registers before req=3 and req=4.
    let EstopWait::Pending(mut rx5) = reg.register_or_resolve(5) else { panic!("req 5 pending") };
    let EstopWait::Pending(mut rx3) = reg.register_or_resolve(3) else { panic!("req 3 pending") };
    let EstopWait::Pending(mut rx4) = reg.register_or_resolve(4) else { panic!("req 4 pending") };
    reg.record_ack(EstopAck {
        first_gen: 3,
        last_gen: 4,
        state: Arc::new(SafetyState::EStop),
        epoch: 21,
    });
    assert_eq!(rx3.try_recv().unwrap().unwrap(), (SafetyState::EStop, 21));
    assert_eq!(rx4.try_recv().unwrap().unwrap(), (SafetyState::EStop, 21));
    assert!(rx5.try_recv().is_err(), "req=5 must stay pending");
    reg.record_ack(EstopAck {
        first_gen: 5,
        last_gen: 5,
        state: Arc::new(SafetyState::EStop),
        epoch: 25,
    });
    assert_eq!(rx5.try_recv().unwrap().unwrap(), (SafetyState::EStop, 25));
    assert!(reg.waiters.is_empty());
}

#[test]
fn exit_drain_returns_persist_payloads_without_mutating_live_state() {
    let mut core = SupervisorInner::new(crate::model::ArmConfig::rebot_dm());
    core.lease_enabled = false;
    let stamp = core.current_admission_stamp();
    let admitted = core.check_admission(stamp).unwrap();
    SupervisorInner::enable_torque(admitted).unwrap();
    let epoch = core.safety.epoch_id();
    let stamp = core.current_admission_stamp();
    let admitted = core.check_admission(stamp).unwrap();
    let (action_id, _) = SupervisorInner::start_gripper_zero_check(
        admitted,
        &serde_json::json!({"threshold_rad": 0.10, "store_offset": true}),
        epoch,
    )
    .unwrap();
    core.zero_check_persisting = Some(action_id);
    let action_before = core.last_action.clone().expect("running zero_check action");
    assert!(action_before.is_running());

    let (_, maint_req_rx) = RingBuffer::<MaintRequest>::new(2);
    let (maint_rep_tx, _) = RingBuffer::<MaintReply>::new(2);
    let (estop_ack_tx, _) = RingBuffer::<EstopAck>::new(2);
    let (reclaim_state_tx, _) = RingBuffer::<Arc<SafetyState>>::new(2);
    let (reclaim_stop_tx, _) = RingBuffer::<RetiredStopPayloads>::new(2);
    let (reclaim_traj_tx, _) = RingBuffer::<crate::motion::ActiveTrajectory>::new(2);
    let (reclaim_macro_tx, _) = RingBuffer::<crate::macro_action::MacroRun>::new(2);
    #[cfg(feature = "policy-runtime")]
    let (reclaim_policy_tx, _) = RingBuffer::<crate::policy_runtime::PolicyRun>::new(2);
    let (_, reclaim_return_rx) = RingBuffer::<Arc<SafetyState>>::new(2);
    let (safety_log_tx, _) = RingBuffer::<SafetyLogEvent>::new(2);
    let (persist_job_tx, _) = RingBuffer::<PendingZeroCheckPersist>::new(2);
    let (mut persist_cmd_tx, persist_cmd_rx) = RingBuffer::<PersistCmd>::new(2);
    let (persist_rep_tx, mut persist_rep_rx) = RingBuffer::<PersistReply>::new(PERSIST_REP_CAPACITY);
    let (offload_reclaim_tx, _offload_reclaim_rx) =
        RingBuffer::<OffloadReclaim>::new(OFFLOAD_RECLAIM_CAPACITY);

    let probe_dropped_on = Arc::new(Mutex::new(None::<ThreadId>));
    struct DropTracker(Arc<Mutex<Option<ThreadId>>>);
    impl Drop for DropTracker {
        fn drop(&mut self) {
            *self.0.lock().unwrap() = Some(thread::current().id());
        }
    }
    let hooks = PersistTestHooks {
        reply_drop_probe: Some(Arc::new(Mutex::new(Some(Box::new(DropTracker(
            probe_dropped_on.clone(),
        )))))),
        ..Default::default()
    };

    let (_, _, _, stop_requests) = ReleaseEngine::new(BootId(1), Capacities::default());
    let mut state = ControlState {
        shutdown_committed: false,
        deferred_shutdown: None,
        control_stop: Arc::new(AtomicBool::new(true)),
        lifecycle: Arc::new(LifecycleControl::new(Arc::new(crate::rt_core::safe_hold::SafeHoldControl::new()))),
        stop_requests,
        estop_ack_tx,
        estop_overflow_gen: Arc::new(AtomicU64::new(0)),
        reclaim_state_tx,
        reclaim_stop_tx,
        reclaim_traj_tx,
        reclaim_macro_tx,
        #[cfg(feature = "policy-runtime")]
        reclaim_policy_tx,
        reclaim_return_rx,
        safety_log_tx,
        shutdown_hold_error: Arc::new(Mutex::new(None)),
        stats: Arc::new(ExecutorStats::default()),
        maint_req_rx,
        maint_rep_tx,
        pending_maint_reply: None,
        persist_job_tx,
        persist_cmd_rx,
        persist_rep_tx,
        watchdog_plan_rx: RingBuffer::<WatchdogParkPlan>::new(2).1,
        last_woken_watchdog_park: None,
        pending_persist_reply: None,
        retained_persist_job: None,
        offload_reclaim_tx,
        persist_wake: thread::current(),
        persist_granted: Some((action_id, ConfigDomain::GripperCalibration)),
        persist_awaiting_publish: None,
        persist_official_untouched: Arc::new(AtomicBool::new(false)),
        publish_timed_out_action: Arc::new(AtomicU64::new(0)),
        next_persist_req: 1,
        disconnect_code_buf: Some(String::from("buf")),
        disconnect_msg_buf: Some(String::from("msg")),
        sat_msg_buf: Some(String::with_capacity(64)),
        hooks,
    };

    // Queue a `PersistCmd::Fail` after the last release AND simulate an active reservation
    // with an abandoned producer (`drop(persist_cmd_tx)`).
    persist_cmd_tx
        .push(PersistCmd::Fail {
            action_id,
            code: "PERSIST_FAILED".into(),
            message: "late fail queued during clean exit".into(),
            unused_policy: None,
            unused_jaw: None,
        })
        .unwrap();
    drop(persist_cmd_tx);

    state.drain_persistence_stopped(&core);

    // Live state must NOT have been mutated after the last publish!
    assert_eq!(core.last_action.as_ref().map(|a| a.state.as_str()), Some("running"));
    assert_eq!(core.zero_check_persisting, Some(action_id));
    assert!(
        !core.core.config().motion_inhibited(),
        "exit drain must not transition live config authority to Reconciling"
    );
    assert!(state.persist_granted.is_none());
    // Payloads must still be queued in `persist_rep_rx` (not dropped on the owner thread).
    assert!(
        probe_dropped_on.lock().unwrap().is_none(),
        "returned persistence payloads must remain alive until dropped off-thread"
    );
    let mut drained = 0usize;
    while let Ok(rep) = persist_rep_rx.pop() {
        drained += 1;
        drop(rep);
    }
    assert_eq!(drained, 2, "expected returned Fail payload reply and disconnect buffer reply");
    assert!(probe_dropped_on.lock().unwrap().is_some());
}

#[test]
fn drain_retired_states_conserves_hold_error_counts_and_retries_immediately_on_overflow() {
    let mut core = SupervisorInner::new(crate::model::ArmConfig::rebot_dm());
    core.lease_enabled = false;
    {
        let stamp = core.current_admission_stamp();
        let admitted = core.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
    }
    core.rt_executor_owned = true;
    core.safety.set_off_thread_reclaim(true);

    let (_, maint_req_rx) = RingBuffer::<MaintRequest>::new(2);
    let (maint_rep_tx, _) = RingBuffer::<MaintReply>::new(2);
    let (estop_ack_tx, _) = RingBuffer::<EstopAck>::new(2);
    let (reclaim_state_tx, _) = RingBuffer::<Arc<SafetyState>>::new(2);
    let (reclaim_stop_tx, _) = RingBuffer::<RetiredStopPayloads>::new(2);
    let (reclaim_traj_tx, _) = RingBuffer::<crate::motion::ActiveTrajectory>::new(2);
    let (reclaim_macro_tx, mut reclaim_macro_rx) = RingBuffer::<crate::macro_action::MacroRun>::new(2);
    #[cfg(feature = "policy-runtime")]
    let (reclaim_policy_tx, _) = RingBuffer::<crate::policy_runtime::PolicyRun>::new(2);
    let (_, reclaim_return_rx) = RingBuffer::<Arc<SafetyState>>::new(2);
    let (mut safety_log_tx, mut safety_log_rx) = RingBuffer::<SafetyLogEvent>::new(2);
    let (persist_job_tx, _) = RingBuffer::<PendingZeroCheckPersist>::new(2);
    let (_, persist_cmd_rx) = RingBuffer::<PersistCmd>::new(2);
    let (persist_rep_tx, _) = RingBuffer::<PersistReply>::new(2);
    let (_, watchdog_plan_rx) = RingBuffer::<WatchdogParkPlan>::new(4);
    let (offload_reclaim_tx, _) = RingBuffer::<OffloadReclaim>::new(OFFLOAD_RECLAIM_CAPACITY);

    // Pre-fill downstream `safety_log_tx` (cap 2) with 2 unrelated events.
    safety_log_tx.push(SafetyLogEvent::GravityCompRampComplete).unwrap();
    safety_log_tx.push(SafetyLogEvent::GravityCompRampComplete).unwrap();

    let (_, _, _, stop_requests) = ReleaseEngine::new(BootId(1), Capacities::default());
    let mut state = ControlState {
        shutdown_committed: false,
        deferred_shutdown: None,
        control_stop: Arc::new(AtomicBool::new(false)),
        lifecycle: Arc::new(LifecycleControl::new(Arc::new(crate::rt_core::safe_hold::SafeHoldControl::new()))),
        stop_requests,
        estop_ack_tx,
        estop_overflow_gen: Arc::new(AtomicU64::new(0)),
        reclaim_state_tx,
        reclaim_stop_tx,
        reclaim_traj_tx,
        reclaim_macro_tx,
        #[cfg(feature = "policy-runtime")]
        reclaim_policy_tx,
        reclaim_return_rx,
        safety_log_tx,
        shutdown_hold_error: Arc::new(Mutex::new(None)),
        stats: Arc::new(ExecutorStats::default()),
        maint_req_rx,
        maint_rep_tx,
        pending_maint_reply: None,
        persist_job_tx,
        persist_cmd_rx,
        persist_rep_tx,
        pending_persist_reply: None,
        retained_persist_job: None,
        watchdog_plan_rx,
        last_woken_watchdog_park: None,
        offload_reclaim_tx,
        persist_wake: thread::current(),
        persist_granted: None,
        persist_awaiting_publish: None,
        persist_official_untouched: Arc::new(AtomicBool::new(false)),
        publish_timed_out_action: Arc::new(AtomicU64::new(0)),
        next_persist_req: 1,
        disconnect_code_buf: None,
        disconnect_msg_buf: None,
        sat_msg_buf: None,
        hooks: PersistTestHooks::default(),
    };

    let t0 = Instant::now();
    // 1. Hold error at t0 queues into inline ring, then `drain_retired_states` hits full
    //    downstream `safety_log_tx`: count conserved (1), NOT dropped, throttle rolled back!
    core.log_stopped_hold_output_failed_throttled(t0, false, "tx err #1");
    assert_eq!(core.hold_tx_error_suppressed(), 0);
    assert_eq!(core.last_hold_tx_error_log, Some(t0));
    state.drain_retired_states(&mut core, t0);
    assert_eq!(core.hold_tx_error_suppressed(), 1, "rejected event must fold back into suppressed counter");
    assert_eq!(core.safety_log_ring_dropped, 0, "hold error must not be dropped on downstream full");
    assert_eq!(core.last_hold_tx_error_log, None, "throttle timestamp must roll back when sink rejects");

    // 2. Consumer drains `safety_log_rx` just 20 ms later -> next hold error at t0 + 20 ms
    //    MUST deliver immediately (NOT wait 1 s!) with exact `suppressed == 1` (1 + 1 = 2)!
    assert!(matches!(safety_log_rx.pop(), Ok(SafetyLogEvent::GravityCompRampComplete)));
    assert!(matches!(safety_log_rx.pop(), Ok(SafetyLogEvent::GravityCompRampComplete)));
    let t1 = t0 + Duration::from_millis(20);
    core.log_stopped_hold_output_failed_throttled(t1, false, "tx err #2");
    state.drain_retired_states(&mut core, t1);
    match safety_log_rx.pop().expect("immediate delivery after consumer drain") {
        SafetyLogEvent::StoppedHoldOutputFailed { partial, suppressed, message, logged_at } => {
            assert!(!partial);
            assert_eq!(suppressed, 1, "must carry exact 1 prior rejected occurrence");
            assert_eq!(message.as_str(), "tx err #2");
            assert_eq!(logged_at, t1);
        }
        other => panic!("unexpected log event: {other:?}"),
    }
    assert_eq!(core.hold_tx_error_suppressed(), 0);
    assert_eq!(core.last_hold_tx_error_delivered, Some(t1));

    // 3. Subsequent error 20 ms later (within 1 s of delivered t1) IS throttled cleanly.
    let t2 = t1 + Duration::from_millis(20);
    core.log_stopped_hold_output_failed_throttled(t2, false, "tx err #3");
    state.drain_retired_states(&mut core, t2);
    assert!(safety_log_rx.pop().is_err(), "error within 1 s of delivered event must stay throttled");
    assert_eq!(core.hold_tx_error_suppressed(), 1);

    // 4. Delayed recovery (R2 Major 1): past 1 s (t3 = t1 + 1050 ms), downstream ring is full
    //    -> rejected (total 2). Consumer drains much later at t4 = t3 + 1200 ms with NO
    //    intervening hold error -> retry delivers with diagnostic `logged_at == t3`, AND
    //    starts the new 1 s throttle window at acceptance time `t4` so a new error 20 ms later
    //    at `t4 + 20 ms` IS throttled (no back-to-back burst!).
    state.safety_log_tx.push(SafetyLogEvent::GravityCompRampComplete).unwrap();
    state.safety_log_tx.push(SafetyLogEvent::GravityCompRampComplete).unwrap();
    let t3 = t1 + Duration::from_millis(1050);
    core.log_stopped_hold_output_failed_throttled(t3, true, "tx err #4");
    state.drain_retired_states(&mut core, t3);
    assert_eq!(core.hold_tx_error_suppressed(), 2);
    assert_eq!(core.last_hold_tx_error_log, Some(t1), "rolled back to last delivered t1");
    assert!(safety_log_rx.pop().is_ok());
    assert!(safety_log_rx.pop().is_ok());
    let t4 = t3 + Duration::from_millis(1200);
    state.drain_retired_states(&mut core, t4);
    match safety_log_rx.pop().expect("retained retry must flush as soon as downstream ring drains") {
        SafetyLogEvent::StoppedHoldOutputFailed { partial, suppressed, message, logged_at } => {
            assert!(partial);
            assert_eq!(suppressed, 1, "1 emitted + 1 suppressed == 2 exact occurrences (t2 + t3)");
            assert_eq!(message.as_str(), "tx err #4");
            assert_eq!(logged_at, t3, "event retains original occurrence timestamp for diagnostics");
        }
        other => panic!("unexpected log event: {other:?}"),
    }
    assert_eq!(core.hold_tx_error_suppressed(), 0);
    assert_eq!(core.last_hold_tx_error_log, Some(t4), "throttle window must start at retry acceptance t4");
    assert_eq!(core.last_hold_tx_error_delivered, Some(t4));
    // New error 20 ms after retry acceptance (`t4 + 20 ms`) MUST be throttled!
    let t5 = t4 + Duration::from_millis(20);
    core.log_stopped_hold_output_failed_throttled(t5, false, "tx err #5");
    state.drain_retired_states(&mut core, t5);
    assert!(safety_log_rx.pop().is_err(), "error 20 ms after delayed retry acceptance must be throttled");
    assert_eq!(core.hold_tx_error_suppressed(), 1);

    // 5. Production macro reclaim forwarding: fill downstream `reclaim_macro_tx` (cap 2) +
    //    local `retired_macro_runs` (cap 8) -> admission backpressures -> drain downstream ->
    //    forwarding frees local slots -> admission resumes!
    for _ in 0..10 {
        let ep = core.safety.epoch_id();
        let stamp = core.current_admission_stamp();
        let admitted = core.check_admission(stamp).unwrap();
        let _ = SupervisorInner::begin_sequence_action(admitted, None, ep).expect("admit macro");
        core.request_macro_stop();
        state.drain_retired_states(&mut core, t5);
    }
    assert!(!core.can_admit_macro_run(), "2 in reclaim_macro_tx + 8 in retired_macro_runs == saturated");
    let ep = core.safety.epoch_id();
    {
        let stamp = core.current_admission_stamp();
        let admitted = core.check_admission(stamp).unwrap();
        assert!(
            SupervisorInner::begin_sequence_action(admitted, None, ep).is_err(),
            "admission must backpressure when full"
        );
    }
    // Off-thread consumer drains `reclaim_macro_rx` -> next drain forwards -> admission resumes!
    assert!(reclaim_macro_rx.pop().is_ok());
    assert!(reclaim_macro_rx.pop().is_ok());
    state.drain_retired_states(&mut core, t5);
    assert!(core.can_admit_macro_run());
    {
        let stamp = core.current_admission_stamp();
        let admitted = core.check_admission(stamp).unwrap();
        assert!(SupervisorInner::begin_sequence_action(admitted, None, ep).is_ok());
    }

    // 6. R3 Major 4 (single-sink throttle enforcement): even if an extra
    //    `StoppedHoldOutputFailed` enters the inline ring within 1 s of the last accepted
    //    delivery (`t4`), `forward_deferred_safety_logs` enforces `window_ready` at the single
    //    push site so two events are NEVER accepted within one driver-clock second!
    let t6 = t4 + Duration::from_millis(500);
    let mut msg = crate::safety::BoundedText::<160>::empty();
    msg.push_str("tx err #6");
    assert!(core.safety.log_stopped_hold_output_failed(false, 0, msg, t6));
    state.drain_retired_states(&mut core, t6);
    assert!(
        safety_log_rx.pop().is_err(),
        "single-sink gate must never accept a second hold error within 1 s of delivered t4"
    );
    assert_eq!(core.hold_tx_error_suppressed(), 2, "t5 (1) + t6 (1) must be conserved");

    // 7. R3 Major 5 (lossless shutdown when downstream `safety_log_tx` remains full):
    //    fill `safety_log_tx` to capacity and advance past 1 s, run final drain + shutdown
    //    handoff -> exact pending aggregate (2 occurrences => suppressed == 1) transfers to
    //    `shutdown_hold_error` so `OffThreadSinks` emits it without losing any count!
    state.safety_log_tx.push(SafetyLogEvent::GravityCompRampComplete).unwrap();
    state.safety_log_tx.push(SafetyLogEvent::GravityCompRampComplete).unwrap();
    let t7 = t4 + Duration::from_millis(1200);
    state.drain_retired_states(&mut core, t7);
    assert_eq!(core.hold_tx_error_suppressed(), 2, "full ring keeps exact count pending");
    state.flush_pending_hold_error_for_shutdown(&mut core);
    assert_eq!(core.hold_tx_error_suppressed(), 0);
    let shutdown_ev = state
        .shutdown_hold_error
        .lock()
        .unwrap()
        .take()
        .expect("shutdown handoff must capture pending hold error when ring is full");
    match shutdown_ev {
        SafetyLogEvent::StoppedHoldOutputFailed { partial, suppressed, message, logged_at } => {
            assert!(!partial);
            assert_eq!(suppressed, 1, "1 emitted + 1 suppressed == 2 exact pending occurrences");
            assert_eq!(message.as_str(), "tx err #6");
            assert_eq!(logged_at, t6);
        }
        other => panic!("unexpected shutdown handoff event: {other:?}"),
    }

    // 8. Round 4 non-blocking teardown handoff: when `shutdown_hold_error` is contended,
    //    `flush_pending_hold_error_for_shutdown` MUST NOT block `armd-control`; it uses
    //    `try_lock()` and records a counted drop on both `core.safety_log_ring_dropped` and
    //    `state.stats.safety_log_dropped`.
    let t8 = t7 + Duration::from_millis(1200);
    let mut msg8 = crate::safety::BoundedText::<160>::empty();
    msg8.push_str("tx err #8");
    assert!(core.safety.log_stopped_hold_output_failed(false, 0, msg8, t8));
    state.drain_retired_states(&mut core, t8);
    assert_eq!(core.hold_tx_error_suppressed(), 1);
    let ring_dropped_before = core.safety_log_ring_dropped;
    let stats_dropped_before = state.stats.safety_log_dropped.load(Ordering::Relaxed);
    {
        let lock = Arc::clone(&state.shutdown_hold_error);
        let _held = lock.lock().unwrap();
        state.flush_pending_hold_error_for_shutdown(&mut core);
    }
    assert_eq!(core.hold_tx_error_suppressed(), 0);
    assert_eq!(core.safety_log_ring_dropped, ring_dropped_before + 1);
    assert_eq!(
        state.stats.safety_log_dropped.load(Ordering::Relaxed),
        stats_dropped_before + 1
    );
    assert!(state.shutdown_hold_error.lock().unwrap().is_none());
}

#[test]
fn saturated_estop_and_reclaim_rings_retain_retired_fault_and_offload_on_drain_or_exit() {
    let mut core = SupervisorInner::new(crate::model::ArmConfig::rebot_dm());
    core.safety.set_off_thread_reclaim(true);
    // Consume 1 slot from `fault_arc_pool` so `drain_retired_states` wants to replenish it,
    // then clear back to `Idle` and drain the retired arc off-thread.
    core.safety.trigger_fault(crate::safety::FaultReason::ThermalTrip {
        joint_idx: 0,
        temperature: 95.0,
        limit: 85.0,
    });
    let _ = core.safety.clear_fault_bounded().unwrap();
    while let Some(a) = core.safety.pop_retired_state_arc() { drop(a); }
    assert!(core.safety.fault_arc_pool_len() < FAULT_ARC_POOL_CAPACITY);

    let (mut estop_ack_tx, mut estop_ack_rx) = RingBuffer::<EstopAck>::new(2);
    let (mut reclaim_state_tx, mut reclaim_state_rx) = RingBuffer::<Arc<SafetyState>>::new(2);
    let (reclaim_stop_tx, _reclaim_stop_rx) = RingBuffer::<RetiredStopPayloads>::new(2);
    let (reclaim_traj_tx, mut reclaim_traj_rx) =
        RingBuffer::<crate::motion::ActiveTrajectory>::new(2);
    let (reclaim_macro_tx, _reclaim_macro_rx) =
        RingBuffer::<crate::macro_action::MacroRun>::new(2);
    #[cfg(feature = "policy-runtime")]
    let (reclaim_policy_tx, _reclaim_policy_rx) =
        RingBuffer::<crate::policy_runtime::PolicyRun>::new(2);
    let (mut reclaim_return_tx, reclaim_return_rx) = RingBuffer::<Arc<SafetyState>>::new(2);
    let (safety_log_tx, _safety_log_rx) = RingBuffer::<SafetyLogEvent>::new(2);
    let (_, maint_req_rx) = RingBuffer::<MaintRequest>::new(2);
    let (maint_rep_tx, _) = RingBuffer::<MaintReply>::new(2);
    let (persist_job_tx, _) = RingBuffer::<PendingZeroCheckPersist>::new(2);
    let (_, persist_cmd_rx) = RingBuffer::<PersistCmd>::new(2);
    let (persist_rep_tx, _) = RingBuffer::<PersistReply>::new(PERSIST_REP_CAPACITY);
    let (offload_reclaim_tx, mut offload_reclaim_rx) =
        RingBuffer::<OffloadReclaim>::new(OFFLOAD_RECLAIM_CAPACITY);

    // Fill both `estop_ack_tx` and `reclaim_state_tx` to 100% capacity.
    for g in 1..=2 {
        estop_ack_tx
            .push(EstopAck { first_gen: g, last_gen: g, state: Arc::new(SafetyState::EStop), epoch: g })
            .unwrap();
        reclaim_state_tx.push(Arc::new(SafetyState::Idle)).unwrap();
    }
    assert!(estop_ack_tx.is_full());
    assert!(reclaim_state_tx.is_full());

    let estop_overflow_gen = Arc::new(AtomicU64::new(0));
    let (_, _, _, stop_requests) = ReleaseEngine::new(BootId(1), Capacities::default());
    let mut state = ControlState {
        shutdown_committed: false,
        deferred_shutdown: None,
        control_stop: Arc::new(AtomicBool::new(false)),
        lifecycle: Arc::new(LifecycleControl::new(Arc::new(crate::rt_core::safe_hold::SafeHoldControl::new()))),
        stop_requests,
        estop_ack_tx,
        estop_overflow_gen: estop_overflow_gen.clone(),
        reclaim_state_tx,
        reclaim_stop_tx,
        reclaim_traj_tx,
        reclaim_macro_tx,
        #[cfg(feature = "policy-runtime")]
        reclaim_policy_tx,
        reclaim_return_rx,
        safety_log_tx,
        shutdown_hold_error: Arc::new(Mutex::new(None)),
        stats: Arc::new(ExecutorStats::default()),
        maint_req_rx,
        maint_rep_tx,
        pending_maint_reply: None,
        persist_job_tx,
        persist_cmd_rx,
        persist_rep_tx,
        watchdog_plan_rx: RingBuffer::<WatchdogParkPlan>::new(2).1,
        last_woken_watchdog_park: None,
        pending_persist_reply: None,
        retained_persist_job: None,
        offload_reclaim_tx,
        persist_wake: thread::current(),
        persist_granted: None,
        persist_awaiting_publish: None,
        persist_official_untouched: Arc::new(AtomicBool::new(false)),
        publish_timed_out_action: Arc::new(AtomicU64::new(0)),
        next_persist_req: 0,
        disconnect_code_buf: None,
        disconnect_msg_buf: None,
        sat_msg_buf: None,
        hooks: PersistTestHooks::default(),
    };

    // Queue two retired sole-ref Fault acks (not equal to `core.safety.state()`, which is Idle).
    let fault_a = Arc::new(SafetyState::Fault(crate::safety::FaultReason::Other("sole-a".into())));
    let weak_a = Arc::downgrade(&fault_a);
    let fault_b = Arc::new(SafetyState::Fault(crate::safety::FaultReason::Other("sole-b".into())));
    let weak_b = Arc::downgrade(&fault_b);
    core.pending_estop_acks.push_back(EstopAck { first_gen: 10, last_gen: 10, state: fault_a, epoch: 10 });
    core.pending_estop_acks.push_back(EstopAck { first_gen: 11, last_gen: 11, state: fault_b, epoch: 11 });

    // Both rings full: overflow watermark advances, neither sole-ref Fault is dropped on RT.
    state.emit_estop_ack_if_advanced(&mut core);
    assert_eq!(estop_overflow_gen.load(Ordering::Acquire), 10);
    assert_eq!(core.pending_estop_acks.len(), 2);
    assert!(weak_a.upgrade().is_some(), "sole-ref fault_a must not drop while both rings are full");
    assert!(weak_b.upgrade().is_some(), "sole-ref fault_b must not drop while both rings are full");

    // Free 1 slot in `reclaim_state_rx`: fault_a moves to `reclaim_state_tx`, fault_b stays queued.
    let _ = reclaim_state_rx.pop().unwrap();
    state.emit_estop_ack_if_advanced(&mut core);
    assert_eq!(core.pending_estop_acks.len(), 1);
    assert_eq!(estop_overflow_gen.load(Ordering::Acquire), 11);
    assert!(weak_a.upgrade().is_some(), "fault_a must stay alive in reclaim_state_tx");
    assert!(weak_b.upgrade().is_some(), "fault_b must stay alive in pending_estop_acks");

    // With `reclaim_state_tx` full, `fault_arc_pool` below capacity, and `formatted_fault_arc_pool`
    // full, push a uniquely-owned (`strong_count == 1, weak_count == 0`), empty, pre-sized
    // `Other` slot so `return_fault_arc` passes the ownership check and rejects strictly on the
    // full target variant pool — verifying it stays queued while `reclaim_state_tx` is full
    // and forwards the exact `Arc` pointer to `reclaim_state_rx` once a slot opens.
    assert_eq!(core.safety.formatted_fault_arc_pool_len(), FORMATTED_FAULT_ARC_POOL_CAPACITY);
    let rejected_ret = Arc::new(SafetyState::Fault(crate::safety::FaultReason::Other(
        String::with_capacity(crate::safety::SAFETY_LOG_TEXT_CAPACITY),
    )));
    let rejected_ptr = Arc::as_ptr(&rejected_ret);
    reclaim_return_tx.push(rejected_ret).unwrap();
    state.drain_retired_states(&mut core, Instant::now());
    assert_eq!(reclaim_return_tx.slots(), 1, "rejected return must stay queued while reclaim_state_tx is full");

    // Free 1 slot in `reclaim_state_rx`: `drain_retired_states` pops the rejected return and
    // forwards the exact same `Arc` into `reclaim_state_tx` (not dropped on RT).
    let _ = reclaim_state_rx.pop().unwrap();
    state.drain_retired_states(&mut core, Instant::now());
    assert_eq!(reclaim_return_tx.slots(), 2, "rejected return popped once reclaim_state_tx had a free slot");

    // Clean-exit drain while both rings remain full moves fault_b into lock-free `offload_reclaim_tx`.
    state.drain_estop_and_retired_stopped(&mut core, Instant::now());
    assert!(core.pending_estop_acks.is_empty());
    assert!(weak_b.upgrade().is_some(), "fault_b must stay alive until off-thread drain");

    // Off-thread drain observes the exact forwarded `rejected_ptr` and drops all arcs cleanly.
    let mut saw_rejected_ptr = false;
    while let Ok(a) = estop_ack_rx.pop() { drop(a); }
    while let Ok(a) = reclaim_state_rx.pop() {
        if Arc::as_ptr(&a) == rejected_ptr {
            saw_rejected_ptr = true;
        }
        drop(a);
    }
    while let Ok(t) = reclaim_traj_rx.pop() { drop(t); }
    while let Ok(item) = offload_reclaim_rx.pop() { drop(item); }
    assert!(saw_rejected_ptr, "variant-rejected return Arc must reach outbound reclaim_state_rx");
    assert!(weak_a.upgrade().is_none(), "fault_a dropped off-thread");
    assert!(weak_b.upgrade().is_none(), "fault_b dropped off-thread");
}

#[test]
fn saturated_persist_and_maint_reply_rings_backpressure_and_hand_off_at_exit() {
    let mut core = SupervisorInner::new(crate::model::ArmConfig::rebot_dm());
    let (mut maint_req_tx, maint_req_rx) = RingBuffer::<MaintRequest>::new(2);
    let (mut maint_rep_tx, mut maint_rep_rx) = RingBuffer::<MaintReply>::new(2);
    let (estop_ack_tx, _) = RingBuffer::<EstopAck>::new(2);
    let (reclaim_state_tx, _) = RingBuffer::<Arc<SafetyState>>::new(2);
    let (reclaim_stop_tx, _) = RingBuffer::<RetiredStopPayloads>::new(2);
    let (reclaim_traj_tx, _) = RingBuffer::<crate::motion::ActiveTrajectory>::new(2);
    let (reclaim_macro_tx, _) = RingBuffer::<crate::macro_action::MacroRun>::new(2);
    #[cfg(feature = "policy-runtime")]
    let (reclaim_policy_tx, _) = RingBuffer::<crate::policy_runtime::PolicyRun>::new(2);
    let (_reclaim_return_tx, reclaim_return_rx) = RingBuffer::<Arc<SafetyState>>::new(2);
    let (safety_log_tx, _safety_log_rx) = RingBuffer::<SafetyLogEvent>::new(2);
    let (persist_job_tx, _) = RingBuffer::<PendingZeroCheckPersist>::new(2);
    let (mut persist_cmd_tx, persist_cmd_rx) = RingBuffer::<PersistCmd>::new(2);
    let (mut persist_rep_tx, mut persist_rep_rx) = RingBuffer::<PersistReply>::new(PERSIST_REP_CAPACITY);
    let (mut offload_reclaim_tx, mut offload_reclaim_rx) = RingBuffer::<OffloadReclaim>::new(2);

    // Fill `maint_rep_tx` to full (2/2), `persist_rep_tx` to slots() == 1 (7/8),
    // and `offload_reclaim_tx` to full (2/2) to exercise retained-job fallback.
    for id in 1..=2 {
        maint_rep_tx
            .push(MaintReply {
                id,
                result: MaintenanceResult::ProbeReturned,
                returned_offsets: None,
                returned_probe: None,
                returned_driver_config_error: None,
                returned_pending: None,
                returned_samples: None,
                returned_baseline: None,
                returned_planning: None,
            })
            .unwrap();
    }
    for _ in 0..(PERSIST_REP_CAPACITY - 1) {
        persist_rep_tx.push(PersistReply::Done {
            _returned_policy: None, _returned_jaw: None, _returned_code: None,
            _returned_msg: None, _returned_warning: None, _returned_probe: None,
        }).unwrap();
    }
    assert_eq!(persist_rep_tx.slots(), 1);
    for _ in 0..2 {
        offload_reclaim_tx.push(OffloadReclaim::Buf(String::new())).unwrap();
    }
    assert!(offload_reclaim_tx.is_full());

    let maint_probe_dropped = Arc::new(AtomicBool::new(false));
    let persist_probe_dropped = Arc::new(AtomicBool::new(false));
    let rejected_probe_dropped = Arc::new(AtomicBool::new(false));
    struct FlagDrop(Arc<AtomicBool>);
    impl Drop for FlagDrop { fn drop(&mut self) { self.0.store(true, Ordering::SeqCst); } }

    maint_req_tx.push(MaintRequest::new(
        99,
        MaintenanceOp::ProbeOwnedPayload { payload: Box::new(FlagDrop(maint_probe_dropped.clone())) },
    )).unwrap();
    let queued_snapshot = MaintRequest::new(100, MaintenanceOp::PlanningSnapshot);
    let queued_storage = queued_snapshot.planning_storage.as_ref().unwrap().measured.as_ptr();
    maint_req_tx.push(queued_snapshot).unwrap();
    persist_cmd_tx.push(PersistCmd::Reserve {
        action_id: 1,
        base_revision: 0,
        lease_owner: None,
        connection_id: 0,
        estop_epoch: 1,
        stop_gen: 0,
        deadline: Instant::now() + Duration::from_secs(5),
        new_policy: crate::model::GripperPolicy::rebot_dm(),
        jaw_opening: None,
        probe: Some(Box::new(FlagDrop(persist_probe_dropped.clone()))),
        code_buf: String::with_capacity(32),
        msg_buf: String::with_capacity(64),
    }).unwrap();

    let (engine, _, _, stop_requests) = ReleaseEngine::new(BootId(1), Capacities::default());
    let ctx = engine.ctx(Instant::now());
    let mut state = ControlState {
        shutdown_committed: false,
        deferred_shutdown: None,
        control_stop: Arc::new(AtomicBool::new(false)),
        lifecycle: Arc::new(LifecycleControl::new(Arc::new(crate::rt_core::safe_hold::SafeHoldControl::new()))),
        stop_requests,
        estop_ack_tx,
        estop_overflow_gen: Arc::new(AtomicU64::new(0)),
        reclaim_state_tx,
        reclaim_stop_tx,
        reclaim_traj_tx,
        reclaim_macro_tx,
        #[cfg(feature = "policy-runtime")]
        reclaim_policy_tx,
        reclaim_return_rx,
        safety_log_tx,
        shutdown_hold_error: Arc::new(Mutex::new(None)),
        stats: Arc::new(ExecutorStats::default()),
        maint_req_rx,
        maint_rep_tx,
        pending_maint_reply: None,
        persist_job_tx,
        persist_cmd_rx,
        persist_rep_tx,
        watchdog_plan_rx: RingBuffer::<WatchdogParkPlan>::new(2).1,
        last_woken_watchdog_park: None,
        pending_persist_reply: None,
        retained_persist_job: None,
        offload_reclaim_tx,
        persist_wake: thread::current(),
        persist_granted: None,
        persist_awaiting_publish: None,
        persist_official_untouched: Arc::new(AtomicBool::new(false)),
        publish_timed_out_action: Arc::new(AtomicU64::new(0)),
        next_persist_req: 0,
        disconnect_code_buf: Some(String::with_capacity(64)),
        disconnect_msg_buf: Some(String::with_capacity(160)),
        sat_msg_buf: Some(String::with_capacity(160)),
        hooks: PersistTestHooks::default(),
    };

    // Under saturation: neither maint nor persist pops or drops its payload.
    let mut flags = 0u32;
    let mut req_id = 0u64;
    let maint_now = Instant::now();
    let mut maint_budget = crate::rt_core::budget::ReleaseBudget::for_release(
        1,
        maint_now,
        maint_now + Duration::from_millis(20),
    );
    state.service_one_maintenance(&mut core, &ctx, &mut maint_budget, 1, &mut flags, &mut req_id, Duration::from_millis(20));
    state.service_persistence(&mut core, &ctx);
    assert!(!maint_probe_dropped.load(Ordering::SeqCst), "maint payload must not drop under full reply ring");
    assert!(!persist_probe_dropped.load(Ordering::SeqCst), "persist payload must not drop when slots() < 2");

    // Saturated persist job rejection NEVER writes an unsolicited PersistReply onto `persist_rep_tx`:
    // when `offload_reclaim_tx` is also full, it retains the job until a slot opens.
    let sample_job = PendingZeroCheckPersist {
        action_id: 7,
        offset_rad: 0.01,
        base_revision: 0,
        connection_id: 0,
        lease_owner: None,
        estop_epoch: 1,
        stop_gen: 0,
        deadline: Instant::now() + Duration::from_secs(5),
        ctx: Box::new(crate::supervisor::ZeroCheckPersistContext {
            path: std::path::PathBuf::from("/tmp/armd-unused-test.json"),
            jaw_opening: None,
            stale: None,
            tool_id: "stock".into(),
            tool_config_digest: String::new(),
            active_tool_is_stock: true,
            base_gripper_policy: Some(crate::model::GripperPolicy::rebot_dm()),
            gripper_limit: None,
            operator_auth: None,
            sat_msg_buf: String::with_capacity(64),
        }),
    };
    state.reject_saturated_persist_job(
        &mut core,
        sample_job,
        Some(Box::new(FlagDrop(rejected_probe_dropped.clone()))),
    );
    assert_eq!(state.persist_rep_tx.slots(), 1, "rejected persist job must never touch persist_rep_tx");
    assert!(state.retained_persist_job.is_some(), "full offload_reclaim_tx must retain rejected job");
    assert!(!rejected_probe_dropped.load(Ordering::SeqCst), "rejected job probe must not drop on RT");

    // Draining offload_reclaim_rx lets flush_retained_persist hand off the rejected job off-thread.
    while let Ok(item) = offload_reclaim_rx.pop() { drop(item); }
    state.flush_retained_persist(&core);
    assert!(state.retained_persist_job.is_none());
    assert!(!rejected_probe_dropped.load(Ordering::SeqCst), "rejected job probe must remain alive until off-thread drain");
    while let Ok(item) = offload_reclaim_rx.pop() { drop(item); }
    assert!(rejected_probe_dropped.load(Ordering::SeqCst), "rejected job probe must drop off-thread");

    // Swap in a full-sized offload ring and fill the last slot of `persist_rep_tx` so exit drain
    // spills into `offload_reclaim_tx` without dropping anything on RT.
    let (full_offload_tx, mut full_offload_rx) =
        RingBuffer::<OffloadReclaim>::new(OFFLOAD_RECLAIM_CAPACITY);
    state.offload_reclaim_tx = full_offload_tx;
    state.persist_rep_tx.push(PersistReply::Done {
        _returned_policy: None, _returned_jaw: None, _returned_code: None,
        _returned_msg: None, _returned_warning: None, _returned_probe: None,
    }).unwrap();
    assert!(state.persist_rep_tx.is_full());
    let ctx = ops::CommitCtx { arm: core.core.id(), boot: BootId(0), now: Instant::now(), stop_generation: 0 };
    let pending_snapshot = core.planning_snapshot(&ctx);
    let pending_storage = pending_snapshot.measured.as_ptr();
    state.pending_maint_reply = Some(MaintReply {
        id: 98,
        result: MaintenanceResult::PlanningSnapshot(pending_snapshot),
        returned_offsets: None,
        returned_probe: None,
        returned_driver_config_error: None,
        returned_pending: None,
        returned_samples: None,
        returned_baseline: None,
        returned_planning: None,
    });
    state.drain_maintenance_stopped();
    state.drain_persistence_stopped(&core);
    assert!(!maint_probe_dropped.load(Ordering::SeqCst), "maint payload must stay alive in offload_reclaim_tx");
    assert!(!persist_probe_dropped.load(Ordering::SeqCst), "persist payload must stay alive in offload_reclaim_tx");

    // Off-thread drain drops everything cleanly.
    while let Ok(r) = maint_rep_rx.pop() { drop(r); }
    while let Ok(r) = persist_rep_rx.pop() { drop(r); }
    let mut retired_snapshots = Vec::new();
    while let Ok(item) = full_offload_rx.pop() {
        if let OffloadReclaim::MaintReply(reply) = item {
            assert!(matches!(reply.result, MaintenanceResult::Stopped));
            if let Some(snapshot) = reply.returned_planning {
                retired_snapshots.push((reply.id, snapshot.measured.as_ptr(), snapshot.measured.len()));
            }
        }
    }
    assert_eq!(retired_snapshots, [(98, pending_storage, core.config.dof), (100, queued_storage, 0)]);
    assert!(maint_probe_dropped.load(Ordering::SeqCst));
    assert!(persist_probe_dropped.load(Ordering::SeqCst));
}

#[tokio::test]
async fn saturated_shutdown_retires_excess_samples_in_the_reserved_reply_slot() {
    use crate::diagnostics::alloc::{snapshot_counts, time_this_thread};
    use crate::gripper_baseline::MoveSamples;
    use crate::gripper_calib::executor::MOVE_SAMPLES_SPARE_LIMIT;

    let mut core = SupervisorInner::new(crate::model::ArmConfig::rebot_dm());
    core.move_samples_spares = (0..=MOVE_SAMPLES_SPARE_LIMIT)
        .map(|_| MoveSamples::default())
        .collect();
    core.move_samples_spares[MOVE_SAMPLES_SPARE_LIMIT].push(-1.0, 0.5, 0.3);

    let (maint_req_tx, maint_req_rx) = RingBuffer::new(MAINT_QUEUE_CAPACITY);
    let (maint_rep_tx, maint_rep_rx) = RingBuffer::new(MAINT_QUEUE_CAPACITY);
    let exited = Arc::new(AtomicBool::new(false));
    let client = MaintClient::new(
        maint_req_tx,
        maint_rep_rx,
        exited.clone(),
        crate::rt_core::publish::state_channel(7).1,
    );
    let mut calls = Vec::new();
    for _ in 1..MAINT_QUEUE_CAPACITY {
        let mut call = Box::pin(client.call_async(MaintenanceOp::BaselineGeneration));
        assert!(futures_util::poll!(&mut call).is_pending());
        calls.push(call);
    }
    assert_eq!(client.inner.lock().unwrap().in_flight, 15);
    assert!(matches!(
        client.call_async(MaintenanceOp::BaselineGeneration).await,
        Err(OwnerError::QueueFull)
    ));

    let (_engine, _, _, stop_requests) = ReleaseEngine::new(BootId(1), Capacities::default());
    let mut state = ControlState {
        shutdown_committed: false,
        deferred_shutdown: None,
        control_stop: Arc::new(AtomicBool::new(false)),
        lifecycle: Arc::new(LifecycleControl::new(Arc::new(crate::rt_core::safe_hold::SafeHoldControl::new()))),
        stop_requests,
        estop_ack_tx: RingBuffer::new(2).0,
        estop_overflow_gen: Arc::new(AtomicU64::new(0)),
        reclaim_state_tx: RingBuffer::new(2).0,
        reclaim_stop_tx: RingBuffer::new(2).0,
        reclaim_traj_tx: RingBuffer::new(2).0,
        reclaim_macro_tx: RingBuffer::new(2).0,
        #[cfg(feature = "policy-runtime")]
        reclaim_policy_tx: RingBuffer::new(2).0,
        reclaim_return_rx: RingBuffer::new(2).1,
        safety_log_tx: RingBuffer::new(2).0,
        shutdown_hold_error: Arc::new(Mutex::new(None)),
        stats: Arc::new(ExecutorStats::default()),
        maint_req_rx,
        maint_rep_tx,
        pending_maint_reply: None,
        persist_job_tx: RingBuffer::new(2).0,
        persist_cmd_rx: RingBuffer::new(2).1,
        persist_rep_tx: RingBuffer::new(PERSIST_REP_CAPACITY).0,
        watchdog_plan_rx: RingBuffer::new(2).1,
        last_woken_watchdog_park: None,
        pending_persist_reply: None,
        retained_persist_job: None,
        offload_reclaim_tx: RingBuffer::new(OFFLOAD_RECLAIM_CAPACITY).0,
        persist_wake: thread::current(),
        persist_granted: None,
        persist_awaiting_publish: None,
        persist_official_untouched: Arc::new(AtomicBool::new(false)),
        publish_timed_out_action: Arc::new(AtomicU64::new(0)),
        next_persist_req: 0,
        disconnect_code_buf: Some(String::with_capacity(64)),
        disconnect_msg_buf: Some(String::with_capacity(160)),
        sat_msg_buf: Some(String::with_capacity(160)),
        hooks: PersistTestHooks::default(),
    };

    // Run the owner exit drains on a dedicated thread. Return the state so dropping
    // the rest of the fixture is outside the measured interval.
    let (_state, core, delta) = thread::spawn(move || {
        let now = Instant::now();
        let ((state, core), delta) = crate::rt_core::rt_gate::measure_marked_release(
            "saturated shutdown retirement",
            || {
                state.drain_maintenance_stopped();
                assert_eq!(state.maint_rep_tx.slots(), 1);
                state.drain_estop_and_retired_stopped(&mut core, now);
                ((state, core), true)
            },
        );
        (state, core, delta)
    })
    .join()
    .unwrap();
    delta.assert_clean();
    assert!(core.move_samples_spares.is_empty());

    {
        let mut inner = client.inner.lock().unwrap();
        let chunk = inner.rep_rx.read_chunk(MAINT_QUEUE_CAPACITY).unwrap();
        let (head, tail) = chunk.as_slices();
        let retirement = tail.last().or_else(|| head.last()).unwrap();
        assert_eq!(retirement.id, 0);
        assert!(matches!(retirement.result, MaintenanceResult::Stopped));
        let samples = retirement.returned_samples.as_ref().unwrap();
        assert_eq!(samples.len(), MOVE_SAMPLES_SPARE_LIMIT + 1);
        assert_eq!(samples[MOVE_SAMPLES_SPARE_LIMIT].len(), 1);
        // Dropping an uncommitted read chunk leaves the replies for the real consumer.
    }

    exited.store(true, Ordering::Release);
    time_this_thread();
    let before = snapshot_counts();
    client.drain_replies();
    assert!(snapshot_counts().delta_since(before).dealloc >= (MOVE_SAMPLES_SPARE_LIMIT + 2) as u64);
    assert_eq!(client.inner.lock().unwrap().in_flight, 0);
    for call in calls {
        assert!(matches!(call.await, Err(OwnerError::Stopped)));
    }
}
