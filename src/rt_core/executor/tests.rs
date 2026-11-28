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
    assert_eq!(RtOwner::from_var(Some("legacy")).unwrap(), RtOwner::Legacy);
    assert_eq!(RtOwner::from_var(Some("executor")).unwrap(), RtOwner::Executor);
    assert!(RtOwner::from_var(Some("unknown")).is_err());

    // Precedence: CLI `--owner` > `ARMD_RT_OWNER` > `arm.armd_owner` > `Auto`.
    assert_eq!(
        RequestedRtOwner::resolve(None, None, None).unwrap(),
        (RequestedRtOwner::Auto, OwnerSource::Default)
    );
    assert_eq!(
        RequestedRtOwner::resolve(None, None, Some("legacy")).unwrap(),
        (RequestedRtOwner::Legacy, OwnerSource::Config)
    );
    assert_eq!(
        RequestedRtOwner::resolve(None, Some("executor"), Some("legacy")).unwrap(),
        (RequestedRtOwner::Executor, OwnerSource::Env)
    );
    assert_eq!(
        RequestedRtOwner::resolve(Some("legacy"), Some("executor"), Some("executor")).unwrap(),
        (RequestedRtOwner::Legacy, OwnerSource::Cli)
    );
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

    // Auto resolves to Executor for rebot-dm and mock; Legacy (with reason) for all other followers.
    let dm = ArmConfig::rebot_dm();
    for qualified in ["rebot-dm", "mock"] {
        let res = resolve_startup_owner(None, None, None, qualified, &dm).unwrap();
        assert_eq!(res.effective, RtOwner::Executor, "{qualified}");
        assert_eq!(res.reason, OwnerReason::AutoQualified, "{qualified}");
        assert!(res.fallback_detail.is_none());
    }
    for fallback in ["sim", "so-arm101", "so-arm100", "rebot-rs", "fashionstar", "star-arm102"] {
        let res = resolve_startup_owner(None, None, None, fallback, &ArmConfig::default()).unwrap();
        assert_eq!(res.effective, RtOwner::Legacy, "{fallback}");
        assert_eq!(res.reason, OwnerReason::AutoFallbackUnqualifiedFollower, "{fallback}");
        assert!(res.fallback_detail.as_deref().unwrap().contains(fallback));

        let err = validate_startup_owner(RtOwner::Executor, fallback).unwrap_err();
        assert!(err.contains(fallback), "error must name follower {fallback}: {err}");
        assert!(err.contains("rebot-dm"), "error must state qualified followers: {err}");
    }

    // MIT-configured profile: Auto falls back to Legacy; explicit Executor is refused.
    let mut mit_cfg = ArmConfig::rebot_dm();
    if let Some(jt) = mit_cfg.joint_tracking.as_mut() {
        jt.enabled = true;
        jt.joints[0].strategy = crate::model::TrackingStrategy::Mit;
    }
    let auto_mit = resolve_startup_owner(None, None, None, "rebot-dm", &mit_cfg).unwrap();
    assert_eq!(auto_mit.effective, RtOwner::Legacy);
    assert_eq!(auto_mit.reason, OwnerReason::AutoFallbackMitProfile);
    assert!(auto_mit.fallback_detail.as_deref().unwrap().contains("MIT"));

    let explicit_mit_err =
        resolve_startup_owner(Some("executor"), None, None, "rebot-dm", &mit_cfg).unwrap_err();
    assert!(explicit_mit_err.contains("MIT"), "{explicit_mit_err}");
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
