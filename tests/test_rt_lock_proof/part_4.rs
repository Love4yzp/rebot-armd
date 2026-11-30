
/// M4 lock-proof:
/// 1. Under `DriverSlot::Exclusive` (production `armd-control`) with `ControlThreadGuard` +
///    `ReleaseGuard`, RT disable dispatch and disable polling never touch any mutex (`0` attempts).
/// 2. Under `DriverSlot::Legacy` with a contended driver mutex on another OS thread, RT disable
///    dispatch and disable polling use non-blocking `try_lock`, count skips in
///    `TxDiagnostics::disable_lock_contended`, and escalate at N=25 skips.
#[test]
fn r11_m4_rt_disable_dispatch_and_polling_never_block_on_driver_mutex() {
    use armd::diagnostics::tick::{
        disable_contention_escalations_count, disable_lock_contended_count,
        reset_disable_contention_escalations, reset_disable_lock_contended, TickStats,
    };
    use armd::rt_core::broker::{BootId, CommandKind, Descriptor, Stamp};
    use armd::rt_core::ids::ArmId;
    use armd::rt_core::ops::{CommitCtx, CoreOps, ServiceBudget, TorqueProgress};
    use armd::safety::StopPolicy;
    use armd::transport::MockClock;
    use armd::SupervisorInner;

    run_bounded_fixture(Duration::from_secs(5), "r11_m4_disable_lock_proof", |_deadline| {
        let build_ready_at_rest = |exclusive: bool| {
            let clock = MockClock::new();
            let bus = FakeBus::with_clock(&dm_limits(), clock.clone());
            bus.with(|s| {
                s.immediate_replies = true;
                s.push_all_feedback();
            });
            let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(dm_limits())
                .unwrap();
            drv.read_joint_states().unwrap();
            drv.check_mapping_ranges();
            let mut inner = SupervisorInner::new(ArmConfig {
                lease_timeout_ms: 600_000,
                ..ArmConfig::rebot_dm()
            })
            .with_driver(Box::new(drv));
            if exclusive {
                inner.driver = Some(inner.driver.take().unwrap().into_exclusive().ok().unwrap());
            }
            inner.rt_executor_owned = true;
            inner.lease_enabled = false;
            inner.register_live_connection(1).unwrap();
            inner.tick(0.02);
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::enable_torque(admitted).unwrap();
            inner.apply_stop_policy(StopPolicy::EStopLatch);

            // Clear 20 ms settle and collect K=3 rest samples.
            clock.advance(Duration::from_millis(25));
            for step in 0..3 {
                if step > 0 {
                    clock.advance(Duration::from_millis(10));
                }
                bus.with(|s| s.push_all_feedback());
                inner.tick(0.02);
            }
            (inner, clock)
        };

        // Part A: Exclusive RT owner under ControlThreadGuard + ReleaseGuard — zero mutexes.
        {
            let (mut inner, clock) = build_ready_at_rest(true);
            let _rt_thread = ControlThreadGuard::enter();
            let _release = ReleaseGuard::enter();
            let now = clock.now();
            let cctx = CommitCtx {
                arm: ArmId(1),
                boot: BootId(1),
                now,
                stop_generation: 0,
            };
            let desc = Descriptor {
                stamp: Stamp {
                    arm: ArmId(1),
                    boot: BootId(1),
                    request: RequestId(1),
                    client: ClientId(1),
                    client_seq: 1,
                    authority: Authority {
                        lease_generation: 0,
                        epoch: inner.safety.epoch_id(),
                        stop_generation: 0,
                        config_revision: 0,
                        parent_generation: 0,
                    },
                    deadline: now + Duration::from_secs(5),
                },
                kind: CommandKind::Transition(TransitionOp::TorqueOff),
            };
            assert!(inner.commit_transition(&desc, TransitionOp::TorqueOff, &cctx).is_ok());
            assert!(inner.torque_transition_pending());
            let budget = ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20));
            let poll = inner.poll_hardware(&budget);
            assert!(matches!(poll.torque, Some(Ok(TorqueProgress::Pending { .. } | TorqueProgress::Done))));
            assert!(inner.driver.as_ref().unwrap().is_exclusive());
        }

        // Part B: Legacy owner with contended mutex — non-blocking try_lock + N=25 escalation.
        {
            let (mut inner, clock) = build_ready_at_rest(false);

            // 1. Contended RT disable DISPATCH: never blocks, returns DRIVER_BUSY, counts contention.
            reset_disable_lock_contended();
            reset_disable_contention_escalations();
            inner.with_contended_driver_for_test(|core| {
                let now = clock.now();
                let cctx = CommitCtx {
                    arm: ArmId(1),
                    boot: BootId(1),
                    now,
                    stop_generation: 0,
                };
                let desc = Descriptor {
                    stamp: Stamp {
                        arm: ArmId(1),
                        boot: BootId(1),
                        request: RequestId(1),
                        client: ClientId(1),
                        client_seq: 1,
                        authority: Authority {
                            lease_generation: 0,
                            epoch: core.safety.epoch_id(),
                            stop_generation: 0,
                            config_revision: 0,
                            parent_generation: 0,
                        },
                        deadline: now + Duration::from_secs(5),
                    },
                    kind: CommandKind::Transition(TransitionOp::TorqueOff),
                };
                let t0 = Instant::now();
                let res = core.commit_transition(&desc, TransitionOp::TorqueOff, &cctx);
                assert_eq!(res, Err("DRIVER_BUSY"));
                assert!(
                    t0.elapsed() < Duration::from_millis(20),
                    "M4: contended RT disable dispatch must never block"
                );
                assert_eq!(disable_lock_contended_count(), 1);
                assert_eq!(TickStats::default().snapshot().tx.disable_lock_contended, 1);
            });

            // 2. Uncontended dispatch starts Pending disable repeats; then contended RT disable POLLING
            //    never blocks and escalates at N=25 consecutive skips.
            let now = clock.now();
            let cctx = CommitCtx {
                arm: ArmId(1),
                boot: BootId(1),
                now,
                stop_generation: 0,
            };
            let desc = Descriptor {
                stamp: Stamp {
                    arm: ArmId(1),
                    boot: BootId(1),
                    request: RequestId(2),
                    client: ClientId(1),
                    client_seq: 2,
                    authority: Authority {
                        lease_generation: 0,
                        epoch: inner.safety.epoch_id(),
                        stop_generation: 0,
                        config_revision: 0,
                        parent_generation: 0,
                    },
                    deadline: now + Duration::from_secs(5),
                },
                kind: CommandKind::Transition(TransitionOp::TorqueOff),
            };
            assert!(inner.commit_transition(&desc, TransitionOp::TorqueOff, &cctx).is_ok());
            assert!(inner.torque_transition_pending());

            reset_disable_lock_contended();
            reset_disable_contention_escalations();
            inner.with_contended_driver_for_test(|core| {
                let budget = ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20));
                for skip in 1..=armd::STOPPED_HOLD_CONTENTION_ESCALATE_SKIPS {
                    let t0 = Instant::now();
                    let poll = core.poll_hardware(&budget);
                    assert!(
                        t0.elapsed() < Duration::from_millis(20),
                        "M4: contended RT disable poll #{skip} must never block"
                    );
                    assert!(matches!(poll.torque, Some(Ok(TorqueProgress::Pending { .. }))));
                    assert_eq!(disable_lock_contended_count(), u64::from(skip));
                }
                assert_eq!(disable_contention_escalations_count(), 1);
                let snap = TickStats::default().snapshot();
                assert_eq!(snap.tx.disable_lock_contended, u64::from(armd::STOPPED_HOLD_CONTENTION_ESCALATE_SKIPS));
                assert_eq!(snap.tx.disable_contention_escalations, 1);
                assert!(core.safety.has_latched_fault_code(armd::FaultCode::HardwareFault));
            });
        }
    });
}

/// Shadow PR1 lock proof: with `torque_shadow_enabled = true` on the production RT executor
/// (`DamiaoArmDriver<FakeBus>`), while the detached legacy `SupervisorLock` writer is held on
/// another OS thread AND an off-thread reader continuously polls `torque_shadow_diagnostics()`,
/// `armd-control` performs strictly ZERO `SupervisorLock` attempts, advances publications, and
/// publishes live `owner == Executor` shadow diagnostics.
#[test]
fn rt_executor_torque_shadow_on_zero_locks_and_diagnostics_readable() {
    run_bounded_fixture(Duration::from_secs(10), "torque_shadow_zero_locks", |deadline| {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        let mut cfg = ArmConfig::rebot_dm();
        cfg.torque_shadow_enabled = true;
        let limits = dm_limits();
        let bus = FakeBus::new(&limits);
        bus.with(|bus| bus.immediate_replies = true);
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
            .with_joint_limits(limits)
            .unwrap();
        drv.check_mapping_ranges();
        let sup = Arc::new(ArmSupervisor::new(cfg));
        rt.block_on(async {
            sup.set_driver(Box::new(drv)).await;
            sup.start_dispatcher().unwrap();
        });
        let handle = rt
            .block_on(sup.start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(10)),
                PersistTestHooks::default(),
            ))
            .unwrap();
        assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);

        // Hold the detached legacy SupervisorLock writer on a separate OS thread throughout!
        let hold_stop = Arc::new(AtomicBool::new(false));
        let hold_ready = Arc::new(AtomicBool::new(false));
        let sup_hold = Arc::clone(&sup);
        let hs = Arc::clone(&hold_stop);
        let hr = Arc::clone(&hold_ready);
        let holder = thread::spawn(move || {
            let _w = sup_hold.inner().blocking_write();
            hr.store(true, Ordering::Release);
            while !hs.load(Ordering::Acquire) {
                thread::sleep(Duration::from_millis(2));
            }
        });
        wait_until_deadline(deadline, "detached writer held", || {
            hold_ready.load(Ordering::Acquire)
        });

        let start_seq = sup.hub().latest().map_or(0, |s| s.meta.seq);
        let mut saw_shadow_events = false;
        wait_until_deadline(deadline, "RT advances with shadow ON and writer held", || {
            let d = sup.torque_shadow_diagnostics();
            if d.enabled && d.owner == armd::torque::shadow::ShadowOwner::Executor && d.events_processed > 0 {
                saw_shadow_events = true;
            }
            let seq = sup.hub().latest().map_or(0, |s| s.meta.seq);
            saw_shadow_events && seq >= start_seq + 5
        });

        assert_eq!(
            sup.inner().control_thread_attempts(),
            0,
            "RT control thread must perform strictly 0 SupervisorLock attempts with torque shadow ON"
        );
        let diag = sup.torque_shadow_diagnostics();
        assert!(diag.enabled);
        assert_eq!(diag.owner, armd::torque::shadow::ShadowOwner::Executor);
        assert!(diag.events_processed > 0);
        assert_eq!(diag.taxonomy.invariant_violation, 0);

        hold_stop.store(true, Ordering::Release);
        holder.join().unwrap();
        handle.stop_and_join();
        // Verify off-thread reclamation of `ShadowRuntimeInner` allocations retired on `armd-control` exit (M19).
        sup.torque_shadow_hub().drain_now();
        assert!(
            sup.torque_shadow_hub().test_retired_reclaimed_count() >= 1,
            "ShadowRuntimeInner must be retired lock-free on armd-control exit and reclaimed off-thread"
        );
    });
}
