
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

/// Jog-fence lock proof:
/// 1. Under `ControlThreadGuard` + `ReleaseGuard` on an exclusive RT owner, the r3 RT paths
///    (`jog_gen_now`, `jog_admit`, `bump_jog_gen_rt`, `matching_abort_class_rt`, `publish_rt`),
///    consumption (accept, `JOG_ENDED`, `MODEL_STALE`, `STOPPED`, `INVALID_JOG`, non-jog supersede),
///    stepping (`jog_echo`), releases (`jog_ended`, `MOTION_TIMEOUT`, `DIRTY_JUMP`), and
///    `fill_observation` touch zero `RtGuardedMutex` / `RtGuardedRwLock` locks.
/// 2. On the live `armd-control` RT executor (`DamiaoArmDriver<FakeBus>`) while the detached
///    legacy `SupervisorLock` writer is held on another OS thread throughout, streaming jog frames,
///    off-RT `jog_fence().request_abort()`, timeout release, and Stop perform strictly ZERO
///    `SupervisorLock` / `RtGuarded*` lock attempts while updating `jog_gen`, `jog_cause`,
///    `jog_echo`, and `stop_generation` live.
#[test]
fn rt_executor_jog_fence_consume_step_release_and_observation_zero_locks() {
    use armd::model::ArmObservation;
    use armd::rt_core::broker::BootId;
    use armd::rt_core::ids::ArmId;
    use armd::rt_core::jog_fence::OffRtAbortClass;
    use armd::rt_core::mailbox::{PolicyValidityBounds, Submitted, TargetFrame, MAX_DOF};
    use armd::rt_core::ops::{CommitCtx, CoreOps};
    use armd::rt_core::rt_gate::thread_rt_lock_attempts;
    use armd::supervisor::targets::servo_stream;
    use armd::SupervisorInner;

    run_bounded_fixture(Duration::from_secs(10), "jog_fence_zero_locks", |deadline| {
        // Part A: In-thread ControlThreadGuard + ReleaseGuard on exclusive RT owner (0 RtGuarded* locks).
        {
            let limits = dm_limits();
            let bus = FakeBus::new(&limits);
            bus.with(|s| {
                s.immediate_replies = true;
                s.push_all_feedback();
            });
            let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
                .with_joint_limits(limits)
                .unwrap();
            drv.read_joint_states().unwrap();
            drv.check_mapping_ranges();
            let mut inner = SupervisorInner::new(ArmConfig {
                lease_timeout_ms: 600_000,
                ..ArmConfig::rebot_dm()
            })
            .with_driver(Box::new(drv));
            inner.driver = Some(inner.driver.take().unwrap().into_exclusive().ok().unwrap());
            inner.rt_executor_owned = true;
            inner.tick(0.02);
            {
                let st = inner.current_admission_stamp();
                let adm = inner.check_admission(st).unwrap();
                SupervisorInner::enable_torque(adm).unwrap();
            }
            let gen = inner.acquire_lease("conn-lock-proof").unwrap();
            {
                let st = inner.current_admission_stamp();
                let adm = inner.check_admission(st).unwrap();
                SupervisorInner::authorize_servo_stream(adm, gen).unwrap();
            }
            inner.prewarm_rt_buffers();
            inner.prewarm_observation_slots();
            let mut obs = ArmObservation::blank_rt();
            inner.fill_observation(0.0, &mut obs);

            let hash = inner.core.hub().kin_model().active_kin_hash();
            inner.core.hub().kin_model().set_hash_for_test(hash);
            let fence = inner.core.hub().jog_fence().clone();
            let ep = inner.safety.epoch_id();
            let rev = inner.workspace_revision;
            let now = Instant::now();
            let dl = now + Duration::from_secs(5);
            let mut q = [0.0f32; MAX_DOF];
            q[..7].copy_from_slice(&inner.commanded_positions);
            q[0] += 0.02;

            let mk = |seq: u64, kh: u64, armed: u64, jseq: u32, sg: u64, d: Instant| TargetFrame {
                arm: ArmId::LOCAL,
                boot: BootId(1),
                stream: servo_stream(gen),
                seq,
                authority: Authority {
                    lease_generation: gen,
                    epoch: ep,
                    stop_generation: sg,
                    config_revision: rev,
                    parent_generation: 0,
                },
                policy_generation: 0,
                input_at: now,
                vision_at: None,
                vision_frame_id: None,
                deadline: d,
                dof: 7,
                q,
                replaceable: true,
                kin_hash: kh,
                jog_armed: armed,
                jog_seq: jseq,
            };

            // Publish once so JogFence holds `(a_abort, gen)`, then queue a lock-free off-RT
            // `request_abort` BEFORE entering the zero-lock RT window.
            let _ = inner.publish_at(0.0, 1, false);
            let a_abort = fence.current();
            assert!(fence.request_abort(gen, a_abort, OffRtAbortClass::BacklogFull));

            // Prepare Feetech supervisor fixture BEFORE entering the zero-lock RT window.
            let ft_cfg = ArmConfig::from_profile_file(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/profiles/so_arm101.json"
            ))
            .unwrap();
            let mut ft_inner = SupervisorInner::new(ft_cfg);
            ft_inner.rt_executor_owned = true;
            ft_inner.lease_enabled = false;
            ft_inner.tick(0.02);
            ft_inner.is_torqued = true;
            ft_inner.torque_intent = armd::supervisor::TorqueIntent::On;
            ft_inner.safety.set_torque(true).unwrap();
            ft_inner.commanded_positions.fill(0.0);
            ft_inner.measured_positions.fill(0.0);
            ft_inner.target_positions.fill(0.0);
            ft_inner.bump_motion_config_revision();
            let ft_hash = ft_inner.core.hub().kin_model().active_kin_hash();
            assert_ne!(ft_hash, 0);
            ft_inner.core.hub().kin_model().set_hash_for_test(ft_hash);
            ft_inner.core.authorize_stream(armd::rt_core::mailbox::TargetAuthority {
                stream: Some(servo_stream(0)),
                ..armd::rt_core::mailbox::TargetAuthority::default()
            });
            let _ = ft_inner.publish_at(0.0, 1, false);
            let ft_armed = ft_inner.core.hub().jog_fence().current();
            let mut ft_q = [0.0f32; MAX_DOF];
            ft_q[0] = 0.05;
            let mut ft_frame = mk(10, ft_hash, ft_armed, 1, 0, dl);
            ft_frame.stream = servo_stream(0);
            ft_frame.authority.lease_generation = 0;
            ft_frame.authority.epoch = ft_inner.safety.epoch_id();
            ft_frame.authority.config_revision = ft_inner.workspace_revision;
            ft_frame.dof = 6;
            ft_frame.q = ft_q;

            let hub = inner.core.hub().clone();
            let read_latest_off_rt = || {
                let h = Arc::clone(&hub);
                thread::spawn(move || h.latest().expect("published snapshot"))
                    .join()
                    .unwrap()
            };

            let _rt_thread = ControlThreadGuard::enter();
            let _release = ReleaseGuard::enter();
            let locks_before = thread_rt_lock_attempts();
            let ctx0 = CommitCtx { arm: ArmId::LOCAL, boot: BootId(1), now, stop_generation: 0 };

            // 1. Direct `publish_at` BEFORE `tick_control` consumes the pending off-RT abort
            //    (`BacklogFull`), proving `publish_at` reconciles `jog_fence` and publishes with 0 locks.
            let _ = inner.publish_at(0.01, 2, false);
            assert_eq!(thread_rt_lock_attempts(), locks_before);
            let a0 = a_abort + 1;
            let snap_abort = read_latest_off_rt();
            assert_eq!(
                (snap_abort.obs.jog_gen, snap_abort.obs.jog_cause.code.as_str()),
                (a0, "BACKLOG_FULL")
            );
            assert_eq!(fence.current(), a0);

            // 2. Accept and step an active jog target (`tick_control`), then call `publish_at`
            //    directly inside the active RT guards to prove active `jog_echo` publishes with 0 locks.
            assert!(inner.consume_target_frame_with_validity(&mk(1, hash, a0, 2, 0, dl), PolicyValidityBounds::default(), &ctx0).is_ok());
            inner.tick_control(0.02);
            let _ = inner.publish_at(0.02, 3, false);
            assert_eq!(thread_rt_lock_attempts(), locks_before);
            let snap_active = read_latest_off_rt();
            assert_eq!(snap_active.obs.jog_gen, a0);
            assert_eq!(snap_active.obs.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((a0, 2)));
            inner.fill_observation(0.02, &mut obs);
            assert_eq!(obs.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((a0, 2)));

            // `jog_admit` seq-regression refusal (`INVALID_JOG`, advancing a0 -> a0 + 1)
            assert_eq!(inner.consume_target_frame_with_validity(&mk(2, hash, a0, 1, 0, dl), PolicyValidityBounds::default(), &ctx0).unwrap_err().code, "INVALID_JOG");
            inner.fill_observation(0.025, &mut obs);
            assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (a0 + 1, "INVALID_JOG"));

            // `jog_admit` stale armed (`JOG_ENDED`), `MODEL_STALE`, `STOPPED`
            let a_ms = fence.current();
            assert_eq!(inner.consume_target_frame_with_validity(&mk(3, hash, a_ms + 99, 2, 0, dl), PolicyValidityBounds::default(), &ctx0).unwrap_err().code, "JOG_ENDED");
            assert_eq!(inner.consume_target_frame_with_validity(&mk(4, hash ^ 1, a_ms, 3, 0, dl), PolicyValidityBounds::default(), &ctx0).unwrap_err().code, "MODEL_STALE");
            let ctx1 = CommitCtx { arm: ArmId::LOCAL, boot: BootId(1), now, stop_generation: 1 };
            assert_eq!(inner.consume_target_frame_with_validity(&mk(5, hash, a_ms + 1, 4, 0, dl), PolicyValidityBounds::default(), &ctx1).unwrap_err().code, "STOPPED");

            // jog_ended release
            inner.tick_control(0.02);
            assert!(inner.servo_target.is_none());

            // non-jog supersede
            let a1 = fence.current();
            assert!(inner.consume_target_frame_with_validity(&mk(6, hash, a1, 5, 0, dl), PolicyValidityBounds::default(), &ctx0).is_ok());
            assert!(inner.consume_target_frame_with_validity(&mk(7, 0, 0, 0, 0, dl), PolicyValidityBounds::default(), &ctx0).is_ok());
            inner.fill_observation(0.036, &mut obs);
            assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (a1 + 1, "SUPERSEDED"));

            // timeout release + dirty-jump release + observation fill
            let a2 = fence.current();
            let ctx_past = CommitCtx { arm: ArmId::LOCAL, boot: BootId(1), now: now - Duration::from_millis(215), stop_generation: 0 };
            assert!(inner.consume_target_frame_with_validity(&mk(8, hash, a2, 6, 0, ctx_past.now + Duration::from_millis(5)), PolicyValidityBounds::default(), &ctx_past).is_ok());
            inner.tick_control(0.02);
            inner.fill_observation(0.038, &mut obs);
            assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (a2 + 1, "MOTION_TIMEOUT"));

            let a3 = fence.current();
            assert!(inner.consume_target_frame_with_validity(&mk(9, hash, a3, 7, 0, dl), PolicyValidityBounds::default(), &ctx0).is_ok());
            inner.servo_target.as_mut().unwrap()[0] = inner.commanded_positions[0] + 0.45;
            inner.tick_control(0.02);
            inner.fill_observation(0.04, &mut obs);
            assert_eq!(obs.jog_gen, a3 + 1);
            assert_eq!(obs.jog_cause.code.as_str(), "DIRTY_JUMP");

            // r4 lock-free `publish_rt(gen, lease)` (via `set_jog_gen_for_test`) + `request_abort(lease, armed, class)` + `applied_stop_gen()`
            let a4 = fence.current();
            inner.set_jog_gen_for_test(a4);
            assert!(fence.request_abort(gen, a4, OffRtAbortClass::SubmitRefused));
            inner.tick_control(0.02);
            inner.fill_observation(0.045, &mut obs);
            assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (a4 + 1, "SUBMIT_REFUSED"));
            // 3. Apply Stop (`authorized_stop` + `sync_stop_generation` via `CoreOps::apply_stop_at`)
            //    and call `publish_at` directly inside the active RT guards, proving `STOPPED` +
            //    bumped `jog_gen` publish with 0 lock attempts.
            let a_before_stop = fence.current();
            CoreOps::apply_stop_at(&mut inner, 1, now);
            let _ = inner.publish_at(0.05, 4, false);
            assert_eq!(thread_rt_lock_attempts(), locks_before);
            let snap_stop = read_latest_off_rt();
            assert_eq!(snap_stop.obs.stop_generation, 1);
            assert_eq!(snap_stop.rt.stop_generation, 1);
            assert_eq!(snap_stop.obs.jog_gen, a_before_stop + 1);
            assert_eq!(snap_stop.obs.jog_cause.code.as_str(), "STOPPED");

            // r6 Feetech self-describing jog echo & lifecycle clearing under zero-lock RT guard
            assert!(ft_inner
                .consume_target_frame_with_validity(&ft_frame, PolicyValidityBounds::default(), &ctx0)
                .is_ok());
            ft_inner.tick_control(0.02);
            let _ = ft_inner.publish_at(0.02, 2, false);
            assert_eq!(thread_rt_lock_attempts(), locks_before);
            let mut ft_obs = ArmObservation::blank_rt();
            ft_inner.fill_observation(0.02, &mut ft_obs);
            assert_eq!(ft_obs.jog_echo.map(|e| (e.armed, e.driven_seq, e.positions().len())), Some((ft_armed, 1, 6)));
            CoreOps::apply_stop_at(&mut ft_inner, 1, now);
            let _ = ft_inner.publish_at(0.04, 3, false);
            ft_inner.fill_observation(0.04, &mut ft_obs);
            assert!(ft_obs.jog_echo.is_none());
            assert_eq!(thread_rt_lock_attempts(), locks_before);
        }

        // Part B: Live `armd-control` executor thread with detached SupervisorLock writer held throughout.
        {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            let mut cfg = ArmConfig::rebot_dm();
            cfg.lease_timeout_ms = 600_000;
            let limits = dm_limits();
            let bus = FakeBus::new(&limits);
            bus.with(|b| {
                b.immediate_replies = true;
                b.push_all_feedback();
            });
            let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
                .with_joint_limits(limits)
                .unwrap();
            drv.read_joint_states().unwrap();
            drv.check_mapping_ranges();

            let sup = Arc::new(ArmSupervisor::new(cfg));
            let handle = rt.block_on(async {
                sup.set_driver(Box::new(drv)).await;
                sup.start_executor_with_hooks(
                    ExecutorConfig::for_tests(Duration::from_millis(10)),
                    PersistTestHooks::default(),
                )
                .await
                .unwrap()
            });
            assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);

            let lease_gen = rt.block_on(async {
                use armd::rt_core::requests::lease::{ConnectionHandle, LeaseOutcome};
                let conn = ConnectionHandle::try_new(1, "connection:1").unwrap();
                handle.open_connection_async(conn.id()).await.unwrap().unwrap();
                match sup.acquire_lease_ws(conn, "lock-proof", 1).await.unwrap() {
                    LeaseOutcome::Granted { generation, .. } => generation,
                    other => panic!("expected lease grant, got {other:?}"),
                }
            });

            // Enable torque through RT broker before holding the detached writer.
            wait_until_deadline(deadline, "lease snapshot ready", || {
                sup.hub().latest().is_some_and(|s| s.owner.lease_generation == lease_gen)
            });
            let init_snap = sup.hub().latest().unwrap();
            {
                let mut b = handle.broker().lock().unwrap();
                b.submit(
                    ClientId(1),
                    2,
                    Authority {
                        lease_generation: lease_gen,
                        epoch: init_snap.obs.epoch_id,
                        stop_generation: 0,
                        config_revision: init_snap.owner.config_revision,
                        parent_generation: 0,
                    },
                    Instant::now() + Duration::from_secs(5),
                    armd::rt_core::broker::Submit::Transition(TransitionOp::TorqueOn),
                )
                .unwrap();
            }
            wait_until_deadline(deadline, "arm torqued on RT executor", || {
                sup.hub().latest().is_some_and(|s| s.obs.is_torqued)
            });

            // Hold detached legacy SupervisorLock writer on another OS thread throughout!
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

            wait_until_deadline(deadline, "active kin_hash published", || {
                sup.hub().kin_model().active_kin_hash() != 0 && sup.hub().latest().is_some()
            });
            let snap0 = sup.hub().latest().unwrap();
            let hash = sup.hub().kin_model().active_kin_hash();
            let armed0 = snap0.obs.jog_gen;
            let ep = snap0.obs.epoch_id;
            let mut q = [0.0f32; MAX_DOF];
            q[..7].copy_from_slice(&snap0.obs.commanded_positions);
            q[0] += 0.05;
            let boot = handle.broker().lock().unwrap().boot();
            let now = Instant::now();
            let frame = TargetFrame {
                arm: ArmId::LOCAL,
                boot,
                stream: servo_stream(lease_gen),
                seq: 1,
                authority: Authority {
                    lease_generation: lease_gen,
                    epoch: ep,
                    stop_generation: 0,
                    config_revision: snap0.owner.config_revision,
                    parent_generation: 0,
                },
                policy_generation: 0,
                input_at: now,
                vision_at: None,
                vision_frame_id: None,
                deadline: now + Duration::from_secs(5),
                dof: 7,
                q,
                replaceable: true,
                kin_hash: hash,
                jog_armed: armed0,
                jog_seq: 1,
            };
            assert!(matches!(
                handle.target_writer().lock().unwrap().submit(frame),
                Submitted::Accepted | Submitted::Coalesced { .. }
            ));

            wait_until_deadline(deadline, "RT steps jog target and emits jog_echo", || {
                sup.hub().latest().is_some_and(|s| {
                    s.obs.jog_echo.is_some_and(|e| e.armed == armed0 && e.driven_seq == 1)
                })
            });

            // Off-RT jog abort request releases retained target on next RT read without touching SupervisorLock.
            assert!(sup.hub().jog_fence().request_abort(
                lease_gen,
                armed0,
                OffRtAbortClass::BacklogFull,
            ));
            let armed1 = armed0 + 1;
            wait_until_deadline(deadline, "RT publishes aborted jog_gen", || {
                sup.hub().latest().is_some_and(|s| {
                    s.obs.jog_gen == armed1
                        && s.obs.jog_cause.code.as_str() == "BACKLOG_FULL"
                        && s.obs.jog_echo.is_none()
                })
            });

            // Submit a second active jog target at `armed1 = armed0 + 1`, `jog_seq = 1`,
            // wait for RT to publish active `jog_echo`, then trigger Stop while active.
            let snap1 = sup.hub().latest().unwrap();
            let mut q2 = [0.0f32; MAX_DOF];
            q2[..7].copy_from_slice(&snap1.obs.commanded_positions);
            q2[0] += 0.05;
            let now2 = Instant::now();
            let frame2 = TargetFrame {
                arm: ArmId::LOCAL,
                boot,
                stream: servo_stream(lease_gen),
                seq: 2,
                authority: Authority {
                    lease_generation: lease_gen,
                    epoch: ep,
                    stop_generation: 0,
                    config_revision: snap1.owner.config_revision,
                    parent_generation: 0,
                },
                policy_generation: 0,
                input_at: now2,
                vision_at: None,
                vision_frame_id: None,
                deadline: now2 + Duration::from_secs(5),
                dof: 7,
                q: q2,
                replaceable: true,
                kin_hash: hash,
                jog_armed: armed1,
                jog_seq: 1,
            };
            assert!(matches!(
                handle.target_writer().lock().unwrap().submit(frame2),
                Submitted::Accepted | Submitted::Coalesced { .. }
            ));
            wait_until_deadline(deadline, "RT steps second jog target and emits jog_echo", || {
                sup.hub().latest().is_some_and(|s| {
                    s.obs.jog_echo.is_some_and(|e| e.armed == armed1 && e.driven_seq == 1)
                })
            });

            // Trigger Stop while the second jog target is active and verify stop_generation,
            // jog_gen, STOPPED cause, and cleared jog_echo publish without SupervisorLock.
            assert_eq!(handle.stop_requests().request(), 1);
            wait_until_deadline(deadline, "RT applies Stop and advances jog_gen", || {
                sup.hub().latest().is_some_and(|s| {
                    s.obs.stop_generation == 1
                        && s.obs.jog_gen > armed1
                        && s.obs.jog_cause.code.as_str() == "STOPPED"
                        && s.obs.jog_echo.is_none()
                })
            });

            assert_eq!(
                sup.inner().control_thread_attempts(),
                0,
                "RT control thread must perform strictly 0 SupervisorLock attempts on jog fence paths"
            );

            hold_stop.store(true, Ordering::Release);
            holder.join().unwrap();
            handle.stop_and_join();
        }
    });
}
