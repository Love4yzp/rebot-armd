use armd::rt_core::broker::{ParkContinuationSubmission, ParkContinuationSubmitError};
use armd::rt_core::requests::lease::{
    ConnectionHandle, LeaseAcquire, LeaseOutcome, LeaseRelease, LeaseRequest,
};

#[derive(Clone, Copy, Debug)]
enum ContinuationCase {
    Complete,
    Driverless,
    CachedFeedback { with_sequences: bool },
    PlannerFailed,
    Revoked,
    StopOvertakes,
    ExpiresBeforeCommit,
    WorkerDisappears,
    WorkerPlannerFailed,
    LeaseReleased,
    EStopOvertakes,
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn managed_park_continuation_uses_post_rearm_snapshot_and_one_terminal() {
    for case in [
        ContinuationCase::Complete,
        ContinuationCase::Driverless,
        ContinuationCase::PlannerFailed,
        ContinuationCase::Revoked,
        ContinuationCase::StopOvertakes,
        ContinuationCase::ExpiresBeforeCommit,
        ContinuationCase::WorkerDisappears,
    ] {
        managed_park_case(case).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn managed_park_continuation_rejects_queued_work_and_reclaims_capacity() {
    for case in [
        ContinuationCase::WorkerPlannerFailed,
        ContinuationCase::LeaseReleased,
        ContinuationCase::EStopOvertakes,
    ] {
        managed_park_case(case).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn managed_park_continuation_waits_for_new_feedback_on_each_axis() {
    for with_sequences in [true, false] {
        managed_park_case(ContinuationCase::CachedFeedback { with_sequences }).await;
    }
}

async fn managed_park_case(case: ContinuationCase) {
    let period = Duration::from_millis(5);
    let period_ns = period.as_nanos() as u64;
    let clock = ScriptedClock::new();
    let (mut driver, knobs) = MotionTestDriver::new(
        vec![0.4, 0.2],
        Duration::from_millis(12),
        Duration::from_millis(4),
        Some(clock.clone()),
    );
    if let ContinuationCase::CachedFeedback { with_sequences } = case {
        driver.report_feedback_sequences = with_sequences;
    }
    let driverless = matches!(case, ContinuationCase::Driverless);
    let sup = ArmSupervisor::new(parkable_2dof_config());
    let sup = Arc::new(if driverless { sup } else { sup.with_driver(Box::new(driver)) });
    let with_lease = matches!(case, ContinuationCase::LeaseReleased);
    let handle = if with_lease {
        sup.set_lease_enabled(true).await;
        start_scripted_executor_with_lease_policy(&sup, period, clock.clone(), true).await
    } else {
        start_scripted_executor(&sup, period, clock.clone(), true).await
    };
    let broker = handle.broker();
    let connection = ConnectionHandle::from_ws_id(1).unwrap();
    clock.run_steps(period_ns, 2);
    let lease_generation = if with_lease {
        let acquire = broker.lock().unwrap().submit(
            ClientId(1),
            0,
            auth_from_hub(&sup, &handle),
            clock.now() + Duration::from_secs(5),
            Submit::Lease(LeaseRequest::Acquire(LeaseAcquire {
                connection,
                label: armd::model::HolderLabel::new("managed Park test"),
                has_label: true,
            })),
        ).unwrap();
        clock.run_steps(period_ns, 1);
        let replies = drain_replies(&handle);
        let [Reply::Lease {
            request,
            outcome: LeaseOutcome::Granted { generation, .. },
            ..
        }] = replies.as_slice() else {
            panic!("expected lease grant, got {replies:?}");
        };
        assert_eq!(*request, acquire);
        assert_ne!(*generation, 0);
        *generation
    } else {
        0
    };
    submit_enable_and_wait(&sup, &handle, &clock, period_ns, 1);

    let done = Arc::new(AtomicBool::new(false));
    let drive_clock = {
        let (done, clock) = (Arc::clone(&done), Arc::clone(&clock));
        tokio::task::spawn_blocking(move || {
            while !done.load(Ordering::Acquire) {
                clock.run_steps(period_ns, 1);
                std::thread::sleep(Duration::from_millis(1));
            }
        })
    };
    let _ = sup.trigger_e_stop().await;
    let clear = handle.clear_fault_async().await;
    done.store(true, Ordering::Release);
    drive_clock.await.unwrap();
    clear.unwrap().expect("clear fault");
    clock.run_steps(period_ns, 2);

    let expected_q0 = if driverless {
        0.0
    } else if matches!(case, ContinuationCase::CachedFeedback { .. }) {
        0.4
    } else {
        *knobs.nudge_q0_on_enable.lock().unwrap() = Some(0.55);
        0.55
    };
    let hub = sup.hub();
    let held = hub.latest().unwrap();
    let config = hub.motion_config().unwrap();
    let mut deadline = clock.base
        + Duration::from_nanos(clock.state.lock().unwrap().limit_ns)
        + Duration::from_millis(100);
    if matches!(case, ContinuationCase::WorkerPlannerFailed) {
        // The real worker also enforces this deadline on its off-RT blocking task.
        deadline = deadline.max(Instant::now() + Duration::from_secs(5));
    }
    let initial = MotionPlanSnapshot::from_published(&held, Arc::clone(&config))
        .unwrap()
        .with_deadline(deadline);
    let plan = req::prepare_motion(&initial, &MotionRequest::park()).unwrap();
    let request = broker
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            if with_lease { 0 } else { 2 },
            auth_from_hub(&sup, &handle),
            deadline,
            Submit::InstallManagedPark(&|slot| req::stage_park(slot, &plan.slot)),
        )
        .unwrap();
    clock.run_steps(period_ns, 1);
    let parent_replies = drain_replies(&handle);
    let action = parent_replies
        .iter().copied()
        .find_map(|reply| match reply {
            Reply::Ack {
                request: r,
                action: Some(action),
                ..
            } if r == request => Some(action),
            _ => None,
        })
        .unwrap_or_else(|| panic!("{case:?}: expected parent ACK, got {parent_replies:?}"));
    let waiting = hub.latest().unwrap().rt.owner.park_continuation.unwrap();
    assert_eq!(waiting.action_id, action.0);
    if driverless {
        assert_eq!(waiting.phase, ParkContinuationPhase::WaitingFeedback);
    } else {
        assert_eq!(waiting.phase, ParkContinuationPhase::WaitingRearm);
    }
    assert_eq!(waiting.broker.unwrap().ready_snapshot_seq, None);
    assert_eq!(waiting.deadline, deadline);

    if matches!(case, ContinuationCase::CachedFeedback { .. }) {
        // Freeze the driver cache before rearm completes. Step 2 can run in
        // the completion release, so freezing after publication can keep a
        // sample that was already collected after the watermark.
        knobs.cached_feedback_mask.store(0b11, Ordering::Relaxed);
        let completed = (0..12).find_map(|_| {
            clock.run_steps(period_ns, 1);
            let snap = hub.latest().unwrap();
            snap.rt.owner.park_continuation
                .filter(|c| c.phase == ParkContinuationPhase::WaitingFeedback)
                .map(|_| snap)
        }).expect("rearm completed");
        assert!(completed.rt.owner.feedback_valid);
        let mut release = completed.rt.owner.control_release_seq;
        for cached in [0b11, 0b10] {
            knobs.cached_feedback_mask.store(cached, Ordering::Relaxed);
            clock.run_steps(period_ns, 1);
            let later = hub.latest().unwrap();
            assert!(later.rt.owner.control_release_seq > release);
            assert!(later.rt.owner.feedback_valid, "cached sample must still be valid");
            let continuation = later.rt.owner.park_continuation.unwrap();
            assert_eq!(continuation.phase, ParkContinuationPhase::WaitingFeedback);
            assert_eq!(continuation.broker.unwrap().ready_snapshot_seq, None);
            release = later.rt.owner.control_release_seq;
        }
        knobs.cached_feedback_mask.store(0, Ordering::Relaxed);
    }

    let ready = (0..12)
        .find_map(|_| {
            clock.run_steps(period_ns, 1);
            let snap = hub.latest().unwrap();
            snap.rt
                .owner
                .park_continuation
                .filter(|c| c.broker.unwrap().ready_snapshot_seq.is_some())
                .map(|_| snap)
        })
        .expect("post-rearm feedback");
    let cont = ready.rt.owner.park_continuation.unwrap();
    let binding = cont.broker.unwrap();
    assert_eq!(cont.phase, ParkContinuationPhase::ReadyForPlan);
    assert_eq!(binding.ready_snapshot_seq, Some(ready.meta.seq));
    assert!((ready.obs.positions[0] - expected_q0).abs() < 1e-4);
    let snapshot = MotionPlanSnapshot::from_published(&ready, config)
        .unwrap()
        .with_deadline(deadline);
    let planned = req::prepare_motion(&snapshot, &MotionRequest::park()).unwrap();
    assert!((planned.slot.measured_start[0] - expected_q0).abs() < 1e-4);
    let write = |slot: &mut PlanSlot| req::stage_park_continuation(slot, action.0, &planned.slot);
    let install = || ParkContinuationSubmission::Install {
        measured_snapshot_seq: ready.meta.seq,
        write: &write,
    };

    let before = ready.obs.commanded_positions.clone();
    let unexpected_before = broker.lock().unwrap().stats().unexpected;
    let mut lease_release = None;
    let mut steps = 0;
    match case {
        ContinuationCase::Complete | ContinuationCase::Driverless | ContinuationCase::CachedFeedback { .. } => {
            clock.run_steps(period_ns, 1);
            let repeated = hub.latest().unwrap().rt.owner.park_continuation.unwrap();
            assert_eq!(repeated.broker.unwrap(), binding);
            let mut forged = binding.stamp;
            forged.client = ClientId(2);
            let mut broker = broker.lock().unwrap();
            assert_eq!(
                broker.submit_park_continuation(forged, action, install()),
                Err(ParkContinuationSubmitError::Mismatch)
            );
            broker
                .submit_park_continuation(binding.stamp, action, install())
                .unwrap();
            assert_eq!(
                broker.submit_park_continuation(binding.stamp, action, install()),
                Err(ParkContinuationSubmitError::Mismatch)
            );
        }
        ContinuationCase::PlannerFailed => {
            let mut invalid = snapshot;
            invalid.commanded_positions.clear();
            assert!(req::prepare_motion(&invalid, &MotionRequest::park()).is_err());
            broker
                .lock()
                .unwrap()
                .submit_park_continuation(
                    binding.stamp,
                    action,
                    ParkContinuationSubmission::Abort("UNLOAD_FAILED"),
                )
                .unwrap();
        }
        ContinuationCase::Revoked => {
            broker
                .lock()
                .unwrap()
                .submit_park_continuation(binding.stamp, action, install())
                .unwrap();
            broker.lock().unwrap().closed_bitset().mark_closed(1);
        }
        ContinuationCase::StopOvertakes => {
            broker
                .lock()
                .unwrap()
                .submit_park_continuation(binding.stamp, action, install())
                .unwrap();
            handle.stop_requests().request();
        }
        ContinuationCase::WorkerPlannerFailed => {
            // Keep the published dimensions and revisions valid but make the resting
            // pose fail the actual planner's workspace check.
            let mut blocked = (*snapshot.config).clone();
            let mut workspace = WorkspacePolicy::rebot_dm();
            workspace.floor_z_m = 10.0;
            blocked.workspace = Some(workspace);
            hub.set_motion_config(Arc::new(blocked));
            tokio::time::timeout(
                Duration::from_secs(2),
                armd::api::ws::run_test_managed_park_worker(
                    Arc::clone(&sup), ClientId(1), request, action, deadline,
                ),
            )
            .await
            .expect("real Park worker submitted its failure");
        }
        ContinuationCase::LeaseReleased => {
            assert_eq!(binding.stamp.authority.lease_generation, lease_generation);
            assert!(!sup.is_connection_fenced_closed(1));
            let mut broker = broker.lock().unwrap();
            // Both commands are in the queue before the writer runs. Release is consumed first.
            lease_release = Some(broker.submit(
                ClientId(1),
                3,
                auth_from_hub(&sup, &handle),
                deadline,
                Submit::Lease(LeaseRequest::Release(LeaseRelease {
                    connection,
                    generation: lease_generation,
                })),
            ).unwrap());
            broker.submit_park_continuation(binding.stamp, action, install()).unwrap();
        }
        ContinuationCase::EStopOvertakes => {
            broker.lock().unwrap()
                .submit_park_continuation(binding.stamp, action, install())
                .unwrap();
            let requested_before = sup.test_requested_estop_count();
            let estop = sup.trigger_e_stop_checked();
            tokio::pin!(estop);
            // Poll the request to latch E-stop while the scripted writer is still paused.
            tokio::select! {
                biased;
                applied = &mut estop => panic!("E-stop applied before the writer ran: {applied:?}"),
                _ = std::future::ready(()) => {}
            }
            assert_eq!(sup.test_requested_estop_count(), requested_before + 1);
            clock.run_steps(period_ns, 2);
            assert_eq!(estop.await.unwrap().0, armd::safety::SafetyState::EStop);
        }
        ContinuationCase::ExpiresBeforeCommit | ContinuationCase::WorkerDisappears => {
            while clock.base
                + Duration::from_nanos(clock.state.lock().unwrap().waiting_for_ns.unwrap())
                <= deadline
            {
                clock.run_steps(period_ns, 1);
                steps += 1;
            }
            if matches!(case, ContinuationCase::ExpiresBeforeCommit) {
                assert!(clock.now() <= deadline);
                broker
                    .lock()
                    .unwrap()
                    .submit_park_continuation(binding.stamp, action, install())
                    .unwrap();
                clock.run_steps(period_ns, 1);
                assert!(clock.now() > deadline);
            }
        }
    }

    let mut replies = Vec::new();
    for _ in steps..340 {
        clock.run_steps(period_ns, 2);
        replies.extend(drain_replies(&handle));
        if !replies.is_empty() {
            break;
        }
    }
    clock.run_steps(period_ns, 4);
    replies.extend(drain_replies(&handle));
    if let Some(lease_release) = lease_release {
        let ack = replies.iter().position(|reply| matches!(reply, Reply::Lease {
            request,
            outcome: LeaseOutcome::Released { released: true, displaced_generation },
            ..
        } if *request == lease_release && *displaced_generation == lease_generation))
            .expect("the live connection's lease was released");
        replies.remove(ack);
        assert!(!sup.is_connection_fenced_closed(1));
        assert_eq!(hub.latest().unwrap().rt.lease_generation, 0);
    }
    let expected = match case {
        ContinuationCase::Complete | ContinuationCase::Driverless | ContinuationCase::CachedFeedback { .. } => Outcome::Completed,
        ContinuationCase::PlannerFailed => Outcome::Failed("UNLOAD_FAILED"),
        ContinuationCase::Revoked => Outcome::Failed("DISCONNECTED"),
        ContinuationCase::StopOvertakes => Outcome::Stopped,
        ContinuationCase::LeaseReleased => Outcome::Stopped,
        ContinuationCase::EStopOvertakes => Outcome::Failed("ESTOP_ACTIVE"),
        ContinuationCase::WorkerPlannerFailed => Outcome::Failed("WORKSPACE_VIOLATION"),
        ContinuationCase::ExpiresBeforeCommit | ContinuationCase::WorkerDisappears => {
            Outcome::Failed("DEADLINE_EXPIRED")
        }
    };
    assert_eq!(
        replies,
        vec![Reply::Terminal {
            request,
            action,
            outcome: expected,
            children: 0
        }],
        "{case:?}"
    );
    let last = hub.latest().unwrap();
    assert!(last.rt.owner.park_continuation.is_none(), "{case:?}");
    if matches!(case, ContinuationCase::Complete | ContinuationCase::Driverless | ContinuationCase::CachedFeedback { .. }) {
        assert!(!last.obs.is_torqued);
    } else {
        assert_eq!(last.obs.commanded_positions, before, "{case:?}");
        assert!(last.obs.is_torqued, "{case:?}");
    }
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO, "{case:?}");
    let mut broker = broker.lock().unwrap();
    broker.reclaim_plans();
    assert_eq!(broker.test_free_plan_slots(), broker.plan_capacity(), "{case:?}");
    assert_eq!(broker.reserved(), 0, "{case:?}");
    assert_eq!(broker.outstanding(), 0, "{case:?}");
    assert_eq!(broker.stats().unexpected, unexpected_before, "{case:?}");
}
