use armd::rt_core::broker::{ParkContinuationSubmission, ParkContinuationSubmitError};

#[derive(Clone, Copy, Debug)]
enum ContinuationCase {
    Complete,
    PlannerFailed,
    Revoked,
    StopOvertakes,
    ExpiresBeforeCommit,
    WorkerDisappears,
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn managed_park_continuation_uses_post_rearm_snapshot_and_one_terminal() {
    for case in [
        ContinuationCase::Complete,
        ContinuationCase::PlannerFailed,
        ContinuationCase::Revoked,
        ContinuationCase::StopOvertakes,
        ContinuationCase::ExpiresBeforeCommit,
        ContinuationCase::WorkerDisappears,
    ] {
        managed_park_case(case).await;
    }
}

async fn managed_park_case(case: ContinuationCase) {
    let period = Duration::from_millis(5);
    let period_ns = period.as_nanos() as u64;
    let clock = ScriptedClock::new();
    let (driver, knobs) = MotionTestDriver::new(
        vec![0.4, 0.2],
        Duration::from_millis(12),
        Duration::from_millis(4),
        Some(clock.clone()),
    );
    let sup = Arc::new(ArmSupervisor::new(parkable_2dof_config()).with_driver(Box::new(driver)));
    let handle = start_scripted_executor(&sup, period, clock.clone(), true).await;
    clock.run_steps(period_ns, 2);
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

    *knobs.nudge_q0_on_enable.lock().unwrap() = Some(0.55);
    let hub = sup.hub();
    let held = hub.latest().unwrap();
    let config = hub.motion_config().unwrap();
    let deadline = clock.base
        + Duration::from_nanos(clock.state.lock().unwrap().limit_ns)
        + Duration::from_millis(100);
    let initial = MotionPlanSnapshot::from_published(&held, Arc::clone(&config))
        .unwrap()
        .with_deadline(deadline);
    let plan = req::prepare_motion(&initial, &MotionRequest::park()).unwrap();
    let broker = handle.broker();
    let request = broker
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            2,
            auth_from_hub(&sup, &handle),
            deadline,
            Submit::InstallManagedPark(&|slot| req::stage_park(slot, &plan.slot)),
        )
        .unwrap();
    clock.run_steps(period_ns, 1);
    let action = drain_replies(&handle)
        .into_iter()
        .find_map(|reply| match reply {
            Reply::Ack {
                request: r,
                action: Some(action),
                ..
            } if r == request => Some(action),
            _ => None,
        })
        .expect("parent ACK");
    let waiting = hub.latest().unwrap().rt.owner.park_continuation.unwrap();
    assert_eq!(waiting.action_id, action.0);
    assert_eq!(waiting.phase, ParkContinuationPhase::WaitingRearm);
    assert_eq!(waiting.broker.unwrap().ready_snapshot_seq, None);
    assert_eq!(waiting.deadline, deadline);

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
    assert!((ready.obs.positions[0] - 0.55).abs() < 1e-4);
    let snapshot = MotionPlanSnapshot::from_published(&ready, config)
        .unwrap()
        .with_deadline(deadline);
    let planned = req::prepare_motion(&snapshot, &MotionRequest::park()).unwrap();
    assert!((planned.slot.measured_start[0] - 0.55).abs() < 1e-4);
    let write = |slot: &mut PlanSlot| req::stage_park_continuation(slot, action.0, &planned.slot);
    let install = || ParkContinuationSubmission::Install {
        measured_snapshot_seq: ready.meta.seq,
        write: &write,
    };

    let before = ready.obs.commanded_positions.clone();
    let mut steps = 0;
    match case {
        ContinuationCase::Complete => {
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
    let expected = match case {
        ContinuationCase::Complete => Outcome::Completed,
        ContinuationCase::PlannerFailed => Outcome::Failed("UNLOAD_FAILED"),
        ContinuationCase::Revoked => Outcome::Failed("DISCONNECTED"),
        ContinuationCase::StopOvertakes => Outcome::Stopped,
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
    if matches!(case, ContinuationCase::Complete) {
        assert!(!last.obs.is_torqued);
    } else {
        assert_eq!(last.obs.commanded_positions, before, "{case:?}");
        assert!(last.obs.is_torqued, "{case:?}");
    }
    assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO, "{case:?}");
}
