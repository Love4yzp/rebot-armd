use super::*;
use crate::scripted_clock::ScriptedClock;
use armd::diagnostics::alloc::AllocCounts;
use armd::model::ArmConfig;
use armd::rt_core::broker::{Authority, ClientId, Reply as BrokerReply, TransitionOp};
use armd::rt_core::executor::{
    ExecutorClock, ExecutorConfig, OwnerError, PersistTestHooks, RtExecutorHandle,
};
use armd::safety::{FaultCode, FaultDetail, FaultKind};
use armd::{ArmSupervisor, TorqueIntent};
use std::future::Future;
use std::task::{Context, Poll, Waker};

const PERIOD_NS: u64 = 20_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reply {
    Off,
    Silent,
    On,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Interrupt {
    None,
    Estop,
    Stop,
    LeaseLoss,
    Fault,
    Supersede,
    QueuedTorqueOn,
    ExpiredAdmission,
}

impl Interrupt {
    fn ends_deferral(self) -> bool {
        matches!(
            self,
            Self::Estop | Self::Stop | Self::LeaseLoss | Self::Fault
        )
    }
}

async fn enqueue_commit(
    handle: &RtExecutorHandle,
    deadline: Instant,
    expected_in_flight: usize,
) -> tokio::task::JoinHandle<Result<(), OwnerError>> {
    let commit_handle = handle.clone();
    let commit =
        tokio::task::spawn_blocking(move || commit_handle.shutdown_and_join_until(deadline));
    while handle.maintenance_in_flight_for_test() < expected_in_flight {
        assert!(
            !commit.is_finished(),
            "commit ended before reaching maintenance"
        );
        assert!(Instant::now() < deadline, "commit did not enqueue");
        tokio::task::yield_now().await;
    }
    commit
}

fn set_reply(bus: &Bus, reply: Reply) {
    let mut wire = bus.wire.lock().unwrap();
    match reply {
        Reply::Off => {}
        Reply::Silent => wire.silent_mask = 1 << 5,
        Reply::On => wire.regs[5][TORQUE] = 1,
    }
}

#[allow(clippy::too_many_arguments)]
async fn exercise(
    phase_ms: u64,
    fault: bool,
    latch_initially: bool,
    admission_reply: Reply,
    commit_reply: Reply,
    interrupt: Interrupt,
) -> (u64, u64) {
    let _record = SHUTDOWN_RECORD.lock().await;
    let clock = ScriptedClock::new();
    let mut bus = Bus::new(true);
    bus.clock = Arc::new(Clock {
        inner: MockClock::starting_at(clock.now()),
        executor: Some(clock.clone()),
        ..Clock::default()
    });
    for regs in &mut bus.wire.lock().unwrap().regs {
        regs[usize::from(REG_MODEL_L)..][..2]
            .copy_from_slice(&EXPECTED_MODEL_STS3215.to_le_bytes());
        regs[usize::from(REG_MAX_ANGLE_LIMIT_L)..][..2].copy_from_slice(&4095u16.to_le_bytes());
        regs[usize::from(REG_OVERLOAD_TORQUE)] = 40;
    }
    let driver =
        driver_with_ids(&bus, true, (ID..ID + AXES as u8).collect()).with_feetech_qualification();
    let config = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    let sup =
        ArmSupervisor::new_with_feetech_qualification(config, true).with_driver(Box::new(driver));
    sup.set_lease_enabled(false).await;
    let installed = Arc::new(AtomicBool::new(false));
    let estop = Arc::new(std::sync::OnceLock::new());
    let inject_at_release_end = Arc::new(AtomicBool::new(false));
    let setup = {
        let installed = installed.clone();
        let estop = estop.clone();
        let inject_at_release_end = inject_at_release_end.clone();
        Arc::new(move |core: &mut armd::SupervisorInner, now| {
            if !installed.swap(true, Ordering::Relaxed) {
                core.torque_intent = TorqueIntent::On;
                if fault {
                    core.safety.latch(
                        FaultKind::Other,
                        FaultDetail::formatted(FaultCode::ServoNoBrake, |_| {}),
                    );
                }
                if interrupt == Interrupt::LeaseLoss {
                    core.active_lease = Some(armd::supervisor::ActiveLease {
                        client_id: String::new(),
                        generation: 1,
                        label: String::new(),
                        acquired_at: now,
                        last_valid_motion_instant: None,
                    });
                }
                assert!(!core.shutdown_ready());
                assert!(estop.set(core.estop_state.clone()).is_ok());
            }
            if inject_at_release_end.swap(false, Ordering::Relaxed) {
                match interrupt {
                    Interrupt::LeaseLoss => assert!(core.active_lease.take().is_some()),
                    Interrupt::Fault => {
                        core.safety.latch(
                            FaultKind::Other,
                            FaultDetail::formatted(FaultCode::ServoNoBrake, |_| {}),
                        );
                    }
                    _ => unreachable!(),
                }
            }
        })
    };
    let mut cfg = ExecutorConfig::for_tests(RELEASE_PERIOD);
    cfg.alloc_timing = true;
    let handle = sup
        .start_executor_with_hooks(
            cfg,
            PersistTestHooks {
                clock: Some(clock.clone()),
                after_release_fixture_setup: Some(setup),
                ..Default::default()
            },
        )
        .await
        .unwrap();

    if interrupt == Interrupt::QueuedTorqueOn {
        let mut open = std::pin::pin!(handle.open_connection_async(1));
        let mut cx = Context::from_waker(Waker::noop());
        assert!(open.as_mut().poll(&mut cx).is_pending());
        clock.run_steps(PERIOD_NS, 1);
        open.await.unwrap().unwrap();
    } else {
        clock.run_steps(PERIOD_NS, 1);
    }
    assert!(installed.load(Ordering::Relaxed));
    let writes_before = bus.wire.lock().unwrap().register_writes;
    set_reply(&bus, admission_reply);
    clock.run_steps(PERIOD_NS, 25 + phase_ms / 20);
    // A signal between two release boundaries is first serviced in the following slot.
    clock.elapse_while_parked(Duration::from_millis(phase_ms % 20));
    if latch_initially {
        estop.get().unwrap().latch();
    }
    let deadline =
        clock.now() + armd::supervisor::PANIC_DISABLE_TIMEOUT + Duration::from_millis(100);
    let allocs_before = handle.stats().total_allocs();
    let mut request = std::pin::pin!(handle.request_shutdown_until(deadline));
    let mut cx = Context::from_waker(Waker::noop());
    assert!(request.as_mut().poll(&mut cx).is_pending());

    let mut stale =
        std::pin::pin!(handle.request_shutdown_until(clock.now() + Duration::from_millis(40)));
    if interrupt == Interrupt::ExpiredAdmission {
        assert!(stale.as_mut().poll(&mut cx).is_pending());
        assert_eq!(handle.maintenance_in_flight_for_test(), 2);
    }

    let torque_on = |seq| {
        handle.submit_transition_async(
            ClientId(1),
            seq,
            Authority {
                epoch: sup.hub().latest().unwrap().obs.epoch_id,
                stop_generation: handle.stop_requests().current(),
                ..Authority::default()
            },
            deadline,
            TransitionOp::TorqueOn,
        )
    };
    if interrupt == Interrupt::QueuedTorqueOn {
        assert!(!estop.get().unwrap().is_latched());
        for seq in [1, 2] {
            let mut torque = std::pin::pin!(torque_on(seq));
            assert!(
                torque.as_mut().poll(&mut cx).is_pending(),
                "queued for the owner"
            );
            clock.run_steps(PERIOD_NS, 1);
            handle.drain_broker_replies();
            let reply = torque.as_mut().poll(&mut cx);
            // The command already queued at latch time can lose its old safety epoch.
            assert!(
                matches!(
                    reply,
                    Poll::Ready(Ok(BrokerReply::Refused { code, .. }))
                        if code == "ESTOP_ACTIVE" || (seq == 1 && code == "EPOCH_MISMATCH")
                ),
                "sequence {seq}: {reply:?}"
            );
            assert!(estop.get().unwrap().is_latched());
            assert!(request.as_mut().poll(&mut cx).is_pending());
        }
    }

    let interrupt_deferred = || match interrupt {
        Interrupt::Estop => {
            estop.get().unwrap().request_and_latch();
        }
        Interrupt::Stop => {
            handle.stop_requests().request();
        }
        _ => {}
    };
    if admission_reply != Reply::Off && matches!(interrupt, Interrupt::LeaseLoss | Interrupt::Fault)
    {
        inject_at_release_end.store(true, Ordering::Relaxed);
    }
    let mut releases = 0;
    let confirmed = loop {
        clock.run_steps(PERIOD_NS, 1);
        releases += 1;
        assert!(
            clock.now() < deadline,
            "phase {phase_ms}, {admission_reply:?}"
        );
        handle.maintenance_in_flight_for_test();
        match request.as_mut().poll(&mut cx) {
            Poll::Ready(result) => break result.unwrap(),
            Poll::Pending if admission_reply != Reply::Off && releases == 1 => interrupt_deferred(),
            Poll::Pending => {}
        }
    };
    assert_eq!(
        confirmed,
        admission_reply == Reply::Off,
        "phase {phase_ms}, {admission_reply:?}"
    );
    if interrupt.ends_deferral() && admission_reply != Reply::Off {
        assert_eq!(
            releases, 2,
            "interrupt must resolve by the next maintenance slot"
        );
    } else if admission_reply != Reply::Off {
        assert!(releases > 1, "missing proof must exercise deferral");
        assert!(deadline - clock.now() >= Duration::from_millis(250));
    }
    if interrupt == Interrupt::ExpiredAdmission {
        assert_eq!(handle.maintenance_in_flight_for_test(), 1);
        let before = sup.hub().latest().unwrap();
        assert!(!before.obs.disable_pending);
        clock.run_steps(PERIOD_NS, 1);
        assert_eq!(handle.maintenance_in_flight_for_test(), 0);
        assert!(matches!(
            stale.as_mut().poll(&mut cx),
            Poll::Ready(Err(OwnerError::TimedOut))
        ));
        assert!(!handle.is_exited());
        let after = sup.hub().latest().unwrap();
        assert_eq!(after.obs.epoch_id, before.obs.epoch_id);
        assert!(!after.obs.disable_pending);
    }
    let admission_slots = releases;
    let mut commit_slots = 0;
    if confirmed {
        set_reply(&bus, commit_reply);
        // Match the daemon's split of the remaining deadline with ProcessExit.
        let now = clock.now();
        let commit_deadline = now + deadline.saturating_duration_since(now) / 2;
        let mut commit = enqueue_commit(&handle, commit_deadline, 1).await;
        let mut superseded = None;
        if matches!(interrupt, Interrupt::LeaseLoss | Interrupt::Fault) {
            inject_at_release_end.store(true, Ordering::Relaxed);
        }
        while !commit.is_finished() {
            clock.run_steps_until(PERIOD_NS, 1, || handle.is_exited());
            commit_slots += 1;
            assert!(
                clock.now() < commit_deadline,
                "phase {phase_ms}, {commit_reply:?}"
            );
            // The owner flushes the reply before parking. Once the caller has
            // drained it, await the result without granting another release.
            if handle.is_exited() || handle.maintenance_in_flight_for_test() == 0 {
                break;
            }
            if interrupt == Interrupt::Supersede && commit_slots == 1 {
                let successor = enqueue_commit(&handle, commit_deadline, 2).await;
                superseded = Some(std::mem::replace(&mut commit, successor));
            }
            if commit_slots == 1 {
                interrupt_deferred();
            }
        }
        let result = commit.await.unwrap();
        if let Some(old) = superseded {
            assert!(matches!(old.await.unwrap(), Err(OwnerError::TimedOut)));
        }

        assert!(Instant::now() < commit_deadline);
        if commit_reply == Reply::Off {
            assert!(result.is_ok(), "phase {phase_ms}, commit: {result:?}");
        } else {
            assert!(
                matches!(result, Err(OwnerError::ShutdownNotConfirmed)),
                "{result:?}"
            );
            assert!(!handle.is_exited());
            if interrupt.ends_deferral() {
                assert_eq!(
                    commit_slots, 2,
                    "interrupt must resolve by the next commit slot"
                );
            } else {
                assert!(commit_slots > 1, "missing proof must defer commit");
                assert!(commit_deadline - clock.now() >= Duration::from_millis(50));
            }
        }
    }
    assert_eq!(bus.wire.lock().unwrap().register_writes, writes_before);
    assert_eq!(
        handle.stats().total_allocs().delta_since(allocs_before),
        AllocCounts::ZERO,
        "phase {phase_ms}, admission={admission_reply:?}, commit={commit_reply:?}",
    );
    handle.stop_and_join();
    (admission_slots, commit_slots)
}

#[tokio::test]
async fn idle_shutdown_at_every_rotation_phase() {
    for (fault, latch) in [(false, false), (false, true), (true, false), (true, true)] {
        let mut admission_deferred = false;
        let mut commit_deferred = false;
        for phase_ms in (0..=160).step_by(5) {
            let (admission, commit) = exercise(
                phase_ms,
                fault,
                latch,
                Reply::Off,
                Reply::Off,
                Interrupt::None,
            )
            .await;
            admission_deferred |= admission > 1;
            commit_deferred |= commit > 1;
            eprintln!("fault={fault},latch={latch},{phase_ms},{admission},{commit}");
        }
        assert!(admission_deferred);
        assert!(commit_deferred);
    }
}

#[tokio::test]
async fn shutdown_refuses_silent_and_torqued_axes_without_writes() {
    for reply in [Reply::Silent, Reply::On] {
        exercise(15, true, false, reply, Reply::Off, Interrupt::None).await;
        // The next release after admission at 60 ms has no fresh cached proof.
        exercise(60, true, false, Reply::Off, reply, Interrupt::None).await;
    }
}

#[tokio::test]
async fn estop_resolves_deferred_shutdown_in_next_slot() {
    exercise(15, true, false, Reply::Silent, Reply::Off, Interrupt::Estop).await;
    exercise(60, true, false, Reply::Off, Reply::Silent, Interrupt::Estop).await;
}

#[tokio::test]
async fn superseded_deferred_commit_preserves_admission_for_successor() {
    let (admission, commit) = exercise(
        60,
        true,
        false,
        Reply::Off,
        Reply::Off,
        Interrupt::Supersede,
    )
    .await;
    assert_eq!(admission, 1);
    assert!(commit > 2);
}

#[tokio::test]
async fn ordinary_stop_lease_loss_and_new_fault_resolve_both_phases_in_next_slot() {
    for interrupt in [Interrupt::Stop, Interrupt::LeaseLoss, Interrupt::Fault] {
        exercise(15, false, false, Reply::Silent, Reply::Off, interrupt).await;
        exercise(60, false, false, Reply::Off, Reply::Silent, interrupt).await;
    }
}

#[tokio::test]
async fn deferred_admission_refuses_torque_on_queued_before_and_during_wait() {
    exercise(
        15,
        false,
        false,
        Reply::Silent,
        Reply::Off,
        Interrupt::QueuedTorqueOn,
    )
    .await;
}

#[tokio::test]
async fn shorter_admission_expires_while_queued_behind_deferred_admission() {
    exercise(
        15,
        true,
        false,
        Reply::Silent,
        Reply::Off,
        Interrupt::ExpiredAdmission,
    )
    .await;
}
