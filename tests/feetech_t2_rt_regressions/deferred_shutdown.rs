use super::*;
use crate::scripted_clock::ScriptedClock;
use armd::diagnostics::alloc::AllocCounts;
use armd::model::ArmConfig;
use armd::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks};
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

async fn exercise(phase_ms: u64, fault: bool, reply: Reply, interrupt: bool) -> u64 {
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
    let setup = {
        let installed = installed.clone();
        let estop = estop.clone();
        Arc::new(move |core: &mut armd::SupervisorInner, _| {
            if !installed.swap(true, Ordering::Relaxed) {
                core.torque_intent = TorqueIntent::On;
                if fault {
                    core.safety.latch(
                        FaultKind::Other,
                        FaultDetail::formatted(FaultCode::ServoNoBrake, |_| {}),
                    );
                }
                assert!(!core.shutdown_ready());
                assert!(estop.set(core.estop_state.clone()).is_ok());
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

    clock.run_steps(PERIOD_NS, 1);
    assert!(installed.load(Ordering::Relaxed));
    let writes_before = bus.wire.lock().unwrap().register_writes;
    {
        let mut wire = bus.wire.lock().unwrap();
        match reply {
            Reply::Off => {}
            Reply::Silent => wire.silent_mask = 1 << 5,
            Reply::On => wire.regs[5][TORQUE] = 1,
        }
    }
    clock.run_steps(PERIOD_NS, 25 + phase_ms / 20);
    // A signal between two release boundaries is first serviced in the following slot.
    clock.elapse_while_parked(Duration::from_millis(phase_ms % 20));
    let deadline = clock.now() + Duration::from_millis(500);
    let allocs_before = handle.stats().total_allocs();
    let mut request = std::pin::pin!(handle.request_shutdown_until(deadline));
    let mut cx = Context::from_waker(Waker::noop());
    assert!(request.as_mut().poll(&mut cx).is_pending());

    let mut releases = 0;
    let confirmed = loop {
        clock.run_steps(PERIOD_NS, 1);
        releases += 1;
        assert!(clock.now() < deadline, "phase {phase_ms}, {reply:?}");
        // The caller polls the shared maintenance reply ring on its 2 ms async timer.
        tokio::time::sleep(Duration::from_millis(3)).await;
        match request.as_mut().poll(&mut cx) {
            Poll::Ready(result) => break result.unwrap(),
            Poll::Pending if interrupt && releases == 1 => {
                estop.get().unwrap().request_and_latch();
            }
            Poll::Pending => {}
        }
    };
    assert_eq!(
        confirmed,
        reply == Reply::Off,
        "phase {phase_ms}, {reply:?}"
    );
    if interrupt {
        assert_eq!(
            releases, 2,
            "E-stop must resolve by the next maintenance slot"
        );
    } else if reply != Reply::Off {
        assert!(releases > 1, "missing proof must exercise deferral");
    }
    assert_eq!(bus.wire.lock().unwrap().register_writes, writes_before);
    assert_eq!(
        handle.stats().total_allocs().delta_since(allocs_before),
        AllocCounts::ZERO,
        "phase {phase_ms}, {reply:?}",
    );
    handle.stop_and_join();
    releases
}

#[tokio::test]
async fn idle_shutdown_at_every_rotation_phase() {
    for fault in [false, true] {
        let mut waits = [0; 33];
        for (index, phase_ms) in (0..=160).step_by(5).enumerate() {
            waits[index] = exercise(phase_ms, fault, Reply::Off, false).await;
        }
        assert!(waits.iter().any(|&releases| releases > 1));
        eprintln!("fault={fault}, request-to-reply releases by 5 ms phase: {waits:?}");
    }
}

#[tokio::test]
async fn shutdown_refuses_silent_and_torqued_axes_without_writes() {
    for reply in [Reply::Silent, Reply::On] {
        exercise(15, true, reply, false).await;
    }
}

#[tokio::test]
async fn estop_resolves_deferred_shutdown_in_next_slot() {
    exercise(15, true, Reply::Silent, true).await;
}
