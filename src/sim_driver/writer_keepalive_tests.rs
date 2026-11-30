use super::{super::*, Peer};

use crate::ArmSupervisor;
use crate::rt_core::broker::{ClientId, Submit, TransitionOp};
use crate::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks, RtExecutorHandle};

struct WriterClock {
    origin: Instant,
    now_ns: AtomicU64,
    allowed_ns: AtomicU64,
    realtime: AtomicBool,
}

impl WriterClock {
    fn new(allowed: Duration) -> Self {
        Self {
            origin: Instant::now(),
            now_ns: AtomicU64::new(0),
            allowed_ns: AtomicU64::new(allowed.as_nanos() as u64),
            realtime: AtomicBool::new(false),
        }
    }
}

impl ExecutorClock for WriterClock {
    fn now(&self) -> Instant {
        if self.realtime.load(Ordering::Acquire) {
            Instant::now()
        } else {
            self.origin + Duration::from_nanos(self.now_ns())
        }
    }

    fn now_ns(&self) -> u64 {
        self.now_ns.load(Ordering::Relaxed)
    }

    fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
        while target_ns > self.allowed_ns.load(Ordering::Acquire) {
            if stop.load(Ordering::Acquire) {
                return false;
            }
            std::thread::park_timeout(Duration::from_millis(1));
        }
        self.now_ns.fetch_max(target_ns, Ordering::Relaxed) < target_ns
    }

    fn sleep(&self, duration: Duration, _: &AtomicBool) {
        if self.realtime.load(Ordering::Acquire) {
            std::thread::park_timeout(duration);
        } else {
            self.now_ns
                .fetch_add(duration.as_nanos() as u64, Ordering::Relaxed);
        }
    }
}

async fn start_disarmed(
    mut peer: Peer,
    sup: &ArmSupervisor,
    cfg: ExecutorConfig,
    hooks: PersistTestHooks,
) -> (Peer, RtExecutorHandle, u64) {
    // Commissioning requires telemetry received after its startup watermark.
    let ready = Arc::new(AtomicBool::new(false));
    let writer_ready = ready.clone();
    let telemetry = std::thread::spawn(move || {
        let mut seq = 1;
        while !writer_ready.load(Ordering::Acquire) {
            peer.send_state(7, seq, 0, false, 0.0);
            seq += 1;
            std::thread::park_timeout(Duration::from_millis(5));
        }
        (peer, seq)
    });
    let handle = sup.start_executor_with_hooks(cfg, hooks).await;
    ready.store(true, Ordering::Release);
    telemetry.thread().unpark();
    let (peer, seq) = telemetry.join().unwrap();
    (peer, handle.unwrap(), seq)
}

async fn wait_release(handle: &RtExecutorHandle, count: u64) {
    tokio::time::timeout(Duration::from_secs(2), async {
        while handle.stats().completed_releases.load(Ordering::Acquire) < count {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
}

fn submit_enable(sup: &ArmSupervisor, handle: &RtExecutorHandle) {
    let authority = sup.hub().latest().unwrap().rt.owner.authority;
    handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            1,
            authority,
            Instant::now() + Duration::from_secs(2),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
}

async fn check_keepalive_in_writer(expired_cutoff: bool) {
    use crate::model::ArmConfig;
    use crate::rt_core::urgent::StopRequests;
    use std::sync::{Mutex, OnceLock};

    let config = ArmConfig::rebot_dm();
    let mut peer = Peer::with_dof(config.dof);
    let mut drv = peer.connect(7);
    let clock = Arc::new(WriterClock::new(Duration::from_millis(20)));
    drv.test_clock = Some(clock.clone());
    let rx_writer = drv.test_hold_rx_keepalive();
    drv.set_rt_mode(true);
    drop(rx_writer);
    drv.epoch = Instant::now() - KEEPALIVE;
    drv.last_send_ms.store(0, Ordering::Relaxed);
    let send_attempts = Arc::new(AtomicU64::new(0));
    let send_attempts_hook = send_attempts.clone();
    drv.at_socket_send_hook = Some(Arc::new(move || {
        send_attempts_hook.fetch_add(1, Ordering::Relaxed);
    }));

    let before_wake = Arc::new(AtomicU64::new(u64::MAX));
    let before_wake_hook = before_wake.clone();
    let final_tx = Arc::new(AtomicU64::new(u64::MAX));
    let observed_tx = final_tx.clone();
    let stop_requests = Arc::new(OnceLock::<StopRequests>::new());
    let stop_requests_hook = stop_requests.clone();
    let attempts = send_attempts.clone();
    let sup = ArmSupervisor::new(config).with_driver(Box::new(drv));
    let (mut peer, handle, _) = start_disarmed(
        peer,
        &sup,
        ExecutorConfig::for_tests(Duration::from_millis(20)),
        PersistTestHooks {
            clock: Some(clock),
            release_delay_once: expired_cutoff
                .then(|| Arc::new(Mutex::new(Some(Duration::from_millis(19))))),
            after_release_ledger: Some(Arc::new(move |_, ledger| {
                observed_tx.store(u64::from(ledger.tx_used()), Ordering::Relaxed);
            })),
            before_publish: Some(Arc::new(move || {
                if before_wake_hook.load(Ordering::Relaxed) != u64::MAX {
                    return;
                }
                before_wake_hook.store(attempts.load(Ordering::Relaxed), Ordering::Relaxed);
                if expired_cutoff {
                    return;
                }
                let timeout = Instant::now() + Duration::from_secs(2);
                while stop_requests_hook.get().is_none() && Instant::now() < timeout {
                    std::thread::yield_now();
                }
                if let Some(stops) = stop_requests_hook.get() {
                    stops.request();
                }
            })),
            ..PersistTestHooks::default()
        },
    )
    .await;
    stop_requests.set(handle.stop_requests().clone()).unwrap();
    wait_release(&handle, 1).await;
    let applied = handle.stop_requests().applied();
    let wakes = handle.stats().wakes.load(Ordering::Acquire);
    let completed = handle.stats().completed_releases.load(Ordering::Acquire);
    let sends = send_attempts.load(Ordering::Relaxed);
    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();

    assert_eq!(completed, 1);

    let expected_wake = u64::from(!expired_cutoff);
    assert_eq!(applied, expected_wake);
    assert_eq!(wakes, expected_wake);
    assert_eq!(before_wake.load(Ordering::Relaxed), 1);
    assert_eq!(sends, 1);
    assert_eq!(final_tx.load(Ordering::Relaxed), 1);
    assert_eq!(peer.recv().kind, "poll");
}

#[tokio::test]
async fn due_keepalive_is_charged_before_executor_subrelease_wake() {
    check_keepalive_in_writer(false).await;
}

#[tokio::test]
async fn due_keepalive_is_charged_after_step2_cutoff_expires() {
    check_keepalive_in_writer(true).await;
}

#[tokio::test]
async fn writer_charges_window_one_tx_and_the_torque_wake_keepalive() {
    use crate::ArmConfig;

    // The unacknowledged Sim enable asks to wake at its 80 ms ACK deadline.
    const PERIOD: Duration = Duration::from_millis(50);
    let clock = Arc::new(WriterClock::new(PERIOD));
    let config = ArmConfig::rebot_dm();
    let mut peer = Peer::with_dof(config.dof);
    let mut drv = peer.connect(7);
    drv.test_clock = Some(clock.clone());
    let rx_writer = drv.test_hold_rx_keepalive();
    drv.set_rt_mode(true);
    drop(rx_writer);
    drv.epoch = Instant::now() - KEEPALIVE;
    let last_send = drv.last_send_ms.clone();
    last_send.store(u64::MAX, Ordering::Relaxed);
    let sends = Arc::new(AtomicU64::new(0));
    let count_send = sends.clone();
    drv.at_socket_send_hook = Some(Arc::new(move || {
        count_send.fetch_add(1, Ordering::Relaxed);
    }));

    let publishes = AtomicU64::new(0);
    let before_wake = Arc::new(AtomicU64::new(u64::MAX));
    let before_wake_hook = before_wake.clone();
    let metered_tx = Arc::new(AtomicU64::new(u64::MAX));
    let metered_tx_hook = metered_tx.clone();
    let attempts = sends.clone();
    let sup = ArmSupervisor::new(config).with_driver(Box::new(drv));
    sup.set_lease_enabled(false).await;
    sup.register_ws_connection(1).await.unwrap();
    let (mut peer, handle, state_seq) = start_disarmed(
        peer,
        &sup,
        ExecutorConfig::for_tests(PERIOD),
        PersistTestHooks {
            clock: Some(clock.clone()),
            before_publish: Some(Arc::new(move || {
                match publishes.fetch_add(1, Ordering::Relaxed) {
                    // Make the poll due for Window 1 of the next release.
                    1 => last_send.store(0, Ordering::Relaxed),
                    2 => {
                        before_wake_hook.store(attempts.load(Ordering::Relaxed), Ordering::Relaxed);
                        // Make the next poll due at the wake, without a wall-clock sleep.
                        last_send.store(0, Ordering::Relaxed);
                    }
                    _ => {}
                }
            })),
            after_release_ledger: Some(Arc::new(move |before_tail, _| {
                metered_tx_hook.store(u64::from(before_tail.tx_used()), Ordering::Relaxed);
            })),
            ..Default::default()
        },
    )
    .await;
    wait_release(&handle, 1).await;
    submit_enable(&sup, &handle);
    clock.allowed_ns.store(
        (PERIOD * 4 - Duration::from_millis(1)).as_nanos() as u64,
        Ordering::Release,
    );
    wait_release(&handle, 3).await;
    let wakes = handle.stats().wakes.load(Ordering::Acquire);
    let sends = sends.load(Ordering::Relaxed);
    let enable = peer.recv_kind("cmd");
    let polls = [peer.recv(), peer.recv()];

    // The unconfirmed enable deliberately leaves torque uncertain. Finish
    // teardown with a simulated acknowledgement of the process-exit disable.
    clock.realtime.store(true, Ordering::Release);
    let cleanup = tokio::task::spawn_blocking(move || handle.emergency_disable_and_join());
    let disable = peer.recv_kind("cmd");
    assert_eq!(disable.enable, Some(false));
    peer.send_state(7, state_seq, disable.seq, false, 0.0);
    assert!(matches!(
        cleanup.await.unwrap(),
        crate::supervisor::PanicDisableOutcome::Confirmed
    ));

    assert_eq!(wakes, 1);
    assert_eq!(
        before_wake.load(Ordering::Relaxed),
        2,
        "enable plus Window 1 keepalive"
    );
    assert_eq!(sends, 3, "the wake sends one more keepalive");
    assert_eq!(
        metered_tx.load(Ordering::Relaxed),
        2,
        "both attempts charged before release-tail reconciliation"
    );
    assert_eq!(enable.enable, Some(true));
    assert!(polls.iter().all(|packet| packet.kind == "poll"));
}

#[test]
fn expired_step2_feedback_checks_owner_tx_allowance_without_adapter_entry() {
    use crate::driver::rt_contract::RtDriverExt;

    let mut peer = Peer::new();
    let mut drv = peer.connect(7);
    let rx_writer = drv.test_hold_rx_keepalive();
    drv.set_rt_mode(true);
    drop(rx_writer);
    drv.epoch = Instant::now() - KEEPALIVE;
    drv.last_send_ms.store(0, Ordering::Relaxed);

    let mut states = Vec::with_capacity(drv.dof);
    for (seq, allowance, expected) in [(1, 0, 0), (2, 1, 1)] {
        drv.begin_control_release(seq);
        drv.tighten_release_allowance(0, allowance);
        // RX intake repeats the legacy marker after the owner snapshots usage
        // and supplies the allowance.
        drv.begin_control_release(seq);
        drv.read_executor_step2_feedback(&mut states, Instant::now() + Duration::from_secs(1))
            .unwrap()
            .unwrap();
        assert_eq!(states.len(), drv.dof);
        assert_eq!(drv.metered_release_usage(), Some((0, expected)));
        assert_eq!(drv.owner_keepalives_sent(), u64::from(expected));
    }
    assert_eq!(peer.recv().kind, "poll");
}

#[tokio::test]
async fn process_exit_sends_protective_disable_without_keepalives_during_delayed_ack() {
    use crate::ArmConfig;

    const PERIOD: Duration = Duration::from_millis(20);
    let config = ArmConfig::rebot_dm();
    let mut peer = Peer::with_dof(config.dof);
    let mut drv = peer.connect(7);
    let rx_writer = drv.test_hold_rx_keepalive();
    drv.set_rt_mode(true);
    drop(rx_writer);
    drv.last_send_ms.store(u64::MAX, Ordering::Relaxed);

    let clock = Arc::new(WriterClock::new(PERIOD));
    let driver_clock = Arc::new(WriterClock::new(PERIOD));
    driver_clock.realtime.store(true, Ordering::Release);
    drv.test_clock = Some(driver_clock.clone());
    let feedback = drv.shared.clone();
    let sends = Arc::new(AtomicU64::new(0));
    let count_send = sends.clone();
    let cleanup_clock = driver_clock.clone();
    drv.at_socket_send_hook = Some(Arc::new(move || {
        count_send.fetch_add(1, Ordering::Relaxed);
        if cleanup_clock.realtime.load(Ordering::Acquire) {
            return;
        }
        // Keep the ACK window open during a real-time delay beyond the 20 ms
        // keepalive interval, without racing the driver's 25 ms ACK timeout.
        cleanup_clock.now_ns.store(
            (cleanup_clock.origin.elapsed() + Duration::from_secs(1)).as_nanos() as u64,
            Ordering::Relaxed,
        );
    }));

    let sup = ArmSupervisor::new(config).with_driver(Box::new(drv));
    sup.set_lease_enabled(false).await;
    sup.register_ws_connection(1).await.unwrap();
    let (mut peer, handle, state_seq) = start_disarmed(
        peer,
        &sup,
        ExecutorConfig::for_tests(PERIOD),
        PersistTestHooks {
            clock: Some(clock.clone()),
            ..Default::default()
        },
    )
    .await;
    wait_release(&handle, 1).await;
    assert_eq!(sends.load(Ordering::Relaxed), 0);
    submit_enable(&sup, &handle);
    clock
        .allowed_ns
        .store((PERIOD * 2).as_nanos() as u64, Ordering::Release);
    let enable = peer.recv();
    assert_eq!(enable.enable, Some(true));
    peer.send_state(7, state_seq, enable.seq, true, 0.0);
    tokio::time::timeout(Duration::from_secs(2), async {
        while !feedback
            .lock()
            .unwrap()
            .latest
            .as_ref()
            .is_some_and(|state| state.seq == state_seq)
        {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap();
    wait_release(&handle, 2).await;
    clock
        .allowed_ns
        .store((PERIOD * 3).as_nanos() as u64, Ordering::Release);
    wait_release(&handle, 3).await;
    assert!(sup.get_observation().await.is_torqued);
    let before_cleanup = sends.load(Ordering::Relaxed);
    // Retire setup datagrams before inspecting the first process-exit packet.
    for _ in 1..before_cleanup {
        assert_eq!(peer.recv().enable, None);
    }
    driver_clock.realtime.store(false, Ordering::Release);

    let cleanup = tokio::task::spawn_blocking(move || handle.emergency_disable_and_join());
    let disable = peer.recv();
    assert_eq!(disable.kind, "cmd");
    assert_eq!(disable.enable, Some(false));
    tokio::time::sleep(KEEPALIVE * 2).await;
    peer.send_state(7, state_seq + 1, disable.seq, false, 0.0);
    assert!(matches!(
        cleanup.await.unwrap(),
        crate::supervisor::PanicDisableOutcome::Confirmed
    ));
    assert_eq!(
        sends.load(Ordering::Relaxed) - before_cleanup,
        1,
        "only protective disable was sent"
    );
}

#[test]
fn safe_hold_feedback_respects_cutoff_but_executor_step2_feedback_can_send() {
    use crate::driver::rt_contract::{ReleaseIo, RtDriverExt};

    let mut peer = Peer::new();
    let mut drv = peer.connect(7);
    let rx_writer = drv.test_hold_rx_keepalive();
    drv.set_rt_mode(true);
    drop(rx_writer);
    drv.epoch = Instant::now() - KEEPALIVE;
    drv.last_send_ms.store(0, Ordering::Relaxed);

    let cutoff = Instant::now();
    drv.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: cutoff,
        rx_remaining: 0,
        tx_remaining: 1,
    });
    let mut states = Vec::with_capacity(drv.dof);
    // The adapter cutoff still applies when the feedback deadline is later.
    drv.read_joint_states_safe_hold(&mut states, Instant::now() + KEEPALIVE, 0)
        .unwrap();
    assert_eq!(states.len(), drv.dof);
    assert_eq!(drv.metered_release_usage(), Some((0, 0)));
    assert_eq!(drv.owner_keepalives_sent(), 0);

    drv.read_executor_step2_feedback(&mut states, Instant::now() + Duration::from_secs(1))
        .unwrap()
        .unwrap();
    assert_eq!(drv.end_release().tx, 1);
    assert_eq!(drv.owner_keepalives_sent(), 1);
    assert_eq!(peer.recv().kind, "poll");
}
