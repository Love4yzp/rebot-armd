use super::{super::*, Peer};

async fn check_keepalive_in_writer(expired_cutoff: bool) {
    use crate::model::ArmConfig;
    use crate::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks};
    use crate::rt_core::urgent::StopRequests;
    use crate::ArmSupervisor;
    use std::sync::{Mutex, OnceLock};

    struct OneReleaseClock {
        origin: Instant,
        now_ns: AtomicU64,
    }

    impl ExecutorClock for OneReleaseClock {
        fn now(&self) -> Instant {
            self.origin + Duration::from_nanos(self.now_ns())
        }

        fn now_ns(&self) -> u64 {
            self.now_ns.load(Ordering::Relaxed)
        }

        fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
            if self.now_ns() == 0 {
                self.now_ns.store(target_ns, Ordering::Relaxed);
            } else {
                while !stop.load(Ordering::Acquire) {
                    std::thread::park_timeout(Duration::from_millis(1));
                }
            }
            true
        }

        fn sleep(&self, duration: Duration, _: &AtomicBool) {
            self.now_ns
                .fetch_add(duration.as_nanos() as u64, Ordering::Relaxed);
        }
    }

    let mut peer = Peer::new();
    let mut drv = peer.connect(7);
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
    let sup = ArmSupervisor::new(ArmConfig {
        dof: 3,
        ..ArmConfig::rebot_dm()
    })
    .with_driver(Box::new(drv));
    let handle = sup
        .start_executor_with_hooks(
            ExecutorConfig::for_tests(Duration::from_millis(20)),
            PersistTestHooks {
                clock: Some(Arc::new(OneReleaseClock {
                    origin: Instant::now(),
                    now_ns: AtomicU64::new(0),
                })),
                release_delay_once: expired_cutoff
                    .then(|| Arc::new(Mutex::new(Some(Duration::from_millis(19))))),
                after_release_ledger: Some(Arc::new(move |ledger| {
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
        .await
        .unwrap();
    stop_requests.set(handle.stop_requests().clone()).unwrap();
    let timeout = Instant::now() + Duration::from_secs(2);
    while handle.stats().completed_releases.load(Ordering::Acquire) == 0 && Instant::now() < timeout
    {
        tokio::task::yield_now().await;
    }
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
