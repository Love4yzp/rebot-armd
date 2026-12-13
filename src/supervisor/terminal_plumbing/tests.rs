use super::*;
use crate::model::ArmConfig;
use broadcast::error::TryRecvError;

#[tokio::test]
async fn disconnected_samples_are_consumed_without_cloning_or_replay() {
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    sup.control_tick(0.02).await;
    let snap = sup.hub.latest().unwrap();
    let (tx, rx) = broadcast::channel(2);
    let mut telemetry = DispatchTelemetry::default();
    telemetry.update(Arc::clone(&snap));
    drop(rx);
    telemetry.forward(&tx, &sup.terminal_capture_channel, &sup.terminals);
    assert_eq!(telemetry.clones, 0);
    assert!(!telemetry.pending_telemetry);
    assert!(Arc::ptr_eq(telemetry.latest_snap.as_ref().unwrap(), &snap));

    let mut rx = tx.subscribe();
    telemetry.forward(&tx, &sup.terminal_capture_channel, &sup.terminals);
    assert!(matches!(rx.try_recv(), Err(TryRecvError::Empty)));
    let mut diag = (*snap).clone();
    diag.action_diag_seq += 1;
    diag.obs.timestamp = 123.0;
    telemetry.update(Arc::new(diag));
    telemetry.forward(&tx, &sup.terminal_capture_channel, &sup.terminals);
    assert_eq!(telemetry.last, snap.meta.seq);
    assert_eq!(telemetry.last_action_diag, snap.action_diag_seq + 1);
    assert_eq!(rx.try_recv().unwrap().timestamp, 123.0);
    assert_eq!(telemetry.clones, 1);
}

#[tokio::test]
async fn four_receivers_share_one_dispatch_copy_even_when_one_lags() {
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    let (tx, mut slow) = broadcast::channel(2);
    let mut fast = [tx.subscribe(), tx.subscribe(), tx.subscribe()];
    let mut telemetry = DispatchTelemetry::default();
    for i in 1..=4 {
        sup.control_tick(0.02).await;
        let mut snap = sup.hub.latest().unwrap();
        Arc::make_mut(&mut snap).obs.timestamp = i as f64;
        telemetry.update(snap);
        telemetry.forward(&tx, &sup.terminal_capture_channel, &sup.terminals);
        for rx in &mut fast {
            assert_eq!(rx.try_recv().unwrap().timestamp, i as f64);
        }
        assert_eq!(telemetry.clones, i);
    }
    assert!(matches!(slow.try_recv(), Err(TryRecvError::Lagged(2))));
    assert_eq!(slow.try_recv().unwrap().timestamp, 3.0);
    assert_eq!(slow.try_recv().unwrap().timestamp, 4.0);
    assert!(matches!(slow.try_recv(), Err(TryRecvError::Empty)));
}

#[tokio::test]
async fn terminal_barrier_defers_copy_until_drain_without_another_publication() {
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    sup.set_lease_enabled(false).await;
    let _sub = sup.test_subscribe_action_terminals(|_| true);
    sup.test_set_terminal_dispatch_paused(true);
    sup.test_set_terminal_capture_drain_paused(true);
    let id = sup
        .inner()
        .write()
        .await
        .test_stage_completed_action_rt("jog");
    sup.control_tick(0.02).await;
    assert_eq!(sup.test_terminal_capture_stats().queued, 1);
    assert_eq!(sup.terminals.pending_total(), 0);
    let (tx, mut rx) = broadcast::channel(2);
    let mut telemetry = DispatchTelemetry::default();
    telemetry.update(sup.hub.latest().unwrap());
    telemetry.forward(&tx, &sup.terminal_capture_channel, &sup.terminals);
    assert!(telemetry.pending_telemetry);
    assert_eq!(telemetry.clones, 0);
    assert!(matches!(rx.try_recv(), Err(TryRecvError::Empty)));

    sup.test_set_terminal_capture_drain_paused(false);
    assert_eq!(sup.test_pending_terminal_count(), 1);
    assert_eq!(sup.terminal_capture_channel.inflight(), 0);
    telemetry.forward(&tx, &sup.terminal_capture_channel, &sup.terminals);
    assert!(telemetry.pending_telemetry);
    assert_eq!(telemetry.clones, 0);
    assert!(matches!(rx.try_recv(), Err(TryRecvError::Empty)));

    sup.test_set_terminal_dispatch_paused(false);
    sup.test_drain_terminal_captures();
    assert_eq!(sup.terminals.pending_total(), 0);
    assert_eq!(sup.hub.published_seq(), telemetry.last);
    telemetry.forward(&tx, &sup.terminal_capture_channel, &sup.terminals);
    assert_eq!(rx.try_recv().unwrap().action.unwrap().id, id);
    telemetry.forward(&tx, &sup.terminal_capture_channel, &sup.terminals);
    assert_eq!(telemetry.clones, 1);
    assert!(matches!(rx.try_recv(), Err(TryRecvError::Empty)));
}

fn done(id: u64) -> ActionStatus {
    let mut action = ActionStatus::blank();
    action.id = id;
    action.state = crate::model::HolderLabel::new("done");
    action
}

#[test]
fn base_copy_count_scales_with_drains_not_subscribers_or_terminals() {
    let mut base = SupervisorInner::new(ArmConfig::rebot_dm()).current_observation();
    base.positions = vec![0.0];
    for sinks in [0, 1, 4] {
        let clones = Arc::new(AtomicUsize::new(0));
        let last_ptr = Arc::new(AtomicUsize::new(0));
        let tb = TerminalBroadcaster::default();
        for _ in 0..sinks {
            let clones = Arc::clone(&clones);
            let last_ptr = Arc::clone(&last_ptr);
            tb.subscribe(Box::new(move |obs| {
                if obs.positions.first() == Some(&0.0) {
                    let ptr = obs.positions.as_ptr() as usize;
                    if last_ptr.swap(ptr, Ordering::Relaxed) != ptr {
                        clones.fetch_add(1, Ordering::Relaxed);
                    }
                }
                true
            }));
        }
        for id in 1..=3 {
            assert_eq!(
                tb.record_finished_with_seq(id, done(id), None, Some(5)),
                sinks > 0
            );
        }
        assert_eq!(tb.pending_total(), 3 * sinks);
        assert_eq!(tb.lookup_finished_entry(3).unwrap().action.id, 3);
        tb.set_dispatch_paused(true);
        assert!(!tb.drain_all(&base, 5));
        assert!(tb.drain_before_action_id(&base, 5, 4));
        tb.set_dispatch_paused(false);
        assert!(tb.drain_before_action_id(&base, 4, 1));
        assert_eq!(tb.drain_all(&base, 4), sinks > 0);
        assert_eq!(tb.pending_total(), 3 * sinks);
        assert_eq!(clones.load(Ordering::Relaxed), 0);
        last_ptr.store(0, Ordering::Relaxed);
        assert!(!tb.drain_all(&base, 5));
        assert_eq!(tb.pending_total(), 0);
        let copies = clones.swap(0, Ordering::Relaxed);
        eprintln!("sinks={sinks} actions=3 base_clones={copies}");
        assert_eq!(copies, usize::from(sinks > 0));
    }
}

#[test]
fn mixed_terminals_retry_per_sink_and_respect_owner_and_snapshot_barriers() {
    let mut base = SupervisorInner::new(ArmConfig::rebot_dm()).current_observation();
    base.positions = vec![0.0];
    base.timestamp = 10.0;
    base.previous_action = Some(done(99));
    let mut captured = base.clone();
    captured.positions = vec![1.0];
    captured.timestamp = 20.0;
    let tb = TerminalBroadcaster::default();
    let slow = Arc::new(AtomicBool::new(true));
    let clones = Arc::new(AtomicUsize::new(0));
    let last_ptr = Arc::new(AtomicUsize::new(0));
    let logs = [0, 1].map(|i| {
        let log = Arc::new(std::sync::Mutex::new(Vec::new()));
        let out = Arc::clone(&log);
        let slow = Arc::clone(&slow);
        let clones = Arc::clone(&clones);
        let last_ptr = Arc::clone(&last_ptr);
        tb.subscribe(Box::new(move |obs| {
            if obs.positions.first() == Some(&0.0) {
                let ptr = obs.positions.as_ptr() as usize;
                if last_ptr.swap(ptr, Ordering::Relaxed) != ptr {
                    clones.fetch_add(1, Ordering::Relaxed);
                }
            }
            let id = obs.action.as_ref().unwrap().id;
            assert!(obs.previous_action.is_none());
            if i == 0 && id == 2 && slow.load(Ordering::Relaxed) {
                return false;
            }
            out.lock().unwrap().push((id, obs.timestamp));
            true
        }));
        log
    });
    assert!(tb.record_finished_with_seq(1, done(1), None, Some(5)));
    assert!(tb.record_finished_with_seq(2, done(2), Some(captured), Some(100)));
    assert!(tb.record_finished_with_seq(3, done(u64::MAX), None, Some(6)));
    assert!(!tb.record_finished_with_seq(4, done(2), None, Some(7)));
    assert_eq!(
        tb.lookup_finished_entry(2).unwrap().required_publish_seq,
        Some(7)
    );
    assert_eq!(tb.pending_total(), 6);
    assert!(!tb.drain_before_action_id(&base, 4, u64::MAX));
    assert!(!tb.drain_before_action_id(&base, 5, u64::MAX));
    assert_eq!(tb.pending_total(), 3);
    assert_eq!(tb.max_fifo_len.load(Ordering::Acquire), 2);
    assert_eq!(*logs[0].lock().unwrap(), [(1, 10.0)]);
    assert_eq!(*logs[1].lock().unwrap(), [(1, 10.0), (2, 20.0)]);
    assert_eq!(clones.swap(0, Ordering::Relaxed), 1);
    last_ptr.store(0, Ordering::Relaxed);
    assert!(tb.drain_all(&base, 5));
    assert_eq!(tb.pending_total(), 3);
    last_ptr.store(0, Ordering::Relaxed);
    assert!(!tb.drain_all(&base, 6));
    assert_eq!(tb.pending_total(), 2);
    assert_eq!(clones.swap(0, Ordering::Relaxed), 1);
    last_ptr.store(0, Ordering::Relaxed);
    slow.store(false, Ordering::Relaxed);
    assert!(tb.drain_before_action_id(&base, 5, u64::MAX));
    assert_eq!(clones.load(Ordering::Relaxed), 0);
    assert_eq!(tb.pending_total(), 1);
    last_ptr.store(0, Ordering::Relaxed);
    assert!(!tb.drain_all(&base, 6));
    assert_eq!(tb.pending_total(), 0);
    assert_eq!(tb.max_fifo_len.load(Ordering::Acquire), 0);
    for log in logs {
        assert_eq!(
            *log.lock().unwrap(),
            [(1, 10.0), (2, 20.0), (u64::MAX, 10.0)]
        );
    }
    assert_eq!(clones.swap(0, Ordering::Relaxed), 1);
    assert_eq!(base.previous_action.unwrap().id, 99);
}
