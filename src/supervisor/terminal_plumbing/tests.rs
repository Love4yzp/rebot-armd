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
