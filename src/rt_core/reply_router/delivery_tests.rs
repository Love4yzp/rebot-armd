use super::*;
use crate::rt_core::broker::Outcome;

fn terminal(router: &mut ActionReplyRouter, client: ClientId, action: u64) -> RequestId {
    let ticket = router
        .reserve_session_terminal_direct(
            client,
            ActionId(action),
            ExternalDestinationPolicy::ConnectionOrGlobal,
        )
        .unwrap();
    assert_eq!(
        router.emit_session_terminal(&ticket, Outcome::Completed, 0),
        SessionTerminalEmit::Enqueued
    );
    ticket.request()
}

#[test]
fn raw_replies_remain_deliverable_without_reserved_credits() {
    let mut router = ActionReplyRouter::new(2);
    let mut blocked = [false; MAX_LIVE_CONNECTIONS];
    let client = ClientId(7);
    let ack = Reply::Ack {
        request: RequestId(9),
        commit_seq: 1,
        action: None,
    };
    assert_eq!(
        router.route_broker_reply(client, ack),
        DeliveryDecision::Delivered
    );
    assert_eq!(router.global_reserved(), 0);
    assert!(router.pop_next_delivery(&mut blocked, false).is_none());
    router.attach_global_sink(Arc::new(|_, _| DeliveryDecision::Delivered));
    assert!(router.pop_next_delivery(&mut blocked, true).is_none());
    let raw = router.pop_next_delivery(&mut blocked, false).unwrap();
    assert_eq!(raw.reply.request(), RequestId(9));
    assert!(!raw.owns_reservation);
    router.reconcile_in_flight(raw, DeliveryDecision::Backpressured);
    assert_eq!(router.global_reserved(), 0);
    let retry = router.pop_next_delivery(&mut blocked, false).unwrap();
    assert_eq!(retry.reply.request(), RequestId(9));
    router.reconcile_in_flight(retry, DeliveryDecision::Delivered);
    assert_eq!(router.pending_external_count(), 0);
    assert_eq!(router.in_flight_unrouted, 0);
    assert!(router.pop_next_delivery(&mut blocked, false).is_none());
}

#[test]
fn reserved_slots_and_global_queue_survive_backpressure_until_delivery_or_close() {
    let mut router = ActionReplyRouter::new(2);
    let mut blocked = [false; MAX_LIVE_CONNECTIONS];
    let client = ClientId(7);
    let slot = router
        .register_connection(client, Arc::new(|_, _| DeliveryDecision::Delivered), None)
        .unwrap();
    router.attach_global_sink(Arc::new(|_, _| DeliveryDecision::Delivered));
    let global = terminal(&mut router, ClientId(0), 1);
    let local = terminal(&mut router, client, 2);
    let item = router.pop_next_delivery(&mut blocked, false).unwrap();
    assert_eq!(item.reply.request(), local);
    router.reconcile_in_flight(item, DeliveryDecision::Backpressured);
    assert_eq!(router.global_reserved(), 2);
    blocked[slot.slot_idx] = true;
    let item = router.pop_next_delivery(&mut blocked, false).unwrap();
    assert_eq!(item.reply.request(), global);
    router.reconcile_in_flight(item, DeliveryDecision::Backpressured);
    assert_eq!(router.global_reserved(), 2);
    assert!(router.pop_next_delivery(&mut blocked, true).is_none());
    router.close_connection(client);
    assert_eq!(router.global_reserved(), 1);
    assert_eq!(router.stats().terminals_abandoned, 1);
    blocked[slot.slot_idx] = false;
    let item = router.pop_next_delivery(&mut blocked, false).unwrap();
    assert_eq!(item.reply.request(), global);
    router.reconcile_in_flight(item, DeliveryDecision::Delivered);
    assert_eq!(router.global_reserved(), 0);
    assert_eq!(router.stats().terminals_delivered, 1);
    let cursor = router.rr_cursor;
    assert!(router.pop_next_delivery(&mut blocked, false).is_none());
    assert_eq!(router.rr_cursor, cursor);
}

#[test]
fn replacing_global_sink_never_gives_in_flight_replies_to_the_new_sink() {
    use DeliveryDecision::{Abandoned, Backpressured, Delivered};
    for decision in [Delivered, Abandoned, Backpressured] {
        for reserved in [false, true] {
            let mut router = ActionReplyRouter::new(2);
            let mut blocked = [false; MAX_LIVE_CONNECTIONS];
            router.attach_global_sink(Arc::new(|_, _| Delivered));
            if reserved {
                terminal(&mut router, ClientId(0), 1);
            } else {
                let raw = Reply::Ack {
                    request: RequestId(1),
                    commit_seq: 3,
                    action: None,
                };
                assert_eq!(router.route_broker_reply(ClientId(0), raw), Delivered);
            }
            let old = router.pop_next_delivery(&mut blocked, false).unwrap();
            assert_eq!(old.owns_reservation, reserved);
            assert_eq!(router.in_flight_unrouted, usize::from(!reserved));
            router.attach_global_sink(Arc::new(|_, _| Delivered));
            let new = terminal(&mut router, ClientId(0), 2);
            router.reconcile_in_flight(old, decision);
            assert_eq!(router.in_flight_unrouted, 0);
            assert_eq!(router.global_reserved(), 1);
            assert_eq!(router.pending_external_count(), 1);
            assert_eq!(
                router.stats().terminals_delivered,
                u64::from(decision == Delivered)
            );
            assert_eq!(
                router.stats().terminals_abandoned,
                u64::from(decision != Delivered)
            );
            let pending = router.pop_next_delivery(&mut blocked, false).unwrap();
            assert_eq!(pending.reply.request(), new);
            router.reconcile_in_flight(pending, Delivered);
            assert_eq!(router.global_reserved(), 0);
        }
    }
}

#[test]
fn closing_during_delivery_does_not_release_a_reused_slots_new_credit() {
    use DeliveryDecision::{Abandoned, Backpressured, Delivered};
    for decision in [Delivered, Abandoned, Backpressured] {
        let mut router = ActionReplyRouter::new(2);
        let mut blocked = [false; MAX_LIVE_CONNECTIONS];
        let register = |router: &mut ActionReplyRouter, client| {
            router
                .register_connection(client, Arc::new(|_, _| Delivered), Some(1))
                .unwrap()
        };
        let a = register(&mut router, ClientId(1));
        terminal(&mut router, ClientId(1), 10);
        let old = router.pop_next_delivery(&mut blocked, false).unwrap();
        router.close_connection(ClientId(1));
        let b = register(&mut router, ClientId(2));
        assert_eq!(a.slot_idx, b.slot_idx);
        assert_ne!(a.slot_gen, b.slot_gen);
        let new = terminal(&mut router, ClientId(2), 11);
        assert_eq!(router.global_reserved(), 2);
        router.reconcile_in_flight(old, decision);
        assert_eq!(router.global_reserved(), 1);
        assert_eq!(router.connection_reserved(ClientId(2)), Some(1));
        assert_eq!(router.pending_external_count(), 1);
        assert_eq!(
            router.stats().terminals_delivered,
            u64::from(decision == Delivered)
        );
        assert_eq!(
            router.stats().terminals_abandoned,
            u64::from(decision != Delivered)
        );
        let pending = router.pop_next_delivery(&mut blocked, false).unwrap();
        assert_eq!(pending.reply.request(), new);
        router.reconcile_in_flight(pending, Abandoned);
        assert_eq!(router.connection_reserved(ClientId(2)), Some(0));
        assert_eq!(router.global_reserved(), 0);
    }
}

#[cfg(debug_assertions)]
#[test]
#[should_panic(expected = "routed replies queued without global_reserved credit")]
fn pop_next_delivery_early_return_asserts_pending_queues_empty_when_reserved_is_zero() {
    let mut router = ActionReplyRouter::new(2);
    let mut blocked = [false; MAX_LIVE_CONNECTIONS];
    let client = ClientId(9);
    router
        .register_connection(client, Arc::new(|_, _| DeliveryDecision::Delivered), None)
        .unwrap();
    terminal(&mut router, client, 42);
    // Simulate a credit accounting bug where global_reserved drops to 0 while a routed
    // reply is still queued in a connection slot.
    router.global_reserved = 0;
    let _ = router.pop_next_delivery(&mut blocked, false);
}
