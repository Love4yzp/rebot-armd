use super::*;

fn opened() -> (TorqueSequence, Instant) {
    let mut sequence = TorqueSequence::new();
    let opened_at = Instant::now();
    sequence.reset(opened_at);
    (sequence, opened_at)
}

#[test]
fn length_rotation_reserves_attempted_and_ambiguous_slots() {
    let (mut sequence, open) = opened();
    assert_eq!(sequence.next_len(open + Duration::from_millis(149)), None);
    let now = open + REUSE;
    assert_eq!(sequence.next_len(now), Some(3));
    assert_eq!(sequence.attempt(now, 0), None);
    assert_eq!(sequence.next_len(now), Some(3));
    for len in LENGTHS {
        assert_eq!(sequence.attempt(now, 1), Some(len));
        assert_eq!(sequence.next_len(now), None);
        sequence.abort();
    }
    assert_eq!(sequence.attempt(now + Duration::from_millis(149), 1), None);
    assert_eq!(sequence.attempt(now + REUSE, 1), Some(3));

    sequence.reset(now + REUSE);
    assert_eq!(sequence.evidence(0).state, TorqueReg::Unknown);
    assert_eq!(sequence.next_len(now + Duration::from_millis(299)), None);
    assert_eq!(sequence.next_len(now + Duration::from_millis(300)), Some(3));
}

#[test]
fn only_current_length_target_and_post_tx_order_can_supply_evidence() {
    let (mut sequence, open) = opened();
    let now = open + REUSE;
    sequence.invalidate(0b11);
    assert_eq!(sequence.attempt(now, 0b11), Some(3));
    sequence.record(0, &[0; 3], now);
    sequence.record(1, &[0; 3], now);
    sequence.invalidate(0b10);
    sequence.finish();
    assert_eq!(sequence.evidence(0).reads, 1);
    assert_eq!(sequence.evidence(1).reads, 0);
    assert!(sequence.evidence(1).last_torque_tx_seq > sequence.evidence(0).request_seq);

    assert_eq!(sequence.attempt(now, 0b11), Some(4));
    sequence.record(0, &[1; 3], now);
    sequence.record(1, &[0; 4], now);
    sequence.record(2, &[1; 4], now);
    sequence.finish();
    assert_eq!(sequence.evidence(0).state, TorqueReg::Off);
    assert_eq!(sequence.evidence(0).reads, 0);
    assert_eq!(sequence.evidence(1).reads, 1);
    assert_eq!(sequence.evidence(2).state, TorqueReg::Unknown);
}

#[test]
fn consecutive_equal_readbacks_are_required_on_each_axis() {
    let (mut sequence, open) = opened();
    let now = open + REUSE;
    sequence.invalidate(0b11);
    assert_eq!(sequence.attempt(now, 0b11), Some(3));
    sequence.record(0, &[0; 3], now);
    sequence.record(1, &[1; 3], now);
    sequence.finish();
    let first = sequence.evidence(1);
    assert_eq!(first.reads, 1);

    let next = now + Duration::from_millis(20);
    assert_eq!(sequence.attempt(next, 0b11), Some(4));
    sequence.record(0, &[1; 4], next);
    sequence.record(1, &[1; 4], next);
    sequence.finish();
    assert_eq!(sequence.evidence(0).reads, 1);
    let second = sequence.evidence(1);
    assert_eq!(second.state, TorqueReg::On);
    assert_eq!(second.reads, 2);
    assert_eq!(second.at, Some(now));
    assert!(second.request_seq > first.request_seq);
    assert_eq!(second.last_torque_tx_seq, first.last_torque_tx_seq);

    assert_eq!(sequence.attempt(next, 0b11), Some(5));
    sequence.record(1, &[0; 5], next);
    sequence.record(1, &[1; 5], next);
    sequence.finish();
    assert_eq!(sequence.evidence(0).reads, 0);
    let expiry = sequence.evidence(1);
    assert_eq!(expiry.state, TorqueReg::On);
    assert_eq!(expiry.request_seq, second.request_seq);
    assert_eq!(expiry.at, Some(now));
    assert_eq!(expiry.reads, 0);
}

#[test]
fn an_intervening_read_or_torque_attempt_breaks_the_pair() {
    let (mut sequence, open) = opened();
    let now = open + REUSE;
    assert_eq!(sequence.attempt(now, 0b01), Some(3));
    sequence.record(0, &[0; 3], now);
    sequence.finish();

    assert_eq!(sequence.attempt(now, 0b10), Some(4));
    sequence.abort();
    assert_eq!(sequence.attempt(now, 0b01), Some(5));
    sequence.record(0, &[0; 5], now);
    sequence.finish();
    assert_eq!(sequence.evidence(0).reads, 1);
    sequence.invalidate(0b01);
    let last = sequence.evidence(0);
    assert_eq!(last.state, TorqueReg::Off);
    assert_eq!(last.reads, 0);
    assert!(last.request_seq < last.last_torque_tx_seq);
    assert_eq!(sequence.attempt(now, 0b01), Some(6));
    sequence.record(0, &[0; 6], now);
    sequence.finish();
    assert_eq!(sequence.evidence(0).reads, 1);
}

#[test]
fn attributed_contradiction_revokes_previous_proof_before_exchange_drains() {
    let mut sequence = TorqueSequence::new();
    let open = Instant::now();
    sequence.reset(open);
    let now = open + REUSE;

    for len in [3, 4] {
        assert_eq!(sequence.attempt(now, 1), Some(len));
        sequence.record(0, &[0; 4][..usize::from(len)], now);
        sequence.finish();
    }
    assert_eq!(
        (sequence.evidence(0).state, sequence.evidence(0).reads),
        (TorqueReg::Off, 2)
    );

    assert_eq!(sequence.attempt(now, 1), Some(5));
    sequence.record(0, &[1; 5], now);
    assert_eq!(
        (sequence.evidence(0).state, sequence.evidence(0).reads),
        (TorqueReg::Off, 0)
    );
    sequence.abort();
    assert_eq!(sequence.evidence(0).reads, 0);
}

#[test]
fn recovery_pair_carries_oldest_on_sample_and_slides_on_third_read() {
    let (mut sequence, open) = opened();
    let first = open + REUSE;
    let second = first + Duration::from_millis(80);
    let third = second + Duration::from_millis(30);
    sequence.invalidate(1);
    for (len, at) in [(3, first), (4, second), (5, third)] {
        assert_eq!(sequence.attempt(at, 1), Some(len));
        sequence.record(0, &[1; 5][..usize::from(len)], at);
        sequence.finish();
        let evidence = sequence.evidence(0);
        if at != first {
            assert_eq!(evidence.reads, 2);
            assert_eq!(evidence.at, Some(if at == second { first } else { second }));
        }
    }
}
