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
    sequence.record(0, &[0; 3]);
    sequence.record(1, &[0; 3]);
    sequence.invalidate(0b10);
    sequence.finish(now);
    assert_eq!(sequence.evidence(0).reads, 1);
    assert_eq!(sequence.evidence(1).reads, 0);
    assert!(sequence.evidence(1).last_torque_tx_seq > sequence.evidence(0).request_seq);

    assert_eq!(sequence.attempt(now, 0b11), Some(4));
    sequence.record(0, &[1; 3]);
    sequence.record(1, &[0; 4]);
    sequence.record(2, &[1; 4]);
    sequence.finish(now);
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
    sequence.record(0, &[0; 3]);
    sequence.record(1, &[1; 3]);
    sequence.finish(now);
    let first = sequence.evidence(1);
    assert_eq!(first.reads, 1);

    let next = now + Duration::from_millis(20);
    assert_eq!(sequence.attempt(next, 0b11), Some(4));
    sequence.record(0, &[1; 4]);
    sequence.record(1, &[1; 4]);
    sequence.finish(next);
    assert_eq!(sequence.evidence(0).reads, 1);
    let second = sequence.evidence(1);
    assert_eq!(second.state, TorqueReg::On);
    assert_eq!(second.reads, 2);
    assert_eq!(second.at, Some(next));
    assert!(second.request_seq > first.request_seq);
    assert_eq!(second.last_torque_tx_seq, first.last_torque_tx_seq);

    assert_eq!(sequence.attempt(next, 0b11), Some(5));
    sequence.record(1, &[0; 5]);
    sequence.record(1, &[1; 5]);
    sequence.finish(next);
    assert_eq!(sequence.evidence(0).reads, 0);
    let expiry = sequence.evidence(1);
    assert_eq!(expiry.state, TorqueReg::On);
    assert_eq!(expiry.request_seq, second.request_seq);
    assert_eq!(expiry.at, Some(next));
    assert_eq!(expiry.reads, 0);
}

#[test]
fn an_intervening_read_or_torque_attempt_breaks_the_pair() {
    let (mut sequence, open) = opened();
    let now = open + REUSE;
    assert_eq!(sequence.attempt(now, 0b01), Some(3));
    sequence.record(0, &[0; 3]);
    sequence.finish(now);

    assert_eq!(sequence.attempt(now, 0b10), Some(4));
    sequence.abort();
    assert_eq!(sequence.attempt(now, 0b01), Some(5));
    sequence.record(0, &[0; 5]);
    sequence.finish(now);
    assert_eq!(sequence.evidence(0).reads, 1);
    sequence.invalidate(0b01);
    let last = sequence.evidence(0);
    assert_eq!(last.state, TorqueReg::Off);
    assert_eq!(last.reads, 0);
    assert!(last.request_seq < last.last_torque_tx_seq);
    assert_eq!(sequence.attempt(now, 0b01), Some(6));
    sequence.record(0, &[0; 6]);
    sequence.finish(now);
    assert_eq!(sequence.evidence(0).reads, 1);
}
