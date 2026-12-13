use super::*;
use crate::diagnostics::tick::LockFreeTickStats;

fn sample(release_seq: u64) -> TickSample {
    TickSample {
        release_seq,
        release_us: 50,
        ..TickSample::default()
    }
}

fn amendment(release_seq: u64, release_us: u32) -> DiagAmend {
    DiagAmend {
        release_seq,
        release_us,
        post_overrun: None,
    }
}

#[test]
fn diag_scratch_is_reused_without_replaying_previous_samples_or_amendments() {
    let (mut tx, rx) = RingBuffer::new(4);
    let (mut atx, arx) = RingBuffer::new(4);
    let mut diag = DiagReceiver::new(rx, arx);
    let stats = LockFreeTickStats::new();
    let missed = AtomicU64::new(0);
    diag.drain(&stats, &missed);
    assert_eq!((diag.samples.capacity(), diag.amends.capacity()), (0, 0));

    let phases = PostOverrunPhasesUs {
        seal_us: 13,
        ..Default::default()
    };
    tx.push(sample(1)).unwrap();
    atx.push(amendment(1, 110)).unwrap();
    atx.push(DiagAmend {
        post_overrun: Some((phases, 88)),
        ..amendment(1, 70)
    })
    .unwrap();
    diag.drain(&stats, &missed);
    let storage = |d: &DiagReceiver| {
        (
            d.samples.as_ptr(),
            d.samples.capacity(),
            d.amends.as_ptr(),
            d.amends.capacity(),
        )
    };
    let warm = storage(&diag);
    assert!(warm.1 >= 1 && warm.3 >= 2);
    let first = stats.window().samples()[0];
    assert_eq!(first.release_us, 110);
    assert_eq!(first.post_phases_us, Some(phases));
    assert_eq!(first.post_cpu_us, Some(88));

    tx.push(sample(2)).unwrap();
    atx.push(amendment(1, 150)).unwrap();
    atx.push(amendment(77, 100)).unwrap();
    diag.drain(&stats, &missed);
    assert_eq!(storage(&diag), warm);
    assert_eq!(missed.load(Ordering::Relaxed), 1);
    diag.drain(&stats, &missed);
    assert_eq!(storage(&diag), warm);
    assert_eq!(missed.load(Ordering::Relaxed), 1);
    let window = stats.window();
    let rows = window.samples();
    assert_eq!(rows.len(), 2);
    assert_eq!((rows[0].release_seq, rows[0].release_us), (1, 150));
    assert_eq!(rows[0].post_cpu_us, Some(88));
    assert_eq!((rows[1].release_seq, rows[1].release_us), (2, 50));
    assert_eq!(rows[1].post_phases_us, None);
}

#[test]
fn oversized_diagnostic_batch_is_fully_recorded_then_released() {
    // A producer may refill a ring while it is being drained. A larger test ring
    // makes the resulting batch deterministic without scheduling a second thread.
    let count = DIAG_RING_CAPACITY + 1;
    let (mut tx, rx) = RingBuffer::new(count);
    let (mut atx, arx) = RingBuffer::new(count);
    let mut diag = DiagReceiver::new(rx, arx);
    let stats = LockFreeTickStats::new();
    let missed = AtomicU64::new(0);
    for seq in 1..=count as u64 {
        tx.push(sample(seq)).unwrap();
        atx.push(amendment(seq, 100 + seq as u32)).unwrap();
    }
    diag.drain(&stats, &missed);
    let window = stats.window();
    assert_eq!(window.samples().len(), count);
    for (index, row) in window.samples().iter().enumerate() {
        assert_eq!(row.release_seq, index as u64 + 1);
        assert_eq!(row.release_us, 101 + index as u32);
    }
    assert_eq!(missed.load(Ordering::Relaxed), 0);
    assert_eq!((diag.samples.capacity(), diag.amends.capacity()), (0, 0));
}
