use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use armd::rt_core::broker::{ClientId, Submit, TransitionOp};

use super::damiao_writer_expired::WriterRig;

fn relative_frame_trace(trace: &str) -> Vec<(Option<i64>, &str)> {
    let mut first_frame_time = None;
    trace
        .lines()
        .map(|line| match line.split_once(' ') {
            Some((timestamp, frame)) => {
                let timestamp = timestamp
                    .parse::<i64>()
                    .expect("frame time in microseconds");
                let origin = *first_frame_time.get_or_insert(timestamp);
                (Some(timestamp - origin), frame)
            }
            None => (None, line),
        })
        .collect()
}

#[tokio::test]
async fn damiao_writer_frames_match_baseline_in_release_and_subrelease_wake() {
    let mut rig = WriterRig::start(false).await;
    // Delay one enable reply, forcing the real executor to run Window 2.
    rig.bus
        .with(|s| s.motors[0].torque_reply_delay = Duration::from_millis(27));
    let mut trace = String::new();
    rig.release("idle", &mut trace).await;
    let authority = rig.authority().await;
    rig.handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            1,
            authority,
            Instant::now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();

    let mut saw_wake = false;
    for phase in ["enable", "retry", "confirm", "steady"] {
        rig.release(phase, &mut trace).await;
        saw_wake |= rig.handle.stats().wakes.load(Ordering::Acquire) > 0;
    }
    assert!(saw_wake, "script must run a real sub-release wake");
    // Captured at d4a76c11 through the same start_executor_with_hooks entry point.
    // The startup survey shifts the release grid. Compare frame timing from the
    // first post-survey frame and preserve the frame bytes and order exactly.
    assert_eq!(
        relative_frame_trace(&trace),
        relative_frame_trace(include_str!("damiao_writer_trace.d4a76c11.txt")),
    );
}
