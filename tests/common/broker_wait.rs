//! Single-consumer fixtures drain the broker in submission order.
use armd::rt_core::broker::{Outcome, Reply, RequestId};
use armd::rt_core::executor::RtExecutorHandle;
use std::time::{Duration, Instant};

pub(super) fn select_reply(
    req: RequestId,
    reply: Reply,
    accept: impl FnOnce(Reply) -> Option<Reply>,
) -> Option<Result<Reply, Reply>> {
    if reply.request() != req {
        return None;
    }
    // Refused consumes both reservations. There can be no later terminal.
    match accept(reply) {
        Some(expected) => Some(Ok(expected)),
        None if matches!(reply, Reply::Refused { .. }) => Some(Err(reply)),
        None => None,
    }
}

pub fn wait_broker_reply(
    handle: &RtExecutorHandle,
    req: RequestId,
    deadline: Instant,
    mut accept: impl FnMut(Reply) -> Option<Reply>,
) -> Reply {
    while Instant::now() < deadline {
        let mut found = None;
        handle.broker().lock().unwrap().poll(|_, reply| {
            if found.is_none() {
                found = select_reply(req, reply, &mut accept);
            }
            true
        });
        if let Some(result) = found {
            // Fail outside the broker lock so teardown can still drain the queue.
            return result.unwrap_or_else(|reply| panic!("unexpected broker refusal: {reply:?}"));
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    panic!("broker request {req:?} did not receive expected reply before deadline");
}

pub fn wait_broker_terminal_until(
    handle: &RtExecutorHandle,
    req: RequestId,
    deadline: Instant,
) -> Outcome {
    match wait_broker_reply(handle, req, deadline, |r| {
        matches!(r, Reply::Terminal { .. }).then_some(r)
    }) {
        Reply::Terminal { outcome, .. } => outcome,
        other => unreachable!("unexpected reply: {other:?}"),
    }
}

#[allow(dead_code)] // Lock-proof tests use an absolute deadline shared by all operations.
pub fn wait_broker_terminal(handle: &RtExecutorHandle, req: RequestId, timeout: Duration) -> Outcome {
    wait_broker_terminal_until(handle, req, Instant::now() + timeout)
}
