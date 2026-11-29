use super::*;

pub(super) fn extract_lease_loss_gen_value(v: &Value) -> Option<u64> {
    if v.get("type").and_then(Value::as_str) == Some("lease_lost") {
        v.get("generation").and_then(Value::as_u64)
    } else {
        None
    }
}

pub(super) fn extract_lease_loss_gen(msg: &Message) -> Option<u64> {
    let Message::Text(t) = msg else { return None; };
    let v: Value = serde_json::from_str(t).ok()?;
    extract_lease_loss_gen_value(&v)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum WriteErr {
    Timeout,
    Closed,
}

async fn write_ws_frame(
    #[cfg_attr(not(any(test, feature = "testing")), allow(unused_variables))]
    connection_id: &str,
    sender: &mut futures_util::stream::SplitSink<WebSocket, Message>,
    msg: Message,
    timeout_dur: Duration,
) -> Result<(), WriteErr> {
    tokio::time::timeout(timeout_dur, async {
        #[cfg(any(test, feature = "testing"))]
        if TEST_WS_WRITE_HOOKS_ACTIVE.load(Ordering::Acquire) {
            record_test_ws_write_attempt(connection_id, &msg);
            let stall_once = {
                let mut set = TEST_WS_WRITE_STALL_ONCE_CONNS.lock().unwrap_or_else(|e| e.into_inner());
                set.remove(connection_id)
            };
            if stall_once {
                refresh_write_hooks_active();
                struct OnceBlockedGuard(String);
                impl Drop for OnceBlockedGuard {
                    fn drop(&mut self) {
                        let mut map = TEST_WS_WRITE_PAUSED_CONNS.lock().unwrap_or_else(|e| e.into_inner());
                        if let Some(c) = map.get_mut(&self.0) {
                            *c = c.saturating_sub(1);
                            if *c == 0 {
                                map.remove(&self.0);
                            }
                        }
                        drop(map);
                        refresh_write_hooks_active();
                    }
                }
                {
                    let mut map = TEST_WS_WRITE_PAUSED_CONNS.lock().unwrap_or_else(|e| e.into_inner());
                    *map.entry(connection_id.to_owned()).or_insert(0) += 1;
                }
                let _guard = OnceBlockedGuard(connection_id.to_owned());
                std::future::pending::<()>().await;
            }
            let is_paused = || {
                TEST_WS_WRITE_PAUSED_CONNS
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .contains_key(connection_id)
            };
            if is_paused() {
                struct BlockedGuard(String);
                impl Drop for BlockedGuard {
                    fn drop(&mut self) {
                        let mut map = TEST_WS_WRITE_PAUSED_CONNS.lock().unwrap_or_else(|e| e.into_inner());
                        if let Some(c) = map.get_mut(&self.0) {
                            *c = c.saturating_sub(1);
                        }
                    }
                }
                {
                    let mut map = TEST_WS_WRITE_PAUSED_CONNS.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(c) = map.get_mut(connection_id) {
                        *c += 1;
                    }
                }
                let _guard = BlockedGuard(connection_id.to_owned());
                while is_paused() {
                    let notified = TEST_WS_WRITE_UNPAUSE.notified();
                    if !is_paused() {
                        break;
                    }
                    notified.await;
                }
            }
        }
        sender.send(msg).await
    })
    .await
    .map_err(|_| WriteErr::Timeout)?
    .map_err(|_| WriteErr::Closed)
}

pub(super) async fn write_ws_frame_bounded(
    connection_id: &str,
    sender: &mut futures_util::stream::SplitSink<WebSocket, Message>,
    msg: Message,
    timeout_dur: Duration,
    fatal_triggered: &AtomicBool,
    fatal_notify: &tokio::sync::Notify,
) -> Result<(), WriteErr> {
    let write_fut = write_ws_frame(connection_id, sender, msg, timeout_dur);
    // Keep fatal abandonment grace short so abandoning a stalled in-progress write leaves ample
    // bounded budget to attempt queued urgent replies, the fatal frame, and Close.
    let fatal_grace = timeout_dur
        .min(Duration::from_millis(120))
        .max(Duration::from_millis(20));
    tokio::select! {
        res = write_fut => res,
        _ = async {
            if !fatal_triggered.load(Ordering::Acquire) {
                fatal_notify.notified().await;
            }
            tokio::time::sleep(fatal_grace).await;
        } => Err(WriteErr::Timeout),
    }
}

async fn send_best_effort_close(
    #[cfg_attr(not(any(test, feature = "testing")), allow(unused_variables))]
    connection_id: &str,
    sender: &mut futures_util::stream::SplitSink<WebSocket, Message>,
    frame: CloseFrame,
) {
    let msg = Message::Close(Some(frame));
    #[cfg(any(test, feature = "testing"))]
    if TEST_WS_WRITE_HOOKS_ACTIVE.load(Ordering::Acquire) {
        record_test_ws_write_attempt(connection_id, &msg);
    }
    let _ = tokio::time::timeout(Duration::from_millis(50), async {
        let _ = sender.send(msg).await;
        let _ = sender.flush().await;
        let _ = sender.close().await;
    })
    .await;
}

#[allow(clippy::too_many_arguments)]
pub(super) async fn flush_urgent_then_fatal_and_close(
    connection_id: &str,
    sender: &mut futures_util::stream::SplitSink<WebSocket, Message>,
    fatal: &FatalClose,
    fatal_triggered: &AtomicBool,
    fatal_notify: &tokio::sync::Notify,
    last_wire_epoch: &mut Option<(u64, Option<Value>)>,
    estop_out_rx: &mut mpsc::Receiver<Value>,
    stop_out_rx: &mut mpsc::Receiver<Value>,
    estop_admitted_count: &AtomicU64,
    estop_replies_delivered: &mut u64,
    in_flight_estops: &AtomicUsize,
    in_flight_stops: &AtomicUsize,
    urgent_done_notify: &tokio::sync::Notify,
    refusal_log: &mut refusal_log::RefusalLog,
) {
    // Always publish the fatal flag before starting the urgent flush and close.
    fatal_triggered.store(true, Ordering::Release);
    fatal_notify.notify_waiters();
    let total_grace = ws_write_timeout(connection_id).min(WS_FATAL_FLUSH_TIMEOUT);
    // Give each urgent reply and the fatal frame its own short bounded budget so a single stalled
    // write never starves subsequent urgent replies, the fatal error frame, or Close.
    let per_frame_budget = (total_grace / 4).clamp(Duration::from_millis(20), Duration::from_millis(80));
    let fatal_budget = per_frame_budget.min(total_grace.max(Duration::from_millis(20)));
    let urgent_budget = total_grace.saturating_sub(fatal_budget).max(per_frame_budget);
    let urgent_deadline = tokio::time::Instant::now() + urgent_budget;
    let urgent_rem = || urgent_deadline.saturating_duration_since(tokio::time::Instant::now());
    let mut socket_closed = false;

    // 1. Attempt all already-queued urgent E-stop and Stop replies BEFORE fatal error + Close.
    //    Always check the remaining urgent budget BEFORE dequeuing a reply.
    while !socket_closed {
        let r = urgent_rem();
        if r.is_zero() {
            break;
        }
        if let Ok(mut val) = estop_out_rx.try_recv() {
            enforce_monotonic_epoch(last_wire_epoch, &mut val);
            refusal_log.note(connection_id, &val);
            match write_ws_frame(connection_id, sender, Message::Text(val.to_string().into()), per_frame_budget.min(r)).await {
                Ok(()) => { *estop_replies_delivered += 1; }
                Err(WriteErr::Timeout) => {}
                Err(WriteErr::Closed) => { socket_closed = true; }
            }
        } else if let Ok(mut val) = stop_out_rx.try_recv() {
            enforce_monotonic_epoch(last_wire_epoch, &mut val);
            refusal_log.note(connection_id, &val);
            if matches!(
                write_ws_frame(connection_id, sender, Message::Text(val.to_string().into()), per_frame_budget.min(r)).await,
                Err(WriteErr::Closed)
            ) {
                socket_closed = true;
            }
        } else {
            break;
        }
    }

    // 2. If urgent E-stop/Stop replies admitted before close are still in-flight, wait within
    //    the bounded urgent budget so they are attempted BEFORE the fatal error frame and Close.
    //    Check the deadline arm first under `biased;` so an expired budget never dequeues a reply.
    while !socket_closed
        && (in_flight_estops.load(Ordering::SeqCst) > 0 || in_flight_stops.load(Ordering::SeqCst) > 0)
    {
        if urgent_rem().is_zero() {
            break;
        }
        tokio::select! {
            biased;
            _ = tokio::time::sleep_until(urgent_deadline) => { break; }
            msg = estop_out_rx.recv() => match msg {
                Some(mut val) => {
                    let r2 = urgent_rem().max(Duration::from_millis(1));
                    enforce_monotonic_epoch(last_wire_epoch, &mut val);
                    refusal_log.note(connection_id, &val);
                    match write_ws_frame(connection_id, sender, Message::Text(val.to_string().into()), per_frame_budget.min(r2)).await {
                        Ok(()) => { *estop_replies_delivered += 1; }
                        Err(WriteErr::Timeout) => {}
                        Err(WriteErr::Closed) => { socket_closed = true; }
                    }
                }
                None => break,
            },
            msg = stop_out_rx.recv() => match msg {
                Some(mut val) => {
                    let r2 = urgent_rem().max(Duration::from_millis(1));
                    enforce_monotonic_epoch(last_wire_epoch, &mut val);
                    refusal_log.note(connection_id, &val);
                    if matches!(
                        write_ws_frame(connection_id, sender, Message::Text(val.to_string().into()), per_frame_budget.min(r2)).await,
                        Err(WriteErr::Closed)
                    ) {
                        socket_closed = true;
                    }
                }
                None => break,
            },
            _ = urgent_done_notify.notified() => {}
        }
    }

    // Drain any final urgent reply pushed right before the in-flight guard dropped (check budget
    // BEFORE dequeuing).
    while !socket_closed {
        let r = urgent_rem();
        if r.is_zero() {
            break;
        }
        if let Ok(mut val) = estop_out_rx.try_recv() {
            enforce_monotonic_epoch(last_wire_epoch, &mut val);
            refusal_log.note(connection_id, &val);
            match write_ws_frame(connection_id, sender, Message::Text(val.to_string().into()), per_frame_budget.min(r)).await {
                Ok(()) => { *estop_replies_delivered += 1; }
                Err(WriteErr::Timeout) => {}
                Err(WriteErr::Closed) => { socket_closed = true; }
            }
        } else if let Ok(mut val) = stop_out_rx.try_recv() {
            enforce_monotonic_epoch(last_wire_epoch, &mut val);
            refusal_log.note(connection_id, &val);
            if matches!(
                write_ws_frame(connection_id, sender, Message::Text(val.to_string().into()), per_frame_budget.min(r)).await,
                Err(WriteErr::Closed)
            ) {
                socket_closed = true;
            }
        } else {
            break;
        }
    }

    let undelivered_estop = estop_admitted_count.load(Ordering::SeqCst) > *estop_replies_delivered;
    let close_frame = fatal.close_frame(undelivered_estop);

    // 3. Always attempt the fatal error frame with its own short bounded budget BEFORE Close
    //    (unless the underlying socket is already closed).
    if !socket_closed
        && matches!(
            write_ws_frame(
                connection_id,
                sender,
                Message::Text(fatal.error_value(undelivered_estop).to_string().into()),
                fatal_budget,
            )
            .await,
            Err(WriteErr::Closed)
        )
    {
        socket_closed = true;
    }

    // 4. Finally send Close (trying normal bounded write first, then best-effort direct Close
    //    so any undelivered E-stop remains visible in the CloseFrame reason).
    if !socket_closed
        && write_ws_frame(connection_id, sender, Message::Close(Some(close_frame.clone())), fatal_budget)
            .await
            .is_ok()
    {
        let _ = tokio::time::timeout(Duration::from_millis(50), async {
            let _ = sender.flush().await;
            let _ = sender.close().await;
        })
        .await;
        return;
    }
    send_best_effort_close(connection_id, sender, close_frame).await;
}
