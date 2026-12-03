use std::borrow::Cow;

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

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum BoundedWriteErr {
    Timeout {
        frame_kind: String,
        bytes: usize,
        elapsed_ms: u64,
    },
    Closed,
}

pub(super) fn channel_depth<T>(tx: &mpsc::Sender<T>) -> usize {
    tx.max_capacity().saturating_sub(tx.capacity())
}

pub(super) fn value_frame_kind(val: &Value) -> Cow<'static, str> {
    match val.get("type").and_then(Value::as_str) {
        Some(kind) => Cow::Owned(kind.to_owned()),
        None => Cow::Borrowed("observation"),
    }
}

pub(super) fn message_bytes(msg: &Message) -> usize {
    match msg {
        Message::Text(t) => t.len(),
        Message::Binary(b) => b.len(),
        Message::Ping(p) | Message::Pong(p) => p.len(),
        Message::Close(Some(cf)) => 2 + cf.reason.len(),
        Message::Close(None) => 0,
    }
}

#[derive(Debug, Clone)]
pub(super) struct FatalClose {
    pub(super) code: &'static str,
    message: &'static str,
    pub(super) queue_depth: Option<usize>,
    pub(super) frame_kind: Option<Cow<'static, str>>,
    pub(super) bytes: Option<usize>,
    pub(super) write_elapsed_ms: Option<u64>,
}

impl FatalClose {
    const OUTBOUND_QUEUE_FULL_MSG: &'static str =
        "WebSocket outbound control reply queue saturated; closing connection";
    const URGENT_QUEUE_FULL_MSG: &'static str =
        "WebSocket urgent reply queue saturated; closing connection";
    const WRITE_TIMEOUT_MSG: &'static str = "WebSocket write timed out; closing connection";

    #[cfg(test)]
    pub(super) fn outbound_queue_full() -> Self {
        Self {
            code: "OUTBOUND_QUEUE_FULL",
            message: Self::OUTBOUND_QUEUE_FULL_MSG,
            queue_depth: None,
            frame_kind: None,
            bytes: None,
            write_elapsed_ms: None,
        }
    }

    pub(super) fn outbound_queue_full_for_value(queue_depth: usize, val: &Value) -> Self {
        Self {
            code: "OUTBOUND_QUEUE_FULL",
            message: Self::OUTBOUND_QUEUE_FULL_MSG,
            queue_depth: Some(queue_depth),
            frame_kind: Some(value_frame_kind(val)),
            bytes: Some(val.to_string().len()),
            write_elapsed_ms: None,
        }
    }

    pub(super) fn outbound_queue_full_for_message(
        queue_depth: usize,
        frame_kind: &'static str,
        msg: &Message,
    ) -> Self {
        Self {
            code: "OUTBOUND_QUEUE_FULL",
            message: Self::OUTBOUND_QUEUE_FULL_MSG,
            queue_depth: Some(queue_depth),
            frame_kind: Some(Cow::Borrowed(frame_kind)),
            bytes: Some(message_bytes(msg)),
            write_elapsed_ms: None,
        }
    }

    pub(super) fn urgent_queue_full_for_value(queue_depth: usize, val: &Value) -> Self {
        Self {
            code: "URGENT_QUEUE_FULL",
            message: Self::URGENT_QUEUE_FULL_MSG,
            queue_depth: Some(queue_depth),
            frame_kind: Some(value_frame_kind(val)),
            bytes: Some(val.to_string().len()),
            write_elapsed_ms: None,
        }
    }

    pub(super) fn urgent_queue_full_raw(
        queue_depth: usize,
        frame_kind: impl Into<Cow<'static, str>>,
        bytes: Option<usize>,
    ) -> Self {
        Self {
            code: "URGENT_QUEUE_FULL",
            message: Self::URGENT_QUEUE_FULL_MSG,
            queue_depth: Some(queue_depth),
            frame_kind: Some(frame_kind.into()),
            bytes,
            write_elapsed_ms: None,
        }
    }

    pub(super) fn write_timeout_with(
        frame_kind: impl Into<Cow<'static, str>>,
        bytes: usize,
        write_elapsed_ms: u64,
    ) -> Self {
        Self {
            code: "WRITE_TIMEOUT",
            message: Self::WRITE_TIMEOUT_MSG,
            queue_depth: None,
            frame_kind: Some(frame_kind.into()),
            bytes: Some(bytes),
            write_elapsed_ms: Some(write_elapsed_ms),
        }
    }

    fn error_value(&self, estop_latched: bool) -> Value {
        let mut v = json!({
            "type": "error",
            "status": 503,
            "code": self.code,
            "error": self.code,
            "message": self.message,
        });
        if estop_latched {
            v["estop_latched"] = json!(true);
        }
        v
    }

    fn close_frame(&self, estop_latched: bool) -> CloseFrame {
        let reason = if estop_latched {
            format!("ESTOP_LATCHED:{}", self.code)
        } else {
            self.code.to_string()
        };
        CloseFrame {
            code: 1013,
            reason: reason.into(),
        }
    }
}

pub(super) struct InFlightUrgentGuard {
    counter: Arc<AtomicUsize>,
    notify: Arc<tokio::sync::Notify>,
}

impl Drop for InFlightUrgentGuard {
    fn drop(&mut self) {
        self.counter.fetch_sub(1, Ordering::SeqCst);
        self.notify.notify_waiters();
    }
}

#[derive(Clone)]
pub(super) struct WsWriterHandle {
    pub(super) estop_tx: mpsc::Sender<Value>,
    pub(super) stop_tx: mpsc::Sender<Value>,
    pub(super) auth_tx: mpsc::Sender<Value>,
    pub(super) ordinary_tx: mpsc::Sender<Value>,
    pub(super) fatal_tx: mpsc::Sender<FatalClose>,
    pub(super) fatal_triggered: Arc<AtomicBool>,
    pub(super) fatal_notify: Arc<tokio::sync::Notify>,
    pub(super) estop_admitted_count: Arc<AtomicU64>,
    pub(super) in_flight_estops: Arc<AtomicUsize>,
    pub(super) in_flight_stops: Arc<AtomicUsize>,
    pub(super) urgent_done_notify: Arc<tokio::sync::Notify>,
}

impl WsWriterHandle {
    pub(super) fn trigger_fatal(&self, fatal: FatalClose) {
        self.fatal_triggered.store(true, Ordering::Release);
        self.fatal_notify.notify_waiters();
        let _ = self.fatal_tx.try_send(fatal);
    }

    pub(super) fn is_fatal(&self) -> bool {
        self.fatal_triggered.load(Ordering::Acquire)
    }

    /// True only once `writer_task` has dropped its receivers and closed the outbound pipeline.
    pub(super) fn is_writer_closed(&self) -> bool {
        self.estop_tx.is_closed()
    }

    pub(super) fn mark_estop_admitted(&self) {
        self.estop_admitted_count.fetch_add(1, Ordering::SeqCst);
    }

    pub(super) fn enter_in_flight_estop(&self) -> InFlightUrgentGuard {
        self.in_flight_estops.fetch_add(1, Ordering::SeqCst);
        InFlightUrgentGuard {
            counter: self.in_flight_estops.clone(),
            notify: self.urgent_done_notify.clone(),
        }
    }

    pub(super) fn enter_in_flight_stop(&self) -> InFlightUrgentGuard {
        self.in_flight_stops.fetch_add(1, Ordering::SeqCst);
        InFlightUrgentGuard {
            counter: self.in_flight_stops.clone(),
            notify: self.urgent_done_notify.clone(),
        }
    }

    /// `auth_ack` send from the off-reader auth task via its dedicated reserved queue.
    /// On overflow, signals the shared fatal close path (`fatal_triggered = true` before sending
    /// `FatalClose`) so `writer_task` owns the urgent flush and close without ever aborting the reader.
    pub(super) async fn send_auth(&self, reply: Value) -> bool {
        if self.is_fatal() {
            return false;
        }
        match self.auth_tx.try_send(reply) {
            Ok(()) => true,
            Err(mpsc::error::TrySendError::Full(reply)) => {
                tokio::task::yield_now().await;
                if self.is_fatal() {
                    return false;
                }
                match self.auth_tx.try_send(reply) {
                    Ok(()) => true,
                    Err(mpsc::error::TrySendError::Full(reply)) => {
                        self.trigger_fatal(FatalClose::outbound_queue_full_for_value(
                            channel_depth(&self.auth_tx),
                            &reply,
                        ));
                        false
                    }
                    Err(mpsc::error::TrySendError::Closed(_)) => false,
                }
            }
            Err(mpsc::error::TrySendError::Closed(_)) => false,
        }
    }

    /// Non-blocking ordinary control reply send (reader / immediate reject). Never drops
    /// silently: if the ordinary queue is full, triggers connection close with an error frame.
    pub(super) fn try_send_ordinary_control(&self, reply: Value) -> bool {
        if self.is_fatal() {
            return false;
        }
        match self.ordinary_tx.try_send(reply) {
            Ok(()) => true,
            Err(mpsc::error::TrySendError::Full(reply)) => {
                self.trigger_fatal(FatalClose::outbound_queue_full_for_value(
                    channel_depth(&self.ordinary_tx),
                    &reply,
                ));
                false
            }
            Err(mpsc::error::TrySendError::Closed(_)) => false,
        }
    }

    /// Non-blocking ordinary control send distinguishing channel saturation (`Full`) from a closed
    /// or fatal socket (`Closed`), used by the per-connection `ActionReplyRouter` WS sink so
    /// router reply credits remain held across backpressure and release on enqueue or close.
    pub(super) fn try_send_ordinary_control_result(&self, reply: Value) -> Result<(), mpsc::error::TrySendError<()>> {
        if self.is_fatal() {
            return Err(mpsc::error::TrySendError::Closed(()));
        }
        self.ordinary_tx.try_send(reply).map_err(|e| match e {
            mpsc::error::TrySendError::Full(_) => mpsc::error::TrySendError::Full(()),
            mpsc::error::TrySendError::Closed(_) => mpsc::error::TrySendError::Closed(()),
        })
    }

    /// Ordinary control reply send from async worker / cancellation tasks. Tries non-blocking
    /// first; yields once if the writer task simply hasn't been polled yet in a tight burst,
    /// then closes the connection with an explicit error frame if still full. Never drops.
    pub(super) async fn send_ordinary_control(&self, reply: Value) -> bool {
        if self.is_fatal() {
            return false;
        }
        match self.ordinary_tx.try_send(reply) {
            Ok(()) => true,
            Err(mpsc::error::TrySendError::Full(reply)) => {
                tokio::task::yield_now().await;
                if self.is_fatal() {
                    return false;
                }
                match self.ordinary_tx.try_send(reply) {
                    Ok(()) => true,
                    Err(mpsc::error::TrySendError::Full(reply)) => {
                        self.trigger_fatal(FatalClose::outbound_queue_full_for_value(
                            channel_depth(&self.ordinary_tx),
                            &reply,
                        ));
                        false
                    }
                    Err(mpsc::error::TrySendError::Closed(_)) => false,
                }
            }
            Err(mpsc::error::TrySendError::Closed(_)) => false,
        }
    }

    pub(super) fn try_reserve_estop(&self) -> Result<mpsc::OwnedPermit<Value>, mpsc::error::TrySendError<()>> {
        self.estop_tx.clone().try_reserve_owned().map_err(|e| match e {
            mpsc::error::TrySendError::Full(_) => mpsc::error::TrySendError::Full(()),
            mpsc::error::TrySendError::Closed(_) => mpsc::error::TrySendError::Closed(()),
        })
    }

    /// Fallback delivery for an E-stop reply whose initial non-blocking urgent reservation hit
    /// capacity: waits for the next freed urgent slot so an E-stop reply is never dropped.
    pub(super) async fn send_estop_blocking(&self, reply: Value) -> bool {
        self.estop_tx.send(reply).await.is_ok()
    }

    pub(super) fn try_reserve_stop(&self) -> Result<mpsc::OwnedPermit<Value>, mpsc::error::TrySendError<()>> {
        self.stop_tx.clone().try_reserve_owned().map_err(|e| match e {
            mpsc::error::TrySendError::Full(_) => mpsc::error::TrySendError::Full(()),
            mpsc::error::TrySendError::Closed(_) => mpsc::error::TrySendError::Closed(()),
        })
    }

    pub(super) fn stop_queue_depth(&self) -> usize {
        channel_depth(&self.stop_tx)
    }

    pub(super) fn try_send_stop_or_fatal(&self, reply: Value) {
        if let Err(err) = self.stop_tx.try_send(reply) {
            let reply = match err {
                mpsc::error::TrySendError::Full(r) | mpsc::error::TrySendError::Closed(r) => r,
            };
            self.trigger_fatal(FatalClose::urgent_queue_full_for_value(
                self.stop_queue_depth(),
                &reply,
            ));
        }
    }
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
    frame_kind: &str,
    timeout_dur: Duration,
    fatal_triggered: &AtomicBool,
    fatal_notify: &tokio::sync::Notify,
) -> Result<(), BoundedWriteErr> {
    let bytes = message_bytes(&msg);
    let started = Instant::now();
    let write_fut = write_ws_frame(connection_id, sender, msg, timeout_dur);
    // Keep fatal abandonment grace short so abandoning a stalled in-progress write leaves ample
    // bounded budget to attempt queued urgent replies, the fatal frame, and Close.
    let fatal_grace = timeout_dur
        .min(Duration::from_millis(120))
        .max(Duration::from_millis(20));
    let res = tokio::select! {
        res = write_fut => res,
        _ = async {
            if !fatal_triggered.load(Ordering::Acquire) {
                fatal_notify.notified().await;
            }
            tokio::time::sleep(fatal_grace).await;
        } => Err(WriteErr::Timeout),
    };
    match res {
        Ok(()) => Ok(()),
        Err(WriteErr::Closed) => Err(BoundedWriteErr::Closed),
        Err(WriteErr::Timeout) => Err(BoundedWriteErr::Timeout {
            frame_kind: frame_kind.to_owned(),
            bytes,
            elapsed_ms: started.elapsed().as_millis().min(u128::from(u64::MAX)) as u64,
        }),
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

fn log_writer_fatal(
    connection_id: &str,
    fatal: &FatalClose,
    client_id: Option<&str>,
    lease_generation: Option<u64>,
) {
    tracing::warn!(
        connection_id = connection_id,
        code = fatal.code,
        client_id = client_id,
        lease_generation = lease_generation,
        queue_depth = fatal.queue_depth,
        frame_kind = fatal.frame_kind.as_deref(),
        bytes = fatal.bytes,
        write_elapsed_ms = fatal.write_elapsed_ms,
        "WS writer fatal close (1013)"
    );
}

#[allow(clippy::too_many_arguments)]
pub(super) async fn flush_urgent_then_fatal_and_close(
    connection_id: &str,
    sender: &mut futures_util::stream::SplitSink<WebSocket, Message>,
    fatal: &FatalClose,
    client_id: Option<&str>,
    lease_generation: Option<u64>,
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
    // Always publish the fatal flag and log the trigger reason BEFORE any awaited I/O.
    fatal_triggered.store(true, Ordering::Release);
    fatal_notify.notify_waiters();
    log_writer_fatal(connection_id, fatal, client_id, lease_generation);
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;
    use tracing::field::{Field, Visit};
    use tracing::{Event, Level, Subscriber};
    use tracing_subscriber::layer::{Context, SubscriberExt};
    use tracing_subscriber::Layer;

    #[derive(Debug, Clone)]
    struct RecordedEvent {
        level: Level,
        fields: HashMap<String, String>,
    }

    #[derive(Default)]
    struct FieldCollector(HashMap<String, String>);

    impl Visit for FieldCollector {
        fn record_u64(&mut self, field: &Field, value: u64) {
            self.0.insert(field.name().to_owned(), value.to_string());
        }

        fn record_str(&mut self, field: &Field, value: &str) {
            self.0.insert(field.name().to_owned(), value.to_owned());
        }

        fn record_debug(&mut self, field: &Field, value: &dyn std::fmt::Debug) {
            self.0.insert(
                field.name().to_owned(),
                format!("{value:?}").trim_matches('"').to_owned(),
            );
        }
    }

    struct CaptureLayer(Arc<Mutex<Vec<RecordedEvent>>>);

    impl<S: Subscriber> Layer<S> for CaptureLayer {
        fn on_event(&self, event: &Event<'_>, _ctx: Context<'_, S>) {
            if !event.metadata().target().ends_with("::writer") {
                return;
            }
            let mut collector = FieldCollector::default();
            event.record(&mut collector);
            self.0.lock().unwrap().push(RecordedEvent {
                level: *event.metadata().level(),
                fields: collector.0,
            });
        }
    }

    #[test]
    fn writer_fatal_warn_includes_connection_code_lease_and_trigger_fields() {
        let events = Arc::new(Mutex::new(Vec::new()));
        let sub = tracing_subscriber::registry().with(CaptureLayer(events.clone()));

        let ack = json!({"type": "command_ack", "request_id": 42});
        let ack_len = ack.to_string().len();

        tracing::subscriber::with_default(sub, || {
            log_writer_fatal(
                "ws-11",
                &FatalClose::outbound_queue_full_for_value(64, &ack),
                Some("client-a"),
                Some(9),
            );
            log_writer_fatal(
                "ws-12",
                &FatalClose::urgent_queue_full_raw(8, "lease_lost", Some(53)),
                None,
                None,
            );
            log_writer_fatal(
                "ws-13",
                &FatalClose::write_timeout_with("observation", 1920, 5004),
                Some("client-b"),
                Some(12),
            );
        });

        let recorded = events.lock().unwrap();
        assert_eq!(recorded.len(), 3);

        let e0 = &recorded[0];
        assert_eq!(e0.level, Level::WARN);
        assert_eq!(e0.fields.get("connection_id").map(String::as_str), Some("ws-11"));
        assert_eq!(e0.fields.get("code").map(String::as_str), Some("OUTBOUND_QUEUE_FULL"));
        assert_eq!(e0.fields.get("client_id").map(String::as_str), Some("client-a"));
        assert_eq!(e0.fields.get("lease_generation").map(String::as_str), Some("9"));
        assert_eq!(e0.fields.get("queue_depth").map(String::as_str), Some("64"));
        assert_eq!(e0.fields.get("frame_kind").map(String::as_str), Some("command_ack"));
        assert_eq!(
            e0.fields.get("bytes").map(String::as_str),
            Some(ack_len.to_string().as_str())
        );
        assert!(!e0.fields.contains_key("write_elapsed_ms"));

        let e1 = &recorded[1];
        assert_eq!(e1.level, Level::WARN);
        assert_eq!(e1.fields.get("connection_id").map(String::as_str), Some("ws-12"));
        assert_eq!(e1.fields.get("code").map(String::as_str), Some("URGENT_QUEUE_FULL"));
        assert!(!e1.fields.contains_key("client_id"));
        assert!(!e1.fields.contains_key("lease_generation"));
        assert_eq!(e1.fields.get("queue_depth").map(String::as_str), Some("8"));
        assert_eq!(e1.fields.get("frame_kind").map(String::as_str), Some("lease_lost"));
        assert_eq!(e1.fields.get("bytes").map(String::as_str), Some("53"));

        let e2 = &recorded[2];
        assert_eq!(e2.level, Level::WARN);
        assert_eq!(e2.fields.get("connection_id").map(String::as_str), Some("ws-13"));
        assert_eq!(e2.fields.get("code").map(String::as_str), Some("WRITE_TIMEOUT"));
        assert_eq!(e2.fields.get("client_id").map(String::as_str), Some("client-b"));
        assert_eq!(e2.fields.get("lease_generation").map(String::as_str), Some("12"));
        assert!(!e2.fields.contains_key("queue_depth"));
        assert_eq!(e2.fields.get("frame_kind").map(String::as_str), Some("observation"));
        assert_eq!(e2.fields.get("bytes").map(String::as_str), Some("1920"));
        assert_eq!(e2.fields.get("write_elapsed_ms").map(String::as_str), Some("5004"));
    }

    #[tokio::test]
    async fn flush_urgent_then_fatal_and_close_emits_warn_before_close() {
        use axum::routing::get;
        use tokio_tungstenite::tungstenite::Message as WireMessage;

        let events = Arc::new(Mutex::new(Vec::new()));
        let sub = tracing_subscriber::registry().with(CaptureLayer(events.clone()));
        let _guard = tracing::subscriber::set_default(sub);

        let route = get(|upgrade: WebSocketUpgrade| async move {
            upgrade.on_upgrade(|socket| async move {
                let (mut sender, _receiver) = socket.split();
                let fatal_triggered = AtomicBool::new(false);
                let fatal_notify = tokio::sync::Notify::new();
                let (_estop_tx, mut estop_rx) = mpsc::channel(1);
                let (_stop_tx, mut stop_rx) = mpsc::channel(1);
                let estop_admitted = AtomicU64::new(0);
                let in_flight_estops = AtomicUsize::new(0);
                let in_flight_stops = AtomicUsize::new(0);
                let urgent_done_notify = tokio::sync::Notify::new();
                let fatal = FatalClose::write_timeout_with("observation", 512, 5001);
                flush_urgent_then_fatal_and_close(
                    "ws-fatal-log-test",
                    &mut sender,
                    &fatal,
                    Some("test-client"),
                    Some(3),
                    &fatal_triggered,
                    &fatal_notify,
                    &mut None,
                    &mut estop_rx,
                    &mut stop_rx,
                    &estop_admitted,
                    &mut 0,
                    &in_flight_estops,
                    &in_flight_stops,
                    &urgent_done_notify,
                    &mut refusal_log::RefusalLog::default(),
                )
                .await;
            })
        });

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            axum::serve(listener, axum::Router::new().route("/ws", route))
                .await
                .unwrap();
        });

        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/ws"))
            .await
            .unwrap();
        let mut saw_close_1013 = false;
        while let Some(Ok(msg)) = ws.next().await {
            if let WireMessage::Close(Some(cf)) = msg {
                assert_eq!(u16::from(cf.code), 1013);
                saw_close_1013 = true;
                break;
            }
        }
        assert!(saw_close_1013, "expected 1013 close frame");
        server.abort();

        let recorded = events.lock().unwrap();
        let ev = recorded
            .iter()
            .find(|e| e.fields.get("connection_id").map(String::as_str) == Some("ws-fatal-log-test"))
            .expect("expected WARN from flush_urgent_then_fatal_and_close");
        assert_eq!(ev.level, Level::WARN);
        assert_eq!(ev.fields.get("code").map(String::as_str), Some("WRITE_TIMEOUT"));
        assert_eq!(ev.fields.get("client_id").map(String::as_str), Some("test-client"));
        assert_eq!(ev.fields.get("lease_generation").map(String::as_str), Some("3"));
        assert_eq!(ev.fields.get("frame_kind").map(String::as_str), Some("observation"));
        assert_eq!(ev.fields.get("bytes").map(String::as_str), Some("512"));
        assert_eq!(ev.fields.get("write_elapsed_ms").map(String::as_str), Some("5001"));
    }
}
