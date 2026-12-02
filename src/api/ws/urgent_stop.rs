use super::*;

#[derive(Debug, Clone, Copy)]
pub(super) struct CancelSignal {
    pub(super) gen: u64,
    pub(super) code: &'static str,
    pub(super) epoch: Option<u64>,
    pub(super) safe_hold: bool,
}

struct CoalescedStopWaiter {
    raw_request_id: Value,
    parsed_request_id: Option<u64>,
    request_id_valid: bool,
    body_error: Option<&'static str>,
    jog_reply_tag: Option<servo::JogReplyTag>,
    permit: Option<mpsc::OwnedPermit<Value>>,
}

struct ActiveStopBatch {
    leader_id: u64,
    lease_generation: u64,
    epoch: Option<u64>,
    pending_max_request_id: Option<u64>,
    waiters: Vec<CoalescedStopWaiter>,
}

#[derive(Default)]
pub(super) struct InFlightStopState {
    safe_hold_receipts: Arc<crate::supervisor::SafeHoldStopReceipts>,
    next_leader_id: u64,
    active: Option<ActiveStopBatch>,
}

fn last_request_get(lr: &Mutex<Option<u64>>) -> Option<u64> {
    *lr.lock().unwrap_or_else(|e| e.into_inner())
}

fn last_request_advance(lr: &Mutex<Option<u64>>, id: Option<u64>) {
    let Some(new_id) = id else { return; };
    let mut g = lr.lock().unwrap_or_else(|e| e.into_inner());
    *g = Some(g.map_or(new_id, |prev| prev.max(new_id)));
}

fn format_urgent_stop_outcome(
    raw_request_id: &Value,
    parsed_request_id: Option<u64>,
    last_request: &Mutex<Option<u64>>,
    outcome: Result<&crate::rt_core::urgent::UrgentStopOutcome, &ApiError>,
) -> Value {
    use crate::rt_core::urgent::{UrgentStopError, UrgentStopOutcome};
    let reject_api = |api: &ApiError| {
        json!({"type":"command_reject", "request_id":raw_request_id, "status":api.status.as_u16(), "code":api.code, "error":api.error, "message":api.message})
    };
    match outcome {
        Ok(UrgentStopOutcome::Applied { stop_generation, epoch, safety_state, is_torqued, control_mode_gravity_comp, .. }) => {
            last_request_advance(last_request, parsed_request_id);
            let mode = if *control_mode_gravity_comp { "gravity_comp" } else { "position" };
            let mut ack = json!({"type":"command_ack", "request_id":raw_request_id, "status":"accepted", "epoch_id":epoch, "safety_state":&**safety_state, "is_torqued":is_torqued, "control_mode":mode});
            if *stop_generation > 0 { ack["stop_generation"] = json!(stop_generation); }
            ack
        }
        Ok(UrgentStopOutcome::LeaseLost { epoch }) => json!({
            "type":"command_reject", "request_id":raw_request_id, "status":409, "code":"LEASE_LOST",
            "message":"This connection does not own an active lease", "error":"LEASE_LOST", "epoch_id":epoch
        }),
        Ok(UrgentStopOutcome::EpochMismatch { epoch }) => json!({
            "type":"command_reject", "request_id":raw_request_id, "status":409, "code":"EPOCH_MISMATCH",
            "message":"Command epoch is no longer current", "error":"EPOCH_MISMATCH", "epoch_id":epoch
        }),
        Ok(UrgentStopOutcome::InvalidRequestId) => json!({
            "type":"command_reject", "request_id":raw_request_id, "status":400, "code":"INVALID_COMMAND",
            "message":"request_id must be present and strictly increase", "error":"INVALID_COMMAND"
        }),
        Ok(UrgentStopOutcome::InvalidBody { message, epoch }) => {
            last_request_advance(last_request, parsed_request_id);
            let mut reply = rejection(invalid_command(message), "command_reject", *epoch);
            reply["request_id"] = raw_request_id.clone();
            reply
        }
        Ok(UrgentStopOutcome::ExecutorStopped) => {
            let api = ApiError::from(ArmError::from(UrgentStopError::Stopped));
            reject_api(&api)
        }
        Err(api) => reject_api(api),
    }
}

#[allow(clippy::too_many_arguments)]
async fn deliver_urgent_stop_batch(
    waiters: Vec<CoalescedStopWaiter>,
    stop_res: Result<crate::rt_core::urgent::UrgentStopOutcome, ArmError>,
    pre_drained: Option<Vec<Value>>,
    last_request: &Mutex<Option<u64>>,
    cancel_tx: &tokio::sync::watch::Sender<Option<CancelSignal>>,
    ordinary_queue: &OrdinaryQueue,
    writer: &WsWriterHandle,
) {
    use crate::rt_core::urgent::UrgentStopOutcome;
    let stop_res: Result<UrgentStopOutcome, ApiError> = stop_res.map_err(ApiError::from);
    let applied = match &stop_res {
        Ok(UrgentStopOutcome::Applied { epoch, stop_generation, .. }) => Some((*epoch, *stop_generation)),
        _ => None,
    };
    let cancelled = if let Some(drained) = pre_drained {
        // The legacy or SAFE-HOLD path already signalled cancellation and drained the queue.
        drained
    } else if let Some((epoch, stop_gen)) = applied {
        let _ = cancel_tx.send(Some(CancelSignal { gen: stop_gen, code: "STOPPED", epoch: Some(epoch), safe_hold: false }));
        ordinary_queue.drain_cancellable("STOPPED", Some(epoch))
    } else {
        Vec::new()
    };
    for waiter in waiters {
        let invalid_req = UrgentStopOutcome::InvalidRequestId;
        let invalid_body;
        let per_waiter = match &stop_res {
            Ok(UrgentStopOutcome::Applied { .. }) if !waiter.request_id_valid => Ok(&invalid_req),
            Ok(UrgentStopOutcome::Applied { epoch, .. }) if waiter.body_error.is_some() => {
                invalid_body = UrgentStopOutcome::InvalidBody {
                    message: waiter.body_error.expect("checked above"),
                    epoch: *epoch,
                };
                Ok(&invalid_body)
            }
            Ok(other) => Ok(other),
            Err(api) => Err(api),
        };
        let mut reply = format_urgent_stop_outcome(
            &waiter.raw_request_id,
            waiter.parsed_request_id,
            last_request,
            per_waiter,
        );
        servo::tag_ws_reject_if_needed(waiter.jog_reply_tag, &mut reply);
        match waiter.permit {
            Some(permit) => { permit.send(reply); }
            None => {
                if !writer.try_send_stop_best_effort(reply) {
                    writer.trigger_fatal(FatalClose::urgent_queue_full());
                }
            }
        }
    }
    for reply in cancelled {
        if !writer.send_ordinary_control(reply).await {
            break;
        }
    }
}


pub(super) fn handle_urgent_stop_frame(ctx: &mut UrgentStopCtx<'_>) -> bool {
    let permit = match ctx.reader_writer.try_reserve_stop() {
        Ok(p) => Some(p),
        Err(mpsc::error::TrySendError::Full(())) => {
            ctx.reader_writer
                .trigger_fatal(FatalClose::urgent_queue_full());
            None
        }
        Err(mpsc::error::TrySendError::Closed(())) => return true,
    };
    let hold_route = ctx.reader_supervisor.safety_route();
    // The writer owns the fatal error and Close. Keep the reader alive to
    // drain input without adding detached Stop waiters beyond reply capacity.
    if hold_route.is_some() && permit.is_none() {
        return false;
    }
    let local_gen = ctx.reader_generation.load(Ordering::SeqCst);
    let supplied_gen = ctx
        .value
        .get("generation")
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let label_ok = {
        let lbl = ctx
            .reader_client_label
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        ctx.value
            .get("client_id")
            .is_none_or(|id| id.as_str() == lbl.as_deref())
    };
    let conn_label = crate::model::HolderLabel::try_new(ctx.reader_connection);
    let effective_gen =
        if conn_label.is_some() && local_gen != 0 && supplied_gen == local_gen && label_ok {
            local_gen
        } else {
            0
        };
    let raw_request_id = ctx.value.get("request_id").cloned().unwrap_or(Value::Null);
    let parsed_request_id = ctx.value.get("request_id").and_then(Value::as_u64);
    let epoch = ctx.value.get("epoch_id").and_then(Value::as_u64);
    let body_error = validate_command_body_common(&ctx.value["body"]).err();

    let dispatch = {
        let last_req = last_request_get(ctx.reader_last_request);
        let mut st = ctx
            .reader_in_flight_stop
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let high_water = match (
            last_req,
            st.active.as_ref().and_then(|a| a.pending_max_request_id),
        ) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, b) => a.or(b),
        };
        let request_id_valid =
            parsed_request_id.is_some_and(|id| high_water.is_none_or(|last| id > last));
        if hold_route.is_some() && request_id_valid {
            // Reserve each request ID independently of the coalesced receipt.
            last_request_advance(ctx.reader_last_request, parsed_request_id);
        }
        let waiter = CoalescedStopWaiter {
            raw_request_id,
            parsed_request_id,
            request_id_valid,
            body_error,
            jog_reply_tag: ctx.jog_reply_tag,
            permit,
        };
        if let Some(active) = st.active.as_mut() {
            if hold_route.is_none()
                && active.lease_generation == effective_gen
                && active.epoch == epoch
            {
                if request_id_valid {
                    active.pending_max_request_id =
                        match (active.pending_max_request_id, parsed_request_id) {
                            (Some(a), Some(b)) => Some(a.max(b)),
                            (a, b) => a.or(b),
                        };
                }
                if waiter.permit.is_some() || active.waiters.len() < URGENT_OUT_CAPACITY {
                    active.waiters.push(waiter);
                }
                None
            } else {
                let stop = crate::rt_core::urgent::UrgentStop {
                    connection: conn_label.unwrap_or_default(),
                    lease_generation: effective_gen,
                    epoch,
                    request_id: parsed_request_id.unwrap_or(0),
                    request_id_valid,
                    body_error,
                };
                Some((None, stop, Some(waiter)))
            }
        } else {
            let stop = crate::rt_core::urgent::UrgentStop {
                connection: conn_label.unwrap_or_default(),
                lease_generation: effective_gen,
                epoch,
                request_id: parsed_request_id.unwrap_or(0),
                request_id_valid,
                body_error,
            };
            let can_lead = hold_route.is_none()
                && effective_gen != 0
                && request_id_valid
                && body_error.is_none();
            if can_lead {
                st.next_leader_id += 1;
                let leader_id = st.next_leader_id;
                st.active = Some(ActiveStopBatch {
                    leader_id,
                    lease_generation: effective_gen,
                    epoch,
                    pending_max_request_id: parsed_request_id,
                    waiters: vec![waiter],
                });
                Some((Some(leader_id), stop, None))
            } else {
                Some((None, stop, Some(waiter)))
            }
        }
    };

    if let Some((leader_id, stop, single_waiter)) = dispatch {
        let take_waiters = |state: &Mutex<InFlightStopState>,
                            lid: Option<u64>,
                            single: Option<CoalescedStopWaiter>|
         -> Vec<CoalescedStopWaiter> {
            if let Some(id) = lid {
                let mut st = state.lock().unwrap_or_else(|e| e.into_inner());
                if st.active.as_ref().is_some_and(|a| a.leader_id == id) {
                    return st.active.take().map(|b| b.waiters).unwrap_or_default();
                }
                Vec::new()
            } else {
                single.into_iter().collect()
            }
        };
        let enqueued = if hold_route.is_some() {
            Ok(None)
        } else {
            ctx.reader_supervisor.try_enqueue_executor_urgent_stop(stop)
        };
        match enqueued {
            Ok(Some((client, mut rx))) => {
                let stop_guard = ctx.reader_writer.enter_in_flight_stop();
                let in_flight_c = ctx.reader_in_flight_stop.clone();
                let last_req_c = ctx.reader_last_request.clone();
                let cancel_tx_c = ctx.reader_cancel_tx.clone();
                let ord_q_c = ctx.reader_ordinary_queue.clone();
                let writer_c = ctx.reader_writer.clone();
                ctx.reader_tasks.spawn(async move {
                    let _stop_guard = stop_guard;
                    let stop_res = client.await_ticket(&mut rx).await.map_err(ArmError::from);
                    let waiters = take_waiters(&in_flight_c, leader_id, single_waiter);
                    deliver_urgent_stop_batch(
                        waiters,
                        stop_res,
                        None,
                        &last_req_c,
                        &cancel_tx_c,
                        &ord_q_c,
                        &writer_c,
                    )
                    .await;
                });
            }
            Ok(None) => {
                let stop_guard = ctx.reader_writer.enter_in_flight_stop();
                let sup_c = ctx.reader_supervisor.clone();
                let in_flight_c = ctx.reader_in_flight_stop.clone();
                let last_req_c = ctx.reader_last_request.clone();
                let cancel_tx_c = ctx.reader_cancel_tx.clone();
                let ord_q_c = ctx.reader_ordinary_queue.clone();
                let writer_c = ctx.reader_writer.clone();
                let auth = ctx.reader_ws_auth.clone();
                let conn_id = ctx.reader_conn_id;
                let receipts = ctx.reader_in_flight_stop
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .safe_hold_receipts
                    .clone();
                ctx.reader_tasks.spawn(async move {
                    let _stop_guard = stop_guard;
                    let mut pre_drained = None;
                    let authenticated =
                        auth.is_operator() && !sup_c.is_connection_fenced_closed(conn_id);
                    let on_applied = |epoch, generation, safe_hold| {
                        let _ = cancel_tx_c.send(Some(CancelSignal {
                            gen: generation,
                            code: "STOPPED",
                            epoch: Some(epoch),
                            safe_hold,
                        }));
                        pre_drained = Some(ord_q_c.drain_cancellable("STOPPED", Some(epoch)));
                    };
                    let stop_res = if let Some(route) = hold_route {
                        sup_c.stop_in_safe_hold_with_receipts(route, stop, authenticated, &receipts, on_applied).await
                    } else {
                        sup_c.urgent_stop_with_receipts(stop, authenticated, &receipts, on_applied).await
                    };
                    let waiters = take_waiters(&in_flight_c, leader_id, single_waiter);
                    deliver_urgent_stop_batch(
                        waiters,
                        stop_res,
                        pre_drained,
                        &last_req_c,
                        &cancel_tx_c,
                        &ord_q_c,
                        &writer_c,
                    )
                    .await;
                });
            }
            Err(err) => {
                let api = ApiError::from(err);
                let waiters = take_waiters(ctx.reader_in_flight_stop, leader_id, single_waiter);
                for w in waiters {
                    let mut reply = format_urgent_stop_outcome(
                        &w.raw_request_id,
                        w.parsed_request_id,
                        ctx.reader_last_request,
                        Err(&api),
                    );
                    servo::tag_ws_reject_if_needed(w.jog_reply_tag, &mut reply);
                    match w.permit {
                        Some(permit) => {
                            permit.send(reply);
                        }
                        None => {
                            if !ctx.reader_writer.try_send_stop_best_effort(reply) {
                                ctx.reader_writer.trigger_fatal(FatalClose::urgent_queue_full());
                            }
                        }
                    }
                }
            }
        }
    }
    false
}
