use super::*;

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
            // SAFE-HOLD requests do not coalesce. Reserve the ID before another
            // frame can enqueue the same Stop while its completion is pending.
            last_request_advance(ctx.reader_last_request, parsed_request_id);
        }
        let waiter = CoalescedStopWaiter {
            raw_request_id,
            parsed_request_id,
            request_id_valid,
            body_error,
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
                ctx.reader_tasks.spawn(async move {
                    let _stop_guard = stop_guard;
                    let mut pre_drained: Option<Vec<Value>> = None;
                    let authenticated =
                        auth.is_operator() && !sup_c.is_connection_fenced_closed(conn_id);
                    let stop_res = if let Some(route) = hold_route {
                        sup_c.stop_in_safe_hold(route, stop, authenticated).await
                    } else {
                        sup_c
                            .urgent_stop_with_legacy_hook(
                                stop,
                                authenticated,
                                |applied_epoch, next_gen| {
                                    // Owner `stop_gen` was already advanced under `inner.write()`;
                                    // notify macro cancellation and drain the ordinary queue atomically.
                                    let _ = cancel_tx_c.send(Some(CancelSignal {
                                        gen: next_gen,
                                        code: "STOPPED",
                                        epoch: Some(applied_epoch),
                                    }));
                                    pre_drained = Some(
                                        ord_q_c.drain_cancellable("STOPPED", Some(applied_epoch)),
                                    );
                                },
                            )
                            .await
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
                    let reply = format_urgent_stop_outcome(
                        &w.raw_request_id,
                        w.parsed_request_id,
                        ctx.reader_last_request,
                        Err(&api),
                    );
                    match w.permit {
                        Some(permit) => {
                            permit.send(reply);
                        }
                        None => {
                            let _ = ctx.reader_writer.try_send_stop_best_effort(reply);
                        }
                    }
                }
            }
        }
    }
    false
}
