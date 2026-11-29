use super::*;
use crate::model::ArmConfig;
use crate::rt_core::safe_hold::SafeHoldReason;
use tokio::sync::watch;

const TEST_BOUND: Duration = Duration::from_secs(2);

struct EstopReader {
    supervisor: Arc<ArmSupervisor>,
    writer: WsWriterHandle,
    estop_out: mpsc::Receiver<Value>,
    ordinary_out: mpsc::Receiver<Value>,
    stop_out: mpsc::Receiver<Value>,
    fatal_out: mpsc::Receiver<FatalClose>,
    cancel_tx: watch::Sender<Option<CancelSignal>>,
    cancel_rx: watch::Receiver<Option<CancelSignal>>,
    tasks: ConnectionTasks,
}

impl EstopReader {
    fn new(safe_hold: bool) -> Self {
        let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::default()));
        if safe_hold {
            supervisor
                .legacy_safe_hold_control()
                .mark_active(SafeHoldReason::ControlPanic);
        }
        let (estop_tx, estop_out) = mpsc::channel(1);
        let (stop_tx, stop_out) = mpsc::channel(1);
        let (fatal_tx, fatal_out) = mpsc::channel(1);
        let (ordinary_tx, ordinary_out) = mpsc::channel(1);
        let (cancel_tx, cancel_rx) = watch::channel(None);
        Self {
            supervisor,
            writer: WsWriterHandle {
                estop_tx,
                stop_tx,
                auth_tx: mpsc::channel(1).0,
                ordinary_tx,
                fatal_tx,
                fatal_triggered: Default::default(),
                fatal_notify: Default::default(),
                estop_admitted_count: Default::default(),
                in_flight_estops: Default::default(),
                in_flight_stops: Default::default(),
                urgent_done_notify: Default::default(),
            },
            estop_out,
            ordinary_out,
            stop_out,
            fatal_out,
            cancel_tx,
            cancel_rx,
            tasks: ConnectionTasks::new(),
        }
    }

    fn admit(&self, id: u64) -> bool {
        handle_urgent_estop_frame(&mut UrgentEStopCtx {
            value: &json!({"type":"estop", "request_id":id}),
            reader_supervisor: &self.supervisor,
            reader_cancel_tx: &self.cancel_tx,
            reader_writer: &self.writer,
            reader_tasks: &self.tasks,
        })
    }

    fn admit_stop(&self, id: u64) -> bool {
        urgent_stop::handle_urgent_stop_frame(&mut dispatch::UrgentStopCtx {
            value: &json!({"type":"command", "request_id":id, "body":{}}),
            reader_supervisor: &self.supervisor,
            reader_ws_auth: &WsAuth::new(crate::auth::OperatorAuth::disabled(), None, false),
            reader_conn_id: 1,
            reader_connection: "test-stop",
            reader_generation: &AtomicU64::new(0),
            reader_client_label: &Mutex::new(None),
            reader_last_request: &Arc::new(Mutex::new(None)),
            reader_in_flight_stop: &Arc::default(),
            reader_ordinary_queue: &Arc::new(OrdinaryQueue::new()),
            reader_cancel_tx: &self.cancel_tx,
            reader_writer: &self.writer,
            reader_tasks: &self.tasks,
        })
    }

    async fn recv(&mut self) -> Value {
        tokio::time::timeout(TEST_BOUND, self.estop_out.recv())
            .await
            .expect("E-stop reply remained blocked")
            .expect("E-stop reply channel closed")
    }

    async fn assert_completed_with_latch(&mut self) {
        tokio::time::timeout(TEST_BOUND, self.cancel_rx.changed())
            .await
            .expect("E-stop completion did not notify cancellation")
            .expect("cancellation channel closed");
        assert_eq!(
            self.cancel_rx.borrow().as_ref().unwrap().code,
            "ESTOP_ACTIVE"
        );
        self.tasks.shutdown_and_join(TEST_BOUND).await;
        assert!(self.supervisor.is_estop_latched());
        assert_eq!(self.supervisor.test_requested_estop_count(), 1);
        assert_eq!(self.writer.estop_admitted_count.load(Ordering::SeqCst), 1);
        assert_eq!(self.writer.in_flight_estops.load(Ordering::SeqCst), 0);
    }
}

#[tokio::test]
async fn safe_hold_estop_latches_with_full_reply_queues_and_flushes_after_capacity_returns() {
    let mut reader = EstopReader::new(true);
    let waiting_estop = json!({"type":"waiting_estop"});
    let waiting_ordinary = json!({"type":"waiting_ordinary"});
    reader
        .writer
        .estop_tx
        .try_send(waiting_estop.clone())
        .unwrap();
    reader
        .writer
        .ordinary_tx
        .try_send(waiting_ordinary.clone())
        .unwrap();
    assert!(matches!(
        reader.writer.try_reserve_estop(),
        Err(mpsc::error::TrySendError::Full(()))
    ));

    assert!(!reader.admit(17));
    assert!(reader.supervisor.is_estop_latched());
    assert_eq!(reader.supervisor.test_requested_estop_count(), 1);
    assert_eq!(reader.writer.in_flight_estops.load(Ordering::SeqCst), 1);

    assert_eq!(reader.recv().await, waiting_estop);
    let reply = reader.recv().await;
    assert_eq!(reply["type"], "estop_reject");
    assert_eq!(reply["request_id"], 17);
    assert_eq!(reply["code"], "ESTOP_UNCONFIRMED");
    assert_eq!(reply["latched"], true);
    assert_eq!(reader.ordinary_out.try_recv().unwrap(), waiting_ordinary);
    reader.assert_completed_with_latch().await;
}

#[tokio::test]
async fn safe_hold_estop_latch_survives_reply_disconnect() {
    for closed_at_admission in [true, false] {
        let mut reader = EstopReader::new(true);
        if closed_at_admission {
            reader.estop_out.close();
        }
        assert_eq!(reader.admit(18), closed_at_admission);
        assert_eq!(reader.writer.in_flight_estops.load(Ordering::SeqCst), 1);
        assert!(reader.supervisor.is_estop_latched());
        assert_eq!(reader.supervisor.test_requested_estop_count(), 1);
        // Drop the receiver even when a reserved permit still permits a send.
        drop(std::mem::replace(&mut reader.estop_out, mpsc::channel(1).1));
        reader.assert_completed_with_latch().await;
    }
}

#[tokio::test]
async fn legacy_estop_success_frame_keeps_replay_shape_when_request_id_is_supplied() {
    let mut reader = EstopReader::new(false);
    assert!(!reader.admit(99));
    assert_eq!(
        reader.recv().await,
        json!({
            "type": "epoch_sync",
            "epoch_id": reader.supervisor.estop_epoch(),
            "safety_state": "EStop"
        })
    );
    reader.assert_completed_with_latch().await;
}


#[tokio::test]
async fn safe_hold_ws_stop_sends_cancel_and_releases_reply_credit_on_disconnect() {
    for disconnect in [false, true] {
        let mut reader = EstopReader::new(true);
        assert!(!reader.admit_stop(21));
        assert!(matches!(reader.writer.try_reserve_stop(), Err(mpsc::error::TrySendError::Full(()))));
        if disconnect {
            drop(std::mem::replace(&mut reader.stop_out, mpsc::channel(1).1));
        }
        tokio::time::timeout(TEST_BOUND, reader.cancel_rx.changed()).await.unwrap().unwrap();
        let signal = reader.cancel_rx.borrow().unwrap();
        assert!(signal.safe_hold);
        assert_eq!(signal.code, "STOPPED");
        assert_eq!(signal.epoch, Some(reader.supervisor.estop_epoch()));
        if !disconnect {
            let reply = tokio::time::timeout(TEST_BOUND, reader.stop_out.recv()).await.unwrap().unwrap();
            assert_eq!(reply["request_id"], 21);
            assert_eq!(reply["code"], "STOP_UNCONFIRMED");
        }
        reader.tasks.shutdown_and_join(TEST_BOUND).await;
        assert_eq!(reader.writer.in_flight_stops.load(Ordering::SeqCst), 0);
    }
}

#[tokio::test]
async fn safe_hold_ws_stop_with_full_queue_during_fatal_close_keeps_close_pending() {
    let mut reader = EstopReader::new(true);
    reader.writer.stop_tx.try_send(json!({"request_id": 20})).unwrap();
    reader.writer.trigger_fatal(FatalClose::outbound_queue_full());
    assert!(!reader.admit_stop(21));
    assert!(reader.writer.is_fatal());
    assert_eq!(reader.stop_out.try_recv().unwrap()["request_id"], 20);
    assert_eq!(reader.fatal_out.try_recv().unwrap().code, "OUTBOUND_QUEUE_FULL");
    assert_eq!(reader.writer.in_flight_stops.load(Ordering::SeqCst), 0);
}
