/// Replay the production WS command against the executor and the torque-feedback rig.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn routed_executor_calibration_replaces_baseline_once_and_preserves_it_on_obstruction() {
    run_routed_calibration(None).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn routed_executor_calibration_rejects_soft_drag_and_near_target_stall() {
    for load in OBSTRUCTING_LOADS {
        run_routed_calibration(Some(load)).await;
    }
}

async fn run_routed_calibration(load: Option<Load>) {
    use armd::OperatorAuth;
    use futures_util::{SinkExt, StreamExt};
    use serde_json::{json, Value};
    use tokio_tungstenite::{connect_async, tungstenite::Message};

    let fixture = CalibrationLoopFixture::new().await;
    let sup = &fixture.sup;
    let router = armd::api::create_router(sup.clone(), OperatorAuth::disabled());
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move { axum::serve(listener, router).await.unwrap() });

    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws"))
        .await
        .unwrap();
    ws.send(Message::Text(
        json!({
            "type": "acquire_lease", "seq": 1, "client_id": "stroke-test"
        })
        .to_string()
        .into(),
    ))
    .await
    .unwrap();

    async fn next_frame(
        ws: &mut (impl futures_util::Stream<
            Item = Result<Message, tokio_tungstenite::tungstenite::Error>,
        > + Unpin),
    ) -> Value {
        loop {
            if let Message::Text(raw) = ws.next().await.unwrap().unwrap() {
                return serde_json::from_str(&raw).unwrap();
            }
        }
    }

    let generation = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let frame = next_frame(&mut ws).await;
            assert_ne!(frame["type"], "lease_rejected", "{frame}");
            if frame["type"] == "lease_granted" {
                break frame["generation"].as_u64().unwrap();
            }
        }
    })
    .await
    .unwrap();

    let connection_id = armd::api::ws::test_ws_connection_id_for_supervisor(sup).unwrap();
    let connection_id = connection_id.strip_prefix("connection:").unwrap().parse().unwrap();
    let connection = armd::rt_core::requests::lease::ConnectionHandle::from_ws_id(connection_id).unwrap();
    fixture.arm_if_needed(connection, generation).await;

    let (mut writer, mut reader) = ws.split();
    let (reply_tx, mut replies) = tokio::sync::mpsc::unbounded_channel();
    let drain = tokio::spawn(async move {
        while let Some(Ok(message)) = reader.next().await {
            if let Message::Text(raw) = message {
                let frame: Value = serde_json::from_str(&raw).unwrap();
                if frame["request_id"].is_u64() && reply_tx.send(frame).is_err() {
                    break;
                }
            }
        }
    });
    let mut command = async |request_id| {
            writer
                .send(Message::Text(
                    json!({
                        "type": "command", "request_id": request_id,
                        "path": armd::gripper_calib::CALIBRATE_PATH, "body": {},
                        "epoch_id": sup.get_observation().await.epoch_id, "generation": generation
                    })
                    .to_string()
                    .into(),
                ))
                .await
                .unwrap();

            tokio::time::timeout(Duration::from_secs(5), async {
                loop {
                    let frame = replies.recv().await.unwrap();
                    if frame["request_id"] == request_id {
                        assert_eq!(frame["type"], "command_ack", "{frame}");
                        break frame["action_id"].as_u64().unwrap();
                    }
                }
            })
            .await
            .unwrap()
        };
    if let Some(load) = load {
        fixture.rig.lock().unwrap().load = load;
        let before = fixture.handle.take_baseline_pending_async().await.unwrap();
        let id = command(1).await;
        fixture.assert_obstruction(id, &before).await;
    } else {
        fixture.assert_stroke_loop(command).await;
    }
    writer.close().await.unwrap();
    drain.abort();
    server.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_calibration_worker_runs_broker_child_loop_and_preserves_obstructed_baseline() {
    use armd::rt_core::broker::{DeliveryDecision, Outcome, Reply};
    use armd::rt_core::reply_router::WsWireAckTracker;
    use armd::rt_core::requests::{actions::ActionSnapshot, lease::ConnectionHandle};

    let fixture = CalibrationLoopFixture::new().await;
    let connection = ConnectionHandle::from_ws_id(1).unwrap();
    let (terminal_tx, mut terminal_rx) = tokio::sync::mpsc::unbounded_channel();
    fixture
        .handle
        .open_connection_with_reply_sink_async(
            connection.id(),
            Arc::new(move |_, reply| {
                if let Reply::Terminal { outcome, .. } = reply {
                    terminal_tx.send(outcome).unwrap();
                }
                DeliveryDecision::Delivered
            }),
        )
        .await
        .unwrap()
        .unwrap();
    let armd::rt_core::requests::lease::LeaseOutcome::Granted { generation, .. } = fixture
        .sup
        .acquire_lease_ws(connection, "stroke-test", 1)
        .await
        .unwrap()
    else {
        panic!("expected a lease grant");
    };
    fixture.arm_if_needed(connection, generation).await;
    fixture
        .assert_stroke_loop(async |_request_id| {
            let mut stamp = fixture.sup.capture_admission_stamp();
            stamp.connection_id = connection.id();
            stamp.lease_gen = generation;
            let snap = ActionSnapshot::capture(
                &fixture.sup,
                stamp,
                std::time::Instant::now() + Duration::from_secs(2),
            )
            .await
            .unwrap();
            let tracker = Arc::new(WsWireAckTracker::new());
            let ((id, _), ack) = armd::gripper_calib::begin_calibration_executor_ws(
                &fixture.sup,
                snap,
                None,
                tracker.clone(),
            )
            .await
            .unwrap();
            tracker.mark_ack_queued_for_wire(id);
            ack.confirm_enqueued();
            tracker.mark_wire_ack_written(id);
            id
        })
        .await;
    for expected in [
        Outcome::Completed,
        Outcome::Failed("CALIBRATION_OBSTRUCTED"),
    ] {
        let outcome = tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                fixture.handle.pump_broker_replies();
                if let Ok(outcome) = terminal_rx.try_recv() {
                    break outcome;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .unwrap();
        assert_eq!(outcome, expected);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_calibration_publishes_tag_without_rt_heap_activity() {
    use armd::rt_core::broker::DeliveryDecision;
    use armd::rt_core::reply_router::WsWireAckTracker;
    use armd::rt_core::requests::{actions::ActionSnapshot, lease::ConnectionHandle};

    let fixture = CalibrationLoopFixture::with_alloc_timing(true).await;
    let connection = ConnectionHandle::from_ws_id(1).unwrap();
    fixture
        .handle
        .open_connection_with_reply_sink_async(
            connection.id(),
            Arc::new(|_, _| DeliveryDecision::Delivered),
        )
        .await
        .unwrap()
        .unwrap();
    let armd::rt_core::requests::lease::LeaseOutcome::Granted { generation, .. } = fixture
        .sup
        .acquire_lease_ws(connection, "stroke-tag-test", 1)
        .await
        .unwrap()
    else {
        panic!("expected a lease grant");
    };
    fixture.arm_if_needed(connection, generation).await;

    let stats = fixture.handle.stats();
    assert!(stats.alloc_timing_enabled.load(std::sync::atomic::Ordering::Acquire));
    let heap_before = stats.total_allocs();
    fixture
        .assert_stroke_loop(async |request_id| {
            let mut stamp = fixture.sup.capture_admission_stamp();
            stamp.connection_id = connection.id();
            stamp.lease_gen = generation;
            let snap = ActionSnapshot::capture(
                &fixture.sup,
                stamp,
                std::time::Instant::now() + Duration::from_secs(2),
            )
            .await
            .unwrap();
            let expected = (request_id == 1).then_some("stroke-校准");
            let tracker = Arc::new(WsWireAckTracker::new());
            let ((id, _), ack) = armd::gripper_calib::begin_calibration_executor_ws(
                &fixture.sup,
                snap,
                expected.map(str::to_owned),
                tracker.clone(),
            )
            .await
            .unwrap();

            let obs = tokio::time::timeout(Duration::from_secs(2), async {
                loop {
                    let obs = fixture.sup.get_observation().await;
                    if obs.action.as_ref().is_some_and(|action| action.id == id) {
                        break obs;
                    }
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("executor did not publish the calibration action");
            let action = obs.action.unwrap();
            assert!(action.is_running());
            assert_eq!(action.tag.as_deref(), expected);
            assert_eq!(
                serde_json::to_value(&action).unwrap()["tag"],
                serde_json::json!(expected)
            );
            if expected.is_none() {
                let previous = obs.previous_action.expect("expected the tagged terminal");
                assert_eq!(previous.state.as_str(), "done");
                assert_eq!(previous.tag.as_deref(), Some("stroke-校准"));
            }
            assert_eq!(stats.total_allocs(), heap_before);

            tracker.mark_ack_queued_for_wire(id);
            ack.confirm_enqueued();
            tracker.mark_wire_ack_written(id);
            id
        })
        .await;
    let obs = fixture.sup.get_observation().await;
    let action = obs.action.expect("expected the second calibration action");
    assert_eq!(action.tag.as_deref(), None);
    assert!(!action.is_running());
    assert_eq!(stats.total_allocs(), heap_before);
}

struct CalibrationLoopFixture {
    sup: Arc<armd::ArmSupervisor>,
    handle: armd::rt_core::executor::RtExecutorHandle,
    rig: Arc<Mutex<Rig>>,
    baseline_path: std::path::PathBuf,
    _dir: tempfile::TempDir,
}

impl Drop for CalibrationLoopFixture {
    fn drop(&mut self) {
        self.handle.stop_and_join();
    }
}

impl CalibrationLoopFixture {
    async fn new() -> Self {
        Self::with_alloc_timing(false).await
    }

    async fn with_alloc_timing(alloc_timing: bool) -> Self {
        use armd::gripper_baseline::FreeTorqueBaseline;
        use armd::rt_core::executor::ExecutorConfig;
        use armd::ArmSupervisor;

        let mut config = ArmConfig::rebot_dm();
        config.grasp = None;
        let policy = config.gripper_policy.as_mut().unwrap();
        // Keep enough travel for the sampling guards and several bins, with a shorter sweep.
        policy.open_rad = -1.8;
        policy.close_speed_rad_s = Some(0.8);
        let mut q = INSPECT;
        q[6] = -1.71;
        let rig = Arc::new(Mutex::new(Rig {
            q,
            v: [0.0; 7],
            tau: [0.0; 7],
            enabled: EnableState::Disabled,
            finger: Finger::Old,
            load: Load::Free,
            seed: 7,
            offset: 0.0,
            broke: false,
            peak_tau: 0.0,
            pressed: 0,
        }));
        let dir = tempfile::tempdir().unwrap();
        let baseline_path = dir.path().join("baseline.json");
        let sup =
            Arc::new(ArmSupervisor::new(config).with_driver(Box::new(RigDriver(rig.clone()))));
        {
            let mut inner = sup.inner().write().await;
            inner.lease_timeout = Duration::from_secs(120);
            inner.follower = Some("rig".into());
            inner.gripper_baseline_path = Some(baseline_path.clone());
            let mut baseline = FreeTorqueBaseline::new(
                0.0,
                -1.8,
                Some(inner.config.active_tool.id.clone()),
                Some(inner.config.active_tool.config_digest.clone()),
                inner.follower.clone(),
            );
            baseline.open_moves = 42;
            std::fs::write(&baseline_path, serde_json::to_vec(&baseline).unwrap()).unwrap();
            inner.gripper_baseline = Some(baseline);
            inner.lease_enabled = true;
            inner.tick(DT);
        }

        let mut cfg = ExecutorConfig::for_tests(Duration::from_secs_f64(DT));
        cfg.alloc_timing = alloc_timing;
        let handle = sup.start_executor(cfg).await.unwrap();
        Self {
            sup,
            handle,
            rig,
            baseline_path,
            _dir: dir,
        }
    }

    async fn assert_stroke_loop(&self, mut command: impl AsyncFnMut(u64) -> u64) {
        use armd::gripper_baseline::FreeTorqueBaseline;

        let initial = self
            .handle
            .take_baseline_pending_async()
            .await
            .unwrap();
        assert_eq!(initial.current.unwrap().open_moves, 42);
        let mut successful = None;
        for request_id in [1, 2] {
            if request_id == 2 {
                self.rig.lock().unwrap().load = Load::CloseBlock(-0.8, 30.0);
            }
            let id = command(request_id).await;
            let terminal = tokio::time::timeout(Duration::from_secs(90), async {
                loop {
                    let obs = self.sup.get_observation().await;
                    if let Some(action) = [obs.action, obs.previous_action]
                        .into_iter()
                        .flatten()
                        .find(|a| a.id == id && !a.is_running())
                    {
                        break action;
                    }
                    tokio::time::sleep(Duration::from_millis(20)).await;
                }
            })
            .await
            .expect("calibration action did not terminate");
            assert_eq!(terminal.kind.as_str(), "gripper_calibrate");
            let baseline = self
                .handle
                .take_baseline_pending_async()
                .await
                .unwrap();
            assert_eq!(baseline.generation, initial.generation + 1, "{terminal:?}");
            assert!(
                baseline.moves.is_empty(),
                "calibration entered ordinary learning"
            );
            let learned = baseline.current.unwrap();
            assert_eq!((learned.open_moves, learned.close_moves), (7, 7));
            if request_id == 1 {
                assert_eq!(terminal.state.as_str(), "done", "{terminal:?}");
                assert!(baseline.dirty);
                assert!(armd::gripper_calib::step_baseline_persister_once(&self.sup).await);
                let bytes = std::fs::read(&self.baseline_path).unwrap();
                let persisted: FreeTorqueBaseline = serde_json::from_slice(&bytes).unwrap();
                assert_eq!(persisted.data_snapshot(), learned);
                successful = Some((learned, bytes));
            } else {
                assert_eq!(terminal.state.as_str(), "failed", "{terminal:?}");
                assert_eq!(
                    terminal.code.as_ref().map(|code| code.as_str()),
                    Some("CALIBRATION_OBSTRUCTED")
                );
                assert!(!baseline.dirty);
                let (previous, bytes) = successful.as_ref().unwrap();
                assert_eq!(&learned, previous);
                assert_eq!(&std::fs::read(&self.baseline_path).unwrap(), bytes);
            }
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_calibration_distinguishes_empty_and_absent_tags() {
    use armd::motion::ActionStatus;

    let fixture = CalibrationLoopFixture::with_alloc_timing(true).await;
    fixture.rig.lock().unwrap().load = Load::CloseBlock(-0.8, 30.0);
    let (connection, generation) = fixture.acquire_lease().await;
    let stats = fixture.handle.stats();
    let heap_before = stats.total_allocs();
    let mut previous_id = None;
    for tag in [Some(""), None] {
        let id = fixture.start_worker(connection, generation, tag).await;
        let obs = fixture.sup.get_observation().await;
        if let Some(previous_id) = previous_id {
            let previous = obs.previous_action.unwrap();
            assert_eq!(previous.id, previous_id);
            assert_eq!(serde_json::to_value(previous).unwrap()["tag"], "");
        }
        let terminal: ActionStatus = fixture.wait_terminal(id).await;
        assert_eq!(terminal.tag.as_deref(), tag);
        assert_eq!(serde_json::to_value(terminal).unwrap()["tag"], serde_json::json!(tag));
        previous_id = Some(id);
    }
    assert_eq!(stats.total_allocs(), heap_before);
}

impl CalibrationLoopFixture {
    async fn acquire_lease(&self) -> (armd::rt_core::requests::lease::ConnectionHandle, u64) {
        use armd::rt_core::broker::DeliveryDecision;
        use armd::rt_core::requests::lease::{ConnectionHandle, LeaseOutcome};

        let connection = ConnectionHandle::from_ws_id(1).unwrap();
        self.handle
            .open_connection_with_reply_sink_async(
                connection.id(),
                Arc::new(|_, _| DeliveryDecision::Delivered),
            )
            .await
            .unwrap()
            .unwrap();
        let LeaseOutcome::Granted { generation, .. } = self
            .sup
            .acquire_lease_ws(connection, "stroke-regression", 1)
            .await
            .unwrap()
        else {
            panic!("expected a lease grant");
        };
        self.arm_if_needed(connection, generation).await;
        (connection, generation)
    }

    async fn arm_if_needed(
        &self,
        connection: armd::rt_core::requests::lease::ConnectionHandle,
        generation: u64,
    ) {
        use armd::rt_core::requests::{
            config::capture_config_admission,
            lease::{OwnerAuthPolicy, TorqueWsOutcome},
        };
        if self.rig.lock().unwrap().enabled == EnableState::Disabled {
            let outcome = self.sup.torque_ws(
                connection,
                generation,
                Some(self.sup.get_observation().await.epoch_id),
                true,
                1,
                Ok(true),
                OwnerAuthPolicy::None,
                armd::auth::OperatorGrant::unenforced(),
                capture_config_admission(&self.sup, connection.id(), generation, None),
            ).await.unwrap();
            assert!(matches!(outcome, TorqueWsOutcome::Accepted { is_torqued: true, .. }), "{outcome:?}");
        }
    }

    async fn start_worker(
        &self,
        connection: armd::rt_core::requests::lease::ConnectionHandle,
        generation: u64,
        tag: Option<&str>,
    ) -> u64 {
        use armd::rt_core::reply_router::WsWireAckTracker;
        use armd::rt_core::requests::actions::ActionSnapshot;

        let mut stamp = self.sup.capture_admission_stamp();
        stamp.connection_id = connection.id();
        stamp.lease_gen = generation;
        let snap = ActionSnapshot::capture(
            &self.sup,
            stamp,
            std::time::Instant::now() + Duration::from_secs(2),
        )
        .await
        .unwrap();
        let tracker = Arc::new(WsWireAckTracker::new());
        let ((id, _), ack) = armd::gripper_calib::begin_calibration_executor_ws(
            &self.sup,
            snap,
            tag.map(str::to_owned),
            tracker.clone(),
        )
        .await
        .unwrap();
        tracker.mark_ack_queued_for_wire(id);
        ack.confirm_enqueued();
        tracker.mark_wire_ack_written(id);
        id
    }

    async fn wait_terminal(&self, id: u64) -> armd::motion::ActionStatus {
        tokio::time::timeout(Duration::from_secs(90), async {
            loop {
                let obs = self.sup.get_observation().await;
                if let Some(action) = [obs.action, obs.previous_action]
                    .into_iter()
                    .flatten()
                    .find(|a| a.id == id && !a.is_running())
                {
                    break action;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("calibration did not terminate")
    }
}

#[cfg(feature = "testing")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_worker_reports_refused_finish_after_baseline_generation_changes() {
    let fixture = CalibrationLoopFixture::new().await;
    let (connection, generation) = fixture.acquire_lease().await;
    let (id, resume) = fixture.start_gated_worker(connection, generation).await;
    let before = fixture.handle.take_baseline_pending_async().await.unwrap();
    let identity = fixture.handle.baseline_identity();
    let mut replacement = armd::gripper_baseline::FreeTorqueBaseline::from_data(
        before.current.unwrap(),
        Some(identity.tool_id.clone()),
        Some(identity.tool_config_digest.clone()),
        identity.follower.clone(),
    );
    replacement.open_moves = 43;
    assert!(fixture.handle.store_baseline_async(replacement, before.generation).await.unwrap());
    resume.send(()).unwrap();

    let terminal = tokio::time::timeout(Duration::from_secs(2), fixture.wait_terminal(id))
        .await
        .expect("worker must publish a failed terminal promptly");
    assert_eq!(terminal.state.as_str(), "failed");
    assert_eq!(terminal.code.as_deref(), Some("CALIBRATION_CHANGED"));
    let after = fixture.handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(after.generation, before.generation + 1);
    assert_eq!(after.current.unwrap().open_moves, 43);
}

#[cfg(feature = "testing")]
impl CalibrationLoopFixture {
    async fn start_gated_worker(
        &self,
        connection: armd::rt_core::requests::lease::ConnectionHandle,
        generation: u64,
    ) -> (u64, tokio::sync::oneshot::Sender<()>) {
        use armd::rt_core::reply_router::WsWireAckTracker;
        use armd::rt_core::requests::actions::ActionSnapshot;

        let mut stamp = self.sup.capture_admission_stamp();
        stamp.connection_id = connection.id();
        stamp.lease_gen = generation;
        let snap = ActionSnapshot::capture(
            &self.sup,
            stamp,
            std::time::Instant::now() + Duration::from_secs(2),
        )
        .await
        .unwrap();
        let tracker = Arc::new(WsWireAckTracker::new());
        let (ready_tx, ready_rx) = tokio::sync::oneshot::channel();
        let (resume_tx, resume_rx) = tokio::sync::oneshot::channel();
        let ((id, _), ack) = armd::gripper_calib::begin_calibration_executor_with_finish_gate(
            &self.sup,
            snap,
            None,
            tracker.clone(),
            async move {
                let _ = ready_tx.send(());
                let _ = resume_rx.await;
            },
        )
        .await
        .unwrap();
        tracker.mark_ack_queued_for_wire(id);
        ack.confirm_enqueued();
        tracker.mark_wire_ack_written(id);
        tokio::time::timeout(Duration::from_secs(90), ready_rx)
            .await
            .expect("worker did not reach the finish gate")
            .expect("worker left before staging its baseline");
        (id, resume_tx)
    }
}

#[cfg(feature = "testing")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn release_stop_before_calibration_commit_keeps_baseline_and_resumes_learning() {
    let fixture = CalibrationLoopFixture::with_alloc_timing(true).await;
    let (connection, generation) = fixture.acquire_lease().await;
    let stats = fixture.handle.stats();
    let heap_before = stats.total_allocs();
    let before = fixture.handle.take_baseline_pending_async().await.unwrap();
    let disk_before = std::fs::read(&fixture.baseline_path).unwrap();
    let (id, resume) = fixture.start_gated_worker(connection, generation).await;
    let stop = fixture.handle.stop_requests().request();
    let terminal = fixture.wait_terminal(id).await;
    assert_eq!(terminal.state.as_str(), "cancelled");
    assert_eq!(terminal.code.as_deref(), Some("STOPPED"));
    assert_eq!(fixture.handle.stop_requests().applied(), stop);
    resume.send(()).unwrap();
    fixture.assert_baseline_unchanged(&before, &disk_before).await;
    assert_eq!(stats.total_allocs(), heap_before);

    fixture.run_ordinary_gripper(connection, generation, "close").await;
    fixture.run_ordinary_gripper(connection, generation, "open").await;
    let learned = fixture.handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(learned.generation, before.generation);
    assert_eq!(learned.moves.len(), 1);
    assert_eq!(learned.moves[0].direction, armd::gripper_baseline::Direction::Open);
    assert!(!learned.moves[0].calibration);
    assert!(!learned.moves[0].samples.is_empty());
    assert_eq!(stats.total_allocs(), heap_before);
}

#[cfg(feature = "testing")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn releasing_the_lease_before_calibration_commit_cancels_the_running_action() {
    let fixture = CalibrationLoopFixture::new().await;
    let (connection, generation) = fixture.acquire_lease().await;
    let before = fixture.handle.take_baseline_pending_async().await.unwrap();
    let disk_before = std::fs::read(&fixture.baseline_path).unwrap();
    let (id, resume) = fixture.start_gated_worker(connection, generation).await;
    fixture.release_lease(connection, generation).await;
    let terminal = fixture.wait_terminal(id).await;
    assert_eq!(terminal.state.as_str(), "cancelled");
    resume.send(()).unwrap();
    fixture.assert_baseline_unchanged(&before, &disk_before).await;
}

#[cfg(feature = "testing")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn calibration_commit_survives_a_later_stop_and_lease_release_during_an_older_write() {
    use armd::gripper_baseline::FreeTorqueBaseline;

    let fixture = CalibrationLoopFixture::new().await;
    let (connection, generation) = fixture.acquire_lease().await;
    assert!(matches!(
        fixture.handle.call_maintenance_async(
            armd::rt_core::executor::MaintenanceOp::MarkBaselineDirty,
        ).await.unwrap(),
        armd::rt_core::executor::MaintenanceResult::BaselineDirtyMarked,
    ));
    let before = fixture.handle.take_baseline_pending_async().await.unwrap();
    let (id, resume) = fixture.start_gated_worker(connection, generation).await;
    let (write_ready, ready) = tokio::sync::oneshot::channel();
    let (resume_writer, write_resume) = tokio::sync::oneshot::channel();
    let sup = fixture.sup.clone();
    let old_write = tokio::spawn(async move {
        armd::gripper_calib::step_baseline_persister_with_write_gate(&sup, || {}, async move {
            write_ready.send(()).unwrap();
            write_resume.await.unwrap();
        }).await
    });
    tokio::time::timeout(Duration::from_secs(2), ready).await.unwrap().unwrap();
    resume.send(()).unwrap();
    assert_eq!(fixture.wait_terminal(id).await.state.as_str(), "done");
    let committed = fixture.handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(committed.generation, before.generation + 1);
    let data = committed.current.unwrap();
    assert_eq!((data.open_moves, data.close_moves), (7, 7));
    assert!(committed.dirty);

    let stop = fixture.handle.stop_requests().request();
    fixture.release_lease(connection, generation).await;
    assert_eq!(fixture.handle.stop_requests().applied(), stop);
    assert_eq!(fixture.wait_terminal(id).await.state.as_str(), "done");

    let (contending, wait_contending) = tokio::sync::oneshot::channel();
    let (new_ready, mut wait_new_ready) = tokio::sync::oneshot::channel();
    let (resume_new, new_resume) = tokio::sync::oneshot::channel();
    let sup = fixture.sup.clone();
    let new_write = tokio::spawn(async move {
        armd::gripper_calib::step_baseline_persister_with_write_gate(
            &sup,
            move || contending.send(()).unwrap(),
            async move {
                new_ready.send(()).unwrap();
                new_resume.await.unwrap();
            },
        ).await
    });
    tokio::time::timeout(Duration::from_secs(2), wait_contending).await.unwrap().unwrap();
    assert!(tokio::time::timeout(Duration::from_millis(100), &mut wait_new_ready).await.is_err());

    resume_writer.send(()).unwrap();
    assert!(old_write.await.unwrap());
    tokio::time::timeout(Duration::from_secs(2), wait_new_ready).await.unwrap().unwrap();
    let old_bytes = std::fs::read(&fixture.baseline_path).unwrap();
    assert_eq!(
        serde_json::from_slice::<FreeTorqueBaseline>(&old_bytes).unwrap().data_snapshot(),
        before.current.unwrap()
    );
    let after_old = fixture.handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(after_old.generation, committed.generation);
    assert_eq!(after_old.current, Some(data));
    assert!(after_old.dirty);

    resume_new.send(()).unwrap();
    assert!(new_write.await.unwrap());
    let bytes = std::fs::read(&fixture.baseline_path).unwrap();
    assert_eq!(serde_json::from_slice::<FreeTorqueBaseline>(&bytes).unwrap().data_snapshot(), data);
    let after = fixture.handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(after.generation, committed.generation);
    assert_eq!(after.current, Some(data));
    assert!(!after.dirty);
}

#[cfg(feature = "testing")]
impl CalibrationLoopFixture {
    async fn assert_baseline_unchanged(
        &self,
        before: &armd::rt_core::executor::BaselineTakeReply,
        disk_before: &[u8],
    ) {
        let after = self.handle.take_baseline_pending_async().await.unwrap();
        assert_eq!(after.generation, before.generation);
        assert_eq!(after.current, before.current);
        assert_eq!(after.dirty, before.dirty);
        assert!(after.moves.is_empty());
        assert_eq!(std::fs::read(&self.baseline_path).unwrap(), disk_before);
    }

    async fn release_lease(
        &self,
        connection: armd::rt_core::requests::lease::ConnectionHandle,
        generation: u64,
    ) {
        use armd::rt_core::requests::lease::LeaseOutcome;
        let released = self.sup.release_lease_ws(connection, generation).await.unwrap();
        assert_eq!(released, LeaseOutcome::Released { released: true, displaced_generation: generation });
    }

    async fn run_ordinary_gripper(
        &self,
        connection: armd::rt_core::requests::lease::ConnectionHandle,
        generation: u64,
        command: &str,
    ) {
        use armd::rt_core::broker::{ClientId, Reply};
        use armd::rt_core::reply_router::ExternalDestinationPolicy;
        use armd::rt_core::requests::actions::{self, ActionSnapshot, ActionSubmit, PreparedActionKind};

        let mut stamp = self.sup.capture_admission_stamp();
        stamp.connection_id = connection.id();
        stamp.lease_gen = generation;
        let snap = ActionSnapshot::capture(&self.sup, stamp, std::time::Instant::now() + Duration::from_secs(2))
            .await.unwrap();
        let g = actions::prepare_gripper(
            &snap,
            &serde_json::json!({ "command": command, "grasp": false, "speed": 0.8 }),
            armd::supervisor::GripperBaselineCmd::None,
        ).unwrap();
        let slot = g.to_plan_slot(None).unwrap();
        let (_, mut rx, ack) = self.handle.submit_external_action(
            ClientId(connection.id()),
            0,
            g.stamp.broker_authority(),
            g.stamp.deadline,
            ActionSubmit::InstallPrepared {
                write: &|d| *d = slot.clone(),
                kind: PreparedActionKind::Gripper,
                prepared_boot: g.stamp.boot,
                admission_request_id: g.stamp.admission.request_id,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: g.stamp.calibration_revision,
                gripper_calib_revision: g.stamp.gripper_calib_revision,
                power_budget_revision: g.stamp.power_budget_revision,
                camera_epoch: None,
            },
            ExternalDestinationPolicy::ConnectionOnly,
            false,
            None,
        ).unwrap();
        let id = tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                self.handle.pump_broker_replies();
                if let Ok(reply) = rx.try_recv() {
                    let Reply::Ack { action: Some(id), .. } = reply.unwrap() else {
                        panic!("ordinary gripper command was refused");
                    };
                    break id.0;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        }).await.unwrap();
        ack.confirm_enqueued();
        assert_eq!(self.wait_terminal(id).await.state.as_str(), "done");
    }
}

// The first close targets 5% open (-0.09 rad). The stall is 0.10 rad short of it.
const OBSTRUCTING_LOADS: [Load; 2] = [
    Load::Drag(-1.5, -0.65, 1.0),
    Load::CloseBlock(-0.19, 20.0),
];

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_broker_rejects_calibration_soft_drag_and_near_target_stall() {
    for load in OBSTRUCTING_LOADS {
        let fixture = CalibrationLoopFixture::new().await;
        let (connection, generation) = fixture.acquire_lease().await;
        let before = fixture.handle.take_baseline_pending_async().await.unwrap();
        fixture.rig.lock().unwrap().load = load;
        let id = fixture.start_worker(connection, generation, None).await;
        fixture.assert_obstruction(id, &before).await;
    }
}

impl CalibrationLoopFixture {
    async fn assert_obstruction(&self, id: u64, before: &armd::rt_core::executor::BaselineTakeReply) {
        let disk_before = std::fs::read(&self.baseline_path).unwrap();
        let terminal = self.wait_terminal(id).await;
        assert_eq!(terminal.state.as_str(), "failed", "{terminal:?}");
        assert_eq!(terminal.code.as_deref(), Some("CALIBRATION_OBSTRUCTED"));
        assert_eq!(terminal.phase.as_deref(), Some("stroke:1/14"));
        let after = self.handle.take_baseline_pending_async().await.unwrap();
        assert_eq!(after.generation, before.generation);
        assert_eq!(after.current, before.current);
        assert_eq!(after.dirty, before.dirty);
        assert!(after.moves.is_empty());
        assert_eq!(std::fs::read(&self.baseline_path).unwrap(), disk_before);
    }
}

#[cfg(feature = "testing")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn calibration_commit_persists_after_aborting_a_dequeued_old_write_waiter() {
    use armd::gripper_baseline::FreeTorqueBaseline;
    use armd::gripper_calib::{step_baseline_persister_once, step_baseline_persister_with_write_gate};
    use armd::rt_core::executor::{MaintenanceOp, MaintenanceResult};

    let fixture = CalibrationLoopFixture::new().await;
    let (connection, generation) = fixture.acquire_lease().await;
    assert!(matches!(
        fixture.handle.call_maintenance_async(MaintenanceOp::MarkBaselineDirty).await.unwrap(),
        MaintenanceResult::BaselineDirtyMarked,
    ));
    let before = fixture.handle.take_baseline_pending_async().await.unwrap();
    let (id, finish) = fixture.start_gated_worker(connection, generation).await;
    let (dequeued, release) = armd::persist::arm_test_writer_pause(fixture.baseline_path.clone());
    let sup = fixture.sup.clone();
    let old = tokio::spawn(async move { step_baseline_persister_once(&sup).await });
    tokio::task::spawn_blocking(move || dequeued.recv_timeout(Duration::from_secs(5)))
        .await
        .unwrap()
        .expect("old job did not reach the disk writer");

    finish.send(()).unwrap();
    assert_eq!(fixture.wait_terminal(id).await.state.as_str(), "done");
    let committed = fixture.handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(committed.generation, before.generation + 1);
    let data = committed.current.unwrap();
    assert_eq!((data.open_moves, data.close_moves), (7, 7));
    assert!(committed.dirty);

    old.abort();
    assert!(old.await.unwrap_err().is_cancelled());
    let (contending, wait_contending) = tokio::sync::oneshot::channel();
    let sup = fixture.sup.clone();
    let new = tokio::spawn(async move {
        step_baseline_persister_with_write_gate(
            &sup,
            move || contending.send(()).unwrap(),
            async {},
        )
        .await
    });
    // Another test's persister may hold the authorization lock while awaiting the
    // paused disk writer. Observe contention before the lock, then release the writer.
    tokio::time::timeout(Duration::from_secs(5), wait_contending).await.unwrap().unwrap();
    let old_bytes = std::fs::read(&fixture.baseline_path).unwrap();
    assert_eq!(
        serde_json::from_slice::<FreeTorqueBaseline>(&old_bytes).unwrap().data_snapshot(),
        before.current.unwrap(),
    );
    assert!(fixture.handle.take_baseline_pending_async().await.unwrap().dirty);

    release.send(()).unwrap();
    assert!(tokio::time::timeout(Duration::from_secs(5), new).await.unwrap().unwrap());
    let identity = fixture.handle.baseline_identity();
    let expected = FreeTorqueBaseline::from_data(
        data,
        Some(identity.tool_id.clone()),
        Some(identity.tool_config_digest.clone()),
        identity.follower.clone(),
    );
    assert_eq!(
        std::fs::read(&fixture.baseline_path).unwrap(),
        serde_json::to_string_pretty(&expected).unwrap().as_bytes(),
    );
    let after = fixture.handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(after.generation, committed.generation);
    assert_eq!(after.current, Some(data));
    assert!(!after.dirty);
}
