//! RS/FS safety round 2 tests:
//! 1. Simplified complete-and-clean scan interlock for `doc_based_unqualified` adapters ONLY,
//!    with qualified adapters (Feetech/Damiao) completely decoupled from the scan interlock.
//! 2. RobStride hard RX error aborts further TX (probe & voltage poll); FashionStar stale
//!    pre-first-request reply and split-read duplicate replies mark scan unclean; 0x20 batch
//!    query uses broadcast builder and validates 2-byte angle response shape.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::http::{Method, Request, StatusCode};
use serde_json::Value;
use tower::ServiceExt;

use armd::diagnostics::alloc::AllocCounts;
use armd::driver::{
    FashionStarArmDriver, FeetechArmDriver, RobStrideArmDriver, UnqualifiedScanStatus,
};
use armd::protocol::fashionstar::{
    self, FashionStarModelCheckConfig, CMD_BATCH_QUERY_ANGLES, CMD_PING, CMD_QUERY_SERVO_ANGLE,
    CMD_QUERY_STATUS, FASHIONSTAR_RESPONSE_HEADER,
};
use armd::protocol::robstride::{
    self, build_get_device_id_frame, build_get_device_id_reply_frame, RobStrideDriverConfig,
    RobStrideJointConfig, RobStrideModel, PARAM_VBUS, TYPE_GET_DEVICE_ID, TYPE_PARAM_READ,
};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::transport::{
    CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, MockTransport, Transport,
    TransportError,
};
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth};

#[derive(Clone, Default)]
struct SharedSerial {
    inner: Arc<Mutex<MockTransport>>,
    use_wall_clock: bool,
}

impl SharedSerial {
    fn with_mock(mock: MockTransport) -> Self {
        Self {
            inner: Arc::new(Mutex::new(mock)),
            use_wall_clock: false,
        }
    }

    fn with_mock_wall_clock(mock: MockTransport) -> Self {
        Self {
            inner: Arc::new(Mutex::new(mock)),
            use_wall_clock: true,
        }
    }
}

impl Transport for SharedSerial {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        if self.use_wall_clock {
            None
        } else {
            Transport::clock(&*self.inner.lock().unwrap())
        }
    }
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        self.inner.lock().unwrap().read(buf)
    }
    fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        self.inner.lock().unwrap().write(buf)
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        self.inner.lock().unwrap().flush()
    }
    fn clear_input_buffer(&mut self) {
        self.inner.lock().unwrap().clear_input_buffer();
    }
}

fn shared_serial_read(t: &mut SharedSerial, buf: &mut [u8]) -> Result<usize, TransportError> {
    match t.inner.lock().unwrap().read(buf) {
        Ok(n) => Ok(n),
        Err(TransportError::Timeout | TransportError::WouldBlock) => Ok(0),
        Err(e) => Err(e),
    }
}

fn shared_serial_write(t: &mut SharedSerial, buf: &[u8]) -> Result<usize, TransportError> {
    t.inner.lock().unwrap().write(buf)
}

fn shared_serial_recover(t: &mut SharedSerial) -> Result<bool, TransportError> {
    t.inner.lock().unwrap().clear_input_buffer();
    Ok(true)
}

fn fs_resp(id: u8, cmd_id: u8, payload: &[u8]) -> Vec<u8> {
    fashionstar::build_packet_with_header(FASHIONSTAR_RESPONSE_HEADER, id, cmd_id, payload)
}

async fn get_motor_scan(router: &axum::Router) -> (StatusCode, Value) {
    let req = Request::builder()
        .method(Method::GET)
        .uri("/api/v1/commissioning/motor_scan")
        .body(Body::empty())
        .unwrap();
    let resp = router.clone().oneshot(req).await.unwrap();
    let status = resp.status();
    let bytes = axum::body::to_bytes(resp.into_body(), 65536).await.unwrap();
    (status, serde_json::from_slice(&bytes).unwrap())
}

async fn try_enable_legacy_code(sup: &Arc<ArmSupervisor>) -> Result<(), Option<String>> {
    match sup.enable_torque(sup.capture_admission_stamp()).await {
        Ok(_) => Ok(()),
        Err(err) => Err(armd::api::rest::ApiError::from(err).code),
    }
}

async fn open_rt_lease(
    sup: &Arc<ArmSupervisor>,
    handle: &RtExecutorHandle,
    client_id: u64,
) -> u64 {
    use armd::model::HolderLabel;
    use armd::rt_core::broker::{Authority, ClientId, Reply};
    use armd::rt_core::requests::lease::{ConnectionHandle, LeaseAcquire, LeaseOutcome, LeaseRequest};
    let conn = ConnectionHandle::try_new(client_id, "r2-test").unwrap();
    let _ = handle.open_connection_async(client_id).await.unwrap();
    let epoch = sup.hub().latest().map_or_else(|| sup.estop_epoch(), |s| s.obs.epoch_id);
    let reply = handle
        .submit_lease_async(
            ClientId(client_id),
            1,
            Authority {
                lease_generation: 0,
                epoch,
                stop_generation: sup.capture_admission_stamp().stop_gen,
                config_revision: 0,
                parent_generation: 0,
            },
            Instant::now() + Duration::from_secs(2),
            LeaseRequest::Acquire(LeaseAcquire {
                connection: conn,
                label: HolderLabel::new("r2-test"),
                has_label: true,
            }),
        )
        .await
        .unwrap();
    match reply {
        Reply::Lease {
            outcome: LeaseOutcome::Granted { generation, .. },
            ..
        } => generation,
        other => panic!("LeaseAcquire failed: {other:?}"),
    }
}

async fn try_enable_rt_code(
    sup: &Arc<ArmSupervisor>,
    handle: &RtExecutorHandle,
    client_id: u64,
    lease_generation: u64,
    seq: u64,
) -> Result<(), String> {
    use armd::rt_core::broker::{Authority, ClientId, Outcome, Reply, TransitionOp};
    let stamp = sup.capture_admission_stamp();
    let epoch = sup.hub().latest().map_or_else(|| sup.estop_epoch(), |s| s.obs.epoch_id);
    let authority = Authority {
        epoch,
        lease_generation,
        stop_generation: stamp.stop_gen,
        config_revision: 0,
        parent_generation: 0,
    };
    let reply = handle
        .submit_transition_async(
            ClientId(client_id),
            seq,
            authority,
            Instant::now() + Duration::from_secs(2),
            TransitionOp::TorqueOn,
        )
        .await
        .expect("submit TorqueOn to RT executor");
    match reply {
        Reply::Refused { code, .. } => Err(code.to_string()),
        Reply::Terminal { outcome, .. } => match outcome {
            Outcome::Completed => Ok(()),
            Outcome::Failed(c) | Outcome::Cancelled(c) => Err(c.to_string()),
            other => Err(format!("{other:?}")),
        },
        other => Err(format!("{other:?}")),
    }
}

fn default_config_dof(dof: usize) -> ArmConfig {
    let mut cfg = ArmConfig::default();
    cfg.dof = dof;
    cfg.joint_names = (1..=dof).map(|i| format!("joint_{i}")).collect();
    cfg.limits = (1..=dof)
        .map(|i| armd::JointLimit::new(format!("joint_{i}"), -2.0, 2.0, 2.0, 5.0))
        .collect();
    cfg.home_positions = vec![0.0; dof];
    cfg.control_mode = None;
    cfg.damiao_ranges = None;
    cfg.damiao_gripper = None;
    cfg.gravity_comp = None;
    cfg.resting_pose = None;
    cfg.validate().unwrap();
    cfg
}

#[tokio::test]
async fn unqualified_enable_requires_complete_clean_scan_with_specific_reason_codes() {
    // 1. RT Executor: before any scan -> SCAN_REQUIRED (0 RT allocs).
    let mut mock = MockTransport::new();
    for id in [1u8, 2u8] {
        mock.respond_to_write(
            &fashionstar::build_packet(id, CMD_QUERY_STATUS, &[]),
            &fs_resp(id, CMD_QUERY_STATUS, &[0xE0, 0x2E, 30, 0, 0, 0]),
        );
        mock.respond_to_write(
            &fashionstar::build_query_angle(id),
            &fs_resp(id, CMD_QUERY_SERVO_ANGLE, &0i16.to_le_bytes()),
        );
    }
    let serial = SharedSerial::with_mock_wall_clock(mock);
    let drv = FashionStarArmDriver::new(serial.clone(), vec![1, 2]).with_bounded_serial_io(
        shared_serial_read,
        shared_serial_write,
        shared_serial_recover,
    );
    let sup = Arc::new(ArmSupervisor::new(default_config_dof(2)).with_driver(Box::new(drv)));
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start RT executor");
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    let lease_gen = open_rt_lease(&sup, &handle, 1).await;

    let allocs_before = handle.stats().total_allocs();
    let res_unscanned = try_enable_rt_code(&sup, &handle, 1, lease_gen, 2).await;
    let allocs_delta = handle.stats().total_allocs().delta_since(allocs_before);
    assert_eq!(res_unscanned, Err("SCAN_REQUIRED".to_string()));
    assert_eq!(allocs_delta, AllocCounts::ZERO);

    // 2. Partial/silent axis scan -> SCAN_AXIS_NO_REPLY.
    {
        let mut partial = MockTransport::new();
        partial.respond_to_write(&fashionstar::build_ping(2), &fs_resp(2, CMD_PING, &[]));
        *serial.inner.lock().unwrap() = partial;
    }
    let (st1, body1) = get_motor_scan(&router).await;
    assert_eq!(st1, StatusCode::OK, "body={body1}");
    assert_eq!(body1["motion_admission_blocked"], true);
    assert_eq!(body1["admission_block_reason"], "SCAN_AXIS_NO_REPLY");
    assert_eq!(body1["joints"][0]["responded"], false);
    assert_eq!(body1["joints"][1]["responded"], true);
    assert_eq!(
        try_enable_rt_code(&sup, &handle, 1, lease_gen, 3).await,
        Err("SCAN_AXIS_NO_REPLY".to_string())
    );

    // 3. Complete & clean scan (both axes reply) -> clears block!
    {
        let mut clean = MockTransport::new();
        for id in [1u8, 2u8] {
            clean.respond_to_write(&fashionstar::build_ping(id), &fs_resp(id, CMD_PING, &[]));
            clean.respond_to_write(
                &fashionstar::build_query_angle(id),
                &fs_resp(id, CMD_QUERY_SERVO_ANGLE, &0i16.to_le_bytes()),
            );
            clean.respond_to_write(
                &fashionstar::build_packet(id, CMD_QUERY_STATUS, &[]),
                &fs_resp(id, CMD_QUERY_STATUS, &[0xE0, 0x2E, 30, 0, 0, 0]),
            );
        }
        *serial.inner.lock().unwrap() = clean;
    }
    let (st2, body2) = get_motor_scan(&router).await;
    assert_eq!(st2, StatusCode::OK, "body={body2}");
    assert_eq!(body2["motion_admission_blocked"], false);
    assert!(body2["admission_block_reason"].is_null());
    assert_eq!(body2["joints"][0]["responded"], true);
    assert_eq!(body2["joints"][1]["responded"], true);
    let en_after_clean = try_enable_rt_code(&sup, &handle, 1, lease_gen, 4).await;
    assert!(
        en_after_clean
            .as_ref()
            .err()
            .is_none_or(|c| !c.starts_with("SCAN_")),
        "expected no SCAN_* refusal after clean scan, got {en_after_clean:?}"
    );
    handle.stop_and_join();

    // 4. Legacy path: unscanned -> SCAN_REQUIRED; deadline/budget -> SCAN_BUDGET_EXHAUSTED.
    let mut snap_budget = armd::driver::MotorScanSnapshot::new(
        armd::driver::MotorScanVendor::RobStride,
        armd::driver::MotorScanKind::RobStrideType0,
        1,
        true,
        false,
        None,
        None,
    );
    snap_budget.joints[0].error = Some("deadline_exceeded");
    assert_eq!(
        snap_budget.unqualified_scan_status(),
        UnqualifiedScanStatus::IncompleteBudget
    );
    assert_eq!(
        snap_budget.unqualified_scan_status().refusal_code(),
        Some("SCAN_BUDGET_EXHAUSTED")
    );

    let leg_drv = FashionStarArmDriver::new(SharedSerial::default(), vec![1]);
    let leg_sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(leg_drv)));
    assert_eq!(
        try_enable_legacy_code(&leg_sup).await,
        Err(Some("SCAN_REQUIRED".to_string()))
    );
}

#[tokio::test]
async fn qualified_feetech_enable_ignores_scan_interlock_and_ambiguous_reply_as_at_366f9c5f() {
    // 1. Without any prior scan, Feetech enable is NOT refused by SCAN_REQUIRED.
    let ft_unscanned = FeetechArmDriver::new(SharedSerial::default(), vec![1]);
    let sup_unscanned =
        Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(ft_unscanned)));
    let before_scan = try_enable_legacy_code(&sup_unscanned).await;
    assert!(
        before_scan
            .as_ref()
            .err()
            .is_none_or(|c| c.as_deref().is_none_or(|s| !s.starts_with("SCAN_"))),
        "Feetech must never hit SCAN_* before scan: {before_scan:?}"
    );

    // 2. Scan with silent axis on Feetech (or even a synthetic ambiguous_reply scan snapshot):
    //    qualified Feetech NEVER sets motion_admission_blocked or blocks enable with SCAN_*.
    let clock = MockClock::new();
    let mock = MockTransport::new().with_clock(clock);
    let serial = SharedSerial::with_mock(mock);
    let ft = FeetechArmDriver::new(serial, vec![1]);
    let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(ft)));
    let router = create_router(sup.clone(), OperatorAuth::disabled());

    let (st, body) = get_motor_scan(&router).await;
    assert_eq!(st, StatusCode::OK, "body={body}");
    assert_eq!(body["vendor"], "feetech");
    assert_eq!(body["doc_based_unqualified"], false);
    assert_eq!(body["joints"][0]["error"], "no_reply");
    assert_eq!(body["motion_admission_blocked"], false);
    assert!(body["admission_block_reason"].is_null());

    // Even if core had a non-clean unqualified scan status (e.g. StaleOrDuplicateReply),
    // Feetech is qualified so enable MUST NOT consult it (same behavior as 366f9c5f).
    {
        let mut inner = sup.inner().write().await;
        inner
            .core
            .set_unqualified_scan_status(UnqualifiedScanStatus::StaleOrDuplicateReply);
    }
    let after_amb = try_enable_legacy_code(&sup).await;
    assert!(
        after_amb
            .as_ref()
            .err()
            .is_none_or(|c| c.as_deref().is_none_or(|s| !s.starts_with("SCAN_"))),
        "Feetech must NOT couple to unqualified scan interlock: {after_amb:?}"
    );
}

#[tokio::test]
async fn robstride_scan_hard_rx_error_aborts_further_tx_on_probe_and_voltage_poll() {
    #[derive(Clone)]
    struct ScriptedFaultCan {
        tx: Arc<Mutex<Vec<CanFrame>>>,
        rx_actions: Arc<Mutex<VecDeque<Result<CanFrame, TransportError>>>>,
        on_tx: Arc<Mutex<Vec<(CanFrame, Vec<Result<CanFrame, TransportError>>)>>>,
    }
    impl CanTransport for ScriptedFaultCan {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            self.tx.lock().unwrap().push(*frame);
            let rules = self.on_tx.lock().unwrap();
            for (pat, replies) in rules.iter() {
                if pat.id == frame.id && pat.data == frame.data {
                    let mut q = self.rx_actions.lock().unwrap();
                    for r in replies {
                        q.push_back(match r {
                            Ok(f) => Ok(*f),
                            Err(TransportError::WouldBlock) => Err(TransportError::WouldBlock),
                            Err(_) => Err(TransportError::Io(std::io::Error::from_raw_os_error(
                                libc::EIO,
                            ))),
                        });
                    }
                    break;
                }
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.rx_actions
                .lock()
                .unwrap()
                .pop_front()
                .unwrap_or(Err(TransportError::WouldBlock))
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.receive()
                .map(|f| (f, Some(CanRxTime::Monotonic(Instant::now()))))
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
    }

    let make_rs_cfg = || RobStrideDriverConfig {
        host_id: 0xFD,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![
            RobStrideJointConfig {
                motor_id: 1,
                model: RobStrideModel::Rs04,
                control_mode: armd::motor_mode::ControlMode::Impedance,
                limits: None,
                supports_voltage: Some(true),
                voltage_param_index: Some(PARAM_VBUS),
                measure_note: None,
            },
            RobStrideJointConfig {
                motor_id: 2,
                model: RobStrideModel::Rs04,
                control_mode: armd::motor_mode::ControlMode::Impedance,
                limits: None,
                supports_voltage: Some(true),
                voltage_param_index: Some(PARAM_VBUS),
                measure_note: None,
            },
        ],
        watchdog: None,
    };

    // Case A: Hard RX error during axis 0 Type-0 probe MUST abort before axis 1 TX.
    {
        let tx = Arc::new(Mutex::new(Vec::new()));
        let rx_actions = Arc::new(Mutex::new(VecDeque::new()));
        let on_tx = Arc::new(Mutex::new(vec![(
            build_get_device_id_frame(1, 0xFD),
            vec![Err(TransportError::Io(std::io::Error::from_raw_os_error(
                libc::EIO,
            )))],
        )]));
        let can = ScriptedFaultCan {
            tx: tx.clone(),
            rx_actions,
            on_tx,
        };
        let drv = RobStrideArmDriver::from_config(can, make_rs_cfg()).unwrap();
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(2)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_RX_ERROR");
        assert_eq!(body["joints"][0]["error"], "transport_error");
        assert_eq!(body["joints"][1]["error"], "transport_error");
        let sent = tx.lock().unwrap().clone();
        assert_eq!(
            sent.len(),
            1,
            "hard RX error on axis 0 probe must abort all further TX: {sent:?}"
        );
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_RX_ERROR".to_string()))
        );
    }

    // Case B: Axis 0 Type-0 probe succeeds, then hard RX error during axis 0 voltage poll
    //         MUST abort immediately with 0 TX frames sent to axis 1!
    {
        let tx = Arc::new(Mutex::new(Vec::new()));
        let rx_actions = Arc::new(Mutex::new(VecDeque::new()));
        let vbus_req = robstride::build_param_read_frame(1, 0xFD, PARAM_VBUS);
        let on_tx = Arc::new(Mutex::new(vec![
            (
                build_get_device_id_frame(1, 0xFD),
                vec![Ok(build_get_device_id_reply_frame(
                    1,
                    robstride::BROADCAST_CAN_ID,
                    [1, 2, 3, 4, 5, 6, 7, 8],
                ))],
            ),
            (
                vbus_req,
                vec![Err(TransportError::Io(std::io::Error::from_raw_os_error(
                    libc::EIO,
                )))],
            ),
        ]));
        let can = ScriptedFaultCan {
            tx: tx.clone(),
            rx_actions,
            on_tx,
        };
        let drv = RobStrideArmDriver::from_config(can, make_rs_cfg()).unwrap();
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(2)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_RX_ERROR");
        let sent = tx.lock().unwrap().clone();
        assert_eq!(
            sent.len(),
            2,
            "expected only axis 0 Type-0 + Type-17 VBUS, 0 TX for axis 1: {sent:?}"
        );
        assert_eq!(((sent[0].id >> 24) & 0x1F) as u8, TYPE_GET_DEVICE_ID);
        assert_eq!(((sent[1].id >> 24) & 0x1F) as u8, TYPE_PARAM_READ);
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_RX_ERROR".to_string()))
        );
    }
}

#[tokio::test]
async fn fashionstar_stale_before_first_request_split_duplicate_and_batch_0x20() {
    // 1. Stale reply sitting on the bus BEFORE the first request makes the scan unclean
    //    (SCAN_STALE_OR_DUPLICATE) even when the servo subsequently answers Ping cleanly!
    {
        let mut mock = MockTransport::new();
        mock.provide_rx(&fs_resp(1, CMD_PING, &[])); // stale pre-first-request reply
        mock.respond_to_write(&fashionstar::build_ping(1), &fs_resp(1, CMD_PING, &[]));
        let drv = FashionStarArmDriver::new(SharedSerial::with_mock(mock), vec![1]);
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_STALE_OR_DUPLICATE");
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_STALE_OR_DUPLICATE".to_string()))
        );
    }

    // 2. Duplicate Ping reply split across TWO separate read() calls MUST be caught as unclean!
    {
        #[derive(Clone)]
        struct SplitChunkSerial {
            chunks: Arc<Mutex<VecDeque<Vec<u8>>>>,
            ping_req: Vec<u8>,
            reply_chunks: Vec<Vec<u8>>,
        }
        impl Transport for SplitChunkSerial {
            fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
                let mut q = self.chunks.lock().unwrap();
                let Some(front) = q.pop_front() else {
                    return Err(TransportError::WouldBlock);
                };
                let n = front.len().min(buf.len());
                buf[..n].copy_from_slice(&front[..n]);
                if n < front.len() {
                    q.push_front(front[n..].to_vec());
                }
                Ok(n)
            }
            fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
                if buf == self.ping_req.as_slice() {
                    let mut q = self.chunks.lock().unwrap();
                    for c in &self.reply_chunks {
                        q.push_back(c.clone());
                    }
                }
                Ok(buf.len())
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
        }

        let serial = SplitChunkSerial {
            chunks: Arc::new(Mutex::new(VecDeque::new())),
            ping_req: fashionstar::build_ping(1),
            reply_chunks: vec![
                fs_resp(1, CMD_PING, &[]), // read #1 returns reply #1
                fs_resp(1, CMD_PING, &[]), // read #2 returns duplicate reply #2!
            ],
        };
        let drv = FashionStarArmDriver::new(serial, vec![1]);
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_STALE_OR_DUPLICATE");
        assert_eq!(body["joints"][0]["error"], "ambiguous_reply");
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_STALE_OR_DUPLICATE".to_string()))
        );
    }

    // 3. CMD_BATCH_QUERY_ANGLES (0x20) model_check sends build_batch_query(&[axis_id])
    //    (BROADCAST_ID 0xFE header + single axis_id payload) and expects exact 2-byte response.
    {
        let mut mock = MockTransport::new();
        mock.respond_to_write(&fashionstar::build_ping(1), &fs_resp(1, CMD_PING, &[]));
        mock.respond_to_write(
            &fashionstar::build_batch_query(&[1]),
            &fs_resp(1, CMD_BATCH_QUERY_ANGLES, &[0x34, 0x12]),
        );
        let serial = SharedSerial::with_mock(mock);
        let drv = FashionStarArmDriver::new(serial.clone(), vec![1])
            .with_model_check(Some(FashionStarModelCheckConfig {
                cmd_id: CMD_BATCH_QUERY_ANGLES,
                request_payload: vec![],
                expected_response_content: vec![0x34, 0x12],
                measure_note: None,
            }))
            .unwrap();
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(body["motion_admission_blocked"], false);
        assert!(body["admission_block_reason"].is_null());
        assert_eq!(body["joints"][0]["responded"], true);
        assert_eq!(body["joints"][0]["model"], "fashionstar");
        assert!(body["joints"][0]["error"].is_null());
    }
}

#[tokio::test]
async fn robstride_scan_preflight_rx_error_tx_error_and_duplicate_type0() {
    #[derive(Clone)]
    struct ScriptedCan {
        tx: Arc<Mutex<Vec<CanFrame>>>,
        rx_actions: Arc<Mutex<VecDeque<Result<CanFrame, TransportError>>>>,
        on_tx: Arc<Mutex<Vec<(CanFrame, Vec<Result<CanFrame, TransportError>>)>>>,
        fail_tx: bool,
        fail_flush: bool,
    }
    impl CanTransport for ScriptedCan {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            self.tx.lock().unwrap().push(*frame);
            if self.fail_tx {
                return Err(TransportError::Io(std::io::Error::from_raw_os_error(
                    libc::EIO,
                )));
            }
            let rules = self.on_tx.lock().unwrap();
            for (pat, replies) in rules.iter() {
                if pat.id == frame.id && pat.data == frame.data {
                    let mut q = self.rx_actions.lock().unwrap();
                    for r in replies {
                        q.push_back(match r {
                            Ok(f) => Ok(*f),
                            Err(TransportError::WouldBlock) => Err(TransportError::WouldBlock),
                            Err(_) => Err(TransportError::Io(std::io::Error::from_raw_os_error(
                                libc::EIO,
                            ))),
                        });
                    }
                    break;
                }
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.rx_actions
                .lock()
                .unwrap()
                .pop_front()
                .unwrap_or(Err(TransportError::WouldBlock))
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.receive()
                .map(|f| (f, Some(CanRxTime::Monotonic(Instant::now()))))
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            if self.fail_flush {
                Err(TransportError::Io(std::io::Error::from_raw_os_error(
                    libc::EIO,
                )))
            } else {
                Ok(())
            }
        }
        fn flush_is_noop(&self) -> bool {
            !self.fail_flush
        }
    }

    let make_cfg = || RobStrideDriverConfig {
        host_id: 0xFD,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![RobStrideJointConfig {
            motor_id: 1,
            model: RobStrideModel::Rs04,
            control_mode: armd::motor_mode::ControlMode::Impedance,
            limits: None,
            supports_voltage: Some(false),
            voltage_param_index: None,
            measure_note: None,
        }],
        watchdog: None,
    };

    // 1. Preflight queued RX error aborts BEFORE any TX with SCAN_RX_ERROR.
    {
        let tx = Arc::new(Mutex::new(Vec::new()));
        let mut q = VecDeque::new();
        q.push_back(Err(TransportError::Io(std::io::Error::from_raw_os_error(
            libc::EIO,
        ))));
        let can = ScriptedCan {
            tx: tx.clone(),
            rx_actions: Arc::new(Mutex::new(q)),
            on_tx: Arc::new(Mutex::new(Vec::new())),
            fail_tx: false,
            fail_flush: false,
        };
        let drv = RobStrideArmDriver::from_config(can, make_cfg()).unwrap();
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(
            tx.lock().unwrap().len(),
            0,
            "preflight queued RX error must abort before any TX"
        );
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_RX_ERROR");
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_RX_ERROR".to_string()))
        );
    }

    // 2a. Hard TX error reports SCAN_TX_ERROR (distinct from SCAN_RX_ERROR).
    for (fail_tx, fail_flush) in [(true, false), (false, true)] {
        let tx = Arc::new(Mutex::new(Vec::new()));
        let can = ScriptedCan {
            tx: tx.clone(),
            rx_actions: Arc::new(Mutex::new(VecDeque::new())),
            on_tx: Arc::new(Mutex::new(Vec::new())),
            fail_tx,
            fail_flush,
        };
        let drv = RobStrideArmDriver::from_config(can, make_cfg()).unwrap();
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_TX_ERROR");
        assert_eq!(body["joints"][0]["error"], "tx_error");
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_TX_ERROR".to_string()))
        );
    }

    // 3a & 3b. Two Type-0 replies for one ID (both immediate burst and delayed after WouldBlock)
    //          MUST mark scan unclean with SCAN_STALE_OR_DUPLICATE, never silently overwrite.
    for delayed in [false, true] {
        let tx = Arc::new(Mutex::new(Vec::new()));
        let mut replies = vec![Ok(build_get_device_id_reply_frame(
            1,
            robstride::BROADCAST_CAN_ID,
            [1, 2, 3, 4, 5, 6, 7, 8],
        ))];
        if delayed {
            replies.push(Err(TransportError::WouldBlock));
        }
        replies.push(Ok(build_get_device_id_reply_frame(
            1,
            robstride::BROADCAST_CAN_ID,
            [9, 9, 9, 9, 9, 9, 9, 9],
        )));
        let can = ScriptedCan {
            tx,
            rx_actions: Arc::new(Mutex::new(VecDeque::new())),
            on_tx: Arc::new(Mutex::new(vec![(
                build_get_device_id_frame(1, 0xFD),
                replies,
            )])),
            fail_tx: false,
            fail_flush: false,
        };
        let drv = RobStrideArmDriver::from_config(can, make_cfg()).unwrap();
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "delayed={delayed} body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_STALE_OR_DUPLICATE");
        assert_eq!(body["joints"][0]["responded"], false);
        assert_eq!(body["joints"][0]["error"], "ambiguous_reply");
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_STALE_OR_DUPLICATE".to_string()))
        );
    }
}

#[tokio::test]
async fn fashionstar_post_final_reply_quiet_window_budget_fail_closed_and_tx_error() {
    // 1. Delayed duplicate arriving AFTER the per-axis 1ms post-match quiet window but DURING
    //    the post-final-reply quiet drain MUST mark the scan unclean (SCAN_STALE_OR_DUPLICATE).
    {
        #[derive(Clone)]
        struct DelayedDupSerial {
            clock: MockClock,
            tx_at: Arc<Mutex<Option<Instant>>>,
            first_sent: Arc<Mutex<bool>>,
            dup_sent: Arc<Mutex<bool>>,
            ping_req: Vec<u8>,
            reply: Vec<u8>,
        }
        impl Transport for DelayedDupSerial {
            fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
                let Some(t0) = *self.tx_at.lock().unwrap() else {
                    return Err(TransportError::WouldBlock);
                };
                let mut first = self.first_sent.lock().unwrap();
                if !*first {
                    *first = true;
                    let n = self.reply.len().min(buf.len());
                    buf[..n].copy_from_slice(&self.reply[..n]);
                    return Ok(n);
                }
                let elapsed = self.clock.now().saturating_duration_since(t0);
                let mut dup = self.dup_sent.lock().unwrap();
                if !*dup && elapsed >= Duration::from_micros(1500) {
                    *dup = true;
                    let n = self.reply.len().min(buf.len());
                    buf[..n].copy_from_slice(&self.reply[..n]);
                    return Ok(n);
                }
                Err(TransportError::WouldBlock)
            }
            fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
                if buf == self.ping_req.as_slice() {
                    *self.tx_at.lock().unwrap() = Some(self.clock.now());
                }
                Ok(buf.len())
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
                Some(Arc::new(self.clock.clone()))
            }
        }

        let clock = MockClock::new();
        let serial = DelayedDupSerial {
            clock,
            tx_at: Arc::new(Mutex::new(None)),
            first_sent: Arc::new(Mutex::new(false)),
            dup_sent: Arc::new(Mutex::new(false)),
            ping_req: fashionstar::build_ping(1),
            reply: fs_resp(1, CMD_PING, &[]),
        };
        let drv = FashionStarArmDriver::new(serial, vec![1]);
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_STALE_OR_DUPLICATE");
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_STALE_OR_DUPLICATE".to_string()))
        );
    }

    // 2. Exhausting max_rx_packets right on the matched reply MUST NOT return Matched early
    //    before quiet drain — fails closed with SCAN_BUDGET_EXHAUSTED.
    {
        let mut mock = MockTransport::new().with_clock(MockClock::new());
        let mut burst = Vec::new();
        let echo = fashionstar::build_ping(1); // Echo packets count toward rx_packets (max 16)
        for _ in 0..15 {
            burst.extend_from_slice(&echo);
        }
        burst.extend_from_slice(&fs_resp(1, CMD_PING, &[])); // 16th packet hits max_rx_packets!
        mock.respond_to_write(&fashionstar::build_ping(1), &burst);
        let drv = FashionStarArmDriver::new(SharedSerial::with_mock(mock), vec![1]);
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_BUDGET_EXHAUSTED");
        assert_eq!(body["joints"][0]["responded"], false);
        assert_eq!(body["joints"][0]["error"], "rx_budget_exhausted");
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_BUDGET_EXHAUSTED".to_string()))
        );
    }

    // 3. Hard TX / flush failure during FashionStar scan reports SCAN_TX_ERROR (distinct from RX).
    for fail_flush in [false, true] {
        #[derive(Clone)]
        struct TxFailSerial {
            fail_flush: bool,
        }
        impl Transport for TxFailSerial {
            fn read(&mut self, _buf: &mut [u8]) -> Result<usize, TransportError> {
                Err(TransportError::WouldBlock)
            }
            fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
                if !self.fail_flush {
                    Err(TransportError::Io(std::io::Error::from_raw_os_error(
                        libc::EIO,
                    )))
                } else {
                    Ok(buf.len())
                }
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                if self.fail_flush {
                    Err(TransportError::Io(std::io::Error::from_raw_os_error(
                        libc::EIO,
                    )))
                } else {
                    Ok(())
                }
            }
        }
        let drv = FashionStarArmDriver::new(TxFailSerial { fail_flush }, vec![1]);
        let sup = Arc::new(ArmSupervisor::new(default_config_dof(1)).with_driver(Box::new(drv)));
        let router = create_router(sup.clone(), OperatorAuth::disabled());

        let (st, body) = get_motor_scan(&router).await;
        assert_eq!(st, StatusCode::OK, "fail_flush={fail_flush} body={body}");
        assert_eq!(body["motion_admission_blocked"], true);
        assert_eq!(body["admission_block_reason"], "SCAN_TX_ERROR");
        assert_eq!(body["joints"][0]["error"], "tx_error");
        assert_eq!(
            try_enable_legacy_code(&sup).await,
            Err(Some("SCAN_TX_ERROR".to_string()))
        );
    }
}
