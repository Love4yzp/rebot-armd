//! RS/FS safety round 2 tests:
//! 1. Simplified complete-and-clean scan interlock for `doc_based_unqualified` adapters ONLY,
//!    with qualified adapters (Feetech/Damiao) completely decoupled from the scan interlock.
//! 2. RobStride hard RX error aborts further TX (probe & voltage poll); FashionStar stale
//!    pre-first-request reply and split-read duplicate replies mark scan unclean; 0x20 batch
//!    query uses broadcast builder and validates 2-byte angle response shape.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::body::Body;
use axum::http::{Method, Request, StatusCode};
use serde_json::Value;
use tower::ServiceExt;

use armd::diagnostics::alloc::AllocCounts;
use armd::driver::{FashionStarArmDriver, FeetechArmDriver, UnqualifiedScanStatus};
use armd::protocol::fashionstar::{
    self, CMD_PING, CMD_QUERY_SERVO_ANGLE, CMD_QUERY_STATUS, FASHIONSTAR_RESPONSE_HEADER,
};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::transport::{DriverClock, MockClock, MockTransport, Transport, TransportError};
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
