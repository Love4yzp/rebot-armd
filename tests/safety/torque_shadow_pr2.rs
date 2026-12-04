// =========================================================================
// PR2 Input Completeness, Per-Kind Counters, Driver RT Staging & Parity Tests
// =========================================================================

#[test]
fn pr2_executor_input_completeness_and_live_parity() {
    use armd::torque::shadow::ShadowEventKind;

    fn run_executor_lifecycle(
        shadow_enabled: bool,
    ) -> (Vec<CanFrame>, armd::torque::shadow::TorqueShadowDiagnostics) {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let mut cfg = build_dm_config(shadow_enabled);
        cfg.damiao_gripper = None;
        cfg.lease_timeout_ms = 600_000;
        let drv = build_dm_driver(bus.clone(), &cfg);
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.test_set_torque_shadow_owner(ShadowOwner::Executor);

        let (mut fx, mut broker, _tw, stop) = ReleaseFixture::new_with_clock(
            inner,
            BootId(102),
            Capacities { commands: 8, plans: 1, replies: 32 },
            armd::rt_core::ops::VirtualClock::starting_at(clock.now()),
        );
        let sync_clocks = |fx: &ReleaseFixture<SupervisorInner>, clock: &MockClock| {
            let fx_now = fx.now();
            let c_now = clock.now();
            if fx_now > c_now {
                clock.advance(fx_now.saturating_duration_since(c_now));
            } else if c_now > fx_now {
                fx.clock().advance(c_now.saturating_duration_since(fx_now));
            }
        };

        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);

        let mut req_id = 1u64;
        let enable_arm = |fx: &mut ReleaseFixture<SupervisorInner>,
                          broker: &mut armd::rt_core::broker::Broker<armd::rt_core::ops::PlanSlot>,
                          req_id: &mut u64| {
            let ep = fx.core.safety.epoch_id();
            let sg = fx.core.current_stop_gen();
            let _ = broker
                .submit(
                    ClientId(1),
                    *req_id,
                    Authority {
                        lease_generation: 0,
                        epoch: ep,
                        stop_generation: sg,
                        config_revision: 0,
                        parent_generation: 0,
                    },
                    clock.now() + Duration::from_secs(5),
                    Submit::Transition(TransitionOp::TorqueOn),
                )
                .unwrap();
            *req_id += 1;
            let mut last_ended = None;
            let mut enabled = false;
            for _ in 0..80 {
                sync_clocks(fx, &clock);
                bus.with(|s| {
                    s.set_pose(&[0.0; 7]);
                    s.push_all_feedback();
                });
                let rep = fx.step_with_clock(|| clock.now());
                sync_clocks(fx, &clock);
                fx.core.test_flush_and_drain_torque_shadow();
                if let Some((_, o)) = rep.transition_ended {
                    last_ended = Some(o);
                    if matches!(o, Outcome::Completed) {
                        enabled = true;
                        break;
                    }
                }
            }
            assert!(
                enabled,
                "TorqueOn must complete (shadow={shadow_enabled}, req_id={}, last_ended={last_ended:?}, safety={:?}, is_torqued={}, stop_gen={})",
                *req_id - 1,
                fx.core.safety.state(),
                fx.core.is_torqued,
                fx.core.current_stop_gen(),
            );
        };

        let clear_fault_exec = |fx: &mut ReleaseFixture<SupervisorInner>| {
            let ep = fx.core.safety.epoch_id();
            let t0 = clock.now();
            let mut budget = armd::rt_core::budget::ReleaseBudget::new(
                1,
                t0,
                t0 + Duration::from_millis(50),
                64,
                64,
            );
            let mut now_fn = || clock.now();
            let res = fx.core.clear_fault_executor_bounded_for_release_with_budget(
                t0,
                &mut budget,
                Some(ep),
                &mut now_fn,
            );
            assert!(res.is_ok(), "executor clear_fault must succeed: {res:?}");
            fx.core.test_flush_and_drain_torque_shadow();
        };

        // 1. Enable torque on executor.
        enable_arm(&mut fx, &mut broker, &mut req_id);

        // 2. Drive a J7 gripper target intent so GraspStateUpdate fires on the executor path.
        fx.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
            0.25,
            Some(1.0),
            None,
            armd::driver::PosForceIntentStamp::default(),
        ));
        fx.core.test_flush_and_drain_torque_shadow();

        // 3. User Stop outside park (`StopKind::Stop`) through the real urgent-stop channel.
        stop.request();
        sync_clocks(&fx, &clock);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);
        fx.core.test_flush_and_drain_torque_shadow();

        // 4. Lease loss (`StopKind::LeaseLoss`).
        fx.core.test_fence_displaced_lease_generation(1, true);
        fx.core.test_flush_and_drain_torque_shadow();

        // 5. Watchdog fault (`StopKind::Watchdog`) + executor FaultClear.
        fx.core.test_latch_watchdog_fault();
        fx.core.test_flush_and_drain_torque_shadow();
        sync_clocks(&fx, &clock);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);
        clear_fault_exec(&mut fx);

        // 6. EStop (`StopKind::EStop`) + FaultClear.
        fx.core.apply_stop_policy(armd::safety::StopPolicy::EStopLatch);
        fx.core.test_flush_and_drain_torque_shadow();
        sync_clocks(&fx, &clock);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);
        clear_fault_exec(&mut fx);

        // 7. Settle at rest and run rest-gated TorqueOff.
        for _ in 0..8 {
            sync_clocks(&fx, &clock);
            bus.with(|s| {
                s.set_pose(&[0.0; 7]);
                s.push_all_feedback();
            });
            let _ = fx.step_with_clock(|| clock.now());
            sync_clocks(&fx, &clock);
            fx.core.test_flush_and_drain_torque_shadow();
        }
        let ep = fx.core.safety.epoch_id();
        let sg = fx.core.current_stop_gen();
        let _ = broker
            .submit(
                ClientId(1),
                req_id,
                Authority {
                    lease_generation: 0,
                    epoch: ep,
                    stop_generation: sg,
                    config_revision: 0,
                    parent_generation: 0,
                },
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        req_id += 1;
        let mut disabled = false;
        for _ in 0..80 {
            sync_clocks(&fx, &clock);
            bus.with(|s| {
                s.set_pose(&[0.0; 7]);
                s.push_all_feedback();
            });
            let rep = fx.step_with_clock(|| clock.now());
            sync_clocks(&fx, &clock);
            fx.core.test_flush_and_drain_torque_shadow();
            if let Some((_, Outcome::Completed)) = rep.transition_ended {
                disabled = true;
                break;
            }
        }
        assert!(disabled, "TorqueOff must complete (shadow={shadow_enabled})");

        // 8. Generic fault latch while disarmed (`StopKind::Fault`) + executor FaultClear +
        //    non-stopped FaultClear + EnableStart (reproduces SO-ARM101 dev6 fault-clear -> EnableStart).
        fx.core.safety.latch(
            armd::safety::FaultKind::Other,
            armd::safety::FaultDetail::DetailUnavailable(armd::safety::FaultCode::FollowingError),
        );
        fx.core.test_flush_and_drain_torque_shadow();
        sync_clocks(&fx, &clock);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx.step_with_clock(|| clock.now());
        sync_clocks(&fx, &clock);
        clear_fault_exec(&mut fx);
        // Non-stopped FaultClear path (`!is_stopped_or_latched` on executor).
        clear_fault_exec(&mut fx);
        // Re-enable cleanly with 0 unexplained divergences!
        enable_arm(&mut fx, &mut broker, &mut req_id);

        let frames = bus.with(|s| s.tx_log.clone());
        let diag = fx.core.torque_shadow_diagnostics();
        (frames, diag)
    }

    let (tx_off, diag_off) = run_executor_lifecycle(false);
    let (tx_on, diag_on) = run_executor_lifecycle(true);

    // 1. Live behaviour MUST be byte-for-byte identical with shadow on vs off.
    assert!(!diag_off.enabled);
    assert!(diag_on.enabled);
    assert_eq!(
        tx_on, tx_off,
        "PR2 shadow taps must produce zero live behaviour change (wire frames must match identically)"
    );

    // 2. Zero unexplained divergences and unverifiable false.
    assert!(!diag_on.ring.interval_unverifiable, "unexpected overflow: {diag_on:?}");
    assert_eq!(
        diag_on.unexplained_divergences_total, 0,
        "PR2 executor lifecycle must have 0 unexplained divergences: {diag_on:#?}"
    );
    assert_eq!(diag_on.taxonomy.invariant_violation, 0);

    // 3. Per-event-kind comparison counters: checked kinds show `agrees`, unchecked observed
    //    kinds show `observed_unchecked` (never `agrees`), and unexercised kinds show `not_observed`.
    let c = &diag_on.comparisons_by_kind;
    for kind in [
        ShadowEventKind::EnableStart,
        ShadowEventKind::WriteEnable,
        ShadowEventKind::Stop,
        ShadowEventKind::StopLeaseLoss,
        ShadowEventKind::StopWatchdog,
        ShadowEventKind::StopFault,
        ShadowEventKind::Estop,
        ShadowEventKind::FaultClear,
        ShadowEventKind::DisableRequest,
        ShadowEventKind::WriteDisableRequested,
        ShadowEventKind::GraspStateUpdate,
    ] {
        let row = c.get(kind);
        assert!(
            row.comparisons >= 1,
            "expected >= 1 comparison for {:?}, got {row:?}",
            kind
        );
        assert_eq!(
            row.unexplained, 0,
            "expected 0 unexplained for {:?}, got {row:?}",
            kind
        );
        assert_eq!(
            row.status,
            armd::torque::shadow::EventKindCoverageStatus::Agrees,
            "expected Agrees status for {:?}, got {row:?}",
            kind
        );
    }
    for unchecked_kind in [
        ShadowEventKind::Release,
        ShadowEventKind::CausalSample,
        ShadowEventKind::WriteHold,
        ShadowEventKind::WriteMotion,
    ] {
        let row = c.get(unchecked_kind);
        assert!(
            row.events >= 1,
            "expected >= 1 event for unchecked {:?}, got {row:?}",
            unchecked_kind
        );
        assert_eq!(
            row.comparisons, 0,
            "unchecked {:?} must NOT receive comparison credit: {row:?}",
            unchecked_kind
        );
        assert_eq!(
            row.status,
            armd::torque::shadow::EventKindCoverageStatus::ObservedUnchecked,
            "unchecked {:?} must report ObservedUnchecked, never Agrees: {row:?}",
            unchecked_kind
        );
    }
    // Unexercised kinds must stay at 0 ("not_observed").
    assert_eq!(c.get(ShadowEventKind::Panic).comparisons, 0);
    assert_eq!(
        c.get(ShadowEventKind::Panic).status,
        armd::torque::shadow::EventKindCoverageStatus::NotObserved
    );
    assert_eq!(c.get(ShadowEventKind::SerialTimeout).comparisons, 0);
    assert_eq!(
        c.get(ShadowEventKind::SerialTimeout).status,
        armd::torque::shadow::EventKindCoverageStatus::NotObserved
    );
    if let Ok(path) = std::env::var("ARMD_DUMP_PR2_DIAG_JSON") {
        let payload = serde_json::json!({
            "boot_id": format!("{:016x}", armd::rt_core::broker::BootId::process().0),
            "boot": 102u64,
            "torque_shadow": &diag_on,
        });
        std::fs::write(path, serde_json::to_string_pretty(&payload).unwrap()).unwrap();
    }
}

#[test]
fn pr2_feetech_rs_fs_rt_staging_and_damiao_prebuild_scope() {
    use armd::driver::rt_contract::ReleaseIo;
    use armd::driver::{DisableKind, DisableProtectiveReason, FashionStarArmDriver, JointTarget};

    // --- A. Damiao Major #2: pre-build refusal on a single motor scopes to THAT motor only ---
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let cfg = build_dm_config(true);
        let mut drv = build_dm_driver(bus.clone(), &cfg);
        drv.set_shadow_enabled(true);
        // Configure zero-age TX budget on `write_joint_targets_bounded` so motor 0 enters
        // `send(TxKind::Target, ...)` and hits Step 1 (`DeadlinePassed`) strictly BEFORE `build(self)`!
        // Our Major #2 fix resolves motor 0 via `build_opt` instead of falling back to full mask `0x7f`.
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = drv.read_joint_states();
        let mut discard = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let _ = drv.drain_shadow_observations(&mut discard);
        drv.tx_ext_mut().unwrap().set_tx_budget(armd::driver::TxBudget {
            max_frames: 1,
            frame_max_age: Duration::ZERO,
            max_duration: Duration::from_secs(1),
        });
        let targets = vec![
            JointTarget {
                position: 0.0,
                velocity: Some(0.0),
                torque: Some(0.0),
                kp: None,
                kd: None,
            };
            7
        ];
        let _ = drv.write_joint_targets_bounded(&targets);
        let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
        let (n, dropped) = drv.drain_shadow_observations(&mut buf);
        assert_eq!(dropped, 0);
        let masks: Vec<ChannelMask> = buf[..n]
            .iter()
            .filter_map(|o| match o {
                Some(ShadowDriverObs::WriteResult {
                    kind: WriteKind::Motion,
                    target_mask,
                    ..
                }) => Some(*target_mask),
                _ => None,
            })
            .collect();
        assert_eq!(
            masks,
            vec![ChannelMask::bit(0)],
            "Damiao pre-build refusal must attribute strictly to motor 0, not full 0x7f mask"
        );
    }

    // --- B. Feetech RT WriteResult (Enable, Hold, DisableProtective), CausalSample & SerialTimeout ---
    {
        struct RtFeetechTransport {
            clock: Arc<MockClock>,
            tx_bytes: Arc<Mutex<Vec<Vec<u8>>>>,
            rx_queue: VecDeque<u8>,
            regs: [[u8; 128]; 2],
        }
        impl RtFeetechTransport {
            fn new(clock: Arc<MockClock>, tx_bytes: Arc<Mutex<Vec<Vec<u8>>>>) -> Self {
                let mut regs = [[0u8; 128]; 2];
                for r in &mut regs {
                    r[usize::from(armd::protocol::feetech::REG_PRESENT_POSITION_L)..][..2]
                        .copy_from_slice(&2048u16.to_le_bytes());
                    r[usize::from(armd::protocol::feetech::REG_PRESENT_VOLTAGE)] = 50;
                    r[usize::from(armd::protocol::feetech::REG_PRESENT_TEMPERATURE)] = 30;
                }
                Self {
                    clock,
                    tx_bytes,
                    rx_queue: VecDeque::new(),
                    regs,
                }
            }
            fn push_status(&mut self, id: u8, params: &[u8]) {
                let len = (params.len() + 2) as u8;
                let mut pkt = Vec::with_capacity(params.len() + 6);
                pkt.extend_from_slice(&[0xFF, 0xFF, id, len, 0x00]);
                pkt.extend_from_slice(params);
                let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                pkt.push(!sum);
                self.rx_queue.extend(pkt);
            }
            fn read_regs(&mut self, id: u8, reg: u8, count: u8) {
                let Some(axis) = (id as usize).checked_sub(1).filter(|&a| a < 2) else {
                    return;
                };
                let start = usize::from(reg);
                let end = (start + usize::from(count)).min(128);
                let data = self.regs[axis][start..end].to_vec();
                self.push_status(id, &data);
            }
            fn write_regs(&mut self, id: u8, reg: u8, data: &[u8]) {
                let Some(axis) = (id as usize).checked_sub(1).filter(|&a| a < 2) else {
                    return;
                };
                let start = usize::from(reg);
                let end = (start + data.len()).min(128);
                self.regs[axis][start..end].copy_from_slice(&data[..(end - start)]);
                let goal = usize::from(armd::protocol::feetech::REG_GOAL_POSITION_L);
                if start <= goal && end > goal + 1 {
                    self.regs[axis][usize::from(armd::protocol::feetech::REG_TORQUE_ENABLE)] = 1;
                    let pos = [self.regs[axis][goal], self.regs[axis][goal + 1]];
                    self.regs[axis]
                        [usize::from(armd::protocol::feetech::REG_PRESENT_POSITION_L)..][..2]
                        .copy_from_slice(&pos);
                }
            }
            fn handle_tx(&mut self, data: &[u8]) {
                self.tx_bytes.lock().unwrap().push(data.to_vec());
                if data.len() < 6 || data[0] != 0xFF || data[1] != 0xFF {
                    return;
                }
                let id = data[2];
                let op = data[4];
                let params = &data[5..data.len() - 1];
                match (op, params) {
                    (armd::protocol::feetech::INST_READ, [reg, count]) => {
                        self.read_regs(id, *reg, *count);
                    }
                    (armd::protocol::feetech::INST_SYNC_READ, [reg, count, ids @ ..]) => {
                        for &sid in ids {
                            self.read_regs(sid, *reg, *count);
                        }
                    }
                    (armd::protocol::feetech::INST_WRITE, [reg, vals @ ..]) => {
                        self.write_regs(id, *reg, vals);
                        if id != 0xFE {
                            self.push_status(id, &[]);
                        }
                    }
                    (armd::protocol::feetech::INST_SYNC_WRITE, [reg, width, payload @ ..]) => {
                        for entry in payload.chunks_exact(usize::from(*width) + 1) {
                            self.write_regs(entry[0], *reg, &entry[1..]);
                        }
                    }
                    _ => {}
                }
            }
        }
        impl Transport for RtFeetechTransport {
            fn write(&mut self, data: &[u8]) -> Result<usize, TransportError> {
                self.handle_tx(data);
                Ok(data.len())
            }
            fn write_all(&mut self, data: &[u8]) -> Result<(), TransportError> {
                self.handle_tx(data);
                Ok(())
            }
            fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
                if self.rx_queue.is_empty() {
                    return Err(TransportError::WouldBlock);
                }
                let n = buf.len().min(self.rx_queue.len());
                for b in buf.iter_mut().take(n) {
                    *b = self.rx_queue.pop_front().unwrap();
                }
                Ok(n)
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clock.clone() as Arc<dyn DriverClock>)
            }
            fn supports_bounded_io(&self) -> bool {
                true
            }
            fn write_bounded(
                &mut self,
                data: &[u8],
                _deadline: Instant,
            ) -> Result<(), armd::transport::BoundedIoError> {
                self.handle_tx(data);
                Ok(())
            }
            fn write_bounded_fenced(
                &mut self,
                data: &[u8],
                deadline: Instant,
                check: &mut dyn FnMut() -> bool,
            ) -> Result<(), armd::transport::BoundedIoError> {
                if !check() {
                    return Err(armd::transport::BoundedIoError::Fenced);
                }
                self.write_bounded(data, deadline)
            }
            fn read_bounded(
                &mut self,
                buf: &mut [u8],
                _deadline: Instant,
            ) -> Result<usize, armd::transport::BoundedIoError> {
                self.try_read_nonblocking(buf)
            }
            fn read_bounded_fenced(
                &mut self,
                buf: &mut [u8],
                deadline: Instant,
                check: &mut dyn FnMut() -> bool,
            ) -> Result<usize, armd::transport::BoundedIoError> {
                if !check() {
                    return Err(armd::transport::BoundedIoError::Fenced);
                }
                self.read_bounded(buf, deadline)
            }
            fn try_read_nonblocking(
                &mut self,
                buf: &mut [u8],
            ) -> Result<usize, armd::transport::BoundedIoError> {
                let n = buf.len().min(self.rx_queue.len());
                for b in buf.iter_mut().take(n) {
                    *b = self.rx_queue.pop_front().unwrap();
                }
                Ok(n)
            }
            fn clear_input_nonblocking(&mut self) -> Result<(), armd::transport::BoundedIoError> {
                self.rx_queue.clear();
                Ok(())
            }
            fn tx_outq_bytes(&self) -> Option<usize> {
                Some(0)
            }
        }

        let run_feetech_rt = |shadow: bool| -> (Vec<Vec<u8>>, Vec<ShadowDriverObs>) {
            let clock = Arc::new(MockClock::new());
            let tx_bytes = Arc::new(Mutex::new(Vec::new()));
            let mut drv = FeetechArmDriver::new(
                RtFeetechTransport::new(clock.clone(), tx_bytes.clone()),
                vec![1, 2],
            )
            .with_tx_echo(Some(false))
            .with_calibrated(true);
            drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
                Arc::new(std::sync::atomic::AtomicU64::new(0)),
                Arc::new(std::sync::atomic::AtomicU64::new(0)),
            ));
            drv.set_abort_flag(Arc::new(std::sync::atomic::AtomicBool::new(false)));
            drv.set_rt_mode(true);
            drv.set_shadow_enabled(shadow);
            // Seed valid pose replies via testing_apply_attributed_frame (RT PoseRead path -> CausalSample).
            let t0 = clock.now();
            for (idx, id) in [1u8, 2u8].into_iter().enumerate() {
                let mut params = [0u8; 10];
                params[0..2].copy_from_slice(&2048u16.to_le_bytes());
                let frame = armd::protocol::feetech::testing_line::RxFrame {
                    id,
                    error: 0,
                    params,
                    params_len: 2,
                    rx_at: t0,
                    req_started_at: Some(t0),
                    tx_class: Some(armd::protocol::feetech::testing_line::TxClass::PoseRead),
                    exchange_kind: Some(
                        armd::protocol::feetech::testing_line::ExchangeKind::PoseRead,
                    ),
                    request_register: Some(armd::protocol::feetech::REG_PRESENT_POSITION),
                    request_params_len: 2,
                    target_index: Some(idx as u8),
                    attributed: true,
                    late: false,
                    surplus: false,
                };
                drv.testing_apply_attributed_frame(&frame);
            }
            // Drive 50 Hz RT releases until Enable (`Preseed` -> `Verify` -> `Confirmed`) completes,
            // then Motion (`WriteResult(Motion)`), Hold (`WriteResult(Hold)`), and Protective Disable.
            let mut states = Vec::with_capacity(2);
            let targets = vec![
                JointTarget {
                    position: 0.0,
                    velocity: None,
                    torque: None,
                    kp: None,
                    kd: None,
                };
                2
            ];
            let mut enable_confirmed = false;
            let mut motion_sent = false;
            let mut hold_sent = false;
            for rel in 1..=30u64 {
                let io = ReleaseIo {
                    release_seq: rel,
                    tx_cutoff: clock.now() + Duration::from_millis(15),
                    rx_remaining: 64,
                    tx_remaining: 3,
                };
                drv.rt_ext_mut().unwrap().begin_release(io);
                let _ = drv
                    .rt_ext_mut()
                    .unwrap()
                    .read_executor_step2_feedback(&mut states, io.tx_cutoff)
                    .unwrap()
                    .unwrap();
                if rel == 2 {
                    let p = drv
                        .begin_torque_budgeted(true, 64)
                        .expect("feetech rt begin_torque_budgeted(true)");
                    assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
                } else if rel > 2 && !enable_confirmed {
                    let p = drv
                        .poll_torque_budgeted(io.tx_cutoff, 64)
                        .expect("feetech rt poll_torque_budgeted");
                    if let armd::driver::TorqueProgress::Done(outcome) = p {
                        assert_eq!(
                            outcome,
                            armd::driver::TorqueOutcome::Confirmed,
                            "Feetech RT Enable must confirm"
                        );
                        enable_confirmed = true;
                    }
                }
                if enable_confirmed && !motion_sent {
                    let out = drv
                        .write_joint_targets_bounded(&targets)
                        .expect("feetech rt write_joint_targets_bounded");
                    if out == armd::driver::TxBatchOutcome::Complete {
                        motion_sent = true;
                    }
                } else if motion_sent && !hold_sent {
                    let out = drv
                        .rt_ext_mut()
                        .unwrap()
                        .write_stop_hold(&targets)
                        .expect("feetech rt write_stop_hold");
                    if matches!(out, armd::driver::rt_contract::StopOutput::Sent { .. }) {
                        hold_sent = true;
                    }
                }
                drv.rt_ext_mut().unwrap().service_post_output().unwrap();
                let _ = drv.rt_ext_mut().unwrap().end_release();
                clock.advance(Duration::from_millis(20));
                if hold_sent {
                    break;
                }
            }
            assert!(enable_confirmed, "Feetech RT Enable must reach Confirmed");
            assert!(motion_sent, "Feetech RT Motion must reach Complete");
            assert!(hold_sent, "Feetech RT Hold must reach Sent");

            let io_dis = ReleaseIo {
                release_seq: 35,
                tx_cutoff: clock.now() + Duration::from_millis(15),
                rx_remaining: 64,
                tx_remaining: 3,
            };
            drv.rt_ext_mut().unwrap().begin_release(io_dis);
            let _ = drv.begin_disable_torque(DisableKind::DisableProtective {
                reason: DisableProtectiveReason::ProcessExit,
            });
            let _ = drv.rt_ext_mut().unwrap().end_release();

            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let (n, dropped) = drv.drain_shadow_observations(&mut buf);
            assert_eq!(dropped, 0);
            let obs: Vec<ShadowDriverObs> = buf[..n].iter().flatten().copied().collect();
            let tx = tx_bytes.lock().unwrap().clone();
            (tx, obs)
        };
        let (ftx_off, fobs_off) = run_feetech_rt(false);
        let (ftx_on, fobs_on) = run_feetech_rt(true);
        assert_eq!(ftx_on, ftx_off, "Feetech RT live serial bytes must be identical with shadow on/off");
        assert!(fobs_off.is_empty());
        assert!(
            fobs_on.iter().any(|o| matches!(o, ShadowDriverObs::CausalSample { .. })),
            "Feetech RT PoseRead must stage CausalSample: {fobs_on:?}"
        );
        let fkinds: Vec<WriteKind> = fobs_on
            .iter()
            .filter_map(|o| match o {
                ShadowDriverObs::WriteResult { kind, .. } => Some(*kind),
                _ => None,
            })
            .collect();
        for expected in [
            WriteKind::Enable,
            WriteKind::Motion,
            WriteKind::Hold,
            WriteKind::DisableProtective,
        ] {
            assert!(
                fkinds.contains(&expected),
                "Feetech RT must stage WriteResult({expected:?}), got {fkinds:?}"
            );
        }
    }

    // --- C. RobStride RT WriteResult (Enable, Motion, Hold, DisableRequested, DisableProtective) ---
    {
        #[derive(Clone)]
        struct RtRsCan {
            clock: Arc<MockClock>,
            tx: Arc<Mutex<Vec<CanFrame>>>,
        }
        impl CanTransport for RtRsCan {
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                self.tx.lock().unwrap().push(*frame);
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                Err(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clock.clone() as Arc<dyn DriverClock>)
            }
            fn rx_clock_sample(&self) -> Option<RxClockSample> {
                Some(RxClockSample {
                    rx_now: CanRxTime::Monotonic(self.clock.now()),
                    realtime_minus_monotonic_ns: Some(0),
                })
            }
            fn supports_nonblocking_rt(&self) -> bool {
                true
            }
            fn supports_bounded_flush(&self) -> bool {
                true
            }
            fn flush_is_noop(&self) -> bool {
                true
            }
        }

        let run_rs_rt = |shadow: bool| -> (Vec<CanFrame>, Vec<ShadowDriverObs>) {
            let clock = Arc::new(MockClock::new());
            let tx = Arc::new(Mutex::new(Vec::new()));
            let mut drv = RobStrideArmDriver::new(
                RtRsCan {
                    clock: clock.clone(),
                    tx: tx.clone(),
                },
                vec![1, 2],
            );
            drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
                Arc::new(std::sync::atomic::AtomicU64::new(0)),
                Arc::new(std::sync::atomic::AtomicU64::new(0)),
            ));
            drv.set_rt_mode(true);
            drv.set_shadow_enabled(shadow);
            let targets = vec![
                JointTarget {
                    position: 0.0,
                    velocity: Some(0.0),
                    torque: Some(0.0),
                    kp: None,
                    kd: None,
                };
                2
            ];
            let mut rel = 1u64;
            let open = |drv: &mut RobStrideArmDriver<RtRsCan>, rel: &mut u64| {
                let io = ReleaseIo {
                    release_seq: *rel,
                    tx_cutoff: clock.now() + Duration::from_millis(10),
                    rx_remaining: 64,
                    tx_remaining: 16,
                };
                *rel += 1;
                drv.rt_ext_mut().unwrap().begin_release(io);
            };
            open(&mut drv, &mut rel);
            let _ = drv.begin_torque_budgeted(true, 64);
            let _ = drv.rt_ext_mut().unwrap().end_release();
            clock.advance(Duration::from_millis(20));

            open(&mut drv, &mut rel);
            let _ = drv.write_joint_targets_bounded(&targets);
            let _ = drv.rt_ext_mut().unwrap().end_release();
            clock.advance(Duration::from_millis(20));

            open(&mut drv, &mut rel);
            let _ = drv.rt_ext_mut().unwrap().write_stop_hold(&targets);
            let _ = drv.rt_ext_mut().unwrap().end_release();
            clock.advance(Duration::from_millis(20));

            open(&mut drv, &mut rel);
            let _ = drv.begin_disable_torque(DisableKind::DisableProtective {
                reason: DisableProtectiveReason::ProcessExit,
            });
            let _ = drv.rt_ext_mut().unwrap().end_release();

            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let (n, dropped) = drv.drain_shadow_observations(&mut buf);
            assert_eq!(dropped, 0);
            let obs: Vec<ShadowDriverObs> = buf[..n].iter().flatten().copied().collect();
            let frames = tx.lock().unwrap().clone();
            (frames, obs)
        };

        let (frames_off, obs_off) = run_rs_rt(false);
        let (frames_on, obs_on) = run_rs_rt(true);
        assert_eq!(frames_on, frames_off, "RobStride RT live CAN frames must be identical with shadow on/off");
        assert!(obs_off.is_empty());
        let kinds: Vec<WriteKind> = obs_on
            .iter()
            .filter_map(|o| match o {
                ShadowDriverObs::WriteResult { kind, .. } => Some(*kind),
                _ => None,
            })
            .collect();
        for expected in [
            WriteKind::Enable,
            WriteKind::Motion,
            WriteKind::Hold,
            WriteKind::DisableProtective,
        ] {
            assert!(
                kinds.contains(&expected),
                "RobStride RT must stage WriteResult({expected:?}), got {kinds:?}"
            );
        }
    }

    // --- D. FashionStar RT WriteResult (Enable, Motion, Hold, DisableProtective) & CausalSample ---
    {
        struct RtFsTransport {
            clock: Arc<MockClock>,
            tx: Arc<Mutex<Vec<Vec<u8>>>>,
            rx: VecDeque<u8>,
        }
        impl RtFsTransport {
            fn read_once(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
                let n = out.len().min(self.rx.len());
                for b in out.iter_mut().take(n) {
                    *b = self.rx.pop_front().unwrap();
                }
                Ok(n)
            }
            fn submit(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
                self.tx.lock().unwrap().push(packet.to_vec());
                if packet.len() >= 5
                    && packet[2] == armd::protocol::fashionstar::CMD_QUERY_SERVO_ANGLE
                {
                    let id = packet[4];
                    let reply = armd::protocol::fashionstar::build_packet_with_header(
                        armd::protocol::fashionstar::FASHIONSTAR_RESPONSE_HEADER,
                        id,
                        armd::protocol::fashionstar::CMD_QUERY_SERVO_ANGLE,
                        &0i16.to_le_bytes(),
                    );
                    self.rx.extend(reply);
                }
                Ok(packet.len())
            }
            fn recover(&mut self) -> Result<bool, TransportError> {
                self.rx.clear();
                Ok(true)
            }
        }
        impl Transport for RtFsTransport {
            fn write(&mut self, data: &[u8]) -> Result<usize, TransportError> {
                self.tx.lock().unwrap().push(data.to_vec());
                Ok(data.len())
            }
            fn write_all(&mut self, data: &[u8]) -> Result<(), TransportError> {
                self.tx.lock().unwrap().push(data.to_vec());
                Ok(())
            }
            fn read(&mut self, _buf: &mut [u8]) -> Result<usize, TransportError> {
                Err(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clock.clone() as Arc<dyn DriverClock>)
            }
        }

        let run_fs_rt = |shadow: bool| -> (Vec<Vec<u8>>, Vec<ShadowDriverObs>) {
            let clock = Arc::new(MockClock::new());
            let tx = Arc::new(Mutex::new(Vec::new()));
            let mut drv = FashionStarArmDriver::new(
                RtFsTransport {
                    clock: clock.clone(),
                    tx: tx.clone(),
                    rx: VecDeque::new(),
                },
                vec![1, 2],
            )
            .with_bounded_serial_io(
                RtFsTransport::read_once,
                RtFsTransport::submit,
                RtFsTransport::recover,
            );
            drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
                Arc::new(std::sync::atomic::AtomicU64::new(0)),
                Arc::new(std::sync::atomic::AtomicU64::new(0)),
            ));
            drv.set_rt_mode(true);
            drv.set_shadow_enabled(shadow);
            let targets = vec![
                JointTarget {
                    position: 0.0,
                    velocity: Some(0.0),
                    torque: Some(0.0),
                    kp: None,
                    kd: None,
                };
                2
            ];
            let mut states = Vec::with_capacity(2);
            let mut rel = 1u64;
            let open = |drv: &mut FashionStarArmDriver<RtFsTransport>, rel: &mut u64| {
                let io = ReleaseIo {
                    release_seq: *rel,
                    tx_cutoff: clock.now() + Duration::from_millis(10),
                    rx_remaining: 16,
                    tx_remaining: 16,
                };
                *rel += 1;
                drv.rt_ext_mut().unwrap().begin_release(io);
                io.tx_cutoff
            };
            // Release 1-2: service_post_output issues CMD_QUERY_SERVO_ANGLE and reads reply -> CausalSample.
            for _ in 0..2 {
                let cutoff = open(&mut drv, &mut rel);
                let _ = drv
                    .rt_ext_mut()
                    .unwrap()
                    .read_executor_step2_feedback(&mut states, cutoff);
                let _ = drv.rt_ext_mut().unwrap().service_post_output();
                let _ = drv.rt_ext_mut().unwrap().end_release();
                clock.advance(Duration::from_millis(20));
            }
            let cutoff = open(&mut drv, &mut rel);
            let _ = drv
                .rt_ext_mut()
                .unwrap()
                .read_executor_step2_feedback(&mut states, cutoff);
            let _ = drv.begin_torque_budgeted(true, 16);
            let _ = drv.rt_ext_mut().unwrap().end_release();
            clock.advance(Duration::from_millis(20));

            let _ = open(&mut drv, &mut rel);
            let _ = drv.write_joint_targets_bounded(&targets);
            let _ = drv.rt_ext_mut().unwrap().end_release();
            clock.advance(Duration::from_millis(20));

            let _ = open(&mut drv, &mut rel);
            let _ = drv.rt_ext_mut().unwrap().write_stop_hold(&targets);
            let _ = drv.rt_ext_mut().unwrap().end_release();
            clock.advance(Duration::from_millis(20));

            let _ = open(&mut drv, &mut rel);
            let _ = drv.begin_disable_torque(DisableKind::DisableProtective {
                reason: DisableProtectiveReason::ProcessExit,
            });
            let _ = drv.rt_ext_mut().unwrap().end_release();

            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let (n, dropped) = drv.drain_shadow_observations(&mut buf);
            assert_eq!(dropped, 0);
            let obs: Vec<ShadowDriverObs> = buf[..n].iter().flatten().copied().collect();
            let bytes = tx.lock().unwrap().clone();
            (bytes, obs)
        };

        let (tx_off, obs_off) = run_fs_rt(false);
        let (tx_on, obs_on) = run_fs_rt(true);
        assert_eq!(tx_on, tx_off, "FashionStar RT live serial bytes must be identical with shadow on/off");
        assert!(obs_off.is_empty());
        assert!(
            obs_on.iter().any(|o| matches!(o, ShadowDriverObs::CausalSample { .. })),
            "FashionStar RT angle reply must stage CausalSample: {obs_on:?}"
        );
        let kinds: Vec<WriteKind> = obs_on
            .iter()
            .filter_map(|o| match o {
                ShadowDriverObs::WriteResult { kind, .. } => Some(*kind),
                _ => None,
            })
            .collect();
        for expected in [
            WriteKind::Enable,
            WriteKind::Motion,
            WriteKind::Hold,
            WriteKind::DisableProtective,
        ] {
            assert!(
                kinds.contains(&expected),
                "FashionStar RT must stage WriteResult({expected:?}), got {kinds:?}"
            );
        }
    }
}

#[tokio::test]
async fn pr2_http_diagnostics_and_shadow_blackbox_endpoint() {
    let dir = tempfile::tempdir().expect("tempdir");
    let cfg = build_dm_config(true);
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.torque_shadow_hub()
        .attach_blackbox_dir(dir.path(), 7, Instant::now())
        .expect("attach bb_shadow dir");
    {
        let mut inner = sup.inner().write().await;
        inner.authorized_stop();
        inner.test_latch_watchdog_fault();
        inner.test_flush_and_drain_torque_shadow();
    }
    // Emit shutdown summary line into bb_shadow.jsonl.
    sup.torque_shadow_hub()
        .stop_and_flush_bounded(Duration::from_secs(2));

    let diag_state = armd::diagnostics::DiagnosticsState {
        blackbox_dir: Some(dir.path().to_path_buf()),
        boot: 7,
    };
    let detector = armd::api::proxy::DetectorUpstream::from_env();
    let grasp = armd::grasp::GraspDeps::http(detector.clone(), None);
    let app = armd::api::create_router_full(
        sup.clone(),
        detector,
        grasp,
        diag_state,
        OperatorAuth::disabled(),
    );

    let resp = app
        .clone()
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::OK);
    let body = axum::body::to_bytes(resp.into_body(), 1024 * 1024)
        .await
        .unwrap();
    let v: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert!(
        v["boot_id"].as_str().is_some_and(|s| !s.is_empty()),
        "GET /api/v1/diagnostics must expose non-empty boot_id: {v}"
    );
    assert_eq!(v["boot"].as_u64(), Some(7));
    let by_kind = v["torque_shadow"]["comparisons_by_kind"]
        .as_object()
        .expect("comparisons_by_kind object");
    assert!(by_kind["stop"]["comparisons"].as_u64().unwrap() >= 1);
    assert_eq!(by_kind["stop"]["status"].as_str(), Some("agrees"));
    assert!(by_kind["stop_watchdog"]["comparisons"].as_u64().unwrap() >= 1);
    assert_eq!(by_kind["stop_watchdog"]["status"].as_str(), Some("agrees"));
    assert_eq!(by_kind["panic"]["comparisons"].as_u64().unwrap(), 0);
    assert_eq!(by_kind["panic"]["status"].as_str(), Some("not_observed"));

    let bb_resp = app
        .oneshot(
            Request::builder()
                .uri("/api/v1/diagnostics/shadow-blackbox")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(bb_resp.status(), StatusCode::OK);
    let bb_body = axum::body::to_bytes(bb_resp.into_body(), 1024 * 1024)
        .await
        .unwrap();
    let bb_v: serde_json::Value = serde_json::from_slice(&bb_body).unwrap();
    assert_eq!(bb_v["enabled"], true);
    let records = bb_v["records"].as_array().expect("records array");
    assert!(
        records.iter().any(|r| r["event"] == "summary" && r["comparisons_by_kind"].is_object()),
        "bb_shadow.jsonl must carry summary record with comparisons_by_kind: {records:?}"
    );
}
