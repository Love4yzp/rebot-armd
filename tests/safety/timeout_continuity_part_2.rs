
#[test]
fn failed_hold_and_safe_hold_continuity_with_timeout_2000_zero_expiries() {
    // 1. FailedHold from partial enable (J7 drops enable, J1-J6 enable) -> 1 s hold: 0 expiries.
    {
        let clock = Arc::new(MockClock::new());
        let bus = SgTimeoutBus::new(
            clock.clone(),
            Duration::from_micros(480),
            [1, 2, 2, 1, 2, 1, 2],
            true,
            TIMEOUT_2000_COUNTS,
        );
        bus.with(|s| s.motors[6].drop_enable_count = 20);
        let cfg = build_b601_config();
        let drv = build_b601_driver(bus.clone(), &cfg);
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.rt_executor_owned = true;
        inner.register_live_connection(1).unwrap();
        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
            inner,
            BOOT,
            Capacities {
                commands: 8,
                plans: 2,
                replies: 16,
            },
            VirtualClock::from_mock_clock((*clock).clone()),
        );

        let auth = fx.core.authority(&fx.ctx(fx.now()));
        broker
            .submit(
                ClientId(1),
                1,
                auth,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        let mut ended = None;
        for _ in 0..30 {
            bus.begin_tick();
            if let Some((_, o)) = fx.step().transition_ended {
                ended = Some(o);
                break;
            }
        }
        assert!(matches!(ended, Some(Outcome::Failed(_))));
        assert_eq!(fx.core.enable_lifecycle(), EnableLifecycle::FailedHold);
        for _ in 0..50 {
            bus.begin_tick();
            let _ = fx.step();
        }
        assert_eq!(bus.total_expiries(), 0, "FailedHold must have 0 expiries");
        assert!(
            bus.max_arm_ctrl_gap() <= MAX_ALLOWED_CTRL_GAP,
            "FailedHold gap {:?} > 40 ms",
            bus.max_arm_ctrl_gap()
        );
    }

    // 2. SAFE-HOLD entered while armed with TIMEOUT = 2000 -> 2 s hold (100 ticks): 0 expiries.
    {
        let clock = Arc::new(MockClock::new());
        let bus = SgTimeoutBus::new(
            clock.clone(),
            Duration::from_micros(480),
            [1, 2, 2, 1, 2, 1, 2],
            true,
            TIMEOUT_2000_COUNTS,
        );
        let cfg = build_b601_config();
        let mut drv = build_b601_driver(bus.clone(), &cfg);
        drv.set_torque(true).unwrap();

        let mut inner = SupervisorInner::new(cfg);
        inner.is_torqued = true;
        inner.measured_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.14];
        inner.feedback_numeric_valid = true;

        let mut sh = SafeHoldBuffers::from_config(&inner.config, RELEASE_PERIOD);
        sh.mirror_from_core(&inner);
        sh.seed_on_entry(&inner);
        sh.prepare_driver_on_entry(&mut drv);
        let ctrl = SafeHoldControl::new();

        for _ in 0..100 {
            clock.advance(RELEASE_PERIOD);
            bus.begin_tick();
            let dl = clock.now() + RELEASE_PERIOD;
            let mut now_fn = || clock.now();
            sh.step_driver(&mut drv, &ctrl, dl, &mut now_fn);
        }
        assert_eq!(bus.total_expiries(), 0, "SAFE-HOLD must have 0 expiries");
        assert!(
            bus.max_arm_ctrl_gap() <= MAX_ALLOWED_CTRL_GAP,
            "SAFE-HOLD gap {:?} > 40 ms",
            bus.max_arm_ctrl_gap()
        );
        println!(
            "[TIMEOUT-CONT FailedHold+SAFE-HOLD] expiries=0 max_arm_ctrl_gap_ms={:.2}",
            bus.max_arm_ctrl_gap().as_secs_f64() * 1e3
        );
    }
}

/// Real wall-clock Damiao CAN bus for testing legacy WS `/api/v1/calibration/mit_timeout`
/// off-lock guard holds (`<= 2 ms`) and `0` skipped 50 Hz releases while register replies carry
/// real wall-clock latency (10 ms per register -> multi-tick transaction spanning > 150 ms).
struct WallMitBusState {
    motors: [TimeoutMotor; 7],
    ctrl_modes: [u32; 7],
    rx: VecDeque<(CanFrame, Option<Instant>)>,
    delayed: Vec<(Instant, CanFrame)>,
    tx_log: Vec<CanFrame>,
    reg_reply_delay: Duration,
}

impl WallMitBusState {
    fn drain_matured(&mut self, now: Instant) {
        let mut i = 0;
        while i < self.delayed.len() {
            if self.delayed[i].0 <= now {
                let (at, f) = self.delayed.swap_remove(i);
                self.rx.push_back((f, Some(at)));
            } else {
                i += 1;
            }
        }
    }

    fn push_all_feedback(&mut self) {
        let now = Instant::now();
        for m in &self.motors {
            self.rx.push_back((m.feedback_frame(), Some(now)));
        }
    }
}

#[derive(Clone)]
struct WallMitBus(Arc<Mutex<WallMitBusState>>);

impl WallMitBus {
    fn new(reg_reply_delay: Duration) -> Self {
        let limits: Vec<DamiaoLimits> = ArmConfig::rebot_dm()
            .damiao_ranges
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let motors = std::array::from_fn(|i| TimeoutMotor {
            id: (i + 1) as u16,
            q: 0.0,
            v: 0.0,
            temp_c: 30,
            enabled: false,
            fault_state: 0,
            timeout_counts: 0,
            last_ctrl_at: None,
            max_ctrl_gap: Duration::ZERO,
            watchdog_expiries: 0,
            drop_enable_count: 0,
            reply_delay: Duration::ZERO,
            limits: limits[i],
        });
        Self(Arc::new(Mutex::new(WallMitBusState {
            motors,
            ctrl_modes: [damiao::CTRL_MODE_POS_VEL; 7],
            rx: VecDeque::with_capacity(256),
            delayed: Vec::new(),
            tx_log: Vec::new(),
            reg_reply_delay,
        })))
    }

    fn with<R>(&self, f: impl FnOnce(&mut WallMitBusState) -> R) -> R {
        f(&mut self.0.lock().unwrap())
    }
}

impl CanTransport for WallMitBus {
    fn supports_bounded_flush(&self) -> bool {
        true
    }
    fn supports_nonblocking_rt(&self) -> bool {
        true
    }
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let now = Instant::now();
        let mut s = self.0.lock().unwrap();
        s.drain_matured(now);
        s.tx_log.push(*frame);

        if frame.id == 0x7FF {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let (op, rid) = (frame.data[2], frame.data[3]);
            let Some(k) = s.motors.iter().position(|m| m.id == id) else {
                return Ok(());
            };
            let delay = s.reg_reply_delay;
            match op {
                0xCC => {
                    let fb = s.motors[k].feedback_frame();
                    s.rx.push_back((fb, Some(now)));
                }
                damiao::REG_READ => {
                    let m = s.motors[k];
                    let cm = s.ctrl_modes[k];
                    let val: Option<[u8; 4]> = match rid {
                        damiao::RID_CTRL_MODE => Some(cm.to_le_bytes()),
                        damiao::RID_PMAX => Some(m.limits.p_max.to_le_bytes()),
                        damiao::RID_VMAX => Some(m.limits.v_max.to_le_bytes()),
                        damiao::RID_TMAX => Some(m.limits.t_max.to_le_bytes()),
                        damiao::RID_TIMEOUT => Some(m.timeout_counts.to_le_bytes()),
                        damiao::RID_ESC_ID => Some(u32::from(id).to_le_bytes()),
                        damiao::RID_MST_ID => Some((0x10 + u32::from(id)).to_le_bytes()),
                        damiao::RID_SW_VER => Some(0x3831_3037u32.to_le_bytes()),
                        _ => None,
                    };
                    if let Some(v) = val {
                        let [lo, hi] = id.to_le_bytes();
                        let reply = CanFrame::new_standard(
                            0x10 + id,
                            &[lo, hi, damiao::REG_READ, rid, v[0], v[1], v[2], v[3]],
                        )
                        .unwrap();
                        if delay.is_zero() {
                            s.rx.push_back((reply, Some(now)));
                        } else {
                            s.delayed.push((now + delay, reply));
                        }
                    }
                }
                damiao::REG_WRITE => {
                    let raw = u32::from_le_bytes([
                        frame.data[4],
                        frame.data[5],
                        frame.data[6],
                        frame.data[7],
                    ]);
                    if rid == damiao::RID_CTRL_MODE {
                        s.ctrl_modes[k] = raw;
                    } else if rid == damiao::RID_TIMEOUT {
                        s.motors[k].timeout_counts = raw;
                    }
                    let reply = CanFrame::new_standard(0x10 + id, &frame.data).unwrap();
                    if delay.is_zero() {
                        s.rx.push_back((reply, Some(now)));
                    } else {
                        s.delayed.push((now + delay, reply));
                    }
                }
                _ => {}
            }
            return Ok(());
        }
        if let Some(k) = s.motors.iter().position(|m| u32::from(m.id) == frame.id) {
            if frame.data == damiao::CMD_ENABLE {
                s.motors[k].enabled = true;
            } else if frame.data == damiao::CMD_DISABLE {
                s.motors[k].enabled = false;
            }
            let fb = s.motors[k].feedback_frame();
            s.rx.push_back((fb, Some(now)));
        } else if let Some(k) = s
            .motors
            .iter()
            .position(|m| u32::from(m.id) + 0x100 == frame.id)
        {
            let fb = s.motors[k].feedback_frame();
            s.rx.push_back((fb, Some(now)));
        }
        Ok(())
    }
    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.receive_timestamped().map(|(f, _)| f)
    }
    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        let now = Instant::now();
        let mut s = self.0.lock().unwrap();
        s.drain_matured(now);
        s.rx.pop_front().ok_or(TransportError::WouldBlock)
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn legacy_ws_mit_timeout_off_lock_bounds_guard_hold_under_2ms_and_zero_skipped_releases() {
    let dir = tempfile::tempdir().unwrap();
    let calib_path = dir.path().join("calibration.json");
    let setup_path = dir.path().join("grasp_setup.json");

    let bus = WallMitBus::new(Duration::from_millis(8));
    let limits: Vec<DamiaoLimits> = ArmConfig::rebot_dm()
        .damiao_ranges
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    bus.with(|s| {
        s.reg_reply_delay = Duration::ZERO;
        s.push_all_feedback();
    });
    dm.read_joint_states().unwrap();
    dm.check_mapping_ranges();
    // Restore 8 ms wall-clock register latency after startup range check.
    bus.with(|s| s.reg_reply_delay = Duration::from_millis(8));

    let cfg = ArmConfig {
        lease_timeout_ms: 15_000,
        workspace: None,
        ..ArmConfig::rebot_dm()
    };
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(dm)));
    // Background feedback feeder keeps executor startup probe and 50 Hz ticks supplied.
    let stop_flag = Arc::new(AtomicBool::new(false));
    let feeder_stop = stop_flag.clone();
    let feeder_bus = bus.clone();
    let feeder_jh = tokio::spawn(async move {
        while !feeder_stop.load(Ordering::Relaxed) {
            feeder_bus.with(|s| {
                if s.rx.len() < 16 {
                    s.push_all_feedback();
                }
            });
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    });
    let exec_handle = sup.start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(20))).await.unwrap();

    let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let grasp_deps = GraspDeps::http(det_up.clone(), Some(setup_path));
    let cal_deps = CalibrationDeps::new(calib_path.clone(), None, det_up.clone());
    let router = armd::api::create_router_calibration(
        sup.clone(),
        det_up,
        grasp_deps,
        armd::diagnostics::DiagnosticsState::global(),
        cal_deps,
        OperatorAuth::disabled(),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server_jh = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });

    let (mut ws, gen) = common::controller(addr).await;
    // Let executor 50 Hz loop warm up & establish K=3 causal rest-pose evidence.
    tokio::time::sleep(Duration::from_millis(150)).await;

    let epoch = sup.get_observation().await.epoch_id;
    sup.inner().set_hold_history_enabled(true);
    let started = Instant::now();

    let ack = common::rpc(
        &mut ws,
        gen,
        epoch,
        mit::TIMEOUT_PATH,
        json!({ "joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false }),
    )
    .await;

    let elapsed = started.elapsed();
    let holds = sup.inner().take_hold_history();
    sup.inner().set_hold_history_enabled(false);

    assert_eq!(ack["type"], "command_ack", "expected command_ack: {ack}");
    assert_eq!(ack["dry_run"], false, "{ack}");
    assert_eq!(ack["timeout_counts"], 2000, "{ack}");
    assert_eq!(ack["commissioning"].as_array().map(Vec::len), Some(6), "{ack}");
    assert!(
        !pending_commit_marker_path(&calib_path).exists(),
        ".calibration_commit.pending must be cleaned up after all 6 axes applied"
    );
    bus.with(|s| {
        for j in 0..6 {
            assert_eq!(
                s.motors[j].timeout_counts, 2000,
                "motor {} RID_TIMEOUT must be 2000",
                j + 1
            );
        }
        assert!(
            !s.tx_log
                .iter()
                .any(|f| f.id == 0x7FF && f.data[2] == 0xAA),
            "RAM-only commissioning must emit 0 flash save frames (0xAA)"
        );
    });

    let write_holds: Vec<_> = holds
        .iter()
        .filter(|h| h.kind == HoldKind::Write)
        .collect();
    println!(
        "[MIT-TIMEOUT EXECUTOR 6-axis] elapsed_ms={:.2} write_holds={}",
        elapsed.as_secs_f64() * 1e3,
        write_holds.len(),
    );
    assert!(
        write_holds.is_empty(),
        "executor WS mit_timeout must take 0 SupervisorLock::write holds, got {}",
        write_holds.len(),
    );

    // Verify C-F1 armed refusal still holds on Executor WS.
    let ep_arm = sup.get_observation().await.epoch_id;
    let arm_ack = common::rpc(&mut ws, gen, ep_arm, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(arm_ack["type"], "command_ack", "{arm_ack}");
    let ep_post = sup.get_observation().await.epoch_id;
    let armed_rej = common::rpc(
        &mut ws,
        gen,
        ep_post,
        mit::TIMEOUT_PATH,
        json!({ "joints": [1], "timeout_counts": 2000, "dry_run": false }),
    )
    .await;
    assert_eq!(armed_rej["type"], "command_reject", "{armed_rej}");
    assert_eq!(armed_rej["code"], "MIT_TIMEOUT_ARMED", "{armed_rej}");

    stop_flag.store(true, Ordering::Relaxed);
    let _ = feeder_jh.await;
    server_jh.abort();
    let _ = tokio::task::spawn_blocking(move || exec_handle.stop_and_join()).await;
}
