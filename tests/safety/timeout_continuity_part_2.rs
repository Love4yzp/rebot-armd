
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
    sup.control_tick(0.02).await;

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

    // Background feedback feeder + production 50 Hz (20 ms) control ticker measuring skipped releases.
    let stop_flag = Arc::new(AtomicBool::new(false));
    let ticks = Arc::new(AtomicU64::new(0));
    let skipped_releases = Arc::new(AtomicU64::new(0));
    let max_release_gap_us = Arc::new(AtomicU64::new(0));
    let measure_window = Arc::new(AtomicBool::new(false));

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

    let tick_sup = sup.clone();
    let tick_stop = stop_flag.clone();
    let tick_cnt = ticks.clone();
    let tick_skip = skipped_releases.clone();
    let tick_gap = max_release_gap_us.clone();
    let tick_measure = measure_window.clone();
    let ticker_jh = tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_millis(20));
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Burst);
        let mut prev_at: Option<Instant> = None;
        while !tick_stop.load(Ordering::Relaxed) {
            interval.tick().await;
            let now = Instant::now();
            if tick_measure.load(Ordering::Acquire) {
                if let Some(prev) = prev_at {
                    let gap = now.saturating_duration_since(prev);
                    let gap_us = gap.as_micros().min(u128::from(u64::MAX)) as u64;
                    tick_gap.fetch_max(gap_us, Ordering::AcqRel);
                    // A 50 Hz release skipped means >= 2 periods (>= 38 ms) between consecutive releases.
                    if gap >= Duration::from_millis(38) {
                        tick_skip.fetch_add(1, Ordering::AcqRel);
                    }
                }
            }
            prev_at = Some(now);
            tick_sup.control_tick(0.02).await;
            tick_cnt.fetch_add(1, Ordering::Release);
        }
    });

    let (mut ws, gen) = common::controller(addr).await;
    // Let 50 Hz ticker warm up & establish K=3 causal rest-pose evidence.
    let t0 = ticks.load(Ordering::Acquire);
    while ticks.load(Ordering::Acquire) < t0 + 6 {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    let epoch = sup.get_observation().await.epoch_id;
    sup.inner().set_hold_history_enabled(true);
    measure_window.store(true, Ordering::Release);
    let ticks_before = ticks.load(Ordering::Acquire);
    let samples_before = sup.tick_samples().len();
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
    measure_window.store(false, Ordering::Release);
    let ticks_after = ticks.load(Ordering::Acquire);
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
    let max_write_hold = write_holds
        .iter()
        .map(|h| h.hold())
        .max()
        .unwrap_or(Duration::ZERO);
    let max_unpreempted_write_hold = write_holds
        .iter()
        .filter(|h| h.involuntary_csw == 0)
        .map(|h| h.hold())
        .max()
        .unwrap_or(Duration::ZERO);
    let max_write_cpu_hold = write_holds
        .iter()
        .filter_map(|h| h.cpu_hold)
        .max()
        .unwrap_or(Duration::ZERO);
    let preempted_writes = write_holds.iter().filter(|h| h.involuntary_csw > 0).count();
    let max_write_sleep_us = write_holds
        .iter()
        .filter_map(|h| h.io_timing.map(|io| io.sleep_us))
        .max()
        .unwrap_or(0);
    let samples = sup.tick_samples();
    let window_samples = &samples[samples_before.min(samples.len())..];
    let max_tick_wait_us = window_samples.iter().map(|s| s.wait_us).max().unwrap_or(0);
    let skipped = skipped_releases.load(Ordering::Acquire);
    let max_gap_us = max_release_gap_us.load(Ordering::Acquire);

    println!(
        "[MIT-TIMEOUT OFF-LOCK 6-axis] elapsed_ms={:.2} releases={} skipped_releases={} max_write_hold_us={} max_unpreempted_write_hold_us={} max_write_cpu_hold_us={} preempted_writes={} max_write_sleep_us={} max_tick_wait_us={} max_release_gap_us={}",
        elapsed.as_secs_f64() * 1e3,
        ticks_after - ticks_before,
        skipped,
        max_write_hold.as_micros(),
        max_unpreempted_write_hold.as_micros(),
        max_write_cpu_hold.as_micros(),
        preempted_writes,
        max_write_sleep_us,
        max_tick_wait_us,
        max_gap_us,
    );

    assert!(
        ticks_after >= ticks_before + 5,
        "50 Hz control loop must keep releasing during off-lock mit_timeout ({ticks_before} -> {ticks_after})"
    );
    assert!(
        !write_holds.is_empty(),
        "expected recorded SupervisorLock::write holds during mit_timeout"
    );
    // Bound EVERY SupervisorLock::write guard hold <= 2 ms without conflating host OS scheduler
    // preemption (`involuntary_csw > 0` under parallel CI load) with lock-held work or blocking:
    // - zero driver sleep under any write guard (`io_timing.sleep_us == 0`);
    // - on-CPU time (`CLOCK_THREAD_CPUTIME_ID`) <= 2 ms on EVERY write guard (catches busy-wait);
    // - wall-clock hold <= 2 ms on EVERY unpreempted write guard (catches blocking/sleeping).
    for h in &write_holds {
        assert_eq!(
            h.io_timing.map_or(0, |io| io.sleep_us),
            0,
            "SupervisorLock::write guard must never sleep during mit_timeout: {h:?}"
        );
        if let Some(cpu) = h.cpu_hold {
            assert!(
                cpu <= Duration::from_millis(2),
                "SupervisorLock::write guard on-CPU hold MUST stay <= 2 ms (got {cpu:?}, wall={:?}, hold={h:?})",
                h.hold(),
            );
        }
        if h.involuntary_csw == 0 {
            assert!(
                h.hold() <= Duration::from_millis(2),
                "unpreempted SupervisorLock::write guard hold MUST stay <= 2 ms (got {:?}, hold={h:?})",
                h.hold(),
            );
        }
    }
    assert_eq!(
        skipped, 0,
        "expected 0 skipped 50 Hz releases during mit_timeout (got {skipped}, max_gap_us={max_gap_us})"
    );

    // Verify C-F1 armed refusal still holds on Legacy WS.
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
    let _ = ticker_jh.await;
    server_jh.abort();
}
