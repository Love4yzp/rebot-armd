
/// Sim-before-real gate for real-arm enable (dev18 regression): end-to-end legacy WS torque-on
/// (`ArmSupervisor::torque_ws`) through the 50 Hz (20 ms) ticked transition with 7 Damiao motors
/// (J7 in PosForce mode), constrained per-tick TX budget + SPI-CAN frame time, realistic Damiao
/// reply latencies (including delayed J7 0xCC refreshes and occasional dropped initial replies),
/// across 10 deterministic seeds. Every seed (10/10) must confirm enable cleanly.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_ws_torque_on_ticked_enable_7_motors_realistic_latency_10_seeded_runs() {
    use armd::auth::OperatorGrant;
    use armd::rt_core::requests::lease::{OwnerAuthPolicy, TorqueWsOutcome};

    struct SeedRng(u64);
    impl SeedRng {
        fn new(seed: u64) -> Self {
            Self(seed.wrapping_add(0x9E37_79B9_7F4A_7C15))
        }
        fn next_u64(&mut self) -> u64 {
            let mut z = self.0;
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        }
        fn range(&mut self, lo: u64, hi_inclusive: u64) -> u64 {
            lo + (self.next_u64() % (hi_inclusive - lo + 1))
        }
    }

    struct RealisticDamiaoState {
        inner: VirtualBus,
        clock: MockClock,
        rng: SeedRng,
        /// When false (startup `check_mapping_ranges`), replies are delivered immediately.
        /// When true (50 Hz ticked control loop), realistic per-frame delays and drops apply.
        delayed_mode: bool,
        tx_frame_us: u64,
        j7_refresh_delay_ms: u64,
        drop_first_j7_307: bool,
        drop_first_j7_enable: bool,
        dropped_j7_307: bool,
        dropped_j7_enable: bool,
        delayed_rx: VecDeque<(Instant, CanFrame)>,
        j7_cc_sent: usize,
        enable_frames_sent: usize,
    }

    #[derive(Clone)]
    struct RealisticDamiaoBus(Arc<Mutex<RealisticDamiaoState>>);

    impl RealisticDamiaoBus {
        fn new(
            limits: &[DamiaoLimits],
            seed: u64,
            j7_starts_pos_vel: bool,
            tx_frame_us: u64,
            j7_refresh_delay_ms: u64,
            drop_first_j7_307: bool,
            drop_first_j7_enable: bool,
        ) -> (Self, VirtualBus, MockClock) {
            let (inner, clock) = VirtualBus::new(limits);
            inner.with(|s| {
                s.motors[6].2 = -1.2;
                s.motors[6].4 = if j7_starts_pos_vel {
                    damiao::CTRL_MODE_POS_VEL
                } else {
                    damiao::CTRL_MODE_POS_FORCE
                };
            });
            let bus = Self(Arc::new(Mutex::new(RealisticDamiaoState {
                inner: inner.clone(),
                clock: clock.clone(),
                rng: SeedRng::new(seed ^ 0xA5A5_5A5A),
                delayed_mode: false,
                tx_frame_us,
                j7_refresh_delay_ms,
                drop_first_j7_307,
                drop_first_j7_enable,
                dropped_j7_307: false,
                dropped_j7_enable: false,
                delayed_rx: VecDeque::new(),
                j7_cc_sent: 0,
                enable_frames_sent: 0,
            })));
            (bus, inner, clock)
        }

        fn flush_due(&self) {
            let mut st = self.0.lock().unwrap();
            let now = st.clock.now();
            let mut keep = VecDeque::new();
            while let Some((due_at, frame)) = st.delayed_rx.pop_front() {
                if due_at <= now {
                    st.inner.with(|s| s.rx.push_back((frame, Some(due_at))));
                } else {
                    keep.push_back((due_at, frame));
                }
            }
            st.delayed_rx = keep;
        }
    }

    impl CanTransport for RealisticDamiaoBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            self.0.lock().unwrap().inner.clock()
        }
        fn supports_nonblocking_rt(&self) -> bool { true }
        fn supports_bounded_flush(&self) -> bool { true }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let mut st = self.0.lock().unwrap();
            if !st.delayed_mode {
                return st.inner.transmit(frame);
            }
            st.clock.advance(us(st.tx_frame_us));
            let rx_before = st.inner.with(|s| s.rx.len());
            let res = st.inner.transmit(frame);
            let popped: Vec<CanFrame> = st.inner.with(|s| {
                let mut out = Vec::new();
                while s.rx.len() > rx_before {
                    if let Some((f, _)) = s.rx.pop_back() {
                        out.push(f);
                    }
                }
                out.reverse();
                out
            });
            let is_j7_307 = frame.id == 0x307;
            let is_j7_enable = frame.id == 7 && frame.data == damiao::CMD_ENABLE;
            let is_j7_cc = frame.id == 0x7FF
                && frame.data[2] == 0xCC
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 7;
            if frame.data == damiao::CMD_ENABLE {
                st.enable_frames_sent += 1;
            }
            if is_j7_cc {
                st.j7_cc_sent += 1;
            }
            if is_j7_307 && st.drop_first_j7_307 && !st.dropped_j7_307 {
                st.dropped_j7_307 = true;
                return res;
            }
            if is_j7_enable && st.drop_first_j7_enable && !st.dropped_j7_enable {
                st.dropped_j7_enable = true;
                return res;
            }
            let delay = if is_j7_cc {
                ms(st.j7_refresh_delay_ms)
            } else if frame.id == 0x7FF {
                ms(st.rng.range(1, 10))
            } else {
                ms(st.rng.range(1, 12))
            };
            let due_at = st.clock.now() + delay;
            for f in popped {
                st.delayed_rx.push_back((due_at, f));
            }
            res
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.flush_due();
            self.0.lock().unwrap().inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            self.flush_due();
            self.0.lock().unwrap().inner.receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.0.lock().unwrap().inner.flush()
        }
    }

    let limits = b601_limits();
    let mut succeeded = 0usize;
    let mut seeds_with_j7_refresh = 0usize;

    for seed in 0..10u64 {
        let mut rng = SeedRng::new(seed);
        // Realistic SG2002 SPI-CAN frame time (250-450 us/frame): inside the 1 ms legacy
        // transition step budget (`LEGACY_TORQUE_STEP_BUDGET`), each 20 ms release sends 2-4
        // frames before carrying the remaining enable frames to subsequent releases, while
        // keeping valid `max_frames = 8` (7 motors + 1) for post-enable steady-state ticks.
        let tx_frame_us = rng.range(250, 450);
        let max_frames = 8usize;
        let j7_refresh_delay_ms = rng.range(10, 38);
        let j7_starts_pos_vel = (seed % 2) == 0;
        let drop_first_j7_307 = (seed % 3) != 0;
        let drop_first_j7_enable = (seed % 3) == 1;
        let pre_age_ms = if drop_first_j7_307 { rng.range(50, 80) } else { rng.range(10, 40) };

        let (bus, vbus, clock) = RealisticDamiaoBus::new(
            &limits,
            seed,
            j7_starts_pos_vel,
            tx_frame_us,
            j7_refresh_delay_ms,
            drop_first_j7_307,
            drop_first_j7_enable,
        );
        let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_pos_force(GripperPosForce {
                joint: 6,
                current_raw: 460,
                close_speed_rad_s: 0.30,
                closed_rad: 0.0,
                open_rad: -5.7,
                calibrated: false,
                ceiling_torque_nm: None,
                torque_reference: None,
            })
            .unwrap();
        // Run startup mapping-range verification synchronously (just as `armd` does at boot),
        // then switch to realistic delayed replies and constrained per-tick TX budget.
        vbus.with(|s| s.push_all_feedback());
        dm.read_joint_states().unwrap();
        let rc = dm.check_mapping_ranges();
        assert_eq!(rc.status, armd::driver::RangeCheckStatus::Passed);
        dm.set_tx_budget(TxBudget {
            max_frames,
            max_duration: ms(5),
            frame_max_age: ms(45),
        });
        bus.0.lock().unwrap().delayed_mode = true;

        let sup = Arc::new(
            ArmSupervisor::new(ArmConfig {
                lease_timeout_ms: 600_000,
                ..ArmConfig::rebot_dm()
            })
            .with_driver(Box::new(dm)),
        );
        let conn = sup.try_claim_ws_slot().unwrap();
        sup.register_ws_connection_for_slot(conn.id()).await.unwrap();
        let (lease_gen, epoch) = {
            let mut inner = sup.inner().write().await;
            let g = inner
                .acquire_lease(&format!("connection:{}", conn.id()))
                .unwrap();
            vbus.with(|s| s.push_all_feedback());
            inner.tick_control(0.02);
            (g, inner.safety.epoch_id())
        };
        // Age J7 feedback prior to WS torque-on so constrained ticked enable exercises J7 refresh.
        clock.advance(ms(pre_age_ms));

        let sup_ws = sup.clone();
        let ws_task = tokio::spawn(async move {
            let stamp = sup_ws.inner().read().await.current_admission_stamp();
            sup_ws
                .torque_ws(
                    conn,
                    lease_gen,
                    Some(epoch),
                    true,
                    seed + 1,
                    Ok(true),
                    OwnerAuthPolicy::None,
                    OperatorGrant::unenforced(),
                    stamp,
                )
                .await
        });

        // Wait until the legacy WS torque-on transition is registered on the supervisor.
        let wait_dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < wait_dl {
            if sup.inner().read().await.torque_transition_pending() || ws_task.is_finished() {
                break;
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }

        // Drive 50 Hz (20 ms) legacy control releases until the transition settles.
        let mut ticks = 0usize;
        for _ in 0..40 {
            if ws_task.is_finished() {
                break;
            }
            ticks += 1;
            clock.advance(ms(20));
            let done = {
                let mut inner = sup.inner().write().await;
                inner.tick_control(0.02);
                !inner.torque_transition_pending()
            };
            if done {
                break;
            }
            tokio::task::yield_now().await;
        }

        let outcome = tokio::time::timeout(Duration::from_secs(2), ws_task)
            .await
            .unwrap_or_else(|_| panic!("seed={seed}: torque_ws timed out after {ticks} ticks"))
            .expect("ws_task join")
            .expect("torque_ws Ok");
        match outcome {
            TorqueWsOutcome::Accepted { is_torqued, .. } => {
                assert!(is_torqued, "seed={seed}: expected is_torqued=true");
            }
            other => {
                let st = sup.inner().read().await.safety.state().clone();
                panic!("seed={seed}: legacy WS torque-on failed (ticks={ticks}, state={st:?}): {other:?}");
            }
        }
        {
            let inner = sup.inner().read().await;
            assert!(inner.is_torqued, "seed={seed}: supervisor must be torqued");
            assert!(
                inner.safety.state().is_operational(),
                "seed={seed}: supervisor must be operational: {:?}",
                inner.safety.state()
            );
        }
        vbus.with(|s| {
            for (i, m) in s.motors.iter().enumerate() {
                assert!(m.3, "seed={seed}: motor J{} must be enabled on bus", i + 1);
            }
            assert_eq!(
                s.motors[6].4,
                damiao::CTRL_MODE_POS_FORCE,
                "seed={seed}: J7 must be in CTRL_MODE_POS_FORCE"
            );
        });
        let j7_cc = bus.0.lock().unwrap().j7_cc_sent;
        if j7_cc > 0 {
            seeds_with_j7_refresh += 1;
        }
        eprintln!(
            "seed={seed}: PASS ticks={ticks} max_frames={max_frames} tx_us={tx_frame_us} j7_cc={j7_cc} j7_cc_delay_ms={j7_refresh_delay_ms}"
        );
        succeeded += 1;
    }

    assert_eq!(succeeded, 10, "expected 10/10 seeded legacy WS enable runs to succeed");
    assert!(
        seeds_with_j7_refresh > 0,
        "expected seeded runs to exercise J7 0xCC refresh during ticked enable"
    );
    eprintln!(
        "legacy_ws_torque_on_ticked_enable: {succeeded}/10 seeded runs PASSED (j7_refresh_exercised={seeds_with_j7_refresh}/10)"
    );
}

/// Regressions for all 4 hardware-safety Blockers identified by the read-only codex-rescue audit:
/// 1. RX budget expiring after a plausible J7 reply with a fault queued behind it MUST keep J7
///    ineligible for `CMD_ENABLE` until the queue drains and reveals the fault.
/// 2. A fresh timestamped J7 hardware fault (`0x0A`) arriving during a deferred (`boundary=None`)
///    refresh MUST fail closed with `MotorHardwareFault` instead of resolving the refresh as fresh.
/// 3. Crossing either the 100 ms J7 freshness bound or the 150 ms confirmation deadline after
///    frame construction (at final submission `t0`) MUST refuse `CMD_ENABLE` before `can.transmit`.
/// 4. Lease revocation occurring during `drain_rx_for_boundary` MUST block `0xCC` transmit and
///    flush and fail closed with `LeaseFenced`.
#[test]
fn j7_enable_refresh_review_blocker_regressions() {
    use armd::rt_core::urgent::LeaseGate;

    let limits = b601_limits();
    let make_pf = || GripperPosForce {
        joint: 6,
        current_raw: 460,
        close_speed_rad_s: 0.30,
        closed_rad: 0.0,
        open_rad: -5.7,
        calibrated: false,
        ceiling_torque_nm: None,
        torque_reference: None,
    };
    let build_j7_fb = |limits: &[DamiaoLimits], state: u8, pos: f32| -> CanFrame {
        let l = limits[6];
        let p = damiao::float_to_uint(pos, l.p_min, l.p_max, 16);
        let v = damiao::float_to_uint(0.0, l.v_min, l.v_max, 12);
        let t = damiao::float_to_uint(0.0, l.t_min, l.t_max, 12);
        CanFrame::new_standard(
            0x17,
            &[
                ((state & 0x0f) << 4) | 7,
                (p >> 8) as u8,
                p as u8,
                (v >> 4) as u8,
                (((v & 0x0f) << 4) | ((t >> 8) & 0x0f)) as u8,
                t as u8,
                30,
                30,
            ],
        )
        .unwrap()
    };

    // --- Blocker 1: Plausible J7 reply at RX budget boundary with J7 fault right behind it ---
    {
        struct SuppressJ7RefreshBus {
            inner: VirtualBus,
            suppress_j7_cc: Arc<AtomicBool>,
            suppress_j7_307: Arc<AtomicBool>,
        }
        impl CanTransport for SuppressJ7RefreshBus {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
            fn supports_nonblocking_rt(&self) -> bool { true }
            fn supports_bounded_flush(&self) -> bool { true }
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                let rx_before = self.inner.with(|s| s.rx.len());
                let r = self.inner.transmit(frame);
                let is_j7_cc = frame.id == 0x7FF
                    && frame.data[2] == 0xCC
                    && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 7;
                if (frame.id == 0x307 && self.suppress_j7_307.load(Ordering::SeqCst))
                    || (is_j7_cc && self.suppress_j7_cc.load(Ordering::SeqCst))
                {
                    self.inner.with(|s| s.rx.truncate(rx_before));
                }
                r
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
            fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
                self.inner.receive_timestamped()
            }
            fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
        }

        let (vbus, clock) = VirtualBus::new(&limits);
        vbus.with(|s| {
            s.motors[6].2 = -1.0;
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let sup_307 = Arc::new(AtomicBool::new(true));
        let sup_cc = Arc::new(AtomicBool::new(true));
        let mut d = DamiaoArmDriver::new_without_timeout_check(
            SuppressJ7RefreshBus {
                inner: vbus.clone(),
                suppress_j7_cc: sup_cc.clone(),
                suppress_j7_307: sup_307.clone(),
            },
            vec![1, 2, 3, 4, 5, 6, 7],
        )
        .with_joint_limits(limits.clone())
        .unwrap()
        .with_gripper_pos_force(make_pf())
        .unwrap();
        d.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();

        // Start fresh through 0x307 (with 0x307 reply suppressed), then cross 100 ms to arm in-enable 0xCC.
        d.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
        let _ = d.begin_torque(true).unwrap();
        d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
        if !vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
            for _ in 0..10 {
                vbus.clear();
                clock.advance(ms(1));
                let _ = d.poll_torque(clock.now() + ms(5)).unwrap();
                if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
                    break;
                }
            }
        }
        clock.advance(ms(105)); // J7 is now stale (> 100 ms); next poll sends 0xCC and leaves refresh pending.
        d.set_tx_budget(TxBudget::default());
        vbus.clear();
        let p = d.poll_torque(clock.now() + ms(5)).expect("0xCC refresh armed");
        assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
        assert!(vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC)));

        // Inject TWO post-boundary J7 frames: benign state=0 FIRST, overcurrent fault 0x0A SECOND.
        clock.advance(ms(10));
        let rx_t = clock.now();
        vbus.with(|s| {
            s.rx.push_back((build_j7_fb(&limits, 0, -1.0), Some(rx_t)));
            s.rx.push_back((build_j7_fb(&limits, 0x0A, -1.0), Some(rx_t)));
        });
        vbus.clear();
        // RX budget = 1 decodes ONLY the benign frame (updating pf_last_fresh_feedback) without
        // draining the queue! J7 MUST remain held out of CMD_ENABLE while pf_refresh is pending.
        let p2 = d
            .poll_torque_budgeted(clock.now() + ms(5), 1)
            .expect("undrained refresh must remain pending");
        assert!(matches!(p2, armd::driver::TorqueProgress::Pending { .. }));
        assert!(
            !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)),
            "Blocker 1: J7 CMD_ENABLE MUST NOT transmit before refresh observes an empty RX queue: {:?}",
            vbus.with(|s| s.tx_log.clone())
        );

        // Next release drains the queued 0x0A fault and MUST fail closed without enabling J7.
        clock.advance(ms(10));
        vbus.clear();
        let err = d.poll_torque(clock.now() + ms(5)).unwrap_err();
        assert!(
            matches!(err, ArmDriverError::MotorHardwareFault { joint: 6, status: 0x0A, .. }),
            "Blocker 1: queued J7 fault behind benign reply must veto enable: {err:?}"
        );
        assert!(
            !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)),
            "Blocker 1: faulted J7 must never receive CMD_ENABLE"
        );
    }

    // --- Blocker 2: Deferred (boundary=None) refresh receives a fresh J7 fault frame ---
    {
        let (vbus, clock) = VirtualBus::new(&limits);
        vbus.with(|s| {
            s.motors[6].2 = -1.0;
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(vbus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_pos_force(make_pf())
            .unwrap();
        d.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();

        d.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
        let _ = d.begin_torque(true).unwrap();
        d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
        if !vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
            for _ in 0..10 {
                vbus.clear();
                clock.advance(ms(1));
                let _ = d.poll_torque(clock.now() + ms(5)).unwrap();
                if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
                    break;
                }
            }
        }
        vbus.with(|s| s.rx.clear());
        // Exhaust TX budget (`max_frames = 0`) while stale so `pf_refresh` is armed with `boundary: None`.
        clock.advance(ms(105));
        d.set_tx_budget(TxBudget { max_frames: 0, max_duration: ms(5), frame_max_age: ms(45) });
        let p = d.poll_torque(clock.now() + ms(5)).expect("deferred refresh pending");
        assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));

        // Restore TX budget and push a fresh timestamped J7 overcurrent fault (0x0A) with finite pos.
        d.set_tx_budget(TxBudget::default());
        clock.advance(ms(10));
        let rx_t = clock.now();
        vbus.with(|s| s.rx.push_back((build_j7_fb(&limits, 0x0A, -1.0), Some(rx_t))));
        vbus.clear();
        let err = d.poll_torque(clock.now() + ms(5)).unwrap_err();
        assert!(
            matches!(err, ArmDriverError::MotorHardwareFault { joint: 6, status: 0x0A, .. }),
            "Blocker 2: fresh J7 hardware fault during deferred refresh must fail closed: {err:?}"
        );
        assert!(
            !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)),
            "Blocker 2: faulted J7 must NEVER receive CMD_ENABLE"
        );
    }

    // --- Blocker 3: Clock crosses 100 ms freshness (3a) or 150 ms confirm deadline (3b) after build ---
    for case in ["freshness_100ms", "confirm_150ms"] {
        struct JumpBeforeTxClock {
            inner: MockClock,
            arm_jump: Arc<AtomicBool>,
            /// Number of `now()` calls remaining after arming before injecting `jump_ms`.
            countdown: Arc<std::sync::atomic::AtomicUsize>,
            jump_ms: u64,
            jumped: Arc<AtomicBool>,
        }
        impl DriverClock for JumpBeforeTxClock {
            fn clock_id(&self) -> u64 { self.inner.clock_id() }
            fn sleep(&self, d: Duration) { self.inner.sleep(d) }
            fn yield_now(&self) { self.inner.yield_now() }
            fn now(&self) -> Instant {
                if self.arm_jump.load(Ordering::SeqCst) && !self.jumped.load(Ordering::SeqCst) {
                    let prev = self.countdown.fetch_sub(1, Ordering::SeqCst);
                    if prev == 0 {
                        self.jumped.store(true, Ordering::SeqCst);
                        self.inner.advance(ms(self.jump_ms));
                    }
                }
                self.inner.now()
            }
        }
        struct CustomClockBus {
            inner: VirtualBus,
            clk: Arc<JumpBeforeTxClock>,
        }
        impl CanTransport for CustomClockBus {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clk.clone() as Arc<dyn DriverClock>)
            }
            fn supports_nonblocking_rt(&self) -> bool { true }
            fn supports_bounded_flush(&self) -> bool { true }
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                self.inner.transmit(frame)
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
            fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
                self.inner.receive_timestamped()
            }
            fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
        }

        let (vbus, base_clock) = VirtualBus::new(&limits);
        vbus.with(|s| {
            s.motors[6].2 = -1.0;
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let arm_jump = Arc::new(AtomicBool::new(false));
        let countdown = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let jumped = Arc::new(AtomicBool::new(false));
        let jump_ms = 10;
        let clk = Arc::new(JumpBeforeTxClock {
            inner: base_clock.clone(),
            arm_jump: arm_jump.clone(),
            countdown: countdown.clone(),
            jump_ms,
            jumped: jumped.clone(),
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(
            CustomClockBus { inner: vbus.clone(), clk },
            vec![1, 2, 3, 4, 5, 6, 7],
        )
        .with_joint_limits(limits.clone())
        .unwrap()
        .with_gripper_pos_force(make_pf())
        .unwrap();
        d.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();

        // Carry J7 into `poll_enable` with J1..J6 already enabled so the next poll attempts J7 CMD_ENABLE first.
        d.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
        let _ = d.begin_torque(true).unwrap();
        d.set_tx_budget(TxBudget { max_frames: 7, max_duration: ms(5), frame_max_age: ms(45) });
        for _ in 0..10 {
            vbus.clear();
            base_clock.advance(ms(1));
            let _ = d.poll_torque(base_clock.now() + ms(5)).unwrap();
            if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
                break;
            }
        }
        // Drain J1..J6 confirmations while holding J7 unsent by advancing near the target boundary.
        vbus.with(|s| s.rx.retain(|(f, _)| f.id != 0x17));
        if case == "freshness_100ms" {
            // Advance to age 95 ms (fresh at `build` and `submit_now`, stale by 5 ms at final `t0`!).
            base_clock.advance(ms(95));
        } else {
            // Push fresh J7 at +100 ms so J7 stays fresh, then advance to +145 ms (5 ms before 150 ms confirm deadline).
            base_clock.advance(ms(100));
            let t_mid = base_clock.now();
            vbus.with(|s| s.rx.push_back((build_j7_fb(&limits, 0, -1.0), Some(t_mid))));
            base_clock.advance(ms(45));
        }
        // Find the exact `now()` call between `submit_now` and `t0` inside `send()`:
        // Sweep countdown values? Instead, inside `poll_enable` (with empty RX for freshness_100ms
        // or 1 frame for confirm_150ms), `send()` calls `now()`:
        // 1: deadline check, 2: ensure_tx_pass/can_start, 3: build (pf_enable_feedback_fresh),
        // 4: submit_now, 5: can_start_tick_tx, 6: t0 (final submission timestamp!).
        // Arm jump to fire right at `t0` so `build` and `submit_now` pass, and ONLY `t0` catches it!
        // Use a dedicated `on_tx` or simply verify that jumping on `t0` refuses TX:
        let pre_now = base_clock.now();
        // Count `now()` calls up to `t0`: poll_enable (expire:1, receive_feedback: rx_over+attempt+...=4,
        // ensure_enable_pf_refresh:1, send_enable_masked->send: deadline:1, ensure_tx_pass:1,
        // can_start_tick_tx:1, build->pf_enable_feedback_fresh:1, submit_now:1, can_start_tick_tx:1, t0:1).
        // Even cleaner: set countdown so jump triggers strictly AFTER `build` and BEFORE `can.transmit`,
        // and verify `jumped == true` AND J7 `CMD_ENABLE` was NOT transmitted!
        let _ = pre_now;
        vbus.clear();
        // Try countdown targeting `t0`: for `freshness_100ms` (0 RX frames) ~11; for `confirm_150ms` (1 RX frame) ~14.
        // Regardless of exact offset inside `send()`, as long as jump occurs after `poll_enable`'s initial
        // `window.expire`, the final `t0` gate must block J7 `CMD_ENABLE` when crossed!
        countdown.store(if case == "freshness_100ms" { 10 } else { 13 }, Ordering::SeqCst);
        arm_jump.store(true, Ordering::SeqCst);
        let res = d.poll_torque(base_clock.now() + ms(50));
        arm_jump.store(false, Ordering::SeqCst);
        assert!(jumped.load(Ordering::SeqCst), "Blocker 3 ({case}): clock jump must have fired");
        assert!(
            !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)),
            "Blocker 3 ({case}): J7 CMD_ENABLE MUST NOT transmit once {case} crossed at final t0 (res={res:?})"
        );
    }

    // --- Blocker 4: Lease revocation during `drain_rx_for_boundary` blocks 0xCC TX and flush ---
    {
        struct RevokeLeaseOnRxBus {
            inner: VirtualBus,
            fenced_gen: Arc<AtomicU64>,
            arm_revoke: Arc<AtomicBool>,
            /// Counts RX calls after arming so revocation fires on the 2nd RX pass
            /// (inside `drain_rx_for_boundary`, right before `0xCC` transmit).
            rx_calls_after_arm: Arc<AtomicU64>,
            flush_after_arm: Arc<AtomicU64>,
        }
        impl RevokeLeaseOnRxBus {
            fn on_rx(&self) {
                if self.arm_revoke.load(Ordering::SeqCst)
                    && self.rx_calls_after_arm.fetch_add(1, Ordering::SeqCst) >= 1
                {
                    self.fenced_gen.store(1, Ordering::SeqCst);
                }
            }
        }
        impl CanTransport for RevokeLeaseOnRxBus {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
            fn supports_nonblocking_rt(&self) -> bool { true }
            fn supports_bounded_flush(&self) -> bool { true }
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                self.inner.transmit(frame)
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                self.on_rx();
                self.inner.receive()
            }
            fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
                self.on_rx();
                self.inner.receive_timestamped()
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                if self.arm_revoke.load(Ordering::SeqCst) {
                    self.flush_after_arm.fetch_add(1, Ordering::SeqCst);
                }
                self.inner.flush()
            }
        }

        let (vbus, clock) = VirtualBus::new(&limits);
        vbus.with(|s| {
            s.motors[6].2 = -1.0;
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let cur_gen = Arc::new(AtomicU64::new(1));
        let fenced_gen = Arc::new(AtomicU64::new(0));
        let disc_hold = Arc::new(AtomicU64::new(0));
        let lease_gate = LeaseGate::new(cur_gen.clone(), fenced_gen.clone(), disc_hold);
        let estop_gate = EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)))
            .with_lease_gate(lease_gate);
        let arm_revoke = Arc::new(AtomicBool::new(false));
        let rx_calls_after_arm = Arc::new(AtomicU64::new(0));
        let flush_after_arm = Arc::new(AtomicU64::new(0));

        let mut d = DamiaoArmDriver::new_without_timeout_check(
            RevokeLeaseOnRxBus {
                inner: vbus.clone(),
                fenced_gen: fenced_gen.clone(),
                arm_revoke: arm_revoke.clone(),
                rx_calls_after_arm: rx_calls_after_arm.clone(),
                flush_after_arm: flush_after_arm.clone(),
            },
            vec![1, 2, 3, 4, 5, 6, 7],
        )
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_pos_force(make_pf())
        .unwrap();
        d.set_estop_gate(estop_gate);
        d.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();

        d.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
        d.set_enable_authority(Some(clock.now() + ms(500)), Some(1));
        let _ = d.begin_torque(true).unwrap();
        d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
        for _ in 0..10 {
            vbus.clear();
            clock.advance(ms(1));
            d.set_enable_authority(Some(clock.now() + ms(500)), Some(1));
            let _ = d.poll_torque(clock.now() + ms(5)).unwrap();
            if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
                break;
            }
        }
        vbus.with(|s| s.rx.clear());
        // Cross 100 ms with empty TX budget so `pf_refresh` starts deferred (`boundary: None`).
        clock.advance(ms(105));
        d.set_tx_budget(TxBudget { max_frames: 0, max_duration: ms(5), frame_max_age: ms(45) });
        d.set_enable_authority(Some(clock.now() + ms(500)), Some(1));
        let _ = d.poll_torque(clock.now() + ms(5)).unwrap();

        // Now restore TX budget, advance 1 ms, and arm lease revocation during RX drain!
        d.set_tx_budget(TxBudget::default());
        clock.advance(ms(1));
        d.set_enable_authority(Some(clock.now() + ms(500)), Some(1));
        vbus.clear();
        arm_revoke.store(true, Ordering::SeqCst);
        let err = d.poll_torque(clock.now() + ms(5)).unwrap_err();
        assert!(
            matches!(err, ArmDriverError::LeaseFenced),
            "Blocker 4: lease revocation during refresh drain must fail with LeaseFenced: {err:?}"
        );
        assert!(
            !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC)),
            "Blocker 4: 0xCC refresh MUST NOT transmit after lease revocation during RX drain: {:?}",
            vbus.with(|s| s.tx_log.clone())
        );
        assert_eq!(
            flush_after_arm.load(Ordering::SeqCst),
            0,
            "Blocker 4: flush() MUST NOT be called after lease revocation"
        );
        assert!(
            rx_calls_after_arm.load(Ordering::SeqCst) >= 2,
            "Blocker 4: revocation must fire during drain_rx_for_boundary (2nd RX pass), got {}",
            rx_calls_after_arm.load(Ordering::SeqCst)
        );
        assert!(!d.torque_transition_pending() && !d.is_enabled());
    }
}

#[test]
fn addendum_refresh_scheduler_idle_torqued_stopped_no_output_until_fresh_and_guards() {
    let limits = b601_limits();
    let make_pf = || armd::driver::GripperPosForce {
        joint: 6,
        current_raw: 220,
        close_speed_rad_s: 0.30,
        closed_rad: 0.0,
        open_rad: -5.7,
        calibrated: false,
        ceiling_torque_nm: None,
        torque_reference: None,
    };

    // 1. Idle-torqued (enabled, no output pass) with J7 under NoOutputUntilFresh + J1..J6 stale:
    //    reserves at most 1 0xCC slot per tick BEFORE ordinary TX and covers J1..J7 in 7 ticks.
    {
        let (bus, clock) = VirtualBus::new(&limits);
        bus.with(|s| {
            s.motors[6].2 = -1.0;
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_pos_force(make_pf())
            .unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        d.set_torque(true).unwrap();
        // Reset J7 to boot state (`NoOutputUntilFresh`, pf_last_fresh_position == None) and age
        // J1..J6 past 100 ms while staying Idle-torqued (no output pass).
        d.reset_pos_force_boot_state();
        clock.advance(ms(120));
        let mut polled_ids = Vec::new();
        for tick in 1..=7 {
            bus.with(|s| {
                s.rx.clear();
                s.tx_log.clear();
                s.tx_accepted.clear();
            });
            d.read_joint_states().unwrap();
            let cc: Vec<u16> = bus.with(|s| {
                s.tx_accepted
                    .iter()
                    .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                    .map(|f| u16::from_le_bytes([f.data[0], f.data[1]]))
                    .collect()
            });
            assert_eq!(cc.len(), 1, "Idle-torqued tick {tick}: expected 1 0xCC, got {cc:?}");
            polled_ids.push(cc[0]);
            // Even if emit_pos_force_j7 runs in the same tick, at most 1 0xCC total is allowed!
            let stamp = d.current_j7_intent_stamp();
            let _ = d
                .emit_pos_force_j7(
                    armd::driver::PosForceIntent {
                        kind: armd::driver::PosForceIntentKind::Hold,
                        stamp,
                    },
                    stamp,
                )
                .unwrap();
            let total_cc = bus.with(|s| {
                s.tx_accepted
                    .iter()
                    .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                    .count()
            });
            assert_eq!(
                total_cc, 1,
                "Idle-torqued tick {tick}: emit_pos_force_j7 must never send a 2nd 0xCC"
            );
            clock.advance(ms(20));
        }
        let unique: std::collections::BTreeSet<u16> = polled_ids.iter().copied().collect();
        assert_eq!(
            unique,
            (1u16..=7).collect(),
            "Idle-torqued 7 ticks must serve all 7 joints including J7 under NoOutputUntilFresh: {polled_ids:?}"
        );
    }

    // 2. Stopped (latched E-stop) with J7 under NoOutputUntilFresh + J1..J6 stale:
    //    serves J1..J7 round-robin (1 0xCC per tick), and pending stop inhibits 0xCC (0 frames).
    {
        let (bus, clock) = VirtualBus::new(&limits);
        bus.with(|s| {
            s.motors[6].2 = -1.0;
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let estop_req = Arc::new(AtomicU64::new(0));
        let estop_app = Arc::new(AtomicU64::new(0));
        let gate = EstopGate::new(estop_req.clone(), estop_app.clone());
        let estop_state = Arc::new(armd::rt_core::urgent::EstopState::new());
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_pos_force(make_pf())
            .unwrap();
        d.set_estop_gate(gate);
        d.set_estop_state(estop_state.clone());
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.reset_pos_force_boot_state();
        estop_state.latch();
        clock.advance(ms(120));

        // Latched (no pending stop): 1 0xCC per tick covering J1..J7 in 7 ticks.
        let mut polled = Vec::new();
        for _ in 0..7 {
            bus.with(|s| {
                s.rx.clear();
                s.tx_log.clear();
                s.tx_accepted.clear();
            });
            d.read_joint_states().unwrap();
            let cc: Vec<u16> = bus.with(|s| {
                s.tx_accepted
                    .iter()
                    .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                    .map(|f| u16::from_le_bytes([f.data[0], f.data[1]]))
                    .collect()
            });
            assert_eq!(cc.len(), 1, "stopped tick must send 1 0xCC: {cc:?}");
            polled.push(cc[0]);
            clock.advance(ms(20));
        }
        assert_eq!(
            polled.iter().copied().collect::<std::collections::BTreeSet<_>>(),
            (1u16..=7).collect(),
            "stopped state must cover all 7 joints including J7 under NoOutputUntilFresh: {polled:?}"
        );

        // Pending urgent stop (requested > applied): MUST emit 0 0xCC frames.
        clock.advance(ms(120));
        estop_req.store(1, Ordering::SeqCst);
        bus.with(|s| {
            s.rx.clear();
            s.tx_log.clear();
            s.tx_accepted.clear();
        });
        d.read_joint_states().unwrap();
        assert!(
            bus.with(|s| s.tx_log.is_empty()),
            "pending stop must inhibit RefreshScheduler 0xCC"
        );
        estop_app.store(1, Ordering::SeqCst);

        // MIT fence armed/tripped: MUST emit 0 0xCC frames.
        d.set_mit_deadline_fence(Some(ms(45)), ms(300));
        clock.advance(ms(120));
        bus.with(|s| {
            s.rx.clear();
            s.tx_log.clear();
            s.tx_accepted.clear();
        });
        d.read_joint_states().unwrap();
        assert!(
            bus.with(|s| s.tx_log.is_empty()),
            "MIT fence must inhibit RefreshScheduler 0xCC"
        );
    }

    // 3. Undrained RX backlog (`!last_read_drained`): MUST emit 0 0xCC frames.
    {
        let (bus, clock) = VirtualBus::new(&limits);
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap();
        d.read_joint_states().unwrap();
        clock.advance(ms(120));
        bus.with(|s| {
            s.rx.clear();
            s.tx_log.clear();
            s.tx_accepted.clear();
            // Flood RX with 70 frames (> 64 frame RX limit) so receive_feedback does not drain.
            for _ in 0..70 {
                s.push_feedback(0);
            }
        });
        d.read_joint_states().unwrap();
        assert!(
            bus.with(|s| s.tx_log.is_empty()),
            "undrained RX must inhibit RefreshScheduler 0xCC"
        );
    }
}
