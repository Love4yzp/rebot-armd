
// ============================================================================
// 26. R3 Blocker 1: Sequential 2-round causal confirmation of post-recovery
//     disable (both executor and legacy owners)
// ============================================================================

#[test]
fn mit_expiry_recovery_sequential_two_round_confirmation_rejects_in_window_stale_replies() {
    use armd::transport::{CanRxTime, CanTransport, DriverClock, RxClockSample, TransportError};

    let cfg = mit_config_j4();
    let rest = rest_pose_of(&cfg);
    let limits = b601_limits();

    #[derive(Clone)]
    struct DelayedWireBus {
        inner: FakeBus,
        pending_wire: Arc<Mutex<VecDeque<CanFrame>>>,
        hold_wire: Arc<AtomicBool>,
    }

    impl CanTransport for DelayedWireBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            self.inner.clock()
        }
        fn rx_clock_now(&self) -> Option<CanRxTime> {
            self.inner.rx_clock_now()
        }
        fn rx_clock_sample(&self) -> Option<RxClockSample> {
            self.inner.rx_clock_sample()
        }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            if self.hold_wire.load(Ordering::Acquire) {
                self.pending_wire.lock().unwrap().push_back(*frame);
                Ok(())
            } else {
                self.inner.transmit(frame)
            }
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            self.inner.receive_timestamped()
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.inner.receive_with_rx_time()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn supports_bounded_flush(&self) -> bool {
            self.inner.supports_bounded_flush()
        }
        fn supports_nonblocking_rt(&self) -> bool {
            self.inner.supports_nonblocking_rt()
        }
        fn flush_is_noop(&self) -> bool {
            true
        }
    }

    // (a) Executor (`mit_expiry_recover_budgeted`): inject an old RID_CTRL_MODE reply inside the
    //     new barrier window AND an old state==0 status frame inside the new Round 1 0xCC window
    //     while CMD_DISABLE + barrier + 0xCC stay queued in `pending_wire` -> MUST NOT confirm!
    {
        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let pending_wire = Arc::new(Mutex::new(VecDeque::new()));
        let hold_wire = Arc::new(AtomicBool::new(false));
        let bus = DelayedWireBus {
            inner: inner.clone(),
            pending_wire: Arc::clone(&pending_wire),
            hold_wire: Arc::clone(&hold_wire),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        let started_at = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }

        // Hold all TX in `pending_wire` (SocketCAN queued TX with no-op flush).
        hold_wire.store(true, Ordering::Release);
        clock.advance(Duration::from_millis(25));
        drv.begin_control_release(4);
        inner.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
        let dl4 = clock.now() + Duration::from_millis(500);
        let mut gate = || Ok(());
        drv.set_tx_release_deadline(Some(dl4));
        let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(!r4, "must not confirm while ClearFault + CMD_DISABLE + barrier stay queued");

        // Inject OLD RID_CTRL_MODE replies whose arrival timestamp falls INSIDE the new barrier window!
        clock.advance(Duration::from_millis(2));
        let in_win_reg_ts = clock.now();
        inner.with(|s| {
            let reg_reps: Vec<CanFrame> = s
                .motors
                .iter()
                .map(|m| {
                    let [lo, hi] = m.id.to_le_bytes();
                    let val = m.ctrl_mode().to_le_bytes();
                    CanFrame::new_standard(
                        m.reply_id,
                        &[lo, hi, damiao::REG_READ, damiao::RID_CTRL_MODE, val[0], val[1], val[2], val[3]],
                    )
                    .unwrap()
                })
                .collect();
            for rep in reg_reps {
                s.push_rx_at(rep, Some(in_win_reg_ts));
            }
        });
        drv.begin_control_release(5);
        drv.read_joint_states().unwrap();
        let dl5 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl5));
        let r5 = drv.mit_expiry_recover_budgeted(dl5, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(!r5, "old in-window RID_CTRL_MODE reply alone must not confirm");
        let cc_after_r5 = pending_wire
            .lock()
            .unwrap()
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .count();
        assert_eq!(cc_after_r5, 7, "Round 1 must queue 7 0xCC probes");

        // Inject OLD state==0 status frames whose arrival timestamp falls INSIDE the new Round 1 0xCC window
        // while CMD_DISABLE + barrier + Round 1 0xCC are STILL queued in `pending_wire`!
        clock.advance(Duration::from_millis(2));
        let in_win_status_ts = clock.now();
        inner.with(|s| {
            let mut frames = Vec::with_capacity(s.motors.len());
            for m in s.motors.iter_mut() {
                let prev_en = m.enabled;
                let prev_ovr = m.state_override;
                m.enabled = false;
                m.state_override = None;
                frames.push(m.feedback_frame());
                m.enabled = prev_en;
                m.state_override = prev_ovr;
            }
            for fb in frames {
                s.push_rx_at(fb, Some(in_win_status_ts));
            }
        });
        drv.begin_control_release(6);
        drv.read_joint_states().unwrap();
        let dl6 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl6));
        let r6 = drv.mit_expiry_recover_budgeted(dl6, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r6,
            "old in-window RID_CTRL_MODE reply + old in-window state==0 status MUST NOT confirm while TX stays queued"
        );
        // R2 Major 4: When `clock.now() == p1_ack_at`, Round 2 MUST defer until strictly later
        // (`p2_tx_at > p1_ack_at`) rather than submitting at an equal timestamp!
        let cc_after_r6_equal_ts = pending_wire
            .lock()
            .unwrap()
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .count();
        assert_eq!(
            cc_after_r6_equal_ts, 7,
            "Round 2 MUST defer when clock.now() == p1_ack_at (no equal-timestamp Round 2 submission)"
        );
        // Advance clock strictly past `p1_ack_at` so Round 2 submits 7 fresh 0xCC probes.
        clock.advance(Duration::from_micros(50));
        drv.begin_control_release(60);
        drv.read_joint_states().unwrap();
        let dl60 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl60));
        let r60 = drv.mit_expiry_recover_budgeted(dl60, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(!r60, "Round 2 submission without Round 2 replies must not confirm");
        let cc_after_r6 = pending_wire
            .lock()
            .unwrap()
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .count();
        assert_eq!(
            cc_after_r6, 14,
            "Round 2 must queue 7 fresh 0xCC probes strictly after Round 1 reply timestamp"
        );
        assert!(
            inner.with(|s| s.motors.iter().enumerate().all(|(i, m)| i == 3 || m.enabled)),
            "motors must still be enabled on wire while TX stays queued"
        );

        // Retry after Round 2 timeout resets back to Round 1 so a delayed reply from the timed-out
        // Round 2 probe landing inside the retry window can at most credit new Round 1 and NEVER
        // complete confirmation by itself!
        clock.advance(Duration::from_millis(55));
        drv.begin_control_release(7);
        drv.read_joint_states().unwrap();
        let dl7 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl7));
        let r7 = drv.mit_expiry_recover_budgeted(dl7, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(!r7, "Round 2 retry without fresh replies must NOT reuse Round 1 reply identity");
        let cc_after_r7 = pending_wire
            .lock()
            .unwrap()
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .count();
        assert_eq!(cc_after_r7, 21, "Retry must submit 7 fresh 0xCC probes");

        // Inject a delayed reply from the timed-out probe inside the retry window (strictly > tx_at),
        // then advance 50 us so `clock.now() > delayed_retry_ts` for the fresh Round 2 submission.
        clock.advance(Duration::from_millis(2));
        let delayed_retry_ts = clock.now();
        inner.with(|s| {
            let mut frames = Vec::with_capacity(s.motors.len());
            for m in s.motors.iter_mut() {
                let prev_en = m.enabled;
                let prev_ovr = m.state_override;
                m.enabled = false;
                m.state_override = None;
                frames.push(m.feedback_frame());
                m.enabled = prev_en;
                m.state_override = prev_ovr;
            }
            for fb in frames {
                s.push_rx_at(fb, Some(delayed_retry_ts));
            }
        });
        clock.advance(Duration::from_micros(50));
        drv.begin_control_release(8);
        drv.read_joint_states().unwrap();
        let dl8_retry = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl8_retry));
        let r8_retry = drv.mit_expiry_recover_budgeted(dl8_retry, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r8_retry,
            "delayed reply from timed-out Round 2 probe landing in retry window MUST NOT confirm"
        );
        let cc_after_r8 = pending_wire
            .lock()
            .unwrap()
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .count();
        assert_eq!(cc_after_r8, 28, "Retry must still require a fresh second round (7 more 0xCC)");

        // Phase expiry fails closed (DisableRequestExpired), never reports success.
        clock.advance(Duration::from_millis(1000));
        drv.begin_control_release(9);
        drv.read_joint_states().unwrap();
        let dl9 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl9));
        let r9 = drv.mit_expiry_recover_budgeted(dl9, started_at, &mut gate);
        drv.set_tx_release_deadline(None);
        assert!(
            matches!(r9, Err(ArmDriverError::DisableRequestExpired)),
            "unconfirmed recovery past phase window must fail closed with DisableRequestExpired, got {r9:?}"
        );
    }

    // (b) Legacy (`mit_expiry_recover_with_gate`): same in-window stale RID_CTRL_MODE + stale
    //     state==0 status attack while TX frames stay queued -> MUST fail closed (Err), never Ok!
    {
        #[derive(Clone)]
        struct LegacyInWindowAttackBus {
            inner: FakeBus,
            pending_wire: Arc<Mutex<VecDeque<CanFrame>>>,
            injected_reg: Arc<AtomicBool>,
            injected_status: Arc<AtomicBool>,
        }

        impl CanTransport for LegacyInWindowAttackBus {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                self.inner.clock()
            }
            fn rx_clock_now(&self) -> Option<CanRxTime> {
                self.inner.rx_clock_now()
            }
            fn rx_clock_sample(&self) -> Option<RxClockSample> {
                self.inner.rx_clock_sample()
            }
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                let mut q = self.pending_wire.lock().unwrap();
                q.push_back(*frame);
                let reg_cnt = q
                    .iter()
                    .filter(|f| f.id == 0x7FF && f.data[2] == damiao::REG_READ && f.data[3] == damiao::RID_CTRL_MODE)
                    .count();
                let cc_cnt = q.iter().filter(|f| f.id == 0x7FF && f.data[2] == 0xCC).count();
                drop(q);
                if reg_cnt == 7 && !self.injected_reg.swap(true, Ordering::AcqRel) {
                    self.inner.with(|s| {
                        if let Some(c) = &s.clock {
                            c.advance(Duration::from_micros(50));
                        }
                        let ts = s.now();
                        let reg_reps: Vec<CanFrame> = s
                            .motors
                            .iter()
                            .map(|m| {
                                let [lo, hi] = m.id.to_le_bytes();
                                let val = m.ctrl_mode().to_le_bytes();
                                CanFrame::new_standard(
                                    m.reply_id,
                                    &[lo, hi, damiao::REG_READ, damiao::RID_CTRL_MODE, val[0], val[1], val[2], val[3]],
                                )
                                .unwrap()
                            })
                            .collect();
                        for rep in reg_reps {
                            s.push_rx_at(rep, ts);
                        }
                    });
                }
                if cc_cnt == 7 && !self.injected_status.swap(true, Ordering::AcqRel) {
                    self.inner.with(|s| {
                        if let Some(c) = &s.clock {
                            c.advance(Duration::from_micros(50));
                        }
                        let ts = s.now();
                        let mut frames = Vec::with_capacity(s.motors.len());
                        for m in s.motors.iter_mut() {
                            let prev_en = m.enabled;
                            let prev_ovr = m.state_override;
                            m.enabled = false;
                            m.state_override = None;
                            frames.push(m.feedback_frame());
                            m.enabled = prev_en;
                            m.state_override = prev_ovr;
                        }
                        for fb in frames {
                            s.push_rx_at(fb, ts);
                        }
                    });
                }
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                self.inner.receive()
            }
            fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
                self.inner.receive_timestamped()
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.inner.receive_with_rx_time()
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn supports_bounded_flush(&self) -> bool {
                self.inner.supports_bounded_flush()
            }
            fn supports_nonblocking_rt(&self) -> bool {
                self.inner.supports_nonblocking_rt()
            }
            fn flush_is_noop(&self) -> bool {
                true
            }
        }

        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let pending_wire = Arc::new(Mutex::new(VecDeque::new()));
        let bus = LegacyInWindowAttackBus {
            inner: inner.clone(),
            pending_wire: Arc::clone(&pending_wire),
            injected_reg: Arc::new(AtomicBool::new(false)),
            injected_status: Arc::new(AtomicBool::new(false)),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        let mut gate = || Ok(());
        let res = drv.mit_expiry_recover_with_gate(&mut gate);
        assert!(
            res.is_err(),
            "legacy mit_expiry_recover_with_gate MUST fail closed on single in-window stale reply + stale status, got {res:?}"
        );
        let cc_sent = pending_wire
            .lock()
            .unwrap()
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .count();
        assert!(
            cc_sent >= 14,
            "legacy recovery must attempt at least 2 sequential 0xCC probe rounds, got {cc_sent}"
        );
    }

    // (c) Genuine sequence still confirms cleanly on BOTH Executor and Legacy owners.
    for owner_legacy in [false, true] {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let mut drv = build_standalone_mit_recovery_driver(bus.clone(), &rest);
        drv.read_joint_states().unwrap();
        let started_at = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            bus.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        bus.clear_log();
        let mut gate = || Ok(());
        if owner_legacy {
            drv.mit_expiry_recover_with_gate(&mut gate)
                .expect("genuine legacy MIT expiry recovery must confirm");
        } else {
            let mut done = false;
            for rel in 4..=8 {
                clock.advance(Duration::from_millis(10));
                drv.begin_control_release(rel);
                drv.read_joint_states().unwrap();
                let dl = clock.now() + Duration::from_millis(500);
                drv.set_tx_release_deadline(Some(dl));
                let step = drv.mit_expiry_recover_budgeted(dl, started_at, &mut gate).unwrap();
                drv.set_tx_release_deadline(None);
                if step {
                    done = true;
                    break;
                }
            }
            assert!(done, "genuine executor MIT expiry recovery must confirm");
        }
        let cc_cnt = bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                .count()
        });
        assert_eq!(
            cc_cnt, 14,
            "genuine 2-round confirmation across 7 axes must issue exactly 14 0xCC probes (owner_legacy={owner_legacy}), got {cc_cnt}"
        );
        assert!(bus.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())));
    }

    // (d) R3 Major 1: Equal-timestamp replies (`rx_at == tx_at` and `rx_at == prev_ack_at`)
    //     MUST be rejected (strict `>` timestamp ordering on barrier, Round 1, and Round 2).
    {
        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            // Deliberately keep `tx_step == ZERO` so immediate replies carry `rx_at == tx_at`!
            s.tx_step = Duration::ZERO;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let mut drv = build_standalone_mit_recovery_driver(inner.clone(), &rest);
        drv.read_joint_states().unwrap();
        let started_at = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        let mut gate = || Ok(());
        drv.begin_control_release(4);
        drv.read_joint_states().unwrap();
        let dl4 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl4));
        let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(!r4, "equal-timestamp barrier/probe replies (rx_at == tx_at) MUST NOT confirm");

        // Now verify Round 2 rejects a reply whose timestamp equals Round 1's confirming reply.
        let pending_wire = Arc::new(Mutex::new(VecDeque::new()));
        let hold_wire = Arc::new(AtomicBool::new(true));
        let inner2 = FakeBus::with_clock(&limits, clock.clone());
        inner2.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let bus2 = DelayedWireBus {
            inner: inner2.clone(),
            pending_wire: Arc::clone(&pending_wire),
            hold_wire: Arc::clone(&hold_wire),
        };
        let mut drv2 = build_standalone_mit_recovery_driver(bus2, &rest);
        drv2.read_joint_states().unwrap();
        let started2 = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv2.begin_control_release(rel);
            inner2.with(|s| s.push_all_feedback());
            drv2.read_joint_states().unwrap();
        }
        // Release 4 queues ClearFault + CMD_DISABLE + barrier.
        drv2.begin_control_release(4);
        drv2.read_joint_states().unwrap();
        let dl = clock.now() + Duration::from_millis(500);
        drv2.set_tx_release_deadline(Some(dl));
        assert!(!drv2.mit_expiry_recover_budgeted(dl, started2, &mut gate).unwrap());
        drv2.set_tx_release_deadline(None);
        // Inject strictly-later barrier replies.
        clock.advance(Duration::from_millis(1));
        let bar_ts = clock.now();
        inner2.with(|s| {
            let reps: Vec<CanFrame> = s.motors.iter().map(|m| {
                let [lo, hi] = m.id.to_le_bytes();
                let val = m.ctrl_mode().to_le_bytes();
                CanFrame::new_standard(m.reply_id, &[lo, hi, damiao::REG_READ, damiao::RID_CTRL_MODE, val[0], val[1], val[2], val[3]]).unwrap()
            }).collect();
            for rep in reps { s.push_rx_at(rep, Some(bar_ts)); }
        });
        drv2.begin_control_release(5);
        drv2.read_joint_states().unwrap();
        let dl5 = clock.now() + Duration::from_millis(500);
        drv2.set_tx_release_deadline(Some(dl5));
        assert!(!drv2.mit_expiry_recover_budgeted(dl5, started2, &mut gate).unwrap());
        drv2.set_tx_release_deadline(None);
        // Inject strictly-later Round 1 replies (`p1_ts`).
        clock.advance(Duration::from_millis(1));
        let p1_ts = clock.now();
        inner2.with(|s| {
            let mut frames = Vec::with_capacity(s.motors.len());
            for m in s.motors.iter_mut() {
                m.enabled = false;
                m.state_override = None;
                frames.push(m.feedback_frame());
            }
            for fb in frames { s.push_rx_at(fb, Some(p1_ts)); }
        });
        drv2.begin_control_release(6);
        drv2.read_joint_states().unwrap();
        let dl6 = clock.now() + Duration::from_millis(500);
        drv2.set_tx_release_deadline(Some(dl6));
        assert!(!drv2.mit_expiry_recover_budgeted(dl6, started2, &mut gate).unwrap());
        drv2.set_tx_release_deadline(None);
        // Inject Round 2 replies with timestamp EQUAL to `p1_ts` (== `p2_tx_at` == `p1_ack_at`) -> MUST NOT confirm!
        inner2.with(|s| {
            let frames: Vec<CanFrame> = s.motors.iter().map(|m| m.feedback_frame()).collect();
            for fb in frames { s.push_rx_at(fb, Some(p1_ts)); }
        });
        drv2.begin_control_release(7);
        drv2.read_joint_states().unwrap();
        let dl7 = clock.now() + Duration::from_millis(500);
        drv2.set_tx_release_deadline(Some(dl7));
        let r7 = drv2.mit_expiry_recover_budgeted(dl7, started2, &mut gate).unwrap();
        drv2.set_tx_release_deadline(None);
        assert!(!r7, "Round 2 reply with timestamp == Round 1 reply / probe 2 TX MUST NOT confirm");
    }

    // (e) R2 Minor 1: Phase deadline boundary — explicitly assert the probe sequence so Round 2
    //     is actively outstanding within 50 ms of `phase_deadline`, then pair exact-deadline
    //     rejection (`clock.now() == phase_deadline` -> `Err(DisableRequestExpired)`) with an
    //     otherwise identical pre-deadline (`phase_deadline - 1 ms` -> `Ok(true)`) success case.
    for reply_at_deadline in [true, false] {
        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let pending_wire = Arc::new(Mutex::new(VecDeque::new()));
        let hold_wire = Arc::new(AtomicBool::new(true));
        let bus = DelayedWireBus {
            inner: inner.clone(),
            pending_wire: Arc::clone(&pending_wire),
            hold_wire: Arc::clone(&hold_wire),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        let started_at = clock.now();
        let phase_deadline = started_at + Duration::from_secs(1);
        let mut gate = || Ok(());

        // Start recovery right near `phase_deadline - 25 ms` (within 50 ms of phase_deadline!)
        // after refreshing rest-pose evidence so CMD_DISABLE + barrier + Round 1 + Round 2 all
        // execute strictly inside the final 50 ms window.
        for step in 1..=19 {
            clock.advance(Duration::from_millis(50));
            drv.begin_control_release(10 + step);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        // Now at `started_at + 950 ms` (`phase_deadline - 50 ms`). Advance 25 ms to `phase_deadline - 25 ms`.
        clock.advance(Duration::from_millis(25));
        drv.begin_control_release(40);
        inner.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();

        // Release 40: queue ClearFault + CMD_DISABLE + barrier (still held on wire).
        let dl40 = phase_deadline + Duration::from_millis(50);
        drv.set_tx_release_deadline(Some(dl40));
        assert!(!drv.mit_expiry_recover_budgeted(dl40, started_at, &mut gate).unwrap());
        drv.set_tx_release_deadline(None);
        // Deliver ClearFault + CMD_DISABLE + barrier frames on wire so motors actually disable
        // and emit real causal barrier replies.
        let mut drained = Vec::new();
        {
            let mut q = pending_wire.lock().unwrap();
            drained.extend(q.drain(..));
        }
        assert!(
            drained.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_READ),
            "barrier REG_READ frames must be queued before Round 1"
        );
        for f in drained {
            inner.clone().transmit(&f).unwrap();
        }

        // Release 41: harvest barrier replies and queue Round 1 `0xCC` probes (held on wire).
        clock.advance(Duration::from_millis(2));
        drv.begin_control_release(41);
        drv.read_joint_states().unwrap();
        drv.set_tx_release_deadline(Some(dl40));
        assert!(!drv.mit_expiry_recover_budgeted(dl40, started_at, &mut gate).unwrap());
        drv.set_tx_release_deadline(None);
        let p1_frames: Vec<CanFrame> = pending_wire.lock().unwrap().drain(..).collect();
        let p1_cc = p1_frames.iter().filter(|f| f.id == 0x7FF && f.data[2] == 0xCC).count();
        assert_eq!(p1_cc, 7, "Round 1 must queue exactly 7 0xCC probes");
        for f in p1_frames {
            inner.clone().transmit(&f).unwrap();
        }

        // Release 42: harvest Round 1 replies and submit Round 2 `0xCC` probes (held on wire)
        // strictly within 50 ms of `phase_deadline`!
        clock.advance(Duration::from_millis(2));
        assert!(
            phase_deadline.saturating_duration_since(clock.now()) < Duration::from_millis(50),
            "Round 2 probe must be submitted strictly within 50 ms of phase_deadline"
        );
        drv.begin_control_release(42);
        drv.read_joint_states().unwrap();
        drv.set_tx_release_deadline(Some(dl40));
        assert!(!drv.mit_expiry_recover_budgeted(dl40, started_at, &mut gate).unwrap());
        drv.set_tx_release_deadline(None);
        let p2_frames: Vec<CanFrame> = pending_wire.lock().unwrap().drain(..).collect();
        let p2_cc = p2_frames.iter().filter(|f| f.id == 0x7FF && f.data[2] == 0xCC).count();
        assert_eq!(p2_cc, 7, "Round 2 must be actively outstanding (7 fresh 0xCC probes) before deadline");

        // Now deliver Round 2 replies either AT exact `phase_deadline` (must reject) or at
        // `phase_deadline - 1 ms` (must commit Ok(true)) from the exact same Round 2 state.
        let target_ts = if reply_at_deadline {
            phase_deadline
        } else {
            phase_deadline - Duration::from_millis(1)
        };
        let adv = target_ts.saturating_duration_since(clock.now());
        clock.advance(adv);
        assert_eq!(clock.now(), target_ts);
        inner.with(|s| {
            let frames: Vec<CanFrame> = s.motors.iter().map(|m| m.feedback_frame()).collect();
            for fb in frames {
                s.push_rx_at(fb, Some(target_ts));
            }
        });
        drv.begin_control_release(43);
        drv.read_joint_states().unwrap();
        let dl43 = phase_deadline + Duration::from_millis(50);
        drv.set_tx_release_deadline(Some(dl43));
        let r43 = drv.mit_expiry_recover_budgeted(dl43, started_at, &mut gate);
        drv.set_tx_release_deadline(None);
        if reply_at_deadline {
            assert!(
                matches!(r43, Err(ArmDriverError::DisableRequestExpired)),
                "Round 2 reply arriving AT exact phase_deadline MUST fail closed with DisableRequestExpired, got {r43:?}"
            );
        } else {
            assert!(
                matches!(r43, Ok(true)),
                "otherwise identical Round 2 reply arriving at phase_deadline - 1 ms MUST confirm Ok(true), got {r43:?}"
            );
        }
    }
}

// ============================================================================
// 27. R3 Major 2: Legacy MIT expiry recovery preserves watchdog continuity
//     (per-axis hold frame gap <= 40 ms) under lost or queued disable
// ============================================================================

#[test]
fn legacy_mit_expiry_recovery_preserves_watchdog_continuity_under_lost_or_queued_disable() {
    use armd::transport::{CanRxTime, CanTransport, DriverClock, RxClockSample, TransportError};

    let cfg = mit_config_j4();
    let rest = rest_pose_of(&cfg);
    let limits = b601_limits();

    #[derive(Clone)]
    struct ContinuityTestBus {
        inner: FakeBus,
        /// When true, queue all TX without delivering to motors (simulates queued disable/barrier).
        queue_all: Arc<AtomicBool>,
        /// Remaining `CMD_DISABLE` drops for motor_id 1 (J1).
        drop_j1_disable_remaining: Arc<Mutex<usize>>,
        /// Drop J1's first `REG_READ(RID_CTRL_MODE)` barrier once (forces >= 50 ms wait).
        drop_j1_barrier_once: Arc<AtomicBool>,
        /// All transmitted `(timestamp, frame)` recorded at host TX submission.
        recorded_tx: Arc<Mutex<Vec<(Instant, CanFrame)>>>,
    }

    impl CanTransport for ContinuityTestBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            self.inner.clock()
        }
        fn rx_clock_now(&self) -> Option<CanRxTime> {
            self.inner.rx_clock_now()
        }
        fn rx_clock_sample(&self) -> Option<RxClockSample> {
            self.inner.rx_clock_sample()
        }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let now = self.inner.with(|s| s.now()).unwrap_or_else(Instant::now);
            self.recorded_tx.lock().unwrap().push((now, *frame));
            if self.queue_all.load(Ordering::Acquire) {
                return Ok(());
            }
            if frame.id == 1 && frame.data == damiao::CMD_DISABLE {
                let mut rem = self.drop_j1_disable_remaining.lock().unwrap();
                if *rem > 0 {
                    *rem -= 1;
                    return Ok(());
                }
            }
            if frame.id == 0x7FF
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
                && frame.data[2] == damiao::REG_READ
                && frame.data[3] == damiao::RID_CTRL_MODE
                && self.drop_j1_barrier_once.swap(false, Ordering::AcqRel)
            {
                return Ok(());
            }
            self.inner.transmit(frame)
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            self.inner.receive_timestamped()
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.inner.receive_with_rx_time()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn supports_bounded_flush(&self) -> bool {
            self.inner.supports_bounded_flush()
        }
        fn supports_nonblocking_rt(&self) -> bool {
            self.inner.supports_nonblocking_rt()
        }
        fn flush_is_noop(&self) -> bool {
            true
        }
    }

    let check_axis_max_gap = |recorded: &[(Instant, CanFrame)],
                              motor_id: u16,
                              window_start: Instant,
                              window_end: Instant|
     -> (usize, Duration) {
        let ctrl_id = 0x100u32 + u32::from(motor_id);
        let mut times: Vec<Instant> = recorded
            .iter()
            .filter(|(t, f)| *t >= window_start && *t <= window_end && f.id == ctrl_id)
            .map(|(t, _)| *t)
            .collect();
        let count = times.len();
        times.insert(0, window_start);
        times.push(window_end);
        let max_gap = times
            .windows(2)
            .map(|w| w[1].saturating_duration_since(w[0]))
            .max()
            .unwrap_or(Duration::ZERO);
        (count, max_gap)
    };

    // Subcase A: Lost CMD_DISABLE (dropped 2x) + dropped barrier (50 ms wait) on energized J1 ->
    //            recovers cleanly on retry AND keeps per-axis hold frame gap <= 40 ms throughout!
    {
        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let recorded_tx = Arc::new(Mutex::new(Vec::new()));
        let bus = ContinuityTestBus {
            inner: inner.clone(),
            queue_all: Arc::new(AtomicBool::new(false)),
            drop_j1_disable_remaining: Arc::new(Mutex::new(2)),
            drop_j1_barrier_once: Arc::new(AtomicBool::new(true)),
            recorded_tx: Arc::clone(&recorded_tx),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        for i in 0..7 {
            if i != 3 {
                drv.set_axis_confirmed_mode(i, Some(armd::motor_mode::ControlMode::PositionVelocity));
            }
        }
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        let t_start = clock.now();
        let mut gate = || Ok(());
        drv.mit_expiry_recover_with_gate(&mut gate)
            .expect("lost disable + dropped barrier must still recover on retry");
        let t_end = clock.now();
        assert!(
            t_end.saturating_duration_since(t_start) >= Duration::from_millis(50),
            "dropped barrier must exercise >= 50 ms wait window, elapsed={:?}",
            t_end.saturating_duration_since(t_start)
        );
        let rec = recorded_tx.lock().unwrap();
        let (j1_holds, j1_max_gap) = check_axis_max_gap(&rec, 1, t_start, t_end);
        assert!(
            j1_holds >= 2,
            "energized J1 with lost disable + 50 ms barrier wait must receive continuity holds, got {j1_holds}"
        );
        assert!(
            j1_max_gap <= Duration::from_millis(40),
            "J1 per-axis hold frame gap during legacy recovery exceeded 40 ms: {j1_max_gap:?}"
        );
        assert!(inner.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())));
    }

    // Subcase B: Queued CMD_DISABLE on all energized arm axes (J1..J3, J5..J6) for entire 200 ms
    //            phase window -> fails closed AND keeps every energized axis frame gap <= 40 ms!
    {
        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let recorded_tx = Arc::new(Mutex::new(Vec::new()));
        let queue_all = Arc::new(AtomicBool::new(false));
        let bus = ContinuityTestBus {
            inner: inner.clone(),
            queue_all: Arc::clone(&queue_all),
            drop_j1_disable_remaining: Arc::new(Mutex::new(0)),
            drop_j1_barrier_once: Arc::new(AtomicBool::new(false)),
            recorded_tx: Arc::clone(&recorded_tx),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        for i in 0..7 {
            if i != 3 {
                drv.set_axis_confirmed_mode(i, Some(armd::motor_mode::ControlMode::PositionVelocity));
            }
        }
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        queue_all.store(true, Ordering::Release);
        let t_start = clock.now();
        let mut gate = || Ok(());
        let res = drv.mit_expiry_recover_with_gate(&mut gate);
        let t_end = clock.now();
        assert!(res.is_err(), "queued disable must fail closed after phase window");
        assert!(
            t_end.saturating_duration_since(t_start) >= Duration::from_millis(190),
            "queued disable must run full phase window (~200 ms), elapsed={:?}",
            t_end.saturating_duration_since(t_start)
        );
        let rec = recorded_tx.lock().unwrap();
        for motor_id in [1u16, 2, 3, 5, 6] {
            let (holds, max_gap) = check_axis_max_gap(&rec, motor_id, t_start, t_end);
            assert!(
                holds >= 9,
                "energized motor {motor_id} over 200 ms queued recovery must receive >= 9 holds, got {holds}"
            );
            assert!(
                max_gap <= Duration::from_millis(40),
                "energized motor {motor_id} per-axis frame gap exceeded 40 ms: {max_gap:?}"
            );
        }
        assert_eq!(
            drv.disable_dispatched_mask(),
            0,
            "failed recovery must clear unconfirmed disable_dispatched_mask so SAFE-HOLD continues holding"
        );
    }

    // Subcase C (R3 Major 3): Queued CMD_DISABLE on energized J1 + injected stale `state == 0`
    //            status while continuity hold frames ARE delivered to the fake motor ->
    //            provisional `state == 0` MUST NOT clear `motor_energized_mask`/`motor_last_ctrl_tx`,
    //            and J1 keeps receiving real wire hold frames with per-axis gap <= 40 ms!
    {
        #[derive(Clone)]
        struct StaleZeroDeliverHoldsBus {
            inner: FakeBus,
            injected_stale_zero_j1: Arc<AtomicBool>,
            delivered_j1_holds: Arc<Mutex<Vec<Instant>>>,
        }

        impl CanTransport for StaleZeroDeliverHoldsBus {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                self.inner.clock()
            }
            fn rx_clock_now(&self) -> Option<CanRxTime> {
                self.inner.rx_clock_now()
            }
            fn rx_clock_sample(&self) -> Option<RxClockSample> {
                self.inner.rx_clock_sample()
            }
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                // Queue CMD_DISABLE and barrier for J1 (never reaching motor 1) and inject one
                // stale `state == 0` feedback frame for J1 to try to clear `motor_energized_mask`.
                if frame.id == 1 && frame.data == damiao::CMD_DISABLE {
                    if !self.injected_stale_zero_j1.swap(true, Ordering::AcqRel) {
                        self.inner.with(|s| {
                            if let Some(c) = &s.clock {
                                c.advance(Duration::from_micros(50));
                            }
                            let ts = s.now();
                            let m = &mut s.motors[0];
                            let prev_en = m.enabled;
                            let prev_ovr = m.state_override;
                            m.enabled = false;
                            m.state_override = None;
                            let fb = m.feedback_frame();
                            m.enabled = prev_en;
                            m.state_override = prev_ovr;
                            s.push_rx_at(fb, ts);
                        });
                    }
                    return Ok(());
                }
                if frame.id == 0x7FF && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1 {
                    return Ok(());
                }
                // Deliver all continuity hold frames (`0x101`) to the actual fake motor!
                if frame.id == 0x101 {
                    let ts = self.inner.with(|s| s.now()).unwrap_or_else(Instant::now);
                    self.delivered_j1_holds.lock().unwrap().push(ts);
                }
                self.inner.transmit(frame)
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                self.inner.receive()
            }
            fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
                self.inner.receive_timestamped()
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.inner.receive_with_rx_time()
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn supports_bounded_flush(&self) -> bool {
                self.inner.supports_bounded_flush()
            }
            fn supports_nonblocking_rt(&self) -> bool {
                self.inner.supports_nonblocking_rt()
            }
            fn flush_is_noop(&self) -> bool {
                true
            }
        }

        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let delivered_j1_holds = Arc::new(Mutex::new(Vec::new()));
        let injected_stale = Arc::new(AtomicBool::new(false));
        let bus = StaleZeroDeliverHoldsBus {
            inner: inner.clone(),
            injected_stale_zero_j1: Arc::clone(&injected_stale),
            delivered_j1_holds: Arc::clone(&delivered_j1_holds),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        for i in 0..7 {
            if i != 3 {
                drv.set_axis_confirmed_mode(i, Some(armd::motor_mode::ControlMode::PositionVelocity));
            }
        }
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        let t_start = clock.now();
        let mut gate = || Ok(());
        let res = drv.mit_expiry_recover_with_gate(&mut gate);
        let t_end = clock.now();
        assert!(res.is_err(), "queued J1 disable must fail closed after phase window");
        assert!(injected_stale.load(Ordering::Acquire), "stale state==0 must have been injected");
        let mut times = delivered_j1_holds.lock().unwrap().clone();
        assert!(
            times.len() >= 9,
            "stale state==0 MUST NOT stop continuity holds delivered to J1 motor, got {} holds",
            times.len()
        );
        times.insert(0, t_start);
        times.push(t_end);
        let max_gap = times
            .windows(2)
            .map(|w| w[1].saturating_duration_since(w[0]))
            .max()
            .unwrap_or(Duration::ZERO);
        assert!(
            max_gap <= Duration::from_millis(40),
            "J1 delivered wire hold gap exceeded 40 ms after stale state==0: {max_gap:?}"
        );
        assert!(
            inner.with(|s| s.motors[0].enabled && s.motors[0].state_override.is_none()),
            "J1 must remain cleanly enabled on wire with zero 0xD watchdog expiry"
        );
    }

    // Subcase D (R2 Major 2): Clock advances during BOTH RX (500 us/frame) AND TX (500 us/frame),
    // with a burst of pre-seeded RX frames forcing multi-pass initial boundary capture while
    // disable is queued across the entire 200 ms phase window -> assert EVERY energized axis
    // maintains per-axis hold-to-hold gap <= 20 ms throughout!
    {
        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(500);
            s.rx_step = Duration::from_micros(500);
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = rest[i];
                m.v = 0.0;
                m.enabled = i != 3;
                if i == 3 {
                    m.state_override = Some(0xD);
                }
            }
            s.push_all_feedback();
        });
        let recorded_tx = Arc::new(Mutex::new(Vec::new()));
        let queue_all = Arc::new(AtomicBool::new(false));
        let bus = ContinuityTestBus {
            inner: inner.clone(),
            queue_all: Arc::clone(&queue_all),
            drop_j1_disable_remaining: Arc::new(Mutex::new(0)),
            drop_j1_barrier_once: Arc::new(AtomicBool::new(false)),
            recorded_tx: Arc::clone(&recorded_tx),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        for i in 0..7 {
            if i != 3 {
                drv.set_axis_confirmed_mode(i, Some(armd::motor_mode::ControlMode::PositionVelocity));
            }
        }
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(10));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        // Pre-seed 24 frames in RX right before entry so initial boundary capture exercises
        // multiple bounded drain passes with clock advancing 500 us per RX frame (12 ms total).
        inner.with(|s| {
            for _ in 0..4 {
                s.push_all_feedback();
            }
        });
        queue_all.store(true, Ordering::Release);
        let t_start = clock.now();
        let mut gate = || Ok(());
        let res = drv.mit_expiry_recover_with_gate(&mut gate);
        let t_end = clock.now();
        assert!(res.is_err(), "queued disable must fail closed after phase window");
        let rec = recorded_tx.lock().unwrap();
        for motor_id in [1u16, 2, 3, 5, 6] {
            let (holds, max_gap) = check_axis_max_gap(&rec, motor_id, t_start, t_end);
            assert!(
                holds >= 10,
                "energized J{motor_id} under RX/TX clock advance must receive continuous holds, got {holds}"
            );
            assert!(
                max_gap <= Duration::from_millis(20),
                "J{motor_id} per-axis hold gap with RX/TX clock advance exceeded 20 ms: {max_gap:?}"
            );
        }
    }
}
