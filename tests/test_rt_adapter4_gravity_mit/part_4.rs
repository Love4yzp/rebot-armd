
// ============================================================================
// 20. Blocker 1 & Minor 1: Causal post-disable confirmation, incomplete
//     post-disable RX drain, and ClearFault flush failure retry
// ============================================================================

#[test]
fn mit_expiry_recover_causal_confirmation_and_flush_failure_retry() {
    let cfg = ArmConfig::rebot_dm();
    let rest = rest_pose_of(&cfg);
    let limits = b601_limits();

    // (a1) Blocker 1 part 1: Stale `state == 0` feedback predating CMD_DISABLE MUST NOT commit.
    {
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
        let started_at = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            bus.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }

        // Delay J1's real disable reply by 20 ms AND inject a pre-dated stale `state == 0`
        // feedback frame (timestamped 5 ms BEFORE CMD_DISABLE) when J1's CMD_DISABLE runs.
        clock.advance(Duration::from_millis(25));
        let stale_injected = Arc::new(AtomicBool::new(false));
        let stale_cb = Arc::clone(&stale_injected);
        let clk_cb = clock.clone();
        let stale_j1 = bus.with(|s| {
            s.motors[0].torque_reply_delay = Duration::from_millis(20);
            let prev = s.motors[0].enabled;
            s.motors[0].enabled = false;
            let f = s.motors[0].feedback_frame();
            s.motors[0].enabled = prev;
            s.on_disable_state = Some(Arc::new(move |st| {
                if !stale_cb.swap(true, Ordering::SeqCst) {
                    let pre_tx_ts = clk_cb.now().checked_sub(Duration::from_millis(5)).unwrap();
                    st.push_rx_at(f, Some(pre_tx_ts));
                }
            }));
            f
        });
        let _ = stale_j1;

        drv.begin_control_release(4);
        bus.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
        let dl4 = clock.now() + Duration::from_millis(500);
        let mut gate = || Ok(());
        drv.set_tx_release_deadline(Some(dl4));
        let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(stale_injected.load(Ordering::SeqCst), "stale state==0 frame must have been injected");
        assert!(
            !r4,
            "stale state==0 feedback predating CMD_DISABLE must NOT commit mit_expiry_recover_budgeted"
        );

        // Advance past the 20 ms torque_reply_delay so real post-disable J1 feedback arrives -> commits!
        clock.advance(Duration::from_millis(25));
        bus.with(|s| {
            s.on_disable_state = None;
        });
        drv.begin_control_release(5);
        drv.read_joint_states().unwrap();
        let dl5 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl5));
        let r5 = drv.mit_expiry_recover_budgeted(dl5, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(r5, "real post-disable feedback after CMD_DISABLE must complete recovery");
        assert!(bus.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())));
    }

    // (a2) Blocker 1 part 2: Incomplete post-disable RX drain (extra RX frames still queued
    //      after CMD_DISABLE) CANNOT commit `mit_expiry_recover_budgeted`.
    {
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
        let started_at = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            bus.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }

        // On the 7th CMD_DISABLE frame, push 70 extra feedback frames into `rx` so post-disable
        // RX drain exceeds RX_FRAME_BUDGET (64) and leaves frames queued in `rx`.
        clock.advance(Duration::from_millis(25));
        let dis_seen = Arc::new(AtomicUsize::new(0));
        let dis_cb = Arc::clone(&dis_seen);
        let clk_cb = clock.clone();
        bus.with(|s| {
            s.on_disable_state = Some(Arc::new(move |st| {
                if dis_cb.fetch_add(1, Ordering::SeqCst) + 1 == 7 {
                    let ts = clk_cb.now();
                    for k in 0..70 {
                        let f = st.motors[k % 7].feedback_frame();
                        st.push_rx_at(f, Some(ts));
                    }
                }
            }));
        });

        drv.begin_control_release(4);
        bus.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
        let dl4 = clock.now() + Duration::from_millis(500);
        let mut gate = || Ok(());
        drv.set_tx_release_deadline(Some(dl4));
        let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r4,
            "incomplete post-disable RX drain must return Ok(false) and NOT commit"
        );
        assert!(
            bus.with(|s| !s.rx.is_empty()),
            "extra RX frames must still remain queued after release 4 budget exhaustion"
        );

        // Subsequent releases drain remaining frames to empty and complete 2-round confirmation
        // under the 16-frame TX release budget cleanly.
        bus.with(|s| s.on_disable_state = None);
        let mut committed = false;
        for rel in 5..=7 {
            clock.advance(Duration::from_millis(10));
            drv.begin_control_release(rel);
            drv.read_joint_states().unwrap();
            let dl = clock.now() + Duration::from_millis(500);
            drv.set_tx_release_deadline(Some(dl));
            let r = drv.mit_expiry_recover_budgeted(dl, started_at, &mut gate).unwrap();
            drv.set_tx_release_deadline(None);
            if r {
                committed = true;
                break;
            }
        }
        assert!(committed, "completing post-disable RX drain across budgeted releases must commit recovery");
        assert!(bus.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())));
    }

    // (b) Minor 1: Bus flush failure on `ClearFault` must NOT set `mit_expiry_cleared_mask`,
    //     so the next release re-sends `ClearFault` and finishes cleanly.
    {
        #[derive(Clone)]
        struct ClearFaultFlushFailBus {
            inner: FakeBus,
            fail_next_clear_fault_flush: Arc<AtomicBool>,
            armed_flush_err: Arc<AtomicBool>,
        }

        impl CanTransport for ClearFaultFlushFailBus {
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
                if frame.data == damiao::CMD_CLEAR_FAULTS
                    && self.fail_next_clear_fault_flush.swap(false, Ordering::SeqCst)
                {
                    // Simulate that the ClearFault frame failed to flush onto the wire:
                    // fail the next flush() AND preserve motor 3's 0xD fault state.
                    self.armed_flush_err.store(true, Ordering::SeqCst);
                    self.inner.with(|s| {
                        s.tx_log.push(*frame);
                        s.tx_times.push(s.now());
                    });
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
                if self.armed_flush_err.swap(false, Ordering::SeqCst) {
                    return Err(TransportError::Io(std::io::Error::from(
                        std::io::ErrorKind::BrokenPipe,
                    )));
                }
                self.inner.flush()
            }
            fn supports_bounded_flush(&self) -> bool {
                self.inner.supports_bounded_flush()
            }
            fn supports_nonblocking_rt(&self) -> bool {
                self.inner.supports_nonblocking_rt()
            }
            fn flush_is_noop(&self) -> bool {
                false
            }
        }

        let clock = MockClock::new();
        let inner = FakeBus::with_clock(&limits, clock.clone());
        inner.with(|s| {
            s.poll_feeds_watchdog = false;
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            s.real_flush = true;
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
        let wrapped = ClearFaultFlushFailBus {
            inner: inner.clone(),
            fail_next_clear_fault_flush: Arc::new(AtomicBool::new(false)),
            armed_flush_err: Arc::new(AtomicBool::new(false)),
        };
        let mut drv = build_standalone_mit_recovery_driver(wrapped.clone(), &rest);
        let started_at = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }

        clock.advance(Duration::from_millis(25));
        inner.clear_log();
        wrapped.fail_next_clear_fault_flush.store(true, Ordering::SeqCst);

        drv.begin_control_release(4);
        inner.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
        let dl4 = clock.now() + Duration::from_millis(500);
        let mut gate = || Ok(());
        drv.set_tx_release_deadline(Some(dl4));
        let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(!r4, "failed ClearFault flush must pause recovery (Ok(false))");
        let clears_after_fail = inner.with(|s| {
            s.tx_log.iter().filter(|f| f.data == damiao::CMD_CLEAR_FAULTS).count()
        });
        assert_eq!(clears_after_fail, 1, "first ClearFault attempt must be logged");

        // Releases 5..=10: bus recovers -> `mit_expiry_cleared_mask` was NOT set so ClearFault IS
        // re-sent, then Disable + Barrier + 0xCC complete across releases under max_frames = 16.
        let mut finished = false;
        for rel in 5..=10 {
            clock.advance(Duration::from_millis(20));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
            let dl = clock.now() + Duration::from_millis(500);
            drv.set_tx_release_deadline(Some(dl));
            let r = drv.mit_expiry_recover_budgeted(dl, started_at, &mut gate).unwrap();
            drv.set_tx_release_deadline(None);
            if r {
                finished = true;
                break;
            }
        }
        assert!(finished, "recovery must succeed once ClearFault flush recovers");
        let clears_total = inner.with(|s| {
            s.tx_log.iter().filter(|f| f.data == damiao::CMD_CLEAR_FAULTS).count()
        });
        assert_eq!(
            clears_total, 2,
            "ClearFault MUST be re-sent after flush failure (mit_expiry_cleared_mask not set)"
        );
        assert!(inner.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())));
    }

    // (c) R1 Blocker 2 + R2 Blocker 1: Delayed-wire transport (`flush_is_noop() == true`)
    //     separating host `transmit()` enqueue from actual wire delivery to motors.
    //     Verifies:
    //     1. Delayed `state == 0` feedback after host `tx_at` while `CMD_DISABLE` + barrier sit
    //        in `pending_wire` MUST NOT commit.
    //     2. Older pre-TX matching `REG_READ(RID_CTRL_MODE)` reply (timestamp strictly before
    //        `b_tx_at`) injected while `CMD_DISABLE` is still queued MUST be rejected as
    //        `Ambiguous` by `harvest_mit_expiry_barrier_acks_into` and MUST NOT commit.
    //     3. Selective delivery of `CMD_CLEAR_FAULTS` + `CMD_DISABLE` without barrier MUST NOT commit.
    //     4. Delivering barrier `REG_READ(RID_CTRL_MODE)` while `0xCC` stays queued in
    //        `pending_wire` MUST NOT commit even if `state == 0` feedback advances past
    //        `barrier_ack_seq` BEFORE the explicit post-barrier `0xCC` reaches wire and replies.
    {
        #[derive(Clone)]
        struct DelayedWireBus {
            inner: FakeBus,
            pending_wire: Arc<Mutex<VecDeque<CanFrame>>>,
            hold_wire: Arc<AtomicBool>,
        }

        impl DelayedWireBus {
            fn deliver_only_matching(&mut self, mut pred: impl FnMut(&CanFrame) -> bool) -> usize {
                let mut q = self.pending_wire.lock().unwrap();
                let mut matched = Vec::new();
                let mut kept = VecDeque::with_capacity(q.len());
                while let Some(f) = q.pop_front() {
                    if pred(&f) {
                        matched.push(f);
                    } else {
                        kept.push_back(f);
                    }
                }
                *q = kept;
                drop(q);
                let n = matched.len();
                for f in matched {
                    self.inner.transmit(&f).unwrap();
                }
                n
            }

            fn deliver_wire(&mut self) -> usize {
                self.deliver_only_matching(|_| true)
            }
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
        let mut bus = DelayedWireBus {
            inner: inner.clone(),
            pending_wire: Arc::clone(&pending_wire),
            hold_wire: Arc::clone(&hold_wire),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus.clone(), &rest);
        let started_at = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }

        // Switch to delayed-wire mode: host transmit() enqueues into `pending_wire` only.
        hold_wire.store(true, Ordering::Release);
        clock.advance(Duration::from_millis(25));
        // Timestamp strictly BEFORE release 4's `b_tx_at`.
        let pre_b_tx_ts = clock.now();
        clock.advance(Duration::from_millis(1));
        drv.begin_control_release(4);
        inner.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
        let dl4 = clock.now() + Duration::from_millis(500);
        let mut gate = || Ok(());
        drv.set_tx_release_deadline(Some(dl4));
        let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(!r4, "recovery must not commit while CMD_DISABLE + barrier sit in pending_wire");
        assert_eq!(
            pending_wire.lock().unwrap().iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
            7,
            "7 CMD_DISABLE frames must be queued in pending_wire"
        );
        assert_eq!(
            pending_wire
                .lock()
                .unwrap()
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[2] == damiao::REG_READ && f.data[3] == damiao::RID_CTRL_MODE)
                .count(),
            7,
            "7 REG_READ(RID_CTRL_MODE) barrier frames must be queued in pending_wire"
        );
        assert!(
            inner.with(|s| s.motors.iter().enumerate().all(|(i, m)| i == 3 || m.enabled)),
            "motors must still be enabled on wire before deliver_only_matching"
        );

        // Advance clock by 2 ms (strictly AFTER host `tx_at`!) and inject delayed `state == 0`
        // feedback for all 7 motors while motors are still enabled in `pending_wire`.
        clock.advance(Duration::from_millis(2));
        let delayed_ts = clock.now();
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
                s.push_rx_at(fb, Some(delayed_ts));
            }
        });
        drv.begin_control_release(5);
        drv.read_joint_states().unwrap();
        let dl5 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl5));
        let r5 = drv.mit_expiry_recover_budgeted(dl5, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r5,
            "delayed state==0 feedback after tx_at MUST NOT commit before CMD_DISABLE + barrier reach wire"
        );
        assert!(inner.with(|s| s.rx.is_empty()), "all 7 delayed state==0 frames must be drained");

        // R2 Blocker 1a: Inject older pre-TX matching REG_READ(RID_CTRL_MODE) replies
        // (timestamp `pre_b_tx_ts < b_tx_at`) while `CMD_DISABLE` is still queued ->
        // `harvest_mit_expiry_barrier_acks_into` rejects as Ambiguous and MUST NOT commit!
        clock.advance(Duration::from_millis(2));
        let post_pre_reg_fb_ts = clock.now();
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
            for reg_rep in reg_reps {
                s.push_rx_at(reg_rep, Some(pre_b_tx_ts));
            }
            let mut fb_frames = Vec::with_capacity(s.motors.len());
            for m in s.motors.iter_mut() {
                let prev_en = m.enabled;
                let prev_ovr = m.state_override;
                m.enabled = false;
                m.state_override = None;
                fb_frames.push(m.feedback_frame());
                m.enabled = prev_en;
                m.state_override = prev_ovr;
            }
            for fb in fb_frames {
                s.push_rx_at(fb, Some(post_pre_reg_fb_ts));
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
            "pre-TX RID_CTRL_MODE reply (rx_at < b_tx_at) must be rejected as Ambiguous and NOT commit"
        );
        // Remove the superseded Release 4 CMD_DISABLE (7) and REG_READ(RID_CTRL_MODE) (7)
        // frames from the front of `pending_wire` (keeping ClearFault for J4), leaving
        // Release 6's fresh 7 CMD_DISABLE + 7 REG_READ barrier frames on the wire.
        {
            let mut q = pending_wire.lock().unwrap();
            let mut drop_dis = 7usize;
            let mut drop_reg = 7usize;
            let mut kept = VecDeque::with_capacity(q.len());
            while let Some(f) = q.pop_front() {
                if f.data == damiao::CMD_DISABLE && drop_dis > 0 {
                    drop_dis -= 1;
                } else if f.id == 0x7FF
                    && f.data[2] == damiao::REG_READ
                    && f.data[3] == damiao::RID_CTRL_MODE
                    && drop_reg > 0
                {
                    drop_reg -= 1;
                } else {
                    kept.push_back(f);
                }
            }
            *q = kept;
        }
        // Deliver ONLY ClearFault + CMD_DISABLE onto wire while holding barriers in pending_wire.
        let delivered_dis = bus.deliver_only_matching(|f| {
            f.data == damiao::CMD_CLEAR_FAULTS || f.data == damiao::CMD_DISABLE
        });
        assert_eq!(delivered_dis, 8, "1 ClearFault + 7 CMD_DISABLE must be delivered onto wire");
        clock.advance(Duration::from_millis(2));
        drv.begin_control_release(7);
        drv.read_joint_states().unwrap();
        let dl7 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl7));
        let r7 = drv.mit_expiry_recover_budgeted(dl7, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r7,
            "recovery must not commit while barrier REG_READ(RID_CTRL_MODE) stays queued in pending_wire"
        );

        // Deliver ONLY REG_READ(RID_CTRL_MODE) barrier frames -> 0x33 replies arrive, AND
        // push `state == 0` feedback AFTER the 0x33 replies (so `last_feedback_seq` advances past
        // `barrier_ack_seq` BEFORE 0xCC is sent!). Release 8 still MUST enqueue 0xCC refreshes
        // (held in pending_wire) and return Ok(false)!
        let delivered_bar = bus.deliver_only_matching(|f| {
            f.id == 0x7FF && f.data[2] == damiao::REG_READ && f.data[3] == damiao::RID_CTRL_MODE
        });
        assert!(delivered_bar >= 7, "barrier REG_READ(RID_CTRL_MODE) must be delivered onto wire");
        clock.advance(Duration::from_millis(1));
        let pre_cc_fb_ts = clock.now();
        inner.with(|s| {
            for i in 0..s.motors.len() {
                let fb = s.motors[i].feedback_frame();
                s.push_rx_at(fb, Some(pre_cc_fb_ts));
            }
        });
        clock.advance(Duration::from_millis(1));
        drv.begin_control_release(8);
        drv.read_joint_states().unwrap();
        let dl8 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl8));
        let r8 = drv.mit_expiry_recover_budgeted(dl8, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r8,
            "recovery must not commit when state==0 advanced past barrier_ack_seq while 0xCC sits in pending_wire"
        );
        assert_eq!(
            pending_wire
                .lock()
                .unwrap()
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                .count(),
            7,
            "7 0xCC post-barrier refreshes must be queued in pending_wire"
        );

        // R2 Blocker 1b: Even if a delayed pre-0xCC `state == 0` feedback arrives after
        // `ref_tx_seq` (with `rx_at == pre_cc_fb_ts < ref_tx_at`) while `0xCC` stays queued
        // in `pending_wire`, recovery MUST NOT commit!
        clock.advance(Duration::from_millis(2));
        inner.with(|s| {
            for i in 0..s.motors.len() {
                let fb = s.motors[i].feedback_frame();
                s.push_rx_at(fb, Some(pre_cc_fb_ts));
            }
        });
        drv.begin_control_release(9);
        drv.read_joint_states().unwrap();
        let dl9 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl9));
        let r9 = drv.mit_expiry_recover_budgeted(dl9, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r9,
            "delayed pre-0xCC state==0 feedback arriving before post-barrier 0xCC delivery MUST NOT commit"
        );
        assert_eq!(
            pending_wire
                .lock()
                .unwrap()
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                .count(),
            7,
            "0xCC probes must still be pending on wire"
        );

        // Now deliver Round 1 0xCC refreshes onto wire -> Round 1 confirms and queues Round 2 0xCC
        // (must NOT commit after only 1 round!).
        assert_eq!(bus.deliver_wire(), 7);
        clock.advance(Duration::from_millis(2));
        drv.begin_control_release(10);
        drv.read_joint_states().unwrap();
        let dl10 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl10));
        let r10 = drv.mit_expiry_recover_budgeted(dl10, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r10,
            "recovery must NOT commit after only Round 1 0xCC while Round 2 0xCC stays queued in pending_wire"
        );
        assert_eq!(
            pending_wire
                .lock()
                .unwrap()
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
                .count(),
            7,
            "Round 2 0xCC probes must be queued strictly after Round 1 replies arrive"
        );

        // Now deliver Round 2 0xCC refreshes onto wire -> second consecutive state==0 confirms -> Ok(true)!
        assert_eq!(bus.deliver_wire(), 7);
        clock.advance(Duration::from_millis(2));
        drv.begin_control_release(11);
        drv.read_joint_states().unwrap();
        let dl11 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl11));
        let r11 = drv.mit_expiry_recover_budgeted(dl11, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(r11, "recovery must commit once both sequential post-barrier 0xCC rounds confirm state==0");
        assert!(inner.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())));
    }

    // (d) R2 Major 2: Dropped barrier REG_READ(RID_CTRL_MODE) reply & dropped 0xCC status refresh
    //     reply are retried after 50 ms (`REGISTER_REPLY_TIMEOUT`) and complete cleanly.
    {
        #[derive(Clone)]
        struct DropOnceReplyBus {
            inner: FakeBus,
            drop_reg_read_motor_once: Arc<Mutex<Option<u16>>>,
            drop_cc_motor_once: Arc<Mutex<Option<u16>>>,
        }

        impl CanTransport for DropOnceReplyBus {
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
                if frame.id == 0x7FF {
                    let mid = u16::from_le_bytes([frame.data[0], frame.data[1]]);
                    let drop_reg = frame.data[2] == damiao::REG_READ
                        && frame.data[3] == damiao::RID_CTRL_MODE
                        && self
                            .drop_reg_read_motor_once
                            .lock()
                            .unwrap()
                            .take_if(|id| *id == mid)
                            .is_some();
                    let drop_cc = frame.data[2] == 0xCC
                        && self
                            .drop_cc_motor_once
                            .lock()
                            .unwrap()
                            .take_if(|id| *id == mid)
                            .is_some();
                    if drop_reg || drop_cc {
                        self.inner.with(|s| {
                            let t = s.now();
                            s.tx_log.push(*frame);
                            s.tx_times.push(t);
                        });
                        return Ok(());
                    }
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
                self.inner.flush()
            }
            fn supports_bounded_flush(&self) -> bool {
                self.inner.supports_bounded_flush()
            }
            fn supports_nonblocking_rt(&self) -> bool {
                self.inner.supports_nonblocking_rt()
            }
            fn flush_is_noop(&self) -> bool {
                self.inner.flush_is_noop()
            }
        }

        // Subcase (d1): Drop 1 REG_READ(RID_CTRL_MODE) barrier reply for J4 (motor_id=4) once.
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
            let drop_reg = Arc::new(Mutex::new(None));
            let bus = DropOnceReplyBus {
                inner: inner.clone(),
                drop_reg_read_motor_once: Arc::clone(&drop_reg),
                drop_cc_motor_once: Arc::new(Mutex::new(None)),
            };
            let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
            let started_at = clock.now();
            for rel in 1..=3 {
                clock.advance(Duration::from_millis(25));
                drv.begin_control_release(rel);
                inner.with(|s| s.push_all_feedback());
                drv.read_joint_states().unwrap();
            }

            inner.clear_log();
            *drop_reg.lock().unwrap() = Some(4);
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(4);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
            let dl4 = clock.now() + Duration::from_millis(500);
            let mut gate = || Ok(());
            drv.set_tx_release_deadline(Some(dl4));
            let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
            drv.set_tx_release_deadline(None);
            assert!(!r4, "dropped J4 barrier reply must prevent premature commit");

            // Advance past 50 ms (`REGISTER_REPLY_TIMEOUT`) so J4 barrier read retries.
            clock.advance(Duration::from_millis(55));
            let mut finished = false;
            for rel in 5..=8 {
                if rel > 5 {
                    clock.advance(Duration::from_millis(5));
                }
                drv.begin_control_release(rel);
                drv.read_joint_states().unwrap();
                let dl = clock.now() + Duration::from_millis(500);
                drv.set_tx_release_deadline(Some(dl));
                let r = drv.mit_expiry_recover_budgeted(dl, started_at, &mut gate).unwrap();
                drv.set_tx_release_deadline(None);
                if r {
                    finished = true;
                    break;
                }
            }
            assert!(finished, "J4 barrier read retry after 50 ms timeout must complete recovery");
            let j4_barrier_reads = inner.with(|s| {
                s.tx_log
                    .iter()
                    .filter(|f| {
                        f.id == 0x7FF
                            && u16::from_le_bytes([f.data[0], f.data[1]]) == 4
                            && f.data[2] == damiao::REG_READ
                            && f.data[3] == damiao::RID_CTRL_MODE
                    })
                    .count()
            });
            assert_eq!(
                j4_barrier_reads, 2,
                "J4 barrier REG_READ(RID_CTRL_MODE) must be retried exactly once after 50 ms timeout"
            );
            assert!(inner.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())));
        }

        // Subcase (d2): Drop 1 post-barrier 0xCC refresh reply for J4 (motor_id=4) once.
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
            let drop_cc = Arc::new(Mutex::new(None));
            let bus = DropOnceReplyBus {
                inner: inner.clone(),
                drop_reg_read_motor_once: Arc::new(Mutex::new(None)),
                drop_cc_motor_once: Arc::clone(&drop_cc),
            };
            let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
            let started_at = clock.now();
            for rel in 1..=3 {
                clock.advance(Duration::from_millis(10));
                drv.begin_control_release(rel);
                inner.with(|s| s.push_all_feedback());
                drv.read_joint_states().unwrap();
            }

            inner.clear_log();
            *drop_cc.lock().unwrap() = Some(4);
            clock.advance(Duration::from_millis(10));
            drv.begin_control_release(4);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
            let dl4 = clock.now() + Duration::from_millis(500);
            let mut gate = || Ok(());
            drv.set_tx_release_deadline(Some(dl4));
            let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
            drv.set_tx_release_deadline(None);
            assert!(!r4, "release 4 runs ClearFault + Disable + Barrier (15 frames), pending 0xCC");

            clock.advance(Duration::from_millis(2));
            drv.begin_control_release(5);
            drv.read_joint_states().unwrap();
            let dl5 = clock.now() + Duration::from_millis(500);
            drv.set_tx_release_deadline(Some(dl5));
            let r5 = drv.mit_expiry_recover_budgeted(dl5, started_at, &mut gate).unwrap();
            drv.set_tx_release_deadline(None);
            assert!(!r5, "dropped J4 0xCC refresh reply must prevent commit on release 5");

            // Advance past 50 ms (`REGISTER_REPLY_TIMEOUT`) without injecting unsolicited J4 feedback,
            // so ONLY J4's retried 0xCC refresh can satisfy post-refresh causality. Because strict
            // `p2_tx_at > p1_ack_at` defers Round 2 when J4 is the sole Round 1 axis at rx_step == 0,
            // allow release 6 (Round 1 retry) + release 7 (Round 2 strictly after Round 1 reply).
            clock.advance(Duration::from_millis(55));
            let mut finished_d2 = false;
            for rel in 6..=7 {
                if rel > 6 {
                    clock.advance(Duration::from_millis(1));
                }
                drv.begin_control_release(rel);
                drv.read_joint_states().unwrap();
                let dl = clock.now() + Duration::from_millis(500);
                drv.set_tx_release_deadline(Some(dl));
                let r = drv.mit_expiry_recover_budgeted(dl, started_at, &mut gate).unwrap();
                drv.set_tx_release_deadline(None);
                if r {
                    finished_d2 = true;
                    break;
                }
            }
            assert!(finished_d2, "J4 0xCC retry after 50 ms timeout must complete recovery");
            let j4_cc_count = inner.with(|s| {
                s.tx_log
                    .iter()
                    .filter(|f| {
                        f.id == 0x7FF
                            && u16::from_le_bytes([f.data[0], f.data[1]]) == 4
                            && f.data[2] == 0xCC
                    })
                    .count()
            });
            assert_eq!(
                j4_cc_count, 3,
                "J4 post-barrier 0xCC must retry Round 1 once after 50 ms timeout and then complete Round 2 (3 total)"
            );
            assert!(inner.with(|s| s.motors.iter().all(|m| !m.enabled && m.state_override.is_none())));
        }
    }
}
