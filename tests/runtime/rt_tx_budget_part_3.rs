
#[test]
fn confirmed_handover_and_mit_fresh_status_obey_per_send_stop_gate_and_tx_budget() {
    // Part A: Stop raised during the FIRST confirmation refresh send in `write_modes_confirmed`
    // (`set_joint_modes_confirmed`) -> NO further refresh frames sent, fails closed with EstopInhibited.
    // Wrap `VirtualBus` to drop immediate feedback frames produced by the MIT hold frames for J1 & J2
    // so `write_modes_confirmed` enters its confirmation 0xCC refresh loop with `missing = [0, 1]`.
    struct DropHoldFeedbackBus {
        inner: VirtualBus,
        drop_mit_feedback_for: Vec<u32>,
    }
    impl CanTransport for DropHoldFeedbackBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
        fn supports_nonblocking_rt(&self) -> bool { true }
        fn supports_bounded_flush(&self) -> bool { true }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let rx_before = self.inner.with(|s| s.rx.len());
            let r = self.inner.transmit(frame);
            if self.drop_mit_feedback_for.contains(&frame.id)
                && frame.data != damiao::CMD_ENABLE
                && frame.data != damiao::CMD_DISABLE
                && frame.data != damiao::CMD_CLEAR_FAULTS
            {
                self.inner.with(|s| s.rx.truncate(rx_before));
            }
            r
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> { self.inner.receive_timestamped() }
        fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
    }

    let limits = b601_limits();
    let (vbus, _clock) = VirtualBus::new(&limits);
    let wrapper = DropHoldFeedbackBus { inner: vbus.clone(), drop_mit_feedback_for: vec![1, 2] };
    let mut d = DamiaoArmDriver::new_without_timeout_check(wrapper, vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    vbus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.set_torque(true).expect("enable");
    d.check_mapping_ranges();
    vbus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();

    let stops = StopRequests::new();
    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() });
    inner.attach_stop_requests(stops.clone());
    d.set_estop_gate(inner.estop_gate());

    let stops_hook = stops.clone();
    vbus.clear();
    vbus.with(|s| {
        s.on_tx = Some(Arc::new(move |_, frame| {
            if frame.id == 0x7FF && frame.data[2] == 0xCC {
                let _ = stops_hook.request();
            }
        }));
    });
    let mut mit_two = [JointMode::Position; 7];
    mit_two[0] = JointMode::Mit;
    mit_two[1] = JointMode::Mit;
    let err = d.set_joint_modes_confirmed(&mit_two, &targets_const(0.0)).unwrap_err();
    assert!(is_estop_inhibited(&err), "stop during first confirmation refresh must fail closed with EstopInhibited: {err:?}");
    let refreshes: Vec<_> = vbus.with(|s| {
        s.tx_log
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .copied()
            .collect()
    });
    assert_eq!(
        refreshes.len(),
        1,
        "stop raised during first confirmation refresh must send 0 further refresh frames: {refreshes:?}"
    );
    assert!(d.joint_modes_uncertain(), "aborted confirmed handover must leave modes uncertain");

    // Part B: Stop raised during FIRST refresh send in `mit_fresh_status` -> NO further refresh frames.
    let (mut d, bus, _) = enabled_driver();
    let stops = StopRequests::new();
    let mut inner = SupervisorInner::new(ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() });
    inner.attach_stop_requests(stops.clone());
    d.set_estop_gate(inner.estop_gate());
    let stops_hook = stops.clone();
    bus.clear();
    bus.with(|s| {
        s.on_tx = Some(Arc::new(move |_, frame| {
            if frame.id == 0x7FF && frame.data[2] == 0xCC {
                let _ = stops_hook.request();
            }
        }));
    });
    let err = d.mit_fresh_status().unwrap_err();
    assert!(
        err.contains(armd::driver::ESTOP_INHIBITED),
        "mit_fresh_status must stop on mid-loop stop: {err}"
    );
    let refreshes: Vec<_> = bus.with(|s| {
        s.tx_log
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .copied()
            .collect()
    });
    assert_eq!(
        refreshes.len(),
        1,
        "stop raised during first mit_fresh_status refresh must send 0 further refresh frames: {refreshes:?}"
    );

    // Part C: TX budget bounds BOTH non-pos-force holds in confirmed handover AND `mit_fresh_status`.
    let (mut d, bus, _) = enabled_driver();
    d.check_mapping_ranges();
    d.set_tx_budget(TxBudget { max_frames: 2, max_duration: ms(5), frame_max_age: ms(45) });
    bus.clear();
    let err = d.mit_fresh_status().unwrap_err();
    assert!(err.contains("TX budget exhausted"), "mit_fresh_status must respect TX budget: {err}");
    assert_eq!(
        bus.with(|s| s.tx_log.len()),
        2,
        "mit_fresh_status must stop after max_frames = 2"
    );

    // Non-pos-force confirmed handover with max_frames = 1 (room for CTRL_MODE but not its hold)
    // must send 0 frames and fail closed.
    let (mut d, bus, _) = enabled_driver();
    d.check_mapping_ranges();
    d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
    bus.clear();
    let mut mit_j4 = [JointMode::Position; 7];
    mit_j4[3] = JointMode::Mit;
    assert!(d.set_joint_modes_confirmed(&mit_j4, &targets_const(0.0)).is_err());
    assert!(
        bus.with(|s| s.tx_log.is_empty()),
        "confirmed handover for non-PF joint must respect TX budget (0 frames under max_frames=1): {:?}",
        bus.with(|s| s.tx_log.clone())
    );
}

#[test]
fn budget_1_completes_multi_joint_restore_readback_and_enable_within_deadline() {
    // Item 3a regression: with max_frames = 1 and a joint (J4 in MIT) needing CTRL_MODE + hold
    // frames alongside J7 PosForce restore + readback + pre-enable hold + 7 enable frames,
    // budget-limited restore frames are deferred (not marked unsent/failed), so enable completes
    // across several ticks within the existing deadline with <= 1 TX frame per poll.
    let limits = b601_limits();
    let (bus, clock) = VirtualBus::new(&limits);
    bus.with(|s| {
        s.motors[6].2 = -1.0;
    });
    let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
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
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    d.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    // Establish fresh feedback, enable once, switch J4 to MIT, then disable so J4 is stray (MIT)
    // and needs CTRL_MODE=POS_VEL + dual holds on the next enable alongside J7 PosForce!
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.set_torque(true).expect("initial enable");
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    let mut mit_j4 = [JointMode::Position; 7];
    mit_j4[3] = JointMode::Mit;
    d.set_joint_modes(&mit_j4, &targets_const(0.0)).expect("switch J4 to MIT");
    for step in 0..3 {
        if step > 0 {
            clock.advance(ms(10));
        }
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
    }
    d.set_torque(false).expect("disable while J4 is in MIT");
    // Refresh feedback (torque off, state 0, fresh <= 100 ms).
    d.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();

    // Admission invariant rejects max_frames = 1 for 7 motors (requires >= 8).
    d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
    bus.clear();
    assert!(matches!(
        d.begin_torque(true),
        Err(armd::driver::ArmDriverError::WatchdogBudgetInsufficient {
            max_frames: 1,
            required: 8
        })
    ));
    // Admit under valid max_frames = 8, then tighten to max_frames = 1 for polls.
    d.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
    let p = d.begin_torque(true).expect("begin_torque under valid max_frames=8 with stray MIT joint");
    assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
    assert!(
        bus.with(|s| s.tx_log.len()) <= 8,
        "begin_torque exceeded max_frames=8: {:?}",
        bus.with(|s| s.tx_log.clone())
    );
    d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });

    let mut confirmed = false;
    let mut saw_j4_ctrl_mode = false;
    let mut saw_j4_hold = false;
    let mut total_enables = 0usize;
    for step in 0..120 {
        let sent_prev = bus.with(|s| s.tx_log.clone());
        saw_j4_ctrl_mode |= sent_prev.iter().any(|f| {
            f.id == 0x7FF && f.data[0] == 4 && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_CTRL_MODE
        });
        saw_j4_hold |= sent_prev.iter().any(|f| f.id == 0x104);
        total_enables += sent_prev.iter().filter(|f| f.data == damiao::CMD_ENABLE).count();
        bus.clear();
        clock.advance(ms(1));
        match d.poll_torque(clock.now() + ms(5)).expect("poll_torque must defer, not fail, under max_frames=1") {
            armd::driver::TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed) => {
                let sent = bus.with(|s| s.tx_log.clone());
                assert!(sent.len() <= 1, "step {step} exceeded max_frames=1: {sent:?}");
                total_enables += sent.iter().filter(|f| f.data == damiao::CMD_ENABLE).count();
                confirmed = true;
                break;
            }
            armd::driver::TorqueProgress::Pending { .. } => {
                let sent = bus.with(|s| s.tx_log.clone());
                assert!(sent.len() <= 1, "step {step} exceeded max_frames=1: {sent:?}");
            }
            other => panic!("unexpected torque outcome: {other:?}"),
        }
    }
    assert!(confirmed, "healthy arm with stray MIT joint must complete enable across ticks under max_frames=1");
    assert!(saw_j4_ctrl_mode, "expected J4 CTRL_MODE=POS_VEL restore write");
    assert!(saw_j4_hold, "expected J4 POS_VEL hold frame during restore");
    assert_eq!(total_enables, 7, "all 7 motors enabled 1 frame per poll");
    assert!(d.is_enabled());
}

#[test]
fn carried_and_retried_j7_enable_fails_closed_when_j7_feedback_goes_stale() {
    // Helper wrapper supporting:
    // - dropping J7 0x307 / CMD_ENABLE / 0xCC replies (silent J7),
    // - delayed delivery of J7 0xCC refresh replies (e.g. 30-60 ms) to test causal verification
    //   across 20 ms releases.
    struct J7ScriptedBus {
        inner: VirtualBus,
        clock: MockClock,
        drop_j7_0x307: Arc<AtomicBool>,
        drop_j7_enable: Arc<AtomicBool>,
        drop_j7_refresh: Arc<AtomicBool>,
        j7_refresh_delay: Arc<Mutex<Duration>>,
        delayed_rx: Arc<Mutex<VecDeque<(Instant, CanFrame)>>>,
    }
    impl J7ScriptedBus {
        fn new(limits: &[DamiaoLimits]) -> (Self, VirtualBus, MockClock) {
            let (inner, clock) = VirtualBus::new(limits);
            let bus = Self {
                inner: inner.clone(),
                clock: clock.clone(),
                drop_j7_0x307: Arc::new(AtomicBool::new(false)),
                drop_j7_enable: Arc::new(AtomicBool::new(false)),
                drop_j7_refresh: Arc::new(AtomicBool::new(false)),
                j7_refresh_delay: Arc::new(Mutex::new(Duration::ZERO)),
                delayed_rx: Arc::new(Mutex::new(VecDeque::new())),
            };
            (bus, inner, clock)
        }
        fn release_due_delayed(&self) {
            let now = self.clock.now();
            let mut delayed = self.delayed_rx.lock().unwrap();
            let mut remaining = VecDeque::new();
            while let Some((due_at, frame)) = delayed.pop_front() {
                if due_at <= now {
                    self.inner.with(|s| s.rx.push_back((frame, Some(due_at))));
                } else {
                    remaining.push_back((due_at, frame));
                }
            }
            *delayed = remaining;
        }
    }
    impl CanTransport for J7ScriptedBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
        fn supports_nonblocking_rt(&self) -> bool { true }
        fn supports_bounded_flush(&self) -> bool { true }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let rx_before = self.inner.with(|s| s.rx.len());
            let r = self.inner.transmit(frame);
            let is_j7_refresh = frame.id == 0x7FF
                && frame.data[2] == 0xCC
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 7;
            let is_j7_enable = frame.id == 7 && frame.data == damiao::CMD_ENABLE;
            let is_j7_307 = frame.id == 0x307;
            if (is_j7_307 && self.drop_j7_0x307.load(Ordering::SeqCst))
                || (is_j7_enable && self.drop_j7_enable.load(Ordering::SeqCst))
                || (is_j7_refresh && self.drop_j7_refresh.load(Ordering::SeqCst))
            {
                self.inner.with(|s| s.rx.truncate(rx_before));
            } else if is_j7_refresh {
                let delay = *self.j7_refresh_delay.lock().unwrap();
                if !delay.is_zero() {
                    let due_at = self.clock.now() + delay;
                    let popped: Vec<CanFrame> = self.inner.with(|s| {
                        let mut out = Vec::new();
                        while s.rx.len() > rx_before {
                            if let Some((f, _)) = s.rx.pop_back() {
                                out.push(f);
                            }
                        }
                        out.reverse();
                        out
                    });
                    let mut delayed = self.delayed_rx.lock().unwrap();
                    for f in popped {
                        delayed.push_back((due_at, f));
                    }
                }
            }
            r
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.release_due_delayed();
            self.inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            self.release_due_delayed();
            self.inner.receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
    }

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
    let limits = b601_limits();

    // Part A: Silent J7 on carried initial CMD_ENABLE (under tight TX budget) whose J7 feedback
    // ages > 100 ms MUST attempt bounded 0xCC refresh, NEVER transmit stale J7 CMD_ENABLE, and
    // fail closed with PosForceFeedbackStaleBeforeTransmit.
    {
        let (bus_wrap, vbus, clock) = J7ScriptedBus::new(&limits);
        vbus.with(|s| { s.motors[6].2 = -1.0; });
        let drop_307 = bus_wrap.drop_j7_0x307.clone();
        let drop_cc = bus_wrap.drop_j7_refresh.clone();
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus_wrap, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_pos_force(make_pf())
            .unwrap();
        d.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();

        d.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
        drop_307.store(true, Ordering::SeqCst);
        let _ = d.begin_torque(true).expect("begin");
        d.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
        let mut saw_pre_enable_hold = vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307));
        for _ in 0..10 {
            if saw_pre_enable_hold {
                break;
            }
            vbus.clear();
            clock.advance(ms(1));
            let p = d.poll_torque(clock.now() + ms(5)).expect("poll before hold");
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
                saw_pre_enable_hold = true;
                break;
            }
        }
        assert!(saw_pre_enable_hold, "expected 0x307 pre-enable hold before carried enable");

        // Silence J7 0xCC refreshes and advance across 20 ms releases past 100 ms J7 feedback age.
        drop_cc.store(true, Ordering::SeqCst);
        vbus.with(|s| s.rx.clear());
        clock.advance(ms(105));
        vbus.clear();
        d.set_tx_budget(TxBudget::default());

        let mut saw_j7_cc = false;
        let mut final_err = None;
        for step in 0..8 {
            if step > 0 {
                clock.advance(ms(20));
            }
            match d.poll_torque(clock.now() + ms(5)) {
                Ok(armd::driver::TorqueProgress::Pending { .. }) => {
                    saw_j7_cc |= vbus.with(|s| {
                        s.tx_log.iter().any(|f| {
                            f.id == 0x7FF
                                && f.data[2] == 0xCC
                                && u16::from_le_bytes([f.data[0], f.data[1]]) == 7
                        })
                    });
                    assert!(
                        !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)),
                        "stale carried J7 enable frame MUST NOT be transmitted while J7 is silent"
                    );
                }
                Err(e) => {
                    final_err = Some(e);
                    break;
                }
                Ok(other) => panic!("silent J7 must not confirm enable: {other:?}"),
            }
        }
        assert!(saw_j7_cc, "expected bounded J7 0xCC refresh attempt before failing closed");
        let err = final_err.expect("silent J7 carried enable must fail closed");
        assert!(
            matches!(err, ArmDriverError::PosForceFeedbackStaleBeforeTransmit { joint: 6 }),
            "silent carried stale J7 enable must fail closed with PosForceFeedbackStaleBeforeTransmit: {err:?}"
        );
        assert!(
            !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)),
            "stale carried J7 enable frame MUST NOT be transmitted: {:?}",
            vbus.with(|s| s.tx_log.clone())
        );
        assert!(!d.torque_transition_pending() && !d.is_enabled());
    }

    // Part B: Silent J7 on retried CMD_ENABLE (at 75 ms retry after initial J7 enable reply was
    // lost) when J7 feedback aged > 100 ms MUST try 0xCC refresh, NEVER retransmit stale J7
    // CMD_ENABLE, and fail closed with PosForceFeedbackStaleBeforeTransmit.
    {
        let (bus_wrap, vbus, clock2) = J7ScriptedBus::new(&limits);
        vbus.with(|s| { s.motors[6].2 = -1.0; });
        let drop_307 = bus_wrap.drop_j7_0x307.clone();
        let drop_en = bus_wrap.drop_j7_enable.clone();
        let drop_cc = bus_wrap.drop_j7_refresh.clone();
        let mut d2 = DamiaoArmDriver::new_without_timeout_check(bus_wrap, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_pos_force(make_pf())
            .unwrap();
        d2.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d2.read_joint_states().unwrap();
        clock2.advance(ms(40));
        drop_307.store(true, Ordering::SeqCst);
        drop_en.store(true, Ordering::SeqCst);
        drop_cc.store(true, Ordering::SeqCst);
        let _ = d2.begin_torque(true).expect("begin");
        let mut saw_enable_batch = false;
        for _ in 0..10 {
            clock2.advance(ms(1));
            let p = d2.poll_torque(clock2.now() + ms(5)).expect("poll to enable");
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)) {
                saw_enable_batch = true;
                break;
            }
        }
        assert!(saw_enable_batch, "expected initial J7 CMD_ENABLE while J7 feedback is still fresh");
        vbus.with(|s| s.rx.retain(|(f, _)| f.id != 0x17));
        clock2.advance(ms(76));
        vbus.clear();

        let mut saw_j7_cc = false;
        let mut final_err = None;
        for step in 0..8 {
            if step > 0 {
                clock2.advance(ms(20));
            }
            match d2.poll_torque(clock2.now() + ms(5)) {
                Ok(armd::driver::TorqueProgress::Pending { .. }) => {
                    saw_j7_cc |= vbus.with(|s| {
                        s.tx_log.iter().any(|f| {
                            f.id == 0x7FF
                                && f.data[2] == 0xCC
                                && u16::from_le_bytes([f.data[0], f.data[1]]) == 7
                        })
                    });
                    assert!(
                        !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)),
                        "stale retried J7 enable MUST NOT be transmitted while silent"
                    );
                }
                Err(e) => {
                    final_err = Some(e);
                    break;
                }
                Ok(other) => panic!("silent J7 retry must not confirm: {other:?}"),
            }
        }
        assert!(saw_j7_cc, "expected bounded J7 0xCC refresh attempt on stale retry");
        let err2 = final_err.expect("silent retried J7 enable must fail closed");
        assert!(
            matches!(err2, ArmDriverError::PosForceFeedbackStaleBeforeTransmit { joint: 6 }),
            "retried J7 enable after feedback aged > 100 ms must fail closed when silent: {err2:?}"
        );
        assert!(
            !vbus.with(|s| s.tx_log.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)),
            "stale retried J7 enable frame MUST NOT be transmitted: {:?}",
            vbus.with(|s| s.tx_log.clone())
        );
        assert!(!d2.torque_transition_pending() && !d2.is_enabled());
    }

    // Part C: Carried initial J7 enable across 20 ms releases with constrained TX (max_frames=2)
    // and delayed J7 0xCC refresh replies (30 ms and 60 ms). Poll transmission alone MUST NOT
    // transmit J7 CMD_ENABLE; once the verified post-boundary reply arrives, J7 CMD_ENABLE
    // revalidates and transmits in that SAME release, and enable succeeds!
    for reply_delay_ms in [30u64, 60u64] {
        let (bus_wrap, vbus, clock3) = J7ScriptedBus::new(&limits);
        vbus.with(|s| {
            s.motors[6].2 = -1.0;
            // Pre-configure J7 in PosForce so enable goes straight to readback -> 0x307 -> enable.
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let drop_307 = bus_wrap.drop_j7_0x307.clone();
        let delay_slot = bus_wrap.j7_refresh_delay.clone();
        let mut d3 = DamiaoArmDriver::new_without_timeout_check(bus_wrap, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_pos_force(make_pf())
            .unwrap();
        d3.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d3.read_joint_states().unwrap();

        // Age J7 to 40 ms before begin_torque (within pre-enable freshen threshold) and +40 ms once
        // Readback sends REG_READ (still <= 85 ms readback freshness margin and < 50 ms readback
        // timeout), so pre-enable 0x307 succeeds with dropped reply and send_enable() starts at
        // elapsed = 0 ms with J7 age ~83 ms, crossing 100 ms on the first 20 ms carried release.
        clock3.advance(ms(40));
        drop_307.store(true, Ordering::SeqCst);
        *delay_slot.lock().unwrap() = ms(reply_delay_ms);
        d3.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
        let _ = d3.begin_torque(true).expect("begin");
        d3.set_tx_budget(TxBudget { max_frames: 1, max_duration: ms(5), frame_max_age: ms(45) });
        let mut saw_pre_enable_hold = vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307));
        let mut aged_for_carry = vbus.with(|s| {
            s.tx_accepted
                .iter()
                .any(|f| f.id == 0x7FF && f.data[0] == 7 && f.data[2] == damiao::REG_READ)
        });
        if aged_for_carry && !saw_pre_enable_hold {
            clock3.advance(ms(32));
        }
        for _ in 0..10 {
            if saw_pre_enable_hold {
                break;
            }
            vbus.clear();
            clock3.advance(ms(1));
            let p = d3.poll_torque(clock3.now() + ms(5)).expect("poll before hold");
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            if !aged_for_carry
                && vbus.with(|s| {
                    s.tx_accepted
                        .iter()
                        .any(|f| f.id == 0x7FF && f.data[0] == 7 && f.data[2] == damiao::REG_READ)
                })
            {
                aged_for_carry = true;
                clock3.advance(ms(32));
            }
            if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
                saw_pre_enable_hold = true;
                break;
            }
        }
        assert!(saw_pre_enable_hold, "delay={reply_delay_ms}ms: expected 0x307 pre-enable hold");

        // Switch to constrained TX (max_frames = 2 per 20 ms release).
        d3.set_tx_budget(TxBudget { max_frames: 2, max_duration: ms(5), frame_max_age: ms(45) });
        let mut cc_sent_at: Option<Instant> = None;
        let mut j7_enable_sent_at: Option<Instant> = None;
        let mut confirmed = false;
        for _step in 0..12 {
            vbus.clear();
            clock3.advance(ms(20));
            let now = clock3.now();
            match d3.poll_torque(now + ms(5)).expect("poll during delayed refresh must not fail") {
                armd::driver::TorqueProgress::Pending { .. } => {
                    let sent_cc = vbus.with(|s| {
                        s.tx_accepted.iter().any(|f| {
                            f.id == 0x7FF
                                && f.data[2] == 0xCC
                                && u16::from_le_bytes([f.data[0], f.data[1]]) == 7
                        })
                    });
                    let sent_j7_en = vbus.with(|s| {
                        s.tx_accepted.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)
                    });
                    if sent_cc && cc_sent_at.is_none() {
                        cc_sent_at = Some(now);
                        assert!(
                            !sent_j7_en,
                            "delay={reply_delay_ms}ms: 0xCC transmit alone must NEVER allow J7 CMD_ENABLE in same release"
                        );
                    }
                    if sent_j7_en && j7_enable_sent_at.is_none() {
                        let cc_t = cc_sent_at.expect("J7 CMD_ENABLE must follow 0xCC refresh");
                        assert!(
                            now.saturating_duration_since(cc_t) >= ms(reply_delay_ms),
                            "delay={reply_delay_ms}ms: J7 CMD_ENABLE sent before delayed 0xCC reply arrived"
                        );
                        j7_enable_sent_at = Some(now);
                    }
                }
                armd::driver::TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed) => {
                    confirmed = true;
                    break;
                }
                other => panic!("unexpected torque progress: {other:?}"),
            }
        }
        assert!(cc_sent_at.is_some(), "delay={reply_delay_ms}ms: expected J7 0xCC refresh");
        let cc_t = cc_sent_at.unwrap();
        let en_t = j7_enable_sent_at.expect("expected J7 CMD_ENABLE after fresh reply");
        // Verify J7 CMD_ENABLE went out on the EXACT release that accepted the delayed reply
        // (first 20 ms tick >= cc_t + reply_delay_ms).
        let expected_accept_offset = reply_delay_ms.div_ceil(20) * 20;
        assert_eq!(
            en_t.saturating_duration_since(cc_t),
            ms(expected_accept_offset),
            "delay={reply_delay_ms}ms: J7 CMD_ENABLE must transmit in the exact release accepting the fresh reply"
        );
        assert!(confirmed && d3.is_enabled(), "delay={reply_delay_ms}ms: enable must succeed after verified refresh");
    }

    // Part D: Retried J7 enable across 20 ms releases with delayed 40 ms J7 0xCC refresh reply -> MUST succeed.
    {
        let (bus_wrap, vbus, clock4) = J7ScriptedBus::new(&limits);
        vbus.with(|s| {
            s.motors[6].2 = -1.0;
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let drop_307 = bus_wrap.drop_j7_0x307.clone();
        let drop_en = bus_wrap.drop_j7_enable.clone();
        let delay_slot = bus_wrap.j7_refresh_delay.clone();
        let mut d4 = DamiaoArmDriver::new_without_timeout_check(bus_wrap, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_pos_force(make_pf())
            .unwrap();
        d4.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d4.read_joint_states().unwrap();

        // Age J7 to 40 ms before begin_torque (within pre-enable freshen threshold) and +25 ms on
        // J7 REG_READ (age ~65 ms <= 85 ms readback margin), so initial CMD_ENABLE sends fresh with
        // dropped reply and by the 40 ms tick (after 25 ms retry cursor) J7 age is > 100 ms.
        clock4.advance(ms(40));
        drop_307.store(true, Ordering::SeqCst);
        drop_en.store(true, Ordering::SeqCst);
        *delay_slot.lock().unwrap() = ms(40);
        d4.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
        let _ = d4.begin_torque(true).expect("begin");
        d4.set_tx_budget(TxBudget { max_frames: 7, max_duration: ms(5), frame_max_age: ms(45) });
        let mut saw_initial_j7 = false;
        let mut aged_for_retry = false;
        for _ in 0..10 {
            clock4.advance(ms(1));
            let p = d4.poll_torque(clock4.now() + ms(5)).expect("poll to initial enable");
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            if !aged_for_retry
                && vbus.with(|s| {
                    s.tx_accepted
                        .iter()
                        .any(|f| f.id == 0x7FF && f.data[0] == 7 && f.data[2] == damiao::REG_READ)
                })
            {
                aged_for_retry = true;
                clock4.advance(ms(25));
            }
            if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 7 && f.data == damiao::CMD_ENABLE)) {
                saw_initial_j7 = true;
                break;
            }
        }
        assert!(saw_initial_j7, "expected initial J7 CMD_ENABLE");
        // Allow the retried J7 CMD_ENABLE to get its confirmation reply once refreshed.
        drop_en.store(false, Ordering::SeqCst);
        d4.set_tx_budget(TxBudget { max_frames: 2, max_duration: ms(5), frame_max_age: ms(45) });

        let mut saw_retry_cc = false;
        let mut confirmed = false;
        for _ in 0..10 {
            vbus.clear();
            clock4.advance(ms(20));
            match d4.poll_torque(clock4.now() + ms(5)).expect("poll during retried J7 refresh") {
                armd::driver::TorqueProgress::Pending { .. } => {
                    saw_retry_cc |= vbus.with(|s| {
                        s.tx_accepted.iter().any(|f| {
                            f.id == 0x7FF
                                && f.data[2] == 0xCC
                                && u16::from_le_bytes([f.data[0], f.data[1]]) == 7
                        })
                    });
                }
                armd::driver::TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed) => {
                    confirmed = true;
                    break;
                }
                other => panic!("unexpected outcome: {other:?}"),
            }
        }
        assert!(saw_retry_cc, "expected bounded J7 0xCC refresh during retried enable");
        assert!(confirmed && d4.is_enabled(), "retried J7 enable must succeed after verified 40 ms refresh");
    }

    // Part E: Fair J7 TX scheduling — a carried J7 enable MUST NOT starve behind earlier joints
    // across more than one release when TX budget allows.
    {
        let (vbus, clock5) = VirtualBus::new(&limits);
        vbus.with(|s| {
            s.motors[6].2 = -1.0;
            s.motors[6].4 = damiao::CTRL_MODE_POS_FORCE;
        });
        let mut d5 = DamiaoArmDriver::new_without_timeout_check(vbus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap()
            .with_gripper_pos_force(make_pf())
            .unwrap();
        d5.read_joint_states().unwrap();
        vbus.with(|s| s.push_all_feedback());
        d5.read_joint_states().unwrap();
        d5.set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(5), frame_max_age: ms(45) });
        let _ = d5.begin_torque(true).expect("begin");
        d5.set_tx_budget(TxBudget { max_frames: 2, max_duration: ms(5), frame_max_age: ms(45) });
        let mut saw_pre_enable_hold = false;
        for _ in 0..10 {
            vbus.clear();
            clock5.advance(ms(1));
            let p = d5.poll_torque(clock5.now() + ms(5)).expect("poll before hold");
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            if vbus.with(|s| s.tx_accepted.iter().any(|f| f.id == 0x307)) {
                saw_pre_enable_hold = true;
                break;
            }
        }
        assert!(saw_pre_enable_hold);
        // On the VERY NEXT release (carrying J2..J7), J7 MUST transmit first (never starved behind J2..J6).
        vbus.clear();
        clock5.advance(ms(20));
        let _ = d5.poll_torque(clock5.now() + ms(5)).expect("next release after carried J7");
        let sent_ids: Vec<u32> = vbus.with(|s| {
            s.tx_accepted
                .iter()
                .filter(|f| f.data == damiao::CMD_ENABLE)
                .map(|f| f.id)
                .collect()
        });
        assert_eq!(
            sent_ids.first().copied(),
            Some(7),
            "carried J7 enable must be prioritized on the next release instead of starving behind earlier joints: {sent_ids:?}"
        );
    }
}

/// Partition `dm_section` into `(outside_send_compact, send_body_compact)` after blanking
/// comments/literals via the shared lexical cleaner and removing all ASCII whitespace so
/// multi-line calls such as `self.can\n    .transmit(&frame)` or `CanTransport::\n    transmit(...)`
/// are always caught.
fn partition_damiao_send_body_compact(dm_section: &str) -> (String, String) {
    let clean = source_scan::blank_rust_comments_and_literals(dm_section);
    let send_matches: Vec<usize> = clean.match_indices("fn send(").map(|(idx, _)| idx).collect();
    assert_eq!(
        send_matches.len(),
        1,
        "expected exactly one `fn send(` definition in DamiaoArmDriver, found {}",
        send_matches.len()
    );
    let send_start = send_matches[0];
    let body_open = clean[send_start..]
        .find('{')
        .map(|rel| send_start + rel)
        .expect("fn send body opening brace");
    let mut depth = 0usize;
    let mut body_end = None;
    for (rel, ch) in clean[body_open..].char_indices() {
        match ch {
            '{' => depth += 1,
            '}' => {
                depth -= 1;
                if depth == 0 {
                    body_end = Some(body_open + rel);
                    break;
                }
            }
            _ => {}
        }
    }
    let body_end = body_end.expect("fn send body closing brace");
    let send_body = &clean[body_open..=body_end];
    let outside = format!("{}{}", &clean[..send_start], &clean[body_end + 1..]);
    let compact = |s: &str| -> String { s.chars().filter(|c| !c.is_ascii_whitespace()).collect() };
    (compact(&outside), compact(send_body))
}

/// Source-level TX chokepoint scanner for `DamiaoArmDriver`.
///
/// Threat model: guards against accidental regressions in ordinary code, not adversarial source;
/// no new parser dependency.
#[test]
fn damiao_has_single_can_transmit_chokepoint_in_driver_rs() {
    // Self-check: verify the whitespace/comment normalizer catches multi-line `.transmit(` and
    // UFCS `::transmit(` splits while ignoring comments and string literals.
    let synthetic_split = r#"
        impl Foo {
            // self.can.transmit(&commented_out);
            /* self.can
                .transmit(&block_commented); */
            fn send(&mut self) {
                let _s = "self.can.transmit(&in_string)";
                self.can
                    .transmit(&frame);
            }
            fn sneaky_dot(&mut self) {
                self
                    .can
                    .transmit(&bad);
            }
            fn sneaky_ufcs(&mut self) {
                CanTransport::
                    transmit(&mut self.can, &bad);
            }
        }
    "#;
    let (syn_out, syn_in) = partition_damiao_send_body_compact(synthetic_split);
    assert_eq!(syn_in.matches(".transmit(").count(), 1);
    assert_eq!(syn_out.matches(".transmit(").count(), 1, "must catch multi-line .transmit(: {syn_out}");
    assert_eq!(syn_out.matches("::transmit(").count(), 1, "must catch multi-line ::transmit(: {syn_out}");

    fn assert_damiao_single_chokepoint(files: &[(String, String)]) {
        const NON_DAMIAO_TRANSMIT_IMPL_TYPES: &[&str] = &[
            "RobStrideArmDriver",
            "FashionStarArmDriver",
            "FeetechArmDriver",
            "SimArmDriver",
            "SocketCanTransport",
            "SlcanTransport",
            "MockCanTransport",
        ];
        let (corpus, test_only) = source_scan::build_production_corpus(files);
        assert!(
            test_only.contains("driver/tx_chokepoint_tests.rs"),
            "driver/tx_chokepoint_tests.rs must be included solely via #[cfg(test)] mod declarations"
        );
        let mut dm_section = String::new();
        for (rel, prod) in &corpus {
            let (dm_impls, mut rem) = source_scan::extract_impl_blocks_for_type(prod, "DamiaoArmDriver");
            dm_section.push_str(&dm_impls);
            for non_dm_ty in NON_DAMIAO_TRANSMIT_IMPL_TYPES {
                rem = source_scan::extract_impl_blocks_for_type(&rem, non_dm_ty).1;
            }
            let rem_compact: String = rem.chars().filter(|c| !c.is_ascii_whitespace()).collect();
            assert_eq!(
                rem_compact.matches(".transmit(").count(),
                0,
                "production file src/{rel} has `.transmit(` outside DamiaoArmDriver::send and allowed non-Damiao driver/transport impls"
            );
            assert_eq!(
                rem_compact.matches("::transmit(").count(),
                0,
                "production file src/{rel} has UFCS `::transmit(` outside DamiaoArmDriver::send and allowed non-Damiao driver/transport impls"
            );
        }
        assert!(!dm_section.is_empty(), "expected DamiaoArmDriver impl blocks in production corpus");
        let (outside_compact, send_compact) = partition_damiao_send_body_compact(&dm_section);

        assert_eq!(outside_compact.matches(".transmit(").count(), 0, "DamiaoArmDriver must have ZERO `.transmit(` calls outside `fn send`");
        assert_eq!(outside_compact.matches("::transmit(").count(), 0, "DamiaoArmDriver must have ZERO `::transmit(` UFCS calls outside `fn send`");
        assert_eq!(send_compact.matches(".transmit(").count(), 1, "DamiaoArmDriver::send must contain EXACTLY ONE `.transmit(` call");
        assert_eq!(send_compact.matches("::transmit(").count(), 0, "DamiaoArmDriver::send must not contain UFCS `::transmit(` calls");
        assert!(send_compact.contains("self.can.transmit(&frame)"), "DamiaoArmDriver::send must transmit via `self.can.transmit(&frame)`");

        for forbidden in [
            "fn transmit_instrumented", "fn transmit_budgeted_gated", "fn transmit_checked",
            "fn tx_mit_gated", "fn transmit_with_retry_gated", "fn transmit_with_retry", "fn retransmit(",
        ] {
            assert!(!dm_section.contains(forbidden), "forbidden legacy/raw TX helper `{forbidden}` found in DamiaoArmDriver");
        }
    }

    let src_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut paths = Vec::new();
    source_scan::collect_rs_files(&src_root, &mut paths);
    let files: Vec<(String, String)> = paths
        .iter()
        .map(|p| (p.strip_prefix(&src_root).unwrap().to_string_lossy().replace('\\', "/"), std::fs::read_to_string(p).unwrap()))
        .collect();
    assert_damiao_single_chokepoint(&files);

    // Negative fixtures:
    // 1. Split-line ungated `#[path = "..."]` + `mod ...;`
    let mut bad_split_path = files.clone();
    bad_split_path.push(("driver/leak_mod.rs".into(), "#[\n  path =\n    \"tx_chokepoint_tests.rs\"\n]\nmod\n  leak\n;".into()));
    assert!(std::panic::catch_unwind(|| assert_damiao_single_chokepoint(&bad_split_path)).is_err(), "must reject split-line ungated #[path] include");
    // 2. `#[cfg_attr(any(), cfg(test))]` gate counts as production (not test-only)
    let mut bad_cfg_attr = files.clone();
    bad_cfg_attr.push(("driver/leak_cfg_attr.rs".into(), "#[cfg_attr(any(), cfg(test))]\n#[path = \"tx_chokepoint_tests.rs\"]\nmod leak;".into()));
    assert!(std::panic::catch_unwind(|| assert_damiao_single_chokepoint(&bad_cfg_attr)).is_err(), "must treat #[cfg_attr(any(), cfg(test))] as production");
    // 3. `/* { */` inside a `#[cfg(test)] mod` must NOT hide following production code
    let mut bad_comment_brace = files.clone();
    bad_comment_brace.push(("driver/can_servo/brace_hide.rs".into(), "#[cfg(test)]\nmod t {\n    /* { */\n}\nfn sneaky(c: &mut impl CanTransport, f: &CanFrame) { let _ = c.transmit(f); }".into()));
    assert!(std::panic::catch_unwind(|| assert_damiao_single_chokepoint(&bad_comment_brace)).is_err(), "/* {{ */ inside #[cfg(test)] mod must not hide following production transmit");
    // 4. `DamiaoArmDriver` impl hidden in `robstride/`
    let mut bad_rs = files.clone();
    if let Some((_, s)) = bad_rs.iter_mut().find(|(r, _)| r == "driver/can_servo/robstride/legacy.rs") {
        s.push_str("\nimpl<C: CanTransport> DamiaoArmDriver<C> { fn sneaky(&mut self, f: &CanFrame) { let _ = self.can.transmit(f); } }\n");
    }
    assert!(std::panic::catch_unwind(|| assert_damiao_single_chokepoint(&bad_rs)).is_err(), "must catch DamiaoArmDriver impl hidden in robstride/");
    // 5. Free fn calling transmit in `src/driver/can_servo/**`
    let mut bad_free_fn = files.clone();
    bad_free_fn.push(("driver/can_servo/free_tx.rs".into(), "fn sneaky_free(c: &mut impl CanTransport, f: &CanFrame) { let _ = c.transmit(f); }".into()));
    assert!(std::panic::catch_unwind(|| assert_damiao_single_chokepoint(&bad_free_fn)).is_err(), "must catch free fn transmit in src/driver/can_servo/**");
    // 6. UFCS `::transmit(` in `DamiaoArmDriver` impl
    let mut bad_ufcs = files;
    bad_ufcs.push(("driver/bus_servo/injected_dm.rs".into(), "impl<C: CanTransport> DamiaoArmDriver<C> { fn sneaky(&mut self, f: &CanFrame) { let _ = CanTransport::transmit(&mut self.can, f); } }".into()));
    assert!(std::panic::catch_unwind(|| assert_damiao_single_chokepoint(&bad_ufcs)).is_err(), "must catch UFCS ::transmit( in DamiaoArmDriver impl");
}

#[test]
fn production_sim_socket_sends_have_explicit_boundaries() {
    let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut paths = vec![src.join("sim_driver.rs")];
    source_scan::collect_rs_files(&src.join("sim_driver"), &mut paths);
    let files: Vec<_> = paths
        .into_iter()
        .map(|path| {
            let rel = path.strip_prefix(&src).unwrap().to_str().unwrap().to_owned();
            (rel, std::fs::read_to_string(path).unwrap())
        })
        .collect();
    let (corpus, _) = source_scan::build_production_corpus(&files);

    const RAW: &str = "libc::send(socket.as_raw_fd(),bytes.as_ptr().cast(),bytes.len(),libc::MSG_DONTWAIT)";
    const HOST_SEND: &str = "fn send_nonblocking(socket: &UdpSocket, bytes: &[u8]) ->";
    const WASM_SEND: &str = "fn send_nonblocking(socket: &UdpSocket, bytes: &[u8]) {";
    const RX: &str = "fn receiver_loop(";
    const HELLO: &str = "fn connect_state(";
    const OWNER: &str = "fn submit_owner_datagram(";
    const OWNER_SEND: &str = "send_nonblocking(&self.socket,bytes)";

    for (path, source) in corpus {
        let allowed: &[(&str, &str)] = match path.as_str() {
            "sim_driver.rs" => &[
                (HOST_SEND, "nonblocking UDP primitive"),
                (WASM_SEND, "nonblocking UDP primitive"),
                (RX, "RX keepalive permit"),
            ],
            "sim_driver/protocol.rs" => &[(HELLO, "pre-RT bootstrap")],
            "sim_driver/rt_adapter.rs" => &[(OWNER, "owner grant boundary")],
            _ => &[],
        };
        let (outside, bodies) = source_scan::partition_allowlisted_fns_compact(&source, allowed);
        assert_no_sim_socket_sends(&outside, &path);
        for (function, mut body) in bodies {
            let calls: &[&str] = match function {
                HOST_SEND | WASM_SEND => &[RAW],
                RX => &["&&writer.begin_rx_write(){ifsend_nonblocking(&socket,&keepalive)"],
                HELLO => &["socket.send(&hello)"],
                OWNER => &[OWNER_SEND, OWNER_SEND],
                _ => unreachable!(),
            };
            for call in calls {
                let start = body.find(call).unwrap_or_else(|| panic!("missing {call} in {path}::{function}"));
                body.replace_range(start..start + call.len(), "");
            }
            assert_no_sim_socket_sends(&body, &format!("{path}::{function}"));
        }
    }
}

fn assert_no_sim_socket_sends(source: &str, location: &str) {
    for call in [".send(", ".send_to(", "::send(", "::send_to(", "send_nonblocking("] {
        assert!(!source.contains(call), "unexpected {call} in {location}");
    }
}
