
armd::memory_rt_ext!(WakeProbeDriver);

impl ArmDriver for WakeProbeDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }
    fn clock_now(&self) -> Instant {
        self.clock.now()
    }
    fn enable_state(&self) -> EnableState {
        if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }
    fn is_feedback_valid(&self) -> bool {
        true
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let now = self.clock.now();
        self.rx_at
            .iter()
            .map(|t| t.map(|t| now.saturating_duration_since(t)))
            .collect()
    }
    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        self.rx_at.clone()
    }
    fn feedback_seqs(&self) -> Vec<u64> {
        self.seqs.clone()
    }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        self.rx_at.clone()
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        let now = self.clock.now();
        out.clear();
        out.extend(
            self.rx_at
                .iter()
                .map(|t| t.map(|t| now.saturating_duration_since(t))),
        );
    }
    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        let now = self.clock.now();
        self.rx_at.len() == dof
            && self
                .rx_at
                .iter()
                .all(|t| t.is_some_and(|t| now.saturating_duration_since(t) <= max_age))
    }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        let now = self.clock.now();
        out.clear();
        out.extend(
            self.rx_at
                .iter()
                .map(|t| t.map(|t| now.saturating_duration_since(t).as_millis() as u64)),
        );
    }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.extend_from_slice(&self.rx_at);
    }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        out.extend_from_slice(&self.seqs);
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.extend_from_slice(&self.rx_at);
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(7);
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let now = self.clock.now();
        out.clear();
        for i in 0..7 {
            out.push(JointState {
                position: self.q[i],
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            });
            self.rx_at[i] = Some(now);
            self.seqs[i] += 1;
        }
        Ok(())
    }
    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _deadline: Instant,
        _max_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.read_joint_states_into(out)?;
        Ok((7, false))
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        for (i, t) in targets.iter().enumerate().take(7) {
            self.q[i] = t.position;
        }
        Ok(())
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        self.enabled = enable;
        Ok(())
    }
    fn begin_torque_budgeted(
        &mut self,
        _enable: bool,
        _max_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        Ok(TorqueProgress::Pending {
            wake: self.clock.now() + self.wake_offset,
        })
    }
    fn poll_torque_budgeted(
        &mut self,
        _deadline: Instant,
        _max_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if self.pending_polls_left > 1 {
            self.pending_polls_left -= 1;
            Ok(TorqueProgress::Pending {
                wake: self.clock.now() + self.wake_offset,
            })
        } else {
            self.pending_polls_left = 0;
            self.enabled = true;
            Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
        }
    }
    fn abort_enable(&mut self) {
        self.pending_polls_left = 0;
    }
    fn torque_transition_pending(&self) -> bool {
        self.pending_polls_left > 0
    }
}

#[test]
fn sub_release_budget_configurable_margin_and_single_wake_bound() {
    // 1. Env parser validation (default 4 ms at 50 Hz, custom >= 4 ms, fail-closed on < 4 ms / invalid).
    assert_eq!(
        parse_sub_release_margin_ms(None, RELEASE_PERIOD).unwrap(),
        Duration::from_millis(4)
    );
    assert_eq!(
        parse_sub_release_margin_ms(Some("4"), RELEASE_PERIOD).unwrap(),
        Duration::from_millis(4)
    );
    assert_eq!(
        parse_sub_release_margin_ms(Some("6"), RELEASE_PERIOD).unwrap(),
        Duration::from_millis(6)
    );
    assert!(
        parse_sub_release_margin_ms(Some("0"), RELEASE_PERIOD).is_err(),
        "ARMD_SUB_RELEASE_MARGIN_MS=0 must fail closed below the 4 ms floor at 50 Hz"
    );
    assert!(
        parse_sub_release_margin_ms(Some("3"), RELEASE_PERIOD).is_err(),
        "ARMD_SUB_RELEASE_MARGIN_MS=3 must fail closed below the 4 ms floor at 50 Hz"
    );
    assert!(
        parse_sub_release_margin_ms(Some("1"), Duration::from_millis(6)).is_err(),
        "fractional-ms floor (6 ms / 5 = 1.2 ms) must reject 1 ms without truncating down"
    );
    assert!(parse_sub_release_margin_ms(Some("abc"), RELEASE_PERIOD).is_err());
    assert!(parse_sub_release_margin_ms(Some("-2"), RELEASE_PERIOD).is_err());

    // Direct config floor enforcement: even if ExecutorConfig sets sub_release_margin = 0 ms,
    // SubReleaseBudget::for_release clamps effective_margin to >= 4 ms at 20 ms period.
    let t0 = Instant::now();
    let ecfg_zero = ExecutorConfig::for_tests(RELEASE_PERIOD).with_sub_release_margin(Duration::ZERO);
    let clamped = SubReleaseBudget::for_release(
        t0,
        t0 + RELEASE_PERIOD,
        RELEASE_PERIOD,
        ecfg_zero.sub_release_margin,
    );
    assert_eq!(
        clamped.wake_deadline,
        t0 + Duration::from_millis(16),
        "direct zero margin override must still enforce 4 ms completion floor (<= 16 ms)"
    );
    assert_eq!(
        clamped.poll_deadline,
        t0 + Duration::from_millis(15),
        "poll_deadline must reserve 1 ms tail headroom before 16 ms wake_deadline"
    );
    assert_eq!(
        clamped.transition_start_cutoff,
        t0 + Duration::from_millis(11),
        "transition_start_cutoff must remain <= 11 ms when zero margin is requested"
    );
    assert_eq!(
        clamped.urgent_stop_cutoff,
        t0 + Duration::from_micros(15_500),
        "urgent_stop_cutoff must stay strictly below 16 ms (15.5 ms) so urgent wakes finish <= 16 ms"
    );

    // 2. Single-wake bound (`MAX_SERVICE_WAKES == 1`): even when a transition asks for another
    //    sub-release wake 2 ms later, at most 1 wake runs in the release and the rest defers.
    assert_eq!(MAX_SERVICE_WAKES, 1);
    {
        let clock = Arc::new(MockClock::new());
        let drv = WakeProbeDriver::new(clock.clone(), 4, Duration::from_millis(2));
        let mut inner = SupervisorInner::new(build_sg2002_config()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.rt_executor_owned = true;
        inner.register_live_connection(1).unwrap();
        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
            inner,
            BOOT,
            Capacities {
                commands: 16,
                plans: 4,
                replies: 32,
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
        // Release 1 commits TorqueOn; Release 2 polls in Step 2 (pending_polls 4->3, wake=+2 ms)
        // and runs AT MOST 1 Window-2 wake (pending_polls 3->2, wake=+4 ms deferred to Release 3!).
        let _r1 = fx.step();
        let r2 = fx.step();
        assert_eq!(
            r2.wakes, 1,
            "release must execute at most MAX_SERVICE_WAKES (1) sub-release wake"
        );
        assert!(
            r2.transition_ended.is_none(),
            "remaining polls must defer to the next release"
        );
        let r3 = fx.step();
        assert_eq!(r3.wakes, 1);
        assert_eq!(
            r3.transition_ended.map(|(_, o)| o),
            Some(Outcome::Completed)
        );
    }

    // 3. Configurable `sub_release_margin`: a wake at t + 10 ms on a 20 ms period is ADMITTED
    //    with the default 4 ms margin (`transition_start_cutoff = t + 11 ms`) and DEFERRED when
    //    the configured margin is raised to 6 ms (`transition_start_cutoff = t + 9 ms`).
    for (margin_ms, expect_wake_on_r2) in [(4u64, true), (6u64, false)] {
        let clock = Arc::new(MockClock::new());
        let drv = WakeProbeDriver::new(clock.clone(), 2, Duration::from_millis(10));
        let mut inner = SupervisorInner::new(build_sg2002_config()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.rt_executor_owned = true;
        inner.register_live_connection(1).unwrap();
        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
            inner,
            BOOT,
            Capacities {
                commands: 16,
                plans: 4,
                replies: 32,
            },
            VirtualClock::from_mock_clock((*clock).clone()),
        );
        fx = fx.with_sub_release_margin(Duration::from_millis(margin_ms));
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
        let _r1 = fx.step();
        let r2 = fx.step();
        if expect_wake_on_r2 {
            assert_eq!(
                r2.wakes, 1,
                "margin={margin_ms} ms should admit wake at t + 10 ms"
            );
            assert_eq!(
                r2.transition_ended.map(|(_, o)| o),
                Some(Outcome::Completed)
            );
        } else {
            assert_eq!(
                r2.wakes, 0,
                "margin={margin_ms} ms must defer wake at t + 10 ms to the next release"
            );
            assert!(r2.transition_ended.is_none());
            let r3 = fx.step();
            assert_eq!(
                r3.transition_ended.map(|(_, o)| o),
                Some(Outcome::Completed),
                "deferred transition must complete on the next release"
            );
        }
    }

    // 4. `ExecutorConfig::with_sub_release_margin` carries the configured value cleanly.
    let ecfg = ExecutorConfig::for_tests(RELEASE_PERIOD)
        .with_sub_release_margin(Duration::from_millis(6));
    assert_eq!(ecfg.sub_release_margin, Duration::from_millis(6));
    let _ = PersistTestHooks::default();
}

/// Blocker 2 regression: phase-offset missed refresh under full Window-2 deferral (`margin = 20 ms`)
/// AND exhausted motion TX frame cap (`tx_budget.max_frames`).
///
/// Scenario:
/// - Release 0 (`t = 0 ms`): arm motors refreshed late in release 0 at `t = 10 ms`.
/// - Release 1 (`t = 20 ms`): normal Step-5 output is skipped for J2..J6 (only J1 refreshed),
///   non-hold TX attempts exhaust `tx_budget.max_frames`, and `service_release_watchdog_fallback`
///   runs at `t = 27 ms` (when J2..J6 age is only `17 ms < 18 ms`!).
/// - Window 2 defers 100% of wakes (`sub_release_margin = 20 ms`).
/// - Release 2 (`t = 40 ms`): next normal output runs late at `t = 51 ms`.
///
/// Without `Duration::ZERO` + Window-1 fallback reservation, J2..J6 would suffer a `51 - 10 = 41 ms`
/// watchdog expiry. With the fix, fallback refreshes J2..J6 at `t = 27 ms` (gap `17 ms << 40 ms`).
#[test]
fn phase_offset_missed_refresh_under_full_deferral_and_tx_cap_stays_under_40ms() {
    let clock = Arc::new(MockClock::new());
    let bus = SgBus::new(clock.clone(), 0x51A5_E001, [1, 1, 1, 1, 1, 1, 1]);
    let cfg = build_sg2002_config();
    let mut drv = build_sg2002_driver(bus.clone(), &cfg);

    // Install StoppedDisableGate with rest pose [0.0; 6] so `begin_torque_budgeted(false, ...)`
    // enters `AwaitRestGate` (unconfirmed K=3 rest window) rather than failing closed without a gate.
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().take(6).enumerate() {
        *slot = i;
    }
    drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    // Bootstrap & enable all motors cleanly.
    drv.read_joint_states().unwrap();
    bus.with(|s| s.push_all_feedback_now());
    drv.read_joint_states().unwrap();
    assert_eq!(
        drv.check_mapping_ranges().status,
        armd::driver::RangeCheckStatus::Passed
    );
    bus.with(|s| s.immediate_init = false);
    drv.set_torque(true).unwrap();

    // Release 0 (t = 0 ms): refresh all 6 arm motors late at t = 10 ms.
    let t0 = clock.now();
    clock.advance(Duration::from_millis(10));
    bus.begin_release();
    drv.begin_control_release(1);
    drv.set_tx_release_deadline(Some(t0 + Duration::from_millis(18)));
    let zeros: Vec<_> = (0..7).map(|_| JointTarget::position(0.0)).collect();
    drv.write_joint_targets_bounded(&zeros).unwrap();
    bus.with(|s| {
        for m in &mut s.motors {
            m.max_ctrl_gap = Duration::ZERO;
            m.watchdog_expiries = 0;
        }
    });

    // Release 1 (t = 20 ms): start an active pre-dispatch rest-disable transition (`AwaitRestGate`,
    // where Window 2 may defer all sub-release wakes), refresh ONLY J1 in Step 5, and advance to
    // t = 27 ms (17 ms since t = 10 ms refresh, past `tx_budget.max_duration` = 6 ms while
    // `tx_release_deadline` = t1 + 18 ms still has headroom).
    let t1 = t0 + RELEASE_PERIOD;
    clock.advance(t1.saturating_duration_since(clock.now()));
    bus.begin_release();
    drv.begin_control_release(2);
    drv.set_tx_release_deadline(Some(t1 + Duration::from_millis(18)));
    let _ = drv.begin_torque_budgeted(false, 64).unwrap();
    assert!(drv.torque_transition_pending());
    // Refresh ONLY J1, leaving J2..J6 unrefreshed with age = 17 ms (< 18 ms).
    let _ = drv.write_measured_hold_masked(1u64 << 0, &zeros).unwrap();
    clock.advance((t1 + Duration::from_millis(7)).saturating_duration_since(clock.now()));

    // Fallback runs at t = 27 ms: MUST refresh J2..J6 immediately despite age = 17 ms and expired pass.deadline!
    reset_tx_metrics();
    drv.service_release_watchdog_fallback(u64::MAX, None);
    let fb = take_tx_metrics();
    assert_eq!(
        fb.by_kind.urgent_hold, 5,
        "phase-offset missed joints (age 17 ms) during active transition must be refreshed in Window 1 fallback"
    );

    // Calling fallback again in the SAME release must still coalesce to 0 frames.
    reset_tx_metrics();
    drv.service_release_watchdog_fallback(u64::MAX, None);
    assert_eq!(take_tx_metrics().by_kind.urgent_hold, 0);

    // Window 2 defers completely; Release 2 runs late stopped-hold output at t = 51 ms.
    let t2_late = t0 + Duration::from_millis(51);
    clock.advance(t2_late.saturating_duration_since(clock.now()));
    bus.begin_release();
    drv.begin_control_release(3);
    drv.set_tx_release_deadline(Some(t0 + Duration::from_millis(58)));
    let _ = drv.write_measured_hold_masked(u64::MAX, &zeros).unwrap();

    let (max_gap, expiries) = (bus.max_arm_ctrl_gap(), bus.total_expiries());
    assert!(
        max_gap <= Duration::from_millis(40) && expiries == 0,
        "phase-offset missed refresh under full deferral exceeded watchdog bound: max_gap={max_gap:?}, expiries={expiries}"
    );
}

/// Blocker 3 + Major 4 regression:
/// 1. Urgent Stop / E-Stop / Disconnect arriving AFTER Window-2 CAN wake classification (when
///    `allow_transition_poll == true`) is consumed by `service_wake_with_clock_opts` and MUST
///    suppress CAN `poll_torque_budgeted` in that wake (0 CAN polls).
/// 2. Non-urgent Window-2 torque-shadow flush MUST defer when remaining headroom before
///    `wake_deadline` is `< SUB_RELEASE_SHADOW_MARGIN` (including at or after `wake_deadline`).
#[test]
fn mid_wake_urgent_arrival_suppresses_can_poll_and_shadow_requires_headroom() {
    struct MidWakeDriver {
        clock: Arc<MockClock>,
        poll_count: Arc<AtomicUsize>,
        pending: bool,
    }
    armd::memory_rt_ext!(MidWakeDriver);

    impl ArmDriver for MidWakeDriver {
        armd::memory_rt_ext!(accessors);

        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            Ok(())
        }
        fn enable_state(&self) -> EnableState {
            EnableState::Enabled
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            vec![Some(Duration::ZERO); 7]
        }
        fn feedback_instants(&self) -> Vec<Option<Instant>> {
            vec![Some(self.clock.now()); 7]
        }
        fn feedback_seqs(&self) -> Vec<u64> {
            vec![1; 7]
        }
        fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
            vec![Some(self.clock.now()); 7]
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![
                JointState {
                    position: 0.0,
                    velocity: 0.0,
                    torque: 0.0,
                    temperature: 30.0,
                };
                7
            ])
        }
        fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn set_torque(&mut self, _enable: bool) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn begin_torque_budgeted(
            &mut self,
            _enable: bool,
            _max_frames: u16,
        ) -> Result<TorqueProgress, ArmDriverError> {
            self.pending = true;
            Ok(TorqueProgress::Pending {
                wake: self.clock.now() + Duration::from_millis(2),
            })
        }
        fn poll_torque_budgeted(
            &mut self,
            _deadline: Instant,
            _max_frames: u16,
        ) -> Result<TorqueProgress, ArmDriverError> {
            self.poll_count.fetch_add(1, Ordering::AcqRel);
            Ok(TorqueProgress::Pending {
                wake: self.clock.now() + Duration::from_millis(2),
            })
        }
        fn abort_enable(&mut self) {
            self.pending = false;
        }
        fn torque_transition_pending(&self) -> bool {
            self.pending
        }
    }

    // Exercise Stop, E-Stop, and Disconnect arriving between classification (`allow_transition_poll = true`)
    // and `service_wake_with_clock_opts` execution.
    for kind in ["stop", "estop", "disconnect"] {
        let clock = Arc::new(MockClock::new());
        let poll_count = Arc::new(AtomicUsize::new(0));
        let drv = MidWakeDriver {
            clock: clock.clone(),
            poll_count: poll_count.clone(),
            pending: false,
        };
        let mut core = SupervisorInner::new(build_sg2002_config()).with_driver(Box::new(drv));
        core.lease_enabled = false;
        core.rt_executor_owned = true;
        core.register_live_connection(1).unwrap();
        core.set_boot_id(BOOT);

        let (mut engine, mut broker, _tw, stops) = ReleaseEngine::new(
            BOOT,
            Capacities {
                commands: 16,
                plans: 4,
                replies: 32,
            },
        );
        let (lifecycle_client, lifecycle_intake) =
            armd::rt_core::requests::lease::conn_lifecycle_channel(Arc::new(AtomicBool::new(false)));
        lifecycle_client.seed_live_connections([1]);
        engine.attach_conn_lifecycle(lifecycle_intake);
        core.attach_closed_bitset(broker.closed_bitset());

        // Start a pending transition in Release 1 so a CAN poll would otherwise execute.
        let auth = core.authority(&engine.ctx(clock.now()));
        broker
            .submit(
                ClientId(1),
                1,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        let dl1 = clock.now() + RELEASE_PERIOD;
        let mut report = engine.step(&mut core, || clock.now(), DT, dl1, 1);
        let polls_before = poll_count.load(Ordering::Acquire);

        // Inject the urgent event AFTER Window 2 would have classified `allow_transition_poll = true`.
        match kind {
            "stop" => {
                let _ = stops.request();
            }
            "estop" => {
                let _ = core.estop_state.request_and_latch();
            }
            "disconnect" => {
                lifecycle_client.enqueue_disconnect_detached(
                    armd::rt_core::requests::lease::ConnectionHandle::from_ws_id(1).unwrap(),
                );
            }
            _ => unreachable!(),
        }

        let published = engine.service_wake_with_clock_opts(
            &mut core,
            || clock.now(),
            clock.now() + Duration::from_millis(15),
            2,
            true,
            &mut report,
        );
        assert!(
            published,
            "mid-wake urgent {kind} must still publish state immediately"
        );
        assert_eq!(
            poll_count.load(Ordering::Acquire) - polls_before,
            0,
            "mid-wake urgent {kind} consumed in service_wake_with_clock_opts must suppress CAN poll_torque_budgeted"
        );
    }

    // 2. Verify `SUB_RELEASE_SHADOW_MARGIN` is strictly positive and non-urgent shadow flush
    //    with a POPULATED shadow queue defers at/past `wake_deadline` and flushes when headroom >= 500 us.
    assert!(SUB_RELEASE_SHADOW_MARGIN > Duration::ZERO);
    let clock = Arc::new(MockClock::new());
    let bus = SgBus::new(clock.clone(), 0x5AD0_0001, [1, 1, 1, 1, 1, 1, 1]);
    let cfg = build_sg2002_config();
    let drv = build_sg2002_driver(bus.clone(), &cfg);
    let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    core.lease_enabled = false;
    core.rt_executor_owned = true;
    core.register_live_connection(1).unwrap();
    core.set_boot_id(BOOT);
    let (mut engine, mut broker, _tw, _stop) = ReleaseEngine::new(
        BOOT,
        Capacities {
            commands: 16,
            plans: 4,
            replies: 32,
        },
    );
    core.attach_closed_bitset(broker.closed_bitset());
    let auth = core.authority(&engine.ctx(clock.now()));
    broker
        .submit(
            ClientId(1),
            1,
            auth,
            clock.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
    let _ = engine.step(&mut core, || clock.now(), DT, clock.now() + RELEASE_PERIOD, 1);
    let _ = engine.step(&mut core, || clock.now(), DT, clock.now() + RELEASE_PERIOD, 2);
    let now = Instant::now();
    let wake_deadline = now;
    assert!(
        !core.flush_torque_shadow_if_budget(false, now, wake_deadline, SUB_RELEASE_SHADOW_MARGIN),
        "non-urgent shadow flush with populated FIFO must NOT run at wake_deadline"
    );
    assert!(
        !core.flush_torque_shadow_if_budget(
            false,
            now,
            wake_deadline + Duration::from_micros(200),
            SUB_RELEASE_SHADOW_MARGIN,
        ),
        "non-urgent shadow flush must NOT run when headroom < SUB_RELEASE_SHADOW_MARGIN"
    );
    assert!(
        core.flush_torque_shadow_if_budget(
            false,
            now,
            wake_deadline + SUB_RELEASE_SHADOW_MARGIN,
            SUB_RELEASE_SHADOW_MARGIN,
        ),
        "populated shadow FIFO must flush once remaining headroom >= SUB_RELEASE_SHADOW_MARGIN"
    );
}

#[path = "../mit_support/scripted_clock.rs"]
mod scripted_clock;

/// Production-path `RtExecutor` test:
/// Exercises Stop, E-Stop, and Disconnect on the real `RtExecutor` with `sub_release_margin = 20 ms`
/// (100% CAN transition poll deferral):
/// - Verifies late arrival (between Window 1 end and Window 2 dispatch / post-Step-5) is applied in
///   the SAME release via a Window-2 urgent wake.
/// - Verifies 0 Window-2 CAN transition polls (`poll_torque_budgeted`), 0 extra CAN RX/TX calls,
///   0 heap allocations, and 0 `SupervisorLock` attempts.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn production_executor_urgent_stop_bypass_zero_alloc_and_zero_locks() {
    use armd::driver::rt_contract::testing::arm_executor_stepped;
    use armd::rt_core::executor::ExecutorClock;
    use scripted_clock::ScriptedClock;

    struct CountingPollDriver {
        clock: Arc<ScriptedClock>,
        q: Vec<f32>,
        enabled: bool,
        pending: bool,
        rx_at: Vec<Option<Instant>>,
        seqs: Vec<u64>,
        rx_count: Arc<AtomicUsize>,
        tx_count: Arc<AtomicUsize>,
        poll_count: Arc<AtomicUsize>,
        inject_mode: Arc<AtomicUsize>, // 0=none, 1=stop, 2=estop, 3=disconnect
        injected_release: Arc<std::sync::atomic::AtomicU64>,
        stats_handle: Arc<Mutex<Option<Arc<armd::rt_core::executor::ExecutorStats>>>>,
        stop_handle: Arc<Mutex<Option<armd::rt_core::urgent::StopRequests>>>,
        sup_handle: Arc<Mutex<Option<Arc<ArmSupervisor>>>>,
        disconnect_fire: Arc<AtomicBool>,
        disconnect_done: Arc<AtomicBool>,
        disconnect_thread: Arc<Mutex<Option<std::thread::Thread>>>,
    }
    armd::memory_rt_ext!(CountingPollDriver);

    impl ArmDriver for CountingPollDriver {
        armd::memory_rt_ext!(accessors);

        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            Ok(())
        }
        fn enable_state(&self) -> EnableState {
            if self.enabled {
                EnableState::Enabled
            } else {
                EnableState::Disabled
            }
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            let now = self.clock.now();
            self.rx_at
                .iter()
                .map(|t| t.map(|t| now.saturating_duration_since(t)))
                .collect()
        }
        fn feedback_instants(&self) -> Vec<Option<Instant>> {
            self.rx_at.clone()
        }
        fn feedback_seqs(&self) -> Vec<u64> {
            self.seqs.clone()
        }
        fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
            self.rx_at.clone()
        }
        fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
            let now = self.clock.now();
            out.clear();
            out.extend(
                self.rx_at
                    .iter()
                    .map(|t| t.map(|t| now.saturating_duration_since(t))),
            );
        }
        fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
            let now = self.clock.now();
            self.rx_at.len() == dof
                && self
                    .rx_at
                    .iter()
                    .all(|t| t.is_some_and(|t| now.saturating_duration_since(t) <= max_age))
        }
        fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
            let now = self.clock.now();
            out.clear();
            out.extend(
                self.rx_at
                    .iter()
                    .map(|t| t.map(|t| now.saturating_duration_since(t).as_millis() as u64)),
            );
        }
        fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
            out.clear();
            out.extend_from_slice(&self.rx_at);
        }
        fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
            out.clear();
            out.extend_from_slice(&self.seqs);
        }
        fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
            out.clear();
            out.extend_from_slice(&self.rx_at);
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            let mut out = Vec::with_capacity(7);
            self.read_joint_states_into(&mut out)?;
            Ok(out)
        }
        fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
            self.rx_count.fetch_add(1, Ordering::AcqRel);
            let now = self.clock.now();
            out.clear();
            for i in 0..7 {
                out.push(JointState {
                    position: self.q[i],
                    velocity: 0.0,
                    torque: 0.0,
                    temperature: 30.0,
                });
                self.rx_at[i] = Some(now);
                self.seqs[i] += 1;
            }
            Ok(())
        }
        fn read_joint_states_budgeted(
            &mut self,
            out: &mut Vec<JointState>,
            _deadline: Instant,
            _max_frames: u16,
        ) -> Result<(u16, bool), ArmDriverError> {
            self.read_joint_states_into(out)?;
            Ok((7, false))
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            out.clear();
            out.extend(self.q.iter().map(|&position| JointState {
                position,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            }));
            Some(())
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.tx_count.fetch_add(1, Ordering::AcqRel);
            for (i, t) in targets.iter().enumerate().take(7) {
                self.q[i] = t.position;
            }
            Ok(())
        }
        fn service_release_watchdog_fallback(
            &mut self,
            _authorized_mask: u64,
            _owner_hold_targets: Option<&[Option<f32>]>,
        ) {
            // Inject the urgent request strictly after Step 5's `stops.mark_applied()` checkpoint
            // (src/supervisor.rs:11598) so it is pending strictly upon Window 2 entry.
            let mode = self.inject_mode.swap(0, Ordering::AcqRel);
            if mode != 0 {
                if let Some(st) = self.stats_handle.lock().unwrap().as_ref() {
                    // Record the 1-based release index currently in Window 1 so the test can wait
                    // until THIS exact release's `completed_releases` finishes (after Window 2).
                    let rel = st.completed_releases.load(Ordering::Acquire) + 1;
                    self.injected_release.store(rel, Ordering::Release);
                }
            }
            match mode {
                1 => {
                    if let Some(stops) = self.stop_handle.lock().unwrap().as_ref() {
                        let _ = stops.request();
                    }
                }
                2 => {
                    if let Some(sup) = self.sup_handle.lock().unwrap().as_ref() {
                        let _ = sup.estop_state.request_and_latch();
                    }
                }
                3 => {
                    // Dispatch disconnect strictly off `armd-control` via the pre-spawned helper
                    // thread so the RT control thread never touches `ConnLifecycleClient::inner`.
                    self.disconnect_fire.store(true, Ordering::Release);
                    if let Some(t) = self.disconnect_thread.lock().unwrap().as_ref() {
                        t.unpark();
                    }
                    while !self.disconnect_done.load(Ordering::Acquire) {
                        std::hint::spin_loop();
                    }
                }
                _ => {}
            }
        }
        fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
            self.enabled = enable;
            Ok(())
        }
        fn begin_torque_budgeted(
            &mut self,
            enable: bool,
            _max_frames: u16,
        ) -> Result<TorqueProgress, ArmDriverError> {
            if enable {
                self.set_torque(true)?;
                return Ok(TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed));
            }
            self.pending = true;
            Ok(TorqueProgress::Pending {
                wake: self.clock.now() + Duration::from_millis(2),
            })
        }
        fn poll_torque_budgeted(
            &mut self,
            _deadline: Instant,
            _max_frames: u16,
        ) -> Result<TorqueProgress, ArmDriverError> {
            self.poll_count.fetch_add(1, Ordering::AcqRel);
            Ok(TorqueProgress::Pending {
                wake: self.clock.now() + Duration::from_millis(2),
            })
        }
        fn abort_enable(&mut self) {
            self.pending = false;
        }
        fn torque_transition_pending(&self) -> bool {
            self.pending
        }
    }

    let period_ns = RELEASE_PERIOD.as_nanos() as u64;
    for (mode, label) in [(1usize, "stop"), (2usize, "estop"), (3usize, "disconnect")] {
        let rx_count = Arc::new(AtomicUsize::new(0));
        let tx_count = Arc::new(AtomicUsize::new(0));
        let poll_count = Arc::new(AtomicUsize::new(0));
        let inject_mode = Arc::new(AtomicUsize::new(0));
        let injected_release = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let stats_handle: Arc<Mutex<Option<Arc<armd::rt_core::executor::ExecutorStats>>>> =
            Arc::new(Mutex::new(None));
        let stop_handle: Arc<Mutex<Option<armd::rt_core::urgent::StopRequests>>> =
            Arc::new(Mutex::new(None));
        let sup_handle: Arc<Mutex<Option<Arc<ArmSupervisor>>>> = Arc::new(Mutex::new(None));
        let disconnect_fire = Arc::new(AtomicBool::new(false));
        let disconnect_done = Arc::new(AtomicBool::new(false));
        let disconnect_stop = Arc::new(AtomicBool::new(false));
        let disconnect_thread: Arc<Mutex<Option<std::thread::Thread>>> = Arc::new(Mutex::new(None));
        let clock = ScriptedClock::new();
        let now = clock.now();
        let drv = CountingPollDriver {
            clock: clock.clone(),
            q: vec![0.0; 7],
            enabled: false,
            pending: false,
            rx_at: vec![Some(now); 7],
            seqs: vec![1; 7],
            rx_count: rx_count.clone(),
            tx_count: tx_count.clone(),
            poll_count: poll_count.clone(),
            inject_mode: inject_mode.clone(),
            injected_release: injected_release.clone(),
            stats_handle: stats_handle.clone(),
            stop_handle: stop_handle.clone(),
            sup_handle: sup_handle.clone(),
            disconnect_fire: disconnect_fire.clone(),
            disconnect_done: disconnect_done.clone(),
            disconnect_thread: disconnect_thread.clone(),
        };

        let sup = Arc::new(ArmSupervisor::new(build_sg2002_config()).with_driver(Box::new(drv)));
        let disconnect_jh = {
            let sup_c = sup.clone();
            let fire_c = disconnect_fire.clone();
            let done_c = disconnect_done.clone();
            let stop_c = disconnect_stop.clone();
            std::thread::spawn(move || {
                while !stop_c.load(Ordering::Acquire) {
                    if fire_c.swap(false, Ordering::AcqRel) {
                        sup_c.disconnect_ws_connection_detached(
                            armd::rt_core::requests::lease::ConnectionHandle::from_ws_id(1)
                                .unwrap(),
                        );
                        done_c.store(true, Ordering::Release);
                    } else {
                        std::thread::park();
                    }
                }
            })
        };
        *disconnect_thread.lock().unwrap() = Some(disconnect_jh.thread().clone());
        sup.set_lease_enabled(false).await;
        sup.inner().write().await.register_live_connection(1).unwrap();
        {
            let mut inner = sup.inner().write().await;
            let _ = inner.tick(DT);
        }

        let mut ecfg =
            ExecutorConfig::for_tests(RELEASE_PERIOD).with_sub_release_margin(RELEASE_PERIOD);
        ecfg.alloc_timing = true;
        let release_delay_once = Arc::new(Mutex::new(None));
        let handle = sup
            .start_executor_with_hooks(
                ecfg,
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    release_delay_once: Some(release_delay_once.clone()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        arm_executor_stepped(&handle, || clock.run_steps(period_ns, 1)).await;
        *stats_handle.lock().unwrap() = Some(handle.stats().clone());
        *stop_handle.lock().unwrap() = Some(handle.stop_requests().clone());
        *sup_handle.lock().unwrap() = Some(sup.clone());

        // Hold the detached legacy `SupervisorLock` write guard to prove 0 RT lock touches.
        let _legacy_write_guard = sup.inner().write().await;

        clock.run_steps(period_ns, 2);
        handle.drain_conn_lifecycle_replies();
        assert_eq!(handle.live_connection_slots(), 1);
        let wakes_before = handle.stats().wakes.load(Ordering::Acquire);
        let allocs_before = handle.stats().total_allocs();
        let locks_before = sup.inner().control_thread_attempts();
        let polls_before = poll_count.load(Ordering::Acquire);
        let completed_before = handle.stats().completed_releases.load(Ordering::Acquire);
        let rx_before = rx_count.load(Ordering::Acquire);
        let tx_before = tx_count.load(Ordering::Acquire);

        let auth = Authority {
            lease_generation: 0,
            epoch: sup.hub().latest().map_or(1, |s| s.obs.epoch_id),
            stop_generation: handle.stop_requests().current(),
            config_revision: 0,
            parent_generation: 0,
        };
        handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                1,
                auth,
                Instant::now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOff),
            )
            .unwrap();
        // Stage both inputs while the writer is parked. Advance Window 1 past the
        // 11 ms transition cutoff without charging host scheduling to the 15.5 ms urgent cutoff.
        *release_delay_once.lock().unwrap() = Some(Duration::from_micros(11_500));
        inject_mode.store(mode, Ordering::Release);

        // Sample after exactly the injected release, including the Window-2 wake and seal.
        clock.run_steps(period_ns, 1);
        let target_rel = injected_release.load(Ordering::Acquire);
        let completed_after = handle.stats().completed_releases.load(Ordering::Acquire);
        let wakes_after = handle.stats().wakes.load(Ordering::Acquire);
        let rx_after = rx_count.load(Ordering::Acquire);
        let tx_after = tx_count.load(Ordering::Acquire);
        let polls_after = poll_count.load(Ordering::Acquire);
        let allocs_delta = handle.stats().total_allocs().delta_since(allocs_before);
        let locks_delta = sup.inner().control_thread_attempts() - locks_before;

        assert!(
            target_rel > 0 && completed_after >= target_rel,
            "{label}: targeted release must have completed (target_rel={target_rel}, completed={completed_after})"
        );
        assert!(
            wakes_after > wakes_before,
            "{label}: urgent event must execute in Window 2 even with sub_release_margin = 20 ms (wakes={wakes_after} before={wakes_before})"
        );
        if mode == 1 {
            assert!(
                handle.stop_requests().current() >= 1
                    && handle.stop_requests().applied() == handle.stop_requests().current(),
                "stop must be applied in Window 2"
            );
        } else if mode == 2 {
            assert!(
                sup.hub()
                    .latest()
                    .is_some_and(|s| s.obs.safety_state == SafetyState::EStop),
                "estop must be applied and published in Window 2"
            );
        } else if mode == 3 {
            // The Closing slot survives until the owner sends its Disconnected reply.
            // Drain that reply with the clock still parked at the end of the injected release.
            handle.drain_conn_lifecycle_replies();
            assert_eq!(
                handle.live_connection_slots(),
                0,
                "disconnect must have an owner reply before the next release"
            );
            // Re-open separately to verify the closed connection stays fenced.
            let reopen = handle.open_connection_async(1);
            tokio::pin!(reopen);
            let reopened = tokio::select! {
                biased;
                result = &mut reopen => result,
                () = tokio::time::sleep(Duration::from_millis(2)) => {
                    clock.run_steps(period_ns, 1);
                    tokio::time::timeout(Duration::from_secs(2), reopen).await.unwrap()
                }
            };
            assert_eq!(
                reopened,
                Ok(Err("DISCONNECTED")),
                "disconnect must close and tombstone connection 1 inside the targeted release's Window 2 wake"
            );
        }
        assert_eq!(
            polls_after - polls_before,
            0,
            "{label}: urgent-only Window 2 wake must NOT invoke hardware poll_torque_budgeted"
        );
        // Each completed release performs at most 1 Window-1 RX and 1 Window-1 TX; Window 2 urgent
        // wake performs strictly 0 CAN RX/TX.
        let releases_run = (completed_after.saturating_sub(completed_before)) as usize;
        assert!(
            rx_after - rx_before <= releases_run + 1,
            "{label}: Window 2 urgent wake must add 0 extra CAN RX reads (rx_delta={}, releases_run={})",
            rx_after - rx_before,
            releases_run
        );
        assert!(
            tx_after - tx_before <= releases_run + 1,
            "{label}: Window 2 urgent wake must add 0 extra CAN TX writes (tx_delta={}, releases_run={})",
            tx_after - tx_before,
            releases_run
        );
        assert_eq!(
            allocs_delta,
            AllocCounts::ZERO,
            "{label}: production RT executor Window 1 + urgent Window 2 wake must perform 0 heap allocs/frees"
        );
        assert_eq!(
            locks_delta, 0,
            "{label}: production RT executor must perform 0 SupervisorLock attempts"
        );
        handle.stop_and_join();
        disconnect_stop.store(true, Ordering::Release);
        disconnect_jh.thread().unpark();
        let _ = disconnect_jh.join();
    }
}
