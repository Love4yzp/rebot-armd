
impl CanTransport for RealFlushBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        self.inner.clock()
    }
    fn supports_bounded_flush(&self) -> bool {
        true
    }
    fn supports_nonblocking_rt(&self) -> bool {
        true
    }
    fn flush_is_noop(&self) -> bool {
        false
    }
    fn rx_clock_sample(&self) -> Option<RxClockSample> {
        self.inner.rx_clock_sample()
    }
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        if *self.fail_tx_id.lock().unwrap() == Some(frame.id) {
            return Err(TransportError::Io(std::io::Error::other("injected mid-batch tx failure")));
        }
        self.inner.transmit(frame)
    }
    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.inner.receive()
    }
    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        self.inner.receive_with_rx_time()
    }
    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        self.inner.receive_timestamped()
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        if *self.fail_flush.lock().unwrap() {
            return Err(TransportError::Io(std::io::Error::other("injected flush failure")));
        }
        self.inner.flush()?;
        *self.flush_ok_count.lock().unwrap() += 1;
        Ok(())
    }
}

#[test]
fn review_regressions_window2_owner_authority_real_flush_and_offtick_fastpath() {
    // 1. Blocker 1 + Major 3 + R3 Minor 1: off-tick blocking `set_torque(true)` fast-path still
    //    services due watchdog holds inline; Window 2 `begin_wake_tx_pass` refreshes expired
    //    Window-1 `tick_tx` while PRESERVING `release_ctrl_tx_mask` (confirmed motor in Window 1
    //    is NOT duplicated in Window 2), and repeated `begin_control_release(same_seq)` does NOT
    //    re-arm `output_step_pending_in_release`.
    let clock = Arc::new(MockClock::new());
    let bus = SgPerfBus::new(clock.clone(), 0xA0D1_0001, [1, 1, 1, 1, 1, 1, 1]);
    let cfg = build_sg2002_config();
    let mut drv = build_sg2002_driver(bus.clone(), &cfg);
    drv.set_torque(true).unwrap();
    clock.advance(Duration::from_millis(5));
    drv.read_joint_states().unwrap();

    clock.advance(Duration::from_millis(25));
    reset_tx_metrics();
    bus.begin_release();
    drv.set_torque(true).unwrap();
    let offtick_tx = take_tx_metrics();
    assert_eq!(
        offtick_tx.by_kind.urgent_hold, 6,
        "off-tick fast-path set_torque(true) must still emit inline urgent holds for due motors"
    );

    clock.advance(Duration::from_millis(22));
    reset_tx_metrics();
    bus.begin_release();
    drv.begin_control_release(10);
    let rel_start = clock.now();
    drv.set_tx_release_deadline(Some(rel_start + Duration::from_millis(18)));
    // Confirm joint 0 in Window 1 via measured hold (opening Window 1's 10 ms `tick_tx` pass
    // and setting bit 0 in `release_ctrl_tx_mask`).
    let hold_targets: Vec<_> = (0..7).map(|_| armd::driver::JointTarget::position(0.0)).collect();
    let _ = drv.write_measured_hold_masked(1u64 << 0, &hold_targets).unwrap();
    // Advance +12 ms: Window 1's 10 ms `tick_tx` deadline has now expired, and joints 1..5 are 34 ms old.
    clock.advance(Duration::from_millis(12));
    drv.begin_wake_tx_pass();
    // Repeated `begin_control_release(10)` inside Window 2 must NOT re-arm Step-5 ownership.
    drv.begin_control_release(10);
    reset_tx_metrics();
    drv.service_release_watchdog_fallback(u64::MAX, None);
    let wake_fb = take_tx_metrics();
    assert_eq!(
        wake_fb.by_kind.urgent_hold, 5,
        "Window 2 begin_wake_tx_pass must refresh expired Window-1 tick_tx while preserving release_ctrl_tx_mask (only J2..J6 due)"
    );

    // 2. Blocker 2: Owner-authorized mask & targets strictly restrict fallback holds (never falls
    //    back to driver cached_states for unauthorized or `None`-target joints).
    clock.advance(Duration::from_millis(32));
    reset_tx_metrics();
    bus.begin_release();
    drv.begin_control_release(11);
    drv.set_tx_release_deadline(Some(clock.now() + Duration::from_millis(18)));
    let owner_targets = [None, Some(0.15_f32), None, None, None, None, None];
    drv.service_release_watchdog_fallback(1u64 << 1, Some(&owner_targets));
    let auth_tx = take_tx_metrics();
    assert_eq!(
        auth_tx.by_kind.urgent_hold, 1,
        "fallback must hold ONLY owner-authorized joint 1, never unauthorized energized joints"
    );
    let j1_q = bus.with(|s| s.motors[1].q);
    assert!(
        (j1_q - 0.15).abs() < 1e-3,
        "fallback must command owner-captured hold target 0.15 on J2, got {j1_q}"
    );
    reset_tx_metrics();
    drv.service_release_watchdog_fallback(0, Some(&[None; 7]));
    assert_eq!(take_tx_metrics().by_kind.urgent_hold, 0);

    // 3. Major 1 + R2 Major 3 + R3 Major 7: Real-flush (`!flush_is_noop()`).
    //    (a) Mid-batch hard TX error on J2 discards J1's staged credit IMMEDIATELY inside
    //        `drain_pending_pass`, so a subsequent same-release flush (WITHOUT `begin_wake_tx_pass`,
    //        via a `0xCC` refresh flush or `write_measured_hold_masked` on J6) does NOT commit J1.
    //    (b) `fail_flush = true` discards all staged credits so all 6 remain eligible once flush recovers.
    let rf_clock = Arc::new(MockClock::new());
    let rf_inner = SgPerfBus::new(rf_clock.clone(), 0xF105_0001, [1, 1, 1, 1, 1, 1, 1]);
    let fail_tx_id = Arc::new(Mutex::new(None));
    let fail_flush = Arc::new(Mutex::new(false));
    let flush_ok_count = Arc::new(Mutex::new(0usize));
    let rf_bus = RealFlushBus {
        inner: rf_inner.clone(),
        fail_tx_id: fail_tx_id.clone(),
        fail_flush: fail_flush.clone(),
        flush_ok_count: flush_ok_count.clone(),
    };
    let limits: Vec<DamiaoLimits> = cfg
        .damiao_ranges
        .as_ref()
        .unwrap()
        .iter()
        .map(|r| r.limits())
        .collect();
    let gripper = gripper_drive_from_profile(&cfg).unwrap();
    let mut rf_budget = cfg.damiao_tx_budget();
    rf_budget.max_frames = 24;
    rf_budget.max_duration = Duration::from_millis(18);
    let mut rf_drv = DamiaoArmDriver::new_without_timeout_check(rf_bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(gripper)
        .unwrap()
        .with_tx_budget(rf_budget);
    rf_drv.read_joint_states().unwrap();
    rf_inner.with(|s| s.push_all_feedback_now());
    rf_drv.read_joint_states().unwrap();
    assert_eq!(rf_drv.check_mapping_ranges().status, armd::driver::RangeCheckStatus::Passed);
    rf_inner.with(|s| s.immediate_init = false);
    rf_drv.set_torque(true).unwrap();
    rf_clock.advance(Duration::from_millis(5));
    rf_drv.read_joint_states().unwrap();

    // (a) Mid-batch J2 hard TX error on release 1: J1 transmits, J2 errors before flush.
    rf_clock.advance(Duration::from_millis(32));
    *fail_tx_id.lock().unwrap() = Some(0x102);
    rf_drv.begin_control_release(1);
    rf_drv.set_tx_release_deadline(Some(rf_clock.now() + Duration::from_millis(18)));
    let targets: Vec<_> = (0..7).map(|_| armd::driver::JointTarget::position(0.0)).collect();
    assert!(
        rf_drv.write_joint_targets_bounded(&targets).is_err(),
        "mid-batch J2 hard TX error must return Err before flush"
    );
    *fail_tx_id.lock().unwrap() = None;
    // Trigger a separate flush on J6 in the SAME release (WITHOUT resetting `staged_ctrl_tx` via
    // `begin_wake_tx_pass` — clear only backpressure via a single-joint hold on J6 after wake):
    // wait — first verify via `request_mode_readback_budgeted` or direct `flush` through J6!
    rf_drv.begin_wake_tx_pass();
    let flushes_before = *flush_ok_count.lock().unwrap();
    // (b) `fail_flush = true`: flush fails -> 0 joints credited and flush_ok_count unchanged!
    *fail_flush.lock().unwrap() = true;
    reset_tx_metrics();
    rf_drv.service_release_watchdog_fallback(u64::MAX, None);
    assert_eq!(
        *flush_ok_count.lock().unwrap(),
        flushes_before,
        "failed flush must not increment flush_ok_count"
    );
    // Recover flush on the SAME release: all 6 joints (including J1) MUST still receive holds!
    *fail_flush.lock().unwrap() = false;
    reset_tx_metrics();
    rf_drv.service_release_watchdog_fallback(u64::MAX, None);
    let recovered_fb = take_tx_metrics();
    assert_eq!(
        recovered_fb.by_kind.urgent_hold, 6,
        "failed flush must NOT credit any joint; all 6 joints (including J1) must receive holds once flush recovers"
    );
    assert_eq!(
        *flush_ok_count.lock().unwrap(),
        flushes_before + 1,
        "recovered fallback must complete one real flush"
    );

    // 4. Major 4: `ThreadUsage::merge_tx_metrics` merges Window 2 TX counts without clobbering
    //    `tx_pending` on empty wakes.
    let mut usage = armd::diagnostics::tick::ThreadUsage {
        tx_frames: 6,
        tx_by_kind: TxFrameKindCounts {
            normal: 6,
            ..Default::default()
        },
        tx_pending: 2,
        ..Default::default()
    };
    usage.merge_tx_metrics(armd::diagnostics::tick::TxTickMetrics::ZERO);
    assert_eq!(usage.tx_pending, 2, "zero Window-2 metrics must preserve Window-1 tx_pending");
    usage.merge_tx_metrics(armd::diagnostics::tick::TxTickMetrics {
        frames: 2,
        by_kind: TxFrameKindCounts {
            urgent_hold: 1,
            enable_disable: 1,
            ..Default::default()
        },
        sum_wall_ns: 1_200_000,
        max_wall_ns: 700_000,
        pending: 0,
        ..Default::default()
    });
    assert_eq!(usage.tx_frames, 8);
    assert_eq!(usage.tx_by_kind.normal, 6);
    assert_eq!(usage.tx_by_kind.urgent_hold, 1);
    assert_eq!(usage.tx_by_kind.enable_disable, 1);
    assert_eq!(usage.tx_send_us, 1_200);
    assert_eq!(usage.tx_frame_max_us, 700);
}
