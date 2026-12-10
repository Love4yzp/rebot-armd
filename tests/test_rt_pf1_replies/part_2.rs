
impl ScriptedClock {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            base: Instant::now(),
            state: Mutex::new(ClockState {
                now_ns: 0,
                limit_ns: 0,
                waiting_for_ns: None,
            }),
            cv: Condvar::new(),
        })
    }

    fn run_steps(&self, period_ns: u64, steps: u64) {
        let mut s = self.state.lock().unwrap();
        let target = s.limit_ns + period_ns * steps;
        s.limit_ns = target;
        let expect_park = target + period_ns;
        self.cv.notify_all();
        let deadline = Instant::now() + Duration::from_secs(5);
        while s.waiting_for_ns != Some(expect_park) {
            let rem = deadline.saturating_duration_since(Instant::now());
            assert!(!rem.is_zero(), "timed out waiting for scripted clock park");
            let (next, _) = self.cv.wait_timeout(s, rem).unwrap();
            s = next;
        }
    }
}

impl ExecutorClock for ScriptedClock {
    fn now(&self) -> Instant {
        self.base + Duration::from_nanos(self.state.lock().unwrap().now_ns)
    }

    fn now_ns(&self) -> u64 {
        self.state.lock().unwrap().now_ns
    }

    fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
        let mut s = self.state.lock().unwrap();
        if s.now_ns >= target_ns {
            self.cv.notify_all();
            return false;
        }
        while !stop.load(Ordering::Acquire) && s.now_ns < target_ns && s.limit_ns < target_ns {
            s.waiting_for_ns = Some(target_ns);
            self.cv.notify_all();
            s = self.cv.wait(s).unwrap();
        }
        s.waiting_for_ns = None;
        if !stop.load(Ordering::Acquire) && s.now_ns < target_ns {
            s.now_ns = target_ns;
        }
        self.cv.notify_all();
        true
    }

    fn sleep(&self, dur: Duration, stop: &AtomicBool) {
        if stop.load(Ordering::Acquire) {
            return;
        }
        let mut s = self.state.lock().unwrap();
        s.now_ns = s.now_ns.saturating_add(dur.as_nanos().min(u128::from(u64::MAX)) as u64);
        self.cv.notify_all();
    }

    fn wake(&self) {
        let _g = self.state.lock().unwrap();
        self.cv.notify_all();
    }
}

struct ZeroAllocDriver {
    dof: usize,
    q: Vec<f32>,
    enabled: bool,
    rx_at: Vec<Option<Instant>>,
    seqs: Vec<u64>,
    clock: Arc<ScriptedClock>,
}

impl ZeroAllocDriver {
    fn new(init: &[f32], clock: Arc<ScriptedClock>) -> Self {
        let dof = init.len();
        let now = clock.now();
        Self {
            dof,
            q: init.to_vec(),
            enabled: false,
            rx_at: vec![Some(now); dof],
            seqs: vec![1; dof],
            clock,
        }
    }
}

armd::memory_rt_ext!(ZeroAllocDriver);

impl ArmDriver for ZeroAllocDriver {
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
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn clock_now(&self) -> Instant { self.clock.now() }
    fn enable_state(&self) -> EnableState {
        if self.enabled { EnableState::Enabled } else { EnableState::Disabled }
    }
    fn is_feedback_valid(&self) -> bool { true }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let now = self.clock.now();
        self.rx_at.iter().map(|t| t.map(|t| now.saturating_duration_since(t))).collect()
    }
    fn feedback_instants(&self) -> Vec<Option<Instant>> { self.rx_at.clone() }
    fn feedback_seqs(&self) -> Vec<u64> { self.seqs.clone() }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> { self.rx_at.clone() }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        let now = self.clock.now();
        out.clear();
        for t in &self.rx_at {
            out.push(t.map(|t| now.saturating_duration_since(t)));
        }
    }
    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        let now = self.clock.now();
        self.rx_at.len() == dof
            && self.rx_at.iter().all(|t| t.is_some_and(|t| now.saturating_duration_since(t) <= max_age))
    }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        let now = self.clock.now();
        out.clear();
        for t in &self.rx_at {
            out.push(t.map(|t| now.saturating_duration_since(t).as_millis() as u64));
        }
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
        let mut out = Vec::with_capacity(self.dof);
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let now = self.clock.now();
        self.read_cached_joint_states_into(out);
        for i in 0..self.dof {
            self.rx_at[i] = Some(now);
            self.seqs[i] += 1;
        }
        Ok(())
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.extend(self.q[..self.dof].iter().map(|&position| JointState {
            position, velocity: 0.0, torque: 0.0, temperature: 30.0,
        }));
        Some(())
    }
    fn read_joint_states_budgeted(&mut self, out: &mut Vec<JointState>, _dl: Instant, _max: u16) -> Result<(u16, bool), ArmDriverError> {
        self.read_joint_states_into(out)?;
        Ok((self.dof as u16, false))
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        for (i, t) in targets.iter().enumerate().take(self.dof) {
            self.q[i] = t.position;
        }
        Ok(())
    }
    fn write_joint_targets_bounded(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<armd::driver::TxBatchOutcome, ArmDriverError> {
        self.write_joint_targets(targets)?;
        Ok(armd::driver::TxBatchOutcome::Complete)
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        self.enabled = enable;
        Ok(())
    }
    fn begin_torque_budgeted(&mut self, enable: bool, _max: u16) -> Result<TorqueProgress, ArmDriverError> {
        self.enabled = enable;
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn poll_torque_budgeted(&mut self, _dl: Instant, _max: u16) -> Result<TorqueProgress, ArmDriverError> {
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn abort_enable(&mut self) {}
    fn torque_transition_pending(&self) -> bool { false }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pf1_zero_rt_allocs_from_admission_to_retirement_and_slot_reuse() {
    let clock = ScriptedClock::new();
    let drv = ZeroAllocDriver::new(&INSPECT, clock.clone());
    let sup = Arc::new(
        ArmSupervisor::new(ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        })
        .with_driver(Box::new(drv)),
    );
    sup.set_lease_enabled(false).await;
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.register_live_connection(501).unwrap();
        inner.register_live_connection(502).unwrap();
        inner.tick(0.02);
    }

    let period_ns = 20_000_000u64;
    let mut cfg = ExecutorConfig::for_tests(Duration::from_nanos(period_ns));
    cfg.alloc_timing = true;
    let handle: RtExecutorHandle = sup
        .start_executor_with_hooks(
            cfg,
            PersistTestHooks {
                clock: Some(clock.clone()),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    armd::driver::rt_contract::testing::arm_executor_stepped(&handle, || {
        clock.run_steps(period_ns, 1);
    }).await;
    let handle_alloc_baseline = handle.stats().total_allocs();
    clock.run_steps(period_ns, 3);
    assert_eq!(handle.stats().total_allocs().delta_since(handle_alloc_baseline), AllocCounts::ZERO);

    let term_count = Arc::new(AtomicUsize::new(0));
    let tc = Arc::clone(&term_count);
    let tok501 = handle
        .register_connection_reply_sink(
            ClientId(501),
            Arc::new(move |_, r| {
                if matches!(r, Reply::Terminal { .. }) {
                    tc.fetch_add(1, Ordering::SeqCst);
                }
                DeliveryDecision::Delivered
            }),
            Some(8),
        )
        .unwrap();

    // 1. External InstallPrepared -> RT execution -> Terminal -> retirement.
    let s0 = sup.hub().latest().unwrap();
    let env0 = sup.hub().prep_env().unwrap();
    let mut adm = sup.capture_admission_stamp();
    adm.connection_id = 501;
    let snap = ActionSnapshot::from_published(&s0, env0, adm, clock.now() + DEFAULT_ACTION_DEADLINE).unwrap();
    let g_prep = prepare_gripper(&snap, &json!({"command": "open", "speed": 2.0}), GripperBaselineCmd::None).unwrap();
    let g_slot = g_prep.to_plan_slot(None).unwrap();
    let wg = |dst: &mut PlanSlot| *dst = g_slot.clone();
    let (_, mut rx1, _) = handle
        .submit_external_action(
            ClientId(501),
            1,
            snap.owner.authority,
            clock.now() + DEFAULT_ACTION_DEADLINE,
            ActionSubmit::InstallPrepared {
                write: &wg,
                kind: PreparedActionKind::Gripper,
                prepared_boot: handle.boot(),
                admission_request_id: adm.request_id,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: None,
                gripper_calib_revision: g_prep.stamp.gripper_calib_revision,
                power_budget_revision: None,
                camera_epoch: None,
            },
            ExternalDestinationPolicy::ConnectionOnly,
            false,
            None,
        )
        .unwrap();
    let max_steps = ((g_prep.expected_duration_s / 0.02).ceil() as usize).saturating_add(120);
    for _ in 0..max_steps {
        clock.run_steps(period_ns, 1);
        handle.pump_broker_replies();
        if term_count.load(Ordering::SeqCst) >= 1 {
            break;
        }
    }
    assert!(matches!(rx1.try_recv(), Ok(Ok(Reply::Ack { .. }))));
    assert_eq!(term_count.load(Ordering::SeqCst), 1);

    // 2. External BeginMacro -> Internal InstallChild -> Internal FinishMacro -> Terminal -> retirement.
    let mut adm2 = sup.capture_admission_stamp();
    adm2.connection_id = 501;
    let snap2 = ActionSnapshot::from_published(
        &sup.hub().latest().unwrap(),
        sup.hub().prep_env().unwrap(),
        adm2,
        clock.now() + DEFAULT_ACTION_DEADLINE,
    )
    .unwrap();
    let mut bspec = BeginMacroSpec::new(MacroKind::Sequence, handle.boot());
    bspec.admission_request_id = adm2.request_id;
    let (_, mut rx_bm, _) = handle
        .submit_external_action(
            ClientId(501),
            2,
            snap2.owner.authority,
            clock.now() + DEFAULT_ACTION_DEADLINE,
            ActionSubmit::BeginMacro(bspec),
            ExternalDestinationPolicy::ConnectionOnly,
            false,
            None,
        )
        .unwrap();
    clock.run_steps(period_ns, 2);
    handle.pump_broker_replies();
    let parent_id = match rx_bm.try_recv() {
        Ok(Ok(Reply::Ack { action: Some(id), .. })) => id,
        other => panic!("BeginMacro ACK failed: {other:?}"),
    };

    let mut tgt = snap2.commanded_positions.clone();
    tgt[0] += 0.02;
    let max_vel = vec![1.0f32; tgt.len()];
    let child_spec = ChildSpec {
        ticket: ChildTicket {
            parent: parent_id,
            child_seq: 1,
        },
        timeout_s: 5.0,
        timeout_code: "TIMEOUT",
        contact: None,
    };
    let child_slot = workspace_rt_support::certified_joint_child(&snap2, &tgt, &max_vel, 0.1, None, child_spec);
    let mut parent_auth = snap2.owner.authority;
    parent_auth.parent_generation = parent_id.0;
    let wc = |dst: &mut PlanSlot| *dst = child_slot.clone();
    let (_, mut rx_ch) = handle
        .submit_internal_action(
            ClientId(501),
            3,
            parent_auth,
            clock.now() + DEFAULT_ACTION_DEADLINE,
            ActionSubmit::InstallChild {
                write: &wc,
                prepared_boot: handle.boot(),
                check_workspace_revision: true,
                calibration_revision: None,
                grasp_setup_revision: None,
                gripper_calib_revision: None,
                power_budget_revision: None,
            },
        )
        .unwrap();
    for _ in 0..40 {
        clock.run_steps(period_ns, 1);
        handle.pump_broker_replies();
    }
    assert!(matches!(rx_ch.try_recv(), Ok(Reply::Ack { .. })));

    let (_, mut rx_fin) = handle
        .submit_internal_action(
            ClientId(501),
            4,
            parent_auth,
            clock.now() + DEFAULT_FINISH_DEADLINE,
            ActionSubmit::FinishMacro(FinishMacroSpec::done(parent_id, handle.boot())),
        )
        .unwrap();
    for _ in 0..10 {
        clock.run_steps(period_ns, 1);
        handle.pump_broker_replies();
        if term_count.load(Ordering::SeqCst) >= 2 {
            break;
        }
    }
    assert!(matches!(rx_fin.try_recv(), Ok(Reply::Ack { .. })));
    assert_eq!(term_count.load(Ordering::SeqCst), 2);

    // 3. Disconnect 501 concurrently while advancing ScriptedClock (no single-thread wait deadlock!),
    //    reuse slot for 502, and verify strictly 0 RT allocs across the entire run!
    let h_disc = handle.clone();
    let disc_thr = std::thread::spawn(move || {
        h_disc.disconnect_connection_sync(ConnectionHandle::from_ws_id(501).unwrap())
    });
    let mut disc_done = false;
    for _ in 0..30 {
        clock.run_steps(period_ns, 1);
        handle.pump_broker_replies();
        if disc_thr.is_finished() {
            disc_done = true;
            break;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    assert!(disc_done, "disconnect_connection_sync must complete boundedly as clock advances");
    let disc_res = disc_thr.join().unwrap();
    assert!(disc_res.is_ok(), "disconnect_connection_sync failed: {disc_res:?}");

    let tok502 = handle
        .register_connection_reply_sink(
            ClientId(502),
            Arc::new(|_, _| DeliveryDecision::Delivered),
            Some(8),
        )
        .unwrap();
    assert_eq!(tok502.slot_idx, tok501.slot_idx);
    assert!(tok502.slot_gen > tok501.slot_gen);
    clock.run_steps(period_ns, 3);
    handle.pump_broker_replies();

    assert_eq!(
        handle.stats().total_allocs().delta_since(handle_alloc_baseline),
        AllocCounts::ZERO,
        "B2 violation: RT thread allocated during P-F1 admission->terminal->retirement->slot-reuse"
    );
    assert_eq!(handle.reply_router_stats().global_reserved, 0);

    handle.stop_and_join();
}

// ============================================================================
// 6. Callback re-entry stop_and_join, emergency teardown bound, and Open rollback
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pf1_reentry_shutdown_emergency_teardown_and_open_rollback() {
    // Part A: Same-thread callback re-entry calling stop_and_join() must defer finalization without deadlock.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        }));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            inner.tick(0.02);
        }
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        armd::driver::rt_contract::testing::arm_executor(&handle).await;
        wait_pub_ready(&sup).await;

        sup.register_ws_connection(601).await.unwrap();
        let entered_cb = Arc::new(AtomicBool::new(false));
        let stopped_inside_cb = Arc::new(AtomicBool::new(false));
        let entered_flag = Arc::clone(&entered_cb);
        let done_flag = Arc::clone(&stopped_inside_cb);
        let h_cb = handle.clone();
        handle
            .register_connection_reply_sink(
                ClientId(601),
                Arc::new(move |_, r| {
                    if matches!(r, Reply::Terminal { .. }) && !entered_flag.swap(true, Ordering::SeqCst) {
                        // Re-entrant stop_and_join on the exact thread holding SerialDrainGate!
                        h_cb.stop_and_join();
                        done_flag.store(true, Ordering::Release);
                    }
                    DeliveryDecision::Delivered
                }),
                Some(4),
            )
            .unwrap();

        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 601;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let mut spec = BeginMacroSpec::new(MacroKind::Place, handle.boot());
        spec.admission_request_id = adm.request_id;
        let (_, mut rx, _g) = handle
            .submit_external_action(
                ClientId(601),
                1,
                snap.owner.authority,
                Instant::now() + DEFAULT_ACTION_DEADLINE,
                ActionSubmit::BeginMacro(spec),
                ExternalDestinationPolicy::ConnectionOnly,
                false,
                None,
            )
            .unwrap();
        let aid = loop {
            handle.pump_broker_replies();
            if let Ok(Ok(Reply::Ack { action: Some(id), .. })) = rx.try_recv() {
                break id;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        };
        let mut fin_auth = snap.owner.authority;
        fin_auth.parent_generation = aid.0;
        let (_, mut frx) = handle
            .submit_internal_action(
                ClientId(601),
                2,
                fin_auth,
                Instant::now() + DEFAULT_FINISH_DEADLINE,
                ActionSubmit::FinishMacro(FinishMacroSpec::done(aid, handle.boot())),
            )
            .unwrap();
        let dl = Instant::now() + Duration::from_secs(5);
        while Instant::now() < dl && !stopped_inside_cb.load(Ordering::Acquire) {
            handle.pump_broker_replies();
            let _ = frx.try_recv();
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(stopped_inside_cb.load(Ordering::Acquire), "callback must fire and stop without deadlocking");
        // Synchronize on SerialDrainGate in case `armd-dispatch` invoked the callback and is
        // finishing `reconcile_in_flight` + deferred `finalize_stopped_under_gate`.
        handle.pump_broker_replies();
        assert_eq!(handle.reply_router_stats().global_reserved, 0);
    }

    // Part B: Emergency teardown with a blocked callback on another thread must return boundedly!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        }));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            inner.tick(0.02);
        }
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        armd::driver::rt_contract::testing::arm_executor(&handle).await;
        wait_pub_ready(&sup).await;

        sup.register_ws_connection(701).await.unwrap();
        let entered = Arc::new(AtomicBool::new(false));
        let release = Arc::new(AtomicBool::new(false));
        let ent = Arc::clone(&entered);
        let rel = Arc::clone(&release);
        handle
            .register_connection_reply_sink(
                ClientId(701),
                Arc::new(move |_, r| {
                    if matches!(r, Reply::Terminal { .. }) {
                        ent.store(true, Ordering::Release);
                        while !rel.load(Ordering::Acquire) {
                            std::thread::sleep(Duration::from_millis(5));
                        }
                    }
                    DeliveryDecision::Delivered
                }),
                Some(4),
            )
            .unwrap();

        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 701;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let mut spec = BeginMacroSpec::new(MacroKind::Place, handle.boot());
        spec.admission_request_id = adm.request_id;
        let (_, mut rx, _g) = handle
            .submit_external_action(
                ClientId(701),
                1,
                snap.owner.authority,
                Instant::now() + DEFAULT_ACTION_DEADLINE,
                ActionSubmit::BeginMacro(spec),
                ExternalDestinationPolicy::ConnectionOnly,
                false,
                None,
            )
            .unwrap();
        let aid = loop {
            handle.pump_broker_replies();
            if let Ok(Ok(Reply::Ack { action: Some(id), .. })) = rx.try_recv() {
                break id;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        };
        let mut fin_auth = snap.owner.authority;
        fin_auth.parent_generation = aid.0;
        let (_, _) = handle
            .submit_internal_action(
                ClientId(701),
                2,
                fin_auth,
                Instant::now() + DEFAULT_FINISH_DEADLINE,
                ActionSubmit::FinishMacro(FinishMacroSpec::done(aid, handle.boot())),
            )
            .unwrap();

        let h_pump = handle.clone();
        let ent_wait = Arc::clone(&entered);
        let pump_thr = std::thread::spawn(move || {
            let dl = Instant::now() + Duration::from_secs(3);
            while !ent_wait.load(Ordering::Acquire) && Instant::now() < dl {
                h_pump.pump_broker_replies();
                std::thread::sleep(Duration::from_millis(2));
            }
        });
        let wait_dl = Instant::now() + Duration::from_secs(3);
        while !entered.load(Ordering::Acquire) && Instant::now() < wait_dl {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(entered.load(Ordering::Acquire), "sink callback must be blocked in-flight");

        let t0 = Instant::now();
        let _ = handle.emergency_disable_and_join();
        let elapsed = t0.elapsed();
        assert!(
            elapsed < Duration::from_secs(2),
            "emergency teardown must remain bounded while sink callback is blocked, took {elapsed:?}"
        );
        release.store(true, Ordering::Release);
        pump_thr.join().unwrap();
        // Wait boundedly for whichever thread (`pump_thr` or `armd-dispatch`) owned the callback
        // to complete `reconcile_in_flight` and release the in-flight reservation credit.
        let rec_dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < rec_dl && handle.reply_router_stats().global_reserved != 0 {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(handle.reply_router_stats().global_reserved, 0);
    }

    // Part C: Cancelled open_connection_with_reply_sink_async rolls back router & RT slots cleanly.
    {
        let clock = ScriptedClock::new();
        let drv = ZeroAllocDriver::new(&INSPECT, clock.clone());
        let sup = Arc::new(
            ArmSupervisor::new(ArmConfig {
                collision: None,
                lease_timeout_ms: 600_000,
                ..ArmConfig::rebot_dm()
            })
            .with_driver(Box::new(drv)),
        );
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            inner.tick(0.02);
        }
        let period_ns = 20_000_000u64;
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_nanos(period_ns)),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        clock.run_steps(period_ns, 2);

        // Start open_connection_with_reply_sink_async while RT clock is parked, then cancel it!
        let fut = handle.open_connection_with_reply_sink_async(
            801,
            Arc::new(|_, _| DeliveryDecision::Delivered),
        );
        let timed = tokio::time::timeout(Duration::from_millis(20), fut).await;
        assert!(timed.is_err(), "open future should still be awaiting RT while clock is parked");
        // Drop of `fut` triggers OpenRollbackGuard -> router slot removed & disconnect enqueued!
        assert!(
            !handle.has_connection_reply_sink(ClientId(801)),
            "cancelled open must immediately roll back router slot"
        );
        // Step RT so queued Open + rolled-back Disconnect both execute on RT.
        clock.run_steps(period_ns, 4);
        handle.pump_broker_replies();
        // Prove the original RT slot for 801 was actually freed by filling ALL MAX_LIVE_CONNECTIONS
        // slots cleanly (802..=801+MAX_LIVE_CONNECTIONS); if 801 had leaked on RT, the 64th open
        // would fail with TOO_MANY_CONNECTIONS!
        for offset in 1..=(armd::supervisor::MAX_LIVE_CONNECTIONS as u64) {
            let cid = 801 + offset;
            let h_open = handle.clone();
            let open_task = tokio::spawn(async move {
                h_open
                    .open_connection_with_reply_sink_async(
                        cid,
                        Arc::new(|_, _| DeliveryDecision::Delivered),
                    )
                    .await
            });
            for _ in 0..10 {
                clock.run_steps(period_ns, 1);
                handle.pump_broker_replies();
                if open_task.is_finished() {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
            assert_eq!(
                open_task.await.unwrap().unwrap(),
                Ok(()),
                "slot {offset} failed to open — cancelled Open(801) leaked an RT slot"
            );
            assert!(handle.has_connection_reply_sink(ClientId(cid)));
        }
        handle.stop_and_join();
    }

    // Part D (Blocker 3): Emergency teardown with an IDLE gate + queued blocking sink must NOT
    // invoke the blocking sink and must return well within the emergency bound!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        }));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
            inner.tick(0.02);
        }
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        wait_pub_ready(&sup).await;

        sup.register_ws_connection(901).await.unwrap();
        let caller_tid = std::thread::current().id();
        let in_emergency = Arc::new(AtomicBool::new(false));
        let cb_invoked_on_emergency_caller = Arc::new(AtomicBool::new(false));
        let em_flag = Arc::clone(&in_emergency);
        let invoked = Arc::clone(&cb_invoked_on_emergency_caller);
        handle
            .register_connection_reply_sink(
                ClientId(901),
                Arc::new(move |_, _| {
                    if em_flag.load(Ordering::Acquire) && std::thread::current().id() == caller_tid {
                        invoked.store(true, Ordering::Release);
                        std::thread::sleep(Duration::from_secs(5));
                    }
                    // Keep terminal queued in `slot.pending` while releasing `SerialDrainGate`!
                    DeliveryDecision::Backpressured
                }),
                Some(4),
            )
            .unwrap();

        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 901;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let mut spec = BeginMacroSpec::new(MacroKind::Place, handle.boot());
        spec.admission_request_id = adm.request_id;
        let (_, mut rx, _g) = handle
            .submit_external_action(
                ClientId(901),
                1,
                snap.owner.authority,
                Instant::now() + DEFAULT_ACTION_DEADLINE,
                ActionSubmit::BeginMacro(spec),
                ExternalDestinationPolicy::ConnectionOnly,
                false,
                None,
            )
            .unwrap();
        let aid = loop {
            handle.pump_broker_replies();
            if let Ok(Ok(Reply::Ack { action: Some(id), .. })) = rx.try_recv() {
                break id;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        };
        let mut fin_auth = snap.owner.authority;
        fin_auth.parent_generation = aid.0;
        let _ = handle
            .submit_internal_action(
                ClientId(901),
                2,
                fin_auth,
                Instant::now() + DEFAULT_FINISH_DEADLINE,
                ActionSubmit::FinishMacro(FinishMacroSpec::done(aid, handle.boot())),
            )
            .unwrap();
        // Wait until the Terminal is queued in `slot.pending` and `SerialDrainGate` is IDLE!
        let q_dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < q_dl
            && handle.reply_router_stats().pending_external_deliveries == 0
        {
            handle.pump_broker_replies();
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert_eq!(handle.reply_router_stats().pending_external_deliveries, 1);

        in_emergency.store(true, Ordering::Release);
        let t0 = Instant::now();
        let _ = handle.emergency_disable_and_join();
        let elapsed = t0.elapsed();
        assert!(
            elapsed < Duration::from_secs(2),
            "emergency teardown with idle gate must stay bounded, took {elapsed:?}"
        );
        assert!(
            !cb_invoked_on_emergency_caller.load(Ordering::Acquire),
            "emergency teardown MUST NOT invoke sink callbacks on the emergency caller"
        );
        let rec_dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < rec_dl && handle.reply_router_stats().global_reserved != 0 {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(handle.reply_router_stats().global_reserved, 0);
    }

    // Part E (Major 1) & Part F (Major 2): Callback panic unwinds cleanly without wedging
    // SerialDrainGate, AND callback calling disconnect_connection_sync fails fast without deadlock!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        }));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
            inner.tick(0.02);
        }
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        wait_pub_ready(&sup).await;

        // Major 2: re-entrant disconnect_connection_sync inside sink callback fails fast!
        sup.register_ws_connection(951).await.unwrap();
        let reentrant_err = Arc::new(Mutex::new(None));
        let re_out = Arc::clone(&reentrant_err);
        let h_cb = handle.clone();
        handle
            .register_connection_reply_sink(
                ClientId(951),
                Arc::new(move |_, r| {
                    if matches!(r, Reply::Terminal { .. }) {
                        let res = h_cb.disconnect_connection_sync(
                            ConnectionHandle::from_ws_id(951).unwrap(),
                        );
                        *re_out.lock().unwrap() = Some(res);
                    }
                    DeliveryDecision::Delivered
                }),
                Some(4),
            )
            .unwrap();
        let mut adm1 = sup.capture_admission_stamp();
        adm1.connection_id = 951;
        let snap1 = ActionSnapshot::capture(&sup, adm1, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let mut spec1 = BeginMacroSpec::new(MacroKind::Place, handle.boot());
        spec1.admission_request_id = adm1.request_id;
        let (_, mut rx1, _g1) = handle
            .submit_external_action(
                ClientId(951),
                1,
                snap1.owner.authority,
                Instant::now() + DEFAULT_ACTION_DEADLINE,
                ActionSubmit::BeginMacro(spec1),
                ExternalDestinationPolicy::ConnectionOnly,
                false,
                None,
            )
            .unwrap();
        let aid1 = loop {
            handle.pump_broker_replies();
            if let Ok(Ok(Reply::Ack { action: Some(id), .. })) = rx1.try_recv() {
                break id;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        };
        let mut fa1 = snap1.owner.authority;
        fa1.parent_generation = aid1.0;
        let _ = handle
            .submit_internal_action(
                ClientId(951),
                2,
                fa1,
                Instant::now() + DEFAULT_FINISH_DEADLINE,
                ActionSubmit::FinishMacro(FinishMacroSpec::done(aid1, handle.boot())),
            )
            .unwrap();
        let dl1 = Instant::now() + Duration::from_secs(3);
        while Instant::now() < dl1 && reentrant_err.lock().unwrap().is_none() {
            handle.pump_broker_replies();
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(
            matches!(
                *reentrant_err.lock().unwrap(),
                Some(Err(armd::rt_core::requests::lease::ConnLifecycleError::ReentrantCallback))
            ),
            "re-entrant disconnect_connection_sync must fail fast with ReentrantCallback, got {:?}",
            *reentrant_err.lock().unwrap()
        );
        assert!(!handle.has_connection_reply_sink(ClientId(951)));

        // Major 1: panicking sink callback releases SerialDrainGate and recovers credits!
        sup.register_ws_connection(952).await.unwrap();
        let panic_caller_tid = std::thread::current().id();
        handle
            .register_connection_reply_sink(
                ClientId(952),
                Arc::new(move |_, r| {
                    if matches!(r, Reply::Terminal { .. }) {
                        if std::thread::current().id() != panic_caller_tid {
                            return DeliveryDecision::Backpressured;
                        }
                        panic!("simulated sink callback panic");
                    }
                    DeliveryDecision::Delivered
                }),
                Some(4),
            )
            .unwrap();
        let mut adm2 = sup.capture_admission_stamp();
        adm2.connection_id = 952;
        let snap2 = ActionSnapshot::capture(&sup, adm2, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let mut spec2 = BeginMacroSpec::new(MacroKind::Place, handle.boot());
        spec2.admission_request_id = adm2.request_id;
        let (_, mut rx2, _g2) = handle
            .submit_external_action(
                ClientId(952),
                1,
                snap2.owner.authority,
                Instant::now() + DEFAULT_ACTION_DEADLINE,
                ActionSubmit::BeginMacro(spec2),
                ExternalDestinationPolicy::ConnectionOnly,
                false,
                None,
            )
            .unwrap();
        let aid2 = loop {
            handle.pump_broker_replies();
            if let Ok(Ok(Reply::Ack { action: Some(id), .. })) = rx2.try_recv() {
                break id;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        };
        let mut fa2 = snap2.owner.authority;
        fa2.parent_generation = aid2.0;
        let _ = handle
            .submit_internal_action(
                ClientId(952),
                2,
                fa2,
                Instant::now() + DEFAULT_FINISH_DEADLINE,
                ActionSubmit::FinishMacro(FinishMacroSpec::done(aid2, handle.boot())),
            )
            .unwrap();
        let mut panicked = false;
        let dl2 = Instant::now() + Duration::from_secs(3);
        while Instant::now() < dl2 && !panicked {
            let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                handle.pump_broker_replies();
            }));
            if res.is_err() {
                panicked = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(panicked, "expected sink callback panic");
        // Gate MUST NOT be wedged and reservation credits MUST have been recovered!
        let _ = handle.pump_broker_replies();
        assert_eq!(handle.reply_router_stats().global_reserved, 0);
        handle.stop_and_join();
    }

    // Part G (R2-B2): Sink calls stop_and_join() re-entrantly, returns Backpressured, then panics
    // when deferred normal shutdown retries the callback -> SerialDrainGuard unwinds cleanly,
    // completes callback-free deferred retirement, releases the gate, and does not wedge!
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig {
            collision: None,
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        }));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = INSPECT.to_vec();
            inner.measured_positions = INSPECT.to_vec();
            inner.target_positions = INSPECT.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
            inner.tick(0.02);
        }
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        wait_pub_ready(&sup).await;

        sup.register_ws_connection(961).await.unwrap();
        let g_caller_tid = std::thread::current().id();
        let calls = Arc::new(AtomicUsize::new(0));
        let calls_cb = Arc::clone(&calls);
        let h_cb = handle.clone();
        handle
            .register_connection_reply_sink(
                ClientId(961),
                Arc::new(move |_, r| {
                    if matches!(r, Reply::Terminal { .. }) {
                        if std::thread::current().id() != g_caller_tid {
                            return DeliveryDecision::Backpressured;
                        }
                        let n = calls_cb.fetch_add(1, Ordering::SeqCst);
                        if n == 0 {
                            h_cb.stop_and_join();
                            return DeliveryDecision::Backpressured;
                        }
                        panic!("simulated panic during deferred normal shutdown retry");
                    }
                    DeliveryDecision::Delivered
                }),
                Some(4),
            )
            .unwrap();

        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 961;
        let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE)
            .await
            .unwrap();
        let mut spec = BeginMacroSpec::new(MacroKind::Place, handle.boot());
        spec.admission_request_id = adm.request_id;
        let (_, mut rx, _g) = handle
            .submit_external_action(
                ClientId(961),
                1,
                snap.owner.authority,
                Instant::now() + DEFAULT_ACTION_DEADLINE,
                ActionSubmit::BeginMacro(spec),
                ExternalDestinationPolicy::ConnectionOnly,
                false,
                None,
            )
            .unwrap();
        let aid = loop {
            handle.pump_broker_replies();
            if let Ok(Ok(Reply::Ack { action: Some(id), .. })) = rx.try_recv() {
                break id;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        };
        let mut fa = snap.owner.authority;
        fa.parent_generation = aid.0;
        let _ = handle
            .submit_internal_action(
                ClientId(961),
                2,
                fa,
                Instant::now() + DEFAULT_FINISH_DEADLINE,
                ActionSubmit::FinishMacro(FinishMacroSpec::done(aid, handle.boot())),
            )
            .unwrap();

        let mut panicked = false;
        let dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < dl && !panicked {
            let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                handle.pump_broker_replies();
            }));
            if res.is_err() {
                panicked = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(panicked, "expected deferred-shutdown retry callback panic");
        assert!(calls.load(Ordering::SeqCst) >= 2);
        // Gate MUST NOT be wedged and credits MUST be 0!
        assert_eq!(handle.reply_router_stats().global_reserved, 0);
        let _ = handle.pump_broker_replies();
        handle.stop_and_join();
    }
}

/// Regression proof for post-merge review Blocker #1:
/// When `armd-control` publishes and emits the final broker `Reply::Terminal` while the
/// authoritative `TerminalCaptureChannel` still holds the in-flight capture (before
/// `armd-dispatch` drains it), normal executor teardown (`stop_and_join`) MUST drain the capture
/// channel against the final snapshot BEFORE the final broker delivery pass and route retirement
/// so the originating WS socket receives the terminal instead of discarding it on `Backpressured`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pf1_normal_teardown_drains_inflight_terminal_capture_before_broker_finalization() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    // Intentionally do NOT start `armd-dispatch` so the SPSC capture remains in-flight until
    // normal executor teardown drains it.
    let app = create_router(sup.clone(), OperatorAuth::disabled());
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let (mut ws_ctrl, gen_ctrl) = controller(addr).await;
    let ep0 = sup.get_observation().await.epoch_id;
    let tq_ack = rpc(
        &mut ws_ctrl,
        gen_ctrl,
        ep0,
        "/api/v1/torque",
        json!({"enable": true}),
    )
    .await;
    assert_eq!(tq_ack["type"], "command_ack", "{tq_ack}");

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .expect("start RT executor");
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
    wait_pub_ready(&sup).await;
    let epoch = sup.hub().latest().unwrap().obs.epoch_id;

    // Pause `TerminalCaptureChannel` drain so `armd-dispatch` cannot consume the capture before
    // normal executor teardown runs.
    sup.test_set_terminal_capture_drain_paused(true);

    // Submit a fast prepared action over WS; `command_ack` returns as soon as RT admits it.
    send(
        &mut ws_ctrl,
        json!({
            "type": "command",
            "request_id": 2,
            "generation": gen_ctrl,
            "epoch_id": epoch,
            "path": "/api/v1/action/move_relative",
            "body": {"delta": [0.02, 0.0, 0.0], "frame": "base", "speed_scale": 1.0},
        }),
    )
    .await;
    let ack = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let text = ws_ctrl.next().await.unwrap().unwrap().into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if v.get("type").is_some() && v["request_id"].as_u64() == Some(2) {
                return v;
            }
        }
    })
    .await
    .expect("timed out waiting for move_relative ACK");
    assert_eq!(ack["type"], "command_ack", "{ack}");
    assert_eq!(ack["status"], "accepted", "{ack}");
    let action_id = ack["action_id"].as_u64().expect("action_id");

    // Wait for `armd-control` to finish `move_relative` and push its capture into the SPSC ring.
    let deadline = Instant::now() + Duration::from_secs(10);
    while sup.test_terminal_capture_stats().queued == 0 {
        assert!(
            Instant::now() < deadline,
            "timed out waiting for in-flight terminal capture of action {action_id}"
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }

    // Pumping broker replies BEFORE capture drain must hold back (`Backpressured`), proving the
    // capture-to-broadcaster gate is active.
    let delivered_before_drain = handle.pump_broker_replies();
    assert_eq!(
        delivered_before_drain, 0,
        "owner reply must wait for TerminalCaptureChannel drain"
    );

    // Close the hub while capture drain is still paused so `armd-dispatch` exits cleanly without
    // draining the capture, then unpause capture drain: now ONLY `handle.stop_and_join()` can
    // drain the in-flight capture before final broker delivery & route retirement.
    sup.hub().close();
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert!(
        sup.test_terminal_capture_stats().queued >= 1,
        "capture must remain in-flight after dispatcher exit while paused"
    );
    sup.test_set_terminal_capture_drain_paused(false);
    tokio::time::sleep(Duration::from_millis(20)).await;
    assert!(
        sup.test_terminal_capture_stats().queued >= 1,
        "no background dispatcher may drain capture before stop_and_join"
    );

    // Normal executor teardown MUST drain `TerminalCaptureChannel` before the final broker
    // delivery pass and route retirement.
    tokio::task::spawn_blocking({
        let handle = handle.clone();
        move || handle.stop_and_join()
    })
    .await
    .unwrap();

    assert_eq!(
        sup.test_terminal_capture_stats().queued,
        0,
        "normal teardown must drain in-flight captures"
    );
    assert_eq!(handle.reply_router_stats().global_reserved, 0);
    assert!(
        handle.reply_router_stats().terminals_delivered >= 1,
        "normal teardown must deliver the captured owner terminal instead of discarding it: {:?}",
        handle.reply_router_stats()
    );

    // Originating WS socket receives the delivered terminal frame with `state == "done"`.
    let terminal = wait_action_terminal_ws(&mut ws_ctrl, action_id, Duration::from_secs(5)).await;
    assert_eq!(terminal["id"].as_u64(), Some(action_id));
    assert_eq!(terminal["state"].as_str(), Some("done"));

    drop(ws_ctrl);
    server.abort();
}
