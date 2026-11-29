
// ============================================================================
// 8. L1 review regressions:
//    - Expired lease stops active servo motion even when servo recently refreshed last_heartbeat
//    - Newly upgraded WS socket latches urgent E-stop immediately while executor is stalled
//    - Transferred active lease cleared on RT does 0 frees; 100 churn cycles on ClosedConnections do 0 allocs
//    - Evictee still receives lease_lost(reason: "preempted") when preemptor disconnects immediately
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn l1_review_regressions_expiry_motion_stalled_estop_churn_transfer_free_and_eviction() {
    ensure_tracing_subscriber();

    // (a) Blocker #1: expired lease retires active servo target even if `last_heartbeat` was just refreshed.
    {
        let mut core = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 80,
            ..ArmConfig::rebot_dm()
        });
        let g = core.acquire_lease("connection:exp-servo").unwrap();
        let stamp = core.current_admission_stamp();
        let admitted = core.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(admitted).unwrap();
        let target = vec![0.4, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        // Sleep almost to expiry, submit valid servo frame (refreshes last_heartbeat without renewing lease).
        std::thread::sleep(Duration::from_millis(60));
        let ep = core.safety.epoch_id();
        let s2 = core.current_admission_stamp();
        let a2 = core.check_admission(s2).unwrap();
        SupervisorInner::servo(a2, target, ep).unwrap();
        assert!(core.servo_target.is_some());
        // Cross lease_timeout (80ms) while last_heartbeat is only ~35ms old (< 80ms watchdog!).
        std::thread::sleep(Duration::from_millis(35));
        core.tick(0.02);
        assert!(
            core.servo_target.is_none(),
            "expired lease must retire active servo target immediately at Step 0.0 fence (gen={g})"
        );
    }

    // (b) Blocker #2: newly upgraded WS socket latches urgent E-stop immediately while executor is stalled.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        }));
        let addr = serve_with_auth(sup.clone(), OperatorAuth::disabled()).await;
        let delay = Arc::new(Mutex::new(None));
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(5)),
                PersistTestHooks {
                    release_delay_once: Some(delay.clone()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();
        wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

        // Stall the RT release loop for 400ms so owner-side `Open` cannot complete during this window.
        *delay.lock().unwrap() = Some(Duration::from_millis(400));
        wait_until(Duration::from_secs(1), || delay.lock().unwrap().is_none()).await;

        let t0 = Instant::now();
        let mut ws_fresh = connect_ws(addr, "").await;
        send(&mut ws_fresh, json!({"type": "estop"})).await;
        wait_until(Duration::from_millis(120), || {
            sup.e_stop_latched.load(Ordering::SeqCst)
        })
        .await;
        assert!(
            t0.elapsed() < Duration::from_millis(180),
            "fresh WS socket must latch E-stop without waiting for stalled executor Open: {:?}",
            t0.elapsed()
        );
        drop(ws_fresh);
        handle.stop_and_join();
    }

    // (c) Major #2 + Major #3: transferred active lease cleared on RT does 0 frees, AND 100 churn cycles
    //     with 63 open connections + gaps on ClosedConnections do 0 RT allocs/frees!
    {
        armd::diagnostics::alloc::time_this_thread();
        let mut core = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        });
        // Acquire a lease BEFORE handoff (legacy phase), then prewarm for RT transfer!
        let _g0 = core.acquire_lease("connection:transferred-holder").unwrap();
        core.rt_executor_owned = true;
        core.prewarm_rt_buffers();
        for id in 1..=63u64 {
            core.register_live_connection(id).unwrap();
        }
        let now = Instant::now();
        let _ = armd::diagnostics::alloc::take();

        // Clear the transferred active lease on RT -> MUST do 0 frees / 0 allocs!
        let _ = install_lease_disconnect(
            &mut core,
            &LeaseDisconnect {
                connection: ConnectionHandle::try_new(0, "connection:transferred-holder").unwrap(),
            },
            now,
        );
        assert_eq!(
            armd::diagnostics::alloc::take().calls,
            0,
            "clearing transferred active lease on RT must do 0 allocs/frees"
        );

        // 100 churn cycles of accept 64th (with non-contiguous IDs!) then close 64th -> 0 allocs!
        for k in 0..100u64 {
            let id = 100 + k * 2; // deliberate gaps every cycle
            core.register_live_connection(id).unwrap();
            core.mark_connection_closed(id);
        }
        assert_eq!(
            armd::diagnostics::alloc::take().calls,
            0,
            "100 connection churn cycles with gaps must do 0 RT allocs/frees"
        );
    }

    // (d) Major #8: committed preemption still delivers lease_lost(reason: "preempted") to evictee
    //     even if the preemptor immediately disconnects!
    {
        let (sup, addr, handle) = setup_mode(
            ArmConfig {
                lease_timeout_ms: 5_000,
                ..ArmConfig::rebot_dm()
            },
            OperatorAuth::disabled(),
            true,
        )
        .await;
        let handle = handle.unwrap();
        let mut ws_holder = connect_ws(addr, "").await;
        let g1 = ws_reply(
            &mut ws_holder,
            json!({"type": "acquire_lease", "client_id": "victim"}),
            &["lease_granted"],
        )
        .await["generation"]
            .as_u64()
            .unwrap();

        let mut ws_preemptor = connect_ws(addr, "").await;
        // Wait for preemptor's slot to finish owner registration before preempting & dropping immediately.
        wait_until(Duration::from_secs(2), || handle.live_connection_slots() == 2).await;
        send(
            &mut ws_preemptor,
            json!({"type": "acquire_lease", "client_id": "hit_and_run", "force": true}),
        )
        .await;
        // Wait briefly for the preempt request to reach the RT executor, then drop preemptor socket!
        tokio::time::sleep(Duration::from_millis(15)).await;
        drop(ws_preemptor);

        let lost = next_of(&mut ws_holder, &["lease_lost"]).await;
        assert_eq!(lost["generation"], g1);
        assert_eq!(lost["reason"], "preempted");

        drop(ws_holder);
        handle.stop_and_join();
        drop(sup);
    }
}

// ============================================================================
// Milestone L2: TorqueOn / TorqueOff transitions, BackgroundDisableRetry,
//               in-flight enable abort, WS clear_fault, REST lease gates,
//               and L2 zero-alloc RT proof
// ============================================================================

struct L2DriverControl {
    allow_enable_confirm: AtomicBool,
    allow_disable_confirm: AtomicBool,
    fail_enable_poll: AtomicBool,
    /// Remaining calls to `begin_torque_budgeted(false, 0)` that return `Err(WouldBlock)`.
    fail_disable_begin_remaining: AtomicUsize,
    /// When true, `begin_torque_budgeted(false, 0)` returns `Done(Unconfirmed)` instead of confirming.
    disable_always_unconfirmed: AtomicBool,
    /// When true, starting enable leaves `enable_state()` in `Unknown` (partial enable) until a
    /// disable attempt actually succeeds and confirms disabled.
    partial_enable_unknown_until_disable: AtomicBool,
    begin_enable_calls: AtomicUsize,
    begin_disable_calls: AtomicUsize,
    poll_enable_calls: AtomicUsize,
    set_torque_blocking_calls: AtomicUsize,
    abort_enable_calls: AtomicUsize,
    write_targets_calls: AtomicUsize,
}

impl Default for L2DriverControl {
    fn default() -> Self {
        Self {
            allow_enable_confirm: AtomicBool::new(true),
            allow_disable_confirm: AtomicBool::new(true),
            fail_enable_poll: AtomicBool::new(false),
            fail_disable_begin_remaining: AtomicUsize::new(0),
            disable_always_unconfirmed: AtomicBool::new(false),
            partial_enable_unknown_until_disable: AtomicBool::new(false),
            begin_enable_calls: AtomicUsize::new(0),
            begin_disable_calls: AtomicUsize::new(0),
            poll_enable_calls: AtomicUsize::new(0),
            set_torque_blocking_calls: AtomicUsize::new(0),
            abort_enable_calls: AtomicUsize::new(0),
            write_targets_calls: AtomicUsize::new(0),
        }
    }
}

struct L2MockDriver {
    dof: usize,
    positions: Vec<f32>,
    enabled: bool,
    partial_unknown: bool,
    pending: Option<bool>,
    clock: Option<MockClock>,
    ctrl: Arc<L2DriverControl>,
}

impl L2MockDriver {
    fn new(cfg: &ArmConfig, clock: Option<MockClock>, ctrl: Arc<L2DriverControl>) -> Self {
        Self {
            dof: cfg.dof,
            positions: cfg.resting_positions().to_vec(),
            enabled: false,
            partial_unknown: false,
            pending: None,
            clock,
            ctrl,
        }
    }

    fn now(&self) -> Instant {
        self.clock.as_ref().map_or_else(Instant::now, DriverClock::now)
    }
}

armd::memory_rt_ext!(L2MockDriver);

impl ArmDriver for L2MockDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            ..DriverCapabilities::default()
        }
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(self
            .positions
            .iter()
            .map(|&p| JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            })
            .collect())
    }

    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _deadline: Instant,
        _max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        out.clear();
        for &p in &self.positions {
            out.push(JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            });
        }
        Ok((self.dof as u16, false))
    }

    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        for &p in &self.positions {
            out.push(JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            });
        }
        Some(())
    }

    fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        self.ctrl.write_targets_calls.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }

    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        self.ctrl.set_torque_blocking_calls.fetch_add(1, Ordering::SeqCst);
        self.enabled = enable;
        Ok(())
    }

    fn begin_torque_budgeted(
        &mut self,
        enable: bool,
        _max_rx_frames: u16,
    ) -> Result<DrvTorqueProgress, ArmDriverError> {
        if enable {
            self.ctrl.begin_enable_calls.fetch_add(1, Ordering::SeqCst);
            if self.ctrl.partial_enable_unknown_until_disable.load(Ordering::SeqCst) {
                self.partial_unknown = true;
            }
            self.pending = Some(true);
            return Ok(DrvTorqueProgress::Pending {
                wake: self.now() + Duration::from_millis(2),
            });
        }
        self.ctrl.begin_disable_calls.fetch_add(1, Ordering::SeqCst);
        self.pending = None;
        let rem = self.ctrl.fail_disable_begin_remaining.load(Ordering::SeqCst);
        if rem > 0 {
            let _ = self.ctrl.fail_disable_begin_remaining.compare_exchange(
                rem,
                rem - 1,
                Ordering::SeqCst,
                Ordering::SeqCst,
            );
            return Err(ArmDriverError::Transport(TransportError::WouldBlock));
        }
        if self.ctrl.disable_always_unconfirmed.load(Ordering::SeqCst) {
            return Ok(DrvTorqueProgress::Done(TorqueOutcome::Unconfirmed));
        }
        if self.ctrl.allow_disable_confirm.load(Ordering::SeqCst) {
            self.enabled = false;
            self.partial_unknown = false;
            return Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed));
        }
        self.pending = Some(false);
        Ok(DrvTorqueProgress::Pending {
            wake: self.now() + Duration::from_millis(2),
        })
    }

    fn poll_torque_budgeted(
        &mut self,
        _deadline: Instant,
        _max_rx_frames: u16,
    ) -> Result<DrvTorqueProgress, ArmDriverError> {
        match self.pending {
            Some(true) => {
                self.ctrl.poll_enable_calls.fetch_add(1, Ordering::SeqCst);
                if self.ctrl.fail_enable_poll.load(Ordering::SeqCst) {
                    self.pending = None;
                    return Err(ArmDriverError::Timeout(1));
                }
                if self.ctrl.allow_enable_confirm.load(Ordering::SeqCst) {
                    self.pending = None;
                    self.enabled = true;
                    return Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed));
                }
                Ok(DrvTorqueProgress::Pending {
                    wake: self.now() + Duration::from_millis(5),
                })
            }
            Some(false) => {
                if self.ctrl.allow_disable_confirm.load(Ordering::SeqCst) {
                    self.pending = None;
                    self.enabled = false;
                    self.partial_unknown = false;
                    return Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed));
                }
                Ok(DrvTorqueProgress::Pending {
                    wake: self.now() + Duration::from_millis(5),
                })
            }
            None => Err(ArmDriverError::Timeout(0)),
        }
    }

    fn abort_enable(&mut self) {
        if self.pending == Some(true) {
            self.pending = None;
            self.ctrl.abort_enable_calls.fetch_add(1, Ordering::SeqCst);
        }
    }

    fn torque_transition_pending(&self) -> bool {
        self.pending.is_some()
    }

    fn clock_now(&self) -> Instant {
        self.now()
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn is_enabled(&self) -> bool {
        self.enabled
    }

    fn enable_state(&self) -> EnableState {
        if self.partial_unknown {
            EnableState::Unknown
        } else if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        dof == self.dof && Duration::from_millis(1) <= max_age
    }

    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::from_millis(1)); self.dof]
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        for _ in 0..self.dof {
            out.push(Some(Duration::from_millis(1)));
        }
    }

    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        for _ in 0..self.dof {
            out.push(Some(1));
        }
    }

    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(self.now()); self.dof]
    }

    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let t = self.now();
        out.clear();
        for _ in 0..self.dof {
            out.push(Some(t));
        }
    }

    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let t = self.now();
        out.clear();
        for _ in 0..self.dof {
            out.push(Some(t));
        }
    }

    fn feedback_seqs(&self) -> Vec<u64> {
        vec![1; self.dof]
    }

    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        for _ in 0..self.dof {
            out.push(1);
        }
    }

    fn fresh_joint_positions_into(
        &self,
        joints: &[usize],
        max_age: Duration,
        out: &mut [f32],
    ) -> bool {
        if Duration::from_millis(1) > max_age {
            return false;
        }
        for (dst, &j) in out.iter_mut().zip(joints.iter()) {
            let Some(&p) = self.positions.get(j) else {
                return false;
            };
            *dst = p;
        }
        true
    }
}

// ============================================================================
// 9. L2: WS /api/v1/torque & /api/v1/arm across BOTH owners + delayed hardware confirm
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_torque_arm_and_delayed_hardware_confirmation_both_owners() {
    ensure_tracing_subscriber();

    // (a) Driverless mock: parity across legacy and executor owners.
    for executor_mode in [false, true] {
        let (sup, addr, handle) = setup_mode(
            ArmConfig {
                lease_timeout_ms: 60_000,
                ..ArmConfig::rebot_dm()
            },
            OperatorAuth::disabled(),
            executor_mode,
        )
        .await;

        let mut ws = connect_ws(addr, "").await;
        let g = ws_reply(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "torque_ctrl", "seq": 1}),
            &["lease_granted"],
        )
        .await["generation"]
            .as_u64()
            .unwrap();
        let ep = sup.observation().await.unwrap().epoch_id;

        for (i, (path, enable, want_torqued, want_state)) in [
            ("/api/v1/torque", true, true, "Armed"),
            ("/api/v1/torque", false, false, "Idle"),
            ("/api/v1/arm", true, true, "Armed"),
            ("/api/v1/arm", false, false, "Idle"),
        ]
        .into_iter()
        .enumerate()
        {
            let req_id = (i + 1) as u64;
            let ack = ws_reply(
                &mut ws,
                json!({"type": "command", "request_id": req_id, "generation": g, "epoch_id": ep, "path": path, "body": {"enable": enable}}),
                &["command_ack", "command_reject"],
            )
            .await;
            assert_eq!(ack["type"], "command_ack", "mode={executor_mode} ack={ack}");
            assert_eq!(ack["status"], "accepted");
            assert_eq!(ack["request_id"], req_id);
            assert_eq!(ack["epoch_id"], ep);
            assert_eq!(ack["is_torqued"], want_torqued);
            assert_eq!(ack["safety_state"], want_state);
            assert_eq!(ack["control_mode"], "position");
        }

        // Wrong epoch does NOT consume request_id=10.
        let bad_ep = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 10, "generation": g, "epoch_id": ep + 99, "path": "/api/v1/torque", "body": {"enable": true}}),
            &["command_reject"],
        )
        .await;
        assert_eq!((bad_ep["status"].as_u64(), bad_ep["code"].as_str()), (Some(409), Some("EPOCH_MISMATCH")));

        // Wrong generation does NOT consume request_id=10.
        let bad_gen = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 10, "generation": g + 7, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
            &["command_reject"],
        )
        .await;
        assert_eq!((bad_gen["status"].as_u64(), bad_gen["code"].as_str()), (Some(409), Some("LEASE_LOST")));

        // Same request_id=10 now succeeds with valid epoch & generation.
        let ok10 = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 10, "generation": g, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
            &["command_ack"],
        )
        .await;
        assert_eq!(ok10["is_torqued"], true);

        // Duplicate request_id=10 fails with 400 INVALID_COMMAND (no epoch_id).
        let dup10 = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 10, "generation": g, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": false}}),
            &["command_reject"],
        )
        .await;
        assert_eq!((dup10["status"].as_u64(), dup10["code"].as_str()), (Some(400), Some("INVALID_COMMAND")));
        assert!(dup10.get("epoch_id").is_none(), "duplicate request_id must omit epoch_id: {dup10}");

        // Non-boolean enable and non-object body.
        let bad_en = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 11, "generation": g, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": "nope"}}),
            &["command_reject"],
        )
        .await;
        assert_eq!((bad_en["status"].as_u64(), bad_en["code"].as_str(), bad_en["message"].as_str()), (Some(400), Some("INVALID_COMMAND"), Some("enable must be boolean")));

        let bad_body = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 12, "generation": g, "epoch_id": ep, "path": "/api/v1/torque", "body": 42}),
            &["command_reject"],
        )
        .await;
        assert_eq!((bad_body["status"].as_u64(), bad_body["code"].as_str(), bad_body["message"].as_str()), (Some(400), Some("INVALID_COMMAND"), Some("Command body must be an object")));

        drop(ws);
        if let Some(h) = handle {
            h.stop_and_join();
        }
    }

    // (b) Executor mode with delayed hardware confirmation: WS `command_ack` MUST wait for
    //     confirmed `Outcome::Completed` terminal (NEVER sent on early Step 3 `Ack`).
    {
        // Match a 25 Hz (40 ms) executor release period so each release has 38 ms of TX budget
        // (`period - DAMIAO_TX_RELEASE_PUBLISH_MARGIN`), preventing spurious `BUDGET_EXPIRED`
        // under host CPU contention while keeping `L2MockDriver` sub-release confirmation fast.
        let cfg = ArmConfig {
            lease_timeout_ms: 60_000,
            control_frequency_hz: 25,
            ..ArmConfig::rebot_dm()
        };
        let ctrl = Arc::new(L2DriverControl::default());
        ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
        ctrl.allow_disable_confirm.store(false, Ordering::SeqCst);
        let drv = L2MockDriver::new(&cfg, None, ctrl.clone());
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
        let addr = serve_with_auth(sup.clone(), OperatorAuth::disabled()).await;
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(40)))
            .await
            .unwrap();
        wait_until(Duration::from_secs(10), || sup.hub().latest().is_some()).await;

        let mut ws = connect_ws(addr, "").await;
        let g = ws_reply(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "hw_ctrl", "seq": 1}),
            &["lease_granted"],
        )
        .await["generation"]
            .as_u64()
            .unwrap();
        let ep = sup.observation().await.unwrap().epoch_id;

        // Send TorqueOn while driver holds confirmation pending.
        send(
            &mut ws,
            json!({"type": "command", "request_id": 1, "generation": g, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
        )
        .await;
        wait_until(Duration::from_secs(10), || {
            ctrl.begin_enable_calls.load(Ordering::SeqCst) >= 1
                && ctrl.poll_enable_calls.load(Ordering::SeqCst) >= 1
        })
        .await;
        assert!(
            next_non_telemetry_within(&mut ws, Duration::from_millis(50))
                .await
                .is_none(),
            "WS command_ack must NOT arrive before hardware confirms TorqueOn"
        );
        assert!(
            !sup.observation().await.unwrap().is_torqued,
            "StateHub must not report is_torqued before hardware confirmation"
        );

        // Release hardware confirmation -> command_ack arrives with is_torqued=true, Armed.
        ctrl.allow_enable_confirm.store(true, Ordering::SeqCst);
        let ack_on = next_of(&mut ws, &["command_ack", "command_reject"]).await;
        assert_eq!(ack_on["type"], "command_ack", "{ack_on}");
        assert_eq!(ack_on["is_torqued"], true);
        assert_eq!(ack_on["safety_state"], "Armed");

        // Send TorqueOff while driver holds disable confirmation pending.
        send(
            &mut ws,
            json!({"type": "command", "request_id": 2, "generation": g, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": false}}),
        )
        .await;
        wait_until(Duration::from_secs(10), || {
            ctrl.begin_disable_calls.load(Ordering::SeqCst) >= 1
        })
        .await;
        assert!(
            next_non_telemetry_within(&mut ws, Duration::from_millis(50))
                .await
                .is_none(),
            "WS command_ack must NOT arrive before hardware confirms TorqueOff"
        );

        ctrl.allow_disable_confirm.store(true, Ordering::SeqCst);
        let ack_off = next_of(&mut ws, &["command_ack", "command_reject"]).await;
        assert_eq!(ack_off["type"], "command_ack", "{ack_off}");
        assert_eq!(ack_off["is_torqued"], false);
        assert_eq!(ack_off["safety_state"], "Idle");

        // Failed enable poll -> command_reject (ENABLE_FAILED) + fault latched + FailedHold (no rollback disable).
        ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
        ctrl.fail_enable_poll.store(true, Ordering::SeqCst);
        let before_dis = ctrl.begin_disable_calls.load(Ordering::SeqCst);
        let rej = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 3, "generation": g, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
            &["command_ack", "command_reject"],
        )
        .await;
        assert_eq!(rej["type"], "command_reject", "{rej}");
        assert_eq!(rej["code"], "ENABLE_FAILED", "{rej}");
        assert_eq!(
            ctrl.begin_disable_calls.load(Ordering::SeqCst),
            before_dis,
            "failed enable must enter FailedHold without rollback disable"
        );
        assert_eq!(ctrl.set_torque_blocking_calls.load(Ordering::SeqCst), 0);
        let obs = sup.observation().await.unwrap();
        assert!(obs.is_torqued, "FailedHold must keep is_torqued=true: {obs:?}");
        assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "{obs:?}");
        assert_eq!(
            obs.fault.as_ref().map(|f| f.code),
            Some(armd::FaultCode::EnableFailed),
            "FailedHold must latch FaultCode::EnableFailed: {obs:?}"
        );

        drop(ws);
        handle.stop_and_join();
    }
}

// ============================================================================
// 10. L2: In-flight TorqueTransition::Enable abort on preempt, disconnect, expiry
// ============================================================================

#[test]
fn in_flight_torque_enable_abort_on_preempt_disconnect_and_expiry() {
    ensure_tracing_subscriber();

    // (a) Preemption during in-flight TorqueOn aborts enable, runs single disable choke point,
    //     and delivers Terminal(Failed("LEASE_LOST")) strictly AFTER Step 6 publish and
    //     strictly BEFORE the replacement LeaseOutcome::Granted!
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let ctrl = Arc::new(L2DriverControl::default());
        ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
        let drv = L2MockDriver::new(&cfg, Some(mclock.clone()), ctrl.clone());
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.operator_auth_enforced = false;
        inner.prewarm_rt_buffers();
        let c1 = ConnectionHandle::from_ws_id(1).unwrap();
        let c2 = ConnectionHandle::from_ws_id(2).unwrap();
        inner.register_live_connection(1).unwrap();
        inner.register_live_connection(2).unwrap();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(21),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        let now = fx.now();
        let dl = now + Duration::from_secs(5);
        let a0 = fx.core.authority(&fx.ctx(now));
        b.submit(
            ClientId(1),
            1,
            a0,
            dl,
            Submit::Lease(LeaseRequest::Acquire(LeaseAcquire {
                connection: c1,
                label: armd::model::HolderLabel::new("holder"),
                has_label: true,
            })),
        )
        .unwrap();
        let _ = fx.step();
        let mut g1 = 0;
        b.poll(|_, r| {
            if let Reply::Lease { outcome: LeaseOutcome::Granted { generation, .. }, .. } = r {
                g1 = generation;
            }
            true
        });
        assert!(g1 >= 1);

        // Start in-flight TorqueOn on c1.
        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        let req_en = b
            .submit(
                ClientId(1),
                2,
                a1,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        let r_en = fx.step();
        assert!(r_en.command.unwrap().1.is_ok());
        assert!(fx.transition().is_some());
        b.poll(|_, _| true); // drain Ack

        // Preempt from c2 while TorqueOn is still pending!
        let a2 = fx.core.authority(&fx.ctx(fx.now()));
        let req_pre = b
            .submit(
                ClientId(2),
                1,
                a2,
                fx.now() + Duration::from_secs(5),
                Submit::Lease(LeaseRequest::Preempt(armd::rt_core::requests::lease::LeasePreempt {
                    connection: c2,
                    label: armd::model::HolderLabel::new("preemptor"),
                    operator: OperatorGrant::unenforced(),
                })),
            )
            .unwrap();
        let r_pre = fx.step();
        assert_eq!(
            r_pre.transition_ended.map(|(_, o)| o),
            Some(Outcome::Failed("LEASE_LOST"))
        );
        assert!(ctrl.abort_enable_calls.load(Ordering::SeqCst) >= 1);
        assert_eq!(
            ctrl.begin_disable_calls.load(Ordering::SeqCst),
            0,
            "aborted enable on preempt must enter FailedHold with no rollback disable"
        );
        assert_eq!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::On);
        assert!(fx.core.is_torqued);
        assert!(fx.core.safety.has_latched_fault_code(armd::FaultCode::EnableFailed));
        assert_eq!(ctrl.set_torque_blocking_calls.load(Ordering::SeqCst), 0);

        // Exact Step 7 ordering: aborted enable Terminal MUST arrive BEFORE replacement Grant!
        let mut replies = Vec::new();
        b.poll(|_, r| {
            replies.push(r);
            true
        });
        let term_pos = replies
            .iter()
            .position(|r| matches!(r, Reply::Terminal { request, outcome: Outcome::Failed("LEASE_LOST"), .. } if *request == req_en))
            .expect("aborted enable terminal must be emitted");
        let grant_pos = replies
            .iter()
            .position(|r| matches!(r, Reply::Lease { request, outcome: LeaseOutcome::Granted { .. }, .. } if *request == req_pre))
            .expect("preempt lease grant must be emitted");
        assert!(
            term_pos < grant_pos,
            "aborted enable Terminal (idx {term_pos}) must precede replacement Grant (idx {grant_pos}): {replies:?}"
        );
        let pub_snap = fx.core.core.hub().latest().unwrap();
        assert!(!pub_snap.owner.torque_transition_pending);
        assert!(pub_snap.owner.lease_generation > g1);
    }

    // (b) Disconnect during in-flight TorqueOn (via priority ConnLifecycleIntake) aborts enable,
    //     calls single disable choke point, and emits Terminal(Failed("DISCONNECTED")).
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let ctrl = Arc::new(L2DriverControl::default());
        ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
        let drv = L2MockDriver::new(&cfg, Some(mclock.clone()), ctrl.clone());
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.prewarm_rt_buffers();
        let c1 = ConnectionHandle::from_ws_id(1).unwrap();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(22),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        let exited = Arc::new(AtomicBool::new(false));
        let (lc_client, lc_intake) = conn_lifecycle_channel(exited);
        fx.attach_conn_lifecycle(lc_intake);

        let lc_ref = Arc::new(lc_client);
        let lc_open = lc_ref.clone();
        let open_th = std::thread::spawn(move || lc_open.open_sync(1));
        for _ in 0..5 {
            let _ = fx.step();
            lc_ref.drain_replies();
            if open_th.is_finished() {
                break;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(open_th.join().unwrap(), Ok(Ok(())));

        let a0 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            a0,
            fx.now() + Duration::from_secs(5),
            Submit::Lease(LeaseRequest::Acquire(LeaseAcquire {
                connection: c1,
                label: armd::model::HolderLabel::new("disc_holder"),
                has_label: true,
            })),
        )
        .unwrap();
        let _ = fx.step();
        b.poll(|_, _| true);

        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        let req_en = b
            .submit(
                ClientId(1),
                2,
                a1,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        b.poll(|_, _| true);

        let lc_disc = lc_ref.clone();
        let disc_th = std::thread::spawn(move || lc_disc.disconnect_sync(c1));
        let mut ended_outcome = None;
        for _ in 0..5 {
            let rep = fx.step();
            lc_ref.drain_replies();
            if let Some((_, o)) = rep.transition_ended {
                ended_outcome = Some(o);
            }
            if disc_th.is_finished() {
                break;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        let disc_res = disc_th.join().unwrap().unwrap();
        assert!(matches!(disc_res, LeaseOutcome::Disconnected { released: true, .. }));
        assert_eq!(ended_outcome, Some(Outcome::Failed("DISCONNECTED")));
        assert!(ctrl.abort_enable_calls.load(Ordering::SeqCst) >= 1);
        assert_eq!(
            ctrl.begin_disable_calls.load(Ordering::SeqCst),
            0,
            "aborted enable on disconnect must enter FailedHold with no rollback disable"
        );
        assert_eq!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::On);
        assert!(fx.core.is_torqued);
        assert!(fx.core.safety.has_latched_fault_code(armd::FaultCode::EnableFailed));
        assert_eq!(ctrl.set_torque_blocking_calls.load(Ordering::SeqCst), 0);

        let mut replies = Vec::new();
        b.poll(|_, r| {
            replies.push(r);
            true
        });
        assert!(
            replies.iter().any(|r| matches!(r, Reply::Terminal { request, outcome: Outcome::Failed("DISCONNECTED"), .. } if *request == req_en)),
            "expected DISCONNECTED terminal: {replies:?}"
        );
    }

    // (c) Lease expiry during in-flight TorqueOn aborts BEFORE any retry TX with LEASE_LOST.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 80,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let ctrl = Arc::new(L2DriverControl::default());
        ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
        let drv = L2MockDriver::new(&cfg, Some(mclock.clone()), ctrl.clone());
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.prewarm_rt_buffers();
        let c1 = ConnectionHandle::from_ws_id(1).unwrap();
        inner.register_live_connection(1).unwrap();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(23),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        let a0 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            a0,
            fx.now() + Duration::from_secs(5),
            Submit::Lease(LeaseRequest::Acquire(LeaseAcquire {
                connection: c1,
                label: armd::model::HolderLabel::new("exp_holder"),
                has_label: true,
            })),
        )
        .unwrap();
        let _ = fx.step();
        b.poll(|_, _| true);

        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        let req_en = b
            .submit(
                ClientId(1),
                2,
                a1,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        b.poll(|_, _| true);

        let polls_before = ctrl.poll_enable_calls.load(Ordering::SeqCst);
        // Advance virtual clock past lease_timeout (80ms) before the next release!
        mclock.advance(Duration::from_millis(100));
        let rep = fx.step();
        assert_eq!(rep.transition_ended.map(|(_, o)| o), Some(Outcome::Failed("LEASE_LOST")));
        assert_eq!(
            ctrl.poll_enable_calls.load(Ordering::SeqCst),
            polls_before,
            "expired enable must abort BEFORE calling poll_torque_budgeted"
        );
        assert!(ctrl.abort_enable_calls.load(Ordering::SeqCst) >= 1);
        assert_eq!(
            ctrl.begin_disable_calls.load(Ordering::SeqCst),
            0,
            "expired enable must enter FailedHold with no rollback disable"
        );
        assert_eq!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::On);
        assert!(fx.core.is_torqued);
        assert!(fx.core.safety.has_latched_fault_code(armd::FaultCode::EnableFailed));
        assert_eq!(ctrl.set_torque_blocking_calls.load(Ordering::SeqCst), 0);
        let mut replies = Vec::new();
        b.poll(|_, r| {
            replies.push(r);
            true
        });
        assert!(
            replies.iter().any(|r| matches!(r, Reply::Terminal { request, outcome: Outcome::Failed("LEASE_LOST"), .. } if *request == req_en)),
            "expected LEASE_LOST terminal on expiry: {replies:?}"
        );
    }

    // (d) Same-release Step 3 TorqueOn fenced by Disconnect at Step 4 (`BeforeTarget`):
    //     Step 6 MUST publish `torque_transition_pending == false`, and Step 7 MUST emit
    //     `Ack(req_en)` -> `Terminal(req_en, Failed("DISCONNECTED"))` strictly BEFORE lifecycle
    //     Disconnect resolves.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let ctrl = Arc::new(L2DriverControl::default());
        ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
        let drv = L2MockDriver::new(&cfg, Some(mclock.clone()), ctrl.clone());
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.prewarm_rt_buffers();
        let c1 = ConnectionHandle::from_ws_id(7).unwrap();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(24),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        let exited = Arc::new(AtomicBool::new(false));
        let (lc_client, lc_intake) = conn_lifecycle_channel(exited);
        fx.attach_conn_lifecycle(lc_intake);

        let lc_ref = Arc::new(lc_client);
        let lc_open = lc_ref.clone();
        let open_th = std::thread::spawn(move || lc_open.open_sync(7));
        for _ in 0..5 {
            let _ = fx.step();
            lc_ref.drain_replies();
            if open_th.is_finished() {
                break;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(open_th.join().unwrap(), Ok(Ok(())));

        let a0 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(7),
            1,
            a0,
            fx.now() + Duration::from_secs(5),
            Submit::Lease(LeaseRequest::Acquire(LeaseAcquire {
                connection: c1,
                label: armd::model::HolderLabel::new("same_rel_holder"),
                has_label: true,
            })),
        )
        .unwrap();
        let _ = fx.step();
        b.poll(|_, _| true);

        let lc_hook = lc_ref.clone();
        let fired = Arc::new(AtomicBool::new(false));
        let fired_c = fired.clone();
        fx.on_checkpoint(move |cp| {
            if cp == armd::rt_core::ops::Checkpoint::BeforeTarget && !fired_c.swap(true, Ordering::SeqCst) {
                lc_hook.enqueue_disconnect_detached(c1);
            }
        });

        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        let req_en = b
            .submit(
                ClientId(7),
                2,
                a1,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        let rep = fx.step();
        assert!(fired.load(Ordering::SeqCst), "BeforeTarget hook must fire in the same release");
        assert_eq!(
            rep.transition_ended.map(|(_, o)| o),
            Some(Outcome::Failed("DISCONNECTED")),
            "same-release Disconnect must abort and end the Step-3 TorqueOn before Step 6"
        );
        assert!(ctrl.abort_enable_calls.load(Ordering::SeqCst) >= 1);
        assert_eq!(
            ctrl.begin_disable_calls.load(Ordering::SeqCst),
            0,
            "same-release disconnected enable must enter FailedHold with no rollback disable"
        );
        assert_eq!(fx.core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::On);
        assert_eq!(ctrl.set_torque_blocking_calls.load(Ordering::SeqCst), 0);
        let pub_snap = fx.core.core.hub().latest().unwrap();
        assert!(
            !pub_snap.owner.torque_transition_pending,
            "Step 6 published snapshot must report torque_transition_pending == false"
        );
        assert_eq!(pub_snap.owner.lease_generation, 0);

        let mut replies = Vec::new();
        b.poll(|_, r| {
            replies.push(r);
            true
        });
        let ack_pos = replies
            .iter()
            .position(|r| matches!(r, Reply::Ack { request, .. } if *request == req_en))
            .expect("same-release TorqueOn must emit its broker Ack first");
        let term_pos = replies
            .iter()
            .position(|r| matches!(r, Reply::Terminal { request, outcome: Outcome::Failed("DISCONNECTED"), .. } if *request == req_en))
            .expect("same-release TorqueOn must emit its DISCONNECTED Terminal");
        assert!(
            ack_pos < term_pos,
            "Ack (idx {ack_pos}) must precede Terminal (idx {term_pos}): {replies:?}"
        );
    }
}
