
// ============================================================================
// 11. L2: BackgroundDisableRetry (bounded via single choke point, recovery + fault)
// ============================================================================

#[test]
fn background_disable_retry_bounded_choke_point_recovery_and_fault_exhaustion() {
    ensure_tracing_subscriber();

    // (a) Transient CAN TX failure on explicit TorqueOff recovers on retry 4 via single choke point.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let ctrl = Arc::new(L2DriverControl::default());
        ctrl.allow_enable_confirm.store(true, Ordering::SeqCst);
        ctrl.fail_disable_begin_remaining.store(3, Ordering::SeqCst);
        ctrl.allow_disable_confirm.store(true, Ordering::SeqCst);

        let drv = L2MockDriver::new(&cfg, Some(mclock.clone()), ctrl.clone());
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.prewarm_rt_buffers();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(31),
            Capacities { commands: 4, plans: 1, replies: 8 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        let a0 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            a0,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert_eq!(fx.step().transition_ended.map(|(_, o)| o), Some(Outcome::Completed));
        assert!(fx.core.is_torqued);

        // Explicit TorqueOff fails with transient transport error -> arms BackgroundDisableRetry.
        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            2,
            a1,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOff),
        )
        .unwrap();
        let r_fail = fx.step();
        assert!(r_fail.command.unwrap().1.is_ok());
        assert_eq!(
            r_fail.transition_ended.map(|(_, o)| o),
            Some(Outcome::Failed("DRIVER_WRITE_FAILED"))
        );
        assert!(fx.core.disable_pending);
        assert_eq!(ctrl.begin_disable_calls.load(Ordering::SeqCst), 1);

        // Step releases (20ms each): retries at >=25ms spacing until call 4 succeeds.
        for _ in 0..12 {
            let _ = fx.step();
            if !fx.core.disable_pending {
                break;
            }
        }
        assert!(!fx.core.disable_pending, "background disable must confirm once bus recovers");
        assert!(!fx.core.is_torqued);
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::Off);
        assert_eq!(ctrl.begin_disable_calls.load(Ordering::SeqCst), 4);
        assert_eq!(ctrl.set_torque_blocking_calls.load(Ordering::SeqCst), 0);
    }

    // (b) Persistent disable failure on explicit TorqueOff exhausts the exact bounded retry cap
    //     (1 initial + 8 retries = 9), latches specifically `StaticFault::DisableUnconfirmed`
    //     ("Torque disable has not been confirmed by fresh hardware feedback"), and NEVER restarts
    //     across ticks or `request_shutdown`.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let ctrl = Arc::new(L2DriverControl::default());
        ctrl.allow_enable_confirm.store(true, Ordering::SeqCst);
        ctrl.fail_disable_begin_remaining.store(100, Ordering::SeqCst);

        let drv = L2MockDriver::new(&cfg, Some(mclock.clone()), ctrl.clone());
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.lease_enabled = false;
        inner.prewarm_rt_buffers();
        inner.register_live_connection(1).unwrap();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(32),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        let a0 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            1,
            a0,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert_eq!(fx.step().transition_ended.map(|(_, o)| o), Some(Outcome::Completed));
        assert!(fx.core.is_torqued);

        // Explicit TorqueOff fails on call #1 -> arms BackgroundDisableRetry.
        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            2,
            a1,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOff),
        )
        .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert_eq!(ctrl.begin_disable_calls.load(Ordering::SeqCst), 1);
        assert!(fx.core.disable_pending);
        assert!(
            !matches!(
                fx.core.safety.state(),
                SafetyState::Fault(armd::FaultReason::Other(r))
                    if r == "Torque disable has not been confirmed by fresh hardware feedback"
            ),
            "DisableUnconfirmed must NOT be latched before retries exhaust: {:?}",
            fx.core.safety.state()
        );

        // 20 ms release steps with 25 ms retry spacing => each retry fires every 40 ms
        // (2 steps): 8 retries take 8 * 40 ms = 320 ms (16 steps) < 1 s lifetime.
        for _ in 0..20 {
            let _ = fx.step();
        }
        assert_eq!(
            ctrl.begin_disable_calls.load(Ordering::SeqCst),
            9,
            "expected exact 1 initial + 8 bounded retries = 9 calls on 20 ms timeline"
        );
        assert!(fx.core.disable_pending, "disable_pending must remain true until confirmed");
        let fault = fx.core.safety.fault().expect("exhaustion must latch fault");
        assert_eq!(fault.code, armd::safety::FaultCode::DriverWriteFailed);
        assert_eq!(
            fault.message.as_str(),
            "Torque disable has not been confirmed by fresh hardware feedback",
            "exhaustion must latch exact StaticFault::DisableUnconfirmed, got: {fault:?}"
        );
        assert!(matches!(fx.core.safety.state(), SafetyState::Fault(_)));
        assert!(fx.core.safety.has_latched_fault_code(armd::safety::FaultCode::DriverWriteFailed));
        assert_eq!(ctrl.set_torque_blocking_calls.load(Ordering::SeqCst), 0);

        // Advance well past both the 250 ms legacy fallback interval (wall + virtual) and the
        // 1 s retry window, and trigger `request_shutdown`: call count MUST stay 9.
        std::thread::sleep(Duration::from_millis(260));
        for _ in 0..55 {
            let _ = fx.step();
        }
        assert!(!fx.core.request_shutdown());
        for _ in 0..10 {
            let _ = fx.step();
        }
        assert_eq!(
            ctrl.begin_disable_calls.load(Ordering::SeqCst),
            9,
            "exhausted BackgroundDisableRetry must NEVER restart across ticks or request_shutdown"
        );
    }

    // (c) Pending driver disable handshake that stays pending across the retry window
    //     (`STOPPED_DISABLE_REQUEST_LIFETIME` = 1 s when stopped) MUST STILL exhaust and latch
    //     `StaticFault::DisableUnconfirmed` rather than bypassing the deadline forever.
    {
        struct StuckPendingDisableDriver {
            dof: usize,
            positions: Vec<f32>,
            enabled: bool,
            clock: MockClock,
            pending_disable: bool,
            disable_calls: Arc<AtomicUsize>,
        }

        impl ArmDriver for StuckPendingDisableDriver {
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
                    .map(|&p| JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 })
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
                    out.push(JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 });
                }
                Ok((self.dof as u16, false))
            }
            fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
                out.clear();
                for &p in &self.positions {
                    out.push(JointState { position: p, velocity: 0.0, torque: 0.0, temperature: 30.0 });
                }
                Some(())
            }
            fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
            fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
                self.enabled = enable;
                Ok(())
            }
            fn begin_disable_torque_budgeted(
                &mut self,
                kind: armd::driver::DisableKind,
                _: u16,
            ) -> Result<DrvTorqueProgress, ArmDriverError> {
                let call = self.disable_calls.fetch_add(1, Ordering::SeqCst) + 1;
                if call == 1 {
                    return Err(ArmDriverError::Transport(TransportError::WouldBlock));
                }
                let _ = kind;
                self.pending_disable = true;
                Ok(DrvTorqueProgress::Pending {
                    wake: self.clock.now() + Duration::from_millis(20),
                })
            }
            fn begin_torque_budgeted(&mut self, enable: bool, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
                if enable {
                    self.enabled = true;
                    return Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed));
                }
                unreachable!("disable routes through begin_disable_torque_budgeted")
            }
            fn poll_torque_budgeted(&mut self, _: Instant, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
                if self.pending_disable {
                    // Driver handshake genuinely stays Pending forever; `service_background_disable`
                    // must still terminate on `window_expired` even while `still_pending == true`
                    // and `attempts < BACKGROUND_DISABLE_MAX_RETRIES`.
                    return Ok(DrvTorqueProgress::Pending {
                        wake: self.clock.now() + Duration::from_millis(20),
                    });
                }
                Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed))
            }
            fn torque_transition_pending(&self) -> bool { self.pending_disable }
            fn is_enabled(&self) -> bool { self.enabled }
            fn enable_state(&self) -> EnableState {
                if self.enabled { EnableState::Enabled } else { EnableState::Disabled }
            }
            fn is_feedback_valid(&self) -> bool { true }
            fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::from_millis(1)); self.dof] }
            fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
                out.clear();
                out.resize(self.dof, Some(Duration::from_millis(1)));
            }
            fn has_driver_fresh_position_api(&self) -> bool {
                true
            }
            fn fresh_joint_positions_into(
                &self,
                joints: &[usize],
                max_age: Duration,
                out: &mut [f32],
            ) -> bool {
                if joints.is_empty() || out.len() < joints.len() || Duration::from_millis(1) > max_age {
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
            fn clock_now(&self) -> Instant { self.clock.now() }
        }

        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let disable_calls = Arc::new(AtomicUsize::new(0));
        let drv = StuckPendingDisableDriver {
            dof: cfg.dof,
            positions: cfg.resting_positions().to_vec(),
            enabled: false,
            clock: mclock.clone(),
            pending_disable: false,
            disable_calls: Arc::clone(&disable_calls),
        };
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.lease_enabled = false;
        inner.prewarm_rt_buffers();
        inner.register_live_connection(2).unwrap();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(33),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        let a0 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(2),
            1,
            a0,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert!(fx.core.is_torqued);

        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(2),
            2,
            a1,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOff),
        )
        .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert_eq!(disable_calls.load(Ordering::SeqCst), 1);

        // Advance 60 * 20 ms = 1200 ms > STOPPED_DISABLE_REQUEST_LIFETIME (1 s) while handshake stays Pending:
        // `service_background_disable` must terminate the stopped `DisableRequested` on `window_expired`
        // even while `still_pending == true` and `attempts < BACKGROUND_DISABLE_MAX_RETRIES`.
        for _ in 0..60 {
            let _ = fx.step();
        }
        assert_eq!(disable_calls.load(Ordering::SeqCst), 2);
        assert!(
            !fx.core.disable_pending,
            "expired stopped DisableRequested must clear disable_pending instead of retrying forever"
        );
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::On);
        assert!(matches!(fx.core.safety.state(), SafetyState::Fault(_)));
        assert!(fx.core.safety.has_latched_fault_code(armd::safety::FaultCode::DriverWriteFailed));
        for _ in 0..10 {
            let _ = fx.step();
        }
        assert_eq!(
            disable_calls.load(Ordering::SeqCst),
            2,
            "terminated pending disable must never restart after window expiry"
        );
    }
}

// ============================================================================
// 12. L2: TorqueOff Stop exemption, WS clear_fault OperatorGrant live revocation,
//         and REST /torque, /arm, /safety/clear_fault lease gates in executor mode
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ws_torque_off_exempt_across_stop_and_clear_fault_operator_grant_both_owners() {
    ensure_tracing_subscriber();

    for executor_mode in [false, true] {
        let auth = OperatorAuth::enforced("246810", 1800);
        let (sup, addr, handle) = setup_mode(
            ArmConfig {
                lease_timeout_ms: 5_000,
                ..ArmConfig::rebot_dm()
            },
            auth,
            executor_mode,
        )
        .await;
        let http = reqwest::Client::new();

        // REST /torque, /arm, /safety/clear_fault return 409 LEASE_REQUIRED with no lease.
        for (path, body) in [
            ("/api/v1/torque", json!({"enable": true})),
            ("/api/v1/arm", json!({"enable": true})),
            ("/api/v1/safety/clear_fault", json!({})),
        ] {
            let resp = http
                .post(format!("http://{addr}{path}"))
                .json(&body)
                .send()
                .await
                .unwrap();
            assert_eq!(resp.status(), reqwest::StatusCode::CONFLICT, "mode={executor_mode} path={path}");
            assert_eq!(resp.json::<Value>().await.unwrap()["code"], "LEASE_REQUIRED");
        }

        let mut ws = connect_ws(addr, "auth=explicit").await;
        let g = ws_reply(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "op_ctrl", "seq": 1}),
            &["lease_granted"],
        )
        .await["generation"]
            .as_u64()
            .unwrap();

        // With active WS lease, REST /torque, /arm, /safety/clear_fault return 409 LEASE_ACTIVE.
        for (path, body) in [
            ("/api/v1/torque", json!({"enable": true})),
            ("/api/v1/arm", json!({"enable": true})),
            ("/api/v1/safety/clear_fault", json!({})),
        ] {
            let resp = http
                .post(format!("http://{addr}{path}"))
                .json(&body)
                .send()
                .await
                .unwrap();
            assert_eq!(resp.status(), reqwest::StatusCode::CONFLICT, "mode={executor_mode} path={path}");
            assert_eq!(resp.json::<Value>().await.unwrap()["code"], "LEASE_ACTIVE");
        }

        // Arm, send urgent Stop, then TorqueOff -> TorqueOff succeeds across Stop!
        let ep0 = sup.observation().await.unwrap().epoch_id;
        let on = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 1, "generation": g, "epoch_id": ep0, "path": "/api/v1/torque", "body": {"enable": true}}),
            &["command_ack"],
        )
        .await;
        assert_eq!(on["is_torqued"], true);

        let stop_ack = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 2, "generation": g, "epoch_id": ep0, "path": "/api/v1/motion/stop", "body": {}}),
            &["command_ack"],
        )
        .await;
        assert_eq!(stop_ack["type"], "command_ack");

        let off = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 3, "generation": g, "epoch_id": ep0, "path": "/api/v1/torque", "body": {"enable": false}}),
            &["command_ack", "command_reject"],
        )
        .await;
        assert_eq!(off["type"], "command_ack", "mode={executor_mode} off={off}");
        assert_eq!(off["is_torqued"], false);
        assert_eq!(off["safety_state"], "Idle");

        // Trigger WS E-stop -> viewer clear_fault refused 403 OPERATOR_REQUIRED.
        let estop_sync = ws_reply(&mut ws, json!({"type": "estop"}), &["epoch_sync"]).await;
        let ep_estop = estop_sync["epoch_id"].as_u64().unwrap();
        assert_eq!(estop_sync["safety_state"], "EStop");

        let denied = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 4, "generation": g, "epoch_id": ep_estop, "path": "/api/v1/safety/clear_fault", "body": {}}),
            &["command_reject"],
        )
        .await;
        assert_eq!(
            (denied["status"].as_u64(), denied["code"].as_str(), denied["message"].as_str()),
            (Some(403), Some("OPERATOR_REQUIRED"), Some("Operator unlock is required for clear_fault (EStop latched)")),
            "mode={executor_mode} denied={denied}"
        );

        // Unlock via REST + WS auth -> invalid mit_recovery rejected 400, valid clear_fault succeeds!
        let unlock_resp: Value = http
            .post(format!("http://{addr}/api/v1/auth/unlock"))
            .json(&json!({"pin": "246810"}))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let token = unlock_resp["token"].as_str().unwrap().to_string();
        let auth_ack = ws_reply(
            &mut ws,
            json!({"type": "auth", "token": token, "seq": 1}),
            &["auth_ack"],
        )
        .await;
        assert_eq!(auth_ack["role"], "operator");

        let bad_mit = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 5, "generation": g, "epoch_id": ep_estop, "path": "/api/v1/safety/clear_fault", "body": {"mit_recovery": "wrong"}}),
            &["command_reject"],
        )
        .await;
        assert_eq!((bad_mit["status"].as_u64(), bad_mit["code"].as_str()), (Some(400), Some("INVALID_COMMAND")));

        let cleared = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 6, "generation": g, "epoch_id": ep_estop, "path": "/api/v1/safety/clear_fault", "body": {}}),
            &["command_ack", "command_reject"],
        )
        .await;
        assert_eq!(cleared["type"], "command_ack", "mode={executor_mode} cleared={cleared}");
        assert_eq!(cleared["safety_state"], "Idle");
        assert!(cleared["epoch_id"].as_u64().unwrap() > ep_estop);

        // Second E-stop + REST /api/v1/auth/lock revokes live OperatorGrant -> clear_fault immediately 403!
        let estop2 = ws_reply(&mut ws, json!({"type": "estop"}), &["epoch_sync"]).await;
        let ep_estop2 = estop2["epoch_id"].as_u64().unwrap();
        let lock_resp = http
            .post(format!("http://{addr}/api/v1/auth/lock"))
            .header("authorization", format!("Bearer {token}"))
            .send()
            .await
            .unwrap();
        assert_eq!(lock_resp.status(), reqwest::StatusCode::OK);

        let revoked = ws_reply(
            &mut ws,
            json!({"type": "command", "request_id": 7, "generation": g, "epoch_id": ep_estop2, "path": "/api/v1/safety/clear_fault", "body": {}}),
            &["command_reject"],
        )
        .await;
        assert_eq!(
            (revoked["status"].as_u64(), revoked["code"].as_str()),
            (Some(403), Some("OPERATOR_REQUIRED")),
            "revoked OperatorGrant must fail clear_fault live: mode={executor_mode} {revoked}"
        );

        drop(ws);
        if let Some(h) = handle {
            h.stop_and_join();
            // After executor exit, REST /torque, /arm, /safety/clear_fault return 503 OBSERVATION_UNAVAILABLE.
            for (path, body) in [
                ("/api/v1/torque", json!({"enable": true})),
                ("/api/v1/arm", json!({"enable": true})),
                ("/api/v1/safety/clear_fault", json!({})),
            ] {
                let dead = http
                    .post(format!("http://{addr}{path}"))
                    .json(&body)
                    .send()
                    .await
                    .unwrap();
                assert_eq!(dead.status(), reqwest::StatusCode::SERVICE_UNAVAILABLE);
                assert_eq!(dead.json::<Value>().await.unwrap()["code"], "OBSERVATION_UNAVAILABLE");
            }
        }
    }
}

// ============================================================================
// 13. L2: Zero-alloc / zero-free RT proof across torque transitions, retries,
//         abort, and LeaseClearFault with live tracing subscriber enabled
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zero_alloc_rt_l2_torque_and_clear_fault_with_tracing_enabled() {
    ensure_tracing_subscriber();

    // Positive control.
    armd::diagnostics::alloc::time_this_thread();
    let _ = armd::diagnostics::alloc::take();
    let probe: Vec<u8> = vec![0xCD; 256];
    std::hint::black_box(&probe);
    drop(probe);
    assert!(armd::diagnostics::alloc::take().calls > 0);

    // (a) Direct RT-path zero-alloc proof across TorqueOn/TorqueOff commit, refusal, failure,
    //     abort, BackgroundDisableRetry exhaustion, and LeaseClearFault (refusal + success).
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let auth = OperatorAuth::enforced("123456", 1800);
        let (tok, _) = auth.unlock("123456").unwrap();
        let grant_ok = auth.operator_grant(Some(&tok));
        let grant_denied = OperatorGrant::DENIED;

        let mclock = MockClock::new();
        let ctrl = Arc::new(L2DriverControl::default());
        let drv = L2MockDriver::new(&cfg, Some(mclock.clone()), ctrl.clone());
        let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        core.rt_executor_owned = true;
        core.operator_auth_enforced = true;
        core.prewarm_rt_buffers();
        for g in 1..=4 {
            let _ = core.tick_publish(0.005, g, false);
            let _ = core.core.hub().latest();
        }
        let c1 = ConnectionHandle::from_ws_id(1).unwrap();
        core.register_live_connection(1).unwrap();
        let now = mclock.now();
        let dl = now + Duration::from_secs(5);
        let snap0 = core.core.hub().latest().unwrap().owner;
        let arm = snap0.arm;
        let boot = snap0.boot;
        let p_acq = prepare_lease_acquire(&snap0, c1, "rt_l2_alloc", 1, now, dl).unwrap();
        let g1 = match install_lease_acquire(
            &mut core,
            &p_acq.request,
            &LeaseInstallCtx {
                expected_arm: arm,
                expected_boot: boot,
                stamp_arm: arm,
                stamp_boot: boot,
                now,
                request_id: 1,
                client: ClientId(1),
                deadline: dl,
                enforce_single_use: true,
            },
        ) {
            Ok(LeaseOutcome::Granted { generation, .. }) => generation,
            other => panic!("unexpected: {other:?}"),
        };

        let cctx = CommitCtx {
            arm,
            boot,
            now,
            stop_generation: 0,
        };
        let ws_rev = core.workspace_revision;
        let mk_tr = |req_id: u64, op: TransitionOp, ep: u64| Descriptor {
            stamp: Stamp {
                arm,
                boot,
                request: armd::rt_core::broker::RequestId(req_id),
                client: ClientId(1),
                client_seq: req_id,
                authority: Authority {
                    lease_generation: g1,
                    epoch: ep,
                    stop_generation: 0,
                    config_revision: ws_rev,
                    parent_generation: 0,
                },
                deadline: now + Duration::from_secs(60),
            },
            kind: armd::rt_core::broker::CommandKind::Transition(op),
        };

        let _ = armd::diagnostics::alloc::take();

        // 1. TorqueOff refused ARM_NOT_AT_RESTING_POSE (arm raised off rest pose) -> 0 alloc.
        let ep1 = core.safety.epoch_id();
        let saved_j1 = core.measured_positions[1];
        core.measured_positions[1] = saved_j1 + 0.5;
        let d_off_refuse = mk_tr(10, TransitionOp::TorqueOff, ep1);
        assert_eq!(
            core.commit_transition(&d_off_refuse, TransitionOp::TorqueOff, &cctx),
            Err("ARM_NOT_AT_RESTING_POSE")
        );
        core.measured_positions[1] = saved_j1;

        // 2. TorqueOn start -> poll confirmed -> TorqueOff start -> poll confirmed -> 0 alloc.
        ctrl.allow_enable_confirm.store(true, Ordering::SeqCst);
        let d_on = mk_tr(11, TransitionOp::TorqueOn, ep1);
        assert!(core.commit_transition(&d_on, TransitionOp::TorqueOn, &cctx).is_ok());
        let b1 = ServiceBudget::for_release(mclock.now(), mclock.now() + Duration::from_millis(20));
        let p1 = core.poll_hardware(&b1);
        assert_eq!(p1.torque, Some(Ok(armd::rt_core::ops::TorqueProgress::Done)));
        assert!(core.is_torqued);

        ctrl.allow_disable_confirm.store(false, Ordering::SeqCst);
        let d_off = mk_tr(12, TransitionOp::TorqueOff, ep1);
        assert!(core.commit_transition(&d_off, TransitionOp::TorqueOff, &cctx).is_ok());
        let p2 = core.poll_hardware(&b1);
        assert!(matches!(p2.torque, Some(Ok(armd::rt_core::ops::TorqueProgress::Pending { .. }))));
        ctrl.allow_disable_confirm.store(true, Ordering::SeqCst);
        let p3 = core.poll_hardware(&b1);
        assert_eq!(p3.torque, Some(Ok(armd::rt_core::ops::TorqueProgress::Done)));
        assert!(!core.is_torqued);
        assert_eq!(core.torque_intent(), armd::TorqueIntent::Off);

        // 3a. TorqueOn failure enters FailedHold with no rollback disable -> TorqueOff -> LeaseClearFault -> 0 alloc.
        ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
        ctrl.fail_enable_poll.store(true, Ordering::SeqCst);
        let before_dis = ctrl.begin_disable_calls.load(Ordering::SeqCst);
        let d_on_fail = mk_tr(13, TransitionOp::TorqueOn, ep1);
        assert!(core.commit_transition(&d_on_fail, TransitionOp::TorqueOn, &cctx).is_ok());
        let p_fail = core.poll_hardware(&b1);
        assert_eq!(p_fail.torque, Some(Err("ENABLE_FAILED")));
        assert_eq!(core.enable_lifecycle(), armd::supervisor::EnableLifecycle::FailedHold);
        assert_eq!(core.torque_intent(), armd::TorqueIntent::On);
        assert_eq!(ctrl.begin_disable_calls.load(Ordering::SeqCst), before_dis);

        let ep_fh = core.safety.epoch_id();
        let d_off_fh = mk_tr(14, TransitionOp::TorqueOff, ep_fh);
        assert!(core.commit_transition(&d_off_fh, TransitionOp::TorqueOff, &cctx).is_ok());
        assert_eq!(
            core.poll_hardware(&b1).torque,
            Some(Ok(armd::rt_core::ops::TorqueProgress::Done))
        );
        let cleared_fh = install_lease_clear_fault_rt(
            &mut core,
            c1,
            g1,
            Some(ep_fh),
            true,
            None,
            OwnerAuthPolicy::ClearFault,
            grant_ok,
            mclock.now(),
            mclock.now() + Duration::from_millis(20),
        );
        assert!(matches!(
            cleared_fh,
            LeaseClearFaultOutcome::Cleared { safety_state: SafetyState::Idle, .. }
        ), "{cleared_fh:?}");

        // 3b. Re-arm and test BackgroundDisableRetry exhaustion on transport-failed TorqueOff -> 0 alloc.
        ctrl.fail_enable_poll.store(false, Ordering::SeqCst);
        ctrl.allow_enable_confirm.store(true, Ordering::SeqCst);
        let ep_rearm = core.safety.epoch_id();
        let d_on_ok = mk_tr(15, TransitionOp::TorqueOn, ep_rearm);
        assert!(core.commit_transition(&d_on_ok, TransitionOp::TorqueOn, &cctx).is_ok());
        assert_eq!(
            core.poll_hardware(&b1).torque,
            Some(Ok(armd::rt_core::ops::TorqueProgress::Done))
        );

        ctrl.fail_disable_begin_remaining.store(20, Ordering::SeqCst);
        let d_off_fail = mk_tr(16, TransitionOp::TorqueOff, ep_rearm);
        assert!(core.commit_transition(&d_off_fail, TransitionOp::TorqueOff, &cctx).is_ok());
        assert!(core.disable_pending);
        for _ in 0..10 {
            mclock.advance(Duration::from_millis(30));
            let bn = ServiceBudget::for_release(mclock.now(), mclock.now() + Duration::from_millis(20));
            let _ = core.poll_hardware(&bn);
        }

        // 4. LeaseClearFault & TorquePreflight refusals -> 0 alloc.
        let ep_fault = core.safety.epoch_id();
        let now_f = mclock.now();
        let rd_f = now_f + Duration::from_millis(20);
        assert!(matches!(
            install_lease_clear_fault_rt(&mut core, c1, g1 + 1, Some(ep_fault), true, None, OwnerAuthPolicy::ClearFault, grant_ok, now_f, rd_f),
            LeaseClearFaultOutcome::LeaseLost { .. }
        ));
        assert!(matches!(
            install_lease_clear_fault_rt(&mut core, c1, g1, Some(ep_fault + 1), true, None, OwnerAuthPolicy::ClearFault, grant_ok, now_f, rd_f),
            LeaseClearFaultOutcome::EpochMismatch { consumed_request_id: false, .. }
        ));
        assert!(matches!(
            install_lease_clear_fault_rt(&mut core, c1, g1, Some(ep_fault), false, None, OwnerAuthPolicy::ClearFault, grant_ok, now_f, rd_f),
            LeaseClearFaultOutcome::InvalidRequestId
        ));
        assert!(matches!(
            install_lease_clear_fault_rt(&mut core, c1, g1, Some(ep_fault), true, None, OwnerAuthPolicy::ClearFault, grant_denied, now_f, rd_f),
            LeaseClearFaultOutcome::OperatorRequired { .. }
        ));
        assert!(matches!(
            install_lease_clear_fault_rt(&mut core, c1, g1, Some(ep_fault), true, Some("bad"), OwnerAuthPolicy::ClearFault, grant_ok, now_f, rd_f),
            LeaseClearFaultOutcome::InvalidBody { .. }
        ));
        // ClearFailed because disable_pending is still true -> 0 alloc!
        assert!(matches!(
            install_lease_clear_fault_rt(&mut core, c1, g1, Some(ep_fault), true, None, OwnerAuthPolicy::ClearFault, grant_ok, now_f, rd_f),
            LeaseClearFaultOutcome::ClearFailed { .. }
        ));
        // Live owner torque preflight (malformed & lease-lost & operator policy) -> 0 alloc!
        assert!(matches!(
            check_torque_owner_preflight(&mut core, c1, g1 + 1, Some(ep_fault), true, Some("bad"), OwnerAuthPolicy::None, grant_ok, now_f),
            Err(TorquePreflightError::LeaseLost { .. })
        ));
        assert!(matches!(
            check_torque_owner_preflight(&mut core, c1, g1, Some(ep_fault), true, Some("bad"), OwnerAuthPolicy::None, grant_ok, now_f),
            Err(TorquePreflightError::InvalidBody { .. })
        ));
        assert!(matches!(
            check_torque_owner_preflight(&mut core, c1, g1, Some(ep_fault), true, None, OwnerAuthPolicy::Operator(None), grant_denied, now_f),
            Err(TorquePreflightError::OperatorRequired { .. })
        ));

        // Confirm disable via TorqueOff, then LeaseClearFault succeeds -> 0 alloc!
        ctrl.fail_disable_begin_remaining.store(0, Ordering::SeqCst);
        ctrl.allow_disable_confirm.store(true, Ordering::SeqCst);
        let d_off_ok = mk_tr(17, TransitionOp::TorqueOff, ep_fault);
        assert!(core.commit_transition(&d_off_ok, TransitionOp::TorqueOff, &cctx).is_ok());
        let p_off_done = core.poll_hardware(&b1);
        assert_eq!(p_off_done.torque, Some(Ok(armd::rt_core::ops::TorqueProgress::Done)));
        assert!(!core.disable_pending);
        assert!(!core.is_torqued);
        assert_eq!(core.torque_intent(), armd::TorqueIntent::Off);
        let cleared = install_lease_clear_fault_rt(
            &mut core,
            c1,
            g1,
            Some(ep_fault),
            true,
            None,
            OwnerAuthPolicy::ClearFault,
            grant_ok,
            now_f,
            rd_f,
        );
        assert!(matches!(cleared, LeaseClearFaultOutcome::Cleared { safety_state: SafetyState::Idle, .. }), "{cleared:?}");

        // Refusal on TorqueOn while pending / after fault -> 0 alloc!
        ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
        ctrl.fail_enable_poll.store(false, Ordering::SeqCst);
        let ep_clean = core.safety.epoch_id();
        let cctx_clean = CommitCtx { arm, boot, now: now_f, stop_generation: 0 };
        let d_on2 = mk_tr(18, TransitionOp::TorqueOn, ep_clean);
        assert!(core.commit_transition(&d_on2, TransitionOp::TorqueOn, &cctx_clean).is_ok());
        // Fence displaced lease via disconnect while TorqueOn is pending -> abort_enable_transition_for_fenced_lease -> 0 alloc!
        ctrl.fail_disable_begin_remaining.store(0, Ordering::SeqCst);
        let _ = install_lease_disconnect(&mut core, &LeaseDisconnect { connection: c1 }, now_f);

        let stats = armd::diagnostics::alloc::take();
        assert_eq!(
            stats.calls, 0,
            "RT L2 torque transitions, retries, abort, and LeaseClearFault must do 0 allocs/frees: {stats:?}"
        );
    }

    // (b) Live `armd-control` whole-release zero-alloc proof (`alloc_timing = true`) across
    //     WS /api/v1/torque, /api/v1/arm, estop, and /api/v1/safety/clear_fault.
    {
        let auth = OperatorAuth::enforced("123456", 1800);
        let (tok_op, _) = auth.unlock("123456").unwrap();
        let sup = Arc::new(ArmSupervisor::new(ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        }));
        let addr = serve_with_auth(sup.clone(), auth).await;

        let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(5));
        ecfg.alloc_timing = true;
        let handle = sup.start_executor(ecfg).await.unwrap();

        wait_until(Duration::from_secs(2), || sup.tick_samples().len() >= 4).await;
        let _ = sup.fresh_snapshot(None).await.unwrap();
        wait_until(Duration::from_secs(2), || sup.tick_samples().len() >= 10).await;
        let baseline_samples = sup.tick_samples().len();

        let mut ws = connect_ws(addr, "auth=explicit").await;
        let g = ws_reply(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "l2_alloc_live", "seq": 1}),
            &["lease_granted"],
        )
        .await["generation"]
            .as_u64()
            .unwrap();
        let ep0 = sup.observation().await.unwrap().epoch_id;

        assert_eq!(
            ws_reply(
                &mut ws,
                json!({"type": "command", "request_id": 1, "generation": g, "epoch_id": ep0, "path": "/api/v1/torque", "body": {"enable": true}}),
                &["command_ack"],
            )
            .await["is_torqued"],
            true
        );
        assert_eq!(
            ws_reply(
                &mut ws,
                json!({"type": "command", "request_id": 2, "generation": g, "epoch_id": ep0, "path": "/api/v1/arm", "body": {"enable": false}}),
                &["command_ack"],
            )
            .await["is_torqued"],
            false
        );
        // Malformed torque body routes via MaintenanceOp::LeaseTorquePreflight -> 0 alloc on RT!
        assert_eq!(
            ws_reply(
                &mut ws,
                json!({"type": "command", "request_id": 3, "generation": g, "epoch_id": ep0, "path": "/api/v1/torque", "body": {"enable": "not_bool"}}),
                &["command_reject"],
            )
            .await["code"],
            "INVALID_COMMAND"
        );

        let ep1 = ws_reply(&mut ws, json!({"type": "estop"}), &["epoch_sync"])
            .await["epoch_id"]
            .as_u64()
            .unwrap();
        assert_eq!(
            ws_reply(
                &mut ws,
                json!({"type": "command", "request_id": 4, "generation": g, "epoch_id": ep1, "path": "/api/v1/safety/clear_fault", "body": {}}),
                &["command_reject"],
            )
            .await["code"],
            "OPERATOR_REQUIRED"
        );
        let _ = ws_reply(
            &mut ws,
            json!({"type": "auth", "token": tok_op, "seq": 1}),
            &["auth_ack"],
        )
        .await;
        assert_eq!(
            ws_reply(
                &mut ws,
                json!({"type": "command", "request_id": 5, "generation": g, "epoch_id": ep1, "path": "/api/v1/safety/clear_fault", "body": {}}),
                &["command_ack"],
            )
            .await["safety_state"],
            "Idle"
        );
        // Post-disconnect live authority preflight: malformed torque on a disconnected handle
        // MUST yield LEASE_LOST (not stale-snapshot INVALID_COMMAND) with 0 alloc on RT!
        let c_disc = ConnectionHandle::from_ws_id(999).unwrap();
        let bad_after_disc = sup
            .torque_ws(
                c_disc,
                g,
                Some(ep1),
                true,
                6,
                Err("enable must be boolean"),
                OwnerAuthPolicy::None,
                armd::auth::OperatorGrant::DENIED,
                sup.capture_admission_stamp(),
            )
            .await
            .unwrap();
        assert!(
            matches!(bad_after_disc, armd::rt_core::requests::lease::TorqueWsOutcome::LeaseLost { .. }),
            "disconnected handle must fail live authority with LeaseLost, got {bad_after_disc:?}"
        );

        let _ = ws.close(None).await;
        drop(ws);
        wait_until(Duration::from_secs(2), || handle.live_connection_slots() == 0).await;
        let end_step = handle.stats().steps.load(Ordering::Relaxed);
        wait_until(Duration::from_secs(2), || {
            handle.stats().steps.load(Ordering::Relaxed) >= end_step + 4
        })
        .await;

        let samples = sup.tick_samples();
        let nonzero: Vec<(usize, u32)> = samples[baseline_samples..]
            .iter()
            .enumerate()
            .filter(|(_, s)| s.usage.lock_alloc_calls > 0)
            .map(|(i, s)| (i, s.usage.lock_alloc_calls))
            .collect();
        assert!(
            nonzero.is_empty(),
            "live executor L2 releases must do 0 allocs/frees: {nonzero:?}"
        );
        assert_eq!(sup.inner().control_thread_attempts(), 0);
        handle.stop_and_join();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn m1_disconnect_fences_lease_first_both_owners_and_transfer_lock_over_500ms() {
    // Part A: Both owners (Legacy & Executor) fence the lease generation immediately on socket
    // close so zero dynamic output from that generation reaches the bus, before task cleanup.
    for executor_mode in [false, true] {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let ctrl = Arc::new(L2DriverControl::default());
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.set_driver(Box::new(L2MockDriver::new(&cfg, None, Arc::clone(&ctrl))))
            .await;
        let auth = OperatorAuth::disabled();
        let addr = serve_with_auth(sup.clone(), auth).await;

        let handle = if executor_mode {
            let h = sup
                .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                .await
                .unwrap();
            wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;
            Some(h)
        } else {
            sup.control_tick(0.02).await;
            None
        };

        let mut ws1 = connect_ws(addr, "").await;
        let g1 = ws_reply(
            &mut ws1,
            json!({"type": "acquire_lease", "client_id": "m1_holder", "seq": 1}),
            &["lease_granted"],
        )
        .await["generation"]
            .as_u64()
            .unwrap();
        let ep = sup.observation().await.unwrap().epoch_id;

        // Enable torque and verify bus writes happen while lease is active.
        assert_eq!(
            ws_reply(
                &mut ws1,
                json!({"type": "command", "request_id": 1, "generation": g1, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
                &["command_ack"],
            )
            .await["is_torqued"],
            true
        );

        if !executor_mode {
            // Legacy: hold the write lock while closing the socket -> immediate non-blocking fence
            // MUST fence the generation and suppress bus output BEFORE the lock is even released.
            let mut guard = sup.inner().write().await;
            let lease_client_id = guard
                .active_lease
                .as_ref()
                .expect("lease active before close")
                .client_id
                .clone();
            let conn_id: u64 = lease_client_id
                .strip_prefix("connection:")
                .expect("ws connection handle prefix")
                .parse()
                .expect("numeric ws connection id");
            assert_ne!(conn_id, 0);
            // Close the WS socket while the legacy write lock is held.
            let _ = ws1.close(None).await;
            drop(ws1);
            wait_until(Duration::from_secs(2), || {
                sup.is_connection_fenced_closed(conn_id) && sup.has_pending_disconnect_hold()
            })
            .await;
            assert!(
                sup.atomic_fenced_lease_gen() >= g1,
                "legacy socket close must fence lease generation immediately without blocking on write lock"
            );
            assert!(
                sup.has_pending_disconnect_hold(),
                "contended legacy close must queue fence and activate fail-closed hold"
            );
            let writes_before = ctrl.write_targets_calls.load(Ordering::SeqCst);
            guard.tick_control(0.02);
            let writes_after = ctrl.write_targets_calls.load(Ordering::SeqCst);
            assert_eq!(
                writes_after, writes_before,
                "zero bus output from fenced generation may reach driver while fail-closed hold is active"
            );
            assert_eq!(
                guard.current_active_lease_gen(),
                0,
                "fenced lease must not remain valid"
            );
            drop(guard);
            // Once lock is released, pending disconnect drains cleanly and hold clears.
            sup.control_tick(0.02).await;
            wait_until(Duration::from_secs(2), || {
                !sup.has_pending_disconnect_hold()
            })
            .await;
            let snap = sup.fresh_snapshot(None).await.unwrap();
            assert_eq!(snap.owner.lease_generation, 0);
        } else {
            // Executor: start a stalled enable transition (after disabling first) OR verify live
            // disconnect immediately fences `g1`, aborts in-flight enable, and emits zero further
            // enable polls / bus writes for `g1`.
            assert_eq!(
                ws_reply(
                    &mut ws1,
                    json!({"type": "command", "request_id": 2, "generation": g1, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": false}}),
                    &["command_ack"],
                )
                .await["is_torqued"],
                false
            );
            ctrl.allow_enable_confirm.store(false, Ordering::SeqCst);
            send(
                &mut ws1,
                json!({"type": "command", "request_id": 3, "generation": g1, "epoch_id": ep, "path": "/api/v1/torque", "body": {"enable": true}}),
            )
            .await;
            wait_until(Duration::from_secs(2), || {
                ctrl.begin_enable_calls.load(Ordering::SeqCst) >= 2
            })
            .await;
            let _ = ws1.close(None).await;
            drop(ws1);
            wait_until(Duration::from_secs(2), || {
                sup.atomic_fenced_lease_gen() >= g1
                    && handle.as_ref().unwrap().live_connection_slots() == 0
            })
            .await;
            let snap = sup.fresh_snapshot(None).await.unwrap();
            assert_eq!(snap.owner.lease_generation, 0);
            assert!(snap.owner.fenced_lease_generation >= g1);
            assert!(
                ctrl.abort_enable_calls.load(Ordering::SeqCst) >= 1,
                "executor socket close must abort in-flight enable for fenced generation"
            );
        }

        if let Some(h) = handle {
            h.stop_and_join();
        }
    }

    // Part B: Live owner transfer (`OWNER_TRANSFERRING`) with the legacy write lock held for
    // > 500 ms (650 ms): teardown MUST never return unfenced, MUST queue the fence and fail
    // closed (hold), and RT MUST NEVER inherit the stale connection or lease once transfer finishes.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let ctrl = Arc::new(L2DriverControl::default());
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
        sup.set_driver(Box::new(L2MockDriver::new(&cfg, None, Arc::clone(&ctrl))))
            .await;
        sup.control_tick(0.02).await;

        let conn = ConnectionHandle::from_ws_id(42).unwrap();
        sup.register_ws_connection(conn.id()).await.unwrap();
        let grant = sup
            .acquire_lease_ws(conn, "m1_transfer_holder", 1)
            .await
            .unwrap();
        let LeaseOutcome::Granted { generation: g1, .. } = grant else {
            panic!("expected lease grant, got {grant:?}");
        };
        // Enable torque under the active lease so bus writes would occur if unfenced.
        {
            let mut inner = sup.inner().write().await;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            let _ = SupervisorInner::enable_torque(admitted).unwrap();
        }
        sup.control_tick(0.02).await;
        assert!(ctrl.write_targets_calls.load(Ordering::SeqCst) >= 1);

        // Hold the legacy write lock for > 500 ms while starting ownership transfer.
        let mut write_guard = sup.inner().write().await;

        let sup_transfer = Arc::clone(&sup);
        let transfer_task = tokio::spawn(async move {
            sup_transfer
                .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                .await
        });
        wait_until(Duration::from_secs(2), || {
            sup.owner_mode() == armd::supervisor::OWNER_TRANSFERRING
        })
        .await;

        // Run disconnect teardown during `OWNER_TRANSFERRING` while write_guard stays held for 650 ms.
        let sup_disc = Arc::clone(&sup);
        let disc_task = tokio::spawn(async move {
            sup_disc.fence_ws_connection_immediate(conn, g1);
            sup_disc.disconnect_ws_connection(conn).await
        });

        // Wait past the 500 ms settle bound (650 ms total) while STILL holding write_guard.
        tokio::time::sleep(Duration::from_millis(650)).await;
        let _disc_out = tokio::time::timeout(Duration::from_secs(2), disc_task)
            .await
            .expect("disconnect_ws_connection must return bounded even while transfer lock is held > 500 ms")
            .unwrap();

        // Even though disconnect_ws_connection hit its 500 ms bound while the lock was held:
        // it MUST NEVER return unfenced — connection is fenced closed, lease gen fenced,
        // queued to owner, and fail-closed hold blocks bus output!
        assert!(
            sup.is_connection_fenced_closed(conn.id()),
            "teardown during >500ms transfer lock must fence connection closed"
        );
        assert!(
            sup.atomic_fenced_lease_gen() >= g1,
            "teardown during >500ms transfer lock must fence lease generation"
        );
        assert!(
            sup.has_pending_disconnect_hold(),
            "teardown during >500ms transfer lock must queue fence and fail closed (hold)"
        );
        let writes_before = ctrl.write_targets_calls.load(Ordering::SeqCst);
        write_guard.tick_control(0.02);
        let writes_after = ctrl.write_targets_calls.load(Ordering::SeqCst);
        assert_eq!(
            writes_after, writes_before,
            "fail-closed hold must block bus output while queued disconnect fence is pending"
        );

        // Now release write_guard so transfer to RT executor completes.
        drop(write_guard);
        let handle = transfer_task
            .await
            .unwrap()
            .expect("ownership transfer must succeed cleanly after write_guard drops");
        assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);

        // Verify RT NEVER inherited the stale connection or lease!
        assert!(
            !sup.has_pending_disconnect_hold(),
            "transfer handoff must drain all queued disconnect fences before spawning RT"
        );
        assert_eq!(
            handle.live_connection_slots(),
            0,
            "RT must never inherit a stale closed connection"
        );
        let snap = sup.fresh_snapshot(None).await.unwrap();
        assert_eq!(
            snap.owner.lease_generation, 0,
            "RT must never inherit a stale lease from a connection closed during transfer"
        );
        assert!(
            snap.owner.lease_owner.is_none(),
            "RT must have no lease owner after transfer drain"
        );
        assert!(
            snap.owner.fenced_lease_generation >= g1,
            "RT must preserve the fenced generation across handoff"
        );
        // Stale connection cannot re-open or renew on RT.
        assert!(
            sup.register_ws_connection(conn.id()).await.is_err(),
            "stale closed connection ID must be rejected by RT"
        );
        // A brand-new connection can cleanly open and acquire a fresh generation > g1 on RT.
        let conn2 = ConnectionHandle::from_ws_id(43).unwrap();
        sup.register_ws_connection(conn2.id()).await.unwrap();
        let g2 = match sup
            .acquire_lease_ws(conn2, "m1_fresh_rt", 1)
            .await
            .unwrap()
        {
            LeaseOutcome::Granted { generation, .. } => generation,
            other => panic!("expected fresh lease on RT, got {other:?}"),
        };
        assert!(g2 > g1);
        let _ = sup.disconnect_ws_connection(conn2).await;
        handle.stop_and_join();
    }
}
