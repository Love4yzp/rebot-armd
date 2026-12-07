
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m2_raw_broker_rejects_unregistered_client_ids_and_binds_client_to_lease_holder() {
    use armd::rt_core::ops::Primitive;
    use armd::rt_core::requests::actions::{ActionSubmit, BeginMacroSpec, MacroKind};

    // (a) Deterministic raw Broker + ReleaseFixture: unregistered non-zero IDs are rejected even
    //     with `lease_enabled = false` (no `require_registered = false` bypass), and when
    //     `lease_enabled = true`, raw broker descriptors MUST belong to a registered connection
    //     AND match the current lease holder (`active_lease_conn_id`), not only `lease_generation`.
    {
        let mut inner = SupervisorInner::new(ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        });
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new(
            inner,
            BootId(61),
            Capacities { commands: 8, plans: 2, replies: 16 },
        );
        let a0 = fx.core.authority(&fx.ctx(fx.now()));
        let dl = fx.now() + Duration::from_secs(5);

        // Even with lease_enabled = false, unregistered non-zero ClientId(777) MUST be refused.
        b.submit(ClientId(777), 1, a0, dl, Submit::Immediate(ImmediateOp::TorqueOn))
            .unwrap();
        assert_eq!(fx.step().command.unwrap().1, Err("DISCONNECTED"));
        assert!(!fx.core.is_torqued);

        // Registered ClientId(1) succeeds.
        b.submit(ClientId(1), 1, a0, dl, Submit::Immediate(ImmediateOp::TorqueOn))
            .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert!(fx.core.is_torqued);
    }

    // (b) Live RT executor raw `handle.broker()` attack surface:
    //     c1 (id=10) holds lease g1; c2 (id=11) is a registered live non-holder; id=999 is
    //     unregistered; id=0 is zero sentinel.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        }));
        let handle = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

        let c1 = ConnectionHandle::from_ws_id(10).unwrap();
        let c2 = ConnectionHandle::from_ws_id(11).unwrap();
        sup.register_ws_connection(c1.id()).await.unwrap();
        sup.register_ws_connection(c2.id()).await.unwrap();
        let g1 = match sup.acquire_lease_ws(c1, "m2_holder", 1).await.unwrap() {
            LeaseOutcome::Granted { generation, .. } => generation,
            other => panic!("expected lease grant for c1, got {other:?}"),
        };

        let snap = sup.fresh_snapshot(None).await.unwrap();
        let valid_auth = Authority {
            lease_generation: g1,
            epoch: snap.owner.epoch,
            stop_generation: snap.owner.stop_generation,
            config_revision: snap.owner.config_revision,
            parent_generation: 0,
        };
        let dl = Instant::now() + Duration::from_secs(5);
        let submit_raw = |client: ClientId, seq: u64, what: Submit<'_, armd::rt_core::ops::PlanSlot>| {
            let req = handle
                .broker()
                .lock()
                .unwrap()
                .submit(client, seq, valid_auth, dl, what)
                .unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            loop {
                let mut got = None;
                handle.broker().lock().unwrap().poll(|_, r| {
                    if r.request() == req {
                        got = Some(r);
                    }
                    true
                });
                if let Some(r) = got {
                    return r;
                }
                assert!(Instant::now() < deadline, "timed out waiting for raw broker reply");
                std::thread::sleep(Duration::from_millis(2));
            }
        };

        // 1. Unregistered ClientId(999) with valid lease_generation g1 MUST fail DISCONNECTED across
        //    Heartbeat, TorqueOn, TorqueOff, Install, and Action(BeginMacro).
        assert!(matches!(
            submit_raw(ClientId(999), 1, Submit::Immediate(ImmediateOp::Heartbeat)),
            Reply::Refused { code: "DISCONNECTED", .. }
        ));
        assert!(matches!(
            submit_raw(ClientId(999), 2, Submit::Immediate(ImmediateOp::TorqueOn)),
            Reply::Refused { code: "DISCONNECTED", .. }
        ));
        assert!(matches!(
            submit_raw(ClientId(999), 3, Submit::Immediate(ImmediateOp::TorqueOff)),
            Reply::Refused { code: "DISCONNECTED", .. }
        ));
        let q = [0.0f32; 7];
        let mut q2 = q;
        q2[0] = 0.05;
        let prim = Primitive::joint_quintic(&q, &q2, 0.5).unwrap();
        assert!(matches!(
            submit_raw(ClientId(999), 4, Submit::Install(&|s| s.set(prim))),
            Reply::Refused { code: "DISCONNECTED", .. }
        ));
        let macro_spec = BeginMacroSpec {
            kind: MacroKind::Grasp,
            prepared_boot: handle.boot(),
            admission_request_id: 77_001,
            check_start: false,
            dof: 7,
            start: [0.0; armd::rt_core::mailbox::MAX_DOF],
            check_workspace_revision: false,
            calibration_revision: None,
            poses_revision: None,
            sequences_revision: None,
            grasp_setup_revision: None,
            gripper_calib_revision: None,
            power_budget_revision: None,
            macro_deadline: None,
            measurement_ref_expires_at: None,
            measurement_ref_return_joints: None,
            timeout_code: armd::safety::BoundedText::new("MACRO_TIMEOUT"),
            orientation_levelled: false,
            j7_intent_only: false,
            task: armd::model::HolderLabel::new(""),
            tag: armd::model::HolderLabel::new(""),
            tag_present: false,
        };
        assert!(matches!(
            submit_raw(ClientId(999), 5, Submit::Action(ActionSubmit::BeginMacro(macro_spec))),
            Reply::Refused { code: "DISCONNECTED", .. }
        ));

        // 2. Zero ClientId(0) with valid lease_generation g1 MUST fail DISCONNECTED.
        assert!(matches!(
            submit_raw(ClientId(0), 1, Submit::Immediate(ImmediateOp::TorqueOn)),
            Reply::Refused { code: "DISCONNECTED", .. }
        ));

        // 3. Registered NON-HOLDER ClientId(c2) presenting holder c1's valid generation g1 MUST
        //    fail LEASE_LOST across Heartbeat, TorqueOn, TorqueOff, Install, and Action!
        assert!(matches!(
            submit_raw(ClientId(c2.id()), 1, Submit::Immediate(ImmediateOp::Heartbeat)),
            Reply::Refused { code: "LEASE_LOST", .. }
        ));
        assert!(matches!(
            submit_raw(ClientId(c2.id()), 2, Submit::Immediate(ImmediateOp::TorqueOn)),
            Reply::Refused { code: "LEASE_LOST", .. }
        ));
        assert!(matches!(
            submit_raw(ClientId(c2.id()), 3, Submit::Immediate(ImmediateOp::TorqueOff)),
            Reply::Refused { code: "LEASE_LOST", .. }
        ));
        assert!(matches!(
            submit_raw(ClientId(c2.id()), 4, Submit::Install(&|s| s.set(prim))),
            Reply::Refused { code: "LEASE_LOST", .. }
        ));
        let macro_spec2 = BeginMacroSpec {
            admission_request_id: 77_002,
            ..macro_spec
        };
        assert!(matches!(
            submit_raw(ClientId(c2.id()), 5, Submit::Action(ActionSubmit::BeginMacro(macro_spec2))),
            Reply::Refused { code: "LEASE_LOST", .. }
        ));
        assert!(!sup.fresh_snapshot(None).await.unwrap().owner.is_torqued);

        // 4. Registered HOLDER ClientId(c1) with generation g1 commits cleanly!
        assert!(matches!(
            submit_raw(ClientId(c1.id()), 1, Submit::Immediate(ImmediateOp::Heartbeat)),
            Reply::Ack { .. }
        ));
        assert!(matches!(
            submit_raw(ClientId(c1.id()), 2, Submit::Immediate(ImmediateOp::TorqueOn)),
            Reply::Ack { .. }
        ));
        assert!(sup.fresh_snapshot(None).await.unwrap().owner.is_torqued);

        let _ = sup.disconnect_ws_connection(c1).await;
        let _ = sup.disconnect_ws_connection(c2).await;
        handle.stop_and_join();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn m3_clear_fault_rechecks_authority_before_hardware_reset_and_final_clear() {
    use armd::rt_core::requests::lease::install_lease_clear_fault_legacy;

    struct M3HookDriver {
        dof: usize,
        positions: Vec<f32>,
        hw_fault: Arc<AtomicBool>,
        clear_fault_calls: Arc<AtomicUsize>,
        on_preflight: Arc<Mutex<Option<Box<dyn FnOnce() + Send>>>>,
    }

    impl ArmDriver for M3HookDriver {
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
            if let Some(cb) = self.on_preflight.lock().unwrap().take() {
                cb();
            }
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
            Ok(())
        }
        fn set_torque(&mut self, _enable: bool) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn is_enabled(&self) -> bool {
            false
        }
        fn enable_state(&self) -> EnableState {
            EnableState::Disabled
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            vec![Some(Duration::from_millis(1)); self.dof]
        }
        fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
            if let Some(cb) = self.on_preflight.lock().unwrap().take() {
                cb();
            }
            out.clear();
            out.resize(self.dof, Some(Duration::from_millis(1)));
        }
        fn check_hardware_status(&self) -> Result<(), ArmDriverError> {
            if self.hw_fault.load(Ordering::SeqCst) {
                Err(ArmDriverError::HardwareFault("motor fault latched".into()))
            } else {
                Ok(())
            }
        }
        fn has_hardware_fault(&self) -> bool {
            self.hw_fault.load(Ordering::SeqCst)
        }
        fn clear_fault(&mut self) -> Result<(), ArmDriverError> {
            self.clear_fault_calls.fetch_add(1, Ordering::SeqCst);
            self.hw_fault.store(false, Ordering::SeqCst);
            Ok(())
        }
        fn clear_fault_budgeted(&mut self, _deadline: Instant) -> Result<(), ArmDriverError> {
            self.clear_fault_calls.fetch_add(1, Ordering::SeqCst);
            self.hw_fault.store(false, Ordering::SeqCst);
            Ok(())
        }
    }

    let make_case = |hw_fault_init: bool, estop: bool| {
        let cfg = ArmConfig {
            lease_timeout_ms: 5_000,
            ..ArmConfig::rebot_dm()
        };
        let hw_fault = Arc::new(AtomicBool::new(hw_fault_init));
        let clear_fault_calls = Arc::new(AtomicUsize::new(0));
        let on_preflight: Arc<Mutex<Option<Box<dyn FnOnce() + Send>>>> =
            Arc::new(Mutex::new(None));
        let drv = M3HookDriver {
            dof: cfg.dof,
            positions: cfg.resting_positions().to_vec(),
            hw_fault: Arc::clone(&hw_fault),
            clear_fault_calls: Arc::clone(&clear_fault_calls),
            on_preflight: Arc::clone(&on_preflight),
        };
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.operator_auth_enforced = true;
        inner.feedback_numeric_valid = true;
        inner.tick(0.02);
        let c1 = ConnectionHandle::from_ws_id(1).unwrap();
        inner.register_live_connection(c1.id()).unwrap();
        let now = Instant::now();
        let ctx = LeaseInstallCtx {
            expected_arm: armd::rt_core::ids::ArmId::LOCAL,
            expected_boot: BootId(71),
            stamp_arm: armd::rt_core::ids::ArmId::LOCAL,
            stamp_boot: BootId(71),
            now,
            request_id: 90_001,
            client: ClientId(c1.id()),
            deadline: now + Duration::from_secs(5),
            enforce_single_use: false,
        };
        let LeaseOutcome::Granted { generation: g1, .. } = install_lease_acquire(
            &mut inner,
            &LeaseAcquire {
                connection: c1,
                label: armd::model::HolderLabel::new("m3_holder"),
                has_label: true,
            },
            &ctx,
        )
        .unwrap() else {
            panic!("expected lease grant");
        };
        if estop {
            inner.safety.trigger_e_stop();
            inner.e_stop_latched.store(true, Ordering::SeqCst);
        } else {
            // Non-recoverable HardwareFault
            inner.safety.latch(
                armd::FaultKind::Other,
                armd::safety::FaultDetail::formatted(armd::FaultCode::HardwareFault, |buf| {
                    buf.push_str("m3 non-recoverable hardware fault");
                }),
            );
        }
        assert!(
            !inner.safety.recoverable(),
            "fault under test must be non-recoverable"
        );
        (inner, c1, g1, hw_fault, clear_fault_calls, on_preflight)
    };

    // 1. Lock operator session DURING driver preflight -> NO hardware reset, NO clear (BOTH owners).
    for use_rt in [false, true] {
        let auth = OperatorAuth::enforced("123456", 1800);
        let (tok, _) = auth.unlock("123456").unwrap();
        let grant = auth.operator_grant(Some(&tok));
        let (mut inner, c1, g1, hw_fault, clear_calls, on_preflight) = make_case(true, false);
        let auth_lock = auth.clone();
        let tok_lock = tok.clone();
        *on_preflight.lock().unwrap() = Some(Box::new(move || {
            auth_lock.lock(Some(&tok_lock));
        }));
        let ep = inner.safety.epoch_id();
        let now = Instant::now();
        let out = if use_rt {
            install_lease_clear_fault_rt(
                &mut inner,
                c1,
                g1,
                Some(ep),
                true,
                None,
                OwnerAuthPolicy::ClearFault,
                grant,
                now,
                now + Duration::from_millis(50),
            )
        } else {
            install_lease_clear_fault_legacy(
                &mut inner,
                c1,
                g1,
                Some(ep),
                true,
                None,
                false,
                OwnerAuthPolicy::ClearFault,
                grant,
                now,
            )
            .unwrap()
        };
        assert!(
            matches!(out, LeaseClearFaultOutcome::OperatorRequired { .. }),
            "locking operator session during preflight must abort before hardware reset (use_rt={use_rt}): {out:?}"
        );
        assert_eq!(
            clear_calls.load(Ordering::SeqCst),
            0,
            "hardware reset MUST NOT be sent once operator session is locked (use_rt={use_rt})"
        );
        assert!(hw_fault.load(Ordering::SeqCst), "hardware fault must stay untouched");
        assert!(
            inner.safety.state().is_stopped(),
            "safety fault must NOT clear when session locked during preflight (use_rt={use_rt})"
        );
    }

    // 2. Lock operator session DURING driver preflight before final clear (no hw reset needed,
    //    E-stop latched) -> NO clear on BOTH owners.
    for use_rt in [false, true] {
        let auth = OperatorAuth::enforced("123456", 1800);
        let (tok, _) = auth.unlock("123456").unwrap();
        let grant = auth.operator_grant(Some(&tok));
        let (mut inner, c1, g1, _hw_fault, clear_calls, on_preflight) = make_case(false, true);
        let auth_lock = auth.clone();
        let tok_lock = tok.clone();
        *on_preflight.lock().unwrap() = Some(Box::new(move || {
            auth_lock.lock(Some(&tok_lock));
        }));
        let ep = inner.safety.epoch_id();
        let now = Instant::now();
        let out = if use_rt {
            install_lease_clear_fault_rt(
                &mut inner,
                c1,
                g1,
                Some(ep),
                true,
                None,
                OwnerAuthPolicy::ClearFault,
                grant,
                now,
                now + Duration::from_millis(50),
            )
        } else {
            install_lease_clear_fault_legacy(
                &mut inner,
                c1,
                g1,
                Some(ep),
                true,
                None,
                false,
                OwnerAuthPolicy::ClearFault,
                grant,
                now,
            )
            .unwrap()
        };
        assert!(
            matches!(out, LeaseClearFaultOutcome::OperatorRequired { .. }),
            "locking operator session during preflight must abort before final clear (use_rt={use_rt}): {out:?}"
        );
        assert_eq!(clear_calls.load(Ordering::SeqCst), 0);
        assert_eq!(
            *inner.safety.state(),
            SafetyState::EStop,
            "E-stop must stay latched when session locked during preflight (use_rt={use_rt})"
        );
    }

    // 3. Non-recoverable fault NEVER clears with `OwnerAuthPolicy::None` (non-explicit clear) or
    //    `OperatorGrant::DENIED`, even if `operator_auth_enforced == false`.
    {
        let (mut inner, c1, g1, _hw_fault, clear_calls, _on_preflight) = make_case(false, false);
        inner.operator_auth_enforced = false;
        let ep = inner.safety.epoch_id();
        let now = Instant::now();
        let out_non_explicit = install_lease_clear_fault_rt(
            &mut inner,
            c1,
            g1,
            Some(ep),
            true,
            None,
            OwnerAuthPolicy::None,
            OperatorGrant::unenforced(),
            now,
            now + Duration::from_millis(50),
        );
        assert!(
            matches!(out_non_explicit, LeaseClearFaultOutcome::OperatorRequired { .. }),
            "non-recoverable fault must never clear without explicit operator clear policy: {out_non_explicit:?}"
        );
        let out_denied = install_lease_clear_fault_rt(
            &mut inner,
            c1,
            g1,
            Some(ep),
            true,
            None,
            OwnerAuthPolicy::ClearFault,
            OperatorGrant::DENIED,
            now,
            now + Duration::from_millis(50),
        );
        assert!(
            matches!(out_denied, LeaseClearFaultOutcome::OperatorRequired { .. }),
            "non-recoverable fault must never clear without a valid session grant: {out_denied:?}"
        );
        assert_eq!(clear_calls.load(Ordering::SeqCst), 0);
        assert!(inner.safety.state().is_stopped());

        // Positive control: explicit operator clear with valid live session succeeds (and triggers
        // hardware reset when needed).
        let auth = OperatorAuth::enforced("123456", 1800);
        let (tok, _) = auth.unlock("123456").unwrap();
        let grant = auth.operator_grant(Some(&tok));
        let (mut inner2, c2, g2, hw_fault2, clear_calls2, _hook2) = make_case(true, false);
        let ep2 = inner2.safety.epoch_id();
        let now2 = Instant::now();
        let reset_step = install_lease_clear_fault_rt(
            &mut inner2,
            c2,
            g2,
            Some(ep2),
            true,
            None,
            OwnerAuthPolicy::ClearFault,
            grant,
            now2,
            now2 + Duration::from_millis(50),
        );
        assert!(
            matches!(reset_step, LeaseClearFaultOutcome::ClearFailed { .. }),
            "first call with hw fault sends reset and requires fresh post-reset confirmation: {reset_step:?}"
        );
        assert_eq!(clear_calls2.load(Ordering::SeqCst), 1, "valid session must reach hardware reset");
        assert!(!hw_fault2.load(Ordering::SeqCst));
        let cleared = install_lease_clear_fault_rt(
            &mut inner2,
            c2,
            g2,
            Some(ep2),
            true,
            None,
            OwnerAuthPolicy::ClearFault,
            grant,
            now2,
            now2 + Duration::from_millis(50),
        );
        assert!(
            matches!(cleared, LeaseClearFaultOutcome::Cleared { safety_state: SafetyState::Idle, .. }),
            "second call after hw reset with valid session clears cleanly: {cleared:?}"
        );
    }
}

#[test]
fn m4_disable_confirm_timeout_retries_in_background_preserving_original_timestamp() {
    ensure_tracing_subscriber();

    // (a) Decision-based disable: `Ok(Done(Unconfirmed))` completes `TorqueOff` immediately with
    //     no `DisableConfirm` phase, while a transport-failed `TorqueOff` arms
    //     `BackgroundDisableRetry` and recovers once the bus clears.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 60_000,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let ctrl = Arc::new(L2DriverControl::default());
        ctrl.allow_enable_confirm.store(true, Ordering::SeqCst);
        ctrl.allow_disable_confirm.store(false, Ordering::SeqCst);
        ctrl.disable_always_unconfirmed.store(true, Ordering::SeqCst);

        let drv = L2MockDriver::new(&cfg, Some(mclock.clone()), ctrl.clone());
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.prewarm_rt_buffers();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(41),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        // Enable torque first.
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

        // `Done(Unconfirmed)` completes immediately (`torque_intent == Off`, no `DisableConfirm`).
        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            2,
            a1,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOff),
        )
        .unwrap();
        let r_unconf = fx.step();
        assert!(r_unconf.command.unwrap().1.is_ok());
        assert_eq!(fx.step().transition_ended.map(|(_, o)| o), Some(Outcome::Completed));
        assert_eq!(ctrl.begin_disable_calls.load(Ordering::SeqCst), 1);
        assert!(!fx.core.disable_pending);
        assert!(!fx.core.is_torqued);
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::Off);

        // Re-arm and trigger `BackgroundDisableRetry` via transient transport errors on `TorqueOff`.
        let a2 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            3,
            a2,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert_eq!(fx.step().transition_ended.map(|(_, o)| o), Some(Outcome::Completed));
        assert!(fx.core.is_torqued);

        ctrl.disable_always_unconfirmed.store(false, Ordering::SeqCst);
        ctrl.allow_disable_confirm.store(true, Ordering::SeqCst);
        ctrl.fail_disable_begin_remaining.store(3, Ordering::SeqCst);
        let a3 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(
            ClientId(1),
            4,
            a3,
            fx.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOff),
        )
        .unwrap();
        let r_err = fx.step();
        assert!(r_err.command.unwrap().1.is_ok());
        assert_eq!(
            r_err.transition_ended.map(|(_, o)| o),
            Some(Outcome::Failed("DRIVER_WRITE_FAILED"))
        );
        assert!(fx.core.disable_pending);
        assert_eq!(ctrl.begin_disable_calls.load(Ordering::SeqCst), 2);

        for _ in 0..12 {
            let _ = fx.step();
            if !fx.core.disable_pending {
                break;
            }
        }
        assert!(!fx.core.disable_pending, "background retry must complete once transport recovers");
        assert!(!fx.core.is_torqued);
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::Off);
        assert_eq!(ctrl.begin_disable_calls.load(Ordering::SeqCst), 5);
    }

    // (b) Original `DisableRequested { started_at }` timestamp preservation: when the initial
    //     pending disable consumes 400 ms before failing and retry #1 consumes another 450 ms,
    //     EVERY retry receives the original `t0` timestamp and the retry window expires at
    //     `t0 + STOPPED_DISABLE_REQUEST_LIFETIME` (1 s) — NOT a fresh window!
    {
        struct SlowPendingDisableDriver {
            dof: usize,
            positions: Vec<f32>,
            enabled: bool,
            clock: MockClock,
            handshake_end: Option<Instant>,
            disable_calls: Arc<AtomicUsize>,
            seen_started_at: Arc<Mutex<Vec<Instant>>>,
        }

        impl ArmDriver for SlowPendingDisableDriver {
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
                if let armd::driver::DisableKind::DisableRequested { started_at, .. } = kind {
                    self.seen_started_at.lock().unwrap().push(started_at);
                } else {
                    panic!("expected DisableRequested, got {kind:?}");
                }
                let call = self.disable_calls.fetch_add(1, Ordering::SeqCst) + 1;
                if call == 1 {
                    let end = self.clock.now() + Duration::from_millis(400);
                    self.handshake_end = Some(end);
                    Ok(DrvTorqueProgress::Pending { wake: self.clock.now() + Duration::from_millis(20) })
                } else if call == 2 {
                    let end = self.clock.now() + Duration::from_millis(450);
                    self.handshake_end = Some(end);
                    Ok(DrvTorqueProgress::Pending { wake: self.clock.now() + Duration::from_millis(20) })
                } else {
                    Err(ArmDriverError::Transport(TransportError::WouldBlock))
                }
            }
            fn begin_torque_budgeted(&mut self, enable: bool, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
                if enable {
                    self.enabled = true;
                    return Ok(DrvTorqueProgress::Done(TorqueOutcome::Confirmed));
                }
                unreachable!("disable must route through begin_disable_torque_budgeted")
            }
            fn poll_torque_budgeted(&mut self, _: Instant, _: u16) -> Result<DrvTorqueProgress, ArmDriverError> {
                if let Some(end) = self.handshake_end {
                    if self.clock.now() < end {
                        return Ok(DrvTorqueProgress::Pending { wake: self.clock.now() + Duration::from_millis(20) });
                    }
                    self.handshake_end = None;
                    return Err(ArmDriverError::Transport(TransportError::WouldBlock));
                }
                Err(ArmDriverError::Transport(TransportError::WouldBlock))
            }
            fn torque_transition_pending(&self) -> bool { self.handshake_end.is_some() }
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
            lease_timeout_ms: 60_000,
            ..ArmConfig::rebot_dm()
        };
        let mclock = MockClock::new();
        let disable_calls = Arc::new(AtomicUsize::new(0));
        let seen_started_at = Arc::new(Mutex::new(Vec::new()));
        let drv = SlowPendingDisableDriver {
            dof: cfg.dof,
            positions: cfg.resting_positions().to_vec(),
            enabled: false,
            clock: mclock.clone(),
            handshake_end: None,
            disable_calls: Arc::clone(&disable_calls),
            seen_started_at: Arc::clone(&seen_started_at),
        };
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.rt_executor_owned = true;
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.prewarm_rt_buffers();

        let (mut fx, mut b, _tw, _st) = ReleaseFixture::new_with_clock(
            inner,
            BootId(42),
            Capacities { commands: 8, plans: 1, replies: 16 },
            VirtualClock::from_mock_clock(mclock.clone()),
        );
        // Enable torque first.
        let a0 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(ClientId(1), 1, a0, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOn)).unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert!(fx.core.is_torqued);

        // Start slow disable at t0: initial handshake runs 400 ms before failing (`< 500 ms`
        // `BACKGROUND_DISABLE_MAX_WINDOW`), arming `BackgroundDisableRetry` with `started_at == t0`.
        let t0 = mclock.now();
        let a1 = fx.core.authority(&fx.ctx(fx.now()));
        b.submit(ClientId(1), 2, a1, fx.now() + Duration::from_secs(5), Submit::Transition(TransitionOp::TorqueOff)).unwrap();
        assert!(fx.step().command.unwrap().1.is_ok());
        assert_eq!(disable_calls.load(Ordering::SeqCst), 1);

        let mut failed_at = None;
        for _ in 0..40 {
            let r = fx.step();
            if r.transition_ended.map(|(_, o)| o) == Some(Outcome::Failed("DRIVER_WRITE_FAILED")) {
                failed_at = Some(mclock.now());
                break;
            }
        }
        let failed_at = failed_at.expect("slow disable must fail after 400 ms");
        let elapsed_at_fail = failed_at.saturating_duration_since(t0);
        assert!(
            elapsed_at_fail >= Duration::from_millis(400) && elapsed_at_fail < Duration::from_millis(460),
            "expected failure around 400ms from t0, got {elapsed_at_fail:?}"
        );

        // Step well past `t0 + STOPPED_DISABLE_REQUEST_LIFETIME` (1 s): call #2 consumes 450 ms
        // (`t0+440ms -> t0+890ms`), leaving only ~100 ms before `t0 + 1 s` -> only 1..=2 extra
        // retries can run (3..=4 total calls, NEVER 9 calls from a reset window!).
        for _ in 0..40 {
            let _ = fx.step();
        }
        let total_calls = disable_calls.load(Ordering::SeqCst);
        assert!(
            (3..=5).contains(&total_calls),
            "retries must honor original DisableRequested timestamp (1s window from t0 => 1 initial + slow retry + <=3 fast retries), got {total_calls} total calls"
        );
        let stamps = seen_started_at.lock().unwrap().clone();
        assert_eq!(stamps.len(), total_calls);
        assert!(
            stamps.iter().all(|&ts| ts == stamps[0]),
            "every retry must preserve original DisableRequested {{ started_at }}: {stamps:?}"
        );
        assert!(
            !fx.core.disable_pending,
            "stopped DisableRequested must terminate when t0 + STOPPED_DISABLE_REQUEST_LIFETIME expires"
        );
        assert_eq!(fx.core.torque_intent(), armd::TorqueIntent::On);
        assert!(matches!(fx.core.safety.state(), SafetyState::Fault(_)));
        assert!(fx.core.safety.has_latched_fault_code(armd::safety::FaultCode::DriverWriteFailed));
        // Advancing even further must produce zero extra calls (exhausted permanently).
        for _ in 0..20 {
            let _ = fx.step();
        }
        assert_eq!(disable_calls.load(Ordering::SeqCst), total_calls);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn m5_concurrent_estop_latch_never_overwritten_by_prior_clear() {
    ensure_tracing_subscriber();

    // (a) Direct single-AtomicU64 `EstopState` invariants: generation + latch bit live in one
    //     word; clearing an older generation fails CAS without ever touching bit 0.
    {
        let st = armd::rt_core::urgent::EstopState::new();
        assert_eq!(st.snapshot(), (0, false));
        assert_eq!(st.request_and_latch(), 1);
        assert_eq!(st.snapshot(), (1, true));
        assert_eq!(st.request_and_latch(), 2);
        assert_eq!(st.snapshot(), (2, true));
        // Clearing prior gen 1 MUST fail with observed gen 2 and keep latch bit true.
        assert_eq!(st.try_clear_if_generation(1), Err(2));
        assert_eq!(st.snapshot(), (2, true));
        // Clearing current gen 2 succeeds and preserves generation count.
        assert_eq!(st.try_clear_if_generation(2), Ok(()));
        assert_eq!(st.snapshot(), (2, false));
    }

    // (b) Deterministic interleaving across prior E-stop clear vs concurrent `trigger_e_stop_checked`:
    //     Task 1 clears E-stop #1 and pauses inside `before_estop_unlatch_hook` (strictly after
    //     `safety.clear_with_check` committed and strictly before `try_clear_if_generation(1)`).
    //     Task 2 fires a real concurrent `sup.trigger_e_stop_checked()` (which calls
    //     `estop_state.request_and_latch()`, bumping gen 1 -> 2 with bit 0 = 1).
    //     A concurrent poller continuously observes `sup.e_stop_latched.load(SeqCst)` across the
    //     entire clear -> unlatch CAS -> re-apply window and proves bit 0 NEVER drops to `false`.
    {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        sup.set_lease_enabled(false).await;
        let (st1, ep1) = sup.trigger_e_stop_checked().await.expect("E-stop #1");
        assert_eq!(st1, SafetyState::EStop);
        assert_eq!(sup.estop_state.snapshot(), (1, true));

        let (hook_entered_tx, hook_entered_rx) = std::sync::mpsc::sync_channel::<()>(1);
        let (allow_unlatch_tx, allow_unlatch_rx) = std::sync::mpsc::sync_channel::<()>(1);
        let allow_unlatch_rx = std::sync::Mutex::new(allow_unlatch_rx);
        let saw_false = Arc::new(AtomicBool::new(false));
        let stop_poller = Arc::new(AtomicBool::new(false));

        // Continuous observer verifying zero transient-false window on `e_stop_latched` once
        // E-stop #2 is requested.
        let estop_for_poller = Arc::clone(&sup.estop_state);
        let saw_false_p = Arc::clone(&saw_false);
        let stop_poller_p = Arc::clone(&stop_poller);
        let poller = std::thread::spawn(move || {
            while !stop_poller_p.load(Ordering::Acquire) {
                let (gen, latched) = estop_for_poller.snapshot();
                if gen >= 2 && !latched {
                    saw_false_p.store(true, Ordering::SeqCst);
                }
                std::hint::spin_loop();
            }
        });

        {
            let mut inner = sup.inner().write().await;
            inner.before_estop_unlatch_hook = Some(Box::new(move || {
                let _ = hook_entered_tx.send(());
                allow_unlatch_rx
                    .lock()
                    .unwrap()
                    .recv_timeout(Duration::from_secs(5))
                    .expect("test harness must release unlatch barrier");
            }));
        }

        let sup_clear = Arc::clone(&sup);
        let clear_task = tokio::spawn(async move {
            sup_clear.clear_fault_for_epoch(Some(ep1)).await
        });

        // Wait deterministically until clear_fault has committed `safety.clear_with_check` and
        // is parked right before `try_clear_if_generation(1)`.
        tokio::task::spawn_blocking(move || {
            hook_entered_rx
                .recv_timeout(Duration::from_secs(5))
                .expect("clear_fault must reach before_estop_unlatch_hook")
        })
        .await
        .unwrap();

        // Now fire concurrent E-stop #2 through the real public API (`begin_e_stop_checked` runs
        // immediately via lock-free `estop_state.request_and_latch()` even while `clear_fault`
        // holds the supervisor write lock!).
        let sup_estop2 = Arc::clone(&sup);
        let estop2_task = tokio::spawn(async move { sup_estop2.trigger_e_stop_checked().await });

        // Wait deterministically until E-stop #2's atomic `request_and_latch()` is visible.
        let wait_deadline = Instant::now() + Duration::from_secs(5);
        while sup.estop_state.requested_count() < 2 {
            assert!(
                Instant::now() < wait_deadline,
                "E-stop #2 did not publish atomic request generation in time"
            );
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        assert_eq!(sup.estop_state.snapshot(), (2, true));

        // Release `clear_fault` to execute `try_clear_if_generation(1)` while E-stop #2 is live.
        allow_unlatch_tx.send(()).unwrap();

        let clear_res = tokio::time::timeout(Duration::from_secs(5), clear_task)
            .await
            .expect("clear_fault must not hang")
            .unwrap()
            .expect("clear_fault returns Ok(EStop) after re-applying concurrent E-stop #2");
        assert_eq!(
            clear_res,
            SafetyState::EStop,
            "clearing prior E-stop #1 must leave concurrent E-stop #2 latched"
        );

        let (st2, ep2) = tokio::time::timeout(Duration::from_secs(5), estop2_task)
            .await
            .expect("trigger_e_stop_checked #2 must resolve cleanly")
            .unwrap()
            .expect("E-stop #2 result");
        assert_eq!(st2, SafetyState::EStop);
        assert!(ep2 > ep1, "E-stop #2 must advance epoch past ep1 ({ep2} <= {ep1})");

        stop_poller.store(true, Ordering::Release);
        poller.join().unwrap();

        assert!(
            !saw_false.load(Ordering::SeqCst),
            "prior E-stop clear transiently overwrote newer E-stop latch to false"
        );
        assert_eq!(sup.estop_state.snapshot(), (2, true));
        assert!(sup.e_stop_latched.load(Ordering::SeqCst));
        {
            let inner = sup.inner().read().await;
            assert_eq!(inner.applied_estop_count, 2);
            assert_eq!(*inner.safety.state(), SafetyState::EStop);
            assert_eq!(inner.safety.epoch_id(), ep2);
        }

        // Positive control: clearing E-stop #2 with the NEW epoch `ep2` and no newer E-stop
        // succeeds and unlatches cleanly.
        let cleared = sup
            .clear_fault_for_epoch(Some(ep2))
            .await
            .expect("clearing E-stop #2 with matching epoch must succeed");
        assert_eq!(cleared, SafetyState::Idle);
        assert_eq!(sup.estop_state.snapshot(), (2, false));
        assert!(!sup.e_stop_latched.load(Ordering::SeqCst));
    }

    // (c) Deterministic interleaving on non-E-stop fault clear: a concurrent E-stop arriving
    //     after `safety.clear_with_check` is never cleared by the non-E-stop fault clear.
    {
        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
        inner.lease_enabled = false;
        inner.safety.trigger_fault(armd::safety::FaultReason::WatchdogTimeout);
        let fault_ep = inner.safety.epoch_id();
        let estop_ref = Arc::clone(&inner.estop_state);
        inner.before_estop_unlatch_hook = Some(Box::new(move || {
            let gen = estop_ref.request_and_latch();
            assert_eq!(gen, 1);
        }));
        let res = inner
            .clear_fault_for_epoch(Some(fault_ep))
            .expect("post-commit concurrent E-stop returns Ok(EStop)");
        assert_eq!(res, SafetyState::EStop);
        assert_eq!(inner.estop_state.snapshot(), (1, true));
        assert_eq!(inner.applied_estop_count, 1);
        assert!(inner.safety.epoch_id() > fault_ep);
    }
}
