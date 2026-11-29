
#[test]
fn mit_expiry_recovery_final_check_uses_post_recovery_feedback() {
    use armd::mit::{self, MitJointQualification, MitQualificationFile};
    use armd::protocol::damiao;
    use armd::tracking::{JointTrackingConfig, TrackingStrategy};

    const DT: f64 = 0.02;
    let setup_expired_mit = || {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            s.motors[3].set_reg_u32(damiao::RID_TIMEOUT, 2000);
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            s.push_all_feedback();
        });
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap();
        seed_standalone_rest_gate(&mut drv, &bus, &clock);
        drv.set_torque(false).unwrap();
        drv.check_mapping_ranges();

        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints { j.strategy = TrackingStrategy::Position; }
        let j4 = &mut jt.joints[3];
        j4.strategy = TrackingStrategy::Mit;
        j4.kp = 10.0;
        j4.kd = 0.3;
        j4.hold_kp = Some(12.0);
        j4.hold_kd = Some(0.4);
        j4.effort_limit_nm = 3.0;
        j4.gravity_scale = 1.0;
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(jt),
            max_temperature: 75.0,
            ..ArmConfig::rebot_dm()
        };
        cfg.max_temperature = 75.0;
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        let l4 = limits[3];
        let rec = MitQualificationFile {
            version: mit::QUALIFICATION_VERSION,
            joints: vec![MitJointQualification {
                profile_id: "rebot_b601dm".into(),
                joint: 4,
                joint_name: ArmConfig::rebot_dm().joint_names[3].clone(),
                zero_fingerprint: mit::zero_fingerprint(0.0),
                motor_id: 4,
                reply_id: 0x14,
                esc_id: 4,
                mst_id: 0x14,
                sw_ver: mit_support::SW_VER,
                pmax: l4.p_max,
                vmax: l4.v_max,
                tmax: l4.t_max,
                timeout_raw: 2000,
                timeout_unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
                timeout_unit_verified: true,
                tested_response: "disabled".into(),
                measured_expiry_ms: 101.0,
                worst_latency_ms: 8.0,
                load_envelope: "unloaded, supported".into(),
                max_kp: 15.0,
                max_kd: 0.5,
                effort_ceiling_nm: 4.0,
                date: "2026-11-22T00:00:00Z".into(),
                trace_id: "b3-fix4-test".into(),
            }],
            invalidated: None,
        };
        inner.set_calibration(Some(armd::calibration::CalibrationFile {
            mit_qualification: serde_json::to_value(&rec).ok(),
            ..Default::default()
        }));
        inner.lease_enabled = false;
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        armd::SupervisorInner::enable_torque(adm).unwrap();
        for _ in 0..10 {
            inner.tick(DT);
            if inner.mit_active() {
                break;
            }
        }
        assert!(inner.mit_active());
        inner.tick(DT);
        // Inject partial TX failure -> MIT enters MitOwner::Lost (BusLoss) and J4 command watchdog expires (0x0D).
        bus.with(|s| s.fail_tx_after = Some(3));
        inner.tick(DT);
        assert_eq!(inner.mit.owner, mit::MitOwner::Lost);
        bus.with(|s| s.fail_tx_after = None);
        for _ in 0..8 {
            clock.advance(Duration::from_millis(50));
            inner.tick(DT);
        }
        assert!(bus.with(|s| s.motors[3].state_override == Some(0xD) && !s.motors[3].enabled));
        (inner, bus, clock, cfg)
    };

    // (a) Motor 0 is cool (35 C) BEFORE recovery, then jumps to 85 C DURING `mit_expiry_recover()` ->
    // final check MUST inspect post-recovery temperatures and refuse to clear!
    {
        let (mut inner, bus, clock, _cfg) = setup_expired_mit();
        inner.safety.latch(
            FaultKind::ThermalTrip,
            FaultDetail::ThermalTrip { joint_idx: 0, temperature: 80.0, limit: 75.0 },
        );
        // Pre-recovery temperature is cool (35 C). During disable, motor 0 spikes to 85 C!
        bus.with(|s| {
            s.motors[0].temperature_c = 35;
            s.on_disable_state = Some(Arc::new(|st| {
                st.motors[0].temperature_c = 85;
            }));
        });
        for i in 0..3 {
            if i > 0 {
                clock.advance(Duration::from_millis(12));
            }
            bus.with(|s| s.push_all_feedback());
            inner.tick(DT);
        }
        let err = inner.clear_fault_confirmed(true).unwrap_err();
        assert!(
            err.to_string().contains("Temperature must be confirmed below the reset threshold"),
            "post-recovery hot temperature must refuse final MIT clear: {err}"
        );
        assert!(inner.safety.state().is_stopped(), "fault must stay latched after hot post-recovery feedback");
        assert!(inner.safety.has_latched_fault_kind(FaultKind::ThermalTrip));
    }

    // (b) Joint 0 is at home BEFORE recovery, then moves beyond soft limit DURING `mit_expiry_recover()` ->
    // final check MUST inspect post-recovery joint positions and refuse to clear!
    {
        let (mut inner, bus, clock, cfg) = setup_expired_mit();
        inner.safety.latch(
            FaultKind::JointLimit,
            FaultDetail::formatted(FaultCode::JointLimit, |b| b.push_str("joint 1 out of limits")),
        );
        let over_limit = cfg.limits[0].max_position + 0.3;
        let disable_frames = Arc::new(AtomicUsize::new(0));
        let disable_frames_cb = Arc::clone(&disable_frames);
        bus.with(|s| {
            s.motors[0].q = cfg.home_positions[0];
            s.on_disable_state = Some(Arc::new(move |st| {
                // R10/PR2-LEDGER disable sends 1 CMD_DISABLE per motor (7 total, followed by
                // causal barrier + 0xCC refresh). Move J0 over limit on the 7th/final disable
                // frame so post-recovery feedback reports over_limit and clear refuses.
                if disable_frames_cb.fetch_add(1, Ordering::Relaxed) + 1 >= 7 {
                    st.motors[0].q = over_limit;
                }
            }));
        });
        for i in 0..3 {
            if i > 0 {
                clock.advance(Duration::from_millis(12));
            }
            bus.with(|s| s.push_all_feedback());
            inner.tick(DT);
        }
        let err = inner.clear_fault_confirmed(true).unwrap_err();
        assert!(
            err.to_string().contains("within limits"),
            "post-recovery out-of-limit joint position must refuse final MIT clear: {err}"
        );
        assert!(inner.safety.state().is_stopped(), "fault must stay latched after out-of-limit post-recovery feedback");
        assert!(inner.safety.has_latched_fault_kind(FaultKind::JointLimit));
    }

    // (c) R2 Blocker 3: MIT expiry recovery with `J7FeedbackStale` recorded: if J7 goes stale
    //     during `mit_expiry_recover()`, final `clear_with_check` MUST refuse with J7FeedbackStale
    //     WITHOUT committing sampled post-recovery feedback positions or thermal cooldown!
    {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            s.motors[3].set_reg_u32(damiao::RID_TIMEOUT, 2000);
            s.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE);
            s.immediate_replies = true;
            s.push_all_feedback();
        });
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints { j.strategy = TrackingStrategy::Position; }
        let j4 = &mut jt.joints[3];
        j4.strategy = TrackingStrategy::Mit;
        j4.kp = 10.0;
        j4.kd = 0.3;
        j4.hold_kp = Some(12.0);
        j4.hold_kd = Some(0.4);
        j4.effort_limit_nm = 3.0;
        j4.gravity_scale = 1.0;
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(jt),
            max_temperature: 75.0,
            ..ArmConfig::rebot_dm()
        };
        cfg.max_temperature = 75.0;
        let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force drive");
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_gripper_drive(grip)
            .unwrap();
        drv.read_joint_states().unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        let l4 = limits[3];
        let rec = MitQualificationFile {
            version: mit::QUALIFICATION_VERSION,
            joints: vec![MitJointQualification {
                profile_id: "rebot_b601dm".into(),
                joint: 4,
                joint_name: ArmConfig::rebot_dm().joint_names[3].clone(),
                zero_fingerprint: mit::zero_fingerprint(0.0),
                motor_id: 4,
                reply_id: 0x14,
                esc_id: 4,
                mst_id: 0x14,
                sw_ver: mit_support::SW_VER,
                pmax: l4.p_max,
                vmax: l4.v_max,
                tmax: l4.t_max,
                timeout_raw: 2000,
                timeout_unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
                timeout_unit_verified: true,
                tested_response: "disabled".into(),
                measured_expiry_ms: 101.0,
                worst_latency_ms: 8.0,
                load_envelope: "unloaded, supported".into(),
                max_kp: 15.0,
                max_kd: 0.5,
                effort_ceiling_nm: 4.0,
                date: "2026-11-22T00:00:00Z".into(),
                trace_id: "r2-blocker3-test".into(),
            }],
            invalidated: None,
        };
        inner.set_calibration(Some(armd::calibration::CalibrationFile {
            mit_qualification: serde_json::to_value(&rec).ok(),
            ..Default::default()
        }));
        inner.lease_enabled = false;
        {
            let stamp = inner.current_admission_stamp();
            let adm = inner.check_admission(stamp).unwrap();
            armd::SupervisorInner::enable_torque(adm).unwrap();
        }
        for _ in 0..10 {
            inner.tick(DT);
            if inner.mit_active() {
                break;
            }
        }
        assert!(inner.mit_active());
        inner.tick(DT);
        bus.with(|s| s.fail_tx_after = Some(3));
        inner.tick(DT);
        assert_eq!(inner.mit.owner, mit::MitOwner::Lost);
        bus.with(|s| s.fail_tx_after = None);
        for _ in 0..8 {
            clock.advance(Duration::from_millis(50));
            inner.tick(DT);
        }
        assert!(bus.with(|s| s.motors[3].state_override == Some(0xD) && !s.motors[3].enabled));
        inner.safety.latch(FaultKind::J7FeedbackStale, FaultDetail::J7FeedbackStale(None));

        // During `mit_expiry_recover()`, move motor 0 to a distinct position AND mute J7 after
        // advancing > 100 ms so post-recovery J7 freshness fails! Keep motor 0 at rest before
        // `clear_fault_confirmed(true)` so R10's Rule A′ rest-pose gate passes and exercises
        // the post-recovery stale-J7 check.
        let prev_measured_j0 = inner.measured_positions[0];
        let clock_cb = clock.clone();
        bus.with(|s| {
            s.on_disable_state = Some(Arc::new(move |st| {
                st.motors[0].q = prev_measured_j0 + 0.35;
                st.motors[6].mute_feedback = true;
                clock_cb.advance(Duration::from_millis(120));
            }));
        });
        let err = inner.clear_fault_confirmed(true).unwrap_err();
        assert!(
            err.to_string().contains("J7") || err.to_string().contains("feedback"),
            "post-recovery stale J7 must refuse MIT recovery clear: {err}"
        );
        assert!(inner.safety.state().is_stopped(), "fault must remain latched");
        assert_eq!(
            inner.measured_positions[0], prev_measured_j0,
            "refused MIT recovery clear must NOT commit sampled feedback positions"
        );
    }
}

#[test]
fn clear_evidence_stale_temp_resets_cooldown_expired_lease_clears_and_joint_limit_names_joint() {
    // 1. Thermal cooldown accrues ONLY while temperature feedback is fresh; stale temp resets timer!
    let clock = MockClock::new();
    let limits = dm_limits();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits.clone())
        .unwrap();
    seed_standalone_rest_gate(&mut drv, &bus, &clock);
    drv.set_torque(false).unwrap();
    drv.check_mapping_ranges();
    let mut cfg = ArmConfig::rebot_dm();
    cfg.max_temperature = 75.0;
    cfg.resting_pose = None;
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.thermal_cooldown_duration = Duration::from_millis(80);
    inner.safety.set_off_thread_reclaim(true);

    // Latch ThermalTrip, then deliver fresh cool feedback (40 C) so cooldown timer starts.
    inner.safety.latch(
        FaultKind::ThermalTrip,
        FaultDetail::ThermalTrip { joint_idx: 0, temperature: 85.0, limit: 75.0 },
    );
    bus.with(|s| {
        s.motors[0].temperature_c = 40;
        s.push_all_feedback();
    });
    let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
    inner.tick(0.02);
    // Advance 50 ms on driver clock with a second fresh cool sample -> 50 ms dwell (< 80 ms required).
    clock.advance(Duration::from_millis(50));
    bus.with(|s| s.push_all_feedback());
    let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
    let err_mid = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
    assert_eq!(
        err_mid,
        ClearFaultError::Rejected(ClearRefusal::ThermalCooldownNotElapsed {
            elapsed_ms: 50,
            required_ms: 80,
        })
    );

    // Now make temperature feedback stale (> 250 ms old) and tick: cooldown timer MUST reset!
    clock.advance(Duration::from_millis(300));
    let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
    inner.tick(0.02);
    let err_stale = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
    assert_eq!(err_stale, ClearFaultError::Rejected(ClearRefusal::FreshFeedbackRequired));

    // Fresh cool feedback resumes: because stale temp reset the timer, cooldown MUST start from 0 ms
    // and refuse immediately (must NOT inherit pre-stale dwell!).
    bus.with(|s| {
        s.motors[0].temperature_c = 40;
        s.push_all_feedback();
    });
    let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
    inner.tick(0.02);
    alloc::time_this_thread();
    let _ = alloc::take();
    let err_restarted = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
    assert_eq!(alloc::take().calls, 0, "restarted cooldown refusal must do 0 heap ops");
    assert_eq!(
        err_restarted,
        ClearFaultError::Rejected(ClearRefusal::ThermalCooldownNotElapsed {
            elapsed_ms: 0,
            required_ms: 80,
        })
    );
    // After a FULL fresh 85 ms dwell (<= 250 ms sample gap) with a fresh cool sample -> clears cleanly!
    clock.advance(Duration::from_millis(85));
    bus.with(|s| s.push_all_feedback());
    let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
    assert_eq!(
        inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap(),
        SafetyState::Idle
    );

    // 2. Expired lease counts as NO lease for WatchdogTimeout, while active lease with stale heartbeat refuses.
    let mut wd_cfg = ArmConfig::rebot_dm();
    wd_cfg.lease_timeout_ms = 30;
    let mut wd_inner = SupervisorInner::new(wd_cfg);
    let _ = wd_inner.acquire_lease("holder-1").unwrap();
    wd_inner.safety.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
    // Lease is still active (`acquired_at` is fresh), but `last_heartbeat` is stale -> refused!
    wd_inner.last_heartbeat = Instant::now() - Duration::from_millis(50);
    assert!(wd_inner.is_lease_active());
    assert_eq!(
        wd_inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)),
        Err(ClearFaultError::Rejected(ClearRefusal::WatchdogHeartbeatRequired))
    );
    // Fresh heartbeat from active holder -> clears!
    let wd_ep = wd_inner.safety.epoch_id();
    wd_inner.heartbeat("holder-1", wd_ep).unwrap();
    assert_eq!(wd_inner.clear_fault().unwrap(), SafetyState::Idle);
    // Re-latch WatchdogTimeout and let lease expire without releasing -> active_lease is Some(..)
    // but expired (`!is_lease_active()`), which MUST count as NO lease and clear!
    wd_inner.safety.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
    std::thread::sleep(Duration::from_millis(45));
    assert!(wd_inner.active_lease.is_some() && !wd_inner.is_lease_active());
    assert_eq!(wd_inner.clear_fault().unwrap(), SafetyState::Idle);

    // 3. JointLimit with torque OFF and arm resting beyond soft limit + 0.01 rad:
    // keep refusing (never allow software clear into out-of-limit pose), and name joint, position, and limit!
    let mut jl_inner = SupervisorInner::new(ArmConfig::rebot_dm());
    jl_inner.lease_enabled = false;
    jl_inner.is_torqued = false;
    jl_inner.safety.set_off_thread_reclaim(true);
    let j2_lim = jl_inner.config.limits[2].clone();
    let resting_beyond = j2_lim.min_position - 0.05; // beyond soft min - 0.01 rad
    jl_inner.measured_positions[2] = resting_beyond;
    jl_inner.safety.latch(
        FaultKind::JointLimit,
        FaultDetail::JointLimitExceeded {
            joint_idx: 2,
            joint_name: BoundedText::new(&j2_lim.name),
            value: resting_beyond,
            min: j2_lim.min_position,
            max: j2_lim.max_position,
        },
    );
    // Legacy clear_fault refuses with joint name, position, and limits.
    let legacy_msg = jl_inner.clear_fault().unwrap_err().to_string();
    assert!(
        legacy_msg.contains(&j2_lim.name)
            && legacy_msg.contains("joint 3")
            && legacy_msg.contains(&format!("{resting_beyond:.4}"))
            && legacy_msg.contains(&format!("{:.4}", j2_lim.min_position))
            && legacy_msg.contains(&format!("{:.4}", j2_lim.max_position))
            && legacy_msg.contains("by hand"),
        "JointLimit torque-off refusal must name joint, position, and limits: {legacy_msg}"
    );
    assert!(jl_inner.safety.has_latched_fault_kind(FaultKind::JointLimit));
    // RT executor clear_fault_executor_bounded refuses with 0 heap allocations and renders identical message.
    let _ = alloc::take();
    let rt_err = jl_inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
    assert_eq!(alloc::take().calls, 0, "JointLimit refusal on RT path must do 0 heap ops");
    assert_eq!(SafetyError::from(rt_err).to_string(), legacy_msg);
    // Operator moves joint 3 back within soft limit + 0.01 rad by hand -> clears!
    jl_inner.measured_positions[2] = j2_lim.min_position - 0.005;
    assert_eq!(jl_inner.clear_fault().unwrap(), SafetyState::Idle);
}

#[test]
fn step5_write_output_error_is_bounded_zero_alloc_on_normal_and_estop_hold() {
    #[derive(Clone, Copy)]
    enum WriteMode {
        Ok,
        SocketCanErr,
        PosForceSpeedZero,
        EstopInhibited,
    }
    struct FailingWriteDriver {
        dof: usize,
        mode: Arc<Mutex<WriteMode>>,
        clock: MockClock,
    }
    impl FailingWriteDriver {
        fn make_err(&self) -> Result<(), ArmDriverError> {
            match *self.mode.lock().unwrap() {
                WriteMode::Ok => Ok(()),
                WriteMode::SocketCanErr => Err(ArmDriverError::Transport(TransportError::SocketCanOs {
                    op: "send",
                    errno: {
                        #[cfg(unix)]
                        { Some(libc::ENETDOWN) }
                        #[cfg(not(unix))]
                        { None }
                    },
                    kind: std::io::ErrorKind::BrokenPipe,
                })),
                WriteMode::PosForceSpeedZero => Err(ArmDriverError::PosForceSpeedZero { joint: 6 }),
                WriteMode::EstopInhibited => Err(ArmDriverError::EstopInhibited),
            }
        }
    }
    armd::memory_rt_ext!(FailingWriteDriver);

    impl ArmDriver for FailingWriteDriver {
        armd::memory_rt_ext!(accessors);

        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: false,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState { EnableState::Enabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); self.dof] }
        fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
            out.clear();
            for _ in 0..self.dof { out.push(Some(Duration::ZERO)); }
        }
        fn feedback_all_within(&self, dof: usize, _: Duration) -> bool { self.dof == dof }
        fn feedback_joints_within(&self, joints: &[usize], _: Duration) -> bool {
            joints.iter().all(|&j| j < self.dof)
        }
        fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
            out.clear();
            for _ in 0..self.dof { out.push(Some(0)); }
        }
        fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
            let now = Instant::now();
            out.clear();
            for _ in 0..self.dof { out.push(Some(now)); }
        }
        fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
            let now = Instant::now();
            out.clear();
            for _ in 0..self.dof { out.push(Some(now)); }
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState { temperature: 30.0, ..JointState::default() }; self.dof])
        }
        fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
            out.clear();
            for _ in 0..self.dof {
                out.push(JointState { temperature: 30.0, ..JointState::default() });
            }
            Ok(())
        }
        fn read_joint_states_budgeted(
            &mut self,
            out: &mut Vec<JointState>,
            _: Instant,
            _: u16,
        ) -> Result<(u16, bool), ArmDriverError> {
            self.read_joint_states_into(out)?;
            Ok((self.dof as u16, false))
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.make_err()
        }
        fn write_estop_hold(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.make_err()
        }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
        fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
        fn clock_now(&self) -> Instant { self.clock.now() }
    }

    let mut cfg = ArmConfig::rebot_dm();
    cfg.joint_tracking = None;
    cfg.resting_pose = None;
    let mode = Arc::new(Mutex::new(WriteMode::Ok));
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(FailingWriteDriver {
        dof: cfg.dof,
        mode: Arc::clone(&mode),
        clock: MockClock::new(),
    }));
    inner.lease_enabled = false;
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    armd::SupervisorInner::enable_torque(adm).unwrap();
    inner.safety.set_off_thread_reclaim(true);
    // Warm scratch buffers with two clean ticks.
    for _ in 0..2 {
        let _ = inner.tick_control(0.02);
    }
    assert!(inner.safety.state().is_operational());

    alloc::time_this_thread();

    // 1. Operational Step-5 write_joint_targets failure -> 0 heap allocs, latches DriverWriteFailed with bounded text.
    *mode.lock().unwrap() = WriteMode::SocketCanErr;
    let _ = alloc::take();
    let _ = inner.tick_control(0.02);
    let write_err_allocs = alloc::take();
    assert_eq!(
        write_err_allocs.calls, 0,
        "Step-5 write_joint_targets error must do 0 heap allocations: {write_err_allocs:?}"
    );
    let fi = inner.safety.fault().expect("DriverWriteFailed must be latched");
    assert_eq!(fi.code, FaultCode::DriverWriteFailed);
    assert!(
        fi.message.as_str().starts_with("Control output failed: Transport error: SocketCAN send failed:"),
        "unexpected bounded message: {}",
        fi.message
    );

    // 2. Stopped Step-5 write_estop_hold failure -> 0 heap allocs on bounded error path.
    *mode.lock().unwrap() = WriteMode::PosForceSpeedZero;
    let _ = alloc::take();
    let _ = inner.tick_control(0.02);
    let hold_err_allocs = alloc::take();
    assert_eq!(
        hold_err_allocs.calls, 0,
        "Step-5 write_estop_hold error must do 0 heap allocations: {hold_err_allocs:?}"
    );

    // 3. EstopInhibited error during urgent stop -> 0 heap allocs and not treated as DriverWriteFailed.
    inner.safety.drain_retired_state_arcs_off_thread();
    inner.safety.drain_log_events_off_thread();
    *mode.lock().unwrap() = WriteMode::Ok;
    assert_eq!(inner.clear_fault().unwrap(), SafetyState::Idle);
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    armd::SupervisorInner::enable_torque(adm).unwrap();
    inner.tick_control(0.02);
    *mode.lock().unwrap() = WriteMode::EstopInhibited;
    let _ = alloc::take();
    let _ = inner.tick_control(0.02);
    let inhib_allocs = alloc::take();
    assert_eq!(
        inhib_allocs.calls, 0,
        "Step-5 EstopInhibited error must do 0 heap allocations: {inhib_allocs:?}"
    );
}

#[test]
fn thermal_cooldown_restarts_across_unobserved_stale_gap_without_tick() {
    let make_rig = |use_executor: bool| {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            s.immediate_replies = true;
            for m in &mut s.motors { m.temperature_c = 40; }
            s.push_all_feedback();
        });
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap();
        seed_standalone_rest_gate(&mut drv, &bus, &clock);
        drv.set_torque(false).unwrap();
        drv.check_mapping_ranges();
        let mut cfg = ArmConfig::rebot_dm();
        cfg.max_temperature = 75.0;
        cfg.resting_pose = None;
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.thermal_cooldown_duration = Duration::from_millis(80);
        inner.safety.set_off_thread_reclaim(use_executor);
        inner.safety.latch(
            FaultKind::ThermalTrip,
            FaultDetail::ThermalTrip { joint_idx: 0, temperature: 85.0, limit: 75.0 },
        );
        (inner, bus, clock)
    };

    // 1. Legacy clear_fault AND RT executor clear_fault_executor_bounded:
    //    An unobserved gap (> 250 ms) with NO intermediate tick/check between two fresh cool samples
    //    MUST restart the cooldown dwell from the second fresh sample (never continuing the old dwell).
    for use_executor in [false, true] {
        let (mut inner, bus, clock) = make_rig(use_executor);
        // Sample 1 at t = 0 ms (fresh, cool).
        bus.with(|s| s.push_all_feedback());
        if use_executor {
            let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
        } else {
            let _ = inner.clear_fault().unwrap_err();
        }
        // Sample 2 at t = 60 ms (gap 60 ms <= 250 ms -> dwell = 60 ms < 80 ms).
        clock.advance(Duration::from_millis(60));
        bus.with(|s| s.push_all_feedback());
        if use_executor {
            let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
            let err = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
            assert_eq!(err, ClearFaultError::Rejected(ClearRefusal::ThermalCooldownNotElapsed { elapsed_ms: 60, required_ms: 80 }));
        } else {
            let err = inner.clear_fault().unwrap_err();
            assert!(err.to_string().contains("60 ms of 80 ms"), "expected 60 ms dwell before gap: {err}");
        }

        // Unobserved 300 ms stale gap (> 250 ms) with ZERO ticks or intermediate checks!
        // A fresh cool sample then arrives BEFORE the next check (age = 0 ms <= 250 ms).
        clock.advance(Duration::from_millis(300));
        bus.with(|s| s.push_all_feedback());

        if use_executor {
            let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
            alloc::time_this_thread();
            let _ = alloc::take();
            let err = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
            assert_eq!(alloc::take().calls, 0, "restarted cooldown refusal after unobserved gap must do 0 heap ops");
            assert_eq!(
                err,
                ClearFaultError::Rejected(ClearRefusal::ThermalCooldownNotElapsed { elapsed_ms: 0, required_ms: 80 }),
                "unobserved >250ms gap without tick must restart dwell to 0 ms"
            );
        } else {
            // Legacy clear_fault reads the new fresh sample directly with zero ticks in between.
            let err = inner.clear_fault().unwrap_err();
            assert!(
                err.to_string().contains("0 ms of 80 ms"),
                "legacy clear_fault must restart dwell to 0 ms after unobserved gap: {err}"
            );
        }
        assert!(inner.safety.has_latched_fault_kind(FaultKind::ThermalTrip));

        // 2. Single fresh sample does NOT accrue dwell merely by waiting (no new sample arrived):
        //    advance 100 ms (< 250 ms fresh) without pushing any new frame -> dwell stays 0 ms!
        clock.advance(Duration::from_millis(100));
        if use_executor {
            let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
            let err = inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap_err();
            assert_eq!(
                err,
                ClearFaultError::Rejected(ClearRefusal::ThermalCooldownNotElapsed { elapsed_ms: 0, required_ms: 80 }),
                "elapsed time without a newer fresh sample must not accrue cooldown dwell"
            );
        } else {
            let err = inner.clear_fault().unwrap_err();
            assert!(err.to_string().contains("0 ms of 80 ms"), "no new sample must keep dwell at 0 ms: {err}");
        }

        // 3. Consecutive fresh cool sample arrives 100 ms after restart (gap = 100 ms <= 250 ms -> dwell = 100 ms >= 80 ms) -> clears!
        bus.with(|s| s.push_all_feedback());
        if use_executor {
            let _ = inner.poll_hardware(&ServiceBudget::for_release(clock.now(), clock.now() + Duration::from_millis(20)));
            assert_eq!(
                inner.clear_fault_executor_bounded(Instant::now() + Duration::from_millis(50)).unwrap(),
                SafetyState::Idle
            );
        } else {
            assert_eq!(inner.clear_fault().unwrap(), SafetyState::Idle);
        }
    }

    // 4. Per-joint unobserved gap: J1..J6 keep sending fresh samples while J0 has a 280 ms gap (> 250 ms)
    //    and then sends a fresh sample before the next check -> dwell restarts!
    let (mut inner, bus, clock) = make_rig(false);
    bus.with(|s| s.push_all_feedback());
    let _ = inner.clear_fault().unwrap_err(); // t = 0
    clock.advance(Duration::from_millis(60));
    bus.with(|s| s.push_all_feedback());
    let err60 = inner.clear_fault().unwrap_err();
    assert!(err60.to_string().contains("60 ms of 80 ms"), "{err60}");
    // J1..J6 update at t = 220 ms (gap 160 ms), J0 stays at t = 60 ms.
    clock.advance(Duration::from_millis(160));
    bus.with(|s| { for i in 1..7 { s.push_feedback(i); } });
    let err_same = inner.clear_fault().unwrap_err(); // oldest is still J0 at 60 ms (age 160 ms <= 250 ms)
    assert!(err_same.to_string().contains("60 ms of 80 ms"), "{err_same}");
    // Now advance 120 ms (t = 340 ms): J0 gap since 60 ms is 280 ms (> 250 ms!), while J1..J6 gap is 120 ms.
    // All 7 push fresh frames at t = 340 ms with no intermediate check -> J0's 280 ms gap restarts dwell!
    clock.advance(Duration::from_millis(120));
    bus.with(|s| s.push_all_feedback());
    let err_restart = inner.clear_fault().unwrap_err();
    assert!(
        err_restart.to_string().contains("0 ms of 80 ms"),
        "per-joint >250ms gap must restart dwell to 0 ms: {err_restart}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_clear_fault_carries_epoch_and_refuses_after_newer_estop() {
    use armd::rt_core::executor::ExecutorClock;

    struct StepClock {
        origin: Instant,
        state: Mutex<(u64, u64)>, // (now_ns, sleeping_waiters)
        cv: Condvar,
    }
    impl StepClock {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                origin: Instant::now(),
                state: Mutex::new((0, 0)),
                cv: Condvar::new(),
            })
        }
        fn wait_until_parked(&self) {
            let mut g = self.state.lock().unwrap();
            let deadline = Instant::now() + Duration::from_secs(2);
            while g.1 == 0 {
                let rem = deadline.saturating_duration_since(Instant::now());
                assert!(!rem.is_zero(), "timed out waiting for armd-control to park on StepClock");
                g = self.cv.wait_timeout(g, rem).unwrap().0;
            }
        }
        fn advance(&self, dur: Duration) {
            let mut g = self.state.lock().unwrap();
            g.0 = g.0.saturating_add(dur.as_nanos() as u64);
            self.cv.notify_all();
        }
    }
    impl ExecutorClock for StepClock {
        fn now(&self) -> Instant {
            let ns = self.state.lock().unwrap().0;
            self.origin + Duration::from_nanos(ns)
        }
        fn now_ns(&self) -> u64 {
            self.state.lock().unwrap().0
        }
        fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
            let mut g = self.state.lock().unwrap();
            if g.0 >= target_ns {
                return false;
            }
            g.1 += 1;
            self.cv.notify_all();
            while !stop.load(Ordering::Acquire) && g.0 < target_ns {
                g = self.cv.wait_timeout(g, Duration::from_millis(5)).unwrap().0;
            }
            g.1 -= 1;
            true
        }
        fn sleep(&self, dur: Duration, stop: &AtomicBool) {
            let target = self.now_ns().saturating_add(dur.as_nanos() as u64);
            let _ = self.sleep_until_ns(target, stop);
        }
        fn wake(&self) {
            self.cv.notify_all();
        }
    }

    // 1. Live RtExecutor: queue ClearFault(Some(e)), latch a newer E-stop B before the release runs,
    //    then step armd-control -> refused with EpochMismatch, latch kept, 0 heap allocs.
    let period = Duration::from_millis(20);
    let step_clock = StepClock::new();
    let cfg = ArmConfig::rebot_dm();
    let sup = Arc::new(ArmSupervisor::new(cfg));
    {
        let mut g = sup.inner().write().await;
        g.lease_enabled = false;
    }
    let mut exec_cfg = ExecutorConfig::for_tests(period);
    exec_cfg.alloc_timing = true;
    let hooks = PersistTestHooks {
        clock: Some(step_clock.clone()),
        ..Default::default()
    };
    let handle = sup.start_executor_with_hooks(exec_cfg, hooks).await.unwrap();
    let step_one = |target_steps: u64| {
        step_clock.wait_until_parked();
        step_clock.advance(period);
        let deadline = Instant::now() + Duration::from_secs(2);
        while handle.stats().steps.load(Ordering::Acquire) < target_steps {
            assert!(Instant::now() < deadline, "timed out waiting for step {target_steps}");
            std::thread::sleep(Duration::from_millis(1));
        }
    };
    // Warm up every StateHub triple-buffer slot (including the reader front slot via `latest()`)
    // and per-tick scratch buffer before measuring release allocations.
    step_clock.wait_until_parked();
    let mut expected_steps = handle.stats().steps.load(Ordering::Acquire);
    for _ in 0..8 {
        expected_steps += 1;
        step_one(expected_steps);
        let _ = sup.hub().latest();
    }
    step_clock.wait_until_parked();

    // Latch E-stop A and observe epoch e.
    let estop_a = tokio::spawn({
        let sup = Arc::clone(&sup);
        async move { sup.trigger_e_stop_checked().await }
    });
    tokio::time::sleep(Duration::from_millis(10)).await;
    expected_steps += 1;
    step_one(expected_steps);
    let (state_a, epoch_a) = estop_a.await.unwrap().unwrap();
    assert_eq!(state_a, SafetyState::EStop);
    step_clock.wait_until_parked();

    // While armd-control is parked between releases:
    // (a) Queue ClearFault carrying client-observed epoch_a.
    let clear_stale = tokio::spawn({
        let sup = Arc::clone(&sup);
        async move { sup.clear_fault_for_epoch(Some(epoch_a)).await }
    });
    tokio::time::sleep(Duration::from_millis(10)).await;
    // (b) Latch a newer E-stop B before the queued clear is applied.
    let estop_b = tokio::spawn({
        let sup = Arc::clone(&sup);
        async move { sup.trigger_e_stop_checked().await }
    });
    tokio::time::sleep(Duration::from_millis(10)).await;

    // Step one release: Step 1 applies E-stop B (epoch_a + 1), Step 2b evaluates queued ClearFault(epoch_a).
    expected_steps += 1;
    step_one(expected_steps);
    let (state_b, epoch_b) = estop_b.await.unwrap().unwrap();
    assert_eq!(state_b, SafetyState::EStop);
    assert_eq!(epoch_b, epoch_a + 1);

    let clear_res = clear_stale.await.unwrap();
    assert!(
        matches!(
            clear_res,
            Err(ArmError::Safety(SafetyError::EpochMismatch { expected, received }))
                if expected == epoch_b && received == epoch_a
        ),
        "queued ClearFault with stale epoch_a must be refused after newer E-stop B: {clear_res:?}"
    );
    let obs_after_refuse = sup.hub().latest().expect("published observation");
    assert_eq!(obs_after_refuse.obs.safety_state, SafetyState::EStop, "latch must stay active");
    assert_eq!(obs_after_refuse.obs.epoch_id, epoch_b);

    let refuse_seq = handle.stats().last_clear_release_seq.load(Ordering::Acquire);
    let refuse_sample = expect_release_sample(&sup, refuse_seq, "executor stale-epoch clear refusal").await;
    assert_ne!(refuse_sample.release_flags & RELEASE_FLAG_CLEAR_REFUSED, 0);
    assert_eq!(refuse_sample.usage.lock_alloc_calls, 0, "stale-epoch clear refusal allocated: {refuse_sample:?}");

    // Queuing ClearFault with the exact current epoch_b clears cleanly with 0 allocs.
    step_clock.wait_until_parked();
    let clear_exact = tokio::spawn({
        let sup = Arc::clone(&sup);
        async move { sup.clear_fault_for_epoch(Some(epoch_b)).await }
    });
    tokio::time::sleep(Duration::from_millis(10)).await;
    expected_steps += 1;
    step_one(expected_steps);
    assert_eq!(clear_exact.await.unwrap().unwrap(), SafetyState::Idle);
    let ok_seq = handle.stats().last_clear_release_seq.load(Ordering::Acquire);
    assert!(ok_seq > refuse_seq);
    let ok_sample = expect_release_sample(&sup, ok_seq, "executor exact-epoch clear ok").await;
    assert_ne!(ok_sample.release_flags & RELEASE_FLAG_CLEAR_OK, 0);
    assert_eq!(ok_sample.usage.lock_alloc_calls, 0, "exact-epoch clear allocated: {ok_sample:?}");

    step_clock.advance(period);
    handle.stop_and_join();

    // 2. Owner-level direct check: pending unconsumed E-stop B arriving right before
    //    clear_fault_executor_bounded_for_epoch(Some(e)) -> EpochMismatch (0 heap allocs).
    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
    inner.lease_enabled = false;
    inner.safety.set_off_thread_reclaim(true);
    inner.apply_stop_policy(StopPolicy::EStopLatch);
    let e = inner.safety.epoch_id();
    // Simulate a newer E-stop B queued before clear_fault runs on owner.
    inner.requested_estop_count.fetch_add(1, Ordering::SeqCst);
    alloc::time_this_thread();
    let _ = alloc::take();
    let err = inner
        .clear_fault_executor_bounded_for_epoch(Instant::now() + Duration::from_millis(50), Some(e))
        .unwrap_err();
    assert_eq!(alloc::take().calls, 0, "pending-estop EpochMismatch on executor path allocated");
    assert_eq!(err, ClearFaultError::EpochMismatch { expected: e + 1, received: e });
    assert_eq!(*inner.safety.state(), SafetyState::EStop);
    assert_eq!(inner.safety.epoch_id(), e + 1);
    // Exact epoch clears cleanly with 0 heap allocs.
    let _ = alloc::take();
    let cleared = inner
        .clear_fault_executor_bounded_for_epoch(Instant::now() + Duration::from_millis(50), Some(e + 1))
        .unwrap();
    assert_eq!(alloc::take().calls, 0, "exact-epoch clear_fault_executor_bounded_for_epoch allocated");
    assert_eq!(cleared, SafetyState::Idle);
}

#[test]
fn mit_recovery_no_fence_ack_or_state_change_before_clear_check_passes() {
    use armd::mit::{self, MitJointQualification, MitQualificationFile};
    use armd::protocol::damiao;
    use armd::tracking::{JointTrackingConfig, TrackingStrategy};

    const DT: f64 = 0.02;
    let setup_mit_lost = |advance_past_quiet: bool| {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            s.motors[3].set_reg_u32(damiao::RID_TIMEOUT, 2000);
            s.immediate_replies = true;
            s.tx_step = Duration::from_micros(50);
            s.push_all_feedback();
        });
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap();
        seed_standalone_rest_gate(&mut drv, &bus, &clock);
        drv.set_torque(false).unwrap();
        drv.check_mapping_ranges();

        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints { j.strategy = TrackingStrategy::Position; }
        let j4 = &mut jt.joints[3];
        j4.strategy = TrackingStrategy::Mit;
        j4.kp = 10.0;
        j4.kd = 0.3;
        j4.hold_kp = Some(12.0);
        j4.hold_kd = Some(0.4);
        j4.effort_limit_nm = 3.0;
        j4.gravity_scale = 1.0;
        let mut cfg = ArmConfig {
            lease_timeout_ms: 50,
            workspace: None,
            joint_tracking: Some(jt),
            max_temperature: 75.0,
            ..ArmConfig::rebot_dm()
        };
        cfg.max_temperature = 75.0;
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        let l4 = limits[3];
        let rec = MitQualificationFile {
            version: mit::QUALIFICATION_VERSION,
            joints: vec![MitJointQualification {
                profile_id: "rebot_b601dm".into(),
                joint: 4,
                joint_name: ArmConfig::rebot_dm().joint_names[3].clone(),
                zero_fingerprint: mit::zero_fingerprint(0.0),
                motor_id: 4,
                reply_id: 0x14,
                esc_id: 4,
                mst_id: 0x14,
                sw_ver: mit_support::SW_VER,
                pmax: l4.p_max,
                vmax: l4.v_max,
                tmax: l4.t_max,
                timeout_raw: 2000,
                timeout_unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
                timeout_unit_verified: true,
                tested_response: "disabled".into(),
                measured_expiry_ms: 101.0,
                worst_latency_ms: 8.0,
                load_envelope: "unloaded, supported".into(),
                max_kp: 15.0,
                max_kd: 0.5,
                effort_ceiling_nm: 4.0,
                date: "2026-11-22T00:00:00Z".into(),
                trace_id: "b3f-item3".into(),
            }],
            invalidated: None,
        };
        inner.set_calibration(Some(armd::calibration::CalibrationFile {
            mit_qualification: serde_json::to_value(&rec).ok(),
            ..Default::default()
        }));
        inner.lease_enabled = false;
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        armd::SupervisorInner::enable_torque(adm).unwrap();
        for _ in 0..10 {
            inner.tick(DT);
            if inner.mit_active() {
                break;
            }
        }
        assert!(inner.mit_active());
        inner.tick(DT);
        bus.with(|s| s.fail_tx_after = Some(3));
        inner.tick(DT);
        assert_eq!(inner.mit.owner, mit::MitOwner::Lost);
        bus.with(|s| s.fail_tx_after = None);
        if advance_past_quiet {
            for _ in 0..8 {
                clock.advance(Duration::from_millis(50));
                inner.tick(DT);
            }
            assert!(bus.with(|s| s.motors[3].state_override == Some(0xD) && !s.motors[3].enabled));
        }
        (inner, bus, clock)
    };

    let assert_mit_fence_unacked = |log: &[armd::transport::CanFrame], ctx: &str| {
        assert!(
            !log.iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
            "{ctx}: autonomous 0xCC CAN refresh must stay blocked while MIT fence is unacked: {log:?}"
        );
        assert!(
            !log.iter().any(|f| f.id == 4 || f.id == 0x104),
            "{ctx}: fenced MIT joint J4 must receive 0 frames while MIT fence is unacked: {log:?}"
        );
        assert!(
            !log.iter().any(|f| f.data == damiao::CMD_DISABLE),
            "{ctx}: 0 CMD_DISABLE frames allowed while recovery is refused: {log:?}"
        );
    };

    // (a) Quiet-period refusal MUST NOT ack the fence: after holdoff elapses, background ticks
    //     must still emit 0 autonomous 0xCC CAN refresh frames and 0 J4 MIT frames.
    {
        let (mut inner, bus, clock) = setup_mit_lost(false);
        bus.clear_log();
        let err = inner.clear_fault_confirmed(true).unwrap_err();
        assert!(err.to_string().contains("quiet") || err.to_string().contains("MIT_QUIET_PERIOD") || err.to_string().contains("ms"), "{err}");
        assert!(bus.tx_log().is_empty(), "quiet-period refusal sent frames: {:?}", bus.tx_log());
        clock.advance(Duration::from_millis(350));
        for _ in 0..4 {
            clock.advance(Duration::from_millis(120));
            inner.tick(DT);
        }
        assert_mit_fence_unacked(&bus.tx_log(), "failed quiet-period clear");
    }

    // (b) WatchdogTimeout with active lease + stale heartbeat MUST refuse in pre_ctx BEFORE
    //     even polling 0xCC, leaving fence unacked and state unchanged (B2: non-MIT position
    //     joints still keep their stationary holds, while J4 MIT & 0xCC refresh stay blocked).
    {
        let (mut inner, bus, clock) = setup_mit_lost(true);
        inner.lease_enabled = true;
        let _ = inner.acquire_lease("mit-wd").unwrap();
        inner.last_heartbeat = Instant::now() - Duration::from_millis(80);
        inner.safety.latch(FaultKind::WatchdogTimeout, FaultDetail::WatchdogTimeout);
        bus.clear_log();
        let err = inner.clear_fault_confirmed(true).unwrap_err();
        assert!(err.to_string().contains("heartbeat"), "expected heartbeat refusal: {err}");
        assert!(bus.tx_log().is_empty(), "stale heartbeat must refuse before any CAN poll: {:?}", bus.tx_log());
        assert_eq!(inner.mit.owner, mit::MitOwner::Lost);
        for _ in 0..4 {
            clock.advance(Duration::from_millis(120));
            inner.tick(DT);
        }
        assert_mit_fence_unacked(&bus.tx_log(), "heartbeat refusal");
    }

    // (c) Hot ThermalTrip during MIT recovery MUST refuse in full clear_check with ZERO fence ack
    //     and ZERO supervisor state mutation (temperatures/positions/mit.owner unchanged).
    {
        let (mut inner, bus, clock) = setup_mit_lost(true);
        inner.safety.latch(
            FaultKind::ThermalTrip,
            FaultDetail::ThermalTrip { joint_idx: 0, temperature: 82.0, limit: 75.0 },
        );
        let temps_before = inner.temperatures.clone();
        let pos_before = inner.measured_positions.clone();
        // Keep temperature above the reset threshold (75 - 5 = 70 C) so clear_check refuses
        // while staying <= max_temperature (75 C) so subsequent energized ticks do not fire a
        // new active R12 B4 thermal protective disable cut.
        bus.with(|s| {
            s.motors[0].temperature_c = 73;
            s.motors[0].q = 0.25;
        });
        bus.clear_log();
        let err = inner.clear_fault_confirmed(true).unwrap_err();
        assert!(err.to_string().contains("Temperature must be confirmed below the reset threshold"), "{err}");
        assert_eq!(inner.mit.owner, mit::MitOwner::Lost, "mit.owner must not change before clear_check passes");
        assert_eq!(inner.temperatures, temps_before, "temperatures must not mutate when clear_check refuses");
        assert_eq!(inner.measured_positions, pos_before, "measured_positions must not mutate when clear_check refuses");
        assert!(
            bus.tx_log().iter().all(|f| f.id == 0x7FF && f.data[2] == 0xCC),
            "no recovery commands allowed when clear_check refuses: {:?}",
            bus.tx_log()
        );
        // Subsequent ticks MUST send 0 autonomous CAN refresh frames & 0 J4 frames (fence NOT acked!).
        bus.clear_log();
        for _ in 0..4 {
            clock.advance(Duration::from_millis(120));
            inner.tick(DT);
        }
        assert_mit_fence_unacked(&bus.tx_log(), "ThermalTrip refused MIT clear");

        // (d) Cool motor 0 to 35 C and nudge J0 to 0.03 rad (within the 0.05 rad rest tolerance
        //     so Rule A' allows recovery, while distinct from 0.0 to detect state mutation), feed K=3
        //     causal rest samples to the driver without mutating supervisor state, and omit
        //     confirmation -> refused with RECOVERY_CONFIRM_CODE, still ZERO fence ack and
        //     ZERO state mutation!
        let pos_before_unconf = inner.measured_positions.clone();
        let temps_before_unconf = inner.temperatures.clone();
        bus.with(|s| {
            s.motors[0].temperature_c = 35;
            s.motors[0].q = 0.03;
        });
        for i in 0..3 {
            if i > 0 {
                clock.advance(Duration::from_millis(12));
            }
            bus.with(|s| s.push_all_feedback());
            let mut drv = inner.driver.as_mut().unwrap().write().unwrap();
            drv.begin_control_release(100 + i as u64);
            drv.read_joint_states().unwrap();
        }
        let err_unconf = inner.clear_fault_confirmed(false).unwrap_err();
        assert!(matches!(err_unconf, ArmError::Rejected { ref code, .. } if code == mit::RECOVERY_CONFIRM_CODE), "{err_unconf}");
        assert_eq!(inner.mit.owner, mit::MitOwner::Lost);
        assert_eq!(inner.measured_positions, pos_before_unconf);
        assert_eq!(inner.temperatures, temps_before_unconf);
        bus.clear_log();
        for _ in 0..4 {
            clock.advance(Duration::from_millis(120));
            inner.tick(DT);
        }
        assert_mit_fence_unacked(&bus.tx_log(), "unconfirmed MIT clear");

        // (e) Now full clear_check passes + confirmed -> recovery succeeds, clears to Idle,
        //     mit.owner becomes Off, and fence is now acknowledged so read-only polls may resume.
        for i in 0..3 {
            if i > 0 {
                clock.advance(Duration::from_millis(12));
            }
            bus.with(|s| s.push_all_feedback());
            inner.tick(DT);
        }
        let cleared = inner.clear_fault_confirmed(true).unwrap();
        assert_eq!(cleared, SafetyState::Idle);
        assert_eq!(inner.mit.owner, mit::MitOwner::Off);
        assert!(!inner.is_torqued);
        bus.clear_log();
        clock.advance(Duration::from_millis(150));
        inner.tick(DT);
        assert!(
            bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == 0xCC),
            "after full clear_check passes and recovery clears, read-only 0xCC polling resumes"
        );
    }
}

#[test]
fn mit_recovery_final_read_rejects_cached_feedback_without_post_recovery_rx_seq() {
    use armd::mit;

    // 1. Driver whose `mit_expiry_recover()` returns Ok(()) without receiving any post-recovery
    //    feedback frame (feedback_seqs stays unchanged, cached age is 5 ms <= 250 ms):
    //    final MIT check MUST refuse with FreshFeedbackRequired and keep the fault latched!
    struct CachedMitRecoveryDriver {
        dof: usize,
        seqs: Vec<u64>,
        states: Vec<JointState>,
        recovered_called: Arc<AtomicBool>,
    }
    impl ArmDriver for CachedMitRecoveryDriver {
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
        fn enable_state(&self) -> EnableState { EnableState::Disabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::from_millis(5)); self.dof] }
        fn fresh_joint_positions_into(&self, joints: &[usize], max_age: Duration, out: &mut [f32]) -> bool {
            if max_age < Duration::from_millis(5) || out.len() < joints.len() {
                return false;
            }
            for (slot, &i) in out.iter_mut().zip(joints.iter()) {
                let Some(s) = self.states.get(i) else { return false; };
                *slot = s.position;
            }
            true
        }
        fn feedback_seqs(&self) -> Vec<u64> { self.seqs.clone() }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            // Returns pre-recovery cached states without advancing `seqs`.
            Ok(self.states.clone())
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
        armd::ext_accessors!(mit);
    }
    impl armd::driver::MitExt for CachedMitRecoveryDriver {
        fn mit_fresh_status(&mut self) -> Result<Vec<u8>, String> {
            // Simulate J4 expired (0x0D), others enabled (1) -> triggers MIT expiry recovery path.
            let mut st = vec![1u8; self.dof];
            st[3] = 0x0D;
            Ok(st)
        }
        fn mit_expiry_recover(&mut self) -> Result<(), String> {
            self.recovered_called.store(true, Ordering::SeqCst);
            // Intentionally does NOT advance `self.seqs` (simulates stale/cached readback).
            Ok(())
        }
        fn mit_expiry_recover_with_gate(&mut self, pre_tx_gate: &mut dyn FnMut() -> Result<(), &'static str>) -> Result<(), String> {
            pre_tx_gate().map_err(|e| e.to_string())?;
            self.mit_expiry_recover()
        }
    }

    let cfg = ArmConfig {
        workspace: None,
        ..ArmConfig::rebot_dm()
    };
    let recovered_called = Arc::new(AtomicBool::new(false));
    let cached_states: Vec<JointState> = cfg
        .home_positions
        .iter()
        .map(|&p| JointState {
            position: p,
            velocity: 0.0,
            torque: 0.0,
            temperature: 30.0,
        })
        .collect();
    let drv = CachedMitRecoveryDriver {
        dof: cfg.dof,
        seqs: vec![7; cfg.dof],
        states: cached_states,
        recovered_called: Arc::clone(&recovered_called),
    };
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.is_torqued = true;
    inner.feedback_numeric_valid = true;
    inner.mit.owner = mit::MitOwner::Lost;
    inner.safety.latch(FaultKind::BusLoss, FaultDetail::BusLoss);

    let err = inner.clear_fault_confirmed(true).unwrap_err();
    assert!(recovered_called.load(Ordering::SeqCst), "mit_expiry_recover must have run");
    assert!(
        err.to_string().contains("Fresh feedback is required"),
        "final MIT read must reject cached feedback whose receive sequence did not advance after recovery request: {err}"
    );
    assert!(inner.safety.state().is_stopped(), "fault must stay latched when post-recovery receive sequence did not advance");
    assert_eq!(inner.mit.owner, mit::MitOwner::Lost, "mit.owner must remain Lost when final clear_check fails");

    // 2. Real DamiaoArmDriver: pre-recovery state-0 frame sitting unread in RX before recovery
    //    cannot satisfy post-recovery feedback when motor 0 drops its disable reply!
    let clock = MockClock::new();
    let limits = dm_limits();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.immediate_replies = true;
        s.push_all_feedback();
    });
    let mut dm = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    dm.read_joint_states().unwrap();
    dm.check_mapping_ranges();
    dm.set_torque(true).unwrap();
    seed_standalone_rest_gate(&mut dm, &bus, &clock);
    // Queue a pre-recovery state-0 frame for motor 0 BEFORE mit_expiry_recover() is requested,
    // and make motor 0 drop its disable command reply.
    let stale_state0_j1 = bus.with(|s| {
        let prev_en = s.motors[0].enabled;
        s.motors[0].enabled = false;
        let f = s.motors[0].feedback_frame();
        s.motors[0].enabled = prev_en;
        s.motors[0].no_feedback = true;
        s.rx.push_back(f);
        f
    });
    let _ = stale_state0_j1;
    let err_dm = dm.mit_expiry_recover().unwrap_err();
    assert!(err_dm.contains("J1"), "pre-recovery RX frame must not satisfy J1 post-recovery boundary: {err_dm}");
    assert!(
        !dm.mit_feedback_after_recovery(7),
        "mit_feedback_after_recovery must be false when recovery did not receive post-request feedback for every joint"
    );
}
