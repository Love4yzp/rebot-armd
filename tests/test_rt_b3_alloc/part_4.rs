
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn collision_escalation_and_gravity_comp_output_zero_alloc_on_control_path() {
    let log = global_log();
    let _serial = log.guard.lock().await;
    let _ = take_global_logs(log);

    // 1. Collision trip, quiet release, and escalation (both operational and while E-stop latched)
    //    must perform ZERO heap allocations on the control thread with tracing subscriber enabled.
    struct CollisionAndGravityDriver {
        dof: usize,
        torques: Arc<Mutex<[f32; 7]>>,
        positions: Arc<Mutex<[f32; 7]>>,
        last_targets: Arc<Mutex<[JointTarget; 7]>>,
        write_count: Arc<std::sync::atomic::AtomicUsize>,
        estop_hold_count: Arc<std::sync::atomic::AtomicUsize>,
        clock: MockClock,
    }
    armd::memory_rt_ext!(CollisionAndGravityDriver);

    impl ArmDriver for CollisionAndGravityDriver {
        armd::memory_rt_ext!(accessors);

        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: true,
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
        fn feedback_joints_within(&self, joints: &[usize], _: Duration) -> bool { joints.iter().all(|&j| j < self.dof) }
        fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
            out.clear();
            for _ in 0..self.dof { out.push(Some(0)); }
        }
        fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
            let now = self.clock.now();
            out.clear();
            for _ in 0..self.dof { out.push(Some(now)); }
        }
        fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
            let now = self.clock.now();
            out.clear();
            for _ in 0..self.dof { out.push(Some(now)); }
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            let mut out = Vec::with_capacity(self.dof);
            self.read_joint_states_into(&mut out)?;
            Ok(out)
        }
        fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
            let qs = *self.positions.lock().unwrap();
            let taus = *self.torques.lock().unwrap();
            out.clear();
            for i in 0..self.dof {
                out.push(JointState {
                    position: qs[i],
                    velocity: 0.0,
                    torque: taus[i],
                    temperature: 30.0,
                });
            }
            Ok(())
        }
        fn read_joint_states_budgeted(&mut self, out: &mut Vec<JointState>, _: Instant, _: u16) -> Result<(u16, bool), ArmDriverError> {
            self.read_joint_states_into(out)?;
            Ok((self.dof as u16, false))
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            let mut dst = self.last_targets.lock().unwrap();
            for (d, s) in dst.iter_mut().zip(targets.iter()) { *d = s.clone(); }
            self.write_count.fetch_add(1, Ordering::Relaxed);
            Ok(())
        }
        fn write_estop_hold(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            let mut dst = self.last_targets.lock().unwrap();
            for (d, s) in dst.iter_mut().zip(targets.iter()) { *d = s.clone(); }
            self.estop_hold_count.fetch_add(1, Ordering::Relaxed); Ok(())
        }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
        fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
        fn clock_now(&self) -> Instant { self.clock.now() }
        armd::ext_accessors!(joint_mode);
    }
    impl armd::driver::JointModeExt for CollisionAndGravityDriver {
        fn supports_mit_mode_switch(&self) -> bool { true }
        fn set_joint_modes(&mut self, _: &[armd::driver::JointMode], _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
    }

    let mut cfg = ArmConfig::rebot_dm();
    cfg.joint_tracking = None;
    cfg.resting_pose = None;
    cfg.workspace = None;
    if let Some(col) = cfg.collision.as_mut() {
        col.enabled = true;
        col.persist_ticks = 2;
        col.resume_after_s = 0.04;
        col.max_auto_resumes = 1;
        col.escalate_window_s = 30.0;
    }
    if let Some(gc) = cfg.gravity_comp.as_mut() {
        gc.ramp_in_s = 0.04;
        gc.exit_hold_ms = 200;
    }

    let q_init = [0.0, -0.5, -0.5, 0.3, 0.0, 0.0, 0.0];
    let g_model = cfg.arm_model.gravity_torques(&q_init[..6]).unwrap();
    let mut tau_init = [0.0f32; 7];
    tau_init[..6].copy_from_slice(&g_model[..6]);

    let torques = Arc::new(Mutex::new(tau_init));
    let positions = Arc::new(Mutex::new(q_init));
    let last_targets = Arc::new(Mutex::new(std::array::from_fn(|_| JointTarget::position(0.0))));
    let write_count = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let estop_hold_count = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let drv = CollisionAndGravityDriver {
        dof: cfg.dof,
        torques: Arc::clone(&torques),
        positions: Arc::clone(&positions),
        last_targets: Arc::clone(&last_targets),
        write_count: Arc::clone(&write_count),
        estop_hold_count: Arc::clone(&estop_hold_count),
        clock: MockClock::new(),
    };

    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.gravity_compensated = true;
    inner.collision.enabled = true;
    inner.collision.torque_feedback = true;
    inner.measured_positions = q_init.to_vec();
    inner.commanded_positions = q_init.to_vec();
    inner.target_positions = q_init.to_vec();
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    armd::SupervisorInner::enable_torque(adm).unwrap();
    inner.safety.set_off_thread_reclaim(true);
    // Warm up per-tick scratch buffers.
    for _ in 0..3 {
        let _ = inner.tick_control(0.02);
    }

    alloc::time_this_thread();

    // (a) First collision trip -> protective hold (0 allocs).
    torques.lock().unwrap()[0] = g_model[0] + 15.0;
    let _ = alloc::take();
    let _ = inner.tick_control(0.02);
    let _ = inner.tick_control(0.02);
    let trip1_allocs = alloc::take();
    assert_eq!(trip1_allocs.calls, 0, "collision protective-stop trip allocated: {trip1_allocs:?}");
    assert!(inner.collision.hold.is_some(), "expected protective hold on first collision trip");

    // (b) Quiet period -> collision hold release (0 allocs).
    torques.lock().unwrap()[0] = g_model[0];
    let _ = alloc::take();
    for _ in 0..3 {
        let _ = inner.tick_control(0.02);
    }
    let rel_allocs = alloc::take();
    assert_eq!(rel_allocs.calls, 0, "collision hold release allocated: {rel_allocs:?}");
    assert!(inner.collision.hold.is_none(), "expected collision hold to release after quiet period");

    // (c) Second collision trip in window -> escalation latches FaultKind::CollisionLatched (0 allocs!).
    torques.lock().unwrap()[0] = g_model[0] + 15.0;
    let _ = alloc::take();
    let _ = inner.tick_control(0.02);
    let _ = inner.tick_control(0.02);
    let esc_allocs = alloc::take();
    assert_eq!(esc_allocs.calls, 0, "collision escalation allocated: {esc_allocs:?}");
    assert!(inner.safety.has_latched_fault_kind(FaultKind::CollisionLatched));
    let fi = inner.safety.fault().expect("collision fault info");
    assert_eq!(fi.code, FaultCode::Collision);
    assert!(
        fi.message.as_str().contains("COLLISION: Collision on joint 1:") && fi.message.as_str().contains("2 trips within 30 s"),
        "unexpected collision fault message: {}",
        fi.message
    );
    // Off-thread deferred logs emit exact collision lines.
    inner.safety.drain_log_events_off_thread();
    inner.safety.drain_retired_state_arcs_off_thread();
    let col_logs = take_global_logs(log);
    assert!(
        col_logs.contains("Collision hold ended after quiet period")
            && col_logs.contains("Collision on joint 1:")
            && col_logs.contains("latching Fault COLLISION"),
        "missing deferred collision logs:\n{col_logs}"
    );

    // 2. Gravity-comp tick + Step-5 inline output (RampIn, RampIn -> Active, steady Active,
    //    and E-stop Exiting hold): ZERO heap allocations across every control tick!
    torques.lock().unwrap()[0] = g_model[0];
    assert_eq!(inner.clear_fault().unwrap(), SafetyState::Idle);
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    armd::SupervisorInner::enable_torque(adm).unwrap();
    let _ = inner.tick_control(0.02);
    let stamp = inner.current_admission_stamp();
    let adm = inner.check_admission(stamp).unwrap();
    armd::SupervisorInner::enter_gravity_comp(adm, armd::gravity_comp::GravityCompRequest::default()).unwrap();
    // Warm up one tick after entering gravity_comp (not strictly required, keeps measurement focused on steady/ramp RT path).
    let before_writes = write_count.load(Ordering::Relaxed);
    let _ = alloc::take();
    let direct_targets = inner.gravity_comp_targets().expect("gravity_comp_targets inline");
    assert_eq!(alloc::take().calls, 0, "gravity_comp_targets() must be bounded/inline with 0 heap allocs");
    assert!(direct_targets[0].kp.is_some() && direct_targets[6].kp.is_none());

    // Measure RampIn, RampIn -> Active transition, and steady Active ticks (5 ticks = 0.10 s > 0.04 s ramp).
    let _ = alloc::take();
    for _ in 0..5 {
        let _ = inner.tick_control(0.02);
    }
    let gc_allocs = alloc::take();
    assert_eq!(gc_allocs.calls, 0, "gravity_comp tick + Step-5 output allocated: {gc_allocs:?}");
    assert!(
        write_count.load(Ordering::Relaxed) >= before_writes + 5,
        "gravity_comp Step-5 must deliver MIT targets to driver"
    );
    let sent = last_targets.lock().unwrap().clone();
    assert!(sent[1].kp == Some(0.0) && sent[1].torque.is_some_and(f32::is_finite), "expected Active MIT target: {:?}", sent[1]);

    // Trigger E-stop during gravity comp -> Exiting phase Step-5 `write_estop_hold` must also do 0 heap allocs!
    let before_holds = estop_hold_count.load(Ordering::Relaxed);
    let _ = alloc::take();
    inner.apply_stop_policy(StopPolicy::EStopLatch);
    let _ = inner.tick_control(0.02);
    let gc_estop_allocs = alloc::take();
    assert_eq!(gc_estop_allocs.calls, 0, "gravity_comp E-stop exit + hold output allocated: {gc_estop_allocs:?}");
    assert!(
        estop_hold_count.load(Ordering::Relaxed) >= before_holds + 2,
        "expected immediate + Step-5 write_estop_hold calls"
    );
    inner.safety.drain_log_events_off_thread();
    inner.safety.drain_retired_state_arcs_off_thread();
    let gc_logs = take_global_logs(log);
    assert!(
        gc_logs.contains("Gravity compensation ramp complete")
            && gc_logs.contains("Gravity compensation exit: ESTOP E-stop"),
        "missing deferred gravity_comp logs:\n{gc_logs}"
    );
}

#[test]
fn b3_and_b8_ctrl_mode_rejection_and_torque_trip_zero_alloc() {
    use armd::driver::{ArmDriver, DamiaoArmDriver, TorqueProgress};
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::transport::{CanFrame, MockCanTransport};

    alloc::time_this_thread();

    // Part 1 (B3): CTRL_MODE mismatch & TIMEOUT mismatch transitions allocate 0 bytes on armd-control.
    {
        let can = MockCanTransport::new();
        let limits = vec![DamiaoLimits::default(); 2];
        let mut drv = DamiaoArmDriver::new_without_timeout_check(can, vec![1, 2])
            .with_joint_limits(limits)
            .unwrap()
            .with_expected_timeout_counts(vec![Some(2000), Some(2000)])
            .unwrap();
        // Inject wrong CTRL_MODE=1 (MIT instead of POS_VEL=2) on J1.
        let reply = |id: u16, rid: u8, val: u32| {
            let [lo, hi] = id.to_le_bytes();
            let b = val.to_le_bytes();
            CanFrame::new_standard(0x10 + id, &[lo, hi, damiao::REG_READ, rid, b[0], b[1], b[2], b[3]]).unwrap()
        };
        drv.can_mut().respond_to_transmit(
            damiao::build_read_register_frame(1, damiao::RID_CTRL_MODE),
            reply(1, damiao::RID_CTRL_MODE, damiao::CTRL_MODE_MIT),
        );
        drv.can_mut().respond_to_transmit(
            damiao::build_read_register_frame(2, damiao::RID_CTRL_MODE),
            reply(2, damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL),
        );
        let fb = |id: u8| {
            let mut d = [0u8; 8];
            d[0] = id & 0x0f;
            CanFrame::new_standard(0x10 + u16::from(id), &d).unwrap()
        };
        // Pre-warm MockCanTransport's internal tx_frames/rx_frames VecDeques so we measure only
        // DamiaoArmDriver's own enable/readback failure transition (0 mock-harness noise).
        {
            use armd::transport::CanTransport;
            let dummy = CanFrame::new_standard(0x7FE, &[0; 8]).unwrap();
            for _ in 0..8 {
                let _ = drv.can_mut().transmit(&dummy);
                drv.can_mut().provide_rx_frame(dummy);
            }
            drv.can_mut().clear();
        }
        drv.can_mut().provide_rx_frame(fb(1));
        drv.can_mut().provide_rx_frame(fb(2));
        let _ = drv.read_joint_states();

        let dl = Instant::now() + Duration::from_secs(2);
        let _ = alloc::take();
        drv.begin_torque(true).unwrap();
        let mut got_err = None;
        for _ in 0..8 {
            match drv.poll_torque(dl) {
                Ok(TorqueProgress::Pending { .. }) => {}
                Ok(TorqueProgress::Done(_)) => panic!("wrong CTRL_MODE must not enable"),
                Err(e) => {
                    got_err = Some(e);
                    break;
                }
            }
        }
        let a = alloc::take();
        assert_eq!(a.calls, 0, "B3: CTRL_MODE mismatch transition allocated on armd-control: {a:?}");
        assert!(
            matches!(
                got_err,
                Some(ArmDriverError::CtrlModeReadbackMismatch { joint: 0, expected: 2, observed: 1 })
            ),
            "expected CtrlModeReadbackMismatch, got {got_err:?}"
        );
    }

    // Part 2 (B8): J4 torque_trip release with fixed TorqueBackoffHistory capture allocates 0 bytes
    // on armd-control — both (a) full `tick_control` release AND (b) `torque_guard_tick` with
    // `joint_tracking` enabled and Vec-backed tracking history populated!
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.lease_timeout_ms = 600_000;
        cfg.collision = None;
        cfg.resting_pose = None;
        cfg.workspace = None;
        cfg.joint_tracking = None;
        let q = vec![0.0, -0.5, 0.5, -1.612, 0.0, 0.0, 0.0];
        let torques = Arc::new(Mutex::new(vec![0.0f32; 7]));
        let drv = ZeroAllocTorqueDriver::new(q.clone(), Arc::clone(&torques));
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.safety.set_deferred_logging(true);
        inner.safety.set_off_thread_reclaim(true);
        inner.measured_positions = q.clone();
        inner.commanded_positions = q.clone();
        inner.target_positions = q.clone();
        let _ = inner.tick_control(0.02);
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        SupervisorInner::enable_torque(adm).unwrap();
        for _ in 0..5 {
            let _ = inner.tick_control(0.02);
        }
        // Baseline steady tick must be 0 allocs.
        let _ = alloc::take();
        let _ = inner.tick_control(0.02);
        assert_eq!(alloc::take().calls, 0, "steady tick must be 0 allocs");

        // (a) Inject J4 -9.46 N·m spike; measure every tick through the actual torque_trip release!
        torques.lock().unwrap()[3] = -9.46;
        let _ = alloc::take();
        for _ in 0..8 {
            let _ = inner.tick_control(0.02);
        }
        let trip_allocs = alloc::take();
        assert_eq!(
            trip_allocs.calls, 0,
            "B8(a): full torque_trip control release must do 0 heap allocations: {trip_allocs:?}"
        );
        let rec = inner
            .torque_guard
            .backoff_history
            .latest()
            .expect("J4 torque_trip record captured");
        assert_eq!(rec.joint, 3);
        assert!((rec.requested_q - (-1.607)).abs() < 1e-3);

        // (b) Enable joint_tracking (`enabled: true`) and seed Vec-backed tracking history, then
        // trigger a second torque_trip via `torque_guard_tick` — MUST do 0 allocs and 0 deallocs!
        let mut jt = ArmConfig::rebot_dm().joint_tracking.unwrap();
        jt.enabled = true;
        inner.config.joint_tracking = Some(jt);
        inner.tracking.history_state = armd::tracking::TrackingHistoryState::Issued;
        inner.tracking.last_issued_positions = Some(q.clone());
        inner.tracking.last_issued_velocities = Some(vec![0.0; 7]);
        inner.tracking.last_nominal = Some((q.clone(), vec![0.0; 7]));
        inner.torque_guard.hold = None;
        let mut per_tick = [0u64; 6];
        for slot in &mut per_tick {
            let _ = alloc::take();
            inner.torque_guard_tick(0.02);
            *slot = alloc::take().calls;
        }
        let total: u64 = per_tick.iter().sum();
        assert_eq!(
            total, 0,
            "B8(b): torque_trip with Vec-backed tracking history must do 0 allocs: per_tick={per_tick:?}, trips={}",
            inner.torque_guard.trips_total
        );
        assert!(
            inner.tracking.last_issued_positions.is_some(),
            "B8(b): tracking history must be preserved across torque_trip"
        );
        assert!(inner.torque_guard.trips_total >= 2);
        inner.safety.drain_log_events_off_thread();
        inner.safety.drain_retired_state_arcs_off_thread();
    }

    // R2-B1: Static-load refusal on `Stepped::Arm` (Cartesian path) must recycle `out` back into
    // `scratch.step_out` with 0 allocs AND 0 deallocs, and a subsequent path step must also do
    // 0 allocs AND 0 deallocs.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
        let arm = cfg.arm_model.clone();
        let cap = cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
        let q_low_arr = [0.0f32, -0.20, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_hi_arr = [0.0f32, -0.80, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_low = q_low_arr.to_vec();
        let q_hi = q_hi_arr.to_vec();
        let i_low = armd::power::predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_low).unwrap();
        let i_hi = armd::power::predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_hi).unwrap();
        assert!(i_hi > i_low + 0.3);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = cap - 0.5 * (i_low + i_hi);
        cfg.joint_tracking = None;
        let torques = Arc::new(Mutex::new(vec![0.0; cfg.dof]));
        let drv = ZeroAllocTorqueDriver::new(q_low.clone(), Arc::clone(&torques));
        let mut inner = armd::supervisor::SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.rt_executor_owned = true;
        inner.safety.set_off_thread_reclaim(true);
        inner.is_torqued = true;
        inner.feedback_numeric_valid = true;
        inner.measured_positions = q_low.clone();
        inner.commanded_positions = q_low.clone();
        inner.target_positions = q_low.clone();
        inner.measured_velocities = vec![0.0; inner.config.dof];
        inner.commanded_velocities = vec![0.0; inner.config.dof];
        inner.temperatures = vec![30.0; inner.config.dof];
        let _ = inner.safety.set_torque(true).unwrap();
        inner.prewarm_rt_buffers();
        // Pre-warm one steady tick so scratch buffers are sized.
        inner.tick_control(0.02);

        let path_bad = armd::motion::JointPath {
            dof: 7,
            arm_dof: 6,
            duration: 0.04,
            s: vec![0.0, 1.0],
            q: vec![q_low_arr, q_hi_arr],
            power_scale: 1.0,
        };
        let path_ok = armd::motion::JointPath {
            dof: 7,
            arm_dof: 6,
            duration: 0.04,
            s: vec![0.0, 1.0],
            q: vec![q_low_arr, q_low_arr],
            power_scale: 1.0,
        };
        let plan_input = inner.plan_input().unwrap();
        let stamp = inner.current_admission_stamp();
        let adm = inner.check_admission(stamp).unwrap();
        let act_id = armd::supervisor::SupervisorInner::begin_macro(adm, "grasp", &plan_input, None).unwrap();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::new(
            Some(act_id),
            armd::motion::Reference::Path(armd::motion::PathTrajectory::new(path_bad)),
        ));
        let mut second_traj = Some(armd::motion::ActiveTrajectory::new(
            None,
            armd::motion::Reference::Path(armd::motion::PathTrajectory::new(path_ok)),
        ));

        alloc::time_this_thread();
        let mut refusal_allocs = 0u64;
        for _ in 0..4 {
            let _ = alloc::take();
            inner.tick_control(0.02);
            refusal_allocs += alloc::take().calls;
            if inner.active_trajectory.is_none() {
                break;
            }
        }
        assert!(inner.active_trajectory.is_none(), "R2-B1: worsening path must be refused");
        assert_eq!(
            refusal_allocs, 0,
            "R2-B1: Stepped::Arm static-load refusal must recycle step_out with 0 allocs/deallocs"
        );
        assert_eq!(
            inner.last_action.as_ref().and_then(|a| a.code.as_deref()),
            Some("STATIC_LOAD_LIMIT")
        );

        // Install a second path and step it: `scratch.step_out` must still hold capacity -> 0 allocs!
        inner.active_trajectory = second_traj.take();
        let _ = alloc::take();
        inner.tick_control(0.02);
        let follow_allocs = alloc::take().calls;
        assert_eq!(
            follow_allocs, 0,
            "R2-B1: subsequent Stepped::Arm tick after static refusal must do 0 allocs/deallocs"
        );
        inner.safety.drain_log_events_off_thread();
        inner.safety.drain_retired_state_arcs_off_thread();
    }
}

struct ZeroAllocTorqueDriver {
    q: Vec<f32>,
    torques: Arc<Mutex<Vec<f32>>>,
    enabled: bool,
    now: Instant,
}

impl ZeroAllocTorqueDriver {
    fn new(q: Vec<f32>, torques: Arc<Mutex<Vec<f32>>>) -> Self {
        Self { q, torques, enabled: false, now: Instant::now() }
    }
}

impl armd::driver::ArmDriver for ZeroAllocTorqueDriver {
    fn capabilities(&self) -> armd::driver::DriverCapabilities {
        armd::driver::DriverCapabilities {
            temperature_feedback: true,
            load_feedback: false,
            torque_feedback: true,
            velocity_feedback: true,
            torque_feedforward: false,
            enable_feedback: false,
        }
    }
    fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(self.q.len());
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }
    fn read_joint_states_into(&mut self, out: &mut Vec<armd::model::JointState>) -> Result<(), ArmDriverError> {
        self.now = Instant::now();
        let tau = self.torques.lock().unwrap();
        out.clear();
        for i in 0..self.q.len() {
            out.push(armd::model::JointState {
                position: self.q[i],
                velocity: 0.0,
                torque: tau[i],
                temperature: 30.0,
            });
        }
        Ok(())
    }
    fn write_joint_targets(&mut self, _targets: &[armd::driver::JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        self.enabled = enable;
        Ok(())
    }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { self.enabled }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::ZERO); self.q.len()]
    }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(self.now); self.q.len()]
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        for _ in 0..self.q.len() {
            out.push(Some(Duration::ZERO));
        }
    }
    fn feedback_all_within(&self, dof: usize, _: Duration) -> bool { self.q.len() == dof }
    fn feedback_joints_within(&self, joints: &[usize], _: Duration) -> bool {
        joints.iter().all(|&j| j < self.q.len())
    }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        for _ in 0..self.q.len() { out.push(Some(0)); }
    }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        for _ in 0..self.q.len() { out.push(Some(self.now)); }
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        for _ in 0..self.q.len() {
            out.push(Some(self.now));
        }
    }
    fn feedback_queue_bounds_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        for _ in 0..self.q.len() {
            out.push(Some(self.now));
        }
    }
}
