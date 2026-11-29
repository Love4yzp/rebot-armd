
// ============================================================================
// 28. R2 Review Regressions: Duplicate Round 2 replies before hold, post-ack
//     extra reply, executor initial-drain provisional-zero guard, and per-axis
//     pre-probe RX drain.
// ============================================================================

#[test]
fn mit_expiry_recovery_r2_ambiguity_initial_drain_and_per_axis_drain() {
    use armd::transport::{CanRxTime, CanTransport, DriverClock, RxClockSample, TransportError};

    let cfg = mit_config_j4();
    let rest = rest_pose_of(&cfg);
    let limits = b601_limits();

    // (a) R2 Blocker 1 (Path 1): Two Round 2 replies arrive BEFORE a continuity hold, and RX is
    //     drained AFTER the hold. The hold MUST NOT waive the duplicate check -> fails closed &
    //     resets the axis back to CMD_DISABLE!
    {
        #[derive(Clone)]
        struct HoldWireBus {
            inner: FakeBus,
            pending_wire: Arc<Mutex<VecDeque<CanFrame>>>,
            hold_wire: Arc<AtomicBool>,
        }
        impl CanTransport for HoldWireBus {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
            fn rx_clock_now(&self) -> Option<CanRxTime> { self.inner.rx_clock_now() }
            fn rx_clock_sample(&self) -> Option<RxClockSample> { self.inner.rx_clock_sample() }
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                if self.hold_wire.load(Ordering::Acquire) {
                    self.inner.with(|s| {
                        if let Some(c) = &s.clock { c.advance(s.tx_step); }
                    });
                    self.pending_wire.lock().unwrap().push_back(*frame);
                    return Ok(());
                }
                self.inner.transmit(frame)
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
            fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
                self.inner.receive_timestamped()
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.inner.receive_with_rx_time()
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn supports_bounded_flush(&self) -> bool { self.inner.supports_bounded_flush() }
            fn supports_nonblocking_rt(&self) -> bool { self.inner.supports_nonblocking_rt() }
            fn flush_is_noop(&self) -> bool { true }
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
                if i == 3 { m.state_override = Some(0xD); }
            }
            s.push_all_feedback();
        });
        let pending_wire = Arc::new(Mutex::new(VecDeque::new()));
        let hold_wire = Arc::new(AtomicBool::new(true));
        let bus = HoldWireBus {
            inner: inner.clone(),
            pending_wire: Arc::clone(&pending_wire),
            hold_wire: Arc::clone(&hold_wire),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        for i in 0..7 {
            if i != 3 {
                drv.set_axis_confirmed_mode(i, Some(armd::motor_mode::ControlMode::PositionVelocity));
            }
        }
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        let started_at = clock.now();
        let mut gate = || Ok(());

        // Step 1: Queue ClearFault + CMD_DISABLE + barrier; deliver on wire.
        drv.begin_control_release(4);
        drv.read_joint_states().unwrap();
        let dl4 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl4));
        assert!(!drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap());
        drv.set_tx_release_deadline(None);
        for f in pending_wire.lock().unwrap().drain(..).collect::<Vec<_>>() {
            inner.clone().transmit(&f).unwrap();
        }

        // Step 2: Harvest barrier -> queue Round 1 0xCC; deliver on wire.
        clock.advance(Duration::from_millis(2));
        drv.begin_control_release(5);
        drv.read_joint_states().unwrap();
        let dl5 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl5));
        assert!(!drv.mit_expiry_recover_budgeted(dl5, started_at, &mut gate).unwrap());
        drv.set_tx_release_deadline(None);
        for f in pending_wire.lock().unwrap().drain(..).collect::<Vec<_>>() {
            inner.clone().transmit(&f).unwrap();
        }

        // Step 3: Harvest Round 1 -> queue Round 2 0xCC (leave queued on wire!).
        clock.advance(Duration::from_millis(2));
        drv.begin_control_release(6);
        drv.read_joint_states().unwrap();
        let dl6 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl6));
        assert!(!drv.mit_expiry_recover_budgeted(dl6, started_at, &mut gate).unwrap());
        drv.set_tx_release_deadline(None);
        let p2_cc = pending_wire
            .lock()
            .unwrap()
            .iter()
            .filter(|f| f.id == 0x7FF && f.data[2] == 0xCC)
            .count();
        assert_eq!(p2_cc, 7, "Round 2 must queue 7 0xCC probes");
        pending_wire.lock().unwrap().clear();

        // Inject TWO state==0 replies for J1 (at T0+1ms and T0+2ms) BEFORE a continuity hold!
        clock.advance(Duration::from_millis(1));
        let t_rep1 = clock.now();
        clock.advance(Duration::from_millis(1));
        let t_rep2 = clock.now();
        inner.with(|s| {
            let frames: Vec<CanFrame> = s.motors.iter().map(|m| m.feedback_frame()).collect();
            for (idx, fb) in frames.into_iter().enumerate() {
                s.push_rx_at(fb, Some(t_rep1));
                if idx == 0 {
                    s.push_rx_at(fb, Some(t_rep2));
                }
            }
        });

        // Now send a continuity hold to J1 at T0+12ms (strictly AFTER BOTH replies!) BEFORE RX is drained.
        clock.advance(Duration::from_millis(10));
        drv.begin_control_release(61);
        let hold_dl = clock.now() + Duration::from_millis(50);
        let hold_res = drv
            .mode_switch_service_watchdog_holds(Duration::from_millis(1), 0, 0x01, hold_dl, 1)
            .unwrap();
        assert!(hold_res.refreshed_mask & 0x01 != 0, "continuity hold must be emitted for J1");

        // Now drain RX AFTER the hold and invoke `mit_expiry_recover_budgeted` -> MUST NOT confirm!
        clock.advance(Duration::from_millis(2));
        drv.begin_control_release(7);
        drv.read_joint_states().unwrap();
        let dl7 = clock.now() + Duration::from_millis(500);
        drv.set_tx_release_deadline(Some(dl7));
        let r7 = drv.mit_expiry_recover_budgeted(dl7, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            !r7,
            "two Round 2 replies arriving before a continuity hold MUST fail closed as ambiguous"
        );
        let j1_disables_queued = pending_wire
            .lock()
            .unwrap()
            .iter()
            .filter(|f| f.id == 1 && f.data == damiao::CMD_DISABLE)
            .count();
        assert!(
            j1_disables_queued >= 1,
            "ambiguous J1 must reset all the way back to CMD_DISABLE, got {j1_disables_queued}"
        );
    }

    // (b) R2 Blocker 1 (Path 2): Extra reply arriving for J1 AFTER J1 already latched `probe2_ack`
    //     while J4 is still pending MUST invalidate J1 and force J1 to re-confirm from CMD_DISABLE.
    {
        #[derive(Clone)]
        struct DropBarrierOnceBus {
            inner: FakeBus,
            drop_j4_barrier_once: Arc<AtomicBool>,
        }
        impl CanTransport for DropBarrierOnceBus {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
            fn rx_clock_now(&self) -> Option<CanRxTime> { self.inner.rx_clock_now() }
            fn rx_clock_sample(&self) -> Option<RxClockSample> { self.inner.rx_clock_sample() }
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                if frame.id == 0x7FF
                    && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 4
                    && frame.data[2] == damiao::REG_READ
                    && frame.data[3] == damiao::RID_CTRL_MODE
                    && self.drop_j4_barrier_once.swap(false, Ordering::AcqRel)
                {
                    self.inner.with(|s| {
                        if let Some(c) = &s.clock { c.advance(s.tx_step); }
                    });
                    return Ok(());
                }
                self.inner.transmit(frame)
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
            fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
                self.inner.receive_timestamped()
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.inner.receive_with_rx_time()
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn supports_bounded_flush(&self) -> bool { self.inner.supports_bounded_flush() }
            fn supports_nonblocking_rt(&self) -> bool { self.inner.supports_nonblocking_rt() }
            fn flush_is_noop(&self) -> bool { true }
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
                if i == 3 { m.state_override = Some(0xD); }
            }
            s.push_all_feedback();
        });
        let bus = DropBarrierOnceBus {
            inner: inner.clone(),
            drop_j4_barrier_once: Arc::new(AtomicBool::new(true)),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        drv.read_joint_states().unwrap();
        let started_at = clock.now();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        inner.clear_log();
        // Releases 4..=5: J1..J3, J5..J7 complete ClearFault + Disable + Barrier + Round 1 +
        // Round 2 (`probe2_ack` latched), while J4's barrier reply is dropped.
        let mut gate = || Ok(());
        for rel in 4..=5 {
            clock.advance(Duration::from_millis(2));
            drv.begin_control_release(rel);
            drv.read_joint_states().unwrap();
            let dl = clock.now() + Duration::from_millis(500);
            drv.set_tx_release_deadline(Some(dl));
            assert!(!drv.mit_expiry_recover_budgeted(dl, started_at, &mut gate).unwrap());
            drv.set_tx_release_deadline(None);
        }
        let j1_cc_before_extra = inner.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.id == 0x7FF && u16::from_le_bytes([f.data[0], f.data[1]]) == 1 && f.data[2] == 0xCC)
                .count()
        });
        assert_eq!(
            j1_cc_before_extra, 2,
            "J1 must have completed both Round 1 and Round 2 probes (probe2_ack latched) before extra reply"
        );

        // Inject ONE extra unexpected `state == 0` frame for J1 (no hold sent to J1!) while J4 is pending.
        clock.advance(Duration::from_millis(2));
        let extra_ts = clock.now();
        inner.with(|s| {
            let fb = s.motors[0].feedback_frame();
            s.push_rx_at(fb, Some(extra_ts));
        });

        // Advance past J4's 50 ms barrier timeout and finish recovery.
        clock.advance(Duration::from_millis(52));
        let mut done = false;
        for rel in 6..=10 {
            clock.advance(Duration::from_millis(2));
            drv.begin_control_release(rel);
            drv.read_joint_states().unwrap();
            let dl = clock.now() + Duration::from_millis(500);
            drv.set_tx_release_deadline(Some(dl));
            if drv.mit_expiry_recover_budgeted(dl, started_at, &mut gate).unwrap() {
                done = true;
                break;
            }
            drv.set_tx_release_deadline(None);
        }
        drv.set_tx_release_deadline(None);
        assert!(done, "recovery must complete after invalidating and re-confirming J1");
        let j1_disables = inner.with(|s| {
            s.tx_log.iter().filter(|f| f.id == 1 && f.data == damiao::CMD_DISABLE).count()
        });
        assert!(
            j1_disables >= 2,
            "extra reply after J1 probe2_ack MUST invalidate J1 and force fresh CMD_DISABLE, got {j1_disables}"
        );
    }

    // (c) R2 Major 1: Stale `state == 0` decoded during executor's initial (partial) drain MUST NOT
    //     clear `motor_energized_mask` or `motor_last_ctrl_tx` on an energized axis.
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
                if i == 3 { m.state_override = Some(0xD); }
            }
            s.push_all_feedback();
        });
        let mut drv = build_standalone_mit_recovery_driver(inner.clone(), &rest);
        for i in 0..7 {
            if i != 3 {
                drv.set_axis_confirmed_mode(i, Some(armd::motor_mode::ControlMode::PositionVelocity));
            }
        }
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        assert!(drv.axis_last_ctrl_tx(0).is_some(), "J1 must start with energized ctrl_tx");

        // Pre-seed a stale `state == 0` frame for J1 plus > RX_FRAME_BUDGET frames so the initial
        // boundary drain in `mit_expiry_recover_budgeted` decodes the stale `state == 0` and yields
        // mid-drain BEFORE `mit_expiry_budgeted_boundary` is set!
        clock.advance(Duration::from_millis(5));
        let stale_ts = clock.now();
        inner.with(|s| {
            let prev = s.motors[0].enabled;
            s.motors[0].enabled = false;
            let stale_zero = s.motors[0].feedback_frame();
            s.motors[0].enabled = prev;
            s.push_rx_at(stale_zero, Some(stale_ts));
            // Push enough extra frames (> RX_FRAME_BUDGET = 64) to force a real partial drain
            // across release RX budget BEFORE `mit_expiry_budgeted_boundary` can be established.
            for _ in 0..80 {
                let fb = s.motors[1].feedback_frame();
                s.push_rx_at(fb, Some(stale_ts));
            }
        });
        inner.clear_log();
        let started_at = clock.now();
        drv.begin_control_release(4);
        let dl4 = clock.now() + Duration::from_millis(500);
        let mut gate = || Ok(());
        drv.set_tx_release_deadline(Some(dl4));
        let r4 = drv.mit_expiry_recover_budgeted(dl4, started_at, &mut gate).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(!r4, "partial initial drain must yield cleanly");
        assert!(
            !inner.tx_log().iter().any(|f| {
                f.data == damiao::CMD_CLEAR_FAULTS
                    || f.data == damiao::CMD_DISABLE
                    || f.id == 0x7FF
            }),
            "partial initial drain must yield BEFORE sending any ClearFault/CMD_DISABLE/probe TX, got {:?}",
            inner.tx_log()
        );
        assert!(
            drv.axis_last_ctrl_tx(0).is_some(),
            "stale state==0 decoded during executor initial partial drain MUST NOT clear J1 motor_last_ctrl_tx"
        );
        assert!(
            drv.axis_is_energized(0),
            "stale state==0 decoded during executor initial partial drain MUST NOT clear J1 motor_energized_mask"
        );
        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(5);
        let hold_dl = clock.now() + Duration::from_millis(50);
        let hold_res = drv
            .mode_switch_service_watchdog_holds(Duration::from_millis(10), 0, 0, hold_dl, 6)
            .unwrap();
        assert!(
            hold_res.refreshed_mask & 0x01 != 0,
            "J1 must remain eligible for continuity holds after stale state==0 in initial drain: hold_res={hold_res:?}"
        );
    }

    // (d) R2 Major 3: A queued frame for J2 arriving during J1's Round 1 submission MUST be drained
    //     immediately before J2's probe so J2 does NOT false-trip as ambiguous.
    {
        #[derive(Clone)]
        struct InjectJ2OnJ1ProbeBus {
            inner: FakeBus,
            injected: Arc<AtomicBool>,
        }
        impl CanTransport for InjectJ2OnJ1ProbeBus {
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
            fn rx_clock_now(&self) -> Option<CanRxTime> { self.inner.rx_clock_now() }
            fn rx_clock_sample(&self) -> Option<RxClockSample> { self.inner.rx_clock_sample() }
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                self.inner.transmit(frame)?;
                if frame.id == 0x7FF
                    && u16::from_le_bytes([frame.data[0], frame.data[1]]) == 1
                    && frame.data[2] == 0xCC
                    && !self.injected.swap(true, Ordering::AcqRel)
                {
                    // Queue a stale `state == 0` frame for J2 right as J1's Round 1 0xCC transmits!
                    self.inner.with(|s| {
                        let ts = s.now();
                        let fb = s.motors[1].feedback_frame();
                        s.push_rx_at(fb, ts);
                    });
                }
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
            fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
                self.inner.receive_timestamped()
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.inner.receive_with_rx_time()
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn supports_bounded_flush(&self) -> bool { self.inner.supports_bounded_flush() }
            fn supports_nonblocking_rt(&self) -> bool { self.inner.supports_nonblocking_rt() }
            fn flush_is_noop(&self) -> bool { true }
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
                if i == 3 { m.state_override = Some(0xD); }
            }
            s.push_all_feedback();
        });
        let injected = Arc::new(AtomicBool::new(false));
        let bus = InjectJ2OnJ1ProbeBus {
            inner: inner.clone(),
            injected: Arc::clone(&injected),
        };
        let mut drv = build_standalone_mit_recovery_driver(bus, &rest);
        drv.read_joint_states().unwrap();
        for rel in 1..=3 {
            clock.advance(Duration::from_millis(25));
            drv.begin_control_release(rel);
            inner.with(|s| s.push_all_feedback());
            drv.read_joint_states().unwrap();
        }
        inner.clear_log();
        clock.advance(Duration::from_millis(5));
        let mut gate = || Ok(());
        drv.mit_expiry_recover_with_gate(&mut gate)
            .expect("per-axis pre-probe drain must clear queued J2 frame before J2's probe");
        assert!(injected.load(Ordering::Acquire), "J2 frame must have been injected during J1 probe");
        let j2_disables = inner.with(|s| {
            s.tx_log.iter().filter(|f| f.id == 2 && f.data == damiao::CMD_DISABLE).count()
        });
        assert_eq!(
            j2_disables, 1,
            "J2 must confirm on first pass without spurious ambiguity reset when drained per-axis"
        );
    }
}

// ============================================================================
// 26. Drag-teach exit workspace gate, obs fields, and unblocked safety exits
// ============================================================================

#[test]
fn gc_outside_workspace_evaluator_covers_box_reach_floor_keepout() {
    use armd::chain::{write_gc_exit_outside_workspace_message, EvalBufs, WorkspaceEvaluator};
    use armd::model::CameraMount;

    let cfg = ArmConfig::rebot_dm();
    let cam = CameraMount::default();
    let incident = [0.0f32, -2.046, -1.855, -0.297, -0.053, 0.123, 0.0];
    let safe_limit_outside = [0.0f32, -1.95, -1.855, -0.297, -0.053, 0.123, 0.0];
    let eval_pose = |ws: &armd::model::WorkspacePolicy, q: &[f32]| {
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&cfg.arm_model, ws, &cam, cfg.tcp_offset);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&cfg.arm_model, ws, &cam, cfg.tcp_offset, &mut bufs);
        let (mut clr, mut world_caps) = (vec![0.0; eval.total_slots], Vec::new());
        eval.deepest_workspace_outside_rt(q, &mut clr, &mut world_caps).unwrap()
    };
    let fmt = |info: &armd::chain::WorkspaceOutsideInfo| {
        let mut msg = String::new();
        write_gc_exit_outside_workspace_message(&mut msg, info);
        msg
    };

    let ws = cfg.workspace.clone().unwrap();
    assert!(eval_pose(&ws, &INSIDE_RAISED_POSE).is_none());
    for pose in [incident, safe_limit_outside] {
        let info = eval_pose(&ws, &pose).expect("pose outside workspace");
        assert!(info.depth_m > 0.01);
        let msg = fmt(&info);
        assert!(msg.contains(info.edge.as_str()) && msg.contains("cm"), "{msg}");
    }
    let mut ws_wide = ws.clone();
    ws_wide.box_min_m = [-2.0; 3];
    ws_wide.box_max_m = [2.0; 3];
    let info_reach = eval_pose(&ws_wide, &incident).expect("max_reach");
    assert_eq!(info_reach.edge.as_str(), "max_reach");
    assert!(fmt(&info_reach).contains(info_reach.recovery_dir.as_en_str()));
    // Verify reach steepest-descent when vertical offset dominates (r <= shoulder_r or high z).
    let mut ws_reach_small = ws_wide.clone();
    ws_reach_small.max_reach_m = Some(0.05);
    let info_reach_dir = eval_pose(&ws_reach_small, &INSIDE_RAISED_POSE).expect("small reach");
    let end_p = cfg.arm_model.frames_f32(&INSIDE_RAISED_POSE).unwrap().end.p;
    let sr = cfg.arm_model.shoulder_rz();
    let r_before = armd::kinematics::shoulder_reach_from(&end_p, &sr);
    let step = match info_reach_dir.recovery_dir {
        armd::chain::WorkspaceRecoveryDir::MoveForward => [0.005, 0.0, 0.0],
        armd::chain::WorkspaceRecoveryDir::MoveBack => [-0.005, 0.0, 0.0],
        armd::chain::WorkspaceRecoveryDir::MoveLeft => [0.0, 0.005, 0.0],
        armd::chain::WorkspaceRecoveryDir::MoveRight => [0.0, -0.005, 0.0],
        armd::chain::WorkspaceRecoveryDir::MoveUp => [0.0, 0.0, 0.005],
        armd::chain::WorkspaceRecoveryDir::MoveDown => [0.0, 0.0, -0.005],
    };
    let r_after = armd::kinematics::shoulder_reach_from(&[end_p[0] + step[0], end_p[1] + step[1], end_p[2] + step[2]], &sr);
    assert!(r_after < r_before, "reach recovery_dir {:?} must decrease reach ({r_before} -> {r_after})", info_reach_dir.recovery_dir);

    let mut ws_floor = ws_wide.clone();
    ws_floor.max_reach_m = None;
    ws_floor.floor_z_m = 0.80;
    let info_floor = eval_pose(&ws_floor, &INSIDE_RAISED_POSE).expect("floor_z");
    assert_eq!((info_floor.edge.as_str(), info_floor.recovery_dir), ("floor_z", armd::chain::WorkspaceRecoveryDir::MoveUp));
    assert!(fmt(&info_floor).contains("move up"));

    // Keep-out box with nearest exit face along +Y (MoveLeft) around end_p.
    let mut ws_ko = ws_wide.clone();
    ws_ko.max_reach_m = None;
    ws_ko.check_points_end_m.clear();
    ws_ko.link_capsules.clear();
    ws_ko.keepout_boxes.push(KeepoutBox {
        name: "camera".into(),
        min_m: [(end_p[0] - 0.5) as f32, (end_p[1] - 0.5) as f32, (end_p[2] - 0.5) as f32],
        max_m: [(end_p[0] + 0.5) as f32, (end_p[1] + 0.02) as f32, (end_p[2] + 0.5) as f32],
    });
    let info_ko = eval_pose(&ws_ko, &INSIDE_RAISED_POSE).expect("keepout");
    assert_eq!((info_ko.edge.as_str(), info_ko.recovery_dir), ("keepout:camera", armd::chain::WorkspaceRecoveryDir::MoveLeft));
    assert!(fmt(&info_ko).contains("move left clear of keep-out 'camera'"));

    // >256-slot workspace path (32 check points * 10 slots > 256).
    let mut ws_big = ws_wide.clone();
    ws_big.max_reach_m = None;
    ws_big.check_points_end_m = (0..32).map(|i| [0.0, 0.0, (i as f32) * 0.001]).collect();
    for k in 0..3 {
        ws_big.keepout_boxes.push(KeepoutBox { name: format!("k{k}"), min_m: [2.0; 3], max_m: [2.1; 3] });
    }
    ws_big.box_max_m[0] = 0.05;
    let mut big_bufs = EvalBufs::default();
    big_bufs.prepare_for(&cfg.arm_model, &ws_big, &cam, cfg.tcp_offset);
    let big_eval = WorkspaceEvaluator::new_with_tcp_in(&cfg.arm_model, &ws_big, &cam, cfg.tcp_offset, &mut big_bufs);
    assert!(big_eval.total_slots > armd::kinematics::MAX_STACK_WORKSPACE_SLOTS);
    let (mut clr_big, mut wc_big) = (vec![0.0; big_eval.total_slots], Vec::new());
    let info_big = big_eval.deepest_workspace_outside_rt(&incident, &mut clr_big, &mut wc_big).unwrap().expect(">256 box_max_x");
    assert_eq!((info_big.edge.as_str(), info_big.recovery_dir), ("box_max_x", armd::chain::WorkspaceRecoveryDir::MoveBack));
    assert!(fmt(&info_big).contains("front edge (box_max_x)") && fmt(&info_big).contains("move back"));

    // Retained inside pose + invalid feedback must fail closed on user exit BEFORE tick, while safety tick exits FEEDBACK_STALE.
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().unwrap();
    rt.block_on(async {
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.measured_positions = INSIDE_RAISED_POSE.to_vec();
            inner.commanded_positions = INSIDE_RAISED_POSE.to_vec();
            inner.target_positions = INSIDE_RAISED_POSE.to_vec();
        }
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
        let enter_res = gravity_comp_command_with_auth(&sup, capture_config_admission(&sup, 0, 0, None), None, OperatorRequirement::NotRequired, ClientId(0), true, None, None).await;
        assert!(enter_res.is_ok(), "{enter_res:?}");
        { sup.inner().write().await.feedback_numeric_valid = false; }
        let exit_res = gravity_comp_command_with_auth(&sup, capture_config_admission(&sup, 0, 0, None), None, OperatorRequirement::NotRequired, ClientId(0), false, None, None).await;
        match exit_res {
            Err(armd::supervisor::ArmError::Detailed { status, code, details, .. }) => {
                assert_eq!((status, code.as_str(), details["workspace_unverified"].as_bool()), (409, "GC_EXIT_OUTSIDE_WORKSPACE", Some(true)));
            }
            other => panic!("expected 409 GC_EXIT_OUTSIDE_WORKSPACE (workspace_unverified=true), got {other:?}"),
        }
        let obs_after = sup.tick(0.02).await;
        assert_eq!(obs_after.gravity_comp.last_exit.unwrap().code.as_str(), "FEEDBACK_STALE");
    });
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_gc_exit_outside_workspace_obs_and_safety_exits() {
    // J2 = -1.95 stays inside the 0.05 rad joint_limit_margin (-2.0944 + 0.05 = -2.0444)
    // while extending past the B601-DM workspace boundary.
    const OUTSIDE_POSE: [f32; 7] = [0.0, -1.95, -1.855, -0.297, -0.053, 0.123, -0.14];

    let set_pose = |bus: &FakeBus, q: [f32; 7]| {
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() { m.q = q[i]; m.v = 0.0; }
            s.push_all_feedback();
        });
    };
    let wait_gc_active = |sup: Arc<ArmSupervisor>| async move {
        let dl = Instant::now() + Duration::from_secs(3);
        loop {
            let o = sup.get_observation().await;
            if o.control_mode == ControlMode::GravityComp && o.gravity_comp.phase.as_deref() == Some("active") { return o; }
            assert!(Instant::now() < dl, "gc active timeout: {:?}", o.gravity_comp);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
    };
    let wait_position = |sup: Arc<ArmSupervisor>| async move {
        let dl = Instant::now() + Duration::from_secs(3);
        loop {
            let o = sup.get_observation().await;
            if o.control_mode == ControlMode::Position && o.gravity_comp.phase.is_none() { return o; }
            assert!(Instant::now() < dl, "position handback timeout: {:?}", o.gravity_comp);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
    };

    let mut parity = Vec::new();
    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        let rig = LiveRig::start(owner, ArmConfig::rebot_dm(), INSIDE_RAISED_POSE, OperatorAuth::disabled(), None, true).await;
        let mut ws = ws_connect(&rig.ws_url).await;
        let granted = ws_send_wait_types(&mut ws, json!({"type": "acquire_lease", "client_id": "gc-ws-gate", "seq": 1}), &["lease_granted"]).await;
        let mut gen = granted["generation"].as_u64().unwrap();
        let mut req_id = 1u64;

        // 1. Enter inside -> obs reports workspace_outside=false.
        let epoch = rig.sup.get_observation().await.epoch_id;
        let ack = ws_rpc(&mut ws, req_id, gen, epoch, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
        req_id += 1;
        assert_eq!(ack["type"], "command_ack", "{owner:?}: {ack}");
        let obs_in = wait_gc_active(Arc::clone(&rig.sup)).await;
        assert!(!obs_in.gravity_comp.workspace_outside);
        assert_eq!((obs_in.gravity_comp.workspace_edge, obs_in.gravity_comp.workspace_depth_m), (None, None));

        // 2. Drag outside -> obs reports outside + edge + depth; user exit refused with GC_EXIT_OUTSIDE_WORKSPACE.
        set_pose(&rig.bus, OUTSIDE_POSE);
        let dl = Instant::now() + Duration::from_secs(2);
        let obs_out = loop {
            let o = rig.sup.get_observation().await;
            if o.gravity_comp.workspace_outside { break o; }
            assert!(Instant::now() < dl, "{owner:?}: obs never reported workspace_outside");
            tokio::time::sleep(Duration::from_millis(15)).await;
        };
        let edge = obs_out.gravity_comp.workspace_edge.expect("edge").as_str().to_string();
        assert!(obs_out.gravity_comp.workspace_depth_m.expect("depth") > 0.01);

        let rej = ws_rpc(&mut ws, req_id, gen, obs_out.epoch_id, "/api/v1/mode/gravity_comp", json!({"enable": false})).await;
        req_id += 1;
        assert_eq!((rej["type"].as_str(), rej["status"].as_u64(), rej["code"].as_str()), (Some("command_reject"), Some(409), Some("GC_EXIT_OUTSIDE_WORKSPACE")), "{owner:?}: {rej}");
        assert_eq!(rej["workspace_edge"].as_str(), Some(edge.as_str()), "{owner:?}: {rej}");
        assert_eq!(rej["workspace_unverified"].as_bool(), Some(false), "{owner:?}: {rej}");
        assert!(obs_out.gravity_comp.workspace_recovery_dir.is_some() && rej["workspace_recovery_dir"].is_string());
        let msg = rej["message"].as_str().unwrap_or("");
        assert!(msg.contains(&edge) && (msg.contains("cm") || msg.contains("mm")), "{owner:?}: {msg}");
        assert_eq!(rig.sup.get_observation().await.control_mode, ControlMode::GravityComp);
        parity.push((edge, rej["code"].as_str().unwrap().to_string()));

        // 3. Drag back inside -> obs clears, user exit succeeds cleanly.
        set_pose(&rig.bus, INSIDE_RAISED_POSE);
        let dl = Instant::now() + Duration::from_secs(2);
        while rig.sup.get_observation().await.gravity_comp.workspace_outside {
            assert!(Instant::now() < dl, "{owner:?}: workspace_outside did not clear");
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
        let obs_back = rig.sup.get_observation().await;
        assert_eq!((obs_back.gravity_comp.workspace_edge, obs_back.gravity_comp.workspace_depth_m), (None, None));
        let ack = ws_rpc(&mut ws, req_id, gen, obs_back.epoch_id, "/api/v1/mode/gravity_comp", json!({"enable": false})).await;
        req_id += 1;
        assert_eq!(ack["type"], "command_ack", "{owner:?}: {ack}");
        let obs_pos = wait_position(Arc::clone(&rig.sup)).await;
        assert_eq!(obs_pos.gravity_comp.last_exit.as_ref().map(|e| e.code.as_str()), Some("REQUESTED"));

        // 4–7. Safety exits while outside workspace: Stop, E-stop, Lease loss, Hardware fault.
        for kind in ["STOPPED", "ESTOP", "LEASE_LOST", "FAULT"] {
            set_pose(&rig.bus, INSIDE_RAISED_POSE);
            tokio::time::sleep(Duration::from_millis(40)).await;
            let ep = rig.sup.get_observation().await.epoch_id;
            let ack = ws_rpc(&mut ws, req_id, gen, ep, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
            req_id += 1;
            assert_eq!(ack["type"], "command_ack", "{owner:?} {kind}: {ack}");
            wait_gc_active(Arc::clone(&rig.sup)).await;
            set_pose(&rig.bus, OUTSIDE_POSE);
            tokio::time::sleep(Duration::from_millis(60)).await;
            assert!(rig.sup.get_observation().await.gravity_comp.workspace_outside, "{owner:?} {kind}");
            match kind {
                "STOPPED" => {
                    let ack = ws_rpc(&mut ws, req_id, gen, rig.sup.get_observation().await.epoch_id, "/api/v1/motion/stop", json!({})).await;
                    req_id += 1;
                    assert_eq!(ack["type"], "command_ack", "{owner:?}: {ack}");
                    assert_eq!(wait_position(Arc::clone(&rig.sup)).await.gravity_comp.last_exit.unwrap().code.as_str(), "STOPPED");
                }
                "ESTOP" => {
                    ws_send_wait_types(&mut ws, json!({"type": "estop"}), &["epoch_sync"]).await;
                    let clr = ws_rpc(&mut ws, req_id, gen, rig.sup.get_observation().await.epoch_id, "/api/v1/safety/clear_fault", json!({})).await;
                    req_id += 1;
                    assert_eq!(clr["type"], "command_ack", "{owner:?}: {clr}");
                    let obs_es = wait_position(Arc::clone(&rig.sup)).await;
                    assert_eq!(obs_es.gravity_comp.last_exit.unwrap().code.as_str(), "ESTOP");
                    let rearm = ws_rpc(&mut ws, req_id, gen, obs_es.epoch_id, "/api/v1/torque", json!({"enable": true})).await;
                    req_id += 1;
                    assert_eq!(rearm["type"], "command_ack", "{owner:?}: {rearm}");
                }
                "LEASE_LOST" => {
                    ws_send_wait_types(&mut ws, json!({"type": "release_lease", "generation": gen, "seq": 99}), &["lease_released"]).await;
                    assert_eq!(wait_position(Arc::clone(&rig.sup)).await.gravity_comp.last_exit.unwrap().code.as_str(), "LEASE_LOST");
                    let g2 = ws_send_wait_types(&mut ws, json!({"type": "acquire_lease", "client_id": "gc-ws-gate-2", "seq": 100}), &["lease_granted"]).await;
                    gen = g2["generation"].as_u64().unwrap();
                }
                _ => {
                    rig.bus.with(|s| { s.motors[0].state_override = Some(0x8); s.push_all_feedback(); });
                    let dl = Instant::now() + Duration::from_secs(2);
                    loop {
                        let o = rig.sup.get_observation().await;
                        if o.gravity_comp.last_exit.as_ref().is_some_and(|e| e.code.as_str() == "FAULT") { break; }
                        assert!(Instant::now() < dl, "{owner:?}: fault exit stalled: {:?}", o.gravity_comp);
                        tokio::time::sleep(Duration::from_millis(15)).await;
                    }
                    rig.bus.with(|s| { s.motors[0].state_override = None; });
                }
            }
        }
        rig.assert_rt_clean(&format!("gc outside workspace + safety exits {owner:?}"));
        rig.shutdown_emergency().await;
    }
    assert_eq!(parity[0], parity[1], "Legacy vs Executor parity mismatch");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_gc_outside_watchdog_handback_and_shutdown() {
    const OUTSIDE_POSE: [f32; 7] = [0.0, -1.95, -1.855, -0.297, -0.053, 0.123, -0.14];
    let set_pose = |bus: &FakeBus, q: [f32; 7]| {
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() { m.q = q[i]; m.v = 0.0; }
            s.push_all_feedback();
        });
    };
    let wait_gc_active = |sup: Arc<ArmSupervisor>| async move {
        let dl = Instant::now() + Duration::from_secs(3);
        loop {
            let o = sup.get_observation().await;
            if o.control_mode == ControlMode::GravityComp && o.gravity_comp.phase.as_deref() == Some("active") { return o; }
            assert!(Instant::now() < dl, "gc active timeout: {:?}", o.gravity_comp);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
    };
    let wait_position = |sup: Arc<ArmSupervisor>| async move {
        let dl = Instant::now() + Duration::from_secs(3);
        loop {
            let o = sup.get_observation().await;
            if o.control_mode == ControlMode::Position && o.gravity_comp.phase.is_none() { return o; }
            assert!(Instant::now() < dl, "position handback timeout: {:?}", o.gravity_comp);
            tokio::time::sleep(Duration::from_millis(15)).await;
        }
    };

    for owner in [OwnerKind::Legacy, OwnerKind::Executor] {
        // 8. Safety exit: Watchdog timeout while outside.
        let mut wd_cfg = ArmConfig::rebot_dm();
        wd_cfg.lease_timeout_ms = 500;
        let rig_wd = LiveRig::start(owner, wd_cfg, INSIDE_RAISED_POSE, OperatorAuth::disabled(), None, true).await;
        let mut ws_wd = ws_connect(&rig_wd.ws_url).await;
        let g = ws_send_wait_types(&mut ws_wd, json!({"type": "acquire_lease", "client_id": "gc-wd", "seq": 1}), &["lease_granted"]).await;
        let g_gen = g["generation"].as_u64().unwrap();
        let ack = ws_rpc(&mut ws_wd, 1, g_gen, rig_wd.sup.get_observation().await.epoch_id, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "{owner:?}: {ack}");
        let dl = Instant::now() + Duration::from_secs(2);
        while rig_wd.sup.get_observation().await.gravity_comp.phase.as_deref() != Some("active") {
            assert!(Instant::now() < dl);
            let _ = ws_wd.send(Message::Text(json!({"type": "heartbeat", "generation": g_gen}).to_string().into())).await;
            tokio::time::sleep(Duration::from_millis(30)).await;
        }
        set_pose(&rig_wd.bus, OUTSIDE_POSE);
        let obs_wd = wait_position(Arc::clone(&rig_wd.sup)).await;
        assert_eq!(obs_wd.gravity_comp.last_exit.as_ref().map(|e| e.code.as_str()), Some("WATCHDOG"));
        rig_wd.assert_rt_clean(&format!("gc watchdog exit outside {owner:?}"));
        rig_wd.shutdown_emergency().await;

        // 9. Entry while already outside -> obs immediately outside & exit refused; active-outside Executor handback and separate active-outside shutdown both complete cleanly.
        {
            let mut rig_hb = LiveRig::start(owner, ArmConfig::rebot_dm(), OUTSIDE_POSE, OperatorAuth::disabled(), None, true).await;
            let mut ws_hb = ws_connect(&rig_hb.ws_url).await;
            let gh = ws_send_wait_types(&mut ws_hb, json!({"type": "acquire_lease", "client_id": "gc-hb", "seq": 1}), &["lease_granted"]).await;
            let gh_gen = gh["generation"].as_u64().unwrap();
            let ack = ws_rpc(&mut ws_hb, 1, gh_gen, rig_hb.sup.get_observation().await.epoch_id, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
            assert_eq!(ack["type"], "command_ack", "{owner:?}: {ack}");
            let obs_entry_out = wait_gc_active(Arc::clone(&rig_hb.sup)).await;
            assert!(obs_entry_out.gravity_comp.workspace_outside, "{owner:?}: entry while outside must set workspace_outside");
            let rej_entry = ws_rpc(&mut ws_hb, 2, gh_gen, obs_entry_out.epoch_id, "/api/v1/mode/gravity_comp", json!({"enable": false})).await;
            assert_eq!(rej_entry["code"], "GC_EXIT_OUTSIDE_WORKSPACE", "{owner:?}: {rej_entry}");
            if owner == OwnerKind::Executor {
                let (stop_leg, jh_leg) = rig_hb.sup.handback_to_legacy_with_live_loop(Duration::from_secs(2), PERIOD_50HZ).await.expect("handback outside workspace must not be blocked");
                rig_hb.assert_rt_clean("gc handback outside workspace");
                rig_hb.exec = None;
                rig_hb.sup.legacy_safe_hold_control().request_process_exit_disable(Instant::now() + Duration::from_secs(2));
                stop_leg.store(true, Ordering::Release);
                let _ = tokio::task::spawn_blocking(move || jh_leg.join()).await;
                rig_hb.shutdown_emergency().await;
            } else {
                let bus_hb = rig_hb.bus.clone();
                rig_hb.shutdown_emergency().await;
                bus_hb.with(|s| assert!(s.motors.iter().all(|m| !m.enabled), "all motors must be disabled after Legacy shutdown"));
            }
        }
        if owner == OwnerKind::Executor {
            // Separate active-outside Executor shutdown (NOT after handback): asserts Confirmed + all motors disabled.
            let mut rig_sd = LiveRig::start(OwnerKind::Executor, ArmConfig::rebot_dm(), OUTSIDE_POSE, OperatorAuth::disabled(), None, true).await;
            let mut ws_sd = ws_connect(&rig_sd.ws_url).await;
            let gs = ws_send_wait_types(&mut ws_sd, json!({"type": "acquire_lease", "client_id": "gc-sd", "seq": 1}), &["lease_granted"]).await;
            let ack_sd = ws_rpc(&mut ws_sd, 1, gs["generation"].as_u64().unwrap(), rig_sd.sup.get_observation().await.epoch_id, "/api/v1/mode/gravity_comp", json!({"enable": true})).await;
            assert_eq!(ack_sd["type"], "command_ack", "{ack_sd}");
            assert!(wait_gc_active(Arc::clone(&rig_sd.sup)).await.gravity_comp.workspace_outside);
            rig_sd.server_jh.abort();
            let exec_sd = rig_sd.exec.take().unwrap();
            let outcome = tokio::task::spawn_blocking(move || exec_sd.emergency_disable_and_join()).await.unwrap();
            assert_eq!(outcome, armd::supervisor::PanicDisableOutcome::Confirmed, "Executor shutdown while outside must confirm disable");
            rig_sd.bus.with(|s| assert!(s.motors.iter().all(|m| !m.enabled), "all motors must be disabled after Executor shutdown"));
        }
    }
}
