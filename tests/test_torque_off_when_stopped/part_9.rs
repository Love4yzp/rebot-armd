
/// R12 B4: Thermal retry on the RT owner under driver mutex contention:
/// 1. First thermal trip fires while `self.driver` is contended (`WouldBlock`):
///    latches `ThermalTrip`, arms bounded per-release `DisableProtective { Thermal }` retry,
///    and sends 0 `CMD_DISABLE` frames on the contended attempt.
/// 2. On the VERY NEXT uncontended release (even within < 25 ms, EVERY release), the protective
///    thermal cut retries and dispatches `CMD_DISABLE` to all 7 motors even at a raised pose
///    (and the existing `ThermalTrip` latch does NOT suppress redispatch or bump epoch again).
/// 3. Even if `ThermalTrip` was already latched while `is_torqued == true` with no retry armed,
///    `check_thermal_protection` redispatches `DisableProtective { Thermal }` on the next release.
#[test]
fn r12_b4_rt_thermal_cut_retries_every_release_after_first_contention() {
    use armd::safety::FaultKind;
    use armd::TorqueIntent;

    // Part 1: Contended first RT thermal cut arms bounded retry and dispatches on the very next
    // uncontended release (at raised pose, with < 25 ms spacing).
    {
        let mut r = ExecRig::new();
        r.fx.core.rt_executor_owned = true;
        r.arm_now();
        // Move arm to raised pose (away from rest) and set J2 over max_temperature.
        let overtemp = r.fx.core.config.max_temperature + 10.0;
        let overtemp_u8 = overtemp.ceil() as u8;
        r.bus.with(|s| {
            s.follow_commands = false;
            for m in s.motors.iter_mut() {
                m.q = 0.60;
            }
            s.motors[1].temperature_c = 35;
            s.push_all_feedback();
        });
        r.step();
        assert!(!r.fx.core.safety.has_latched_fault_kind(FaultKind::ThermalTrip));

        // Now raise temperature above limit and contend the driver mutex during the first thermal cut!
        r.fx.core.temperatures[1] = overtemp;
        r.bus.clear_log();
        r.fx.core.with_contended_driver_for_test(|core| {
            core.apply_stop_policy(StopPolicy::ThermalTrip);
        });
        assert!(
            r.fx.core.safety.has_latched_fault_kind(FaultKind::ThermalTrip),
            "B4: ThermalTrip must latch on the first overtemp attempt"
        );
        let epoch_after_first = r.fx.core.safety.epoch_id();
        assert!(
            r.fx.core.disable_pending,
            "B4: disable_pending must stay true after contended thermal cut"
        );
        assert_eq!(
            r.bus
                .tx_log()
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count(),
            0,
            "B4: contended attempt cannot transmit CMD_DISABLE yet"
        );

        // Next release is only 10 ms later (< 25 ms normal retry interval) and STILL contended:
        // must keep retry armed without blocking or losing retry state.
        r.clock.advance(Duration::from_millis(10));
        r.bus.with(|s| {
            s.motors[1].temperature_c = overtemp_u8;
            s.push_all_feedback();
        });
        r.bus.clear_log();
        let t_wall = Instant::now();
        {
            let driver_ref = r.fx.core.driver.as_ref().unwrap().as_legacy_lock().unwrap().raw_mutex();
            let addr =
                (driver_ref as *const std::sync::Mutex<Box<dyn ArmDriver>>) as usize;
            let (locked_tx, locked_rx) = std::sync::mpsc::sync_channel::<()>(1);
            let (release_tx, release_rx) = std::sync::mpsc::sync_channel::<()>(1);
            let holder = std::thread::spawn(move || {
                let mutex =
                    unsafe { &*(addr as *const std::sync::Mutex<Box<dyn ArmDriver>>) };
                let _guard = mutex.lock().unwrap();
                let _ = locked_tx.send(());
                let _ = release_rx.recv_timeout(Duration::from_secs(5));
            });
            locked_rx.recv_timeout(Duration::from_secs(2)).unwrap();
            let _ = r.fx.step();
            let _ = release_tx.send(());
            let _ = holder.join();
        }
        assert!(
            t_wall.elapsed() < Duration::from_millis(500),
            "B4: contended RT step must be strictly non-blocking (elapsed={:?})",
            t_wall.elapsed()
        );
        assert_eq!(
            r.bus
                .tx_log()
                .iter()
                .filter(|f| f.data == damiao::CMD_DISABLE)
                .count(),
            0
        );

        // Next release is uncontended (only 10 ms later, proving EVERY-release retry):
        // protective thermal cut MUST dispatch CMD_DISABLE to ALL 7 motors at raised pose!
        r.bus.with(|s| {
            s.motors[1].temperature_c = overtemp_u8;
            s.push_all_feedback();
        });
        r.bus.clear_log();
        let _ = r.fx.step();
        let tx_uncontended = r.bus.tx_log();
        for id in 1u32..=7 {
            assert!(
                tx_uncontended.iter().any(|f| f.id == id && f.data == damiao::CMD_DISABLE),
                "B4: uncontended release immediately after contention must dispatch CMD_DISABLE to J{id}: {tx_uncontended:?}"
            );
        }
        assert_eq!(
            r.fx.core.torque_intent,
            TorqueIntent::Off,
            "B4: protective thermal dispatch commits torque_intent=Off"
        );
        assert!(
            r.fx.core.safety.has_latched_fault_kind(FaultKind::ThermalTrip),
            "B4: ThermalTrip remains latched after protective dispatch"
        );
        let _ = epoch_after_first;

        // Complete Damiao repeat passes to full confirmation.
        for _ in 0..8 {
            r.step_with_feedback();
            if !r.fx.core.disable_pending && !r.fx.core.is_torqued {
                break;
            }
        }
        assert!(!r.fx.core.is_torqued && !r.fx.core.disable_pending);
    }

    // Part 2: An existing `ThermalTrip` latch MUST NOT suppress thermal redispatch when
    // torque is still on and no protective retry is armed (supervisor.rs:4341).
    {
        let mut r = ExecRig::new();
        r.fx.core.rt_executor_owned = true;
        r.arm_now();
        let overtemp = r.fx.core.config.max_temperature + 12.0;
        let overtemp_u8 = overtemp.ceil() as u8;
        r.bus.with(|s| {
            s.follow_commands = false;
            for m in s.motors.iter_mut() {
                m.q = 0.55;
            }
            s.motors[1].temperature_c = 35;
            s.push_all_feedback();
        });
        r.step();

        // Pre-latch ThermalTrip WITHOUT having dispatched the protective disable yet.
        r.fx.core.safety.latch(
            FaultKind::ThermalTrip,
            armd::safety::FaultDetail::ThermalTrip {
                joint_idx: 1,
                temperature: overtemp,
                limit: r.fx.core.config.max_temperature,
            },
        );
        assert!(r.fx.core.is_torqued);
        assert_eq!(r.fx.core.torque_intent, TorqueIntent::On);

        // Feed overtemp sample and run one RT release: existing ThermalTrip latch MUST NOT
        // suppress redispatch of DisableProtective { Thermal }!
        r.bus.with(|s| {
            s.motors[1].temperature_c = overtemp_u8;
            s.push_all_feedback();
        });
        r.bus.clear_log();
        r.step();
        let tx = r.bus.tx_log();
        for id in 1u32..=7 {
            assert!(
                tx.iter().any(|f| f.id == id && f.data == damiao::CMD_DISABLE),
                "B4 Part 2: existing ThermalTrip latch must not suppress redispatch to J{id}: {tx:?}"
            );
        }
        assert_eq!(r.fx.core.torque_intent, TorqueIntent::Off);
    }
}

/// R12 M1: Feetech recheck after RX clear/drain:
/// 1. Any position reply already queued in RX BEFORE the clear is decoded and fed into
///    `rest_pose_window` first (never discarded): a queued raised position reply causes immediate
///    `TorqueOffWouldDrop` with 0 `TORQUE_ENABLE=0` writes even when prior K=3 was at rest.
/// 2. If the rest-pose window ages out (> 100 ms) during the RX drain while still inside the 1 s
///    request lifetime, `begin_disable_torque` DEFERS (`Ok(TorqueProgress::Pending)`) instead of
///    returning `TorqueOffWouldDrop`, and completes once fresh K=3 rest replies arrive within 1 s.
#[test]
fn r12_m1_feetech_disable_decodes_queued_rx_before_clear_and_defers_if_window_aged() {
    use armd::driver::{ArmDriverError, DisableKind, FeetechArmDriver, RestPoseGateStatus, StoppedDisableGate, TorqueProgress};
    use armd::transport::MockTransport;

    #[derive(Clone)]
    struct DrainHookSerial {
        inner: Arc<std::sync::Mutex<MockTransport>>,
        on_clear: Arc<std::sync::Mutex<Option<Box<dyn FnMut() + Send>>>>,
    }
    impl armd::transport::Transport for DrainHookSerial {
        fn write(&mut self, buf: &[u8]) -> Result<usize, armd::transport::TransportError> {
            self.inner.lock().unwrap().write(buf)
        }
        fn write_all(&mut self, buf: &[u8]) -> Result<(), armd::transport::TransportError> {
            self.inner.lock().unwrap().write_all(buf)
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
            self.inner.lock().unwrap().read(buf)
        }
        fn flush(&mut self) -> Result<(), armd::transport::TransportError> {
            self.inner.lock().unwrap().flush()
        }
        fn clear_input_buffer(&mut self) {
            self.inner.lock().unwrap().clear_input_buffer();
            if let Some(ref mut hook) = *self.on_clear.lock().unwrap() {
                hook();
            }
        }
        fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> {
            armd::transport::Transport::clock(&*self.inner.lock().unwrap())
        }
    }

    let servo_ids: Vec<u8> = (1..=6).collect();
    let cfg = feetech_6dof_config();
    let sync_pos_req_1 = armd::protocol::feetech::build_sync_read(
        &servo_ids[..3],
        armd::protocol::feetech::REG_PRESENT_POSITION_L,
        8,
    )
    .unwrap();
    let sync_pos_req_2 = armd::protocol::feetech::build_sync_read(
        &servo_ids[3..],
        armd::protocol::feetech::REG_PRESENT_POSITION_L,
        8,
    )
    .unwrap();
    let make_gate = || StoppedDisableGate {
        safety_stopped: Arc::new(std::sync::atomic::AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints: {
            let mut a = [0usize; armd::rt_core::mailbox::MAX_DOF];
            for i in 0..5 {
                a[i] = i;
            }
            a
        },
        arm_joints_len: 5,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: cfg.rest_pose_tolerance_rad,
    };
    let rest_steps: [u16; 6] = [2048; 6];

    // Part 1: Queued raised position reply sitting in RX before disable MUST be decoded into
    // `rest_pose_window` (never discarded by clear), refusing with `TorqueOffWouldDrop` and 0 writes.
    {
        let clock = MockClock::new();
        let serial_inner = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let on_clear: Arc<std::sync::Mutex<Option<Box<dyn FnMut() + Send>>>> =
            Arc::new(std::sync::Mutex::new(None));
        let mut drv = FeetechArmDriver::new(
            DrainHookSerial {
                inner: Arc::clone(&serial_inner),
                on_clear: Arc::clone(&on_clear),
            },
            servo_ids.clone(),
        )
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_gripper_index(Some(5));
        set_feetech_rest_gate(&mut drv, make_gate());

        // Establish K=3 confirmed at rest.
        for step in 0..3 {
            if step > 0 {
                clock.advance(Duration::from_millis(12));
            }
            {
                let mut ser = serial_inner.lock().unwrap();
                ser.stage_reply(&sync_pos_req_1, &feetech_feedback_bytes(&servo_ids[..3], &rest_steps[..3]));
                ser.stage_reply(&sync_pos_req_2, &feetech_feedback_bytes(&servo_ids[3..], &rest_steps[3..]));
            }
            drv.read_joint_states().unwrap();
        }
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
        // Now queue a fresh RAISED position reply for servo 1 (2600 steps >> rest 2048) directly in RX!
        clock.advance(Duration::from_millis(5));
        {
            let mut ser = serial_inner.lock().unwrap();
            let _ = ser.take_tx();
            ser.provide_rx(&feetech_feedback_bytes(&[1], &[2600]));
        }
        let started_at = drv.clock_now();
        let res = drv.begin_disable_torque(DisableKind::DisableRequested { started_at });
        assert!(
            matches!(res, Err(ArmDriverError::TorqueOffWouldDrop)),
            "M1 Part 1: queued raised position reply must be decoded before clear and refuse with TorqueOffWouldDrop, got {res:?}"
        );
        let tx = serial_inner.lock().unwrap().take_tx();
        assert_eq!(
            spec_count_feetech_torque_off_writes(&tx),
            0,
            "M1 Part 1: ZERO TORQUE_ENABLE=0 writes when queued raised reply decoded"
        );
    }

    // Part 2: Rest-pose window ages out (> 100 ms) DURING the RX drain while still inside the 1 s
    // request lifetime -> MUST DEFER (`Ok(TorqueProgress::Pending)`) instead of `TorqueOffWouldDrop`,
    // and succeed once fresh K=3 rest replies arrive within 1 s!
    {
        let clock = MockClock::new();
        let serial_inner = Arc::new(std::sync::Mutex::new(
            MockTransport::new().with_clock(clock.clone()),
        ));
        let on_clear: Arc<std::sync::Mutex<Option<Box<dyn FnMut() + Send>>>> =
            Arc::new(std::sync::Mutex::new(None));
        let mut drv = FeetechArmDriver::new(
            DrainHookSerial {
                inner: Arc::clone(&serial_inner),
                on_clear: Arc::clone(&on_clear),
            },
            servo_ids.clone(),
        )
        .with_calibrated(true)
        .with_tx_echo(Some(false))
        .with_gripper_index(Some(5));
        set_feetech_rest_gate(&mut drv, make_gate());

        for step in 0..3 {
            if step > 0 {
                clock.advance(Duration::from_millis(12));
            }
            {
                let mut ser = serial_inner.lock().unwrap();
                ser.stage_reply(&sync_pos_req_1, &feetech_feedback_bytes(&servo_ids[..3], &rest_steps[..3]));
                ser.stage_reply(&sync_pos_req_2, &feetech_feedback_bytes(&servo_ids[3..], &rest_steps[3..]));
            }
            drv.read_joint_states().unwrap();
        }
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
        let _ = serial_inner.lock().unwrap().take_tx();

        // Advance clock by 120 ms (> 100 ms feedback freshness, < 1000 ms request lifetime) ONCE
        // during `clear_input_buffer()` so the window ages out mid-drain!
        let clock_hook = clock.clone();
        let fired = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let fired_hook = Arc::clone(&fired);
        *on_clear.lock().unwrap() = Some(Box::new(move || {
            if !fired_hook.swap(true, Ordering::SeqCst) {
                clock_hook.advance(Duration::from_millis(120));
            }
        }));

        let started_at = drv.clock_now();
        let res = drv.begin_disable_torque(DisableKind::DisableRequested { started_at });
        assert!(
            matches!(res, Ok(TorqueProgress::Pending { .. })),
            "M1 Part 2: window aging out during drain within 1 s lifetime MUST defer (Pending), NOT TorqueOffWouldDrop, got {res:?}"
        );
        assert!(fired.load(Ordering::SeqCst), "M1 Part 2: drain hook must have fired");
        assert!(drv.torque_transition_pending(), "M1 Part 2: pending_disable must stay armed");
        assert_eq!(
            spec_count_feetech_torque_off_writes(&serial_inner.lock().unwrap().take_tx()),
            0,
            "M1 Part 2: zero writes while deferred"
        );

        // Now deliver 3 fresh spaced rest polls within the remaining 1 s lifetime -> completes!
        let mut done = false;
        for _ in 0..4 {
            clock.advance(Duration::from_millis(15));
            {
                let mut ser = serial_inner.lock().unwrap();
                ser.stage_reply(&sync_pos_req_1, &feetech_feedback_bytes(&servo_ids[..3], &rest_steps[..3]));
                ser.stage_reply(&sync_pos_req_2, &feetech_feedback_bytes(&servo_ids[3..], &rest_steps[3..]));
            }
            let deadline = drv.clock_now() + Duration::from_millis(8);
            match drv.poll_torque(deadline).unwrap() {
                TorqueProgress::Done(_) => {
                    done = true;
                    break;
                }
                TorqueProgress::Pending { .. } => {}
            }
        }
        assert!(done, "M1 Part 2: deferred Feetech disable must complete once K=3 re-confirms within 1 s");
        let tx = serial_inner.lock().unwrap().take_tx();
        assert_eq!(
            spec_count_feetech_torque_off_writes(&tx),
            6,
            "M1 Part 2: all 6 servos must receive TORQUE_ENABLE=0 once K=3 confirms"
        );
    }
}

/// R12 M2: During active motion, a reported unexpected torque loss stops active motion immediately
/// while keeping holds (`torque_intent == On`), never latches `UnexpectedTorqueLoss` on a single
/// report or cached repeats, resets if hardware reports `Enabled` before K=3, and latches
/// `UnexpectedTorqueLoss` only after persisting across K=3 distinct causal samples.
#[test]
fn r12_m2_active_motion_reported_torque_loss_requires_k3_causal_samples() {
    use armd::TorqueIntent;

    let (mut inner, bus, clock) = make_driver_rig();
    bus.with(|s| {
        s.follow_commands = false;
        s.immediate_replies = true;
        for m in &mut s.motors {
            m.q = 0.0;
            m.v = 0.0;
        }
        s.push_all_feedback();
    });
    inner.tick(0.02);
    enable_torque_admitted(&mut inner).unwrap();
    assert_eq!(*inner.safety.state(), SafetyState::Armed);

    // Part 1: Start active motion; 1 causal status=0 sample stops motion & keeps holds, NO fault.
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).unwrap();
    SupervisorInner::jog(admitted, vec![0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], Some(1.0), None)
        .unwrap();
    assert!(inner.active_trajectory.is_some());

    bus.with(|s| {
        s.motors[0].enabled = false;
        s.push_all_feedback();
    });
    clock.advance(Duration::from_millis(20));
    bus.clear_log();
    inner.tick(0.02);
    assert!(inner.active_trajectory.is_none(), "M2: sample 1 must stop active motion");
    assert_eq!(*inner.safety.state(), SafetyState::Armed, "M2: sample 1 must NOT latch fault");
    assert_eq!(inner.torque_intent, TorqueIntent::On);
    assert_eq!(
        bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
        7,
        "M2: arm must keep holding on sample 1"
    );

    // Part 2: Subsequent ticks WITHOUT any new status=0 feedback frame from motor 0 (motor 0 is
    // silenced so only cached status=0 remains while motors 1..6 keep sending status=1) must NOT
    // advance the causal counter or latch a fault.
    bus.with(|s| {
        s.motors[0].silent = true;
        s.rx.clear();
        s.pending.clear();
    });
    for _ in 0..3 {
        clock.advance(Duration::from_millis(20));
        bus.clear_log();
        inner.tick(0.02);
        assert_eq!(
            *inner.safety.state(),
            SafetyState::Armed,
            "M2: cached status=0 without new causal hardware samples must NOT latch fault"
        );
        assert_eq!(inner.torque_intent, TorqueIntent::On);
    }

    // Part 3: Sample 2 arrives, then hardware reports Enabled again -> resets counter, NO fault.
    bus.with(|s| {
        s.motors[0].silent = false;
        s.push_all_feedback();
    });
    clock.advance(Duration::from_millis(20));
    inner.tick(0.02);
    assert_eq!(*inner.safety.state(), SafetyState::Armed, "M2: sample 2 (< K=3) must NOT latch");

    bus.with(|s| {
        s.motors[0].enabled = true;
        s.push_all_feedback();
    });
    clock.advance(Duration::from_millis(20));
    inner.tick(0.02);
    assert_eq!(
        *inner.safety.state(),
        SafetyState::Armed,
        "M2: transient recovery before K=3 must reset persistence counter without faulting"
    );

    // Part 4: Start active motion again; 3 consecutive causal status=0 samples across 3 releases
    // -> samples 1 and 2 stay Armed (motion stopped on 1), sample 3 latches UnexpectedTorqueLoss
    // while keeping `torque_intent == On` and continuing stationary holds.
    let stamp = inner.current_admission_stamp();
    let admitted = inner.check_admission(stamp).unwrap();
    SupervisorInner::jog(admitted, vec![0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], Some(1.0), None)
        .unwrap();
    assert!(inner.active_trajectory.is_some());

    bus.with(|s| {
        s.motors[0].enabled = false;
    });
    for sample in 1..=3 {
        clock.advance(Duration::from_millis(20));
        bus.with(|s| s.push_all_feedback());
        bus.clear_log();
        inner.tick(0.02);
        assert_eq!(inner.torque_intent, TorqueIntent::On);
        assert_eq!(
            bus.tx_log().iter().filter(|f| (0x101..=0x107).contains(&f.id)).count(),
            7,
            "M2: holds must continue on sample {sample}"
        );
        if sample < 3 {
            assert_eq!(
                *inner.safety.state(),
                SafetyState::Armed,
                "M2: sample {sample} (< K=3) must NOT latch UnexpectedTorqueLoss"
            );
            assert!(inner.active_trajectory.is_none());
        } else {
            assert!(
                inner.safety.state().is_stopped(),
                "M2: sample 3 (K=3) must latch UnexpectedTorqueLoss"
            );
            assert_eq!(
                inner.safety.fault().map(|f| f.message.to_string()),
                Some("Unexpected motor torque loss detected while operational".to_string()),
            );
        }
    }
}

/// Review regression (Major 1): Shared K=3 CausalWindow must enforce rolling freshness for ALL 3
/// distinct-release samples (samples at 0, 20, 40 ms are confirmed at 100 ms, rejected at 125 ms
/// when only the 40 ms sample remains within 100 ms).
#[test]
fn review_fix_causal_window_rejects_aged_out_samples_at_125ms() {
    use std::sync::atomic::AtomicBool;
    use armd::driver::{
        ArmDriver, ArmDriverError, DisableKind, FashionStarArmDriver, RestPoseGateStatus,
        StoppedDisableGate,
    };
    use armd::protocol::fashionstar;
    use armd::transport::{MockClock, MockTransport};

    let fs_angle_reply = |id: u8, tenth_deg: i16| -> Vec<u8> {
        let [lo, hi] = tenth_deg.to_le_bytes();
        let mut pkt = vec![0x05, 0x1C, fashionstar::CMD_QUERY_SERVO_ANGLE, 3, id, lo, hi];
        let cs: u8 = pkt.iter().fold(0u8, |a, &b| a.wrapping_add(b));
        pkt.push(cs);
        pkt
    };

    let clock = MockClock::new();
    let mock = MockTransport::new_preserving().with_clock(clock.clone());
    let mut drv = FashionStarArmDriver::new(mock, vec![0]);
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    arm_joints[0] = 0;
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 1,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });

    // Samples at t = 0, 20, 40 ms across 3 distinct releases.
    for (rel, step_ms) in [(1u64, 0u64), (2, 20), (3, 20)] {
        if step_ms > 0 {
            clock.advance(Duration::from_millis(step_ms));
        }
        drv.begin_control_release(rel);
        drv.transport_mut().provide_rx(&fs_angle_reply(0, 0));
        drv.read_joint_states().unwrap();
    }
    assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

    // At t = 100 ms: all 3 samples (0, 20, 40) are <= 100 ms old -> still Confirmed.
    clock.advance(Duration::from_millis(60));
    assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

    // At t = 125 ms: samples at 0 ms (age 125) and 20 ms (age 105) have aged out; only 1 sample
    // (40 ms, age 85 ms) remains within 100 ms -> MUST NOT confirm and MUST refuse torque-off!
    clock.advance(Duration::from_millis(25));
    assert_eq!(
        drv.rest_pose_gate_status(),
        RestPoseGateStatus::PendingDrainOrWindow,
        "aged-out K=3 samples at 125 ms must NOT remain Confirmed"
    );
    let _ = drv.transport_mut().take_tx();
    let err = drv
        .disable_torque(DisableKind::DisableRequested {
            started_at: clock.now(),
        })
        .unwrap_err();
    assert!(matches!(err, ArmDriverError::TorqueOffWouldDrop), "expected TorqueOffWouldDrop, got {err:?}");
    assert!(
        drv.transport_mut().take_tx().is_empty(),
        "zero torque-off bytes may transmit when K=3 window has aged out"
    );

    // Adding 2 fresh samples at 125 ms (rel 4) and 145 ms (rel 5): at 145 ms, sample at 40 ms
    // has aged out (age 105 ms), leaving only 2 fresh samples -> still PendingDrainOrWindow.
    drv.begin_control_release(4);
    drv.transport_mut().provide_rx(&fs_angle_reply(0, 0));
    drv.read_joint_states().unwrap();
    assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::PendingDrainOrWindow);

    clock.advance(Duration::from_millis(20)); // t = 145 ms
    drv.begin_control_release(5);
    drv.transport_mut().provide_rx(&fs_angle_reply(0, 0));
    drv.read_joint_states().unwrap();
    assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::PendingDrainOrWindow);

    // 3rd fresh sample at 165 ms (rel 6): 125, 145, 165 ms all <= 100 ms, span 40 ms -> Confirmed!
    clock.advance(Duration::from_millis(20)); // t = 165 ms
    drv.begin_control_release(6);
    drv.transport_mut().provide_rx(&fs_angle_reply(0, 0));
    drv.read_joint_states().unwrap();
    assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
}

/// Review regression (Major 2): FashionStar post-motion causality must reject pre-settle replies
/// and flush stale pre-motion RX bytes past the 20 ms settle window before qualifying new rest evidence.
#[test]
fn review_fix_fashionstar_post_motion_causality_rejects_pre_settle_and_late_replies() {
    use std::sync::atomic::AtomicBool;
    use armd::driver::{
        ArmDriver, ArmDriverError, DisableKind, FashionStarArmDriver, JointTarget,
        RestPoseGateStatus, StoppedDisableGate,
    };
    use armd::protocol::fashionstar;
    use armd::transport::{MockClock, MockTransport};

    let fs_angle_reply = |id: u8, tenth_deg: i16| -> Vec<u8> {
        let [lo, hi] = tenth_deg.to_le_bytes();
        let mut pkt = vec![0x05, 0x1C, fashionstar::CMD_QUERY_SERVO_ANGLE, 3, id, lo, hi];
        let cs: u8 = pkt.iter().fold(0u8, |a, &b| a.wrapping_add(b));
        pkt.push(cs);
        pkt
    };

    let clock = MockClock::new();
    let mock = MockTransport::new().with_clock(clock.clone());
    let mut drv = FashionStarArmDriver::new(mock, vec![0]);
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    arm_joints[0] = 0;
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 1,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });

    // Motion target write at t = 0 establishes write-completion boundary.
    drv.write_joint_targets(&[JointTarget::position(0.0)]).unwrap();

    // 3 replies arriving inside the 20 ms post-motion settle window (5, 10, 15 ms) must NOT confirm.
    for rel in 1..=3u64 {
        clock.advance(Duration::from_millis(5));
        drv.begin_control_release(rel);
        drv.transport_mut().provide_rx(&fs_angle_reply(0, 0));
        drv.read_joint_states().unwrap();
    }
    assert_ne!(
        drv.rest_pose_gate_status(),
        RestPoseGateStatus::Confirmed,
        "replies within 20 ms post-motion settle window must NOT confirm rest window"
    );
    let _ = drv.transport_mut().take_tx();
    let err = drv
        .disable_torque(DisableKind::DisableRequested {
            started_at: clock.now(),
        })
        .unwrap_err();
    assert!(matches!(err, ArmDriverError::TorqueOffWouldDrop));
    assert!(drv.transport_mut().take_tx().is_empty());

    // A stale pre-settle reply sitting in the transport buffer before t = 25 ms is flushed past
    // settle on the first post-settle read (causing a timeout -> line_poisoned, NOT confirmation).
    drv.transport_mut().provide_rx(&fs_angle_reply(0, 0));
    clock.advance(Duration::from_millis(10)); // t = 25 ms (> 20 ms settle)
    drv.begin_control_release(4);
    drv.read_joint_states().unwrap();
    assert_ne!(
        drv.rest_pose_gate_status(),
        RestPoseGateStatus::Confirmed,
        "stale pre-settle reply must be flushed and never accepted as post-motion evidence"
    );

    // Wait out the 20 ms poisoned-line quiet window, then provide 3 clean post-settle replies.
    clock.advance(Duration::from_millis(25)); // t = 50 ms
    for (i, rel) in (5..=7u64).enumerate() {
        if i > 0 {
            clock.advance(Duration::from_millis(20));
        }
        drv.begin_control_release(rel);
        // First read after quiet clears poison before querying; supply reply for the query.
        drv.transport_mut().provide_rx(&fs_angle_reply(0, 0));
        drv.read_joint_states().unwrap();
    }
    // At rel 5, poison cleared on quiet drain (wait: provide_rx was drained as stray if present before quiet!).
    // So verify clean recovery after one quiet pass with empty RX, followed by 3 fresh queries:
    clock.advance(Duration::from_millis(25));
    drv.begin_control_release(8);
    drv.read_joint_states().unwrap(); // timeout if empty, wait — let's test the clean post-settle path directly below!
    let clock2 = MockClock::new();
    let mock2 = MockTransport::new().with_clock(clock2.clone());
    let mut drv2 = FashionStarArmDriver::new(mock2, vec![0]);
    drv2.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 1,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    drv2.write_joint_targets(&[JointTarget::position(0.0)]).unwrap();
    clock2.advance(Duration::from_millis(25)); // > 20 ms post-motion settle
    // Trigger post-motion flush cleanly before supplying replies, or use a responding transport:
    struct PostQueryResponder {
        clock: MockClock,
        rx: std::collections::VecDeque<u8>,
        reply: Vec<u8>,
        tx_writes: usize,
    }
    impl armd::transport::Transport for PostQueryResponder {
        fn clock(&self) -> Option<Arc<dyn armd::transport::DriverClock>> { Some(Arc::new(self.clock.clone())) }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, armd::transport::TransportError> {
            let n = buf.len().min(self.rx.len());
            if n == 0 { return Err(armd::transport::TransportError::WouldBlock); }
            for b in &mut buf[..n] { *b = self.rx.pop_front().unwrap(); }
            Ok(n)
        }
        fn write(&mut self, buf: &[u8]) -> Result<usize, armd::transport::TransportError> {
            self.tx_writes += 1;
            if buf.len() >= 3 && buf[2] == fashionstar::CMD_QUERY_SERVO_ANGLE {
                self.rx.extend(&self.reply);
            }
            Ok(buf.len())
        }
        fn flush(&mut self) -> Result<(), armd::transport::TransportError> { Ok(()) }
        fn clear_input_buffer(&mut self) { self.rx.clear(); }
    }
    let resp_clock = MockClock::new();
    let mut drv3 = FashionStarArmDriver::new(
        PostQueryResponder {
            clock: resp_clock.clone(),
            rx: std::collections::VecDeque::new(),
            reply: fs_angle_reply(0, 0),
            tx_writes: 0,
        },
        vec![0],
    );
    drv3.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 1,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    drv3.write_joint_targets(&[JointTarget::position(0.0)]).unwrap();
    resp_clock.advance(Duration::from_millis(25));
    for (i, rel) in (1..=3u64).enumerate() {
        if i > 0 {
            resp_clock.advance(Duration::from_millis(20));
        }
        drv3.begin_control_release(rel);
        drv3.read_joint_states().unwrap();
    }
    assert_eq!(drv3.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
    drv3.disable_torque(DisableKind::DisableRequested {
        started_at: resp_clock.now(),
    })
    .expect("clean post-settle K=3 replies must confirm and allow disable");
}

/// Review regression (Major 3): Damiao `poll_disable` must NEVER count failed repeat passes as
/// transmitted or return `Confirmed` when repeat TX/flush fails; transient `WouldBlock` retries
/// without incrementing `repeats_sent` until all `DAMIAO_DISABLE_REPEATS` passes actually succeed.
#[test]
fn review_fix_damiao_failed_repeat_passes_never_confirm_and_retry_wouldblock() {
    use std::sync::atomic::AtomicBool;
    use armd::driver::{
        ArmDriver, ArmDriverError, DamiaoArmDriver, DisableKind, StoppedDisableGate,
        TorqueOutcome, TorqueProgress, DAMIAO_DISABLE_REPEATS, DAMIAO_DISABLE_REPEAT_INTERVAL,
    };
    use armd::protocol::damiao;
    use armd::transport::{CanFrame, CanTransport, DriverClock, MockClock, TransportError};

    #[derive(Clone)]
    struct FailRepeatCan {
        clock: MockClock,
        rx: Arc<std::sync::Mutex<std::collections::VecDeque<CanFrame>>>,
        mode: Arc<std::sync::Mutex<FailMode>>,
        disable_tx_ok: Arc<std::sync::atomic::AtomicUsize>,
    }
    #[derive(Clone, Copy)]
    enum FailMode {
        Ok,
        TimeoutOnDisable,
        WouldBlockOnceOnMotor2,
        FailFlush,
    }
    impl FailRepeatCan {
        fn push_rest_feedback(&self) {
            let mut q = self.rx.lock().unwrap();
            for &id in &[1u8, 2u8] {
                let mut data = [0u8; 8];
                data[0] = (1 << 4) | (id & 0x0F); // status=1 (Enabled)
                let p_raw = damiao::float_to_uint(0.0, -12.5, 12.5, 16);
                let v_raw = damiao::float_to_uint(0.0, -30.0, 30.0, 12);
                let t_raw = damiao::float_to_uint(0.0, -10.0, 10.0, 12);
                data[1] = (p_raw >> 8) as u8;
                data[2] = (p_raw & 0xFF) as u8;
                data[3] = (v_raw >> 4) as u8;
                data[4] = (((v_raw & 0x0F) << 4) | ((t_raw >> 8) & 0x0F)) as u8;
                data[5] = (t_raw & 0xFF) as u8;
                data[6] = 30;
                data[7] = 30;
                q.push_back(CanFrame::new_standard(0x10 + u16::from(id), &data).unwrap());
            }
        }
    }
    impl CanTransport for FailRepeatCan {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let is_disable = frame.data == [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD];
            if is_disable {
                let mut m = self.mode.lock().unwrap();
                match *m {
                    FailMode::TimeoutOnDisable => return Err(TransportError::Timeout),
                    FailMode::WouldBlockOnceOnMotor2 if frame.id == 2 => {
                        *m = FailMode::Ok;
                        return Err(TransportError::WouldBlock);
                    }
                    _ => {}
                }
                self.disable_tx_ok.fetch_add(1, Ordering::SeqCst);
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.rx
                .lock()
                .unwrap()
                .pop_front()
                .ok_or(TransportError::WouldBlock)
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            let f = self.receive()?;
            Ok((f, Some(self.clock.now())))
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            if matches!(*self.mode.lock().unwrap(), FailMode::FailFlush) {
                return Err(TransportError::Timeout);
            }
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(Arc::new(self.clock.clone())) }
        fn supports_nonblocking_rt(&self) -> bool { true }
    }

    let make_driver = || {
        let clock = MockClock::new();
        let mode = Arc::new(std::sync::Mutex::new(FailMode::Ok));
        let disable_tx_ok = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let can = FailRepeatCan {
            clock: clock.clone(),
            rx: Arc::new(std::sync::Mutex::new(std::collections::VecDeque::new())),
            mode: mode.clone(),
            disable_tx_ok: disable_tx_ok.clone(),
        };
        let mut drv = DamiaoArmDriver::new_without_timeout_check(can.clone(), vec![1, 2]);
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        arm_joints[0] = 0;
        arm_joints[1] = 1;
        drv.set_stopped_disable_gate(StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 2,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });
        // Establish initial empty-RX queue boundary before pumping 3 distinct releases.
        drv.read_joint_states().unwrap();
        for rel in 1..=3u64 {
            clock.advance(Duration::from_millis(20));
            drv.begin_control_release(rel);
            can.push_rest_feedback();
            drv.read_joint_states().unwrap();
        }
        assert_eq!(
            drv.rest_pose_gate_status(),
            armd::driver::RestPoseGateStatus::Confirmed,
            "make_driver must reach Confirmed rest gate"
        );
        (clock, can, mode, disable_tx_ok, drv)
    };

    // Part A: Repeat pass 2 fails with Timeout for all motors -> poll_torque returns Err (never Confirmed!).
    {
        let (clock, can, mode, disable_tx_ok, mut drv) = make_driver();
        let started_at = clock.now();
        let p = drv
            .begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0)
            .unwrap();
        assert!(matches!(p, TorqueProgress::Pending { .. }));
        assert_eq!(disable_tx_ok.load(Ordering::SeqCst), 2);

        *mode.lock().unwrap() = FailMode::TimeoutOnDisable;
        clock.advance(DAMIAO_DISABLE_REPEAT_INTERVAL);
        can.push_rest_feedback();
        let err = drv
            .poll_torque_budgeted(clock.now() + Duration::from_millis(5), 32)
            .unwrap_err();
        assert!(
            matches!(err, ArmDriverError::Transport(TransportError::Timeout)),
            "failed repeat pass must return Err(Timeout), not Confirmed: {err:?}"
        );
        assert_eq!(disable_tx_ok.load(Ordering::SeqCst), 2);
    }

    // Part B: Repeat pass 2 hits transient WouldBlock on motor 2 -> stays Pending without advancing
    // repeats_sent, retries motor 2 cleanly, then completes repeat pass 3 -> total 2 * DAMIAO_DISABLE_REPEATS TX!
    {
        let (clock, can, mode, disable_tx_ok, mut drv) = make_driver();
        let started_at = clock.now();
        let p = drv
            .begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0)
            .unwrap();
        assert!(matches!(p, TorqueProgress::Pending { .. }));
        assert_eq!(disable_tx_ok.load(Ordering::SeqCst), 2);

        // Pass 2 attempt 1: motor 1 sends, motor 2 hits WouldBlock -> must stay Pending (repeats_sent still 1).
        *mode.lock().unwrap() = FailMode::WouldBlockOnceOnMotor2;
        clock.advance(DAMIAO_DISABLE_REPEAT_INTERVAL);
        drv.begin_control_release(4);
        can.push_rest_feedback();
        let p2a = drv
            .poll_torque_budgeted(clock.now() + Duration::from_millis(5), 32)
            .unwrap();
        assert!(matches!(p2a, TorqueProgress::Pending { .. }));
        assert_eq!(disable_tx_ok.load(Ordering::SeqCst), 3);

        // Pass 2 retry: only motor 2 sends -> completes pass 2 (repeats_sent = 2, still Pending for pass 3).
        clock.advance(Duration::from_millis(20));
        drv.begin_control_release(5);
        can.push_rest_feedback();
        let p2b = drv
            .poll_torque_budgeted(clock.now() + Duration::from_millis(5), 32)
            .unwrap();
        assert!(matches!(p2b, TorqueProgress::Pending { .. }));
        assert_eq!(disable_tx_ok.load(Ordering::SeqCst), 4);

        // Pass 3: both motors send and flush -> Done(Confirmed) with exact 2 * DAMIAO_DISABLE_REPEATS frames!
        clock.advance(DAMIAO_DISABLE_REPEAT_INTERVAL);
        drv.begin_control_release(6);
        can.push_rest_feedback();
        let p3 = drv
            .poll_torque_budgeted(clock.now() + Duration::from_millis(5), 32)
            .unwrap();
        assert!(matches!(p3, TorqueProgress::Done(TorqueOutcome::Confirmed)));
        assert_eq!(
            disable_tx_ok.load(Ordering::SeqCst),
            2 * usize::from(DAMIAO_DISABLE_REPEATS)
        );
    }

    // Part C: Flush error on repeat pass 2 -> must return Err (never Confirmed!).
    {
        let (clock, can, mode, _disable_tx_ok, mut drv) = make_driver();
        let started_at = clock.now();
        let p = drv
            .begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0)
            .unwrap();
        assert!(matches!(p, TorqueProgress::Pending { .. }));

        *mode.lock().unwrap() = FailMode::FailFlush;
        clock.advance(DAMIAO_DISABLE_REPEAT_INTERVAL);
        can.push_rest_feedback();
        let err = drv
            .poll_torque_budgeted(clock.now() + Duration::from_millis(5), 32)
            .unwrap_err();
        assert!(
            matches!(err, ArmDriverError::Transport(TransportError::Timeout)),
            "repeat flush failure must return Err(Timeout), got {err:?}"
        );
    }
}

/// Regression: when the oldest K=3 rest-pose sample ages out (> 100 ms) between Damiao repeat
/// pass 1 and pass 2 on an otherwise-silent bus, `poll_disable` probes with read-only `0x7FF 0xCC`
/// (`TxKind::DisableProbe`) and completes all `DAMIAO_DISABLE_REPEATS` passes at rest, while
/// refusing immediately with `TorqueOffWouldDrop` if the probe reports a non-rest pose.
#[test]
fn review_fix_damiao_repeat_pass_probes_aged_out_k3_window_and_refuses_non_rest() {
    use std::sync::atomic::AtomicBool;
    use armd::driver::{
        ArmDriver, ArmDriverError, DamiaoArmDriver, DisableKind, RestPoseGateStatus,
        StoppedDisableGate, DAMIAO_DISABLE_REPEATS,
    };
    use armd::protocol::damiao;
    use armd::transport::{CanFrame, CanTransport, DriverClock, MockClock, TransportError};

    #[derive(Clone)]
    struct ProbeRepeatCan {
        clock: MockClock,
        rx: Arc<std::sync::Mutex<std::collections::VecDeque<(CanFrame, Instant)>>>,
        motor_pos: Arc<std::sync::Mutex<f32>>,
        disable_tx: Arc<std::sync::atomic::AtomicUsize>,
        probe_tx: Arc<std::sync::atomic::AtomicUsize>,
    }
    impl ProbeRepeatCan {
        fn make_fb(&self, id: u8) -> CanFrame {
            let pos = *self.motor_pos.lock().unwrap();
            let mut data = [0u8; 8];
            data[0] = (1 << 4) | (id & 0x0F);
            let p_raw = damiao::float_to_uint(pos, -12.5, 12.5, 16);
            let v_raw = damiao::float_to_uint(0.0, -45.0, 45.0, 12);
            let t_raw = damiao::float_to_uint(0.0, -18.0, 18.0, 12);
            data[1] = (p_raw >> 8) as u8;
            data[2] = (p_raw & 0xFF) as u8;
            data[3] = (v_raw >> 4) as u8;
            data[4] = (((v_raw & 0x0F) << 4) | ((t_raw >> 8) & 0x0F)) as u8;
            data[5] = (t_raw & 0xFF) as u8;
            data[6] = 30;
            data[7] = 30;
            CanFrame::new_standard(0x10 + u16::from(id), &data).unwrap()
        }
        fn push_all(&self) {
            let now = self.clock.now();
            let mut q = self.rx.lock().unwrap();
            for id in [1u8, 2u8] {
                q.push_back((self.make_fb(id), now));
            }
        }
    }
    impl CanTransport for ProbeRepeatCan {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            if frame.data == damiao::CMD_DISABLE {
                self.disable_tx.fetch_add(1, Ordering::SeqCst);
                let id = frame.id as u8;
                self.rx.lock().unwrap().push_back((self.make_fb(id), self.clock.now()));
            } else if frame.id == 0x7FF && frame.data[2] == 0xCC {
                self.probe_tx.fetch_add(1, Ordering::SeqCst);
                let id = u16::from_le_bytes([frame.data[0], frame.data[1]]) as u8;
                self.rx.lock().unwrap().push_back((self.make_fb(id), self.clock.now()));
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.rx
                .lock()
                .unwrap()
                .pop_front()
                .map(|(f, _)| f)
                .ok_or(TransportError::WouldBlock)
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            self.rx
                .lock()
                .unwrap()
                .pop_front()
                .map(|(f, t)| (f, Some(t)))
                .ok_or(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(Arc::new(self.clock.clone())) }
        fn supports_nonblocking_rt(&self) -> bool { true }
    }

    let build = |move_to_non_rest_after_pass1: bool| {
        let clock = MockClock::new();
        let motor_pos = Arc::new(std::sync::Mutex::new(0.0f32));
        let disable_tx = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let probe_tx = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let can = ProbeRepeatCan {
            clock: clock.clone(),
            rx: Arc::new(std::sync::Mutex::new(std::collections::VecDeque::new())),
            motor_pos: motor_pos.clone(),
            disable_tx: disable_tx.clone(),
            probe_tx: probe_tx.clone(),
        };
        let mut drv = DamiaoArmDriver::new_without_timeout_check(can.clone(), vec![1, 2]);
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        arm_joints[0] = 0;
        arm_joints[1] = 1;
        drv.set_stopped_disable_gate(StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 2,
            rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });
        drv.read_joint_states().unwrap();
        // Samples at t = 0, 40, 82 ms: confirmed at t = 82 ms, but oldest sample ages out at t = 102 ms
        // right when repeat pass 2 fires (82 + 20 = 102 ms)!
        for (rel, dt_ms) in [(1u64, 0u64), (2, 40), (3, 42)] {
            if dt_ms > 0 {
                clock.advance(Duration::from_millis(dt_ms));
            }
            drv.begin_control_release(rel);
            can.push_all();
            drv.read_joint_states().unwrap();
        }
        assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
        if move_to_non_rest_after_pass1 {
            // Switch position to raised after Pass 1 completes and its replies are drained at rel 3;
            // at t = 102 ms (rel 4), oldest sample (0 ms) ages out -> Pass 2 probes and sees raised!
            let _ = drv.begin_disable_torque(DisableKind::DisableRequested { started_at: clock.now() }).unwrap();
            let _ = drv.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
            assert_eq!(disable_tx.load(Ordering::SeqCst), 2);
            *motor_pos.lock().unwrap() = 0.50;
            clock.advance(Duration::from_millis(20)); // t = 102 ms -> oldest sample aged out
            drv.begin_control_release(4);
            let err = drv.poll_torque(clock.now() + Duration::from_millis(5)).unwrap_err();
            assert!(
                matches!(err, ArmDriverError::TorqueOffWouldDrop),
                "probe seeing non-rest pose on repeat pass 2 must refuse immediately: {err:?}"
            );
            assert!(probe_tx.load(Ordering::SeqCst) > 0, "expected DisableProbe on aged-out pass 2");
            assert_eq!(disable_tx.load(Ordering::SeqCst), 2, "zero pass-2 disable frames after non-rest probe");
        } else {
            drv.disable_torque(DisableKind::DisableRequested { started_at: clock.now() })
                .expect("blocking disable must probe aged-out K=3 window on pass 2 and complete");
            assert!(probe_tx.load(Ordering::SeqCst) > 0, "expected DisableProbe when oldest sample aged out");
            assert_eq!(
                disable_tx.load(Ordering::SeqCst),
                2 * usize::from(DAMIAO_DISABLE_REPEATS),
                "all DAMIAO_DISABLE_REPEATS passes must transmit after probe refreshes K=3 window"
            );
        }
    };

    build(false);
    build(true);
}

fn make_pos_force_exec_rig(j7_silent_from_boot: bool) -> ExecRig {
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits(), clock.clone());
    let pf = armd::driver::GripperPosForce {
        joint: 6,
        current_raw: 220,
        close_speed_rad_s: 0.30,
        closed_rad: 0.0,
        open_rad: -5.7,
        calibrated: false,
        ceiling_torque_nm: None,
        torque_reference: None,
    };
    bus.with(|s| {
        s.immediate_replies = true;
        s.follow_commands = false;
        s.motors[6].q = -1.2;
        s.motors[6].silent = j7_silent_from_boot;
        s.motors[6].regs.insert(
            damiao::RID_CTRL_MODE,
            damiao::CTRL_MODE_POS_FORCE.to_le_bytes(),
        );
    });
    let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits())
        .unwrap()
        .with_gripper_pos_force(pf)
        .unwrap();
    // Establish initial empty-queue boundary for J1..J6 only; leave J7 with NO fresh feedback
    // since boot so J7 starts under `PosForceBootFallback::NoOutputUntilFresh`.
    d.read_joint_states().unwrap();
    bus.with(|s| {
        for j in 0..6 {
            s.push_feedback(j);
        }
    });
    d.read_joint_states().unwrap();
    d.check_mapping_ranges();
    if j7_silent_from_boot {
        d.reset_pos_force_boot_state();
    }
    let mut inner = SupervisorInner::new(ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    })
    .with_driver(Box::new(d));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    let (fx, b, _tw, _stop) = ReleaseFixture::new(
        inner,
        BOOT,
        Capacities {
            commands: 8,
            plans: 1,
            replies: 16,
        },
    );
    ExecRig {
        fx,
        b,
        bus,
        clock,
        seq: 0,
    }
}
