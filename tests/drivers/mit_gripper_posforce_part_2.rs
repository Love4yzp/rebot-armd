
#[test]
fn estop_never_blocks_when_driver_mutex_held_by_another_thread() {
    use std::sync::{mpsc, Arc};
    use std::time::Instant;
    use armd::gravity_comp::{GravityCompPhase, GravityCompRun};
    use armd::model::GravityCompPolicy;
    use armd::supervisor::SupervisorInner;

    let setup_with_fresh_feedback = |floating_gravity_comp: bool| {
        let (mut d, bus, _) = rig(true);
        d.set_torque(true).unwrap();
        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(d));
        inner.is_torqued = true;
        inner.tick(0.02);
        bus.with(|s| {
            for i in 0..6 { s.motors[i].q = 0.25 + 0.05 * i as f32; }
            s.motors[J7].q = -1.2;
            s.push_all_feedback();
        });
        inner.tick(0.02);
        assert!((inner.measured_positions[J7] - (-1.2)).abs() < 1e-3);
        for i in 0..6 { inner.commanded_positions[i] = -0.1 * (i as f32 + 1.0); }
        inner.commanded_positions[J7] = -0.6;
        if floating_gravity_comp {
            inner.gravity_comp = Some(GravityCompRun {
                phase: GravityCompPhase::Active,
                policy: GravityCompPolicy::rebot_dm(),
                elapsed_s: 1.0,
                scale: 0.8,
                damping_kd: [0.5; 6],
                entry_pose: [0.0; 6],
                entry_torque: [0.0; 6],
                tau_ff: [0.0; 6],
                kp: [0.0; 6],
                kd: [0.5; 6],
                position: [0.0; 6],
                overspeed_count: 0,
                prev_measured: None,
                lease_generation: None,
                workspace_status: armd::gravity_comp::GravityCompWorkspaceStatus::Inside,
                workspace_cache_key: None,
            });
        }
        inner
    };

    // 1. Safe multi-thread contention (zero unsafe): move the driver Mutex into an Arc held by
    //    another OS thread and move the owned SupervisorInner onto the E-stop thread.
    //    Test both ordinary operation and floating gravity compensation: E-stop must complete
    //    within one 20 ms tick without waiting on the lock and hold pre-stop commanded_positions.
    for floating_gc in [false, true] {
        let mut inner = setup_with_fresh_feedback(floating_gc);
        let pre_cmd = inner.commanded_positions.clone();
        let shared_driver = Arc::new(inner.driver.take().unwrap().into_legacy_mutex().unwrap());
        let holder_driver = Arc::clone(&shared_driver);
        let estop_driver = Arc::clone(&shared_driver);
        let (locked_tx, locked_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();
        let (done_tx, done_rx) = mpsc::channel();

        let holder = std::thread::spawn(move || {
            let _guard = holder_driver.lock().unwrap();
            locked_tx.send(()).unwrap();
            let _ = release_rx.recv();
        });

        locked_rx.recv().unwrap();
        let estop_thread = std::thread::spawn(move || {
            let t0 = Instant::now();
            inner.apply_estop_latch_with_driver(Some(&estop_driver));
            let _ = done_tx.send((t0.elapsed(), inner));
        });

        // Put the timeout on E-stop completion, then always release and join both threads so
        // scheduler jitter cannot release the mutex early and any blocking regression fails fast.
        let estop_res = done_rx.recv_timeout(Duration::from_millis(250));
        let _ = release_tx.send(());
        holder.join().unwrap();
        estop_thread.join().unwrap();
        let (elapsed, inner) = estop_res.expect("E-stop blocked past 250 ms while driver mutex was held");

        assert!(elapsed < Duration::from_millis(20), "floating_gc={floating_gc}: E-stop blocked on driver mutex: {elapsed:?}");
        assert_eq!(*inner.safety.state(), armd::SafetyState::EStop);
        for i in 0..7 {
            assert!((inner.commanded_positions[i] - pre_cmd[i]).abs() < 1e-5,
                "floating_gc={floating_gc} joint {i}: expected commanded {}, got {}", pre_cmd[i], inner.commanded_positions[i]);
            assert!((inner.target_positions[i] - pre_cmd[i]).abs() < 1e-5,
                "floating_gc={floating_gc} joint {i}: target expected {}, got {}", pre_cmd[i], inner.target_positions[i]);
        }
        if floating_gc {
            let run = inner.gravity_comp.as_ref().expect("gravity comp run kept for exiting");
            assert_eq!(run.phase.name(), "exiting");
            for i in 0..6 {
                assert!((run.position[i] - pre_cmd[i]).abs() < 1e-5,
                    "floating_gc joint {i}: exit hold overwrote commanded {} with {}", pre_cmd[i], run.position[i]);
            }
            assert_eq!(inner.gravity_comp_last_exit.as_ref().map(|e| e.code.as_str()), Some("ESTOP"));
        }
    }

    // 2. End-to-end `apply_stop_policy(StopPolicy::EStopLatch)` with a poisoned inline driver mutex
    //    and floating gravity compensation also completes immediately and falls back to commanded_positions.
    let mut inner = setup_with_fresh_feedback(true);
    let pre_cmd = inner.commanded_positions.clone();
    let _ = std::thread::scope(|s| {
        let drv = inner.driver.as_ref().unwrap().as_legacy_lock().unwrap();
        s.spawn(move || {
            let _guard = drv.lock().unwrap();
            panic!("intentional poison");
        }).join()
    });
    let t0 = Instant::now();
    inner.apply_stop_policy(armd::StopPolicy::EStopLatch);
    let elapsed = t0.elapsed();
    assert!(elapsed < Duration::from_millis(20), "poisoned E-stop blocked: {elapsed:?}");
    assert_eq!(*inner.safety.state(), armd::SafetyState::EStop);
    for i in 0..7 {
        assert!((inner.commanded_positions[i] - pre_cmd[i]).abs() < 1e-5);
        assert!((inner.target_positions[i] - pre_cmd[i]).abs() < 1e-5);
    }
}

fn is_j7_refresh(f: &CanFrame) -> bool {
    f.id == 0x7FF && f.data[0] == 7 && f.data[2] == 0xCC
}

#[test]
fn enable_refreshes_stale_j7_feedback_across_ages_and_fails_closed_when_silent() {
    let make_driver = |already_mode_4: bool| {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&b601_limits(), clock.clone());
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() { m.q = 0.1 * i as f32; }
            s.motors[J7].q = -1.4;
            if already_mode_4 {
                s.motors[J7].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE);
            }
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits()).unwrap()
            .with_gripper_pos_force(pf()).unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        // Refresh feedback right after check_mapping_ranges so age starts cleanly at 0 ms.
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.read_joint_states().unwrap();
        bus.clear_log();
        (d, bus, clock)
    };

    // 1. Live motor answering 0xCC: ages 0, 60, 99, 101, 150 ms all succeed 20x each
    //    for both cold-start (CTRL_MODE write + readback) and restart (already mode 4).
    for already_mode_4 in [false, true] {
        for age_ms in [0u64, 60, 99, 101, 150] {
            for iter in 0..20 {
                let (mut d, bus, clock) = make_driver(already_mode_4);
                clock.advance(Duration::from_millis(age_ms));
                d.set_torque(true).unwrap_or_else(|e| {
                    panic!("already_mode_4={already_mode_4} age={age_ms}ms iter={iter}: enable failed: {e}")
                });
                assert!(d.is_enabled() && d.motor_current_cap().unwrap().active,
                    "already_mode_4={already_mode_4} age={age_ms}ms iter={iter}");
                let log = bus.tx_log();
                let hold = log.iter().position(|f| f.id == 0x307).expect("pre-enable 0x307 hold");
                let enable = log.iter().position(|f| f.id == 7 && f.data == damiao::CMD_ENABLE).expect("CMD_ENABLE");
                assert!(hold < enable, "hold must precede enable: {log:?}");
                if age_ms > 100 {
                    let refresh = log.iter().position(is_j7_refresh).expect("expected 0xCC refresh for stale J7");
                    if already_mode_4 {
                        let read = log.iter().position(|f| is_reg_read(f, 7, damiao::RID_CTRL_MODE)).expect("readback");
                        assert!(refresh < read && read < hold, "order refresh {refresh} < read {read} < hold {hold}");
                    } else {
                        let write = log.iter().position(|f| f.id == 0x7FF && f.data == reg_write(7, damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE)).expect("mode write");
                        assert!(refresh < write && write < hold, "order refresh {refresh} < write {write} < hold {hold}");
                    }
                }
            }
        }
    }

    // 2. Silent J7 (does not answer 0xCC): stale ages fail closed 20x each with the exact same errors.
    for iter in 0..20 {
        for age_ms in [101u64, 150] {
            // 2a. Cold-start stale silent J7 fails closed during pre-enable freshen before any mode write.
            let (mut d, bus, clock) = make_driver(false);
            bus.with(|s| s.motors[J7].mute_feedback = true);
            clock.advance(Duration::from_millis(age_ms));
            let err = d.set_torque(true).unwrap_err().to_string();
            assert!(err.contains("joint 7") && err.contains("no fresh measured position"),
                "cold age={age_ms}ms iter={iter}: {err}");
            assert!(bus.tx_log().iter().any(is_j7_refresh), "expected 0xCC refresh attempt");
            assert!(!bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE), "wrote CTRL_MODE without fresh reply");
            assert!(j7_commands(&bus.tx_log()).is_empty());
            assert!(!bus.tx_log().iter().any(|f| f.data == damiao::CMD_ENABLE));
            assert!(!d.is_enabled());

            // 2b. Mode-4 restart stale silent J7 fails closed during pre-enable freshen before hold/enable.
            let (mut d, bus, clock) = make_driver(true);
            bus.with(|s| s.motors[J7].mute_feedback = true);
            clock.advance(Duration::from_millis(age_ms));
            let err = d.set_torque(true).unwrap_err().to_string();
            assert!(err.contains("joint 7") && err.contains("no fresh measured position"),
                "mode4 age={age_ms}ms iter={iter}: {err}");
            assert!(bus.tx_log().iter().any(is_j7_refresh), "expected 0xCC refresh attempt");
            assert!(j7_commands(&bus.tx_log()).is_empty());
            assert!(!bus.tx_log().iter().any(|f| f.data == damiao::CMD_ENABLE));
            assert!(!d.is_enabled());
        }

        // 2c. 99 ms at begin_enable triggers pre-enable freshen and fails closed when J7 is silent.
        let (mut d, bus, clock) = make_driver(true);
        bus.with(|s| {
            s.motors[J7].mute_feedback = true;
            s.tx_step = Duration::from_millis(1);
        });
        clock.advance(Duration::from_millis(99));
        let err = d.set_torque(true).unwrap_err().to_string();
        assert!(err.contains("joint 7") && err.contains("no fresh measured position"), "99ms silent iter={iter}: {err}");
        assert!(bus.tx_log().iter().any(is_j7_refresh));
        assert!(j7_commands(&bus.tx_log()).is_empty());
        assert!(!bus.tx_log().iter().any(|f| f.data == damiao::CMD_ENABLE));
        assert!(!d.is_enabled());
    }
}

#[test]
fn enable_refresh_deadline_boundaries_and_failure_paths() {
    let make_stale = |already_mode_4: bool| {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&b601_limits(), clock.clone());
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() { m.q = 0.1 * i as f32; }
            s.motors[J7].q = -1.6;
            if already_mode_4 {
                s.motors[J7].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE);
            }
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits()).unwrap()
            .with_gripper_pos_force(pf()).unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.read_joint_states().unwrap();
        clock.advance(Duration::from_millis(120));
        bus.clear_log();
        (d, bus, clock)
    };

    // 1. Both Phase 1A (pre-restore) and Phase 1B (pre-enable): reply recorded 1 ms before expiry
    //    wake is accepted when processed at the exact advertised expiry wake; reply AT expiry wake
    //    (rx_at == deadline) fails closed.
    for already_mode_4 in [false, true] {
        // 1a. Timely reply at wake - 1 ms -> accepted at wake.
        let (mut d, bus, clock) = make_stale(already_mode_4);
        bus.with(|s| s.motors[J7].mute_feedback = true);
        let mut p = d.begin_torque(true).unwrap();
        let wake = loop {
            match p {
                armd::driver::TorqueProgress::Pending { wake }
                    if bus.tx_log().iter().any(is_j7_refresh) && wake > clock.now() => break wake,
                armd::driver::TorqueProgress::Pending { .. } => {
                    clock.advance(Duration::from_micros(500));
                    p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
                }
                armd::driver::TorqueProgress::Done(_) => panic!("finished before refresh"),
            }
        };
        // Refresh empty-queue bound 20 ms before wake (matching 50 Hz ticks) so the timely reply
        // at wake - 1 ms has a fresh <= 100 ms queue_bound within the 180 ms Freshen window.
        let to_mid = wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(20));
        clock.advance(to_mid);
        d.read_joint_states().unwrap();
        let to_pre = wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(1));
        clock.advance(to_pre);
        bus.with(|s| {
            s.motors[J7].mute_feedback = false;
            s.push_feedback(J7);
        });
        d.read_joint_states().unwrap(); // recorded at wake - 1 ms (< deadline)
        clock.advance(Duration::from_millis(1));
        assert_eq!(clock.now(), wake);
        let mut p = d.poll_torque(clock.now() + Duration::from_millis(5))
            .unwrap_or_else(|e| panic!("already_mode_4={already_mode_4}: timely refresh reply rejected at wake: {e}"));
        while let armd::driver::TorqueProgress::Pending { .. } = p {
            clock.advance(Duration::from_micros(500));
            p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
        }
        assert!(d.is_enabled() && d.motor_current_cap().unwrap().active);

        // 1b. Late reply recorded AT exact expiry wake (rx_at == deadline) -> rejected fail closed.
        let (mut d, bus, clock) = make_stale(already_mode_4);
        bus.with(|s| s.motors[J7].mute_feedback = true);
        let mut p = d.begin_torque(true).unwrap();
        let wake = loop {
            match p {
                armd::driver::TorqueProgress::Pending { wake }
                    if bus.tx_log().iter().any(is_j7_refresh) && wake > clock.now() => break wake,
                armd::driver::TorqueProgress::Pending { .. } => {
                    clock.advance(Duration::from_micros(500));
                    p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
                }
                armd::driver::TorqueProgress::Done(_) => panic!("finished before refresh"),
            }
        };
        let to_mid = wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(20));
        clock.advance(to_mid);
        d.read_joint_states().unwrap();
        clock.advance(wake.saturating_duration_since(clock.now()));
        bus.with(|s| {
            s.motors[J7].mute_feedback = false;
            s.push_feedback(J7);
        });
        d.read_joint_states().unwrap(); // rx_at == wake (not strictly before deadline)
        let err = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap_err().to_string();
        assert!(err.contains("no fresh measured position"), "{err}");
        assert!(!d.is_enabled());
    }

    // 2. Slow transmit consuming > 180 ms inside the freshen phase must NOT extend the fixed deadline.
    let (mut d, bus, _clock) = make_stale(false);
    bus.with(|s| {
        s.tx_step = Duration::from_millis(55);
        s.immediate_replies = true;
    });
    let err = d.set_torque(true).unwrap_err().to_string();
    assert!(err.contains("no fresh measured position"), "slow transmit extended freshen deadline: {err}");
    assert!(!d.is_enabled() && !d.torque_transition_pending());

    // 3. Wrong feedback CAN IDs (0x00, 0x07, 0x16 carrying J7 payload) must NOT satisfy refresh
    //    in default mode (expected 0x17); and with configured master_id 0x27, default 0x17 / 0x00 /
    //    0x07 are rejected while 0x27 succeeds in both refresh phases.
    for already_mode_4 in [false, true] {
        for wrong_id in [0x00u32, 0x07, 0x16] {
            let (mut d, bus, clock) = make_stale(already_mode_4);
            bus.with(|s| s.motors[J7].mute_feedback = true);
            let mut p = d.begin_torque(true).unwrap();
            let wake = loop {
                match p {
                    armd::driver::TorqueProgress::Pending { wake }
                        if bus.tx_log().iter().any(is_j7_refresh) && wake > clock.now() => break wake,
                    armd::driver::TorqueProgress::Pending { .. } => {
                        clock.advance(Duration::from_micros(500));
                        p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
                    }
                    armd::driver::TorqueProgress::Done(_) => panic!("finished before refresh"),
                }
            };
            bus.with(|s| {
                let mut spoof = s.motors[J7].feedback_frame();
                spoof.id = wrong_id;
                s.rx.push_back(spoof);
            });
            clock.advance(Duration::from_millis(1));
            let p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }),
                "already_mode_4={already_mode_4} wrong CAN ID {wrong_id:#x} satisfied refresh");
            clock.advance(wake.saturating_duration_since(clock.now()));
            assert!(d.poll_torque(clock.now() + Duration::from_millis(5)).is_err());
            assert!(!d.is_enabled());
        }

        // Configured master_id 0x27: rejects 0x17/0x00/0x07, accepts 0x27 in both refresh phases.
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&b601_limits(), clock.clone());
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() { m.q = 0.1 * i as f32; }
            s.motors[J7].q = -1.6;
            s.motors[J7].reply_id = 0x27;
            if already_mode_4 {
                s.motors[J7].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE);
            }
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_master_id(0x27)
            .with_joint_limits(b601_limits()).unwrap()
            .with_gripper_pos_force(pf()).unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.read_joint_states().unwrap();
        clock.advance(Duration::from_millis(120));
        bus.clear_log();
        bus.with(|s| s.motors[J7].mute_feedback = true);
        let mut p = d.begin_torque(true).unwrap();
        while !(matches!(p, armd::driver::TorqueProgress::Pending { wake } if wake > clock.now())
            && bus.tx_log().iter().any(is_j7_refresh))
        {
            clock.advance(Duration::from_micros(500));
            p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
        }
        // Spoofed 0x17, 0x00, 0x07 must be ignored when master_id is 0x27.
        for wrong_id in [0x17u32, 0x00, 0x07] {
            bus.with(|s| {
                let mut spoof = s.motors[J7].feedback_frame();
                spoof.id = wrong_id;
                s.rx.push_back(spoof);
            });
            clock.advance(Duration::from_millis(1));
            let p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }),
                "master_id=0x27 accepted wrong CAN ID {wrong_id:#x}");
        }
        // Legitimate reply on configured 0x27 completes refresh and enables.
        bus.with(|s| {
            s.motors[J7].mute_feedback = false;
            s.push_feedback(J7);
        });
        clock.advance(Duration::from_millis(1));
        let mut p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
        while let armd::driver::TorqueProgress::Pending { .. } = p {
            clock.advance(Duration::from_micros(500));
            p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
        }
        assert!(d.is_enabled() && d.motor_current_cap().unwrap().active,
            "master_id=0x27 failed to enable after timely 0x27 refresh reply");
    }

    // 4. Phase 1A (pre-restore) refresh receiving moving (v=0.5) or state-1 feedback refuses mode write.
    for (moving, state_one, expected) in [(true, false, "still false"), (false, true, "torque off false")] {
        let (mut d, bus, _) = make_stale(false);
        bus.with(|s| {
            if moving { s.motors[J7].v = 0.5; }
            if state_one { s.motors[J7].state_override = Some(1); }
        });
        let err = d.set_torque(true).unwrap_err().to_string();
        assert!(err.contains(expected), "moving={moving} state_one={state_one}: {err}");
        assert!(!bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE));
        assert!(!d.is_enabled());
    }

    // 5. Transmit / flush failure on 0xCC immediately cleans up enable state (both Freshen and PreEnableRefresh).
    for already_mode_4 in [false, true] {
        let (mut d, bus, clock) = make_stale(already_mode_4);
        if already_mode_4 {
            // Freshen succeeds first (fresh J7), then Readback request flushes cleanly, then
            // age J7 past 100 ms before readback reply so PreEnableRefresh flush fails.
            bus.with(|s| s.push_all_feedback());
            d.read_joint_states().unwrap();
            d.read_joint_states().unwrap();
            bus.clear_log();
            let _ = d.begin_torque(true).unwrap();
            while !bus.tx_log().iter().any(|f| is_reg_read(f, 7, damiao::RID_CTRL_MODE)) {
                clock.advance(Duration::from_micros(500));
                let p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
                assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            }
            clock.advance(Duration::from_millis(120));
            bus.with(|s| s.fail_flushes = 1);
            let mut got_err = false;
            for _ in 0..20 {
                clock.advance(Duration::from_micros(500));
                match d.poll_torque(clock.now() + Duration::from_millis(5)) {
                    Err(_) => { got_err = true; break; }
                    Ok(armd::driver::TorqueProgress::Pending { .. }) => {}
                    Ok(armd::driver::TorqueProgress::Done(_)) => panic!("unexpected Done"),
                }
            }
            assert!(got_err, "expected flush error on PreEnableRefresh");
        } else {
            bus.with(|s| s.fail_flushes = 1);
            assert!(d.begin_torque(true).is_err());
        }
        assert!(!d.is_enabled() && !d.torque_transition_pending());
    }

    // 6. Mid-refresh begin_torque(false) abandons cleanly and completes disable.
    for already_mode_4 in [false, true] {
        let (mut d, bus, clock) = make_stale(already_mode_4);
        let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
        for i in 0..6 {
            arm_joints[i] = i;
        }
        let mut rest_positions = [0.0f32; armd::rt_core::mailbox::MAX_DOF];
        for i in 0..6 {
            rest_positions[i] = 0.1 * i as f32;
        }
        rest_positions[J7] = -1.6;
        d.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
            safety_stopped: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 6,
            rest_positions,
            rest_pose_tolerance_rad: 0.05,
        });
        bus.with(|s| s.motors[J7].mute_feedback = true);
        let _ = d.begin_torque(true).unwrap();
        while !bus.tx_log().iter().any(is_j7_refresh) {
            clock.advance(Duration::from_micros(500));
            let p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
        }
        assert!(d.torque_transition_pending());
        bus.with(|s| s.motors[J7].mute_feedback = false);
        d.set_torque(false).expect("disable mid-refresh must succeed cleanly");
        assert!(!d.is_enabled() && !d.torque_transition_pending());
    }

    // 7. RX backlog preventing drain until deadline: PreEnableRefresh must NOT send 0xCC after expiry.
    let (mut d, bus, clock) = make_stale(true);
    // Start fresh so Readback runs first, then age J7 during Readback so PreEnableRefresh triggers.
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.read_joint_states().unwrap();
    bus.clear_log();
    bus.with(|s| s.motors[J7].mute_feedback = true);
    let mut p = d.begin_torque(true).unwrap();
    let read_wake = loop {
        match p {
            armd::driver::TorqueProgress::Pending { wake }
                if bus.tx_log().iter().any(|f| is_reg_read(f, 7, damiao::RID_CTRL_MODE)) && wake > clock.now() => break wake,
            armd::driver::TorqueProgress::Pending { .. } => {
                clock.advance(Duration::from_micros(500));
                p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
            }
            armd::driver::TorqueProgress::Done(_) => panic!("finished before readback"),
        }
    };
    // Deliver timely CTRL_MODE=4 readback at read_wake - 1 ms, then advance to read_wake so
    // poll_readback skips RX drain and enters PreEnableRefresh with boundary = None when queue
    // is flooded with >64 frames.
    let b = damiao::CTRL_MODE_POS_FORCE.to_le_bytes();
    let rb = CanFrame::new_standard(0x17, &[7, 0, damiao::REG_READ, damiao::RID_CTRL_MODE, b[0], b[1], b[2], b[3]]).unwrap();
    let to_pre = read_wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(1));
    clock.advance(to_pre);
    bus.with(|s| { s.rx.push_back(rb); });
    d.read_joint_states().unwrap();
    clock.advance(Duration::from_millis(1));
    // Force last_read_drained = false by reading while 70 frames are queued.
    bus.with(|s| {
        let filler = s.motors[0].feedback_frame();
        for _ in 0..70 { s.rx.push_back(filler); }
    });
    d.read_joint_states().unwrap(); // consumes 64 frames -> last_read_drained == false
    bus.clear_log();
    // Transition from Readback into PreEnableRefresh (boundary == None), then poll once while
    // RX stays flooded so PreEnableRefresh advertises its 50 ms deadline without sending 0xCC.
    let enter = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
    assert!(matches!(enter, armd::driver::TorqueProgress::Pending { .. }));
    assert!(!bus.tx_log().iter().any(is_j7_refresh), "sent 0xCC without observed empty RX queue");
    bus.with(|s| {
        let filler = s.motors[0].feedback_frame();
        for _ in 0..200 { s.rx.push_back(filler); }
    });
    let ref_wake = match d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap() {
        armd::driver::TorqueProgress::Pending { wake } => wake,
        other => panic!("expected PreEnableRefresh pending deadline, got {other:?}"),
    };
    assert!(ref_wake > clock.now(), "expected future 50 ms deadline");
    assert!(!bus.tx_log().iter().any(is_j7_refresh), "sent 0xCC while RX remained flooded");
    clock.advance(ref_wake.saturating_duration_since(clock.now()));
    let err = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap_err().to_string();
    assert!(err.contains("no fresh measured position for pre-enable hold"), "{err}");
    assert!(!bus.tx_log().iter().any(is_j7_refresh), "sent 0xCC at/after deadline without drain");
    assert!(!d.is_enabled());

    // 8. Pre-request queued J7 feedback when poll_readback wakes at its expiry (so it skips RX drain
    //    while last_read_drained is still true from an earlier read): PreEnableRefresh MUST drain
    //    first to establish a fresh boundary before sending 0xCC, and MUST NOT accept that pre-request
    //    frame when J7 never answers 0xCC.
    let (mut d, bus, clock) = make_stale(true);
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.read_joint_states().unwrap();
    // Start Readback at age 40 ms (just within ENABLE_FRESHEN_ENTRY_PF_MAX_AGE) so at read_wake
    // (+50 ms) J7 age is > 90 ms (triggers PreEnableRefresh after Readback).
    clock.advance(Duration::from_millis(40));
    bus.clear_log();
    bus.with(|s| s.motors[J7].mute_feedback = true);
    let mut p = d.begin_torque(true).unwrap();
    let read_wake = loop {
        match p {
            armd::driver::TorqueProgress::Pending { wake }
                if bus.tx_log().iter().any(|f| is_reg_read(f, 7, damiao::RID_CTRL_MODE)) && wake > clock.now() => break wake,
            armd::driver::TorqueProgress::Pending { .. } => {
                clock.advance(Duration::from_micros(500));
                p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
            }
            armd::driver::TorqueProgress::Done(_) => panic!("finished before readback"),
        }
    };
    let b = damiao::CTRL_MODE_POS_FORCE.to_le_bytes();
    let rb = CanFrame::new_standard(0x17, &[7, 0, damiao::REG_READ, damiao::RID_CTRL_MODE, b[0], b[1], b[2], b[3]]).unwrap();
    let to_pre = read_wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(1));
    clock.advance(to_pre);
    bus.with(|s| s.rx.push_back(rb));
    // Intervening read records timely CTRL_MODE=4 AND sets last_read_drained = true + fresh rx_empty_instant.
    d.read_joint_states().unwrap();
    // Now a pre-request J7 feedback frame sits unread in RX while J7 stays muted (never answers 0xCC).
    clock.advance(Duration::from_millis(1));
    assert_eq!(clock.now(), read_wake);
    // Advance another 15 ms past 100 ms so PreEnableRefresh is required even at read_wake.
    clock.advance(Duration::from_millis(15));
    bus.with(|s| {
        let pre_req = s.motors[J7].feedback_frame();
        s.rx.push_back(pre_req);
    });
    bus.clear_log();
    // poll_readback wakes at read_wake (expired_before_read == true -> skips RX drain) and enters
    // PreEnableRefresh with boundary = None (must NOT reuse earlier empty-queue boundary).
    let enter = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
    assert!(matches!(enter, armd::driver::TorqueProgress::Pending { .. }));
    assert!(!bus.tx_log().iter().any(is_j7_refresh), "reused stale pre-readback boundary without draining");
    // First refresh poll drains the pre-request J7 frame, establishes a brand-new boundary, then sends 0xCC.
    let ref_wake = match d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap() {
        armd::driver::TorqueProgress::Pending { wake } => wake,
        other => panic!("expected PreEnableRefresh pending after draining pre-request frame, got {other:?}"),
    };
    assert!(bus.tx_log().iter().any(is_j7_refresh), "expected 0xCC after establishing fresh boundary");
    // J7 is muted and never answers 0xCC -> must still fail closed at deadline.
    clock.advance(ref_wake.saturating_duration_since(clock.now()));
    let err = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap_err().to_string();
    assert!(err.contains("no fresh measured position for pre-enable hold"), "{err}");
    assert!(j7_commands(&bus.tx_log()).is_empty());
    assert!(!d.is_enabled());

    // 9. Multi-joint stray restore where J7 feedback is 99 ms old at begin_enable:
    //    live J7 freshens via 0xCC before restore and enables cleanly; muted J7 attempts 0xCC
    //    and fails closed during freshen without writing J7 CTRL_MODE.
    for mute_j7 in [false, true] {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&b601_limits(), clock.clone());
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = 0.1 * i as f32;
                // Put J1..J6 in MIT (mode 1) and J7 in POS_VEL (mode 2) so all 7 joints are stray.
                if i < J7 {
                    m.set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_MIT);
                }
            }
            s.motors[J7].q = -1.6;
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits()).unwrap()
            .with_gripper_pos_force(pf()).unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.read_joint_states().unwrap();
        clock.advance(Duration::from_millis(99));
        bus.with(|s| {
            s.tx_step = Duration::from_millis(1);
            s.motors[J7].mute_feedback = mute_j7;
        });
        bus.clear_log();
        if mute_j7 {
            let err = d.set_torque(true).unwrap_err().to_string();
            assert!(err.contains("joint 7") && err.contains("no fresh measured position"), "muted 99ms: {err}");
            assert!(bus.tx_log().iter().any(is_j7_refresh), "expected pre-restore freshen 0xCC attempt");
            assert!(!bus.tx_log().iter().any(|f| f.id == 0x7FF && f.data == reg_write(7, damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE)),
                "wrote J7 CTRL_MODE=4 without fresh refresh reply");
            assert!(j7_commands(&bus.tx_log()).is_empty());
            assert!(!d.is_enabled());
        } else {
            d.set_torque(true).expect("live J7 should freshen via 0xCC before multi-joint restore");
            assert!(d.is_enabled() && d.motor_current_cap().unwrap().active);
            let log = bus.tx_log();
            let refresh = log.iter().position(is_j7_refresh).expect("pre-restore J7 0xCC freshen");
            let j1_write = log.iter().position(|f| f.id == 0x7FF && f.data[0] == 1 && f.data[2] == damiao::REG_WRITE).expect("J1 write");
            let j7_write = log.iter().position(|f| f.id == 0x7FF && f.data == reg_write(7, damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE)).expect("J7 write");
            let hold = log.iter().position(|f| f.id == 0x307).expect("J7 hold");
            assert!(refresh < j1_write && j1_write < j7_write && j7_write < hold,
                "order refresh {refresh} < j1_write {j1_write} < j7_write {j7_write} < hold {hold}");
        }
    }
}

#[test]
fn enable_refresh_transmit_boundary_and_live_safety_veto() {
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};
    use armd::transport::{CanTransport, DriverClock, TransportError};

    #[derive(Clone)]
    struct RefreshProbeBus {
        inner: FakeBus,
        clock: MockClock,
        inject_on_wouldblock: Arc<Mutex<Option<CanFrame>>>,
        /// `(skip_empty_reads, frame, pre_tx_gap)`: on the `(skip_empty_reads + 1)`-th empty RX
        /// read, queue `(frame, Some(clock.now()))` into `timed_rx` and advance the clock by
        /// `pre_tx_gap` so the frame arrives after the final empty read and strictly before `tx_at`.
        inject_between_empty_and_tx: Arc<Mutex<Option<(usize, CanFrame, Duration)>>>,
        timed_rx: Arc<Mutex<VecDeque<(CanFrame, Option<std::time::Instant>)>>>,
        advance_schedule: Arc<Mutex<VecDeque<Duration>>>,
    }

    impl RefreshProbeBus {
        fn new(clock: MockClock) -> Self {
            Self {
                inner: FakeBus::with_clock(&b601_limits(), clock.clone()),
                clock,
                inject_on_wouldblock: Arc::new(Mutex::new(None)),
                inject_between_empty_and_tx: Arc::new(Mutex::new(None)),
                timed_rx: Arc::new(Mutex::new(VecDeque::new())),
                advance_schedule: Arc::new(Mutex::new(VecDeque::new())),
            }
        }
    }

    impl CanTransport for RefreshProbeBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> { self.inner.transmit(frame) }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.receive_timestamped().map(|(f, _)| f)
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
            if let Some(item) = self.timed_rx.lock().unwrap().pop_front() {
                if let Some(d) = self.advance_schedule.lock().unwrap().pop_front() {
                    if !d.is_zero() {
                        self.clock.advance(d);
                    }
                }
                return Ok(item);
            }
            match self.inner.receive_timestamped() {
                Ok((frame, ts)) => {
                    if let Some(d) = self.advance_schedule.lock().unwrap().pop_front() {
                        if !d.is_zero() {
                            self.clock.advance(d);
                        }
                    }
                    Ok((frame, ts))
                }
                Err(e @ (TransportError::Timeout | TransportError::WouldBlock)) => {
                    if let Some(injected) = self.inject_on_wouldblock.lock().unwrap().take() {
                        self.inner.with(|s| s.rx.push_back(injected));
                    }
                    let mut armed = self.inject_between_empty_and_tx.lock().unwrap();
                    if let Some((skip, frame, gap)) = armed.take() {
                        if skip == 0 {
                            let arrived_at = self.clock.now();
                            self.timed_rx.lock().unwrap().push_back((frame, Some(arrived_at)));
                            if !gap.is_zero() {
                                self.clock.advance(gap);
                            }
                        } else {
                            *armed = Some((skip - 1, frame, gap));
                        }
                    }
                    Err(e)
                }
                Err(e) => Err(e),
            }
        }
        fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
    }

    let make_probe_stale = |already_mode_4: bool| {
        let clock = MockClock::new();
        let bus = RefreshProbeBus::new(clock.clone());
        bus.inner.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() { m.q = 0.1 * i as f32; }
            s.motors[J7].q = -1.6;
            if already_mode_4 {
                s.motors[J7].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE);
            }
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits()).unwrap()
            .with_gripper_pos_force(pf()).unwrap();
        d.read_joint_states().unwrap();
        bus.inner.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        bus.inner.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.read_joint_states().unwrap();
        clock.advance(Duration::from_millis(120));
        bus.inner.clear_log();
        (d, bus, clock)
    };

    // (a) Pre-transmit reply queued after caller's empty-queue drain and BEFORE 0xCC transmit,
    //     while J7 is muted so it never answers 0xCC: both RefreshBeforeRestore and
    //     PreEnableRefresh must reject it and emit neither mode-write nor hold/enable.
    {
        // a1. RefreshBeforeRestore
        let (mut d, bus, clock) = make_probe_stale(false);
        let pre_tx_j7 = bus.inner.with(|s| {
            s.motors[J7].mute_feedback = true;
            s.motors[J7].feedback_frame()
        });
        *bus.inject_on_wouldblock.lock().unwrap() = Some(pre_tx_j7);
        let p = d.begin_torque(true).unwrap();
        assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
        assert!(bus.inner.tx_log().iter().any(is_j7_refresh), "expected 0xCC transmit");
        let wake = match d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap() {
            armd::driver::TorqueProgress::Pending { wake } => wake,
            other => panic!("expected RefreshBeforeRestore pending wake, got {other:?}"),
        };
        assert!(wake > clock.now());
        clock.advance(wake.saturating_duration_since(clock.now()));
        let err = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap_err().to_string();
        assert!(err.contains("no fresh measured position"), "{err}");
        let log = bus.inner.tx_log();
        assert!(!log.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE));
        assert!(j7_commands(&log).is_empty());
        assert!(!log.iter().any(|f| f.data == damiao::CMD_ENABLE));
        assert!(!d.is_enabled());

        // a2. PreEnableRefresh (start Readback at age 40 ms so advancing 50 ms crosses >90 ms margin before readback completes)
        let (mut d, bus, clock) = make_probe_stale(true);
        bus.inner.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.read_joint_states().unwrap();
        clock.advance(Duration::from_millis(40));
        bus.inner.clear_log();
        bus.inner.with(|s| s.motors[J7].mute_feedback = true);
        let _ = d.begin_torque(true).unwrap();
        while !bus.inner.tx_log().iter().any(|f| is_reg_read(f, 7, damiao::RID_CTRL_MODE)) {
            clock.advance(Duration::from_micros(500));
            let p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
        }
        let b = damiao::CTRL_MODE_POS_FORCE.to_le_bytes();
        let rb = CanFrame::new_standard(0x17, &[7, 0, damiao::REG_READ, damiao::RID_CTRL_MODE, b[0], b[1], b[2], b[3]]).unwrap();
        let pre_tx_j7 = bus.inner.with(|s| {
            s.rx.push_back(rb);
            s.motors[J7].feedback_frame()
        });
        // Arm injection on the WouldBlock right after poll_readback drains the REG_READ reply,
        // so the frame sits in RX right before start_feedback_refresh transmits 0xCC.
        *bus.inject_on_wouldblock.lock().unwrap() = Some(pre_tx_j7);
        // Advance J7 past 85 ms readback margin while staying strictly inside the 50 ms readback window.
        clock.advance(Duration::from_millis(46));
        assert!(matches!(d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap(), armd::driver::TorqueProgress::Pending { .. }));
        assert!(bus.inner.tx_log().iter().any(is_j7_refresh), "expected 0xCC transmit");
        assert!(j7_commands(&bus.inner.tx_log()).is_empty());
        let ref_wake = match d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap() {
            armd::driver::TorqueProgress::Pending { wake } => wake,
            other => panic!("expected PreEnableRefresh pending wake, got {other:?}"),
        };
        assert!(ref_wake > clock.now());
        clock.advance(ref_wake.saturating_duration_since(clock.now()));
        let err = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap_err().to_string();
        assert!(err.contains("no fresh measured position for pre-enable hold"), "{err}");
        let log = bus.inner.tx_log();
        assert!(j7_commands(&log).is_empty());
        assert!(!log.iter().any(|f| f.data == damiao::CMD_ENABLE));
        assert!(!d.is_enabled());
    }

    // (a3) Reply arriving AFTER the final pre-transmit empty read (`drain_rx_for_boundary`'s
    //      `WouldBlock`) and BEFORE `transmit(0xCC)`: it is dequeued post-transmit with a
    //      post-transmit sequence number (`seq > boundary`), yet MUST be rejected because its
    //      receive time precedes `tx_at`, in both RefreshBeforeRestore and PreEnableRefresh.
    for already_mode_4 in [false, true] {
        let (mut d, bus, clock) = make_probe_stale(already_mode_4);
        let pre_tx_j7 = bus.inner.with(|s| {
            s.motors[J7].mute_feedback = true;
            s.motors[J7].q = -1.35;
            s.motors[J7].feedback_frame()
        });
        let seq_before_poll = if already_mode_4 {
            bus.inner.with(|s| {
                s.motors[J7].mute_feedback = false;
                s.push_all_feedback();
            });
            d.read_joint_states().unwrap();
            d.read_joint_states().unwrap();
            bus.inner.with(|s| s.motors[J7].mute_feedback = true);
            clock.advance(Duration::from_millis(40));
            bus.inner.clear_log();
            let _ = d.begin_torque(true).unwrap();
            while !bus.inner.tx_log().iter().any(|f| is_reg_read(f, 7, damiao::RID_CTRL_MODE)) {
                clock.advance(Duration::from_micros(500));
                let p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
                assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            }
            let b = damiao::CTRL_MODE_POS_FORCE.to_le_bytes();
            let rb = CanFrame::new_standard(0x17, &[7, 0, damiao::REG_READ, damiao::RID_CTRL_MODE, b[0], b[1], b[2], b[3]]).unwrap();
            bus.inner.with(|s| s.rx.push_back(rb));
            // Empty read #0 = poll_readback's receive_feedback; empty read #1 = drain_rx_for_boundary
            // right before 0xCC transmit.
            *bus.inject_between_empty_and_tx.lock().unwrap() = Some((1, pre_tx_j7, Duration::from_micros(100)));
            clock.advance(Duration::from_millis(46));
            assert!(matches!(d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap(), armd::driver::TorqueProgress::Pending { .. }));
            assert!(bus.inner.tx_log().iter().any(is_j7_refresh), "expected 0xCC transmit");
            d.feedback_seqs()[J7]
        } else {
            // Empty read #0 = drain_rx_before_command; empty read #1 = drain_rx_for_boundary
            // right before 0xCC transmit.
            *bus.inject_between_empty_and_tx.lock().unwrap() = Some((1, pre_tx_j7, Duration::from_micros(100)));
            let p = d.begin_torque(true).unwrap();
            assert!(matches!(p, armd::driver::TorqueProgress::Pending { .. }));
            assert!(bus.inner.tx_log().iter().any(is_j7_refresh), "expected 0xCC transmit");
            d.feedback_seqs()[J7]
        };
        assert_eq!(bus.timed_rx.lock().unwrap().len(), 1,
            "already_mode_4={already_mode_4}: pre-tx reply must still sit unread after 0xCC transmit");
        let wake = match d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap() {
            armd::driver::TorqueProgress::Pending { wake } => wake,
            other => panic!("already_mode_4={already_mode_4}: pre-tx reply was accepted! got {other:?}"),
        };
        assert_eq!(d.feedback_seqs()[J7], seq_before_poll.wrapping_add(1),
            "already_mode_4={already_mode_4}: pre-tx reply must have been dequeued post-transmit");
        assert!(wake > clock.now());
        clock.advance(wake.saturating_duration_since(clock.now()));
        let err = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap_err().to_string();
        assert!(err.contains("no fresh measured position"), "{err}");
        let log = bus.inner.tx_log();
        if !already_mode_4 {
            assert!(!log.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE));
        }
        assert!(j7_commands(&log).is_empty());
        assert!(!log.iter().any(|f| f.data == damiao::CMD_ENABLE));
        assert!(!d.is_enabled());
    }

    // Helper to drive `d` into active refresh (`RefreshBeforeRestore` or `PreEnableRefresh`) with `0xCC` sent.
    let drive_to_refresh = |already_mode_4: bool| {
        let (mut d, bus, clock) = make_probe_stale(already_mode_4);
        bus.inner.with(|s| s.motors[J7].mute_feedback = true);
        let mut p = d.begin_torque(true).unwrap();
        let wake = loop {
            match p {
                armd::driver::TorqueProgress::Pending { wake }
                    if bus.inner.tx_log().iter().any(is_j7_refresh) && wake > clock.now() => break wake,
                armd::driver::TorqueProgress::Pending { .. } => {
                    clock.advance(Duration::from_micros(500));
                    p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
                }
                armd::driver::TorqueProgress::Done(_) => panic!("finished before refresh"),
            }
        };
        (d, bus, clock, wake)
    };

    // (b) Timely reply (deadline - 1 ms) followed in the SAME receive_feedback pass by a newer
    //     stationary torque-off reply (deadline + 1 ms, state 0): both RefreshBeforeRestore and
    //     PreEnableRefresh accept and enable, and the 0x307 pre-enable hold uses the newest
    //     fresh validated stationary position (-1.2), not the older -1.6 sample.
    for already_mode_4 in [false, true] {
        let (mut d, bus, clock, wake) = drive_to_refresh(already_mode_4);
        let to_mid = wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(20));
        clock.advance(to_mid);
        d.read_joint_states().unwrap();
        clock.advance(wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(1)));
        bus.inner.with(|s| {
            s.motors[J7].mute_feedback = false;
            s.motors[J7].q = -1.6;
            let f1 = s.motors[J7].feedback_frame();
            s.motors[J7].q = -1.2;
            let f2 = s.motors[J7].feedback_frame();
            s.rx.push_back(f1);
            s.rx.push_back(f2);
        });
        *bus.advance_schedule.lock().unwrap() = VecDeque::from([Duration::ZERO, Duration::from_millis(2)]);
        let mut p = d.poll_torque(clock.now() + Duration::from_millis(10))
            .unwrap_or_else(|e| panic!("already_mode_4={already_mode_4}: same-pass benign late frame failed: {e}"));
        while let armd::driver::TorqueProgress::Pending { .. } = p {
            clock.advance(Duration::from_micros(500));
            p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
        }
        assert!(d.is_enabled() && d.motor_current_cap().unwrap().active, "already_mode_4={already_mode_4}");
        let log = bus.inner.tx_log();
        let hold = log.iter().position(|f| f.id == 0x307).expect("0x307 hold");
        let enable = log.iter().position(|f| f.id == 7 && f.data == damiao::CMD_ENABLE).expect("CMD_ENABLE");
        assert!(hold < enable);
        if already_mode_4 {
            let hold_f = log[hold];
            let hold_pos = f32::from_le_bytes([hold_f.data[0], hold_f.data[1], hold_f.data[2], hold_f.data[3]]);
            let hold_vel = u16::from_le_bytes([hold_f.data[4], hold_f.data[5]]);
            assert!((hold_pos - (-1.2)).abs() < 1e-3, "expected newest validated hold position -1.2, got {hold_pos}");
            assert_eq!(hold_vel, 0, "pre-enable hold must be zero-velocity Hold (vel_raw=0), got {hold_vel}");
        }
    }

    // (b2) Unsafe timely reply (moving v=0.5, enabled state=1, or fault state=0x08) followed in
    //      the SAME receive_feedback pass by a benign late reply (v=0.0, state=0): both
    //      RefreshBeforeRestore and PreEnableRefresh must fail closed with NO mode-write, hold, or enable.
    for already_mode_4 in [false, true] {
        for (label, v, st_ovr) in [
            ("moving", 0.5_f32, None),
            ("state_1", 0.0_f32, Some(1u8)),
            ("fault_0x08", 0.0_f32, Some(0x08u8)),
        ] {
            let (mut d, bus, clock, wake) = drive_to_refresh(already_mode_4);
            clock.advance(wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(1)));
            bus.inner.with(|s| {
                s.motors[J7].mute_feedback = false;
                s.motors[J7].v = v;
                s.motors[J7].state_override = st_ovr;
                let unsafe_timely = s.motors[J7].feedback_frame();
                s.motors[J7].v = 0.0;
                s.motors[J7].state_override = None;
                let safe_late = s.motors[J7].feedback_frame();
                s.rx.push_back(unsafe_timely);
                s.rx.push_back(safe_late);
            });
            bus.inner.clear_log();
            *bus.advance_schedule.lock().unwrap() = VecDeque::from([Duration::ZERO, Duration::from_millis(2)]);
            let err = d.poll_torque(clock.now() + Duration::from_millis(10))
                .expect_err(&format!("already_mode_4={already_mode_4} unsafe-timely/safe-late {label} must veto"))
                .to_string();
            assert!(!err.is_empty());
            let log = bus.inner.tx_log();
            if !already_mode_4 {
                assert!(!log.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE),
                    "{label} wrote CTRL_MODE");
            }
            assert!(j7_commands(&log).is_empty(), "already_mode_4={already_mode_4} {label} sent hold: {log:?}");
            assert!(!log.iter().any(|f| f.data == damiao::CMD_ENABLE),
                "already_mode_4={already_mode_4} {label} sent CMD_ENABLE");
            assert!(!d.is_enabled());
        }
    }

    // (c1) Timely reply followed in the SAME receive_feedback pass by an UNSAFE late reply
    //      (moving v=0.5, enabled state=1, or fault state=0x08): both RefreshBeforeRestore and
    //      PreEnableRefresh veto and emit neither mode-write nor 0x307 hold nor CMD_ENABLE.
    for already_mode_4 in [false, true] {
        for (label, v, st_ovr) in [
            ("moving", 0.5_f32, None),
            ("state_1", 0.0_f32, Some(1u8)),
            ("fault_0x08", 0.0_f32, Some(0x08u8)),
        ] {
            let (mut d, bus, clock, wake) = drive_to_refresh(already_mode_4);
            clock.advance(wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(1)));
            bus.inner.with(|s| {
                s.motors[J7].mute_feedback = false;
                let safe = s.motors[J7].feedback_frame();
                s.motors[J7].v = v;
                s.motors[J7].state_override = st_ovr;
                let unsafe_f = s.motors[J7].feedback_frame();
                s.rx.push_back(safe);
                s.rx.push_back(unsafe_f);
            });
            bus.inner.clear_log();
            *bus.advance_schedule.lock().unwrap() = VecDeque::from([Duration::ZERO, Duration::from_millis(2)]);
            let err = d.poll_torque(clock.now() + Duration::from_millis(10))
                .expect_err(&format!("already_mode_4={already_mode_4} {label} should veto enable"))
                .to_string();
            assert!(!err.is_empty());
            let log = bus.inner.tx_log();
            if !already_mode_4 {
                assert!(!log.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE),
                    "{label} wrote CTRL_MODE");
            }
            assert!(j7_commands(&log).is_empty(), "already_mode_4={already_mode_4} {label} sent hold: {log:?}");
            assert!(!log.iter().any(|f| f.data == damiao::CMD_ENABLE),
                "already_mode_4={already_mode_4} {label} sent CMD_ENABLE");
            assert!(!d.is_enabled());
        }
    }

    // (c2) Direct readback path (already_mode_4 = true, fresh J7 feedback, no refresh needed)
    //      with unsafe live telemetry (moving v=0.5, state 1, or fault 0x08) must veto before
    //      0x307 hold or CMD_ENABLE.
    for (label, v, st_ovr, expect_substr) in [
        ("moving", 0.5_f32, None, "still false"),
        ("state_1", 0.0_f32, Some(1u8), "torque off false"),
        ("fault_0x08", 0.0_f32, Some(0x08u8), "status 8"),
    ] {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&b601_limits(), clock.clone());
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() { m.q = 0.1 * i as f32; }
            s.motors[J7].q = -1.6;
            s.motors[J7].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE);
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits()).unwrap()
            .with_gripper_pos_force(pf()).unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        bus.with(|s| {
            s.motors[J7].v = v;
            s.motors[J7].state_override = st_ovr;
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();
        bus.clear_log();
        let err = d.set_torque(true).unwrap_err().to_string();
        assert!(err.contains("pre-enable hold refused: needs stationary torque-off feedback"), "{label}: {err}");
        assert!(err.contains(expect_substr), "{label}: {err}");
        let log = bus.tx_log();
        assert!(j7_commands(&log).is_empty(), "{label} emitted 0x307 hold: {log:?}");
        assert!(!log.iter().any(|f| f.data == damiao::CMD_ENABLE), "{label} emitted CMD_ENABLE");
        assert!(!d.is_enabled());
    }

    // (d) Healthy reply first dequeued at the exact expiry wake (no prior poll / read_joint_states):
    //     - When its receive time is strictly before the deadline (`wake - 1 ms`), one bounded RX
    //       drain at the expiry wake accepts it and enables cleanly in both phases.
    //     - Negative control: a late reply first dequeued at the expiry wake with receive time
    //       at the deadline (`wake`) is rejected fail-closed.
    for already_mode_4 in [false, true] {
        // d1. Timely reply (rx_at = wake - 1 ms) first dequeued at expiry wake -> accepted.
        let (mut d, bus, clock, wake) = drive_to_refresh(already_mode_4);
        let to_mid = wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(20));
        clock.advance(to_mid);
        d.read_joint_states().unwrap();
        let to_pre = wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(1));
        clock.advance(to_pre);
        let timely_rx_at = clock.now();
        let timely_frame = bus.inner.with(|s| {
            s.motors[J7].mute_feedback = false;
            s.motors[J7].q = -1.45;
            s.motors[J7].feedback_frame()
        });
        bus.timed_rx.lock().unwrap().push_back((timely_frame, Some(timely_rx_at)));
        // Advance directly to expiry wake WITHOUT calling read_joint_states() beforehand.
        clock.advance(Duration::from_millis(1));
        assert_eq!(clock.now(), wake);
        let mut p = d.poll_torque(clock.now() + Duration::from_millis(5))
            .unwrap_or_else(|e| panic!("already_mode_4={already_mode_4}: timely reply first dequeued at expiry wake timed out: {e}"));
        while let armd::driver::TorqueProgress::Pending { .. } = p {
            clock.advance(Duration::from_micros(500));
            p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
        }
        assert!(d.is_enabled() && d.motor_current_cap().unwrap().active, "already_mode_4={already_mode_4}");

        // d2. Late reply (rx_at == wake == deadline) first dequeued at expiry wake -> rejected.
        let (mut d, bus, clock, wake) = drive_to_refresh(already_mode_4);
        let to_mid = wake.saturating_duration_since(clock.now()).saturating_sub(Duration::from_millis(20));
        clock.advance(to_mid);
        d.read_joint_states().unwrap();
        clock.advance(wake.saturating_duration_since(clock.now()));
        assert_eq!(clock.now(), wake);
        let late_frame = bus.inner.with(|s| {
            s.motors[J7].mute_feedback = false;
            s.motors[J7].feedback_frame()
        });
        bus.timed_rx.lock().unwrap().push_back((late_frame, Some(wake)));
        let err = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap_err().to_string();
        assert!(err.contains("no fresh measured position"), "{err}");
        assert!(!d.is_enabled());
    }
}
