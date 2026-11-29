
#[test]
fn production_damiao_operations_under_latched_estop_table() {
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Outcome {
        RefusedZeroTx,
        AllowedTx,
    }

    let latch_driver = |d: &mut DamiaoArmDriver<VirtualBus>| {
        // Applied, latched E-stop: requested == applied == 1 (!pending), abort_flag == true.
        let req = Arc::new(AtomicU64::new(1));
        let app = Arc::new(AtomicU64::new(1));
        d.set_estop_gate(EstopGate::new(req, app));
        d.set_abort_flag(Arc::new(AtomicBool::new(true)));
    };

    let disabled_confirmed_driver = || {
        let (mut d, bus, clock) = enabled_driver();
        d.set_torque(false).expect("disable before test");
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        assert_eq!(d.enable_state(), armd::driver::EnableState::Disabled);
        (d, bus, clock)
    };

    type CaseFn = fn(
        &dyn Fn(&mut DamiaoArmDriver<VirtualBus>),
        &dyn Fn() -> (DamiaoArmDriver<VirtualBus>, VirtualBus, MockClock),
    ) -> (bool, Vec<CanFrame>);

    // Declarative table over every production public `DamiaoArmDriver` / `ArmDriver` operation
    // that can emit CAN frames, exercised under a latched E-stop (no synthetic `send()` calls).
    let table: &[(&str, Outcome, CaseFn, fn(&[CanFrame]))] = &[
        (
            "write_joint_targets",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                latch(&mut d);
                bus.clear();
                let res = d.write_joint_targets(&targets_const(0.2));
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "write_joint_targets_bounded (unfenced)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                latch(&mut d);
                bus.clear();
                let res = d.write_joint_targets_bounded(&targets_const(0.2));
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "write_joint_targets_bounded (fenced MIT)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                let mut modes = [JointMode::Position; 7];
                modes[3] = JointMode::Mit;
                d.set_joint_modes_confirmed(&modes, &targets_const(0.0)).unwrap();
                d.set_mit_deadline_fence(Some(ms(45)), ms(250));
                latch(&mut d);
                bus.clear();
                let res = d.write_joint_targets_bounded(&targets_const(0.2));
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                assert!(d.mit_fence_trip().is_some(), "fenced MIT under latched E-stop must trip fence");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "drain_pending_tx (deferred targets queued before latch)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                d.set_tx_budget(TxBudget { max_frames: 4, max_duration: ms(5), frame_max_age: ms(45) });
                assert_eq!(
                    d.write_joint_targets_bounded(&targets_const(0.25)).unwrap(),
                    TxBatchOutcome::Deferred { pending: 3 }
                );
                latch(&mut d);
                bus.clear();
                d.begin_tx_tick();
                let res = d.drain_pending_tx();
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                assert_eq!(d.pending_tx_len(), 0, "latched drain must drop staged frames");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "begin_torque(true)",
            Outcome::RefusedZeroTx,
            |latch, mk_dis| {
                let (mut d, bus, _) = mk_dis();
                latch(&mut d);
                bus.clear();
                let res = d.begin_torque(true);
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "begin_torque_budgeted(true, 16)",
            Outcome::RefusedZeroTx,
            |latch, mk_dis| {
                let (mut d, bus, _) = mk_dis();
                latch(&mut d);
                bus.clear();
                let res = d.begin_torque_budgeted(true, 16);
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "set_joint_modes (forward PosVel->MIT)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                latch(&mut d);
                bus.clear();
                let mut modes = [JointMode::Position; 7];
                modes[3] = JointMode::Mit;
                let res = d.set_joint_modes(&modes, &targets_const(0.0));
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "set_joint_modes (rollback MIT->PosVel, fresh feedback)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                let mut modes = [JointMode::Position; 7];
                modes[3] = JointMode::Mit;
                d.set_joint_modes(&modes, &targets_const(0.0)).unwrap();
                latch(&mut d);
                d.read_joint_states().unwrap();
                bus.with(|s| s.push_all_feedback());
                d.read_joint_states().unwrap();
                bus.clear();
                let res = d.set_joint_modes(&[JointMode::Position; 7], &targets_const(0.0));
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "set_joint_modes_confirmed (forward PosVel->MIT)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                latch(&mut d);
                bus.clear();
                let mut modes = [JointMode::Position; 7];
                modes[3] = JointMode::Mit;
                let res = d.set_joint_modes_confirmed(&modes, &targets_const(0.0));
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "set_joint_modes_confirmed (rollback MIT->PosVel, fresh feedback)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                let mut modes = [JointMode::Position; 7];
                modes[3] = JointMode::Mit;
                d.set_joint_modes_confirmed(&modes, &targets_const(0.0)).unwrap();
                latch(&mut d);
                d.read_joint_states().unwrap();
                bus.with(|s| s.push_all_feedback());
                d.read_joint_states().unwrap();
                bus.clear();
                let res = d.set_joint_modes_confirmed(&[JointMode::Position; 7], &targets_const(0.0));
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "set_zero_position",
            Outcome::RefusedZeroTx,
            |latch, mk_dis| {
                let (mut d, bus, _) = mk_dis();
                latch(&mut d);
                bus.clear();
                let res = d.set_zero_position(0);
                assert!(res.as_ref().is_err_and(is_estop_inhibited), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "commission_motor_timeout",
            Outcome::RefusedZeroTx,
            |latch, mk_dis| {
                let (mut d, bus, _) = mk_dis();
                latch(&mut d);
                bus.clear();
                let res = d.commission_motor_timeout(&[0], 2000);
                assert!(
                    res.as_ref().is_err_and(|e| is_estop_inhibited(&e.error)),
                    "{res:?}"
                );
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "read_joint_states (50 ms recovery window)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, clock) = enabled_driver();
                latch(&mut d);
                clock.advance(ms(50)); // >= 45 ms recovery, < 100 ms refresh
                bus.clear();
                let res = d.read_joint_states();
                assert!(res.is_ok(), "{res:?}");
                // Recovery TX is refused while latched (0 frames transmitted).
                (false, bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "recovery must emit 0 frames while latched: {tx:?}"),
        ),
        (
            "write_estop_hold (stale feedback > 100 ms)",
            Outcome::RefusedZeroTx,
            |latch, _| {
                let (mut d, bus, clock) = enabled_driver();
                latch(&mut d);
                clock.advance(ms(120));
                bus.clear();
                let res = d.write_estop_hold(&targets_const(0.5));
                assert!(res.is_err(), "stale write_estop_hold must fail closed: {res:?}");
                (res.is_ok(), bus.with(|s| s.tx_log.clone()))
            },
            |tx| assert!(tx.is_empty(), "{tx:?}"),
        ),
        (
            "write_estop_hold (fresh feedback <= 100 ms)",
            Outcome::AllowedTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                latch(&mut d);
                d.read_joint_states().unwrap();
                bus.with(|s| {
                    s.motors[0].2 = 0.33;
                    s.push_all_feedback();
                });
                d.read_joint_states().unwrap();
                bus.clear();
                let res = d.write_estop_hold(&targets_const(1.9));
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 7, "expected 7 stationary hold frames: {tx:?}");
                assert!(
                    tx.iter().all(|f| (0x101..=0x107).contains(&f.id)),
                    "expected POS_VEL hold frames only (0 CTRL_MODE): {tx:?}"
                );
                let j1_pos = f32::from_le_bytes([tx[0].data[0], tx[0].data[1], tx[0].data[2], tx[0].data[3]]);
                assert!((j1_pos - 0.33).abs() < 1e-3, "expected fresh measured ~0.33, got {j1_pos}");
            },
        ),
        (
            "read_joint_states (120 ms 0xCC refresh window)",
            Outcome::AllowedTx,
            |latch, mk_dis| {
                let (mut d, bus, clock) = mk_dis();
                latch(&mut d);
                clock.advance(ms(120));
                bus.clear();
                let res = d.read_joint_states();
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 1, "expected at most 1 refresh frame per tick: {tx:?}");
                assert!(
                    tx.iter().all(|f| f.id == 0x7FF && f.data[2] == 0xCC),
                    "expected read-only 0xCC refresh frames only: {tx:?}"
                );
            },
        ),
        (
            "mit_fresh_status",
            Outcome::AllowedTx,
            |latch, mk_dis| {
                let (mut d, bus, _) = mk_dis();
                latch(&mut d);
                bus.clear();
                let res = d.mit_fresh_status();
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 7, "expected 7 status poll frames: {tx:?}");
                assert!(
                    tx.iter().all(|f| f.id == 0x7FF && f.data[2] == 0xCC),
                    "expected read-only 0xCC frames only: {tx:?}"
                );
            },
        ),
        (
            "read_motor_identity",
            Outcome::AllowedTx,
            |latch, mk_dis| {
                let (mut d, bus, _) = mk_dis();
                latch(&mut d);
                bus.clear();
                let res = d.read_motor_identity(&[0]);
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 8, "expected 8 identity register reads: {tx:?}");
                assert!(
                    tx.iter().all(|f| f.id == 0x7FF && f.data[2] == damiao::REG_READ),
                    "expected read-only REG_READ frames only: {tx:?}"
                );
            },
        ),
        (
            "check_mapping_ranges",
            Outcome::AllowedTx,
            |latch, mk_dis| {
                let (mut d, bus, _) = mk_dis();
                latch(&mut d);
                bus.clear();
                let _ = d.check_mapping_ranges();
                (true, bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 28, "expected 4 register reads x 7 motors: {tx:?}");
                assert!(
                    tx.iter().all(|f| f.id == 0x7FF && f.data[2] == damiao::REG_READ),
                    "expected read-only REG_READ frames only: {tx:?}"
                );
            },
        ),
        (
            "clear_fault",
            Outcome::AllowedTx,
            |latch, mk_dis| {
                let (mut d, bus, _) = mk_dis();
                bus.with(|s| {
                    s.motor_faults[2] = 0x0A;
                    s.push_all_feedback();
                });
                d.read_joint_states().unwrap();
                latch(&mut d);
                bus.clear();
                let res = d.clear_fault();
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 7, "expected 7 CMD_CLEAR_FAULTS frames: {tx:?}");
                assert!(
                    tx.iter().all(|f| f.data == damiao::CMD_CLEAR_FAULTS),
                    "expected CMD_CLEAR_FAULTS frames only: {tx:?}"
                );
            },
        ),
        (
            "clear_fault_budgeted",
            Outcome::AllowedTx,
            |latch, mk_dis| {
                let (mut d, bus, clock) = mk_dis();
                bus.with(|s| {
                    s.motor_faults[2] = 0x0A;
                    s.push_all_feedback();
                });
                d.read_joint_states().unwrap();
                latch(&mut d);
                bus.clear();
                let res = d.clear_fault_budgeted(clock.now() + ms(10));
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 7, "expected 7 CMD_CLEAR_FAULTS frames: {tx:?}");
                assert!(
                    tx.iter().all(|f| f.data == damiao::CMD_CLEAR_FAULTS),
                    "expected CMD_CLEAR_FAULTS frames only: {tx:?}"
                );
            },
        ),
        (
            "mit_expiry_recover",
            Outcome::AllowedTx,
            |latch, _| {
                let (mut d, bus, _) = enabled_driver();
                bus.with(|s| {
                    s.motor_faults[3] = 0x0E;
                    s.push_all_feedback();
                });
                d.read_joint_states().unwrap();
                latch(&mut d);
                bus.clear();
                let res = d.mit_expiry_recover();
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert!(
                    tx.iter().any(|f| f.id == 4 && f.data == damiao::CMD_CLEAR_FAULTS),
                    "expected CMD_CLEAR_FAULTS for faulted J4: {tx:?}"
                );
                assert_eq!(
                    tx.iter().filter(|f| f.data == damiao::CMD_DISABLE).count(),
                    7 * usize::from(armd::driver::DAMIAO_DISABLE_REPEATS),
                    "expected 21 CMD_DISABLE frames: {tx:?}"
                );
                assert!(
                    tx.iter().all(|f| {
                        f.data == damiao::CMD_CLEAR_FAULTS
                            || f.data == damiao::CMD_DISABLE
                            || (f.id == 0x7FF && f.data[2] == 0xCC)
                    }),
                    "mit_expiry_recover must only transmit CMD_CLEAR_FAULTS, CMD_DISABLE, and read-only 0xCC status probes: {tx:?}"
                );
            },
        ),
        (
            "begin_torque(false)",
            Outcome::AllowedTx,
            |latch, _| {
                let (mut d, bus, clock) = enabled_driver();
                for i in 0..3 {
                    if i > 0 {
                        clock.advance(ms(11));
                    }
                    bus.with(|s| s.push_all_feedback());
                    d.read_joint_states().unwrap();
                }
                latch(&mut d);
                bus.clear();
                let res = d.begin_torque(false);
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 7, "expected 7 CMD_DISABLE frames: {tx:?}");
                assert!(tx.iter().all(|f| f.data == damiao::CMD_DISABLE), "{tx:?}");
            },
        ),
        (
            "begin_torque_budgeted(false, 16)",
            Outcome::AllowedTx,
            |latch, _| {
                let (mut d, bus, clock) = enabled_driver();
                for i in 0..3 {
                    if i > 0 {
                        clock.advance(ms(11));
                    }
                    bus.with(|s| s.push_all_feedback());
                    d.read_joint_states().unwrap();
                }
                latch(&mut d);
                bus.clear();
                let res = d.begin_torque_budgeted(false, 16);
                assert!(res.is_ok(), "{res:?}");
                (res.is_ok(), bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 7, "expected 7 CMD_DISABLE frames: {tx:?}");
                assert!(tx.iter().all(|f| f.data == damiao::CMD_DISABLE), "{tx:?}");
            },
        ),
        (
            "panic_disable_step",
            Outcome::AllowedTx,
            |latch, _| {
                let (mut d, bus, clock) = enabled_driver();
                latch(&mut d);
                bus.clear();
                let _ = d.panic_disable_step(true, clock.now() + ms(10));
                (true, bus.with(|s| s.tx_accepted.clone()))
            },
            |tx| {
                assert_eq!(tx.len(), 7, "expected 7 CMD_DISABLE frames: {tx:?}");
                assert!(tx.iter().all(|f| f.data == damiao::CMD_DISABLE), "{tx:?}");
            },
        ),
    ];

    let mut refused_checked = 0usize;
    let mut allowed_checked = 0usize;
    for &(name, expected, run, verify_tx) in table {
        let (ok, tx) = run(&latch_driver, &disabled_confirmed_driver);
        match expected {
            Outcome::RefusedZeroTx => {
                assert!(!ok, "production op `{name}` must refuse/emit no TX while E-stop is latched");
                assert!(tx.is_empty(), "production op `{name}` transmitted while latched: {tx:?}");
                refused_checked += 1;
            }
            Outcome::AllowedTx => {
                assert!(ok, "production op `{name}` must succeed while E-stop is latched");
                assert!(!tx.is_empty(), "production op `{name}` expected TX while latched");
                allowed_checked += 1;
            }
        }
        verify_tx(&tx);
    }
    assert_eq!(refused_checked + allowed_checked, table.len());
    assert_eq!(table.len(), 25, "expected all 25 production Damiao TX operations verified");
}

/// Major 3 (part 1): Tick cutoff elapsing between Step 2 and Step 5 (during `build`) must refuse
/// frame submission (`Deferred`) with 0 CAN frames transmitted.
#[test]
fn cutoff_elapsing_during_send_build_refuses_submission_without_transmitting() {
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    struct JumpingClock {
        inner: MockClock,
        armed: Arc<AtomicBool>,
        calls: Arc<AtomicUsize>,
        jump_on_call: usize,
        jump_by: Duration,
    }
    impl DriverClock for JumpingClock {
        fn clock_id(&self) -> u64 { self.inner.clock_id() }
        fn now(&self) -> std::time::Instant {
            if self.armed.load(Ordering::SeqCst) {
                let n = self.calls.fetch_add(1, Ordering::SeqCst) + 1;
                if n == self.jump_on_call {
                    self.inner.advance(self.jump_by);
                }
            }
            self.inner.now()
        }
        fn sleep(&self, d: Duration) { self.inner.sleep(d); }
        fn yield_now(&self) { self.inner.yield_now(); }
    }

    struct CustomClockBus {
        inner: VirtualBus,
        clock: Arc<dyn DriverClock>,
    }
    impl CanTransport for CustomClockBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(Arc::clone(&self.clock)) }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> { self.inner.transmit(frame) }
        fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> { self.inner.receive_timestamped() }
        fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
        fn supports_bounded_flush(&self) -> bool { true }
        fn flush_is_noop(&self) -> bool { true }
        fn supports_nonblocking_rt(&self) -> bool { true }
    }

    let limits = b601_limits();
    let (vbus, base_clock) = VirtualBus::new(&limits);
    let armed = Arc::new(AtomicBool::new(false));
    let calls = Arc::new(AtomicUsize::new(0));
    // During `write_joint_targets_bounded` on an empty queue:
    //   1: drop_stale -> now
    //   2: batch_ts -> now
    //   3: ensure_tx_pass -> now (deadline = t0 + 10 ms)
    //   4: send Step 1 deadline check -> now
    //   5: send Step 2 can_start_tick_tx -> now (still < deadline!)
    //   6: send Step 5 deadline check -> now (still < deadline, or jumps to +10 ms right here!)
    //   7: send Step 5 can_start_tick_tx -> now (>= deadline -> Deferred, 0 frames sent!)
    // Test every jump call index in 4..=7: calls 4..=5 trip Step 2, calls 6..=7 trip Step 5
    // (after `build`, immediately before `can.transmit`), and NONE may transmit any frame.
    let mut hit_post_step2_deferral = false;
    for jump_on_call in 4..=7 {
        armed.store(false, Ordering::SeqCst);
        calls.store(0, Ordering::SeqCst);
        let jclock: Arc<dyn DriverClock> = Arc::new(JumpingClock {
            inner: base_clock.clone(),
            armed: Arc::clone(&armed),
            calls: Arc::clone(&calls),
            jump_on_call,
            jump_by: ms(10),
        });
        let bus = CustomClockBus { inner: vbus.clone(), clock: jclock };
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits.clone())
            .unwrap()
            .with_tx_budget(TxBudget {
                max_frames: 16,
                max_duration: ms(10),
                frame_max_age: ms(45),
            });
        vbus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.set_torque(true).unwrap();
        vbus.clear();
        d.begin_tx_tick();
        armed.store(true, Ordering::SeqCst);
        let out = d.write_joint_targets_bounded(&targets_const(0.1)).unwrap();
        armed.store(false, Ordering::SeqCst);
        assert_eq!(
            out,
            TxBatchOutcome::Deferred { pending: 7 },
            "jump_on_call={jump_on_call}: cutoff elapsed before transmit must defer all 7 frames"
        );
        assert!(
            vbus.with(|s| s.tx_log.is_empty()),
            "jump_on_call={jump_on_call}: zero frames may be transmitted after cutoff elapses"
        );
        if jump_on_call >= 6 {
            hit_post_step2_deferral = true;
        }
    }
    assert!(hit_post_step2_deferral);
}

/// Major 3 (part 2): When a transport has a real flush (`!flush_is_noop()`) and the tick TX
/// cutoff elapses during `transmit()`, all four bounded paths (unfenced motion, unfenced hold,
/// fenced motion, fenced hold) fail closed with `Timeout` without starting `flush()`.
#[test]
fn real_flush_cutoff_elapsed_fails_closed_across_all_four_paths() {
    // 1. Unfenced motion (`write_joint_targets_bounded`)
    {
        let (mut d, bus, _) = enabled_driver();
        d.set_tx_budget(TxBudget { max_frames: 16, max_duration: ms(10), frame_max_age: ms(45) });
        bus.with(|s| {
            s.real_flush = true;
            s.flush_calls = 0;
            // Frame 0 starts at t=0 (< 10 ms) and completes at t=11 ms (>= 10 ms).
            s.default_step = ms(11);
        });
        d.begin_tx_tick();
        let err = d.write_joint_targets_bounded(&targets_const(0.1)).unwrap_err();
        assert!(
            matches!(err, ArmDriverError::Transport(TransportError::Timeout)),
            "unfenced motion real flush past cutoff must fail closed with Timeout, got {err:?}"
        );
        assert_eq!(bus.with(|s| s.flush_calls), 0, "unfenced motion must not start flush past cutoff");
        assert_eq!(d.pending_tx_len(), 0, "unfenced motion must discard pending queue on flush refusal");
    }

    // 2. Unfenced stopped hold (`write_estop_hold_bounded`)
    {
        let (mut d, bus, _) = enabled_driver();
        d.set_tx_budget(TxBudget { max_frames: 16, max_duration: ms(10), frame_max_age: ms(45) });
        bus.with(|s| {
            s.real_flush = true;
            s.flush_calls = 0;
            s.default_step = ms(11);
        });
        d.begin_tx_tick();
        let err = d.write_estop_hold_bounded(&targets_const(0.0)).unwrap_err();
        assert!(
            matches!(err, ArmDriverError::Transport(TransportError::Timeout)),
            "unfenced hold real flush past cutoff must fail closed with Timeout, got {err:?}"
        );
        assert_eq!(bus.with(|s| s.flush_calls), 0, "unfenced hold must not start flush past cutoff");
        assert_eq!(d.pending_hold_tx_len(), 0, "unfenced hold must discard hold queue on flush refusal");
        assert!(!d.last_hold_tx_sent_any(), "unflushed hold must not report wire progress");
    }

    // 3. Fenced motion (`write_joint_targets_bounded` under armed MIT fence)
    {
        let (mut d, bus, _) = enabled_driver();
        d.set_tx_budget(TxBudget { max_frames: 16, max_duration: ms(10), frame_max_age: ms(45) });
        d.set_mit_deadline_fence(Some(ms(45)), ms(250));
        bus.with(|s| {
            s.real_flush = true;
            s.flush_calls = 0;
            // 7 frames * 1.5 ms = 10.5 ms -> last frame starts at 9.0 ms (< 10 ms), ends at 10.5 ms (>= 10 ms).
            s.default_step = us(1_500);
        });
        d.begin_tx_tick();
        let err = d.write_joint_targets_bounded(&targets_const(0.1)).unwrap_err();
        assert!(
            matches!(err, ArmDriverError::Transport(TransportError::Timeout)),
            "fenced motion real flush past cutoff must fail closed with Timeout, got {err:?}"
        );
        assert_eq!(bus.with(|s| s.flush_calls), 0, "fenced motion must not start flush past cutoff");
        assert!(d.mit_fence_trip().is_some(), "fenced motion flush cutoff refusal must trip MIT fence");
    }

    // 4. Fenced stopped hold (`write_estop_hold_bounded` under armed MIT fence)
    {
        let (mut d, bus, _) = enabled_driver();
        d.set_tx_budget(TxBudget { max_frames: 16, max_duration: ms(10), frame_max_age: ms(45) });
        d.set_mit_deadline_fence(Some(ms(45)), ms(250));
        bus.with(|s| {
            s.real_flush = true;
            s.flush_calls = 0;
            s.default_step = us(1_500);
        });
        d.begin_tx_tick();
        let err = d.write_estop_hold_bounded(&targets_const(0.0)).unwrap_err();
        assert!(
            matches!(err, ArmDriverError::Transport(TransportError::Timeout)),
            "fenced hold real flush past cutoff must fail closed with Timeout, got {err:?}"
        );
        assert_eq!(bus.with(|s| s.flush_calls), 0, "fenced hold must not start flush past cutoff");
        assert!(d.mit_fence_trip().is_some(), "fenced hold flush cutoff refusal must trip MIT fence");
        assert!(!d.last_hold_tx_sent_any(), "unflushed fenced hold must not report wire progress");
    }
}

/// Major 4: An unconfirmed non-POS_FORCE joint stages BOTH POS_VEL (`0x100 + id`) and MIT (`id`).
/// Under slow cadence (90 ms > 45 ms frame max age) and `max_frames = 1`, `write_estop_hold_bounded`
/// must rotate across frame keys `(joint, slot)` so BOTH the POS_VEL and MIT hold frames are
/// transmitted instead of starving the MIT slot.
#[test]
fn slow_cadence_unconfirmed_joint_rotates_both_posvel_and_mit_hold_slots() {
    let limits = b601_limits();
    let (bus, clock) = VirtualBus::new(&limits);
    let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap();
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.set_torque(true).unwrap();

    // Force J1 into unconfirmed mode (`joint_modes[0] == None`):
    // 1. Switch J1 to MIT cleanly first (verifies MIT limits via REG_READ).
    // 2. Inject HardError and switch J1 back to Position -> forward write_modes & rollback both fail,
    //    leaving J1 unconfirmed (`joint_modes[0] == None`).
    let mut modes_mit = vec![armd::driver::JointMode::Position; 7];
    modes_mit[0] = armd::driver::JointMode::Mit;
    d.set_joint_modes(&modes_mit, &targets_const(0.0)).expect("switch J1 to MIT");
    bus.with(|s| {
        s.default_rule = TxRule::HardError;
    });
    let modes_pos = vec![armd::driver::JointMode::Position; 7];
    let _ = d.set_joint_modes(&modes_pos, &targets_const(0.0));
    assert!(d.joint_modes_uncertain(), "J1 must be unconfirmed after failed mode switch + rollback");

    // Restore healthy bus, set max_frames = 1 and slow 90 ms cadence (> 45 ms expiry, <= 100 ms fresh).
    bus.with(|s| {
        s.default_rule = TxRule::Ok;
        s.tx_log.clear();
        s.tx_accepted.clear();
    });
    d.set_tx_budget(TxBudget {
        max_frames: 1,
        max_duration: ms(10),
        frame_max_age: ms(45),
    });

    // 8 total frame keys (J1 POS_VEL 0x101, J1 MIT 0x001, J2..J7 POS_VEL 0x102..=0x107).
    // Across 8 slow-cadence releases (1 frame/release), every single key must be sent once.
    for _ in 0..8 {
        clock.advance(ms(90));
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        let out = d.write_estop_hold_bounded(&targets_const(0.0)).unwrap();
        assert!(
            matches!(out, TxBatchOutcome::Deferred { .. } | TxBatchOutcome::Expired { .. }),
            "expected partial progress under max_frames=1, got {out:?}"
        );
        assert!(d.last_hold_tx_sent_any(), "each slow release must send 1 hold frame");
    }

    let sent_ids: Vec<u32> = bus.with(|s| {
        s.tx_accepted
            .iter()
            .filter(|f| f.id != 0x7FF)
            .map(|f| f.id)
            .collect()
    });
    assert!(
        sent_ids.contains(&0x101),
        "unconfirmed J1 must receive POS_VEL hold (0x101): {sent_ids:#x?}"
    );
    assert!(
        sent_ids.contains(&0x001),
        "unconfirmed J1 must receive MIT hold (0x001) without starvation: {sent_ids:#x?}"
    );
    for j in 2u32..=7 {
        assert!(
            sent_ids.contains(&(0x100 + j)),
            "joint {j} must receive POS_VEL hold: {sent_ids:#x?}"
        );
    }
}

/// Source-level single-emitter scanner for Damiao J7 `PosForce` (`0x307`) frames.
///
/// Shared implementation in `tests/common/source_scan.rs` covers the full `src/` production
/// corpus including split `src/driver/**`, `src/supervisor.rs` + `src/supervisor/**`, and
/// `#[cfg(test)]`-only module verification (`src/rt_core/executor/tests.rs` included).
#[test]
fn pos_force_0x307_frame_construction_exists_only_in_single_emitter() {
    let manifest_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let (corpus_files, test_only_n, neg_fixtures, owner_emit_calls) =
        source_scan::audit_pos_force_single_emitter(manifest_dir);
    assert!(corpus_files >= 80, "expected >= 80 production corpus files, got {corpus_files}");
    assert!(test_only_n >= 6, "expected >= 6 split test-only modules verified, got {test_only_n}");
    assert!(neg_fixtures >= 11, "expected >= 11 negative fixtures verified, got {neg_fixtures}");
    assert_eq!(owner_emit_calls, 1, "expected exactly 1 owner-side emit_pos_force_j7 call");
}


/// Round 7 M2 regression: under tight per-tick budgets (`max_frames = 1, 2, 3`), J1–J6 stopped
/// hold frames ALWAYS take strict priority over J7 `0xCC` refresh and J7 `0x307` freeze/hold; J7
/// is served only after all due J1–J6 holds have been queued/sent and remaining capacity allows.
#[test]
fn j1_j6_stopped_holds_prioritized_over_j7_under_tight_budget_1_2_3() {
    let pf_cfg = armd::driver::GripperPosForce {
        joint: 6,
        current_raw: 460,
        close_speed_rad_s: 0.30,
        closed_rad: 0.0,
        open_rad: -5.7,
        calibrated: false,
        ceiling_torque_nm: None,
        torque_reference: None,
    };

    // Part A: 7-motor arm (6 arm joints + PosForce J7), J7 stale (> 100 ms, refresh pending) while
    // J1–J6 stay fresh. Under max_frames = 1, 2, 3 across 12 consecutive stopped-hold ticks:
    // - EVERY tick transmits exact `max_frames` J1–J6 arm holds (0 starvation ticks!);
    // - Round-robin services all 6 arm joints J1–J6;
    // - Neither J7 0xCC refresh nor J7 0x307 freeze steals a slot while J1–J6 holds remain due.
    for max_frames in [1usize, 2, 3] {
        let (bus, clock) = VirtualBus::new(&b601_limits());
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits())
            .unwrap()
            .with_gripper_pos_force(pf_cfg.clone())
            .unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        d.set_torque(true).unwrap();
        bus.with(|s| {
            s.rx.clear();
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();

        // First issue one motion pass so all 7 joints (J1-J6 + J7) are executing motion (`vel > 0`).
        d.begin_tx_tick();
        assert_eq!(d.write_joint_targets_bounded(&targets_const(0.2)).unwrap(), TxBatchOutcome::Complete);
        clock.advance(ms(20));
        bus.with(|s| {
            s.rx.clear();
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();

        // Make J7 stale (> 100 ms) so both J7 freeze (Class 1 -> Class 3) AND 0xCC refresh (Class 4)
        // want slots, then tighten budget to `max_frames` ∈ {1, 2, 3}.
        clock.advance(ms(115));
        bus.with(|s| {
            s.rx.clear();
            for i in 0..6 {
                s.push_feedback(i);
            }
        });
        d.read_joint_states().unwrap();
        assert!(!d.pos_force_feedback_fresh(), "J7 must be stale");

        d.set_tx_budget(TxBudget {
            max_frames,
            max_duration: ms(10),
            frame_max_age: ms(45),
        });

        let bound_ticks = 7usize.div_ceil(max_frames);
        let mut seen_arm_ids = std::collections::BTreeSet::new();
        let mut j7_freeze_first_tick: Option<usize> = None;
        let mut total_j7_freezes = 0usize;
        for tick in 1..=14 {
            clock.advance(ms(20));
            bus.with(|s| {
                s.rx.clear();
                for i in 0..6 {
                    s.push_feedback(i);
                }
                s.tx_log.clear();
                s.tx_accepted.clear();
            });
            d.read_joint_states().unwrap();
            let out = d.write_estop_hold_bounded(&targets_const(0.0)).unwrap();
            assert!(
                matches!(out, TxBatchOutcome::Deferred { .. } | TxBatchOutcome::Expired { .. }),
                "max_frames={max_frames} tick={tick}: 7 joints cannot complete in {max_frames} frames: {out:?}"
            );
            let tx = bus.with(|s| s.tx_accepted.clone());
            let arm_holds: Vec<u32> = tx
                .iter()
                .filter(|f| (0x101..=0x106).contains(&f.id))
                .map(|f| f.id)
                .collect();
            let j7_frames: Vec<_> = tx.iter().filter(|f| f.id == 0x307).collect();
            let j7_refresh: Vec<_> = tx
                .iter()
                .filter(|f| f.id == 0x7FF && f.data[0] == 7 && f.data[2] == 0xCC)
                .collect();
            assert_eq!(
                arm_holds.len() + j7_frames.len(),
                max_frames,
                "max_frames={max_frames} tick={tick}: Class 1/3 holds+freeze must fill all {max_frames} slots: tx={tx:?}"
            );
            assert!(
                j7_refresh.is_empty(),
                "max_frames={max_frames} tick={tick}: Class-4 0xCC refresh must not steal slot from Class 1/3: tx={tx:?}"
            );
            for id in arm_holds {
                seen_arm_ids.insert(id);
            }
            if !j7_frames.is_empty() {
                assert_eq!(u16::from_le_bytes([j7_frames[0].data[4], j7_frames[0].data[5]]), 0);
                j7_freeze_first_tick.get_or_insert(tick);
                total_j7_freezes += 1;
            }
        }
        assert_eq!(
            seen_arm_ids,
            (0x101u32..=0x106).collect(),
            "max_frames={max_frames}: all 6 arm joints J1-J6 must receive holds via round-robin"
        );
        assert!(
            j7_freeze_first_tick.is_some_and(|t| t <= bound_ticks),
            "max_frames={max_frames}: J7 Class-1 freeze must transmit within ceil(7/{max_frames})={bound_ticks} ticks, got {j7_freeze_first_tick:?}"
        );
        assert!(
            total_j7_freezes >= 2,
            "max_frames={max_frames}: J7 must also rotate fairly in Class 3 across 14 ticks, got {total_j7_freezes}"
        );

        // Part B1: Once capacity allows on the same driver (max_frames = 7 -> 6 arm holds + 1 J7 freeze;
        // max_frames = 8 -> 6 arm holds + 1 J7 freeze + 1 J7 0xCC refresh), all 6 arm holds transmit
        // FIRST, then J7 freeze, then 0xCC refresh!
        for (budget, expect_refresh) in [(7usize, false), (8usize, true)] {
            d.set_tx_budget(TxBudget {
                max_frames: budget,
                max_duration: ms(10),
                frame_max_age: ms(45),
            });
            clock.advance(ms(20));
            bus.with(|s| {
                s.rx.clear();
                for i in 0..6 {
                    s.push_feedback(i);
                }
                s.tx_log.clear();
                s.tx_accepted.clear();
            });
            d.read_joint_states().unwrap();
            let out = d.write_estop_hold_bounded(&targets_const(0.0)).unwrap();
            assert!(
                matches!(out, TxBatchOutcome::Complete | TxBatchOutcome::Expired { pending: 0, .. }),
                "budget={budget}: all 6 arm holds + J7 freeze must drain with pending=0, got {out:?}"
            );
            let tx = bus.with(|s| s.tx_accepted.clone());
            let arm_indices: Vec<usize> = tx
                .iter()
                .enumerate()
                .filter(|(_, f)| (0x101..=0x106).contains(&f.id))
                .map(|(idx, _)| idx)
                .collect();
            let j7_idx = tx
                .iter()
                .position(|f| f.id == 0x307)
                .unwrap_or_else(|| panic!("budget={budget}: expected J7 freeze once capacity allows: {tx:?}"));
            assert_eq!(arm_indices.len(), 6, "budget={budget}: all 6 arm holds must send: {tx:?}");
            assert!(
                arm_indices.iter().all(|&i| i < j7_idx),
                "budget={budget}: all 6 arm holds must precede J7 freeze: {tx:?}"
            );
            assert_eq!(u16::from_le_bytes([tx[j7_idx].data[4], tx[j7_idx].data[5]]), 0);
            let refresh_idx = tx
                .iter()
                .position(|f| f.id == 0x7FF && f.data[0] == 7 && f.data[2] == 0xCC);
            if expect_refresh {
                let r_idx = refresh_idx.unwrap_or_else(|| panic!("budget={budget}: expected 0xCC refresh after J7 freeze: {tx:?}"));
                assert!(r_idx > j7_idx, "budget={budget}: 0xCC refresh must follow J7 freeze: {tx:?}");
            } else {
                assert!(refresh_idx.is_none(), "budget={budget}: 0xCC must not steal slot from 6 arm holds + J7 freeze: {tx:?}");
            }
        }
    }

    // Part B2: With max_frames = 2 on a 1-arm + J7 bus (or max_frames = 3 on a 2-arm + J7 bus),
    // all due arm holds transmit FIRST and J7 freeze takes the remaining slot (0xCC does not steal
    // J7's freeze slot)!
    for (max_frames, arm_count) in [(2usize, 1usize), (3usize, 2usize)] {
        let mut motor_ids: Vec<u16> = (1..=arm_count as u16).collect();
        motor_ids.push(7);
        let mut lims: Vec<DamiaoLimits> = b601_limits()[..arm_count].to_vec();
        lims.push(b601_limits()[6]);
        let mut sub_pf = pf_cfg.clone();
        sub_pf.joint = arm_count;

        let (bus, clock) = VirtualBus::new(&lims);
        // Set the gripper motor's ID in VirtualBus to 7 so 0x307 matches cleanly.
        bus.with(|s| {
            s.motors[arm_count].0 = 7;
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), motor_ids)
            .with_joint_limits(lims)
            .unwrap()
            .with_gripper_pos_force(sub_pf)
            .unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        d.set_torque(true).unwrap();
        bus.with(|s| {
            s.rx.clear();
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();

        // Age J7 past 100 ms while keeping all arm joints fresh (with fresh empty-queue bound).
        clock.advance(ms(115));
        bus.with(|s| s.rx.clear());
        d.read_joint_states().unwrap();
        bus.with(|s| {
            for i in 0..arm_count {
                s.push_feedback(i);
            }
        });
        d.set_tx_budget(TxBudget {
            max_frames,
            max_duration: ms(10),
            frame_max_age: ms(45),
        });
        bus.with(|s| {
            s.tx_log.clear();
            s.tx_accepted.clear();
        });
        d.read_joint_states().unwrap();
        let hold_tgts = vec![JointTarget::position(0.0); arm_count + 1];
        let out = d.write_estop_hold_bounded(&hold_tgts).unwrap();
        assert_eq!(out, TxBatchOutcome::Complete);
        let tx = bus.with(|s| s.tx_accepted.clone());
        let arm_indices: Vec<usize> = tx
            .iter()
            .enumerate()
            .filter(|(_, f)| (0x101..=0x106).contains(&f.id))
            .map(|(idx, _)| idx)
            .collect();
        let j7_idx = tx
            .iter()
            .position(|f| f.id == 0x307)
            .unwrap_or_else(|| panic!("max_frames={max_frames}: expected J7 freeze in spare slot: {tx:?}"));
        assert_eq!(arm_indices.len(), arm_count, "expected {arm_count} arm holds: {tx:?}");
        assert!(
            arm_indices.iter().all(|&i| i < j7_idx),
            "due arm holds must precede J7 freeze in spare slot: {tx:?}"
        );
        assert_eq!(u16::from_le_bytes([tx[j7_idx].data[4], tx[j7_idx].data[5]]), 0);
        assert!(
            !tx.iter().any(|f| f.id == 0x7FF && f.data[0] == 7 && f.data[2] == 0xCC),
            "0xCC refresh must not steal the J7 freeze slot when budget equals arm_count + 1: {tx:?}"
        );
    }
}
