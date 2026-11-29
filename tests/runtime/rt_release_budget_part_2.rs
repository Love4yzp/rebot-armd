
#[test]
fn pre_command_drain_bounded_by_release_deadline_minus_publish_margin() {
    use armd::driver::{DisableKind, TorqueProgress, DAMIAO_TX_RELEASE_PUBLISH_MARGIN};

    let clock = MockClock::new();
    let (bus, drv, cfg) = make_bus_and_driver(Some(clock.clone()), 16, true);
    let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    core.lease_enabled = false;
    core.rt_executor_owned = true;
    let margin = DAMIAO_TX_RELEASE_PUBLISH_MARGIN;

    // Seed a 20-frame RX backlog with 1 ms per receive step: an unbounded 5 ms pre-command
    // drain would read 5 frames and advance the clock by 5 ms, crossing `ledger.deadline() - margin`.
    bus.with(|s| {
        s.rx_step = Duration::from_millis(1);
        s.rx.clear();
        for i in 0..20u8 {
            s.rx.push_back(stray_frame(i));
        }
    });

    // 1. Enable pre-command drain under a `(margin + 2 ms)` release ledger (cutoff = t0 + 2 ms):
    //    must stop at <= t0 + 2 ms (<= 2 frames), never running the full 5 ms drain window.
    let t0 = clock.now();
    let release_deadline = t0 + margin + Duration::from_millis(2);
    let expected_cutoff = release_deadline - margin;
    let rx_before = bus.with(|s| s.rx.len());
    let enable_res = core
        .driver
        .as_mut()
        .unwrap()
        .try_with_mut(|d| {
            d.begin_control_release(400);
            d.set_tx_release_deadline(Some(expected_cutoff));
            let res = d.begin_torque_budgeted(true, 64);
            d.set_tx_release_deadline(None);
            res
        })
        .unwrap();
    assert!(
        matches!(enable_res, Err(armd::driver::ArmDriverError::RxDrainTimeout)),
        "pre-command drain interrupted by release cutoff must return RxDrainTimeout, got {enable_res:?}"
    );
    let after_enable = clock.now();
    assert!(
        after_enable <= expected_cutoff,
        "enable pre-command drain crossed ledger deadline - publish_margin: elapsed {:?} > 2ms",
        after_enable.saturating_duration_since(t0)
    );
    let enable_consumed = rx_before - bus.with(|s| s.rx.len());
    assert_eq!(
        enable_consumed, 2,
        "enable pre-command drain must stop at 2 frames (2 ms cutoff), not 5 frames (5 ms window)"
    );

    // 2. Disable pre-command drain under a `(margin + 1 ms)` release ledger (cutoff = t1 + 1 ms):
    //    must stop at <= t1 + 1 ms (<= 1 frame) and hold in Pending (`AwaitRestGate`).
    bus.with(|s| {
        s.rx_step = Duration::ZERO;
        s.rx.clear();
        s.push_all_feedback();
    });
    core.driver
        .as_mut()
        .unwrap()
        .try_with_mut(|d| {
            d.set_tx_release_deadline(None);
            d.set_torque(true).expect("enable torque");
        })
        .unwrap();
    bus.with(|s| {
        s.rx_step = Duration::from_millis(1);
        s.immediate_replies = false;
        s.rx.clear();
        for i in 0..20u8 {
            s.rx.push_back(stray_frame(i));
        }
    });
    let t1 = clock.now();
    let disable_release_deadline = t1 + margin + Duration::from_millis(1);
    let expected_disable_cutoff = disable_release_deadline - margin;
    let rx_before_dis = bus.with(|s| s.rx.len());
    let dis_res = core
        .driver
        .as_mut()
        .unwrap()
        .try_with_mut(|d| {
            d.begin_control_release(401);
            d.set_tx_release_deadline(Some(expected_disable_cutoff));
            let res = d.begin_disable_torque_budgeted(
                DisableKind::DisableRequested { started_at: t1 },
                64,
            );
            d.set_tx_release_deadline(None);
            res
        })
        .unwrap();
    assert!(
        matches!(dis_res, Ok(TorqueProgress::Pending { .. })),
        "disable pre-command drain truncated by release cutoff must remain Pending, got {dis_res:?}"
    );
    let after_dis = clock.now();
    assert!(
        after_dis <= expected_disable_cutoff,
        "disable pre-command drain crossed ledger deadline - publish_margin: elapsed {:?} > 1ms",
        after_dis.saturating_duration_since(t1)
    );
    let dis_consumed = rx_before_dis - bus.with(|s| s.rx.len());
    assert_eq!(
        dis_consumed, 1,
        "disable pre-command drain must stop at 1 frame (1 ms cutoff), not 5 frames"
    );
}

#[test]
fn safe_hold_keeps_holding_unconfirmed_on_deferral_and_j7_only_traffic() {
    use armd::driver::{
        ArmDriver, ArmDriverError, DriverCapabilities, HoldPassReport, JointHoldStatus,
        JointTarget, TxBatchOutcome,
    };
    use armd::model::JointState;
    use armd::rt_core::safe_hold::{SafeHoldBuffers, SafeHoldControl};

    struct ScriptedHoldDriver {
        dof: usize,
        next_report: HoldPassReport,
        clock: MockClock,
    }

    impl ArmDriver for ScriptedHoldDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities::default()
        }
        fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState::default(); self.dof])
        }
        fn read_joint_states_safe_hold(
            &mut self,
            out: &mut Vec<JointState>,
            _deadline: Instant,
            _max_rx_frames: u16,
        ) -> Result<(u16, bool), ArmDriverError> {
            out.clear();
            out.resize(self.dof, JointState::default());
            Ok((self.dof as u16, false))
        }
        fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            Ok(())
        }
        fn write_measured_hold_masked(
            &mut self,
            _hold_mask: u64,
            _targets: &[JointTarget],
        ) -> Result<HoldPassReport, ArmDriverError> {
            Ok(self.next_report)
        }
        fn is_feedback_valid(&self) -> bool {
            true
        }
        fn feedback_all_within(&self, _dof: usize, _max_age: Duration) -> bool {
            true
        }
        fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
            out.clear();
            out.resize(self.dof, Some(Duration::from_millis(1)));
        }
        fn clock_now(&self) -> Instant {
            self.clock.now()
        }
    }

    let clock = MockClock::new();
    let cfg = ArmConfig::rebot_dm();
    let dof = cfg.dof;
    assert_eq!(dof, 7);
    let mut runner = SafeHoldBuffers::from_config(&cfg, Duration::from_millis(20));
    let ctrl = SafeHoldControl::new();

    let mut drv = ScriptedHoldDriver {
        dof,
        next_report: HoldPassReport::empty(dof),
        clock: clock.clone(),
    };
    let mut step_once = |drv: &mut ScriptedHoldDriver| {
        let now = clock.now();
        let mut now_fn = || clock.now();
        runner.step_driver(drv, &ctrl, now + Duration::from_millis(20), &mut now_fn);
    };

    // 1. Fully deferred arm batch (`Deferred { pending: 6 }`, `sent_any: false`):
    //    must keep `holding_unconfirmed == true`.
    let mut deferred_all = HoldPassReport::empty(dof);
    deferred_all.outcome = TxBatchOutcome::Deferred { pending: 6 };
    deferred_all.sent_any = false;
    for j in 0..6 {
        deferred_all.joint_status[j] = JointHoldStatus::Queued;
    }
    drv.next_report = deferred_all;
    step_once(&mut drv);
    assert!(
        ctrl.holding_unconfirmed(),
        "deferred arm hold batch must keep holding_unconfirmed set"
    );

    // 2. Partial deferral (4 arm axes held, 2 queued, `Deferred { pending: 2 }`):
    //    must keep `holding_unconfirmed == true`.
    let mut partial_defer = HoldPassReport::empty(dof);
    partial_defer.outcome = TxBatchOutcome::Deferred { pending: 2 };
    partial_defer.sent_any = true;
    for j in 0..4 {
        partial_defer.joint_status[j] = JointHoldStatus::Held;
    }
    partial_defer.joint_status[4] = JointHoldStatus::Queued;
    partial_defer.joint_status[5] = JointHoldStatus::Queued;
    drv.next_report = partial_defer;
    step_once(&mut drv);
    assert!(
        ctrl.holding_unconfirmed(),
        "partial deferred arm hold batch must keep holding_unconfirmed set"
    );

    // 3. J7-only traffic (`Complete`, `sent_any: true`, J7 = Held, 0 arm axes held):
    //    J7 traffic MUST NOT count toward arm-axis continuity -> `holding_unconfirmed == true`.
    let mut j7_only = HoldPassReport::empty(dof);
    j7_only.outcome = TxBatchOutcome::Complete;
    j7_only.sent_any = true;
    j7_only.joint_status[6] = JointHoldStatus::Held;
    drv.next_report = j7_only;
    step_once(&mut drv);
    assert!(
        ctrl.holding_unconfirmed(),
        "J7-only hold traffic with zero arm frames must NOT confirm arm holding"
    );

    // 4. Expired outcome (`Expired { dropped: 1, pending: 0 }`) with `sent_any: true`:
    //    must keep `holding_unconfirmed == true`.
    let mut expired = HoldPassReport::empty(dof);
    expired.outcome = TxBatchOutcome::Expired {
        dropped: 1,
        pending: 0,
    };
    expired.sent_any = true;
    for j in 0..5 {
        expired.joint_status[j] = JointHoldStatus::Held;
    }
    drv.next_report = expired;
    step_once(&mut drv);
    assert!(
        ctrl.holding_unconfirmed(),
        "expired hold batch outcome must keep holding_unconfirmed set"
    );

    // 5. Complete arm hold batch (all 6 arm axes `Held` + J7 `Held`, `Complete`):
    //    clears `holding_unconfirmed` to `false`.
    let mut complete = HoldPassReport::empty(dof);
    complete.outcome = TxBatchOutcome::Complete;
    complete.sent_any = true;
    for j in 0..7 {
        complete.joint_status[j] = JointHoldStatus::Held;
    }
    drv.next_report = complete;
    step_once(&mut drv);
    assert!(
        !ctrl.holding_unconfirmed(),
        "complete arm hold batch with fresh bus must clear holding_unconfirmed"
    );

    // 6. End-to-end with real `DamiaoArmDriver`: verify enable admission rejects `max_frames = 2`
    //    (< 7 + 1 = 8), enable with valid `max_frames = 16`, then tighten `tx_budget.max_frames = 2`
    //    so `write_measured_hold_masked` returns `Deferred` while J7/arm traffic is partial ->
    //    SAFE-HOLD must keep `holding_unconfirmed == true`, then clear it once budget allows
    //    all arm axes to complete.
    let (bus, mut damiao_drv, cfg2) = make_bus_and_driver(Some(clock.clone()), 2, true);
    assert!(
        matches!(
            damiao_drv.set_torque(true),
            Err(armd::driver::ArmDriverError::WatchdogBudgetInsufficient {
                max_frames: 2,
                required: 8
            })
        ),
        "enable admission must reject max_frames=2 for 7 motors"
    );
    let mut init_budget = TxBudget::default();
    init_budget.max_frames = 16;
    damiao_drv.set_tx_budget(init_budget);
    damiao_drv.set_torque(true).expect("enable torque");
    let mut tight_budget = TxBudget::default();
    tight_budget.max_frames = 2;
    damiao_drv.set_tx_budget(tight_budget);
    damiao_drv.set_external_pos_force_emitter(false);
    let mut runner2 = SafeHoldBuffers::from_config(&cfg2, Duration::from_millis(20));
    let ctrl2 = SafeHoldControl::new();
    bus.with(|s| {
        s.rx.clear();
        s.push_all_feedback();
    });
    let t0 = clock.now();
    let mut now_fn2 = || clock.now();
    runner2.step_driver(&mut damiao_drv, &ctrl2, t0 + Duration::from_millis(20), &mut now_fn2);
    assert!(
        ctrl2.holding_unconfirmed(),
        "real DamiaoArmDriver with max_frames=2 defers holds and must keep holding_unconfirmed set"
    );
    let mut wide_budget = TxBudget::default();
    wide_budget.max_frames = 16;
    damiao_drv.set_tx_budget(wide_budget);
    clock.advance(Duration::from_millis(20));
    bus.with(|s| {
        s.rx.clear();
        s.push_all_feedback();
    });
    let t1 = clock.now();
    runner2.step_driver(&mut damiao_drv, &ctrl2, t1 + Duration::from_millis(20), &mut now_fn2);
    assert!(
        !ctrl2.holding_unconfirmed(),
        "real DamiaoArmDriver completing all arm holds must clear holding_unconfirmed"
    );
}

#[test]
fn j7_continuity_bypass_never_leaks_to_motion_target_after_arm_batch_cutoff() {
    use armd::driver::{
        ArmDriver, JointMode, JointTarget, PosForceEmitOutcome, PosForceIntent,
        PosForceIntentKind, TxBatchOutcome,
    };
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;

    // Part A: Standalone armed MIT (`external_pos_force_emitter == false`).
    // Arm batch (J1..J6) completes strictly BEFORE `tx_release_deadline`; cutoff expires via
    // `FakeBus::on_tx` immediately AFTER the 6th arm frame has been transmitted and timestamped.
    // The standalone path MUST NOT leak continuity bypass flags to the J7 motion `Target`:
    // NO J7 `Target` (`vel_raw > 0`) may be sent; only a stationary `Hold` (`vel_raw == 0`) may.
    {
        let clock = MockClock::new();
        let (bus, mut drv, _cfg) = make_bus_and_driver(Some(clock.clone()), 16, true);
        bus.with(|s| {
            for m in s.motors.iter_mut().take(6) {
                m.set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_MIT);
            }
        });
        drv.set_torque(true).expect("enable torque");

        let mut base_targets = vec![JointTarget::position(0.0); 7];
        for t in base_targets.iter_mut().take(6) {
            t.kp = Some(12.0);
            t.kd = Some(0.8);
            t.torque = Some(0.0);
        }
        let modes = [
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Position,
        ];
        drv.set_joint_modes(&modes, &base_targets)
            .expect("set MIT modes");
        drv.set_mit_deadline_fence(Some(Duration::from_millis(45)), Duration::from_millis(300));
        drv.set_external_pos_force_emitter(false);

        clock.advance(Duration::from_millis(20));
        let arm_tx_seen = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let on_tx_seen = arm_tx_seen.clone();
        let on_tx_clock = clock.clone();
        bus.with(|s| {
            s.tx_log.clear();
            s.tx_times.clear();
            s.push_all_feedback();
            // Fires strictly AFTER each transmitted frame has been recorded in `tx_log`/`tx_times`:
            // once all 6 arm frames (J1..J6) have completed before deadline, expire the cutoff.
            s.on_tx = Some(Arc::new(move || {
                if on_tx_seen.fetch_add(1, Ordering::SeqCst) + 1 == 6 {
                    on_tx_clock.advance(Duration::from_millis(12));
                }
            }));
        });
        let _ = drv.read_joint_states();

        let mut motion_targets = base_targets.clone();
        motion_targets[6].position = 0.35;
        motion_targets[6].velocity = Some(1.0);

        let t0 = clock.now();
        let release_deadline = t0 + Duration::from_millis(10);
        drv.begin_control_release(1);
        drv.set_tx_release_deadline(Some(release_deadline));
        drv.sync_release_budget_limits(64, 16);

        let out = drv
            .write_joint_targets_bounded(&motion_targets)
            .expect("standalone armed MIT write must not trip fence when J7 degrades to Hold");
        drv.set_tx_release_deadline(None);
        bus.with(|s| s.on_tx = None);
        assert!(
            matches!(out, TxBatchOutcome::Deferred { pending: 1 }),
            "standalone armed MIT with J7 Hold fallback must report Deferred {{ pending: 1 }}, got {out:?}"
        );
        assert!(
            drv.mit_fence_trip().is_none(),
            "degrading J7 Target to stationary Hold past cutoff must not trip armed MIT fence"
        );

        let (tx_frames, tx_times) = bus.with(|s| (s.tx_log.clone(), s.tx_times.clone()));
        assert_eq!(tx_frames.len(), 7, "expected 6 arm frames + 1 J7 frame");
        assert_eq!(tx_times.len(), 7);
        for idx in 0..6 {
            assert!(
                (1..=6).contains(&tx_frames[idx].id),
                "frame {idx} must be an arm MIT frame, got id=0x{:x}",
                tx_frames[idx].id
            );
            assert!(
                tx_times[idx].expect("mock clock tx timestamp") < release_deadline,
                "arm frame {idx} (id=0x{:x}) must complete strictly before release_deadline",
                tx_frames[idx].id
            );
        }
        assert_eq!(tx_frames[6].id, 0x307, "7th frame must be J7 0x307");
        assert!(
            tx_times[6].expect("mock clock j7 tx timestamp") >= release_deadline,
            "J7 frame must be emitted strictly after release_deadline expired"
        );
        let vel_raw = u16::from_le_bytes([tx_frames[6].data[4], tx_frames[6].data[5]]);
        assert_eq!(
            vel_raw, 0,
            "standalone J7 motion Target past cutoff must NOT be sent; only Hold (vel_raw=0) allowed, got vel_raw={vel_raw}"
        );
    }

    // Part B: External emitter (`external_pos_force_emitter == true`), armed MIT.
    // Arm batch completes before cutoff; cutoff expires inside `before_final_tx_gate_hook`
    // immediately before final CAN submission of the J7 Target frame (after pre-build checks).
    // The emitter must pass the explicit deadline and check it immediately before `can.transmit`:
    // NO J7 Target (`vel_raw > 0`) may reach the wire; only a stationary Hold (`vel_raw == 0`) may.
    {
        let clock = MockClock::new();
        let (bus, drv, _cfg) = make_bus_and_driver(Some(clock.clone()), 16, true);
        let fire_on_j7_target = Arc::new(AtomicBool::new(false));
        let hook_fire = fire_on_j7_target.clone();
        let hook_clock = clock.clone();
        let mut drv = drv.with_before_final_tx_gate_hook(Arc::new(move |frame| {
            if frame.id == 0x307 {
                let vel_raw = u16::from_le_bytes([frame.data[4], frame.data[5]]);
                if vel_raw > 0 && hook_fire.swap(false, Ordering::SeqCst) {
                    hook_clock.advance(Duration::from_millis(12));
                }
            }
        }));
        bus.with(|s| {
            for m in s.motors.iter_mut().take(6) {
                m.set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_MIT);
            }
        });
        drv.set_torque(true).expect("enable torque");

        let mut base_targets = vec![JointTarget::position(0.0); 7];
        for t in base_targets.iter_mut().take(6) {
            t.kp = Some(12.0);
            t.kd = Some(0.8);
            t.torque = Some(0.0);
        }
        let modes = [
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Position,
        ];
        drv.set_joint_modes(&modes, &base_targets)
            .expect("set MIT modes");
        drv.set_mit_deadline_fence(Some(Duration::from_millis(45)), Duration::from_millis(300));
        drv.set_external_pos_force_emitter(true);

        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.tx_log.clear();
            s.tx_times.clear();
            s.push_all_feedback();
        });
        let _ = drv.read_joint_states();

        let t0 = clock.now();
        drv.begin_control_release(2);
        drv.set_tx_release_deadline(Some(t0 + Duration::from_millis(10)));
        drv.sync_release_budget_limits(64, 16);
        assert_eq!(
            drv.write_joint_targets_bounded(&base_targets).unwrap(),
            TxBatchOutcome::Complete
        );

        let stamp = drv.current_j7_intent_stamp();
        let j7_intent = PosForceIntent {
            kind: PosForceIntentKind::Target {
                position: 0.35,
                velocity: Some(1.0),
                current_raw: None,
            },
            stamp,
        };
        fire_on_j7_target.store(true, Ordering::SeqCst);
        let _ = drv
            .emit_pos_force_j7(j7_intent, stamp)
            .expect("external J7 emitter past cutoff under armed MIT must degrade to Hold");
        drv.set_tx_release_deadline(None);

        let j7_frames: Vec<_> = bus.with(|s| {
            s.tx_log
                .iter()
                .filter(|f| f.id == 0x307)
                .cloned()
                .collect()
        });
        assert_eq!(
            j7_frames.len(),
            1,
            "external emitter must refuse Target before can.transmit and emit only 1 Hold frame, got {} frames",
            j7_frames.len()
        );
        let vel_raw = u16::from_le_bytes([j7_frames[0].data[4], j7_frames[0].data[5]]);
        assert_eq!(
            vel_raw, 0,
            "external emitter must NOT transmit J7 Target (vel_raw > 0) once cutoff expires before CAN submit, got vel_raw={vel_raw}"
        );
    }

    // Part C: External emitter (`external_pos_force_emitter == true`), unfenced POS_VEL.
    // Cutoff expires right before final CAN submission of J7 Target -> must refuse with Deferred
    // and transmit 0 J7 frames.
    {
        let clock = MockClock::new();
        let (bus, drv, _cfg) = make_bus_and_driver(Some(clock.clone()), 16, true);
        let fire_on_j7_target = Arc::new(AtomicBool::new(false));
        let hook_fire = fire_on_j7_target.clone();
        let hook_clock = clock.clone();
        let mut drv = drv.with_before_final_tx_gate_hook(Arc::new(move |frame| {
            if frame.id == 0x307 {
                let vel_raw = u16::from_le_bytes([frame.data[4], frame.data[5]]);
                if vel_raw > 0 && hook_fire.swap(false, Ordering::SeqCst) {
                    hook_clock.advance(Duration::from_millis(12));
                }
            }
        }));
        drv.set_torque(true).expect("enable torque");
        drv.set_external_pos_force_emitter(true);

        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.tx_log.clear();
            s.tx_times.clear();
            s.push_all_feedback();
        });
        let _ = drv.read_joint_states();

        let targets = vec![JointTarget::position(0.0); 7];
        let t0 = clock.now();
        drv.begin_control_release(3);
        drv.set_tx_release_deadline(Some(t0 + Duration::from_millis(10)));
        drv.sync_release_budget_limits(64, 16);
        assert_eq!(
            drv.write_joint_targets_bounded(&targets).unwrap(),
            TxBatchOutcome::Complete
        );

        let stamp = drv.current_j7_intent_stamp();
        let j7_intent = PosForceIntent {
            kind: PosForceIntentKind::Target {
                position: 0.35,
                velocity: Some(1.0),
                current_raw: None,
            },
            stamp,
        };
        fire_on_j7_target.store(true, Ordering::SeqCst);
        let out = drv.emit_pos_force_j7(j7_intent, stamp).unwrap();
        drv.set_tx_release_deadline(None);
        assert!(
            matches!(out, PosForceEmitOutcome::Deferred { .. }),
            "unfenced external J7 Target past cutoff before CAN submit must return Deferred, got {out:?}"
        );
        let j7_count = bus.with(|s| s.tx_log.iter().filter(|f| f.id == 0x307).count());
        assert_eq!(
            j7_count, 0,
            "unfenced external J7 Target past cutoff must transmit 0 frames"
        );
    }
}

#[test]
fn j7_continuity_hold_fallback_does_not_count_as_accepted_motion_in_supervisor() {
    use armd::driver::{
        ArmDriver, JointMode, JointTarget, PosForceEmitOutcome, PosForceIntent,
        PosForceIntentKind,
    };
    use armd::motion::{GripperCommand, GripperRequest};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;

    // Run under BOTH owners (Legacy and RT Executor) to verify bookkeeping parity.
    for is_executor in [false, true] {
        let clock = MockClock::new();
        let (bus, drv, cfg) = make_bus_and_driver(Some(clock.clone()), 16, true);
        let expire_j7_target = Arc::new(AtomicBool::new(false));
        let hook_expire = expire_j7_target.clone();
        let hook_clock = clock.clone();
        let mut drv = drv.with_before_final_tx_gate_hook(Arc::new(move |frame| {
            if frame.id == 0x307 {
                let vel_raw = u16::from_le_bytes([frame.data[4], frame.data[5]]);
                if vel_raw > 0 && hook_expire.swap(false, Ordering::SeqCst) {
                    hook_clock.advance(Duration::from_millis(15));
                }
            }
        }));
        bus.with(|s| {
            for m in s.motors.iter_mut().take(6) {
                m.set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_MIT);
            }
            s.motors[6].q = 0.0;
            s.push_all_feedback();
        });
        drv.set_torque(true).expect("enable torque");

        let mut base_targets = vec![JointTarget::position(0.0); 7];
        for t in base_targets.iter_mut().take(6) {
            t.kp = Some(12.0);
            t.kd = Some(0.8);
            t.torque = Some(0.0);
        }
        let modes = [
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Position,
        ];
        let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        core.lease_enabled = false;
        core.rt_executor_owned = is_executor;
        // Enable torque through SupervisorInner so safety transitions cleanly to Armed.
        {
            let t0 = clock.now();
            let mut now_fn = || clock.now();
            core.tick_control_with_clock(0.02, &mut now_fn, t0 + Duration::from_millis(10));
        }
        {
            let s = core.current_admission_stamp();
            core.check_admission(s)
                .and_then(SupervisorInner::enable_torque)
                .expect("enable torque on supervisor");
        }
        // Switch J1..J6 to MIT mode and arm the MIT deadline fence on the driver.
        core.driver
            .as_mut()
            .unwrap()
            .try_with_mut(|d| {
                d.joint_mode_mut().set_joint_modes(&modes, &base_targets)
                    .expect("set MIT modes");
                d.mit_mut().set_mit_deadline_fence(Some(Duration::from_millis(80)), Duration::from_millis(300));
                clock.advance(Duration::from_millis(10));
                bus.with(|s| {
                    s.tx_log.clear();
                    s.push_all_feedback();
                });
                let _ = d.read_joint_states();
                assert_eq!(
                    d.write_joint_targets_bounded(&base_targets).unwrap(),
                    armd::driver::TxBatchOutcome::Complete
                );
            })
            .unwrap();

        // Warm up 1 release so feedback timing is fresh and valid in the supervisor.
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.tx_log.clear();
            s.push_all_feedback();
        });
        {
            let t0 = clock.now();
            let mut now_fn = || clock.now();
            core.tick_control_with_clock(0.02, &mut now_fn, t0 + Duration::from_millis(10));
        }

        // Start a gripper Move to current closed position (fraction = 0.0) so Release 1 finishes
        // the gripper reference immediately and produces `pending_deferred_done` while emitting a
        // J7 `PosForceIntent::Target` (with quantized wire speed `vel_raw > 0`).
        let epoch = core.safety.epoch_id();
        let stamp = core.current_admission_stamp();
        let req = GripperRequest {
            command: GripperCommand::Move,
            fraction: Some(0.0),
            grasp: false,
            speed: 1.0,
            timeout_s: Some(5.0),
            tag: Some("j7_hold_bookkeeping".into()),
        };
        let (action_id, _) = core
            .check_admission(stamp)
            .map_err(armd::ArmError::from)
            .and_then(|admitted| SupervisorInner::start_gripper(admitted, req, epoch))
            .expect("start gripper move");

        // Advance 10 pre-ticks (1 enter-settle + 9 settle ticks) cleanly so the next tick
        // (Release 1) is the exact completing release that produces `pending_deferred_done`.
        for k in 0..10 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| {
                s.tx_log.clear();
                s.push_all_feedback();
            });
            let tk = clock.now();
            let mut now_fn = || clock.now();
            core.tick_control_with_clock(0.02, &mut now_fn, tk + Duration::from_millis(10));
            assert!(
                core.last_action.as_ref().is_some_and(|a| a.is_running()),
                "owner executor={is_executor}: gripper action must still be running at settle tick {k}/10"
            );
        }

        // Release 1 (10th settle tick): cutoff expires right before J7 Target submits -> armed MIT
        // continuity fallback emits stationary Hold (`vel_raw == 0`) instead of the requested Target.
        // Supervisor MUST NOT mark the requested J7 target accepted (`last_action` stays running).
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.tx_log.clear();
            s.push_all_feedback();
        });
        expire_j7_target.store(true, Ordering::SeqCst);
        {
            let t1 = clock.now();
            let mut now_fn = || clock.now();
            core.tick_control_with_clock(0.02, &mut now_fn, t1 + Duration::from_millis(10));
        }

        let r1_j7: Vec<_> = bus.with(|s| s.tx_log.iter().filter(|f| f.id == 0x307).cloned().collect());
        assert_eq!(
            r1_j7.len(),
            1,
            "owner executor={is_executor}: Release 1 must emit exactly 1 J7 continuity Hold frame"
        );
        let r1_vel_raw = u16::from_le_bytes([r1_j7[0].data[4], r1_j7[0].data[5]]);
        assert_eq!(
            r1_vel_raw, 0,
            "owner executor={is_executor}: Release 1 J7 frame must be stationary Hold (vel_raw=0), got {r1_vel_raw}"
        );
        assert!(
            !core.safety.state().is_stopped(),
            "owner executor={is_executor}: continuity Hold fallback must not fault/stop arm: {:?}",
            core.safety.state()
        );
        let a1 = core.last_action.as_ref().expect("gripper action present");
        assert_eq!(a1.id, action_id);
        assert!(
            a1.is_running(),
            "owner executor={is_executor}: J7 continuity Hold fallback MUST NOT count as accepted motion (action finished prematurely: {a1:?})"
        );

        // Release 2: cutoff stays open -> J7 Target (`vel_raw > 0`) transmits cleanly and
        // supervisor now accepts the output and completes the deferred gripper action.
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.tx_log.clear();
            s.push_all_feedback();
        });
        {
            let t2 = clock.now();
            let mut now_fn = || clock.now();
            core.tick_control_with_clock(0.02, &mut now_fn, t2 + Duration::from_millis(10));
        }
        let r2_j7: Vec<_> = bus.with(|s| s.tx_log.iter().filter(|f| f.id == 0x307).cloned().collect());
        assert_eq!(
            r2_j7.len(),
            1,
            "owner executor={is_executor}: Release 2 must emit J7 Target frame"
        );
        let r2_vel_raw = u16::from_le_bytes([r2_j7[0].data[4], r2_j7[0].data[5]]);
        assert!(
            r2_vel_raw > 0,
            "owner executor={is_executor}: Release 2 J7 frame must carry motion Target (vel_raw > 0), got {r2_vel_raw}"
        );
        let a2 = core.last_action.as_ref().expect("gripper action present");
        assert_eq!(
            a2.state.as_str(),
            "done",
            "owner executor={is_executor}: Release 2 accepted J7 Target must complete deferred action: {a2:?}"
        );
    }

    // Direct driver outcome check: `emit_pos_force_j7` returns `SentHoldInsteadOfTarget`,
    // does not set J7's target-sent bit, and retains pending deferral age.
    {
        let clock = MockClock::new();
        let (bus, mut drv, _cfg) = make_bus_and_driver(Some(clock.clone()), 16, true);
        bus.with(|s| {
            for m in s.motors.iter_mut().take(6) {
                m.set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_MIT);
            }
        });
        drv.set_torque(true).expect("enable torque");
        let mut base_targets = vec![JointTarget::position(0.0); 7];
        for t in base_targets.iter_mut().take(6) {
            t.kp = Some(12.0);
            t.kd = Some(0.8);
            t.torque = Some(0.0);
        }
        let modes = [
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Mit,
            JointMode::Position,
        ];
        drv.set_joint_modes(&modes, &base_targets)
            .expect("set MIT modes");
        drv.set_mit_deadline_fence(Some(Duration::from_millis(80)), Duration::from_millis(300));
        drv.set_external_pos_force_emitter(true);

        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.tx_log.clear();
            s.push_all_feedback();
        });
        let _ = drv.read_joint_states();

        let t0 = clock.now();
        drv.begin_control_release(50);
        drv.set_tx_release_deadline(Some(t0)); // already expired
        drv.sync_release_budget_limits(64, 16);
        let stamp = drv.current_j7_intent_stamp();
        let out = drv
            .emit_pos_force_j7(
                PosForceIntent {
                    kind: PosForceIntentKind::Target {
                        position: -0.2,
                        velocity: Some(0.5),
                        current_raw: None,
                    },
                    stamp,
                },
                stamp,
            )
            .unwrap();
        assert!(
            matches!(out, PosForceEmitOutcome::SentHoldInsteadOfTarget { joint: 6, .. }),
            "cutoff fallback must return SentHoldInsteadOfTarget, got {out:?}"
        );
        assert_eq!(
            drv.last_target_tx_sent_mask() & (1u64 << 6),
            0,
            "J7 continuity Hold fallback must not set J7 in last_target_tx_sent_mask"
        );
        assert!(
            drv.oldest_pending_tx_age().is_some(),
            "J7 continuity Hold fallback must keep pending deferral tracked for next release"
        );
    }
}

#[test]
fn dec_merge_g3_admission_accounting_cutoff_and_mit_recovery_miss() {
    use armd::driver::{ArmDriver, ArmDriverError, JointTarget, TxBudget};
    use armd::motor_mode::{
        ArmDriverModeAdapter, ModeProgress, ModeSwitch, ModeSwitchFailure, ModeSwitchPlan,
        ModeSwitchRecovery, ReleaseBudget as ModeReleaseBudget,
    };
    use armd::rt_core::budget::ReleaseBudget as CoreReleaseBudget;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;

    // 1. Pre-transmit final-gate refusal charges 0 TX attempts; WouldBlock charges 1 TX attempt.
    {
        let clock = MockClock::new();
        let (bus, drv, _cfg) = make_bus_and_driver(Some(clock.clone()), 16, true);
        let hook_clock = clock.clone();
        let hook_armed = Arc::new(AtomicBool::new(false));
        let hook_armed_c = Arc::clone(&hook_armed);
        let mut drv = drv.with_before_final_tx_gate_hook(Arc::new(move |_f| {
            if hook_armed_c.swap(false, Ordering::SeqCst) {
                hook_clock.advance(Duration::from_millis(12));
            }
        }));
        drv.set_torque(true).expect("enable torque");
        drv.set_external_pos_force_emitter(true);

        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.tx_log.clear();
            s.push_all_feedback();
        });
        let _ = drv.read_joint_states();

        let t0 = clock.now();
        hook_armed.store(true, Ordering::SeqCst);
        drv.begin_control_release(101);
        drv.set_tx_release_deadline(Some(t0 + Duration::from_millis(10)));
        drv.sync_release_budget_limits(64, 16);
        let (_, tx_before) = drv.release_budget_consumed();
        let targets = vec![JointTarget::position(0.0); 7];
        let _ = drv.write_joint_targets_bounded(&targets);
        let (_, tx_after_refusal) = drv.release_budget_consumed();
        hook_armed.store(false, Ordering::SeqCst);
        drv.set_tx_release_deadline(None);
        assert_eq!(
            tx_after_refusal.saturating_sub(tx_before),
            0,
            "final-gate pre-transmit DeadlinePassed refusal must charge 0 TX attempts"
        );
        assert!(
            bus.with(|s| s.tx_log.is_empty()),
            "final-gate pre-transmit refusal must submit 0 frames to CAN"
        );

        // Next release: transport returns WouldBlock on the first frame -> charges exactly 1 attempt.
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.tx_log.clear();
            s.push_all_feedback();
            s.fail_tx_once_after = Some(0);
        });
        let _ = drv.read_joint_states();
        let t1 = clock.now();
        drv.begin_control_release(102);
        drv.set_tx_release_deadline(Some(t1 + Duration::from_millis(10)));
        drv.sync_release_budget_limits(64, 16);
        let (_, tx_b2) = drv.release_budget_consumed();
        let _ = drv.write_joint_targets_bounded(&targets);
        let (_, tx_a2) = drv.release_budget_consumed();
        drv.set_tx_release_deadline(None);
        assert_eq!(
            tx_a2.saturating_sub(tx_b2),
            1,
            "transport WouldBlock at can.transmit must charge exactly 1 TX attempt"
        );
    }

    // 2. Admission invariant rejects invalid max_frames at Enable, ModeSwitch, and MIT recovery.
    {
        let clock = MockClock::new();
        let (bus, mut drv, _cfg) = make_bus_and_driver(Some(clock.clone()), 7, true);
        assert!(
            matches!(
                drv.set_torque(true),
                Err(ArmDriverError::WatchdogBudgetInsufficient {
                    max_frames: 7,
                    required: 8
                })
            ),
            "enable admission must reject max_frames=7 for 7 motors (requires 8)"
        );
        let mut valid_tb = TxBudget::default();
        valid_tb.max_frames = 8;
        drv.set_tx_budget(valid_tb);
        drv.set_torque(true).expect("enable with valid max_frames=8");

        // Tighten below 7+1=8 post-enable -> ModeSwitch admission must fail clean with WatchdogBudgetInsufficient.
        let mut low_tb = TxBudget::default();
        low_tb.max_frames = 7;
        drv.set_tx_budget(low_tb);
        let plan = ModeSwitchPlan::switch_axes(
            &[(0, armd::motor_mode::ControlMode::Impedance)],
            ModeSwitchRecovery::RollbackToPrevious,
        )
        .unwrap();
        let mut ms = ModeSwitch::new(plan);
        let now = clock.now();
        let mut ledger = CoreReleaseBudget::new(201, now, now + Duration::from_millis(10), 64, 7);
        let ms_budget = ModeReleaseBudget::from_ledger(
            &ledger,
            now,
            now + Duration::from_millis(10),
            Duration::from_millis(20),
            7,
        );
        let mut gate = || Ok(());
        let mut adapter = ArmDriverModeAdapter::new(&mut drv, &mut gate);
        let prog = ms.step_driver_with_ledger(&mut adapter, ms_budget, &mut ledger);
        assert!(
            matches!(
                prog,
                ModeProgress::FailedClean {
                    reason: ModeSwitchFailure::WatchdogBudgetInsufficient,
                    ..
                }
            ),
            "ModeSwitch admission must refuse max_frames=7 with 7 energized motors, got {prog:?}"
        );

        // MIT recovery admission with max_frames=7 and 7 energized motors must refuse too.
        let rest_arr = [0.0f32; armd::rt_core::mailbox::MAX_DOF];
        let mut arm_j = [0usize; armd::rt_core::mailbox::MAX_DOF];
        for (i, slot) in arm_j.iter_mut().take(6).enumerate() {
            *slot = i;
        }
        drv.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(false)),
            has_resting_pose: true,
            arm_joints: arm_j,
            arm_joints_len: 6,
            rest_positions: rest_arr,
            rest_pose_tolerance_rad: 0.25,
        });
        let mut rec_gate = || Ok(());
        let rec_err = drv.mit_expiry_recover_budgeted(
            now + Duration::from_millis(50),
            now,
            &mut rec_gate,
        );
        assert!(
            matches!(
                rec_err,
                Err(ArmDriverError::WatchdogBudgetInsufficient {
                    max_frames: 7,
                    required: 8
                })
            ),
            "MIT recovery admission must refuse max_frames=7 with 7 energized motors, got {rec_err:?}"
        );

        // 3. MIT recovery runtime miss: valid max_frames=8 + due energized axis + backpressure
        //    must fail closed with WatchdogContinuityMissed instead of silently yielding Pending.
        drv.set_tx_budget(valid_tb);
        clock.advance(Duration::from_millis(25));
        bus.with(|s| {
            s.tx_log.clear();
            for m in s.motors.iter_mut() {
                m.q = 0.0;
                m.v = 0.0;
            }
            s.push_all_feedback();
        });
        drv.begin_control_release(202);
        drv.read_joint_states().unwrap();
        bus.with(|s| s.fail_tx_once_after = Some(0));
        let now2 = clock.now();
        drv.set_tx_release_deadline(Some(now2 + Duration::from_millis(50)));
        let miss = drv.mit_expiry_recover_budgeted(
            now2 + Duration::from_millis(50),
            now2,
            &mut rec_gate,
        );
        drv.set_tx_release_deadline(None);
        assert!(
            matches!(miss, Err(ArmDriverError::WatchdogContinuityMissed { .. })),
            "MIT recovery must fail closed with WatchdogContinuityMissed on due-axis backpressure, got {miss:?}"
        );
    }
}
