
/// Blocker 2 dual-owner regression (Legacy + RT Executor):
/// Invalidating J7 verification/mode (e.g. disabling torque) after `J7_FEEDBACK_STALE` latches
/// MUST NOT bypass the `<= 100 ms` clear check; J7 at 101..=250 ms is refused, and J7 at exact
/// 100 ms succeeds.
#[test]
fn dual_owner_j7_clear_fail_closed_when_unverified_and_at_100ms_boundary() {
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        rig.bus.with(|s| s.motors[6].mute_feedback = true);
        for _ in 0..16 {
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            if rig.inner().safety.fault_code() == Some(FaultCode::J7FeedbackStale) {
                break;
            }
        }
        assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::J7FeedbackStale));

        // Disable torque so driver invalidates active pos-force mode / verification, then deliver
        // J7 feedback aged 150 ms (101..=250 ms, so `is_feedback_valid()` is true while J7 > 100 ms).
        // Run 3 control releases at rest so R10's K=3 rest-pose gate authorizes `set_torque(false)`.
        rig.bus.with(|s| {
            s.motors[6].mute_feedback = false;
            s.immediate_replies = true;
            s.push_all_feedback();
        });
        for _ in 0..3 {
            rig.step();
        }
        {
            let mut drv = rig.inner_mut().driver.as_mut().unwrap().write().unwrap();
            drv.set_torque(false).expect("disable torque");
        }
        rig.bus.with(|s| {
            s.immediate_replies = false;
            s.motors[6].mute_feedback = true;
        });
        rig.clock.advance(ms(140));
        rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig.step_dt(0.01, false);
        assert!(
            rig.inner().driver.as_ref().unwrap().read().unwrap().is_feedback_valid(),
            "{owner:?}: general 250 ms feedback validity is true at 150 ms"
        );
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(err.contains("J7") || err.contains("feedback"), "{owner:?}: {err}");
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                assert_eq!(
                    fx.core.clear_fault_executor_bounded(dl).unwrap_err(),
                    armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::J7FeedbackStale),
                    "Executor must refuse unverified J7 at 150 ms"
                );
            }
        }

        // Exact inclusive 100 ms boundary -> clears cleanly!
        rig.bus.with(|s| {
            s.motors[6].mute_feedback = false;
            s.push_all_feedback();
        });
        // Establish fresh empty-RX boundary + decode sample at t=0, then advance exact 100 ms.
        {
            let mut drv = rig.inner_mut().driver.as_mut().unwrap().write().unwrap();
            drv.read_joint_states().unwrap();
        }
        rig.bus.with(|s| s.push_all_feedback());
        if owner == Owner::Executor {
            let now = armd::transport::DriverClock::now(&rig.clock);
            let _ = rig.inner_mut().poll_hardware(&armd::rt_core::ops::ServiceBudget::for_release(now, now + ms(20)));
        } else {
            rig.inner_mut().driver.as_mut().unwrap().write().unwrap().read_joint_states().unwrap();
        }
        rig.clock.advance(ms(100));
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                assert_eq!(inner.clear_fault().expect("exact 100 ms must clear"), SafetyState::Idle);
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                assert_eq!(
                    fx.core.clear_fault_executor_bounded(dl).expect("exact 100 ms must clear"),
                    SafetyState::Idle
                );
            }
        }
    }
}

/// R2 Major 2 dual-owner regression (Legacy + RT Executor):
/// Backlog stall accounting (`CAN_TX_STALLED` transition or subsequent backlog stall tick —
/// including suppressed RT deferred-logging ticks that emit nothing) MUST use its own throttle
/// and NEVER suppress a genuine `"Stopped hold output failed"` hard write error on the next release.
#[test]
fn dual_owner_backlog_stall_diagnostic_never_suppresses_stopped_hold_output_failed() {
    use std::sync::Mutex;

    struct CaptureHoldErrors(Arc<Mutex<Vec<String>>>);
    struct MsgVisitor(String);
    impl tracing::field::Visit for MsgVisitor {
        fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
            if field.name() == "message" {
                self.0 = format!("{value:?}");
            }
        }
    }
    impl tracing::Subscriber for CaptureHoldErrors {
        fn enabled(&self, meta: &tracing::Metadata<'_>) -> bool {
            *meta.level() <= tracing::Level::ERROR
        }
        fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }
        fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
        fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
        fn event(&self, event: &tracing::Event<'_>) {
            let mut v = MsgVisitor(String::new());
            event.record(&mut v);
            if v.0.contains("Stopped hold output") {
                self.0.lock().unwrap().push(v.0);
            }
        }
        fn enter(&self, _: &tracing::span::Id) {}
        fn exit(&self, _: &tracing::span::Id) {}
    }

    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new(owner, base_cfg(), None);
        if owner == Owner::Executor {
            rig.inner_mut().safety.set_off_thread_reclaim(true);
        }
        rig.inner_mut()
            .safety
            .trigger_fault_coded(FaultCode::Other, FaultReason::Other("backlog-then-error".into()));
        rig.inner_mut().safety.drain_log_events_off_thread();

        // 1. Stall stopped-hold backlog until `CAN_TX_STALLED` latches, plus 1 extra backlog tick
        //    (testing both transition and already-latched backlog accounting).
        rig.bus.with(|s| s.tx_stall = true);
        let mut stalled = false;
        for _ in 0..8 {
            rig.step();
            if owner == Owner::Executor {
                rig.inner_mut().safety.drain_log_events_off_thread();
            }
            if rig.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
                stalled = true;
                break;
            }
        }
        assert!(stalled, "{owner:?}: expected stopped-hold CAN_TX_STALLED");
        // One more already-latched backlog tick right before the hard write error.
        rig.step();
        if owner == Owner::Executor {
            rig.inner_mut().safety.drain_log_events_off_thread();
        }

        // 2. Immediately on the very next release (20 ms later, well inside 1 s!), inject a hard
        //    write error: `"Stopped hold output failed"` MUST emit immediately (NOT suppressed)!
        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let sub = CaptureHoldErrors(Arc::clone(&lines));
        tracing::subscriber::with_default(sub, || {
            rig.bus.with(|s| {
                s.tx_stall = false;
                s.tx_error = true;
            });
            rig.step();
            if owner == Owner::Executor {
                rig.inner_mut().safety.drain_log_events_off_thread();
            }
        });
        let captured = lines.lock().unwrap().clone();
        assert_eq!(
            captured.len(),
            1,
            "{owner:?}: backlog stall must NEVER suppress immediate Stopped hold output failed: {captured:?}"
        );
        assert_eq!(rig.inner().hold_tx_error_suppressed(), 0);
    }
}

/// R3 Major 2: a provably fresh J7 RX sample arriving between two stale output passes MUST start
/// a fresh staleness episode (bound to `pf_fresh_gen`), so an earlier stale output cannot make
/// the next stale output prematurely trip `J7_FEEDBACK_STALE` when the newest sample is < limit.
#[test]
fn dual_owner_fresh_j7_rx_between_two_stale_outputs_resets_staleness_episode() {
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        // 1. Sample #1 at t = 0; mute J7 and advance 105 ms -> first stale output (105 ms < 250 ms).
        rig.bus.with(|s| s.motors[6].mute_feedback = true);
        rig.clock.advance(ms(105));
        rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig.step_dt(DT, false);
        assert!(
            rig.inner().safety.state().is_operational(),
            "{owner:?}: 105 ms stale must not fault yet: {:?}",
            rig.inner().safety.fault()
        );

        // 2. At t = 240 ms, a provably fresh J7 RX sample (#2) arrives via RX poll ONLY (no
        //    output pass observes it while fresh!), establishing a new empty-queue bound and
        //    advancing `pf_fresh_gen`.
        rig.clock.advance(ms(135));
        rig.bus.with(|s| {
            s.motors[6].mute_feedback = false;
            s.push_all_feedback();
        });
        {
            let bus = rig.bus.clone();
            let drv = rig.inner_mut().driver.as_mut().unwrap();
            let mut g = drv.write().unwrap();
            // First poll drains/sets rx_empty_instant at t = 240 ms; second decodes bounded fresh J7.
            let _ = g.read_joint_states().unwrap();
            bus.with(|s| s.push_all_feedback());
            let _ = g.read_joint_states().unwrap();
            assert!(g.pos_force().pos_force_feedback_fresh(), "{owner:?}: sample #2 must be provably fresh at t=240 ms");
        }
        rig.bus.with(|s| s.motors[6].mute_feedback = true);

        // 3. Output resumes at t = 350 ms: 110 ms since fresh sample #2 (350 ms since sample #1!).
        //    Because sample #2 started a new episode (`pf_fresh_gen` advanced), J7 is only 110 ms
        //    stale (< 250 ms) and MUST NOT prematurely latch `J7_FEEDBACK_STALE`!
        rig.clock.advance(ms(110));
        rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig.step_dt(DT, false);
        assert!(
            rig.inner().safety.state().is_operational(),
            "{owner:?}: 110 ms since fresh sample #2 must NOT latch J7_FEEDBACK_STALE (old timer leaked): {:?}",
            rig.inner().safety.fault()
        );

        // 4. Advance 150 ms more (260 ms since sample #2 >= 250 ms limit) -> NOW latches recoverable
        //    `J7_FEEDBACK_STALE` cleanly!
        rig.clock.advance(ms(150));
        rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig.step_dt(DT, false);
        assert_eq!(
            rig.inner().safety.fault_code(),
            Some(FaultCode::J7FeedbackStale),
            "{owner:?}: expected J7_FEEDBACK_STALE once sample #2 exceeds 250 ms"
        );
        assert!(rig.inner().safety.recoverable());
    }
}

/// R3 Major 3: on RT Executor, an authorized stop applied before Step 2 RX causes `receive_feedback`
/// to drop older-generation holds via `drop_stopped_hold_tx`. Step 5's newly queued holds under the
/// new stop generation MUST NOT inherit carried `hold_key_ages` from the previous stop generation.
#[test]
fn rt_executor_stop_generation_emptied_in_rx_never_inherits_prior_hold_backlog_age() {
    let mut rig = DualRig::new(Owner::Executor, base_cfg(), None);
    // Wire the executor's `StopRequests` into `core` and `drv.estop_gate` exactly like `spawn_executor`.
    match &mut rig.owner {
        RigOwner::Executor { fx, .. } => {
            let stops = fx.stops().clone();
            fx.core.attach_stop_requests(stops);
            let gate = fx.core.estop_gate();
            fx.core.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
        }
        RigOwner::Legacy(_) => unreachable!(),
    }
    rig.inner_mut()
        .safety
        .trigger_fault_coded(FaultCode::Other, FaultReason::Other("stop-gen-reset".into()));
    assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::Other));

    // 1. Stall stopped-hold TX for 2 ticks (20 ms elapsed on queued hold keys, < 45 ms limit):
    //    `CAN_TX_STALLED` must NOT latch yet, and `hold_key_ages` now holds ~20 ms of age.
    rig.bus.with(|s| s.tx_stall = true);
    rig.step(); // tick 1: stages keys at t0 (age 0 ms)
    rig.step(); // tick 2: +20 ms (age 20 ms < 45 ms)
    assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::Other));

    // 2. Request an authorized stop (bumping `stop_gen`!) and advance 30 ms (> 45 ms combined with
    //    prior 20 ms if the old age leaked!). During this release: Step 1 applies the stop, Step 2
    //    `receive_feedback` calls `drop_stopped_hold_tx` (clearing both old holds AND old ages),
    //    and Step 5 stages fresh holds under the new generation (age 0 ms!).
    match &mut rig.owner {
        RigOwner::Executor { fx, .. } => {
            fx.stops().request();
        }
        RigOwner::Legacy(_) => unreachable!(),
    }
    rig.clock.advance(ms(30));
    rig.bus.with(|s| s.push_all_feedback());
    rig.step_dt(DT, false);
    assert_eq!(
        rig.inner().safety.fault_code(),
        Some(FaultCode::Other),
        "new stop generation must NOT inherit prior-generation hold backlog age and latch CAN_TX_STALLED"
    );

    // 3. Only after a genuine new >= 45 ms backlog accumulates under the new generation (3 × 20 ms
    //    = 60 ms >= 45 ms) does `CAN_TX_STALLED` latch.
    let mut stalled = false;
    for _ in 0..4 {
        rig.step();
        if rig.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
            stalled = true;
            break;
        }
    }
    assert!(stalled, "genuine new >= 45 ms backlog under the new stop generation must latch CAN_TX_STALLED");
}

/// R3 Major 1: when `J7_FEEDBACK_STALE` is co-latched with `HardwareFault` and J7 feedback is
/// stale (`> 100 ms`), BOTH Legacy `clear_fault` and RT Executor `clear_fault_executor` refuse
/// with `J7_FEEDBACK_STALE` BEFORE issuing any physical motor fault-reset (`0xFB`) command.
#[test]
fn clear_fault_refuses_hardware_reset_when_j7_feedback_is_stale() {
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        // Latch both J7FeedbackStale and HardwareFault (motor error code 0x0B on J1), clearing any
        // pre-fault buffered `FakeBus` replies from rig setup so `clear_fault`'s read sees live state.
        rig.bus.with(|s| {
            s.rx.clear();
            s.pending.clear();
            s.motors[0].state_override = Some(0x0B);
            s.motors[6].mute_feedback = true;
        });
        rig.clock.advance(ms(260));
        rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig.step_dt(DT, false);
        assert!(rig.inner().safety.has_latched_fault_kind(armd::safety::FaultKind::J7FeedbackStale));
        // Push one more live J1..J6 cycle (with J1 still at 0x0B, J7 muted) so `s.pending` has no
        // non-fault replies and `clear_fault` observes both live HardwareFault and stale J7.
        rig.bus.with(|s| {
            s.rx.clear();
            s.pending.clear();
            for i in 0..6 {
                s.push_feedback(i);
            }
        });

        rig.bus.clear_log();
        let err = match owner {
            Owner::Legacy => rig.inner_mut().clear_fault().unwrap_err(),
            Owner::Executor => {
                let deadline = std::time::Instant::now() + Duration::from_secs(1);
                rig.inner_mut().clear_fault_executor(deadline).unwrap_err()
            }
        };
        let err_msg = err.to_string();
        assert!(
            err_msg.contains("J7") || err_msg.contains("gripper") || err_msg.contains("pos-force"),
            "{owner:?}: stale J7 must refuse before hardware fault reset: {err:?} ({err_msg})"
        );
        let reset_frames: Vec<_> = rig
            .bus
            .tx_log()
            .into_iter()
            .filter(|f| f.data == [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB])
            .collect();
        assert!(
            reset_frames.is_empty(),
            "{owner:?}: must emit ZERO 0xFB hardware-reset frames when J7 is stale: {reset_frames:?}"
        );
    }
}

/// R3 Minor 1: unfenced J1–J6 MIT (`0x001..=0x006`) + J7 PosForce (`0x307`) dual-owner `home`
/// regression verifying that during an 80+ ms control-loop stall all six MIT frames continue
/// transmitting while `0x307` is absent and `0xCC` polls J7, then `0x307` resumes cleanly.
#[test]
fn dual_owner_mit_j1_j6_posforce_j7_80ms_stall_during_home_continues_mit_frames() {
    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        // Switch J1–J6 into Damiao MIT mode while J7 remains verified `PosForce`.
        {
            rig.bus.with(|s| {
                s.immediate_replies = true;
                for m in &mut s.motors[0..6] {
                    m.set_reg_u32(
                        armd::protocol::damiao::RID_CTRL_MODE,
                        armd::protocol::damiao::CTRL_MODE_MIT,
                    );
                }
            });
            let holds: Vec<armd::driver::JointTarget> = (0..7)
                .map(|i| armd::driver::JointTarget {
                    position: rig.inner().measured_positions[i],
                    velocity: Some(0.0),
                    kp: Some(40.0),
                    kd: Some(2.0),
                    torque: Some(0.0),
                })
                .collect();
            let modes = [
                armd::driver::JointMode::Mit,
                armd::driver::JointMode::Mit,
                armd::driver::JointMode::Mit,
                armd::driver::JointMode::Mit,
                armd::driver::JointMode::Mit,
                armd::driver::JointMode::Mit,
                armd::driver::JointMode::Position,
            ];
            let drv = rig.inner_mut().driver.as_mut().unwrap();
            drv.write().unwrap().joint_mode_mut().set_joint_modes(&modes, &holds).expect("switch J1–J6 to MIT");
            rig.bus.with(|s| {
                s.immediate_replies = false;
                s.push_all_feedback();
            });
            rig.step();
        }

        let ep = rig.inner().safety.epoch_id();
        let (_, _home_id, _) = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit MIT+PosForce home");
            SupervisorInner::jog_action(admitted, vec![0.0; 7], Some(0.6), Some(ep), "home")
                .expect("start MIT+PosForce home")
        };
        for _ in 0..3 {
            rig.step();
            assert!(rig.inner().safety.state().is_operational());
        }

        // Inject 80+ ms stall (105 ms queue-bound gap): J7 > 100 ms sends freeze frame (`vel=0`,
        // last fresh pos) + 0xCC refresh while all six J1–J6 MIT frames (`0x001..=0x006`) transmit cleanly!
        let last_fresh_j7 = rig.inner().measured_positions[6];
        rig.bus.with(|s| s.push_all_feedback());
        rig.clock.advance(ms(105));
        rig.bus.clear_log();
        rig.step_dt(DT, false);

        assert!(
            rig.inner().safety.state().is_operational(),
            "{owner:?}: MIT+PosForce 80+ ms stall must not fault: {:?}",
            rig.inner().safety.fault()
        );
        let stale_log = rig.bus.tx_log();
        assert_j7_freeze_frames(
            &j7_pf_frames(&stale_log),
            last_fresh_j7,
            j7_pf_current_raw(&base_cfg()),
            &format!("{owner:?} MIT+PosForce 105 ms stall"),
        );
        for id in 1u32..=6 {
            assert!(
                stale_log.iter().any(|f| f.id == id),
                "{owner:?}: expected MIT wire frame 0x{id:03X} for J{id} while J7 frozen: {stale_log:?}"
            );
        }
        assert!(
            !j7_refresh_frames(&stale_log).is_empty(),
            "{owner:?}: expected J7 0xCC refresh: {stale_log:?}"
        );

        // Next fresh tick: moving/fresh 0x307 resumes alongside J1–J6 MIT frames!
        rig.bus.clear_log();
        rig.step();
        let fresh_log = rig.bus.tx_log();
        assert!(
            j7_pf_frames(&fresh_log)
                .iter()
                .any(|f| u16::from_le_bytes([f.data[4], f.data[5]]) > 0),
            "{owner:?}: expected fresh moving 0x307 (vel_raw > 0) to resume once J7 feedback is fresh"
        );
        for id in 1u32..=6 {
            assert!(
                fresh_log.iter().any(|f| f.id == id),
                "{owner:?}: expected MIT wire frame 0x{id:03X} after J7 recovery"
            );
        }
    }
}

/// Round 4 Blocker regression (Legacy + RT Executor):
/// 1. Stale J7 (> 100 ms) while closing, then STOP -> next tick sends a `0x307` FREEZE frame
///    (`vel_raw == 0`, `pos == last fresh measured J7 position`, same current cap), NEVER the
///    closing target.
/// 2. Same for E-stop (including past 250 ms while < 500 ms `BUS_LOSS`).
/// 3. While J7 is stale (> 100 ms, before 250 ms fault): a running gripper action ends immediately
///    with `J7_FEEDBACK_STALE`, no new gripper targets are accepted (`start_gripper`, `jog_action`
///    changing J7 refused with `J7_FEEDBACK_STALE`; `servo` holds J7 frozen while J1–J6 continue),
///    and NO moving `0x307` target is ever sent on the wire while stale.
#[test]
fn dual_owner_stale_j7_closing_stop_and_estop_send_freeze_frame_and_refuse_new_targets() {
    use armd::safety::StopPolicy;

    let pf_cur = j7_pf_current_raw(&base_cfg());
    for owner in [Owner::Legacy, Owner::Executor] {
        // --- (1) Stale J7 while closing, then STOP -> next tick sends 0x307 freeze frame ---
        {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            // Wire `StopRequests` + `EstopGate` on Executor so `fx.stops().request()` exercises
            // the full urgent-stop path end to end.
            if let RigOwner::Executor { fx, .. } = &mut rig.owner {
                let stops = fx.stops().clone();
                fx.core.attach_stop_requests(stops);
                let gate = fx.core.estop_gate();
                fx.core.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
            }
            // Position J7 open at -3.0 rad with fresh feedback.
            rig.bus.with(|s| {
                s.motors[6].q = -3.0;
                s.push_all_feedback();
            });
            rig.step();
            rig.inner_mut().commanded_positions[6] = -3.0;
            rig.inner_mut().target_positions[6] = -3.0;

            let ep = rig.inner().safety.epoch_id();
            let req = GripperRequest {
                command: GripperCommand::Close,
                fraction: None,
                grasp: false,
                speed: 0.30,
                timeout_s: Some(15.0),
                tag: None,
            };
            let (grip_id, _) = {
                let inner = rig.inner_mut();
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit gripper close");
                SupervisorInner::start_gripper(admitted, req, ep).expect("start gripper close")
            };
            // Run 5 fresh ticks so J7 actively closes toward 0.0 rad (moving 0x307 frames).
            for _ in 0..5 {
                rig.step();
                assert!(rig.inner().safety.state().is_operational());
            }
            assert!(
                rig.inner().last_action.as_ref().is_some_and(|a| a.id == grip_id && a.is_running()),
                "{owner:?}: gripper close should still be running"
            );
            let last_fresh_pos = rig.inner().measured_positions[6];
            assert!(
                last_fresh_pos < -2.0,
                "{owner:?}: J7 should still be mid-stroke far from closed 0.0, got {last_fresh_pos}"
            );

            // J7 goes stale (> 100 ms) while J1–J6 stay fresh, then STOP arrives!
            // Clear FakeBus `rx`/`pending` so no pre-mute J7 reply leaks out on a later WouldBlock.
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].mute_feedback = true;
            });
            rig.clock.advance(ms(115));
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            match &mut rig.owner {
                RigOwner::Legacy(inner) => {
                    assert!(inner.authorized_stop());
                }
                RigOwner::Executor { fx, .. } => {
                    fx.stops().request();
                }
            }
            rig.bus.clear_log();
            rig.step_dt(DT, false);

            let stop_log = rig.bus.tx_log();
            let stop_j7 = j7_pf_frames(&stop_log);
            assert_j7_freeze_frames(
                &stop_j7,
                last_fresh_pos,
                pf_cur,
                &format!("{owner:?} stale J7 closing + STOP"),
            );
            assert!(
                !j7_refresh_frames(&stop_log).is_empty(),
                "{owner:?}: expected J7 0xCC refresh after STOP on stale J7"
            );
        }

        // --- (2) Stale J7 while closing, then E-stop -> next tick sends 0x307 freeze frame ---
        {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            if let RigOwner::Executor { fx, .. } = &mut rig.owner {
                let stops = fx.stops().clone();
                fx.core.attach_stop_requests(stops);
                let gate = fx.core.estop_gate();
                fx.core.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
            }
            rig.bus.with(|s| {
                s.motors[6].q = -3.0;
                s.push_all_feedback();
            });
            rig.step();
            rig.inner_mut().commanded_positions[6] = -3.0;
            rig.inner_mut().target_positions[6] = -3.0;

            let ep = rig.inner().safety.epoch_id();
            let req = GripperRequest {
                command: GripperCommand::Close,
                fraction: None,
                grasp: false,
                speed: 0.30,
                timeout_s: Some(15.0),
                tag: None,
            };
            {
                let inner = rig.inner_mut();
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit gripper close");
                SupervisorInner::start_gripper(admitted, req, ep).expect("start gripper close");
            }
            for _ in 0..5 {
                rig.step();
                assert!(rig.inner().safety.state().is_operational());
            }
            // J7 goes stale (> 100 ms) while J1–J6 stay fresh across normal ticks, then E-stop triggers!
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].mute_feedback = true;
            });
            for _ in 0..6 {
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
                rig.step_dt(DT, false);
            }
            // Capture the last fresh measured J7 position after any reply already queued prior to
            // muting J7 has been decoded (still mid-stroke far from closed 0.0).
            let last_fresh_pos = rig.inner().measured_positions[6];
            assert!(last_fresh_pos < -2.0);
            match &mut rig.owner {
                RigOwner::Legacy(inner) => {
                    inner.apply_stop_policy(StopPolicy::EStopLatch);
                }
                RigOwner::Executor { fx, .. } => {
                    fx.core.e_stop_latched.store(true, Ordering::SeqCst);
                    fx.core.requested_estop_count.fetch_add(1, Ordering::SeqCst);
                }
            }
            rig.bus.clear_log();
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            assert_eq!(*rig.inner().safety.state(), SafetyState::EStop);
            let estop_log = rig.bus.tx_log();
            assert_j7_freeze_frames(
                &j7_pf_frames(&estop_log),
                last_fresh_pos,
                pf_cur,
                &format!("{owner:?} stale J7 closing + E-stop"),
            );
            for j in 1u32..=6 {
                assert!(
                    estop_log.iter().any(|f| f.id == 0x100 + j),
                    "{owner:?}: expected fresh J{j} stopped-hold alongside J7 freeze on E-stop"
                );
            }

            // Continue past 250 ms (to ~300 ms, still < 500 ms BUS_LOSS): E-stop STILL sends J7 freeze!
            for tick in 0..8 {
                rig.bus.clear_log();
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
                rig.step_dt(DT, false);
                assert_j7_freeze_frames(
                    &j7_pf_frames(&rig.bus.tx_log()),
                    last_fresh_pos,
                    pf_cur,
                    &format!("{owner:?} E-stop sustained stale tick {tick}"),
                );
            }

            // Extreme case: single 115 ms all-joint stall right before an E-stop tick (even when
            // J1–J6 feedback queue bound is > 100 ms stale), J7 MUST STILL receive its 0x307 freeze frame!
            rig.clock.advance(ms(115));
            rig.bus.clear_log();
            rig.step_dt(DT, false);
            assert_j7_freeze_frames(
                &j7_pf_frames(&rig.bus.tx_log()),
                last_fresh_pos,
                pf_cur,
                &format!("{owner:?} 115 ms all-joint stall + E-stop"),
            );
        }

        // --- (3) Running gripper action ends with J7_FEEDBACK_STALE; no new gripper target accepted/sent ---
        {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            rig.bus.with(|s| {
                s.motors[6].q = -3.0;
                s.push_all_feedback();
            });
            rig.step();
            rig.inner_mut().commanded_positions[6] = -3.0;
            rig.inner_mut().target_positions[6] = -3.0;

            let ep = rig.inner().safety.epoch_id();
            let req = GripperRequest {
                command: GripperCommand::Close,
                fraction: None,
                grasp: false,
                speed: 0.30,
                timeout_s: Some(15.0),
                tag: None,
            };
            let (grip_id, _) = {
                let inner = rig.inner_mut();
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit gripper close");
                SupervisorInner::start_gripper(admitted, req, ep).expect("start gripper close")
            };
            for _ in 0..4 {
                rig.step();
                assert!(rig.inner().safety.state().is_operational());
            }
            let last_fresh_pos = rig.inner().measured_positions[6];

            // J7 becomes stale (115 ms > 100 ms, still < 250 ms fault limit):
            // running gripper action MUST end immediately with J7_FEEDBACK_STALE, and wire sends
            // ONLY the 0x307 freeze frame (vel_raw == 0 at last_fresh_pos)!
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].mute_feedback = true;
            });
            rig.clock.advance(ms(115));
            rig.bus.clear_log();
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);

            assert!(
                rig.inner().safety.state().is_operational(),
                "{owner:?}: 115 ms staleness must not prematurely latch 250 ms fault: {:?}",
                rig.inner().safety.fault()
            );
            let act = rig.inner().last_action.as_ref().expect("finished gripper action");
            assert_eq!(act.id, grip_id);
            assert_eq!(act.state, "failed");
            assert_eq!(act.code.as_deref(), Some("J7_FEEDBACK_STALE"));
            assert_eq!(
                rig.inner().action_outcome(armd::rt_core::broker::ActionId(grip_id)),
                Some(armd::rt_core::broker::Outcome::Failed("J7_FEEDBACK_STALE"))
            );
            assert_j7_freeze_frames(
                &j7_pf_frames(&rig.bus.tx_log()),
                last_fresh_pos,
                pf_cur,
                &format!("{owner:?} running gripper stale termination"),
            );

            // While J7 is still stale (< 250 ms, Operational): new gripper targets are REFUSED!
            let ep_now = rig.inner().safety.epoch_id();
            for cmd in [GripperCommand::Close, GripperCommand::Open] {
                let err = {
                    let inner = rig.inner_mut();
                    let stamp = inner.current_admission_stamp();
                    let admitted = inner.check_admission(stamp).expect("admit check");
                    SupervisorInner::start_gripper(
                        admitted,
                        GripperRequest {
                            command: cmd,
                            fraction: None,
                            grasp: false,
                            speed: 0.30,
                            timeout_s: Some(10.0),
                            tag: None,
                        },
                        ep_now,
                    )
                    .unwrap_err()
                };
                match err {
                    armd::ArmError::RejectedStatic { status: 409, code, .. } => {
                        assert_eq!(code, "J7_FEEDBACK_STALE", "{owner:?}: wrong reject code");
                    }
                    other => panic!("{owner:?}: expected 409 J7_FEEDBACK_STALE for {cmd:?}, got {other:?}"),
                }
            }
            // Jog changing J7 target is also refused with J7_FEEDBACK_STALE!
            let jog_err = {
                let inner = rig.inner_mut();
                let mut target = inner.commanded_positions.clone();
                target[6] = 0.0;
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit jog check");
                SupervisorInner::jog_action(admitted, target, Some(0.5), Some(ep_now), "joint_move")
                    .unwrap_err()
            };
            match jog_err {
                armd::ArmError::RejectedStatic { status: 409, code, .. } => {
                    assert_eq!(code, "J7_FEEDBACK_STALE", "{owner:?}: jog changing J7 must reject J7_FEEDBACK_STALE");
                }
                other => panic!("{owner:?}: expected 409 J7_FEEDBACK_STALE on jog changing J7, got {other:?}"),
            }
            // Servo attempting a new J7 target (0.0) holds J7 frozen while J1–J6 continue, and
            // wire emits ONLY the freeze frame (vel_raw == 0 at last_fresh_pos, NEVER 0.0)!
            {
                let inner = rig.inner_mut();
                let mut servo_t = inner.commanded_positions.clone();
                servo_t[0] += 0.05;
                servo_t[6] = 0.0;
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit servo");
                SupervisorInner::servo(admitted, servo_t, ep_now).expect("servo J1-J6 continues");
            }
            rig.bus.clear_log();
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            assert_j7_freeze_frames(
                &j7_pf_frames(&rig.bus.tx_log()),
                last_fresh_pos,
                pf_cur,
                &format!("{owner:?} servo while J7 stale"),
            );
        }
    }
}

/// Round 4 Major regression (Legacy + RT Executor):
/// `CAN_TX_STALLED` counts per-motor lack of progress on stopped-hold (ticks where a motor's due
/// hold frame did not reach the transport — queued, failed hard, or expired), while idle /
/// nothing-due never counts:
/// 1. Hard-error streak with live RX (`tx_error = true`) -> latches `CAN_TX_STALLED`.
/// 2. All-expired streak (`TxBatchOutcome::Expired { dropped > 0, pending: 0 }`) -> latches `CAN_TX_STALLED`.
/// 3. Idle / disabled with nothing due (even with `tx_error = true` on bus) -> NO fault.
#[test]
fn dual_owner_stopped_hold_per_motor_lack_of_progress_hard_error_all_expired_and_idle() {
    for owner in [Owner::Legacy, Owner::Executor] {
        // --- (1) Hard-error streak with live RX -> CAN_TX_STALLED ---
        {
            let mut rig = DualRig::new(owner, base_cfg(), None);
            rig.inner_mut()
                .safety
                .trigger_fault_coded(FaultCode::Other, FaultReason::Other("hard-error streak".into()));
            rig.bus.with(|s| s.tx_error = true);
            let mut latched = false;
            for _ in 0..6 {
                rig.step();
                if rig.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
                    latched = true;
                    break;
                }
            }
            assert!(
                latched,
                "{owner:?}: hard TX error streak with live RX must latch CAN_TX_STALLED"
            );
            let detail = rig.inner().safety.tx_stall_detail().expect("tx_stall_detail");
            assert!(detail.is_hold && detail.queued == 0 && detail.consecutive_ticks >= 2, "{detail:?}");
        }

        // --- (2) All-expired streak (`pending == 0`, every due frame dropped expired) -> CAN_TX_STALLED ---
        {
            let budget = TxBudget {
                max_frames: 14,
                max_duration: ms(10),
                frame_max_age: ms(45),
            };
            let mut rig = DualRig::new(owner, base_cfg(), Some(budget));
            rig.inner_mut()
                .safety
                .trigger_fault_coded(FaultCode::Other, FaultReason::Other("all-expired streak".into()));
            // `tx_stall = true` + `stall_step = 50 ms` (> 45 ms `frame_max_age`): attempt 1 stalls
            // and advances clock 50 ms so post-pass `drop_stale` drops EVERY hold frame
            // (`TxBatchOutcome::Expired { dropped: 7, pending: 0 }`) on every tick!
            rig.bus.with(|s| {
                s.tx_stall = true;
                s.stall_step = ms(50);
            });
            let mut latched = false;
            for _ in 0..5 {
                rig.bus.with(|s| s.push_all_feedback());
                rig.step_dt(DT, false);
                let pending_hold = rig
                    .inner()
                    .driver
                    .as_ref()
                    .unwrap()
                    .read()
                    .unwrap()
                    .tx().pending_hold_tx_len();
                assert_eq!(pending_hold, 0, "{owner:?}: all-expired pass must leave pending == 0");
                if rig.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
                    latched = true;
                    break;
                }
            }
            assert!(
                latched,
                "{owner:?}: all-expired stopped-hold streak (pending == 0) must latch CAN_TX_STALLED"
            );
            let detail = rig.inner().safety.tx_stall_detail().expect("tx_stall_detail");
            assert!(detail.is_hold && detail.queued == 0 && detail.dropped > 0, "{detail:?}");
        }

        // --- (3) Idle / nothing due (un-torqued Idle AND disabled Fault) -> NEVER CAN_TX_STALLED ---
        {
            // (3a) Idle with torque off (`!is_torqued`): nothing due even if bus has tx_error = true.
            let mut rig_idle = DualRig::new(owner, base_cfg(), None);
            rig_idle.bus.with(|s| s.immediate_replies = true);
            {
                let mut drv = rig_idle.inner_mut().driver.as_mut().unwrap().write().unwrap();
                drv.set_torque(false).expect("disable torque");
            }
            rig_idle.inner_mut().is_torqued = false;
            rig_idle.inner_mut().torque_intent = armd::TorqueIntent::Off;
            rig_idle.inner_mut().safety.set_torque(false).expect("idle state");
            rig_idle.bus.with(|s| {
                s.immediate_replies = false;
                s.tx_error = true;
            });
            for _ in 0..10 {
                rig_idle.step();
                assert_eq!(
                    *rig_idle.inner().safety.state(),
                    SafetyState::Idle,
                    "{owner:?}: idle with nothing due must NEVER fault: {:?}",
                    rig_idle.inner().safety.fault()
                );
            }

            // (3b) Stopped Fault with torque disabled (`EnableState::Disabled`, 0 frames due):
            //      even across 10 ticks with `tx_error = true`, must NEVER escalate to CAN_TX_STALLED.
            rig_idle
                .inner_mut()
                .safety
                .trigger_fault_coded(FaultCode::Other, FaultReason::Other("disabled fault".into()));
            let ep = rig_idle.inner().safety.epoch_id();
            for _ in 0..10 {
                rig_idle.step();
                assert_eq!(rig_idle.inner().safety.epoch_id(), ep);
                assert_eq!(
                    rig_idle.inner().safety.fault_code(),
                    Some(FaultCode::Other),
                    "{owner:?}: disabled stopped state with nothing due must NEVER latch CAN_TX_STALLED"
                );
            }
        }
    }
}

/// Round 5 B1 regression:
/// A J7-only feedback outage trips the 45 ms MIT deadline fence before the 100 ms J7 freeze
/// threshold. Both driver-level fenced `write_estop_hold_bounded` AND supervisor-level STOP and
/// E-stop (Legacy + RT Executor) MUST still emit J7's `0x307` freeze/hold frame BEFORE any MIT
/// fence early-return, while suppressing ONLY the MIT/arm joints' output (ZERO MIT frames).
#[test]
fn dual_owner_tripped_mit_fence_j7_outage_stop_and_estop_still_send_freeze() {
    use armd::driver::{ArmDriver, ArmDriverError, DamiaoArmDriver, DamiaoControlMode, JointMode, JointTarget};
    use armd::mit::{MitOwner, MIT_DEADLINE};
    use armd::safety::StopPolicy;
    use armd::transport::CanFrame;

    let pf_cur = j7_pf_current_raw(&base_cfg());
    let is_mit_or_arm_cmd = |f: &CanFrame| {
        (1..=6).contains(&f.id) || (0x101..=0x106).contains(&f.id)
    };

    // --- (1) Driver-level fenced `write_estop_hold_bounded` after J7-only outage trips 45 ms fence ---
    {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = 0.1 * i as f32;
            }
            s.motors[6].q = -2.5;
            s.motors[3].set_reg_u32(armd::protocol::damiao::RID_TIMEOUT, 2000);
            s.immediate_replies = true;
            s.push_all_feedback();
        });
        let pf_cfg = armd::driver::GripperPosForce {
            joint: 6,
            current_raw: pf_cur,
            close_speed_rad_s: 0.30,
            closed_rad: 0.0,
            open_rad: -5.7,
            calibrated: false,
            ceiling_torque_nm: None,
            torque_reference: None,
        };
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap()
            .with_gripper_pos_force(pf_cfg)
            .unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        d.set_torque(true).expect("enable");
        let hold: Vec<JointTarget> = (0..7)
            .map(|i| JointTarget::mit(if i == 6 { -2.5 } else { 0.1 * i as f32 }, 0.0, 12.0, 0.4, 0.0))
            .collect();
        let modes: Vec<JointMode> = (0..7)
            .map(|i| if i == 3 { JointMode::Mit } else { JointMode::Position })
            .collect();
        d.set_joint_modes_confirmed(&modes, &hold).expect("handover J4 to MIT");
        assert_eq!(d.joint_control_modes()[3], Some(DamiaoControlMode::Mit));
        assert_eq!(d.joint_control_modes()[6], Some(DamiaoControlMode::PosForce));
        d.set_mit_deadline_fence(Some(MIT_DEADLINE), ms(300));
        d.read_joint_states().unwrap();
        bus.with(|s| {
            s.immediate_replies = false;
            s.rx.clear();
            s.pending.clear();
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();

        // J7-only outage -> advance 50 ms (>= 45 ms MIT fence, <= 100 ms J7 fresh) -> fence trips!
        bus.with(|s| {
            s.rx.clear();
            s.pending.clear();
            s.motors[6].mute_feedback = true;
        });
        clock.advance(ms(50));
        bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        let _ = d.read_joint_states();
        assert!(
            d.mit_fence_trip().is_some(),
            "50 ms J7 outage must trip 45 ms MIT deadline fence"
        );

        // At 50 ms (J7 still <= 100 ms fresh, MIT fence tripped): fenced `write_estop_hold_bounded`
        // suppresses MIT/arm joints (returns `Err(MitFenceTripped)`) AND emits J7's 0x307 stop hold!
        bus.clear_log();
        d.begin_tx_tick();
        let err_fresh = d.write_estop_hold_bounded(&hold).unwrap_err();
        assert!(matches!(err_fresh, ArmDriverError::MitFenceTripped(_)), "{err_fresh:?}");
        let log_50 = bus.tx_log();
        assert!(
            !log_50.iter().any(is_mit_or_arm_cmd),
            "tripped MIT fence must suppress all MIT/arm frames at 50 ms: {log_50:?}"
        );
        let j7_50 = j7_pf_frames(&log_50);
        assert_eq!(j7_50.len(), 1, "expected 1 J7 0x307 hold frame at 50 ms: {log_50:?}");
        let p50 = f32::from_le_bytes(j7_50[0].data[0..4].try_into().unwrap());
        assert!((p50 - (-2.5)).abs() < 1e-3, "expected J7 hold at -2.5, got {p50}");

        // Advance to 120 ms (> 100 ms, J7 now stale): fenced `write_estop_hold_bounded` suppresses
        // MIT/arm joints AND emits J7's exact 0x307 FREEZE frame (`vel_raw == 0`, pos -2.5)!
        clock.advance(ms(70));
        bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        let _ = d.read_joint_states();
        bus.clear_log();
        d.begin_tx_tick();
        let err_stale = d.write_estop_hold_bounded(&hold).unwrap_err();
        assert!(matches!(err_stale, ArmDriverError::MitFenceTripped(_)), "{err_stale:?}");
        let log_120 = bus.tx_log();
        assert!(
            !log_120.iter().any(is_mit_or_arm_cmd),
            "tripped MIT fence must suppress all MIT/arm frames at 120 ms: {log_120:?}"
        );
        assert_j7_freeze_frames(&j7_pf_frames(&log_120), -2.5, pf_cur, "fenced driver 120 ms");
    }

    // --- (2) Supervisor dual-owner (Legacy + RT Executor): J7 outage trips 45 ms MIT fence,
    //         then STOP and E-stop both still send J7 freeze frames with ZERO MIT frames ---
    let mut jt = armd::tracking::JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    for j in &mut jt.joints {
        j.strategy = armd::tracking::TrackingStrategy::Position;
    }
    jt.joints[3].strategy = armd::tracking::TrackingStrategy::Mit;
    jt.joints[3].kp = 10.0;
    jt.joints[3].kd = 0.3;
    jt.joints[3].hold_kp = Some(12.0);
    jt.joints[3].hold_kd = Some(0.4);
    jt.joints[3].effort_limit_nm = 3.0;
    jt.joints[3].gravity_scale = 1.0;
    for owner in [Owner::Legacy, Owner::Executor] {
        for is_estop in [false, true] {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            rig.inner_mut().config.joint_tracking = Some(jt.clone());
            if let RigOwner::Executor { fx, .. } = &mut rig.owner {
                let stops = fx.stops().clone();
                fx.core.attach_stop_requests(stops);
                let gate = fx.core.estop_gate();
                fx.core.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
            }
            // Start J7 open at -3.0 rad, hand J4 over to MIT with 45 ms fence armed.
            rig.bus.with(|s| {
                s.motors[6].q = -3.0;
                s.motors[3].set_reg_u32(armd::protocol::damiao::RID_TIMEOUT, 2000);
                s.immediate_replies = true;
                s.push_all_feedback();
            });
            rig.step();
            rig.inner_mut().commanded_positions[6] = -3.0;
            rig.inner_mut().target_positions[6] = -3.0;
            {
                let hold: Vec<JointTarget> = (0..7)
                    .map(|i| JointTarget::mit(rig.inner().measured_positions[i], 0.0, 12.0, 0.4, 0.0))
                    .collect();
                let modes: Vec<JointMode> = (0..7)
                    .map(|i| if i == 3 { JointMode::Mit } else { JointMode::Position })
                    .collect();
                let mut drv = rig.inner_mut().driver.as_mut().unwrap().write().unwrap();
                drv.joint_mode_mut().set_joint_modes_confirmed(&modes, &hold).expect("handover J4 to MIT");
                drv.mit_mut().set_mit_deadline_fence(Some(MIT_DEADLINE), ms(300));
            }
            rig.inner_mut().mit.owner = MitOwner::Active;
            rig.inner_mut().mit.joints = vec![3];
            rig.inner_mut().mit.last_output = Some(armd::transport::DriverClock::now(&rig.clock));
            rig.bus.with(|s| {
                s.immediate_replies = false;
                s.rx.clear();
                s.pending.clear();
                s.push_all_feedback();
            });
            rig.step();

            // Begin closing J7 so J7 has an active closing target when the outage hits.
            let ep = rig.inner().safety.epoch_id();
            {
                let inner = rig.inner_mut();
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit gripper close");
                SupervisorInner::start_gripper(
                    admitted,
                    GripperRequest {
                        command: GripperCommand::Close,
                        fraction: None,
                        grasp: false,
                        speed: 0.30,
                        timeout_s: Some(15.0),
                        tag: None,
                    },
                    ep,
                )
                .expect("start gripper close");
            }
            let last_fresh_pos = rig.inner().measured_positions[6];
            assert!(last_fresh_pos < -2.0);

            // J7-only outage -> advance 55 ms -> MIT fence trips BEFORE 100 ms!
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].mute_feedback = true;
            });
            rig.clock.advance(ms(55));
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            assert!(
                rig.inner().driver.as_ref().unwrap().read().unwrap().mit().mit_fence_trip_bounded().is_some(),
                "{owner:?} (estop={is_estop}): 55 ms J7 outage must trip 45 ms MIT fence"
            );
            assert_eq!(
                rig.inner().mit.owner,
                MitOwner::Lost,
                "{owner:?} (estop={is_estop}): MIT tracking must transition to Lost"
            );

            // Advance past 100 ms (J7 now stale), then issue STOP or E-stop!
            rig.clock.advance(ms(60));
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            match (&mut rig.owner, is_estop) {
                (RigOwner::Legacy(inner), false) => {
                    assert!(inner.authorized_stop());
                }
                (RigOwner::Executor { fx, .. }, false) => {
                    fx.stops().request();
                }
                (RigOwner::Legacy(inner), true) => {
                    inner.apply_stop_policy(StopPolicy::EStopLatch);
                }
                (RigOwner::Executor { fx, .. }, true) => {
                    fx.core.e_stop_latched.store(true, Ordering::SeqCst);
                    fx.core.requested_estop_count.fetch_add(1, Ordering::SeqCst);
                }
            }
            rig.bus.clear_log();
            rig.step_dt(DT, false);

            let log = rig.bus.tx_log();
            assert!(
                !log.iter().any(|f| f.id == 4 || f.id == 0x104),
                "{owner:?} (estop={is_estop}): tripped MIT fence must suppress MIT joint J4 frames: {log:?}"
            );
            assert!(
                [0x101u32, 0x102, 0x103, 0x105, 0x106]
                    .iter()
                    .all(|&id| log.iter().any(|f| f.id == id)),
                "{owner:?} (estop={is_estop}): B2 non-MIT position joints must remain held under MitOwner::Lost: {log:?}"
            );
            assert_j7_freeze_frames(
                &j7_pf_frames(&log),
                last_fresh_pos,
                pf_cur,
                &format!("{owner:?} tripped MIT fence + {}", if is_estop { "E-stop" } else { "STOP" }),
            );
        }
    }
}

/// Round 5 M2 regression (Legacy + RT Executor, both standard POS_VEL and PosForce rigs):
/// Stale J1 (`BuildRefused` on every tick) + J2 `WouldBlock` (`backpressure_tx_ids = [0x102]`)
/// streak MUST NOT allow J1's refusal to clear J2's per-motor stopped-hold progress accounting:
/// J1 stays at 0 ticks (refused, not TX-stalled), while J2's streak advances past 45 ms and
/// latches `CAN_TX_STALLED`!
#[test]
fn dual_owner_stale_j1_refusal_never_hides_j2_wouldblock_can_tx_stalled() {
    for owner in [Owner::Legacy, Owner::Executor] {
        for use_pos_force in [false, true] {
            let mut rig = if use_pos_force {
                DualRig::new_pos_force(owner, base_cfg(), None)
            } else {
                DualRig::new(owner, base_cfg(), None)
            };
            rig.inner_mut().safety.trigger_fault_coded(
                FaultCode::Other,
                FaultReason::Other("M2 stale J1 + J2 WouldBlock".into()),
            );
            rig.step();

            // Make ONLY J1 stale (> 100 ms, < 500 ms BUS_LOSS) while J2–J7 stay fresh across
            // normal ticks, and inject persistent WouldBlock on J2 (0x102)!
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[0].mute_feedback = true;
            });
            // Run 6 healthy ticks for J2–J7 (120 ms elapsed on J1 -> J1 hits BuildRefused).
            for _ in 0..6 {
                rig.bus.with(|s| for i in 1..7 { s.push_feedback(i); });
                rig.step_dt(DT, false);
            }
            assert_eq!(
                rig.inner().safety.fault_code(),
                Some(FaultCode::Other),
                "{owner:?} (pf={use_pos_force}): stale J1 alone without TX backpressure must not latch CAN_TX_STALLED"
            );

            // Now inject WouldBlock on J2 (0x102) while J1 remains stale (B2: holds its last
            // captured target as HeldStaleTarget; J2's persistent WouldBlock still latches CAN_TX_STALLED).
            rig.bus.with(|s| s.backpressure_tx_ids = vec![0x102]);
            let mut latched = false;
            for _ in 0..6 {
                rig.bus.with(|s| for i in 1..7 { s.push_feedback(i); });
                rig.step_dt(DT, false);
                if rig.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
                    latched = true;
                    break;
                }
            }
            assert!(
                latched,
                "{owner:?} (pf={use_pos_force}): stale J1 BuildRefused must NEVER hide J2 WouldBlock -> CAN_TX_STALLED"
            );
            assert!(
                rig.inner().hold_tx_no_progress_ticks()[2] >= 3,
                "{owner:?} (pf={use_pos_force}): expected J2 slot 0 (index 2) to accumulate stall streak, got {:?}",
                rig.inner().hold_tx_no_progress_ticks()
            );
            let detail = rig.inner().safety.tx_stall_detail().expect("tx_stall_detail");
            assert!(detail.is_hold && detail.age_ms >= 45, "{detail:?}");
        }
    }
}
