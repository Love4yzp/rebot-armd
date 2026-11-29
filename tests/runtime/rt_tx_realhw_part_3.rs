
/// Item 1 + Item 4 (Scenario 1 + config validation + full 6-frame budget refresh liveness):
/// - Config bounds: `feedback_stale_fault_ms` accepts `200..=450` and rejects `< 200` and `> 450`.
/// - Single 80 ms control-loop stall during `home` (with J7 reply queued in RX so
///   `feedback_queue_bound` age > 100 ms while decode age is 0 ms) on realistic
///   `0.45 ms/frame + 1 ms` spike bus: 0 faults, 0 `0x307` frames on stale tick, J7 `0xCC`
///   refresh emitted, J1–J6 continue, `0x307` resumes once fresh, and `home` completes `done`
///   at `[0; 7]` on BOTH Legacy and Executor.
/// - Continuously full 6-frame budget across motion AND stopped-hold: Tick 1 sends J1–J6 first,
///   Tick 2 prioritizes J7 `0xCC` refresh so refresh never starves and J1–J6 never false-stall.
#[test]
fn dual_owner_pos_force_80ms_stall_during_home_skips_j7_refreshes_and_completes() {
    // Config bounds check (`200..=450 ms`, >= 2x 100 ms freshness, < 500 ms BUS_LOSS_TIMEOUT).
    for (bad, ok) in [(199, false), (200, true), (250, true), (450, true), (451, false)] {
        let mut c = base_cfg();
        c.damiao_gripper.as_mut().unwrap().feedback_stale_fault_ms = Some(bad);
        assert_eq!(c.validate().is_ok(), ok, "feedback_stale_fault_ms={bad}");
    }

    for owner in [Owner::Legacy, Owner::Executor] {
        // Part A: Realistic 0.45 ms/frame + 1 ms spikes during `home` with a single 80+ ms stall.
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        rig.bus.with(|s| {
            s.tx_attempts = 0;
            s.tx_step = us(450);
            s.tx_spike_every = 2;
            s.tx_spike_step = ms(1);
        });

        // Move away from home across all 7 joints (including J7 pos-force gripper).
        let away = vec![0.20, -0.16, -0.18, 0.22, -0.15, 0.20, -1.20];
        let ep = rig.inner().safety.epoch_id();
        let (_, jog_id, _) = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit away jog");
            SupervisorInner::jog_action(admitted, away.clone(), Some(0.6), Some(ep), "joint_move")
                .expect("start away jog")
        };
        let mut away_done = false;
        for _ in 0..90 {
            rig.step();
            assert!(rig.inner().safety.state().is_operational(), "{owner:?}: {:?}", rig.inner().safety.fault());
            if rig.inner().last_action.as_ref().is_some_and(|a| a.id == jog_id && a.state == "done") {
                away_done = true;
                break;
            }
        }
        assert!(away_done, "{owner:?}: away jog did not finish");

        // Start `home` back to [0; 7] and run 5 ticks so motion is in flight.
        let ep = rig.inner().safety.epoch_id();
        let (_, home_id, _) = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit home");
            SupervisorInner::jog_action(admitted, vec![0.0; 7], Some(0.6), Some(ep), "home")
                .expect("start home")
        };
        for _ in 0..5 {
            rig.step();
            assert!(rig.inner().safety.state().is_operational());
        }
        let home_epoch = rig.inner().safety.epoch_id();

        // Inject a realistic > 80 ms control-loop stall (total gap 105 ms since last empty RX
        // boundary) with motor replies ALREADY sitting in the RX buffer so J7's decode age is
        // 0 ms while its `feedback_queue_bound` age is 105 ms (> 100 ms!).
        let last_fresh_j7 = rig.inner().measured_positions[6];
        let pf_cur = j7_pf_current_raw(&base_cfg());
        rig.clock.advance(ms(105));
        rig.bus.with(|s| s.push_all_feedback());
        rig.bus.clear_log();
        rig.step_dt(DT, false);

        assert!(
            rig.inner().safety.state().is_operational(),
            "{owner:?}: transient 80+ ms stall during home must NOT fault: {:?}",
            rig.inner().safety.fault()
        );
        assert_eq!(rig.inner().safety.epoch_id(), home_epoch);
        let stale_log = rig.bus.tx_log();
        assert_j7_freeze_frames(
            &j7_pf_frames(&stale_log),
            last_fresh_j7,
            pf_cur,
            &format!("{owner:?} home 105 ms stall"),
        );
        for id in 1u32..=6 {
            assert!(
                stale_log.iter().any(|f| f.id == 0x100 + id),
                "{owner:?}: J{id} must continue during transient J7 stall: {stale_log:?}"
            );
        }
        assert!(
            !j7_refresh_frames(&stale_log).is_empty(),
            "{owner:?}: expected J7 0xCC refresh on stale tick: {stale_log:?}"
        );

        // Next ticks with fresh J7 feedback: moving 0x307 frames (vel_raw > 0) resume and `home` completes cleanly.
        rig.bus.clear_log();
        let mut resumed_j7 = false;
        let mut home_done = false;
        for _ in 0..100 {
            rig.step();
            assert!(
                rig.inner().safety.state().is_operational(),
                "{owner:?}: fault after recovering from stall: {:?}",
                rig.inner().safety.fault()
            );
            if j7_pf_frames(&rig.bus.tx_log())
                .iter()
                .any(|f| u16::from_le_bytes([f.data[4], f.data[5]]) > 0)
            {
                resumed_j7 = true;
            }
            if rig.inner().last_action.as_ref().is_some_and(|a| a.id == home_id && a.state == "done") {
                home_done = true;
                break;
            }
        }
        assert!(resumed_j7, "{owner:?}: moving 0x307 frames did not resume after fresh J7 feedback");
        assert!(home_done, "{owner:?}: home did not complete after transient stall");
        for j in 0..7 {
            assert!(
                rig.inner().measured_positions[j].abs() < 0.03,
                "{owner:?}: J{} not at home: {}",
                j + 1,
                rig.inner().measured_positions[j]
            );
        }

        // Part B: Tight 6-frame budget on a 7-motor arm under Round-8 M2 priority-by-change:
        // Class 1 (motion -> stop / hold / freeze, ANY joint including J7) > Class 2 (motion
        // targets) > Class 3 (unchanged hold re-sends) > Class 4 (J7 0xCC refresh and reads).
        let tight = TxBudget { max_frames: 6, max_duration: ms(10), frame_max_age: ms(45) };
        let mut rig_full = DualRig::new_pos_force(owner, base_cfg(), Some(tight));
        let full_last_fresh_j7 = rig_full.inner().measured_positions[6];
        rig_full.bus.with(|s| {
            s.motors[6].mute_feedback = true;
            s.immediate_replies = false;
        });
        rig_full.clock.advance(ms(110));
        // Tick 1 (operational): J7 was executing motion and now needs FREEZE (Class 1 > Class 2),
        // so J7's freeze frame transmits immediately within ceil(7/6) = 2 ticks (on tick 1!)
        // ahead of Class-2 arm motion targets; Class-4 0xCC does not steal a slot.
        rig_full.bus.clear_log();
        rig_full.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig_full.step_dt(DT, false);
        let t1 = rig_full.bus.tx_log();
        assert_j7_freeze_frames(
            &j7_pf_frames(&t1),
            full_last_fresh_j7,
            pf_cur,
            &format!("{owner:?} 6-frame motion tick 1 (Class-1 J7 freeze)"),
        );
        assert!(j7_refresh_frames(&t1).is_empty(), "{owner:?}: Class-4 0xCC must not steal a slot on tick 1: {t1:?}");
        assert!(rig_full.inner().safety.state().is_operational());

        // Tick 2 (operational): J7's unchanged freeze is now Class 3 < Class 2, so all 6 arm
        // joints J1-J6 transmit their Class-2 targets with zero fault!
        rig_full.bus.clear_log();
        rig_full.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig_full.step_dt(DT, false);
        let t2 = rig_full.bus.tx_log();
        for id in 1u32..=6 {
            assert!(t2.iter().any(|f| f.id == 0x100 + id), "{owner:?}: tick 2 did not send Class-2 J{id}: {t2:?}");
        }
        assert!(j7_refresh_frames(&t2).is_empty(), "{owner:?}: Class-4 0xCC must not steal a Class-2 slot: {t2:?}");
        assert!(rig_full.inner().safety.state().is_operational());

        // Unmute J7 -> recovers and resumes fresh 0x307 with 0 faults (give 7-slot budget so all 7 send each tick).
        rig_full.inner_mut()
            .driver
            .as_mut()
            .unwrap()
            .write()
            .unwrap()
            .tx_mut().set_tx_budget(TxBudget { max_frames: 8, max_duration: ms(10), frame_max_age: ms(45) });
        rig_full.bus.with(|s| {
            s.motors[6].mute_feedback = false;
            s.push_all_feedback();
        });
        rig_full.bus.clear_log();
        rig_full.step();
        rig_full.step();
        assert!(rig_full.inner().safety.state().is_operational());
        assert!(
            j7_pf_frames(&rig_full.bus.tx_log())
                .iter()
                .any(|f| u16::from_le_bytes([f.data[4], f.data[5]]) > 0),
            "{owner:?}: J7 did not resume moving/fresh 0x307 after recovery"
        );

        // Stopped-hold priority-by-change check (Round-8 M2): keep J1-J6 fresh while aging J7
        // past 100 ms, then restore the 6-frame budget and fault. All 7 joints (J1-J6 holds
        // + J7 freeze) transmit within ceil(7/6) = 2 ticks with 0 Class-4 0xCC stealing slots.
        rig_full.bus.with(|s| s.motors[6].mute_feedback = true);
        for _ in 0..6 {
            rig_full.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig_full.step_dt(DT, false);
        }
        rig_full.inner_mut()
            .driver
            .as_mut()
            .unwrap()
            .write()
            .unwrap()
            .tx_mut().set_tx_budget(tight);
        rig_full.inner_mut()
            .safety
            .trigger_fault_coded(FaultCode::Other, FaultReason::Other("6-frame hold test".into()));
        let mut h6_arm_seen = std::collections::BTreeSet::new();
        let mut h6_j7_freeze_seen = false;
        for tick in 1..=2 {
            rig_full.bus.clear_log();
            rig_full.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig_full.step_dt(DT, false);
            let h6 = rig_full.bus.tx_log();
            assert_eq!(h6.len(), 6, "{owner:?}: tick {tick} must fill all 6 slots with Class 1/3: {h6:?}");
            assert!(j7_refresh_frames(&h6).is_empty(), "{owner:?}: Class-4 0xCC must not steal a Class-1/3 slot: {h6:?}");
            for id in 1u32..=6 {
                if h6.iter().any(|f| f.id == 0x100 + id) {
                    h6_arm_seen.insert(id);
                }
            }
            let pf_now = j7_pf_frames(&h6);
            if !pf_now.is_empty() {
                assert_eq!(u16::from_le_bytes([pf_now[0].data[4], pf_now[0].data[5]]), 0);
                h6_j7_freeze_seen = true;
            }
        }
        assert_eq!(
            h6_arm_seen,
            (1u32..=6).collect(),
            "{owner:?}: all 6 arm joints J1-J6 must receive Class-1 holds within ceil(7/6)=2 ticks"
        );
        assert!(
            h6_j7_freeze_seen,
            "{owner:?}: J7 freeze must transmit within ceil(7/6)=2 ticks under 6-frame budget"
        );

        // With 8-frame capacity (6 arm holds + J7 freeze + J7 0xCC), all 6 arm holds go first,
        // followed by J7 freeze AND J7 0xCC refresh with no false CAN_TX_STALLED!
        let mut rig_h8 = DualRig::new_pos_force(
            owner,
            base_cfg(),
            Some(TxBudget { max_frames: 8, max_duration: ms(10), frame_max_age: ms(45) }),
        );
        let h8_last_fresh_j7 = rig_h8.inner().measured_positions[6];
        rig_h8.inner_mut()
            .safety
            .trigger_fault_coded(FaultCode::Other, FaultReason::Other("8-frame hold test".into()));
        let h8_ep = rig_h8.inner().safety.epoch_id();
        rig_h8.bus.with(|s| s.motors[6].mute_feedback = true);
        for _ in 0..6 {
            rig_h8.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig_h8.step_dt(DT, false);
        }
        rig_h8.bus.clear_log();
        rig_h8.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig_h8.step_dt(DT, false);
        let h8 = rig_h8.bus.tx_log();
        for id in 1u32..=6 {
            assert!(h8.iter().any(|f| f.id == 0x100 + id), "{owner:?}: 8-frame hold missed J{id}: {h8:?}");
        }
        assert_j7_freeze_frames(
            &j7_pf_frames(&h8),
            h8_last_fresh_j7,
            pf_cur,
            &format!("{owner:?} 8-frame stopped-hold"),
        );
        assert!(
            !j7_refresh_frames(&h8).is_empty(),
            "{owner:?}: 8-frame hold must send J7 0xCC refresh once capacity allows: {h8:?}"
        );
        assert_eq!(rig_h8.inner().safety.epoch_id(), h8_ep, "{owner:?}: no false CAN_TX_STALLED in 8-frame hold");
    }
}

/// Item 1 + Item 4 (carry-over stale J7 vs mixed-queue expiry + mid-batch clock crossing 100 ms):
/// - J7-only carried-over frame crossing both 45 ms FIFO expiry and 100 ms freshness: stale-J7 wins
///   over FIFO expiry (0 faults, 0 `0x307`, J7 `0xCC` emitted, J1-J6 continue).
/// - Mixed-queue negative control (J6 + stale J7): stale J7 is dropped by Item 1, while J6's
///   genuine > 45 ms FIFO expiry STILL latches `CAN_TX_STALLED`.
/// - Clock crossing 100 ms during frame construction/submission: J1-J6 sent, 0 `0x307`, `0xCC` sent,
///   still operational.
#[test]
fn dual_owner_pos_force_carryover_stale_j7_vs_mixed_queue_and_mid_batch_expiry() {
    for owner in [Owner::Legacy, Owner::Executor] {
        // (a) J7-only carry-over crossing 45 ms + 100 ms -> converts to freeze frame, 0 faults.
        let pf_cur = j7_pf_current_raw(&base_cfg());
        let b6 = TxBudget { max_frames: 6, max_duration: ms(10), frame_max_age: ms(45) };
        let mut rig_j7 = DualRig::new_pos_force(owner, base_cfg(), Some(b6));
        // Tick 1: sends J1-J6, defers ONLY J7 in `pending_tx`.
        rig_j7.step();
        let last_fresh_j7 = rig_j7.inner().measured_positions[6];
        assert!(rig_j7.inner().safety.state().is_operational());
        // Advance 105 ms with J7 muted and J1-J6 fresh: J7 is both > 45 ms queued AND > 100 ms stale.
        rig_j7.bus.with(|s| s.motors[6].mute_feedback = true);
        rig_j7.clock.advance(ms(105));
        rig_j7.bus.clear_log();
        rig_j7.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig_j7.step_dt(DT, false);
        assert!(
            rig_j7.inner().safety.state().is_operational(),
            "{owner:?}: J7-only stale carry-over must NOT latch CAN_TX_STALLED: {:?}",
            rig_j7.inner().safety.fault()
        );
        assert_j7_freeze_frames(
            &j7_pf_frames(&rig_j7.bus.tx_log()),
            last_fresh_j7,
            pf_cur,
            &format!("{owner:?} J7-only stale carry-over"),
        );

        // (b) Mixed-queue negative control (J6 + stale J7): J6 genuine expiry MUST latch CAN_TX_STALLED.
        let b5 = TxBudget { max_frames: 5, max_duration: ms(10), frame_max_age: ms(45) };
        let mut rig_mix = DualRig::new_pos_force(owner, base_cfg(), Some(b5));
        rig_mix.step(); // Sends J1-J5, defers J6 + J7.
        assert!(rig_mix.inner().safety.state().is_operational());
        rig_mix.bus.with(|s| s.motors[6].mute_feedback = true);
        rig_mix.clock.advance(ms(105));
        rig_mix.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig_mix.step_dt(DT, false);
        assert_eq!(
            rig_mix.inner().safety.fault_code(),
            Some(FaultCode::CanTxStalled),
            "{owner:?}: genuine J6 FIFO expiry in mixed queue must still latch CAN_TX_STALLED"
        );

        // (c) Mid-batch clock crossing 100 ms during frame construction/submission -> J7 freeze frame!
        let mut rig_mid = DualRig::new_pos_force(owner, base_cfg(), None);
        rig_mid.step(); // fresh J7 at t = t0
        let mid_last_fresh_j7 = rig_mid.inner().measured_positions[6];
        rig_mid.bus.with(|s| {
            s.motors[6].mute_feedback = true;
            s.tx_step = ms(1);
        });
        rig_mid.clock.advance(ms(99));
        rig_mid.bus.clear_log();
        rig_mid.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig_mid.step_dt(DT, false);
        let mid_log = rig_mid.bus.tx_log();
        assert!(
            rig_mid.inner().safety.state().is_operational(),
            "{owner:?}: mid-batch J7 crossing 100 ms must not fault: {:?}",
            rig_mid.inner().safety.fault()
        );
        assert_j7_freeze_frames(
            &j7_pf_frames(&mid_log),
            mid_last_fresh_j7,
            pf_cur,
            &format!("{owner:?} mid-batch 100 ms crossing"),
        );
        for id in 1u32..=6 {
            assert!(mid_log.iter().any(|f| f.id == 0x100 + id), "{owner:?}: J{id} missing on mid-batch tick");
        }
        assert!(!j7_refresh_frames(&mid_log).is_empty(), "{owner:?}: expected 0xCC refresh on mid-batch tick");
    }
}

/// Item 1 + Item 4 (Scenario 2 + configurable 450 ms + absent queue_bound + > 500 ms BUS_LOSS +
/// arm-joint loss negative control + macro terminal code + atomic live `clear_fault`):
/// - J7 stale 300 ms (default 250 ms limit) latches recoverable `J7_FEEDBACK_STALE`, terminates
///   running motion AND running macro with exact `"J7_FEEDBACK_STALE"` code, keeps J1-J6 holding
///   with stable epoch, refuses `clear_fault` while J7 is stale (including live expiry before
///   commit with zero mutation to `is_torqued` / limits), and recovers cleanly once J7 is fresh.
/// - Configurable `450 ms` stays operational through 420 ms and latches recoverable
///   `J7_FEEDBACK_STALE` by 460 ms (<= 500 ms).
/// - Complete CAN silence > 500 ms STILL latches non-recoverable `BUS_LOSS` (unchanged).
/// - Arm-joint J1 silence latches `BUS_LOSS`, never `J7_FEEDBACK_STALE`.
/// - Recent J7 RX with frozen/stale queue-bound bounds staleness to recoverable `J7_FEEDBACK_STALE`
///   without triggering `BUS_LOSS`.
#[test]
fn dual_owner_pos_force_sustained_300ms_staleness_recoverable_j7_fault_macro_and_atomic_clear() {
    for owner in [Owner::Legacy, Owner::Executor] {
        // (a) Default 250 ms limit: 300 ms stale J7 during running motion -> recoverable J7_FEEDBACK_STALE.
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        let ep = rig.inner().safety.epoch_id();
        let (_, jog_id, _) = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit motion");
            SupervisorInner::jog_action(
                admitted,
                vec![0.3, -0.2, 0.0, 0.0, 0.0, 0.0, -1.0],
                Some(0.3),
                Some(ep),
                "joint_move",
            )
            .expect("start motion")
        };
        rig.step();
        rig.bus.with(|s| s.motors[6].mute_feedback = true);

        // Stay below 250 ms (220 ms): still operational, 0 faults.
        for _ in 0..11 {
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            assert!(
                rig.inner().safety.state().is_operational(),
                "{owner:?}: must not fault before 250 ms: {:?}",
                rig.inner().safety.fault()
            );
        }
        // Push past 250 ms (to ~300 ms total): latches recoverable J7_FEEDBACK_STALE.
        for _ in 0..4 {
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
        }
        assert_eq!(
            rig.inner().safety.fault_code(),
            Some(FaultCode::J7FeedbackStale),
            "{owner:?}: 300 ms J7 staleness must latch J7_FEEDBACK_STALE"
        );
        assert_eq!(*rig.inner().safety.state(), SafetyState::Fault(FaultReason::J7FeedbackStale));
        assert!(rig.inner().safety.recoverable(), "{owner:?}: J7_FEEDBACK_STALE must be recoverable");
        assert!(!rig.inner().output_suspended, "{owner:?}: J1-J6 output must stay active while <= 500 ms");
        let act = rig.inner().last_action.as_ref().expect("terminated action");
        assert_eq!(act.id, jog_id);
        assert_eq!(act.state, "failed");
        assert_eq!(act.code.as_deref(), Some("J7_FEEDBACK_STALE"));
        assert_eq!(
            rig.inner().action_outcome(armd::rt_core::broker::ActionId(jog_id)),
            Some(armd::rt_core::broker::Outcome::Failed("J7_FEEDBACK_STALE"))
        );

        // Subsequent stale ticks (still <= 440 ms < 500 ms BUS_LOSS): epoch stays stable, J1-J6 hold.
        let latched_ep = rig.inner().safety.epoch_id();
        rig.bus.clear_log();
        for _ in 0..3 {
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            assert_eq!(rig.inner().safety.epoch_id(), latched_ep, "{owner:?}: epoch must stay stable");
            assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::J7FeedbackStale));
        }
        let hold_log = rig.bus.tx_log();
        for id in 1u32..=6 {
            assert!(hold_log.iter().any(|f| f.id == 0x100 + id), "{owner:?}: J{id} hold stopped during J7_FEEDBACK_STALE");
        }
        let j7_hold_frames = j7_pf_frames(&hold_log);
        assert!(
            !j7_hold_frames.is_empty(),
            "{owner:?}: J7 must receive 0x307 freeze frames during J7_FEEDBACK_STALE"
        );
        for f in &j7_hold_frames {
            assert_eq!(
                u16::from_le_bytes([f.data[4], f.data[5]]),
                0,
                "{owner:?}: J7 stopped-hold freeze frame must have vel_raw == 0"
            );
            assert_eq!(
                u16::from_le_bytes([f.data[6], f.data[7]]),
                j7_pf_current_raw(&base_cfg())
            );
        }

        // Clear refused while J7 is STILL stale (> 100 ms), leaving `is_torqued` and `limits` unchanged.
        let prev_torqued = rig.inner().is_torqued;
        let prev_limits = rig.inner().config.limits.clone();
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(err.contains("J7") || err.contains("feedback"), "{err}");
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                let err = fx.core.clear_fault_executor_bounded(dl).unwrap_err();
                assert_eq!(
                    err,
                    armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::J7FeedbackStale)
                );
            }
        }
        assert_eq!(rig.inner().is_torqued, prev_torqued);
        assert_eq!(rig.inner().config.limits, prev_limits);
        assert_eq!(rig.inner().safety.epoch_id(), latched_ep);

        // Live refusal when J7 was fresh then crosses 100 ms (150 ms, still <= 250 ms bus-fresh):
        // verify ZERO preflight commits across torque, limits, epoch, feedback publication, AND
        // thermal cooldown!
        rig.inner_mut().thermal_cooldown_duration = ms(80);
        rig.bus.with(|s| {
            s.motors[6].mute_feedback = false;
            for m in &mut s.motors {
                m.temperature_c = 40;
            }
            s.push_all_feedback();
        });
        rig.step(); // J7 becomes fresh
        rig.bus.with(|s| s.motors[6].mute_feedback = true);
        // Move J1 position on the bus to a distinct value so any premature Legacy feedback
        // publication on a refused clear is caught immediately.
        let prev_measured = rig.inner().measured_positions.clone();
        let prev_velocities = rig.inner().measured_velocities.clone();
        let prev_fb_valid = rig.inner().feedback_numeric_valid;
        let prev_last_fb_inst = rig.inner().last_can_feedback_instant;
        let prev_limits_snap: Vec<(f32, f32)> = rig
            .inner()
            .config
            .limits
            .iter()
            .map(|l| (l.min_position, l.max_position))
            .collect();
        rig.clock.advance(ms(140));
        rig.bus.with(|s| {
            s.motors[0].q = prev_measured[0] + 0.25;
            for i in 0..6 {
                s.push_feedback(i);
            }
        });
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(err.contains("J7") || err.contains("feedback"), "{err}");
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                let err = fx.core.clear_fault_executor_bounded(dl).unwrap_err();
                assert_eq!(
                    err,
                    armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::J7FeedbackStale)
                );
            }
        }
        assert_eq!(rig.inner().is_torqued, prev_torqued);
        assert_eq!(rig.inner().safety.epoch_id(), latched_ep);
        assert_eq!(
            rig.inner().measured_positions,
            prev_measured,
            "{owner:?}: refused stale-J7 clear must NOT publish sampled feedback positions"
        );
        assert_eq!(rig.inner().measured_velocities, prev_velocities);
        assert_eq!(rig.inner().feedback_numeric_valid, prev_fb_valid);
        assert_eq!(rig.inner().last_can_feedback_instant, prev_last_fb_inst);
        let after_limits_snap: Vec<(f32, f32)> = rig
            .inner()
            .config
            .limits
            .iter()
            .map(|l| (l.min_position, l.max_position))
            .collect();
        assert_eq!(after_limits_snap, prev_limits_snap);

        // Prove thermal cooldown was NOT started/committed during the refused J7 clear:
        // start warm (72 C: above 70 C cool threshold so thermal_cooldown resets, below 75 C trip
        // threshold so only J7FeedbackStale is latched), cool to 40 C at t = 140 ms during a
        // refused stale-J7 clear, then advance 100 ms (>= 80 ms cooldown!) with fresh cool J1–J7
        // feedback and latch ThermalTrip: dwell MUST be 0 ms (not 100 ms -> Ok(Idle))!
        {
            let mut probe_rig = DualRig::new_pos_force(owner, base_cfg(), None);
            probe_rig.inner_mut().thermal_cooldown_duration = ms(80);
            // Warm sample (above `max_temperature - 5 C` cool threshold, strictly below `max_temperature`
            // trip threshold) resets thermal_cooldown cleanly without latching ThermalTrip.
            let warm_c = (probe_rig.inner().config.max_temperature - 2.0).floor() as u8;
            probe_rig.bus.with(|s| {
                s.motors[0].temperature_c = warm_c;
                s.push_all_feedback();
            });
            probe_rig.step();
            assert!(
                probe_rig.inner().safety.state().is_operational(),
                "warm sample {warm_c} C must not latch ThermalTrip"
            );
            probe_rig.inner_mut().safety.latch(
                armd::safety::FaultKind::J7FeedbackStale,
                armd::safety::FaultDetail::J7FeedbackStale(None),
            );
            // Cool down to 40 C while J7 is aged 140 ms (stale > 100 ms, still <= 250 ms bus-fresh).
            probe_rig.bus.with(|s| {
                s.motors[6].mute_feedback = true;
                for m in &mut s.motors {
                    m.temperature_c = 40;
                }
            });
            probe_rig.clock.advance(ms(140));
            probe_rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            if owner == Owner::Executor {
                // Directly read into driver without calling poll_hardware (which updates cooldown on ticks)
                probe_rig.inner_mut().driver.as_mut().unwrap().write().unwrap().read_joint_states().unwrap();
                probe_rig.inner_mut().temperatures.fill(40.0);
            }
            // Refused stale-J7 clear MUST NOT record cooldown timestamp!
            match &mut probe_rig.owner {
                RigOwner::Legacy(inner) => {
                    let err = inner.clear_fault().unwrap_err().to_string();
                    assert!(err.contains("J7"), "{err}");
                }
                RigOwner::Executor { fx, .. } => {
                    let dl = armd::transport::DriverClock::now(&probe_rig.clock) + ms(200);
                    assert_eq!(
                        fx.core.clear_fault_executor_bounded(dl).unwrap_err(),
                        armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::J7FeedbackStale)
                    );
                }
            }
            // Advance 100 ms (>= 80 ms cooldown required), push fresh cool J1–J7 feedback, and
            // latch ThermalTrip: elapsed dwell MUST be 0 ms (had the refused J7 clear committed
            // `thermal_cooldown`, dwell would be 100 ms >= 80 ms and clear would succeed!).
            probe_rig.clock.advance(ms(100));
            probe_rig.bus.with(|s| {
                s.motors[6].mute_feedback = false;
                s.push_all_feedback();
            });
            if owner == Owner::Executor {
                probe_rig.inner_mut().driver.as_mut().unwrap().write().unwrap().read_joint_states().unwrap();
            }
            probe_rig.inner_mut().safety.latch(
                armd::safety::FaultKind::ThermalTrip,
                armd::safety::FaultDetail::ThermalTrip { joint_idx: 0, temperature: 85.0, limit: 75.0 },
            );
            match &mut probe_rig.owner {
                RigOwner::Legacy(inner) => {
                    let err = inner.clear_fault().unwrap_err().to_string();
                    assert!(
                        err.contains("0 ms of 80 ms"),
                        "Legacy refused J7 clear must not have started thermal cooldown: {err}"
                    );
                }
                RigOwner::Executor { fx, .. } => {
                    let dl = armd::transport::DriverClock::now(&probe_rig.clock) + ms(200);
                    assert_eq!(
                        fx.core.clear_fault_executor_bounded(dl).unwrap_err(),
                        armd::safety::ClearFaultError::Rejected(
                            armd::safety::ClearRefusal::ThermalCooldownNotElapsed {
                                elapsed_ms: 0,
                                required_ms: 80,
                            }
                        ),
                        "Executor refused J7 clear must not have started thermal cooldown"
                    );
                }
            }
        }
        // Restore motor 0 position before continuing recovery check.
        rig.bus.with(|s| {
            s.motors[0].q = prev_measured[0];
        });

        // Fresh J7 feedback returns (<= 100 ms across an empty-RX boundary) -> clear_fault + torque_on recover!
        rig.bus.with(|s| {
            s.motors[6].mute_feedback = false;
            s.immediate_replies = true;
            s.push_all_feedback();
        });
        rig.step(); // establishes fresh empty-RX boundary
        rig.step(); // decodes post-boundary J7 sample with queue_bound <= 20 ms
        rig.clear_fault_and_enable();
        rig.bus.with(|s| s.immediate_replies = false);
        assert!(rig.inner().safety.state().is_operational());

        // (a2) Running macro (`MacroRun`) gets exact terminal code `"J7_FEEDBACK_STALE"`.
        let ep2 = rig.inner().safety.epoch_id();
        let macro_id = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit macro");
            SupervisorInner::begin_sequence_action(admitted, Some("test-macro".into()), ep2)
                .expect("begin macro")
        };
        assert!(rig.inner().macro_run.is_some());
        rig.bus.with(|s| s.motors[6].mute_feedback = true);
        for _ in 0..16 {
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            if rig.inner().safety.fault_code() == Some(FaultCode::J7FeedbackStale) {
                break;
            }
        }
        assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::J7FeedbackStale));
        assert!(rig.inner().macro_run.is_none(), "{owner:?}: MacroRun must be retired on J7_FEEDBACK_STALE");
        assert_eq!(
            rig.inner().action_outcome(armd::rt_core::broker::ActionId(macro_id)),
            Some(armd::rt_core::broker::Outcome::Failed("J7_FEEDBACK_STALE"))
        );

        // (b) Configurable 450 ms limit: 420 ms operational, 460 ms latches recoverable J7_FEEDBACK_STALE,
        //     and (c) past 500 ms complete silence STILL escalates to non-recoverable BUS_LOSS!
        let mut cfg450 = base_cfg();
        cfg450.damiao_gripper.as_mut().unwrap().feedback_stale_fault_ms = Some(450);
        let mut rig450 = DualRig::new_pos_force(owner, cfg450, None);
        rig450.bus.with(|s| s.motors[6].mute_feedback = true);
        for _ in 0..21 {
            // 420 ms < 450 ms
            rig450.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig450.step_dt(DT, false);
            assert!(rig450.inner().safety.state().is_operational(), "{owner:?}: 450 ms config faulted early");
        }
        for _ in 0..3 {
            // 460 ms >= 450 ms, still <= 500 ms BUS_LOSS_TIMEOUT
            rig450.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig450.step_dt(DT, false);
        }
        assert_eq!(rig450.inner().safety.fault_code(), Some(FaultCode::J7FeedbackStale));
        assert!(rig450.inner().safety.recoverable());
        // Continue past 500 ms complete silence (540 ms) -> BUS_LOSS unchanged!
        for _ in 0..4 {
            rig450.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig450.step_dt(DT, false);
        }
        assert_eq!(
            rig450.inner().safety.fault_code(),
            Some(FaultCode::BusLoss),
            "{owner:?}: > 500 ms complete CAN silence must still latch BUS_LOSS"
        );
        assert!(!rig450.inner().safety.recoverable());

        // (d) Arm-joint J1 silence negative control: never latches J7_FEEDBACK_STALE; latches BUS_LOSS > 500 ms.
        let mut rig_arm = DualRig::new_pos_force(owner, base_cfg(), None);
        rig_arm.bus.with(|s| s.motors[0].mute_feedback = true);
        for _ in 0..16 {
            // 320 ms: J7 is fresh, J1 is silent -> neither J7_FEEDBACK_STALE nor BUS_LOSS yet.
            rig_arm.bus.with(|s| for i in 1..7 { s.push_feedback(i); });
            rig_arm.step_dt(DT, false);
            assert_ne!(rig_arm.inner().safety.fault_code(), Some(FaultCode::J7FeedbackStale));
        }
        for _ in 0..12 {
            rig_arm.bus.with(|s| for i in 1..7 { s.push_feedback(i); });
            rig_arm.step_dt(DT, false);
        }
        assert_eq!(rig_arm.inner().safety.fault_code(), Some(FaultCode::BusLoss));

        // (e) Continuous saturated RX (queue never empties so J7 `rx_at` stays <= 20 ms fresh and
        //     `bus_feedback_fresh == true`, while `feedback_queue_bound[J7]` stays stuck old):
        //     bounded by `feedback_stale_fault_ms` -> latches recoverable J7_FEEDBACK_STALE without BUS_LOSS.
        let mut rig_sat = DualRig::new_pos_force(owner, base_cfg(), None);
        for _ in 0..16 {
            // Keep RX saturated (> 260 frames) so receive_feedback hits its cap without observing
            // an empty queue, refreshing `last_feedback_instant` while `queue_bound` stays stale.
            rig_sat.bus.with(|s| {
                for _ in 0..45 {
                    s.push_all_feedback();
                }
            });
            rig_sat.step_dt(DT, false);
        }
        assert_eq!(
            rig_sat.inner().safety.fault_code(),
            Some(FaultCode::J7FeedbackStale),
            "{owner:?}: stale queue-bound with fresh RX must latch recoverable J7_FEEDBACK_STALE"
        );
        assert!(rig_sat.inner().safety.recoverable());
        assert_ne!(rig_sat.inner().safety.fault_code(), Some(FaultCode::BusLoss));
    }
}

/// Item 2 + Item 4 (Scenario 3 + expired-plus-new replacement + dual-slot independent progress):
/// - Stopped hold with 0 queued frames and stale J7 -> NEVER latches `CAN_TX_STALLED`.
/// - Expired-plus-new hold replacement on healthy bus -> NO instant false `CAN_TX_STALLED`.
/// - Dual-slot joint (uncertain mode emitting `0x101` + `0x001`): slot 0 succeeds (`sent_any = true`)
///   while slot 1 hits persistent backpressure (`backpressure_tx_ids = [0x001]`): latches
///   `CAN_TX_STALLED` once slot 1 stays queued >= `max_age` at BOTH 50 Hz and slow 90 ms cadence.
#[test]
fn dual_owner_stopped_hold_zero_queued_stale_j7_and_dual_slot_backlog() {
    for owner in [Owner::Legacy, Owner::Executor] {
        // (a) Task Scenario 3: stopped hold with 0 queued frames and stale J7 -> sends J7 freeze
        //     frames (`vel_raw == 0`, last fresh pos), NEVER latches `CAN_TX_STALLED`.
        let pf_cur = j7_pf_current_raw(&base_cfg());
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        let last_fresh_j7 = rig.inner().measured_positions[6];
        rig.inner_mut()
            .safety
            .trigger_fault_coded(FaultCode::Other, FaultReason::Other("stopped hold stale J7".into()));
        rig.bus.with(|s| s.motors[6].mute_feedback = true);
        for tick in 0..16 {
            // 16 normal 20 ms ticks = 320 ms: J1-J6 stay fresh (queue_bound <= 20 ms) while J7
            // goes stale past 100 ms (tick 6) and latches J7_FEEDBACK_STALE past 250 ms.
            rig.bus.clear_log();
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            assert_ne!(
                rig.inner().safety.fault_code(),
                Some(FaultCode::CanTxStalled),
                "{owner:?}: stopped hold with 0 queued frames and stale J7 must NEVER latch CAN_TX_STALLED"
            );
            let pending_hold = rig
                .inner()
                .driver
                .as_ref()
                .unwrap()
                .read()
                .unwrap()
                .tx().pending_hold_tx_len();
            assert_eq!(pending_hold, 0, "{owner:?}: expected 0 queued hold frames");
            let log = rig.bus.tx_log();
            if tick >= 6 {
                assert_j7_freeze_frames(
                    &j7_pf_frames(&log),
                    last_fresh_j7,
                    pf_cur,
                    &format!("{owner:?} stale stopped-hold tick {tick}"),
                );
            }
            for id in 1u32..=6 {
                assert!(log.iter().any(|f| f.id == 0x100 + id), "{owner:?}: J{id} hold missing on tick {tick}");
            }
        }
        // By ~320 ms total J7 staleness, Item 1 records FaultKind::J7FeedbackStale (while
        // preserving existing equal-severity FaultCode::Other and NEVER latching CAN_TX_STALLED).
        assert!(rig.inner().safety.has_latched_fault_kind(armd::safety::FaultKind::J7FeedbackStale));
        assert_ne!(rig.inner().safety.fault_code(), Some(FaultCode::CanTxStalled));

        // (b) Expired-plus-new hold replacement (budget 4, advance 60 ms > 45 ms): no false CAN_TX_STALLED.
        let b4 = TxBudget { max_frames: 4, max_duration: ms(10), frame_max_age: ms(45) };
        let mut rig_rep = DualRig::new(owner, base_cfg(), Some(b4));
        rig_rep.inner_mut()
            .safety
            .trigger_fault_coded(FaultCode::Other, FaultReason::Other("expired-plus-new".into()));
        let rep_ep = rig_rep.inner().safety.epoch_id();
        rig_rep.step(); // Sends J1-J4, defers J5-J7.
        rig_rep.step_dt(0.06, true); // 60 ms > 45 ms -> drops old J5-J7, stages fresh, sends J5-J7 + J1!
        assert_eq!(rig_rep.inner().safety.epoch_id(), rep_ep);
        assert_eq!(rig_rep.inner().safety.fault_code(), Some(FaultCode::Other));

        // (c) Per-motor stopped-hold independent progress at BOTH 50 Hz (20 ms) and slow cadence
        //     (90 ms): J1 (`0x101`) sends every tick (`sent_any == true`) while J2 (`0x102`) hits
        //     persistent ENOBUFS backpressure -> MUST latch `CAN_TX_STALLED` once J2 age >= 45 ms!
        //     (Under R10, SupervisorInner stopped-hold enforces L2 verified-mode-only holds and
        //     resolves unverified modes via RID_CTRL_MODE readback instead of guessing dual-slot;
        //     driver-level dual-slot progress on `write_estop_hold_bounded` is also verified below.)
        for step_s in [0.02f64, 0.09f64] {
            let mut dual_rig = DualRig::new(owner, base_cfg(), None);
            dual_rig.inner_mut().safety.trigger_fault_coded(
                FaultCode::Other,
                FaultReason::Other("per-motor independent hold progress test".into()),
            );
            // Block ONLY J2 (`0x102`) while J1 (`0x101`) and peers succeed every tick (`sent_any == true`).
            dual_rig.bus.with(|s| s.backpressure_tx_ids = vec![0x102]);
            dual_rig.bus.clear_log();
            let mut latched = false;
            for _ in 0..8 {
                dual_rig.step_dt(step_s, true);
                if dual_rig.inner().safety.fault_code() == Some(FaultCode::CanTxStalled) {
                    latched = true;
                    break;
                }
            }
            assert!(
                latched,
                "{owner:?} step={step_s}s: blocked J2 0x102 must latch CAN_TX_STALLED even while J1 0x101 sends"
            );
            assert!(
                dual_rig.bus.tx_log().iter().any(|f| f.id == 0x101),
                "{owner:?} step={step_s}s: peer joint 0x101 must have transmitted"
            );
            let detail = dual_rig.inner().safety.tx_stall_detail().expect("tx_stall_detail");
            assert!(detail.is_hold && detail.queued > 0, "{owner:?}: expected queued > 0 hold stall, got {detail:?}");
        }
        // Driver-level dual-slot independent progress: on direct `write_estop_hold_bounded` with
        // uncertain J1 mode (`joint_modes[0] = None`), blocking slot 1 (`0x001`) while slot 0
        // (`0x101`) sends must report slot 1 due-but-unsent in `last_hold_tx_due_mask`/`sent_mask`.
        if owner == Owner::Legacy {
            let limits = dm_limits();
            let clock = MockClock::new();
            let bus = FakeBus::with_clock(&limits, clock.clone());
            bus.with(|s| {
                s.immediate_replies = true;
                s.follow_commands = true;
                s.push_all_feedback();
            });
            let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(limits)
                .unwrap();
            drv.read_joint_states().unwrap();
            drv.check_mapping_ranges();
            drv.set_torque(true).expect("enable");
            bus.with(|s| {
                s.immediate_replies = false;
                s.motors[0].no_write_ack = true;
            });
            let mut modes = vec![armd::driver::JointMode::Position; 7];
            modes[0] = armd::driver::JointMode::Mit;
            let holds = vec![JointTarget::position(0.0); 7];
            let _ = drv.set_joint_modes(&modes, &holds);
            bus.with(|s| {
                s.motors[0].no_write_ack = false;
                s.backpressure_tx_ids = vec![0x001];
                s.push_all_feedback();
            });
            assert!(drv.joint_modes_uncertain(), "J1 mode must be uncertain to emit dual hold slots");
            drv.read_joint_states().unwrap();
            let out = drv.write_estop_hold_bounded(&holds).expect("write_estop_hold_bounded");
            assert!(matches!(out, TxBatchOutcome::Deferred { .. }), "expected deferred dual-slot hold, got {out:?}");
            assert_eq!(drv.last_hold_tx_due_mask() & 0b11, 0b11, "both J1 hold slots must be due");
            assert_eq!(drv.last_hold_tx_sent_mask() & 0b11, 0b01, "only J1 slot 0 (0x101) sent while slot 1 (0x001) blocked");
        }
    }
}

/// Item 3 + Item 4 (rate-limited `"Stopped hold output failed"` <= 1/s with exact suppressed
/// counter on BOTH Legacy and Executor deferred-log paths, rapid clear/re-fault window continuity,
/// and deferred-ring overflow retention).
#[test]
fn dual_owner_stopped_hold_output_failed_rate_limit_and_suppressed_counter() {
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
            .trigger_fault_coded(FaultCode::Other, FaultReason::Other("rate limit test".into()));
        rig.inner_mut().safety.drain_log_events_off_thread();
        rig.bus.with(|s| s.tx_error = true);

        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let sub = CaptureHoldErrors(Arc::clone(&lines));
        tracing::subscriber::with_default(sub, || {
            // Run 105 ticks at 20 ms = 2.1 s on driver clock:
            // tick 0 (t=0 ms): emit #1 (suppressed = 0)
            // ticks 1..=49 (49 ticks): suppressed
            // tick 50 (t=1000 ms): emit #2 (suppressed = 49)
            // ticks 51..=99 (49 ticks): suppressed
            // tick 100 (t=2000 ms): emit #3 (suppressed = 49)
            // ticks 101..=104 (4 ticks): suppressed (buffered = 4)
            for _ in 0..105 {
                rig.step();
                if owner == Owner::Executor {
                    rig.inner_mut().safety.drain_log_events_off_thread();
                }
            }
            let captured = lines.lock().unwrap().clone();
            assert_eq!(
                captured.len(),
                3,
                "{owner:?}: expected exactly 3 error logs across 2.1 s (<= 1/s), got: {captured:?}"
            );
            assert!(
                !captured[0].contains("suppressed"),
                "{owner:?}: first log must have 0 suppressed: {}",
                captured[0]
            );
            assert!(
                captured[1].contains("suppressed 49 events"),
                "{owner:?}: second log must report 49 suppressed: {}",
                captured[1]
            );
            assert!(
                captured[2].contains("suppressed 49 events"),
                "{owner:?}: third log must report 49 suppressed: {}",
                captured[2]
            );
            assert_eq!(rig.inner().hold_tx_error_suppressed(), 4);
            assert_eq!(
                rig.inner().safety.fault_code(),
                Some(FaultCode::CanTxStalled),
                "{owner:?}: sustained hard TX error streak with live RX must escalate to CAN_TX_STALLED"
            );

            // Rapid clear / re-fault within the same 1 s window: MUST keep 1/s throttle AND
            // preserve the buffered suppressed count (no reset on clear_fault!).
            rig.bus.with(|s| {
                s.tx_error = false;
                s.push_all_feedback();
            });
            match &mut rig.owner {
                RigOwner::Legacy(inner) => {
                    inner.clear_fault().expect("legacy clear");
                }
                RigOwner::Executor { fx, .. } => {
                    let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                    fx.core.clear_fault_executor_bounded(dl).expect("executor clear");
                }
            }
            rig.inner_mut()
                .safety
                .trigger_fault_coded(FaultCode::Other, FaultReason::Other("re-fault".into()));
            rig.bus.with(|s| s.tx_error = true);
            lines.lock().unwrap().clear();
            // 5 more ticks (t = 2100..2180 ms, still < 3000 ms): 0 logs, suppressed increases 4 -> 9.
            for _ in 0..5 {
                rig.step();
                if owner == Owner::Executor {
                    rig.inner_mut().safety.drain_log_events_off_thread();
                }
            }
            assert!(
                lines.lock().unwrap().is_empty(),
                "{owner:?}: rapid clear/re-fault must not bypass 1/s window: {:?}",
                lines.lock().unwrap()
            );
            assert_eq!(rig.inner().hold_tx_error_suppressed(), 9);

            // Advance past t = 3000 ms while preserving an observed-empty RX queue bound <= 100 ms
            // (R10 stopped-hold requires provably fresh feedback): next error emits with exact
            // `suppressed 9 events`!
            rig.clock.advance(ms(830));
            let _ = rig.inner_mut().driver.as_mut().unwrap().write().unwrap().read_joint_states();
            rig.clock.advance(ms(20));
            rig.step();
            if owner == Owner::Executor {
                rig.inner_mut().safety.drain_log_events_off_thread();
            }
            let after_clear = lines.lock().unwrap().clone();
            assert_eq!(after_clear.len(), 1, "{owner:?}: expected 1 log after 1 s elapsed: {after_clear:?}");
            assert!(
                after_clear[0].contains("suppressed 9 events"),
                "{owner:?}: expected suppressed 9 events across clear/re-fault, got: {}",
                after_clear[0]
            );
            assert_eq!(rig.inner().hold_tx_error_suppressed(), 0);

            // Deferred-ring overflow retention (Executor path): fill SAFETY_LOG_CAPACITY with
            // unrelated events so `log_stopped_hold_output_failed` returns false -> count retained,
            // 0 dropped, and emitted immediately once ring drains!
            if owner == Owner::Executor {
                lines.lock().unwrap().clear();
                rig.clock.advance(ms(1030));
                let _ = rig.inner_mut().driver.as_mut().unwrap().write().unwrap().read_joint_states();
                rig.clock.advance(ms(20));
                for _ in 0..armd::safety::SAFETY_LOG_CAPACITY {
                    rig.inner_mut().safety.log_gravity_comp_ramp_complete();
                }
                let dropped_before = rig.inner().safety.log_dropped();
                rig.step(); // Ring full -> retains count (+1), does not drop or advance throttle!
                assert_eq!(rig.inner().safety.log_dropped(), dropped_before);
                assert_eq!(rig.inner().hold_tx_error_suppressed(), 1);
                // Drain unrelated events; very next error tick retries immediately (suppressed = 1)!
                rig.inner_mut().safety.drain_log_events_off_thread();
                rig.step();
                rig.inner_mut().safety.drain_log_events_off_thread();
                let flushed = lines.lock().unwrap().clone();
                assert_eq!(flushed.len(), 1, "expected immediate retry emit after ring drained: {flushed:?}");
                assert!(
                    flushed[0].contains("suppressed 1 events"),
                    "expected retained suppressed 1 events, got: {}",
                    flushed[0]
                );
                assert_eq!(rig.inner().hold_tx_error_suppressed(), 0);
            }
        });
    }
}

/// Item 1 + Item 4 (gravity compensation transient & sustained J7 staleness + real_flush +
/// stop-stamp change during J7 refresh):
/// - Gravity comp with transient (< 250 ms) J7 loss stays Active (arm-only feedback freshness)
///   and exits/hands back cleanly without wedging.
/// - Gravity comp with sustained (>= 250 ms) J7 loss latches recoverable `J7_FEEDBACK_STALE` and
///   exits gravity comp cleanly via `gravity_comp_exit_cause`.
/// - Real-flush transport (`real_flush = true`) flushes J7 `0xCC` refresh without miscounting it
///   as a hold frame, and a mid-refresh `StopRequests::request()` returns `EstopInhibited`.
#[test]
fn pos_force_gravity_comp_and_real_flush_j7_staleness() {
    // Part A: Gravity comp transient (< 250 ms) & sustained (>= 250 ms) J7 staleness.
    let mut cfg = base_cfg();
    if let Some(ref mut gc) = cfg.gravity_comp {
        gc.ramp_in_s = 0.04;
        gc.exit_hold_ms = 40;
    }
    let mut rig = DualRig::new_pos_force(Owner::Legacy, cfg, None);
    rig.bus.with(|s| s.immediate_replies = true);
    rig.enter_gravity_comp();
    rig.bus.with(|s| s.immediate_replies = false);
    for _ in 0..5 {
        rig.step();
    }
    assert!(rig.inner().gravity_comp.is_some(), "expected active gravity comp");

    // Transient 120 ms J7 loss (< 250 ms) while J1-J6 stay fresh: gravity comp stays active!
    rig.bus.with(|s| s.motors[6].mute_feedback = true);
    for _ in 0..6 {
        rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig.step_dt(DT, false);
        assert!(
            rig.inner().safety.state().is_operational(),
            "transient J7 staleness in gravity comp must not fault: {:?}",
            rig.inner().safety.fault()
        );
        assert!(rig.inner().gravity_comp.is_some(), "transient J7 staleness must not kick out gravity comp");
    }
    // Exit gravity comp while J1-J6 are fresh (J7 still transiently stale, total < 250 ms):
    // arm-only PR0C ModeSwitch handback must complete without wedging or faulting!
    rig.bus.with(|s| s.immediate_replies = true);
    rig.inner_mut().exit_gravity_comp("STOPPED", "operator exit");
    for _ in 0..24 {
        rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig.step_dt(0.005, false);
        if rig.inner().gravity_comp.is_none() {
            break;
        }
    }
    assert!(rig.inner().gravity_comp.is_none(), "arm-only handback must complete without wedging on stale J7");
    assert!(rig.inner().safety.state().is_operational(), "transient J7 loss (< 250 ms) must stay operational");

    // Re-enter with fresh J7, then mute J7 >= 250 ms -> latches J7_FEEDBACK_STALE and exits cleanly.
    rig.bus.with(|s| {
        s.motors[6].mute_feedback = false;
        s.push_all_feedback();
    });
    rig.step();
    rig.enter_gravity_comp();
    rig.bus.with(|s| s.immediate_replies = false);
    for _ in 0..4 {
        rig.step();
    }
    rig.bus.with(|s| s.motors[6].mute_feedback = true);
    for _ in 0..16 {
        rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        rig.step_dt(DT, false);
    }
    assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::J7FeedbackStale));
    assert!(rig.inner().safety.recoverable());

    // Part B: Real-flush (`real_flush = true`) & stop-stamp change during J7 0xCC refresh.
    let limits = dm_limits();
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    bus.with(|s| {
        s.motors[6].set_reg_u32(
            armd::protocol::damiao::RID_CTRL_MODE,
            armd::protocol::damiao::CTRL_MODE_POS_FORCE,
        );
        s.immediate_replies = true;
        s.real_flush = true;
        s.push_all_feedback();
    });
    let grip = armd::driver::gripper_drive_from_profile(&base_cfg()).unwrap();
    let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits)
        .unwrap()
        .with_gripper_drive(grip)
        .unwrap();
    let stops = StopRequests::new();
    drv.set_estop_gate(EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ).with_stops(stops.clone()));
    drv.read_joint_states().unwrap();
    drv.read_joint_states().unwrap();
    drv.check_mapping_ranges();
    drv.set_torque(true).unwrap();

    // Advance 110 ms across two RX passes with J1-J6 fresh and J7 muted so J1-J6 have
    // queue_bound <= 10 ms (fresh) while J7 is > 100 ms stale -> stopped-hold sends J1-J6 + 0xCC.
    bus.with(|s| s.motors[6].mute_feedback = true);
    clock.advance(ms(100));
    bus.with(|s| for i in 0..6 { s.push_feedback(i); });
    drv.read_joint_states().unwrap();
    clock.advance(ms(10));
    bus.with(|s| for i in 0..6 { s.push_feedback(i); });
    drv.read_joint_states().unwrap();
    bus.clear_log();
    drv.begin_tx_tick();
    let holds = vec![JointTarget::position(0.0); 7];
    assert_eq!(drv.write_estop_hold_bounded(&holds).unwrap(), TxBatchOutcome::Complete);
    assert!(drv.last_hold_tx_sent_any(), "J1-J7 hold/freeze frames were sent and flushed");
    assert!(!j7_refresh_frames(&bus.tx_log()).is_empty(), "0xCC refresh sent on real_flush bus");
    assert_j7_freeze_frames(
        &j7_pf_frames(&bus.tx_log()),
        0.0,
        j7_pf_current_raw(&base_cfg()),
        "real_flush stale J7 stopped-hold",
    );

    // Stop-stamp changes during J7 refresh attempt -> returns EstopInhibited!
    let stops_trigger = stops.clone();
    bus.with(|s| {
        s.on_tx = Some(Arc::new(move || {
            let _ = stops_trigger.request();
        }));
    });
    drv.begin_tx_tick();
    let err = drv.write_estop_hold_bounded(&holds).unwrap_err();
    assert!(is_estop_inhibited(&err), "stop during refresh/hold must return EstopInhibited, got {err:?}");
}

/// Blocker 1 regression (both Legacy and RT Executor):
/// When J7 reaches `feedback_stale_fault_ms` (250 ms) in the SAME release that a J1–J6 motion
/// transmit fails (`TickOutput::Error`) or motion FIFO expires (`TickOutput::Expired`), the
/// recoverable `J7_FEEDBACK_STALE` MUST NOT mask the non-recoverable `DRIVER_WRITE_FAILED` /
/// `CAN_TX_STALLED` latch. Both conditions are recorded, the non-recoverable fault wins, and
/// clearing still enforces fresh J7 feedback.
#[test]
fn dual_owner_same_release_j7_staleness_never_masks_motion_write_or_expiry_failure() {
    use armd::safety::FaultKind;

    for owner in [Owner::Legacy, Owner::Executor] {
        // (a) Same-release J7 >= 250 ms + hard motion TX write failure -> DRIVER_WRITE_FAILED wins.
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        let ep = rig.inner().safety.epoch_id();
        {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit motion");
            SupervisorInner::jog_action(
                admitted,
                vec![0.3, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0],
                Some(0.6),
                Some(ep),
                "joint_move",
            )
            .expect("start motion");
        }
        rig.bus.with(|s| s.motors[6].mute_feedback = true);
        // Advance 11 normal ticks (220 ms < 250 ms): J7 stale-skipped, J1–J6 moving, operational.
        for _ in 0..11 {
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            assert!(rig.inner().safety.state().is_operational(), "{owner:?}: faulted early");
        }
        // Advance to 260 ms (>= 250 ms threshold) AND inject hard TX error on the exact same release!
        rig.clock.advance(ms(40));
        rig.bus.with(|s| {
            for i in 0..6 {
                s.push_feedback(i);
            }
            s.tx_error = true;
        });
        rig.step_dt(DT, false);
        assert_eq!(
            rig.inner().safety.fault_code(),
            Some(FaultCode::DriverWriteFailed),
            "{owner:?}: same-release J7 staleness MUST NOT mask non-recoverable DRIVER_WRITE_FAILED"
        );
        assert!(!rig.inner().safety.recoverable(), "{owner:?}: combined fault must be non-recoverable");
        assert!(rig.inner().safety.has_latched_fault_kind(FaultKind::Other));
        assert!(rig.inner().safety.has_latched_fault_kind(FaultKind::J7FeedbackStale));
        assert!(rig.inner().safety.has_latched_fault_code(FaultCode::DriverWriteFailed));
        assert!(rig.inner().safety.has_latched_fault_code(FaultCode::J7FeedbackStale));

        // Even with J1–J6 fresh and tx_error cleared, clear_fault still refuses while J7 is stale!
        rig.bus.with(|s| {
            s.tx_error = false;
            for i in 0..6 {
                s.push_feedback(i);
            }
        });
        rig.step_dt(DT, false);
        match &mut rig.owner {
            RigOwner::Legacy(inner) => {
                let err = inner.clear_fault().unwrap_err().to_string();
                assert!(err.contains("J7") || err.contains("feedback"), "{err}");
            }
            RigOwner::Executor { fx, .. } => {
                let dl = armd::transport::DriverClock::now(&rig.clock) + ms(200);
                assert_eq!(
                    fx.core.clear_fault_executor_bounded(dl).unwrap_err(),
                    armd::safety::ClearFaultError::Rejected(armd::safety::ClearRefusal::J7FeedbackStale)
                );
            }
        }

        // (b) Same-release J7 >= 250 ms + motion FIFO expiry -> CAN_TX_STALLED wins (non-recoverable).
        let b4 = TxBudget { max_frames: 4, max_duration: ms(10), frame_max_age: ms(45) };
        let mut rig_exp = DualRig::new_pos_force(owner, base_cfg(), Some(b4));
        let ep_exp = rig_exp.inner().safety.epoch_id();
        {
            let inner = rig_exp.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit motion");
            SupervisorInner::jog_action(
                admitted,
                vec![0.3, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0],
                Some(0.6),
                Some(ep_exp),
                "joint_move",
            )
            .expect("start motion");
        }
        rig_exp.bus.with(|s| s.motors[6].mute_feedback = true);
        // Advance 11 ticks (220 ms): J1–J6 drain cleanly (budget 4 -> 2 deferred per tick, drain next tick).
        for _ in 0..10 {
            rig_exp.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig_exp.step_dt(DT, false);
        }
        // Ensure a motion frame is queued in pending_tx, then advance 50 ms (> 45 ms frame_max_age,
        // and J7 crosses >= 250 ms) so THIS release returns `TickOutput::Expired` + J7 >= 250 ms!
        rig_exp.bus.with(|s| {
            s.tx_stall = true;
            for i in 0..6 {
                s.push_feedback(i);
            }
        });
        rig_exp.step_dt(DT, false);
        rig_exp.clock.advance(ms(55));
        rig_exp.bus.with(|s| {
            s.tx_stall = false;
            for i in 0..6 {
                s.push_feedback(i);
            }
        });
        rig_exp.step_dt(DT, false);
        assert_eq!(
            rig_exp.inner().safety.fault_code(),
            Some(FaultCode::CanTxStalled),
            "{owner:?}: same-release J7 staleness MUST NOT mask non-recoverable CAN_TX_STALLED"
        );
        assert!(!rig_exp.inner().safety.recoverable());
        assert!(rig_exp.inner().safety.has_latched_fault_kind(FaultKind::CanTxStalled));
        assert!(rig_exp.inner().safety.has_latched_fault_kind(FaultKind::J7FeedbackStale));
    }
}
