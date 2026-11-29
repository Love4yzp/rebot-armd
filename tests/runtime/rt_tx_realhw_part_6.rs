
/// Round 8 D1 (`PosForceBootFallback::NoOutputUntilFresh`) on BOTH owners (Legacy and RT Executor):
/// 1. When J7 has had NO fresh feedback since this `armd` process started (`pf_last_fresh_position == None`),
///    NO `0x307` frame is transmitted while `0xCC` refresh requests stay active (J7 keeps its own
///    last firmware command under `TIMEOUT=0`).
/// 2. Once the first fresh J7 feedback sample is decoded, the next tick emits a `0x307` Hold at
///    that measured position (`vel_raw = 0`) with the configured `current_ceiling_raw`.
/// 3. A STOP issued BEFORE the first fresh sample still sends NO `0x307` frame (while keeping
///    `0xCC` refreshes active), and is applied as Hold at the measured position with the cap once
///    the first fresh sample arrives.
#[test]
fn dual_owner_r8_d1_boot_fallback_no_output_until_fresh_and_stop_before_first_sample() {
    use armd::driver::{PosForceBootFallback, POS_FORCE_BOOT_FALLBACK};
    assert_eq!(POS_FORCE_BOOT_FALLBACK, PosForceBootFallback::NoOutputUntilFresh);
    let pf_cur = j7_pf_current_raw(&base_cfg());

    for owner in [Owner::Legacy, Owner::Executor] {
        // --- (a) & (b): No 0x307 before first fresh sample (0xCC active), then Hold at measured pos with cap ---
        {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            // Simulate process startup with J7 already enabled in mode 4, never having decoded a
            // fresh J7 sample yet (and J7 currently muted on the bus).
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].q = -2.35;
                s.motors[6].mute_feedback = true;
            });
            rig.inner_mut()
                .driver
                .as_mut()
                .unwrap()
                .write()
                .unwrap()
                .pos_force_mut().reset_pos_force_boot_state();

            rig.bus.clear_log();
            for _ in 0..3 {
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
                rig.step_dt(DT, false);
            }
            let pre_log = rig.bus.tx_log();
            assert!(
                j7_pf_frames(&pre_log).is_empty(),
                "{owner:?}: must emit ZERO 0x307 frames before first fresh J7 sample: {pre_log:?}"
            );
            assert!(
                !j7_refresh_frames(&pre_log).is_empty(),
                "{owner:?}: must keep requesting 0xCC refresh before first fresh J7 sample: {pre_log:?}"
            );

            // First fresh J7 sample arrives at -2.35 rad -> next tick emits Hold at -2.35 rad,
            // vel_raw = 0, i_des = pf_cur.
            rig.bus.clear_log();
            rig.bus.with(|s| {
                s.motors[6].mute_feedback = false;
                s.motors[6].q = -2.35;
                s.push_all_feedback();
            });
            rig.step_dt(DT, false);
            let post_log = rig.bus.tx_log();
            let j7_post = j7_pf_frames(&post_log);
            assert_eq!(
                j7_post.len(),
                1,
                "{owner:?}: expected 1 Hold 0x307 frame after first fresh J7 sample: {post_log:?}"
            );
            let p_wire = f32::from_le_bytes(j7_post[0].data[0..4].try_into().unwrap());
            let v_wire = u16::from_le_bytes([j7_post[0].data[4], j7_post[0].data[5]]);
            let i_wire = u16::from_le_bytes([j7_post[0].data[6], j7_post[0].data[7]]);
            assert!(
                (p_wire - (-2.35)).abs() < 1e-2,
                "{owner:?}: expected Hold at measured -2.35 rad, got {p_wire}"
            );
            assert_eq!(v_wire, 0, "{owner:?}: first fresh Hold must have vel_raw == 0");
            assert_eq!(i_wire, pf_cur, "{owner:?}: first fresh Hold must use configured cap {pf_cur}");
        }

        // --- (c): STOP (both regular stop_motion and E-stop) before the first fresh sample still
        //          sends nothing to J7, and is applied as Hold once fresh ---
        for is_estop in [false, true] {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].q = -1.65;
                s.motors[6].mute_feedback = true;
            });
            rig.inner_mut()
                .driver
                .as_mut()
                .unwrap()
                .write()
                .unwrap()
                .pos_force_mut().reset_pos_force_boot_state();

            if is_estop {
                rig.inner_mut().apply_stop_policy(armd::StopPolicy::EStopLatch);
            } else {
                rig.inner_mut().stop_motion();
            }
            rig.bus.clear_log();
            for _ in 0..3 {
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
                rig.step_dt(DT, false);
            }
            let stop_pre_log = rig.bus.tx_log();
            assert!(
                j7_pf_frames(&stop_pre_log).is_empty(),
                "{owner:?} is_estop={is_estop}: STOP before first fresh J7 sample must send ZERO 0x307 frames: {stop_pre_log:?}"
            );
            assert!(
                !j7_refresh_frames(&stop_pre_log).is_empty(),
                "{owner:?} is_estop={is_estop}: STOP before first fresh J7 sample must still request 0xCC refresh: {stop_pre_log:?}"
            );

            // First fresh J7 sample arrives at -1.65 rad -> STOP is applied as Hold at -1.65 rad,
            // vel_raw = 0, i_des = pf_cur.
            rig.bus.clear_log();
            rig.bus.with(|s| {
                s.motors[6].mute_feedback = false;
                s.motors[6].q = -1.65;
                s.push_all_feedback();
            });
            rig.step_dt(DT, false);
            let stop_post_log = rig.bus.tx_log();
            let j7_stop_post = j7_pf_frames(&stop_post_log);
            assert_eq!(
                j7_stop_post.len(),
                1,
                "{owner:?} is_estop={is_estop}: STOP must apply as 1 Hold 0x307 frame once first fresh sample arrives: {stop_post_log:?}"
            );
            let p_wire = f32::from_le_bytes(j7_stop_post[0].data[0..4].try_into().unwrap());
            let v_wire = u16::from_le_bytes([j7_stop_post[0].data[4], j7_stop_post[0].data[5]]);
            let i_wire = u16::from_le_bytes([j7_stop_post[0].data[6], j7_stop_post[0].data[7]]);
            assert!(
                (p_wire - (-1.65)).abs() < 1e-2,
                "{owner:?} is_estop={is_estop}: expected STOP Hold at measured -1.65 rad, got {p_wire}"
            );
            assert_eq!(v_wire, 0, "{owner:?} is_estop={is_estop}: STOP Hold once fresh must have vel_raw == 0");
            assert_eq!(i_wire, pf_cur, "{owner:?} is_estop={is_estop}: STOP Hold once fresh must use configured cap {pf_cur}");
        }
    }
}

/// Torque-on pre-enable J7 Hold invariant on BOTH owners (Legacy and RT Executor):
/// The very first `0x307` transmitted after fresh J7 feedback on the torque-on path MUST be a
/// zero-velocity `Hold` (`vel_raw == 0`, `position == measured`, `i_des == current_ceiling_raw`),
/// obeying `NoOutputUntilFresh -> Hold` rather than emitting a `Target` carrying `close_speed`.
/// Verified for both cold mode-4 restore (`already_mode_4 == false`) and host-restart readback
/// (`already_mode_4 == true`), starting with J7 silent (no fresh feedback yet -> 0 `0x307` frames)
/// until fresh J7 feedback arrives during the torque-on handshake.
#[test]
fn dual_owner_torque_on_first_0x307_is_zero_vel_hold_at_measured_position() {
    let pf_cur = j7_pf_current_raw(&base_cfg());
    let j7_q = -1.85_f32;

    for owner in [Owner::Legacy, Owner::Executor] {
        for already_mode_4 in [false, true] {
            let cfg = base_cfg();
            let limits = dm_limits();
            let clock = MockClock::new();
            let bus = FakeBus::with_clock(&limits, clock.clone());
            bus.with(|s| {
                s.motors[6].q = j7_q;
                s.motors[6].set_reg_u32(
                    armd::protocol::damiao::RID_CTRL_MODE,
                    if already_mode_4 {
                        armd::protocol::damiao::CTRL_MODE_POS_FORCE
                    } else {
                        armd::protocol::damiao::CTRL_MODE_POS_VEL
                    },
                );
                // Start with J7 feedback muted so no fresh J7 sample exists yet.
                s.motors[6].mute_feedback = true;
                s.immediate_replies = true;
                s.follow_commands = true;
                for i in 0..6 {
                    s.push_feedback(i);
                }
            });
            let tx_budget = cfg.damiao_tx_budget();
            let grip = armd::driver::gripper_drive_from_profile(&cfg).expect("pos-force gripper drive");
            let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(limits)
                .unwrap()
                .with_gripper_drive(grip)
                .unwrap()
                .with_tx_budget(tx_budget);
            drv.read_joint_states().unwrap();
            drv.read_joint_states().unwrap();
            drv.check_mapping_ranges();
            assert_eq!(drv.pos_force_last_fresh_position(), None);

            let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
            inner.lease_enabled = false;
            inner.tick(DT);
            bus.clear_log();

            match owner {
                Owner::Legacy => {
                    // Before fresh J7 feedback arrives, idle ticks send ZERO 0x307 frames.
                    for _ in 0..2 {
                        clock.advance(ms(20));
                        bus.with(|s| for i in 0..6 { s.push_feedback(i); });
                        inner.tick(DT);
                    }
                    assert!(
                        j7_pf_frames(&bus.tx_log()).is_empty(),
                        "Legacy already_mode_4={already_mode_4}: must emit ZERO 0x307 before fresh feedback"
                    );

                    // Deliver fresh stationary torque-off J7 feedback and run torque-on.
                    bus.clear_log();
                    clock.advance(ms(20));
                    bus.with(|s| {
                        s.motors[6].mute_feedback = false;
                        s.motors[6].q = j7_q;
                        s.push_all_feedback();
                    });
                    inner.tick(DT);
                    assert!(
                        j7_pf_frames(&bus.tx_log()).is_empty(),
                        "Legacy already_mode_4={already_mode_4}: disabled tick must not emit 0x307"
                    );

                    let stamp = inner.current_admission_stamp();
                    let admitted = inner.check_admission(stamp).expect("admit torque-on");
                    SupervisorInner::enable_torque(admitted).expect("legacy torque-on");

                    let log = bus.tx_log();
                    let first_pf_idx = log
                        .iter()
                        .position(|f| f.id == 0x307)
                        .expect("Legacy: expected pre-enable 0x307 Hold");
                    let enable_idx = log
                        .iter()
                        .position(|f| f.id == 7 && f.data == armd::protocol::damiao::CMD_ENABLE)
                        .expect("Legacy: expected J7 CMD_ENABLE");
                    assert!(
                        first_pf_idx < enable_idx,
                        "Legacy already_mode_4={already_mode_4}: first 0x307 ({first_pf_idx}) must precede CMD_ENABLE ({enable_idx})"
                    );
                    let first = log[first_pf_idx];
                    let p_wire = f32::from_le_bytes(first.data[0..4].try_into().unwrap());
                    let v_wire = u16::from_le_bytes([first.data[4], first.data[5]]);
                    let i_wire = u16::from_le_bytes([first.data[6], first.data[7]]);
                    assert!(
                        (p_wire - j7_q).abs() < 1e-2,
                        "Legacy already_mode_4={already_mode_4}: first 0x307 pos={p_wire} != measured {j7_q}"
                    );
                    assert_eq!(
                        v_wire, 0,
                        "Legacy already_mode_4={already_mode_4}: first 0x307 on torque-on must be zero-velocity Hold (vel_raw=0), got {v_wire}"
                    );
                    assert_eq!(i_wire, pf_cur);

                    // Confirm subsequent operational tick succeeds with zero faults after torque-on.
                    bus.clear_log();
                    bus.with(|s| {
                        s.immediate_replies = false;
                        s.push_all_feedback();
                    });
                    clock.advance(ms(20));
                    inner.tick(DT);
                    assert!(
                        inner.safety.state().is_operational(),
                        "Legacy already_mode_4={already_mode_4}: expected operational after torque-on: {:?}",
                        inner.safety.state()
                    );
                }
                Owner::Executor => {
                    inner.rt_executor_owned = true;
                    inner.register_live_connection(1).unwrap();
                    let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
                        inner,
                        BootId(89),
                        Capacities { commands: 8, plans: 4, replies: 16 },
                        VirtualClock::from_mock_clock(clock.clone()),
                    );

                    // Submit TorqueOn while J7 is STILL muted: step 1 commits the transition
                    // (`budget = 0`), step 2 polls the handshake which sends 0xCC refresh and
                    // emits ZERO 0x307 frames until fresh J7 feedback arrives!
                    let auth = fx.core.authority(&fx.ctx(fx.now()));
                    broker
                        .submit(
                            ClientId(1),
                            1,
                            auth,
                            fx.now() + Duration::from_secs(5),
                            Submit::Transition(TransitionOp::TorqueOn),
                        )
                        .expect("submit TorqueOn");
                    fx.dt = DT;
                    let rep = fx.step();
                    assert!(
                        rep.command.as_ref().is_some_and(|(_, r)| r.is_ok()),
                        "Executor already_mode_4={already_mode_4}: TorqueOn submit: {rep:?}"
                    );
                    // Step 2 polls `RefreshBeforeRestore` (when `!already_mode_4`, 20 ms < 50 ms
                    // reply deadline) or sends `REG_READ` readback (`already_mode_4`); step 3
                    // enters `PreEnableRefresh` (`already_mode_4`) so both paths have sent `0xCC`
                    // while staying inside the 50 ms reply window with ZERO `0x307` frames.
                    let pre_steps = if already_mode_4 { 2 } else { 1 };
                    for _ in 0..pre_steps {
                        bus.with(|s| for i in 0..6 { s.push_feedback(i); });
                        fx.step();
                    }
                    assert!(
                        fx.core.torque_transition_pending(),
                        "Executor already_mode_4={already_mode_4}: TorqueOn must stay pending while J7 lacks fresh feedback"
                    );
                    let pre_log = bus.tx_log();
                    assert!(
                        j7_pf_frames(&pre_log).is_empty(),
                        "Executor already_mode_4={already_mode_4}: must emit ZERO 0x307 before first fresh J7 sample: {pre_log:?}"
                    );
                    assert!(
                        !j7_refresh_frames(&pre_log).is_empty(),
                        "Executor already_mode_4={already_mode_4}: expected 0xCC refresh while awaiting fresh J7 sample: {pre_log:?}"
                    );

                    // Unmute J7 and deliver fresh stationary torque-off feedback -> TorqueOn completes,
                    // and the VERY FIRST 0x307 on the wire is a zero-velocity Hold at j7_q with pf_cur!
                    bus.clear_log();
                    bus.with(|s| {
                        s.motors[6].mute_feedback = false;
                        s.motors[6].q = j7_q;
                        s.push_all_feedback();
                    });
                    for _ in 0..10 {
                        if !fx.core.torque_transition_pending() {
                            break;
                        }
                        bus.with(|s| s.push_all_feedback());
                        fx.step();
                    }
                    assert!(
                        fx.core.is_torqued && !fx.core.torque_transition_pending(),
                        "Executor already_mode_4={already_mode_4}: TorqueOn must complete once fresh J7 feedback arrives"
                    );

                    let log = bus.tx_log();
                    let first_pf_idx = log
                        .iter()
                        .position(|f| f.id == 0x307)
                        .expect("Executor: expected pre-enable 0x307 Hold");
                    let enable_idx = log
                        .iter()
                        .position(|f| f.id == 7 && f.data == armd::protocol::damiao::CMD_ENABLE)
                        .expect("Executor: expected J7 CMD_ENABLE");
                    assert!(
                        first_pf_idx < enable_idx,
                        "Executor already_mode_4={already_mode_4}: first 0x307 ({first_pf_idx}) must precede CMD_ENABLE ({enable_idx})"
                    );
                    let first = log[first_pf_idx];
                    let p_wire = f32::from_le_bytes(first.data[0..4].try_into().unwrap());
                    let v_wire = u16::from_le_bytes([first.data[4], first.data[5]]);
                    let i_wire = u16::from_le_bytes([first.data[6], first.data[7]]);
                    assert!(
                        (p_wire - j7_q).abs() < 1e-2,
                        "Executor already_mode_4={already_mode_4}: first 0x307 pos={p_wire} != measured {j7_q}"
                    );
                    assert_eq!(
                        v_wire, 0,
                        "Executor already_mode_4={already_mode_4}: first 0x307 on torque-on must be zero-velocity Hold (vel_raw=0), got {v_wire}"
                    );
                    assert_eq!(i_wire, pf_cur);

                    // Confirm subsequent operational RT tick succeeds with zero faults after torque-on.
                    bus.clear_log();
                    bus.with(|s| {
                        s.immediate_replies = false;
                        s.push_all_feedback();
                    });
                    fx.step();
                    assert!(
                        fx.core.safety.state().is_operational(),
                        "Executor already_mode_4={already_mode_4}: expected operational after torque-on: {:?}",
                        fx.core.safety.state()
                    );
                }
            }
        }
    }
}

/// PR P + J7 single effective TX cutoff & stop/hold/freeze exception on BOTH owners
/// (Legacy and RT Executor):
/// (a) Fresh J7 `Target` motion respects the active action/macro deadline (`drv_action_cutoff`):
///     ZERO `0x307` target frames reach the wire after the deadline, with no `CAN_TX_STALLED`.
/// (b) Stale J7 (`> 100 ms`) FREEZE frame STILL goes out after an expired action/macro deadline
///     (while arm motion frames are refused by the cutoff).
/// (c) STOP arriving at/after an expired action/macro deadline STILL transmits J7's zero-velocity
///     STOP HOLD frame (`vel_raw == 0`, measured pos, configured cap).
/// (d) Mid-batch arm TX crossing the action/macro deadline (after `TickTxPass` was already opened
///     under `drv_action_cutoff`) refuses remaining arm motion frames while STILL transmitting
///     J7's FREEZE frame (proving `TickTxPass::deadline` is not poisoned by an expired action cutoff).
#[test]
fn dual_owner_tx_cutoff_blocks_j7_target_but_allows_stop_hold_freeze() {
    use std::sync::atomic::AtomicBool;
    let pf_cur = j7_pf_current_raw(&base_cfg());
    let wide_budget = TxBudget { max_frames: 16, max_duration: ms(15), frame_max_age: ms(45) };

    // Helper: create a DualRig with an active sequence macro whose parent deadline is `now + 5 ms`
    // and whose running child drives J1..J6 + closes J7 toward 0.0 rad.
    let setup_macro_close = |owner: Owner| -> (DualRig, u64) {
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), Some(wide_budget));
        rig.inner_mut().commanded_positions[6] = -2.5;
        rig.inner_mut().target_positions[6] = -2.5;
        rig.inner_mut().measured_positions[6] = -2.5;
        rig.bus.with(|s| {
            s.motors[6].q = -2.5;
            s.push_all_feedback();
        });
        rig.step();

        let macro_id = {
            let inner = rig.inner_mut();
            let ep = inner.safety.epoch_id();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit sequence macro");
            let id = SupervisorInner::begin_sequence_action(admitted, Some("cutoff-test".into()), ep)
                .expect("begin sequence macro");
            let mut goal = inner.commanded_positions.clone();
            for g in goal.iter_mut().take(6) {
                *g += 0.25;
            }
            goal[6] = 0.0;
            let limits = inner.planning_limits();
            let stamp2 = inner.current_admission_stamp();
            let admitted2 = inner.check_admission(stamp2).expect("admit macro child");
            SupervisorInner::install_macro_quintic(admitted2, id, goal, &limits)
                .expect("install macro child");
            id
        };
        // Step 1 tick before deadline so the macro child is actively executing motion on J1..J7.
        rig.bus.clear_log();
        rig.step();
        let pre_j7 = j7_pf_frames(&rig.bus.tx_log());
        assert_eq!(pre_j7.len(), 1, "{owner:?}: expected closing 0x307 before deadline");
        assert!(
            u16::from_le_bytes([pre_j7[0].data[4], pre_j7[0].data[5]]) > 0,
            "{owner:?}: J7 must be executing Target motion before cutoff test"
        );
        (rig, macro_id)
    };

    for owner in [Owner::Legacy, Owner::Executor] {
        // --- (a) Fresh J7 Target motion blocked by expired action/macro deadline ---
        {
            let (mut rig, macro_id) = setup_macro_close(owner);
            let dl = rig.clock.now() + ms(5);
            if let Some(m) = rig.inner_mut().macro_run.as_mut() {
                m.deadline = Some(dl);
                m.timeout_code = armd::safety::BoundedText::new("SEQUENCE_TIMEOUT");
            }
            let clk = rig.clock.clone();
            let fired = Arc::new(AtomicBool::new(false));
            let fired_cb = Arc::clone(&fired);
            rig.inner_mut().post_stop_check_hook = Some(Arc::new(move || {
                if !fired_cb.swap(true, Ordering::SeqCst) {
                    clk.advance(ms(8)); // 8 ms > 5 ms action cutoff, < 15 ms tx budget < 18 ms release cap
                }
            }));

            rig.bus.clear_log();
            rig.bus.with(|s| s.push_all_feedback());
            rig.step_dt(DT, false);
            rig.inner_mut().post_stop_check_hook = None;

            assert!(fired.load(Ordering::SeqCst), "{owner:?} (a): hook must have fired");
            let log = rig.bus.tx_log();
            assert!(
                log.iter().all(|f| !(0x101..=0x106).contains(&f.id)),
                "{owner:?} (a): expected ZERO arm motion frames past action cutoff: {log:?}"
            );
            assert!(
                j7_pf_frames(&log).is_empty(),
                "{owner:?} (a): fresh J7 Target MUST respect action/macro deadline cutoff (0 frames): {log:?}"
            );
            assert!(
                rig.inner().safety.state().is_operational(),
                "{owner:?} (a): action cutoff must NOT latch CAN_TX_STALLED: {:?}",
                rig.inner().safety.state()
            );
            assert!(
                rig.inner().macro_run.as_ref().is_none_or(|m| m.id != macro_id || m.finishing),
                "{owner:?} (a): expired macro must terminate cleanly after cutoff"
            );
        }

        // --- (b) EXCEPTION: Stale J7 (> 100 ms) FREEZE frame STILL goes out after action deadline ---
        {
            let (mut rig, _macro_id) = setup_macro_close(owner);
            let last_fresh_j7 = rig.inner().measured_positions[6];
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].mute_feedback = true;
            });
            rig.clock.advance(ms(115));

            let dl = rig.clock.now() + ms(5);
            if let Some(m) = rig.inner_mut().macro_run.as_mut() {
                m.deadline = Some(dl);
                m.timeout_code = armd::safety::BoundedText::new("SEQUENCE_TIMEOUT");
            }
            let clk = rig.clock.clone();
            let fired = Arc::new(AtomicBool::new(false));
            let fired_cb = Arc::clone(&fired);
            rig.inner_mut().post_stop_check_hook = Some(Arc::new(move || {
                if !fired_cb.swap(true, Ordering::SeqCst) {
                    clk.advance(ms(8));
                }
            }));

            rig.bus.clear_log();
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            rig.inner_mut().post_stop_check_hook = None;

            assert!(fired.load(Ordering::SeqCst), "{owner:?} (b): hook must have fired");
            let log = rig.bus.tx_log();
            assert!(
                log.iter().all(|f| !(0x101..=0x106).contains(&f.id)),
                "{owner:?} (b): arm motion frames must still be blocked past action cutoff: {log:?}"
            );
            assert_j7_freeze_frames(
                &j7_pf_frames(&log),
                last_fresh_j7,
                pf_cur,
                &format!("{owner:?} (b) J7 FREEZE after expired action deadline"),
            );
            assert!(
                rig.inner().safety.state().is_operational(),
                "{owner:?} (b): stale-J7 freeze past action cutoff must NOT latch CAN_TX_STALLED: {:?}",
                rig.inner().safety.state()
            );
        }

        // --- (c) EXCEPTION: STOP arriving at/after action deadline STILL sends J7 STOP HOLD ---
        {
            let (mut rig, _macro_id) = setup_macro_close(owner);
            let stops = armd::rt_core::urgent::StopRequests::new();
            rig.inner_mut().attach_stop_requests(stops.clone());
            let dl = rig.clock.now() + ms(5);
            if let Some(m) = rig.inner_mut().macro_run.as_mut() {
                m.deadline = Some(dl);
                m.timeout_code = armd::safety::BoundedText::new("SEQUENCE_TIMEOUT");
            }
            let clk = rig.clock.clone();
            let stops_cb = stops.clone();
            let fired = Arc::new(AtomicBool::new(false));
            let fired_cb = Arc::clone(&fired);
            rig.inner_mut().post_stop_check_hook = Some(Arc::new(move || {
                if !fired_cb.swap(true, Ordering::SeqCst) {
                    clk.advance(ms(8));
                    let _ = stops_cb.request();
                }
            }));

            rig.bus.clear_log();
            rig.bus.with(|s| s.push_all_feedback());
            rig.step_dt(DT, false);
            rig.inner_mut().post_stop_check_hook = None;

            assert!(fired.load(Ordering::SeqCst), "{owner:?} (c): hook must have fired");
            let log = rig.bus.tx_log();
            assert!(
                log.iter().all(|f| !(0x101..=0x106).contains(&f.id)),
                "{owner:?} (c): arm motion must not go out after cutoff + STOP: {log:?}"
            );
            let j7 = j7_pf_frames(&log);
            assert_eq!(
                j7.len(),
                1,
                "{owner:?} (c): STOP after expired action deadline MUST still emit J7 Hold frame: {log:?}"
            );
            let v_wire = u16::from_le_bytes([j7[0].data[4], j7[0].data[5]]);
            let i_wire = u16::from_le_bytes([j7[0].data[6], j7[0].data[7]]);
            assert_eq!(v_wire, 0, "{owner:?} (c): J7 STOP Hold must have vel_raw == 0");
            assert_eq!(i_wire, pf_cur, "{owner:?} (c): J7 STOP Hold must carry configured cap");
        }

        // --- (d) EXCEPTION: mid-batch arm TX crosses action deadline (TickTxPass already open
        //         under drv_action_cutoff) + stale J7 -> arm stops at cutoff, J7 FREEZE STILL sends ---
        {
            let (mut rig, _macro_id) = setup_macro_close(owner);
            let last_fresh_j7 = rig.inner().measured_positions[6];
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].mute_feedback = true;
            });
            rig.clock.advance(ms(115));

            let dl = rig.clock.now() + ms(5);
            if let Some(m) = rig.inner_mut().macro_run.as_mut() {
                m.deadline = Some(dl);
                m.timeout_code = armd::safety::BoundedText::new("SEQUENCE_TIMEOUT");
            }
            let clk = rig.clock.clone();
            let fired = Arc::new(AtomicBool::new(false));
            let fired_cb = Arc::clone(&fired);
            rig.bus.with(|s| {
                s.on_tx = Some(Arc::new(move || {
                    if !fired_cb.swap(true, Ordering::SeqCst) {
                        // Frame 0 (J1) sent before action cutoff; advance clock across 5 ms cutoff
                        // while staying strictly inside 15 ms tx budget and 18 ms release cap.
                        clk.advance(ms(8));
                    }
                }));
            });

            rig.bus.clear_log();
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);
            rig.bus.with(|s| s.on_tx = None);

            assert!(fired.load(Ordering::SeqCst), "{owner:?} (d): mid-batch on_tx hook must fire");
            let log = rig.bus.tx_log();
            let arm_frames: Vec<_> = log.iter().filter(|f| (0x101..=0x106).contains(&f.id)).collect();
            assert_eq!(
                arm_frames.len(),
                1,
                "{owner:?} (d): mid-batch cutoff must stop arm motion after frame 0: {log:?}"
            );
            assert_j7_freeze_frames(
                &j7_pf_frames(&log),
                last_fresh_j7,
                pf_cur,
                &format!("{owner:?} (d) J7 FREEZE after mid-batch action cutoff (unpoisoned TickTxPass)"),
            );
            assert!(
                rig.inner().safety.state().is_operational(),
                "{owner:?} (d): mid-batch cutoff + J7 freeze must NOT latch CAN_TX_STALLED: {:?}",
                rig.inner().safety.state()
            );
        }
    }
}
