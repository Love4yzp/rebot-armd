
/// Round 5 M3 regression (Legacy + RT Executor):
/// 1. A running `gripper=true` replay terminates immediately with `J7_FEEDBACK_STALE` when J7
///    goes stale (> 100 ms, before 250 ms fault) instead of silently freezing, emitting ONLY the
///    `0x307` freeze frame (`vel_raw == 0` at `last_fresh_pos`).
/// 2. While J7 is stale (> 100 ms), ALL J7 target producers route through the single admission
///    check `check_pos_force_gripper_fresh` and refuse with `409 J7_FEEDBACK_STALE`:
///    - standalone replay (`gripper=true`),
///    - sequence/macro replay (`gripper=true`),
///    - macro gripper (`start_macro_gripper`) and macro quintic moving J7 (`install_macro_quintic`),
///    - policy live start (`begin_policy_run(Live)`) and live policy servo frames (`policy_step`).
/// 3. No J7 target submitted while stale (including `servo` clamping J7 to freeze_pos while J1–J6
///    continue) ever reaches the wire after J7 feedback recovers!
#[test]
fn dual_owner_stale_j7_gates_replay_sequence_policy_macros_and_never_sends_stale_target_after_recovery() {
    use armd::recording::{EpisodeStore, RecordFrame};
    use armd::replay::{plan_frames, ReplayInput, ReplayRequest};

    let pf_cur = j7_pf_current_raw(&base_cfg());
    let dir = tempfile::tempdir().unwrap();
    let store = EpisodeStore::new(Some(dir.path().to_path_buf()));

    let make_replay_plan = |inner: &SupervisorInner, gripper: bool, target_j7: f32| {
        let q0 = inner.commanded_positions.clone();
        let mut q1 = q0.clone();
        q1[6] = target_j7;
        let frames = vec![
            RecordFrame { timestamp: 0.0, observation_state: q0.clone(), action: q0.clone() },
            RecordFrame { timestamp: 0.2, observation_state: q0.clone(), action: q0.clone() },
            RecordFrame { timestamp: 3.0, observation_state: q1.clone(), action: q1 },
        ];
        let input = ReplayInput {
            request: ReplayRequest {
                episode: "m3_ep".into(),
                speed: 1.0,
                gripper,
                tag: None,
                allow_stale: false,
            },
            path: dir.path().join("m3_ep.parquet"),
            profile_id: inner.config.profile_id.clone(),
            dof: inner.config.dof,
            arm_dof: inner.config.arm_dof(),
            gripper_idx: inner.config.gripper_index(),
            joint_names: inner.config.limits.iter().map(|l| l.name.clone()).collect(),
            limits: inner.config.limits.clone(),
            speed_limits: inner.config.limits.clone(),
            ws: None,
            arm: inner.config.arm_model.clone(),
            start: q0,
            control_hz: inner.config.control_frequency_hz,
            epoch: inner.safety.epoch_id(),
            workspace_revision: inner.workspace_revision,
            power: None,
            static_restricted: false,
            store: store.clone(),
            zero_offsets: inner.joint_zero_offsets.clone(),
            tcp_offset: inner.config.tcp_offset,
            active_tool: inner.config.active_tool.clone(),
        };
        plan_frames(input, &frames).expect("plan replay frames")
    };

    let assert_j7_stale_reject = |res: Result<(), armd::ArmError>, label: &str| {
        match res.expect_err(&format!("{label}: expected 409 J7_FEEDBACK_STALE")) {
            armd::ArmError::RejectedStatic { status: 409, code, .. } => {
                assert_eq!(code, "J7_FEEDBACK_STALE", "{label}: wrong reject code");
            }
            other => panic!("{label}: expected 409 J7_FEEDBACK_STALE, got {other:?}"),
        }
    };

    for owner in [Owner::Legacy, Owner::Executor] {
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        // Place J7 open at -3.0 rad with fresh feedback.
        rig.bus.with(|s| {
            s.motors[6].q = -3.0;
            s.push_all_feedback();
        });
        rig.step();
        rig.inner_mut().commanded_positions[6] = -3.0;
        rig.inner_mut().target_positions[6] = -3.0;

        // 1. Start a `gripper=true` replay while J7 is fresh, run several ticks, then mute J7
        //    past 100 ms (< 250 ms fault): running replay MUST terminate immediately with
        //    `J7_FEEDBACK_STALE` (not silently freeze), emitting ONLY the 0x307 freeze frame!
        let plan_running = make_replay_plan(rig.inner(), true, 0.0);
        let (replay_id, _) = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit replay");
            SupervisorInner::install_replay(admitted, plan_running).expect("install fresh replay")
        };
        for _ in 0..4 {
            rig.step();
            assert!(rig.inner().safety.state().is_operational());
        }
        assert!(
            rig.inner().last_action.as_ref().is_some_and(|a| a.id == replay_id && a.is_running()),
            "{owner:?}: replay should be running before staleness"
        );
        let last_fresh_pos = rig.inner().measured_positions[6];
        assert!(last_fresh_pos < -2.0, "{owner:?}: expected open J7 < -2.0, got {last_fresh_pos}");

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
            "{owner:?}: 115 ms staleness must not prematurely latch 250 ms fault"
        );
        let ended = rig.inner().last_action.as_ref().expect("finished replay action");
        assert_eq!(ended.id, replay_id);
        assert_eq!(ended.state, "failed", "{owner:?}: running gripper=true replay must fail on stale J7");
        assert_eq!(ended.code.as_deref(), Some("J7_FEEDBACK_STALE"));
        assert!(
            rig.inner().active_trajectory.is_none(),
            "{owner:?}: failed replay must clear active_trajectory"
        );
        assert_j7_freeze_frames(
            &j7_pf_frames(&rig.bus.tx_log()),
            last_fresh_pos,
            pf_cur,
            &format!("{owner:?} running gripper=true replay stale termination"),
        );

        // 2. While J7 is stale (> 100 ms, Operational), ALL J7 target producers are refused:
        // (2a) Standalone `install_replay` with `gripper=true` -> 409 J7_FEEDBACK_STALE.
        let plan_standalone = make_replay_plan(rig.inner(), true, 0.0);
        let res_standalone = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit standalone replay");
            SupervisorInner::install_replay(admitted, plan_standalone).map(drop)
        };
        assert_j7_stale_reject(res_standalone, &format!("{owner:?} standalone replay gripper=true"));

        // (2b) Sequence/macro replay (`install_macro_replay`), macro gripper (`start_macro_gripper`),
        //      and macro quintic moving J7 (`install_macro_quintic`) -> ALL 409 J7_FEEDBACK_STALE!
        let ep_now = rig.inner().safety.epoch_id();
        let seq_id = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit sequence macro");
            SupervisorInner::begin_sequence_action(admitted, Some("m3-seq".into()), ep_now)
                .expect("begin sequence macro")
        };
        let plan_macro = make_replay_plan(rig.inner(), true, 0.0);
        let res_macro_replay = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit macro replay");
            SupervisorInner::install_macro_replay(admitted, seq_id, plan_macro).map(drop)
        };
        assert_j7_stale_reject(res_macro_replay, &format!("{owner:?} sequence macro replay gripper=true"));

        let res_macro_grip = {
            let inner = rig.inner_mut();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit macro gripper");
            SupervisorInner::start_macro_gripper(
                admitted,
                seq_id,
                GripperRequest {
                    command: GripperCommand::Close,
                    fraction: None,
                    grasp: false,
                    speed: 0.30,
                    timeout_s: Some(10.0),
                    tag: None,
                },
            )
            .map(drop)
        };
        assert_j7_stale_reject(res_macro_grip, &format!("{owner:?} macro gripper"));

        let res_macro_quintic = {
            let inner = rig.inner_mut();
            let mut q_close = inner.commanded_positions.clone();
            q_close[6] = 0.0;
            let limits = inner.config.limits.clone();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit macro quintic");
            SupervisorInner::install_macro_quintic(admitted, seq_id, q_close, &limits).map(drop)
        };
        assert_j7_stale_reject(res_macro_quintic, &format!("{owner:?} macro quintic moving J7"));

        // Finish the sequence macro cleanly before testing policy + servo.
        rig.inner_mut().finish_macro(seq_id, "cancelled", Some("STOPPED"), None, None, None);

        // (2c) Policy live start (`begin_policy_run(Live)`) while J7 is stale -> 409 J7_FEEDBACK_STALE!
        #[cfg(feature = "policy-runtime")]
        {
            use armd::policy_runtime::{PolicyMode, PolicyRunStart};
            rig.inner_mut().follower = Some("sim".into());
            rig.inner_mut().lease_enabled = true;
            let lease_gen = rig.inner_mut().acquire_lease("m3-policy").expect("lease");
            let ep_pol = rig.inner().safety.epoch_id();
            let res_begin_pol = {
                let inner = rig.inner_mut();
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit policy start");
                SupervisorInner::begin_policy_run(
                    admitted,
                    PolicyRunStart {
                        epoch_id: ep_pol,
                        connection_id: "m3-policy".into(),
                        lease_generation: lease_gen,
                        policy_id: "m3-pol".into(),
                        artifact_digest: "0".repeat(64),
                        backend: "mlp".into(),
                        mode: PolicyMode::Live,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    },
                )
                .map(drop)
            };
            assert_j7_stale_reject(res_begin_pol, &format!("{owner:?} begin_policy_run(Live) while stale"));
            rig.inner_mut().lease_enabled = false;
            rig.inner_mut().follower = None;
        }

        // (2d) Servo attempting a new J7 target (0.0) while stale holds J7 frozen at last_fresh_pos.
        {
            let inner = rig.inner_mut();
            let mut servo_t = inner.commanded_positions.clone();
            servo_t[0] += 0.05;
            servo_t[6] = 0.0;
            let ep_s = inner.safety.epoch_id();
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit servo");
            SupervisorInner::servo(admitted, servo_t, ep_s).expect("servo J1-J6 continues");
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

        // 3. After J7 recovers to fresh feedback, ZERO J7 targets submitted while stale (0.0)
        //    may reach the wire!
        rig.bus.with(|s| {
            s.motors[6].mute_feedback = false;
            s.motors[6].q = last_fresh_pos;
            s.push_all_feedback();
        });
        rig.bus.clear_log();
        for tick in 0..5 {
            rig.step();
            assert!(
                rig.inner().safety.state().is_operational(),
                "{owner:?}: recovery tick {tick} must stay operational: {:?}",
                rig.inner().safety.fault()
            );
        }
        let recovered_j7 = j7_pf_frames(&rig.bus.tx_log());
        assert!(!recovered_j7.is_empty(), "{owner:?}: expected J7 0x307 frames after recovery");
        for f in &recovered_j7 {
            let p = f32::from_le_bytes(f.data[0..4].try_into().unwrap());
            assert!(
                (p - last_fresh_pos).abs() < 1e-2,
                "{owner:?}: stale-admitted J7 target leaked after recovery: wire pos {p} != {last_fresh_pos}"
            );
        }

        // 4. Policy servo frame (`policy_step`) while a live policy run is ALREADY active and J7
        //    goes stale -> MUST reject with `409 J7_FEEDBACK_STALE`, terminate the run, and NEVER
        //    send the stale policy J7 target after J7 recovers!
        #[cfg(feature = "policy-runtime")]
        {
            use armd::policy_runtime::{PolicyMode, PolicyRunStart};
            rig.inner_mut().stop_motion();
            rig.inner_mut().commanded_velocities.fill(0.0);
            rig.inner_mut().safety.mark_motion_finished();
            rig.step();
            rig.inner_mut().follower = Some("sim".into());
            rig.inner_mut().lease_enabled = true;
            let lease_gen = rig.inner_mut().acquire_lease("m3-policy").expect("re-acquire lease");
            let ep_pol = rig.inner().safety.epoch_id();
            let pol_id = {
                let inner = rig.inner_mut();
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit fresh policy");
                SupervisorInner::begin_policy_run(
                    admitted,
                    PolicyRunStart {
                        epoch_id: ep_pol,
                        connection_id: "m3-policy".into(),
                        lease_generation: lease_gen,
                        policy_id: "m3-pol-step".into(),
                        artifact_digest: "0".repeat(64),
                        backend: "mlp".into(),
                        mode: PolicyMode::Live,
                        sim_only: false,
                        max_first_step_rad: None,
                        max_step_rad: None,
                        tag: None,
                        i_am_at_the_arm: false,
                        verified_release_gate: None,
                    },
                )
                .expect("start fresh policy run")
            };
            // J7 goes stale (> 100 ms), then policy sends a frame targeting J7 = last_fresh_pos + 0.05!
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].mute_feedback = true;
            });
            rig.clock.advance(ms(115));
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.step_dt(DT, false);

            let mut pol_target = rig.inner().measured_positions.clone();
            pol_target[6] = (last_fresh_pos + 0.05).min(0.0);
            let res_step = rig.inner_mut().policy_step(pol_id, pol_target, Some(0));
            assert_j7_stale_reject(res_step, &format!("{owner:?} live policy_step while stale"));
            assert!(!rig.inner().policy_run_active(), "{owner:?}: policy run must terminate on J7_FEEDBACK_STALE");
            assert_eq!(
                rig.inner().last_action.as_ref().and_then(|a| a.code.as_deref()),
                Some("J7_FEEDBACK_STALE")
            );

            // Recover J7 and verify the rejected policy J7 target NEVER reaches the wire!
            rig.bus.with(|s| {
                s.motors[6].mute_feedback = false;
                s.motors[6].q = last_fresh_pos;
                s.push_all_feedback();
            });
            rig.bus.clear_log();
            for _ in 0..4 {
                rig.step();
            }
            for f in j7_pf_frames(&rig.bus.tx_log()) {
                let p = f32::from_le_bytes(f.data[0..4].try_into().unwrap());
                assert!(
                    (p - last_fresh_pos).abs() < 1e-2,
                    "{owner:?}: rejected policy J7 target leaked after recovery: wire pos {p} != {last_fresh_pos}"
                );
            }
        }
    }
}

/// R1 architectural restructure regression: ONE single J7 `PosForce` (`0x307`) emitter called
/// once per control tick from the tick epilogue on BOTH owners (Legacy + RT Executor), plus
/// direct-driver verification across EVERY review case:
/// 1. Fenced motion write with J7 precheck stale (> 100 ms) -> 0 MIT frames, exact 1 `0x307` FREEZE frame;
/// 2. Fenced motion write with MIT fence already tripped (fresh AND stale J7) -> 0 MIT frames,
///    exact 1 `0x307` Hold (`vel_raw == 0`) or FREEZE frame;
/// 3. Fenced motion write with MIT fence tripping MID-BATCH -> MIT aborts, exact 1 `0x307` Hold (`vel_raw == 0`) frame;
/// 4. Invalid caller J7 target (`NaN` / sub-quantum `0.005 rad/s`) in stopped hold (direct driver
///    unfenced & fenced + dual-owner) AND operational motion (dual-owner) -> NEVER suppresses J7;
///    exact 1 `0x307` Hold/Stop (`vel_raw == 0`) or FREEZE frame;
/// 5. `send_to_bus == false` (> 500 ms `BUS_LOSS` while torqued) -> 0 J1-J6 frames, exact 1 `0x307` FREEZE frame.
#[test]
fn dual_owner_single_j7_emitter_covers_all_fenced_and_invalid_target_paths() {
    use armd::driver::{ArmDriver, ArmDriverError, DamiaoArmDriver, DamiaoControlMode, JointMode, JointTarget};
    use armd::mit::{MitOwner, MIT_DEADLINE};
    use armd::transport::CanFrame;

    let pf_cur = j7_pf_current_raw(&base_cfg());
    let is_mit_or_arm_cmd = |f: &CanFrame| (1..=6).contains(&f.id) || (0x101..=0x106).contains(&f.id);

    let assert_exact_one_j7 = |log: &[CanFrame], expected_pos: f32, expected_vel: u16, expected_cur: u16, label: &str| {
        let j7 = j7_pf_frames(log);
        assert_eq!(j7.len(), 1, "{label}: expected exact 1 J7 0x307 frame per tick, got {j7:?}");
        let pos = f32::from_le_bytes(j7[0].data[0..4].try_into().unwrap());
        let vel = u16::from_le_bytes([j7[0].data[4], j7[0].data[5]]);
        let cur = u16::from_le_bytes([j7[0].data[6], j7[0].data[7]]);
        assert!((pos - expected_pos).abs() < 1e-2, "{label}: J7 pos {pos} != expected {expected_pos}");
        assert_eq!(vel, expected_vel, "{label}: J7 vel_raw {vel} != expected {expected_vel}");
        assert_eq!(cur, expected_cur, "{label}: J7 cur {cur} != expected {expected_cur}");
    };

    let make_fenced_driver = |j7_start: f32| {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = 0.1 * i as f32;
            }
            s.motors[6].q = j7_start;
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
            .map(|i| JointTarget::mit(if i == 6 { j7_start } else { 0.1 * i as f32 }, 0.0, 12.0, 0.4, 0.0))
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
        (d, bus, clock, hold)
    };

    // === Part A: Direct-driver verification for all 4 review cases ===
    // A1. Fenced motion write: J7 precheck stale (> 100 ms) while J1-J6 fresh -> 0 MIT frames + 1 FREEZE frame.
    {
        let (mut d, bus, clock, mut tgt) = make_fenced_driver(-2.5);
        tgt[6] = JointTarget::position(-0.5);
        bus.with(|s| {
            s.rx.clear();
            s.pending.clear();
            s.motors[6].mute_feedback = true;
        });
        // Keep J1-J6 fresh while aging J7 to 115 ms WITHOUT calling read_joint_states (so fence
        // is NOT yet tripped before write_joint_targets_bounded — hits the J7 precheck stale path!).
        clock.advance(ms(115));
        bus.clear_log();
        d.begin_tx_tick();
        let err = d.write_joint_targets_bounded(&tgt).unwrap_err();
        assert!(matches!(err, ArmDriverError::PosForceFeedbackStale { joint: 6 }), "expected PosForceFeedbackStale, got {err:?}");
        let log = bus.tx_log();
        assert!(!log.iter().any(is_mit_or_arm_cmd), "A1 must send 0 MIT/arm frames: {log:?}");
        assert_exact_one_j7(&log, -2.5, 0, pf_cur, "A1 direct fenced motion precheck stale");
    }

    // A2. Fenced motion write: fence ALREADY tripped before batch (J7 still fresh!) -> 0 MIT frames + 1 Hold frame.
    {
        let (mut d, bus, clock, mut tgt) = make_fenced_driver(-2.5);
        tgt[6] = JointTarget::position(-0.5);
        // Trip fence via J4-only 50 ms outage while J7 stays fresh!
        bus.with(|s| {
            s.rx.clear();
            s.pending.clear();
            s.motors[3].mute_feedback = true;
        });
        clock.advance(ms(50));
        bus.with(|s| {
            for i in [0, 1, 2, 4, 5, 6] {
                s.push_feedback(i);
            }
        });
        let _ = d.read_joint_states();
        assert!(d.mit_fence_trip().is_some(), "J4 outage must trip fence while J7 stays fresh");
        assert!(d.pos_force_feedback_fresh(), "J7 must still be fresh");
        bus.clear_log();
        d.begin_tx_tick();
        let err = d.write_joint_targets_bounded(&tgt).unwrap_err();
        assert!(matches!(err, ArmDriverError::MitFenceTripped(_)), "expected MitFenceTripped, got {err:?}");
        let log = bus.tx_log();
        assert!(!log.iter().any(is_mit_or_arm_cmd), "A2 must send 0 MIT/arm frames: {log:?}");
        assert_exact_one_j7(&log, -2.5, 0, pf_cur, "A2 direct fenced motion fence already tripped (fresh J7)");
    }

    // A3. Fenced motion write: fence trips MID-BATCH during J2 transmit -> MIT aborts + 1 Hold frame.
    {
        let (mut d, bus, clock, mut tgt) = make_fenced_driver(-2.5);
        tgt[6] = JointTarget::position(-0.5);
        // Age mit_fence_last_cmd to 44 ms (< 45 ms MIT deadline so pre-batch fence check passes),
        // while keeping feedback fresh and tick elapsed duration (2 ms) well inside max_duration.
        clock.advance(ms(44));
        bus.with(|s| s.push_all_feedback());
        let _ = d.read_joint_states();
        let clock_mid = clock.clone();
        let tx_count = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let tx_count_cb = tx_count.clone();
        bus.with(|s| {
            s.on_tx = Some(Arc::new(move || {
                // On frame 2 (J2), advance clock by 2 ms (44 + 2 = 46 ms > 45 ms MIT fence) so
                // the fence trips mid-batch before J4 without exhausting tx_budget.max_duration!
                if tx_count_cb.fetch_add(1, Ordering::SeqCst) == 1 {
                    clock_mid.advance(ms(2));
                }
            }));
        });
        bus.clear_log();
        d.begin_tx_tick();
        let err = d.write_joint_targets_bounded(&tgt).unwrap_err();
        assert!(matches!(err, ArmDriverError::MitFenceTripped(_)), "expected mid-batch MitFenceTripped, got {err:?}");
        let log = bus.tx_log();
        assert!(log.iter().any(|f| f.id == 0x101), "A3 should have started batch (J1 sent) before mid-batch trip: {log:?}");
        assert!(!log.iter().any(|f| f.id == 4), "A3 must abort before J4 MIT frame: {log:?}");
        assert_exact_one_j7(&log, -2.5, 0, pf_cur, "A3 direct fenced motion mid-batch fence trip");
    }

    // A4. Stopped-hold writer (`write_estop_hold_bounded`, BOTH unfenced and fenced) with invalid
    //     caller J7 targets (NaN position, Inf velocity, sub-quantum 0.005 velocity): NEVER suppresses J7!
    for fenced in [false, true] {
        for (label, bad_pos, bad_vel) in [
            ("NaN pos", f32::NAN, Some(0.30)),
            ("Inf vel", -0.5, Some(f32::INFINITY)),
            ("sub-quantum vel 0.005", -0.5, Some(0.005)),
        ] {
            let (mut d, bus, _clock, mut hold) = make_fenced_driver(-2.5);
            if !fenced {
                d.set_mit_deadline_fence(None, Duration::ZERO);
            }
            hold[6].position = bad_pos;
            hold[6].velocity = bad_vel;
            bus.clear_log();
            d.begin_tx_tick();
            let res = d.write_estop_hold_bounded(&hold);
            assert!(res.is_ok(), "A4 fenced={fenced} {label}: stopped hold must not fail on invalid caller J7 target: {res:?}");
            assert_exact_one_j7(&bus.tx_log(), -2.5, 0, pf_cur, &format!("A4 direct stopped-hold fenced={fenced} {label}"));
        }
    }

    // === Part B: Dual-owner (Legacy + RT Executor) tick-epilogue verification ===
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

    let setup_mit_rig = |owner: Owner, j7_start: f32| -> DualRig {
        let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
        rig.inner_mut().config.joint_tracking = Some(jt.clone());
        if let RigOwner::Executor { fx, .. } = &mut rig.owner {
            let stops = fx.stops().clone();
            fx.core.attach_stop_requests(stops);
            let gate = fx.core.estop_gate();
            fx.core.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
        }
        rig.inner_mut().commanded_positions[6] = j7_start;
        rig.inner_mut().target_positions[6] = j7_start;
        rig.inner_mut().measured_positions[6] = j7_start;
        rig.bus.with(|s| {
            s.motors[6].q = j7_start;
            s.motors[3].set_reg_u32(armd::protocol::damiao::RID_TIMEOUT, 2000);
            s.immediate_replies = true;
            s.push_all_feedback();
        });
        rig.step();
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
            s.motors[6].q = j7_start;
            s.rx.clear();
            s.pending.clear();
            s.push_all_feedback();
        });
        rig.step();
        assert!((rig.bus.with(|s| s.motors[6].q) - j7_start).abs() < 1e-2);
        rig
    };

    for owner in [Owner::Legacy, Owner::Executor] {
        // B1. Fenced motion tick with J7 precheck stale (> 100 ms) -> 0 MIT frames + exact 1 FREEZE frame.
        {
            let mut rig = setup_mit_rig(owner, -2.5);
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[6].mute_feedback = true;
            });
            rig.clock.advance(ms(115));
            rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            rig.bus.clear_log();
            rig.step_dt(DT, false);
            let log = rig.bus.tx_log();
            assert!(!log.iter().any(is_mit_or_arm_cmd), "{owner:?} B1 sent MIT/arm frame: {log:?}");
            assert_exact_one_j7(&log, -2.5, 0, pf_cur, &format!("{owner:?} B1 fenced motion precheck stale"));
        }

        // B2. Fenced motion tick with fence ALREADY tripped (fresh J7 AND stale J7) -> 0 MIT + exact 1 Hold/Freeze.
        {
            let mut rig = setup_mit_rig(owner, -2.5);
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                s.motors[3].mute_feedback = true;
            });
            rig.clock.advance(ms(50));
            rig.bus.with(|s| for i in [0, 1, 2, 4, 5, 6] { s.push_feedback(i); });
            // Tick 1 trips fence via J4 outage (J7 still fresh at -2.5) -> 0 MIT J4 frames,
            // non-MIT position joints keep holding (B2), + exact 1 Hold frame (vel 0) for J7.
            rig.bus.clear_log();
            rig.step_dt(DT, false);
            let log1 = rig.bus.tx_log();
            assert!(!log1.iter().any(|f| f.id == 4 || f.id == 0x104), "{owner:?} B2a sent MIT J4 frame: {log1:?}");
            assert_exact_one_j7(&log1, -2.5, 0, pf_cur, &format!("{owner:?} B2a fence tripped (fresh J7)"));

            // Tick 2 while MitOwner::Lost and J7 now stale > 100 ms -> 0 MIT J4 frames,
            // non-MIT position joints keep holding (B2), + exact 1 FREEZE frame (vel 0) for J7.
            rig.bus.with(|s| s.motors[6].mute_feedback = true);
            rig.clock.advance(ms(115));
            rig.bus.with(|s| for i in [0, 1, 2, 4, 5] { s.push_feedback(i); });
            rig.bus.clear_log();
            rig.step_dt(DT, false);
            let log2 = rig.bus.tx_log();
            assert!(!log2.iter().any(|f| f.id == 4 || f.id == 0x104), "{owner:?} B2b sent MIT J4 frame: {log2:?}");
            assert_exact_one_j7(&log2, -2.5, 0, pf_cur, &format!("{owner:?} B2b fence already tripped (stale J7)"));
        }

        // B3. Fenced motion tick with fence tripping MID-BATCH -> MIT aborts + exact 1 Hold frame (vel 0).
        {
            let mut rig = setup_mit_rig(owner, -2.5);
            // Age last MIT command to exactly 44 ms (< 45 ms MIT deadline so pre-batch check passes
            // on BOTH Legacy and Executor), refresh feedback, then advance +2 ms during J2 transmit
            // so MIT fence trips mid-batch before J4 while tick wall duration stays within max_duration.
            let last_out = rig.inner().mit.last_output.expect("MIT last_output recorded");
            let now = armd::transport::DriverClock::now(&rig.clock);
            let elapsed = now.saturating_duration_since(last_out);
            if elapsed < ms(44) {
                rig.clock.advance(ms(44) - elapsed);
            }
            let clock_mid = rig.clock.clone();
            let tx_count = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let tx_count_cb = tx_count.clone();
            rig.bus.with(|s| {
                s.push_all_feedback();
                s.on_tx = Some(Arc::new(move || {
                    if tx_count_cb.fetch_add(1, Ordering::SeqCst) == 1 {
                        clock_mid.advance(ms(2));
                    }
                }));
            });
            rig.bus.clear_log();
            rig.step_dt(DT, false);
            let log = rig.bus.tx_log();
            assert!(log.iter().any(|f| f.id == 0x101), "{owner:?} B3 should have started batch before mid-batch trip: {log:?}");
            assert!(!log.iter().any(|f| f.id == 4), "{owner:?} B3 sent J4 MIT frame after mid-batch trip: {log:?}");
            assert_exact_one_j7(&log, -2.5, 0, pf_cur, &format!("{owner:?} B3 mid-batch fence trip"));
        }

        // B4. Invalid caller J7 target on BOTH owners: (a) stopped hold with NaN, (b) operational motion with 0.005 ceiling.
        {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            rig.inner_mut().commanded_positions[6] = -2.5;
            rig.inner_mut().target_positions[6] = -2.5;
            rig.inner_mut().measured_positions[6] = -2.5;
            rig.bus.with(|s| {
                s.motors[6].q = -2.5;
                s.push_all_feedback();
            });
            rig.step();

            // B4a: Operational motion with unrepresentable sub-quantum J7 velocity limit (0.005 rad/s).
            rig.inner_mut().config.limits[6].max_velocity = 0.005;
            rig.inner_mut().config.joint_tracking = None;
            let mut tgt = rig.inner().commanded_positions.clone();
            tgt[6] = -0.5;
            rig.inner_mut().servo_target = Some(tgt);
            rig.inner_mut().last_motion_frame = std::time::Instant::now();
            rig.bus.clear_log();
            rig.step();
            let log_motion = rig.bus.tx_log();
            assert!(
                !log_motion.iter().any(|f| (0x101..=0x106).contains(&f.id)),
                "{owner:?} B4a invalid J7 target sent partial arm frames: {log_motion:?}"
            );
            assert_exact_one_j7(&log_motion, -2.5, 0, pf_cur, &format!("{owner:?} B4a invalid caller J7 target in motion"));
            assert!(rig.inner().safety.state().is_stopped(), "{owner:?} B4a must latch fault");

            // B4b: Stopped hold with NaN in commanded_positions[6] -> NEVER suppresses J7 hold!
            rig.inner_mut().commanded_positions[6] = f32::NAN;
            rig.bus.clear_log();
            rig.step();
            assert_exact_one_j7(&rig.bus.tx_log(), -2.5, 0, pf_cur, &format!("{owner:?} B4b invalid NaN J7 target in stopped hold"));
        }

        // B5. `send_to_bus == false` (> 500 ms BUS_LOSS while still torqued) -> 0 J1-J6 frames, exact 1 FREEZE frame!
        {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            rig.inner_mut().commanded_positions[6] = -2.5;
            rig.inner_mut().target_positions[6] = -2.5;
            rig.inner_mut().measured_positions[6] = -2.5;
            rig.bus.with(|s| {
                s.motors[6].q = -2.5;
                s.push_all_feedback();
            });
            rig.step();
            rig.bus.with(|s| {
                s.rx.clear();
                s.pending.clear();
                for m in &mut s.motors {
                    m.mute_feedback = true;
                }
            });
            rig.clock.advance(ms(550));
            rig.bus.clear_log();
            rig.step_dt(DT, false);
            assert_eq!(rig.inner().safety.fault_code(), Some(FaultCode::BusLoss));
            let log = rig.bus.tx_log();
            assert!(!log.iter().any(is_mit_or_arm_cmd), "{owner:?} B5 BUS_LOSS sent arm frames: {log:?}");
            assert_exact_one_j7(&log, -2.5, 0, pf_cur, &format!("{owner:?} B5 send_to_bus==false (BUS_LOSS) still emits J7 freeze"));
        }
    }
}

/// Round 7 B1 regression: every J7 `PosForceIntent` carries the `(stop_gen, estop_epoch)` stamp
/// at which it was set, and the single J7 emitter treats any `Target` whose stamp is older than
/// the current generation/epoch as `Hold` (measured hold when fresh, freeze when stale), never
/// re-stamping an old `Target` with a newer stop generation.
///
/// Covers:
/// 1. Direct driver `emit_pos_force_j7`: older `stop_gen` (fresh & stale) and older `estop_epoch`
///    degrade `Target` to `Hold`/`Freeze` (`vel_raw == 0` at measured/last-fresh pos).
/// 2. Dual-owner (Legacy + RT Executor, fresh AND stale J7): `Target` set (closing J7 toward 0.0)
///    -> authorized `STOP` arrives mid-arm-write during J2 transmit -> tick applies `authorized_stop`
///    and epilogue runs on that same tick -> emits exact 1 `0x307` Hold/Freeze frame (`vel_raw == 0`
///    at `-2.5`), NEVER the pre-STOP closing `Target`!
#[test]
fn dual_owner_b1_stop_during_arm_write_degrades_prestamped_j7_target_to_hold() {
    use armd::driver::{
        ArmDriver, DamiaoArmDriver, PosForceEmitOutcome, PosForceIntent, PosForceIntentStamp,
    };
    use armd::rt_core::urgent::StopRequests;

    let pf_cur = j7_pf_current_raw(&base_cfg());

    // 1. Direct-driver check: older `stop_gen` and older `estop_epoch` both degrade `Target` -> `Hold`/`Freeze`.
    {
        let clock = MockClock::new();
        let limits = dm_limits();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        bus.with(|s| {
            s.motors[6].q = -2.5;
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
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(limits)
            .unwrap()
            .with_gripper_pos_force(pf_cfg)
            .unwrap();
        drv.read_joint_states().unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        drv.set_torque(true).expect("enable");
        bus.with(|s| {
            s.immediate_replies = false;
            s.motors[6].q = -2.5;
            s.rx.clear();
            s.pending.clear();
            s.push_all_feedback();
        });
        drv.read_joint_states().unwrap();

        // Older stop_gen (0 vs current 1), fresh J7 -> Hold at -2.5 with vel_raw = 0 (NOT closing target 0.0).
        let stale_stop_intent = PosForceIntent::target(
            0.0,
            Some(0.30),
            None,
            PosForceIntentStamp { stop_gen: 0, estop_epoch: 1, lease_gen: 0 },
        );
        let newer_stop_current = PosForceIntentStamp { stop_gen: 1, estop_epoch: 1, lease_gen: 0 };
        bus.clear_log();
        drv.begin_tx_tick();
        let out = drv.emit_pos_force_j7(stale_stop_intent, newer_stop_current).unwrap();
        assert!(matches!(out, PosForceEmitOutcome::Sent { joint: 6, .. }));
        let j7 = j7_pf_frames(&bus.tx_log());
        assert_eq!(j7.len(), 1);
        assert!((f32::from_le_bytes(j7[0].data[0..4].try_into().unwrap()) - (-2.5)).abs() < 1e-2);
        assert_eq!(u16::from_le_bytes([j7[0].data[4], j7[0].data[5]]), 0);

        // Older estop_epoch (1 vs current 2), fresh J7 -> Hold at -2.5 with vel_raw = 0.
        let newer_epoch_current = PosForceIntentStamp { stop_gen: 0, estop_epoch: 2, lease_gen: 0 };
        bus.clear_log();
        drv.begin_tx_tick();
        let out2 = drv.emit_pos_force_j7(stale_stop_intent, newer_epoch_current).unwrap();
        assert!(matches!(out2, PosForceEmitOutcome::Sent { joint: 6, .. }));
        let j7_2 = j7_pf_frames(&bus.tx_log());
        assert_eq!(j7_2.len(), 1);
        assert!((f32::from_le_bytes(j7_2[0].data[0..4].try_into().unwrap()) - (-2.5)).abs() < 1e-2);
        assert_eq!(u16::from_le_bytes([j7_2[0].data[4], j7_2[0].data[5]]), 0);

        // Older stop_gen with STALE J7 (> 100 ms) -> Freeze frame at -2.5 with vel_raw = 0.
        bus.with(|s| {
            s.motors[6].mute_feedback = true;
            s.rx.clear();
            s.pending.clear();
        });
        clock.advance(ms(120));
        bus.clear_log();
        drv.begin_tx_tick();
        let out3 = drv.emit_pos_force_j7(stale_stop_intent, newer_stop_current).unwrap();
        assert!(matches!(out3, PosForceEmitOutcome::Sent { joint: 6, freeze: true, .. }));
        let j7_3 = j7_pf_frames(&bus.tx_log());
        assert_eq!(j7_3.len(), 1);
        assert!((f32::from_le_bytes(j7_3[0].data[0..4].try_into().unwrap()) - (-2.5)).abs() < 1e-2);
        assert_eq!(u16::from_le_bytes([j7_3[0].data[4], j7_3[0].data[5]]), 0);
        assert_eq!(u16::from_le_bytes([j7_3[0].data[6], j7_3[0].data[7]]), pf_cur);
    }

    // 2. Dual-owner (Legacy + RT Executor, BOTH fresh J7 and stale J7):
    //    Closing Target set -> STOP fires mid-arm-write during J2 transmit -> authorized_stop
    //    applies -> epilogue emits exact 1 Hold/Freeze frame (vel_raw == 0 at -2.5), NEVER target!
    for owner in [Owner::Legacy, Owner::Executor] {
        for j7_stale in [false, true] {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            let stops = match &mut rig.owner {
                RigOwner::Legacy(inner) => {
                    let s = StopRequests::new();
                    inner.attach_stop_requests(s.clone());
                    let gate = inner.estop_gate();
                    inner.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
                    s
                }
                RigOwner::Executor { fx, .. } => {
                    let s = fx.stops().clone();
                    fx.core.attach_stop_requests(s.clone());
                    let gate = fx.core.estop_gate();
                    fx.core.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
                    s
                }
            };
            rig.inner_mut().commanded_positions[6] = -2.5;
            rig.inner_mut().target_positions[6] = -2.5;
            rig.inner_mut().measured_positions[6] = -2.5;
            rig.bus.with(|s| {
                s.motors[6].q = -2.5;
                s.push_all_feedback();
            });
            rig.step();

            // Command J7 to close toward 0.0 rad (nonzero velocity -> Target intent).
            {
                let inner = rig.inner_mut();
                let ep = inner.safety.epoch_id();
                let mut goal = inner.commanded_positions.clone();
                goal[6] = 0.0;
                let stamp = inner.current_admission_stamp();
                let admitted = inner.check_admission(stamp).expect("admit close jog");
                SupervisorInner::jog_action(admitted, goal, Some(1.0), Some(ep), "joint_move")
                    .expect("start J7 close motion");
            }
            if j7_stale {
                rig.bus.with(|s| {
                    s.rx.clear();
                    s.pending.clear();
                    s.motors[6].mute_feedback = true;
                });
                rig.clock.advance(ms(115));
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            } else {
                rig.bus.with(|s| s.push_all_feedback());
            }

            // Inject authorized STOP mid-arm-write (on J2 transmit, after Target intent was stamped!).
            let stop_gen_before = rig.inner().current_stop_gen();
            let stops_cb = stops.clone();
            let tx_count = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let tx_count_cb = tx_count.clone();
            rig.bus.with(|s| {
                s.on_tx = Some(Arc::new(move || {
                    if tx_count_cb.fetch_add(1, Ordering::SeqCst) == 1 {
                        let _ = stops_cb.request();
                    }
                }));
            });

            rig.bus.clear_log();
            rig.step_dt(DT, false);
            assert!(
                rig.inner().current_stop_gen() > stop_gen_before,
                "{owner:?} stale={j7_stale}: STOP must have advanced stop_gen"
            );
            assert_eq!(
                stops.current(),
                stops.applied(),
                "{owner:?} stale={j7_stale}: STOP must be applied in the same tick"
            );
            let log = rig.bus.tx_log();
            let j7 = j7_pf_frames(&log);
            assert_eq!(
                j7.len(),
                1,
                "{owner:?} stale={j7_stale}: epilogue must emit exact 1 J7 0x307 hold/freeze frame after mid-write STOP: {log:?}"
            );
            let pos = f32::from_le_bytes(j7[0].data[0..4].try_into().unwrap());
            let vel = u16::from_le_bytes([j7[0].data[4], j7[0].data[5]]);
            let cur = u16::from_le_bytes([j7[0].data[6], j7[0].data[7]]);
            assert!(
                (pos - (-2.5)).abs() < 1e-2,
                "{owner:?} stale={j7_stale}: pre-STOP closing Target leaked after STOP! wire pos={pos} != -2.5"
            );
            assert_eq!(
                vel, 0,
                "{owner:?} stale={j7_stale}: epilogue must emit vel_raw==0 Hold/Freeze after mid-write STOP, got vel_raw={vel}"
            );
            assert_eq!(cur, pf_cur);
        }
    }
}

/// Round-8 B1: a J7 `Target` intent carries `(stop_gen, estop_epoch)` from the A1 `AdmissionStamp`
/// of the command that produced it — never re-stamped at output time and never stamped with
/// `max(local, requested)`. Injecting a STOP right between `mit.rs`'s `urgent_stop_unapplied()`
/// check and intent stamping on BOTH owners (Legacy and RT Executor, fresh and stale J7, plus
/// Legacy without attached `StopRequests`) must emit NO target frame after the STOP — only Hold/Freeze.
#[test]
fn dual_owner_r8_b1_stop_between_pending_check_and_stamping_sends_no_target() {
    use armd::rt_core::urgent::StopRequests;

    let pf_cur = j7_pf_current_raw(&base_cfg());

    // 1. Dual-owner (Legacy + RT Executor, fresh + stale J7) with `StopRequests` injected right
    //    between `mit.rs`'s pending-STOP check and J7 intent stamping.
    for owner in [Owner::Legacy, Owner::Executor] {
        for j7_stale in [false, true] {
            let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
            let stops = match &mut rig.owner {
                RigOwner::Legacy(inner) => {
                    let s = StopRequests::new();
                    inner.attach_stop_requests(s.clone());
                    let gate = inner.estop_gate();
                    inner.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
                    s
                }
                RigOwner::Executor { fx, .. } => {
                    let s = fx.stops().clone();
                    fx.core.attach_stop_requests(s.clone());
                    let gate = fx.core.estop_gate();
                    fx.core.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
                    s
                }
            };
            rig.inner_mut().commanded_positions[6] = -2.5;
            rig.inner_mut().target_positions[6] = -2.5;
            rig.inner_mut().measured_positions[6] = -2.5;
            rig.bus.with(|s| {
                s.motors[6].q = -2.5;
                s.push_all_feedback();
            });
            rig.step();

            // Admit a closing J7 jog at the pre-STOP A1 AdmissionStamp.
            let stop_gen_before = rig.inner().current_stop_gen();
            {
                let inner = rig.inner_mut();
                let ep = inner.safety.epoch_id();
                let mut goal = inner.commanded_positions.clone();
                goal[6] = 0.0;
                let stamp = inner.current_admission_stamp();
                assert_eq!(stamp.stop_gen, stop_gen_before);
                let admitted = inner.check_admission(stamp).expect("admit close jog");
                SupervisorInner::jog_action(admitted, goal, Some(1.0), Some(ep), "joint_move")
                    .expect("start J7 close motion");
            }
            if j7_stale {
                rig.bus.with(|s| {
                    s.rx.clear();
                    s.pending.clear();
                    s.motors[6].mute_feedback = true;
                });
                rig.clock.advance(ms(115));
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            } else {
                rig.bus.with(|s| s.push_all_feedback());
            }

            // Inject STOP right between `if self.urgent_stop_unapplied()` and J7 intent stamping.
            // Under the old code (`max(local, requested)` at stamping time), this re-stamped the
            // closing Target with the NEW stop_gen so the epilogue transmitted a closing Target!
            let fired = Arc::new(std::sync::atomic::AtomicBool::new(false));
            let fired_cb = fired.clone();
            let stops_cb = stops.clone();
            rig.inner_mut().post_stop_check_hook = Some(Arc::new(move || {
                if !fired_cb.swap(true, Ordering::SeqCst) {
                    let _ = stops_cb.request();
                }
            }));

            rig.bus.clear_log();
            rig.step_dt(DT, false);
            rig.inner_mut().post_stop_check_hook = None;

            assert!(fired.load(Ordering::SeqCst), "{owner:?} stale={j7_stale}: stop hook did not fire");
            assert!(
                rig.inner().current_stop_gen() > stop_gen_before,
                "{owner:?} stale={j7_stale}: STOP must advance stop_gen"
            );
            assert_eq!(
                stops.current(),
                stops.applied(),
                "{owner:?} stale={j7_stale}: STOP must be applied in the same tick"
            );

            let log = rig.bus.tx_log();
            let j7 = j7_pf_frames(&log);
            assert_eq!(
                j7.len(),
                1,
                "{owner:?} stale={j7_stale}: expected exact 1 J7 Hold/Freeze frame after STOP: {log:?}"
            );
            let pos = f32::from_le_bytes(j7[0].data[0..4].try_into().unwrap());
            let vel = u16::from_le_bytes([j7[0].data[4], j7[0].data[5]]);
            let cur = u16::from_le_bytes([j7[0].data[6], j7[0].data[7]]);
            assert!(
                (pos - (-2.5)).abs() < 1e-2,
                "{owner:?} stale={j7_stale}: pre-STOP closing Target leaked! pos={pos} != -2.5"
            );
            assert_eq!(
                vel, 0,
                "{owner:?} stale={j7_stale}: STOP must degrade Target to vel_raw==0 Hold/Freeze, got {vel}"
            );
            assert_eq!(cur, pf_cur);

            // Next tick with no new admission must STILL emit Hold/Freeze (never a Target).
            rig.bus.clear_log();
            if j7_stale {
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            } else {
                rig.bus.with(|s| s.push_all_feedback());
            }
            rig.step_dt(DT, false);
            let j7_next = j7_pf_frames(&rig.bus.tx_log());
            assert_eq!(j7_next.len(), 1, "{owner:?} stale={j7_stale}: follow-up tick must emit 1 Hold/Freeze");
            assert_eq!(
                u16::from_le_bytes([j7_next[0].data[4], j7_next[0].data[5]]),
                0,
                "{owner:?} stale={j7_stale}: follow-up tick without new admission must stay Hold/Freeze"
            );
        }
    }

    // 2. Legacy owner WITHOUT attached `StopRequests`: `stop_gen` advances between the pending-STOP
    //    check and J7 intent stamping -> admission stamp (0) != epilogue current_stamp (1) -> Hold!
    {
        let mut rig = DualRig::new_pos_force(Owner::Legacy, base_cfg(), None);
        rig.inner_mut().commanded_positions[6] = -2.5;
        rig.inner_mut().target_positions[6] = -2.5;
        rig.inner_mut().measured_positions[6] = -2.5;
        rig.bus.with(|s| {
            s.motors[6].q = -2.5;
            s.push_all_feedback();
        });
        rig.step();

        let stop_gen_arc = rig.inner().stop_gen.clone();
        let stop_gen_before = rig.inner().current_stop_gen();
        {
            let inner = rig.inner_mut();
            let ep = inner.safety.epoch_id();
            let mut goal = inner.commanded_positions.clone();
            goal[6] = 0.0;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).expect("admit close jog");
            SupervisorInner::jog_action(admitted, goal, Some(1.0), Some(ep), "joint_move")
                .expect("start J7 close motion");
        }
        rig.bus.with(|s| s.push_all_feedback());

        let fired = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let fired_cb = fired.clone();
        rig.inner_mut().post_stop_check_hook = Some(Arc::new(move || {
            if !fired_cb.swap(true, Ordering::SeqCst) {
                stop_gen_arc.fetch_add(1, Ordering::SeqCst);
            }
        }));

        rig.bus.clear_log();
        rig.step_dt(DT, false);
        rig.inner_mut().post_stop_check_hook = None;

        assert!(fired.load(Ordering::SeqCst));
        assert_eq!(rig.inner().current_stop_gen(), stop_gen_before + 1);
        let log = rig.bus.tx_log();
        let j7 = j7_pf_frames(&log);
        assert_eq!(j7.len(), 1, "Legacy local stop_gen advance must emit 1 Hold: {log:?}");
        let pos = f32::from_le_bytes(j7[0].data[0..4].try_into().unwrap());
        let vel = u16::from_le_bytes([j7[0].data[4], j7[0].data[5]]);
        assert!((pos - (-2.5)).abs() < 1e-2, "pre-STOP target leaked on Legacy: pos={pos}");
        assert_eq!(vel, 0, "Legacy local stop_gen advance must degrade Target to vel_raw==0 Hold");
    }
}

/// Round-8 M2: transmit priority is by CHANGE, not by joint:
/// 1. Motion -> stop / hold / freeze for ANY joint including J7 (oldest pending first, round-robin).
/// 2. Motion targets.
/// 3. Re-sends of an unchanged hold.
/// 4. J7 `0xCC` refresh and other reads.
///
/// Asserts that a J7 stop or freeze superseding a closing command transmits within
/// `N = ceil(joints / max_frames)` ticks for `max_frames = 1, 2, 6`, with six fresh arm joints,
/// on BOTH owners (Legacy and RT Executor).
#[test]
fn dual_owner_r8_m2_tx_priority_by_change_class1_j7_within_ceil_bound_1_2_6() {
    let pf_cur = j7_pf_current_raw(&base_cfg());
    let joints = 7usize;

    for owner in [Owner::Legacy, Owner::Executor] {
        for max_frames in [1usize, 2, 6] {
            let bound_ticks = joints.div_ceil(max_frames);

            // (a) STOP / E-stop superseding active motion (all 6 arm joints moving + J7 closing):
            //     ALL 7 joints are Class 1 -> ALL 7 (including J7 vel_raw == 0 hold) must reach
            //     the bus within `bound_ticks = ceil(7 / max_frames)`, with 0 Class-4 0xCC frames.
            {
                let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
                rig.inner_mut().commanded_positions[6] = -2.5;
                rig.inner_mut().target_positions[6] = -2.5;
                rig.inner_mut().measured_positions[6] = -2.5;
                rig.bus.with(|s| {
                    s.motors[6].q = -2.5;
                    s.push_all_feedback();
                });
                rig.step();

                // Admit a 7-joint jog (J1-J6 moving + J7 closing toward 0.0 rad) and run 1 tick
                // so all 7 motors are executing motion on the wire (`vel_raw > 0` on J7).
                {
                    let inner = rig.inner_mut();
                    let ep = inner.safety.epoch_id();
                    let mut goal = inner.commanded_positions.clone();
                    for g in goal.iter_mut().take(6) {
                        *g += 0.25;
                    }
                    goal[6] = 0.0;
                    let stamp = inner.current_admission_stamp();
                    let admitted = inner.check_admission(stamp).expect("admit 7-joint move");
                    SupervisorInner::jog_action(admitted, goal, Some(1.0), Some(ep), "joint_move")
                        .expect("start 7-joint close move");
                }
                rig.bus.clear_log();
                rig.bus.with(|s| s.push_all_feedback());
                rig.step_dt(DT, false);
                let pre_j7 = j7_pf_frames(&rig.bus.tx_log());
                assert_eq!(pre_j7.len(), 1, "{owner:?} max_frames={max_frames}: expected closing J7 frame");
                assert!(
                    u16::from_le_bytes([pre_j7[0].data[4], pre_j7[0].data[5]]) > 0,
                    "{owner:?} max_frames={max_frames}: J7 must be executing closing motion before STOP"
                );

                // Tighten TX budget to `max_frames` and latch E-stop (all 7 joints -> Class 1).
                rig.inner_mut()
                    .driver
                    .as_mut()
                    .unwrap()
                    .write()
                    .unwrap()
                    .tx_mut().set_tx_budget(TxBudget {
                        max_frames,
                        max_duration: ms(10),
                        frame_max_age: ms(45),
                    });
                rig.inner_mut().apply_stop_policy(armd::StopPolicy::EStopLatch);

                let mut seen_arm = std::collections::BTreeSet::new();
                let mut j7_stop_tick: Option<usize> = None;
                for tick in 1..=bound_ticks {
                    rig.bus.clear_log();
                    rig.bus.with(|s| s.push_all_feedback());
                    rig.step_dt(DT, false);
                    let log = rig.bus.tx_log();
                    assert!(
                        log.len() <= max_frames,
                        "{owner:?} max_frames={max_frames} tick={tick}: exceeded budget: {log:?}"
                    );
                    assert!(
                        j7_refresh_frames(&log).is_empty(),
                        "{owner:?} max_frames={max_frames} tick={tick}: Class-4 0xCC stole slot: {log:?}"
                    );
                    for id in 1u32..=6 {
                        if log.iter().any(|f| f.id == 0x100 + id) {
                            seen_arm.insert(id);
                        }
                    }
                    let j7 = j7_pf_frames(&log);
                    if !j7.is_empty() {
                        assert_eq!(
                            u16::from_le_bytes([j7[0].data[4], j7[0].data[5]]),
                            0,
                            "{owner:?} max_frames={max_frames} tick={tick}: J7 stop frame must have vel_raw == 0"
                        );
                        assert_eq!(u16::from_le_bytes([j7[0].data[6], j7[0].data[7]]), pf_cur);
                        j7_stop_tick.get_or_insert(tick);
                    }
                }
                assert_eq!(
                    seen_arm,
                    (1u32..=6).collect(),
                    "{owner:?} max_frames={max_frames}: all 6 fresh arm joints must receive Class-1 holds within {bound_ticks} ticks"
                );
                assert!(
                    j7_stop_tick.is_some_and(|t| t <= bound_ticks),
                    "{owner:?} max_frames={max_frames}: J7 Class-1 stop must transmit within ceil(7/{max_frames})={bound_ticks} ticks, got {j7_stop_tick:?}"
                );
            }

            // (b) J7 stale freeze superseding a closing command while 6 fresh arm joints continue
            //     moving (Class 1 J7 freeze > Class 2 arm motion targets): J7 freeze transmits on
            //     Tick 1 (strictly <= ceil(7 / max_frames)), then on Tick 2 J7 unchanged freeze is
            //     Class 3 < Class 2 so arm motion targets run ahead of J7 re-sends!
            {
                let mut rig = DualRig::new_pos_force(owner, base_cfg(), None);
                rig.inner_mut().commanded_positions[6] = -2.5;
                rig.inner_mut().target_positions[6] = -2.5;
                rig.inner_mut().measured_positions[6] = -2.5;
                rig.bus.with(|s| {
                    s.motors[6].q = -2.5;
                    s.push_all_feedback();
                });
                rig.step();

                {
                    let inner = rig.inner_mut();
                    let ep = inner.safety.epoch_id();
                    let mut goal = inner.commanded_positions.clone();
                    for g in goal.iter_mut().take(6) {
                        *g += 0.25;
                    }
                    goal[6] = 0.0;
                    let stamp = inner.current_admission_stamp();
                    let admitted = inner.check_admission(stamp).expect("admit close move");
                    SupervisorInner::jog_action(admitted, goal, Some(1.0), Some(ep), "joint_move")
                        .expect("start close move");
                }
                rig.bus.clear_log();
                rig.bus.with(|s| s.push_all_feedback());
                rig.step_dt(DT, false);
                let last_fresh_j7 = rig.inner().measured_positions[6];
                let pre_j7 = j7_pf_frames(&rig.bus.tx_log());
                assert_eq!(pre_j7.len(), 1);
                assert!(u16::from_le_bytes([pre_j7[0].data[4], pre_j7[0].data[5]]) > 0);

                // Mute J7 past 100 ms while keeping all 6 arm joints fresh, and set budget = max_frames.
                rig.bus.with(|s| {
                    s.rx.clear();
                    s.pending.clear();
                    s.motors[6].mute_feedback = true;
                });
                rig.clock.advance(ms(115));
                rig.inner_mut()
                    .driver
                    .as_mut()
                    .unwrap()
                    .write()
                    .unwrap()
                    .tx_mut().set_tx_budget(TxBudget {
                        max_frames,
                        max_duration: ms(10),
                        frame_max_age: ms(45),
                    });

                // Tick 1: Class-1 J7 freeze MUST preempt Class-2 arm motion targets on Tick 1!
                rig.bus.clear_log();
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
                rig.step_dt(DT, false);
                let t1 = rig.bus.tx_log();
                assert!(t1.len() <= max_frames, "{owner:?} max_frames={max_frames}: tick 1 over budget: {t1:?}");
                assert_j7_freeze_frames(
                    &j7_pf_frames(&t1),
                    last_fresh_j7,
                    pf_cur,
                    &format!("{owner:?} max_frames={max_frames} Class-1 J7 freeze over Class-2 motion"),
                );
                assert!(
                    j7_refresh_frames(&t1).is_empty(),
                    "{owner:?} max_frames={max_frames}: Class-4 0xCC must not steal a slot: {t1:?}"
                );

                // Tick 2: J7's unchanged freeze is now Class 3 < Class 2 -> all `max_frames` slots
                // go to Class-2 arm motion targets (0 J7 unchanged freeze re-sends, 0 Class-4 0xCC)!
                rig.bus.clear_log();
                rig.bus.with(|s| for i in 0..6 { s.push_feedback(i); });
                rig.step_dt(DT, false);
                let t2 = rig.bus.tx_log();
                let arm_t2 = t2.iter().filter(|f| (0x101..=0x106).contains(&f.id)).count();
                assert_eq!(
                    arm_t2, max_frames,
                    "{owner:?} max_frames={max_frames}: Class-2 arm motion must take all {max_frames} slots over Class-3 unchanged freeze: {t2:?}"
                );
                assert!(
                    j7_pf_frames(&t2).is_empty(),
                    "{owner:?} max_frames={max_frames}: Class-3 unchanged J7 freeze must not preempt Class-2 arm motion: {t2:?}"
                );
                assert!(
                    j7_refresh_frames(&t2).is_empty(),
                    "{owner:?} max_frames={max_frames}: Class-4 0xCC must not steal a Class-2 slot: {t2:?}"
                );
            }
        }
    }
}
