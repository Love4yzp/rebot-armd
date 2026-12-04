
#[test]
fn shrinker_minimizes_spans_channels_and_timestamps() {
    let cfg = single_arm_config(7);
    let mut noisy = Vec::new();
    let mut t = 500_000u64;
    for i in 0..20u64 {
        t += 50_000;
        noisy.push(Event::Release { now_us: t });
        noisy.push(Event::CausalSample(sample_at((i % 7) as u8, i + 1, t, 0.0)));
    }
    t += 200_000;
    noisy.push(Event::EnableStart {
        group: 0,
        now_us: t,
        enable_deadline_us: None,
    });
    t += 50_000;
    noisy.push(Event::Release { now_us: t });
    t += 50_000;
    noisy.push(Event::Stop {
        groups: GroupMask::bit(0),
        kind: StopKind::EStop,
        now_us: t,
    });
    for i in 0..5u64 {
        t += 30_000;
        noisy.push(Event::Release { now_us: t });
        noisy.push(Event::CausalSample(sample_at((i % 7) as u8, 100 + i, t, 0.0)));
    }

    let predicate = |c: TorqueConfig, evs: &[Event]| -> bool {
        let Ok(mut s) = TorqueState::new(c) else {
            return false;
        };
        for &ev in evs {
            step(&mut s, ev);
            if s.groups[0].drive_state == DriveState::FailedHold {
                return true;
            }
        }
        false
    };
    assert!(predicate(cfg, &noisy));

    let (min_cfg, min_trace) = shrink_trace(cfg, &noisy, predicate);
    assert_eq!(min_cfg.channel_count, 1);
    assert_eq!(min_trace.len(), 2);
    assert_eq!(event_now_us(&min_trace[0]), 0);
    assert_eq!(event_now_us(&min_trace[1]), 0);

    // m1: Round-trip serialized minimized fixture through JSON cleanly
    let fx = RegressionFixture {
        name: "shrunk_roundtrip".into(),
        description: "roundtrip test".into(),
        topology: FixtureTopology::SingleArm {
            joints: min_cfg.channel_count,
            poison_silence_us: 0,
            damping_duration_us: 0,
            impedance_mode: false,
        },
        events: min_trace,
        step_checks: Vec::new(),
        expected_group_intents: vec![TorqueIntent::On],
        expected_group_states: vec![DriveState::FailedHold],
    };
    let json = serde_json::to_string_pretty(&fx).expect("fixture must serialize");
    let parsed: RegressionFixture = serde_json::from_str(&json).expect("fixture must deserialize");
    assert!(predicate(parsed.topology.build(), &parsed.events));
}

#[test]
fn replay_regression_fixtures_from_disk() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/torque_reducer");
    let mut files: Vec<_> = fs::read_dir(&dir)
        .expect("tests/fixtures/torque_reducer directory must exist")
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("json"))
        .collect();
    files.sort();
    assert!(
        files.len() >= 7,
        "expected >= 7 regression fixtures in {}, found {}",
        dir.display(),
        files.len()
    );

    for path in files {
        let raw = fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("failed to read {}: {e}", path.display()));
        let fx: RegressionFixture = serde_json::from_str(&raw)
            .unwrap_or_else(|e| panic!("failed to parse {}: {e}", path.display()));
        let mut s = TorqueState::new(fx.topology.build())
            .unwrap_or_else(|e| panic!("invalid config in {}: {e:?}", fx.name));
        for (i, &ev) in fx.events.iter().enumerate() {
            let prev = s;
            let actions = step(&mut s, ev);
            assert_priority_order(&s, &actions);
            if let Err(v) = check_invariants(&s, &prev, &ev, &actions) {
                panic!("fixture {} violated invariant at step {i}: {v:?}", fx.name);
            }
            // M16: Enforce event-indexed step assertions
            for chk in fx.step_checks.iter().filter(|c| c.step == i) {
                assert_eq!(
                    s.groups[chk.group].torque_intent, chk.expect_intent,
                    "fixture {} step {i} group {} intent mismatch",
                    fx.name, chk.group
                );
                assert_eq!(
                    s.groups[chk.group].drive_state, chk.expect_state,
                    "fixture {} step {i} group {} state mismatch",
                    fx.name, chk.group
                );
                assert_eq!(
                    actions.disable_for(chk.group as u8).is_some(),
                    chk.expect_disable,
                    "fixture {} step {i} group {} disable mismatch",
                    fx.name, chk.group
                );
                if let Some(exp_hold) = chk.expect_hold_ch0 {
                    assert_eq!(
                        actions.hold_for(0).is_some(),
                        exp_hold,
                        "fixture {} step {i} hold ch0 mismatch",
                        fx.name
                    );
                }
                if let Some(exp_partial) = chk.expect_completion_partial {
                    let comp = actions
                        .completion_for(chk.group as u8)
                        .unwrap_or_else(|| panic!("fixture {} step {i} expected completion", fx.name));
                    assert_eq!(comp.partial_or_ambiguous, exp_partial);
                }
            }
        }
        for (g, &exp_intent) in fx.expected_group_intents.iter().enumerate() {
            assert_eq!(
                s.groups[g].torque_intent, exp_intent,
                "fixture {} group {g} intent mismatch",
                fx.name
            );
        }
        for (g, &exp_state) in fx.expected_group_states.iter().enumerate() {
            assert_eq!(
                s.groups[g].drive_state, exp_state,
                "fixture {} group {g} drive_state mismatch",
                fx.name
            );
        }
    }
}

// =========================================================================
// 6. Zero-Allocation Test on step(), is_disable_authorized(), and check_invariants()
// =========================================================================

#[test]
fn step_and_check_invariants_zero_alloc_under_timed_alloc() {
    time_this_thread();

    // Positive control proving TimedAlloc is installed and counting on this thread.
    let before_ctrl = snapshot_counts();
    let boxed = std::hint::black_box(Box::new(0xDEAD_BEEFu64));
    drop(boxed);
    let ctrl_delta = snapshot_counts().delta_since(before_ctrl);
    assert!(
        ctrl_delta.alloc >= 1 && ctrl_delta.dealloc >= 1,
        "positive control failed: TimedAlloc did not observe Box alloc/dealloc: {ctrl_delta:?}"
    );

    let cfg = TorqueConfig::arm_plus_underactuated_hand();
    let mut state = TorqueState::new(cfg).unwrap();

    let events: [Event; 23] = [
        Event::ModeVerified {
            channel: 0,
            mode: ControlMode::PositionVelocity,
            now_us: 1_000,
        },
        Event::TimeoutReadback {
            channel: 0,
            timeout_reg: 900,
            now_us: 1_500,
        },
        Event::EnableStart {
            group: 0,
            now_us: 2_000,
            enable_deadline_us: None,
        },
        Event::HandshakeResult {
            group: 0,
            attempt_id: 1,
            now_us: 5_000,
            confirmed_mask: ChannelMask::from_count(6),
            outcome: HandshakeOutcome::Pending,
        },
        Event::CausalSample(sample_at(0, 1, 10_000, 0.0)),
        Event::Release { now_us: 20_000 },
        Event::MotionCommand {
            group: 0,
            channels: ChannelMask::from_count(6),
            now_us: 21_000,
        },
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Motion,
            0,
            0,
            22_000,
            22_000,
            ChannelMask::from_count(6),
            MotorWriteOutcome::Sent,
        )),
        Event::GraspStateUpdate {
            channel: 6,
            setpoint_rad: -0.5,
            force_limit_raw: Some(200),
            now_us: 23_000,
        },
        Event::Stop {
            groups: GroupMask::bit(0),
            kind: StopKind::Stop,
            now_us: 25_000,
        },
        Event::Release { now_us: 40_000 },
        Event::DisableRequest {
            group: 0,
            now_us: 45_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Hold,
            0,
            1,
            46_000,
            46_000,
            ChannelMask::from_count(6),
            MotorWriteOutcome::Sent,
        )),
        Event::SerialTimeout {
            device: 1,
            now_us: 47_000,
        },
        Event::MitOwnershipChange {
            group: 1,
            channels: ChannelMask::bit(6),
            target_mode: ControlMode::PositionForce,
            device_wide: true,
            now_us: 48_000,
        },
        Event::BusLoss {
            device: 1,
            now_us: 50_000,
        },
        Event::FaultClear {
            groups: GroupMask::bit(1),
            now_us: 55_000,
        },
        Event::Thermal {
            channel: 0,
            temperature_c: 62.0,
            now_us: 60_000,
        },
        Event::Thermal {
            channel: 0,
            temperature_c: 75.0,
            now_us: 65_000,
        },
        Event::ParkAccepted {
            group: 0,
            park_id: 2,
            now_us: 68_000,
        },
        Event::ParkSettled {
            group: 0,
            park_id: 2,
            succeeded: false,
            now_us: 70_000,
        },
        Event::Panic {
            tier: PanicTier::WorkerPanic { thread_tag: 2 },
            now_us: 75_000,
        },
        Event::ProcessExit { now_us: 80_000 },
    ];

    let before = snapshot_counts();
    let mut visited = 0u64;
    for round in 0..10u64 {
        let mut s = state;
        for &base_ev in &events {
            let mut ev = base_ev;
            set_event_now_us(&mut ev, event_now_us(&base_ev) + round * 100 * US_PER_MS);
            let prev = s;
            let actions = step(&mut s, ev);
            assert!(check_invariants(&s, &prev, &ev, &actions).is_ok());
            let _ = std::hint::black_box(is_disable_authorized(&s, 0, 1, s.now_us));
            actions.visit_by_priority(&s, |_a| {
                visited += 1;
            });
        }
        state = s;
    }
    let delta = snapshot_counts().delta_since(before);
    assert!(visited > 0);
    assert_eq!(
        delta,
        AllocCounts::ZERO,
        "step() / is_disable_authorized() / check_invariants() MUST perform zero heap ops, got {delta:?}"
    );
}

#[test]
fn transition_wake_pre_tx_cancel_idempotent_enable_continuous_k3_and_orphan_expiry() {
    // 1. Pre-TX enable cancel transitions ReadyToSwitchOn -> SwitchOnDisabled ONLY when zero
    //    enable writes were sent and zero channels were confirmed; once any enable write is sent
    //    (or when starting from OperationEnabled), cancel MUST fail closed into FailedHold.
    let mut s = TorqueState::new(single_arm_config(2)).unwrap();
    checked_step(&mut s, Event::Release { now_us: 1_000 });
    let en0 = checked_step(&mut s, Event::EnableStart { group: 0, now_us: 1_000, enable_deadline_us: None });
    let att0 = en0.enable_for(0).expect("enable starts").attempt_id;
    assert_eq!(s.groups[0].drive_state, DriveState::ReadyToSwitchOn);

    // Duplicate EnableStart while already ReadyToSwitchOn still refuses AlreadyEnabled.
    let dup_en = checked_step(&mut s, Event::EnableStart { group: 0, now_us: 1_500, enable_deadline_us: None });
    assert_eq!(
        dup_en.refusal_for(0).map(|r| r.code),
        Some(RefusalCode::AlreadyEnabled)
    );

    // Pre-TX cancel before any enable wire write cleanly returns to SwitchOnDisabled / Off.
    checked_step(
        &mut s,
        Event::EnableCancelledPreTx {
            group: 0,
            attempt_id: att0,
            now_us: 2_000,
        },
    );
    assert_eq!(s.groups[0].drive_state, DriveState::SwitchOnDisabled);
    assert_eq!(s.groups[0].torque_intent, TorqueIntent::Off);

    // After any enable write is sent (`Sent`), EnableCancelledPreTx MUST enter FailedHold.
    let en1 = checked_step(&mut s, Event::EnableStart { group: 0, now_us: 3_000, enable_deadline_us: None });
    let att1 = en1.enable_for(0).expect("second enable starts").attempt_id;
    let gen1 = s.groups[0].stop_generation;
    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Enable,
            att1,
            gen1,
            3_500,
            3_500,
            ChannelMask::bit(0),
            MotorWriteOutcome::Sent,
        )),
    );
    checked_step(
        &mut s,
        Event::EnableCancelledPreTx {
            group: 0,
            attempt_id: att1,
            now_us: 4_000,
        },
    );
    assert_eq!(s.groups[0].drive_state, DriveState::FailedHold);
    assert_eq!(s.groups[0].torque_intent, TorqueIntent::On);

    // 2. Idempotent EnableStart while OperationEnabled succeeds and sets any_write_sent = true.
    let mut s2 = TorqueState::new(single_arm_config(2)).unwrap();
    enable_group_clean(&mut s2, 0, 10_000);
    assert_eq!(s2.groups[0].drive_state, DriveState::OperationEnabled);
    let idem = checked_step(&mut s2, Event::EnableStart { group: 0, now_us: 20_000, enable_deadline_us: None });
    let idem_att = idem
        .enable_for(0)
        .expect("idempotent EnableStart from OperationEnabled must be accepted")
        .attempt_id;
    assert!(s2.groups[0].enable_tx.unwrap().any_write_sent);
    checked_step(
        &mut s2,
        Event::HandshakeResult {
            group: 0,
            attempt_id: idem_att,
            now_us: 21_000,
            confirmed_mask: ChannelMask::from_count(2),
            outcome: HandshakeOutcome::Confirmed,
        },
    );
    assert_eq!(s2.groups[0].drive_state, DriveState::OperationEnabled);

    // 3. Continuous K=3 rest-window accumulation before DisableRequest authorizes immediately,
    //    and TransitionWake advances Repeat 2 & 3 at +20ms without bumping current_release_id.
    let mut sid = 100u64;
    for k in 0..3u64 {
        let t = 50_000 + k * 15_000;
        checked_step(&mut s2, Event::Release { now_us: t });
        for c in 0..2u8 {
            sid += 1;
            checked_step(&mut s2, Event::CausalSample(sample_at(c, sid, t, 0.0)));
        }
    }
    let rel_before_wake = s2.current_release_id;
    let dreq = checked_step(
        &mut s2,
        Event::DisableRequest {
            group: 0,
            now_us: 80_500,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    let d1 = dreq
        .disable_for(0)
        .expect("pre-existing valid K=3 window must authorize DisableRequest immediately");
    assert_eq!(d1.repeat_index, 0);
    checked_step(
        &mut s2,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::DisableRequested,
            d1.dispatch_id,
            d1.generation,
            81_000,
            81_000,
            d1.recipients,
            MotorWriteOutcome::Sent,
        )),
    );
    // Sub-release TransitionWake at +20 ms emits Repeat 2 WITHOUT incrementing release_id.
    let w2 = checked_step(&mut s2, Event::TransitionWake { now_us: 101_000 });
    assert_eq!(s2.current_release_id, rel_before_wake);
    let d2 = w2
        .disable_for(0)
        .expect("TransitionWake must emit Repeat 2 at +20 ms");
    assert_eq!(d2.repeat_index, 1);
    checked_step(
        &mut s2,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::DisableRequested,
            d2.dispatch_id,
            d2.generation,
            101_500,
            101_500,
            d2.recipients,
            MotorWriteOutcome::Sent,
        )),
    );
    // Repeat 3 emitted on TransitionWake, but simulate lost WriteResult -> orphaned dispatch.
    let w3 = checked_step(&mut s2, Event::TransitionWake { now_us: 121_500 });
    let d3 = w3
        .disable_for(0)
        .expect("TransitionWake must emit Repeat 3 at +20 ms");
    assert_eq!(d3.repeat_index, 2);

    // Before deadline, EnableStart is still fenced with DisableInProgress.
    let fenced_en = checked_step(&mut s2, Event::EnableStart { group: 0, now_us: 200_000, enable_deadline_us: None });
    assert_eq!(
        fenced_en.refusal_for(0).map(|r| r.code),
        Some(RefusalCode::DisableInProgress)
    );

    // Once deadline expires, Release/TransitionWake finishes tx AND clears orphaned dispatch,
    // allowing the next cycle's EnableStart to succeed cleanly.
    checked_step(
        &mut s2,
        Event::TransitionWake {
            now_us: d3.deadline_us + 1_000,
        },
    );
    assert!(s2.groups[0].disable_tx.is_none());
    assert!(s2.groups[0].pending_disable_dispatch.is_none());
    let next_en = checked_step(
        &mut s2,
        Event::EnableStart {
            group: 0,
            now_us: d3.deadline_us + 2_000,
            enable_deadline_us: None,
        },
    );
    assert!(
        next_en.enable_for(0).is_some(),
        "next cycle EnableStart must succeed after orphaned dispatch expires"
    );
}
