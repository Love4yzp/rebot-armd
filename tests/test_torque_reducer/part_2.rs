
#[test]
fn contention_escalation_once_per_release_m10_and_shared_bus_m14() {
    let mut cfg = TorqueConfig::arm_plus_underactuated_hand();
    // Put both devices on bus 0 with matching shared-bus quotas (M14)
    cfg.devices[1].bus_id = 0;
    cfg.devices[1].tx_quota_per_release = cfg.devices[0].tx_quota_per_release;
    cfg.devices[1].reserved_safety_tx = cfg.devices[0].reserved_safety_tx;
    let mut s = TorqueState::new(cfg).unwrap();
    enable_group_clean(&mut s, 0, 1_000);
    checked_step(
        &mut s,
        Event::Stop {
            groups: GroupMask::bit(0),
            kind: StopKind::Stop,
            now_us: 2_000,
        },
    );

    // M10: 30 LockContended callbacks inside ONE release count as ONLY 1 skipped release!
    let mut t = 20_000u64;
    checked_step(&mut s, Event::Release { now_us: t });
    for _ in 0..30 {
        checked_step(
            &mut s,
            Event::WriteResult(WriteResult::uniform(
                0,
                0,
                WriteKind::Hold,
                0,
                1,
                t,
                t,
                ChannelMask::from_count(6),
                MotorWriteOutcome::LockContended,
            )),
        );
    }
    // Unrelated successful Refresh MUST NOT reset hold contention count (M10)!
    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Refresh,
            0,
            1,
            t + 500,
            t + 500,
            ChannelMask::bit(0),
            MotorWriteOutcome::Sent,
        )),
    );
    t += 20_000;
    checked_step(&mut s, Event::Release { now_us: t });
    assert_eq!(s.devices[0].consecutive_contention_skips, 1);

    // 23 more contended releases -> total 24, still NOT escalated
    for _ in 0..23 {
        checked_step(
            &mut s,
            Event::WriteResult(WriteResult::uniform(
                0,
                0,
                WriteKind::Hold,
                0,
                1,
                t,
                t,
                ChannelMask::from_count(6),
                MotorWriteOutcome::LockContended,
            )),
        );
        t += 20_000;
        let r = checked_step(&mut s, Event::Release { now_us: t });
        assert!(r.contention_escalations.is_empty());
    }
    assert_eq!(s.devices[0].consecutive_contention_skips, 24);

    // 25th contended release escalates ONCE and bumps stop_generation!
    let gen_before = s.groups[0].stop_generation;
    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Hold,
            0,
            gen_before,
            t,
            t,
            ChannelMask::from_count(6),
            MotorWriteOutcome::LockContended,
        )),
    );
    t += 20_000;
    let esc = checked_step(&mut s, Event::Release { now_us: t });
    assert!(esc.contention_escalations.contains(0));
    assert!(s.groups[0].faults.contains(TorqueFaultKind::DriverWriteFailed));
    assert!(s.groups[0].stop_generation > gen_before);
    assert!(!s.groups[0].protective_latch);

    // 26th contended release does NOT re-escalate repeatedly (M10)!
    let gen26 = s.groups[0].stop_generation;
    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Hold,
            0,
            gen26,
            t,
            t,
            ChannelMask::from_count(6),
            MotorWriteOutcome::LockContended,
        )),
    );
    t += 20_000;
    let r26 = checked_step(&mut s, Event::Release { now_us: t });
    assert!(r26.contention_escalations.is_empty());
}

#[test]
fn active_tool_positionless_stop_m5_and_bounded_retention() {
    let mut cfg = single_arm_config(2);
    let stop_out = ActiveToolSafeOutput::StopOutput;
    let retain_out = ActiveToolSafeOutput::BoundedRetention {
        max_retention_us: 100_000,
    };
    cfg.channels[0].role = JointRole::ActiveTool(stop_out);
    cfg.channels[0].active_tool_qualification = ActiveToolConfig::Qualified(stop_out);
    cfg.recipients[0].role = JointRole::ActiveTool(stop_out);
    cfg.channels[1].role = JointRole::ActiveTool(retain_out);
    cfg.channels[1].active_tool_qualification = ActiveToolConfig::Qualified(retain_out);
    cfg.recipients[1].role = JointRole::ActiveTool(retain_out);

    let mut s = TorqueState::new(cfg).unwrap();
    enable_group_clean(&mut s, 0, 1_000);
    // M5: NO positional sample sent for ch0 (StopOutput)! Stop MUST STILL emit ActiveToolStop!
    checked_step(&mut s, Event::CausalSample(sample_at(1, 2, 5_000, 0.0)));
    checked_step(
        &mut s,
        Event::Stop {
            groups: GroupMask::bit(0),
            kind: StopKind::Stop,
            now_us: 10_000,
        },
    );
    let r1 = checked_step(&mut s, Event::Release { now_us: 50_000 });
    let h0 = r1.hold_for(0).expect("M5: StopOutput emitted even with no position capture");
    assert_eq!(h0.hold_kind, HoldKind::ActiveToolStop);
    assert!(!h0.uses_position_capture);
    assert_eq!(
        r1.hold_for(1).unwrap().hold_kind,
        HoldKind::ActiveToolRetain {
            remaining_us: 60_000
        }
    );

    // Past retention bound (at 120_000) without fresh position -> ch1 STILL emits ActiveToolStop!
    let r2 = checked_step(&mut s, Event::Release { now_us: 120_000 });
    assert_eq!(r2.hold_for(1).unwrap().hold_kind, HoldKind::ActiveToolStop);
}

// =========================================================================
// 2. Synthetic Underactuated Hand Group Next to Arm Group (incl. B6, B8, M14)
// =========================================================================

#[test]
fn synthetic_underactuated_hand_next_to_arm_group() {
    let mut s = TorqueState::new(TorqueConfig::arm_plus_underactuated_hand()).unwrap();
    verify_all_modes(&mut s, 1_000);
    enable_group_clean(&mut s, 0, 2_000);
    enable_group_clean(&mut s, 1, 10_000);

    // Observe VerifiedEmptyGrasp, then grasp a payload (GraspStateUpdate -> invalidates old empty grasp, B6!)
    for c in 6..12u8 {
        let mut emp = sample_at(c, 50, 15_000, 0.0);
        emp.release_evidence = Some(ReleaseEvidence::VerifiedEmptyGrasp);
        checked_step(&mut s, Event::CausalSample(emp));
    }
    checked_step(
        &mut s,
        Event::GraspStateUpdate {
            channel: 6,
            setpoint_rad: -0.8,
            force_limit_raw: Some(220),
            now_us: 16_000,
        },
    );
    assert_eq!(
        s.joints[6].last_release_evidence,
        ReleaseEvidence::Unknown,
        "B6: GraspStateUpdate invalidates prior empty-grasp evidence"
    );

    // Stop both groups; open hand disable with explicit_release_authorized = true
    for c in 0..13u8 {
        checked_step(
            &mut s,
            Event::CausalSample(sample_at(c, 100 + c as u64, 20_000, if c < 6 { 0.0 } else { -0.8 })),
        );
    }
    checked_step(
        &mut s,
        Event::Stop {
            groups: GroupMask::bit(0).union(GroupMask::bit(1)),
            kind: StopKind::Stop,
            now_us: 25_000,
        },
    );

    // B6: 3 fresh position samples with release_evidence = None MUST defer (NOT inherit old empty grasp)!
    checked_step(
        &mut s,
        Event::DisableRequest {
            group: 1,
            now_us: 30_000,
            explicit_release_authorized: true,
            recipient_mask_override: Some(ChannelMask::bit(6)), // expands to {6, 7} == group 1!
        },
    );
    for (k, t) in [(1u64, 40_000u64), (2, 50_000), (3, 60_000)] {
        checked_step(&mut s, Event::Release { now_us: t });
        for hc in 6..12u8 {
            let act = checked_step(&mut s, Event::CausalSample(sample_at(hc, 200 + k, t, -0.8)));
            assert!(
                act.disable_for(1).is_none(),
                "B6: missing release_evidence must defer, never inherit stale empty grasp"
            );
        }
    }

    // B8: Multi-channel replay attack on recipient 6 (ch6,7,8):
    // rel 1: all 6..12 fresh (id 301); rel 2: all 6..12 fresh (id 302);
    // rel 3: ch6 replays id 302 while ch7..11 have fresh id 303 -> MUST NOT PASS!
    for (id, t) in [(301u64, 70_000u64), (302, 80_000)] {
        checked_step(&mut s, Event::Release { now_us: t });
        for hc in 6..12u8 {
            let mut hs = sample_at(hc, id, t, -0.8);
            hs.release_evidence = Some(ReleaseEvidence::SupportedObject);
            checked_step(&mut s, Event::CausalSample(hs));
        }
    }
    checked_step(&mut s, Event::Release { now_us: 90_000 });
    for hc in 6..12u8 {
        let sid = if hc == 6 { 302 } else { 303 }; // ch6 replays sample_id 302!
        let mut hs = sample_at(hc, sid, 90_000, -0.8);
        hs.release_evidence = Some(ReleaseEvidence::SupportedObject);
        let act = checked_step(&mut s, Event::CausalSample(hs));
        assert!(
            act.disable_for(1).is_none(),
            "B8: replayed sample_id on ch6 must prevent recipient 6 from passing K=3"
        );
    }

    // Now supply genuine unused sample_id 304 for ch6 in release 90_000 -> passes and emits 1 grouped packet!
    let mut ch6_fresh = sample_at(6, 304, 90_000, -0.8);
    ch6_fresh.release_evidence = Some(ReleaseEvidence::SupportedObject);
    let act_pass = checked_step(&mut s, Event::CausalSample(ch6_fresh));
    let hd = act_pass.disable_for(1).expect("hand disable authorized once all mapped channels have unused sample_ids");
    assert_eq!(hd.recipients, ChannelMask::bit(6).union(ChannelMask::bit(7)));
    assert_eq!(hd.packet_count, 1, "M14: grouped hand packet charged once");
    assert_eq!(act_pass.telemetry.bus_budgets[1].stop_hold_demand, 1);

    // Commit hand Off; arm remains On and held!
    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            1,
            1,
            WriteKind::DisableRequested,
            hd.dispatch_id,
            hd.generation,
            91_000,
            91_000,
            hd.recipients,
            MotorWriteOutcome::Sent,
        )),
    );
    assert_eq!(s.groups[1].torque_intent, TorqueIntent::Off);
    assert_eq!(s.groups[0].torque_intent, TorqueIntent::On);

    // Keep arm fresh and verify arm holds active while hand has zero holds
    for arm_c in 0..6u8 {
        checked_step(&mut s, Event::CausalSample(sample_at(arm_c, 900 + arm_c as u64, 95_000, 0.0)));
    }
    let rel_after = checked_step(&mut s, Event::Release { now_us: 100_000 });
    for arm_c in 0..6u8 {
        assert!(rel_after.hold_for(arm_c).is_some());
    }
    for hand_c in 6..12u8 {
        assert!(rel_after.hold_for(hand_c).is_none());
    }
}

// =========================================================================
// 3. Exhaustive Short-Race Permutations
// =========================================================================

fn for_each_permutation<T: Clone>(items: &mut [T], mut visit: impl FnMut(&[T])) {
    fn heap<T>(k: usize, a: &mut [T], visit: &mut impl FnMut(&[T])) {
        if k == 1 {
            visit(a);
            return;
        }
        heap(k - 1, a, visit);
        for i in 0..(k - 1) {
            if k.is_multiple_of(2) {
                a.swap(i, k - 1);
            } else {
                a.swap(0, k - 1);
            }
            heap(k - 1, a, visit);
        }
    }
    if !items.is_empty() {
        heap(items.len(), items, &mut visit);
    }
}

#[test]
fn exhaustive_race_3rd_sample_vs_stop() {
    let mut base = TorqueState::new(single_arm_config(1)).unwrap();
    enable_group_clean(&mut base, 0, 1_000);
    checked_step(
        &mut base,
        Event::DisableRequest {
            group: 0,
            now_us: 10_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    checked_step(&mut base, Event::Release { now_us: 40_000 });
    checked_step(&mut base, Event::CausalSample(sample_at(0, 1, 40_000, 0.0)));
    checked_step(&mut base, Event::Release { now_us: 50_000 });
    checked_step(&mut base, Event::CausalSample(sample_at(0, 2, 50_000, 0.0)));
    checked_step(&mut base, Event::Release { now_us: 60_000 });

    let gen0 = base.groups[0].stop_generation;
    let next_id = base.next_capability_id;
    let mut race = vec![
        Event::CausalSample(sample_at(0, 3, 60_000, 0.0)),
        Event::Stop {
            groups: GroupMask::bit(0),
            kind: StopKind::Stop,
            now_us: 60_000,
        },
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::DisableRequested,
            next_id,
            gen0,
            60_500,
            60_500,
            ChannelMask::bit(0),
            MotorWriteOutcome::Sent,
        )),
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::DisableRequested,
            next_id,
            gen0,
            60_500,
            60_500,
            ChannelMask::bit(0),
            MotorWriteOutcome::RejectedStale,
        )),
        Event::Release { now_us: 80_000 },
    ];

    let mut count = 0usize;
    for_each_permutation(&mut race, |perm| {
        count += 1;
        let mut s = base;
        let mut auth_id: Option<u64> = None;
        let mut first_outcome_was_sent = false;
        let mut resolved = false;
        for &ev in perm {
            let act = checked_step(&mut s, ev);
            if let Some(d) = act.disable_for(0) {
                auth_id = Some(d.dispatch_id);
            }
            if let (Some(id), Event::WriteResult(w)) = (auth_id, ev) {
                if !resolved && w.dispatch_id == id && w.generation == gen0 {
                    resolved = true;
                    first_outcome_was_sent = w.outcomes[0] == MotorWriteOutcome::Sent;
                }
            }
        }
        if first_outcome_was_sent {
            assert_eq!(s.groups[0].torque_intent, TorqueIntent::Off);
        } else {
            assert_eq!(s.groups[0].torque_intent, TorqueIntent::On);
        }
    });
    assert_eq!(count, 120);
}

#[test]
fn exhaustive_race_partial_dispatch_vs_release_enable_motion() {
    let mut base = TorqueState::new(single_arm_config(2)).unwrap();
    enable_group_clean(&mut base, 0, 1_000);
    checked_step(
        &mut base,
        Event::DisableRequest {
            group: 0,
            now_us: 10_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    let mut d0 = None;
    for (k, t) in [(1u64, 40_000u64), (2, 50_000), (3, 60_000)] {
        checked_step(&mut base, Event::Release { now_us: t });
        checked_step(&mut base, Event::CausalSample(sample_at(0, k * 2, t, 0.0)));
        let a = checked_step(&mut base, Event::CausalSample(sample_at(1, k * 2 + 1, t, 0.0)));
        if k == 3 {
            d0 = a.disable_for(0);
        }
    }
    let d0 = d0.unwrap();
    let mut partial = WriteResult::uniform(
        0,
        0,
        WriteKind::DisableRequested,
        d0.dispatch_id,
        d0.generation,
        61_000,
        61_000,
        ChannelMask::from_count(2),
        MotorWriteOutcome::Deferred,
    );
    partial.outcomes[0] = MotorWriteOutcome::Ambiguous;

    let mut race = vec![
        Event::WriteResult(partial),
        Event::EnableStart {
            group: 0,
            now_us: 70_000,
            enable_deadline_us: None,
        },
        Event::MotionCommand {
            group: 0,
            channels: ChannelMask::from_count(2),
            now_us: 75_000,
        },
        Event::Release { now_us: 90_000 },
        Event::Release { now_us: 1_020_000 },
    ];

    let mut count = 0usize;
    let mut saw_repeat1_perms = 0usize;
    let mut saw_post_complete_enable = 0usize;
    for_each_permutation(&mut race, |perm| {
        count += 1;
        let mut s = base;
        let mut saw_repeat1 = false;
        for &ev in perm {
            let was_fenced = s.groups[0].disable_tx.is_some()
                || s.groups[0].pending_disable_dispatch.is_some();
            let act = checked_step(&mut s, ev);
            // Enable and motion MUST be refused while disable_tx or pending_disable_dispatch is active
            if was_fenced {
                assert!(act.enable_for(0).is_none());
                assert!(act.motion_allowed[0].is_none());
            } else if act.enable_for(0).is_some() {
                saw_post_complete_enable += 1;
            }
            if let Some(d) = act.disable_for(0) {
                if d.repeat_index == 1 {
                    saw_repeat1 = true;
                    // Feed correlated write result for the actually emitted repeat 1 (M16)!
                    let t_rep = s.now_us + 500;
                    checked_step(
                        &mut s,
                        Event::WriteResult(WriteResult::uniform(
                            0,
                            0,
                            WriteKind::DisableRequested,
                            d.dispatch_id,
                            d.generation,
                            t_rep,
                            t_rep,
                            d.recipients,
                            MotorWriteOutcome::Sent,
                        )),
                    );
                }
            }
        }
        if saw_repeat1 {
            saw_repeat1_perms += 1;
        }
    });
    assert_eq!(count, 120);
    assert!(saw_repeat1_perms > 0);
    assert!(saw_post_complete_enable > 0);
}

#[test]
fn exhaustive_race_thermal_preemption_and_damping() {
    for damp_us in [0u64, 40_000] {
        let mut cfg = single_arm_config(1);
        cfg.channels[0].desired_mode = ControlMode::Impedance;
        cfg.channels[0].supports_mit_damping = true;
        if damp_us > 0 {
            cfg.channels[0].damping = DampingConfig {
                duration_us: damp_us,
                kd: 1.0,
                max_torque_nm: 3.0,
            };
        }
        let mut base = TorqueState::new(cfg).unwrap();
        verify_all_modes(&mut base, 1_000);
        checked_step(&mut base, Event::CausalSample(sample_at(0, 1, 2_000, 0.0)));

        let mut race = vec![
            Event::EnableStart {
                group: 0,
                now_us: 10_000,
                enable_deadline_us: None,
            },
            Event::DisableRequest {
                group: 0,
                now_us: 12_000,
                explicit_release_authorized: false,
                recipient_mask_override: None,
            },
            Event::Thermal {
                channel: 0,
                temperature_c: 75.0,
                now_us: 15_000,
            },
            Event::Release { now_us: 35_000 },
            Event::Release { now_us: 65_000 },
        ];

        let mut count = 0usize;
        for_each_permutation(&mut race, |perm| {
            count += 1;
            let mut s = base;
            for &ev in perm {
                checked_step(&mut s, ev);
            }
            assert!(s.groups[0].protective_latch);
        });
        assert_eq!(count, 120);
    }
}

#[test]
fn exhaustive_race_deadline_expiry_boundaries() {
    let mut base = TorqueState::new(single_arm_config(1)).unwrap();
    enable_group_clean(&mut base, 0, 1_000);
    checked_step(
        &mut base,
        Event::DisableRequest {
            group: 0,
            now_us: 10_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    let dl = 10_000 + DEFAULT_DISABLE_DEADLINE_US;
    checked_step(&mut base, Event::Release { now_us: dl - 40_000 });
    checked_step(&mut base, Event::CausalSample(sample_at(0, 1, dl - 40_000, 0.0)));
    checked_step(&mut base, Event::Release { now_us: dl - 20_000 });
    checked_step(&mut base, Event::CausalSample(sample_at(0, 2, dl - 20_000, 0.0)));

    let mut total = 0usize;
    let next_id = base.next_capability_id;
    for t in [dl - 1, dl, dl + 1] {
        let mut race = vec![
            Event::Release { now_us: t },
            Event::CausalSample(sample_at(0, 3, t, 0.0)),
            Event::WriteResult(WriteResult::uniform(
                0,
                0,
                WriteKind::DisableRequested,
                next_id,
                base.groups[0].stop_generation,
                t,
                t,
                ChannelMask::bit(0),
                MotorWriteOutcome::Deferred,
            )),
            Event::Stop {
                groups: GroupMask::bit(0),
                kind: StopKind::Stop,
                now_us: t,
            },
        ];
        for_each_permutation(&mut race, |perm| {
            total += 1;
            let mut s = base;
            for &ev in perm {
                checked_step(&mut s, ev);
            }
        });
    }
    assert_eq!(total, 72);
}

#[test]
fn exhaustive_race_enable_interruption() {
    let mut base = TorqueState::new(single_arm_config(2)).unwrap();
    verify_all_modes(&mut base, 1_000);
    checked_step(&mut base, Event::CausalSample(sample_at(0, 1, 2_000, 0.1)));
    checked_step(&mut base, Event::CausalSample(sample_at(1, 2, 2_000, 0.2)));
    let ecmd = checked_step(
        &mut base,
        Event::EnableStart {
            group: 0,
            now_us: 10_000,
            enable_deadline_us: None,
        },
    )
    .enable_for(0)
    .unwrap();

    let mut race = vec![
        Event::HandshakeResult {
            group: 0,
            attempt_id: ecmd.attempt_id,
            now_us: 20_000,
            confirmed_mask: ChannelMask::from_count(2),
            outcome: HandshakeOutcome::Confirmed,
        },
        Event::Stop {
            groups: GroupMask::bit(0),
            kind: StopKind::EStop,
            now_us: 20_000,
        },
        Event::DisableRequest {
            group: 0,
            now_us: 20_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
        Event::MitOwnershipChange {
            group: 0,
            channels: ChannelMask::bit(0),
            target_mode: ControlMode::Impedance,
            device_wide: false,
            now_us: 20_000,
        },
        Event::Release {
            now_us: 10_000 + DEFAULT_ENABLE_DEADLINE_US,
        },
    ];

    let mut count = 0usize;
    for_each_permutation(&mut race, |perm| {
        count += 1;
        let mut s = base;
        for &ev in perm {
            checked_step(&mut s, ev);
        }
        assert_eq!(s.groups[0].torque_intent, TorqueIntent::On);
    });
    assert_eq!(count, 120);
}

// =========================================================================
// 4. Seeded Random Event-Sequence Model Test (10,000 × <= 128) with Independent Oracle (M15)
// =========================================================================

#[derive(Clone, Copy)]
struct SplitMix64(u64);

impl SplitMix64 {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn gen_range(&mut self, upper: u64) -> u64 {
        if upper <= 1 {
            0
        } else {
            self.next_u64() % upper
        }
    }
}

/// Independent capability oracle recording emitted commands so the generator produces BOTH
/// correlated receipts and adversarial stale/duplicate receipts (M15).
#[derive(Default)]
struct CommandOracle {
    emitted_disables: [Option<DisableCommand>; MAX_GROUPS],
    stale_disables: [Option<DisableCommand>; MAX_GROUPS],
    emitted_enables: [Option<EnableCommand>; MAX_GROUPS],
    stale_enables: [Option<EnableCommand>; MAX_GROUPS],
    emitted_parks: [Option<ParkRequest>; MAX_GROUPS],
    stale_parks: [Option<ParkRequest>; MAX_GROUPS],
}

impl CommandOracle {
    fn record(&mut self, actions: &ActionSet) {
        for g in 0..MAX_GROUPS {
            if let Some(d) = actions.disables[g] {
                if self.emitted_disables[g].is_some_and(|old| old.dispatch_id != d.dispatch_id) {
                    self.stale_disables[g] = self.emitted_disables[g];
                }
                self.emitted_disables[g] = Some(d);
            }
            if let Some(e) = actions.enables[g] {
                if self.emitted_enables[g].is_some_and(|old| old.attempt_id != e.attempt_id) {
                    self.stale_enables[g] = self.emitted_enables[g];
                }
                self.emitted_enables[g] = Some(e);
            }
            if let Some(p) = actions.park_requests[g] {
                if self.emitted_parks[g].is_some_and(|old| old.park_id != p.park_id) {
                    self.stale_parks[g] = self.emitted_parks[g];
                }
                self.emitted_parks[g] = Some(p);
            }
        }
    }
}

fn model_topology(idx: usize) -> TorqueConfig {
    match idx % 4 {
        0 => TorqueConfig::rebot_dm_default(),
        1 => TorqueConfig::arm_plus_underactuated_hand(),
        2 => {
            let mut cfg = single_arm_config(3);
            cfg.devices[0].poison_silence_us = FEETECH_POISON_SILENCE_US;
            cfg.channels[0].damping = DampingConfig {
                duration_us: 40_000,
                kd: 1.2,
                max_torque_nm: 3.5,
            };
            cfg.channels[0].thermal = ThermalConfig {
                derate_start_c: Some(50.0),
                trip_c: 70.0,
            };
            cfg.channels[0].damiao_timeout_reg = Some(900);
            cfg.channels[1].vendor = VendorKind::Feetech;
            cfg.recipients[1].vendor = VendorKind::Feetech;
            cfg.channels[2].role = JointRole::ActiveTool(ActiveToolSafeOutput::BoundedRetention {
                max_retention_us: 120_000,
            });
            cfg.channels[2].active_tool_qualification =
                ActiveToolConfig::Qualified(ActiveToolSafeOutput::BoundedRetention {
                    max_retention_us: 120_000,
                });
            cfg.recipients[2].role = cfg.channels[2].role;
            cfg
        }
        _ => {
            let mut cfg = single_arm_config(2);
            cfg.channels[1].vendor = VendorKind::FashionStar;
            cfg.recipients[1].vendor = VendorKind::FashionStar;
            cfg.recipients[1].rest_evidence_qualified = false;
            cfg
        }
    }
}

fn gen_random_event(
    rng: &mut SplitMix64,
    state: &TorqueState,
    oracle: &CommandOracle,
    sample_seq: &mut u64,
) -> Event {
    let dt = match rng.gen_range(8) {
        0 => 0,
        1 => 1,
        2 => 10_000,
        3 => 19_999,
        4 => 20_000,
        5 => 20_001,
        6 => 100_001,
        _ => 300_000,
    };
    let now_us = state.now_us.saturating_add(dt);
    let g = rng.gen_range(state.config.group_count as u64) as u8;
    let c = rng.gen_range(state.config.channel_count as u64) as u8;
    let d = rng.gen_range(state.config.device_count as u64) as u8;

    match rng.gen_range(26) {
        0..=4 => Event::Release { now_us },
        5..=9 => {
            if rng.gen_range(6) != 0 {
                *sample_seq += 1;
            }
            let rx_ts = match rng.gen_range(10) {
                0 => now_us.saturating_add(1),
                1 => now_us.saturating_sub(100_001),
                2 => now_us.saturating_sub(100_000),
                _ => now_us,
            };
            let pos = match rng.gen_range(6) {
                0 => f32::NAN,
                1 => 0.45,
                2 => 0.08,
                _ => 0.0,
            };
            let drift = match rng.gen_range(8) {
                0 => CLOCK_OFFSET_MAX_DRIFT_US + 1,
                1 => CLOCK_OFFSET_MAX_DRIFT_US,
                _ => 0,
            };
            let ev = match rng.gen_range(5) {
                0 => Some(ReleaseEvidence::SupportedObject),
                1 => Some(ReleaseEvidence::VerifiedEmptyGrasp),
                2 => Some(ReleaseEvidence::HoldingUnsupportedPayload),
                3 => Some(ReleaseEvidence::Unknown),
                _ => None,
            };
            let rep_en = match rng.gen_range(3) {
                0 => Some(false),
                1 => Some(true),
                _ => None,
            };
            let temp = match rng.gen_range(12) {
                0 => Some(72.0),
                1 => Some(60.0),
                2 => Some(f32::NAN),
                _ => None,
            };
            let poll_us = if matches!(state.config.channels[c as usize].vendor, VendorKind::Feetech)
                && rng.gen_range(3) != 0
            {
                Some(rx_ts)
            } else {
                None
            };
            Event::CausalSample(CausalSample {
                channel: c,
                sample_id: *sample_seq,
                rx_timestamp_us: rx_ts,
                now_us,
                clock_offset_drift_us: drift,
                position_rad: pos,
                velocity_rad_s: Some(if rng.gen_range(5) == 0 { 0.2 } else { 0.0 }),
                temperature_c: temp,
                reported_enabled: rep_en,
                correlated_after_write_done_us: poll_us,
                poll_issued_us: poll_us,
                release_evidence: ev,
                is_handshake_ack_only: rng.gen_range(10) == 0,
            })
        }
        10..=12 => {
            // M15: Generate WriteResults from recorded live OR stale emitted commands!
            let use_stale = rng.gen_range(4) == 0;
            let d_cmd = if use_stale {
                oracle.stale_disables[g as usize].or(oracle.emitted_disables[g as usize])
            } else {
                oracle.emitted_disables[g as usize]
            };
            let (kind, dispatch_id, gen, target_mask) = if let Some(dc) = d_cmd.filter(|_| rng.gen_range(2) == 0) {
                let k = match dc.kind {
                    DisableKind::Requested => WriteKind::DisableRequested,
                    DisableKind::Protective => WriteKind::DisableProtective,
                };
                // Sometimes split callbacks per recipient!
                let mask = if rng.gen_range(3) == 0 {
                    dc.recipients
                        .iter()
                        .next()
                        .map_or(dc.recipients, ChannelMask::bit)
                } else {
                    dc.recipients
                };
                (k, dc.dispatch_id, dc.generation, mask)
            } else {
                let kind = match rng.gen_range(4) {
                    0 => WriteKind::Hold,
                    1 => WriteKind::Motion,
                    2 => WriteKind::Enable,
                    _ => WriteKind::Refresh,
                };
                let e_id = if use_stale {
                    oracle.stale_enables[g as usize].map_or(0, |e| e.attempt_id)
                } else {
                    oracle.emitted_enables[g as usize].map_or(0, |e| e.attempt_id)
                };
                (
                    kind,
                    if kind == WriteKind::Enable { e_id } else { 0 },
                    state.groups[g as usize].stop_generation,
                    state.config.groups[g as usize].channels,
                )
            };
            let mut wr = WriteResult {
                group: g,
                device: d,
                kind,
                dispatch_id,
                generation: gen,
                write_done_us: now_us,
                now_us,
                target_mask,
                outcomes: [MotorWriteOutcome::NotTargeted; MAX_CHANNELS],
            };
            for idx in target_mask.iter() {
                wr.outcomes[idx as usize] = match rng.gen_range(7) {
                    0 => MotorWriteOutcome::Sent,
                    1 => MotorWriteOutcome::Ambiguous,
                    2 => MotorWriteOutcome::Deferred,
                    3 => MotorWriteOutcome::RejectedStale,
                    4 => MotorWriteOutcome::LockContended,
                    5 => MotorWriteOutcome::Failed,
                    _ => MotorWriteOutcome::Sent,
                };
            }
            Event::WriteResult(wr)
        }
        13 => Event::EnableStart { group: g, now_us, enable_deadline_us: None },
        14 => {
            let attempt_id = if rng.gen_range(4) == 0 {
                oracle.stale_enables[g as usize].map_or(999, |e| e.attempt_id)
            } else {
                oracle.emitted_enables[g as usize].map_or(0, |e| e.attempt_id)
            };
            Event::HandshakeResult {
                group: g,
                attempt_id,
                now_us,
                confirmed_mask: state.config.groups[g as usize].channels,
                outcome: match rng.gen_range(4) {
                    0 => HandshakeOutcome::Pending,
                    1 => HandshakeOutcome::Confirmed,
                    2 => HandshakeOutcome::Failed,
                    _ => HandshakeOutcome::FaultReported { channel: c },
                },
            }
        }
        15 => Event::DisableRequest {
            group: g,
            now_us,
            explicit_release_authorized: rng.gen_range(2) == 0,
            recipient_mask_override: if rng.gen_range(5) == 0 {
                Some(ChannelMask::bit(c))
            } else {
                None
            },
        },
        16 => Event::Stop {
            groups: GroupMask::bit(g),
            kind: match rng.gen_range(5) {
                0 => StopKind::Stop,
                1 => StopKind::EStop,
                2 => StopKind::Watchdog,
                3 => StopKind::LeaseLoss,
                _ => StopKind::Fault(TorqueFaultKind::HardwareFault),
            },
            now_us,
        },
        17 => Event::FaultClear {
            groups: GroupMask::bit(g),
            now_us,
        },
        18 => Event::Thermal {
            channel: c,
            temperature_c: match rng.gen_range(5) {
                0 => 40.0,
                1 => 55.0,
                2 => 65.0,
                3 => 72.0,
                _ => f32::NAN,
            },
            now_us,
        },
        19 => Event::MitOwnershipChange {
            group: g,
            channels: ChannelMask::bit(c),
            target_mode: if rng.gen_range(2) == 0 {
                ControlMode::Impedance
            } else {
                ControlMode::PositionVelocity
            },
            device_wide: rng.gen_range(3) == 0,
            now_us,
        },
        20 => Event::ModeVerified {
            channel: c,
            mode: state.joints[c as usize].desired_mode,
            now_us,
        },
        21 => Event::TimeoutReadback {
            channel: c,
            timeout_reg: if rng.gen_range(2) == 0 { 900 } else { 850 },
            now_us,
        },
        22 => Event::MotionCommand {
            group: g,
            channels: state.config.groups[g as usize].channels,
            now_us,
        },
        23..=24 => {
            let pid = if rng.gen_range(4) == 0 {
                oracle.stale_parks[g as usize].map_or(777, |p| p.park_id)
            } else {
                oracle.emitted_parks[g as usize].map_or(0, |p| p.park_id)
            };
            match rng.gen_range(5) {
                0 => Event::SerialTimeout { device: d, now_us },
                1 => Event::ParkAccepted {
                    group: g,
                    park_id: pid,
                    now_us,
                },
                2 => Event::ParkSettled {
                    group: g,
                    park_id: pid,
                    succeeded: rng.gen_range(2) == 0,
                    now_us,
                },
                3 => Event::BusLoss { device: d, now_us },
                _ => Event::GraspStateUpdate {
                    channel: c,
                    setpoint_rad: -0.5,
                    force_limit_raw: Some((rng.gen_range(400) + 100) as u16),
                    now_us,
                },
            }
        }
        _ => match rng.gen_range(5) {
            0 => Event::Panic {
                tier: PanicTier::WorkerPanic { thread_tag: 1 },
                now_us,
            },
            1 => Event::Panic {
                tier: PanicTier::CaughtControlPanic,
                now_us,
            },
            2 => Event::Panic {
                tier: PanicTier::ProcessDeath,
                now_us,
            },
            _ => Event::ProcessExit { now_us },
        },
    }
}

#[test]
fn model_test_10000_seeded_sequences_up_to_128_events() {
    const SEQUENCES: usize = 10_000;
    const MAX_EVENTS: usize = 128;
    let mut rng = SplitMix64(0x5EED_70A0_2026_1125);
    let mut total_events: usize = 0;

    for seq in 0..SEQUENCES {
        let cfg = model_topology(seq);
        let mut state = TorqueState::new(cfg).unwrap();
        let mut oracle = CommandOracle::default();
        let len = 1 + (rng.gen_range(MAX_EVENTS as u64) as usize);
        let mut trace = Vec::with_capacity(len);
        let mut sample_seq = 0u64;

        for step_idx in 0..len {
            let ev = gen_random_event(&mut rng, &state, &oracle, &mut sample_seq);
            trace.push(ev);
            let prev = state;
            let actions = step(&mut state, ev);
            oracle.record(&actions);
            assert_priority_order(&state, &actions);
            if let Err(v) = check_invariants(&state, &prev, &ev, &actions) {
                // m1: Shrink strictly against the ORIGINAL violation kind and report serialization errors!
                let orig_kind = v.kind;
                let (min_cfg, min_trace) = shrink_trace(cfg, &trace, |c, evs| {
                    replay_for_violation(c, evs).is_some_and(|(_, rv)| rv.kind == orig_kind)
                });
                let fixture = RegressionFixture {
                    name: format!("shrunk_seq_{seq}"),
                    description: format!("auto-shrunk failure: {v:?}"),
                    topology: FixtureTopology::Custom(Box::new(min_cfg)),
                    events: min_trace,
                    step_checks: Vec::new(),
                    expected_group_intents: Vec::new(),
                    expected_group_states: Vec::new(),
                };
                let json = serde_json::to_string_pretty(&fixture)
                    .unwrap_or_else(|e| format!("<fixture serialization failed: {e}>"));
                panic!(
                    "model test violation at seq={seq} step={step_idx}: {v:?}\nminimized fixture:\n{json}"
                );
            }
            total_events += 1;
        }
    }
    assert!(total_events >= SEQUENCES * 32);
}

// =========================================================================
// 5. Trace Shrinker (m1) & Event-Indexed Regression Fixtures (M16)
// =========================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum FixtureTopology {
    SingleArm {
        joints: u8,
        #[serde(default)]
        poison_silence_us: u64,
        #[serde(default)]
        damping_duration_us: u64,
        #[serde(default)]
        impedance_mode: bool,
    },
    RebotDm,
    ArmPlusUnderactuatedHand,
    Custom(Box<TorqueConfig>),
}

impl FixtureTopology {
    fn build(&self) -> TorqueConfig {
        match self {
            Self::SingleArm {
                joints,
                poison_silence_us,
                damping_duration_us,
                impedance_mode,
            } => {
                let mut cfg = single_arm_config(*joints);
                cfg.devices[0].poison_silence_us = *poison_silence_us;
                if *poison_silence_us > 0 {
                    for i in 0..*joints as usize {
                        cfg.channels[i].vendor = VendorKind::Feetech;
                        cfg.recipients[i].vendor = VendorKind::Feetech;
                    }
                }
                if *impedance_mode {
                    for i in 0..*joints as usize {
                        cfg.channels[i].desired_mode = ControlMode::Impedance;
                    }
                }
                if *damping_duration_us > 0 {
                    for i in 0..*joints as usize {
                        cfg.channels[i].damping = DampingConfig {
                            duration_us: *damping_duration_us,
                            kd: 1.5,
                            max_torque_nm: 4.0,
                        };
                    }
                }
                cfg
            }
            Self::RebotDm => TorqueConfig::rebot_dm_default(),
            Self::ArmPlusUnderactuatedHand => TorqueConfig::arm_plus_underactuated_hand(),
            Self::Custom(cfg) => **cfg,
        }
    }
}

/// Event-indexed assertion inside a regression fixture (M16).
#[derive(Debug, Clone, Serialize, Deserialize)]
struct StepCheck {
    step: usize,
    group: usize,
    expect_intent: TorqueIntent,
    expect_state: DriveState,
    expect_disable: bool,
    #[serde(default)]
    expect_hold_ch0: Option<bool>,
    #[serde(default)]
    expect_completion_partial: Option<bool>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct RegressionFixture {
    name: String,
    description: String,
    topology: FixtureTopology,
    events: Vec<Event>,
    #[serde(default)]
    step_checks: Vec<StepCheck>,
    expected_group_intents: Vec<TorqueIntent>,
    expected_group_states: Vec<DriveState>,
}

fn replay_for_violation(cfg: TorqueConfig, events: &[Event]) -> Option<(usize, Violation)> {
    let mut state = TorqueState::new(cfg).ok()?;
    for (idx, &ev) in events.iter().enumerate() {
        let prev = state;
        let actions = step(&mut state, ev);
        if let Err(v) = check_invariants(&state, &prev, &ev, &actions) {
            return Some((idx, v));
        }
    }
    None
}

fn set_event_now_us(ev: &mut Event, new_now: u64) {
    match ev {
        Event::Release { now_us }
        | Event::TransitionWake { now_us }
        | Event::HandshakeResult { now_us, .. }
        | Event::EnableStart { now_us, .. }
        | Event::EnableCancelledPreTx { now_us, .. }
        | Event::DisableRequest { now_us, .. }
        | Event::Stop { now_us, .. }
        | Event::FaultClear { now_us, .. }
        | Event::Thermal { now_us, .. }
        | Event::MitOwnershipChange { now_us, .. }
        | Event::ModeVerified { now_us, .. }
        | Event::TimeoutReadback { now_us, .. }
        | Event::MotionCommand { now_us, .. }
        | Event::SerialTimeout { now_us, .. }
        | Event::GraspStateUpdate { now_us, .. }
        | Event::ParkAccepted { now_us, .. }
        | Event::ParkSettled { now_us, .. }
        | Event::Panic { now_us, .. }
        | Event::ProcessExit { now_us }
        | Event::BusLoss { now_us, .. }
        | Event::BootSync { now_us, .. }
        | Event::AxisFenceUpdate { now_us, .. }
        | Event::RestEnvelopeUpdate { now_us, .. } => *now_us = new_now,
        Event::ProcessExitDeferred {
            deadline_us,
            now_us,
            ..
        } => {
            let rem = deadline_us.saturating_sub(*now_us);
            *now_us = new_now;
            *deadline_us = new_now.saturating_add(rem);
        }
        Event::CausalSample(s) => {
            let delta = s.now_us.saturating_sub(s.rx_timestamp_us);
            let future_delta = s.rx_timestamp_us.saturating_sub(s.now_us);
            s.now_us = new_now;
            s.rx_timestamp_us = if future_delta > 0 {
                new_now.saturating_add(future_delta)
            } else {
                new_now.saturating_sub(delta)
            };
        }
        Event::WriteResult(w) => {
            let delta = w.now_us.saturating_sub(w.write_done_us);
            w.now_us = new_now;
            w.write_done_us = new_now.saturating_sub(delta);
        }
    }
}

fn try_drop_last_channel(cfg: &TorqueConfig) -> Option<TorqueConfig> {
    if cfg.channel_count <= 1 || cfg.group_count != 1 || cfg.channel_count != cfg.recipient_count {
        return None;
    }
    let new_n = cfg.channel_count - 1;
    let mut c = *cfg;
    c.channel_count = new_n;
    c.recipient_count = new_n;
    let mask = ChannelMask::from_count(new_n);
    c.groups[0].channels = mask;
    c.groups[0].recipients = mask;
    for r in 0..new_n {
        c.recipients[r as usize].grouped_packet_mask =
            c.recipients[r as usize].grouped_packet_mask.intersect(mask);
    }
    c.validate().ok()?;
    Some(c)
}

fn shrink_trace(
    mut cfg: TorqueConfig,
    events: &[Event],
    mut fails: impl FnMut(TorqueConfig, &[Event]) -> bool,
) -> (TorqueConfig, Vec<Event>) {
    let mut cur = events.to_vec();
    if !fails(cfg, &cur) {
        return (cfg, cur);
    }

    // Pass 1: delete event spans
    let mut chunk = (cur.len() / 2).max(1);
    while chunk >= 1 {
        let mut i = 0;
        let mut progressed = false;
        while i < cur.len() && cur.len() > 1 {
            let end = (i + chunk).min(cur.len());
            let mut candidate = Vec::with_capacity(cur.len() - (end - i));
            candidate.extend_from_slice(&cur[..i]);
            candidate.extend_from_slice(&cur[end..]);
            if !candidate.is_empty() && fails(cfg, &candidate) {
                cur = candidate;
                progressed = true;
            } else {
                i += chunk;
            }
        }
        if !progressed {
            if chunk == 1 {
                break;
            }
            chunk /= 2;
        }
    }

    // Pass 2: reduce motor/channel count
    while let Some(smaller_cfg) = try_drop_last_channel(&cfg) {
        let mask = ChannelMask::from_count(smaller_cfg.channel_count);
        let projected: Vec<Event> = cur
            .iter()
            .copied()
            .filter_map(|mut ev| match &mut ev {
                Event::CausalSample(s) if s.channel >= smaller_cfg.channel_count => None,
                Event::Thermal { channel, .. }
                | Event::ModeVerified { channel, .. }
                | Event::TimeoutReadback { channel, .. }
                | Event::GraspStateUpdate { channel, .. }
                    if *channel >= smaller_cfg.channel_count =>
                {
                    None
                }
                Event::WriteResult(w) => {
                    w.target_mask = w.target_mask.intersect(mask);
                    Some(ev)
                }
                Event::HandshakeResult { confirmed_mask, .. } => {
                    *confirmed_mask = confirmed_mask.intersect(mask);
                    Some(ev)
                }
                Event::MotionCommand { channels, .. }
                | Event::MitOwnershipChange { channels, .. } => {
                    *channels = channels.intersect(mask);
                    Some(ev)
                }
                _ => Some(ev),
            })
            .collect();
        if !projected.is_empty() && fails(smaller_cfg, &projected) {
            cfg = smaller_cfg;
            cur = projected;
        } else {
            break;
        }
    }

    // Pass 3: move timestamps toward boundaries
    for idx in 0..cur.len() {
        let prev_ts = if idx == 0 {
            0
        } else {
            event_now_us(&cur[idx - 1])
        };
        let orig_ts = event_now_us(&cur[idx]);
        let candidates = [
            0u64,
            prev_ts,
            prev_ts.saturating_add(1),
            prev_ts.saturating_add(REST_SETTLE_US),
            prev_ts.saturating_add(REST_SETTLE_US + 1),
            prev_ts.saturating_add(DEFAULT_CAPTURE_MAX_AGE_US),
            prev_ts.saturating_add(DEFAULT_CAPTURE_MAX_AGE_US + 1),
        ];
        for &cand_ts in &candidates {
            if cand_ts >= orig_ts {
                continue;
            }
            let mut trial = cur.clone();
            set_event_now_us(&mut trial[idx], cand_ts);
            if fails(cfg, &trial) {
                cur = trial;
                break;
            }
        }
    }

    (cfg, cur)
}
