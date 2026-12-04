#[global_allocator]
static ALLOC: armd::diagnostics::alloc::TimedAlloc = armd::diagnostics::alloc::TimedAlloc;

use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};

use armd::diagnostics::alloc::{snapshot_counts, time_this_thread, AllocCounts};
use armd::motor_mode::ControlMode;
use armd::torque::{
    check_invariants, event_now_us, is_disable_authorized, step, ActionPriority, ActionSet,
    ActiveToolConfig, ActiveToolSafeOutput, CausalSample, ChannelConfig, ChannelMask, ConfigError,
    DampingConfig, DeviceConfig, DeviceMask, DisableCommand, DisableKind, DisableOrigin,
    DriveState, EnableCommand, EnablePhase, Event, GroupConfig, GroupMask, HandshakeOutcome,
    HoldKind, JointRole, MotorWriteOutcome, PanicTier, ParkRequest, RecipientConfig, RefusalCode,
    ReleaseEvidence, StopKind, ThermalConfig, TorqueConfig, TorqueFaultKind, TorqueIntent,
    TorqueState, VendorKind, Violation, WriteKind, WriteResult, CLOCK_OFFSET_MAX_DRIFT_US,
    DAMIAO_DISABLE_REPEATS, DAMIAO_DISABLE_REPEAT_INTERVAL_US, DAMIAO_TIMEOUT_MAX_REG,
    DEFAULT_CAPTURE_MAX_AGE_US, DEFAULT_DISABLE_DEADLINE_US, DEFAULT_ENABLE_DEADLINE_US,
    FEETECH_POISON_SILENCE_US, MAX_CHANNELS, MAX_DEVICES, MAX_GROUPS, REST_SETTLE_US, US_PER_MS,
};

// =========================================================================
// Helpers
// =========================================================================

fn checked_step(state: &mut TorqueState, event: Event) -> ActionSet {
    let prev = *state;
    let actions = step(state, event);
    if let Err(v) = check_invariants(state, &prev, &event, &actions) {
        panic!("invariant violated: {v:?}\nevent: {event:?}\nprev: {prev:?}\nstate: {state:?}\nactions: {actions:?}");
    }
    assert_priority_order(state, &actions);
    actions
}

fn assert_priority_order(state: &TorqueState, actions: &ActionSet) {
    let mut last: Option<ActionPriority> = None;
    actions.visit_by_priority(state, |a| {
        let p = a.priority();
        if let Some(prev_p) = last {
            assert!(
                p >= prev_p,
                "action priority regressed: {prev_p:?} -> {p:?} on {a:?}"
            );
        }
        last = Some(p);
    });
}

fn sample_at(channel: u8, sample_id: u64, ts_us: u64, pos_rad: f32) -> CausalSample {
    CausalSample {
        channel,
        sample_id,
        rx_timestamp_us: ts_us,
        now_us: ts_us,
        clock_offset_drift_us: 0,
        position_rad: pos_rad,
        velocity_rad_s: Some(0.0),
        temperature_c: None,
        reported_enabled: None,
        correlated_after_write_done_us: None,
        poll_issued_us: None,
        release_evidence: None,
        is_handshake_ack_only: false,
    }
}

fn feetech_sample_at(
    channel: u8,
    sample_id: u64,
    poll_us: u64,
    rx_us: u64,
    pos_rad: f32,
) -> CausalSample {
    let mut s = sample_at(channel, sample_id, rx_us, pos_rad);
    s.poll_issued_us = Some(poll_us);
    s.correlated_after_write_done_us = Some(poll_us);
    s
}

fn verify_all_modes(state: &mut TorqueState, now_us: u64) {
    for c in 0..state.config.channel_count {
        let ch = state.config.channels[c as usize];
        if !matches!(ch.role, JointRole::PassiveSensor) {
            checked_step(
                state,
                Event::ModeVerified {
                    channel: c,
                    mode: ch.desired_mode,
                    now_us,
                },
            );
            if let Some(reg) = ch.damiao_timeout_reg {
                checked_step(
                    state,
                    Event::TimeoutReadback {
                        channel: c,
                        timeout_reg: reg,
                        now_us,
                    },
                );
            }
        }
    }
}

fn enable_group_clean(state: &mut TorqueState, group: u8, now_us: u64) {
    verify_all_modes(state, now_us);
    let act = checked_step(state, Event::EnableStart { group, now_us, enable_deadline_us: None });
    let ecmd = act.enable_for(group).expect("enable should be accepted");
    let chs = state.config.groups[group as usize].channels;
    checked_step(
        state,
        Event::HandshakeResult {
            group,
            attempt_id: ecmd.attempt_id,
            now_us: now_us + 5_000,
            confirmed_mask: chs,
            outcome: HandshakeOutcome::Confirmed,
        },
    );
    assert_eq!(
        state.groups[group as usize].drive_state,
        DriveState::OperationEnabled
    );
    assert_eq!(
        state.groups[group as usize].torque_intent,
        TorqueIntent::On
    );
}

fn single_arm_config(joints: u8) -> TorqueConfig {
    let mut cfg = TorqueConfig::default();
    cfg.channel_count = joints;
    cfg.recipient_count = joints;
    cfg.group_count = 1;
    cfg.device_count = 1;
    cfg.devices[0] = DeviceConfig::default();
    cfg.groups[0] = GroupConfig {
        id: 0,
        channels: ChannelMask::from_count(joints),
        recipients: ChannelMask::from_count(joints),
        devices: DeviceMask::bit(0),
        disable_repeats: DAMIAO_DISABLE_REPEATS,
        disable_repeat_interval_us: DAMIAO_DISABLE_REPEAT_INTERVAL_US,
        disable_deadline_us: DEFAULT_DISABLE_DEADLINE_US,
        enable_deadline_us: DEFAULT_ENABLE_DEADLINE_US,
        has_park_path: true,
    };
    for i in 0..joints {
        cfg.channels[i as usize] = ChannelConfig {
            id: i,
            device: 0,
            group: 0,
            recipient: i,
            role: JointRole::LoadBearing,
            supports_mit_damping: true,
            ..ChannelConfig::default()
        };
        cfg.recipients[i as usize] = RecipientConfig {
            id: i,
            device: 0,
            group: 0,
            channels: ChannelMask::bit(i),
            grouped_packet_mask: ChannelMask::bit(i),
            role: JointRole::LoadBearing,
            vendor: VendorKind::Damiao,
            rest_evidence_qualified: true,
        };
    }
    cfg
}

// =========================================================================
// 1. Unit Tests Per Transition & Policy (incl. B4, M4, M9, M14, m2)
// =========================================================================

#[test]
fn state_size_and_topology_validation() {
    let state_bytes = std::mem::size_of::<TorqueState>();
    let actions_bytes = std::mem::size_of::<ActionSet>();
    assert!(
        state_bytes <= 20_480,
        "TorqueState unexpectedly large: {state_bytes} bytes"
    );
    assert!(
        actions_bytes <= 10_240,
        "ActionSet unexpectedly large: {actions_bytes} bytes"
    );

    assert!(TorqueState::new(TorqueConfig::rebot_dm_default()).is_ok());
    assert!(TorqueState::new(TorqueConfig::arm_plus_underactuated_hand()).is_ok());

    // Exact max capacity (32 channels, 4 devices, 8 groups) accepted
    let mut max_cfg = TorqueConfig::default();
    max_cfg.channel_count = MAX_CHANNELS as u8;
    max_cfg.recipient_count = MAX_CHANNELS as u8;
    max_cfg.group_count = MAX_GROUPS as u8;
    max_cfg.device_count = MAX_DEVICES as u8;
    for d in 0..MAX_DEVICES as u8 {
        max_cfg.devices[d as usize] = DeviceConfig {
            id: d,
            bus_id: d,
            ..DeviceConfig::default()
        };
    }
    for g in 0..MAX_GROUPS as u8 {
        let mut ch_mask = ChannelMask::EMPTY;
        for offset in 0..4u8 {
            ch_mask.insert(g * 4 + offset);
        }
        let dev = g / 2;
        max_cfg.groups[g as usize] = GroupConfig {
            id: g,
            channels: ch_mask,
            recipients: ch_mask,
            devices: DeviceMask::bit(dev),
            ..GroupConfig::default()
        };
    }
    for c in 0..MAX_CHANNELS as u8 {
        let g = c / 4;
        let d = g / 2;
        max_cfg.channels[c as usize] = ChannelConfig {
            id: c,
            device: d,
            group: g,
            recipient: c,
            ..ChannelConfig::default()
        };
        max_cfg.recipients[c as usize] = RecipientConfig {
            id: c,
            device: d,
            group: g,
            channels: ChannelMask::bit(c),
            grouped_packet_mask: ChannelMask::bit(c),
            ..RecipientConfig::default()
        };
    }
    assert!(TorqueState::new(max_cfg).is_ok());

    // Capacity overflow rejected
    let mut bad = TorqueConfig::rebot_dm_default();
    bad.channel_count = (MAX_CHANNELS + 1) as u8;
    assert_eq!(
        bad.validate(),
        Err(ConfigError::ChannelCapacityExceeded {
            count: 33,
            max: MAX_CHANNELS
        })
    );
    let mut bad = TorqueConfig::rebot_dm_default();
    bad.device_count = (MAX_DEVICES + 1) as u8;
    assert_eq!(
        bad.validate(),
        Err(ConfigError::DeviceCapacityExceeded {
            count: 5,
            max: MAX_DEVICES
        })
    );
    let mut bad = TorqueConfig::rebot_dm_default();
    bad.group_count = (MAX_GROUPS + 1) as u8;
    assert_eq!(
        bad.validate(),
        Err(ConfigError::GroupCapacityExceeded {
            count: 9,
            max: MAX_GROUPS
        })
    );

    // B4: Cross-group channel injection into GroupConfig::channels MUST be rejected
    let mut bad = TorqueConfig::arm_plus_underactuated_hand();
    bad.groups[0].channels.insert(6); // hand channel leaked into arm group mask
    assert_eq!(
        bad.validate(),
        Err(ConfigError::MismatchedGroupTopology { group: 0 })
    );

    // M4: max_capture_age_us > 100 ms MUST be rejected; <= 100 ms accepted
    let mut bad = single_arm_config(1);
    bad.channels[0].max_capture_age_us = DEFAULT_CAPTURE_MAX_AGE_US + 1;
    assert_eq!(
        bad.validate(),
        Err(ConfigError::InvalidCaptureAge { channel: 0 })
    );
    bad.channels[0].max_capture_age_us = 50_000;
    assert!(bad.validate().is_ok());

    // M9: Damiao request lifetime > 1 s, repeats > 3, or repeat spacing < 20 ms rejected
    let mut bad = single_arm_config(1);
    bad.groups[0].disable_deadline_us = DEFAULT_DISABLE_DEADLINE_US + 1;
    assert_eq!(
        bad.validate(),
        Err(ConfigError::InvalidGroupTiming { group: 0 })
    );
    let mut bad = single_arm_config(1);
    bad.groups[0].disable_repeats = DAMIAO_DISABLE_REPEATS + 1;
    assert_eq!(
        bad.validate(),
        Err(ConfigError::InvalidGroupTiming { group: 0 })
    );
    let mut bad = single_arm_config(1);
    bad.groups[0].disable_repeat_interval_us = DAMIAO_DISABLE_REPEAT_INTERVAL_US - 1;
    assert_eq!(
        bad.validate(),
        Err(ConfigError::InvalidGroupTiming { group: 0 })
    );

    // M14: Two devices sharing one bus_id with unequal quotas rejected
    let mut bad = TorqueConfig::arm_plus_underactuated_hand();
    bad.devices[1].bus_id = 0; // devices[0].tx_quota=16, devices[1].tx_quota=8
    assert_eq!(
        bad.validate(),
        Err(ConfigError::SharedBusBudgetMismatch { bus_id: 0 })
    );

    // Active tool without qualified safe output rejected at profile load
    let mut bad = single_arm_config(1);
    bad.channels[0].role = JointRole::ActiveTool(ActiveToolSafeOutput::StopOutput);
    bad.recipients[0].role = JointRole::ActiveTool(ActiveToolSafeOutput::StopOutput);
    bad.channels[0].active_tool_qualification = ActiveToolConfig::Unqualified;
    assert_eq!(
        bad.validate(),
        Err(ConfigError::UnqualifiedActiveTool { channel: 0 })
    );

    // Invalid Damiao TIMEOUT reg (0 or > 8000) rejected; 8000 accepted
    let mut bad = single_arm_config(1);
    bad.channels[0].damiao_timeout_reg = Some(0);
    assert_eq!(
        bad.validate(),
        Err(ConfigError::InvalidDamiaoTimeoutReg { channel: 0, reg: 0 })
    );
    bad.channels[0].damiao_timeout_reg = Some(DAMIAO_TIMEOUT_MAX_REG + 1);
    assert_eq!(
        bad.validate(),
        Err(ConfigError::InvalidDamiaoTimeoutReg {
            channel: 0,
            reg: DAMIAO_TIMEOUT_MAX_REG + 1
        })
    );
    bad.channels[0].damiao_timeout_reg = Some(DAMIAO_TIMEOUT_MAX_REG);
    assert!(bad.validate().is_ok());

    // Cross-group grouped_packet_mask bleed rejected
    let mut bad = TorqueConfig::arm_plus_underactuated_hand();
    bad.recipients[6].grouped_packet_mask.insert(0);
    assert_eq!(
        bad.validate(),
        Err(ConfigError::CrossGroupRecipientBleed {
            recipient: 6,
            target: 0
        })
    );

    // m2: GROUP_OUT_OF_RANGE refusal on 1-group profile is delivered by visit_by_priority!
    let mut s = TorqueState::new(single_arm_config(1)).unwrap();
    let act = checked_step(
        &mut s,
        Event::EnableStart {
            group: 1,
            now_us: 1_000,
            enable_deadline_us: None,
        },
    );
    assert_eq!(
        act.refusal_for(1).map(|r| r.code),
        Some(RefusalCode::GroupOutOfRange)
    );
    let mut visited_refusal = None;
    act.visit_by_priority(&s, |a| {
        if let armd::torque::Action::Refusal(r) = a {
            visited_refusal = Some(r);
        }
    });
    assert_eq!(
        visited_refusal.map(|r| (r.group, r.code)),
        Some((1, RefusalCode::GroupOutOfRange))
    );
}

#[test]
fn enable_handshake_mode_timeout_session_and_attempt_correlation() {
    let mut cfg = single_arm_config(2);
    cfg.channels[0].damiao_timeout_reg = Some(900);
    cfg.channels[1].damiao_timeout_reg = Some(900);
    let mut s = TorqueState::new(cfg).unwrap();

    checked_step(
        &mut s,
        Event::ModeVerified {
            channel: 0,
            mode: ControlMode::PositionVelocity,
            now_us: 1_000,
        },
    );
    checked_step(
        &mut s,
        Event::ModeVerified {
            channel: 1,
            mode: ControlMode::PositionVelocity,
            now_us: 1_000,
        },
    );
    // Missing TIMEOUT readback -> refused
    let act = checked_step(
        &mut s,
        Event::EnableStart {
            group: 0,
            now_us: 2_000,
            enable_deadline_us: None,
        },
    );
    assert_eq!(
        act.refusal_for(0).map(|r| r.code),
        Some(RefusalCode::TimeoutMismatch)
    );

    // Readback 900 on both -> start attempt A
    checked_step(
        &mut s,
        Event::TimeoutReadback {
            channel: 0,
            timeout_reg: 900,
            now_us: 3_000,
        },
    );
    checked_step(
        &mut s,
        Event::TimeoutReadback {
            channel: 1,
            timeout_reg: 900,
            now_us: 3_000,
        },
    );
    let en_a = checked_step(
        &mut s,
        Event::EnableStart {
            group: 0,
            now_us: 4_000,
            enable_deadline_us: None,
        },
    )
    .enable_for(0)
    .unwrap();

    // B2: Ordinary CausalSample with reported_enabled=true MUST NOT arm enable!
    for c in 0..2u8 {
        let mut cs = sample_at(c, c as u64 + 1, 5_000, 0.0);
        cs.reported_enabled = Some(true);
        checked_step(&mut s, Event::CausalSample(cs));
    }
    assert_eq!(
        s.groups[0].drive_state,
        DriveState::ReadyToSwitchOn,
        "B2: ordinary reported_enabled must stay telemetry only"
    );

    // Interrupt attempt A with Stop -> FailedHold -> FaultClear -> start attempt B
    checked_step(
        &mut s,
        Event::Stop {
            groups: GroupMask::bit(0),
            kind: StopKind::Stop,
            now_us: 6_000,
        },
    );
    assert_eq!(s.groups[0].drive_state, DriveState::FailedHold);
    checked_step(
        &mut s,
        Event::FaultClear {
            groups: GroupMask::bit(0),
            now_us: 7_000,
        },
    );
    let en_b = checked_step(
        &mut s,
        Event::EnableStart {
            group: 0,
            now_us: 8_000,
            enable_deadline_us: None,
        },
    )
    .enable_for(0)
    .unwrap();
    assert_ne!(en_a.attempt_id, en_b.attempt_id);

    // B2: Delayed positive HandshakeResult AND stale WriteResult(Enable, Failed) from attempt A
    // MUST be ignored during attempt B!
    checked_step(
        &mut s,
        Event::HandshakeResult {
            group: 0,
            attempt_id: en_a.attempt_id,
            now_us: 9_000,
            confirmed_mask: ChannelMask::from_count(2),
            outcome: HandshakeOutcome::Confirmed,
        },
    );
    assert_eq!(s.groups[0].drive_state, DriveState::ReadyToSwitchOn);

    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Enable,
            en_a.attempt_id,
            en_a.generation,
            9_500,
            9_500,
            ChannelMask::from_count(2),
            MotorWriteOutcome::Failed,
        )),
    );
    assert_eq!(s.groups[0].drive_state, DriveState::ReadyToSwitchOn);

    // Correlated HandshakeResult for attempt B arms the group cleanly!
    checked_step(
        &mut s,
        Event::HandshakeResult {
            group: 0,
            attempt_id: en_b.attempt_id,
            now_us: 10_000,
            confirmed_mask: ChannelMask::from_count(2),
            outcome: HandshakeOutcome::Confirmed,
        },
    );
    assert_eq!(s.groups[0].drive_state, DriveState::OperationEnabled);

    // M11: BusLoss invalidates cached TIMEOUT session! Clearing fault and re-enabling without
    // fresh TIMEOUT readback in the new session MUST refuse with TimeoutMismatch!
    checked_step(
        &mut s,
        Event::BusLoss {
            device: 0,
            now_us: 12_000,
        },
    );
    checked_step(
        &mut s,
        Event::FaultClear {
            groups: GroupMask::bit(0),
            now_us: 13_000,
        },
    );
    let en_after_loss = checked_step(
        &mut s,
        Event::EnableStart {
            group: 0,
            now_us: 14_000,
            enable_deadline_us: None,
        },
    );
    assert_eq!(
        en_after_loss.refusal_for(0).map(|r| r.code),
        Some(RefusalCode::TimeoutMismatch)
    );
}

#[test]
fn enable_failure_interruption_and_expiry_enter_failed_hold_without_rollback() {
    for idx in 0..6usize {
        let mut s = TorqueState::new(single_arm_config(2)).unwrap();
        verify_all_modes(&mut s, 5_000);
        checked_step(&mut s, Event::CausalSample(sample_at(0, 1, 9_000, 0.42)));
        checked_step(&mut s, Event::CausalSample(sample_at(1, 2, 9_000, -0.31)));
        let ecmd = checked_step(
            &mut s,
            Event::EnableStart {
                group: 0,
                now_us: 10_000,
                enable_deadline_us: None,
            },
        )
        .enable_for(0)
        .unwrap();

        let trigger = match idx {
            0 => Event::HandshakeResult {
                group: 0,
                attempt_id: ecmd.attempt_id,
                now_us: 50_000,
                confirmed_mask: ChannelMask::EMPTY,
                outcome: HandshakeOutcome::Failed,
            },
            1 => Event::HandshakeResult {
                group: 0,
                attempt_id: ecmd.attempt_id,
                now_us: 50_000,
                confirmed_mask: ChannelMask::EMPTY,
                outcome: HandshakeOutcome::FaultReported { channel: 1 },
            },
            2 => Event::Stop {
                groups: GroupMask::bit(0),
                kind: StopKind::Stop,
                now_us: 50_000,
            },
            3 => Event::DisableRequest {
                group: 0,
                now_us: 50_000,
                explicit_release_authorized: false,
                recipient_mask_override: None,
            },
            4 => Event::MitOwnershipChange {
                group: 0,
                channels: ChannelMask::bit(0),
                target_mode: ControlMode::Impedance,
                device_wide: false,
                now_us: 50_000,
            },
            _ => Event::Release {
                now_us: 10_000 + DEFAULT_ENABLE_DEADLINE_US,
            },
        };

        let act = checked_step(&mut s, trigger);
        assert_eq!(s.groups[0].drive_state, DriveState::FailedHold, "case {idx}");
        assert_eq!(s.groups[0].enable_phase, EnablePhase::FailedHold);
        assert_eq!(s.groups[0].torque_intent, TorqueIntent::On);
        assert!(s.groups[0].faults.contains(TorqueFaultKind::EnableFailed));
        assert!(!act.any_disable());
        assert_eq!(
            act.refusal_for(0).map(|r| r.code),
            Some(RefusalCode::EnableFailed)
        );

        let t_next = s.now_us + 5_000;
        let mut s0 = sample_at(0, 10, t_next, 0.43);
        s0.reported_enabled = Some(false);
        let mut s1 = sample_at(1, 11, t_next, -0.30);
        s1.reported_enabled = Some(false);
        checked_step(&mut s, Event::CausalSample(s0));
        checked_step(&mut s, Event::CausalSample(s1));
        let rel = checked_step(&mut s, Event::Release { now_us: t_next });
        assert!(rel.hold_for(0).is_some());
        assert!(rel.hold_for(1).is_some());
    }
}

#[test]
fn hold_anchoring_freshness_staleness_mode_and_reported_enable() {
    let mut s = TorqueState::new(single_arm_config(2)).unwrap();
    enable_group_clean(&mut s, 0, 10_000);

    checked_step(&mut s, Event::CausalSample(sample_at(0, 1, 20_000, 1.0)));
    checked_step(&mut s, Event::CausalSample(sample_at(1, 2, 20_000, -0.5)));
    checked_step(
        &mut s,
        Event::Stop {
            groups: GroupMask::bit(0),
            kind: StopKind::Stop,
            now_us: 25_000,
        },
    );

    let mut sag = sample_at(0, 3, 40_000, 1.05);
    sag.reported_enabled = Some(false);
    checked_step(&mut s, Event::CausalSample(sag));
    let rel1 = checked_step(&mut s, Event::Release { now_us: 40_000 });
    assert_eq!(rel1.hold_for(0).unwrap().position_rad, 1.0);
    assert_eq!(rel1.hold_for(1).unwrap().position_rad, -0.5);

    let rel2 = checked_step(
        &mut s,
        Event::Release {
            now_us: 20_000 + DEFAULT_CAPTURE_MAX_AGE_US,
        },
    );
    assert!(rel2.hold_for(1).is_some());

    let rel3 = checked_step(
        &mut s,
        Event::Release {
            now_us: 20_000 + DEFAULT_CAPTURE_MAX_AGE_US + 1,
        },
    );
    assert!(rel3.hold_for(1).is_none());
    assert!(rel3.telemetry.unheld_mask.contains(1));
    assert!(rel3.refresh_requests.contains(1));
    assert!(rel3.hold_for(0).is_some());

    checked_step(&mut s, Event::CausalSample(sample_at(1, 4, 130_000, -0.4)));
    let rel4 = checked_step(&mut s, Event::Release { now_us: 130_000 });
    assert_eq!(rel4.hold_for(1).unwrap().position_rad, -0.4);

    // B13: device_wide=true on a device whose static device_wide_mode_switch==false MUST fence ALL
    // siblings until every channel on the device is re-verified!
    checked_step(
        &mut s,
        Event::MitOwnershipChange {
            group: 0,
            channels: ChannelMask::bit(0),
            target_mode: ControlMode::Impedance,
            device_wide: true,
            now_us: 135_000,
        },
    );
    // Re-verify ONLY channel 0 (sibling ch1 still unverified!) -> group 0 MUST remain fenced!
    checked_step(
        &mut s,
        Event::ModeVerified {
            channel: 0,
            mode: ControlMode::Impedance,
            now_us: 136_000,
        },
    );
    let en_fenced = checked_step(
        &mut s,
        Event::EnableStart {
            group: 0,
            now_us: 137_000,
            enable_deadline_us: None,
        },
    );
    assert_eq!(
        en_fenced.refusal_for(0).map(|r| r.code),
        Some(RefusalCode::ModeUnverified)
    );
    // Re-verify sibling ch1 -> fence clears!
    checked_step(
        &mut s,
        Event::ModeVerified {
            channel: 1,
            mode: ControlMode::PositionVelocity,
            now_us: 138_000,
        },
    );
    let en_ok = checked_step(
        &mut s,
        Event::EnableStart {
            group: 0,
            now_us: 139_000,
            enable_deadline_us: None,
        },
    );
    assert!(en_ok.enable_for(0).is_some());
}

#[test]
fn fault_clear_never_disables_and_preserves_intent() {
    let mut s = TorqueState::new(single_arm_config(1)).unwrap();
    verify_all_modes(&mut s, 1_000);
    checked_step(&mut s, Event::CausalSample(sample_at(0, 1, 2_000, 0.0)));
    let ecmd = checked_step(
        &mut s,
        Event::EnableStart {
            group: 0,
            now_us: 3_000,
            enable_deadline_us: None,
        },
    )
    .enable_for(0)
    .unwrap();
    checked_step(
        &mut s,
        Event::HandshakeResult {
            group: 0,
            attempt_id: ecmd.attempt_id,
            now_us: 4_000,
            confirmed_mask: ChannelMask::EMPTY,
            outcome: HandshakeOutcome::Failed,
        },
    );

    let act = checked_step(
        &mut s,
        Event::FaultClear {
            groups: GroupMask::bit(0),
            now_us: 10_000,
        },
    );
    assert!(!act.any_disable());
    assert_eq!(s.groups[0].torque_intent, TorqueIntent::On);
    assert_eq!(s.groups[0].drive_state, DriveState::QuickStopActive);

    let rel = checked_step(&mut s, Event::Release { now_us: 15_000 });
    assert!(rel.hold_for(0).is_some());
}

#[test]
fn rest_gate_k3_boundaries_causality_feetech_b7_b8_b9_and_fashionstar() {
    let mut s = TorqueState::new(single_arm_config(1)).unwrap();
    enable_group_clean(&mut s, 0, 1_000);

    // M3: Operational DisableRequest bumps stop_generation to invalidate outstanding motion!
    let gen_before = s.groups[0].stop_generation;
    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Motion,
            0,
            gen_before,
            10_000,
            10_000,
            ChannelMask::bit(0),
            MotorWriteOutcome::Sent,
        )),
    );
    checked_step(
        &mut s,
        Event::DisableRequest {
            group: 0,
            now_us: 20_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    assert!(
        s.groups[0].stop_generation > gen_before,
        "M3: DisableRequest from OperationEnabled must bump stop_generation"
    );

    // Stationary hold preserves motion boundary
    let cur_gen = s.groups[0].stop_generation;
    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Hold,
            0,
            cur_gen,
            25_000,
            25_000,
            ChannelMask::bit(0),
            MotorWriteOutcome::Sent,
        )),
    );
    assert_eq!(s.joints[0].last_motion_write_us, Some(10_000));

    // Exact t = 10_000 + 20_000 = 30_000 rejected; 30_001 accepted
    checked_step(&mut s, Event::Release { now_us: 30_000 });
    checked_step(
        &mut s,
        Event::CausalSample(sample_at(0, 1, 10_000 + REST_SETTLE_US, 0.0)),
    );
    assert_eq!(s.rest_windows[0].count, 0);

    checked_step(&mut s, Event::Release { now_us: 30_001 });
    checked_step(
        &mut s,
        Event::CausalSample(sample_at(0, 2, 10_000 + REST_SETTLE_US + 1, 0.0)),
    );
    assert_eq!(s.rest_windows[0].count, 1);

    // B8: Stale oldest snapshot at (1, 61, 121 ms) MUST NOT pass because oldest sample (1 ms) is > 100 ms old!
    let mut s_b8 = TorqueState::new(single_arm_config(1)).unwrap();
    enable_group_clean(&mut s_b8, 0, 0);
    checked_step(
        &mut s_b8,
        Event::DisableRequest {
            group: 0,
            now_us: 1_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    checked_step(&mut s_b8, Event::Release { now_us: 1_000 });
    checked_step(&mut s_b8, Event::CausalSample(sample_at(0, 1, 1_000, 0.0)));
    checked_step(&mut s_b8, Event::Release { now_us: 61_000 });
    checked_step(&mut s_b8, Event::CausalSample(sample_at(0, 2, 61_000, 0.0)));
    checked_step(&mut s_b8, Event::Release { now_us: 121_000 });
    let act_b8 = checked_step(&mut s_b8, Event::CausalSample(sample_at(0, 3, 121_000, 0.0)));
    assert!(
        act_b8.disable_for(0).is_none(),
        "B8: oldest snapshot at 1 ms is 120 ms old (> 100 ms) and must NOT authorize"
    );

    // B9: Revocation of unconsumed AuthorizedForRelease on newer non-rest sample or motion write
    checked_step(&mut s_b8, Event::Release { now_us: 141_000 });
    let act_ok = checked_step(&mut s_b8, Event::CausalSample(sample_at(0, 4, 141_000, 0.0)));
    let dcmd = act_ok.disable_for(0).expect("sliding window [61,121,141] is all <= 80ms fresh");
    assert!(is_disable_authorized(&s_b8, 0, dcmd.dispatch_id, 141_000));
    // Before TX, a motion write arrives -> revokes live authorization!
    let b8_gen = s_b8.groups[0].stop_generation;
    checked_step(
        &mut s_b8,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Motion,
            0,
            b8_gen,
            141_500,
            141_500,
            ChannelMask::bit(0),
            MotorWriteOutcome::Sent,
        )),
    );
    assert!(
        !is_disable_authorized(&s_b8, 0, dcmd.dispatch_id, 141_500),
        "B9: live write-time authorization check must return false after motion invalidation"
    );

    // B7: Feetech causality — uncorrelated or pre-settle poll rejected; correlated post-settle passes!
    let mut ft_cfg = single_arm_config(1);
    ft_cfg.devices[0].poison_silence_us = FEETECH_POISON_SILENCE_US;
    ft_cfg.channels[0].vendor = VendorKind::Feetech;
    ft_cfg.recipients[0].vendor = VendorKind::Feetech;
    let mut s_ft = TorqueState::new(ft_cfg).unwrap();
    enable_group_clean(&mut s_ft, 0, 1_000);
    // Motion write at t = 10_000 -> settle boundary is strictly > 30_000
    checked_step(
        &mut s_ft,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::Motion,
            0,
            0,
            10_000,
            10_000,
            ChannelMask::bit(0),
            MotorWriteOutcome::Sent,
        )),
    );
    checked_step(
        &mut s_ft,
        Event::DisableRequest {
            group: 0,
            now_us: 15_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    // Uncorrelated sample (poll_issued_us = None) MUST NOT count!
    checked_step(&mut s_ft, Event::Release { now_us: 40_000 });
    checked_step(&mut s_ft, Event::CausalSample(sample_at(0, 1, 40_000, 0.0)));
    assert_eq!(s_ft.rest_windows[0].count, 0, "B7: uncorrelated Feetech sample rejected");

    // Poll issued BEFORE settle (poll_us = 25_000 <= 30_000), reply arrives after settle (rx = 45_000) -> REJECTED!
    checked_step(&mut s_ft, Event::Release { now_us: 45_000 });
    checked_step(
        &mut s_ft,
        Event::CausalSample(feetech_sample_at(0, 2, 25_000, 45_000, 0.0)),
    );
    assert_eq!(
        s_ft.rest_windows[0].count, 0,
        "B7: Feetech poll issued before settle must be rejected even if reply arrives after settle"
    );

    // SerialTimeout at 50_000 poisons until 70_000; 3 correlated post-silence polls pass!
    checked_step(
        &mut s_ft,
        Event::SerialTimeout {
            device: 0,
            now_us: 50_000,
        },
    );
    for (id, t) in [(3u64, 70_000u64), (4, 80_000), (5, 90_000)] {
        checked_step(&mut s_ft, Event::Release { now_us: t });
        let a = checked_step(
            &mut s_ft,
            Event::CausalSample(feetech_sample_at(0, id, t, t, 0.0)),
        );
        if id == 5 {
            assert!(a.disable_for(0).is_some(), "correlated post-silence Feetech passes");
        }
    }

    // FashionStar unqualified rest evidence refused immediately
    let mut fs_cfg = single_arm_config(1);
    fs_cfg.channels[0].vendor = VendorKind::FashionStar;
    fs_cfg.recipients[0].vendor = VendorKind::FashionStar;
    fs_cfg.recipients[0].rest_evidence_qualified = false;
    let mut s_fs = TorqueState::new(fs_cfg).unwrap();
    enable_group_clean(&mut s_fs, 0, 1_000);
    let act_fs = checked_step(
        &mut s_fs,
        Event::DisableRequest {
            group: 0,
            now_us: 10_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    assert_eq!(
        act_fs.refusal_for(0).map(|r| r.code),
        Some(RefusalCode::RestEvidenceUnqualified)
    );
}

#[test]
fn dispatch_correlation_b1_b5_b10_repeats_and_partial_outcomes() {
    let mut s = TorqueState::new(single_arm_config(2)).unwrap();
    enable_group_clean(&mut s, 0, 1_000);

    // B5: Requesting only 1 singleton recipient of a 2-recipient group MUST be refused!
    let partial_req = checked_step(
        &mut s,
        Event::DisableRequest {
            group: 0,
            now_us: 5_000,
            explicit_release_authorized: false,
            recipient_mask_override: Some(ChannelMask::bit(0)),
        },
    );
    assert_eq!(
        partial_req.refusal_for(0).map(|r| r.code),
        Some(RefusalCode::RecipientMaskInvalid)
    );

    // Full-group disable request
    checked_step(
        &mut s,
        Event::DisableRequest {
            group: 0,
            now_us: 10_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    let mut auth = None;
    for (k, t) in [(1u64, 40_000u64), (2, 50_000), (3, 60_000)] {
        checked_step(&mut s, Event::Release { now_us: t });
        checked_step(&mut s, Event::CausalSample(sample_at(0, k * 10, t, 0.0)));
        let a = checked_step(&mut s, Event::CausalSample(sample_at(1, k * 10 + 1, t, 0.0)));
        if k == 3 {
            auth = a.disable_for(0);
        }
    }
    let d0 = auth.expect("gate authorized");

    // B1: Split callbacks (device/recipient 0 then recipient 1) aggregate into ONE repeat (not 2!),
    // AND duplicate callback for recipient 0 is ignored!
    let r0_sent = WriteResult::uniform(
        0,
        0,
        WriteKind::DisableRequested,
        d0.dispatch_id,
        d0.generation,
        61_000,
        61_000,
        ChannelMask::bit(0),
        MotorWriteOutcome::Sent,
    );
    checked_step(&mut s, Event::WriteResult(r0_sent));
    assert_eq!(
        s.groups[0].torque_intent,
        TorqueIntent::Off,
        "first Sent commits Off immediately"
    );
    // Duplicate callback for r0 MUST NOT advance repeat count!
    checked_step(&mut s, Event::WriteResult(r0_sent));
    assert_eq!(s.groups[0].disable_tx.unwrap().repeats_completed, 0);

    // Second recipient reports Deferred -> aggregates with r0 into repeat 1 (B1), r1 still NOT physically Sent off!
    let r1_def = WriteResult::uniform(
        0,
        0,
        WriteKind::DisableRequested,
        d0.dispatch_id,
        d0.generation,
        61_500,
        61_500,
        ChannelMask::bit(1),
        MotorWriteOutcome::Deferred,
    );
    checked_step(&mut s, Event::WriteResult(r1_def));
    assert_eq!(s.groups[0].disable_tx.unwrap().repeats_completed, 1);

    // B10: Recipient 1 (which was Deferred!) now trips thermal while group intent is ALREADY Off!
    // Thermal MUST preempt ordinary repeats and emit DisableProtective with reserved budget!
    let hot = checked_step(
        &mut s,
        Event::Thermal {
            channel: 1,
            temperature_c: 75.0,
            now_us: 65_000,
        },
    );
    let dp = hot
        .disable_for(0)
        .expect("B10: thermal on unresolved recipient must schedule DisableProtective");
    assert_eq!(dp.kind, DisableKind::Protective);
    assert!(dp.use_reserved_budget);
    assert!(dp.recipients.contains(1));

    // B1: Delayed stale callback with old d0.dispatch_id MUST NOT match new protective dispatch dp!
    checked_step(
        &mut s,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::DisableRequested,
            d0.dispatch_id,
            d0.generation,
            66_000,
            66_000,
            ChannelMask::from_count(2),
            MotorWriteOutcome::Sent,
        )),
    );
    assert!(
        s.groups[0].pending_disable_dispatch.is_some_and(|p| p.dispatch_id == dp.dispatch_id),
        "B1: stale dispatch_id must not reconcile live dispatch"
    );
}

#[test]
fn thermal_derate_motion_m7_per_channel_damping_m8_and_delayed_cool_m6() {
    let mut cfg = single_arm_config(2);
    for c in 0..2 {
        cfg.channels[c].desired_mode = ControlMode::Impedance;
        cfg.channels[c].supports_mit_damping = true;
        cfg.channels[c].thermal = ThermalConfig {
            derate_start_c: Some(50.0),
            trip_c: 70.0,
        };
    }
    // M8: Two MIT channels with DIFFERENT damping durations (10 ms vs 50 ms)
    cfg.channels[0].damping = DampingConfig {
        duration_us: 10_000,
        kd: 1.0,
        max_torque_nm: 3.0,
    };
    cfg.channels[1].damping = DampingConfig {
        duration_us: 50_000,
        kd: 2.0,
        max_torque_nm: 5.0,
    };
    let mut s = TorqueState::new(cfg).unwrap();
    enable_group_clean(&mut s, 0, 1_000);

    // M7: Warm temperature scales MotionAllowed.thermal_derate_scales authoritatively
    checked_step(
        &mut s,
        Event::Thermal {
            channel: 0,
            temperature_c: 60.0, // 0.5
            now_us: 10_000,
        },
    );
    let m_act = checked_step(
        &mut s,
        Event::MotionCommand {
            group: 0,
            channels: ChannelMask::from_count(2),
            now_us: 11_000,
        },
    );
    let ma = m_act.motion_allowed[0].expect("motion allowed");
    assert!((ma.thermal_derate_scales[0] - 0.5).abs() < 1e-6);
    assert!((ma.thermal_derate_scales[1] - 1.0).abs() < 1e-6);

    // M6: Hot sample at t=20_000 trips thermal; delayed older cool sample (rx=15_000) MUST NOT clear hot mask!
    let mut hot_s = sample_at(0, 10, 20_000, 0.0);
    hot_s.temperature_c = Some(72.0);
    let a_trip = checked_step(&mut s, Event::CausalSample(hot_s));
    assert_eq!(s.groups[0].drive_state, DriveState::ProtectiveDamping);
    assert_eq!(a_trip.damp_for(0).unwrap().end_us, 30_000); // 20_000 + 10_000
    assert_eq!(a_trip.damp_for(1).unwrap().end_us, 70_000); // 20_000 + 50_000

    let mut old_cool = sample_at(0, 11, 15_000, 0.0);
    old_cool.now_us = 25_000;
    old_cool.temperature_c = Some(40.0);
    checked_step(&mut s, Event::CausalSample(old_cool));
    assert!(
        s.groups[0].thermal_tripped_mask.contains(0),
        "M6: out-of-order cool sample must NOT clear thermal trip"
    );

    // M8: At t = 35_000 (past ch0's 30_000 end, before ch1's 70_000 end): ONLY ch1 still damps!
    let r_mid = checked_step(&mut s, Event::Release { now_us: 35_000 });
    assert!(r_mid.damp_for(0).is_none(), "M8: ch0 stopped damping at its 10 ms end");
    assert!(r_mid.damp_for(1).is_some(), "M8: ch1 still damping until 50 ms end");

    // At t = 70_000: ch1 ends -> transitions to DisableProtective with reserved budget!
    let r_done = checked_step(&mut s, Event::Release { now_us: 70_000 });
    assert_eq!(s.groups[0].drive_state, DriveState::ProtectiveDisabling);
    assert!(r_done
        .disable_for(0)
        .is_some_and(|d| d.kind == DisableKind::Protective && d.use_reserved_budget));
}

#[test]
fn fu_panic_park_authority_b3_m1_m2_and_safehold_b11_b12() {
    // B3, M1, M2: WorkerPanic park handoff, Stop cancellation, and external DisableRequest fencing
    let mut s1 = TorqueState::new(TorqueConfig::arm_plus_underactuated_hand()).unwrap();
    enable_group_clean(&mut s1, 0, 1_000);
    enable_group_clean(&mut s1, 1, 1_000);
    for c in 0..12u8 {
        checked_step(&mut s1, Event::CausalSample(sample_at(c, c as u64 + 1, 5_000, 0.0)));
    }
    let wp = checked_step(
        &mut s1,
        Event::Panic {
            tier: PanicTier::WorkerPanic { thread_tag: 7 },
            now_us: 10_000,
        },
    );
    let park_req = wp.park_for(0).expect("arm group requests park");
    assert!(wp.park_for(1).is_none(), "hand group must NOT park");

    // M1: Before ParkAccepted, releases MUST continue emitting holds (zero hold-to-park gap)!
    let r_pre_accept = checked_step(&mut s1, Event::Release { now_us: 12_000 });
    assert!(
        r_pre_accept.hold_for(0).is_some(),
        "M1: holds continue until park capability is accepted"
    );

    // M2: External DisableRequest is refused with INTERNAL_FAULT while worker panic is latched!
    let ext_dis = checked_step(
        &mut s1,
        Event::DisableRequest {
            group: 0,
            now_us: 13_000,
            explicit_release_authorized: false,
            recipient_mask_override: None,
        },
    );
    assert_eq!(
        ext_dis.refusal_for(0).map(|r| r.code),
        Some(RefusalCode::InternalFault)
    );

    // B3: Stop cancels pending park; delayed ParkSettled(park_req.park_id, true) MUST NOT open disable!
    let mut s_cancelled = s1;
    checked_step(
        &mut s_cancelled,
        Event::Stop {
            groups: GroupMask::bit(0),
            kind: StopKind::Stop,
            now_us: 15_000,
        },
    );
    checked_step(
        &mut s_cancelled,
        Event::ParkSettled {
            group: 0,
            park_id: park_req.park_id,
            succeeded: true,
            now_us: 20_000,
        },
    );
    assert!(
        s_cancelled.groups[0].disable_tx.is_none(),
        "B3: Stop-cancelled ParkSettled must NOT open automatic disable"
    );

    // Valid flow: ParkAccepted -> holds suppressed while parking -> ParkSettled(true) opens arm disable only!
    checked_step(
        &mut s1,
        Event::ParkAccepted {
            group: 0,
            park_id: park_req.park_id,
            now_us: 14_000,
        },
    );
    let r_parking = checked_step(&mut s1, Event::Release { now_us: 16_000 });
    assert!(r_parking.hold_for(0).is_none(), "holds paused while accepted park executes");
    assert!(r_parking.hold_for(6).is_some(), "hand group still holding grasp");
    checked_step(
        &mut s1,
        Event::ParkSettled {
            group: 0,
            park_id: park_req.park_id,
            succeeded: true,
            now_us: 20_000,
        },
    );
    assert!(s1.groups[0].disable_tx.is_some());
    assert!(s1.groups[1].disable_tx.is_none());

    // B11: Two devices with different panic_bus_loss_limit_us in SafeHold track independent timers!
    let mut cfg = TorqueConfig::default();
    cfg.channel_count = 2;
    cfg.recipient_count = 2;
    cfg.group_count = 1;
    cfg.device_count = 2;
    cfg.devices[0] = DeviceConfig {
        id: 0,
        bus_id: 0,
        panic_bus_loss_limit_us: 500_000,
        ..DeviceConfig::default()
    };
    cfg.devices[1] = DeviceConfig {
        id: 1,
        bus_id: 1,
        panic_bus_loss_limit_us: 200_000,
        ..DeviceConfig::default()
    };
    cfg.groups[0] = GroupConfig {
        id: 0,
        channels: ChannelMask::from_count(2),
        recipients: ChannelMask::from_count(2),
        devices: DeviceMask::bit(0).union(DeviceMask::bit(1)),
        ..GroupConfig::default()
    };
    for i in 0..2u8 {
        cfg.channels[i as usize] = ChannelConfig {
            id: i,
            device: i,
            group: 0,
            recipient: i,
            ..ChannelConfig::default()
        };
        cfg.recipients[i as usize] = RecipientConfig {
            id: i,
            device: i,
            group: 0,
            channels: ChannelMask::bit(i),
            grouped_packet_mask: ChannelMask::bit(i),
            ..RecipientConfig::default()
        };
    }
    let mut s2 = TorqueState::new(cfg).unwrap();
    enable_group_clean(&mut s2, 0, 1_000);
    checked_step(&mut s2, Event::CausalSample(sample_at(0, 1, 5_000, 0.0)));
    checked_step(&mut s2, Event::CausalSample(sample_at(1, 2, 5_000, 0.0)));
    checked_step(
        &mut s2,
        Event::Panic {
            tier: PanicTier::CaughtControlPanic,
            now_us: 10_000,
        },
    );
    // Device 0 goes stale at t = 120_000 while Device 1 stays fresh!
    checked_step(&mut s2, Event::CausalSample(sample_at(1, 3, 120_000, 0.0)));
    let r_a = checked_step(&mut s2, Event::Release { now_us: 120_000 });
    assert!(!r_a.any_disable());
    // Keep Dev 1 fresh until 250_000, then Dev 1 goes stale at 360_000 (Dev 0 elapsed 240ms < 500ms; Dev 1 elapsed 0ms < 200ms!)
    checked_step(&mut s2, Event::CausalSample(sample_at(1, 4, 250_000, 0.0)));
    let r_b = checked_step(&mut s2, Event::Release { now_us: 360_000 });
    assert!(
        !r_b.any_disable(),
        "B11: Device 1 must NOT borrow Device 0's elapsed loss time!"
    );
    // Repeated CaughtControlPanic MUST be idempotent and NOT clear Device 0/1 timers!
    checked_step(
        &mut s2,
        Event::Panic {
            tier: PanicTier::CaughtControlPanic,
            now_us: 370_000,
        },
    );
    assert_eq!(s2.devices[0].safe_hold_bus_loss_since_us, Some(120_000));
    assert_eq!(s2.devices[1].safe_hold_bus_loss_since_us, Some(360_000));

    // At t = 560_000 (Dev 1 elapsed 200ms >= 200ms): DRV-F1 governing rule — bus loss alone
    // latches BusLoss fault and leaves holding unconfirmed without issuing any protective disable.
    let r_trip = checked_step(&mut s2, Event::Release { now_us: 560_000 });
    assert!(
        !r_trip.any_disable(),
        "DRV-F1: bus loss alone in SafeHold must NOT emit protective disable"
    );
    assert_eq!(s2.groups[0].drive_state, DriveState::SafeHold);
    assert!(s2.groups[0].faults.contains(TorqueFaultKind::BusLoss));
    assert_eq!(s2.groups[0].torque_intent, TorqueIntent::On);

    // B12: Thermal protective disable during SafeHold with zero-write expiry resumes SafeHold and
    // holds once feedback returns!
    checked_step(
        &mut s2,
        Event::Thermal {
            channel: 0,
            temperature_c: 95.0,
            now_us: 560_000,
        },
    );
    let r_therm = checked_step(&mut s2, Event::Release { now_us: 560_000 });
    let dp = r_therm.disable_for(0).expect("thermal trip in SafeHold must emit ProtectiveThermal");
    assert_eq!(dp.origin, DisableOrigin::ProtectiveThermal);
    checked_step(
        &mut s2,
        Event::Thermal {
            channel: 0,
            temperature_c: 30.0,
            now_us: 560_000 + DEFAULT_DISABLE_DEADLINE_US,
        },
    );
    checked_step(
        &mut s2,
        Event::WriteResult(WriteResult::uniform(
            0,
            0,
            WriteKind::DisableProtective,
            dp.dispatch_id,
            dp.generation,
            560_000 + DEFAULT_DISABLE_DEADLINE_US,
            560_000 + DEFAULT_DISABLE_DEADLINE_US,
            ChannelMask::from_count(2),
            MotorWriteOutcome::Deferred,
        )),
    );
    assert_eq!(
        s2.groups[0].drive_state,
        DriveState::SafeHold,
        "B12: zero-write expiry resumes SafeHold instead of stranding ProtectiveDisabling"
    );
    let t_rec = s2.now_us + 10_000;
    checked_step(&mut s2, Event::CausalSample(sample_at(0, 20, t_rec, 0.1)));
    checked_step(&mut s2, Event::CausalSample(sample_at(1, 21, t_rec, 0.2)));
    let r_resumed = checked_step(&mut s2, Event::Release { now_us: t_rec });
    assert!(r_resumed.hold_for(0).is_some());
    assert!(r_resumed.hold_for(1).is_some());
}
