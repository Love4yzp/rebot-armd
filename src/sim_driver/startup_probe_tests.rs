use super::*;
use crate::sim_driver::{SimMode, SimState};

const DOF: usize = 3;

fn sample(enabled: bool, at: Instant) -> Shared {
    Shared {
        latest: Some(SimState {
            v: 2,
            kind: "state".into(),
            session: 1,
            writer_id: 7,
            hello_nonce: None,
            seq: 2,
            applied_seq: 0,
            enable_seq: 0,
            modes: vec![SimMode::PosVel; DOF],
            mode_seq: vec![0; DOF],
            enabled,
            q: vec![0.3, 0.1, 0.2],
            dq: vec![0.0; DOF],
            tau: vec![0.0; DOF],
            temp: vec![25.0; DOF],
            loads: None,
            t: 0.0,
        }),
        received_at: Some(at),
        enable_ack_at: None,
        continuity_epoch: 1,
        incompatible: false,
    }
}

#[test]
fn sim_hold_requires_fresh_applied_state_from_its_writer() {
    let sent = Instant::now();
    let now = sent + Duration::from_millis(1);
    let tx = HoldTx::new(3, sent, &[
        Some(SimTarget::PosVel { q: 0.0, vlim: 0.0 }),
        None,
        Some(SimTarget::PosVel { q: 0.0, vlim: 0.0 }),
    ]);
    let mut rx = sample(true, now);
    assert_eq!(tx.live_on_mask(&rx, 1, 7, now), 0);
    rx.latest.as_mut().unwrap().applied_seq = 3;
    assert_eq!(tx.live_on_mask(&rx, 1, 7, now), 0b101);
    assert_eq!(tx.live_on_mask(&rx, 1, 8, now), 0);
    assert_eq!(tx.live_on_mask(&rx, 2, 7, now), 0);
    assert_eq!(tx.live_on_mask(&rx, 1, 7, now + SIM_FEEDBACK_STALE + Duration::from_nanos(1)), 0);
    rx.received_at = Some(sent);
    assert_eq!(tx.live_on_mask(&rx, 1, 7, now), 0);
    rx.received_at = Some(now);
    rx.latest.as_mut().unwrap().enabled = false;
    assert_eq!(tx.live_on_mask(&rx, 1, 7, now), 0);
}

#[test]
fn sim_startup_hold_uses_the_modes_from_the_energized_snapshot() {
    let start = Instant::now();
    let now = start + Duration::from_millis(1);
    let mut rx = sample(true, now);
    let modes = &mut rx.latest.as_mut().unwrap().modes;
    modes[1] = SimMode::Mit;
    let mut axes = [AxisProbe::Unknown; DOF];
    assert!(snapshot_into(&rx, start, now + Duration::from_millis(1), now, &mut axes).is_some());
    let mut commands = [None; DOF];
    copy_hold_modes(&rx.latest.as_ref().unwrap().modes, &mut commands, &mut axes);
    assert_eq!(commands, [Some(JointMode::Position), Some(JointMode::Mit), Some(JointMode::Position)]);
    for (axis, reported) in axes.into_iter().zip(&rx.latest.as_ref().unwrap().modes) {
        assert!(matches!(axis, AxisProbe::Answered { mode: Some(mode), .. } if mode.value == *reported as u8 && mode.verified_at == now));
    }
}

#[test]
fn sim_startup_sample_reports_all_axes_without_enable_ack() {
    let start = Instant::now();
    let at = start + Duration::from_millis(1);
    let deadline = at + Duration::from_millis(5);
    for (enabled, torque) in [(true, TorqueReg::On), (false, TorqueReg::Off)] {
        let mut out = [AxisProbe::Silent; DOF];
        assert_eq!(
            snapshot_into(&sample(enabled, at), start, deadline, at, &mut out),
            Some(ProbeReport {
                rx: 1,
                ..ProbeReport::PASSIVE
            }),
        );
        assert_eq!(
            out,
            [AxisProbe::Answered {
                torque,
                fault: None,
                mode: None,
                position_fresh: true,
                at,
            }; DOF],
        );
    }
}

#[test]
fn sim_startup_sample_rejects_stale_and_late_packets() {
    let start = Instant::now();
    let deadline = start + Duration::from_millis(5);
    let mut out = [AxisProbe::Silent; DOF];
    for (at, now) in [
        (start - Duration::from_millis(1), start),
        (start, start),
        (start + Duration::from_millis(1), start),
    ] {
        assert_eq!(
            snapshot_into(&sample(true, at), start, deadline, now, &mut out),
            None,
        );
        assert_eq!(out, [AxisProbe::Silent; DOF]);
    }
    let at = start + Duration::from_millis(1);
    let now = at + SIM_FEEDBACK_STALE + Duration::from_millis(1);
    assert_eq!(
        snapshot_into(
            &sample(true, at),
            start,
            now + Duration::from_millis(1),
            now,
            &mut out
        ),
        None,
    );
    assert_eq!(out, [AxisProbe::Silent; DOF]);
}

#[test]
fn sim_startup_sample_after_window_does_not_prove_silence() {
    let start = Instant::now();
    let deadline = start + Duration::from_millis(5);
    for (enabled, at) in [(false, deadline), (true, deadline + Duration::from_millis(1))] {
        let mut out = [AxisProbe::Silent; DOF];
        assert_eq!(
            snapshot_into(&sample(enabled, at), start, deadline, at, &mut out),
            Some(failed(ProbeFailure::Incomplete)),
        );
        assert_eq!(out, [AxisProbe::Silent; DOF]);
    }
}

#[test]
fn sim_startup_sample_at_deadline_checks_in_window_state_before_silence() {
    let start = Instant::now();
    let deadline = start + Duration::from_millis(5);
    let at = deadline - Duration::from_micros(500);
    let rx = sample(true, at);
    let mut out = [AxisProbe::Silent; DOF];
    assert_eq!(
        snapshot_into(&rx, start, deadline, deadline, &mut out),
        Some(ProbeReport { rx: 1, ..ProbeReport::PASSIVE }),
    );
    assert_eq!(
        out,
        [AxisProbe::Answered {
            torque: TorqueReg::On,
            fault: None,
            mode: None,
            position_fresh: true,
            at,
        }; DOF],
    );
    assert_eq!(
        snapshot_into(&rx, start, deadline, at + SIM_FEEDBACK_STALE + Duration::from_nanos(1), &mut out),
        Some(failed(ProbeFailure::Incomplete)),
    );
}

#[test]
fn sim_startup_sample_rejects_missing_or_partial_packets() {
    let start = Instant::now();
    let at = start + Duration::from_millis(1);
    let deadline = at + Duration::from_millis(5);
    let mut rx = sample(false, at);
    let mut partial = rx.latest.take().unwrap();
    partial.q.pop();
    let packet = serde_json::to_vec(&partial).unwrap();
    assert!(crate::sim_driver::parse_state(&packet, DOF).is_none());
    partial.q.extend([f32::INFINITY]);
    let packet = serde_json::to_vec(&partial).unwrap();
    assert!(crate::sim_driver::parse_state(&packet, DOF).is_none());
    let mut out = [AxisProbe::Silent; DOF];
    assert_eq!(snapshot_into(&rx, start, deadline, at, &mut out), None);
    assert_eq!(
        snapshot_into(&rx, start, deadline, deadline, &mut out),
        Some(ProbeReport { queried: true, ..ProbeReport::PASSIVE }),
    );
    assert_eq!(out, [AxisProbe::Silent; DOF]);
}
