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
        (deadline, deadline),
        (
            deadline + Duration::from_millis(1),
            deadline + Duration::from_millis(2),
        ),
        (start + Duration::from_millis(1), start),
        (start + Duration::from_millis(1), deadline),
    ] {
        assert_eq!(
            snapshot_into(&sample(true, at), start, deadline, now, &mut out),
            (now >= deadline).then_some(ProbeReport::PASSIVE),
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
        Some(ProbeReport::PASSIVE),
    );
    assert_eq!(out, [AxisProbe::Silent; DOF]);
}
