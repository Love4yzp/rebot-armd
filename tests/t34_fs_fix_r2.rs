use std::sync::{
    atomic::{AtomicBool, AtomicU64, Ordering},
    Arc,
};
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{ReleaseIo, RtDriverExt, StopOutput};
use armd::driver::{
    ArmDriver, DisableKind, FashionStarArmDriver, JointTarget, RestPoseGateStatus,
    StoppedDisableGate, TorqueOutcome, TorqueProgress, TxBatchOutcome,
};
use armd::protocol::fashionstar as wire;
use armd::rt_core::urgent::EstopGate;
use armd::transport::{DriverClock, MockClock, Transport, TransportError};

struct Line {
    clock: MockClock,
    input: Vec<u8>,
    delivered: Vec<Vec<u8>>,
    reply_at_rest: bool,
    pending_reply: bool,
    delayed_reply: Option<(u8, Vec<u8>)>,
    fence_ready: bool,
    stop_after_query: Option<Arc<AtomicU64>>,
}

impl Transport for Line {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(Arc::new(self.clock.clone()))
    }

    fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
        panic!("unexpected legacy read")
    }

    fn write(&mut self, _: &[u8]) -> Result<usize, TransportError> {
        panic!("unexpected legacy write")
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        panic!("unexpected legacy flush")
    }

    fn clear_input_buffer(&mut self) {
        panic!("unexpected legacy input clear")
    }
}

impl Line {
    fn read_once(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
        let n = out.len().min(self.input.len());
        out[..n].copy_from_slice(&self.input[..n]);
        self.input.drain(..n);
        if n != 0 && self.input.is_empty() {
            self.pending_reply = false;
        }
        Ok(n)
    }

    fn submit(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
        assert!(!self.pending_reply, "submitted before the previous reply");
        self.delivered.push(packet.to_vec());
        if self.reply_at_rest && packet[2] == wire::CMD_QUERY_SERVO_ANGLE {
            self.pending_reply = true;
            let reply = wire::build_packet_with_header(
                wire::FASHIONSTAR_RESPONSE_HEADER,
                packet[4],
                wire::CMD_QUERY_SERVO_ANGLE,
                &0_i16.to_le_bytes(),
            );
            if let Some((_, delayed)) = self
                .delayed_reply
                .as_mut()
                .filter(|(id, _)| *id == packet[4])
            {
                assert!(delayed.is_empty());
                *delayed = reply;
            } else {
                self.input.extend(reply);
            }
        }
        if packet[2] == wire::CMD_QUERY_SERVO_ANGLE {
            if let Some(stop) = self.stop_after_query.take() {
                stop.fetch_add(1, Ordering::SeqCst);
            }
        }
        Ok(packet.len())
    }

    fn recover(&mut self) -> Result<bool, TransportError> {
        if !self.fence_ready {
            return Ok(false);
        }
        self.input.clear();
        self.pending_reply = false;
        self.delayed_reply = None;
        Ok(true)
    }
}

type Driver = FashionStarArmDriver<Line>;

fn rig() -> (Driver, MockClock, Arc<AtomicU64>) {
    let clock = MockClock::new();
    let mut driver = FashionStarArmDriver::new(
        Line {
            clock: clock.clone(),
            input: Vec::new(),
            delivered: Vec::new(),
            reply_at_rest: false,
            pending_reply: false,
            delayed_reply: None,
            fence_ready: true,
            stop_after_query: None,
        },
        (1..=6).collect(),
    )
    .with_bounded_serial_io(Line::read_once, Line::submit, Line::recover);
    let stop = Arc::new(AtomicU64::new(0));
    driver.set_estop_gate(
        EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)))
            .with_owner_stop_gen(stop.clone()),
    );
    (driver, clock, stop)
}

fn begin(driver: &mut Driver, clock: &MockClock, seq: u64, tx: u16) -> Instant {
    let cutoff = clock.now() + Duration::from_millis(10);
    driver.begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: cutoff,
        rx_remaining: driver.rt_io_bounds().max_rx_per_release,
        tx_remaining: tx,
    });
    cutoff
}

fn motion_targets(release: u16) -> [JointTarget; 6] {
    std::array::from_fn(|axis| JointTarget::position(0.1 * (release * 10 + axis as u16 + 1) as f32))
}

#[test]
fn eight_tx_budget_sends_all_six_motion_axes_before_two_queries() {
    let (mut driver, clock, _) = rig();
    driver.transport_mut().reply_at_rest = true;
    let cutoff = begin(&mut driver, &clock, 1, 8);
    let mut states = Vec::with_capacity(6);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    assert_eq!(
        driver
            .write_joint_targets_bounded(&motion_targets(0))
            .unwrap(),
        TxBatchOutcome::Complete
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 8);

    let expected = (1..=6)
        .map(|id| wire::build_set_angle(id, wire::rad_to_tenth_deg(0.1 * id as f32), 20, 1000))
        .chain((1..=2).map(wire::build_query_angle))
        .collect::<Vec<_>>();
    assert_eq!(driver.transport().delivered, expected);
}

#[test]
fn budgets_below_query_reservation_send_motion_without_queries_and_resume_fairly() {
    for budget in [4_u16, 2, 1] {
        let (mut driver, clock, _) = rig();
        let releases = 6_u16.div_ceil(budget);
        let mut states = Vec::with_capacity(6);
        let mut expected = Vec::new();
        for release in 0..releases {
            let cutoff = begin(&mut driver, &clock, u64::from(release + 1), budget);
            driver
                .read_joint_states_budgeted(&mut states, cutoff, 16)
                .unwrap();
            let targets = motion_targets(release);
            assert_eq!(
                driver.write_joint_targets_bounded(&targets).unwrap(),
                if release + 1 == releases {
                    TxBatchOutcome::Complete
                } else {
                    TxBatchOutcome::Deferred {
                        pending: usize::from(6 - (release + 1) * budget),
                    }
                }
            );
            driver.service_post_output().unwrap();
            let used = driver.end_release();
            let count = budget.min(6 - release * budget);
            assert_eq!((used.tx, used.rx), (count, 0));
            for axis in (release * budget)..(release * budget + count) {
                expected.push(wire::build_set_angle(
                    axis as u8 + 1,
                    wire::rad_to_tenth_deg(targets[axis as usize].position),
                    20,
                    1000,
                ));
            }
            clock.advance(Duration::from_millis(20));
        }
        assert_eq!(driver.transport().delivered, expected);
    }
}

#[test]
fn stop_generation_reset_restarts_motion_from_first_axis() {
    let (mut driver, clock, stop) = rig();
    let mut states = Vec::with_capacity(6);
    let cutoff = begin(&mut driver, &clock, 1, 2);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver
        .write_joint_targets_bounded(&motion_targets(0))
        .unwrap();
    assert_eq!(driver.end_release().tx, 2);

    stop.store(1, Ordering::SeqCst);
    let cutoff = begin(&mut driver, &clock, 2, 2);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver
        .write_joint_targets_bounded(&motion_targets(1))
        .unwrap();
    assert_eq!(driver.end_release().tx, 2);
    assert_eq!(
        &driver.transport().delivered[2..],
        &[
            wire::build_set_angle(1, wire::rad_to_tenth_deg(1.1), 20, 1000),
            wire::build_set_angle(2, wire::rad_to_tenth_deg(1.2), 20, 1000),
        ]
    );
}

#[test]
fn verified_rest_allows_all_six_disable_frames_before_queries() {
    let (mut driver, clock, _) = rig();
    driver.transport_mut().reply_at_rest = true;
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints: [0, 1, 2, 3, 4, 5, 0, 0],
        arm_joints_len: 6,
        rest_positions: [0.; 8],
        rest_pose_tolerance_rad: 0.01,
    });
    let advertised = driver.rt_io_bounds().max_tx_per_release;
    let mut states = Vec::with_capacity(6);
    begin(&mut driver, &clock, 1, advertised);
    assert_eq!(
        driver.write_stop_hold(&motion_targets(0)).unwrap(),
        StopOutput::Sent { mask: 0x3f }
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 9);
    clock.advance(Duration::from_millis(20));
    for seq in 2..=8 {
        let cutoff = begin(&mut driver, &clock, seq, advertised);
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap();
        driver.service_post_output().unwrap();
        assert_eq!(driver.end_release().tx, if seq == 2 { 3 } else { 4 });
        assert_eq!(
            driver.rest_pose_gate_status() == RestPoseGateStatus::Confirmed,
            seq >= 7
        );
        clock.advance(Duration::from_millis(20));
    }
    driver.transport_mut().delivered.clear();
    let cutoff = begin(&mut driver, &clock, 9, 8);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    assert_eq!(
        driver.rest_pose_gate_status(),
        RestPoseGateStatus::Confirmed
    );
    assert_eq!(
        driver
            .begin_disable_torque_budgeted(
                DisableKind::DisableRequested {
                    started_at: clock.now(),
                },
                0,
            )
            .unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 8);
    assert_eq!(
        driver.transport().delivered[..6],
        (1..=6)
            .map(|id| wire::build_set_torque(id, false))
            .collect::<Vec<_>>()
    );
    assert_eq!(
        driver.transport().delivered[6..],
        [wire::build_query_angle(1), wire::build_query_angle(2)]
    );
}

#[test]
fn torque_poll_drains_delayed_query_before_retrying_enable() {
    let (mut driver, clock, _) = rig();
    driver.transport_mut().reply_at_rest = true;
    driver.transport_mut().delayed_reply = Some((1, Vec::new()));
    let query = wire::build_query_angle(1);
    begin(&mut driver, &clock, 1, 7);
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().rx, 0);
    assert_eq!(
        driver.transport().delivered.as_slice(),
        std::slice::from_ref(&query)
    );

    clock.advance(Duration::from_millis(20));
    let cutoff = begin(&mut driver, &clock, 2, 6);
    let pending = TorqueProgress::Pending { wake: clock.now() };
    assert_eq!(driver.begin_torque_budgeted(true, 0).unwrap(), pending);

    let line = driver.transport_mut();
    line.input = line.delayed_reply.take().unwrap().1;
    assert!(!line.input.is_empty());
    assert_eq!(driver.poll_torque_budgeted(cutoff, 0).unwrap(), pending);
    assert_eq!(
        driver.poll_torque_budgeted(clock.now(), 1).unwrap(),
        pending
    );
    assert_eq!(driver.metered_release_usage(), Some((0, 0)));
    assert_eq!(
        driver.transport().delivered.as_slice(),
        std::slice::from_ref(&query)
    );
    assert!(driver.transport().pending_reply);

    assert_eq!(
        driver.poll_torque_budgeted(cutoff, 1).unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    assert_eq!(driver.metered_release_usage(), Some((1, 6)));
    assert_eq!(
        driver.transport().delivered,
        std::iter::once(query)
            .chain((1..=6).map(|id| wire::build_set_torque(id, true)))
            .collect::<Vec<_>>()
    );
    assert!(!driver.transport().pending_reply);
    driver.end_release();
}

type HoldRelease = (&'static [u8], &'static [u8], u64);

fn check_hold_release(
    driver: &mut Driver,
    clock: &MockClock,
    release: (u64, u16),
    targets: &[JointTarget; 6],
    expected: HoldRelease,
) {
    let (sent, queried, deferred) = expected;
    let sent_mask = sent.iter().fold(0, |mask, id| mask | (1 << (id - 1)));
    let cutoff = begin(driver, clock, release.0, release.1);
    let before = driver.transport().delivered.len();
    let mut states = Vec::with_capacity(6);
    let (intake_rx, _) = driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    assert_eq!(driver.transport().delivered.len(), before);
    let output = driver.write_stop_hold(targets).unwrap();
    assert_eq!(
        output,
        if deferred == 0 {
            StopOutput::Sent { mask: sent_mask }
        } else {
            StopOutput::Deferred {
                unsent_mask: deferred,
            }
        }
    );
    let hold_end = driver.transport().delivered.len();
    driver.service_post_output().unwrap();
    let frames = &driver.transport().delivered;
    for (frames, cmd, ids) in [
        (&frames[before..hold_end], wire::CMD_SET_SERVO_ANGLE, sent),
        (&frames[hold_end..], wire::CMD_QUERY_SERVO_ANGLE, queried),
    ] {
        assert_eq!(
            frames
                .iter()
                .map(|frame| (frame[2], frame[4]))
                .collect::<Vec<_>>(),
            ids.iter().map(|&id| (cmd, id)).collect::<Vec<_>>()
        );
    }
    let used = driver.end_release();
    assert_eq!(usize::from(used.tx), sent.len() + queried.len());
    let delayed = driver
        .transport()
        .delayed_reply
        .as_ref()
        .is_some_and(|(_, bytes)| !bytes.is_empty());
    assert_eq!(
        usize::from(used.rx),
        queried.len() - usize::from(delayed) + usize::from(intake_rx)
    );
    assert!(used.tx <= release.1);
}

#[test]
fn six_axis_hold_matrix() {
    // A cell is (ordered set-angle IDs, ordered query IDs, deferred mask).
    const AXIS_ORDER: &[u8] = &[1, 2, 3, 4, 5, 6];
    const MISSING_AXIS_FIRST: &[u8] = &[6, 1, 2, 3, 4, 5];
    const READY_AXES: &[u8] = &[1, 2, 3, 4, 5];
    let matrix: [(_, [[HoldRelease; 2]; 4]); 3] = [
        (
            0x00,
            [
                [(&[1], &[], 0x3e), (&[2], &[], 0x3d)],
                [(AXIS_ORDER, &[], 0x00), (AXIS_ORDER, &[], 0x00)],
                [(AXIS_ORDER, &[1], 0x00), (AXIS_ORDER, &[2], 0x00)],
                [(AXIS_ORDER, &[1, 2], 0x00), (AXIS_ORDER, &[3, 4], 0x00)],
            ],
        ),
        (
            0x3f,
            [
                [(&[], &[1], 0x3f), (&[1], &[], 0x3e)],
                [(&[], AXIS_ORDER, 0x3f), (AXIS_ORDER, &[], 0x00)],
                [(&[], AXIS_ORDER, 0x3f), (AXIS_ORDER, &[1], 0x00)],
                [(&[], AXIS_ORDER, 0x3f), (AXIS_ORDER, &[1, 2], 0x00)],
            ],
        ),
        (
            0x20,
            [
                [(&[1], &[], 0x3e), (&[2], &[], 0x3d)],
                [(READY_AXES, &[6], 0x20), (MISSING_AXIS_FIRST, &[], 0x00)],
                [(READY_AXES, &[6], 0x20), (MISSING_AXIS_FIRST, &[1], 0x00)],
                [
                    (READY_AXES, &[6], 0x20),
                    (MISSING_AXIS_FIRST, &[1, 2], 0x00),
                ],
            ],
        ),
    ];
    for (missing, rows) in matrix {
        for (budget, releases) in [1, 6, 7, 8].into_iter().zip(rows) {
            let (mut driver, clock, _) = rig();
            driver.transport_mut().reply_at_rest = true;
            assert_eq!(driver.min_tx_per_release(), 7);
            let targets = std::array::from_fn(|axis| {
                JointTarget::position(if missing & (1 << axis) == 0 {
                    0.0
                } else {
                    f32::NAN
                })
            });
            for (seq, expected) in (1..).zip(releases) {
                check_hold_release(&mut driver, &clock, (seq, budget), &targets, expected);
                clock.advance(Duration::from_millis(20));
            }
        }
    }
}

#[test]
fn missing_pose_debt_expires_while_a_query_is_outstanding() {
    for (age_ms, expected) in [
        (99, StopOutput::Deferred { unsent_mask: 0x3f }),
        (100, StopOutput::Stalled { axis: 5 }),
    ] {
        let (mut driver, clock, _) = rig();
        let targets = std::array::from_fn::<_, 6, _>(|_| JointTarget::position(f32::NAN));
        begin(&mut driver, &clock, 1, 1);
        assert_eq!(
            driver
                .write_measured_hold_masked(0x20, &targets)
                .unwrap()
                .outcome,
            TxBatchOutcome::Deferred { pending: 1 }
        );
        driver.service_post_output().unwrap();
        assert_eq!(driver.end_release().tx, 1);
        assert_eq!(driver.transport().delivered, [wire::build_query_angle(6)]);

        clock.advance(Duration::from_millis(age_ms));
        let cutoff = begin(&mut driver, &clock, 2, 1);
        driver
            .read_joint_states_budgeted(&mut Vec::new(), cutoff, 16)
            .unwrap();
        let report = driver.write_measured_hold_masked(0x20, &targets).unwrap();
        assert_eq!(
            report.outcome,
            match expected {
                StopOutput::Deferred { .. } => TxBatchOutcome::Deferred { pending: 1 },
                StopOutput::Stalled { .. } => TxBatchOutcome::Expired {
                    dropped: 1,
                    pending: 0
                },
                _ => unreachable!(),
            }
        );
        // At 99 ms the outstanding query still blocks all ordinary TX.
        let full_hold = std::array::from_fn::<_, 6, _>(|axis| {
            JointTarget::position(if axis == 5 { f32::NAN } else { 0.0 })
        });
        assert_eq!(driver.write_stop_hold(&full_hold).unwrap(), expected);
        driver.service_post_output().unwrap();
        assert_eq!(driver.end_release().tx, 0);
        assert_eq!(driver.transport().delivered, [wire::build_query_angle(6)]);
    }
}

#[test]
fn overdue_ready_debt_is_reported_before_a_newly_due_axis_is_sent() {
    let (mut driver, clock, stop) = rig();
    driver.transport_mut().reply_at_rest = true;
    let targets = std::array::from_fn::<_, 6, _>(|_| JointTarget::position(0.0));
    begin(&mut driver, &clock, 1, 2);
    assert_eq!(
        driver.write_joint_targets_bounded(&targets).unwrap(),
        TxBatchOutcome::Deferred { pending: 4 }
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 2);
    stop.store(1, Ordering::SeqCst);
    check_hold_release(&mut driver, &clock, (2, 0), &targets, (&[], &[], 0x3f));
    clock.advance(Duration::from_millis(20));
    check_hold_release(&mut driver, &clock, (3, 2), &targets, (&[1, 2], &[], 0x3c));
    clock.advance(Duration::from_millis(100));
    begin(&mut driver, &clock, 4, 2);
    assert_eq!(
        driver.write_stop_hold(&targets).unwrap(),
        StopOutput::Stalled { axis: 2 }
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 2);
    assert_eq!(
        driver.transport().delivered[4..],
        [wire::build_query_angle(1), wire::build_query_angle(2)]
    );
}

#[test]
fn nan_hold_keeps_the_latched_position_after_feedback_goes_stale() {
    let (mut driver, clock, _) = rig();
    driver.transport_mut().reply_at_rest = true;
    let targets = std::array::from_fn::<_, 6, _>(|_| JointTarget::position(f32::NAN));
    check_hold_release(
        &mut driver,
        &clock,
        (1, 6),
        &targets,
        (&[], &[1, 2, 3, 4, 5, 6], 0x3f),
    );
    driver.transport_mut().reply_at_rest = false;
    clock.advance(Duration::from_millis(20));
    check_hold_release(
        &mut driver,
        &clock,
        (2, 6),
        &targets,
        (&[1, 2, 3, 4, 5, 6], &[], 0),
    );
    clock.advance(Duration::from_millis(101));
    check_hold_release(
        &mut driver,
        &clock,
        (3, 6),
        &targets,
        (&[1, 2, 3, 4, 5, 6], &[], 0),
    );
    assert!(driver.transport().delivered[6..]
        .iter()
        .enumerate()
        .all(|(i, frame)| { *frame == wire::build_set_angle((i % 6 + 1) as u8, 0, 20, 1000) }));
}

#[test]
fn cold_hold_progresses_with_three_query_turns_per_release() {
    let (mut driver, clock, _) = rig();
    let targets = std::array::from_fn::<_, 6, _>(|_| JointTarget::position(f32::NAN));
    driver.transport_mut().reply_at_rest = true;
    driver.transport_mut().delayed_reply = Some((3, Vec::new()));
    check_hold_release(
        &mut driver,
        &clock,
        (1, 7),
        &targets,
        (&[], &[1, 2, 3], 0x3f),
    );

    let line = driver.transport_mut();
    line.input = line.delayed_reply.take().unwrap().1;
    line.delayed_reply = Some((6, Vec::new()));
    clock.advance(Duration::from_millis(20));
    check_hold_release(
        &mut driver,
        &clock,
        (2, 7),
        &targets,
        (&[1, 2, 3], &[4, 5, 6], 0x38),
    );

    let line = driver.transport_mut();
    line.input = line.delayed_reply.take().unwrap().1;
    clock.advance(Duration::from_millis(20));
    check_hold_release(
        &mut driver,
        &clock,
        (3, 7),
        &targets,
        (&[4, 5, 6, 1, 2, 3], &[1], 0),
    );
}

#[test]
fn post_output_obeys_owner_tightening_cutoff_and_stop_stamp() {
    let (mut driver, clock, stop) = rig();
    driver.transport_mut().reply_at_rest = true;
    let targets = motion_targets(0);

    begin(&mut driver, &clock, 1, 9);
    assert_eq!(
        driver.write_joint_targets_bounded(&targets).unwrap(),
        TxBatchOutcome::Complete
    );
    assert_eq!(driver.metered_release_usage(), Some((0, 6)));
    assert!(driver.tighten_release_allowance(16, 1));
    driver.service_post_output().unwrap();
    assert_eq!(driver.metered_release_usage(), Some((1, 7)));
    assert_eq!(driver.end_release().tx, 7);

    begin(&mut driver, &clock, 2, 9);
    assert!(driver.tighten_release_allowance(0, 0));
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 0);

    begin(&mut driver, &clock, 3, 9);
    driver.set_tx_release_deadline(Some(clock.now()));
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 0);

    begin(&mut driver, &clock, 4, 9);
    stop.store(1, Ordering::SeqCst);
    assert!(matches!(
        driver.service_post_output(),
        Err(armd::driver::ArmDriverError::EstopInhibited)
    ));
    assert_eq!(driver.end_release().tx, 0);
    assert_eq!(driver.transport().delivered.len(), 7);
}

#[test]
fn zero_offset_reports_the_fashionstar_minimum_grant() {
    let (driver, _, _) = rig();
    let wrapped = armd::driver::zero_offset::ZeroOffsetDriver::new(Box::new(driver), &[0.1; 6]);
    let adapter = wrapped.rt_ext().unwrap();
    assert_eq!(adapter.min_tx_per_release(), 7);
    assert!(adapter.min_tx_per_release() <= u32::from(adapter.rt_io_bounds().max_tx_per_release));
}

#[test]
fn failed_fence_does_not_starve_an_unissued_prerequisite() {
    let (mut driver, clock, _) = rig();
    let targets = std::array::from_fn::<_, 6, _>(|_| JointTarget::position(f32::NAN));
    let release = |driver: &mut Driver, seq, tx| {
        let cutoff = begin(driver, &clock, seq, tx);
        driver
            .read_joint_states_budgeted(&mut Vec::new(), cutoff, 16)
            .unwrap();
        let report = driver.write_measured_hold_masked(3, &targets).unwrap();
        driver.service_post_output().unwrap();
        (report.outcome, driver.end_release().tx)
    };

    assert_eq!(
        release(&mut driver, 1, 1),
        (TxBatchOutcome::Deferred { pending: 2 }, 1)
    );
    driver.transport_mut().fence_ready = false;
    clock.advance(Duration::from_millis(100));
    assert_eq!(
        release(&mut driver, 2, 0),
        (
            TxBatchOutcome::Expired {
                dropped: 1,
                pending: 1
            },
            0
        )
    );
    clock.advance(Duration::from_millis(20));
    assert_eq!(
        release(&mut driver, 3, 1),
        (
            TxBatchOutcome::Expired {
                dropped: 1,
                pending: 1
            },
            1
        )
    );
    assert_eq!(
        driver.transport().delivered,
        [wire::build_query_angle(1), wire::build_query_angle(2)]
    );
}

#[test]
fn stop_raised_during_query_submission_fences_tail_rx() {
    let (mut driver, clock, stop) = rig();
    driver.transport_mut().reply_at_rest = true;
    driver.transport_mut().stop_after_query = Some(stop);
    begin(&mut driver, &clock, 1, 9);

    assert!(matches!(
        driver.service_post_output(),
        Err(armd::driver::ArmDriverError::EstopInhibited)
    ));
    let used = driver.end_release();
    assert_eq!((used.tx, used.rx), (1, 0));
    assert_eq!(driver.transport().delivered, [wire::build_query_angle(1)]);
    assert_eq!(driver.feedback_ages()[0], None);
    assert!(driver.transport().pending_reply);
}

#[test]
fn below_minimum_tail_does_not_poll_after_output_was_blocked_before_submission() {
    for pose in [0.0, f32::NAN] {
        let (mut driver, clock, _) = rig();
        let line = driver.transport_mut();
        line.reply_at_rest = true;
        line.delayed_reply = Some((1, Vec::new()));
        begin(&mut driver, &clock, 1, 6);
        driver.service_post_output().unwrap();
        assert_eq!(driver.end_release().tx, 1);
        clock.advance(Duration::from_millis(20));

        let mut states = Vec::with_capacity(6);
        let targets = std::array::from_fn::<_, 6, _>(|_| JointTarget::position(pose));
        let cutoff = begin(&mut driver, &clock, 2, 6);
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap();
        let report = driver.write_measured_hold_masked(1, &targets).unwrap();
        assert_eq!(report.outcome, TxBatchOutcome::Deferred { pending: 1 });
        let line = driver.transport_mut();
        line.input = line.delayed_reply.take().unwrap().1;
        driver.service_post_output().unwrap();
        let used = driver.end_release();
        assert_eq!((used.tx, used.rx), (0, 1));
        assert_eq!(driver.transport().delivered, [wire::build_query_angle(1)]);

        clock.advance(Duration::from_millis(20));
        begin(&mut driver, &clock, 3, 6);
        let report = driver.write_measured_hold_masked(1, &targets).unwrap();
        assert_eq!(report.outcome, TxBatchOutcome::Complete);
        assert!(report.sent_any);
        driver.service_post_output().unwrap();
        assert_eq!(driver.end_release().tx, 1);
        assert_eq!(
            driver.transport().delivered[1],
            wire::build_set_angle(1, 0, 20, 1000)
        );
    }
}
