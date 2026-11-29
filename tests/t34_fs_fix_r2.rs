use std::sync::{
    atomic::{AtomicBool, AtomicU64, Ordering},
    Arc,
};
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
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
        Ok(n)
    }

    fn submit(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
        self.delivered.push(packet.to_vec());
        if self.reply_at_rest && packet[2] == wire::CMD_QUERY_SERVO_ANGLE {
            self.input.extend(wire::build_packet_with_header(
                wire::FASHIONSTAR_RESPONSE_HEADER,
                packet[4],
                wire::CMD_QUERY_SERVO_ANGLE,
                &0_i16.to_le_bytes(),
            ));
        }
        Ok(packet.len())
    }

    fn recover(&mut self) -> Result<bool, TransportError> {
        self.input.clear();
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
fn eight_tx_budget_queries_two_then_sends_all_six_motion_axes() {
    let (mut driver, clock, _) = rig();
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
    assert_eq!(driver.end_release().tx, 8);

    let expected =
        (1..=2)
            .map(wire::build_query_angle)
            .chain((1..=6).map(|id| {
                wire::build_set_angle(id, wire::rad_to_tenth_deg(0.1 * id as f32), 20, 1000)
            }))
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
fn eight_tx_budget_reserved_disable_sends_all_six_torque_frames() {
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
    for seq in 1..=6 {
        let cutoff = begin(&mut driver, &clock, seq, advertised);
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap();
        assert_eq!(driver.end_release().tx, 3);
        assert_ne!(
            driver.rest_pose_gate_status(),
            RestPoseGateStatus::Confirmed
        );
        clock.advance(Duration::from_millis(20));
    }
    driver.transport_mut().delivered.clear();
    let cutoff = begin(&mut driver, &clock, 7, 8);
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
    assert_eq!(driver.end_release().tx, 8);
    assert_eq!(
        driver.transport().delivered,
        (1..=6)
            .take(2)
            .map(wire::build_query_angle)
            .chain((1..=6).map(|id| wire::build_set_torque(id, false)))
            .collect::<Vec<_>>()
    );
}
