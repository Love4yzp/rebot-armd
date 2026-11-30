use std::collections::VecDeque;
use std::sync::Arc;

use crate::driver::rt_contract::ReleaseIo;
use crate::transport::{DriverClock, MockClock, TransportError};

use super::super::codec::{build_sync_write_positions, calculate_checksum};
use super::super::line_shapes::EchoMode;
use super::super::table::INST_SYNC_READ;
use super::super::line_shapes::QuarantineReason;
use super::*;

const IDS: [u8; 6] = [1, 2, 3, 4, 5, 6];
const MS: fn(u64) -> Duration = Duration::from_millis;

struct Wire {
    clock: MockClock,
    rx: VecDeque<(Instant, Vec<u8>)>,
    writes: Vec<(Instant, Vec<u8>)>,
    probes: u16,
    torque: [bool; 6],
    authority_status: [u8; 6],
    authority_delay: Duration,
    bounded_read_return_delay: Duration,
    pose_delay: Duration,
    goal_write_delay: Duration,
    goal_echo: bool,
    missing_authority: bool,
    split_responses: bool,
}

impl Default for Wire {
    fn default() -> Self {
        Self {
            clock: MockClock::default(),
            rx: VecDeque::new(),
            writes: Vec::new(),
            probes: 0,
            torque: [true; 6],
            authority_status: [0; 6],
            authority_delay: MS(2),
            bounded_read_return_delay: Duration::ZERO,
            pose_delay: MS(2),
            goal_write_delay: Duration::ZERO,
            goal_echo: true,
            missing_authority: false,
            split_responses: false,
        }
    }
}

impl Wire {
    fn deliver(&mut self, out: &mut [u8]) -> Result<usize, BoundedIoError> {
        let Some((at, bytes)) = self.rx.front_mut() else {
            return Ok(0);
        };
        if *at > self.clock.now() {
            return Ok(0);
        }
        let n = bytes.len().min(out.len());
        out[..n].copy_from_slice(&bytes[..n]);
        bytes.drain(..n);
        if bytes.is_empty() {
            self.rx.pop_front();
        }
        Ok(n)
    }
}

impl Transport for Wire {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(Arc::new(self.clock.clone()))
    }

    fn supports_bounded_io(&self) -> bool {
        true
    }

    fn tx_wire_budget(&self, _: usize) -> Duration {
        Duration::from_micros(800)
    }

    fn tx_outq_bytes(&self) -> Option<usize> {
        Some(0)
    }

    fn write_bounded_fenced(
        &mut self,
        packet: &[u8],
        _: Instant,
        check: &mut dyn FnMut() -> bool,
    ) -> Result<(), BoundedIoError> {
        if !check() {
            return Err(BoundedIoError::Fenced);
        }
        let started = self.clock.now();
        self.writes.push((started, packet.to_vec()));
        if packet[4] == INST_SYNC_WRITE {
            let disable = packet[5] == REG_TORQUE_ENABLE;
            for axis in packet[7..packet.len() - 1].chunks_exact(usize::from(packet[6]) + 1) {
                // A goal can turn on an otherwise disarmed servo.
                self.torque[usize::from(axis[0] - 1)] = !disable;
            }
            self.clock.advance(self.goal_write_delay);
            if self.goal_echo {
                self.rx
                    .push_back((self.clock.now() + MS(1), packet.to_vec()));
            }
            return Ok(());
        }

        let width = packet[6];
        let request_ids = &packet[7..packet.len() - 1];
        let authority = packet[5] == REG_TORQUE_ENABLE;
        let reply_at = started
            + if authority {
                self.authority_delay
            } else {
                self.pose_delay
            };
        if self.split_responses {
            self.rx.push_back((started + MS(1), packet.to_vec()));
        }
        let mut combined = if self.split_responses {
            Vec::new()
        } else {
            packet.to_vec()
        };
        for (n, &id) in request_ids.iter().enumerate() {
            if authority && self.missing_authority && id == 6 {
                continue;
            }
            let mut params = vec![0; usize::from(width)];
            params[0] = if authority {
                u8::from(self.torque[usize::from(id - 1)])
            } else {
                id
            };
            let length = width + 2;
            let status = if authority {
                self.authority_status[usize::from(id - 1)]
            } else {
                0
            };
            let mut frame = vec![0xff, 0xff, id, length, status];
            frame.extend_from_slice(&params);
            frame.push(calculate_checksum(id, length, status, &params));
            if self.split_responses {
                self.rx
                    .push_back((reply_at + Duration::from_micros(n as u64 * 100), frame));
            } else {
                combined.extend(frame);
            }
        }
        if !self.split_responses {
            self.rx.push_back((reply_at, combined));
        }
        Ok(())
    }

    fn try_read_nonblocking(&mut self, out: &mut [u8]) -> Result<usize, BoundedIoError> {
        self.probes += 1;
        self.deliver(out)
    }

    fn read_bounded_fenced(
        &mut self,
        out: &mut [u8],
        deadline: Instant,
        check: &mut dyn FnMut() -> bool,
    ) -> Result<usize, BoundedIoError> {
        self.probes += 1;
        let at = self
            .rx
            .front()
            .map_or(deadline, |(at, _)| (*at).min(deadline));
        self.clock
            .advance(at.saturating_duration_since(self.clock.now()));
        if !check() {
            return Err(BoundedIoError::Fenced);
        }
        let count = self.deliver(out)?;
        if count != 0 {
            self.clock.advance(self.bounded_read_return_delay);
        }
        Ok(count)
    }

    fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
        panic!("scheduled work must use bounded read")
    }

    fn write(&mut self, _: &[u8]) -> Result<usize, TransportError> {
        panic!("scheduled work must use bounded write")
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        panic!("scheduled work must use bounded I/O")
    }
}

fn open(wire: Wire) -> Line<Wire> {
    let mut line = Line::new(wire);
    line.set_echo_mode(EchoMode::Required);
    line
}

fn stage(line: &mut Line<Wire>, schedule: &mut Schedule, index: u64, cutoff: Duration) -> Instant {
    let at = line.transport().clock.base() + MS(index * 20);
    let clock = &line.transport().clock;
    clock.advance(at.saturating_duration_since(clock.now()));
    line.begin_release(ReleaseIo {
        release_seq: index,
        tx_cutoff: at + MS(20),
        tx_remaining: 3,
        rx_remaining: 64,
    });
    schedule.stage(Some(ReleaseSchedule {
        index,
        scheduled_at: at,
        cutoff: at + cutoff,
    }));
    at
}

fn ordinary(line: &mut Line<Wire>, schedule: &mut Schedule) -> OrdinaryResult {
    let gate = crate::rt_core::urgent::EstopGate::new(Arc::default(), Arc::default());
    let packet = build_sync_write_positions(&IDS.map(|id| (id, 2500))).unwrap();
    schedule
        .claim(line.clock_now(), Lane::Ordinary)
        .unwrap()
        .ordinary(
            line,
            &IDS,
            &FenceSources { estop_gate: Some(&gate), ..FenceSources::default() },
            &TxFence::motion_or_enable(Some((0, 0)), None, None),
            |authority| {
                authority
                    .frames
                    .as_slice()
                    .iter()
                    .all(|frame| frame.params[0] == 1 && frame.error == 0)
            },
            |pose| {
                pose.frames
                    .as_slice()
                    .iter()
                    .all(|frame| frame.error == 0)
                    .then_some(Goal {
                        class: TxClass::Motion,
                        packet: &packet,
                        fence: TxFence::NONE,
                    })
            },
        )
}

#[test]
fn scheduled_index_survives_skips_reentry_and_teardown() {
    let mut line = open(Wire::default());
    let mut schedule = Schedule::default();
    assert!(schedule.claim(line.clock_now(), Lane::Ordinary).is_none());
    let at = stage(&mut line, &mut schedule, 1, TICK_IO);
    assert!(schedule.claim(at, Lane::Ordinary).is_none());
    assert!(schedule.claim(at, Lane::Ancillary).is_some());
    let at = stage(&mut line, &mut schedule, 4, MS(10));
    schedule.stage(None);
    assert!(schedule.claim(at, Lane::Ordinary).is_none());
    stage(&mut line, &mut schedule, 4, MS(20));
    assert!(schedule.claim(at + MS(10), Lane::Ordinary).is_none());
    let at = stage(&mut line, &mut schedule, 6, MS(20));
    assert!(schedule.claim(at + MS(18), Lane::Ordinary).is_none());
    let at = stage(&mut line, &mut schedule, 8, TICK_IO);
    assert!(schedule.claim(at, Lane::Ordinary).is_some());
    stage(&mut line, &mut schedule, 8, TICK_IO);
    assert!(schedule.claim(at, Lane::Transition).is_none());
    assert_eq!(SERVED_PERIOD, MS(40));
    assert_eq!(FIRST_PROOF_WAIT, MS(80));
}

#[test]
fn serialized_split_replies_are_metered_and_one_goal_fits() {
    let mut line = open(Wire {
        split_responses: true,
        ..Wire::default()
    });
    let mut schedule = Schedule::default();
    let at = stage(&mut line, &mut schedule, 0, TICK_IO);
    let result = ordinary(&mut line, &mut schedule);
    let goal = result.goal.unwrap();
    assert!(matches!(goal.closure, Some(WriteClosure::Clean { .. })));
    let writes = &line.transport().writes;
    assert_eq!(
        writes
            .iter()
            .map(|(_, packet)| (packet[5], packet[6]))
            .collect::<Vec<_>>(),
        [
            (REG_TORQUE_ENABLE, 1),
            (REG_PRESENT_POSITION, 2),
            (REG_GOAL_POSITION, 2)
        ]
    );
    assert_eq!(writes[0].0, at);
    assert_eq!(writes[1].0, at + Duration::from_micros(2500));
    assert_eq!(writes[2].0, at + MS(5));
    assert_eq!(line.usage(), (34, 3));
    assert_eq!(line.transport().probes, line.usage().0);
}

#[test]
fn authority_cutoff_truncates_and_late_positives_cannot_grant() {
    for (delay, cutoff, missing, expected, writes) in [
        (
            Duration::from_micros(9500),
            TICK_IO,
            false,
            ClosureOutcome::CleanCompleteLate,
            2,
        ),
        (
            MS(2),
            MS(8),
            true,
            ClosureOutcome::Quarantined(QuarantineReason::TruncatedWindow),
            1,
        ),
        (MS(2), TICK_IO, true, ClosureOutcome::CleanSubset, 2),
    ] {
        let mut line = open(Wire {
            authority_delay: delay,
            missing_authority: missing,
            ..Wire::default()
        });
        let mut schedule = Schedule::default();
        stage(&mut line, &mut schedule, 0, cutoff);
        let batch = ordinary(&mut line, &mut schedule);
        assert_eq!(batch.authority.unwrap().closure.unwrap().outcome, expected);
        assert!(batch.goal.is_none());
        assert_eq!(line.transport().writes.len(), writes);
    }
}

#[test]
fn owner_cutoff_quarantines_but_preserves_attributable_negative_replies() {
    let mut line = open(Wire {
        torque: [false, true, true, true, true, true],
        authority_status: [0, 0x04, 0, 0, 0, 0],
        bounded_read_return_delay: MS(7),
        ..Wire::default()
    });
    let mut schedule = Schedule::default();
    let started = stage(&mut line, &mut schedule, 0, MS(8));
    let batch = ordinary(&mut line, &mut schedule);
    assert_eq!(line.clock_now(), started + MS(9));
    assert!(batch.goal.is_none() && batch.pose.is_none());
    assert_eq!(line.transport().writes.len(), 1);
    assert!(!line.transport().torque[0]);
    let authority = batch.authority.unwrap();
    let closure = authority.closure.unwrap();
    assert_eq!(
        closure.outcome,
        ClosureOutcome::Quarantined(QuarantineReason::ClosureDeadlineExceeded)
    );
    assert_eq!(closure.timely_mask, 0);
    let frames = authority.frames.as_slice();
    assert!(frames.iter().any(|frame| {
        frame.id == 1 && frame.params[0] == 0 && frame.attributed && frame.late
    }), "the torque-Off returned at 9 ms must reach the sink");
    assert!(frames.iter().any(|frame| {
        frame.id == 2 && frame.error == 0x04 && frame.attributed && frame.late
    }), "the already-returned adverse status must reach the sink");
    assert!(frames.iter().all(|frame| !frame.attributed || frame.late));
}

#[test]
fn a_pose_that_misses_goal_cutoff_can_close_inside_release() {
    let mut line = open(Wire {
        pose_delay: MS(13),
        ..Wire::default()
    });
    let mut schedule = Schedule::default();
    let at = stage(&mut line, &mut schedule, 0, TICK_IO);
    let result = ordinary(&mut line, &mut schedule);
    let pose = result.pose.unwrap();
    assert!(pose.complete());
    assert_eq!(pose.frames.as_slice()[5].req_started_at, Some(at + MS(2)));
    assert_eq!(pose.closure.unwrap().closed_at, at + MS(15));
    assert!(result.goal.is_none());
    assert_eq!(line.transport().writes.len(), 2);
}

#[test]
fn a_disarmed_axis_vetoes_a_goal_without_replaying_on_reentry() {
    let mut line = open(Wire {
        torque: [true, true, true, true, true, false],
        ..Wire::default()
    });
    let mut schedule = Schedule::default();
    stage(&mut line, &mut schedule, 0, TICK_IO);
    assert!(ordinary(&mut line, &mut schedule).goal.is_none());
    assert!(!line.transport().torque[5]);
    let at = stage(&mut line, &mut schedule, 0, TICK_IO);
    assert!(schedule.claim(at, Lane::Ordinary).is_none());
    assert_eq!(line.transport().writes.len(), 2);
}

#[test]
fn goal_overrun_with_echo_can_close_but_missing_echo_skips_fixed_group() {
    for (delay, echo) in [(3, true), (3, false), (15, true)] {
        let mut line = open(Wire {
            goal_write_delay: MS(delay),
            goal_echo: echo,
            ..Wire::default()
        });
        let mut schedule = Schedule::default();
        let at = stage(&mut line, &mut schedule, 0, TICK_IO);
        let goal = ordinary(&mut line, &mut schedule).goal.unwrap();
        assert!(goal.tx.overran_deadline);
        if delay == 15 {
            assert!(matches!(goal.tx.tx, Tx::Proven { at: returned } if returned == at + MS(19)));
            assert!(goal.tx.overran_closure);
            assert_eq!(
                goal.closure,
                Some(WriteClosure::Quarantined(
                    QuarantineReason::ClosureDeadlineExceeded
                ))
            );
            continue;
        }
        assert_eq!(
            matches!(goal.closure, Some(WriteClosure::Clean { .. })),
            echo
        );
        let at = stage(&mut line, &mut schedule, 1, TICK_IO);
        let first = schedule.claim(at, Lane::Ancillary).unwrap().ancillary(
            &mut line,
            &IDS,
            &FenceSources::default(),
            &TxFence::NONE,
        );
        assert_eq!(first.is_some(), echo);
        let at = stage(&mut line, &mut schedule, 3, TICK_IO);
        let second = schedule
            .claim(at, Lane::Ancillary)
            .unwrap()
            .ancillary(&mut line, &IDS, &FenceSources::default(), &TxFence::NONE)
            .unwrap();
        assert_eq!(
            second
                .frames
                .as_slice()
                .iter()
                .map(|frame| frame.id)
                .collect::<Vec<_>>(),
            IDS[3..]
        );
        assert_eq!(second.frames.as_slice()[0].req_started_at, Some(at));
        assert_eq!(line.transport().writes.len(), if echo { 5 } else { 4 });
    }
}

#[test]
fn grouped_transition_proofs_use_four_serialized_wire_exchanges() {
    let mut line = open(Wire::default());
    let mut schedule = Schedule::default();
    let mut proof = super::transition::TorqueSweep::default();
    let start = line.clock_now();
    let gate = crate::rt_core::urgent::EstopGate::new(Arc::default(), Arc::default());
    let sources = FenceSources { estop_gate: Some(&gate), ..FenceSources::default() };
    proof.begin(
        ReleaseSchedule {
            index: 0,
            scheduled_at: start,
            cutoff: start + MS(18),
        },
        &IDS,
        true,
        TxFence::motion_or_enable(Some((0, 0)), None, Some(start + MS(200))),
    );
    for (tick, length, group) in [
        (1, 3, &[1, 2, 3]),
        (2, 4, &[4, 5, 6]),
        (3, 5, &[1, 2, 3]),
        (4, 6, &[4, 5, 6]),
    ] {
        let scheduled = stage(&mut line, &mut schedule, tick, MS(18));
        let slot = schedule.claim(line.clock_now(), Lane::Transition).unwrap();
        let result = proof
            .read(slot, &mut line, &sources)
            .unwrap();
        assert!(result.complete());
        assert_eq!(line.usage().1, 1);
        assert!(line.usage().0 <= 21);
        let (at, packet) = line.transport().writes.last().unwrap();
        assert_eq!(*at, scheduled);
        assert_eq!(&packet[4..7], &[INST_SYNC_READ, REG_TORQUE_ENABLE, length]);
        assert_eq!(&packet[7..packet.len() - 1], group);
        assert_eq!(proof.confirmed(line.clock_now(), &sources), tick == 4);
        line.end_release();
    }
    assert!(proof.confirmed(start + MS(119), &sources));
    assert!(!proof.confirmed(start + MS(120), &sources));
    assert!(!proof.retry_ready(start + MS(149), start + MS(200)));
    assert!(proof.retry_ready(start + MS(150), start + MS(200)));
}

#[test]
fn requested_disable_writes_in_final_pose_tick_with_fresh_split_evidence() {
    use crate::driver::{FeetechArmDriver, RestPoseEnvelope, StoppedDisableGate};
    use crate::protocol::feetech::FeetechJointCalib;
    let mut env = RestPoseEnvelope::from_config(&crate::model::ArmConfig::default());
    env.has_resting_pose = true;
    env.policy_valid = true;
    env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
    env.arm_joints_len = 6;
    env.position_tolerances.fill(0.01);
    env.max_total_deviation = 0.06;
    env.max_velocities.fill(0.1);
    env.support_load_limits.fill(0.1);
    env.has_support_load_limits = true;
    env.feedback_max_age = MS(100);
    for (axis, &id) in IDS.iter().enumerate() {
        env.rest_positions[axis] = FeetechJointCalib::default().steps_to_rad(i32::from(id));
    }

    for skipped in [false, true] {
        let mut driver = FeetechArmDriver::new(Wire::default(), IDS.to_vec());
        driver.line.set_echo_mode(EchoMode::Required);
        driver.stopped_disable_gate = Some(StoppedDisableGate {
            safety_stopped: Arc::default(),
            has_resting_pose: true,
            arm_joints: env.arm_joints,
            arm_joints_len: env.arm_joints_len,
            rest_positions: env.rest_positions,
            rest_pose_tolerance_rad: 0.01,
        });
        let mut schedule = Schedule::default();
        driver.scheduled_rest_envelope = Some(env);
        let start = driver.line.clock_now();
        driver.estop_gate = Some(crate::rt_core::urgent::EstopGate::new(
            Arc::default(),
            Arc::default(),
        ));
        let request = TxFence {
            check_aborted: false,
            ..TxFence::motion_or_enable(Some((0, 0)), None, Some(start + MS(300)))
        };
        let mut rest = super::rest::StoppedDisable::begin(0, &mut driver, request, None).unwrap();
        let first = if skipped {
            for tick in [0, 2, 3, 4] {
                stage(&mut driver.line, &mut schedule, tick, MS(18));
                let slot = schedule
                    .claim(driver.line.clock_now(), Lane::Transition)
                    .unwrap();
                assert!(rest.service(slot, &mut driver).is_none());
                driver.line.end_release();
            }
            assert_eq!(driver.line.transport().writes.len(), 1);
            assert_eq!(driver.line.transport().torque, [true; 6]);
            rest = super::rest::StoppedDisable::begin(5, &mut driver, request, None).unwrap();
            5
        } else {
            0
        };
        for tick in first..=first + 4 {
            stage(&mut driver.line, &mut schedule, tick, MS(18));
            let slot = schedule
                .claim(driver.line.clock_now(), Lane::Transition)
                .unwrap();
            let result = rest.service(slot, &mut driver);
            assert_eq!(result.is_some(), tick == first + 4);
            driver.line.end_release();
        }
        let writes = &driver.line.transport().writes;
        let batch = &writes[writes.len() - 6..];
        let egress = batch[5].0;
        for (entry, expected_ms) in batch[..5].iter().zip([82, 62, 42, 22, 2]) {
            assert_eq!(egress - entry.0, MS(expected_ms));
        }
        assert_eq!(&batch[5].1[4..7], &[INST_SYNC_WRITE, REG_TORQUE_ENABLE, 1]);
        assert_eq!(&batch[5].1[7..19], &[1, 0, 2, 0, 3, 0, 4, 0, 5, 0, 6, 0]);
        assert_eq!(driver.line.transport().torque, [false; 6]);
    }
}
