use std::sync::{
    atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    Arc,
};
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{
    AxisProbe, ProbeFailure, ProbeReport, ReleaseIo, RtDriverExt, StopOutput, TorqueEvidence,
    TorqueReg,
};
use armd::driver::{
    ArmDriver, ArmDriverError, DisableKind, DisableProtectiveReason, FashionStarArmDriver,
    JointHoldStatus, JointTarget, RestPoseGateStatus, StoppedDisableGate, TorqueOutcome,
    TorqueProgress, TxBatchOutcome,
};
use armd::protocol::fashionstar as wire;
use armd::rt_core::urgent::EstopGate;
use armd::transport::{DriverClock, MockClock, Transport, TransportError};

#[derive(Clone)]
struct ParseClock {
    clock: MockClock,
    reads_until_tick: Arc<AtomicUsize>,
}

impl DriverClock for ParseClock {
    fn clock_id(&self) -> u64 {
        self.clock.clock_id()
    }

    fn now(&self) -> Instant {
        if self
            .reads_until_tick
            .fetch_update(Ordering::SeqCst, Ordering::SeqCst, |reads| {
                reads.checked_sub(1)
            })
            == Ok(1)
        {
            self.clock.advance(Duration::from_millis(1));
        }
        self.clock.now()
    }

    fn sleep(&self, duration: Duration) {
        self.clock.sleep(duration);
    }

    fn yield_now(&self) {
        self.clock.yield_now();
    }
}

struct Line {
    clock: ParseClock,
    tick_during_parse: bool,
    advance_on_empty: Option<Duration>,
    input: Vec<u8>,
    next_release: Vec<u8>,
    delay_replies: bool,
    release_replies_at: Option<Instant>,
    angle: Option<i16>,
    status: bool,
    silent_status_axis: Option<u8>,
    echo: bool,
    fail: Option<u8>,
    short: bool,
    partial: Vec<u8>,
    attempts: Vec<Vec<u8>>,
    delivered: Vec<Vec<u8>>,
    recoveries: usize,
    recovery_ready: bool,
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
        if self
            .release_replies_at
            .is_some_and(|at| self.clock.clock.now() >= at)
        {
            self.release_replies_at = None;
            self.delay_replies = false;
            self.input.append(&mut self.next_release);
        }
        let n = out.len().min(self.input.len());
        out[..n].copy_from_slice(&self.input[..n]);
        self.input.drain(..n);
        if n == 0 {
            if let Some(elapsed) = self.advance_on_empty.take() {
                self.clock.clock.advance(elapsed);
            }
        }
        if n != 0 && self.tick_during_parse {
            self.tick_during_parse = false;
            self.clock.reads_until_tick.store(3, Ordering::SeqCst);
        }
        Ok(n)
    }

    fn submit(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
        assert!(
            self.partial.is_empty(),
            "UART request prefix survived recovery"
        );
        self.attempts.push(packet.to_vec());
        let axis = packet[4];
        if self.fail == Some(axis) {
            self.fail = None;
            return Err(TransportError::WouldBlock);
        }
        if self.short {
            self.short = false;
            self.partial.extend_from_slice(&packet[..4]);
            return Ok(4);
        }
        self.delivered.push(packet.to_vec());
        let input = if self.delay_replies {
            &mut self.next_release
        } else {
            &mut self.input
        };
        if self.echo {
            input.extend_from_slice(packet);
        }
        match packet[2] {
            wire::CMD_QUERY_SERVO_ANGLE => {
                if let Some(angle) = self.angle {
                    input.extend(angle_reply(axis, angle));
                }
            }
            wire::CMD_QUERY_STATUS if self.status && self.silent_status_axis != Some(axis) => {
                input.extend(status_reply(axis));
            }
            _ => {}
        }
        Ok(packet.len())
    }

    fn recover(&mut self) -> Result<bool, TransportError> {
        self.recoveries += 1;
        if !self.recovery_ready {
            return Ok(false);
        }
        self.partial.clear();
        self.input.clear();
        self.next_release.clear();
        Ok(true)
    }
}

type Driver = FashionStarArmDriver<Line>;

#[test]
fn fashionstar_owner_grant_below_declared_minimum_is_refused() {
    let (driver, _clock, _) = rig(6);
    let adapter = driver.rt_ext().expect("FashionStar RT adapter");
    assert_eq!(
        armd::rt_core::executor::check_adapter_tx_grant(adapter, 6),
        Err(armd::rt_core::executor::AdmissionRefusal::InsufficientTxGrant {
            granted: 6,
            required: 7,
        })
    );
    assert_eq!(
        armd::rt_core::executor::check_adapter_tx_grant(adapter, 7),
        Ok(())
    );
}

fn rig(dof: usize) -> (Driver, MockClock, Arc<AtomicU64>) {
    let clock = MockClock::new();
    let mut driver = FashionStarArmDriver::new(
        Line {
            clock: ParseClock {
                clock: clock.clone(),
                reads_until_tick: Arc::new(AtomicUsize::new(0)),
            },
            tick_during_parse: false,
            advance_on_empty: None,
            input: Vec::new(),
            next_release: Vec::new(),
            delay_replies: false,
            release_replies_at: None,
            angle: None,
            status: false,
            silent_status_axis: None,
            echo: false,
            fail: None,
            short: false,
            partial: Vec::new(),
            attempts: Vec::new(),
            delivered: Vec::new(),
            recoveries: 0,
            recovery_ready: true,
        },
        (1..=dof as u8).collect(),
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

fn status_reply(id: u8) -> Vec<u8> {
    wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        id,
        wire::CMD_QUERY_STATUS,
        &[0, 0, 0, 0, 0, 0xff],
    )
}

fn angle_reply(id: u8, angle: i16) -> Vec<u8> {
    wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        id,
        wire::CMD_QUERY_SERVO_ANGLE,
        &angle.to_le_bytes(),
    )
}

#[test]
fn six_axis_default_cadence_confirms_rest_with_local_echo() {
    let (mut driver, clock, stop) = rig(6);
    driver.transport_mut().angle = Some(0);
    driver.transport_mut().echo = true;
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints: [0, 1, 2, 3, 4, 5, 0, 0],
        arm_joints_len: 6,
        rest_positions: [0.; 8],
        rest_pose_tolerance_rad: 0.01,
    });
    let tx = driver.rt_io_bounds().max_tx_per_release;
    let mut states = Vec::with_capacity(6);
    for seq in 1..=6 {
        let cutoff = begin(&mut driver, &clock, seq, tx);
        let (rx, _) = driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap();
        driver.service_post_output().unwrap();
        let used = driver.end_release();
        assert_eq!((used.tx, used.rx, rx), (4, 8, 0));
        assert_eq!(
            driver.rest_pose_gate_status() == RestPoseGateStatus::Confirmed,
            seq >= 5
        );
        clock.advance(Duration::from_millis(20));
    }
    let cutoff = begin(&mut driver, &clock, 7, tx);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    assert_eq!(
        driver.rest_pose_gate_status(),
        RestPoseGateStatus::Confirmed
    );
    let kind = DisableKind::DisableRequested {
        started_at: clock.now(),
    };
    assert_eq!(
        driver
            .begin_client_park_disable_with_kind(kind, Some(0), Some(0))
            .unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed),
    );
    assert_eq!(driver.end_release().tx, 6);
    let frames = &driver.transport().delivered;
    assert_eq!(
        &frames[24..],
        &(1..=6)
            .map(|id| wire::build_set_torque(id, false))
            .collect::<Vec<_>>()
    );
    begin(&mut driver, &clock, 8, tx);
    stop.store(1, Ordering::SeqCst);
    assert!(matches!(
        driver.begin_client_park_disable_with_kind(kind, Some(0), Some(0)),
        Err(ArmDriverError::EstopInhibited),
    ));
    assert_eq!(driver.end_release().tx, 0);
    clock.advance(Duration::from_secs(1));
    begin(&mut driver, &clock, 9, tx);
    assert!(matches!(
        driver.begin_client_park_disable_with_kind(kind, Some(0), Some(1)),
        Err(ArmDriverError::DisableRequestExpired),
    ));
    assert_eq!(driver.end_release().tx, 0);
}

#[test]
fn feedback_budget_preserves_complete_six_axis_motion() {
    let (mut driver, clock, _) = rig(6);
    driver.transport_mut().angle = Some(0);
    let tx = driver.rt_io_bounds().max_tx_per_release;
    let cutoff = begin(&mut driver, &clock, 1, tx);
    let mut states = Vec::with_capacity(6);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    let motion = std::array::from_fn::<_, 6, _>(|_| JointTarget::position(0.2));
    assert_eq!(
        driver.write_joint_targets_bounded(&motion).unwrap(),
        TxBatchOutcome::Complete
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 9);
    for (axis, frame) in driver.transport().delivered[..6].iter().enumerate() {
        assert_eq!(
            *frame,
            wire::build_set_angle(axis as u8 + 1, wire::rad_to_tenth_deg(0.2), 20, 1000)
        );
    }
}

#[test]
fn protective_failure_does_not_starve_later_axes_or_suppress_retry() {
    let (mut driver, clock, _) = rig(3);
    let kind = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::Thermal,
    };
    driver.transport_mut().fail = Some(1);
    begin(&mut driver, &clock, 1, 0);
    assert!(driver.begin_disable_torque_budgeted(kind, 0).is_err());
    assert_eq!(driver.disable_dispatched_mask(), 0b110);
    assert_eq!(driver.end_release().tx, 3);
    for seq in 2..=3 {
        begin(&mut driver, &clock, seq, 0);
        assert_eq!(
            driver.begin_disable_torque_budgeted(kind, 0).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Unconfirmed)
        );
        assert_eq!(driver.end_release().tx, 3);
    }
    assert_eq!(
        driver.transport().attempts,
        (1..=3)
            .cycle()
            .take(9)
            .map(|id| wire::build_set_torque(id, false))
            .collect::<Vec<_>>()
    );
}

#[test]
fn explicit_enable_abort_clears_staged_output() {
    let (mut driver, clock, _) = rig(2);
    let cutoff = begin(&mut driver, &clock, 1, 1);
    assert!(matches!(
        driver.begin_torque_budgeted(true, 0).unwrap(),
        TorqueProgress::Pending { .. }
    ));
    assert!(driver.torque_transition_pending());
    driver.abort_enable();
    assert!(!driver.torque_transition_pending());
    assert!(driver.poll_torque_budgeted(cutoff, 0).is_err());
    assert_eq!(driver.end_release().tx, 1);
    begin(&mut driver, &clock, 2, 2);
    assert!(driver.poll_torque_budgeted(cutoff, 0).is_err());
    assert_eq!(driver.end_release().tx, 0);
    assert_eq!(
        driver.transport().delivered,
        [wire::build_set_torque(1, true)]
    );
}

#[test]
fn missing_hold_pose_can_be_polled_and_expired_replies_are_discarded() {
    let (mut driver, clock, _) = rig(2);
    let hold = [JointTarget::position(f32::NAN), JointTarget::position(0.0)];
    let cutoff = begin(&mut driver, &clock, 1, 2);
    let mut states = Vec::with_capacity(2);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    let report = driver.write_measured_hold_masked(1, &hold).unwrap();
    assert_eq!(
        &report.joint_status[..2],
        &[JointHoldStatus::UnheldNoFreshFeedback; 2]
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(driver.transport().delivered, [wire::build_query_angle(1)]);

    clock.advance(Duration::from_millis(40));
    driver.transport_mut().input.extend(angle_reply(1, 200));
    let cutoff = begin(&mut driver, &clock, 2, 2);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    let report = driver.write_measured_hold_masked(1, &hold).unwrap();
    assert_eq!(
        &report.joint_status[..2],
        &[
            JointHoldStatus::Held,
            JointHoldStatus::UnheldNoFreshFeedback
        ]
    );
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(
        driver.transport().delivered[1],
        wire::build_set_angle(1, 200, 20, 1000)
    );

    let cutoff = begin(&mut driver, &clock, 3, 1);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(driver.transport().delivered[2], wire::build_query_angle(1));
    clock.advance(Duration::from_millis(100));
    driver.transport_mut().input.extend(angle_reply(1, 700));
    let cutoff = begin(&mut driver, &clock, 4, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    assert_eq!(states[0].position, wire::tenth_deg_to_rad(200));
    assert_eq!(driver.feedback_ages()[0], Some(Duration::from_millis(100)));
    assert_eq!(driver.end_release().rx, 1);
}

#[test]
fn angle_expiry_and_feedback_use_the_same_parse_timestamp() {
    let (mut driver, clock, _) = rig(1);
    driver.transport_mut().angle = Some(500);
    driver.transport_mut().delay_replies = true;
    let cutoff = begin(&mut driver, &clock, 1, 1);
    let mut states = Vec::with_capacity(1);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);

    clock.advance(Duration::from_millis(99));
    driver.transport_mut().tick_during_parse = true;
    {
        let line = driver.transport_mut();
        line.input.append(&mut line.next_release);
    }
    let cutoff = begin(&mut driver, &clock, 2, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    assert_eq!(states[0].position, wire::tenth_deg_to_rad(500));
    // The reply passed the age check at 99 ms. A later clock read crossed
    // expiry, so the sample must still be dated at the parse time.
    assert_eq!(driver.feedback_ages()[0], Some(Duration::from_millis(1)));
    assert_eq!(driver.end_release().rx, 1);
}

#[test]
fn expired_truncated_angle_reply_does_not_block_future_polling() {
    let (mut driver, clock, _) = rig(2);
    driver.transport_mut().delay_replies = true;
    let cutoff = begin(&mut driver, &clock, 1, 1);
    let mut states = Vec::with_capacity(2);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);

    driver
        .transport_mut()
        .input
        .extend(&angle_reply(1, 550)[..4]);
    clock.advance(Duration::from_millis(100));
    driver.transport_mut().angle = Some(300);
    let cutoff = begin(&mut driver, &clock, 2, 1);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        0
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(driver.transport().delivered[1], wire::build_query_angle(2));

    {
        let line = driver.transport_mut();
        line.input.append(&mut line.next_release);
    }
    let cutoff = begin(&mut driver, &clock, 3, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    assert_eq!(states[0].position, 0.0);
    assert_eq!(states[1].position, wire::tenth_deg_to_rad(300));
    assert_eq!(driver.feedback_ages()[0], None);
    assert_eq!(driver.end_release().rx, 1);
}

#[test]
fn expired_servo_id_is_not_reused_before_a_successful_fence() {
    let (mut driver, clock, _) = rig(1);
    driver.transport_mut().delay_replies = true;
    let cutoff = begin(&mut driver, &clock, 1, 1);
    let mut states = Vec::with_capacity(1);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);

    clock.advance(Duration::from_millis(100));
    driver.transport_mut().recovery_ready = false;
    let cutoff = begin(&mut driver, &clock, 2, 1);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver.service_post_output().unwrap();
    assert_eq!(driver.transport().recoveries, 1);
    assert_eq!(driver.end_release().tx, 0);

    let line = driver.transport_mut();
    line.recovery_ready = true;
    line.input.extend(angle_reply(1, 900));
    line.angle = Some(400);
    let cutoff = begin(&mut driver, &clock, 3, 1);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    assert_eq!(driver.feedback_ages()[0], None);
    driver.service_post_output().unwrap();
    assert_eq!(driver.transport().recoveries, 2);
    assert_eq!(driver.end_release().tx, 1);

    {
        let line = driver.transport_mut();
        line.input.append(&mut line.next_release);
    }
    let cutoff = begin(&mut driver, &clock, 4, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    assert_eq!(states[0].position, wire::tenth_deg_to_rad(400));
    assert_eq!(driver.end_release().rx, 1);
}

#[test]
fn completed_servo_id_waits_for_fence_and_discards_delayed_duplicate() {
    let (mut driver, clock, _) = rig(1);
    driver.transport_mut().angle = Some(200);
    driver.transport_mut().delay_replies = true;
    let cutoff = begin(&mut driver, &clock, 1, 1);
    let mut states = Vec::with_capacity(1);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);

    clock.advance(Duration::from_millis(20));
    driver.transport_mut().recovery_ready = false;
    {
        let line = driver.transport_mut();
        line.input.append(&mut line.next_release);
    }
    let cutoff = begin(&mut driver, &clock, 2, 1);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    assert_eq!(states[0].position, wire::tenth_deg_to_rad(200));
    driver.service_post_output().unwrap();
    assert_eq!(driver.transport().recoveries, 1);
    assert_eq!(driver.end_release().tx, 0);

    clock.advance(Duration::from_millis(20));
    let line = driver.transport_mut();
    line.input.extend(angle_reply(1, 900));
    // This older reply has yet to reach the readable host queue.
    line.next_release.extend(angle_reply(1, 900));
    line.recovery_ready = true;
    line.angle = Some(400);
    let cutoff = begin(&mut driver, &clock, 3, 1);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    assert_eq!(states[0].position, wire::tenth_deg_to_rad(200));
    assert_eq!(driver.feedback_ages()[0], Some(Duration::from_millis(20)));
    driver.service_post_output().unwrap();
    assert_eq!(driver.transport().next_release, angle_reply(1, 400));
    assert_eq!(driver.transport().recoveries, 2);
    assert_eq!(driver.end_release().tx, 1);

    {
        let line = driver.transport_mut();
        line.input.append(&mut line.next_release);
    }
    let cutoff = begin(&mut driver, &clock, 4, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        1
    );
    assert_eq!(states[0].position, wire::tenth_deg_to_rad(400));
    assert_eq!(driver.end_release().rx, 1);
}

#[test]
fn unavailable_clean_line_fence_allows_hold_and_protective_disable() {
    let (mut driver, clock, _) = rig(1);
    driver.transport_mut().angle = Some(200);
    let cutoff = begin(&mut driver, &clock, 1, 1);
    let mut states = Vec::with_capacity(1);
    driver
        .read_joint_states_budgeted(&mut states, cutoff, 16)
        .unwrap();
    driver.service_post_output().unwrap();
    assert_eq!(driver.end_release().tx, 1);

    driver.transport_mut().recovery_ready = false;
    let cutoff = begin(&mut driver, &clock, 2, 1);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 16)
            .unwrap()
            .0,
        0
    );
    driver.service_post_output().unwrap();
    assert_eq!(driver.transport().recoveries, 1);
    assert_eq!(driver.end_release().tx, 0);
    begin(&mut driver, &clock, 3, 1);
    assert_eq!(
        driver
            .write_stop_hold(&[JointTarget::position(0.25)])
            .unwrap(),
        StopOutput::Sent { mask: 1 }
    );
    assert_eq!(
        driver
            .begin_disable_torque_budgeted(
                DisableKind::DisableProtective {
                    reason: DisableProtectiveReason::Thermal
                },
                0,
            )
            .unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    assert_eq!(driver.end_release().tx, 2);
    assert_eq!(
        driver.transport().delivered,
        [
            wire::build_query_angle(1),
            wire::build_set_angle(1, wire::rad_to_tenth_deg(0.25), 20, 1000),
            wire::build_set_torque(1, false),
        ]
    );
}

#[test]
fn startup_queries_all_axes_and_retains_unknown_torque() {
    let (mut driver, clock, _) = rig(6);
    driver.transport_mut().status = true;
    let mut axes = [AxisProbe::Silent; 6];
    let report = driver.startup_probe(clock.now() + Duration::from_millis(10), &mut axes);
    assert_eq!(
        (report.queried, report.complete, report.failure, report.tx),
        (true, true, None, 6)
    );
    assert_eq!(
        axes,
        [AxisProbe::Answered {
            torque: TorqueReg::Unknown,
            fault: None,
            mode: None,
            position_fresh: false,
            at: clock.now(),
        }; 6]
    );
    assert_eq!(
        driver.transport().delivered,
        (1..=6).map(wire::build_query_status).collect::<Vec<_>>()
    );
    let mut evidence = [TorqueEvidence::UNKNOWN; 6];
    assert_eq!(driver.torque_evidence_into(&mut evidence), 6);
    assert!(evidence
        .iter()
        .all(|source| source.state == TorqueReg::Unknown && source.at.is_none()));
}

#[test]
fn startup_status_rejects_prefence_packet_and_probes_past_silent_axis() {
    let (mut driver, clock, _) = rig(2);
    let line = driver.transport_mut();
    line.status = true;
    line.silent_status_axis = Some(1);
    line.input.extend(status_reply(1));

    let mut axes = [AxisProbe::Unknown; 2];
    let report = driver.startup_probe(clock.now() + Duration::from_millis(10), &mut axes);
    assert_eq!(
        (report.queried, report.complete, report.failure, report.tx),
        (true, true, None, 2)
    );
    assert_eq!(axes[0], AxisProbe::Silent);
    assert!(matches!(
        axes[1],
        AxisProbe::Answered {
            torque: TorqueReg::Unknown,
            ..
        }
    ));
    assert_eq!(
        driver.transport().attempts,
        [wire::build_query_status(1), wire::build_query_status(2)]
    );
}

#[test]
fn startup_status_silence_is_complete_after_all_queries_expire() {
    let (mut driver, clock, _) = rig(3);
    let mut axes = [AxisProbe::Unknown; 3];
    let report = driver.startup_probe(clock.now() + Duration::from_millis(12), &mut axes);
    assert_eq!(
        (report.queried, report.complete, report.failure, report.tx),
        (true, true, None, 3)
    );
    assert_eq!(axes, [AxisProbe::Silent; 3]);
    assert_eq!(
        driver.transport().attempts,
        [1, 2, 3].map(wire::build_query_status)
    );
}

#[test]
fn startup_status_failed_tx_counts_once_and_reports_incomplete_coverage() {
    let (mut driver, clock, _) = rig(2);
    driver.transport_mut().fail = Some(1);
    let mut axes = [AxisProbe::Unknown; 2];
    let report = driver.startup_probe(clock.now() + Duration::from_millis(10), &mut axes);
    assert_eq!(
        (report.queried, report.complete, report.failure, report.tx),
        (true, false, Some(ProbeFailure::Incomplete), 1)
    );
    assert_eq!(axes, [AxisProbe::Silent; 2]);
    assert_eq!(driver.transport().attempts, [wire::build_query_status(1)]);
    assert!(driver.transport().delivered.is_empty());
}

#[test]
fn startup_status_six_silent_axes_complete_at_300ms() {
    let (mut driver, clock, _) = rig(6);
    let mut axes = [AxisProbe::Unknown; 6];
    let deadline = clock.now() + Duration::from_millis(300);
    let report = driver.startup_probe(deadline, &mut axes);

    assert_eq!(report, ProbeReport {
        queried: true,
        tx: 6,
        rx: 0,
        complete: true,
        failure: None,
        measured_motion: false,
        unanswered: 0,
    });
    assert_eq!(axes, [AxisProbe::Silent; 6]);
    assert_eq!(clock.now(), deadline);
    assert_eq!(
        driver.transport().attempts,
        [1, 2, 3, 4, 5, 6].map(wire::build_query_status)
    );
}

#[test]
fn startup_status_rejects_late_reply_after_axis_timeout() {
    let (mut driver, clock, _) = rig(2);
    let line = driver.transport_mut();
    line.status = true;
    line.delay_replies = true;
    line.release_replies_at = Some(clock.now() + Duration::from_millis(6));

    let mut axes = [AxisProbe::Unknown; 2];
    let report = driver.startup_probe(clock.now() + Duration::from_millis(12), &mut axes);
    assert_eq!((report.complete, report.tx), (true, 2));
    assert_eq!(axes[0], AxisProbe::Silent);
    assert!(matches!(
        axes[1],
        AxisProbe::Answered {
            torque: TorqueReg::Unknown,
            ..
        }
    ));
    assert_eq!(
        driver.transport().attempts,
        [wire::build_query_status(1), wire::build_query_status(2)]
    );
}

#[test]
fn replaced_release_and_motion_short_write_use_only_whole_authorized_hold() {
    let (mut driver, clock, stop) = rig(2);
    let motion = [JointTarget::position(0.8), JointTarget::position(0.9)];
    let hold = [JointTarget::position(-0.2), JointTarget::position(-0.3)];
    begin(&mut driver, &clock, 1, 2);
    driver.set_tx_release_deadline(Some(clock.now()));
    begin(&mut driver, &clock, 2, 2);
    driver.transport_mut().short = true;
    assert_eq!(
        driver.write_joint_targets_bounded(&motion).unwrap(),
        TxBatchOutcome::Deferred { pending: 2 }
    );
    assert_eq!(
        driver.transport().partial,
        driver.transport().attempts[0][..4]
    );
    assert_eq!(driver.end_release().tx, 1);

    begin(&mut driver, &clock, 3, 2);
    stop.store(1, Ordering::SeqCst);
    assert!(matches!(
        driver.write_joint_targets_bounded(&motion),
        Err(ArmDriverError::EstopInhibited)
    ));
    assert_eq!(
        driver.write_stop_hold(&hold).unwrap(),
        StopOutput::Sent { mask: 3 }
    );
    assert_eq!(driver.end_release().tx, 2);
    assert_eq!(driver.transport().recoveries, 1);
    assert!(driver.transport().partial.is_empty());
    assert_eq!(
        driver.transport().delivered,
        [
            wire::build_set_angle(1, wire::rad_to_tenth_deg(-0.2), 20, 1000),
            wire::build_set_angle(2, wire::rad_to_tenth_deg(-0.3), 20, 1000),
        ]
    );
}

#[test]
fn startup_status_recovery_rechecks_cutoff_after_empty_read() {
    let (mut driver, clock, _) = rig(1);
    driver.transport_mut().status = true;
    let budget = Duration::from_millis(10);
    assert!(!driver.probe_hardware_disarmed_until(clock.now() + budget));
    assert_eq!(driver.transport().delivered, [wire::build_query_status(1)]);

    driver.transport_mut().advance_on_empty = Some(budget);
    let cutoff = clock.now() + budget;
    assert!(!driver.probe_hardware_disarmed_until(cutoff));
    assert_eq!(clock.now(), cutoff);
    assert_eq!(driver.transport().recoveries, 0);
    assert_eq!(driver.transport().attempts, [wire::build_query_status(1)]);
}
