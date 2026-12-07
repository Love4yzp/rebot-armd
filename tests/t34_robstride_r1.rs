use std::sync::{
    atomic::{AtomicBool, AtomicU64, Ordering},
    Arc,
};
use std::time::{Duration, Instant};

use armd::driver::rt_contract::{
    AxisProbe, ProbeFailure, ProbeReport, ReleaseIo, RtDriverExt, TorqueEvidence, TorqueReg,
};
use armd::driver::{
    ArmDriver, ArmDriverError, DisableKind, DisableProtectiveReason, JointHoldStatus, JointTarget,
    RestPoseGateStatus, RobStrideArmDriver, StoppedDisableGate, TorqueOutcome, TorqueProgress,
    TxBatchOutcome, STOPPED_DISABLE_REQUEST_LIFETIME,
};
use armd::protocol::robstride;
use armd::rt_core::{mailbox::MAX_DOF, urgent::EstopGate};
use armd::transport::{
    CanFrame, CanRxTime, CanTransport, DriverClock, MockCanTransport, MockClock, TransportError,
};

const PERIOD: Duration = Duration::from_millis(20);

struct Bus {
    inner: MockCanTransport,
    attempts: Vec<CanFrame>,
    rejected_axis: Option<u8>,
    error_frame_next: bool,
    advance_on_receive: Option<(MockClock, Duration)>,
    scheduled_feedback: Option<(MockClock, Instant, CanFrame)>,
    delay_after_empty: Option<(MockClock, Instant, Duration)>,
}

impl CanTransport for Bus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        self.attempts.push(*frame);
        if Some(frame.id as u8) == self.rejected_axis {
            return Err(TransportError::NoBufferSpace);
        }
        self.inner.transmit(frame)
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.receive_with_rx_time().map(|(frame, _)| frame)
    }

    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        if std::mem::take(&mut self.error_frame_next) {
            return Err(TransportError::CanBusErrorFrame { id: 1 });
        }
        if let Some((clock, elapsed)) = self.advance_on_receive.take() {
            clock.advance(elapsed);
        }
        if self
            .scheduled_feedback
            .as_ref()
            .is_some_and(|(clock, at, _)| clock.now() >= *at)
        {
            let (_, at, frame) = self.scheduled_feedback.take().unwrap();
            self.inner.provide_rx_frame_at(frame, at);
        }
        let result = self.inner.receive_with_rx_time();
        if matches!(result, Err(TransportError::WouldBlock | TransportError::Timeout))
            && self.delay_after_empty.as_ref().is_some_and(|(clock, at, _)| clock.now() >= *at)
        {
            let (clock, _, delay) = self.delay_after_empty.take().unwrap();
            clock.advance(delay);
        }
        result
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        self.inner.clock()
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        panic!("unexpected flush")
    }

    fn supports_nonblocking_rt(&self) -> bool {
        true
    }

    fn supports_bounded_flush(&self) -> bool {
        true
    }

    fn flush_is_noop(&self) -> bool {
        true
    }
}

type Driver = RobStrideArmDriver<Bus>;

fn fixture() -> (Driver, MockClock) {
    let clock = MockClock::new();
    let bus = Bus {
        inner: MockCanTransport::new().with_clock(clock.clone()),
        attempts: Vec::new(),
        rejected_axis: None,
        error_frame_next: false,
        advance_on_receive: None,
        scheduled_feedback: None,
        delay_after_empty: None,
    };
    (RobStrideArmDriver::new(bus, vec![1, 2]), clock)
}

fn begin(drv: &mut Driver, clock: &MockClock, seq: u64, rx: u16, tx: u16) {
    drv.begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: clock.now() + PERIOD,
        rx_remaining: rx,
        tx_remaining: tx,
    });
}

fn feedback(id: u8, position_hi: u8) -> CanFrame {
    CanFrame::new_extended(
        robstride::build_feedback_extended_id(0, id, 0xFD),
        &[position_hi, 0, 0x80, 0, 0x80, 0, 0, 250],
    )
    .unwrap()
}

#[test]
fn robstride_protective_disable_skips_no_axes_on_congestion_and_retries_full_batch() {
    let (mut drv, clock) = fixture();
    let protective = DisableKind::DisableProtective {
        reason: DisableProtectiveReason::Thermal,
    };
    drv.can_mut().rejected_axis = Some(1);
    begin(&mut drv, &clock, 1, 0, 0);
    assert!(matches!(
        drv.begin_disable_torque_budgeted(protective, 0),
        Err(ArmDriverError::Transport(TransportError::WouldBlock))
    ));
    assert_eq!(drv.disable_dispatched_mask(), 2);
    assert!(drv.begin_disable_torque_budgeted(protective, 0).is_err());
    assert_eq!(drv.end_release().tx, 2);

    drv.can_mut().rejected_axis = None;
    for seq in 2..=3 {
        begin(&mut drv, &clock, seq, 0, 0);
        assert_eq!(
            drv.begin_disable_torque_budgeted(protective, 0).unwrap(),
            TorqueProgress::Done(TorqueOutcome::Unconfirmed)
        );
        assert_eq!(drv.end_release().tx, 2);
    }
    assert_eq!(
        drv.can_mut().attempts,
        [1, 2, 1, 2, 1, 2].map(|id| robstride::build_stop_frame(id, 0xFD))
    );
}

#[test]
fn robstride_abort_enable_removes_staged_axis_with_unchanged_stop_stamp() {
    let (mut drv, clock) = fixture();
    begin(&mut drv, &clock, 1, 0, 1);
    assert!(matches!(
        drv.begin_torque_budgeted(true, 0).unwrap(),
        TorqueProgress::Pending { .. }
    ));
    assert!(drv.torque_transition_pending());
    drv.abort_enable();
    assert!(!drv.torque_transition_pending());
    assert_eq!(drv.end_release().tx, 1);

    begin(&mut drv, &clock, 2, 0, 2);
    assert!(drv.poll_torque_budgeted(clock.now() + PERIOD, 0).is_err());
    assert_eq!(drv.end_release().tx, 0);
    assert_eq!(
        drv.can_mut().attempts,
        [robstride::build_enable_frame(1, 0xFD)]
    );
}

#[test]
fn robstride_park_progress_is_request_scoped_and_current_gate_is_checked_on_completion() {
    let (mut drv, clock) = fixture();
    let stop = Arc::new(AtomicU64::new(0));
    drv.set_estop_gate(
        EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)))
            .with_owner_stop_gen(stop.clone()),
    );
    let mut arm_joints = [0; MAX_DOF];
    arm_joints[1] = 1;
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 2,
        rest_positions: [0.0; MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    let mut states = Vec::with_capacity(2);
    begin(&mut drv, &clock, 1, 4, 0);
    drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 4)
        .unwrap();
    drv.end_release();
    for seq in 2..=4 {
        clock.advance(PERIOD);
        begin(&mut drv, &clock, seq, 4, 0);
        drv.can_mut()
            .inner
            .provide_rx_frames(&[feedback(1, 0x80), feedback(2, 0x80)]);
        drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 4)
            .unwrap();
        drv.end_release();
    }
    assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);

    let request = DisableKind::DisableRequested {
        started_at: clock.now(),
    };
    begin(&mut drv, &clock, 5, 0, 1);
    assert!(matches!(
        drv.begin_client_park_disable_with_kind(request, Some(0), Some(0)),
        Err(ArmDriverError::Transport(TransportError::WouldBlock))
    ));
    assert_eq!(drv.end_release().tx, 1);
    begin(&mut drv, &clock, 6, 0, 2);
    assert_eq!(
        drv.begin_client_park_disable_with_kind(request, Some(0), Some(0))
            .unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    assert_eq!(drv.end_release().tx, 1);

    clock.advance(Duration::from_millis(1));
    let replacement = DisableKind::DisableRequested {
        started_at: clock.now(),
    };
    begin(&mut drv, &clock, 7, 4, 2);
    assert_eq!(
        drv.begin_client_park_disable_with_kind(replacement, Some(0), Some(0))
            .unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    stop.store(1, Ordering::SeqCst);
    assert!(matches!(
        drv.begin_client_park_disable_with_kind(replacement, Some(0), Some(0)),
        Err(ArmDriverError::EstopInhibited)
    ));
    assert_eq!(drv.end_release().tx, 2);

    clock.advance(PERIOD);
    begin(&mut drv, &clock, 8, 4, 2);
    drv.can_mut()
        .inner
        .provide_rx_frames(&[feedback(1, 0xA0), feedback(2, 0x80)]);
    assert!(matches!(
        drv.begin_disable_torque_budgeted(replacement, 4),
        Err(ArmDriverError::TorqueOffWouldDrop)
    ));
    assert_eq!(drv.end_release().tx, 0);

    clock.advance(STOPPED_DISABLE_REQUEST_LIFETIME);
    begin(&mut drv, &clock, 9, 0, 2);
    assert!(matches!(
        drv.begin_disable_torque_budgeted(replacement, 0),
        Err(ArmDriverError::DisableRequestExpired)
    ));
    assert_eq!(drv.end_release().tx, 0);
    assert_eq!(
        drv.can_mut().attempts,
        [1, 2, 1, 2].map(|id| robstride::build_stop_frame(id, 0xFD))
    );
}

#[test]
fn robstride_rt_receive_charges_consumed_bus_error_and_respects_rx_limit() {
    let (mut drv, clock) = fixture();
    drv.can_mut().error_frame_next = true;
    drv.can_mut().inner.provide_rx_frame(feedback(1, 0x80));
    begin(&mut drv, &clock, 1, 1, 0);
    let mut states = Vec::with_capacity(2);
    assert_eq!(
        drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 1)
            .unwrap()
            .0,
        1
    );
    assert_eq!(
        drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 1)
            .unwrap()
            .0,
        0
    );
    let usage = drv.end_release();
    assert_eq!(usage.rx, 1);
    assert!(!usage.rx_drained);
    assert_eq!(drv.can_mut().inner.rx_len(), 1);
}

#[test]
fn robstride_legacy_disarm_probe_is_cached_and_rt_startup_probe_is_passive() {
    let (mut drv, clock) = fixture();
    let now = clock.now();
    drv.can_mut().inner.provide_rx_frame(feedback(1, 0x80));
    assert!(!drv.probe_hardware_disarmed_until(now + PERIOD));
    assert_eq!(drv.can_mut().inner.rx_len(), 1);
    assert_eq!(drv.feedback_instants(), [None, None]);

    assert!(!drv.rt_startup_probe(now));
    assert_eq!(drv.can_mut().inner.rx_len(), 1);
    let mut axes = [AxisProbe::Unknown; 2];
    let report = drv.startup_probe(now + PERIOD, &mut axes);
    assert_eq!(
        (report.queried, report.complete, report.tx, report.rx),
        (false, true, 0, 1)
    );
    assert_eq!(
        axes,
        [
            AxisProbe::Answered {
                torque: TorqueReg::Unknown,
                fault: None,
                mode: None,
                position_fresh: true,
                at: now,
            },
            AxisProbe::Silent
        ]
    );
    assert_eq!(drv.can_mut().inner.rx_len(), 0);
    assert_eq!(drv.feedback_instants(), [Some(now), None]);
    assert!(drv.can_mut().attempts.is_empty());
    let mut evidence = [TorqueEvidence::UNKNOWN; 2];
    assert_eq!(drv.torque_evidence_into(&mut evidence), 2);
    for axis in evidence {
        assert_eq!(axis.state, TorqueReg::Unknown);
        assert_eq!(
            (
                axis.request_seq,
                axis.last_torque_tx_seq,
                axis.at,
                axis.reads
            ),
            (0, 0, None, 0)
        );
    }
}

#[test]
fn robstride_passive_survey_rejects_prefence_and_late_frames() {
    let (mut drv, clock) = fixture();
    let old = clock.now();
    clock.advance(Duration::from_millis(1));
    let now = clock.now();
    drv.can_mut()
        .inner
        .provide_rx_frame_at(feedback(1, 0x80), old);
    let mut axes = [AxisProbe::Unknown; 2];
    let report = drv.startup_probe(now + PERIOD, &mut axes);
    assert_eq!((report.complete, report.tx, report.rx), (true, 0, 1));
    assert_eq!(axes, [AxisProbe::Silent; 2]);

    drv.can_mut().inner.provide_rx_frame(feedback(2, 0x80));
    drv.can_mut().advance_on_receive = Some((clock.clone(), PERIOD));
    let report = drv.startup_probe(clock.now() + PERIOD, &mut axes);
    assert_eq!(
        (report.complete, report.failure, report.tx, report.rx),
        (false, Some(ProbeFailure::Deadline), 0, 1)
    );
    assert_eq!(axes, [AxisProbe::Silent; 2]);
    assert!(drv.can_mut().attempts.is_empty());
}

#[test]
fn robstride_startup_survey_observes_fault_after_initial_empty_read() {
    let (mut drv, clock) = fixture();
    let now = clock.now();
    let mut fault = feedback(2, 0x80);
    fault.id = robstride::build_feedback_extended_id(4, 2, 0xFD);
    let deadline = now + PERIOD;
    let at = deadline - Duration::from_micros(50);
    drv.can_mut().scheduled_feedback = Some((clock.clone(), at, fault));
    let mut axes = [AxisProbe::Unknown; 2];
    let report = drv.startup_probe(deadline, &mut axes);
    assert_eq!(clock.now(), deadline);
    assert_eq!(
        (report.queried, report.complete, report.tx, report.rx),
        (false, true, 0, 1)
    );
    assert_eq!(
        axes,
        [
            AxisProbe::Silent,
            AxisProbe::Answered {
                torque: TorqueReg::Unknown,
                fault: Some(4),
                mode: None,
                position_fresh: true,
                at,
            }
        ]
    );
    assert!(drv.can_mut().attempts.is_empty());
}

#[test]
fn robstride_startup_survey_reports_an_unsampled_cutoff_as_incomplete() {
    let (mut drv, clock) = fixture();
    let deadline = clock.now() + PERIOD;
    let mut fault = feedback(2, 0x80);
    fault.id = robstride::build_feedback_extended_id(4, 2, 0xFD);
    drv.can_mut().delay_after_empty = Some((
        clock.clone(),
        deadline - Duration::from_millis(1),
        Duration::from_millis(2),
    ));
    drv.can_mut().scheduled_feedback = Some((
        clock.clone(),
        deadline - Duration::from_micros(500),
        fault,
    ));
    let mut axes = [AxisProbe::Unknown; 2];
    let report = drv.startup_probe(deadline, &mut axes);

    assert_eq!(report, ProbeReport {
        complete: false,
        failure: Some(ProbeFailure::Incomplete),
        ..ProbeReport::PASSIVE
    });
    assert_eq!(axes, [AxisProbe::Silent; 2]);
    assert_eq!(clock.now(), deadline + Duration::from_millis(1));
    assert!(drv.can_mut().scheduled_feedback.is_some());
    assert!(drv.can_mut().attempts.is_empty());
}

#[test]
fn robstride_startup_survey_does_not_replenish_its_rx_allowance_after_empty() {
    let (mut drv, clock) = fixture();
    for _ in 0..63 {
        drv.can_mut().inner.provide_rx_frame(feedback(1, 0x80));
    }
    let at = clock.now() + Duration::from_millis(5);
    drv.can_mut().scheduled_feedback = Some((clock.clone(), at, feedback(2, 0x80)));
    let mut axes = [AxisProbe::Unknown; 2];
    let report = drv.startup_probe(clock.now() + PERIOD, &mut axes);
    assert_eq!(report, ProbeReport {
        queried: false,
        tx: 0,
        rx: 64,
        complete: false,
        failure: Some(ProbeFailure::Incomplete),
        measured_motion: false,
        unanswered: 0,
    });
    assert_eq!(clock.now(), at);
    assert_eq!(drv.can_mut().inner.rx_len(), 0);
    assert!(drv.can_mut().attempts.is_empty());
}

#[test]
fn robstride_new_release_discards_previous_action_deadline() {
    let (mut drv, clock) = fixture();
    begin(&mut drv, &clock, 1, 0, 2);
    drv.set_tx_release_deadline(Some(clock.now()));
    let targets = [JointTarget::position(0.5), JointTarget::position(-0.5)];
    assert!(matches!(
        drv.write_joint_targets_bounded(&targets),
        Err(ArmDriverError::Transport(TransportError::Timeout))
    ));
    begin(&mut drv, &clock, 2, 0, 2);
    assert_eq!(
        drv.write_joint_targets_bounded(&targets).unwrap(),
        TxBatchOutcome::Complete
    );
    assert_eq!(drv.end_release().tx, 2);
}

#[test]
fn robstride_excluded_axis_report_uses_freshness_unless_already_disabled() {
    let (mut drv, clock) = fixture();
    begin(&mut drv, &clock, 1, 4, 0);
    let mut states = Vec::with_capacity(2);
    drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 4)
        .unwrap();
    drv.end_release();
    clock.advance(PERIOD);
    drv.can_mut().inner.provide_rx_frame(feedback(2, 0x80));
    begin(&mut drv, &clock, 2, 4, 0);
    drv.read_joint_states_budgeted(&mut states, clock.now() + PERIOD, 4)
        .unwrap();
    let targets = [JointTarget::position(0.0), JointTarget::position(0.0)];
    let report = drv.write_measured_hold_masked(0, &targets).unwrap();
    assert_eq!(
        report.joint_status[..2],
        [
            JointHoldStatus::UnheldNoFreshFeedback,
            JointHoldStatus::SkippedOff
        ]
    );
    drv.begin_disable_torque_budgeted(
        DisableKind::DisableProtective {
            reason: DisableProtectiveReason::Thermal,
        },
        0,
    )
    .unwrap();
    let report = drv.write_measured_hold_masked(0, &targets).unwrap();
    assert_eq!(report.joint_status[..2], [JointHoldStatus::SkippedOff; 2]);
    assert_eq!(drv.end_release().tx, 2);
}

#[test]
fn robstride_configured_host_id_and_non_sequential_motor_ids_in_rt_probe_and_stop() {
    let clock = MockClock::new();
    let bus = Bus {
        inner: MockCanTransport::new().with_clock(clock.clone()),
        attempts: Vec::new(),
        rejected_axis: None,
        error_frame_next: false,
        advance_on_receive: None,
        scheduled_feedback: None,
        delay_after_empty: None,
    };
    let cfg = robstride::RobStrideDriverConfig {
        host_id: 0xAA,
        default_kp: 40.0,
        default_kd: 1.0,
        joints: vec![
            robstride::RobStrideJointConfig {
                motor_id: 11,
                model: robstride::RobStrideModel::Rs03,
                control_mode: armd::motor_mode::ControlMode::Impedance,
                limits: None,
                supports_voltage: None,
                voltage_param_index: None,
                measure_note: None,
            },
            robstride::RobStrideJointConfig {
                motor_id: 22,
                model: robstride::RobStrideModel::Rs00,
                control_mode: armd::motor_mode::ControlMode::Impedance,
                limits: None,
                supports_voltage: None,
                voltage_param_index: None,
                measure_note: None,
            },
        ],
        watchdog: None,
    };
    let mut drv = RobStrideArmDriver::from_config(bus, cfg).unwrap();
    assert!(drv.doc_based_unqualified());

    let now = clock.now();
    // Feedback addressed to legacy 0xFD is ignored; feedback addressed to configured 0xAA with
    // mode_status = Motor (0b10 -> bits 23..22) is accepted with fault = None.
    drv.can_mut().inner.provide_rx_frames(&[
        CanFrame::new_extended(
            robstride::build_feedback_extended_id_with_mode(
                robstride::RobStrideModeStatus::Motor,
                0x04,
                11,
                0xFD,
            ),
            &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap(),
        CanFrame::new_extended(
            robstride::build_feedback_extended_id_with_mode(
                robstride::RobStrideModeStatus::Motor,
                0x00,
                11,
                0xAA,
            ),
            &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap(),
        robstride::build_fault_feedback_frame(22, 0xAA, 1u32 << 3, 0),
    ]);
    let mut axes = [AxisProbe::Unknown; 2];
    let report = drv.startup_probe(now + PERIOD, &mut axes);
    assert_eq!((report.queried, report.complete, report.tx, report.rx), (false, true, 0, 3));
    assert_eq!(
        axes,
        [
            AxisProbe::Answered {
                torque: TorqueReg::Unknown,
                fault: None,
                mode: None,
                position_fresh: true,
                at: now,
            },
            AxisProbe::Answered {
                torque: TorqueReg::Unknown,
                fault: Some(1 << 3),
                mode: None,
                position_fresh: false,
                at: now,
            },
        ]
    );
    assert!(drv.has_hardware_fault());

    begin(&mut drv, &clock, 1, 0, 0);
    assert_eq!(
        drv.begin_disable_torque_budgeted(
            DisableKind::DisableProtective {
                reason: DisableProtectiveReason::Thermal,
            },
            0,
        )
        .unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    assert_eq!(drv.end_release().tx, 2);
    assert_eq!(
        drv.can_mut().attempts,
        [11, 22].map(|id| robstride::build_stop_frame(id, 0xAA))
    );
}
