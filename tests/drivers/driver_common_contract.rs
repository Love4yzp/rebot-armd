use super::*;
use armd::driver::{RestPoseGateStatus, StoppedDisableGate};

#[test]
fn feedback_age_is_inclusive_and_handles_missing_and_future_samples() {
    let (bus, clock) = ForwardingTestBus::new();
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2]);
    let sample_at = clock.now();
    bus.rx.lock().unwrap().push_back((
        ForwardingTestBus::feedback_frame(1, 0, 0.0),
        Some(sample_at),
    ));
    driver.read_joint_states().unwrap();
    assert_eq!(driver.feedback_ages()[1], None);
    assert!(!driver.feedback_all_within(2, Duration::from_millis(250)));

    bus.rx.lock().unwrap().push_back((
        ForwardingTestBus::feedback_frame(2, 0, 0.0),
        Some(sample_at + Duration::from_millis(1)),
    ));
    driver.read_joint_states().unwrap();
    let newest = driver.feedback_receive_instants()[1].unwrap();
    assert_eq!(
        driver.feedback_ages()[1],
        Some(clock.now().saturating_duration_since(newest))
    );

    let limit = Duration::from_millis(250);
    let oldest = driver.feedback_receive_instants()[0].unwrap();
    clock.advance((oldest + limit).saturating_duration_since(clock.now()));
    assert!(driver.feedback_all_within(2, limit));
    clock.advance(Duration::from_nanos(1));
    assert!(!driver.feedback_all_within(2, limit));
    let mut ages = Vec::new();
    driver.feedback_age_ms_into(&mut ages);
    assert_eq!(ages[0], Some(250));
}

#[test]
fn invalid_scalar_rest_refuses_without_sending() {
    let (bus, clock) = ForwardingTestBus::new();
    let mut driver = enable_two_joint_driver(&bus, &clock);
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(true.into()),
        has_resting_pose: true,
        arm_joints: [0; armd::rt_core::mailbox::MAX_DOF],
        arm_joints_len: 1,
        rest_positions: [0.0; armd::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: f32::NAN,
    });
    assert_eq!(
        driver.scalar_rest_pose_gate_status(),
        RestPoseGateStatus::RefusedNonRest
    );
    assert!(matches!(
        driver.begin_disable_torque_budgeted(
            armd::driver::DisableKind::DisableRequested {
                started_at: clock.now(),
            },
            64,
        ),
        Err(ArmDriverError::TorqueOffWouldDrop)
    ));
    assert!(bus.take_tx().is_empty());
}

struct CountingClock {
    inner: Arc<MockClock>,
    reads: std::sync::atomic::AtomicUsize,
}

impl DriverClock for CountingClock {
    fn clock_id(&self) -> u64 {
        self.inner.clock_id()
    }

    fn now(&self) -> Instant {
        self.reads
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        self.inner.now()
    }

    fn sleep(&self, duration: Duration) {
        self.inner.sleep(duration);
    }

    fn yield_now(&self) {
        self.inner.yield_now();
    }
}

struct CountingBus {
    inner: ForwardingTestBus,
    clock: Arc<CountingClock>,
}

impl CanTransport for CountingBus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        self.inner.transmit(frame)
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.inner.receive()
    }

    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        self.inner.receive_with_rx_time()
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        self.inner.flush()
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(self.clock.clone())
    }
}

#[test]
fn feedback_samples_each_present_timestamp_and_short_circuits() {
    use std::sync::atomic::Ordering::Relaxed;

    let (bus, clock) = ForwardingTestBus::new();
    let counter = Arc::new(CountingClock {
        inner: clock.clone(),
        reads: Default::default(),
    });
    let mut driver = DamiaoArmDriver::new_without_timeout_check(
        CountingBus {
            inner: bus.clone(),
            clock: counter.clone(),
        },
        vec![1, 2],
    );
    bus.rx.lock().unwrap().push_back((
        ForwardingTestBus::feedback_frame(1, 0, 0.0),
        Some(clock.now()),
    ));
    driver.read_joint_states().unwrap();
    counter.reads.store(0, Relaxed);
    assert_eq!(driver.feedback_ages()[1], None);
    assert_eq!(counter.reads.swap(0, Relaxed), 1);
    assert!(!driver.feedback_all_within(1, Duration::from_millis(250)));
    assert_eq!(counter.reads.swap(0, Relaxed), 0);

    bus.rx.lock().unwrap().push_back((
        ForwardingTestBus::feedback_frame(2, 0, 0.0),
        Some(clock.now()),
    ));
    driver.read_joint_states().unwrap();
    counter.reads.store(0, Relaxed);
    assert!(driver.feedback_all_within(2, Duration::from_millis(250)));
    assert_eq!(counter.reads.swap(0, Relaxed), 2);
    clock.advance(Duration::from_millis(251));
    assert!(!driver.feedback_all_within(2, Duration::from_millis(250)));
    assert_eq!(counter.reads.swap(0, Relaxed), 1);
}

#[test]
fn envelope_refusal_precedes_incomplete_drain_which_precedes_staleness() {
    use armd::driver::RestPoseEnvelope;
    use armd::model::ArmConfig;

    let (bus, clock) = ForwardingTestBus::new();
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2]);
    let mut envelope = RestPoseEnvelope::from_config(&ArmConfig::rebot_dm());
    envelope.arm_joints = [0; armd::rt_core::mailbox::MAX_DOF];
    envelope.arm_joints[1] = 1;
    envelope.arm_joints_len = 2;
    envelope.rest_positions.fill(0.0);
    envelope.position_tolerances.fill(0.05);
    envelope.max_velocities.fill(1.0);
    envelope.has_support_torque_limits = false;
    envelope.has_support_load_limits = false;
    driver.set_rest_envelope(envelope);

    // Only J1 has a sample. Leave a packet queued so that the preceding
    // receive boundary cannot count as a drained release.
    let mut states = Vec::new();
    let frame = ForwardingTestBus::feedback_frame(1, 0, 0.0);
    driver.read_joint_states().unwrap();
    clock.advance(Duration::from_millis(1));
    bus.rx.lock().unwrap().push_back((frame, Some(clock.now())));
    driver.read_joint_states().unwrap();
    bus.rx.lock().unwrap().push_back((frame, Some(clock.now())));
    bus.rx.lock().unwrap().push_back((frame, Some(clock.now())));
    let (_, exhausted) = driver
        .read_joint_states_budgeted(&mut states, clock.now() + Duration::from_millis(5), 1)
        .unwrap();
    assert!(exhausted);
    assert_eq!(
        driver.rest_pose_gate_status(),
        RestPoseGateStatus::PendingDrainOrWindow
    );

    envelope.rest_positions[0] = f32::NAN;
    driver.set_rest_envelope(envelope);
    assert_eq!(
        driver.rest_pose_gate_status(),
        RestPoseGateStatus::RefusedNonRest
    );
    envelope.rest_positions[0] = 0.0;
    driver.set_rest_envelope(envelope);
    clock.advance(Duration::from_millis(101));
    let cutoff = clock.now() + Duration::from_millis(5);
    driver.begin_control_release(1000);
    driver.set_tx_release_deadline(Some(cutoff));
    driver
        .tx_ext_mut()
        .unwrap()
        .sync_release_budget_limits(64, 0);
    assert!(
        !driver
            .read_joint_states_budgeted(&mut states, cutoff, 64)
            .unwrap()
            .1
    );
    assert_eq!(
        driver.rest_pose_gate_status(),
        RestPoseGateStatus::StaleOrMissing
    );
}
