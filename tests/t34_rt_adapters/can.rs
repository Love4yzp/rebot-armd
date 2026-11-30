use super::*;
use crate::rt_contract_conformance::{zero_tx_allowance, Rig};
use armd::driver::rt_contract::{ExemptTxClass, RtDriverExt, StopOutput};
use armd::driver::zero_offset::ZeroOffsetDriver;
use armd::driver::{
    ArmDriverError, JointTarget, RobStrideArmDriver, TorqueOutcome, TorqueProgress,
};
use armd::protocol::robstride;
use armd::transport::{
    CanFrame, CanTransport, DriverClock, MockCanTransport, MockClock, TransportError,
};
use std::sync::{
    atomic::{AtomicBool, AtomicUsize, Ordering},
    Arc,
};

struct Bus {
    inner: MockCanTransport,
    attempts: Vec<CanFrame>,
    count: Arc<AtomicUsize>,
    block: bool,
    flush_is_noop: bool,
    abort_on_write: Option<Arc<AtomicBool>>,
    verify_wire: std::collections::VecDeque<CanFrame>,
}

impl CanTransport for Bus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        self.inner.clock()
    }
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        self.count.fetch_add(1, Ordering::Relaxed);
        if let Some(expected) = self.verify_wire.pop_front() {
            assert_eq!(*frame, expected);
        }
        self.attempts.push(*frame);
        if let Some(flag) = self.abort_on_write.take() {
            flag.store(true, Ordering::SeqCst);
        }
        if self.block {
            return Err(TransportError::NoBufferSpace);
        }
        self.inner.transmit(frame)
    }
    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.inner.receive()
    }
    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        self.inner.receive_timestamped()
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        panic!("RT flush")
    }
    fn flush_is_noop(&self) -> bool {
        self.flush_is_noop
    }
    fn supports_bounded_flush(&self) -> bool {
        true
    }
    fn supports_nonblocking_rt(&self) -> bool {
        true
    }
}

type Driver = RobStrideArmDriver<Bus>;

fn rig() -> (Driver, MockClock) {
    let clock = MockClock::new();
    let inner = MockCanTransport::new().with_clock(clock.clone());
    (
        RobStrideArmDriver::new(
            Bus {
                inner,
                attempts: Vec::new(),
                count: Arc::new(AtomicUsize::new(0)),
                block: false,
                flush_is_noop: true,
                abort_on_write: None,
                verify_wire: Default::default(),
            },
            vec![1, 2],
        ),
        clock,
    )
}

#[test]
fn robstride_admission_requires_bounded_socketcan_style_transport() {
    use armd::rt_core::executor::{executor_admission, AdmissionRefusal};

    let (driver, _) = rig();
    let mut driver = ZeroOffsetDriver::new(Box::new(driver), &[]);
    assert!(driver.supports_rt_executor().is_err(), "legacy torque path stays on the legacy driver calls");
    assert_eq!(executor_admission(&driver), Ok(()));
    assert!(driver.rt_ext_mut().unwrap().doc_based_unqualified());

    let (mut driver, _) = rig();
    driver.can_mut().flush_is_noop = false;
    assert!(driver.qualify_rt_executor().is_err());
    assert_eq!(executor_admission(&driver), Err(AdmissionRefusal::MissingAdapter));
    assert!(driver.can_mut().attempts.is_empty());
}

struct CanRig(Driver, MockClock, Arc<AtomicUsize>);
impl Rig for CanRig {
    fn adapter(&mut self) -> &mut dyn RtDriverExt {
        self.0.rt_ext_mut().unwrap()
    }
    fn now(&self) -> Instant {
        self.1.now()
    }
    fn attempted(&self) -> usize {
        self.2.load(Ordering::Relaxed)
    }
}

#[test]
fn robstride_release_congestion_debt_and_cutoff() {
    let (mut driver, clock) = rig();
    let targets = [JointTarget::position(0.5), JointTarget::position(-0.5)];
    let count = driver.can_mut().count.clone();
    let mut fixture = CanRig(driver, clock, count);
    zero_tx_allowance(&mut fixture, &targets);
    let CanRig(mut driver, clock, _) = fixture;
    driver.can_mut().block = true;
    begin(&mut driver, 2, clock.now() + RELEASE, 0, 2);
    assert_eq!(
        driver.write_stop_hold(&targets).unwrap(),
        StopOutput::Deferred { unsent_mask: 3 }
    );
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(driver.can_mut().attempts.len(), 1);
    driver.can_mut().block = false;
    begin(&mut driver, 3, clock.now() + RELEASE, 0, 1);
    assert_eq!(
        driver.write_stop_hold(&targets).unwrap(),
        StopOutput::Deferred { unsent_mask: 2 }
    );
    assert_eq!(driver.end_release().tx, 1);
    begin(&mut driver, 4, clock.now(), 0, 9);
    assert_eq!(
        driver.write_stop_hold(&targets).unwrap(),
        StopOutput::Deferred { unsent_mask: 2 }
    );
    assert_eq!(driver.end_release().tx, 0);
    clock.advance(Duration::from_millis(100));
    begin(&mut driver, 5, clock.now() + RELEASE, 0, 1);
    assert_eq!(
        driver.write_stop_hold(&targets).unwrap(),
        StopOutput::Stalled { axis: 1 }
    );
    assert_eq!(driver.end_release().tx, 0);
    assert_eq!(
        driver
            .can_mut()
            .attempts
            .iter()
            .map(|f| f.id as u8)
            .collect::<Vec<_>>(),
        [1, 1]
    );
}

#[test]
fn robstride_protective_exemption_and_mid_batch_abort() {
    let (mut driver, clock) = rig();
    let flag = Arc::new(AtomicBool::new(false));
    driver.set_abort_flag(flag.clone());
    driver.can_mut().abort_on_write = Some(flag);
    begin(&mut driver, 1, clock.now() + RELEASE, 0, 9);
    assert!(matches!(
        driver.begin_torque_budgeted(true, 0),
        Err(ArmDriverError::EstopInhibited)
    ));
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(
        driver.can_mut().attempts[0],
        robstride::build_enable_frame(1, 0xFD)
    );
    let bound = driver.rt_io_bounds().exempt_tx[ExemptTxClass::ProtectiveDisable as usize];
    assert_eq!((bound.max_attempts, bound.may_cross_cutoff), (2, true));
    begin(&mut driver, 2, clock.now(), 0, 0);
    driver.can_mut().block = true;
    for _ in 0..3 {
        assert!(driver
            .begin_disable_torque_budgeted(protective(), 0)
            .is_err());
    }
    assert_eq!(driver.end_release().tx, 2);
    driver.can_mut().block = false;
    begin(&mut driver, 3, clock.now(), 0, 0);
    assert_eq!(
        driver
            .begin_disable_torque_budgeted(protective(), 0)
            .unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    );
    assert_eq!(driver.end_release().tx, 2);
    assert_eq!(driver.disable_dispatched_mask(), 3);
    let evidence = unknown(&driver, 2);
    assert_eq!(
        [
            evidence[0].last_torque_tx_seq,
            evidence[1].last_torque_tx_seq
        ],
        [4, 5]
    );
}

#[test]
fn robstride_backlog_wrong_identity_and_bad_timestamps() {
    let (mut driver, clock) = rig();
    let frame = |id, master, fault| {
        CanFrame::new_extended(
            robstride::build_feedback_extended_id(fault, id, master),
            &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap()
    };
    let now = clock.now();
    let bus = &mut driver.can_mut().inner;
    bus.provide_rx_frame_at(frame(1, 0xFC, 0x80), now);
    bus.provide_rx_frame_at(frame(9, 0xFD, 0x80), now);
    bus.provide_rx_frame_untimestamped(frame(1, 0xFD, 0x80));
    bus.provide_rx_frame_at(frame(1, 0xFD, 0x80), now + RELEASE);
    bus.provide_rx_frame_at(frame(2, 0xFD, 0x40), now);
    let mut states = Vec::with_capacity(2);
    begin(&mut driver, 1, now + RELEASE, 2, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, now + RELEASE, 9)
            .unwrap(),
        (2, true)
    );
    assert!(!driver.end_release().rx_drained);
    begin(&mut driver, 2, now + RELEASE, 9, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, now + RELEASE, 9)
            .unwrap(),
        (3, false)
    );
    assert!(driver.end_release().rx_drained);
    assert_eq!(driver.feedback_instants(), [None, Some(now)]);
    assert!(!driver.probe_hardware_disarmed_until(now + RELEASE));
    assert!(driver.can_mut().attempts.is_empty());
    unknown(&driver, 2);
}

#[test]
fn robstride_zero_offset_forwards_hold_and_usage() {
    let (mut driver, clock) = rig();
    driver.can_mut().verify_wire = [(1, 0.75), (2, -0.75)]
        .map(|(id, position)| {
            robstride::build_mit_frame(
                id,
                position,
                0.0,
                40.0,
                1.0,
                0.0,
                &robstride::RobStrideLimits::default(),
            )
        })
        .into();
    let mut offset = ZeroOffsetDriver::new(Box::new(driver), &[0.25, -0.25]);
    begin(&mut offset, 1, clock.now() + RELEASE, 0, 2);
    assert_eq!(
        offset
            .rt_ext_mut()
            .unwrap()
            .write_stop_hold(&[JointTarget::position(0.5), JointTarget::position(-0.5),])
            .unwrap(),
        StopOutput::Sent { mask: 3 }
    );
    assert_eq!(offset.rt_ext_mut().unwrap().end_release().tx, 2);
    unknown(&offset, 2);
}

#[test]
fn robstride_prioritizes_older_debt_when_a_mask_adds_an_axis() {
    let (mut driver, clock) = rig();
    let hold = [JointTarget::position(0.25), JointTarget::position(-0.25)];
    begin(&mut driver, 1, clock.now() + RELEASE, 0, 0);
    assert_eq!(
        driver.write_measured_hold_masked(2, &hold).unwrap().outcome,
        armd::driver::TxBatchOutcome::Deferred { pending: 1 },
    );
    driver.end_release();
    clock.advance(RELEASE);
    begin(&mut driver, 2, clock.now() + RELEASE, 0, 1);
    assert_eq!(
        driver.write_stop_hold(&hold).unwrap(),
        StopOutput::Deferred { unsent_mask: 1 }
    );
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(driver.can_mut().attempts[0].id as u8, 2);
}
