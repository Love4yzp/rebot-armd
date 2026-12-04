mod half_duplex;
#[cfg(target_os = "linux")]
mod pty;

use super::*;
use crate::rt_contract_conformance::{zero_tx_allowance, Rig};
use armd::driver::rt_contract::{ExemptTxClass, RtDriverExt, StopOutput};
use armd::driver::{
    ArmDriverError, FashionStarArmDriver, JointTarget, TorqueOutcome, TorqueProgress,
    TxBatchOutcome,
};
use armd::protocol::fashionstar::{self as wire, FASHIONSTAR_RESPONSE_HEADER};
use armd::transport::{DriverClock, MockClock, Transport, TransportError};
use std::collections::VecDeque;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};

struct Line {
    clock: MockClock,
    reads: VecDeque<Vec<u8>>,
    attempts: Vec<Vec<u8>>,
    delivered: Vec<Vec<u8>>,
    partial: Vec<u8>,
    block: bool,
    short: bool,
    recovery_ready: bool,
    recoveries: usize,
    read_calls: usize,
    abort_on_write: Option<Arc<AtomicBool>>,
    status_reply: Option<u8>,
}

impl Transport for Line {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(Arc::new(self.clock.clone()))
    }
    fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
        panic!("legacy read")
    }
    fn write(&mut self, _: &[u8]) -> Result<usize, TransportError> {
        panic!("legacy write")
    }
    fn flush(&mut self) -> Result<(), TransportError> {
        panic!("flush")
    }
    fn clear_input_buffer(&mut self) {
        panic!("legacy clear")
    }
}

impl Line {
    fn read_once(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
        self.read_calls += 1;
        let Some(mut chunk) = self.reads.pop_front() else {
            return Err(TransportError::WouldBlock);
        };
        let n = out.len().min(chunk.len());
        out[..n].copy_from_slice(&chunk[..n]);
        if n < chunk.len() {
            self.reads.push_front(chunk.split_off(n));
        }
        Ok(n)
    }

    fn submit(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
        assert!(
            self.partial.is_empty(),
            "submission before destructive recovery"
        );
        self.attempts.push(packet.to_vec());
        if let Some(flag) = self.abort_on_write.take() {
            flag.store(true, Ordering::SeqCst);
        }
        if self.block {
            return Err(TransportError::WouldBlock);
        }
        if self.short {
            self.short = false;
            self.partial.extend_from_slice(&packet[..3]);
            return Ok(3);
        }
        assert_eq!(&packet[..2], &wire::FASHIONSTAR_REQUEST_HEADER);
        self.delivered.push(packet.to_vec());
        if packet[2] == wire::CMD_QUERY_STATUS {
            if let Some(status) = self.status_reply {
                self.reads.push_back(wire::build_packet_with_header(
                    FASHIONSTAR_RESPONSE_HEADER,
                    packet[4],
                    wire::CMD_QUERY_STATUS,
                    &[0, 0, 20, 0, 0, status],
                ));
            }
        }
        Ok(packet.len())
    }

    fn recover(&mut self) -> Result<bool, TransportError> {
        self.recoveries += 1;
        if !self.recovery_ready {
            return Ok(false);
        }
        self.partial.clear();
        self.reads.clear();
        Ok(true)
    }
}

type Driver = FashionStarArmDriver<Line>;

fn rig() -> (Driver, MockClock) {
    let clock = MockClock::new();
    let driver = FashionStarArmDriver::new(
        Line {
            clock: clock.clone(),
            reads: VecDeque::new(),
            attempts: Vec::new(),
            delivered: Vec::new(),
            partial: Vec::new(),
            block: false,
            short: false,
            recovery_ready: false,
            recoveries: 0,
            read_calls: 0,
            abort_on_write: None,
            status_reply: None,
        },
        vec![1, 2],
    )
    .with_bounded_serial_io(Line::read_once, Line::submit, Line::recover);
    (driver, clock)
}

struct SerialRig(Driver, MockClock);
impl Rig for SerialRig {
    fn adapter(&mut self) -> &mut dyn RtDriverExt {
        self.0.rt_ext_mut().unwrap()
    }
    fn now(&self) -> Instant {
        self.1.now()
    }
    fn attempted(&self) -> usize {
        self.0.transport().attempts.len()
    }
}

#[test]
fn fashionstar_short_write_fences_whole_hold_and_cutoff() {
    let (driver, clock) = rig();
    let mut fixture = SerialRig(driver, clock);
    let hold = [JointTarget::position(0.0), JointTarget::position(0.25)];
    zero_tx_allowance(&mut fixture, &hold);
    let SerialRig(mut driver, clock) = fixture;
    let cutoff = clock.now() + RELEASE;
    driver.transport_mut().short = true;
    begin(&mut driver, 2, cutoff, 0, 2);
    assert_eq!(
        driver.write_stop_hold(&hold).unwrap(),
        StopOutput::Deferred { unsent_mask: 3 }
    );
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(driver.transport().partial, [0x12, 0x4c, 0x08]);
    begin(&mut driver, 3, cutoff, 0, 2);
    for _ in 0..2 {
        assert_eq!(
            driver.write_stop_hold(&hold).unwrap(),
            StopOutput::Deferred { unsent_mask: 3 }
        );
    }
    assert_eq!(driver.transport().recoveries, 1);
    assert_eq!(driver.end_release().tx, 0);
    driver.transport_mut().recovery_ready = true;
    begin(&mut driver, 4, clock.now(), 0, 2);
    assert_eq!(
        driver.write_stop_hold(&hold).unwrap(),
        StopOutput::Deferred { unsent_mask: 3 }
    );
    assert_eq!(driver.transport().recoveries, 1);
    assert_eq!(driver.end_release().tx, 0);
    let new_hold = [JointTarget::position(-0.5), JointTarget::position(0.5)];
    begin(&mut driver, 5, cutoff, 0, 1);
    driver.set_tx_release_deadline(Some(clock.now()));
    assert_eq!(
        driver.write_stop_hold(&new_hold).unwrap(),
        StopOutput::Deferred { unsent_mask: 2 }
    );
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(driver.transport().recoveries, 2);
    assert_eq!(
        driver.transport().delivered,
        [wire::build_set_angle(
            1,
            wire::rad_to_tenth_deg(-0.5),
            20,
            1000
        ),]
    );
    begin(&mut driver, 6, cutoff, 0, 2);
    assert_eq!(
        driver.write_joint_targets_bounded(&hold).unwrap(),
        TxBatchOutcome::Deferred { pending: 2 }
    );
    assert_eq!(
        driver.write_stop_hold(&new_hold).unwrap(),
        StopOutput::Sent { mask: 3 }
    );
    assert_eq!(driver.end_release().tx, 2);
    assert_eq!(driver.transport().attempts.len(), 4);
}

#[test]
fn fashionstar_fragmentation_echo_and_stale_status_do_not_confirm() {
    let (mut driver, clock) = rig();
    let cutoff = clock.now() + RELEASE;
    let mut states = Vec::with_capacity(2);
    begin(&mut driver, 1, cutoff, 1, 1);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 1)
            .unwrap(),
        (0, false)
    );
    driver.service_post_output().unwrap();
    let used = driver.end_release();
    assert_eq!((used.tx, used.rx), (1, 0));

    let reply = wire::build_packet_with_header(
        FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &[100, 0],
    );
    driver
        .transport_mut()
        .reads
        .extend([wire::build_query_angle(1), reply[..3].to_vec()]);
    begin(&mut driver, 2, cutoff, 3, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 3)
            .unwrap(),
        (1, false)
    );
    assert_eq!(states[0].position, 0.0);
    driver.end_release();

    driver.transport_mut().reads.push_back(reply[3..].to_vec());
    begin(&mut driver, 3, cutoff, 1, 0);
    assert_eq!(
        driver
            .read_joint_states_budgeted(&mut states, cutoff, 8)
            .unwrap(),
        (1, true)
    );
    assert_eq!(driver.end_release().rx, 1);
    assert_eq!(states[0].position, wire::tenth_deg_to_rad(100));

    for status in [0, 1, 0xff] {
        let reply = wire::build_packet_with_header(
            FASHIONSTAR_RESPONSE_HEADER,
            1,
            wire::CMD_QUERY_STATUS,
            &[0, 0, 20, 0, 0, status],
        );
        let line = driver.transport_mut();
        line.reads.push_back(reply);
        line.status_reply = Some(status);
        line.recovery_ready = true;
        assert!(!driver.probe_hardware_disarmed_until(cutoff));
        unknown(&driver, 2);
    }
    assert_eq!(
        &driver.transport().delivered[1..],
        [
            wire::build_query_status(1),
            wire::build_query_status(2),
            wire::build_query_status(1),
        ]
    );
}

#[test]
fn fashionstar_protective_exemption_and_mid_batch_abort() {
    let (mut driver, clock) = rig();
    let flag = Arc::new(AtomicBool::new(false));
    driver.set_abort_flag(flag.clone());
    driver.transport_mut().abort_on_write = Some(flag);
    begin(&mut driver, 1, clock.now() + RELEASE, 0, 9);
    assert!(matches!(
        driver.begin_torque_budgeted(true, 0),
        Err(ArmDriverError::EstopInhibited)
    ));
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(
        driver.transport().delivered,
        [wire::build_set_torque(1, true)]
    );
    let bound = driver.rt_io_bounds().exempt_tx[ExemptTxClass::ProtectiveDisable as usize];
    assert_eq!((bound.max_attempts, bound.may_cross_cutoff), (2, true));
    begin(&mut driver, 2, clock.now(), 0, 0);
    driver.transport_mut().block = true;
    for _ in 0..3 {
        assert!(driver
            .begin_disable_torque_budgeted(protective(), 0)
            .is_err());
    }
    assert_eq!(driver.end_release().tx, 2);
    driver.transport_mut().block = false;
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
