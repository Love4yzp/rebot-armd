use super::*;
use std::collections::VecDeque;

use armd::driver::rt_contract::{AxisProbe, RtDriverExt};
use armd::driver::{ArmDriver, FashionStarArmDriver, JointTarget, TxBatchOutcome};
use armd::protocol::fashionstar as wire;
use armd::transport::serial::{
    HalfDuplexOps, HalfDuplexProfile, HalfDuplexRecoveryState, HalfDuplexState,
    HALF_DUPLEX_QUALIFICATION,
};
use armd::transport::{DriverClock, MockClock, Transport, TransportError};

struct FakeOps {
    clock: MockClock,
    baud_rate: u32,
    base_tx_fifo: Duration,
    outq: usize,
    rx_chunks: VecDeque<Vec<u8>>,
    tx_log: Vec<Vec<u8>>,
    next_write: Option<Result<usize, TransportError>>,
    read_error: Option<i32>,
    outq_error: Option<i32>,
    flush_input_calls: usize,
    flush_both_calls: usize,
    flush_error: Option<i32>,
}

impl FakeOps {
    fn new(clock: MockClock) -> Self {
        Self {
            clock,
            baud_rate: 115_200,
            base_tx_fifo: Duration::from_micros(100),
            outq: 0,
            rx_chunks: VecDeque::new(),
            tx_log: Vec::new(),
            next_write: None,
            read_error: None,
            outq_error: None,
            flush_input_calls: 0,
            flush_both_calls: 0,
            flush_error: None,
        }
    }

    fn rx_pending_bytes(&self) -> usize {
        self.rx_chunks.iter().map(Vec::len).sum()
    }
}

impl HalfDuplexOps for FakeOps {
    fn now(&self) -> Instant {
        self.clock.now()
    }

    fn baud_rate(&self) -> u32 {
        self.baud_rate
    }

    fn base_tx_fifo_allowance(&self) -> Duration {
        self.base_tx_fifo
    }

    fn tx_outq_bytes(&self) -> Result<usize, TransportError> {
        if let Some(code) = self.outq_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        Ok(self.outq)
    }

    fn rx_inq_bytes(&self) -> Result<usize, TransportError> {
        if let Some(code) = self.read_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        Ok(self.rx_pending_bytes())
    }

    fn read_nonblocking(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        if let Some(code) = self.read_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        let Some(mut chunk) = self.rx_chunks.pop_front() else {
            return Ok(0);
        };
        let n = buf.len().min(chunk.len());
        buf[..n].copy_from_slice(&chunk[..n]);
        if n < chunk.len() {
            self.rx_chunks.push_front(chunk.split_off(n));
        }
        Ok(n)
    }

    fn write_nonblocking(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        if let Some(res) = self.next_write.take() {
            if let Ok(n) = res {
                let take = n.min(buf.len());
                if take > 0 {
                    self.tx_log.push(buf[..take].to_vec());
                }
            }
            return res;
        }
        self.tx_log.push(buf.to_vec());
        Ok(buf.len())
    }

    fn flush_input(&mut self) -> Result<(), TransportError> {
        self.flush_input_calls += 1;
        if let Some(code) = self.flush_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        self.rx_chunks.clear();
        Ok(())
    }

    fn flush_both(&mut self) -> Result<(), TransportError> {
        self.flush_both_calls += 1;
        if let Some(code) = self.flush_error {
            return Err(TransportError::Io(std::io::Error::from_raw_os_error(code)));
        }
        self.rx_chunks.clear();
        Ok(())
    }
}

fn test_profile() -> HalfDuplexProfile {
    HalfDuplexProfile {
        tx_fifo_allowance: Some(Duration::from_micros(200)),
        rx_fifo_drain_allowance: Duration::from_millis(2),
        reply_wire_window: Duration::from_millis(5),
        device_parser_reset_quiet: Duration::from_millis(10),
        rx_to_tx_turnaround: Duration::from_micros(500),
        local_echo: false,
        expect_reply_on_set_commands: false,
    }
}

#[test]
fn profile_defaults_carry_doc_based_unqualified_notice() {
    let profile = HalfDuplexProfile::fashionstar_unqualified();
    assert_eq!(HALF_DUPLEX_QUALIFICATION, "doc_based_unqualified");
    assert_eq!(profile.qualification(), "doc_based_unqualified");
    assert_eq!(profile, HalfDuplexProfile::default());
    let decoded: HalfDuplexProfile = serde_json::from_str("{}").unwrap();
    assert_eq!(decoded, profile);
}

#[test]
fn empty_rx_queue_alone_does_not_admit_tx_before_reply_window_closes() {
    let clock = MockClock::new();
    let mut ops = FakeOps::new(clock.clone());
    let mut hd = HalfDuplexState::new(test_profile());

    let query = wire::build_query_angle(1);
    assert_eq!(hd.write(&mut ops, &query).unwrap(), query.len());

    // Host RX queue is empty, yet the previous query's reply window has not elapsed.
    let mut rx = [0u8; 16];
    assert_eq!(hd.read(&mut ops, &mut rx).unwrap(), 0);
    let next = wire::build_query_angle(2);
    assert!(matches!(
        hd.write(&mut ops, &next),
        Err(TransportError::WouldBlock)
    ));
    assert_eq!(ops.tx_log.len(), 1);

    // Advance past TX wire time + adapter FIFO, but still inside reply_wire_window (5 ms).
    clock.advance(Duration::from_millis(2));
    assert_eq!(hd.read(&mut ops, &mut rx).unwrap(), 0);
    assert!(matches!(
        hd.write(&mut ops, &next),
        Err(TransportError::WouldBlock)
    ));
    assert_eq!(ops.tx_log.len(), 1);

    // Once reply_wire_window closes (wire ~0.52ms + 0.2ms FIFO + 5ms reply = ~5.72ms), TX opens.
    clock.advance(Duration::from_millis(4));
    assert_eq!(hd.write(&mut ops, &next).unwrap(), next.len());
    assert_eq!(ops.tx_log.len(), 2);
}

#[test]
fn complete_matching_reply_unlocks_tx_after_turnaround_while_echo_and_partial_do_not() {
    let clock = MockClock::new();
    let mut ops = FakeOps::new(clock.clone());
    let mut hd = HalfDuplexState::new(test_profile());

    let query = wire::build_query_angle(1);
    assert_eq!(hd.write(&mut ops, &query).unwrap(), query.len());
    clock.advance(Duration::from_millis(1)); // past wire + FIFO, inside 5 ms reply window

    let reply = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &150_i16.to_le_bytes(),
    );
    let wrong_id = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        2,
        wire::CMD_QUERY_SERVO_ANGLE,
        &150_i16.to_le_bytes(),
    );
    let mut corrupt = reply.clone();
    *corrupt.last_mut().unwrap() ^= 0xFF;

    // Echo, wrong-ID reply, corrupt checksum, and partial reply must NOT unlock TX early.
    ops.rx_chunks.push_back(query.clone());
    ops.rx_chunks.push_back(wrong_id);
    ops.rx_chunks.push_back(corrupt);
    ops.rx_chunks.push_back(reply[..4].to_vec());

    let mut rx = [0u8; 32];
    for _ in 0..4 {
        assert!(hd.read(&mut ops, &mut rx).unwrap() > 0);
    }
    clock.advance(Duration::from_millis(1)); // past rx_to_tx_turnaround, still inside reply_wire_window
    let next = wire::build_query_angle(2);
    assert!(matches!(
        hd.write(&mut ops, &next),
        Err(TransportError::WouldBlock)
    ));

    // Completing the expected ID-1 response clears reply_busy_until, leaving only rx_to_tx_turnaround.
    ops.rx_chunks.push_back(reply[4..].to_vec());
    assert_eq!(hd.read(&mut ops, &mut rx).unwrap(), reply.len() - 4);
    assert!(matches!(
        hd.write(&mut ops, &next),
        Err(TransportError::WouldBlock)
    ));
    clock.advance(Duration::from_micros(500));
    assert_eq!(hd.write(&mut ops, &next).unwrap(), next.len());
}

#[test]
fn short_write_fails_closed_until_destructive_recovery_clears_fifo_and_device_parser() {
    let clock = MockClock::new();
    let mut ops = FakeOps::new(clock.clone());
    let mut hd = HalfDuplexState::new(test_profile());

    let motion = wire::build_set_angle(1, 100, 20, 1000);
    ops.next_write = Some(Ok(3));
    assert_eq!(hd.write(&mut ops, &motion).unwrap(), 3);
    assert!(hd.is_tx_dirty());
    assert_eq!(hd.recovery_state(), HalfDuplexRecoveryState::DirtyPartialTx);
    assert_eq!(hd.diagnostics().tx_short_writes, 1);

    // Direct write without recovery fails closed with zero bytes emitted.
    let before = ops.tx_log.len();
    assert!(matches!(
        hd.write(&mut ops, &motion),
        Err(TransportError::Protocol(_))
    ));
    assert_eq!(ops.tx_log.len(), before);

    // First recover() runs destructive TCIOFLUSH, waits for adapter FIFO + parser reset + RX drain.
    ops.outq = 3;
    assert!(!hd.recover(&mut ops).unwrap());
    assert_eq!(ops.flush_both_calls, 1);
    assert_eq!(
        hd.recovery_state(),
        HalfDuplexRecoveryState::RecoveringDestructive
    );

    // Still non-zero kernel TX queue: cannot certify recovery.
    clock.advance(Duration::from_millis(20));
    assert!(!hd.recover(&mut ops).unwrap());
    assert_eq!(ops.flush_both_calls, 1);

    // Kernel TX drains; late stray RX bytes arrive during quiet window and extend recovery.
    ops.outq = 0;
    clock.advance(Duration::from_millis(5));
    ops.rx_chunks.push_back(vec![0x05, 0x1C, 0x0A]);
    assert!(!hd.recover(&mut ops).unwrap());
    assert_eq!(hd.diagnostics().recovery_rx_bytes_discarded, 3);
    assert!(hd.diagnostics().recovery_extensions >= 1);

    // 11 ms after stray RX is still inside device_parser_reset_quiet (10 ms) + rx_fifo_drain (2 ms).
    clock.advance(Duration::from_millis(11));
    assert!(!hd.recover(&mut ops).unwrap());

    // After the full 12 ms quiet window with empty queues, destructive recovery completes.
    clock.advance(Duration::from_millis(2));
    assert!(hd.recover(&mut ops).unwrap());
    assert!(!hd.is_tx_dirty());
    assert_eq!(hd.recovery_state(), HalfDuplexRecoveryState::Idle);
    assert_eq!(hd.diagnostics().recoveries_completed, 1);
    assert_eq!(hd.diagnostics().destructive_recoveries, 1);
    assert_eq!(ops.flush_input_calls, 1);

    // Line accepts valid TX again.
    assert_eq!(hd.write(&mut ops, &motion).unwrap(), motion.len());
}

#[test]
fn write_zero_and_hard_errors_fail_closed_and_disconnect_blocks_recovery() {
    let clock = MockClock::new();
    let mut ops = FakeOps::new(clock.clone());
    let mut hd = HalfDuplexState::new(test_profile());

    let pkt = wire::build_set_torque(1, false);
    ops.next_write = Some(Ok(0));
    assert!(matches!(
        hd.write(&mut ops, &pkt),
        Err(TransportError::Io(e)) if e.kind() == std::io::ErrorKind::WriteZero
    ));
    assert!(hd.is_tx_dirty());
    assert_eq!(hd.recovery_state(), HalfDuplexRecoveryState::DirtyPartialTx);

    // Simulated USB-serial disconnect during recovery: fails closed and stays dirty.
    ops.flush_error = Some(libc::EIO);
    assert!(matches!(
        hd.recover(&mut ops),
        Err(TransportError::Io(e)) if e.raw_os_error() == Some(libc::EIO)
    ));
    assert!(hd.is_tx_dirty());
    assert!(matches!(
        hd.write(&mut ops, &pkt),
        Err(TransportError::Protocol(_))
    ));

    // Even if flush succeeds later, read EIO during drain fails closed.
    ops.flush_error = None;
    ops.read_error = Some(libc::ENXIO);
    assert!(matches!(
        hd.recover(&mut ops),
        Err(TransportError::Io(e)) if e.raw_os_error() == Some(libc::ENXIO)
    ));
    assert!(hd.is_tx_dirty());
}

#[test]
fn clean_line_recovery_preserves_tx_framing_and_never_deadlocks_subsequent_output() {
    let clock = MockClock::new();
    let mut ops = FakeOps::new(clock.clone());
    let mut hd = HalfDuplexState::new(test_profile());

    let torque = wire::build_set_torque(1, true);
    assert_eq!(hd.write(&mut ops, &torque).unwrap(), torque.len());
    ops.outq = torque.len(); // Valid torque frame still draining out of kernel TX queue.

    // Clean-line recovery must NEVER call flush_both (TCOFLUSH), even while waiting or on error.
    assert!(!hd.recover(&mut ops).unwrap());
    assert_eq!(ops.flush_both_calls, 0);
    assert_eq!(
        hd.recovery_state(),
        HalfDuplexRecoveryState::RecoveringClean
    );

    ops.read_error = Some(libc::EIO);
    assert!(hd.recover(&mut ops).is_err());
    assert_eq!(ops.flush_both_calls, 0);
    assert!(!hd.is_tx_dirty());
    ops.read_error = None;

    // An abandoned clean fence must not deadlock subsequent clean writes (e.g. motion or
    // protective disable) once kernel TX + wire pacing finish.
    ops.outq = 0;
    clock.advance(Duration::from_millis(5));
    let disable = wire::build_set_torque(1, false);
    assert_eq!(hd.write(&mut ops, &disable).unwrap(), disable.len());
    assert_eq!(hd.recovery_state(), HalfDuplexRecoveryState::Idle);

    // Subsequent clean recovery after wire + RX FIFO allowance completes using TCIFLUSH only.
    clock.advance(Duration::from_millis(5));
    assert!(hd.recover(&mut ops).unwrap());
    assert_eq!(ops.flush_both_calls, 0);
    assert_eq!(ops.flush_input_calls, 1);
    assert_eq!(hd.diagnostics().clean_recoveries, 2);
}

struct HalfDuplexDriverTransport {
    ops: FakeOps,
    hd: HalfDuplexState,
}

impl Transport for HalfDuplexDriverTransport {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        Some(Arc::new(self.ops.clock.clone()))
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
        panic!("unexpected legacy clear")
    }
}

impl HalfDuplexDriverTransport {
    fn hd_read(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
        self.hd.read(&mut self.ops, out)
    }
    fn hd_write(&mut self, pkt: &[u8]) -> Result<usize, TransportError> {
        self.hd.write(&mut self.ops, pkt)
    }
    fn hd_recover(&mut self) -> Result<bool, TransportError> {
        self.hd.recover(&mut self.ops)
    }
}

#[test]
fn fashionstar_driver_with_half_duplex_handles_parser_recovery_stale_replies_and_power_reset() {
    let clock = MockClock::new();
    let transport = HalfDuplexDriverTransport {
        ops: FakeOps::new(clock.clone()),
        hd: HalfDuplexState::new(test_profile()),
    };
    let mut driver = FashionStarArmDriver::new(transport, vec![1, 2]).with_bounded_serial_io(
        HalfDuplexDriverTransport::hd_read,
        HalfDuplexDriverTransport::hd_write,
        HalfDuplexDriverTransport::hd_recover,
    );
    assert!(driver.rt_ext().unwrap().doc_based_unqualified());

    // 1) Inject a short write during motion -> driver defers and latches recovery.
    driver.transport_mut().ops.next_write = Some(Ok(3));
    let targets = [JointTarget::position(0.2), JointTarget::position(-0.2)];
    begin(&mut driver, 1, clock.now() + RELEASE, 8, 8);
    assert_eq!(
        driver.write_joint_targets_bounded(&targets).unwrap(),
        TxBatchOutcome::Deferred { pending: 2 }
    );
    driver.end_release();
    assert!(driver.transport().hd.is_tx_dirty());

    // 2) While parser reset quiet window is still open, stale pre-reset reply bytes arrive.
    // Recovery discards them and keeps TX fenced.
    let stale_reply = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &999_i16.to_le_bytes(),
    );
    driver.transport_mut().ops.rx_chunks.push_back(stale_reply);
    begin(&mut driver, 2, clock.now() + RELEASE, 8, 8);
    assert_eq!(
        driver.write_joint_targets_bounded(&targets).unwrap(),
        TxBatchOutcome::Deferred { pending: 2 }
    );
    driver.end_release();
    assert!(driver.transport().hd.is_tx_dirty());

    // 3) Advance past destructive recovery window (device parser reset + RX FIFO drain).
    clock.advance(Duration::from_millis(15));
    begin(&mut driver, 3, clock.now() + RELEASE, 8, 8);
    // Axis 1 transmits; axis 2 defers because axis 1 is still on the wire (~1.24 ms).
    assert_eq!(
        driver.write_joint_targets_bounded(&targets).unwrap(),
        TxBatchOutcome::Deferred { pending: 1 }
    );
    driver.end_release();
    assert!(!driver.transport().hd.is_tx_dirty());

    // 4) Advance past axis 1 wire time; axis 2 transmits cleanly.
    clock.advance(Duration::from_millis(3));
    begin(&mut driver, 4, clock.now() + RELEASE, 8, 8);
    assert_eq!(
        driver.write_joint_targets_bounded(&targets).unwrap(),
        TxBatchOutcome::Complete
    );
    driver.end_release();

    // 5) Simulated power reset: servos go silent during first startup_probe, then answer cleanly.
    clock.advance(Duration::from_millis(20));
    let mut probes = [AxisProbe::Silent; 2];
    let silent = driver
        .rt_ext_mut()
        .unwrap()
        .startup_probe(clock.now() + Duration::from_millis(40), &mut probes);
    assert!(silent.complete);
    assert!(probes.iter().all(|p| matches!(p, AxisProbe::Silent)));

    // After power returns, servo 1 replies to an angle query with fresh reading (not stale 999).
    clock.advance(Duration::from_millis(20));
    let mut states = Vec::with_capacity(2);
    begin(&mut driver, 5, clock.now() + RELEASE, 8, 8);
    driver
        .read_joint_states_budgeted(&mut states, clock.now() + RELEASE, 8)
        .unwrap();
    driver.service_post_output().unwrap();
    driver.end_release();

    let fresh_reply = wire::build_packet_with_header(
        wire::FASHIONSTAR_RESPONSE_HEADER,
        1,
        wire::CMD_QUERY_SERVO_ANGLE,
        &250_i16.to_le_bytes(),
    );
    driver
        .transport_mut()
        .ops
        .rx_chunks
        .push_back(vec![0xAA, 0x55]); // power-on bus noise before frame
    driver.transport_mut().ops.rx_chunks.push_back(fresh_reply);
    clock.advance(Duration::from_millis(2));
    begin(&mut driver, 6, clock.now() + RELEASE, 8, 8);
    driver
        .read_joint_states_budgeted(&mut states, clock.now() + RELEASE, 8)
        .unwrap();
    driver.end_release();
    assert!((states[0].position - wire::tenth_deg_to_rad(250)).abs() < 1e-5);
}
