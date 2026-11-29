//! RT adapter qualification: `doc_based_unqualified`.

use super::*;
use crate::driver::rt_contract::*;
use crate::rt_core::mailbox::MAX_DOF;

// Reserve an entire supported motion/hold batch after angle traffic.
const MAX_TX: u16 = MAX_DOF as u16 + MAX_ANGLE_QUERIES;
const MAX_RX: u16 = 16;
// At 50 Hz, three queries per release revisit six axes every 40 ms.
const MAX_ANGLE_QUERIES: u16 = MAX_DOF.div_ceil(2) as u16;
const MAX_READ_CALLS: u16 = 4;
// Software cutoff for congestion reporting. Hardware timing is unqualified.
const STALL_LIMIT: Duration = Duration::from_millis(100);

#[derive(Clone, Copy)]
enum Output {
    Motion((u64, u64)),
    Hold((u64, u64)),
    Disable {
        kind: DisableKind,
        stamp: (u64, u64),
        park: bool,
    },
    Read,
}

pub(super) struct ReleaseState {
    io: Option<ReleaseIo>,
    release_stop_stamp: (u64, u64),
    used: ReleaseIoUsed,
    protective_attempts: u16,
    next_motion_axis: usize,
    debt: Vec<Option<Instant>>,
    hold_cycle_mask: u64,
    hold_pose_needed: u64,
    // A protective disable owns its targets even if the first submission is congested.
    protective_mask: u64,
    enable: Option<((u64, u64), usize)>,
    requested_disable: Option<DisableRequest>,
    angle_queries: u16,
    torque_tx_seq: u64,
    evidence: Vec<TorqueEvidence>,
    partial_write: bool,
    recovery_attempted: bool,
    read_calls: u16,
    read_bytes: usize,
    parse_steps: u16,
    input: [u8; 261],
    input_len: usize,
    angle_pending: [Option<Instant>; MAX_DOF],
    angle_issued: u64,
    startup_cursor: usize,
}

#[derive(Clone, Copy)]
struct DisableRequest {
    started_at: Instant,
    park: Option<Option<u64>>,
    stamp: (u64, u64),
    dispatched: u64,
}

impl ReleaseState {
    pub(super) fn new(dof: usize) -> Self {
        Self {
            io: None,
            release_stop_stamp: (0, 0),
            used: ReleaseIoUsed {
                rx: 0,
                tx: 0,
                rx_drained: false,
            },
            protective_attempts: 0,
            next_motion_axis: 0,
            debt: vec![None; dof],
            hold_cycle_mask: 0,
            hold_pose_needed: 0,
            protective_mask: 0,
            enable: None,
            requested_disable: None,
            angle_queries: 0,
            torque_tx_seq: 0,
            evidence: vec![TorqueEvidence::UNKNOWN; dof],
            partial_write: false,
            recovery_attempted: false,
            read_calls: 0,
            read_bytes: 0,
            parse_steps: 0,
            input: [0; 261],
            input_len: 0,
            angle_pending: [None; MAX_DOF],
            angle_issued: 0,
            startup_cursor: 0,
        }
    }
}

impl<T: Transport> FashionStarArmDriver<T> {
    pub(super) fn rt_available(&self) -> bool {
        (1..=MAX_DOF).contains(&self.servo_ids.len())
            && self.bounded_io.is_some()
            && self
                .servo_ids
                .iter()
                .enumerate()
                .all(|(axis, id)| !self.servo_ids[..axis].contains(id))
    }

    // The fixed 0x1E response has an uninterpreted status byte. No verified
    // selector or reply-lifetime fence exists, so even two identical replies
    // cannot establish torque state. Probe with read-only requests only.
    pub(super) fn rt_probe_disarmed(&mut self, deadline: Instant) -> bool {
        if self.rt_active() || !self.rt_available() || self.now() >= deadline {
            return false;
        }
        let previous_release = (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        );
        self.begin_release(ReleaseIo {
            release_seq: self.control_release_id.wrapping_add(1),
            tx_cutoff: deadline,
            rx_remaining: MAX_RX,
            tx_remaining: 1,
        });
        let axis = self.rt.startup_cursor;
        let request = Request::new(self.servo_ids[axis], fashionstar::CMD_QUERY_STATUS, &[]);
        // An empty host queue is only an I/O observation. It is not a
        // wire attribution fence. Discard replies regardless of their status.
        if let Ok((_, false)) = self.rt_intake(deadline, MAX_RX, false) {
            if self
                .rt_submit(request.as_slice(), axis, Output::Read)
                .is_ok_and(|sent| sent)
            {
                self.rt.startup_cursor = (axis + 1) % self.servo_ids.len();
                let _ = self.rt_intake(deadline, MAX_RX, false);
            }
        }
        self.end_release();
        (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        ) = previous_release;
        false
    }

    /// Query every configured servo using the startup TX/RX budget and deadline.
    /// Status replies have no qualified torque-state interpretation.
    pub fn rt_probe_startup(&mut self, deadline: Instant) -> TorqueOutcome {
        if self.rt_active() || !self.rt_available() || self.now() >= deadline {
            return TorqueOutcome::Unconfirmed;
        }
        let previous_release = (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        );
        self.begin_release(ReleaseIo {
            release_seq: self.control_release_id.wrapping_add(1),
            tx_cutoff: deadline,
            rx_remaining: MAX_RX,
            tx_remaining: MAX_TX,
        });
        self.rt.angle_pending.fill(None);
        if let Ok((_, false)) = self.rt_intake(deadline, MAX_RX, false) {
            for axis in 0..self.servo_ids.len() {
                let request =
                    Request::new(self.servo_ids[axis], fashionstar::CMD_QUERY_STATUS, &[]);
                let _ = self.rt_submit(request.as_slice(), axis, Output::Read);
            }
            let _ = self.rt_intake(deadline, MAX_RX, false);
        }
        self.end_release();
        (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        ) = previous_release;
        TorqueOutcome::Unconfirmed
    }

    pub(super) fn rt_abort_enable(&mut self) {
        self.rt.enable = None;
    }

    pub(super) fn rt_enable_pending(&self) -> bool {
        self.rt.enable.is_some()
    }

    pub(super) fn rt_active(&self) -> bool {
        self.rt.io.is_some()
    }

    fn axis_mask(&self) -> u64 {
        (1_u64 << self.servo_ids.len()) - 1
    }

    fn hold_debt(&self) -> u64 {
        self.rt
            .debt
            .iter()
            .enumerate()
            .fold(0, |mask, (axis, since)| {
                mask | (u64::from(since.is_some()) << axis)
            })
    }

    fn rt_authorize(&self, output: Output) -> Result<(), ArmDriverError> {
        match output {
            Output::Motion(stamp) => self.strict_stop_check(Some(stamp)),
            Output::Hold(stamp) => crate::driver::common::stop::check_stop(
                || self.estop_gate.as_ref().is_some_and(|g| g.pending()),
                Some(stamp),
                || self.current_stop_stamp(),
            ),
            Output::Disable { kind, stamp, park } => {
                if park {
                    self.strict_stop_check(Some(stamp))?;
                }

                if let DisableKind::DisableRequested { started_at } = kind {
                    self.check_disable_requested(started_at)?;
                    crate::driver::common::stop::check_stop(
                        || self.estop_gate.as_ref().is_some_and(|g| g.pending()),
                        Some(stamp),
                        || self.current_stop_stamp(),
                    )?;
                    if self.tx_release_deadline.is_some_and(|dl| self.now() >= dl) {
                        return Err(TransportError::Timeout.into());
                    }
                }
                Ok(())
            }
            Output::Read => crate::driver::common::stop::check_stop(
                || self.estop_gate.as_ref().is_some_and(|g| g.pending()),
                None::<()>,
                || (),
            ),
        }
    }

    fn rt_submit(
        &mut self,
        frame: &[u8],
        axis: usize,
        output: Output,
    ) -> Result<bool, ArmDriverError> {
        self.rt_authorize(output)?;
        let Some(io) = self.rt.io else {
            return Err(ArmDriverError::ProtocolStatic("no active RT release"));
        };
        let protective = matches!(
            output,
            Output::Disable {
                kind: DisableKind::DisableProtective { .. },
                ..
            }
        );
        if protective {
            if self.rt.protective_attempts >= self.servo_ids.len() as u16 {
                return Ok(false);
            }
        } else if self.rt.used.tx - self.rt.protective_attempts >= io.tx_remaining
            || self.now() >= io.tx_cutoff
        {
            return Ok(false);
        }
        if !self.rt_serial_ready()? {
            return Ok(false);
        }
        // Recheck after allowance and any backend recovery work.
        self.rt_authorize(output)?;
        if !protective && self.now() >= io.tx_cutoff {
            return Ok(false);
        }
        if !matches!(output, Output::Read) {
            self.rt.torque_tx_seq = self.rt.torque_tx_seq.saturating_add(1);
            self.rt.evidence[axis] = TorqueEvidence {
                last_torque_tx_seq: self.rt.torque_tx_seq,
                ..TorqueEvidence::UNKNOWN
            };
        }
        self.rt.used.tx += 1;
        self.rt.protective_attempts += u16::from(protective);
        match self.rt_write_packet(frame) {
            Ok(()) => Ok(true),
            Err(TransportError::WouldBlock | TransportError::NoBufferSpace) => Ok(false),
            Err(err) => Err(err.into()),
        }
    }

    pub(super) fn rt_motion(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<TxBatchOutcome, ArmDriverError> {
        self.rt_check_targets(targets)?;
        let stamp = self.rt.release_stop_stamp;
        self.strict_stop_check(Some(stamp))?;
        if self.hold_debt() != 0 || self.rt.protective_mask != 0 || self.rt.enable.is_some() {
            return Ok(TxBatchOutcome::Deferred {
                pending: targets.len(),
            });
        }
        // Callers supply current targets on each pass. Carry only the position
        // in the batch across releases, so a retry uses the latest target.
        for (axis, target) in targets.iter().enumerate().skip(self.rt.next_motion_axis) {
            if self.disable_dispatched_mask & (1 << axis) != 0 {
                return Err(ArmDriverError::ProtocolStatic(
                    "motion targets a disabled axis",
                ));
            }
            let frame = self.rt_target(axis, target, false);
            let submitted = self.rt_submit(frame.as_slice(), axis, Output::Motion(stamp))?;
            if !submitted {
                return Ok(TxBatchOutcome::Deferred {
                    pending: targets.len() - axis,
                });
            }
            self.rt.next_motion_axis = axis + 1;
            self.rt_record_motion(axis);
        }
        self.rt.next_motion_axis = 0;
        Ok(TxBatchOutcome::Complete)
    }

    fn rt_check_targets(&self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        if targets.len() != self.servo_ids.len() {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.servo_ids.len(),
                actual: targets.len(),
            });
        }
        Ok(())
    }

    pub(super) fn rt_hold_pass(
        &mut self,
        mask: u64,
        targets: &[JointTarget],
    ) -> Result<(StopOutput, HoldPassReport), ArmDriverError> {
        self.rt_check_targets(targets)?;
        self.rt.enable = None;
        let mut report = HoldPassReport::empty(targets.len());
        let stamp = self.current_stop_stamp();
        self.rt_authorize(Output::Hold(stamp))?;
        self.rt.next_motion_axis = 0;
        let mask =
            mask & self.axis_mask() & !(self.disable_dispatched_mask | self.rt.protective_mask);
        let now = self.now();
        self.rt.hold_pose_needed = 0;
        for (axis, target) in targets.iter().enumerate() {
            let bit = 1 << axis;
            if self.disable_dispatched_mask & bit != 0 {
                continue;
            }
            let fresh = self.fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE);
            if fresh.is_none() && (mask & bit == 0 || !target.position.is_finite()) {
                report.joint_status[axis] = JointHoldStatus::UnheldNoFreshFeedback;
            }
            if mask & bit != 0 && !target.position.is_finite() {
                self.rt.hold_pose_needed |= bit;
            }
        }
        let debt = self.hold_debt() & mask;
        let newly_requested = mask & !self.rt.hold_cycle_mask;
        self.rt.hold_cycle_mask = mask;
        for (axis, since) in self.rt.debt.iter_mut().enumerate() {
            let bit = 1 << axis;
            if mask & bit == 0 {
                *since = None;
            } else if debt == 0 || newly_requested & bit != 0 {
                *since = Some(now);
            }
        }
        let mut sent = 0;
        let mut eligible = mask;
        while let Some((axis, since)) = self
            .rt
            .debt
            .iter()
            .enumerate()
            .filter(|(axis, _)| eligible & (1 << axis) != 0)
            .filter_map(|(axis, since)| since.map(|since| (axis, since)))
            .min_by_key(|&(axis, since)| (since, axis))
        {
            if self.since(since) >= STALL_LIMIT {
                report.outcome = TxBatchOutcome::Expired {
                    dropped: 1,
                    pending: self.hold_debt().count_ones() as usize - 1,
                };
                return Ok((StopOutput::Stalled { axis: axis as u8 }, report));
            }
            let fresh = self.fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE);
            let mut target = targets[axis].clone();
            if !target.position.is_finite() {
                let Some(position) = fresh else {
                    report.joint_status[axis] = JointHoldStatus::UnheldNoFreshFeedback;
                    eligible &= !(1 << axis);
                    continue;
                };
                target.position = position;
            }
            let frame = self.rt_target(axis, &target, true);
            if !self.rt_submit(frame.as_slice(), axis, Output::Hold(stamp))? {
                break;
            }
            self.rt.debt[axis] = None;
            self.rt_record_motion(axis);
            sent |= 1 << axis;
            report.sent_any = true;
            report.joint_status[axis] = if fresh.is_some() {
                JointHoldStatus::Held
            } else {
                JointHoldStatus::HeldStaleTarget
            };
        }
        let unsent_mask = self.hold_debt();
        if unsent_mask == 0 {
            Ok((StopOutput::Sent { mask: sent }, report))
        } else {
            report.outcome = TxBatchOutcome::Deferred {
                pending: unsent_mask.count_ones() as usize,
            };
            Ok((StopOutput::Deferred { unsent_mask }, report))
        }
    }

    pub(super) fn rt_begin_torque(
        &mut self,
        enabled: bool,
        rx: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if !enabled {
            return self.rt_disable(
                DisableKind::DisableRequested {
                    started_at: self.now(),
                },
                rx,
                None,
            );
        }
        let stamp = self.rt.release_stop_stamp;
        self.strict_stop_check(Some(stamp))?;
        self.rt.requested_disable = None;
        self.rt.enable = None;
        if self.hold_debt() != 0 || self.rt.protective_mask != 0 {
            return Err(TransportError::WouldBlock.into());
        }
        self.rt.next_motion_axis = 0;
        self.rt.enable = Some((stamp, 0));
        self.rt_service_enable(self.rt.io.expect("active release").tx_cutoff)
    }

    fn rt_service_enable(&mut self, deadline: Instant) -> Result<TorqueProgress, ArmDriverError> {
        let Some((stamp, first)) = self.rt.enable.take() else {
            return Err(ArmDriverError::ProtocolStatic(
                "no torque transition pending",
            ));
        };
        for axis in first..self.servo_ids.len() {
            let frame = self.rt_torque_frame(axis, true);
            self.strict_stop_check(Some(stamp))?;
            if self.now() >= deadline
                || !self.rt_submit(frame.as_slice(), axis, Output::Motion(stamp))?
            {
                self.rt.enable = Some((stamp, axis));
                return Ok(TorqueProgress::Pending { wake: self.now() });
            }
            self.disable_dispatched_mask &= !(1 << axis);
            self.rt_record_motion(axis);
        }
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    }

    pub(super) fn rt_disable(
        &mut self,
        kind: DisableKind,
        rx: u16,
        park: Option<Option<u64>>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.rt.enable = None;
        let (estop, current) = self.current_stop_stamp();
        let stamp = (estop, park.flatten().unwrap_or(current));
        let DisableKind::DisableRequested { started_at } = kind else {
            return self.rt_protective_disable(Output::Disable {
                kind,
                stamp,
                park: park.is_some(),
            });
        };
        let mut request = self
            .rt
            .requested_disable
            .filter(|request| request.started_at == started_at && request.park == park)
            .unwrap_or(DisableRequest {
                started_at,
                stamp,
                park,
                dispatched: 0,
            });
        self.rt.requested_disable = Some(request);
        if rx > 0 {
            self.rt_intake(self.rt.io.expect("active release").tx_cutoff, rx, false)?;
        }
        let output = Output::Disable {
            kind,
            stamp: request.stamp,
            park: park.is_some(),
        };
        self.rt_authorize(output)?;
        self.rt.next_motion_axis = 0;
        for axis in 0..self.servo_ids.len() {
            let bit = 1 << axis;
            if request.dispatched & bit != 0 {
                continue;
            }
            let frame = self.rt_torque_frame(axis, false);
            if !self.rt_submit(frame.as_slice(), axis, output)? {
                return Err(TransportError::WouldBlock.into());
            }
            request.dispatched |= bit;
            self.rt.requested_disable = Some(request);
            self.disable_dispatched_mask |= bit;
            self.rt.debt[axis] = None;
        }
        self.rt_authorize(output)?;
        self.rt.protective_mask = 0;
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    }

    fn rt_protective_disable(&mut self, output: Output) -> Result<TorqueProgress, ArmDriverError> {
        self.rt_authorize(output)?;
        self.rt.next_motion_axis = 0;
        self.rt.requested_disable = None;
        self.rt.debt.fill(None);
        self.rt.protective_mask = self.axis_mask();
        let mut failure = None;
        for axis in 0..self.servo_ids.len() {
            let frame = self.rt_torque_frame(axis, false);
            match self.rt_submit(frame.as_slice(), axis, output) {
                Ok(true) => {
                    self.disable_dispatched_mask |= 1 << axis;
                }
                Ok(false) => {
                    failure.get_or_insert_with(|| TransportError::WouldBlock.into());
                }
                Err(err) => {
                    failure.get_or_insert(err);
                }
            }
        }
        if let Some(err) = failure {
            return Err(err);
        }
        self.rt.protective_mask = 0;
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    }

    pub(super) fn rt_poll_torque(
        &mut self,
        deadline: Instant,
        _rx: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if !self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic(
                "no torque transition pending",
            ));
        }
        self.rt_service_enable(deadline)
    }

    pub(super) fn rt_read_into(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        rx: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        let usage = self.rt_intake(deadline, rx, true)?;
        out.clear();
        out.extend_from_slice(&self.cached_states);
        Ok(usage)
    }
}

impl<T: Transport> RtDriverExt for FashionStarArmDriver<T> {
    fn rt_io_bounds(&self) -> RtIoBounds {
        let mut exempt_tx = [ExemptTxBound::default(); ExemptTxClass::COUNT];
        exempt_tx[ExemptTxClass::ProtectiveDisable as usize] = ExemptTxBound {
            max_attempts: self.servo_ids.len() as u16,
            may_cross_cutoff: true,
        };
        RtIoBounds {
            unit: IoUnit::SerialTransaction,
            max_tx_per_release: MAX_TX,
            max_rx_per_release: MAX_RX,
            worst_unit_time: Duration::from_millis(3),
            axis_watchdog: None,
            stall_limit: STALL_LIMIT,
            evidence_reads_required: 2,
            exempt_tx,
        }
    }

    fn begin_release(&mut self, mut io: ReleaseIo) {
        if !self.rt_available() {
            return;
        }
        io.tx_remaining = io.tx_remaining.min(MAX_TX);
        io.rx_remaining = io.rx_remaining.min(MAX_RX);
        self.begin_control_release(io.release_seq);
        self.tx_release_deadline = None;
        self.rt.io = Some(io);
        let stamp = self.current_stop_stamp();
        if self.rt.release_stop_stamp != stamp {
            self.rt.next_motion_axis = 0;
        }
        self.rt.release_stop_stamp = stamp;
        self.rt.used = ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: false,
        };
        self.rt.protective_attempts = 0;
        self.rt.recovery_attempted = false;
        self.rt.read_calls = 0;
        self.rt.read_bytes = 0;
        self.rt.parse_steps = 0;
        self.rt.angle_queries = 0;
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        self.rt.io = None;
        self.tx_release_deadline = None;
        self.rt.used
    }

    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let count = out.len().min(self.servo_ids.len());
        out[..count].copy_from_slice(&self.rt.evidence[..count]);
        count
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        if !self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic("no active RT release"));
        }
        self.rt_hold_pass(self.axis_mask(), hold)
            .map(|(output, _)| output)
    }
}

pub(super) struct BoundedSerialIo<T> {
    read: fn(&mut T, &mut [u8]) -> Result<usize, TransportError>,
    write: fn(&mut T, &[u8]) -> Result<usize, TransportError>,
    recover: fn(&mut T) -> Result<bool, TransportError>,
}

struct Request {
    bytes: [u8; 12],
    len: usize,
}

impl Request {
    fn new(id: u8, cmd: u8, content: &[u8]) -> Self {
        let mut bytes = [0; 12];
        let len = fashionstar::encode_request(&mut bytes, id, cmd, content).len();
        Self { bytes, len }
    }

    fn as_slice(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

impl<T: Transport> FashionStarArmDriver<T> {
    /// Install single-attempt serial primitives. All three calls must be nonblocking.
    /// Read zero (or WouldBlock) means the receive queue is empty. Write returns the
    /// number of bytes accepted. A WouldBlock/NoBufferSpace write accepts no bytes.
    /// Recovery may return false while a destructive framing reset is in progress.
    /// True certifies that no partial request or pre-reset reply can survive in the
    /// device parser or any host/adapter FIFO. When invoked on a clean TX line
    /// (after motion or before reusing a query ID), recovery must preserve valid
    /// TX framing and torque state, including when it returns false or an error.
    pub fn with_bounded_serial_io(
        mut self,
        read: fn(&mut T, &mut [u8]) -> Result<usize, TransportError>,
        write: fn(&mut T, &[u8]) -> Result<usize, TransportError>,
        recover: fn(&mut T) -> Result<bool, TransportError>,
    ) -> Self {
        self.bounded_io = Some(BoundedSerialIo {
            read,
            write,
            recover,
        });
        self
    }

    fn rt_serial_ready(&mut self) -> Result<bool, TransportError> {
        if !self.rt.partial_write {
            return Ok(true);
        }
        if !self.rt_serial_fence()? {
            return Ok(false);
        }
        self.rt.partial_write = false;
        Ok(true)
    }

    fn rt_serial_fence(&mut self) -> Result<bool, TransportError> {
        if self.rt.recovery_attempted {
            return Ok(false);
        }
        self.rt.recovery_attempted = true;
        let recover = self.bounded_io.as_ref().expect("bounded serial").recover;
        if !recover(&mut self.transport)? {
            return Ok(false);
        }
        self.rt.input_len = 0;
        self.rt.angle_pending.fill(None);
        self.rt.angle_issued = 0;
        Ok(true)
    }

    fn rt_write_packet(&mut self, packet: &[u8]) -> Result<(), TransportError> {
        let write = self.bounded_io.as_ref().expect("bounded serial").write;
        match write(&mut self.transport, packet) {
            Ok(n) if n == packet.len() => Ok(()),
            Err(e @ (TransportError::WouldBlock | TransportError::NoBufferSpace)) => Err(e),
            result => {
                self.rt.partial_write = true;
                self.rt.input_len = 0;
                self.rt.angle_pending.fill(None);
                self.last_feedback_instant.fill(None);
                for epoch in &mut self.feedback_continuity_epoch {
                    *epoch = epoch.wrapping_add(1);
                }
                self.poison_line(self.now());
                Err(result.err().unwrap_or(TransportError::WouldBlock))
            }
        }
    }

    fn rt_target(&self, axis: usize, target: &JointTarget, _hold: bool) -> Request {
        let angle = fashionstar::rad_to_tenth_deg(target.position);
        Request::new(
            self.servo_ids[axis],
            fashionstar::CMD_SET_SERVO_ANGLE,
            &fashionstar::angle_content(angle, 20, 1000),
        )
    }

    fn rt_torque_frame(&self, axis: usize, enabled: bool) -> Request {
        Request::new(
            self.servo_ids[axis],
            fashionstar::CMD_SET_TORQUE,
            &[u8::from(enabled)],
        )
    }

    fn rt_record_motion(&mut self, axis: usize) {
        self.rest_pose_window[axis].reset();
        self.last_motion_write_at[axis] = Some(self.now());
        self.rx_needs_post_motion_flush = true;
        // Outstanding replies may still update telemetry, but cannot enter the
        // post-motion rest window.
    }

    fn rt_intake(
        &mut self,
        deadline: Instant,
        limit: u16,
        poll_angle: bool,
    ) -> Result<(u16, bool), ArmDriverError> {
        let io = self
            .rt
            .io
            .ok_or(ArmDriverError::ProtocolStatic("no active RT release"))?;
        let limit = limit.min(io.rx_remaining - self.rt.used.rx);
        if limit == 0 {
            return Ok((0, !self.rt.used.rx_drained));
        }

        let before = self.rt.used.rx;
        self.rt_expire_angle_queries(self.now());
        self.rt.used.rx_drained = false;
        self.rt_drain_input(deadline, before + limit)?;
        if poll_angle
            && self.rt.protective_mask == 0
            && self.rt.enable.is_none()
            && self.rt.used.rx_drained
            && self.rt.input_len == 0
            && self.now() < deadline
        {
            self.rt_poll_angles(deadline)?;
        }
        Ok((self.rt.used.rx - before, !self.rt.used.rx_drained))
    }

    fn rt_poll_angles(&mut self, deadline: Instant) -> Result<(), ArmDriverError> {
        let settled = self
            .last_motion_write_at
            .iter()
            .flatten()
            .all(|&at| self.since(at) > TORQUE_CAUSAL_SETTLE_WINDOW);
        let flush_motion = self.rx_needs_post_motion_flush && settled;
        if flush_motion && self.rt_serial_fence()? {
            self.rx_needs_post_motion_flush = false;
        }

        let io = self.rt.io.expect("active release");
        // Intake can run before the caller stages output. Leave room for a
        // full configured-axis motion, hold, or requested-disable batch.
        let tx_before_output = io.tx_remaining.saturating_sub(self.servo_ids.len() as u16);
        let query_limit = self.servo_ids.len().div_ceil(2) as u16;
        while self.rt.angle_queries < query_limit
            && self.rt.used.tx - self.rt.protective_attempts < tx_before_output
            && self.now() < deadline.min(io.tx_cutoff)
        {
            let axis = if let Some(axis) = self.rt_next_poll_axis(!self.rt.angle_issued) {
                axis
            } else {
                // A reply carries the servo ID but no request sequence. A
                // completed query could still have a duplicate reply in flight.
                let Some(axis) = self.rt_next_poll_axis(self.rt.angle_issued) else {
                    break;
                };
                if self.rt.angle_pending.iter().any(Option::is_some) || !self.rt_serial_fence()? {
                    break;
                }
                axis
            };
            let req = Request::new(
                self.servo_ids[axis],
                fashionstar::CMD_QUERY_SERVO_ANGLE,
                &[],
            );
            self.rt.angle_queries += 1;
            if !self.rt_submit(req.as_slice(), axis, Output::Read)? {
                break;
            }
            self.rt.angle_pending[axis] = Some(self.now());
            self.rt.angle_issued |= 1 << axis;
            self.poll_cursor = (axis + 1) % self.servo_ids.len();
        }
        Ok(())
    }

    fn rt_next_poll_axis(&self, allowed: u64) -> Option<usize> {
        let debt = self.hold_debt();
        let dof = self.servo_ids.len();
        (0..dof)
            .map(|offset| (self.poll_cursor + offset) % dof)
            .find(|&axis| {
                allowed & (1 << axis) != 0
                    && self.rt.angle_pending[axis].is_none()
                    && (debt == 0
                        || (debt & self.rt.hold_pose_needed & (1 << axis) != 0
                            && self
                                .fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE)
                                .is_none()))
            })
    }

    fn rt_expire_angle_queries(&mut self, now: Instant) {
        let mut expired = false;
        for pending in &mut self.rt.angle_pending {
            if pending.is_some_and(|sent| now.saturating_duration_since(sent) >= STALL_LIMIT) {
                *pending = None;
                expired = true;
            }
        }
        if expired {
            self.poison_line(now);
        }
    }

    fn rt_drain_input(&mut self, deadline: Instant, rx_cap: u16) -> Result<(), ArmDriverError> {
        let read = self.bounded_io.as_ref().expect("bounded serial").read;
        while self.rt.used.rx < rx_cap && self.rt.parse_steps < 256 {
            let now = self.now();
            if now >= deadline {
                break;
            }
            self.rt.parse_steps += 1;
            self.rt_expire_angle_queries(now);
            if self.rt_parse_input(now) {
                continue;
            }
            if self.rt.read_calls >= MAX_READ_CALLS || self.rt.read_bytes == 256 {
                break;
            }
            let start = self.rt.input_len;
            let end = (start + 256 - self.rt.read_bytes).min(self.rt.input.len());
            if end == start {
                break;
            }
            self.rt.read_calls += 1;
            match read(&mut self.transport, &mut self.rt.input[start..end]) {
                Ok(0) | Err(TransportError::WouldBlock) => {
                    if self.rt.angle_pending.iter().all(Option::is_none) && self.rt.input_len != 0 {
                        self.rt.input_len = 0;
                        self.poison_line(self.now());
                    }
                    self.rt.used.rx_drained = true;
                    break;
                }
                Ok(n) if n <= end - start => {
                    self.rt.input_len += n;
                    self.rt.read_bytes += n;
                }
                Ok(_) => {
                    return Err(ArmDriverError::ProtocolStatic(
                        "invalid bounded UART read length",
                    ))
                }
                Err(err) => return Err(err.into()),
            }
        }
        Ok(())
    }

    /// Consume one byte of noise or one whole packet. Incomplete packets remain
    /// in the fixed buffer across releases.
    fn rt_parse_input(&mut self, now: Instant) -> bool {
        let buf = &self.rt.input[..self.rt.input_len];
        if buf.len() < 2 {
            return false;
        }
        let header = [buf[0], buf[1]];
        if header != fashionstar::FASHIONSTAR_REQUEST_HEADER
            && header != fashionstar::FASHIONSTAR_RESPONSE_HEADER
        {
            self.rt_consume(1);
            self.poison_line(now);
            return true;
        }
        if buf.len() < 4 {
            return false;
        }
        let length = buf[3];
        let size = 5 + usize::from(length);
        if buf.len() < size {
            return false;
        }
        self.rt.used.rx += 1;
        if length == 0
            || fashionstar::calculate_checksum(header, buf[2], length, buf[4], &buf[5..size - 1])
                != buf[size - 1]
        {
            self.rt_consume(1);
            self.poison_line(now);
            return true;
        }
        let sample = if length == 3
            && header == fashionstar::FASHIONSTAR_RESPONSE_HEADER
            && buf[2] == fashionstar::CMD_QUERY_SERVO_ANGLE
        {
            self.servo_ids
                .iter()
                .position(|&id| id == buf[4])
                .and_then(|axis| {
                    self.rt.angle_pending[axis]
                        .map(|sent| (axis, sent, i16::from_le_bytes([buf[5], buf[6]])))
                })
        } else {
            None
        };
        self.rt_consume(size);
        if let Some((axis, issued, angle)) = sample {
            self.rt.angle_pending[axis] = None;
            self.rt_accept_angle(axis, issued, angle, now);
        } else if header != fashionstar::FASHIONSTAR_REQUEST_HEADER {
            self.poison_line(now);
        }
        true
    }

    fn rt_consume(&mut self, size: usize) {
        self.rt.input.copy_within(size..self.rt.input_len, 0);
        self.rt.input_len -= size;
    }

    fn rt_accept_angle(&mut self, axis: usize, issued: Instant, angle: i16, at: Instant) {
        let position = fashionstar::tenth_deg_to_rad(angle);
        if self.last_feedback_instant[axis].is_none_or(|prev| {
            at.saturating_duration_since(prev) > STOPPED_DISABLE_FEEDBACK_MAX_AGE
        }) {
            self.feedback_continuity_epoch[axis] =
                self.feedback_continuity_epoch[axis].wrapping_add(1);
        }
        self.cached_states[axis].position = position;
        self.last_feedback_instant[axis] = Some(at);
        self.feedback_seq[axis] = self.feedback_seq[axis].wrapping_add(1);
        let quiet = self
            .line_poison_quiet_until
            .is_none_or(|until| issued >= until);
        let settled = self.last_motion_write_at[axis].is_none_or(|last| {
            issued.saturating_duration_since(last) > TORQUE_CAUSAL_SETTLE_WINDOW
        });
        if quiet
            && settled
            && !self.rx_needs_post_motion_flush
            && self
                .stopped_disable_gate
                .as_ref()
                .is_some_and(|gate| gate.is_arm_joint(axis) && gate.joint_at_rest(axis, position))
        {
            self.rest_pose_window[axis].record_agree(
                at,
                self.control_release_id,
                STOPPED_DISABLE_FEEDBACK_MAX_AGE,
                None,
            );
        } else {
            self.rest_pose_window[axis].record_disagree();
        }
    }
}
