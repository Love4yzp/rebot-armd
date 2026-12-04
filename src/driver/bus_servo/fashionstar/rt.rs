//! RT adapter qualification: `doc_based_unqualified`.

use super::*;
use crate::driver::rt_contract::*;
use crate::rt_core::mailbox::MAX_DOF;

// Allow a full output batch followed by a bounded freshness pass.
const MAX_TX: u16 = MAX_DOF as u16 + MAX_ANGLE_QUERIES;
const MAX_RX: u16 = 16;
// At 50 Hz, three queries per release revisit six axes every 40 ms.
const MAX_ANGLE_QUERIES: u16 = MAX_DOF.div_ceil(2) as u16;
const MAX_INTAKE_READS: u16 = 4;
// A serialized transaction may need a reply read and an empty-queue check.
const MAX_READ_CALLS: u16 = MAX_INTAKE_READS + 2 * MAX_DOF as u16;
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
    ordinary_output_requested: bool,
    next_motion_axis: usize,
    debt: Vec<Option<Instant>>,
    held_this_release: u64,
    hold_stop_stamp: (u64, u64),
    hold_pose: Vec<Option<f32>>,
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
    pending_query: Option<PendingQuery>,
    angle_issued: u64,
    angle_expired_this_release: u64,
    status_issued: u64,
    startup_cursor: usize,
    status_survey: Option<StatusSurvey>,
}

#[derive(Clone, Copy)]
struct PendingQuery {
    axis: usize,
    command: u8,
    issued: Instant,
    survey_expiry: Option<Instant>,
}

struct StatusSurvey {
    axes: [AxisProbe; MAX_DOF],
    next_axis: usize,
    tx: u16,
    rx: u16,
}

impl StatusSurvey {
    fn new() -> Self {
        Self {
            axes: [AxisProbe::Silent; MAX_DOF],
            next_axis: 0,
            tx: 0,
            rx: 0,
        }
    }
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
            ordinary_output_requested: false,
            next_motion_axis: 0,
            debt: vec![None; dof],
            held_this_release: 0,
            hold_stop_stamp: (0, 0),
            hold_pose: vec![None; dof],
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
            pending_query: None,
            angle_issued: 0,
            angle_expired_this_release: 0,
            status_issued: 0,
            startup_cursor: 0,
            status_survey: None,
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
        if self.rt_active()
            || self.rt.status_survey.is_some()
            || !self.rt_available()
            || self.now() >= deadline
        {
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
        let _ = self.rt_startup_query();
        self.end_release();
        (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        ) = previous_release;
        false
    }

    fn rt_startup_query(&mut self) -> Result<bool, ArmDriverError> {
        let axis = self.rt.startup_cursor;
        let io = self.rt.io.expect("active release");
        if !self.rt.used.rx_drained {
            self.rt_drain_input(io.tx_cutoff, io.rx_remaining, MAX_READ_CALLS, true)?;
        }
        if self.rt.used.rx >= io.rx_remaining || !self.rt_query_line_ready() {
            return Ok(false);
        }
        if self.rt.status_issued & (1 << axis) != 0 && !self.rt_query_fence(io.tx_cutoff)? {
            return Ok(false);
        }
        let sent = self.rt_send_query(axis, fashionstar::CMD_QUERY_STATUS)?;
        if sent {
            self.rt.startup_cursor = (axis + 1) % self.servo_ids.len();
            self.rt_drain_input(io.tx_cutoff, io.rx_remaining, MAX_READ_CALLS, true)?;
        }
        Ok(sent)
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
                Some(self.rt.release_stop_stamp),
                || self.current_stop_stamp(),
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
            || self.now() >= self.rt_output_cutoff(io, output)
        {
            return Ok(false);
        }
        if (!protective && self.rt.pending_query.is_some()) || !self.rt_serial_ready()? {
            return Ok(false);
        }
        // Recheck after allowance and any backend recovery work.
        self.rt_authorize(output)?;
        if !protective && self.now() >= self.rt_output_cutoff(io, output) {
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

    fn rt_output_cutoff(&self, io: ReleaseIo, output: Output) -> Instant {
        if matches!(output, Output::Read) {
            io.tx_cutoff
                .min(self.tx_release_deadline.unwrap_or(io.tx_cutoff))
        } else {
            io.tx_cutoff
        }
    }

    pub(super) fn rt_motion(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<TxBatchOutcome, ArmDriverError> {
        self.rt_check_targets(targets)?;
        let stamp = self.rt.release_stop_stamp;
        self.strict_stop_check(Some(stamp))?;
        self.rt.ordinary_output_requested = true;
        if self.hold_debt() != 0 || self.rt.protective_mask != 0 || self.rt.enable.is_some() {
            #[cfg(not(target_arch = "wasm32"))]
            self.stage_rt_uniform_refusal(crate::torque::WriteKind::Motion, self.axis_mask(), crate::torque::MotorWriteOutcome::Deferred);
            return Ok(TxBatchOutcome::Deferred {
                pending: targets.len(),
            });
        }
        self.rt.requested_disable = None;
        let mut sent_mask = 0u64;
        // Callers supply current targets on each pass. Carry only the position
        // in the batch across releases, so a retry uses the latest target.
        for (axis, target) in targets.iter().enumerate().skip(self.rt.next_motion_axis) {
            if self.disable_dispatched_mask & (1 << axis) != 0 {
                #[cfg(not(target_arch = "wasm32"))]
                if sent_mask != 0 { self.stage_rt_mask_split(crate::torque::WriteKind::Motion, sent_mask, 0, 1u64 << axis, None); }
                return Err(ArmDriverError::ProtocolStatic(
                    "motion targets a disabled axis",
                ));
            }
            let frame = self.rt_target(axis, target, false);
            let submitted = match self.rt_submit(frame.as_slice(), axis, Output::Motion(stamp)) {
                Ok(v) => v,
                Err(err) => {
                    #[cfg(not(target_arch = "wasm32"))]
                    self.stage_rt_mask_split(crate::torque::WriteKind::Motion, sent_mask, 0, 1u64 << axis, None);
                    return Err(err);
                }
            };
            if !submitted {
                #[cfg(not(target_arch = "wasm32"))]
                self.stage_rt_mask_split(crate::torque::WriteKind::Motion, sent_mask, self.axis_mask() & !((1u64 << axis).wrapping_sub(1)), 0, None);
                return Ok(TxBatchOutcome::Deferred {
                    pending: targets.len() - axis,
                });
            }
            sent_mask |= 1u64 << axis;
            self.rt.next_motion_axis = axis + 1;
            self.rt.hold_pose[axis] = None;
            self.rt_record_motion(axis);
        }
        self.rt.next_motion_axis = 0;
        #[cfg(not(target_arch = "wasm32"))]
        self.stage_rt_mask_split(crate::torque::WriteKind::Motion, sent_mask, 0, 0, None);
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
        self.rt_sync_hold_stamp(stamp);
        let mask =
            mask & self.axis_mask() & !(self.disable_dispatched_mask | self.rt.protective_mask);
        let now = self.now();
        self.rt.hold_pose_needed = 0;
        for (axis, target) in targets.iter().enumerate() {
            let bit = 1 << axis;
            let fresh = self.fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE);
            if mask & bit == 0 {
                self.rt.debt[axis] = None;
                self.rt.hold_pose[axis] = None;
                if fresh.is_none() && self.disable_dispatched_mask & bit == 0 {
                    report.joint_status[axis] = JointHoldStatus::UnheldNoFreshFeedback;
                }
                continue;
            }
            if self.rt.held_this_release & bit == 0 {
                self.rt.debt[axis].get_or_insert(now);
            }
            if !target.position.is_finite() {
                self.rt.hold_pose[axis] = self.rt.hold_pose[axis].or(fresh);
                if self.rt.hold_pose[axis].is_none() {
                    self.rt.hold_pose_needed |= bit;
                    report.joint_status[axis] = JointHoldStatus::UnheldNoFreshFeedback;
                }
            }
        }
        let debt = self.hold_debt();
        if let Some((axis, since)) = self.rt_oldest_due(debt) {
            if now.saturating_duration_since(since) >= STALL_LIMIT {
                report.outcome = TxBatchOutcome::Expired {
                    dropped: 1,
                    pending: debt.count_ones() as usize - 1,
                };
                return Ok((StopOutput::Stalled { axis: axis as u8 }, report));
            }
        }
        self.rt.ordinary_output_requested |= mask != 0;
        let eligible = debt & !self.rt.hold_pose_needed;
        let mut sent_this_pass = 0u64;
        while let Some((axis, _)) = self.rt_oldest_due(eligible) {
            let mut target = targets[axis].clone();
            if !target.position.is_finite() {
                target.position = self.rt.hold_pose[axis].expect("eligible hold pose");
            }
            let frame = self.rt_target(axis, &target, true);
            if !self.rt_submit(frame.as_slice(), axis, Output::Hold(stamp))? {
                break;
            }
            self.rt.debt[axis] = None;
            self.rt.held_this_release |= 1 << axis;
            sent_this_pass |= 1u64 << axis;
            self.rt_record_motion(axis);
            report.sent_any = true;
            report.joint_status[axis] = if self
                .fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE)
                .is_some()
            {
                JointHoldStatus::Held
            } else {
                JointHoldStatus::HeldStaleTarget
            };
        }
        let unsent_mask = self.hold_debt();
        let res = if unsent_mask == 0 {
            Ok((
                StopOutput::Sent {
                    mask: self.rt.held_this_release & mask,
                },
                report,
            ))
        } else {
            report.outcome = TxBatchOutcome::Deferred {
                pending: unsent_mask.count_ones() as usize,
            };
            Ok((StopOutput::Deferred { unsent_mask }, report))
        };
        #[cfg(not(target_arch = "wasm32"))]
        self.stage_rt_mask_split(crate::torque::WriteKind::Hold, sent_this_pass, unsent_mask, 0, None);
        res
    }

    fn rt_sync_hold_stamp(&mut self, stamp: (u64, u64)) {
        if self.rt.hold_stop_stamp != stamp {
            self.rt.hold_stop_stamp = stamp;
            self.rt.held_this_release = 0;
            self.rt.debt.fill(None);
            self.rt.hold_pose.fill(None);
            self.rt.hold_pose_needed = 0;
        }
    }

    fn rt_oldest_due(&self, mask: u64) -> Option<(usize, Instant)> {
        self.rt
            .debt
            .iter()
            .enumerate()
            .filter(|(axis, _)| mask & (1 << axis) != 0)
            .filter_map(|(axis, since)| since.map(|since| (axis, since)))
            .min_by_key(|&(axis, since)| (since, axis))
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
        let mut sent_mask = 0u64;
        for axis in first..self.servo_ids.len() {
            let frame = self.rt_torque_frame(axis, true);
            if let Err(err) = self.strict_stop_check(Some(stamp)) {
                #[cfg(not(target_arch = "wasm32"))]
                if sent_mask != 0 { self.stage_rt_mask_split(crate::torque::WriteKind::Enable, sent_mask, 0, 0, None); }
                else { self.stage_rt_uniform_refusal(crate::torque::WriteKind::Enable, self.axis_mask() & !((1u64 << first).wrapping_sub(1)), crate::torque::MotorWriteOutcome::RejectedStale); }
                return Err(err);
            }
            self.rt.ordinary_output_requested = true;
            let submitted = if self.now() >= deadline {
                false
            } else {
                match self.rt_submit(frame.as_slice(), axis, Output::Motion(stamp)) {
                    Ok(v) => v,
                    Err(err) => {
                        #[cfg(not(target_arch = "wasm32"))]
                        self.stage_rt_mask_split(crate::torque::WriteKind::Enable, sent_mask, 0, 1u64 << axis, None);
                        return Err(err);
                    }
                }
            };
            if !submitted {
                self.rt.enable = Some((stamp, axis));
                let wake = self.now();
                #[cfg(not(target_arch = "wasm32"))]
                self.stage_rt_mask_split(crate::torque::WriteKind::Enable, sent_mask, self.axis_mask() & !((1u64 << axis).wrapping_sub(1)), 0, Some(wake));
                return Ok(TorqueProgress::Pending { wake });
            }
            sent_mask |= 1u64 << axis;
            self.disable_dispatched_mask &= !(1 << axis);
            self.rt.hold_pose[axis] = None;
            self.rt_record_motion(axis);
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.stage_rt_mask_split(crate::torque::WriteKind::Enable, sent_mask, 0, 0, None);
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
            self.rt_intake(self.rt.io.expect("active release").tx_cutoff, rx)?;
        }
        let output = Output::Disable {
            kind,
            stamp: request.stamp,
            park: park.is_some(),
        };
        self.rt_authorize(output)?;
        self.rt.ordinary_output_requested |= request.dispatched != self.axis_mask();
        self.rt.next_motion_axis = 0;
        let initial_pending = self.axis_mask() & !request.dispatched;
        let mut sent_mask = 0u64;
        for axis in 0..self.servo_ids.len() {
            let bit = 1 << axis;
            if request.dispatched & bit != 0 {
                continue;
            }
            let frame = self.rt_torque_frame(axis, false);
            match self.rt_submit(frame.as_slice(), axis, output) {
                Ok(true) => {}
                Ok(false) => {
                    #[cfg(not(target_arch = "wasm32"))]
                    self.stage_rt_mask_split(crate::torque::WriteKind::DisableRequested, sent_mask, initial_pending & !sent_mask, 0, None);
                    return Err(TransportError::WouldBlock.into());
                }
                Err(err) => {
                    #[cfg(not(target_arch = "wasm32"))]
                    self.stage_rt_mask_split(crate::torque::WriteKind::DisableRequested, sent_mask, (initial_pending & !sent_mask) & !bit, bit, None);
                    return Err(err);
                }
            }
            sent_mask |= bit;
            request.dispatched |= bit;
            self.rt.requested_disable = Some(request);
            self.disable_dispatched_mask |= bit;
            self.rt.debt[axis] = None;
            self.rt.hold_pose[axis] = None;
            self.rt.hold_pose_needed &= !bit;
        }
        let auth_res = self.rt_authorize(output);
        if auth_res.is_ok() {
            self.rt.protective_mask = 0;
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.stage_rt_mask_split(crate::torque::WriteKind::DisableRequested, sent_mask, 0, 0, None);
        auth_res?;
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    }

    fn rt_protective_disable(&mut self, output: Output) -> Result<TorqueProgress, ArmDriverError> {
        self.rt_authorize(output)?;
        self.rt.next_motion_axis = 0;
        self.rt.requested_disable = None;
        self.rt.debt.fill(None);
        self.rt.hold_pose.fill(None);
        self.rt.hold_pose_needed = 0;
        self.rt.protective_mask = self.axis_mask();
        let mut failure = None;
        let mut sent_mask = 0u64;
        let mut deferred_mask = 0u64;
        let mut failed_mask = 0u64;
        for axis in 0..self.servo_ids.len() {
            let bit = 1u64 << axis;
            let frame = self.rt_torque_frame(axis, false);
            match self.rt_submit(frame.as_slice(), axis, output) {
                Ok(true) => {
                    self.disable_dispatched_mask |= bit;
                    sent_mask |= bit;
                }
                Ok(false) => {
                    deferred_mask |= bit;
                    failure.get_or_insert_with(|| TransportError::WouldBlock.into());
                }
                Err(err) => {
                    failed_mask |= bit;
                    failure.get_or_insert(err);
                }
            }
        }
        let res = if let Some(err) = failure {
            Err(err)
        } else {
            self.rt.protective_mask = 0;
            Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
        };
        #[cfg(not(target_arch = "wasm32"))]
        self.stage_rt_mask_split(crate::torque::WriteKind::DisableProtective, sent_mask, deferred_mask, failed_mask, None);
        res
    }

    pub(super) fn rt_poll_torque(
        &mut self,
        deadline: Instant,
        rx: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let Some(io) = self.rt.io else {
            return Err(ArmDriverError::ProtocolStatic(
                "no torque transition pending",
            ));
        };
        if self.rt.enable.is_some() && self.rt.pending_query.is_some() {
            let intake_deadline = deadline.min(self.rt_output_cutoff(io, Output::Read));
            if let Err(err) = self.rt_intake(intake_deadline, rx) {
                self.rt.enable = None;
                return Err(err);
            }
        }
        self.rt_service_enable(deadline)
    }

    pub(super) fn rt_read_into(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        rx: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        let usage = self.rt_intake(deadline, rx)?;
        out.clear();
        out.extend_from_slice(&self.cached_states);
        Ok(usage)
    }
}

impl<T: Transport> RtDriverExt for FashionStarArmDriver<T> {
    fn doc_based_unqualified(&self) -> bool { true }

    fn startup_probe(&mut self, deadline: Instant, out: &mut [AxisProbe]) -> ProbeReport {
        out.fill(AxisProbe::Silent);
        if self.rt_active()
            || self.rt.status_survey.is_some()
            || !self.rt_available()
            || out.len() < self.servo_ids.len()
        {
            return Self::survey_failure(ProbeFailure::Incomplete);
        }
        if self.now() >= deadline {
            return Self::survey_failure(ProbeFailure::Deadline);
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
        self.rt.status_survey = Some(StatusSurvey::new());
        let query_budget = (deadline.saturating_duration_since(self.now())
            / self.servo_ids.len() as u32)
            .min(STALL_LIMIT);
        let report = loop {
            let before = self.rt.used.tx;
            if let Some(report) = self.rt_survey_step(out, query_budget) {
                break report;
            }
            if self.rt.pending_query.is_some() || self.rt.used.tx == before {
                let wake = self
                    .rt
                    .pending_query
                    .and_then(|query| query.survey_expiry)
                    .map_or(deadline, |expiry| deadline.min(expiry));
                let wait = wake
                    .saturating_duration_since(self.now())
                    .min(Duration::from_millis(1));
                if let Some(clock) = &self.clock {
                    clock.sleep(wait);
                } else {
                    std::thread::sleep(wait);
                }
                // Startup polls may read again after sleeping. The byte/frame
                // caps and deadline still bound the total pass.
                self.rt.read_calls = 0;
                self.rt.parse_steps = 0;
            }
        };
        self.end_release();
        (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        ) = previous_release;
        report
    }

    fn min_tx_per_release(&self) -> u32 {
        self.servo_ids.len() as u32 + 1
    }

    fn service_post_output(&mut self) -> Result<(), ArmDriverError> {
        let io = self
            .rt
            .io
            .ok_or(ArmDriverError::ProtocolStatic("no active RT release"))?;
        self.rt_poll_angles(ReleaseIo {
            tx_cutoff: self.rt_output_cutoff(io, Output::Read),
            ..io
        })
    }

    fn metered_release_usage(&self) -> Option<(u16, u16)> {
        self.rt.io.map(|_| (self.rt.used.rx, self.rt.used.tx))
    }

    fn tighten_release_allowance(&mut self, rx_remaining: u16, tx_remaining: u16) -> bool {
        if let Some(io) = &mut self.rt.io {
            let ordinary_tx = self.rt.used.tx - self.rt.protective_attempts;
            io.rx_remaining = io
                .rx_remaining
                .min(self.rt.used.rx.saturating_add(rx_remaining));
            io.tx_remaining = io
                .tx_remaining
                .min(ordinary_tx.saturating_add(tx_remaining));
        }
        true
    }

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
        self.rt_sync_hold_stamp(stamp);
        self.rt.held_this_release = 0;
        self.rt.release_stop_stamp = stamp;
        self.rt.used = ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: false,
        };
        self.rt.protective_attempts = 0;
        self.rt.ordinary_output_requested = false;
        self.rt.recovery_attempted = false;
        self.rt.read_calls = 0;
        self.rt.read_bytes = 0;
        self.rt.parse_steps = 0;
        self.rt.angle_queries = 0;
        self.rt.angle_expired_this_release = 0;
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
    /// On a half-duplex backend the write primitive must only submit when the
    /// line is ready to transmit. An empty host RX queue alone does not prove
    /// that the previous reply has finished on the wire.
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
        self.rt.pending_query = None;
        self.rt.angle_issued = 0;
        self.rt.status_issued = 0;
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
                self.rt.pending_query = None;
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

    fn rt_intake(&mut self, deadline: Instant, limit: u16) -> Result<(u16, bool), ArmDriverError> {
        let io = self
            .rt
            .io
            .ok_or(ArmDriverError::ProtocolStatic("no active RT release"))?;
        let before = self.rt.used.rx;
        self.rt_expire_query(self.now());
        let cap = before + limit.min(io.rx_remaining - before);
        if cap > before {
            self.rt_drain_input(deadline, cap, MAX_INTAKE_READS, false)?;
        }
        Ok((self.rt.used.rx - before, !self.rt.used.rx_drained))
    }

    fn rt_poll_angles(&mut self, io: ReleaseIo) -> Result<(), ArmDriverError> {
        if io.tx_remaining == self.rt.used.tx - self.rt.protective_attempts
            || self.rt.used.rx >= io.rx_remaining
            || self.now() >= io.tx_cutoff
            || self.rt.protective_mask != 0
            || self.rt.enable.is_some()
        {
            return Ok(());
        }
        let below_min = u32::from(io.tx_remaining) < self.min_tx_per_release();
        self.rt_drain_input(io.tx_cutoff, io.rx_remaining, MAX_READ_CALLS, true)?;
        let mut prerequisites = self.rt.hold_pose_needed & self.hold_debt();
        for axis in 0..self.servo_ids.len() {
            if self
                .fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE)
                .is_some()
            {
                prerequisites &= !(1 << axis);
            }
        }
        // Keep a prerequisite pass focused on this cohort. Its replies become
        // eligible for output at the next hold pass.
        let prerequisite_pass = prerequisites != 0;
        if !prerequisite_pass && below_min && self.rt.ordinary_output_requested {
            return Ok(());
        }

        let mut queried = 0;
        let dof = self.servo_ids.len();
        let settled = self
            .last_motion_write_at
            .iter()
            .flatten()
            .all(|&at| self.since(at) > TORQUE_CAUSAL_SETTLE_WINDOW);
        let mut query_limit = dof.div_ceil(2);
        if !self.rt.ordinary_output_requested
            && settled
            && self
                .stopped_disable_gate
                .as_ref()
                .is_some_and(|gate| gate.has_resting_pose)
        {
            // At 50 Hz the output phase can use at most five previous tails
            // in a 100 ms evidence window. Collect three observations per axis.
            query_limit = query_limit.max((dof * usize::from(EVIDENCE_WINDOW_SAMPLES)).div_ceil(5));
        }
        while self.rt.used.tx - self.rt.protective_attempts < io.tx_remaining
            && self.rt.used.rx < io.rx_remaining
            && self.now() < io.tx_cutoff
        {
            self.rt_authorize(Output::Read)?;
            if !self.rt_query_line_ready() {
                break;
            }
            if !prerequisite_pass && usize::from(self.rt.angle_queries) >= query_limit {
                break;
            }
            let candidates = if prerequisite_pass {
                prerequisites & !self.rt.angle_expired_this_release
            } else {
                !queried
            };
            let flush_motion = self.rx_needs_post_motion_flush && settled;
            let Some(axis) = self.rt_select_angle_query(
                candidates,
                prerequisite_pass,
                flush_motion,
                io.tx_cutoff,
            )?
            else {
                break;
            };
            if !self.rt_send_query(axis, fashionstar::CMD_QUERY_SERVO_ANGLE)? {
                break;
            }
            queried |= 1 << axis;
            prerequisites &= !(1 << axis);
            if !prerequisite_pass {
                self.rt.angle_queries += 1;
                self.poll_cursor = (axis + 1) % self.servo_ids.len();
            }
            self.rt_drain_input(io.tx_cutoff, io.rx_remaining, MAX_READ_CALLS, true)?;
        }
        Ok(())
    }

    fn rt_select_angle_query(
        &mut self,
        allowed: u64,
        prerequisites: bool,
        flush_motion: bool,
        cutoff: Instant,
    ) -> Result<Option<usize>, ArmDriverError> {
        let select = |driver: &Self, mask| {
            if prerequisites {
                driver.rt_oldest_due(mask).map(|(axis, _)| axis)
            } else {
                driver.rt_next_poll_axis(mask)
            }
        };
        let Some(axis) = select(self, allowed) else {
            return Ok(None);
        };
        if flush_motion || self.rt.angle_issued & (1 << axis) != 0 {
            if self.rt_query_fence(cutoff)? {
                self.rx_needs_post_motion_flush &= !flush_motion;
            } else {
                // A retired identity can be temporarily ineligible while
                // other axes still need their first attributable reply.
                return Ok(select(self, allowed & !self.rt.angle_issued));
            }
        }
        Ok(Some(axis))
    }

    fn rt_query_fence(&mut self, cutoff: Instant) -> Result<bool, ArmDriverError> {
        if self.now() >= cutoff {
            return Ok(false);
        }
        self.rt_authorize(Output::Read)?;
        Ok(self.rt_serial_fence()?)
    }

    fn rt_next_poll_axis(&self, allowed: u64) -> Option<usize> {
        let dof = self.servo_ids.len();
        (0..dof)
            .map(|offset| (self.poll_cursor + offset) % dof)
            .find(|&axis| allowed & (1 << axis) != 0)
    }

    fn rt_query_line_ready(&self) -> bool {
        self.rt.pending_query.is_none() && self.rt.used.rx_drained && self.rt.input_len == 0
    }

    fn rt_send_query(&mut self, axis: usize, command: u8) -> Result<bool, ArmDriverError> {
        self.rt_send_query_expiring(axis, command, None)
    }

    fn rt_send_query_expiring(
        &mut self,
        axis: usize,
        command: u8,
        survey_expiry: Option<Instant>,
    ) -> Result<bool, ArmDriverError> {
        let req = Request::new(self.servo_ids[axis], command, &[]);
        if !self.rt_submit(req.as_slice(), axis, Output::Read)? {
            return Ok(false);
        }
        self.rt.pending_query = Some(PendingQuery {
            axis,
            command,
            issued: self.now(),
            survey_expiry,
        });
        if command == fashionstar::CMD_QUERY_SERVO_ANGLE {
            self.rt.angle_issued |= 1 << axis;
        } else {
            self.rt.status_issued |= 1 << axis;
        }
        Ok(true)
    }

    fn survey_failure(failure: ProbeFailure) -> ProbeReport {
        ProbeReport {
            complete: false,
            failure: Some(failure),
            ..ProbeReport::PASSIVE
        }
    }

    fn rt_survey_step(
        &mut self,
        out: &mut [AxisProbe],
        query_budget: Duration,
    ) -> Option<ProbeReport> {
        let before = self.rt.used;
        let progress = self.rt_service_survey(query_budget);
        let survey = self
            .rt
            .status_survey
            .as_mut()
            .expect("active status survey");
        survey.tx += self.rt.used.tx - before.tx;
        survey.rx = survey.rx.saturating_add(self.rt.used.rx - before.rx);
        let result = match progress {
            Ok(false) => return None,
            Ok(true) => None,
            Err(failure) => Some(failure),
        };
        let survey = self.rt.status_survey.take().expect("active status survey");
        if self
            .rt
            .pending_query
            .is_some_and(|query| query.survey_expiry.is_some())
        {
            self.rt.pending_query = None;
            self.poison_line(self.now());
        }
        out.fill(AxisProbe::Silent);
        out[..self.servo_ids.len()].copy_from_slice(&survey.axes[..self.servo_ids.len()]);
        Some(ProbeReport {
            queried: survey.tx > 0,
            tx: survey.tx,
            rx: survey.rx,
            complete: result.is_none(),
            failure: result,
            measured_motion: false,
            unanswered: 0,
        })
    }

    fn rt_service_survey(
        &mut self,
        query_budget: Duration,
    ) -> Result<bool, ProbeFailure> {
        let io = self.rt.io.expect("active release");
        let cutoff = self.rt_output_cutoff(io, Output::Read);
        self.rt_expire_query(self.now());
        self.rt_drain_input(cutoff, io.rx_remaining, MAX_READ_CALLS, true)
            .map_err(|_| ProbeFailure::Transport)?;
        let survey = self
            .rt
            .status_survey
            .as_ref()
            .expect("active status survey");
        let axis = survey.next_axis;
        if axis == self.servo_ids.len() && self.rt.pending_query.is_none() {
            return Ok(true);
        }
        if self.now() >= cutoff {
            return Err(ProbeFailure::Deadline);
        }
        if self.rt.used.rx >= io.rx_remaining
            || self.rt.read_bytes == 256
            || self.rt.parse_steps == 256
        {
            return Err(ProbeFailure::Incomplete);
        }
        // The exclusive line must be observed empty with no pending request
        // before arming a query. A later empty read never arms it retroactively.
        if !self.rt_query_line_ready()
            || self.rt.used.tx - self.rt.protective_attempts >= io.tx_remaining
        {
            return Ok(false);
        }
        if self.rt.status_issued & (1 << axis) != 0
            && !self
                .rt_query_fence(cutoff)
                .map_err(|_| ProbeFailure::Transport)?
        {
            return Err(ProbeFailure::Incomplete);
        }
        let expiry = (self.now() + query_budget).min(cutoff);
        if !self
            .rt_send_query_expiring(axis, fashionstar::CMD_QUERY_STATUS, Some(expiry))
            .map_err(|_| ProbeFailure::Transport)?
        {
            return Err(ProbeFailure::Incomplete);
        }
        let survey = self
            .rt
            .status_survey
            .as_mut()
            .expect("active status survey");
        survey.next_axis += 1;
        let last_axis = survey.next_axis == self.servo_ids.len();
        self.rt_drain_input(cutoff, io.rx_remaining, MAX_READ_CALLS, true)
            .map_err(|_| ProbeFailure::Transport)?;
        Ok(last_axis && self.rt.pending_query.is_none())
    }

    fn rt_expire_query(&mut self, now: Instant) {
        if let Some(query) = self.rt.pending_query.filter(|query| {
            query.survey_expiry.map_or_else(
                || now.saturating_duration_since(query.issued) >= STALL_LIMIT,
                |expiry| now >= expiry,
            )
        }) {
            if query.command == fashionstar::CMD_QUERY_SERVO_ANGLE {
                // Let other missing axes make progress in the release that
                // discovers this timeout. Retry the expired prerequisite later.
                self.rt.angle_expired_this_release |= 1 << query.axis;
            }
            self.rt.pending_query = None;
            self.poison_line(now);
        }
    }

    fn rt_drain_input(
        &mut self,
        deadline: Instant,
        rx_cap: u16,
        read_cap: u16,
        authorize_tail: bool,
    ) -> Result<(), ArmDriverError> {
        self.rt.used.rx_drained = false;
        let read = self.bounded_io.as_ref().expect("bounded serial").read;
        while self.rt.used.rx < rx_cap && self.rt.parse_steps < 256 {
            let now = self.now();
            if now >= deadline {
                break;
            }
            if authorize_tail {
                self.rt_authorize(Output::Read)?;
            }
            self.rt.parse_steps += 1;
            self.rt_expire_query(now);
            if self.rt_parse_input(now) {
                continue;
            }
            if self.rt.read_calls >= read_cap || self.rt.read_bytes == 256 {
                break;
            }
            let start = self.rt.input_len;
            let end = (start + 256 - self.rt.read_bytes).min(self.rt.input.len());
            if end == start {
                break;
            }
            if authorize_tail {
                if self.now() >= deadline {
                    break;
                }
                self.rt_authorize(Output::Read)?;
            }
            self.rt.read_calls += 1;
            match read(&mut self.transport, &mut self.rt.input[start..end]) {
                Ok(0) | Err(TransportError::WouldBlock) => {
                    if self.rt.pending_query.is_none() && self.rt.input_len != 0 {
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
        let matched = self.rt.pending_query.filter(|query| {
            header == fashionstar::FASHIONSTAR_RESPONSE_HEADER
                && buf[2] == query.command
                && buf[4] == self.servo_ids[query.axis]
                && match query.command {
                    fashionstar::CMD_QUERY_SERVO_ANGLE => length == 3,
                    fashionstar::CMD_QUERY_STATUS => length == 7,
                    _ => false,
                }
        });
        let angle = matched
            .filter(|query| query.command == fashionstar::CMD_QUERY_SERVO_ANGLE)
            .map(|_| i16::from_le_bytes([buf[5], buf[6]]));
        self.rt_consume(size);
        if let Some(query) = matched {
            self.rt.pending_query = None;
            if let Some(expiry) = query.survey_expiry {
                let at = self.now();
                if query.issued <= at && at < expiry {
                    if let Some(survey) = &mut self.rt.status_survey {
                        survey.axes[query.axis] = AxisProbe::Answered {
                            torque: TorqueReg::Unknown,
                            fault: None,
                            mode: None,
                            position_fresh: false,
                            at,
                        };
                    }
                }
            }
            if let Some(angle) = angle {
                self.rt_accept_angle(query.axis, query.issued, angle, now);
            }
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
        #[cfg(not(target_arch = "wasm32"))]
        self.stage_rt_causal_sample(axis, issued, at, position, quiet, settled);
    }
}
